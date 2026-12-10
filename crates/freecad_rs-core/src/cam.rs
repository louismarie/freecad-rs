use crate::csg::csg_cut;
use crate::error::{CadError, CadResult};
use crate::math::{polygon_signed_area_2d, Vec2, Vec3};
use crate::mesh::{analyze_mesh, TriangleMesh};
use crate::primitives::{make_cylinder, pad_polygon};
use crate::slicer::extract_z_slice_loops;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use std::ops::{Add, Sub};

/// Maximum number of Z stepdown passes allowed per operation (DoS guard).
pub const MAX_CAM_Z_PASSES: usize = 10_000;
/// Maximum number of concentric XY clearing passes per pocket (DoS guard).
pub const MAX_CAM_POCKET_RINGS: usize = 2_000;

fn default_tool_diameter() -> f64 {
    6.0
}
fn default_stepdown() -> f64 {
    1.5
}
fn default_stepover() -> f64 {
    2.7
}
fn default_feed_rate() -> f64 {
    800.0
}
fn default_plunge_rate() -> f64 {
    250.0
}
fn default_rapid_rate() -> f64 {
    3000.0
}
fn default_spindle_rpm() -> u32 {
    12_000
}
fn default_safe_z() -> f64 {
    10.0
}
fn default_retract_z() -> f64 {
    2.0
}
fn default_true() -> bool {
    true
}

/// CNC 2.5D milling tool and machine feed/speed configuration.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CamToolParams {
    /// End-mill / drill cutter diameter in mm.
    #[serde(default = "default_tool_diameter")]
    pub tool_diameter: f64,
    /// Maximum axial depth of cut per Z pass in mm.
    #[serde(default = "default_stepdown")]
    pub stepdown: f64,
    /// Radial stepover between concentric pocket clearing passes in mm.
    #[serde(default = "default_stepover")]
    pub stepover: f64,
    /// XY cutting feed rate in mm/min (`F` word).
    #[serde(default = "default_feed_rate")]
    pub feed_rate: f64,
    /// Z plunging feed rate in mm/min (`F` word).
    #[serde(default = "default_plunge_rate")]
    pub plunge_rate: f64,
    /// Machine rapid traverse rate in mm/min (used for exact cycle-time estimation).
    #[serde(default = "default_rapid_rate")]
    pub rapid_rate: f64,
    /// Spindle speed in RPM (`M3 S<rpm>`).
    #[serde(default = "default_spindle_rpm")]
    pub spindle_rpm: u32,
    /// Clearance Z height above workpiece for safe rapids (`G0 Z<safe_z>`).
    #[serde(default = "default_safe_z")]
    pub safe_z: f64,
    /// Retract plane `R` above workpiece for drill cycles & inter-pass lifts.
    #[serde(default = "default_retract_z")]
    pub retract_z: f64,
    /// Workpiece top surface Z datum in mm (default `0.0`).
    #[serde(default)]
    pub top_z: f64,
}

impl Default for CamToolParams {
    fn default() -> Self {
        Self {
            tool_diameter: default_tool_diameter(),
            stepdown: default_stepdown(),
            stepover: default_stepover(),
            feed_rate: default_feed_rate(),
            plunge_rate: default_plunge_rate(),
            rapid_rate: default_rapid_rate(),
            spindle_rpm: default_spindle_rpm(),
            safe_z: default_safe_z(),
            retract_z: default_retract_z(),
            top_z: 0.0,
        }
    }
}

/// Cutter radius compensation side for 2D profile contouring.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum ProfileSide {
    #[default]
    Outside,
    Inside,
    OnLine,
}

/// Optional holding tabs left at the bottom of a profile cutout to retain the part.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct HoldingTabs {
    /// Number of evenly spaced tabs around the profile perimeter.
    pub count: usize,
    /// Tab width along the toolpath in mm.
    pub width: f64,
    /// Tab height above the final bottom Z depth in mm.
    pub height: f64,
}

/// Declarative 2.5D CNC milling operation.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum CamOperation {
    /// 2.5D profile contouring with outside/inside/online cutter radius compensation & optional tabs.
    Profile {
        name: String,
        contour: Vec<[f64; 2]>,
        depth: f64,
        #[serde(default)]
        side: ProfileSide,
        #[serde(default)]
        tabs: Option<HoldingTabs>,
        #[serde(default = "default_true")]
        climb_milling: bool,
    },
    /// 2.5D concentric inward-offset pocket clearing with zero-gouge verification.
    Pocket {
        name: String,
        boundary: Vec<[f64; 2]>,
        depth: f64,
        #[serde(default)]
        stepover: Option<f64>,
        #[serde(default)]
        finish_allowance: f64,
    },
    /// Canned drilling cycle (`G81` simple drill when `peck_depth` is `None`, `G83` peck drill when `Some`).
    Drill {
        name: String,
        holes: Vec<[f64; 2]>,
        depth: f64,
        #[serde(default)]
        peck_depth: Option<f64>,
        #[serde(default)]
        retract_z: Option<f64>,
    },
}

/// Complete declarative 2.5D CNC job specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CamJobSpec {
    #[serde(default = "default_cam_job_name")]
    pub name: String,
    #[serde(default)]
    pub tool: CamToolParams,
    pub operations: Vec<CamOperation>,
}

fn default_cam_job_name() -> String {
    "cnc_job".to_string()
}

/// Classification of an individual CNC motion segment.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum CamMoveKind {
    Rapid,
    Cut,
    Plunge,
    Retract,
    TabLift,
    DrillCycle,
}

/// One deterministic 3D motion segment for visualization, metrics, and zero-gouge auditing.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CamSegment {
    pub kind: CamMoveKind,
    pub from: [f64; 3],
    pub to: [f64; 3],
    pub operation_index: usize,
}

/// Per-operation summary statistics and gouge audit.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CamOperationSummary {
    pub name: String,
    pub op_type: String,
    pub z_passes: usize,
    pub xy_passes_per_z: usize,
    pub tab_count: usize,
    pub drill_holes: usize,
    pub rapid_distance_mm: f64,
    pub cutting_distance_mm: f64,
    pub plunge_distance_mm: f64,
    pub max_gouge_mm: f64,
    pub zero_gouge_verified: bool,
}

/// Full output of the CNC 2.5D CAM generator: deterministic RS-274/GRBL G-code, motion segments,
/// machining-time estimate, and zero-gouge verification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CamResult {
    pub job_name: String,
    pub gcode: String,
    pub segments: Vec<CamSegment>,
    pub operations: Vec<CamOperationSummary>,
    pub total_rapid_distance_mm: f64,
    pub total_cutting_distance_mm: f64,
    pub total_plunge_distance_mm: f64,
    pub estimated_time_s: f64,
    pub total_pass_count: usize,
    pub total_tab_count: usize,
    pub total_drill_holes: usize,
    pub max_gouge_mm: f64,
    pub zero_gouge_verified: bool,
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
}

fn validate_pos(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() || v <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    Ok(())
}

fn validate_tool(tool: &CamToolParams) -> CadResult<()> {
    validate_pos("tool.tool_diameter", tool.tool_diameter)?;
    validate_pos("tool.stepdown", tool.stepdown)?;
    validate_pos("tool.stepover", tool.stepover)?;
    if tool.stepover > tool.tool_diameter + 1e-9 {
        return Err(CadError::InvalidParameter {
            name: "tool.stepover".to_string(),
            reason: "stepover cannot exceed tool_diameter".to_string(),
        });
    }
    validate_pos("tool.feed_rate", tool.feed_rate)?;
    validate_pos("tool.plunge_rate", tool.plunge_rate)?;
    validate_pos("tool.rapid_rate", tool.rapid_rate)?;
    if tool.spindle_rpm == 0 {
        return Err(CadError::InvalidParameter {
            name: "tool.spindle_rpm".to_string(),
            reason: "spindle_rpm must be > 0".to_string(),
        });
    }
    if !tool.safe_z.is_finite() || !tool.retract_z.is_finite() || !tool.top_z.is_finite() {
        return Err(CadError::InvalidParameter {
            name: "tool.z".to_string(),
            reason: "safe_z, retract_z, and top_z must be finite".to_string(),
        });
    }
    if tool.safe_z <= tool.top_z {
        return Err(CadError::InvalidParameter {
            name: "tool.safe_z".to_string(),
            reason: "safe_z must be strictly above top_z".to_string(),
        });
    }
    if tool.retract_z <= tool.top_z {
        return Err(CadError::InvalidParameter {
            name: "tool.retract_z".to_string(),
            reason: "retract_z must be strictly above top_z".to_string(),
        });
    }
    Ok(())
}

fn clean_ccw_polygon(raw: &[[f64; 2]]) -> CadResult<Vec<Vec2>> {
    if raw.len() < 3 {
        return Err(CadError::InvalidProfile(
            "CNC contour/pocket polygon requires at least 3 vertices".to_string(),
        ));
    }
    let mut pts: Vec<Vec2> = Vec::with_capacity(raw.len());
    for &[x, y] in raw {
        if !x.is_finite() || !y.is_finite() {
            return Err(CadError::InvalidProfile(
                "CNC polygon contains non-finite coordinates".to_string(),
            ));
        }
        let p = Vec2(x, y);
        let is_dup = pts
            .last()
            .map(|prev| p.sub(*prev).norm() < 1e-8)
            .unwrap_or(false);
        if !is_dup {
            pts.push(p);
        }
    }
    while pts.len() > 2 {
        if let (Some(&first), Some(&last)) = (pts.first(), pts.last()) {
            if first.sub(last).norm() < 1e-8 {
                pts.pop();
                continue;
            }
        }
        break;
    }
    if pts.len() < 3 {
        return Err(CadError::InvalidProfile(
            "CNC polygon collapsed to fewer than 3 distinct vertices".to_string(),
        ));
    }

    // Drop strictly collinear consecutive vertices
    let n = pts.len();
    let mut clean: Vec<Vec2> = Vec::with_capacity(n);
    for i in 0..n {
        let prev = pts.get((i + n - 1) % n).copied().unwrap_or(Vec2::ZERO);
        let curr = pts.get(i).copied().unwrap_or(Vec2::ZERO);
        let next = pts.get((i + 1) % n).copied().unwrap_or(Vec2::ZERO);
        let d1 = curr.sub(prev);
        let d2 = next.sub(curr);
        let l1 = d1.norm();
        let l2 = d2.norm();
        if l1 < 1e-9 || l2 < 1e-9 {
            continue;
        }
        let cross_norm = d1.cross(d2).abs() / (l1 * l2);
        let dot_norm = d1.dot(d2) / (l1 * l2);
        if cross_norm < 1e-8 && dot_norm > 0.0 {
            continue;
        }
        clean.push(curr);
    }
    if clean.len() < 3 {
        clean = pts;
    }

    let area = polygon_signed_area_2d(&clean);
    if !area.is_finite() || area.abs() <= 1e-8 {
        return Err(CadError::InvalidProfile(
            "CNC polygon has zero area".to_string(),
        ));
    }
    if area < 0.0 {
        clean.reverse();
    }
    Ok(clean)
}

/// Ray-casting even-odd 2D point-in-polygon test.
pub fn point_in_polygon_2d(p: Vec2, poly: &[Vec2]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (Some(&vi), Some(&vj)) = (poly.get(i), poly.get(j)) else {
            continue;
        };
        let cond = (vi.1 > p.1) != (vj.1 > p.1);
        if cond {
            let dy = vj.1 - vi.1;
            if dy.abs() > 1e-15 {
                let x_int = (vj.0 - vi.0) * (p.1 - vi.1) / dy + vi.0;
                if p.0 < x_int {
                    inside = !inside;
                }
            }
        }
        j = i;
    }
    inside
}

/// Exact distance from point `p` to closed line segment `a -- b`.
fn point_to_segment_dist_2d(p: Vec2, a: Vec2, b: Vec2) -> f64 {
    let ab = b.sub(a);
    let len_sq = ab.norm_sq();
    if len_sq <= 1e-18 {
        return p.sub(a).norm();
    }
    let t = (p.sub(a).dot(ab) / len_sq).clamp(0.0, 1.0);
    let proj = a.add(ab.scale(t));
    p.sub(proj).norm()
}

/// Minimum distance from `p` to any edge of closed polygon `poly`.
pub fn min_dist_to_polygon_edges(p: Vec2, poly: &[Vec2]) -> f64 {
    let n = poly.len();
    let mut best = f64::INFINITY;
    for i in 0..n {
        if let (Some(&a), Some(&b)) = (poly.get(i), poly.get((i + 1) % n)) {
            best = best.min(point_to_segment_dist_2d(p, a, b));
        }
    }
    best
}

fn segments_properly_intersect_2d(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> bool {
    let orient = |p: Vec2, q: Vec2, r: Vec2| -> f64 { q.sub(p).cross(r.sub(p)) };
    let o1 = orient(a, b, c);
    let o2 = orient(a, b, d);
    let o3 = orient(c, d, a);
    let o4 = orient(c, d, b);
    let eps = 1e-9;
    ((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps))
        && ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps))
}

fn polygon_has_self_intersection(poly: &[Vec2]) -> bool {
    let n = poly.len();
    if n < 4 {
        return false;
    }
    for i in 0..n {
        let (Some(&a), Some(&b)) = (poly.get(i), poly.get((i + 1) % n)) else {
            continue;
        };
        for j in (i + 2)..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            let (Some(&c), Some(&d)) = (poly.get(j), poly.get((j + 1) % n)) else {
                continue;
            };
            if segments_properly_intersect_2d(a, b, c, d) {
                return true;
            }
        }
    }
    false
}

fn loop_crosses_boundary(loop_pts: &[Vec2], boundary: &[Vec2]) -> bool {
    let m = loop_pts.len();
    let n = boundary.len();
    for i in 0..m {
        let (Some(&a), Some(&b)) = (loop_pts.get(i), loop_pts.get((i + 1) % m)) else {
            continue;
        };
        for j in 0..n {
            let (Some(&c), Some(&d)) = (boundary.get(j), boundary.get((j + 1) % n)) else {
                continue;
            };
            if segments_properly_intersect_2d(a, b, c, d) {
                return true;
            }
        }
    }
    false
}

/// Measure maximum gouge (mm) of a closed toolpath `loop_pts` relative to a CCW part/pocket
/// `boundary` with `tool_radius`.
/// - When `must_be_inside == true` (pocket / inside profile): every sampled point on the
///   toolpath must lie inside `boundary` and stay at least `tool_radius` away from every edge.
/// - When `must_be_inside == false` (outside profile): every sampled point must lie outside
///   `boundary` and stay at least `tool_radius` away from every edge.
fn measure_loop_gouge(
    loop_pts: &[Vec2],
    boundary: &[Vec2],
    tool_radius: f64,
    must_be_inside: bool,
) -> (f64, bool) {
    if loop_pts.len() < 3 || boundary.len() < 3 {
        return (tool_radius, false);
    }
    let mut max_gouge = 0.0_f64;
    let mut crossed = loop_crosses_boundary(loop_pts, boundary);
    let m = loop_pts.len();
    for i in 0..m {
        let (Some(&a), Some(&b)) = (loop_pts.get(i), loop_pts.get((i + 1) % m)) else {
            continue;
        };
        for &t in &[0.0, 0.25, 0.5, 0.75] {
            let p = Vec2(a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
            let inside = point_in_polygon_2d(p, boundary);
            let dist = min_dist_to_polygon_edges(p, boundary);
            if inside != must_be_inside {
                crossed = true;
                max_gouge = max_gouge.max(tool_radius + dist);
            } else {
                let g = (tool_radius - dist).max(0.0);
                max_gouge = max_gouge.max(g);
            }
        }
    }
    let clean = !crossed && max_gouge <= 1e-3;
    (max_gouge, clean)
}

/// Robust 2D polygon offset for CNC cutter-radius compensation and concentric pocket clearing.
/// `inset > 0` shrinks inward; `inset < 0` expands outward (assuming CCW `ccw` input).
/// Applies miter beveling on sharp outward corners and iterative edge-collapse cleanup on inward
/// offsets so pocket rings shrink cleanly without gouging.
fn offset_cam_polygon_ccw(ccw: &[Vec2], inset: f64) -> Option<Vec<Vec2>> {
    if ccw.len() < 3 || !inset.is_finite() {
        return None;
    }
    if inset.abs() <= 1e-12 {
        return Some(ccw.to_vec());
    }

    // For inward offsets, iteratively drop edges that collapse past zero length
    let mut active_edges: Vec<(Vec2, Vec2, Vec2, Vec2)> = Vec::with_capacity(ccw.len());
    let n0 = ccw.len();
    for i in 0..n0 {
        let (Some(&a), Some(&b)) = (ccw.get(i), ccw.get((i + 1) % n0)) else {
            continue;
        };
        let d = b.sub(a);
        let len = d.norm();
        if len <= 1e-10 {
            continue;
        }
        let dir = Vec2(d.0 / len, d.1 / len);
        let inward = Vec2(-dir.1, dir.0);
        let shifted_a = Vec2(a.0 + inward.0 * inset, a.1 + inward.1 * inset);
        let shifted_b = Vec2(b.0 + inward.0 * inset, b.1 + inward.1 * inset);
        active_edges.push((a, b, shifted_a, shifted_b));
    }
    if active_edges.len() < 3 {
        return None;
    }

    let miter_limit = 3.0 * inset.abs();

    for _iter in 0..active_edges.len() {
        let m = active_edges.len();
        if m < 3 {
            return None;
        }

        let mut corners: Vec<Vec2> = Vec::with_capacity(m);
        let mut out_pts: Vec<Vec2> = Vec::with_capacity(m * 2);

        for i in 0..m {
            let prev = (i + m - 1) % m;
            let (Some(&(a0, b0, sa0, sb0)), Some(&(a1, b1, sa1, _sb1))) =
                (active_edges.get(prev), active_edges.get(i))
            else {
                return None;
            };
            let d0_raw = b0.sub(a0);
            let d1_raw = b1.sub(a1);
            let l0 = d0_raw.norm();
            let l1 = d1_raw.norm();
            if l0 <= 1e-12 || l1 <= 1e-12 {
                return None;
            }
            let d0 = d0_raw.scale(1.0 / l0);
            let d1 = d1_raw.scale(1.0 / l1);
            let denom = d0.cross(d1);

            let pt = if denom.abs() <= 1e-10 {
                sa1
            } else {
                let t = sa1.sub(sa0).cross(d1) / denom;
                Vec2(sa0.0 + d0.0 * t, sa0.1 + d0.1 * t)
            };

            // Bevel overly sharp outward corners so acute shapes never spike to infinity
            let orig_corner = a1;
            if inset < 0.0 && pt.sub(orig_corner).norm() > miter_limit {
                out_pts.push(sb0);
                out_pts.push(sa1);
                corners.push(sa1);
            } else {
                out_pts.push(pt);
                corners.push(pt);
            }
        }

        if inset < 0.0 {
            let area = polygon_signed_area_2d(&out_pts);
            if area > 1e-8 && !polygon_has_self_intersection(&out_pts) {
                return Some(out_pts);
            }
            return None;
        }

        // For inward offsets, check whether any edge inverted (collapsed past zero length)
        let mut worst_inv_idx: Option<usize> = None;
        let mut worst_dot = 0.0_f64;
        for i in 0..m {
            let (Some(&(a0, b0, _, _)), Some(&c0), Some(&c1)) = (
                active_edges.get(i),
                corners.get(i),
                corners.get((i + 1) % m),
            ) else {
                continue;
            };
            let orig_dir = b0.sub(a0);
            let new_dir = c1.sub(c0);
            let dot = orig_dir.dot(new_dir);
            if dot <= 1e-9 && (worst_inv_idx.is_none() || dot < worst_dot) {
                worst_dot = dot;
                worst_inv_idx = Some(i);
            }
        }

        if let Some(rm_idx) = worst_inv_idx {
            active_edges.remove(rm_idx);
            continue;
        }

        let area = polygon_signed_area_2d(&corners);
        if area <= 1e-7 || polygon_has_self_intersection(&corners) {
            return None;
        }
        return Some(corners);
    }

    None
}

fn compute_z_passes(top_z: f64, depth: f64, stepdown: f64) -> CadResult<Vec<f64>> {
    validate_pos("depth", depth)?;
    let n_passes = (depth / stepdown).ceil().max(1.0) as usize;
    if n_passes > MAX_CAM_Z_PASSES {
        return Err(CadError::InvalidParameter {
            name: "stepdown".to_string(),
            reason: format!(
                "cut requires {n_passes} Z passes, exceeding MAX_CAM_Z_PASSES ({MAX_CAM_Z_PASSES})"
            ),
        });
    }
    let mut zs = Vec::with_capacity(n_passes);
    for k in 1..=n_passes {
        let d = (k as f64 * stepdown).min(depth);
        zs.push(top_z - d);
    }
    // Guarantee final pass lands precisely at top_z - depth
    if let Some(last) = zs.last_mut() {
        *last = top_z - depth;
    }
    Ok(zs)
}

fn loop_perimeter(pts: &[Vec2]) -> f64 {
    let n = pts.len();
    let mut p = 0.0;
    for i in 0..n {
        if let (Some(&a), Some(&b)) = (pts.get(i), pts.get((i + 1) % n)) {
            p += b.sub(a).norm();
        }
    }
    p
}

fn sample_closed_loop_at_s(pts: &[Vec2], cum_s: &[f64], s: f64) -> Vec2 {
    let n = pts.len();
    let total = cum_s.last().copied().unwrap_or(0.0);
    if n == 0 || total <= 1e-12 {
        return pts.first().copied().unwrap_or(Vec2::ZERO);
    }
    let clamped = s.clamp(0.0, total);
    for i in 0..n {
        let s0 = cum_s.get(i).copied().unwrap_or(0.0);
        let s1 = cum_s.get(i + 1).copied().unwrap_or(total);
        if clamped <= s1 + 1e-12 || i == n - 1 {
            let a = pts.get(i).copied().unwrap_or(Vec2::ZERO);
            let b = pts.get((i + 1) % n).copied().unwrap_or(a);
            let seg = (s1 - s0).max(1e-15);
            let t = ((clamped - s0) / seg).clamp(0.0, 1.0);
            return Vec2(a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t);
        }
    }
    pts.first().copied().unwrap_or(Vec2::ZERO)
}

/// Modal GRBL/RS-274 G-code writer with exact distance and bounding-box tracking.
struct GcodeEmitter {
    lines: Vec<String>,
    segments: Vec<CamSegment>,
    pos: [f64; 3],
    rapid_dist: f64,
    cut_dist: f64,
    plunge_dist: f64,
    op_rapid: f64,
    op_cut: f64,
    op_plunge: f64,
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
    has_bounds: bool,
}

impl GcodeEmitter {
    fn new(safe_z: f64) -> Self {
        Self {
            lines: Vec::new(),
            segments: Vec::new(),
            pos: [0.0, 0.0, safe_z],
            rapid_dist: 0.0,
            cut_dist: 0.0,
            plunge_dist: 0.0,
            op_rapid: 0.0,
            op_cut: 0.0,
            op_plunge: 0.0,
            bbox_min: [f64::INFINITY; 3],
            bbox_max: [f64::NEG_INFINITY; 3],
            has_bounds: false,
        }
    }

    fn reset_op_counters(&mut self) {
        self.op_rapid = 0.0;
        self.op_cut = 0.0;
        self.op_plunge = 0.0;
    }

    fn update_bounds(&mut self, p: [f64; 3]) {
        self.has_bounds = true;
        for i in 0..3 {
            self.bbox_min[i] = self.bbox_min[i].min(p[i]);
            self.bbox_max[i] = self.bbox_max[i].max(p[i]);
        }
    }

    fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let dz = b[2] - a[2];
        (dx * dx + dy * dy + dz * dz).sqrt()
    }

    fn comment(&mut self, msg: &str) {
        self.lines.push(format!("({msg})"));
    }

    fn raw(&mut self, line: impl Into<String>) {
        self.lines.push(line.into());
    }

    fn rapid_to(&mut self, to: [f64; 3], op_idx: usize) {
        let d = Self::dist3(self.pos, to);
        if d > 1e-9 {
            let mut cmd = String::from("G0");
            if (to[0] - self.pos[0]).abs() > 1e-6 {
                cmd.push_str(&format!(" X{:.4}", to[0]));
            }
            if (to[1] - self.pos[1]).abs() > 1e-6 {
                cmd.push_str(&format!(" Y{:.4}", to[1]));
            }
            if (to[2] - self.pos[2]).abs() > 1e-6 {
                cmd.push_str(&format!(" Z{:.4}", to[2]));
            }
            if cmd.len() > 2 {
                self.lines.push(cmd);
            }
            self.segments.push(CamSegment {
                kind: CamMoveKind::Rapid,
                from: self.pos,
                to,
                operation_index: op_idx,
            });
            self.rapid_dist += d;
            self.op_rapid += d;
            self.pos = to;
            self.update_bounds(to);
        }
    }

    fn rapid_z(&mut self, z: f64, op_idx: usize) {
        let to = [self.pos[0], self.pos[1], z];
        let d = (z - self.pos[2]).abs();
        if d > 1e-9 {
            self.lines.push(format!("G0 Z{:.4}", z));
            self.segments.push(CamSegment {
                kind: if z > self.pos[2] {
                    CamMoveKind::Retract
                } else {
                    CamMoveKind::Rapid
                },
                from: self.pos,
                to,
                operation_index: op_idx,
            });
            self.rapid_dist += d;
            self.op_rapid += d;
            self.pos = to;
            self.update_bounds(to);
        }
    }

    fn plunge_z(&mut self, z: f64, plunge_rate: f64, kind: CamMoveKind, op_idx: usize) {
        let to = [self.pos[0], self.pos[1], z];
        let d = (z - self.pos[2]).abs();
        if d > 1e-9 {
            self.lines.push(format!("G1 Z{:.4} F{:.1}", z, plunge_rate));
            self.segments.push(CamSegment {
                kind,
                from: self.pos,
                to,
                operation_index: op_idx,
            });
            self.plunge_dist += d;
            self.op_plunge += d;
            self.pos = to;
            self.update_bounds(to);
        }
    }

    fn cut_xy(&mut self, x: f64, y: f64, feed_rate: f64, op_idx: usize, emit_feed: bool) {
        let to = [x, y, self.pos[2]];
        let d = Self::dist3(self.pos, to);
        if d > 1e-9 {
            if emit_feed {
                self.lines
                    .push(format!("G1 X{:.4} Y{:.4} F{:.1}", x, y, feed_rate));
            } else {
                self.lines.push(format!("G1 X{:.4} Y{:.4}", x, y));
            }
            self.segments.push(CamSegment {
                kind: CamMoveKind::Cut,
                from: self.pos,
                to,
                operation_index: op_idx,
            });
            self.cut_dist += d;
            self.op_cut += d;
            self.pos = to;
            self.update_bounds(to);
        }
    }
}

/// Generate deterministic RS-274 / GRBL 2.5D CNC milling G-code, motion segments, machining-time
/// estimates, and zero-gouge audit for a declarative `CamJobSpec`.
pub fn generate_cam_toolpaths(spec: &CamJobSpec) -> CadResult<CamResult> {
    validate_tool(&spec.tool)?;
    if spec.operations.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "operations".to_string(),
            reason: "CAM job must contain at least one operation".to_string(),
        });
    }

    let tool = &spec.tool;
    let tool_radius = 0.5 * tool.tool_diameter;

    let mut em = GcodeEmitter::new(tool.safe_z);
    em.raw("%");
    em.comment(&format!(
        "freecad-rs CNC 2.5D CAM | job={} | tool=D{:.2}mm | stepdown={:.2}mm | stepover={:.2}mm",
        spec.name, tool.tool_diameter, tool.stepdown, tool.stepover
    ));
    em.raw("G90 G21 G17 G54");
    em.raw(format!("M3 S{}", tool.spindle_rpm));
    em.raw(format!("G0 Z{:.4}", tool.safe_z));
    em.update_bounds([0.0, 0.0, tool.safe_z]);

    let mut op_summaries: Vec<CamOperationSummary> = Vec::with_capacity(spec.operations.len());
    let mut total_pass_count = 0usize;
    let mut total_tab_count = 0usize;
    let mut total_drill_holes = 0usize;
    let mut global_max_gouge = 0.0_f64;
    let mut global_zero_gouge = true;

    for (op_idx, op) in spec.operations.iter().enumerate() {
        em.reset_op_counters();
        match op {
            CamOperation::Profile {
                name,
                contour,
                depth,
                side,
                tabs,
                climb_milling,
            } => {
                let ccw = clean_ccw_polygon(contour)?;
                let z_passes = compute_z_passes(tool.top_z, *depth, tool.stepdown)?;
                let final_z = tool.top_z - *depth;

                let offset_ring =
                    match side {
                        ProfileSide::Outside => offset_cam_polygon_ccw(&ccw, -tool_radius)
                            .ok_or_else(|| {
                                CadError::InvalidGeometry(format!(
                                    "failed to compute outside cutter offset for profile `{name}`"
                                ))
                            })?,
                        ProfileSide::Inside => offset_cam_polygon_ccw(&ccw, tool_radius)
                            .ok_or_else(|| {
                                CadError::InvalidGeometry(format!(
                                "tool diameter {:.3}mm is too large for inside profile `{name}`",
                                tool.tool_diameter
                            ))
                            })?,
                        ProfileSide::OnLine => ccw.clone(),
                    };

                let (max_gouge, gouge_ok) = match side {
                    ProfileSide::Outside => {
                        measure_loop_gouge(&offset_ring, &ccw, tool_radius, false)
                    }
                    ProfileSide::Inside => {
                        measure_loop_gouge(&offset_ring, &ccw, tool_radius, true)
                    }
                    ProfileSide::OnLine => (0.0, true),
                };

                // Milling direction: for Outside climb milling on standard CW spindle, tool travels CW;
                // for Inside climb milling, tool travels CCW.
                let mut ordered = offset_ring;
                let want_cw = match side {
                    ProfileSide::Outside => *climb_milling,
                    ProfileSide::Inside => !*climb_milling,
                    ProfileSide::OnLine => false,
                };
                if want_cw {
                    ordered.reverse();
                }

                // Validate optional holding tabs
                let perim = loop_perimeter(&ordered);
                let mut tab_intervals: Vec<(f64, f64)> = Vec::new();
                let mut tab_top_z = final_z;
                let mut tab_count = 0usize;
                if let Some(t) = tabs {
                    if t.count == 0 {
                        return Err(CadError::InvalidParameter {
                            name: "tabs.count".to_string(),
                            reason: "tab count must be >= 1 when tabs are specified".to_string(),
                        });
                    }
                    validate_pos("tabs.width", t.width)?;
                    validate_pos("tabs.height", t.height)?;
                    if (t.count as f64) * t.width >= perim * 0.9 {
                        return Err(CadError::InvalidParameter {
                            name: "tabs".to_string(),
                            reason: "total holding tab width exceeds 90% of profile perimeter"
                                .to_string(),
                        });
                    }
                    tab_count = t.count;
                    tab_top_z = (final_z + t.height).min(tool.top_z);
                    let spacing = perim / (t.count as f64);
                    let half_w = 0.5 * t.width;
                    for k in 0..t.count {
                        let center = (k as f64 + 0.5) * spacing;
                        tab_intervals
                            .push(((center - half_w).max(0.0), (center + half_w).min(perim)));
                    }
                }

                // Precompute cumulative arc lengths along ordered closed ring
                let n = ordered.len();
                let mut cum_s = Vec::with_capacity(n + 1);
                cum_s.push(0.0);
                for i in 0..n {
                    let a = ordered.get(i).copied().unwrap_or(Vec2::ZERO);
                    let b = ordered.get((i + 1) % n).copied().unwrap_or(a);
                    let prev = cum_s.last().copied().unwrap_or(0.0);
                    cum_s.push(prev + b.sub(a).norm());
                }

                em.comment(&format!(
                    "OP {}: PROFILE {} side={:?} depth={:.3}mm passes={} tabs={}",
                    op_idx + 1,
                    name,
                    side,
                    depth,
                    z_passes.len(),
                    tab_count
                ));

                let start_pt = ordered.first().copied().unwrap_or(Vec2::ZERO);
                em.rapid_z(tool.safe_z, op_idx);
                em.rapid_to([start_pt.0, start_pt.1, tool.safe_z], op_idx);
                em.rapid_z(tool.retract_z, op_idx);

                for (p_idx, &z) in z_passes.iter().enumerate() {
                    em.comment(&format!("Pass {}/{} Z={:.4}", p_idx + 1, z_passes.len(), z));
                    let need_tabs = !tab_intervals.is_empty() && z < tab_top_z - 1e-9;
                    em.plunge_z(z, tool.plunge_rate, CamMoveKind::Plunge, op_idx);

                    if !need_tabs {
                        let mut first_cut = true;
                        for i in 1..=n {
                            let pt = ordered.get(i % n).copied().unwrap_or(start_pt);
                            em.cut_xy(pt.0, pt.1, tool.feed_rate, op_idx, first_cut);
                            first_cut = false;
                        }
                    } else {
                        // Collect all arc-length breakpoints: ring vertices + tab start/end
                        let mut events: Vec<f64> = cum_s.clone();
                        for &(ts, te) in &tab_intervals {
                            events.push(ts);
                            events.push(te);
                        }
                        events.sort_by(|a, b| a.total_cmp(b));
                        let mut unique_events: Vec<f64> = Vec::with_capacity(events.len());
                        for s in events {
                            if unique_events
                                .last()
                                .map(|prev| (s - *prev).abs() > 1e-7)
                                .unwrap_or(true)
                            {
                                unique_events.push(s);
                            }
                        }

                        let mut in_tab = false;
                        let mut need_feed = true;
                        for w in unique_events.windows(2) {
                            let s0 = w.first().copied().unwrap_or(0.0);
                            let s1 = w.get(1).copied().unwrap_or(s0);
                            if s1 - s0 <= 1e-7 {
                                continue;
                            }
                            let mid = 0.5 * (s0 + s1);
                            let seg_is_tab =
                                tab_intervals.iter().any(|&(a, b)| mid >= a && mid <= b);
                            if seg_is_tab && !in_tab {
                                em.plunge_z(
                                    tab_top_z,
                                    tool.plunge_rate,
                                    CamMoveKind::TabLift,
                                    op_idx,
                                );
                                in_tab = true;
                                need_feed = true;
                            } else if !seg_is_tab && in_tab {
                                em.plunge_z(z, tool.plunge_rate, CamMoveKind::Plunge, op_idx);
                                in_tab = false;
                                need_feed = true;
                            }
                            let target = sample_closed_loop_at_s(&ordered, &cum_s, s1);
                            em.cut_xy(target.0, target.1, tool.feed_rate, op_idx, need_feed);
                            need_feed = false;
                        }
                        if in_tab {
                            em.plunge_z(z, tool.plunge_rate, CamMoveKind::Plunge, op_idx);
                        }
                    }
                }
                em.rapid_z(tool.safe_z, op_idx);

                total_pass_count += z_passes.len();
                total_tab_count += tab_count;
                global_max_gouge = global_max_gouge.max(max_gouge);
                global_zero_gouge = global_zero_gouge && gouge_ok;

                op_summaries.push(CamOperationSummary {
                    name: name.clone(),
                    op_type: "profile".to_string(),
                    z_passes: z_passes.len(),
                    xy_passes_per_z: 1,
                    tab_count,
                    drill_holes: 0,
                    rapid_distance_mm: em.op_rapid,
                    cutting_distance_mm: em.op_cut,
                    plunge_distance_mm: em.op_plunge,
                    max_gouge_mm: max_gouge,
                    zero_gouge_verified: gouge_ok,
                });
            }

            CamOperation::Pocket {
                name,
                boundary,
                depth,
                stepover,
                finish_allowance,
            } => {
                let ccw = clean_ccw_polygon(boundary)?;
                if !finish_allowance.is_finite() || *finish_allowance < 0.0 {
                    return Err(CadError::InvalidParameter {
                        name: "finish_allowance".to_string(),
                        reason: "must be finite and >= 0".to_string(),
                    });
                }
                let step = stepover.unwrap_or(tool.stepover);
                validate_pos("pocket.stepover", step)?;
                if step > tool.tool_diameter + 1e-9 {
                    return Err(CadError::InvalidParameter {
                        name: "pocket.stepover".to_string(),
                        reason: "pocket stepover cannot exceed tool_diameter".to_string(),
                    });
                }

                let z_passes = compute_z_passes(tool.top_z, *depth, tool.stepdown)?;

                // Generate concentric inward offset loops starting at tool_radius + finish_allowance
                let mut rings: Vec<Vec<Vec2>> = Vec::new();
                let mut max_gouge = 0.0_f64;
                let mut all_clean = true;

                let first_inset = tool_radius + *finish_allowance;
                for ring_idx in 0..MAX_CAM_POCKET_RINGS {
                    let inset = first_inset + (ring_idx as f64) * step;
                    let Some(ring) = offset_cam_polygon_ccw(&ccw, inset) else {
                        break;
                    };
                    let (g, clean) = measure_loop_gouge(&ring, &ccw, tool_radius, true);
                    if !clean {
                        if ring_idx == 0 {
                            all_clean = false;
                            max_gouge = max_gouge.max(g);
                        }
                        break;
                    }
                    max_gouge = max_gouge.max(g);
                    rings.push(ring);
                }

                if rings.is_empty() {
                    return Err(CadError::InvalidGeometry(format!(
                        "tool diameter {:.3}mm is too large to fit inside pocket `{name}`",
                        tool.tool_diameter
                    )));
                }

                // Clear from innermost ring outward (conventional/climb spiral-out order)
                rings.reverse();

                em.comment(&format!(
                    "OP {}: POCKET {} depth={:.3}mm z_passes={} rings={} stepover={:.3}mm",
                    op_idx + 1,
                    name,
                    depth,
                    z_passes.len(),
                    rings.len(),
                    step
                ));

                em.rapid_z(tool.safe_z, op_idx);
                for (p_idx, &z) in z_passes.iter().enumerate() {
                    em.comment(&format!(
                        "Pocket Z-pass {}/{} Z={:.4}",
                        p_idx + 1,
                        z_passes.len(),
                        z
                    ));
                    for (r_idx, ring) in rings.iter().enumerate() {
                        let start_pt = ring.first().copied().unwrap_or(Vec2::ZERO);
                        if r_idx == 0 {
                            em.rapid_z(tool.safe_z, op_idx);
                            em.rapid_to([start_pt.0, start_pt.1, tool.safe_z], op_idx);
                            em.rapid_z(tool.retract_z, op_idx);
                            em.plunge_z(z, tool.plunge_rate, CamMoveKind::Plunge, op_idx);
                        } else {
                            // Step over horizontally at cutting Z inside already-cleared pocket
                            em.cut_xy(start_pt.0, start_pt.1, tool.feed_rate, op_idx, true);
                        }
                        let m = ring.len();
                        let mut first_cut = true;
                        for i in 1..=m {
                            let pt = ring.get(i % m).copied().unwrap_or(start_pt);
                            em.cut_xy(pt.0, pt.1, tool.feed_rate, op_idx, first_cut);
                            first_cut = false;
                        }
                    }
                    em.rapid_z(tool.retract_z, op_idx);
                }
                em.rapid_z(tool.safe_z, op_idx);

                let passes_total = z_passes.len() * rings.len();
                total_pass_count += passes_total;
                global_max_gouge = global_max_gouge.max(max_gouge);
                global_zero_gouge = global_zero_gouge && all_clean;

                op_summaries.push(CamOperationSummary {
                    name: name.clone(),
                    op_type: "pocket".to_string(),
                    z_passes: z_passes.len(),
                    xy_passes_per_z: rings.len(),
                    tab_count: 0,
                    drill_holes: 0,
                    rapid_distance_mm: em.op_rapid,
                    cutting_distance_mm: em.op_cut,
                    plunge_distance_mm: em.op_plunge,
                    max_gouge_mm: max_gouge,
                    zero_gouge_verified: all_clean,
                });
            }

            CamOperation::Drill {
                name,
                holes,
                depth,
                peck_depth,
                retract_z,
            } => {
                validate_pos("drill.depth", *depth)?;
                if holes.is_empty() {
                    return Err(CadError::InvalidParameter {
                        name: "drill.holes".to_string(),
                        reason: "drill operation requires at least one hole coordinate".to_string(),
                    });
                }
                let r_plane = retract_z.unwrap_or(tool.retract_z);
                if !r_plane.is_finite() || r_plane <= tool.top_z {
                    return Err(CadError::InvalidParameter {
                        name: "drill.retract_z".to_string(),
                        reason: "drill retract_z must be finite and above top_z".to_string(),
                    });
                }
                let peck_q = match peck_depth {
                    Some(q) => {
                        validate_pos("drill.peck_depth", *q)?;
                        if *q < *depth - 1e-9 {
                            Some(*q)
                        } else {
                            None
                        }
                    }
                    None => None,
                };
                let target_z = tool.top_z - *depth;

                em.comment(&format!(
                    "OP {}: DRILL {} holes={} depth={:.3}mm cycle={}",
                    op_idx + 1,
                    name,
                    holes.len(),
                    depth,
                    if peck_q.is_some() { "G83" } else { "G81" }
                ));
                em.rapid_z(tool.safe_z, op_idx);

                for (h_idx, &[hx, hy]) in holes.iter().enumerate() {
                    if !hx.is_finite() || !hy.is_finite() {
                        return Err(CadError::InvalidParameter {
                            name: "drill.holes".to_string(),
                            reason: "hole coordinates must be finite".to_string(),
                        });
                    }
                    // Rapid XY at safe_z to hole center
                    em.rapid_to([hx, hy, tool.safe_z], op_idx);

                    // Emit canned cycle line (first hole sets modal G81/G83, subsequent holes emit XY)
                    if h_idx == 0 {
                        if let Some(q) = peck_q {
                            em.raw(format!(
                                "G83 X{:.4} Y{:.4} Z{:.4} R{:.4} Q{:.4} F{:.1}",
                                hx, hy, target_z, r_plane, q, tool.plunge_rate
                            ));
                        } else {
                            em.raw(format!(
                                "G81 X{:.4} Y{:.4} Z{:.4} R{:.4} F{:.1}",
                                hx, hy, target_z, r_plane, tool.plunge_rate
                            ));
                        }
                    } else {
                        em.raw(format!("X{:.4} Y{:.4}", hx, hy));
                    }

                    // Track exact physical rapid/plunge travel inside the canned cycle
                    let mut cur_z = tool.safe_z;
                    let rapid_to_r = (cur_z - r_plane).abs();
                    em.rapid_dist += rapid_to_r;
                    em.op_rapid += rapid_to_r;
                    cur_z = r_plane;

                    if let Some(q) = peck_q {
                        let pecks = (*depth / q).ceil().max(1.0) as usize;
                        let mut prev_depth = 0.0_f64;
                        for p in 1..=pecks {
                            let next_depth = (p as f64 * q).min(*depth);
                            let rapid_down = prev_depth;
                            let cut_down = (r_plane - tool.top_z) + next_depth - prev_depth;
                            let retract_up = (r_plane - tool.top_z) + next_depth;
                            em.rapid_dist += rapid_down + retract_up;
                            em.op_rapid += rapid_down + retract_up;
                            em.plunge_dist += cut_down;
                            em.op_plunge += cut_down;
                            prev_depth = next_depth;
                        }
                    } else {
                        let plunge_len = (r_plane - target_z).abs();
                        em.plunge_dist += plunge_len;
                        em.op_plunge += plunge_len;
                        em.rapid_dist += plunge_len;
                        em.op_rapid += plunge_len;
                    }

                    // Record vertical drill cycle segment for SVG preview and bounds
                    em.segments.push(CamSegment {
                        kind: CamMoveKind::DrillCycle,
                        from: [hx, hy, cur_z],
                        to: [hx, hy, target_z],
                        operation_index: op_idx,
                    });
                    em.update_bounds([hx, hy, target_z]);
                    em.update_bounds([hx, hy, r_plane]);

                    // Return to safe_z between holes
                    let back_safe = (tool.safe_z - r_plane).abs();
                    em.rapid_dist += back_safe;
                    em.op_rapid += back_safe;
                    em.pos = [hx, hy, tool.safe_z];
                }
                em.raw("G80");
                em.rapid_z(tool.safe_z, op_idx);

                let z_passes = peck_q
                    .map(|q| (*depth / q).ceil().max(1.0) as usize)
                    .unwrap_or(1);
                total_pass_count += holes.len() * z_passes;
                total_drill_holes += holes.len();

                op_summaries.push(CamOperationSummary {
                    name: name.clone(),
                    op_type: if peck_q.is_some() {
                        "peck_drill".to_string()
                    } else {
                        "drill".to_string()
                    },
                    z_passes,
                    xy_passes_per_z: holes.len(),
                    tab_count: 0,
                    drill_holes: holes.len(),
                    rapid_distance_mm: em.op_rapid,
                    cutting_distance_mm: em.op_cut,
                    plunge_distance_mm: em.op_plunge,
                    max_gouge_mm: 0.0,
                    zero_gouge_verified: true,
                });
            }
        }
    }

    // Standard deterministic GRBL/RS-274 footer
    em.rapid_z(tool.safe_z, spec.operations.len().saturating_sub(1));
    em.raw("M5");
    em.rapid_to(
        [0.0, 0.0, tool.safe_z],
        spec.operations.len().saturating_sub(1),
    );
    em.raw("M2");
    em.raw("%");

    let rapid_time_s = em.rapid_dist / (tool.rapid_rate / 60.0);
    let cut_time_s = em.cut_dist / (tool.feed_rate / 60.0);
    let plunge_time_s = em.plunge_dist / (tool.plunge_rate / 60.0);
    let estimated_time_s = rapid_time_s + cut_time_s + plunge_time_s;

    let (bbox_min, bbox_max) = if em.has_bounds {
        (em.bbox_min, em.bbox_max)
    } else {
        ([0.0; 3], [0.0; 3])
    };

    Ok(CamResult {
        job_name: spec.name.clone(),
        gcode: em.lines.join("\n") + "\n",
        segments: em.segments,
        operations: op_summaries,
        total_rapid_distance_mm: em.rapid_dist,
        total_cutting_distance_mm: em.cut_dist,
        total_plunge_distance_mm: em.plunge_dist,
        estimated_time_s,
        total_pass_count,
        total_tab_count,
        total_drill_holes,
        max_gouge_mm: global_max_gouge,
        zero_gouge_verified: global_zero_gouge,
        bbox_min,
        bbox_max,
    })
}

/// Automatically derive a 2.5D CNC `CamJobSpec` from a 3D solid `TriangleMesh` by slicing at
/// `slice_z` (defaults to mid-height): circular small holes become `Drill` cycles, larger inner
/// cutouts become `Pocket` / inside `Profile` ops, and outer silhouettes become outside `Profile`
/// cuts with optional holding tabs.
pub fn cam_job_from_mesh(
    mesh: &TriangleMesh,
    name: impl Into<String>,
    tool: CamToolParams,
    slice_z: Option<f64>,
    cut_depth: Option<f64>,
    tabs: Option<HoldingTabs>,
) -> CadResult<CamJobSpec> {
    validate_tool(&tool)?;
    let metrics = analyze_mesh(mesh);
    if metrics.triangle_count == 0 {
        return Err(CadError::InvalidGeometry(
            "cannot derive CAM job from empty mesh".to_string(),
        ));
    }
    let z_min = metrics.bbox_min[2];
    let z_max = metrics.bbox_max[2];
    let thickness = z_max - z_min;
    if thickness <= 1e-6 {
        return Err(CadError::InvalidGeometry(
            "mesh has zero Z thickness for 2.5D CAM extraction".to_string(),
        ));
    }
    let z_sample = slice_z.unwrap_or(0.5 * (z_min + z_max));
    let depth = cut_depth.unwrap_or(thickness);
    validate_pos("cut_depth", depth)?;

    let contours = extract_z_slice_loops(&mesh.vertices, &mesh.triangles, z_sample);
    if contours.is_empty() {
        return Err(CadError::InvalidGeometry(format!(
            "no 2D contours found in mesh at slice z={z_sample:.4}"
        )));
    }

    let mut drill_holes: Vec<[f64; 2]> = Vec::new();
    let mut pockets: Vec<CamOperation> = Vec::new();
    let mut profiles: Vec<CamOperation> = Vec::new();

    for (idx, c) in contours.iter().enumerate() {
        let pts: Vec<[f64; 2]> = c.points.iter().map(|p| [p.0, p.1]).collect();
        if c.is_hole {
            // Compute centroid and radial deviation to detect circular drill holes
            let n = c.points.len().max(1) as f64;
            let cx = c.points.iter().map(|p| p.0).sum::<f64>() / n;
            let cy = c.points.iter().map(|p| p.1).sum::<f64>() / n;
            let mut r_min = f64::INFINITY;
            let mut r_max = 0.0_f64;
            let mut r_sum = 0.0_f64;
            for p in &c.points {
                let r = ((p.0 - cx).powi(2) + (p.1 - cy).powi(2)).sqrt();
                r_min = r_min.min(r);
                r_max = r_max.max(r);
                r_sum += r;
            }
            let r_avg = r_sum / n;
            let circular = r_max > 1e-6 && (r_max - r_min) / r_max < 0.12;
            if circular && 2.0 * r_avg <= tool.tool_diameter * 1.25 {
                drill_holes.push([cx, cy]);
            } else if 2.0 * r_min > tool.tool_diameter * 1.05 {
                pockets.push(CamOperation::Pocket {
                    name: format!("pocket_{idx}"),
                    boundary: pts,
                    depth,
                    stepover: None,
                    finish_allowance: 0.0,
                });
            } else {
                drill_holes.push([cx, cy]);
            }
        } else {
            profiles.push(CamOperation::Profile {
                name: format!("outer_profile_{idx}"),
                contour: pts,
                depth,
                side: ProfileSide::Outside,
                tabs: tabs.clone(),
                climb_milling: true,
            });
        }
    }

    let mut operations = Vec::new();
    if !drill_holes.is_empty() {
        let peck = if depth > tool.stepdown {
            Some(tool.stepdown)
        } else {
            None
        };
        operations.push(CamOperation::Drill {
            name: "auto_drill_holes".to_string(),
            holes: drill_holes,
            depth,
            peck_depth: peck,
            retract_z: None,
        });
    }
    operations.extend(pockets);
    operations.extend(profiles);

    Ok(CamJobSpec {
        name: name.into(),
        tool,
        operations,
    })
}

/// Export a clean deterministic 2D SVG toolpath preview showing part contours/pockets,
/// rapid traverses (red dashed), cutting passes (blue solid), holding-tab lifts (green),
/// and drill centers (purple crosshairs).
pub fn export_cam_svg(spec: &CamJobSpec, result: &CamResult) -> CadResult<String> {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;

    let mut include_xy = |x: f64, y: f64| {
        if x.is_finite() && y.is_finite() {
            min_x = min_x.min(x);
            min_y = min_y.min(y);
            max_x = max_x.max(x);
            max_y = max_y.max(y);
        }
    };

    for op in &spec.operations {
        match op {
            CamOperation::Profile { contour, .. } => {
                for &[x, y] in contour {
                    include_xy(x, y);
                }
            }
            CamOperation::Pocket { boundary, .. } => {
                for &[x, y] in boundary {
                    include_xy(x, y);
                }
            }
            CamOperation::Drill { holes, .. } => {
                let r = 0.5 * spec.tool.tool_diameter;
                for &[x, y] in holes {
                    include_xy(x - r, y - r);
                    include_xy(x + r, y + r);
                }
            }
        }
    }
    for seg in &result.segments {
        include_xy(seg.from[0], seg.from[1]);
        include_xy(seg.to[0], seg.to[1]);
    }

    if !min_x.is_finite() || !min_y.is_finite() {
        return Err(CadError::InvalidGeometry(
            "cannot export SVG for empty CAM toolpath".to_string(),
        ));
    }

    let span_x = (max_x - min_x).max(1.0);
    let span_y = (max_y - min_y).max(1.0);
    let width = 860.0_f64;
    let height = 640.0_f64;
    let margin = 65.0_f64;
    let header_h = 44.0_f64;
    let usable_w = width - 2.0 * margin;
    let usable_h = height - 2.0 * margin - header_h;
    let scale = (usable_w / span_x).min(usable_h / span_y);
    let ox = margin + 0.5 * (usable_w - span_x * scale);
    let oy = margin + header_h + 0.5 * (usable_h - span_y * scale);

    let map_pt = |x: f64, y: f64| -> (f64, f64) {
        let sx = ox + (x - min_x) * scale;
        let sy = height - (oy - header_h) - (y - min_y) * scale;
        (sx, sy)
    };

    let mut svg = String::new();
    svg.push_str(&format!(
        r##"<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="{width:.0}" height="{height:.0}" viewBox="0 0 {width:.0} {height:.0}">
  <rect x="0" y="0" width="{width:.0}" height="{height:.0}" fill="#fcfcfd"/>
  <text x="20" y="28" font-family="monospace" font-size="14" font-weight="bold" fill="#1e293b">freecad-rs CNC 2.5D CAM: {} | D{:.2}mm | Cut {:.1}mm | Rapid {:.1}mm | Est {:.1}s | Gouge {:.4}mm</text>
"##,
        spec.name,
        spec.tool.tool_diameter,
        result.total_cutting_distance_mm,
        result.total_rapid_distance_mm,
        result.estimated_time_s,
        result.max_gouge_mm
    ));

    // Geometry contours / pockets
    svg.push_str("  <g id=\"geometry\" fill=\"#e2e8f0\" fill-opacity=\"0.45\" stroke=\"#0f172a\" stroke-width=\"1.6\">\n");
    for op in &spec.operations {
        let pts = match op {
            CamOperation::Profile { contour, .. } => Some(contour.as_slice()),
            CamOperation::Pocket { boundary, .. } => Some(boundary.as_slice()),
            CamOperation::Drill { .. } => None,
        };
        if let Some(poly) = pts {
            let mut d = String::new();
            for (i, &[x, y]) in poly.iter().enumerate() {
                let (sx, sy) = map_pt(x, y);
                if i == 0 {
                    d.push_str(&format!("M{sx:.2},{sy:.2}"));
                } else {
                    d.push_str(&format!(" L{sx:.2},{sy:.2}"));
                }
            }
            d.push_str(" Z");
            svg.push_str(&format!("    <path d=\"{d}\"/>\n"));
        }
    }
    svg.push_str("  </g>\n");

    // Rapid moves
    svg.push_str("  <g id=\"rapids\" fill=\"none\" stroke=\"#ef4444\" stroke-width=\"0.9\" stroke-dasharray=\"5,4\" stroke-opacity=\"0.75\">\n");
    for seg in &result.segments {
        if matches!(seg.kind, CamMoveKind::Rapid) {
            let (x0, y0) = map_pt(seg.from[0], seg.from[1]);
            let (x1, y1) = map_pt(seg.to[0], seg.to[1]);
            if (x1 - x0).hypot(y1 - y0) > 0.1 {
                svg.push_str(&format!(
                    "    <line x1=\"{x0:.2}\" y1=\"{y0:.2}\" x2=\"{x1:.2}\" y2=\"{y1:.2}\"/>\n"
                ));
            }
        }
    }
    svg.push_str("  </g>\n");

    // Cutting moves
    svg.push_str("  <g id=\"cuts\" fill=\"none\" stroke=\"#0284c7\" stroke-width=\"1.4\">\n");
    for seg in &result.segments {
        if matches!(seg.kind, CamMoveKind::Cut) {
            let (x0, y0) = map_pt(seg.from[0], seg.from[1]);
            let (x1, y1) = map_pt(seg.to[0], seg.to[1]);
            if (x1 - x0).hypot(y1 - y0) > 0.05 {
                svg.push_str(&format!(
                    "    <line x1=\"{x0:.2}\" y1=\"{y0:.2}\" x2=\"{x1:.2}\" y2=\"{y1:.2}\"/>\n"
                ));
            }
        }
    }
    svg.push_str("  </g>\n");

    // Holding tab lift markers
    svg.push_str("  <g id=\"tabs\" fill=\"#16a34a\" stroke=\"#14532d\" stroke-width=\"1.0\">\n");
    for seg in &result.segments {
        if matches!(seg.kind, CamMoveKind::TabLift) {
            let (sx, sy) = map_pt(seg.from[0], seg.from[1]);
            svg.push_str(&format!(
                "    <circle cx=\"{sx:.2}\" cy=\"{sy:.2}\" r=\"4.0\"/>\n"
            ));
        }
    }
    svg.push_str("  </g>\n");

    // Drill cycles
    svg.push_str("  <g id=\"drills\" fill=\"none\" stroke=\"#7c3aed\" stroke-width=\"1.4\">\n");
    let r_px = (0.5 * spec.tool.tool_diameter * scale).max(3.5);
    for op in &spec.operations {
        if let CamOperation::Drill { holes, .. } = op {
            for &[hx, hy] in holes {
                let (sx, sy) = map_pt(hx, hy);
                svg.push_str(&format!(
                    "    <circle cx=\"{sx:.2}\" cy=\"{sy:.2}\" r=\"{r_px:.2}\"/>\n"
                ));
                svg.push_str(&format!(
                    "    <line x1=\"{:.2}\" y1=\"{sy:.2}\" x2=\"{:.2}\" y2=\"{sy:.2}\"/>\n",
                    sx - r_px - 3.0,
                    sx + r_px + 3.0
                ));
                svg.push_str(&format!(
                    "    <line x1=\"{sx:.2}\" y1=\"{:.2}\" x2=\"{sx:.2}\" y2=\"{:.2}\"/>\n",
                    sy - r_px - 3.0,
                    sy + r_px + 3.0
                ));
            }
        }
    }
    svg.push_str("  </g>\n");

    // Legend
    svg.push_str(
        r##"  <g id="legend" font-family="monospace" font-size="11" fill="#334155">
    <line x1="20" y1="620" x2="45" y2="620" stroke="#0f172a" stroke-width="2"/>
    <text x="50" y="624">Part/Pocket</text>
    <line x1="150" y1="620" x2="175" y2="620" stroke="#0284c7" stroke-width="2"/>
    <text x="180" y="624">Cut (G1)</text>
    <line x1="260" y1="620" x2="285" y2="620" stroke="#ef4444" stroke-width="1.5" stroke-dasharray="4,3"/>
    <text x="290" y="624">Rapid (G0)</text>
    <circle cx="385" cy="620" r="4" fill="#16a34a"/>
    <text x="395" y="624">Holding Tab</text>
    <circle cx="495" cy="620" r="4" fill="none" stroke="#7c3aed" stroke-width="1.5"/>
    <text x="505" y="624">Drill (G81/G83)</text>
  </g>
</svg>
"##,
    );

    Ok(svg)
}

// ============================================================================
// Parametric Disk Cam & Follower Motion-Law Synthesizer
// ============================================================================

/// Maximum motion segments permitted in a single 360-degree disk cam cycle (DoS guard).
pub const MAX_CAM_SEGMENTS: usize = 64;
/// Maximum angular discretization samples permitted for disk cam synthesis (DoS guard).
pub const MAX_CAM_SAMPLES: usize = 36_000;
/// Standard textbook pressure-angle limit (degrees) for translating roller followers.
pub const DEFAULT_MAX_PRESSURE_ANGLE_DEG: f64 = 30.0;

fn default_cam_rpm() -> f64 {
    60.0
}

fn default_cam_samples() -> usize {
    360
}

fn default_max_pressure_angle_deg() -> f64 {
    DEFAULT_MAX_PRESSURE_ANGLE_DEG
}

fn validate_cam_finite(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: "must be finite".to_string(),
        });
    }
    Ok(())
}

fn validate_cam_positive(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() || v <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    Ok(())
}

fn validate_cam_non_negative(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() || v < 0.0 {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: "must be finite and >= 0".to_string(),
        });
    }
    Ok(())
}

/// Standard cam-follower rise/return/dwell kinematic motion laws.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum CamMotionLaw {
    /// Constant displacement dwell (`s' = s'' = s''' = 0`).
    Dwell,
    /// Simple Harmonic Motion (`f(u) = (1 - cos(pi*u))/2`): continuous `s, v`, discontinuous `a` (impulse jerk at dwell transitions).
    SimpleHarmonic,
    /// Cycloidal Motion (`f(u) = u - sin(2*pi*u)/(2*pi)`): continuous `s, v, a` and finite jerk everywhere.
    Cycloidal,
    /// 3-4-5 Polynomial (`f(u) = 10u^3 - 15u^4 + 6u^5`): continuous `s, v, a` (`C^2`) and finite jerk everywhere.
    Polynomial345,
    /// 4-5-6-7 Polynomial (`f(u) = 35u^4 - 84u^5 + 70u^6 - 20u^7`): continuous `s, v, a, j` (`C^3`, zero jerk at dwell boundaries).
    Polynomial4567,
}

/// Translating follower contact geometry for disk cam synthesis.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum CamFollowerKind {
    /// Translating roller follower (`roller_radius_mm == 0.0` reduces to a knife-edge follower).
    Roller {
        /// Roller radius `R_r` in mm (`>= 0.0`).
        roller_radius_mm: f64,
        /// Horizontal eccentricity/offset `e` in mm (`|e| < R_b + R_r`; positive reduces rise pressure angle for CCW rotation).
        #[serde(default)]
        offset_mm: f64,
    },
    /// Translating flat-faced follower (zero pressure angle; convexity requires `R_b + s + s'' > 0`).
    FlatFaced,
}

impl Default for CamFollowerKind {
    fn default() -> Self {
        Self::Roller {
            roller_radius_mm: 8.0,
            offset_mm: 0.0,
        }
    }
}

/// Single angular segment in a closed 360-degree disk cam motion program.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CamMotionSegment {
    pub law: CamMotionLaw,
    /// Cam rotation angular span `beta` in degrees (`> 0.0`; sum across all segments must equal `360.0`).
    pub span_deg: f64,
    /// Follower displacement at start of segment (`mm`, `>= 0.0`).
    pub start_lift_mm: f64,
    /// Follower displacement at end of segment (`mm`, `>= 0.0`).
    pub end_lift_mm: f64,
}

/// Complete parametric disk cam & follower synthesis specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DiskCamSpec {
    pub name: String,
    /// Base circle radius `R_b` in mm (`> 0.0`).
    pub base_circle_radius_mm: f64,
    /// Axial extrusion thickness of the 3D cam disk in mm (`> 0.0`).
    pub thickness_mm: f64,
    /// Optional central shaft bore diameter in mm (`0.0` = solid disk `Euler = 2`, `> 0.0` = bored `Euler = 0`).
    #[serde(default)]
    pub bore_diameter_mm: f64,
    /// Constant cam rotational speed in RPM (default `60.0`, i.e., `omega = 2*pi rad/s`).
    #[serde(default = "default_cam_rpm")]
    pub rpm: f64,
    /// Translating follower configuration (roller with optional offset, or flat-faced).
    #[serde(default)]
    pub follower: CamFollowerKind,
    /// Ordered sequence of rise/dwell/return/dwell segments summing to `360.0` degrees.
    pub segments: Vec<CamMotionSegment>,
    /// Number of uniform angular profile samples around 360 degrees (default `360`, range `36..=36000`).
    #[serde(default = "default_cam_samples")]
    pub samples: usize,
    /// Allowable maximum absolute pressure angle threshold in degrees (default `30.0`).
    #[serde(default = "default_max_pressure_angle_deg")]
    pub max_allowable_pressure_angle_deg: f64,
    /// Whether to construct the watertight 3D extruded cam mesh (default `true`).
    #[serde(default = "default_true")]
    pub build_3d: bool,
}

impl DiskCamSpec {
    /// Construct a standard 4-segment Rise -> High-Dwell -> Return -> Low-Dwell disk cam.
    #[allow(clippy::too_many_arguments)]
    pub fn rise_dwell_return_dwell(
        name: impl Into<String>,
        law: CamMotionLaw,
        base_circle_radius_mm: f64,
        lift_mm: f64,
        rise_deg: f64,
        high_dwell_deg: f64,
        return_deg: f64,
        low_dwell_deg: f64,
        thickness_mm: f64,
        bore_diameter_mm: f64,
        rpm: f64,
        follower: CamFollowerKind,
        samples: usize,
    ) -> Self {
        let mut segments = Vec::with_capacity(4);
        if rise_deg > 0.0 {
            segments.push(CamMotionSegment {
                law,
                span_deg: rise_deg,
                start_lift_mm: 0.0,
                end_lift_mm: lift_mm,
            });
        }
        if high_dwell_deg > 0.0 {
            segments.push(CamMotionSegment {
                law: CamMotionLaw::Dwell,
                span_deg: high_dwell_deg,
                start_lift_mm: lift_mm,
                end_lift_mm: lift_mm,
            });
        }
        if return_deg > 0.0 {
            segments.push(CamMotionSegment {
                law,
                span_deg: return_deg,
                start_lift_mm: lift_mm,
                end_lift_mm: 0.0,
            });
        }
        if low_dwell_deg > 0.0 {
            segments.push(CamMotionSegment {
                law: CamMotionLaw::Dwell,
                span_deg: low_dwell_deg,
                start_lift_mm: 0.0,
                end_lift_mm: 0.0,
            });
        }
        Self {
            name: name.into(),
            base_circle_radius_mm,
            thickness_mm,
            bore_diameter_mm,
            rpm,
            follower,
            segments,
            samples,
            max_allowable_pressure_angle_deg: DEFAULT_MAX_PRESSURE_ANGLE_DEG,
            build_3d: true,
        }
    }
}

/// Instantaneous kinematic & geometric sample evaluated at a specific cam angle `theta`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CamKinematicSample {
    pub theta_deg: f64,
    pub theta_rad: f64,
    pub segment_index: usize,
    /// Follower lift `s(theta)` in mm.
    pub displacement_mm: f64,
    /// Geometric first derivative `ds/dtheta` in mm/rad.
    pub ds_dtheta_mm_rad: f64,
    /// Geometric second derivative `d2s/dtheta2` in mm/rad^2.
    pub d2s_dtheta2_mm_rad2: f64,
    /// Geometric third derivative `d3s/dtheta3` in mm/rad^3.
    pub d3s_dtheta3_mm_rad3: f64,
    /// Follower velocity `v = omega * s'` in mm/s.
    pub velocity_mm_s: f64,
    /// Follower acceleration `a = omega^2 * s''` in mm/s^2.
    pub acceleration_mm_s2: f64,
    /// Follower jerk `j = omega^3 * s'''` in mm/s^3.
    pub jerk_mm_s3: f64,
    /// Signed pressure angle `alpha(theta)` in degrees.
    pub pressure_angle_deg: f64,
    /// Signed convex curvature `kappa_pitch` in 1/mm (positive = convex outward, negative = concave).
    pub pitch_curvature_inv_mm: f64,
    /// Signed radius of curvature `1 / kappa_pitch` in mm (`None` at exact inflection `kappa == 0`).
    pub pitch_radius_of_curvature_mm: Option<f64>,
    /// Follower roller-center pitch curve point `[x, y]` in cam-fixed frame (mm).
    pub pitch_point: [f64; 2],
    /// Actual physical cam contact surface point `[x, y]` in cam-fixed frame (mm).
    pub cam_point: [f64; 2],
}

/// Continuity residual across a single segment transition boundary.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CamBoundaryContinuity {
    pub boundary_deg: f64,
    pub from_segment: usize,
    pub to_segment: usize,
    pub displacement_jump_mm: f64,
    pub velocity_jump_mm_rad: f64,
    pub acceleration_jump_mm_rad2: f64,
    pub jerk_jump_mm_rad3: f64,
}

/// Complete kinematic, dynamic, pressure-angle, curvature/undercut, and 3D geometry report for a disk cam.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DiskCamReport {
    pub name: String,
    pub base_circle_radius_mm: f64,
    pub prime_circle_radius_mm: f64,
    pub roller_radius_mm: f64,
    pub follower_offset_mm: f64,
    pub thickness_mm: f64,
    pub bore_diameter_mm: f64,
    pub rpm: f64,
    pub omega_rad_s: f64,
    pub max_lift_mm: f64,
    pub min_lift_mm: f64,
    pub peak_velocity_mm_s: f64,
    pub peak_velocity_mm_rad: f64,
    pub peak_acceleration_mm_s2: f64,
    pub peak_acceleration_mm_rad2: f64,
    pub peak_interior_jerk_mm_s3: f64,
    pub peak_interior_jerk_mm_rad3: f64,
    pub displacement_continuous: bool,
    pub velocity_continuous: bool,
    pub acceleration_continuous: bool,
    /// True iff `s, s', s''` are continuous across all transitions (no Dirac-delta impulse jerk spikes).
    pub finite_jerk: bool,
    /// True iff `s'''` is also continuous across all segment transitions (e.g. 4-5-6-7 polynomial).
    pub jerk_continuous: bool,
    pub max_acceleration_jump_mm_rad2: f64,
    pub max_jerk_jump_mm_rad3: f64,
    pub boundaries: Vec<CamBoundaryContinuity>,
    /// Maximum absolute pressure angle `max |alpha(theta)|` in degrees.
    pub max_pressure_angle_deg: f64,
    pub max_pressure_angle_theta_deg: f64,
    pub max_allowable_pressure_angle_deg: f64,
    pub pressure_angle_ok: bool,
    /// Minimum positive (convex) pitch-curve radius of curvature `rho_min` in mm (cam surface for flat-faced).
    pub min_convex_pitch_curvature_radius_mm: f64,
    pub min_convex_curvature_theta_deg: f64,
    /// Minimum physical cam-surface convex radius of curvature `rho_min - R_roller` in mm.
    pub min_cam_surface_curvature_radius_mm: f64,
    /// True when `rho_min <= R_roller` (roller follower) or `rho_min <= 0` (flat-faced follower).
    pub undercut_detected: bool,
    pub undercut_safe: bool,
    pub undercut_margin_mm: f64,
    /// Minimum required follower face width `max(s') - min(s')` for flat-faced followers.
    pub flat_face_min_width_mm: Option<f64>,
    pub profile_area_mm2: f64,
    pub profile_perimeter_mm: f64,
    pub analytical_volume_mm3: f64,
    pub mesh_volume_mm3: Option<f64>,
    pub mesh_watertight: bool,
    pub mesh_euler_characteristic: Option<i64>,
    pub design_valid: bool,
}

/// Complete output from `synthesize_disk_cam`: engineering report, sampled SVAJ curves, 2D CCW contours, and optional 3D mesh.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DiskCamResult {
    pub report: DiskCamReport,
    pub samples: Vec<CamKinematicSample>,
    pub cam_profile_ccw: Vec<Vec2>,
    pub pitch_curve_ccw: Vec<Vec2>,
    pub mesh: Option<TriangleMesh>,
}

/// Evaluate normalized displacement and first three derivatives `(f(u), f'(u), f''(u), f'''(u))`
/// for a standard cam motion law over `u in [0.0, 1.0]`.
pub fn eval_cam_motion_law(law: CamMotionLaw, u: f64) -> CadResult<(f64, f64, f64, f64)> {
    validate_cam_finite("u", u)?;
    if !(-1e-12..=1.0 + 1e-12).contains(&u) {
        return Err(CadError::InvalidParameter {
            name: "u".to_string(),
            reason: format!("normalized parameter u ({u}) must be in [0.0, 1.0]"),
        });
    }
    let u = u.clamp(0.0, 1.0);
    let out = match law {
        CamMotionLaw::Dwell => (0.0, 0.0, 0.0, 0.0),
        CamMotionLaw::SimpleHarmonic => {
            let arg = PI * u;
            let (s, c) = arg.sin_cos();
            let pi2 = PI * PI;
            let pi3 = pi2 * PI;
            (0.5 * (1.0 - c), 0.5 * PI * s, 0.5 * pi2 * c, -0.5 * pi3 * s)
        }
        CamMotionLaw::Cycloidal => {
            let two_pi = 2.0 * PI;
            let arg = two_pi * u;
            let (s, c) = arg.sin_cos();
            (u - s / two_pi, 1.0 - c, two_pi * s, two_pi * two_pi * c)
        }
        CamMotionLaw::Polynomial345 => {
            let u2 = u * u;
            let u3 = u2 * u;
            let u4 = u3 * u;
            let u5 = u4 * u;
            (
                10.0 * u3 - 15.0 * u4 + 6.0 * u5,
                30.0 * u2 - 60.0 * u3 + 30.0 * u4,
                60.0 * u - 180.0 * u2 + 120.0 * u3,
                60.0 - 360.0 * u + 360.0 * u2,
            )
        }
        CamMotionLaw::Polynomial4567 => {
            let u2 = u * u;
            let u3 = u2 * u;
            let u4 = u3 * u;
            let u5 = u4 * u;
            let u6 = u5 * u;
            let u7 = u6 * u;
            (
                35.0 * u4 - 84.0 * u5 + 70.0 * u6 - 20.0 * u7,
                140.0 * u3 - 420.0 * u4 + 420.0 * u5 - 140.0 * u6,
                420.0 * u2 - 1680.0 * u3 + 2100.0 * u4 - 840.0 * u5,
                840.0 * u - 5040.0 * u2 + 8400.0 * u3 - 4200.0 * u4,
            )
        }
    };
    Ok(out)
}

fn validate_disk_cam_spec(spec: &DiskCamSpec) -> CadResult<Vec<(f64, f64)>> {
    validate_cam_positive("base_circle_radius_mm", spec.base_circle_radius_mm)?;
    validate_cam_positive("thickness_mm", spec.thickness_mm)?;
    validate_cam_non_negative("bore_diameter_mm", spec.bore_diameter_mm)?;
    validate_cam_positive("rpm", spec.rpm)?;
    validate_cam_positive(
        "max_allowable_pressure_angle_deg",
        spec.max_allowable_pressure_angle_deg,
    )?;
    if spec.max_allowable_pressure_angle_deg >= 90.0 {
        return Err(CadError::InvalidParameter {
            name: "max_allowable_pressure_angle_deg".to_string(),
            reason: "must be strictly less than 90 degrees".to_string(),
        });
    }
    if spec.samples < 36 || spec.samples > MAX_CAM_SAMPLES {
        return Err(CadError::InvalidParameter {
            name: "samples".to_string(),
            reason: format!("must be in 36..={MAX_CAM_SAMPLES}"),
        });
    }
    if spec.segments.is_empty() || spec.segments.len() > MAX_CAM_SEGMENTS {
        return Err(CadError::InvalidParameter {
            name: "segments".to_string(),
            reason: format!("must contain 1..={MAX_CAM_SEGMENTS} motion segments"),
        });
    }

    match spec.follower {
        CamFollowerKind::Roller {
            roller_radius_mm,
            offset_mm,
        } => {
            validate_cam_non_negative("follower.roller_radius_mm", roller_radius_mm)?;
            validate_cam_finite("follower.offset_mm", offset_mm)?;
            let r_prime = spec.base_circle_radius_mm + roller_radius_mm;
            if offset_mm.abs() >= r_prime - 1e-6 {
                return Err(CadError::InvalidParameter {
                    name: "follower.offset_mm".to_string(),
                    reason: format!(
                        "|offset_mm| ({:.4}) must be strictly less than prime circle radius R_b + R_r ({:.4})",
                        offset_mm.abs(),
                        r_prime
                    ),
                });
            }
        }
        CamFollowerKind::FlatFaced => {}
    }

    if spec.bore_diameter_mm > 0.0
        && 0.5 * spec.bore_diameter_mm >= spec.base_circle_radius_mm - 1e-3
    {
        return Err(CadError::InvalidParameter {
            name: "bore_diameter_mm".to_string(),
            reason: "bore radius must be strictly smaller than base_circle_radius_mm".to_string(),
        });
    }

    let mut ranges = Vec::with_capacity(spec.segments.len());
    let mut cursor_deg = 0.0_f64;
    for (idx, seg) in spec.segments.iter().enumerate() {
        validate_cam_positive(&format!("segments[{idx}].span_deg"), seg.span_deg)?;
        validate_cam_non_negative(&format!("segments[{idx}].start_lift_mm"), seg.start_lift_mm)?;
        validate_cam_non_negative(&format!("segments[{idx}].end_lift_mm"), seg.end_lift_mm)?;
        if matches!(seg.law, CamMotionLaw::Dwell)
            && (seg.end_lift_mm - seg.start_lift_mm).abs() > 1e-9
        {
            return Err(CadError::InvalidParameter {
                name: format!("segments[{idx}]"),
                reason: "dwell segment must have end_lift_mm == start_lift_mm".to_string(),
            });
        }
        let next_deg = cursor_deg + seg.span_deg;
        ranges.push((cursor_deg, next_deg));
        cursor_deg = next_deg;
    }

    if (cursor_deg - 360.0).abs() > 1e-5 {
        return Err(CadError::InvalidParameter {
            name: "segments".to_string(),
            reason: format!(
                "segment angular spans must sum to 360.0 deg (got {cursor_deg:.6} deg)"
            ),
        });
    }

    // Verify closed continuous displacement across every segment transition
    let n = spec.segments.len();
    for idx in 0..n {
        let next_idx = (idx + 1) % n;
        if let (Some(cur), Some(nxt)) = (spec.segments.get(idx), spec.segments.get(next_idx)) {
            if (cur.end_lift_mm - nxt.start_lift_mm).abs() > 1e-6 {
                return Err(CadError::InvalidParameter {
                    name: format!("segments[{idx}]->segments[{next_idx}]"),
                    reason: format!(
                        "displacement discontinuity: segment {idx} ends at {:.6} mm but segment {next_idx} starts at {:.6} mm",
                        cur.end_lift_mm, nxt.start_lift_mm
                    ),
                });
            }
        }
    }

    Ok(ranges)
}

fn eval_segment_kinematics(seg: &CamMotionSegment, u: f64) -> CadResult<(f64, f64, f64, f64)> {
    let (f, fp, fpp, fppp) = eval_cam_motion_law(seg.law, u)?;
    let h = seg.end_lift_mm - seg.start_lift_mm;
    let beta_rad = seg.span_deg.to_radians();
    let s = seg.start_lift_mm + h * f;
    let sp = (h / beta_rad) * fp;
    let spp = (h / (beta_rad * beta_rad)) * fpp;
    let sppp = (h / (beta_rad * beta_rad * beta_rad)) * fppp;
    Ok((s, sp, spp, sppp))
}

fn sample_from_kinematics(
    spec: &DiskCamSpec,
    theta_deg: f64,
    segment_index: usize,
    s: f64,
    sp: f64,
    spp: f64,
    sppp: f64,
) -> CamKinematicSample {
    let omega = 2.0 * PI * spec.rpm / 60.0;
    let theta_rad = theta_deg.to_radians();
    let (sin_t, cos_t) = theta_rad.sin_cos();

    let (pressure_angle_deg, kappa_pitch, pitch_point, cam_point) = match spec.follower {
        CamFollowerKind::Roller {
            roller_radius_mm,
            offset_mm,
        } => {
            let r_prime = spec.base_circle_radius_mm + roller_radius_mm;
            let s_init = (r_prime * r_prime - offset_mm * offset_mm)
                .max(1e-18)
                .sqrt();
            let r = s_init + s;
            let e = offset_mm;
            let alpha_rad = (sp - e).atan2(r);

            // Pitch curve in cam-fixed frame (CCW cam rotation -> CW inversion by -theta)
            let xp = e * cos_t + r * sin_t;
            let yp = -e * sin_t + r * cos_t;
            let xp_p = (sp - e) * sin_t + r * cos_t;
            let yp_p = (sp - e) * cos_t - r * sin_t;
            let speed_sq = r * r + (sp - e) * (sp - e);
            let speed = speed_sq.sqrt().max(1e-15);

            // Outward unit normal to CW pitch curve is (-yp', xp') / speed
            // Physical cam contact point is offset inward by R_roller
            let xc = xp + roller_radius_mm * (yp_p / speed);
            let yc = yp - roller_radius_mm * (xp_p / speed);

            // Exact convex curvature kappa = [R^2 + 2*(s')^2 - 3*e*s' + e^2 - R*s''] / [R^2 + (s'-e)^2]^(3/2)
            let numer = r * r + 2.0 * sp * sp - 3.0 * e * sp + e * e - r * spp;
            let denom = speed_sq * speed;
            let kappa = numer / denom.max(1e-18);

            (alpha_rad.to_degrees(), kappa, [xp, yp], [xc, yc])
        }
        CamFollowerKind::FlatFaced => {
            let r = spec.base_circle_radius_mm + s;
            let xc = r * sin_t + sp * cos_t;
            let yc = r * cos_t - sp * sin_t;
            let rho = r + spp;
            let kappa = if rho.abs() > 1e-12 {
                1.0 / rho
            } else if rho >= 0.0 {
                1e12
            } else {
                -1e12
            };
            (0.0, kappa, [xc, yc], [xc, yc])
        }
    };

    let pitch_radius_of_curvature_mm = if kappa_pitch.abs() > 1e-12 {
        Some(1.0 / kappa_pitch)
    } else {
        None
    };

    CamKinematicSample {
        theta_deg,
        theta_rad,
        segment_index,
        displacement_mm: s,
        ds_dtheta_mm_rad: sp,
        d2s_dtheta2_mm_rad2: spp,
        d3s_dtheta3_mm_rad3: sppp,
        velocity_mm_s: omega * sp,
        acceleration_mm_s2: omega * omega * spp,
        jerk_mm_s3: omega * omega * omega * sppp,
        pressure_angle_deg,
        pitch_curvature_inv_mm: kappa_pitch,
        pitch_radius_of_curvature_mm,
        pitch_point,
        cam_point,
    }
}

/// Evaluate exact follower kinematics, pressure angle, curvature, and cam coordinates at any angle `theta_deg`.
pub fn eval_disk_cam_at_angle(spec: &DiskCamSpec, theta_deg: f64) -> CadResult<CamKinematicSample> {
    validate_cam_finite("theta_deg", theta_deg)?;
    let ranges = validate_disk_cam_spec(spec)?;
    let mut wrapped = theta_deg % 360.0;
    if wrapped < 0.0 {
        wrapped += 360.0;
    }
    if (wrapped - 360.0).abs() < 1e-12 {
        wrapped = 0.0;
    }

    let mut seg_idx = ranges.len().saturating_sub(1);
    let mut seg_start = 0.0;
    for (idx, &(lo, hi)) in ranges.iter().enumerate() {
        if wrapped >= lo - 1e-12 && (wrapped < hi - 1e-12 || idx + 1 == ranges.len()) {
            seg_idx = idx;
            seg_start = lo;
            break;
        }
    }

    let seg = spec.segments.get(seg_idx).ok_or_else(|| {
        CadError::InvalidGeometry("internal error: cam segment index out of range".to_string())
    })?;
    let u = ((wrapped - seg_start) / seg.span_deg).clamp(0.0, 1.0);
    let (s, sp, spp, sppp) = eval_segment_kinematics(seg, u)?;
    Ok(sample_from_kinematics(
        spec, wrapped, seg_idx, s, sp, spp, sppp,
    ))
}

fn build_disk_cam_3d_mesh(
    profile_ccw: &[Vec2],
    thickness_mm: f64,
    bore_diameter_mm: f64,
) -> CadResult<TriangleMesh> {
    let n = profile_ccw.len();
    if n < 3 {
        return Err(CadError::InvalidProfile(
            "cam profile requires at least 3 vertices".to_string(),
        ));
    }

    // Check if strictly star-shaped about the cam rotation center (0, 0)
    let mut star_shaped = true;
    let mut min_r = f64::INFINITY;
    for i in 0..n {
        let Some(&a) = profile_ccw.get(i) else {
            star_shaped = false;
            break;
        };
        let Some(&b) = profile_ccw.get((i + 1) % n) else {
            star_shaped = false;
            break;
        };
        min_r = min_r.min(a.norm());
        if a.cross(b) <= 1e-9 {
            star_shaped = false;
            break;
        }
    }

    let has_bore = bore_diameter_mm > 0.0;
    let r_bore = 0.5 * bore_diameter_mm;
    if has_bore && r_bore >= min_r - 1e-3 {
        return Err(CadError::InvalidParameter {
            name: "bore_diameter_mm".to_string(),
            reason: format!(
                "bore radius ({r_bore:.4} mm) encroaches on cam profile minimum radius ({min_r:.4} mm)"
            ),
        });
    }

    if star_shaped {
        if !has_bore {
            // Exact O(N) watertight genus-0 solid (Euler = 2)
            let mut vertices = Vec::with_capacity(2 * n + 2);
            for &p in profile_ccw {
                vertices.push(Vec3(p.0, p.1, 0.0));
            }
            for &p in profile_ccw {
                vertices.push(Vec3(p.0, p.1, thickness_mm));
            }
            let bot_center = 2 * n;
            let top_center = 2 * n + 1;
            vertices.push(Vec3(0.0, 0.0, 0.0));
            vertices.push(Vec3(0.0, 0.0, thickness_mm));

            let mut triangles = Vec::with_capacity(4 * n);
            for i in 0..n {
                let next = (i + 1) % n;
                let b0 = i;
                let b1 = next;
                let t0 = n + i;
                let t1 = n + next;
                // Bottom cap (outward normal -Z)
                triangles.push([bot_center, b1, b0]);
                // Top cap (outward normal +Z)
                triangles.push([top_center, t0, t1]);
                // Outer cylindrical cam flank (outward normal radial out)
                triangles.push([b0, b1, t1]);
                triangles.push([b0, t1, t0]);
            }
            return Ok(TriangleMesh {
                vertices,
                triangles,
            });
        } else {
            // Exact O(N) watertight genus-1 annular solid (Euler = 0)
            let mut vertices = Vec::with_capacity(4 * n);
            let mut inner_pts = Vec::with_capacity(n);
            for &p in profile_ccw {
                let r = p.norm().max(1e-12);
                inner_pts.push(Vec2(p.0 * (r_bore / r), p.1 * (r_bore / r)));
            }
            // Layout: [0..n] outer_bot, [n..2n] outer_top, [2n..3n] inner_bot, [3n..4n] inner_top
            for &p in profile_ccw {
                vertices.push(Vec3(p.0, p.1, 0.0));
            }
            for &p in profile_ccw {
                vertices.push(Vec3(p.0, p.1, thickness_mm));
            }
            for &p in &inner_pts {
                vertices.push(Vec3(p.0, p.1, 0.0));
            }
            for &p in &inner_pts {
                vertices.push(Vec3(p.0, p.1, thickness_mm));
            }

            let mut triangles = Vec::with_capacity(8 * n);
            for i in 0..n {
                let next = (i + 1) % n;
                let ob0 = i;
                let ob1 = next;
                let ot0 = n + i;
                let ot1 = n + next;
                let ib0 = 2 * n + i;
                let ib1 = 2 * n + next;
                let it0 = 3 * n + i;
                let it1 = 3 * n + next;

                // Bottom annulus (-Z outward normal)
                triangles.push([ib0, ob1, ob0]);
                triangles.push([ib0, ib1, ob1]);
                // Top annulus (+Z outward normal)
                triangles.push([it0, ot0, ot1]);
                triangles.push([it0, ot1, it1]);
                // Outer cam wall (radial outward normal)
                triangles.push([ob0, ob1, ot1]);
                triangles.push([ob0, ot1, ot0]);
                // Inner bore wall (radial inward normal toward shaft center)
                triangles.push([ib1, ib0, it0]);
                triangles.push([ib1, it0, it1]);
            }
            return Ok(TriangleMesh {
                vertices,
                triangles,
            });
        }
    }

    // General non-star-shaped fallback via ear-clipping Pad + optional CSG bore cut
    let solid = pad_polygon(profile_ccw, thickness_mm, false)?;
    if has_bore {
        let mut bore = make_cylinder(r_bore, thickness_mm + 2.0, n.clamp(32, 96));
        for v in &mut bore.vertices {
            v.2 -= 1.0;
        }
        csg_cut(&solid, &bore)
    } else {
        Ok(solid)
    }
}

/// Synthesize a complete parametric disk cam & translating follower profile with exact SVAJ motion
/// laws (Cycloidal, Simple Harmonic, 3-4-5 Polynomial, 4-5-6-7 Polynomial), transition continuity
/// verification, pressure-angle check (`alpha_max`), curvature/undercut verification (`rho_min > R_r`),
/// and watertight 3D extruded mesh generation.
pub fn synthesize_disk_cam(spec: &DiskCamSpec) -> CadResult<DiskCamResult> {
    let ranges = validate_disk_cam_spec(spec)?;
    let omega = 2.0 * PI * spec.rpm / 60.0;
    let (roller_radius_mm, follower_offset_mm, prime_circle_radius_mm) = match spec.follower {
        CamFollowerKind::Roller {
            roller_radius_mm,
            offset_mm,
        } => (
            roller_radius_mm,
            offset_mm,
            spec.base_circle_radius_mm + roller_radius_mm,
        ),
        CamFollowerKind::FlatFaced => (0.0, 0.0, spec.base_circle_radius_mm),
    };

    // 1. Exact analytical continuity check at every segment transition boundary
    let n_segs = spec.segments.len();
    let mut boundaries = Vec::with_capacity(n_segs);
    let mut max_disp_jump = 0.0_f64;
    let mut max_vel_jump = 0.0_f64;
    let mut max_acc_jump = 0.0_f64;
    let mut max_jerk_jump = 0.0_f64;

    for idx in 0..n_segs {
        let next_idx = (idx + 1) % n_segs;
        if let (Some(cur), Some(nxt), Some(&(_, boundary_deg))) = (
            spec.segments.get(idx),
            spec.segments.get(next_idx),
            ranges.get(idx),
        ) {
            let (s1, v1, a1, j1) = eval_segment_kinematics(cur, 1.0)?;
            let (s0, v0, a0, j0) = eval_segment_kinematics(nxt, 0.0)?;
            let ds = (s0 - s1).abs();
            let dv = (v0 - v1).abs();
            let da = (a0 - a1).abs();
            let dj = (j0 - j1).abs();
            max_disp_jump = max_disp_jump.max(ds);
            max_vel_jump = max_vel_jump.max(dv);
            max_acc_jump = max_acc_jump.max(da);
            max_jerk_jump = max_jerk_jump.max(dj);
            boundaries.push(CamBoundaryContinuity {
                boundary_deg,
                from_segment: idx,
                to_segment: next_idx,
                displacement_jump_mm: ds,
                velocity_jump_mm_rad: dv,
                acceleration_jump_mm_rad2: da,
                jerk_jump_mm_rad3: dj,
            });
        }
    }

    // 2. Dense analytical extrema scan across every segment (including critical polynomial extrema points)
    let mut max_lift_mm = 0.0_f64;
    let mut min_lift_mm = f64::INFINITY;
    let mut peak_vel_rad = 0.0_f64;
    let mut peak_acc_rad = 0.0_f64;
    let mut peak_jerk_rad = 0.0_f64;
    let mut max_sp = f64::NEG_INFINITY;
    let mut min_sp = f64::INFINITY;
    let mut max_alpha_deg = 0.0_f64;
    let mut max_alpha_theta = 0.0_f64;
    let mut max_convex_kappa = f64::NEG_INFINITY;
    let mut max_kappa_theta = 0.0_f64;
    let mut min_flat_rho = f64::INFINITY;
    let mut min_flat_rho_theta = 0.0_f64;

    let special_us: [f64; 9] = [
        0.0,
        0.25,
        0.5 - 0.5 / 3.0_f64.sqrt(),
        0.5 - 0.5 / 5.0_f64.sqrt(),
        0.5,
        0.5 + 0.5 / 5.0_f64.sqrt(),
        0.5 + 0.5 / 3.0_f64.sqrt(),
        0.75,
        1.0,
    ];

    let mut update_extrema = |sample: &CamKinematicSample| {
        max_lift_mm = max_lift_mm.max(sample.displacement_mm);
        min_lift_mm = min_lift_mm.min(sample.displacement_mm);
        peak_vel_rad = peak_vel_rad.max(sample.ds_dtheta_mm_rad.abs());
        peak_acc_rad = peak_acc_rad.max(sample.d2s_dtheta2_mm_rad2.abs());
        peak_jerk_rad = peak_jerk_rad.max(sample.d3s_dtheta3_mm_rad3.abs());
        max_sp = max_sp.max(sample.ds_dtheta_mm_rad);
        min_sp = min_sp.min(sample.ds_dtheta_mm_rad);
        if sample.pressure_angle_deg.abs() > max_alpha_deg {
            max_alpha_deg = sample.pressure_angle_deg.abs();
            max_alpha_theta = sample.theta_deg;
        }
        match spec.follower {
            CamFollowerKind::Roller { .. } => {
                if sample.pitch_curvature_inv_mm > max_convex_kappa {
                    max_convex_kappa = sample.pitch_curvature_inv_mm;
                    max_kappa_theta = sample.theta_deg;
                }
            }
            CamFollowerKind::FlatFaced => {
                let rho = spec.base_circle_radius_mm
                    + sample.displacement_mm
                    + sample.d2s_dtheta2_mm_rad2;
                if rho < min_flat_rho {
                    min_flat_rho = rho;
                    min_flat_rho_theta = sample.theta_deg;
                }
            }
        }
    };

    for (seg_idx, seg) in spec.segments.iter().enumerate() {
        let seg_start = ranges.get(seg_idx).map(|r| r.0).unwrap_or(0.0);
        let dense_n = ((seg.span_deg / 360.0) * (spec.samples as f64) * 4.0)
            .ceil()
            .clamp(64.0, 2000.0) as usize;
        for k in 0..=dense_n {
            let u = (k as f64) / (dense_n as f64);
            let theta_deg = seg_start + u * seg.span_deg;
            let (s, sp, spp, sppp) = eval_segment_kinematics(seg, u)?;
            let sample = sample_from_kinematics(spec, theta_deg, seg_idx, s, sp, spp, sppp);
            update_extrema(&sample);
        }
        for &u in &special_us {
            let theta_deg = seg_start + u * seg.span_deg;
            let (s, sp, spp, sppp) = eval_segment_kinematics(seg, u)?;
            let sample = sample_from_kinematics(spec, theta_deg, seg_idx, s, sp, spp, sppp);
            update_extrema(&sample);
        }
    }

    // 3. Uniform angular sample table & 2D CCW profile extraction
    let mut samples = Vec::with_capacity(spec.samples);
    let mut cam_cw = Vec::with_capacity(spec.samples);
    let mut pitch_cw = Vec::with_capacity(spec.samples);

    for i in 0..spec.samples {
        let theta_deg = 360.0 * (i as f64) / (spec.samples as f64);
        let sample = eval_disk_cam_at_angle(spec, theta_deg)?;
        update_extrema(&sample);
        cam_cw.push(Vec2(sample.cam_point[0], sample.cam_point[1]));
        pitch_cw.push(Vec2(sample.pitch_point[0], sample.pitch_point[1]));
        samples.push(sample);
    }

    // Reverse CW kinematic-inversion contour into standard CCW 2D polygon
    let mut cam_profile_ccw: Vec<Vec2> = cam_cw.into_iter().rev().collect();
    if polygon_signed_area_2d(&cam_profile_ccw) < 0.0 {
        cam_profile_ccw.reverse();
    }
    let mut pitch_curve_ccw: Vec<Vec2> = pitch_cw.into_iter().rev().collect();
    if polygon_signed_area_2d(&pitch_curve_ccw) < 0.0 {
        pitch_curve_ccw.reverse();
    }

    let profile_area_mm2 = polygon_signed_area_2d(&cam_profile_ccw).abs();
    let mut profile_perimeter_mm = 0.0_f64;
    let n_prof = cam_profile_ccw.len();
    for i in 0..n_prof {
        if let (Some(&a), Some(&b)) = (
            cam_profile_ccw.get(i),
            cam_profile_ccw.get((i + 1) % n_prof),
        ) {
            profile_perimeter_mm += b.sub(a).norm();
        }
    }
    let bore_area_mm2 = if spec.bore_diameter_mm > 0.0 {
        PI * (0.5 * spec.bore_diameter_mm).powi(2)
    } else {
        0.0
    };
    let analytical_volume_mm3 = (profile_area_mm2 - bore_area_mm2).max(0.0) * spec.thickness_mm;

    let (
        min_convex_pitch_curvature_radius_mm,
        min_convex_curvature_theta_deg,
        min_cam_surface_curvature_radius_mm,
        undercut_detected,
        undercut_margin_mm,
        flat_face_min_width_mm,
    ) = match spec.follower {
        CamFollowerKind::Roller {
            roller_radius_mm, ..
        } => {
            let rho_min = if max_convex_kappa > 1e-12 {
                1.0 / max_convex_kappa
            } else {
                prime_circle_radius_mm
            };
            let margin = rho_min - roller_radius_mm;
            let undercut = rho_min <= roller_radius_mm + 1e-9;
            (rho_min, max_kappa_theta, margin, undercut, margin, None)
        }
        CamFollowerKind::FlatFaced => {
            let undercut = min_flat_rho <= 1e-9;
            let width = (max_sp - min_sp).max(0.0);
            (
                min_flat_rho,
                min_flat_rho_theta,
                min_flat_rho,
                undercut,
                min_flat_rho,
                Some(width),
            )
        }
    };

    let displacement_continuous = max_disp_jump <= 1e-6;
    let velocity_continuous = max_vel_jump <= 1e-6;
    let acceleration_continuous = max_acc_jump <= 1e-6;
    let peak_velocity_mm_s = omega * peak_vel_rad;
    let peak_acceleration_mm_s2 = omega * omega * peak_acc_rad;
    let peak_interior_jerk_mm_s3 = omega * omega * omega * peak_jerk_rad;
    let finite_jerk = displacement_continuous
        && velocity_continuous
        && acceleration_continuous
        && peak_interior_jerk_mm_s3.is_finite();
    let jerk_continuous = finite_jerk && max_jerk_jump <= 1e-5;
    let pressure_angle_ok = max_alpha_deg <= spec.max_allowable_pressure_angle_deg + 1e-9;
    let undercut_safe = !undercut_detected;

    // 4. Watertight 3D extruded cam solid (skipped only if build_3d=false or undercut self-intersects)
    let mesh = if spec.build_3d && undercut_safe {
        Some(build_disk_cam_3d_mesh(
            &cam_profile_ccw,
            spec.thickness_mm,
            spec.bore_diameter_mm,
        )?)
    } else {
        None
    };

    let (mesh_volume_mm3, mesh_watertight, mesh_euler_characteristic) = if let Some(ref m) = mesh {
        let met = analyze_mesh(m);
        (
            Some(met.volume),
            met.watertight && met.signed_volume > 0.0,
            Some(met.euler_characteristic),
        )
    } else {
        (None, false, None)
    };

    let design_valid =
        pressure_angle_ok && undercut_safe && displacement_continuous && velocity_continuous;

    let report = DiskCamReport {
        name: spec.name.clone(),
        base_circle_radius_mm: spec.base_circle_radius_mm,
        prime_circle_radius_mm,
        roller_radius_mm,
        follower_offset_mm,
        thickness_mm: spec.thickness_mm,
        bore_diameter_mm: spec.bore_diameter_mm,
        rpm: spec.rpm,
        omega_rad_s: omega,
        max_lift_mm,
        min_lift_mm: if min_lift_mm.is_finite() {
            min_lift_mm
        } else {
            0.0
        },
        peak_velocity_mm_s,
        peak_velocity_mm_rad: peak_vel_rad,
        peak_acceleration_mm_s2,
        peak_acceleration_mm_rad2: peak_acc_rad,
        peak_interior_jerk_mm_s3,
        peak_interior_jerk_mm_rad3: peak_jerk_rad,
        displacement_continuous,
        velocity_continuous,
        acceleration_continuous,
        finite_jerk,
        jerk_continuous,
        max_acceleration_jump_mm_rad2: max_acc_jump,
        max_jerk_jump_mm_rad3: max_jerk_jump,
        boundaries,
        max_pressure_angle_deg: max_alpha_deg,
        max_pressure_angle_theta_deg: max_alpha_theta,
        max_allowable_pressure_angle_deg: spec.max_allowable_pressure_angle_deg,
        pressure_angle_ok,
        min_convex_pitch_curvature_radius_mm,
        min_convex_curvature_theta_deg,
        min_cam_surface_curvature_radius_mm,
        undercut_detected,
        undercut_safe,
        undercut_margin_mm,
        flat_face_min_width_mm,
        profile_area_mm2,
        profile_perimeter_mm,
        analytical_volume_mm3,
        mesh_volume_mm3,
        mesh_watertight,
        mesh_euler_characteristic,
        design_valid,
    };

    Ok(DiskCamResult {
        report,
        samples,
        cam_profile_ccw,
        pitch_curve_ccw,
        mesh,
    })
}

/// Export a synthesized disk cam 2D profile (cam contour, pitch curve, base circle, optional bore,
/// centerlines, and kinematic title annotations) as deterministic AutoCAD DXF R12 (`AC1009`).
pub fn export_disk_cam_dxf(res: &DiskCamResult) -> CadResult<String> {
    if res.cam_profile_ccw.len() < 3 {
        return Err(CadError::InvalidProfile(
            "cannot export empty cam profile to DXF".to_string(),
        ));
    }

    let mut ext_min = [f64::INFINITY; 2];
    let mut ext_max = [f64::NEG_INFINITY; 2];
    for p in res.cam_profile_ccw.iter().chain(res.pitch_curve_ccw.iter()) {
        ext_min[0] = ext_min[0].min(p.0);
        ext_min[1] = ext_min[1].min(p.1);
        ext_max[0] = ext_max[0].max(p.0);
        ext_max[1] = ext_max[1].max(p.1);
    }
    let span = (ext_max[0] - ext_min[0])
        .max(ext_max[1] - ext_min[1])
        .max(10.0);
    let pad = span * 0.15;
    ext_min[0] -= pad;
    ext_min[1] -= pad;
    ext_max[0] += pad;
    ext_max[1] += pad;

    let mut out = String::with_capacity(res.cam_profile_ccw.len() * 140 + 2048);
    // HEADER
    out.push_str("0\nSECTION\n2\nHEADER\n");
    out.push_str("9\n$ACADVER\n1\nAC1009\n");
    out.push_str("9\n$INSUNITS\n70\n4\n");
    out.push_str(&format!(
        "9\n$EXTMIN\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n",
        ext_min[0], ext_min[1]
    ));
    out.push_str(&format!(
        "9\n$EXTMAX\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n",
        ext_max[0], ext_max[1]
    ));
    out.push_str("0\nENDSEC\n");

    // TABLES
    out.push_str("0\nSECTION\n2\nTABLES\n");
    out.push_str("0\nTABLE\n2\nLTYPE\n70\n2\n");
    out.push_str("0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid line\n72\n65\n73\n0\n40\n0.0\n");
    out.push_str(
        "0\nLTYPE\n2\nDASHED\n70\n0\n3\nDashed line\n72\n65\n73\n2\n40\n4.5\n49\n3.0\n49\n-1.5\n",
    );
    out.push_str("0\nENDTAB\n");
    out.push_str("0\nTABLE\n2\nLAYER\n70\n6\n");
    for (name, color, ltype) in [
        ("CAM_PROFILE", 7, "CONTINUOUS"),
        ("PITCH_CURVE", 3, "DASHED"),
        ("BASE_CIRCLE", 5, "DASHED"),
        ("BORE", 1, "CONTINUOUS"),
        ("CENTERLINES", 8, "DASHED"),
        ("ANNOTATIONS", 2, "CONTINUOUS"),
    ] {
        out.push_str(&format!(
            "0\nLAYER\n2\n{name}\n70\n0\n62\n{color}\n6\n{ltype}\n"
        ));
    }
    out.push_str("0\nENDTAB\n");
    out.push_str("0\nENDSEC\n");

    // ENTITIES
    out.push_str("0\nSECTION\n2\nENTITIES\n");

    let emit_loop = |dst: &mut String, layer: &str, pts: &[Vec2]| {
        let n = pts.len();
        for i in 0..n {
            if let (Some(&a), Some(&b)) = (pts.get(i), pts.get((i + 1) % n)) {
                dst.push_str(&format!(
                    "0\nLINE\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0\n",
                    a.0, a.1, b.0, b.1
                ));
            }
        }
    };

    emit_loop(&mut out, "CAM_PROFILE", &res.cam_profile_ccw);
    emit_loop(&mut out, "PITCH_CURVE", &res.pitch_curve_ccw);

    // Base circle
    out.push_str(&format!(
        "0\nCIRCLE\n8\nBASE_CIRCLE\n10\n0.0\n20\n0.0\n30\n0.0\n40\n{:.6}\n",
        res.report.base_circle_radius_mm
    ));

    // Optional central shaft bore
    if res.report.bore_diameter_mm > 0.0 {
        out.push_str(&format!(
            "0\nCIRCLE\n8\nBORE\n10\n0.0\n20\n0.0\n30\n0.0\n40\n{:.6}\n",
            0.5 * res.report.bore_diameter_mm
        ));
    }

    // Centerlines
    let half_cross = span * 0.55;
    out.push_str(&format!(
        "0\nLINE\n8\nCENTERLINES\n10\n{:.6}\n20\n0.0\n30\n0.0\n11\n{:.6}\n21\n0.0\n31\n0.0\n",
        -half_cross, half_cross
    ));
    out.push_str(&format!(
        "0\nLINE\n8\nCENTERLINES\n10\n0.0\n20\n{:.6}\n30\n0.0\n11\n0.0\n21\n{:.6}\n31\n0.0\n",
        -half_cross, half_cross
    ));

    // Engineering annotation text
    let text_h = (span * 0.03).clamp(1.5, 8.0);
    let safe_name = res.report.name.replace(['\r', '\n'], " ");
    out.push_str(&format!(
        "0\nTEXT\n8\nANNOTATIONS\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n{:.6}\n1\nCAM: {} | Rb={:.2}mm Lift={:.2}mm alpha_max={:.2}deg rho_min={:.2}mm\n",
        ext_min[0] + text_h,
        ext_min[1] + text_h * 0.6,
        text_h,
        safe_name,
        res.report.base_circle_radius_mm,
        res.report.max_lift_mm,
        res.report.max_pressure_angle_deg,
        res.report.min_convex_pitch_curvature_radius_mm
    ));

    out.push_str("0\nENDSEC\n0\nEOF\n");
    Ok(out)
}

/// Export a 2D SVG preview of a synthesized disk cam (profile, pitch curve, base circle, bore, summary).
pub fn export_disk_cam_svg(res: &DiskCamResult) -> CadResult<String> {
    if res.cam_profile_ccw.len() < 3 {
        return Err(CadError::InvalidProfile(
            "cannot export empty cam profile to SVG".to_string(),
        ));
    }
    let mut max_r = res.report.prime_circle_radius_mm;
    for p in res.cam_profile_ccw.iter().chain(res.pitch_curve_ccw.iter()) {
        max_r = max_r.max(p.norm());
    }
    max_r = max_r.max(1.0);

    let width = 720.0_f64;
    let height = 760.0_f64;
    let cx = 360.0_f64;
    let cy = 350.0_f64;
    let scale = 280.0 / max_r;
    let map_pt = |p: Vec2| (cx + p.0 * scale, cy - p.1 * scale);

    let mut svg = String::with_capacity(res.cam_profile_ccw.len() * 48 + 2048);
    svg.push_str(&format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 {width:.0} {height:.0}\" width=\"{width:.0}\" height=\"{height:.0}\">\n"
    ));
    svg.push_str("  <rect width=\"100%\" height=\"100%\" fill=\"#f8fafc\"/>\n");
    let safe_svg_name = res
        .report
        .name
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;");
    svg.push_str(&format!(
        "  <text x=\"24\" y=\"32\" font-family=\"monospace\" font-size=\"15\" font-weight=\"bold\" fill=\"#0f172a\">Disk Cam: {} | Rb={:.1}mm | Lift={:.1}mm | alpha_max={:.2}deg | rho_min={:.2}mm</text>\n",
        safe_svg_name,
        res.report.base_circle_radius_mm,
        res.report.max_lift_mm,
        res.report.max_pressure_angle_deg,
        res.report.min_convex_pitch_curvature_radius_mm
    ));

    // Centerlines
    svg.push_str(&format!(
        "  <line x1=\"{:.1}\" y1=\"{cy:.1}\" x2=\"{:.1}\" y2=\"{cy:.1}\" stroke=\"#94a3b8\" stroke-dasharray=\"5,4\"/>\n",
        cx - 300.0, cx + 300.0
    ));
    svg.push_str(&format!(
        "  <line x1=\"{cx:.1}\" y1=\"{:.1}\" x2=\"{cx:.1}\" y2=\"{:.1}\" stroke=\"#94a3b8\" stroke-dasharray=\"5,4\"/>\n",
        cy - 300.0, cy + 300.0
    ));

    // Pitch curve
    let mut pitch_d = String::new();
    for (i, &p) in res.pitch_curve_ccw.iter().enumerate() {
        let (x, y) = map_pt(p);
        if i == 0 {
            pitch_d.push_str(&format!("M{x:.2},{y:.2}"));
        } else {
            pitch_d.push_str(&format!(" L{x:.2},{y:.2}"));
        }
    }
    pitch_d.push_str(" Z");
    svg.push_str(&format!(
        "  <path id=\"pitch-curve\" d=\"{pitch_d}\" fill=\"none\" stroke=\"#16a34a\" stroke-width=\"1.4\" stroke-dasharray=\"6,4\"/>\n"
    ));

    // Cam profile
    let mut cam_d = String::new();
    for (i, &p) in res.cam_profile_ccw.iter().enumerate() {
        let (x, y) = map_pt(p);
        if i == 0 {
            cam_d.push_str(&format!("M{x:.2},{y:.2}"));
        } else {
            cam_d.push_str(&format!(" L{x:.2},{y:.2}"));
        }
    }
    cam_d.push_str(" Z");
    svg.push_str(&format!(
        "  <path id=\"cam-profile\" d=\"{cam_d}\" fill=\"#dbeafe\" fill-opacity=\"0.65\" stroke=\"#0f172a\" stroke-width=\"2.2\"/>\n"
    ));

    // Base circle
    svg.push_str(&format!(
        "  <circle id=\"base-circle\" cx=\"{cx:.1}\" cy=\"{cy:.1}\" r=\"{:.2}\" fill=\"none\" stroke=\"#2563eb\" stroke-width=\"1.2\" stroke-dasharray=\"4,4\"/>\n",
        res.report.base_circle_radius_mm * scale
    ));

    // Bore
    if res.report.bore_diameter_mm > 0.0 {
        svg.push_str(&format!(
            "  <circle id=\"bore\" cx=\"{cx:.1}\" cy=\"{cy:.1}\" r=\"{:.2}\" fill=\"#f8fafc\" stroke=\"#dc2626\" stroke-width=\"1.8\"/>\n",
            0.5 * res.report.bore_diameter_mm * scale
        ));
    }

    svg.push_str(&format!(
        "  <text x=\"24\" y=\"715\" font-family=\"monospace\" font-size=\"12\" fill=\"#334155\">v_max={:.2} mm/s | a_max={:.2} mm/s^2 | j_max={:.2} mm/s^3 | finite_jerk={} | alpha_ok={} | undercut_safe={}</text>\n",
        res.report.peak_velocity_mm_s,
        res.report.peak_acceleration_mm_s2,
        res.report.peak_interior_jerk_mm_s3,
        res.report.finite_jerk,
        res.report.pressure_angle_ok,
        res.report.undercut_safe
    ));
    svg.push_str("</svg>\n");
    Ok(svg)
}

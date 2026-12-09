use crate::error::{CadError, CadResult};
use crate::math::{polygon_signed_area_2d, Vec2};
use crate::mesh::{analyze_mesh, TriangleMesh};
use crate::slicer::extract_z_slice_loops;
use serde::{Deserialize, Serialize};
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

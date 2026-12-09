use crate::error::{CadError, CadResult};
use crate::math::{polygon_signed_area_2d, Vec2, Vec3};
use crate::mesh::{analyze_mesh, TriangleMesh};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::ops::{Add, Sub};

/// Edge attachment location for a sheet-metal flange.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, PartialOrd, Ord)]
#[serde(rename_all = "snake_case")]
pub enum WallEdge {
    PosX,
    NegX,
    PosY,
    NegY,
    /// Attach to the outer free tip edge of a parent flange (for Z-brackets, C-channels, hems).
    Tip,
}

/// Bend direction relative to the sheet's local top surface.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum BendDirection {
    Up,
    Down,
}

fn default_k_factor() -> f64 {
    0.40
}

fn default_bend_segments() -> usize {
    16
}

/// Base planar sheet-metal blank (`[0, width] x [0, length] x [0, thickness]`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BaseWall {
    pub width: f64,
    pub length: f64,
    pub thickness: f64,
    #[serde(default)]
    pub default_bend_radius: Option<f64>,
    #[serde(default = "default_k_factor")]
    pub default_k_factor: f64,
}

/// Sheet-metal flange attached to a `BaseWall` edge or chained onto a parent flange's tip.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FlangeSpec {
    pub id: String,
    #[serde(default)]
    pub parent: Option<String>,
    pub edge: WallEdge,
    /// Flat leg length beyond the bend tangent line (mm).
    pub length: f64,
    /// Signed bend deflection angle in degrees `(-180, 180) \ {0}`.
    /// Positive bends upward (`Up`), negative bends downward (`Down`, e.g., Z-bracket).
    pub bend_angle_deg: f64,
    /// Inner bend radius `R` (mm). Defaults to `BaseWall.default_bend_radius` (or `thickness`).
    #[serde(default)]
    pub bend_radius: Option<f64>,
    /// Neutral-axis K-factor in `[0.0, 1.0]`. Defaults to `BaseWall.default_k_factor`.
    #[serde(default)]
    pub k_factor: Option<f64>,
    /// Optional symmetric corner-relief inset from each end of the attached edge (mm).
    #[serde(default)]
    pub relief_margin: f64,
    /// Angular tessellation segments along the cylindrical bend arc (min 4).
    #[serde(default = "default_bend_segments")]
    pub bend_segments: usize,
}

/// Complete declarative sheet-metal part specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SheetMetalPart {
    pub name: String,
    pub base: BaseWall,
    #[serde(default)]
    pub flanges: Vec<FlangeSpec>,
}

/// Exact analytical bend metrics for one flange bend.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BendMetrics {
    pub flange_id: String,
    pub bend_angle_deg: f64,
    pub direction: BendDirection,
    pub inner_radius: f64,
    pub thickness: f64,
    pub k_factor: f64,
    pub neutral_radius: f64,
    pub bend_allowance: f64,
    pub outside_setback: f64,
    pub bend_deduction: f64,
    pub flat_leg_length: f64,
    pub span_width: f64,
}

/// A 2D dashed bend centerline on the unfolded laser-cut flat pattern.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BendLine2D {
    pub flange_id: String,
    pub start: Vec2,
    pub end: Vec2,
    pub direction: BendDirection,
    pub bend_angle_deg: f64,
    pub inner_radius: f64,
    pub k_factor: f64,
    pub bend_allowance: f64,
}

/// Unfolded 2D laser-cut flat pattern of a sheet-metal part.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FlatPattern2D {
    pub name: String,
    pub thickness: f64,
    /// Closed CCW outer laser-cut polygon contour (mm).
    pub outer_contour: Vec<Vec2>,
    /// Dashed bend centerlines with angle/direction/K-factor metadata.
    pub bend_lines: Vec<BendLine2D>,
    /// Detailed per-bend analytical metrics.
    pub bends: Vec<BendMetrics>,
    pub bbox_min: Vec2,
    pub bbox_max: Vec2,
    pub flat_width: f64,
    pub flat_length: f64,
    pub flat_area: f64,
    pub cut_perimeter: f64,
    pub total_bend_allowance: f64,
    pub analytical_folded_volume: f64,
}

/// Combined result of building a sheet-metal part (3D folded solid + 2D unfolded flat pattern).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SheetMetalBuildResult {
    pub folded_mesh: TriangleMesh,
    pub flat_pattern: FlatPattern2D,
    pub folded_volume: f64,
    pub analytical_folded_volume: f64,
    pub folded_watertight: bool,
    pub folded_euler: i64,
}

/// Exact analytical bend allowance: `BA = |angle_rad| * (R + K * t)`.
pub fn bend_allowance(
    bend_angle_deg: f64,
    inner_radius: f64,
    thickness: f64,
    k_factor: f64,
) -> CadResult<f64> {
    validate_bend_params(bend_angle_deg, inner_radius, thickness, k_factor)?;
    let angle_rad = bend_angle_deg.abs().to_radians();
    Ok(angle_rad * (inner_radius + k_factor * thickness))
}

/// Exact analytical outside setback: `OSSB = (R + t) * tan(|angle_rad| / 2)`.
pub fn outside_setback(bend_angle_deg: f64, inner_radius: f64, thickness: f64) -> CadResult<f64> {
    validate_bend_params(bend_angle_deg, inner_radius, thickness, 0.5)?;
    let half_rad = 0.5 * bend_angle_deg.abs().to_radians();
    Ok((inner_radius + thickness) * half_rad.tan())
}

/// Exact analytical bend deduction: `BD = 2 * OSSB - BA`.
pub fn bend_deduction(
    bend_angle_deg: f64,
    inner_radius: f64,
    thickness: f64,
    k_factor: f64,
) -> CadResult<f64> {
    let ossb = outside_setback(bend_angle_deg, inner_radius, thickness)?;
    let ba = bend_allowance(bend_angle_deg, inner_radius, thickness, k_factor)?;
    Ok(2.0 * ossb - ba)
}

/// Exact 3D solid volume of a cylindrical bend sector: `span * |angle_rad| * t * (R + t/2)`.
pub fn bend_sector_analytical_volume(
    span_width: f64,
    bend_angle_deg: f64,
    inner_radius: f64,
    thickness: f64,
) -> CadResult<f64> {
    validate_bend_params(bend_angle_deg, inner_radius, thickness, 0.5)?;
    if !span_width.is_finite() || span_width <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "span_width".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    let angle_rad = bend_angle_deg.abs().to_radians();
    Ok(span_width * angle_rad * thickness * (inner_radius + 0.5 * thickness))
}

fn validate_bend_params(
    bend_angle_deg: f64,
    inner_radius: f64,
    thickness: f64,
    k_factor: f64,
) -> CadResult<()> {
    if !thickness.is_finite() || thickness <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "thickness".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    if !inner_radius.is_finite() || inner_radius < 0.0 {
        return Err(CadError::InvalidParameter {
            name: "bend_radius".to_string(),
            reason: "must be finite and >= 0".to_string(),
        });
    }
    if !k_factor.is_finite() || !(0.0..=1.0).contains(&k_factor) {
        return Err(CadError::InvalidParameter {
            name: "k_factor".to_string(),
            reason: "must be finite in [0.0, 1.0]".to_string(),
        });
    }
    if !bend_angle_deg.is_finite()
        || bend_angle_deg.abs() < 1e-6
        || bend_angle_deg.abs() >= 180.0 - 1e-6
    {
        return Err(CadError::InvalidParameter {
            name: "bend_angle_deg".to_string(),
            reason: "must be finite with 0 < |angle| < 180 degrees".to_string(),
        });
    }
    Ok(())
}

#[derive(Clone)]
struct ResolvedFlange {
    id: String,
    length: f64,
    bend_angle_deg: f64,
    inner_radius: f64,
    k_factor: f64,
    relief_margin: f64,
    bend_segments: usize,
    bend_allowance: f64,
    outside_setback: f64,
    bend_deduction: f64,
}

/// Validate a `SheetMetalPart` and organize flanges into ordered chains per `BaseWall` edge.
fn resolve_flange_chains(
    part: &SheetMetalPart,
) -> CadResult<BTreeMap<WallEdge, Vec<ResolvedFlange>>> {
    let base = &part.base;
    if !base.width.is_finite() || base.width <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "base.width".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    if !base.length.is_finite() || base.length <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "base.length".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    if !base.thickness.is_finite() || base.thickness <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "base.thickness".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    let default_r = base.default_bend_radius.unwrap_or(base.thickness);
    if !default_r.is_finite() || default_r < 0.0 {
        return Err(CadError::InvalidParameter {
            name: "base.default_bend_radius".to_string(),
            reason: "must be finite and >= 0".to_string(),
        });
    }
    if !base.default_k_factor.is_finite() || !(0.0..=1.0).contains(&base.default_k_factor) {
        return Err(CadError::InvalidParameter {
            name: "base.default_k_factor".to_string(),
            reason: "must be finite in [0.0, 1.0]".to_string(),
        });
    }

    let mut seen_ids = BTreeSet::new();
    let mut by_id: BTreeMap<String, &FlangeSpec> = BTreeMap::new();
    for f in &part.flanges {
        if f.id.trim().is_empty() || f.id == "base" {
            return Err(CadError::InvalidParameter {
                name: "flange.id".to_string(),
                reason: "flange id must be non-empty and not `base`".to_string(),
            });
        }
        if !seen_ids.insert(f.id.clone()) {
            return Err(CadError::InvalidParameter {
                name: f.id.clone(),
                reason: "duplicate flange id".to_string(),
            });
        }
        by_id.insert(f.id.clone(), f);
    }

    let mut root_by_edge: BTreeMap<WallEdge, String> = BTreeMap::new();
    let mut child_by_parent: BTreeMap<String, String> = BTreeMap::new();

    for f in &part.flanges {
        let is_base_parent = match f.parent.as_deref() {
            None | Some("") | Some("base") => true,
            Some(_) => false,
        };
        if is_base_parent {
            if f.edge == WallEdge::Tip {
                return Err(CadError::InvalidParameter {
                    name: f.id.clone(),
                    reason: "root flange on base wall must specify pos_x/neg_x/pos_y/neg_y edge"
                        .to_string(),
                });
            }
            if root_by_edge.insert(f.edge, f.id.clone()).is_some() {
                return Err(CadError::InvalidParameter {
                    name: f.id.clone(),
                    reason: format!("duplicate root flange on base edge {:?}", f.edge),
                });
            }
        } else if let Some(parent_id) = f.parent.as_deref() {
            if !by_id.contains_key(parent_id) {
                return Err(CadError::NodeNotFound(format!(
                    "parent flange `{parent_id}` for flange `{}`",
                    f.id
                )));
            }
            if f.edge != WallEdge::Tip {
                return Err(CadError::InvalidParameter {
                    name: f.id.clone(),
                    reason: "chained child flange must use edge `tip`".to_string(),
                });
            }
            if child_by_parent
                .insert(parent_id.to_string(), f.id.clone())
                .is_some()
            {
                return Err(CadError::InvalidParameter {
                    name: f.id.clone(),
                    reason: format!("parent flange `{parent_id}` already has a tip child"),
                });
            }
        }
    }

    let mut chains: BTreeMap<WallEdge, Vec<ResolvedFlange>> = BTreeMap::new();
    let mut visited_count = 0usize;

    for (edge, root_id) in root_by_edge {
        let edge_len = match edge {
            WallEdge::PosX | WallEdge::NegX => base.length,
            WallEdge::PosY | WallEdge::NegY => base.width,
            WallEdge::Tip => 0.0,
        };
        let mut chain = Vec::new();
        let mut cur_opt = Some(root_id);
        let mut seen_chain = BTreeSet::new();
        while let Some(cur_id) = cur_opt {
            if !seen_chain.insert(cur_id.clone()) {
                return Err(CadError::CycleDetected(vec![cur_id]));
            }
            let Some(&spec) = by_id.get(&cur_id) else {
                return Err(CadError::NodeNotFound(cur_id));
            };
            if !spec.length.is_finite() || spec.length <= 0.0 {
                return Err(CadError::InvalidParameter {
                    name: format!("{}.length", spec.id),
                    reason: "must be finite and > 0".to_string(),
                });
            }
            if !spec.relief_margin.is_finite()
                || spec.relief_margin < 0.0
                || 2.0 * spec.relief_margin >= edge_len - 1e-6
            {
                return Err(CadError::InvalidParameter {
                    name: format!("{}.relief_margin", spec.id),
                    reason: "must be >= 0 and less than half the base edge length".to_string(),
                });
            }
            let r = spec.bend_radius.unwrap_or(default_r);
            let k = spec.k_factor.unwrap_or(base.default_k_factor);
            let ba = bend_allowance(spec.bend_angle_deg, r, base.thickness, k)?;
            let ossb = outside_setback(spec.bend_angle_deg, r, base.thickness)?;
            let bd = 2.0 * ossb - ba;
            let segs = spec.bend_segments.clamp(4, 128);

            chain.push(ResolvedFlange {
                id: spec.id.clone(),
                length: spec.length,
                bend_angle_deg: spec.bend_angle_deg,
                inner_radius: r,
                k_factor: k,
                relief_margin: spec.relief_margin,
                bend_segments: segs,
                bend_allowance: ba,
                outside_setback: ossb,
                bend_deduction: bd,
            });
            visited_count += 1;
            cur_opt = child_by_parent.get(&cur_id).cloned();
        }
        chains.insert(edge, chain);
    }

    if visited_count != part.flanges.len() {
        return Err(CadError::CycleDetected(
            part.flanges.iter().map(|f| f.id.clone()).collect(),
        ));
    }

    Ok(chains)
}

/// Remove nearly-collinear redundant vertices from a closed 2D polygon contour.
fn simplify_closed_contour(pts: &[Vec2]) -> Vec<Vec2> {
    if pts.len() < 3 {
        return pts.to_vec();
    }
    let mut dedup: Vec<Vec2> = Vec::with_capacity(pts.len());
    for &p in pts {
        let dup = dedup
            .last()
            .map(|prev| p.sub(*prev).norm() < 1e-8)
            .unwrap_or(false);
        if !dup {
            dedup.push(p);
        }
    }
    while dedup.len() > 2 {
        if let (Some(&first), Some(&last)) = (dedup.first(), dedup.last()) {
            if first.sub(last).norm() < 1e-8 {
                dedup.pop();
                continue;
            }
        }
        break;
    }
    let n = dedup.len();
    if n < 3 {
        return dedup;
    }
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let prev = dedup.get((i + n - 1) % n).copied().unwrap_or(Vec2::ZERO);
        let curr = dedup.get(i).copied().unwrap_or(Vec2::ZERO);
        let next = dedup.get((i + 1) % n).copied().unwrap_or(Vec2::ZERO);
        let d1 = curr.sub(prev);
        let d2 = next.sub(curr);
        let l1 = d1.norm();
        let l2 = d2.norm();
        if l1 < 1e-9 || l2 < 1e-9 {
            continue;
        }
        let cross_norm = d1.cross(d2).abs() / (l1 * l2);
        let dot_norm = d1.dot(d2) / (l1 * l2);
        if cross_norm < 1e-7 && dot_norm > 0.0 {
            continue;
        }
        out.push(curr);
    }
    if out.len() >= 3 {
        out
    } else {
        dedup
    }
}

/// Build BOTH the watertight 3D folded sheet-metal solid AND the exact 2D unfolded flat pattern.
pub fn build_sheet_metal(part: &SheetMetalPart) -> CadResult<SheetMetalBuildResult> {
    let chains = resolve_flange_chains(part)?;
    let w = part.base.width;
    let l = part.base.length;
    let t = part.base.thickness;

    // Ordered CCW edges around the base plate [0, W] x [0, L]
    let ccw_edges: [(WallEdge, Vec2, Vec2, Vec2, f64); 4] = [
        (
            WallEdge::NegY,
            Vec2(0.0, 0.0),
            Vec2(w, 0.0),
            Vec2(0.0, -1.0),
            w,
        ),
        (WallEdge::PosX, Vec2(w, 0.0), Vec2(w, l), Vec2(1.0, 0.0), l),
        (WallEdge::PosY, Vec2(w, l), Vec2(0.0, l), Vec2(0.0, 1.0), w),
        (
            WallEdge::NegX,
            Vec2(0.0, l),
            Vec2(0.0, 0.0),
            Vec2(-1.0, 0.0),
            l,
        ),
    ];

    // Build exact base perimeter ring segments (with optional relief split points)
    struct PerimSeg {
        p0: Vec2,
        p1: Vec2,
        out_dir: Vec2,
        flange_edge: Option<WallEdge>,
    }

    let mut perim_segs: Vec<PerimSeg> = Vec::new();
    for (edge, c0, c1, out_dir, edge_len) in ccw_edges {
        if let Some(chain) = chains.get(&edge) {
            let margin = chain.first().map(|f| f.relief_margin).unwrap_or(0.0);
            if margin > 1e-9 {
                let dir = c1.sub(c0).scale(1.0 / edge_len);
                let s0 = c0.add(dir.scale(margin));
                let s1 = c1.sub(dir.scale(margin));
                perim_segs.push(PerimSeg {
                    p0: c0,
                    p1: s0,
                    out_dir,
                    flange_edge: None,
                });
                perim_segs.push(PerimSeg {
                    p0: s0,
                    p1: s1,
                    out_dir,
                    flange_edge: Some(edge),
                });
                perim_segs.push(PerimSeg {
                    p0: s1,
                    p1: c1,
                    out_dir,
                    flange_edge: None,
                });
            } else {
                perim_segs.push(PerimSeg {
                    p0: c0,
                    p1: c1,
                    out_dir,
                    flange_edge: Some(edge),
                });
            }
        } else {
            perim_segs.push(PerimSeg {
                p0: c0,
                p1: c1,
                out_dir,
                flange_edge: None,
            });
        }
    }

    let n_ring = perim_segs.len();
    let mut vertices: Vec<Vec3> = Vec::with_capacity(n_ring * 2 + 2 + part.flanges.len() * 80);
    let mut triangles: Vec<[usize; 3]> = Vec::with_capacity(n_ring * 4 + part.flanges.len() * 120);

    // Base center hub vertices for top (+Z) and bottom (-Z) fan triangulation
    let top_center_idx = vertices.len();
    vertices.push(Vec3(0.5 * w, 0.5 * l, t));
    let bot_center_idx = vertices.len();
    vertices.push(Vec3(0.5 * w, 0.5 * l, 0.0));

    // Base perimeter ring vertices: for each segment i, p0 is ring vertex i
    let mut ring_top: Vec<usize> = Vec::with_capacity(n_ring);
    let mut ring_bot: Vec<usize> = Vec::with_capacity(n_ring);
    for seg in &perim_segs {
        ring_top.push(vertices.len());
        vertices.push(Vec3(seg.p0.0, seg.p0.1, t));
        ring_bot.push(vertices.len());
        vertices.push(Vec3(seg.p0.0, seg.p0.1, 0.0));
    }

    // Triangulate base top (+Z, CCW) and bottom (-Z, CW)
    for i in 0..n_ring {
        let j = (i + 1) % n_ring;
        if let (Some(&ti), Some(&tj), Some(&bi), Some(&bj)) = (
            ring_top.get(i),
            ring_top.get(j),
            ring_bot.get(i),
            ring_bot.get(j),
        ) {
            triangles.push([top_center_idx, ti, tj]);
            triangles.push([bot_center_idx, bj, bi]);
        }
    }

    // Analytical folded volume starts with base plate volume
    let mut analytical_folded_volume = w * l * t;
    let mut flat_raw_pts: Vec<Vec2> = Vec::new();
    let mut bend_lines: Vec<BendLine2D> = Vec::new();
    let mut bend_metrics: Vec<BendMetrics> = Vec::new();
    let mut total_bend_allowance = 0.0_f64;

    for (i, seg) in perim_segs.iter().enumerate() {
        let j = (i + 1) % n_ring;
        let (Some(&s_top0), Some(&s_bot0), Some(&e_top0), Some(&e_bot0)) = (
            ring_top.get(i),
            ring_bot.get(i),
            ring_top.get(j),
            ring_bot.get(j),
        ) else {
            continue;
        };

        let Some(edge) = seg.flange_edge else {
            // Flat vertical side wall quad (outward normal = out_dir)
            // edge_dir = p0->p1, up = +Z => edge_dir x up = out_dir
            triangles.push([s_bot0, e_bot0, e_top0]);
            triangles.push([s_bot0, e_top0, s_top0]);
            flat_raw_pts.push(seg.p0);
            continue;
        };

        let Some(chain) = chains.get(&edge) else {
            triangles.push([s_bot0, e_bot0, e_top0]);
            triangles.push([s_bot0, e_top0, s_top0]);
            flat_raw_pts.push(seg.p0);
            continue;
        };

        let span_width = seg.p1.sub(seg.p0).norm();
        let out_3d = Vec3(seg.out_dir.0, seg.out_dir.1, 0.0);
        let up_3d = Vec3(0.0, 0.0, 1.0);

        // Build 2D cross-section strip (top_pts, bot_pts) in local (out, up) plane
        let mut prof_top: Vec<Vec2> = vec![Vec2(0.0, t)];
        let mut prof_bot: Vec<Vec2> = vec![Vec2(0.0, 0.0)];
        let mut cur_dir = Vec2(1.0, 0.0);
        let mut cur_up = Vec2(0.0, 1.0);

        let mut unfold_cursor = 0.0_f64;

        for f in chain {
            let theta = f.bend_angle_deg.to_radians();
            let r = f.inner_radius;
            let segs = f.bend_segments;
            let top_cur = prof_top.last().copied().unwrap_or(Vec2(0.0, t));
            let bot_cur = prof_bot.last().copied().unwrap_or(Vec2(0.0, 0.0));

            let direction = if theta > 0.0 {
                BendDirection::Up
            } else {
                BendDirection::Down
            };

            if theta > 0.0 {
                // Bend upward: inner face is top, center = top_cur + cur_up * r
                let center = top_cur.add(cur_up.scale(r));
                for step in 1..=segs {
                    let a = theta * (step as f64) / (segs as f64);
                    let r_dir = cur_up.scale(-a.cos()).add(cur_dir.scale(a.sin()));
                    prof_top.push(center.add(r_dir.scale(r)));
                    prof_bot.push(center.add(r_dir.scale(r + t)));
                }
                let new_dir = cur_dir.scale(theta.cos()).add(cur_up.scale(theta.sin()));
                let new_up = cur_dir.scale(-theta.sin()).add(cur_up.scale(theta.cos()));
                cur_dir = new_dir;
                cur_up = new_up;
            } else {
                // Bend downward: inner face is bottom, center = bot_cur - cur_up * r
                let phi = -theta;
                let center = bot_cur.sub(cur_up.scale(r));
                for step in 1..=segs {
                    let a = phi * (step as f64) / (segs as f64);
                    let r_dir = cur_up.scale(a.cos()).add(cur_dir.scale(a.sin()));
                    prof_bot.push(center.add(r_dir.scale(r)));
                    prof_top.push(center.add(r_dir.scale(r + t)));
                }
                let new_dir = cur_dir.scale(phi.cos()).sub(cur_up.scale(phi.sin()));
                let new_up = cur_dir.scale(phi.sin()).add(cur_up.scale(phi.cos()));
                cur_dir = new_dir;
                cur_up = new_up;
            }

            // Straight flange flat leg along cur_dir
            let top_after_bend = prof_top.last().copied().unwrap_or(Vec2(0.0, t));
            let bot_after_bend = prof_bot.last().copied().unwrap_or(Vec2(0.0, 0.0));
            prof_top.push(top_after_bend.add(cur_dir.scale(f.length)));
            prof_bot.push(bot_after_bend.add(cur_dir.scale(f.length)));

            // Analytical 3D volume contribution = bend sector + flat leg
            let bend_vol = bend_sector_analytical_volume(span_width, f.bend_angle_deg, r, t)?;
            let leg_vol = span_width * f.length * t;
            analytical_folded_volume += bend_vol + leg_vol;

            // Record unfolded bend centerline at midpoint of bend allowance zone
            let center_offset = unfold_cursor + 0.5 * f.bend_allowance;
            let bl_start = seg.p0.add(seg.out_dir.scale(center_offset));
            let bl_end = seg.p1.add(seg.out_dir.scale(center_offset));
            bend_lines.push(BendLine2D {
                flange_id: f.id.clone(),
                start: bl_start,
                end: bl_end,
                direction,
                bend_angle_deg: f.bend_angle_deg,
                inner_radius: r,
                k_factor: f.k_factor,
                bend_allowance: f.bend_allowance,
            });
            bend_metrics.push(BendMetrics {
                flange_id: f.id.clone(),
                bend_angle_deg: f.bend_angle_deg,
                direction,
                inner_radius: r,
                thickness: t,
                k_factor: f.k_factor,
                neutral_radius: r + f.k_factor * t,
                bend_allowance: f.bend_allowance,
                outside_setback: f.outside_setback,
                bend_deduction: f.bend_deduction,
                flat_leg_length: f.length,
                span_width,
            });
            total_bend_allowance += f.bend_allowance;
            unfold_cursor += f.bend_allowance + f.length;
        }

        // Unfolded flat pattern tab protrusion along out_dir
        flat_raw_pts.push(seg.p0);
        flat_raw_pts.push(seg.p0.add(seg.out_dir.scale(unfold_cursor)));
        flat_raw_pts.push(seg.p1.add(seg.out_dir.scale(unfold_cursor)));

        // Emit 3D flange strip vertices & manifold triangles stitched directly onto base edge
        let m = prof_top.len();
        let mut s_top_ids = Vec::with_capacity(m);
        let mut s_bot_ids = Vec::with_capacity(m);
        let mut e_top_ids = Vec::with_capacity(m);
        let mut e_bot_ids = Vec::with_capacity(m);

        s_top_ids.push(s_top0);
        s_bot_ids.push(s_bot0);
        e_top_ids.push(e_top0);
        e_bot_ids.push(e_bot0);

        let base_s = Vec3(seg.p0.0, seg.p0.1, 0.0);
        let base_e = Vec3(seg.p1.0, seg.p1.1, 0.0);

        for k in 1..m {
            let pt = prof_top.get(k).copied().unwrap_or(Vec2::ZERO);
            let pb = prof_bot.get(k).copied().unwrap_or(Vec2::ZERO);
            let off_t = out_3d.scale(pt.0).add(up_3d.scale(pt.1));
            let off_b = out_3d.scale(pb.0).add(up_3d.scale(pb.1));

            s_top_ids.push(vertices.len());
            vertices.push(base_s.add(off_t));
            s_bot_ids.push(vertices.len());
            vertices.push(base_s.add(off_b));
            e_top_ids.push(vertices.len());
            vertices.push(base_e.add(off_t));
            e_bot_ids.push(vertices.len());
            vertices.push(base_e.add(off_b));
        }

        for k in 0..m.saturating_sub(1) {
            let (
                Some(&st0),
                Some(&st1),
                Some(&sb0),
                Some(&sb1),
                Some(&et0),
                Some(&et1),
                Some(&eb0),
                Some(&eb1),
            ) = (
                s_top_ids.get(k),
                s_top_ids.get(k + 1),
                s_bot_ids.get(k),
                s_bot_ids.get(k + 1),
                e_top_ids.get(k),
                e_top_ids.get(k + 1),
                e_bot_ids.get(k),
                e_bot_ids.get(k + 1),
            )
            else {
                continue;
            };
            // Top surface (+cur_up outward)
            triangles.push([st0, st1, et1]);
            triangles.push([st0, et1, et0]);
            // Bottom surface (-cur_up outward)
            triangles.push([sb0, eb0, eb1]);
            triangles.push([sb0, eb1, sb1]);
            // Start side face (-edge_dir outward)
            triangles.push([sb0, sb1, st1]);
            triangles.push([sb0, st1, st0]);
            // End side face (+edge_dir outward)
            triangles.push([eb0, et0, et1]);
            triangles.push([eb0, et1, eb1]);
        }

        // Free tip cap (+cur_dir outward)
        if let (Some(&sb_m), Some(&eb_m), Some(&et_m), Some(&st_m)) = (
            s_bot_ids.last(),
            e_bot_ids.last(),
            e_top_ids.last(),
            s_top_ids.last(),
        ) {
            triangles.push([sb_m, eb_m, et_m]);
            triangles.push([sb_m, et_m, st_m]);
        }
    }

    let folded_mesh = TriangleMesh {
        vertices,
        triangles,
    };
    let metrics = analyze_mesh(&folded_mesh);

    let outer_contour = simplify_closed_contour(&flat_raw_pts);
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for p in &outer_contour {
        min_x = min_x.min(p.0);
        min_y = min_y.min(p.1);
        max_x = max_x.max(p.0);
        max_y = max_y.max(p.1);
    }
    if !min_x.is_finite() {
        min_x = 0.0;
        min_y = 0.0;
        max_x = 0.0;
        max_y = 0.0;
    }

    let mut cut_perimeter = 0.0_f64;
    let cn = outer_contour.len();
    for i in 0..cn {
        let a = outer_contour.get(i).copied().unwrap_or(Vec2::ZERO);
        let b = outer_contour
            .get((i + 1) % cn)
            .copied()
            .unwrap_or(Vec2::ZERO);
        cut_perimeter += b.sub(a).norm();
    }
    let flat_area = polygon_signed_area_2d(&outer_contour).abs();

    let flat_pattern = FlatPattern2D {
        name: part.name.clone(),
        thickness: t,
        outer_contour,
        bend_lines,
        bends: bend_metrics,
        bbox_min: Vec2(min_x, min_y),
        bbox_max: Vec2(max_x, max_y),
        flat_width: (max_x - min_x).max(0.0),
        flat_length: (max_y - min_y).max(0.0),
        flat_area,
        cut_perimeter,
        total_bend_allowance,
        analytical_folded_volume,
    };

    Ok(SheetMetalBuildResult {
        folded_mesh,
        flat_pattern,
        folded_volume: metrics.volume,
        analytical_folded_volume,
        folded_watertight: metrics.watertight,
        folded_euler: metrics.euler_characteristic,
    })
}

fn escape_xml(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}

/// Export an unfolded 2D sheet-metal flat pattern as AutoCAD DXF R12 (`AC1009`) ready for laser cutting,
/// with `OUTER_CONTOUR` (solid continuous cut), `BEND_UP`/`BEND_DOWN` (dashed centerlines), `DIMENSIONS`, and `TITLE`.
pub fn export_flat_pattern_dxf(flat: &FlatPattern2D) -> CadResult<String> {
    if flat.outer_contour.len() < 3 {
        return Err(CadError::InvalidGeometry(
            "flat pattern contour must have at least 3 vertices".to_string(),
        ));
    }

    let span = flat.flat_width.max(flat.flat_length).max(10.0);
    let text_h = (span * 0.035).clamp(1.2, 6.0);
    let ext_pad = text_h * 4.5;
    let ext_min = [flat.bbox_min.0 - ext_pad, flat.bbox_min.1 - ext_pad];
    let ext_max = [flat.bbox_max.0 + ext_pad, flat.bbox_max.1 + ext_pad];

    let mut out = String::with_capacity(4096);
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

    out.push_str("0\nSECTION\n2\nTABLES\n");
    out.push_str("0\nTABLE\n2\nLTYPE\n70\n2\n");
    out.push_str("0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid cut line\n72\n65\n73\n0\n40\n0.0\n");
    out.push_str(
        "0\nLTYPE\n2\nDASHED\n70\n0\n3\nDashed bend centerline\n72\n65\n73\n2\n40\n6.0\n49\n4.0\n49\n-2.0\n",
    );
    out.push_str("0\nENDTAB\n");
    out.push_str("0\nTABLE\n2\nLAYER\n70\n5\n");
    for (name, color, ltype) in [
        ("OUTER_CONTOUR", 7, "CONTINUOUS"),
        ("BEND_UP", 1, "DASHED"),
        ("BEND_DOWN", 3, "DASHED"),
        ("DIMENSIONS", 5, "CONTINUOUS"),
        ("TITLE", 7, "CONTINUOUS"),
    ] {
        out.push_str(&format!(
            "0\nLAYER\n2\n{name}\n70\n0\n62\n{color}\n6\n{ltype}\n"
        ));
    }
    out.push_str("0\nENDTAB\n0\nENDSEC\n");

    out.push_str("0\nSECTION\n2\nENTITIES\n");
    // Laser-cut outer contour
    let n = flat.outer_contour.len();
    for i in 0..n {
        let a = flat.outer_contour.get(i).copied().unwrap_or(Vec2::ZERO);
        let b = flat
            .outer_contour
            .get((i + 1) % n)
            .copied()
            .unwrap_or(Vec2::ZERO);
        out.push_str(&format!(
            "0\nLINE\n8\nOUTER_CONTOUR\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0\n",
            a.0, a.1, b.0, b.1
        ));
    }

    // Dashed bend centerlines + bend callout annotations
    for bl in &flat.bend_lines {
        let layer = match bl.direction {
            BendDirection::Up => "BEND_UP",
            BendDirection::Down => "BEND_DOWN",
        };
        let dir_label = match bl.direction {
            BendDirection::Up => "UP",
            BendDirection::Down => "DOWN",
        };
        out.push_str(&format!(
            "0\nLINE\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0\n",
            bl.start.0, bl.start.1, bl.end.0, bl.end.1
        ));
        let mx = 0.5 * (bl.start.0 + bl.end.0);
        let my = 0.5 * (bl.start.1 + bl.end.1);
        out.push_str(&format!(
            "0\nTEXT\n8\n{layer}\n10\n{mx:.6}\n20\n{my:.6}\n30\n0.0\n40\n{:.4}\n1\n{dir_label} {:.1}deg R{:.2} K{:.2} BA={:.2}\n",
            text_h * 0.75,
            bl.bend_angle_deg.abs(),
            bl.inner_radius,
            bl.k_factor,
            bl.bend_allowance
        ));
    }

    // Overall flat-blank width & length dimensions
    let dim_y = flat.bbox_min.1 - text_h * 2.0;
    out.push_str(&format!(
        "0\nLINE\n8\nDIMENSIONS\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0\n",
        flat.bbox_min.0, dim_y, flat.bbox_max.0, dim_y
    ));
    out.push_str(&format!(
        "0\nTEXT\n8\nDIMENSIONS\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n{:.4}\n1\n{:.2} mm\n",
        0.5 * (flat.bbox_min.0 + flat.bbox_max.0),
        dim_y - text_h * 1.2,
        text_h * 0.85,
        flat.flat_width
    ));
    let dim_x = flat.bbox_max.0 + text_h * 2.0;
    out.push_str(&format!(
        "0\nLINE\n8\nDIMENSIONS\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0\n",
        dim_x, flat.bbox_min.1, dim_x, flat.bbox_max.1
    ));
    out.push_str(&format!(
        "0\nTEXT\n8\nDIMENSIONS\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n{:.4}\n1\n{:.2} mm\n",
        dim_x + text_h * 0.5,
        0.5 * (flat.bbox_min.1 + flat.bbox_max.1),
        text_h * 0.85,
        flat.flat_length
    ));

    // Title block line
    out.push_str(&format!(
        "0\nTEXT\n8\nTITLE\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n{:.4}\n1\nFLAT PATTERN: {} | t={:.2} mm | BLANK={:.2}x{:.2} mm | AREA={:.2} mm^2 | BENDS={}\n",
        flat.bbox_min.0,
        flat.bbox_max.1 + text_h * 1.6,
        text_h,
        flat.name.replace(['\r', '\n'], " "),
        flat.thickness,
        flat.flat_width,
        flat.flat_length,
        flat.flat_area,
        flat.bend_lines.len()
    ));
    out.push_str("0\nENDSEC\n0\nEOF\n");
    Ok(out)
}

/// Export an unfolded 2D sheet-metal flat pattern as standalone SVG with solid cut outline,
/// dashed bend centerlines, overall dimensions, and sheet-metal manufacturing title block.
pub fn export_flat_pattern_svg(flat: &FlatPattern2D) -> CadResult<String> {
    if flat.outer_contour.len() < 3 {
        return Err(CadError::InvalidGeometry(
            "flat pattern contour must have at least 3 vertices".to_string(),
        ));
    }
    let svg_w = 840.0_f64;
    let svg_h = 594.0_f64;
    let margin = 24.0_f64;
    let title_h = 58.0_f64;
    let draw_w = svg_w - 2.0 * margin - 120.0;
    let draw_h = svg_h - 2.0 * margin - title_h - 90.0;
    let span_x = flat.flat_width.max(1e-3);
    let span_y = flat.flat_length.max(1e-3);
    let scale = (draw_w / span_x).min(draw_h / span_y);

    let mid_x = 0.5 * (flat.bbox_min.0 + flat.bbox_max.0);
    let mid_y = 0.5 * (flat.bbox_min.1 + flat.bbox_max.1);
    let cx = svg_w * 0.48;
    let cy = (svg_h - title_h) * 0.48;
    let map = |p: Vec2| -> (f64, f64) { (cx + (p.0 - mid_x) * scale, cy - (p.1 - mid_y) * scale) };

    let mut out = String::with_capacity(4096);
    out.push_str(&format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{svg_w:.1}\" height=\"{svg_h:.1}\" viewBox=\"0 0 {svg_w:.1} {svg_h:.1}\">\n"
    ));
    out.push_str("  <style>\n");
    out.push_str("    .bg { fill: #ffffff; }\n");
    out.push_str("    .border { fill: none; stroke: #000000; stroke-width: 1.4; }\n");
    out.push_str("    .cut { fill: #f5f7fa; stroke: #000000; stroke-width: 1.6; }\n");
    out.push_str("    .bend-up { stroke: #cc2222; stroke-width: 1.2; stroke-dasharray: 6 3; }\n");
    out.push_str("    .bend-down { stroke: #117733; stroke-width: 1.2; stroke-dasharray: 6 3; }\n");
    out.push_str("    .dim { stroke: #0055aa; stroke-width: 0.9; }\n");
    out.push_str("    .label { font-family: monospace; font-size: 11px; fill: #000000; }\n");
    out.push_str("    .dimtext { font-family: monospace; font-size: 10px; fill: #0055aa; }\n");
    out.push_str("    .bendtext { font-family: monospace; font-size: 9px; fill: #aa1111; }\n");
    out.push_str("  </style>\n");
    out.push_str(&format!(
        "  <rect class=\"bg\" x=\"0\" y=\"0\" width=\"{svg_w:.1}\" height=\"{svg_h:.1}\"/>\n"
    ));
    out.push_str(&format!(
        "  <rect class=\"border\" x=\"{margin:.1}\" y=\"{margin:.1}\" width=\"{:.1}\" height=\"{:.1}\"/>\n",
        svg_w - 2.0 * margin,
        svg_h - 2.0 * margin
    ));

    // Outer laser-cut polygon
    let mut pts_attr = String::new();
    for (idx, &p) in flat.outer_contour.iter().enumerate() {
        let (sx, sy) = map(p);
        if idx > 0 {
            pts_attr.push(' ');
        }
        pts_attr.push_str(&format!("{sx:.2},{sy:.2}"));
    }
    out.push_str(&format!(
        "  <polygon class=\"cut\" points=\"{pts_attr}\"/>\n"
    ));

    // Dashed bend centerlines
    for bl in &flat.bend_lines {
        let (x1, y1) = map(bl.start);
        let (x2, y2) = map(bl.end);
        let (cls, dir_lbl) = match bl.direction {
            BendDirection::Up => ("bend-up", "UP"),
            BendDirection::Down => ("bend-down", "DOWN"),
        };
        out.push_str(&format!(
            "  <line class=\"{cls}\" x1=\"{x1:.2}\" y1=\"{y1:.2}\" x2=\"{x2:.2}\" y2=\"{y2:.2}\"/>\n"
        ));
        out.push_str(&format!(
            "  <text class=\"bendtext\" x=\"{:.2}\" y=\"{:.2}\" text-anchor=\"middle\">{dir_lbl} {:.1}deg R{:.1} BA={:.2}</text>\n",
            0.5 * (x1 + x2),
            0.5 * (y1 + y2) - 4.0,
            bl.bend_angle_deg.abs(),
            bl.inner_radius,
            bl.bend_allowance
        ));
    }

    // Overall flat blank dimensions
    let (lx, by) = map(flat.bbox_min);
    let (rx, ty) = map(flat.bbox_max);
    let dim_y = by + 18.0;
    out.push_str(&format!(
        "  <line class=\"dim\" x1=\"{lx:.2}\" y1=\"{dim_y:.2}\" x2=\"{rx:.2}\" y2=\"{dim_y:.2}\"/>\n"
    ));
    out.push_str(&format!(
        "  <text class=\"dimtext\" x=\"{:.2}\" y=\"{:.2}\" text-anchor=\"middle\">{:.2} mm</text>\n",
        0.5 * (lx + rx),
        dim_y + 13.0,
        flat.flat_width
    ));
    let dim_x = rx + 18.0;
    out.push_str(&format!(
        "  <line class=\"dim\" x1=\"{dim_x:.2}\" y1=\"{ty:.2}\" x2=\"{dim_x:.2}\" y2=\"{by:.2}\"/>\n"
    ));
    out.push_str(&format!(
        "  <text class=\"dimtext\" x=\"{:.2}\" y=\"{:.2}\">{:.2} mm</text>\n",
        dim_x + 5.0,
        0.5 * (ty + by) + 3.0,
        flat.flat_length
    ));

    // Title block
    let tb_y = svg_h - margin - title_h;
    out.push_str(&format!(
        "  <rect class=\"border\" x=\"{margin:.1}\" y=\"{tb_y:.1}\" width=\"{:.1}\" height=\"{title_h:.1}\"/>\n",
        svg_w - 2.0 * margin
    ));
    out.push_str(&format!(
        "  <text class=\"label\" x=\"{:.1}\" y=\"{:.1}\">SHEET METAL FLAT PATTERN: {} | THICKNESS: {:.2} mm | BENDS: {} | SCALE: {:.3}:1</text>\n",
        margin + 10.0,
        tb_y + 22.0,
        escape_xml(&flat.name),
        flat.thickness,
        flat.bend_lines.len(),
        scale
    ));
    out.push_str(&format!(
        "  <text class=\"label\" x=\"{:.1}\" y=\"{:.1}\">BLANK: {:.2} x {:.2} mm | FLAT AREA: {:.2} mm^2 | CUT PERIMETER: {:.2} mm | TOTAL BA: {:.2} mm</text>\n",
        margin + 10.0,
        tb_y + 44.0,
        flat.flat_width,
        flat.flat_length,
        flat.flat_area,
        flat.cut_perimeter,
        flat.total_bend_allowance
    ));
    out.push_str("</svg>\n");
    Ok(out)
}

use crate::error::{CadError, CadResult};
use crate::math::{polygon_signed_area_2d, Vec2, Vec3};
use crate::mesh::{analyze_mesh, TriangleMesh};
use crate::nest::{
    export_nest_dxf, export_nest_svg, nest_parts, NestHeuristic, NestJobSpec, NestPartSpec,
    NestReport, RotationPolicy, StockSheetPreset, StockSheetSpec,
};
use crate::sheetmetal::{
    bend_allowance, bend_deduction, outside_setback, BendDirection, BendLine2D, BendMetrics,
    FlatPattern2D,
};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

fn default_k_factor() -> f64 {
    0.40
}

fn default_bend_segments() -> usize {
    12
}

fn default_lid_clearance() -> f64 {
    0.5
}

fn default_laser_kerf() -> f64 {
    0.5
}

fn default_batch_quantity() -> usize {
    1
}

fn default_stock_sheet() -> StockSheetSpec {
    StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 10.0)
}

fn validate_positive(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() || v <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    Ok(())
}

fn validate_non_negative(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() || v < 0.0 {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: "must be finite and >= 0".to_string(),
        });
    }
    Ok(())
}

/// Parametric specification for a bent sheet-metal U-channel enclosure + matching top lid.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SheetMetalEnclosureSpec {
    pub name: String,
    /// Outer width of the U-channel base across the bend axis (mm, X direction).
    pub outer_width_mm: f64,
    /// Outer length of the U-channel along the bend axis (mm, Y direction).
    pub outer_length_mm: f64,
    /// Outer height of the U-channel sidewalls (mm, Z direction).
    pub outer_height_mm: f64,
    /// Uniform sheet-metal gauge thickness `t` (mm).
    pub thickness_mm: f64,
    /// Inner bend radius `R` (mm).
    pub bend_radius_mm: f64,
    /// Neutral-axis bend K-factor in `[0.0, 1.0]` (default `0.40`).
    #[serde(default = "default_k_factor")]
    pub k_factor: f64,
    /// Corner bend-relief notch width along bend axis (mm, `0.0` disables reliefs).
    #[serde(default)]
    pub bend_relief_width_mm: f64,
    /// Corner bend-relief notch depth across bend line (mm, `0.0` disables reliefs).
    #[serde(default)]
    pub bend_relief_depth_mm: f64,
    /// Outward top mounting flange width on both body sidewalls (mm, `0.0` disables flanges).
    #[serde(default)]
    pub mounting_flange_width_mm: f64,
    /// Circular mounting hole diameter on each mounting flange (mm).
    #[serde(default)]
    pub mounting_hole_diameter_mm: f64,
    /// Number of circular mounting holes per mounting flange (`0` disables holes).
    #[serde(default)]
    pub mounting_holes_per_flange: usize,
    /// Number of ventilation slots per body sidewall (`0` disables vent slots).
    #[serde(default)]
    pub vent_slot_count: usize,
    /// Ventilation slot width along Y-axis (mm).
    #[serde(default)]
    pub vent_slot_width_mm: f64,
    /// Ventilation slot height along Z-axis (mm).
    #[serde(default)]
    pub vent_slot_height_mm: f64,
    /// Fit clearance per side between lid inner wall and body outer wall (mm, default `0.5`).
    #[serde(default = "default_lid_clearance")]
    pub lid_clearance_mm: f64,
    /// Downward wrap-around lip height on the top lid (mm).
    pub lid_lip_height_mm: f64,
    /// Angular tessellation segments per 90° bend arc (min `4`, default `12`).
    #[serde(default = "default_bend_segments")]
    pub bend_segments: usize,
    /// Laser-cut nesting stock sheet specification.
    #[serde(default = "default_stock_sheet")]
    pub stock_sheet: StockSheetSpec,
    /// Laser kerf clearance between nested blanks (mm, default `0.5`).
    #[serde(default = "default_laser_kerf")]
    pub laser_kerf_mm: f64,
    /// Number of complete enclosure sets (`body + lid`) to nest on stock sheets (default `1`).
    #[serde(default = "default_batch_quantity")]
    pub batch_quantity: usize,
}

/// 2D circular cutout on an unfolded sheet-metal flat pattern.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FlatCircleCutout2D {
    pub layer: String,
    pub center: Vec2,
    pub radius: f64,
}

/// 2D rectangular slot cutout on an unfolded sheet-metal flat pattern.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FlatRectCutout2D {
    pub layer: String,
    pub min: Vec2,
    pub max: Vec2,
}

/// Summary metrics for the generated parametric sheet-metal enclosure & nested layout.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct EnclosureSummaryReport {
    pub name: String,
    pub bend_allowance_90_mm: f64,
    pub outside_setback_90_mm: f64,
    pub bend_deduction_90_mm: f64,
    pub body_flat_width_mm: f64,
    pub body_flat_length_mm: f64,
    pub lid_flat_width_mm: f64,
    pub lid_flat_length_mm: f64,
    pub body_volume_mm3: f64,
    pub lid_volume_mm3: f64,
    pub body_watertight: bool,
    pub lid_watertight: bool,
    pub assembly_watertight: bool,
    pub body_euler: i64,
    pub lid_euler: i64,
    pub total_mounting_holes: usize,
    pub total_vent_slots: usize,
    pub bend_relief_count: usize,
    pub nest_sheets_used: usize,
    pub nest_utilization_pct: f64,
    pub nest_zero_overlaps: bool,
    pub nest_within_bounds: bool,
}

/// Complete parametric sheet-metal enclosure deliverable:
/// watertight 3D body/lid/assembly meshes, K-factor flat patterns, DXF R12 drawings, and nested layout.
#[derive(Debug, Clone)]
pub struct EnclosureBuildResult {
    pub report: EnclosureSummaryReport,
    pub body_mesh: TriangleMesh,
    pub lid_mesh: TriangleMesh,
    pub assembly_mesh: TriangleMesh,
    pub body_flat: FlatPattern2D,
    pub lid_flat: FlatPattern2D,
    pub body_holes_2d: Vec<FlatCircleCutout2D>,
    pub body_vents_2d: Vec<FlatRectCutout2D>,
    pub body_dxf: String,
    pub lid_dxf: String,
    pub nest_report: NestReport,
    pub nested_dxf: String,
    pub nested_svg: String,
}

/// 1D cross-section strip profile vertex in `(x, z)` along outer and inner sheet faces.
#[derive(Debug, Clone, Copy)]
struct ProfileStation {
    outer: Vec2,
    inner: Vec2,
}

/// Feature cut into a flat segment between two profile stations.
#[derive(Debug, Clone)]
enum PanelFeature {
    None,
    RectSlots {
        s_lo: f64,
        s_hi: f64,
        y_intervals: Vec<(f64, f64)>,
    },
    CircleHoles {
        s_lo: f64,
        s_hi: f64,
        radius: f64,
        y_intervals: Vec<(f64, f64)>,
    },
}

#[derive(Debug, Clone)]
struct StripSegment {
    stations: Vec<ProfileStation>,
    feature: PanelFeature,
}

fn lerp_vec2(a: Vec2, b: Vec2, t: f64) -> Vec2 {
    Vec2(a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)
}

fn p3(xz: Vec2, y: f64) -> Vec3 {
    Vec3(xz.0, y, xz.1)
}

/// Build a guaranteed-watertight 3D bent sheet-metal extrusion from a connected sequence of
/// cross-section segments (flat plates + 90° bend arcs) with optional exact through-holes and
/// rectangular vent slots carved into flat segments (zero T-junctions, exact Euler = 2 - 2*g).
///
/// Adjacent segments share exact 2-vertex boundary edges `(y = 0, y = length_y)`, while perforated
/// flat panels independently refine their interior bands using their own exact feature `y_intervals`
/// bridged to the 2-vertex seams via strictly positive-area zero-T-junction triangle fans.
fn build_perforated_extruded_strip(
    segments: &[StripSegment],
    length_y: f64,
) -> CadResult<TriangleMesh> {
    if segments.is_empty() {
        return Err(CadError::InvalidGeometry(
            "enclosure strip requires at least one segment".to_string(),
        ));
    }

    let mut vertices: Vec<Vec3> = Vec::new();
    let mut triangles: Vec<[usize; 3]> = Vec::new();

    let push_v = |verts: &mut Vec<Vec3>, v: Vec3| -> usize {
        let idx = verts.len();
        verts.push(v);
        idx
    };

    let mut boundary_outer: Vec<[usize; 2]> = Vec::with_capacity(segments.len() + 1);
    let mut boundary_inner: Vec<[usize; 2]> = Vec::with_capacity(segments.len() + 1);

    for (seg_idx, seg) in segments.iter().enumerate() {
        if seg.stations.len() < 2 {
            return Err(CadError::InvalidGeometry(
                "each strip segment must have at least 2 profile stations".to_string(),
            ));
        }
        if seg_idx == 0 {
            let st0 = seg.stations.first().copied().ok_or_else(|| {
                CadError::InvalidGeometry("missing initial profile station".to_string())
            })?;
            boundary_outer.push([
                push_v(&mut vertices, p3(st0.outer, 0.0)),
                push_v(&mut vertices, p3(st0.outer, length_y)),
            ]);
            boundary_inner.push([
                push_v(&mut vertices, p3(st0.inner, 0.0)),
                push_v(&mut vertices, p3(st0.inner, length_y)),
            ]);
        }
        let st_last =
            seg.stations.last().copied().ok_or_else(|| {
                CadError::InvalidGeometry("missing end profile station".to_string())
            })?;
        boundary_outer.push([
            push_v(&mut vertices, p3(st_last.outer, 0.0)),
            push_v(&mut vertices, p3(st_last.outer, length_y)),
        ]);
        boundary_inner.push([
            push_v(&mut vertices, p3(st_last.inner, 0.0)),
            push_v(&mut vertices, p3(st_last.inner, length_y)),
        ]);
    }

    let mut cap_start_outer: Vec<usize> = Vec::new();
    let mut cap_start_inner: Vec<usize> = Vec::new();
    let mut cap_end_outer: Vec<usize> = Vec::new();
    let mut cap_end_inner: Vec<usize> = Vec::new();

    if let (Some(&[os, oe]), Some(&[is_, ie])) = (boundary_outer.first(), boundary_inner.first()) {
        cap_start_outer.push(os);
        cap_end_outer.push(oe);
        cap_start_inner.push(is_);
        cap_end_inner.push(ie);
    }

    let emit_quad_oriented = |tris: &mut Vec<[usize; 3]>,
                              verts: &[Vec3],
                              a: usize,
                              b: usize,
                              c: usize,
                              d: usize,
                              desired_n: Vec3| {
        if let (Some(&va), Some(&vb), Some(&vc)) = (verts.get(a), verts.get(b), verts.get(c)) {
            let n = Vec3(vb.0 - va.0, vb.1 - va.1, vb.2 - va.2).cross(Vec3(
                vc.0 - va.0,
                vc.1 - va.1,
                vc.2 - va.2,
            ));
            if n.dot(desired_n) >= 0.0 {
                tris.push([a, b, c]);
                tris.push([a, c, d]);
            } else {
                tris.push([a, c, b]);
                tris.push([a, d, c]);
            }
        }
    };

    let emit_tri_oriented = |tris: &mut Vec<[usize; 3]>,
                             verts: &[Vec3],
                             a: usize,
                             b: usize,
                             c: usize,
                             desired_n: Vec3| {
        if let (Some(&va), Some(&vb), Some(&vc)) = (verts.get(a), verts.get(b), verts.get(c)) {
            let n = Vec3(vb.0 - va.0, vb.1 - va.1, vb.2 - va.2).cross(Vec3(
                vc.0 - va.0,
                vc.1 - va.1,
                vc.2 - va.2,
            ));
            if n.dot(desired_n) >= 0.0 {
                tris.push([a, b, c]);
            } else {
                tris.push([a, c, b]);
            }
        }
    };

    let emit_edge_to_grid_fan = |tris: &mut Vec<[usize; 3]>,
                                 verts: &[Vec3],
                                 edge_pair: [usize; 2],
                                 grid_ring: &[usize],
                                 desired_n: Vec3| {
        let m = grid_ring.len();
        if m < 2 {
            return;
        }
        let a0 = edge_pair[0];
        let a1 = edge_pair[1];
        for j in 0..(m - 1) {
            if let (Some(&p0), Some(&p1)) = (grid_ring.get(j), grid_ring.get(j + 1)) {
                emit_tri_oriented(tris, verts, a0, p0, p1, desired_n);
            }
        }
        if let Some(&p_last) = grid_ring.last() {
            emit_tri_oriented(tris, verts, a0, p_last, a1, desired_n);
        }
    };

    for (seg_idx, seg) in segments.iter().enumerate() {
        let start_o = boundary_outer
            .get(seg_idx)
            .copied()
            .ok_or_else(|| CadError::InvalidGeometry("missing segment start ring".to_string()))?;
        let start_i = boundary_inner
            .get(seg_idx)
            .copied()
            .ok_or_else(|| CadError::InvalidGeometry("missing segment start ring".to_string()))?;
        let end_o = boundary_outer
            .get(seg_idx + 1)
            .copied()
            .ok_or_else(|| CadError::InvalidGeometry("missing segment end ring".to_string()))?;
        let end_i = boundary_inner
            .get(seg_idx + 1)
            .copied()
            .ok_or_else(|| CadError::InvalidGeometry("missing segment end ring".to_string()))?;

        match &seg.feature {
            PanelFeature::None => {
                let m = seg.stations.len();
                let mut rings_o: Vec<[usize; 2]> = Vec::with_capacity(m);
                let mut rings_i: Vec<[usize; 2]> = Vec::with_capacity(m);
                rings_o.push(start_o);
                rings_i.push(start_i);

                for st in seg.stations.iter().take(m - 1).skip(1) {
                    let ro = [
                        push_v(&mut vertices, p3(st.outer, 0.0)),
                        push_v(&mut vertices, p3(st.outer, length_y)),
                    ];
                    let ri = [
                        push_v(&mut vertices, p3(st.inner, 0.0)),
                        push_v(&mut vertices, p3(st.inner, length_y)),
                    ];
                    cap_start_outer.push(ro[0]);
                    cap_end_outer.push(ro[1]);
                    cap_start_inner.push(ri[0]);
                    cap_end_inner.push(ri[1]);
                    rings_o.push(ro);
                    rings_i.push(ri);
                }

                cap_start_outer.push(end_o[0]);
                cap_end_outer.push(end_o[1]);
                cap_start_inner.push(end_i[0]);
                cap_end_inner.push(end_i[1]);
                rings_o.push(end_o);
                rings_i.push(end_i);

                for k in 0..(m - 1) {
                    let st_a =
                        seg.stations.get(k).copied().ok_or_else(|| {
                            CadError::InvalidGeometry("missing station".to_string())
                        })?;
                    let st_b =
                        seg.stations.get(k + 1).copied().ok_or_else(|| {
                            CadError::InvalidGeometry("missing station".to_string())
                        })?;
                    let mid_o = lerp_vec2(st_a.outer, st_b.outer, 0.5);
                    let mid_i = lerp_vec2(st_a.inner, st_b.inner, 0.5);
                    let n_out = Vec3(mid_o.0 - mid_i.0, 0.0, mid_o.1 - mid_i.1);
                    let n_in = n_out.scale(-1.0);

                    if let (Some(&ro0), Some(&ro1), Some(&ri0), Some(&ri1)) = (
                        rings_o.get(k),
                        rings_o.get(k + 1),
                        rings_i.get(k),
                        rings_i.get(k + 1),
                    ) {
                        emit_quad_oriented(
                            &mut triangles,
                            &vertices,
                            ro0[0],
                            ro1[0],
                            ro1[1],
                            ro0[1],
                            n_out,
                        );
                        emit_quad_oriented(
                            &mut triangles,
                            &vertices,
                            ri0[0],
                            ri1[0],
                            ri1[1],
                            ri0[1],
                            n_in,
                        );
                    }
                }
            }
            PanelFeature::RectSlots {
                s_lo,
                s_hi,
                y_intervals,
            } => {
                let seg_y_grid = build_y_grid(length_y, y_intervals);
                let ny = seg_y_grid.len();
                let st0 = seg.stations.first().copied().ok_or_else(|| {
                    CadError::InvalidGeometry("missing flat start station".to_string())
                })?;
                let st1 = seg.stations.last().copied().ok_or_else(|| {
                    CadError::InvalidGeometry("missing flat end station".to_string())
                })?;
                let st_lo = ProfileStation {
                    outer: lerp_vec2(st0.outer, st1.outer, *s_lo),
                    inner: lerp_vec2(st0.inner, st1.inner, *s_lo),
                };
                let st_hi = ProfileStation {
                    outer: lerp_vec2(st0.outer, st1.outer, *s_hi),
                    inner: lerp_vec2(st0.inner, st1.inner, *s_hi),
                };

                let mut lo_o = Vec::with_capacity(ny);
                let mut lo_i = Vec::with_capacity(ny);
                let mut hi_o = Vec::with_capacity(ny);
                let mut hi_i = Vec::with_capacity(ny);
                for &y in &seg_y_grid {
                    lo_o.push(push_v(&mut vertices, p3(st_lo.outer, y)));
                    lo_i.push(push_v(&mut vertices, p3(st_lo.inner, y)));
                    hi_o.push(push_v(&mut vertices, p3(st_hi.outer, y)));
                    hi_i.push(push_v(&mut vertices, p3(st_hi.inner, y)));
                }

                for (ro, ri) in [(&lo_o, &lo_i), (&hi_o, &hi_i)] {
                    if let (Some(&os), Some(&oe), Some(&is_), Some(&ie)) =
                        (ro.first(), ro.last(), ri.first(), ri.last())
                    {
                        cap_start_outer.push(os);
                        cap_end_outer.push(oe);
                        cap_start_inner.push(is_);
                        cap_end_inner.push(ie);
                    }
                }
                cap_start_outer.push(end_o[0]);
                cap_end_outer.push(end_o[1]);
                cap_start_inner.push(end_i[0]);
                cap_end_inner.push(end_i[1]);

                let n_out = Vec3(st0.outer.0 - st0.inner.0, 0.0, st0.outer.1 - st0.inner.1);
                let n_in = n_out.scale(-1.0);
                let dir_s = Vec3(st1.outer.0 - st0.outer.0, 0.0, st1.outer.1 - st0.outer.1);

                emit_edge_to_grid_fan(&mut triangles, &vertices, start_o, &lo_o, n_out);
                emit_edge_to_grid_fan(&mut triangles, &vertices, start_i, &lo_i, n_in);
                emit_edge_to_grid_fan(&mut triangles, &vertices, end_o, &hi_o, n_out);
                emit_edge_to_grid_fan(&mut triangles, &vertices, end_i, &hi_i, n_in);

                for j in 0..(ny - 1) {
                    let y0 = seg_y_grid.get(j).copied().unwrap_or(0.0);
                    let y1 = seg_y_grid.get(j + 1).copied().unwrap_or(0.0);
                    let y_mid = 0.5 * (y0 + y1);
                    let is_slot = y_intervals
                        .iter()
                        .any(|&(a, b)| y_mid > a + 1e-6 && y_mid < b - 1e-6);

                    if let (
                        Some(&o00),
                        Some(&o10),
                        Some(&o11),
                        Some(&o01),
                        Some(&i00),
                        Some(&i10),
                        Some(&i11),
                        Some(&i01),
                    ) = (
                        lo_o.get(j),
                        hi_o.get(j),
                        hi_o.get(j + 1),
                        lo_o.get(j + 1),
                        lo_i.get(j),
                        hi_i.get(j),
                        hi_i.get(j + 1),
                        lo_i.get(j + 1),
                    ) {
                        if !is_slot {
                            emit_quad_oriented(
                                &mut triangles,
                                &vertices,
                                o00,
                                o10,
                                o11,
                                o01,
                                n_out,
                            );
                            emit_quad_oriented(&mut triangles, &vertices, i00, i10, i11, i01, n_in);
                        } else {
                            emit_quad_oriented(
                                &mut triangles,
                                &vertices,
                                o00,
                                o01,
                                i01,
                                i00,
                                dir_s,
                            );
                            emit_quad_oriented(
                                &mut triangles,
                                &vertices,
                                o10,
                                i10,
                                i11,
                                o11,
                                dir_s.scale(-1.0),
                            );
                            emit_quad_oriented(
                                &mut triangles,
                                &vertices,
                                o00,
                                i00,
                                i10,
                                o10,
                                Vec3(0.0, 1.0, 0.0),
                            );
                            emit_quad_oriented(
                                &mut triangles,
                                &vertices,
                                o01,
                                o11,
                                i11,
                                i01,
                                Vec3(0.0, -1.0, 0.0),
                            );
                        }
                    }
                }
            }
            PanelFeature::CircleHoles {
                s_lo,
                s_hi,
                radius,
                y_intervals,
            } => {
                let seg_y_grid = build_y_grid(length_y, y_intervals);
                let ny = seg_y_grid.len();
                let st0 = seg.stations.first().copied().ok_or_else(|| {
                    CadError::InvalidGeometry("missing flat start station".to_string())
                })?;
                let st1 = seg.stations.last().copied().ok_or_else(|| {
                    CadError::InvalidGeometry("missing flat end station".to_string())
                })?;
                let st_lo = ProfileStation {
                    outer: lerp_vec2(st0.outer, st1.outer, *s_lo),
                    inner: lerp_vec2(st0.inner, st1.inner, *s_lo),
                };
                let st_hi = ProfileStation {
                    outer: lerp_vec2(st0.outer, st1.outer, *s_hi),
                    inner: lerp_vec2(st0.inner, st1.inner, *s_hi),
                };

                let mut lo_o = Vec::with_capacity(ny);
                let mut lo_i = Vec::with_capacity(ny);
                let mut hi_o = Vec::with_capacity(ny);
                let mut hi_i = Vec::with_capacity(ny);
                for &y in &seg_y_grid {
                    lo_o.push(push_v(&mut vertices, p3(st_lo.outer, y)));
                    lo_i.push(push_v(&mut vertices, p3(st_lo.inner, y)));
                    hi_o.push(push_v(&mut vertices, p3(st_hi.outer, y)));
                    hi_i.push(push_v(&mut vertices, p3(st_hi.inner, y)));
                }

                for (ro, ri) in [(&lo_o, &lo_i), (&hi_o, &hi_i)] {
                    if let (Some(&os), Some(&oe), Some(&is_), Some(&ie)) =
                        (ro.first(), ro.last(), ri.first(), ri.last())
                    {
                        cap_start_outer.push(os);
                        cap_end_outer.push(oe);
                        cap_start_inner.push(is_);
                        cap_end_inner.push(ie);
                    }
                }
                cap_start_outer.push(end_o[0]);
                cap_end_outer.push(end_o[1]);
                cap_start_inner.push(end_i[0]);
                cap_end_inner.push(end_i[1]);

                let n_out = Vec3(st0.outer.0 - st0.inner.0, 0.0, st0.outer.1 - st0.inner.1);
                let n_in = n_out.scale(-1.0);
                let u_vec_2d = Vec2(st1.outer.0 - st0.outer.0, st1.outer.1 - st0.outer.1);
                let seg_len = u_vec_2d.norm().max(1e-12);
                let u_dir_2d = Vec2(u_vec_2d.0 / seg_len, u_vec_2d.1 / seg_len);

                emit_edge_to_grid_fan(&mut triangles, &vertices, start_o, &lo_o, n_out);
                emit_edge_to_grid_fan(&mut triangles, &vertices, start_i, &lo_i, n_in);
                emit_edge_to_grid_fan(&mut triangles, &vertices, end_o, &hi_o, n_out);
                emit_edge_to_grid_fan(&mut triangles, &vertices, end_i, &hi_i, n_in);

                for j in 0..(ny - 1) {
                    let y0 = seg_y_grid.get(j).copied().unwrap_or(0.0);
                    let y1 = seg_y_grid.get(j + 1).copied().unwrap_or(0.0);
                    let y_mid = 0.5 * (y0 + y1);
                    let is_hole = y_intervals
                        .iter()
                        .any(|&(a, b)| y_mid > a + 1e-6 && y_mid < b - 1e-6);

                    if let (
                        Some(&c0_o),
                        Some(&c1_o),
                        Some(&c2_o),
                        Some(&c3_o),
                        Some(&c0_i),
                        Some(&c1_i),
                        Some(&c2_i),
                        Some(&c3_i),
                    ) = (
                        lo_o.get(j),
                        hi_o.get(j),
                        hi_o.get(j + 1),
                        lo_o.get(j + 1),
                        lo_i.get(j),
                        hi_i.get(j),
                        hi_i.get(j + 1),
                        lo_i.get(j + 1),
                    ) {
                        if !is_hole {
                            emit_quad_oriented(
                                &mut triangles,
                                &vertices,
                                c0_o,
                                c1_o,
                                c2_o,
                                c3_o,
                                n_out,
                            );
                            emit_quad_oriented(
                                &mut triangles,
                                &vertices,
                                c0_i,
                                c1_i,
                                c2_i,
                                c3_i,
                                n_in,
                            );
                        } else {
                            let s_mid = 0.5 * (*s_lo + *s_hi);
                            let center_o = lerp_vec2(st0.outer, st1.outer, s_mid);
                            let center_i = lerp_vec2(st0.inner, st1.inner, s_mid);
                            let n_circ = 16usize;
                            let mut ring_o = Vec::with_capacity(n_circ);
                            let mut ring_i = Vec::with_capacity(n_circ);
                            for k in 0..n_circ {
                                let ang = -0.75 * PI + 2.0 * PI * (k as f64) / (n_circ as f64);
                                let du = radius * ang.cos();
                                let dy = radius * ang.sin();
                                let po = Vec2(
                                    center_o.0 + u_dir_2d.0 * du,
                                    center_o.1 + u_dir_2d.1 * du,
                                );
                                let pi_ = Vec2(
                                    center_i.0 + u_dir_2d.0 * du,
                                    center_i.1 + u_dir_2d.1 * du,
                                );
                                ring_o.push(push_v(&mut vertices, p3(po, y_mid + dy)));
                                ring_i.push(push_v(&mut vertices, p3(pi_, y_mid + dy)));
                            }

                            for (c0, c1, c2, c3, ring, normal) in [
                                (c0_o, c1_o, c2_o, c3_o, &ring_o, n_out),
                                (c0_i, c1_i, c2_i, c3_i, &ring_i, n_in),
                            ] {
                                let corners = [c0, c1, c2, c3];
                                for q in 0..4 {
                                    let ca = corners[q];
                                    let cb = corners[(q + 1) % 4];
                                    let k0 = q * 4;
                                    let k1 = (k0 + 1) % n_circ;
                                    let k2 = (k0 + 2) % n_circ;
                                    let k3 = (k0 + 3) % n_circ;
                                    let k4 = (k0 + 4) % n_circ;
                                    if let (
                                        Some(&p0),
                                        Some(&p1),
                                        Some(&p2),
                                        Some(&p3_),
                                        Some(&p4),
                                    ) = (
                                        ring.get(k0),
                                        ring.get(k1),
                                        ring.get(k2),
                                        ring.get(k3),
                                        ring.get(k4),
                                    ) {
                                        emit_tri_oriented(
                                            &mut triangles,
                                            &vertices,
                                            ca,
                                            cb,
                                            p2,
                                            normal,
                                        );
                                        emit_tri_oriented(
                                            &mut triangles,
                                            &vertices,
                                            ca,
                                            p2,
                                            p1,
                                            normal,
                                        );
                                        emit_tri_oriented(
                                            &mut triangles,
                                            &vertices,
                                            ca,
                                            p1,
                                            p0,
                                            normal,
                                        );
                                        emit_tri_oriented(
                                            &mut triangles,
                                            &vertices,
                                            cb,
                                            p4,
                                            p3_,
                                            normal,
                                        );
                                        emit_tri_oriented(
                                            &mut triangles,
                                            &vertices,
                                            cb,
                                            p3_,
                                            p2,
                                            normal,
                                        );
                                    }
                                }
                            }

                            let center_3d = p3(center_o, y_mid);
                            for k in 0..n_circ {
                                let kn = (k + 1) % n_circ;
                                if let (Some(&oa), Some(&ob), Some(&ib), Some(&ia)) =
                                    (ring_o.get(k), ring_o.get(kn), ring_i.get(kn), ring_i.get(k))
                                {
                                    let va = vertices.get(oa).copied().unwrap_or(Vec3::ZERO);
                                    let vb = vertices.get(ob).copied().unwrap_or(Vec3::ZERO);
                                    let mid = Vec3(
                                        0.5 * (va.0 + vb.0),
                                        0.5 * (va.1 + vb.1),
                                        0.5 * (va.2 + vb.2),
                                    );
                                    let inward_n = Vec3(
                                        center_3d.0 - mid.0,
                                        center_3d.1 - mid.1,
                                        center_3d.2 - mid.2,
                                    );
                                    emit_quad_oriented(
                                        &mut triangles,
                                        &vertices,
                                        oa,
                                        ob,
                                        ib,
                                        ia,
                                        inward_n,
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    if let (Some(&so), Some(&si), Some(first_seg)) = (
        boundary_outer.first(),
        boundary_inner.first(),
        segments.first(),
    ) {
        if let (Some(st0), Some(st1)) = (first_seg.stations.first(), first_seg.stations.get(1)) {
            let n_start = Vec3(st0.outer.0 - st1.outer.0, 0.0, st0.outer.1 - st1.outer.1);
            emit_quad_oriented(
                &mut triangles,
                &vertices,
                so[0],
                si[0],
                si[1],
                so[1],
                n_start,
            );
        }
    }
    if let (Some(&eo), Some(&ei), Some(last_seg)) = (
        boundary_outer.last(),
        boundary_inner.last(),
        segments.last(),
    ) {
        let m = last_seg.stations.len();
        if m >= 2 {
            if let (Some(st_prev), Some(st_last)) =
                (last_seg.stations.get(m - 2), last_seg.stations.get(m - 1))
            {
                let n_end = Vec3(
                    st_last.outer.0 - st_prev.outer.0,
                    0.0,
                    st_last.outer.1 - st_prev.outer.1,
                );
                emit_quad_oriented(&mut triangles, &vertices, eo[0], ei[0], ei[1], eo[1], n_end);
            }
        }
    }

    let n_cap = cap_start_outer.len().min(cap_start_inner.len());
    for k in 0..n_cap.saturating_sub(1) {
        if let (Some(&o0), Some(&o1), Some(&i1), Some(&i0)) = (
            cap_start_outer.get(k),
            cap_start_outer.get(k + 1),
            cap_start_inner.get(k + 1),
            cap_start_inner.get(k),
        ) {
            emit_quad_oriented(
                &mut triangles,
                &vertices,
                o0,
                o1,
                i1,
                i0,
                Vec3(0.0, -1.0, 0.0),
            );
        }
        if let (Some(&o0), Some(&o1), Some(&i1), Some(&i0)) = (
            cap_end_outer.get(k),
            cap_end_outer.get(k + 1),
            cap_end_inner.get(k + 1),
            cap_end_inner.get(k),
        ) {
            emit_quad_oriented(
                &mut triangles,
                &vertices,
                o0,
                o1,
                i1,
                i0,
                Vec3(0.0, 1.0, 0.0),
            );
        }
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

/// Build an ordered list of Y-grid coordinates containing `0.0`, `length_y`, and all feature
/// interval endpoints (deduplicated within tolerance).
fn build_y_grid(length_y: f64, intervals: &[(f64, f64)]) -> Vec<f64> {
    let mut vals = vec![0.0, length_y];
    for &(a, b) in intervals {
        vals.push(a);
        vals.push(b);
    }
    vals.sort_by(|a, b| a.total_cmp(b));
    let mut out: Vec<f64> = Vec::with_capacity(vals.len());
    for v in vals {
        if out
            .last()
            .map(|&prev| (v - prev).abs() > 1e-6)
            .unwrap_or(true)
        {
            out.push(v);
        }
    }
    out
}

/// Build evenly spaced `(y_lo, y_hi)` feature intervals strictly inside `(margin, length - margin)`.
fn evenly_spaced_intervals(
    length_y: f64,
    count: usize,
    item_width: f64,
    edge_margin: f64,
) -> CadResult<Vec<(f64, f64)>> {
    if count == 0 {
        return Ok(Vec::new());
    }
    let usable = length_y - 2.0 * edge_margin;
    if usable <= (count as f64) * item_width {
        return Err(CadError::InvalidParameter {
            name: "enclosure.features".to_string(),
            reason: format!(
                "{count} cutouts of width {item_width:.2} mm do not fit within usable length {usable:.2} mm"
            ),
        });
    }
    let pitch = usable / (count as f64);
    let mut out = Vec::with_capacity(count);
    for i in 0..count {
        let yc = edge_margin + pitch * (i as f64 + 0.5);
        out.push((yc - 0.5 * item_width, yc + 0.5 * item_width));
    }
    Ok(out)
}

/// Build a flat-pattern outer contour `[0, flat_w] x [0, flat_l]` with optional rectangular
/// bend-relief notches carved into the top (`y = flat_l`) and bottom (`y = 0`) edges centered
/// at each bend line `x_bend`.
fn build_flat_contour_with_reliefs(
    flat_w: f64,
    flat_l: f64,
    bend_xs: &[f64],
    relief_w: f64,
    relief_d: f64,
) -> Vec<Vec2> {
    let mut sorted_xs = bend_xs.to_vec();
    sorted_xs.sort_by(|a, b| a.total_cmp(b));
    let use_relief = relief_w > 1e-6 && relief_d > 1e-6 && relief_d < 0.4 * flat_l;
    let half_w = 0.5 * relief_w;

    let mut pts = Vec::new();
    // Bottom edge: (0, 0) -> (flat_w, 0)
    pts.push(Vec2(0.0, 0.0));
    if use_relief {
        for &bx in &sorted_xs {
            let x0 = (bx - half_w).max(0.5);
            let x1 = (bx + half_w).min(flat_w - 0.5);
            if x1 > x0 + 1e-6 {
                pts.push(Vec2(x0, 0.0));
                pts.push(Vec2(x0, relief_d));
                pts.push(Vec2(x1, relief_d));
                pts.push(Vec2(x1, 0.0));
            }
        }
    }
    pts.push(Vec2(flat_w, 0.0));

    // Top edge: (flat_w, flat_l) -> (0, flat_l)
    pts.push(Vec2(flat_w, flat_l));
    if use_relief {
        for &bx in sorted_xs.iter().rev() {
            let x0 = (bx - half_w).max(0.5);
            let x1 = (bx + half_w).min(flat_w - 0.5);
            if x1 > x0 + 1e-6 {
                pts.push(Vec2(x1, flat_l));
                pts.push(Vec2(x1, flat_l - relief_d));
                pts.push(Vec2(x0, flat_l - relief_d));
                pts.push(Vec2(x0, flat_l));
            }
        }
    }
    pts.push(Vec2(0.0, flat_l));

    // Guarantee strictly positive CCW orientation
    if polygon_signed_area_2d(&pts) < 0.0 {
        pts.reverse();
    }
    pts
}

/// Export a sheet-metal flat pattern with outer contour, dashed bend centerlines, circular holes,
/// and rectangular vent slots to a valid layered AutoCAD DXF R12 (AC1009) document.
pub fn export_enclosure_flat_dxf(
    flat: &FlatPattern2D,
    holes: &[FlatCircleCutout2D],
    vents: &[FlatRectCutout2D],
) -> CadResult<String> {
    if flat.outer_contour.len() < 3 {
        return Err(CadError::InvalidProfile(
            "flat pattern outer contour requires at least 3 vertices".to_string(),
        ));
    }

    let mut out = String::with_capacity(4096);
    out.push_str("0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n");
    out.push_str("0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLTYPE\n70\n2\n");
    out.push_str("0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid line\n72\n65\n73\n0\n40\n0.0\n");
    out.push_str(
        "0\nLTYPE\n2\nDASHED\n70\n0\n3\nDashed bend line\n72\n65\n73\n2\n40\n6.0\n49\n4.0\n49\n-2.0\n",
    );
    out.push_str("0\nENDTAB\n0\nTABLE\n2\nLAYER\n70\n5\n");
    for (lname, color, ltype) in [
        ("CUT", 7, "CONTINUOUS"),
        ("BEND_UP", 3, "DASHED"),
        ("BEND_DOWN", 1, "DASHED"),
        ("HOLES", 5, "CONTINUOUS"),
        ("VENTS", 6, "CONTINUOUS"),
    ] {
        out.push_str(&format!(
            "0\nLAYER\n2\n{lname}\n70\n0\n62\n{color}\n6\n{ltype}\n"
        ));
    }
    out.push_str("0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n");

    // Outer laser-cut boundary segments
    let n = flat.outer_contour.len();
    for i in 0..n {
        if let (Some(&a), Some(&b)) = (
            flat.outer_contour.get(i),
            flat.outer_contour.get((i + 1) % n),
        ) {
            out.push_str(&format!(
                "0\nLINE\n8\nCUT\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0\n",
                a.0, a.1, b.0, b.1
            ));
        }
    }

    // Dashed bend centerlines
    for bl in &flat.bend_lines {
        let layer = match bl.direction {
            BendDirection::Up => "BEND_UP",
            BendDirection::Down => "BEND_DOWN",
        };
        out.push_str(&format!(
            "0\nLINE\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0\n",
            bl.start.0, bl.start.1, bl.end.0, bl.end.1
        ));
    }

    // Circular mounting holes
    for h in holes {
        out.push_str(&format!(
            "0\nCIRCLE\n8\n{}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n{:.6}\n",
            h.layer, h.center.0, h.center.1, h.radius
        ));
    }

    // Rectangular vent slots (4 closed LINE edges each for strict R12 compatibility)
    for v in vents {
        let corners = [
            Vec2(v.min.0, v.min.1),
            Vec2(v.max.0, v.min.1),
            Vec2(v.max.0, v.max.1),
            Vec2(v.min.0, v.max.1),
        ];
        for i in 0..4 {
            let a = corners[i];
            let b = corners[(i + 1) % 4];
            out.push_str(&format!(
                "0\nLINE\n8\n{}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0\n",
                v.layer, a.0, a.1, b.0, b.1
            ));
        }
    }

    out.push_str("0\nENDSEC\n0\nEOF\n");
    Ok(out)
}

/// Generate a complete parametric bent sheet-metal U-channel enclosure + matching top lid,
/// including watertight 3D meshes, K-factor flat patterns with bend reliefs, mounting flange holes,
/// sidewall vent slots, DXF R12 drawings, and nested sheet-metal layout.
pub fn build_sheet_metal_enclosure(
    spec: &SheetMetalEnclosureSpec,
) -> CadResult<EnclosureBuildResult> {
    if spec.name.trim().is_empty() {
        return Err(CadError::InvalidParameter {
            name: "name".to_string(),
            reason: "enclosure name cannot be empty".to_string(),
        });
    }
    validate_positive("outer_width_mm", spec.outer_width_mm)?;
    validate_positive("outer_length_mm", spec.outer_length_mm)?;
    validate_positive("outer_height_mm", spec.outer_height_mm)?;
    validate_positive("thickness_mm", spec.thickness_mm)?;
    validate_positive("bend_radius_mm", spec.bend_radius_mm)?;
    validate_non_negative("bend_relief_width_mm", spec.bend_relief_width_mm)?;
    validate_non_negative("bend_relief_depth_mm", spec.bend_relief_depth_mm)?;
    validate_non_negative("mounting_flange_width_mm", spec.mounting_flange_width_mm)?;
    validate_non_negative("mounting_hole_diameter_mm", spec.mounting_hole_diameter_mm)?;
    validate_non_negative("vent_slot_width_mm", spec.vent_slot_width_mm)?;
    validate_non_negative("vent_slot_height_mm", spec.vent_slot_height_mm)?;
    validate_non_negative("lid_clearance_mm", spec.lid_clearance_mm)?;
    validate_positive("lid_lip_height_mm", spec.lid_lip_height_mm)?;
    validate_non_negative("laser_kerf_mm", spec.laser_kerf_mm)?;
    spec.stock_sheet.validate()?;

    if !spec.k_factor.is_finite() || !(0.0..=1.0).contains(&spec.k_factor) {
        return Err(CadError::InvalidParameter {
            name: "k_factor".to_string(),
            reason: "must be in [0.0, 1.0]".to_string(),
        });
    }
    if spec.batch_quantity == 0 || spec.batch_quantity > 500 {
        return Err(CadError::InvalidParameter {
            name: "batch_quantity".to_string(),
            reason: "must be in range [1, 500]".to_string(),
        });
    }

    let t = spec.thickness_mm;
    let r_in = spec.bend_radius_mm;
    let r_out = r_in + t;
    let ossb = outside_setback(90.0, r_in, t)?;
    let ba90 = bend_allowance(90.0, r_in, t, spec.k_factor)?;
    let bd90 = bend_deduction(90.0, r_in, t, spec.k_factor)?;
    let b_segs = spec.bend_segments.max(4);

    let has_flange = spec.mounting_flange_width_mm > 1e-6;
    let base_flat_w = spec.outer_width_mm - 2.0 * ossb;
    if base_flat_w <= 2.0 {
        return Err(CadError::InvalidGeometry(format!(
            "outer_width_mm ({:.2}) too small for bend radius + thickness (2*OSSB={:.2})",
            spec.outer_width_mm,
            2.0 * ossb
        )));
    }
    let wall_flat_h = if has_flange {
        spec.outer_height_mm - 2.0 * ossb
    } else {
        spec.outer_height_mm - ossb
    };
    if wall_flat_h <= 2.0 {
        return Err(CadError::InvalidGeometry(format!(
            "outer_height_mm ({:.2}) too small for bends (wall flat={wall_flat_h:.2})",
            spec.outer_height_mm
        )));
    }
    let flange_flat_w = if has_flange {
        let fw = spec.mounting_flange_width_mm - ossb;
        if fw <= 2.0 {
            return Err(CadError::InvalidParameter {
                name: "mounting_flange_width_mm".to_string(),
                reason: format!(
                    "must exceed outside setback ({ossb:.2} mm) by > 2 mm when enabled"
                ),
            });
        }
        fw
    } else {
        0.0
    };

    let lid_outer_w = spec.outer_width_mm + 2.0 * (spec.lid_clearance_mm + t);
    let lid_base_flat_w = lid_outer_w - 2.0 * ossb;
    let lid_lip_flat_h = spec.lid_lip_height_mm - ossb;
    if lid_base_flat_w <= 2.0 || lid_lip_flat_h <= 1.0 {
        return Err(CadError::InvalidParameter {
            name: "lid_lip_height_mm".to_string(),
            reason: format!(
                "lid_lip_height_mm ({:.2}) must exceed OSSB ({ossb:.2}) + 1 mm",
                spec.lid_lip_height_mm
            ),
        });
    }

    // Validate & compute mounting holes and vent slot Y intervals
    let mut hole_y_intervals: Vec<(f64, f64)> = Vec::new();
    let mut hole_s_band: Option<(f64, f64, f64)> = None;
    let active_holes_per_flange = if has_flange
        && spec.mounting_holes_per_flange > 0
        && spec.mounting_hole_diameter_mm > 1e-6
    {
        let r_h = 0.5 * spec.mounting_hole_diameter_mm;
        let cell_h = (spec.mounting_hole_diameter_mm * 1.4).min(flange_flat_w * 0.85);
        if cell_h <= spec.mounting_hole_diameter_mm + 0.2 {
            return Err(CadError::InvalidParameter {
                name: "mounting_hole_diameter_mm".to_string(),
                reason: format!(
                    "hole diameter ({:.2}) too large for flat flange width ({flange_flat_w:.2})",
                    spec.mounting_hole_diameter_mm
                ),
            });
        }
        let s_margin = 0.5 * (1.0 - cell_h / flange_flat_w);
        hole_s_band = Some((s_margin, 1.0 - s_margin, r_h));
        let edge_m = (spec.bend_relief_depth_mm + 2.0).max(4.0);
        let ints = evenly_spaced_intervals(
            spec.outer_length_mm,
            spec.mounting_holes_per_flange,
            cell_h,
            edge_m,
        )?;
        hole_y_intervals = ints.clone();
        spec.mounting_holes_per_flange
    } else {
        0
    };

    let mut vent_y_intervals: Vec<(f64, f64)> = Vec::new();
    let mut vent_s_band: Option<(f64, f64)> = None;
    let active_vents_per_wall = if spec.vent_slot_count > 0
        && spec.vent_slot_width_mm > 1e-6
        && spec.vent_slot_height_mm > 1e-6
    {
        if spec.vent_slot_height_mm >= wall_flat_h - 2.0 {
            return Err(CadError::InvalidParameter {
                name: "vent_slot_height_mm".to_string(),
                reason: format!(
                    "vent slot height ({:.2}) must be < flat wall height - 2 mm ({:.2})",
                    spec.vent_slot_height_mm,
                    wall_flat_h - 2.0
                ),
            });
        }
        let s_margin = 0.5 * (1.0 - spec.vent_slot_height_mm / wall_flat_h);
        vent_s_band = Some((s_margin, 1.0 - s_margin));
        let edge_m = (spec.bend_relief_depth_mm + 3.0).max(5.0);
        let ints = evenly_spaced_intervals(
            spec.outer_length_mm,
            spec.vent_slot_count,
            spec.vent_slot_width_mm,
            edge_m,
        )?;
        vent_y_intervals = ints.clone();
        spec.vent_slot_count
    } else {
        0
    };

    // =========================================================================
    // 1. Construct 3D Body Cross-Section Segments (left-to-right in XZ plane)
    // =========================================================================
    // Coordinate convention for body:
    // Base outer bottom sits at z = 0, x in [0, outer_width_mm]
    // Left wall outer sits at x = 0, z in [0, outer_height_mm]
    // Right wall outer sits at x = outer_width_mm, z in [0, outer_height_mm]
    let w = spec.outer_width_mm;
    let h = spec.outer_height_mm;
    let mut body_segs: Vec<StripSegment> = Vec::new();

    if has_flange {
        // Left outward top mounting flange: runs from x = -(flange_flat_w + ossb - t?)
        // Wait: top bend connects left wall (outer x=0, inner x=t) bending outward to -X!
        // Bend center for outward left top bend: (cx = -r_in, cz = h - r_out)
        // At theta = 0 (vertical wall top): outer at (0, h - r_out) -> inner at (t, h - r_out)
        // Wait: bending outward means the INNER radius is on the outside of the box (left side, x < 0)!
        // Let's place left top bend center at (cx = -r_in, cz = h - r_out):
        // At angle phi = 0 (pointing +X):
        //   inner_of_bend (radius r_in) -> x = -r_in + r_in = 0 (that's the wall's OUTER face x=0!)
        //   outer_of_bend (radius r_out) -> x = -r_in + r_out = t (that's the wall's INNER face x=t!)
        // At angle phi = 90 deg (pointing +Z):
        //   inner_of_bend -> (cx = -r_in, z = h - r_out + r_in = h - t) (flange bottom face!)
        //   outer_of_bend -> (cx = -r_in, z = h - r_out + r_out = h) (flange top face!)
        // So outer_face of continuous sheet stays at x=0 on wall -> z=h-t on flange,
        // and inner_face stays at x=t on wall -> z=h on flange! No twist, 100% smooth!
        let x_tip = -(r_in + flange_flat_w);
        let st_tip = ProfileStation {
            outer: Vec2(x_tip, h - t),
            inner: Vec2(x_tip, h),
        };
        let st_bend_start = ProfileStation {
            outer: Vec2(-r_in, h - t),
            inner: Vec2(-r_in, h),
        };
        let feat = if let Some((s_lo, s_hi, r_h)) = hole_s_band {
            PanelFeature::CircleHoles {
                s_lo,
                s_hi,
                radius: r_h,
                y_intervals: hole_y_intervals.clone(),
            }
        } else {
            PanelFeature::None
        };
        body_segs.push(StripSegment {
            stations: vec![st_tip, st_bend_start],
            feature: feat,
        });

        // Left top bend arc: phi from 90° down to 0°
        let cx = -r_in;
        let cz = h - r_out;
        let mut arc = Vec::with_capacity(b_segs + 1);
        for k in 0..=b_segs {
            let phi = 0.5 * PI * (1.0 - (k as f64) / (b_segs as f64));
            let (s, c) = phi.sin_cos();
            arc.push(ProfileStation {
                outer: Vec2(cx + r_in * c, cz + r_in * s),
                inner: Vec2(cx + r_out * c, cz + r_out * s),
            });
        }
        body_segs.push(StripSegment {
            stations: arc,
            feature: PanelFeature::None,
        });
    }

    // Left vertical wall (top -> bottom): outer x = 0, inner x = t
    let z_wall_top = if has_flange { h - r_out } else { h };
    let z_wall_bot = r_out;
    let left_wall_feat = if let Some((s_lo, s_hi)) = vent_s_band {
        PanelFeature::RectSlots {
            s_lo,
            s_hi,
            y_intervals: vent_y_intervals.clone(),
        }
    } else {
        PanelFeature::None
    };
    body_segs.push(StripSegment {
        stations: vec![
            ProfileStation {
                outer: Vec2(0.0, z_wall_top),
                inner: Vec2(t, z_wall_top),
            },
            ProfileStation {
                outer: Vec2(0.0, z_wall_bot),
                inner: Vec2(t, z_wall_bot),
            },
        ],
        feature: left_wall_feat,
    });

    // Bottom-left 90° bend arc: center at (r_out, r_out), angle from 180° to 270°
    {
        let cx = r_out;
        let cz = r_out;
        let mut arc = Vec::with_capacity(b_segs + 1);
        for k in 0..=b_segs {
            let phi = PI + 0.5 * PI * (k as f64) / (b_segs as f64);
            let (s, c) = phi.sin_cos();
            arc.push(ProfileStation {
                outer: Vec2(cx + r_out * c, cz + r_out * s),
                inner: Vec2(cx + r_in * c, cz + r_in * s),
            });
        }
        body_segs.push(StripSegment {
            stations: arc,
            feature: PanelFeature::None,
        });
    }

    // Horizontal base plate: outer z = 0, inner z = t, x from r_out to w - r_out
    body_segs.push(StripSegment {
        stations: vec![
            ProfileStation {
                outer: Vec2(r_out, 0.0),
                inner: Vec2(r_out, t),
            },
            ProfileStation {
                outer: Vec2(w - r_out, 0.0),
                inner: Vec2(w - r_out, t),
            },
        ],
        feature: PanelFeature::None,
    });

    // Bottom-right 90° bend arc: center at (w - r_out, r_out), angle from 270° to 360°
    {
        let cx = w - r_out;
        let cz = r_out;
        let mut arc = Vec::with_capacity(b_segs + 1);
        for k in 0..=b_segs {
            let phi = 1.5 * PI + 0.5 * PI * (k as f64) / (b_segs as f64);
            let (s, c) = phi.sin_cos();
            arc.push(ProfileStation {
                outer: Vec2(cx + r_out * c, cz + r_out * s),
                inner: Vec2(cx + r_in * c, cz + r_in * s),
            });
        }
        body_segs.push(StripSegment {
            stations: arc,
            feature: PanelFeature::None,
        });
    }

    // Right vertical wall (bottom -> top): outer x = w, inner x = w - t
    let right_wall_feat = if let Some((s_lo, s_hi)) = vent_s_band {
        PanelFeature::RectSlots {
            s_lo,
            s_hi,
            y_intervals: vent_y_intervals.clone(),
        }
    } else {
        PanelFeature::None
    };
    body_segs.push(StripSegment {
        stations: vec![
            ProfileStation {
                outer: Vec2(w, z_wall_bot),
                inner: Vec2(w - t, z_wall_bot),
            },
            ProfileStation {
                outer: Vec2(w, z_wall_top),
                inner: Vec2(w - t, z_wall_top),
            },
        ],
        feature: right_wall_feat,
    });

    if has_flange {
        // Right top outward bend arc: center at (w + r_in, h - r_out), angle from 180° down to 90°
        let cx = w + r_in;
        let cz = h - r_out;
        let mut arc = Vec::with_capacity(b_segs + 1);
        for k in 0..=b_segs {
            let phi = PI - 0.5 * PI * (k as f64) / (b_segs as f64);
            let (s, c) = phi.sin_cos();
            arc.push(ProfileStation {
                outer: Vec2(cx + r_in * c, cz + r_in * s),
                inner: Vec2(cx + r_out * c, cz + r_out * s),
            });
        }
        body_segs.push(StripSegment {
            stations: arc,
            feature: PanelFeature::None,
        });

        let x_tip = w + r_in + flange_flat_w;
        let feat = if let Some((s_lo, s_hi, r_h)) = hole_s_band {
            PanelFeature::CircleHoles {
                s_lo,
                s_hi,
                radius: r_h,
                y_intervals: hole_y_intervals.clone(),
            }
        } else {
            PanelFeature::None
        };
        body_segs.push(StripSegment {
            stations: vec![
                ProfileStation {
                    outer: Vec2(w + r_in, h - t),
                    inner: Vec2(w + r_in, h),
                },
                ProfileStation {
                    outer: Vec2(x_tip, h - t),
                    inner: Vec2(x_tip, h),
                },
            ],
            feature: feat,
        });
    }

    let body_mesh = build_perforated_extruded_strip(&body_segs, spec.outer_length_mm)?;

    // =========================================================================
    // 2. Construct 3D Top Lid (inverted U-channel wrapping over the body)
    // =========================================================================
    let lid_x0 = -(spec.lid_clearance_mm + t);
    let lid_x1 = w + spec.lid_clearance_mm + t;
    let lid_z_top = h + spec.lid_clearance_mm + t;
    let lid_z_bot = lid_z_top - spec.lid_lip_height_mm;
    let mut lid_segs: Vec<StripSegment> = Vec::new();

    // Left downward lip (bottom -> top)
    lid_segs.push(StripSegment {
        stations: vec![
            ProfileStation {
                outer: Vec2(lid_x0, lid_z_bot),
                inner: Vec2(lid_x0 + t, lid_z_bot),
            },
            ProfileStation {
                outer: Vec2(lid_x0, lid_z_top - r_out),
                inner: Vec2(lid_x0 + t, lid_z_top - r_out),
            },
        ],
        feature: PanelFeature::None,
    });

    // Top-left 90° bend arc: center at (lid_x0 + r_out, lid_z_top - r_out), angle 180° -> 90°
    {
        let cx = lid_x0 + r_out;
        let cz = lid_z_top - r_out;
        let mut arc = Vec::with_capacity(b_segs + 1);
        for k in 0..=b_segs {
            let phi = PI - 0.5 * PI * (k as f64) / (b_segs as f64);
            let (s, c) = phi.sin_cos();
            arc.push(ProfileStation {
                outer: Vec2(cx + r_out * c, cz + r_out * s),
                inner: Vec2(cx + r_in * c, cz + r_in * s),
            });
        }
        lid_segs.push(StripSegment {
            stations: arc,
            feature: PanelFeature::None,
        });
    }

    // Lid top horizontal plate
    lid_segs.push(StripSegment {
        stations: vec![
            ProfileStation {
                outer: Vec2(lid_x0 + r_out, lid_z_top),
                inner: Vec2(lid_x0 + r_out, lid_z_top - t),
            },
            ProfileStation {
                outer: Vec2(lid_x1 - r_out, lid_z_top),
                inner: Vec2(lid_x1 - r_out, lid_z_top - t),
            },
        ],
        feature: PanelFeature::None,
    });

    // Top-right 90° bend arc: center at (lid_x1 - r_out, lid_z_top - r_out), angle 90° -> 0°
    {
        let cx = lid_x1 - r_out;
        let cz = lid_z_top - r_out;
        let mut arc = Vec::with_capacity(b_segs + 1);
        for k in 0..=b_segs {
            let phi = 0.5 * PI * (1.0 - (k as f64) / (b_segs as f64));
            let (s, c) = phi.sin_cos();
            arc.push(ProfileStation {
                outer: Vec2(cx + r_out * c, cz + r_out * s),
                inner: Vec2(cx + r_in * c, cz + r_in * s),
            });
        }
        lid_segs.push(StripSegment {
            stations: arc,
            feature: PanelFeature::None,
        });
    }

    // Right downward lip (top -> bottom)
    lid_segs.push(StripSegment {
        stations: vec![
            ProfileStation {
                outer: Vec2(lid_x1, lid_z_top - r_out),
                inner: Vec2(lid_x1 - t, lid_z_top - r_out),
            },
            ProfileStation {
                outer: Vec2(lid_x1, lid_z_bot),
                inner: Vec2(lid_x1 - t, lid_z_bot),
            },
        ],
        feature: PanelFeature::None,
    });

    let lid_mesh = build_perforated_extruded_strip(&lid_segs, spec.outer_length_mm)?;

    // Combine body + lid into watertight assembly mesh
    let mut assembly_mesh = body_mesh.clone();
    let v_off = assembly_mesh.vertices.len();
    assembly_mesh.vertices.extend_from_slice(&lid_mesh.vertices);
    for &[a, b, c] in &lid_mesh.triangles {
        assembly_mesh
            .triangles
            .push([a + v_off, b + v_off, c + v_off]);
    }

    // =========================================================================
    // 3. Exact K-Factor Unfolded 2D Flat Patterns + Bend Reliefs + Holes/Vents
    // =========================================================================
    let mut body_bend_lines: Vec<BendLine2D> = Vec::new();
    let mut body_bend_xs: Vec<f64> = Vec::new();
    let mut body_holes_2d: Vec<FlatCircleCutout2D> = Vec::new();
    let mut body_vents_2d: Vec<FlatRectCutout2D> = Vec::new();

    let mut cursor_x = 0.0f64;
    if has_flange {
        // Left mounting flange
        if let Some((_, _, r_h)) = hole_s_band {
            let hx = cursor_x + 0.5 * flange_flat_w;
            for &(y0, y1) in &hole_y_intervals {
                body_holes_2d.push(FlatCircleCutout2D {
                    layer: "HOLES".to_string(),
                    center: Vec2(hx, 0.5 * (y0 + y1)),
                    radius: r_h,
                });
            }
        }
        cursor_x += flange_flat_w;
        let bx = cursor_x + 0.5 * ba90;
        body_bend_xs.push(bx);
        body_bend_lines.push(BendLine2D {
            flange_id: "left_mounting_flange".to_string(),
            start: Vec2(bx, 0.0),
            end: Vec2(bx, spec.outer_length_mm),
            direction: BendDirection::Down,
            bend_angle_deg: -90.0,
            inner_radius: r_in,
            k_factor: spec.k_factor,
            bend_allowance: ba90,
        });
        cursor_x += ba90;
    }

    // Left wall
    if let Some((s_lo, s_hi)) = vent_s_band {
        let vx0 = cursor_x + s_lo * wall_flat_h;
        let vx1 = cursor_x + s_hi * wall_flat_h;
        for &(y0, y1) in &vent_y_intervals {
            body_vents_2d.push(FlatRectCutout2D {
                layer: "VENTS".to_string(),
                min: Vec2(vx0, y0),
                max: Vec2(vx1, y1),
            });
        }
    }
    cursor_x += wall_flat_h;
    {
        let bx = cursor_x + 0.5 * ba90;
        body_bend_xs.push(bx);
        body_bend_lines.push(BendLine2D {
            flange_id: "left_wall".to_string(),
            start: Vec2(bx, 0.0),
            end: Vec2(bx, spec.outer_length_mm),
            direction: BendDirection::Up,
            bend_angle_deg: 90.0,
            inner_radius: r_in,
            k_factor: spec.k_factor,
            bend_allowance: ba90,
        });
        cursor_x += ba90;
    }

    // Base plate
    cursor_x += base_flat_w;
    {
        let bx = cursor_x + 0.5 * ba90;
        body_bend_xs.push(bx);
        body_bend_lines.push(BendLine2D {
            flange_id: "right_wall".to_string(),
            start: Vec2(bx, 0.0),
            end: Vec2(bx, spec.outer_length_mm),
            direction: BendDirection::Up,
            bend_angle_deg: 90.0,
            inner_radius: r_in,
            k_factor: spec.k_factor,
            bend_allowance: ba90,
        });
        cursor_x += ba90;
    }

    // Right wall
    if let Some((s_lo, s_hi)) = vent_s_band {
        let vx0 = cursor_x + s_lo * wall_flat_h;
        let vx1 = cursor_x + s_hi * wall_flat_h;
        for &(y0, y1) in &vent_y_intervals {
            body_vents_2d.push(FlatRectCutout2D {
                layer: "VENTS".to_string(),
                min: Vec2(vx0, y0),
                max: Vec2(vx1, y1),
            });
        }
    }
    cursor_x += wall_flat_h;

    if has_flange {
        let bx = cursor_x + 0.5 * ba90;
        body_bend_xs.push(bx);
        body_bend_lines.push(BendLine2D {
            flange_id: "right_mounting_flange".to_string(),
            start: Vec2(bx, 0.0),
            end: Vec2(bx, spec.outer_length_mm),
            direction: BendDirection::Down,
            bend_angle_deg: -90.0,
            inner_radius: r_in,
            k_factor: spec.k_factor,
            bend_allowance: ba90,
        });
        cursor_x += ba90;
        if let Some((_, _, r_h)) = hole_s_band {
            let hx = cursor_x + 0.5 * flange_flat_w;
            for &(y0, y1) in &hole_y_intervals {
                body_holes_2d.push(FlatCircleCutout2D {
                    layer: "HOLES".to_string(),
                    center: Vec2(hx, 0.5 * (y0 + y1)),
                    radius: r_h,
                });
            }
        }
        cursor_x += flange_flat_w;
    }

    let body_flat_w = cursor_x;
    let body_contour = build_flat_contour_with_reliefs(
        body_flat_w,
        spec.outer_length_mm,
        &body_bend_xs,
        spec.bend_relief_width_mm,
        spec.bend_relief_depth_mm,
    );
    let body_flat_area = polygon_signed_area_2d(&body_contour).abs();
    let poly_perimeter = |pts: &[Vec2]| -> f64 {
        let n = pts.len();
        let mut p = 0.0;
        for i in 0..n {
            if let (Some(&a), Some(&b)) = (pts.get(i), pts.get((i + 1) % n)) {
                p += (b.0 - a.0).hypot(b.1 - a.1);
            }
        }
        p
    };

    let m_body = analyze_mesh(&body_mesh);
    let m_lid = analyze_mesh(&lid_mesh);
    let m_asm = analyze_mesh(&assembly_mesh);

    let body_bends: Vec<BendMetrics> = body_bend_lines
        .iter()
        .map(|bl| BendMetrics {
            flange_id: bl.flange_id.clone(),
            bend_angle_deg: bl.bend_angle_deg,
            direction: bl.direction,
            inner_radius: r_in,
            thickness: t,
            k_factor: spec.k_factor,
            neutral_radius: r_in + spec.k_factor * t,
            bend_allowance: ba90,
            outside_setback: ossb,
            bend_deduction: bd90,
            flat_leg_length: wall_flat_h,
            span_width: spec.outer_length_mm,
        })
        .collect();
    let body_cut_perim = poly_perimeter(&body_contour);
    let body_total_ba = (body_bend_lines.len() as f64) * ba90;

    let body_flat = FlatPattern2D {
        name: format!("{}_body", spec.name),
        thickness: t,
        outer_contour: body_contour,
        bend_lines: body_bend_lines,
        bends: body_bends,
        bbox_min: Vec2(0.0, 0.0),
        bbox_max: Vec2(body_flat_w, spec.outer_length_mm),
        flat_width: body_flat_w,
        flat_length: spec.outer_length_mm,
        flat_area: body_flat_area,
        cut_perimeter: body_cut_perim,
        total_bend_allowance: body_total_ba,
        analytical_folded_volume: m_body.volume,
    };

    // Top lid flat pattern
    let lid_b1 = lid_lip_flat_h + 0.5 * ba90;
    let lid_b2 = lid_lip_flat_h + ba90 + lid_base_flat_w + 0.5 * ba90;
    let lid_flat_w = 2.0 * lid_lip_flat_h + 2.0 * ba90 + lid_base_flat_w;
    let lid_bend_xs = vec![lid_b1, lid_b2];
    let lid_bend_lines = vec![
        BendLine2D {
            flange_id: "lid_left_lip".to_string(),
            start: Vec2(lid_b1, 0.0),
            end: Vec2(lid_b1, spec.outer_length_mm),
            direction: BendDirection::Down,
            bend_angle_deg: -90.0,
            inner_radius: r_in,
            k_factor: spec.k_factor,
            bend_allowance: ba90,
        },
        BendLine2D {
            flange_id: "lid_right_lip".to_string(),
            start: Vec2(lid_b2, 0.0),
            end: Vec2(lid_b2, spec.outer_length_mm),
            direction: BendDirection::Down,
            bend_angle_deg: -90.0,
            inner_radius: r_in,
            k_factor: spec.k_factor,
            bend_allowance: ba90,
        },
    ];
    let lid_contour = build_flat_contour_with_reliefs(
        lid_flat_w,
        spec.outer_length_mm,
        &lid_bend_xs,
        spec.bend_relief_width_mm,
        spec.bend_relief_depth_mm,
    );
    let lid_flat_area = polygon_signed_area_2d(&lid_contour).abs();
    let lid_cut_perim = poly_perimeter(&lid_contour);
    let lid_bends: Vec<BendMetrics> = lid_bend_lines
        .iter()
        .map(|bl| BendMetrics {
            flange_id: bl.flange_id.clone(),
            bend_angle_deg: bl.bend_angle_deg,
            direction: bl.direction,
            inner_radius: r_in,
            thickness: t,
            k_factor: spec.k_factor,
            neutral_radius: r_in + spec.k_factor * t,
            bend_allowance: ba90,
            outside_setback: ossb,
            bend_deduction: bd90,
            flat_leg_length: lid_lip_flat_h,
            span_width: spec.outer_length_mm,
        })
        .collect();
    let lid_flat = FlatPattern2D {
        name: format!("{}_lid", spec.name),
        thickness: t,
        outer_contour: lid_contour,
        bend_lines: lid_bend_lines,
        bends: lid_bends,
        bbox_min: Vec2(0.0, 0.0),
        bbox_max: Vec2(lid_flat_w, spec.outer_length_mm),
        flat_width: lid_flat_w,
        flat_length: spec.outer_length_mm,
        flat_area: lid_flat_area,
        cut_perimeter: lid_cut_perim,
        total_bend_allowance: 2.0 * ba90,
        analytical_folded_volume: m_lid.volume,
    };

    let body_dxf = export_enclosure_flat_dxf(&body_flat, &body_holes_2d, &body_vents_2d)?;
    let lid_dxf = export_enclosure_flat_dxf(&lid_flat, &[], &[])?;

    // =========================================================================
    // 4. Nested Sheet-Metal Laser-Cut Layout
    // =========================================================================
    let nest_job = NestJobSpec {
        name: format!("{}_nest", spec.name),
        sheet: spec.stock_sheet.clone(),
        kerf_mm: spec.laser_kerf_mm,
        heuristic: NestHeuristic::AutoBest,
        allow_multi_sheet: true,
        parts: vec![
            NestPartSpec::from_flat_pattern(
                &body_flat,
                spec.batch_quantity,
                RotationPolicy::OrthoAll,
            ),
            NestPartSpec::from_flat_pattern(
                &lid_flat,
                spec.batch_quantity,
                RotationPolicy::OrthoAll,
            ),
        ],
    };
    let nest_report = nest_parts(&nest_job)?;
    let nested_dxf = export_nest_dxf(&nest_report, 0)?;
    let nested_svg = export_nest_svg(&nest_report, 0)?;

    let relief_per_bend = if spec.bend_relief_width_mm > 1e-6 && spec.bend_relief_depth_mm > 1e-6 {
        2usize
    } else {
        0usize
    };
    let bend_relief_count = (body_bend_xs.len() + lid_bend_xs.len()) * relief_per_bend;

    let report = EnclosureSummaryReport {
        name: spec.name.clone(),
        bend_allowance_90_mm: ba90,
        outside_setback_90_mm: ossb,
        bend_deduction_90_mm: bd90,
        body_flat_width_mm: body_flat_w,
        body_flat_length_mm: spec.outer_length_mm,
        lid_flat_width_mm: lid_flat_w,
        lid_flat_length_mm: spec.outer_length_mm,
        body_volume_mm3: m_body.volume,
        lid_volume_mm3: m_lid.volume,
        body_watertight: m_body.watertight,
        lid_watertight: m_lid.watertight,
        assembly_watertight: m_asm.watertight,
        body_euler: m_body.euler_characteristic,
        lid_euler: m_lid.euler_characteristic,
        total_mounting_holes: active_holes_per_flange * 2,
        total_vent_slots: active_vents_per_wall * 2,
        bend_relief_count,
        nest_sheets_used: nest_report.sheets_used,
        nest_utilization_pct: nest_report.utilization_pct,
        nest_zero_overlaps: nest_report.zero_overlaps,
        nest_within_bounds: nest_report.all_within_bounds,
    };

    Ok(EnclosureBuildResult {
        report,
        body_mesh,
        lid_mesh,
        assembly_mesh,
        body_flat,
        lid_flat,
        body_holes_2d,
        body_vents_2d,
        body_dxf,
        lid_dxf,
        nest_report,
        nested_dxf,
        nested_svg,
    })
}

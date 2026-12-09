use crate::error::{CadError, CadResult};
use crate::math::{polygon_signed_area_2d, Vec2, Vec3};
use crate::mesh::{analyze_mesh, TriangleMesh};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::ops::Sub;

/// Maximum number of layers permitted in a single slice call (DoS / memory guard).
pub const MAX_SLICE_LAYERS: usize = 50_000;

/// Configuration for 3D-printing plane slicing and G-code estimation.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SliceOptions {
    /// Layer height in mm (e.g., 0.2).
    pub layer_height: f64,
    /// Extrusion nozzle width in mm (default 0.4).
    pub nozzle_diameter: f64,
    /// Filament diameter in mm (default 1.75).
    pub filament_diameter: f64,
    /// Filament material density in g/cm^3 (default 1.24 for PLA).
    pub filament_density_g_cm3: f64,
    /// Perimeter extrusion speed in mm/s (default 50.0).
    pub print_speed_mm_s: f64,
    /// Non-extrusion travel speed in mm/s (default 150.0).
    pub travel_speed_mm_s: f64,
    /// Number of perimeter walls for filament & time estimation (default 2).
    pub wall_count: usize,
    /// Interior infill fraction in `[0.0, 1.0]` (default 0.20).
    pub infill_density: f64,
    /// Heated bed target temperature in C (default 60).
    pub bed_temp_c: u16,
    /// Nozzle target temperature in C (default 210).
    pub nozzle_temp_c: u16,
}

impl Default for SliceOptions {
    fn default() -> Self {
        Self {
            layer_height: 0.2,
            nozzle_diameter: 0.4,
            filament_diameter: 1.75,
            filament_density_g_cm3: 1.24,
            print_speed_mm_s: 50.0,
            travel_speed_mm_s: 150.0,
            wall_count: 2,
            infill_density: 0.20,
            bed_temp_c: 60,
            nozzle_temp_c: 210,
        }
    }
}

/// A single closed 2D slice contour loop on a Z-plane.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SliceContour {
    pub points: Vec<Vec2>,
    /// Positive for CCW outer contours, negative for CW inner hole contours.
    pub signed_area: f64,
    pub perimeter: f64,
    pub is_hole: bool,
}

/// Complete slice data for one Z-layer.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SliceLayer {
    pub layer_index: usize,
    pub z: f64,
    pub layer_thickness: f64,
    pub contours: Vec<SliceContour>,
    pub outer_loop_count: usize,
    pub hole_loop_count: usize,
    /// Net enclosed area (`sum(signed_area)` = outer areas minus hole areas, mm^2).
    pub area: f64,
    /// Total perimeter length of all contours on this layer (mm).
    pub contour_length: f64,
}

/// Build-volume, filament, volume-convergence, and print-time summary.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PrintEstimate {
    pub layer_count: usize,
    pub layer_height_mm: f64,
    pub build_bbox_min: [f64; 3],
    pub build_bbox_max: [f64; 3],
    pub build_size_mm: [f64; 3],
    pub riemann_volume_mm3: f64,
    pub mesh_volume_mm3: f64,
    pub volume_convergence_rel_err: f64,
    pub total_contour_length_mm: f64,
    pub total_travel_length_mm: f64,
    pub extruded_volume_mm3: f64,
    pub filament_length_mm: f64,
    pub filament_mass_g: f64,
    pub estimated_print_time_s: f64,
}

/// Complete output of `slice_mesh`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SliceResult {
    pub layers: Vec<SliceLayer>,
    pub estimate: PrintEstimate,
    pub gcode_preview: String,
}

type QuantPt = (i64, i64);

#[inline]
fn quant_pt_2d(p: Vec2) -> QuantPt {
    ((p.0 * 1e6).round() as i64, (p.1 * 1e6).round() as i64)
}

fn simplify_and_canonicalize_loop(pts: &[Vec2]) -> Option<Vec<Vec2>> {
    if pts.len() < 3 {
        return None;
    }
    let mut dedup: Vec<Vec2> = Vec::with_capacity(pts.len());
    for &p in pts {
        if !p.is_finite() {
            return None;
        }
        let is_dup = dedup
            .last()
            .map(|prev| p.sub(*prev).norm() < 1e-7)
            .unwrap_or(false);
        if !is_dup {
            dedup.push(p);
        }
    }
    while dedup.len() > 2 {
        if let (Some(&first), Some(&last)) = (dedup.first(), dedup.last()) {
            if first.sub(last).norm() < 1e-7 {
                dedup.pop();
                continue;
            }
        }
        break;
    }
    let n = dedup.len();
    if n < 3 {
        return None;
    }

    // Drop strictly collinear intermediate vertices while keeping exact polygon shape
    let mut clean: Vec<Vec2> = Vec::with_capacity(n);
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
        clean.push(curr);
    }
    let mut ring = if clean.len() >= 3 { clean } else { dedup };
    if ring.len() < 3 {
        return None;
    }

    // Rotate starting vertex to deterministic lexicographically smallest (x, y)
    let mut best_idx = 0usize;
    for (idx, p) in ring.iter().enumerate().skip(1) {
        if let Some(best) = ring.get(best_idx) {
            if (p.0, p.1) < (best.0, best.1) {
                best_idx = idx;
            }
        }
    }
    ring.rotate_left(best_idx);
    Some(ring)
}

/// Intersect a 3D triangle mesh (expressed in coordinates where the slice plane is `z = z_plane`)
/// using exact symbolic perturbation (`v.z > z_plane` vs `v.z <= z_plane`), returning clean,
/// deterministically ordered closed 2D loops (CCW outer loops, CW inner hole loops).
pub(crate) fn extract_z_slice_loops(
    vertices: &[Vec3],
    triangles: &[[usize; 3]],
    z_plane: f64,
) -> Vec<SliceContour> {
    let mut adj: BTreeMap<QuantPt, Vec<(QuantPt, Vec2, Vec2)>> = BTreeMap::new();
    let mut total_segments = 0usize;

    let interp_xy = |a: Vec3, b: Vec3| -> Vec2 {
        let dz = b.2 - a.2;
        let t = if dz.abs() > 1e-15 {
            ((z_plane - a.2) / dz).clamp(0.0, 1.0)
        } else {
            0.5
        };
        Vec2(a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t)
    };

    for &[i0, i1, i2] in triangles {
        let (Some(&v0), Some(&v1), Some(&v2)) =
            (vertices.get(i0), vertices.get(i1), vertices.get(i2))
        else {
            continue;
        };
        let a0 = v0.2 > z_plane;
        let a1 = v1.2 > z_plane;
        let a2 = v2.2 > z_plane;
        if (a0 && a1 && a2) || (!a0 && !a1 && !a2) {
            continue;
        }

        // For an outward-oriented CCW triangle, going from the (above -> below) edge crossing
        // to the (below -> above) edge crossing yields CCW outer contours and CW hole contours.
        let mut p_start: Option<Vec2> = None;
        let mut p_end: Option<Vec2> = None;

        for ((va, aa), (vb, ab)) in [
            ((v0, a0), (v1, a1)),
            ((v1, a1), (v2, a2)),
            ((v2, a2), (v0, a0)),
        ] {
            if aa && !ab {
                p_start = Some(interp_xy(va, vb));
            } else if !aa && ab {
                p_end = Some(interp_xy(va, vb));
            }
        }

        if let (Some(ps), Some(pe)) = (p_start, p_end) {
            let ks = quant_pt_2d(ps);
            let ke = quant_pt_2d(pe);
            if ks != ke {
                adj.entry(ks).or_default().push((ke, ps, pe));
                total_segments += 1;
            }
        }
    }

    // Sort each adjacency bucket deterministically
    for list in adj.values_mut() {
        list.sort_by_key(|(ke, _, _)| *ke);
    }

    let mut contours: Vec<SliceContour> = Vec::new();
    let keys: Vec<QuantPt> = adj.keys().copied().collect();

    for start_key in keys {
        loop {
            let next_edge = adj.get_mut(&start_key).and_then(|v| {
                if v.is_empty() {
                    None
                } else {
                    Some(v.remove(0))
                }
            });
            let Some((mut cur_key, first_pt, mut cur_pt)) = next_edge else {
                break;
            };

            let mut chain: Vec<Vec2> = vec![first_pt];
            let mut closed = false;
            let mut steps = 0usize;

            while steps <= total_segments {
                steps += 1;
                if cur_key == start_key {
                    closed = true;
                    break;
                }
                chain.push(cur_pt);
                let step_next = adj.get_mut(&cur_key).and_then(|v| {
                    if v.is_empty() {
                        None
                    } else {
                        Some(v.remove(0))
                    }
                });
                match step_next {
                    Some((nk, _, np)) => {
                        cur_key = nk;
                        cur_pt = np;
                    }
                    None => break,
                }
            }

            if !closed {
                continue;
            }
            if let Some(points) = simplify_and_canonicalize_loop(&chain) {
                let signed_area = polygon_signed_area_2d(&points);
                if signed_area.is_finite() && signed_area.abs() > 1e-10 {
                    let mut perimeter = 0.0_f64;
                    let n = points.len();
                    for i in 0..n {
                        let a = points.get(i).copied().unwrap_or(Vec2::ZERO);
                        let b = points.get((i + 1) % n).copied().unwrap_or(Vec2::ZERO);
                        perimeter += b.sub(a).norm();
                    }
                    contours.push(SliceContour {
                        points,
                        signed_area,
                        perimeter,
                        is_hole: signed_area < 0.0,
                    });
                }
            }
        }
    }

    // Deterministic ordering: outer loops first (largest area first), then hole loops
    contours.sort_by(|a, b| {
        a.is_hole
            .cmp(&b.is_hole)
            .then_with(|| b.signed_area.abs().total_cmp(&a.signed_area.abs()))
            .then_with(|| {
                let pa = a.points.first().copied().unwrap_or(Vec2::ZERO);
                let pb = b.points.first().copied().unwrap_or(Vec2::ZERO);
                pa.0.total_cmp(&pb.0).then_with(|| pa.1.total_cmp(&pb.1))
            })
    });

    contours
}

/// Slice a 3D `TriangleMesh` at a single Z-plane height.
pub fn slice_mesh_at_z(mesh: &TriangleMesh, z: f64) -> CadResult<SliceLayer> {
    if mesh.vertices.is_empty() || mesh.triangles.is_empty() {
        return Err(CadError::InvalidGeometry(
            "cannot slice empty mesh".to_string(),
        ));
    }
    if !z.is_finite() {
        return Err(CadError::InvalidParameter {
            name: "z".to_string(),
            reason: "slice plane Z must be finite".to_string(),
        });
    }

    let contours = extract_z_slice_loops(&mesh.vertices, &mesh.triangles, z);
    let outer_loop_count = contours.iter().filter(|c| !c.is_hole).count();
    let hole_loop_count = contours.len().saturating_sub(outer_loop_count);
    let area: f64 = contours.iter().map(|c| c.signed_area).sum();
    let contour_length: f64 = contours.iter().map(|c| c.perimeter).sum();

    Ok(SliceLayer {
        layer_index: 0,
        z,
        layer_thickness: 0.0,
        contours,
        outer_loop_count,
        hole_loop_count,
        area: area.max(0.0),
        contour_length,
    })
}

fn validate_slice_options(options: &SliceOptions) -> CadResult<()> {
    if !options.layer_height.is_finite() || options.layer_height <= 1e-6 {
        return Err(CadError::InvalidParameter {
            name: "layer_height".to_string(),
            reason: "must be finite and > 1e-6 mm".to_string(),
        });
    }
    if !options.nozzle_diameter.is_finite() || options.nozzle_diameter <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "nozzle_diameter".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    if !options.filament_diameter.is_finite() || options.filament_diameter <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "filament_diameter".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    if !options.filament_density_g_cm3.is_finite() || options.filament_density_g_cm3 <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "filament_density_g_cm3".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    if !options.print_speed_mm_s.is_finite() || options.print_speed_mm_s <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "print_speed_mm_s".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    if !options.travel_speed_mm_s.is_finite() || options.travel_speed_mm_s <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "travel_speed_mm_s".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    if !options.infill_density.is_finite() || !(0.0..=1.0).contains(&options.infill_density) {
        return Err(CadError::InvalidParameter {
            name: "infill_density".to_string(),
            reason: "must be finite in [0.0, 1.0]".to_string(),
        });
    }
    Ok(())
}

/// Generate complete deterministic FDM perimeter G-code for sliced layers.
/// If `max_layers_preview` is `Some(k)` and there are more than `k` layers, emits the first
/// `k` layers followed by a deterministic summary footer.
pub fn generate_gcode(
    layers: &[SliceLayer],
    estimate: &PrintEstimate,
    options: &SliceOptions,
    max_layers_preview: Option<usize>,
) -> String {
    let fil_r = 0.5 * options.filament_diameter;
    let fil_area = std::f64::consts::PI * fil_r * fil_r;
    let print_feed = options.print_speed_mm_s * 60.0;
    let travel_feed = options.travel_speed_mm_s * 60.0;

    let mut out = String::with_capacity(2048);
    out.push_str("; Generated by freecad-rs exact plane slicer\n");
    out.push_str(&format!(
        "; LAYER_COUNT:{} LAYER_HEIGHT:{:.3}mm NOZZLE:{:.2}mm FILAMENT:{:.2}mm\n",
        estimate.layer_count,
        estimate.layer_height_mm,
        options.nozzle_diameter,
        options.filament_diameter
    ));
    out.push_str(&format!(
        "; BUILD_SIZE:{:.2}x{:.2}x{:.2}mm RIEMANN_VOL:{:.2}mm3 EST_TIME:{:.1}s FILAMENT:{:.2}mm ({:.2}g)\n",
        estimate.build_size_mm[0],
        estimate.build_size_mm[1],
        estimate.build_size_mm[2],
        estimate.riemann_volume_mm3,
        estimate.estimated_print_time_s,
        estimate.filament_length_mm,
        estimate.filament_mass_g
    ));
    out.push_str("G21 ; metric units (mm)\n");
    out.push_str("G90 ; absolute positioning\n");
    out.push_str("M82 ; absolute extrusion mode\n");
    out.push_str(&format!("M140 S{} ; bed temp\n", options.bed_temp_c));
    out.push_str(&format!("M104 S{} ; nozzle temp\n", options.nozzle_temp_c));
    out.push_str("G28 ; home axes\n");
    out.push_str("G92 E0 ; reset extruder\n");

    let mut e_pos = 0.0_f64;
    let limit = max_layers_preview.unwrap_or(layers.len()).min(layers.len());

    for layer in layers.iter().take(limit) {
        out.push_str(&format!(
            ";LAYER:{} Z:{:.3} AREA:{:.3}mm2 PERIM:{:.3}mm\n",
            layer.layer_index, layer.z, layer.area, layer.contour_length
        ));
        let mut z_moved = false;
        for contour in &layer.contours {
            let Some(&first) = contour.points.first() else {
                continue;
            };
            if !z_moved {
                out.push_str(&format!(
                    "G0 F{travel_feed:.0} X{:.3} Y{:.3} Z{:.3}\n",
                    first.0, first.1, layer.z
                ));
                z_moved = true;
            } else {
                out.push_str(&format!(
                    "G0 F{travel_feed:.0} X{:.3} Y{:.3}\n",
                    first.0, first.1
                ));
            }
            let n = contour.points.len();
            let mut prev = first;
            for i in 1..=n {
                let pt = contour.points.get(i % n).copied().unwrap_or(first);
                let seg_len = pt.sub(prev).norm();
                let seg_vol = seg_len * options.nozzle_diameter * layer.layer_thickness;
                e_pos += seg_vol / fil_area.max(1e-9);
                out.push_str(&format!(
                    "G1 F{print_feed:.0} X{:.3} Y{:.3} E{e_pos:.5}\n",
                    pt.0, pt.1
                ));
                prev = pt;
            }
        }
    }

    if limit < layers.len() {
        out.push_str(&format!(
            "; ... ({} additional layers omitted in preview) ...\n",
            layers.len() - limit
        ));
    }
    out.push_str("M104 S0 ; nozzle off\n");
    out.push_str("M140 S0 ; bed off\n");
    out.push_str("G28 X0 Y0 ; park\n");
    out.push_str("M84 ; disable motors\n");
    out
}

/// Slice a watertight 3D `TriangleMesh` from `z_min` to `z_max` at `options.layer_height`,
/// returning closed per-layer 2D contours, exact Riemann-sum volume convergence, print time &
/// filament estimate, and deterministic G-code perimeter preview.
pub fn slice_mesh(mesh: &TriangleMesh, options: &SliceOptions) -> CadResult<SliceResult> {
    validate_slice_options(options)?;
    if mesh.vertices.is_empty() || mesh.triangles.is_empty() {
        return Err(CadError::InvalidGeometry(
            "cannot slice empty mesh".to_string(),
        ));
    }
    let metrics = analyze_mesh(mesh);
    let z_min = metrics.bbox_min[2];
    let z_max = metrics.bbox_max[2];
    let height = z_max - z_min;
    if !height.is_finite() || height <= 1e-9 {
        return Err(CadError::InvalidGeometry(
            "cannot slice zero-thickness mesh (z_max <= z_min)".to_string(),
        ));
    }

    let raw_layers = (height / options.layer_height).ceil();
    if !raw_layers.is_finite() || raw_layers < 1.0 || raw_layers > (MAX_SLICE_LAYERS as f64) {
        return Err(CadError::InvalidParameter {
            name: "layer_height".to_string(),
            reason: format!(
                "layer count ({raw_layers:.0}) exceeds limit {MAX_SLICE_LAYERS} for height {height:.3} mm"
            ),
        });
    }
    let layer_count = raw_layers as usize;

    let mut layers = Vec::with_capacity(layer_count);
    let mut riemann_volume = 0.0_f64;
    let mut total_contour_length = 0.0_f64;
    let mut total_travel_length = 0.0_f64;
    let mut total_infill_length = 0.0_f64;
    let mut extruded_volume = 0.0_f64;

    let mut cursor = Vec2(0.0, 0.0);
    let walls = options.wall_count.max(1) as f64;

    for idx in 0..layer_count {
        let z_bot = z_min + (idx as f64) * options.layer_height;
        let z_top = (z_bot + options.layer_height).min(z_max);
        let dz = (z_top - z_bot).max(0.0);
        if dz <= 1e-12 {
            continue;
        }
        let z_mid = 0.5 * (z_bot + z_top);
        let contours = extract_z_slice_loops(&mesh.vertices, &mesh.triangles, z_mid);
        let outer_loop_count = contours.iter().filter(|c| !c.is_hole).count();
        let hole_loop_count = contours.len().saturating_sub(outer_loop_count);
        let area: f64 = contours.iter().map(|c| c.signed_area).sum::<f64>().max(0.0);
        let contour_length: f64 = contours.iter().map(|c| c.perimeter).sum();

        for c in &contours {
            if let Some(&start) = c.points.first() {
                total_travel_length += start.sub(cursor).norm();
                cursor = start;
            }
        }

        riemann_volume += area * dz;
        total_contour_length += contour_length;

        // Wall + infill volumetric & path-length estimation
        let wall_area = (contour_length * walls * options.nozzle_diameter).min(area);
        let core_area = (area - wall_area).max(0.0);
        let layer_extruded_area = wall_area + core_area * options.infill_density;
        extruded_volume += layer_extruded_area * dz;
        total_infill_length += (core_area * options.infill_density) / options.nozzle_diameter;

        layers.push(SliceLayer {
            layer_index: idx,
            z: z_mid,
            layer_thickness: dz,
            contours,
            outer_loop_count,
            hole_loop_count,
            area,
            contour_length,
        });
    }

    let fil_r = 0.5 * options.filament_diameter;
    let fil_area = std::f64::consts::PI * fil_r * fil_r;
    let filament_length_mm = extruded_volume / fil_area.max(1e-9);
    // 1 cm^3 = 1000 mm^3
    let filament_mass_g = (extruded_volume / 1000.0) * options.filament_density_g_cm3;

    let total_print_path = total_contour_length * walls + total_infill_length;
    let estimated_print_time_s = total_print_path / options.print_speed_mm_s
        + total_travel_length / options.travel_speed_mm_s;

    let vol_rel_err = if metrics.volume > 1e-12 {
        (riemann_volume - metrics.volume).abs() / metrics.volume
    } else {
        0.0
    };

    let build_size = [
        metrics.bbox_max[0] - metrics.bbox_min[0],
        metrics.bbox_max[1] - metrics.bbox_min[1],
        metrics.bbox_max[2] - metrics.bbox_min[2],
    ];

    let estimate = PrintEstimate {
        layer_count: layers.len(),
        layer_height_mm: options.layer_height,
        build_bbox_min: metrics.bbox_min,
        build_bbox_max: metrics.bbox_max,
        build_size_mm: build_size,
        riemann_volume_mm3: riemann_volume,
        mesh_volume_mm3: metrics.volume,
        volume_convergence_rel_err: vol_rel_err,
        total_contour_length_mm: total_contour_length,
        total_travel_length_mm: total_travel_length,
        extruded_volume_mm3: extruded_volume,
        filament_length_mm,
        filament_mass_g,
        estimated_print_time_s,
    };

    let gcode_preview = generate_gcode(&layers, &estimate, options, Some(10));

    Ok(SliceResult {
        layers,
        estimate,
        gcode_preview,
    })
}

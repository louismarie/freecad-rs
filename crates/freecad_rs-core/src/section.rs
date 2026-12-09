use crate::error::{CadError, CadResult};
use crate::math::{polygon_signed_area_2d, Vec2, Vec3};
use crate::mesh::TriangleMesh;
use crate::slicer::{extract_z_slice_loops, SliceContour};
use serde::{Deserialize, Serialize};
use std::ops::{Add, Sub};

/// Plane specification for 3D cross-section extraction.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum SectionPlane {
    /// Horizontal XY plane at `z = const` (normal `+Z`, u=`+X`, v=`+Y`).
    Xy { z: f64 },
    /// Vertical XZ plane at `y = const` (normal `+Y`, u=`+X`, v=`+Z`).
    Xz { y: f64 },
    /// Vertical YZ plane at `x = const` (normal `+X`, u=`+Y`, v=`+Z`).
    Yz { x: f64 },
    /// Arbitrary oriented plane defined by `origin`, `normal`, and optional `u_axis`.
    Custom {
        origin: [f64; 3],
        normal: [f64; 3],
        #[serde(default)]
        u_axis: Option<[f64; 3]>,
    },
}

impl SectionPlane {
    /// Parse a compact CLI plane specification:
    /// - `z=5.0` / `xy=5.0` -> `SectionPlane::Xy { z: 5.0 }`
    /// - `y=10` / `xz=10`   -> `SectionPlane::Xz { y: 10.0 }`
    /// - `x=0`  / `yz=0`    -> `SectionPlane::Yz { x: 0.0 }`
    /// - `ox,oy,oz:nx,ny,nz` -> `SectionPlane::Custom { origin, normal, u_axis: None }`
    pub fn parse_str(spec: &str) -> CadResult<Self> {
        let s = spec.trim();
        if let Some((lhs, rhs)) = s.split_once('=') {
            let val: f64 = rhs.trim().parse().map_err(|_| CadError::InvalidParameter {
                name: "plane".to_string(),
                reason: format!("invalid coordinate value `{rhs}` in `{spec}`"),
            })?;
            if !val.is_finite() {
                return Err(CadError::InvalidParameter {
                    name: "plane".to_string(),
                    reason: "plane coordinate must be finite".to_string(),
                });
            }
            match lhs.trim().to_ascii_lowercase().as_str() {
                "z" | "xy" => Ok(SectionPlane::Xy { z: val }),
                "y" | "xz" => Ok(SectionPlane::Xz { y: val }),
                "x" | "yz" => Ok(SectionPlane::Yz { x: val }),
                other => Err(CadError::InvalidParameter {
                    name: "plane".to_string(),
                    reason: format!("unknown plane axis `{other}` (expected x, y, z, xy, xz, yz)"),
                }),
            }
        } else if let Some((orig_s, norm_s)) = s.split_once(':') {
            let parse_v3 = |part: &str, label: &str| -> CadResult<[f64; 3]> {
                let vals: Vec<f64> = part
                    .split(',')
                    .map(|tok| tok.trim().parse::<f64>())
                    .collect::<Result<Vec<_>, _>>()
                    .map_err(|_| CadError::InvalidParameter {
                        name: label.to_string(),
                        reason: format!("expected 3 comma-separated numbers in `{part}`"),
                    })?;
                if vals.len() != 3 || vals.iter().any(|v| !v.is_finite()) {
                    return Err(CadError::InvalidParameter {
                        name: label.to_string(),
                        reason: format!("expected 3 finite numbers in `{part}`"),
                    });
                }
                Ok([
                    vals.first().copied().unwrap_or(0.0),
                    vals.get(1).copied().unwrap_or(0.0),
                    vals.get(2).copied().unwrap_or(0.0),
                ])
            };
            let origin = parse_v3(orig_s, "plane.origin")?;
            let normal = parse_v3(norm_s, "plane.normal")?;
            Ok(SectionPlane::Custom {
                origin,
                normal,
                u_axis: None,
            })
        } else {
            Err(CadError::InvalidParameter {
                name: "plane".to_string(),
                reason: format!(
                    "invalid plane syntax `{spec}` (use `z=5`, `x=10`, `y=0`, or `ox,oy,oz:nx,ny,nz`)"
                ),
            })
        }
    }

    /// Resolve the plane to `(origin, u_axis, v_axis, unit_normal)` right-handed orthonormal frame.
    pub fn frame(&self) -> CadResult<(Vec3, Vec3, Vec3, Vec3)> {
        match *self {
            SectionPlane::Xy { z } => {
                if !z.is_finite() {
                    return Err(CadError::InvalidParameter {
                        name: "z".to_string(),
                        reason: "must be finite".to_string(),
                    });
                }
                Ok((
                    Vec3(0.0, 0.0, z),
                    Vec3(1.0, 0.0, 0.0),
                    Vec3(0.0, 1.0, 0.0),
                    Vec3(0.0, 0.0, 1.0),
                ))
            }
            SectionPlane::Xz { y } => {
                if !y.is_finite() {
                    return Err(CadError::InvalidParameter {
                        name: "y".to_string(),
                        reason: "must be finite".to_string(),
                    });
                }
                Ok((
                    Vec3(0.0, y, 0.0),
                    Vec3(1.0, 0.0, 0.0),
                    Vec3(0.0, 0.0, 1.0),
                    Vec3(0.0, -1.0, 0.0),
                ))
            }
            SectionPlane::Yz { x } => {
                if !x.is_finite() {
                    return Err(CadError::InvalidParameter {
                        name: "x".to_string(),
                        reason: "must be finite".to_string(),
                    });
                }
                Ok((
                    Vec3(x, 0.0, 0.0),
                    Vec3(0.0, 1.0, 0.0),
                    Vec3(0.0, 0.0, 1.0),
                    Vec3(1.0, 0.0, 0.0),
                ))
            }
            SectionPlane::Custom {
                origin,
                normal,
                u_axis,
            } => {
                let o = Vec3(origin[0], origin[1], origin[2]);
                let raw_n = Vec3(normal[0], normal[1], normal[2]);
                if !o.is_finite() || !raw_n.is_finite() {
                    return Err(CadError::InvalidParameter {
                        name: "plane".to_string(),
                        reason: "origin and normal must be finite".to_string(),
                    });
                }
                let Some(n) = raw_n.normalized() else {
                    return Err(CadError::InvalidParameter {
                        name: "normal".to_string(),
                        reason: "plane normal must be non-zero".to_string(),
                    });
                };
                let u = if let Some(u_raw) = u_axis {
                    let uv = Vec3(u_raw[0], u_raw[1], u_raw[2]);
                    let proj = uv.sub(n.scale(uv.dot(n)));
                    proj.normalized()
                        .ok_or_else(|| CadError::InvalidParameter {
                            name: "u_axis".to_string(),
                            reason: "u_axis must not be collinear with plane normal".to_string(),
                        })?
                } else {
                    let seed = if n.0.abs() < 0.9 {
                        Vec3(1.0, 0.0, 0.0)
                    } else {
                        Vec3(0.0, 1.0, 0.0)
                    };
                    let proj = seed.sub(n.scale(seed.dot(n)));
                    proj.normalized().unwrap_or(Vec3(1.0, 0.0, 0.0))
                };
                let v = n.cross(u).normalized().unwrap_or(Vec3(0.0, 1.0, 0.0));
                Ok((o, u, v, n))
            }
        }
    }
}

/// Complete analytical 2D cross-section structural engineering properties.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CrossSectionProperties {
    pub plane_origin: [f64; 3],
    pub plane_normal: [f64; 3],
    pub u_axis: [f64; 3],
    pub v_axis: [f64; 3],
    pub contours: Vec<SliceContour>,
    pub outer_loop_count: usize,
    pub hole_loop_count: usize,
    /// Net cross-sectional area `A` (mm^2).
    pub area: f64,
    /// Total wetted / boundary perimeter (mm).
    pub perimeter: f64,
    /// Centroid `(cx, cy)` in local plane `(u, v)` coordinates (mm).
    pub centroid: [f64; 2],
    /// Centroid mapped into 3D world coordinates (mm).
    pub centroid_3d: [f64; 3],
    pub bbox_min: [f64; 2],
    pub bbox_max: [f64; 2],
    /// Second moment of area about centroidal U-axis `Ix = integral(y^2 dA)` (mm^4).
    pub ix: f64,
    /// Second moment of area about centroidal V-axis `Iy = integral(x^2 dA)` (mm^4).
    pub iy: f64,
    /// Product of inertia about centroid `Ixy = integral(x*y dA)` (mm^4).
    pub ixy: f64,
    /// Polar second moment of area `J = Ix + Iy` (mm^4).
    pub polar_j: f64,
    /// Major principal second moment of area `I_max` (mm^4).
    pub i_max: f64,
    /// Minor principal second moment of area `I_min` (mm^4).
    pub i_min: f64,
    /// Principal axis orientation angle in degrees.
    pub principal_angle_deg: f64,
    /// Elastic section modulus about U-axis `Sx = Ix / c_y_max` (mm^3).
    pub section_modulus_x: f64,
    /// Elastic section modulus about V-axis `Sy = Iy / c_x_max` (mm^3).
    pub section_modulus_y: f64,
    /// Radius of gyration `rx = sqrt(Ix / A)` (mm).
    pub radius_of_gyration_x: f64,
    /// Radius of gyration `ry = sqrt(Iy / A)` (mm).
    pub radius_of_gyration_y: f64,
}

/// Compute exact Green's-theorem structural section properties directly from oriented 2D loops
/// (CCW outer loops have positive area; CW hole loops have negative area and subtract cleanly).
pub fn analyze_cross_section_loops(
    loops: &[Vec<Vec2>],
    origin: Vec3,
    u_axis: Vec3,
    v_axis: Vec3,
    normal: Vec3,
) -> CadResult<CrossSectionProperties> {
    if loops.is_empty() {
        return Err(CadError::InvalidGeometry(
            "cross-section contains no closed contours".to_string(),
        ));
    }

    let mut contours: Vec<SliceContour> = Vec::with_capacity(loops.len());
    let mut area = 0.0_f64;
    let mut sx_sum = 0.0_f64;
    let mut sy_sum = 0.0_f64;
    let mut perimeter = 0.0_f64;
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;

    for ring in loops {
        if ring.len() < 3 {
            continue;
        }
        let sa = polygon_signed_area_2d(ring);
        if !sa.is_finite() || sa.abs() < 1e-12 {
            continue;
        }
        let mut perim = 0.0_f64;
        let n = ring.len();
        for i in 0..n {
            let a = ring.get(i).copied().unwrap_or(Vec2::ZERO);
            let b = ring.get((i + 1) % n).copied().unwrap_or(Vec2::ZERO);
            if !a.is_finite() || !b.is_finite() {
                return Err(CadError::InvalidGeometry(
                    "cross-section contains non-finite coordinates".to_string(),
                ));
            }
            let cross = a.0 * b.1 - b.0 * a.1;
            sx_sum += (a.0 + b.0) * cross;
            sy_sum += (a.1 + b.1) * cross;
            perim += b.sub(a).norm();
            min_x = min_x.min(a.0);
            min_y = min_y.min(a.1);
            max_x = max_x.max(a.0);
            max_y = max_y.max(a.1);
        }
        area += sa;
        perimeter += perim;
        contours.push(SliceContour {
            points: ring.clone(),
            signed_area: sa,
            perimeter: perim,
            is_hole: sa < 0.0,
        });
    }

    if contours.is_empty() || !area.is_finite() || area <= 1e-10 {
        return Err(CadError::InvalidGeometry(
            "cross-section has zero or negative net area".to_string(),
        ));
    }

    let cx = sx_sum / (6.0 * area);
    let cy = sy_sum / (6.0 * area);

    // Shift vertices by (-cx, -cy) before computing second moments for optimal numerical stability
    let mut ix_acc = 0.0_f64;
    let mut iy_acc = 0.0_f64;
    let mut ixy_acc = 0.0_f64;
    let mut max_abs_x = 0.0_f64;
    let mut max_abs_y = 0.0_f64;

    for c in &contours {
        let n = c.points.len();
        for i in 0..n {
            let a = c.points.get(i).copied().unwrap_or(Vec2::ZERO);
            let b = c.points.get((i + 1) % n).copied().unwrap_or(Vec2::ZERO);
            let x0 = a.0 - cx;
            let y0 = a.1 - cy;
            let x1 = b.0 - cx;
            let y1 = b.1 - cy;
            max_abs_x = max_abs_x.max(x0.abs());
            max_abs_y = max_abs_y.max(y0.abs());
            let d = x0 * y1 - x1 * y0;
            ix_acc += (y0 * y0 + y0 * y1 + y1 * y1) * d;
            iy_acc += (x0 * x0 + x0 * x1 + x1 * x1) * d;
            ixy_acc += (x0 * y1 + 2.0 * x0 * y0 + 2.0 * x1 * y1 + x1 * y0) * d;
        }
    }

    let ix = (ix_acc / 12.0).max(0.0);
    let iy = (iy_acc / 12.0).max(0.0);
    let ixy = ixy_acc / 24.0;
    let polar_j = ix + iy;

    let i_avg = 0.5 * (ix + iy);
    let mohr_r = (0.25 * (ix - iy) * (ix - iy) + ixy * ixy).sqrt();
    let i_max = i_avg + mohr_r;
    let i_min = (i_avg - mohr_r).max(0.0);
    let principal_angle_deg = if mohr_r > 1e-12 {
        0.5 * (-2.0 * ixy).atan2(ix - iy).to_degrees()
    } else {
        0.0
    };

    let section_modulus_x = if max_abs_y > 1e-12 {
        ix / max_abs_y
    } else {
        0.0
    };
    let section_modulus_y = if max_abs_x > 1e-12 {
        iy / max_abs_x
    } else {
        0.0
    };
    let radius_of_gyration_x = (ix / area).max(0.0).sqrt();
    let radius_of_gyration_y = (iy / area).max(0.0).sqrt();

    let c3 = origin.add(u_axis.scale(cx)).add(v_axis.scale(cy));
    let outer_loop_count = contours.iter().filter(|c| !c.is_hole).count();
    let hole_loop_count = contours.len().saturating_sub(outer_loop_count);

    Ok(CrossSectionProperties {
        plane_origin: [origin.0, origin.1, origin.2],
        plane_normal: [normal.0, normal.1, normal.2],
        u_axis: [u_axis.0, u_axis.1, u_axis.2],
        v_axis: [v_axis.0, v_axis.1, v_axis.2],
        contours,
        outer_loop_count,
        hole_loop_count,
        area,
        perimeter,
        centroid: [cx, cy],
        centroid_3d: [c3.0, c3.1, c3.2],
        bbox_min: [min_x, min_y],
        bbox_max: [max_x, max_y],
        ix,
        iy,
        ixy,
        polar_j,
        i_max,
        i_min,
        principal_angle_deg,
        section_modulus_x,
        section_modulus_y,
        radius_of_gyration_x,
        radius_of_gyration_y,
    })
}

/// Intersect a 3D `TriangleMesh` with an arbitrary `SectionPlane` and compute exact
/// analytical 2D cross-section structural engineering properties (`A`, centroid, `Ix`, `Iy`, `Ixy`,
/// polar `J`, principal moments, section moduli `Sx`/`Sy`, and radii of gyration).
pub fn analyze_mesh_section(
    mesh: &TriangleMesh,
    plane: &SectionPlane,
) -> CadResult<CrossSectionProperties> {
    if mesh.vertices.is_empty() || mesh.triangles.is_empty() {
        return Err(CadError::InvalidGeometry(
            "cannot compute cross-section of empty mesh".to_string(),
        ));
    }
    let (origin, u_axis, v_axis, normal) = plane.frame()?;

    // Project every mesh vertex into the plane's right-handed local frame `(u, v, w)`
    // where the cut plane is `w = 0`.
    let local_verts: Vec<Vec3> = mesh
        .vertices
        .iter()
        .map(|&p| {
            let d = p.sub(origin);
            Vec3(d.dot(u_axis), d.dot(v_axis), d.dot(normal))
        })
        .collect();

    let contours = extract_z_slice_loops(&local_verts, &mesh.triangles, 0.0);
    if contours.is_empty() {
        return Err(CadError::InvalidGeometry(
            "section plane does not intersect mesh interior".to_string(),
        ));
    }

    let loops: Vec<Vec<Vec2>> = contours.into_iter().map(|c| c.points).collect();
    analyze_cross_section_loops(&loops, origin, u_axis, v_axis, normal)
}

/// Export a 2D cross-section engineering plot to standalone SVG showing contours, centroid,
/// and structural moment properties (`A`, `Ix`, `Iy`, `J`, `Sx`, `Sy`).
pub fn export_section_svg(props: &CrossSectionProperties, title: &str) -> CadResult<String> {
    if props.contours.is_empty() {
        return Err(CadError::InvalidGeometry(
            "cannot export SVG for empty cross-section".to_string(),
        ));
    }
    let svg_w = 640.0_f64;
    let svg_h = 520.0_f64;
    let margin = 24.0_f64;
    let info_h = 76.0_f64;
    let span_x = (props.bbox_max[0] - props.bbox_min[0]).max(1e-3);
    let span_y = (props.bbox_max[1] - props.bbox_min[1]).max(1e-3);
    let scale = ((svg_w - 2.0 * margin - 80.0) / span_x)
        .min((svg_h - 2.0 * margin - info_h - 60.0) / span_y);
    let mid_x = 0.5 * (props.bbox_min[0] + props.bbox_max[0]);
    let mid_y = 0.5 * (props.bbox_min[1] + props.bbox_max[1]);
    let cx_px = svg_w * 0.5;
    let cy_px = (svg_h - info_h) * 0.5;
    let map =
        |p: Vec2| -> (f64, f64) { (cx_px + (p.0 - mid_x) * scale, cy_px - (p.1 - mid_y) * scale) };

    let safe_title = title
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;");

    let mut out = String::with_capacity(2048);
    out.push_str(&format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{svg_w:.1}\" height=\"{svg_h:.1}\" viewBox=\"0 0 {svg_w:.1} {svg_h:.1}\">\n"
    ));
    out.push_str("  <style>\n");
    out.push_str("    .bg { fill: #ffffff; }\n");
    out.push_str("    .border { fill: none; stroke: #222222; stroke-width: 1.2; }\n");
    out.push_str(
        "    .section { fill: #d9e8f6; fill-rule: evenodd; stroke: #000000; stroke-width: 1.5; }\n",
    );
    out.push_str("    .centroid { stroke: #cc2222; stroke-width: 1.1; stroke-dasharray: 4 3; }\n");
    out.push_str("    .label { font-family: monospace; font-size: 11px; fill: #111111; }\n");
    out.push_str("  </style>\n");
    out.push_str(&format!(
        "  <rect class=\"bg\" x=\"0\" y=\"0\" width=\"{svg_w:.1}\" height=\"{svg_h:.1}\"/>\n"
    ));
    out.push_str(&format!(
        "  <rect class=\"border\" x=\"{margin:.1}\" y=\"{margin:.1}\" width=\"{:.1}\" height=\"{:.1}\"/>\n",
        svg_w - 2.0 * margin,
        svg_h - 2.0 * margin
    ));

    // Compound path using even-odd fill rule so holes render cleanly
    let mut path_d = String::new();
    for c in &props.contours {
        for (i, &p) in c.points.iter().enumerate() {
            let (sx, sy) = map(p);
            if i == 0 {
                path_d.push_str(&format!("M {sx:.2} {sy:.2} "));
            } else {
                path_d.push_str(&format!("L {sx:.2} {sy:.2} "));
            }
        }
        path_d.push_str("Z ");
    }
    out.push_str(&format!(
        "  <path class=\"section\" d=\"{}\"/>\n",
        path_d.trim()
    ));

    // Centroid crosshair
    let (gcx, gcy) = map(Vec2(props.centroid[0], props.centroid[1]));
    out.push_str(&format!(
        "  <line class=\"centroid\" x1=\"{:.2}\" y1=\"{gcy:.2}\" x2=\"{:.2}\" y2=\"{gcy:.2}\"/>\n",
        gcx - 24.0,
        gcx + 24.0
    ));
    out.push_str(&format!(
        "  <line class=\"centroid\" x1=\"{gcx:.2}\" y1=\"{:.2}\" x2=\"{gcx:.2}\" y2=\"{:.2}\"/>\n",
        gcy - 24.0,
        gcy + 24.0
    ));

    // Summary block
    let tb_y = svg_h - margin - info_h;
    out.push_str(&format!(
        "  <rect class=\"border\" x=\"{margin:.1}\" y=\"{tb_y:.1}\" width=\"{:.1}\" height=\"{info_h:.1}\"/>\n",
        svg_w - 2.0 * margin
    ));
    out.push_str(&format!(
        "  <text class=\"label\" x=\"{:.1}\" y=\"{:.1}\">SECTION: {safe_title} | A={:.3} mm^2 | CENTROID=({:.3}, {:.3}) mm</text>\n",
        margin + 10.0,
        tb_y + 20.0,
        props.area,
        props.centroid[0],
        props.centroid[1]
    ));
    out.push_str(&format!(
        "  <text class=\"label\" x=\"{:.1}\" y=\"{:.1}\">Ix={:.2} | Iy={:.2} | Ixy={:.2} | J={:.2} mm^4</text>\n",
        margin + 10.0,
        tb_y + 42.0,
        props.ix,
        props.iy,
        props.ixy,
        props.polar_j
    ));
    out.push_str(&format!(
        "  <text class=\"label\" x=\"{:.1}\" y=\"{:.1}\">Sx={:.2} | Sy={:.2} mm^3 | rx={:.3} | ry={:.3} mm | theta={:.2} deg</text>\n",
        margin + 10.0,
        tb_y + 64.0,
        props.section_modulus_x,
        props.section_modulus_y,
        props.radius_of_gyration_x,
        props.radius_of_gyration_y,
        props.principal_angle_deg
    ));
    out.push_str("</svg>\n");
    Ok(out)
}

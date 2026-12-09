use crate::csg::{csg_cut, csg_union};
use crate::error::{CadError, CadResult};
use crate::math::{polygon_signed_area_2d, triangulate_polygon_2d, Vec2, Vec3};
use crate::mesh::{analyze_mesh, TriangleMesh};
use crate::nurbs::NurbsCurve;
use crate::primitives::{pad_polygon, revolve_profile, rotate_mesh, translate_mesh, RevolveAxis};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::ops::{Add, Sub};

/// Edge selection set for box/extrusion chamfer and fillet operations.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum EdgeSelector {
    /// All 12 edges of a box (or all sharp edges).
    #[default]
    All,
    /// Only the 4 vertical (Z-parallel) edges.
    Vertical,
    /// Only the 4 top (Z-max) edges.
    Top,
    /// Only the 4 bottom (Z-min) edges.
    Bottom,
}

fn validate_positive(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() || v <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: "must be finite and strictly positive".to_string(),
        });
    }
    Ok(())
}

fn push_quad(tris: &mut Vec<[usize; 3]>, a: usize, b: usize, c: usize, d: usize) {
    tris.push([a, b, c]);
    tris.push([a, c, d]);
}

/// Exact analytical volume of a chamfered box (`sx x sy x sz`) with chamfer distance `d`.
pub fn chamfer_box_analytical_volume(
    sx: f64,
    sy: f64,
    sz: f64,
    d: f64,
    edges: EdgeSelector,
) -> f64 {
    let v_box = sx * sy * sz;
    match edges {
        // 4 vertical edges: each removes a triangular prism of area 0.5*d^2 and height sz
        EdgeSelector::Vertical => v_box - 2.0 * d * d * sz,
        // 4 top or 4 bottom edges: 4 prisms minus 4 corner overlap pyramids = (W+D)d^2 - 4/3 d^3
        EdgeSelector::Top | EdgeSelector::Bottom => {
            v_box - (sx + sy) * d * d + (4.0 / 3.0) * d * d * d
        }
        // All 12 edges: 12 edge bevels + 8 corner tetrahedra
        EdgeSelector::All => v_box - 2.0 * d * d * (sx + sy + sz) + (16.0 / 3.0) * d * d * d,
    }
}

/// Exact analytical smooth volume of a filleted box (`sx x sy x sz`) with radius `r`.
pub fn fillet_box_analytical_volume(sx: f64, sy: f64, sz: f64, r: f64, edges: EdgeSelector) -> f64 {
    match edges {
        EdgeSelector::Vertical => (sx * sy - (4.0 - PI) * r * r) * sz,
        EdgeSelector::Top | EdgeSelector::Bottom => {
            // Integral_{0}^{pi/2} (W - 2r(1-cos t))(D - 2r(1-cos t)) * r cos t dt
            // = W*D*r - 2r^2*(W+D)*(1 - pi/4) + 4r^3*(1 - pi/2 + 2/3)
            let base = sx * sy * (sz - r);
            let cap = sx * sy * r - 2.0 * r * r * (sx + sy) * (1.0 - PI * 0.25)
                + 4.0 * r * r * r * (5.0 / 3.0 - PI * 0.5);
            base + cap
        }
        EdgeSelector::All => {
            // Exact Steiner Minkowski-sum volume of inner box (W-2r, D-2r, H-2r) + sphere(r)
            let a = sx - 2.0 * r;
            let b = sy - 2.0 * r;
            let c = sz - 2.0 * r;
            a * b * c
                + 2.0 * r * (a * b + a * c + b * c)
                + PI * r * r * (a + b + c)
                + (4.0 / 3.0) * PI * r * r * r
        }
    }
}

/// Chamfer a rectangular box (`sx x sy x sz`) along the selected edge set by `distance`.
/// Produces a watertight, manifold mesh (Euler = 2) with exact analytical volume.
pub fn chamfer_box(
    sx: f64,
    sy: f64,
    sz: f64,
    distance: f64,
    edges: EdgeSelector,
    center: bool,
) -> CadResult<TriangleMesh> {
    validate_positive("sx", sx)?;
    validate_positive("sy", sy)?;
    validate_positive("sz", sz)?;
    validate_positive("distance", distance)?;

    let d = distance;
    match edges {
        EdgeSelector::Vertical => {
            if 2.0 * d >= sx.min(sy) - 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "distance".to_string(),
                    reason: "vertical chamfer distance must be < min(sx, sy) / 2".to_string(),
                });
            }
            let poly = vec![
                Vec2(d, 0.0),
                Vec2(sx - d, 0.0),
                Vec2(sx, d),
                Vec2(sx, sy - d),
                Vec2(sx - d, sy),
                Vec2(d, sy),
                Vec2(0.0, sy - d),
                Vec2(0.0, d),
            ];
            let mut mesh = pad_polygon(&poly, sz, false)?;
            if center {
                mesh = translate_mesh(mesh, -sx * 0.5, -sy * 0.5, -sz * 0.5);
            }
            Ok(mesh)
        }
        EdgeSelector::Top => {
            if 2.0 * d >= sx.min(sy) - 1e-9 || d >= sz - 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "distance".to_string(),
                    reason: "top chamfer distance must be < min(sx/2, sy/2, sz)".to_string(),
                });
            }
            let z_mid = sz - d;
            let vertices = vec![
                // Bottom ring (0..4)
                Vec3(0.0, 0.0, 0.0),
                Vec3(sx, 0.0, 0.0),
                Vec3(sx, sy, 0.0),
                Vec3(0.0, sy, 0.0),
                // Mid ring (4..8)
                Vec3(0.0, 0.0, z_mid),
                Vec3(sx, 0.0, z_mid),
                Vec3(sx, sy, z_mid),
                Vec3(0.0, sy, z_mid),
                // Top inset ring (8..12)
                Vec3(d, d, sz),
                Vec3(sx - d, d, sz),
                Vec3(sx - d, sy - d, sz),
                Vec3(d, sy - d, sz),
            ];
            let mut triangles = Vec::with_capacity(20);
            // Bottom cap (-Z)
            push_quad(&mut triangles, 0, 3, 2, 1);
            // Vertical sides
            for i in 0..4 {
                let next = (i + 1) % 4;
                push_quad(&mut triangles, i, next, 4 + next, 4 + i);
            }
            // Top chamfer bevels
            for i in 0..4 {
                let next = (i + 1) % 4;
                push_quad(&mut triangles, 4 + i, 4 + next, 8 + next, 8 + i);
            }
            // Top cap (+Z)
            push_quad(&mut triangles, 8, 9, 10, 11);

            let mut mesh = TriangleMesh {
                vertices,
                triangles,
            };
            if center {
                mesh = translate_mesh(mesh, -sx * 0.5, -sy * 0.5, -sz * 0.5);
            }
            Ok(mesh)
        }
        EdgeSelector::Bottom => {
            if 2.0 * d >= sx.min(sy) - 1e-9 || d >= sz - 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "distance".to_string(),
                    reason: "bottom chamfer distance must be < min(sx/2, sy/2, sz)".to_string(),
                });
            }
            let vertices = vec![
                // Bottom inset ring (0..4)
                Vec3(d, d, 0.0),
                Vec3(sx - d, d, 0.0),
                Vec3(sx - d, sy - d, 0.0),
                Vec3(d, sy - d, 0.0),
                // Mid ring (4..8)
                Vec3(0.0, 0.0, d),
                Vec3(sx, 0.0, d),
                Vec3(sx, sy, d),
                Vec3(0.0, sy, d),
                // Top ring (8..12)
                Vec3(0.0, 0.0, sz),
                Vec3(sx, 0.0, sz),
                Vec3(sx, sy, sz),
                Vec3(0.0, sy, sz),
            ];
            let mut triangles = Vec::with_capacity(20);
            push_quad(&mut triangles, 0, 3, 2, 1);
            for i in 0..4 {
                let next = (i + 1) % 4;
                push_quad(&mut triangles, i, next, 4 + next, 4 + i);
            }
            for i in 0..4 {
                let next = (i + 1) % 4;
                push_quad(&mut triangles, 4 + i, 4 + next, 8 + next, 8 + i);
            }
            push_quad(&mut triangles, 8, 9, 10, 11);

            let mut mesh = TriangleMesh {
                vertices,
                triangles,
            };
            if center {
                mesh = translate_mesh(mesh, -sx * 0.5, -sy * 0.5, -sz * 0.5);
            }
            Ok(mesh)
        }
        EdgeSelector::All => {
            if 2.0 * d >= sx.min(sy).min(sz) - 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "distance".to_string(),
                    reason: "all-edge chamfer distance must be < min(sx, sy, sz) / 2".to_string(),
                });
            }
            let vertices = vec![
                // 0..4 Bottom (z = 0)
                Vec3(d, d, 0.0),
                Vec3(sx - d, d, 0.0),
                Vec3(sx - d, sy - d, 0.0),
                Vec3(d, sy - d, 0.0),
                // 4..8 Top (z = sz)
                Vec3(d, d, sz),
                Vec3(sx - d, d, sz),
                Vec3(sx - d, sy - d, sz),
                Vec3(d, sy - d, sz),
                // 8..12 Front (y = 0)
                Vec3(d, 0.0, d),
                Vec3(sx - d, 0.0, d),
                Vec3(sx - d, 0.0, sz - d),
                Vec3(d, 0.0, sz - d),
                // 12..16 Back (y = sy)
                Vec3(d, sy, d),
                Vec3(sx - d, sy, d),
                Vec3(sx - d, sy, sz - d),
                Vec3(d, sy, sz - d),
                // 16..20 Left (x = 0)
                Vec3(0.0, d, d),
                Vec3(0.0, sy - d, d),
                Vec3(0.0, sy - d, sz - d),
                Vec3(0.0, d, sz - d),
                // 20..24 Right (x = sx)
                Vec3(sx, d, d),
                Vec3(sx, sy - d, d),
                Vec3(sx, sy - d, sz - d),
                Vec3(sx, d, sz - d),
            ];
            let mut triangles = Vec::with_capacity(44);
            // 6 main rectangular faces
            push_quad(&mut triangles, 0, 3, 2, 1); // Bottom (-Z)
            push_quad(&mut triangles, 4, 5, 6, 7); // Top (+Z)
            push_quad(&mut triangles, 8, 9, 10, 11); // Front (-Y)
            push_quad(&mut triangles, 13, 12, 15, 14); // Back (+Y)
            push_quad(&mut triangles, 17, 16, 19, 18); // Left (-X)
            push_quad(&mut triangles, 20, 21, 22, 23); // Right (+X)

            // 12 edge bevel faces
            push_quad(&mut triangles, 0, 1, 9, 8); // Bottom-Front
            push_quad(&mut triangles, 2, 3, 12, 13); // Bottom-Back
            push_quad(&mut triangles, 3, 0, 16, 17); // Bottom-Left
            push_quad(&mut triangles, 1, 2, 21, 20); // Bottom-Right
            push_quad(&mut triangles, 5, 4, 11, 10); // Top-Front
            push_quad(&mut triangles, 7, 6, 14, 15); // Top-Back
            push_quad(&mut triangles, 4, 7, 18, 19); // Top-Left
            push_quad(&mut triangles, 6, 5, 23, 22); // Top-Right
            push_quad(&mut triangles, 8, 11, 19, 16); // Front-Left
            push_quad(&mut triangles, 10, 9, 20, 23); // Front-Right
            push_quad(&mut triangles, 15, 12, 17, 18); // Back-Left
            push_quad(&mut triangles, 13, 14, 22, 21); // Back-Right

            // 8 triangular corner facets
            triangles.push([0, 8, 16]);
            triangles.push([1, 20, 9]);
            triangles.push([2, 13, 21]);
            triangles.push([3, 17, 12]);
            triangles.push([4, 19, 11]);
            triangles.push([5, 10, 23]);
            triangles.push([6, 22, 14]);
            triangles.push([7, 15, 18]);

            let mut mesh = TriangleMesh {
                vertices,
                triangles,
            };
            if center {
                mesh = translate_mesh(mesh, -sx * 0.5, -sy * 0.5, -sz * 0.5);
            }
            Ok(mesh)
        }
    }
}

/// Smoothly fillet a rectangular box (`sx x sy x sz`) along the selected edge set
/// with radius `radius` and `segments` arc subdivisions per 90-degree bend.
/// Produces a watertight, manifold mesh (Euler = 2).
pub fn fillet_box(
    sx: f64,
    sy: f64,
    sz: f64,
    radius: f64,
    segments: usize,
    edges: EdgeSelector,
    center: bool,
) -> CadResult<TriangleMesh> {
    validate_positive("sx", sx)?;
    validate_positive("sy", sy)?;
    validate_positive("sz", sz)?;
    validate_positive("radius", radius)?;
    let seg = segments.max(2);
    let r = radius;

    match edges {
        EdgeSelector::Vertical => {
            if 2.0 * r >= sx.min(sy) - 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "radius".to_string(),
                    reason: "vertical fillet radius must be < min(sx, sy) / 2".to_string(),
                });
            }
            // Build CCW rounded rectangle polygon in XY
            let corners = [
                (sx - r, r, -PI * 0.5, 0.0),     // bottom-right
                (sx - r, sy - r, 0.0, PI * 0.5), // top-right
                (r, sy - r, PI * 0.5, PI),       // top-left
                (r, r, PI, 1.5 * PI),            // bottom-left
            ];
            let mut poly = Vec::with_capacity(4 * (seg + 1));
            for (cx, cy, a0, a1) in corners {
                for i in 0..=seg {
                    let t = (i as f64) / (seg as f64);
                    let ang = a0 + (a1 - a0) * t;
                    poly.push(Vec2(cx + r * ang.cos(), cy + r * ang.sin()));
                }
            }
            let mut mesh = pad_polygon(&poly, sz, false)?;
            if center {
                mesh = translate_mesh(mesh, -sx * 0.5, -sy * 0.5, -sz * 0.5);
            }
            Ok(mesh)
        }
        EdgeSelector::Top => {
            if 2.0 * r >= sx.min(sy) - 1e-9 || r >= sz - 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "radius".to_string(),
                    reason: "top fillet radius must be < min(sx/2, sy/2, sz)".to_string(),
                });
            }
            let mut sections: Vec<(Vec<Vec2>, f64)> = Vec::with_capacity(seg + 2);
            sections.push((
                vec![Vec2(0.0, 0.0), Vec2(sx, 0.0), Vec2(sx, sy), Vec2(0.0, sy)],
                0.0,
            ));
            for k in 0..=seg {
                let theta = (PI * 0.5) * (k as f64) / (seg as f64);
                let z = (sz - r) + r * theta.sin();
                let ins = r * (1.0 - theta.cos());
                if k == 0 && z <= 1e-9 {
                    continue;
                }
                sections.push((
                    vec![
                        Vec2(ins, ins),
                        Vec2(sx - ins, ins),
                        Vec2(sx - ins, sy - ins),
                        Vec2(ins, sy - ins),
                    ],
                    z,
                ));
            }
            let mut mesh = loft_sections(&sections)?;
            if center {
                mesh = translate_mesh(mesh, -sx * 0.5, -sy * 0.5, -sz * 0.5);
            }
            Ok(mesh)
        }
        EdgeSelector::Bottom => {
            if 2.0 * r >= sx.min(sy) - 1e-9 || r >= sz - 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "radius".to_string(),
                    reason: "bottom fillet radius must be < min(sx/2, sy/2, sz)".to_string(),
                });
            }
            let mut sections: Vec<(Vec<Vec2>, f64)> = Vec::with_capacity(seg + 2);
            for k in (0..=seg).rev() {
                let theta = (PI * 0.5) * (k as f64) / (seg as f64);
                let z = r * (1.0 - theta.sin());
                let ins = r * (1.0 - theta.cos());
                sections.push((
                    vec![
                        Vec2(ins, ins),
                        Vec2(sx - ins, ins),
                        Vec2(sx - ins, sy - ins),
                        Vec2(ins, sy - ins),
                    ],
                    z,
                ));
            }
            sections.push((
                vec![Vec2(0.0, 0.0), Vec2(sx, 0.0), Vec2(sx, sy), Vec2(0.0, sy)],
                sz,
            ));
            let mut mesh = loft_sections(&sections)?;
            if center {
                mesh = translate_mesh(mesh, -sx * 0.5, -sy * 0.5, -sz * 0.5);
            }
            Ok(mesh)
        }
        EdgeSelector::All => {
            if 2.0 * r >= sx.min(sy).min(sz) - 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "radius".to_string(),
                    reason: "all-edge fillet radius must be < min(sx, sy, sz) / 2".to_string(),
                });
            }
            // Each half of a 90-degree edge blend uses n = max(1, seg/2) subdivisions
            // so every cylindrical edge gets 2*n uniform angular segments and corners are
            // smooth cube-sphere octants.
            let n = (seg / 2).max(1);
            let m = 2 * n + 1;

            let axis_map = |t: usize, len: f64| -> (f64, f64) {
                if t <= n {
                    let frac = ((n - t) as f64) / (n as f64);
                    (r, -(PI * 0.25 * frac).tan())
                } else {
                    let frac = ((t - (n + 1)) as f64) / (n as f64);
                    (len - r, (PI * 0.25 * frac).tan())
                }
            };

            let mut vert_map: BTreeMap<(usize, usize, usize), usize> = BTreeMap::new();
            let mut vertices: Vec<Vec3> = Vec::new();

            let mut get_or_insert = |ix: usize, iy: usize, iz: usize| -> usize {
                if let Some(&idx) = vert_map.get(&(ix, iy, iz)) {
                    return idx;
                }
                let (cx, ux) = axis_map(ix, sx);
                let (cy, uy) = axis_map(iy, sy);
                let (cz, uz) = axis_map(iz, sz);
                let dir = Vec3(ux, uy, uz).normalized().unwrap_or(Vec3(0.0, 0.0, 1.0));
                let pos = Vec3(cx + r * dir.0, cy + r * dir.1, cz + r * dir.2);
                let idx = vertices.len();
                vertices.push(pos);
                vert_map.insert((ix, iy, iz), idx);
                idx
            };

            let mut triangles: Vec<[usize; 3]> = Vec::with_capacity(12 * m * m);

            // -Z face (iz = 0): outward normal -Z
            for ix in 0..m {
                for iy in 0..m {
                    let a = get_or_insert(ix, iy, 0);
                    let b = get_or_insert(ix, iy + 1, 0);
                    let c = get_or_insert(ix + 1, iy + 1, 0);
                    let d = get_or_insert(ix + 1, iy, 0);
                    push_quad(&mut triangles, a, b, c, d);
                }
            }
            // +Z face (iz = m): outward normal +Z
            for ix in 0..m {
                for iy in 0..m {
                    let a = get_or_insert(ix, iy, m);
                    let b = get_or_insert(ix + 1, iy, m);
                    let c = get_or_insert(ix + 1, iy + 1, m);
                    let d = get_or_insert(ix, iy + 1, m);
                    push_quad(&mut triangles, a, b, c, d);
                }
            }
            // -Y face (iy = 0): outward normal -Y
            for ix in 0..m {
                for iz in 0..m {
                    let a = get_or_insert(ix, 0, iz);
                    let b = get_or_insert(ix + 1, 0, iz);
                    let c = get_or_insert(ix + 1, 0, iz + 1);
                    let d = get_or_insert(ix, 0, iz + 1);
                    push_quad(&mut triangles, a, b, c, d);
                }
            }
            // +Y face (iy = m): outward normal +Y
            for ix in 0..m {
                for iz in 0..m {
                    let a = get_or_insert(ix, m, iz);
                    let b = get_or_insert(ix, m, iz + 1);
                    let c = get_or_insert(ix + 1, m, iz + 1);
                    let d = get_or_insert(ix + 1, m, iz);
                    push_quad(&mut triangles, a, b, c, d);
                }
            }
            // -X face (ix = 0): outward normal -X
            for iy in 0..m {
                for iz in 0..m {
                    let a = get_or_insert(0, iy, iz);
                    let b = get_or_insert(0, iy, iz + 1);
                    let c = get_or_insert(0, iy + 1, iz + 1);
                    let d = get_or_insert(0, iy + 1, iz);
                    push_quad(&mut triangles, a, b, c, d);
                }
            }
            // +X face (ix = m): outward normal +X
            for iy in 0..m {
                for iz in 0..m {
                    let a = get_or_insert(m, iy, iz);
                    let b = get_or_insert(m, iy + 1, iz);
                    let c = get_or_insert(m, iy + 1, iz + 1);
                    let d = get_or_insert(m, iy, iz + 1);
                    push_quad(&mut triangles, a, b, c, d);
                }
            }

            let mut mesh = TriangleMesh {
                vertices,
                triangles,
            };
            if center {
                mesh = translate_mesh(mesh, -sx * 0.5, -sy * 0.5, -sz * 0.5);
            }
            Ok(mesh)
        }
    }
}

/// Detect whether `mesh` is an axis-aligned rectangular box, returning `(min, size)` if so.
fn detect_axis_aligned_box(mesh: &TriangleMesh) -> Option<(Vec3, Vec3)> {
    let m = analyze_mesh(mesh);
    if !m.watertight || m.euler_characteristic != 2 || mesh.vertices.is_empty() {
        return None;
    }
    let sx = m.bbox_max[0] - m.bbox_min[0];
    let sy = m.bbox_max[1] - m.bbox_min[1];
    let sz = m.bbox_max[2] - m.bbox_min[2];
    if sx <= 1e-9 || sy <= 1e-9 || sz <= 1e-9 {
        return None;
    }
    let box_vol = sx * sy * sz;
    if (m.volume - box_vol).abs() > 1e-4 * box_vol.max(1.0) {
        return None;
    }
    let tol = 1e-5 * sx.max(sy).max(sz);
    for v in &mesh.vertices {
        let on_x = (v.0 - m.bbox_min[0]).abs() <= tol || (v.0 - m.bbox_max[0]).abs() <= tol;
        let on_y = (v.1 - m.bbox_min[1]).abs() <= tol || (v.1 - m.bbox_max[1]).abs() <= tol;
        let on_z = (v.2 - m.bbox_min[2]).abs() <= tol || (v.2 - m.bbox_max[2]).abs() <= tol;
        if !(on_x && on_y && on_z) {
            return None;
        }
    }
    Some((
        Vec3(m.bbox_min[0], m.bbox_min[1], m.bbox_min[2]),
        Vec3(sx, sy, sz),
    ))
}

/// Chamfer all corners of a 2D closed polygon by `distance`.
pub fn chamfer_polygon_2d(profile: &[Vec2], distance: f64) -> CadResult<Vec<Vec2>> {
    validate_positive("distance", distance)?;
    let n = profile.len();
    if n < 3 {
        return Err(CadError::InvalidProfile(
            "chamfer profile must have at least 3 vertices".to_string(),
        ));
    }
    let area = polygon_signed_area_2d(profile);
    if area.abs() < 1e-12 {
        return Err(CadError::InvalidProfile(
            "chamfer profile has zero area".to_string(),
        ));
    }
    let pts: Vec<Vec2> = if area > 0.0 {
        profile.to_vec()
    } else {
        profile.iter().copied().rev().collect()
    };

    let mut out = Vec::with_capacity(2 * n);
    for i in 0..n {
        let prev = pts.get((i + n - 1) % n).copied().unwrap_or(Vec2::ZERO);
        let cur = pts.get(i).copied().unwrap_or(Vec2::ZERO);
        let next = pts.get((i + 1) % n).copied().unwrap_or(Vec2::ZERO);
        let v_prev = prev.sub(cur);
        let v_next = next.sub(cur);
        let l_prev = v_prev.norm();
        let l_next = v_next.norm();
        if l_prev <= 2.0 * distance + 1e-9 || l_next <= 2.0 * distance + 1e-9 {
            return Err(CadError::InvalidParameter {
                name: "distance".to_string(),
                reason: "chamfer distance exceeds half of an adjacent polygon edge".to_string(),
            });
        }
        out.push(cur.add(v_prev.scale(distance / l_prev)));
        out.push(cur.add(v_next.scale(distance / l_next)));
    }
    Ok(out)
}

/// Fillet all corners of a 2D closed polygon with arc radius `radius` and `segments` per bend.
pub fn fillet_polygon_2d(profile: &[Vec2], radius: f64, segments: usize) -> CadResult<Vec<Vec2>> {
    validate_positive("radius", radius)?;
    let seg = segments.max(2);
    let n = profile.len();
    if n < 3 {
        return Err(CadError::InvalidProfile(
            "fillet profile must have at least 3 vertices".to_string(),
        ));
    }
    let area = polygon_signed_area_2d(profile);
    if area.abs() < 1e-12 {
        return Err(CadError::InvalidProfile(
            "fillet profile has zero area".to_string(),
        ));
    }
    let pts: Vec<Vec2> = if area > 0.0 {
        profile.to_vec()
    } else {
        profile.iter().copied().rev().collect()
    };

    let mut out = Vec::with_capacity(n * (seg + 1));
    for i in 0..n {
        let prev = pts.get((i + n - 1) % n).copied().unwrap_or(Vec2::ZERO);
        let cur = pts.get(i).copied().unwrap_or(Vec2::ZERO);
        let next = pts.get((i + 1) % n).copied().unwrap_or(Vec2::ZERO);
        let v1 = prev.sub(cur);
        let v2 = next.sub(cur);
        let l1 = v1.norm();
        let l2 = v2.norm();
        if l1 <= 1e-9 || l2 <= 1e-9 {
            out.push(cur);
            continue;
        }
        let u1 = v1.scale(1.0 / l1);
        let u2 = v2.scale(1.0 / l2);
        let dot = u1.dot(u2).clamp(-1.0, 1.0);
        let angle = dot.acos();
        if angle < 1e-4 || (PI - angle).abs() < 1e-4 {
            out.push(cur);
            continue;
        }
        let half = angle * 0.5;
        let tan_dist = radius / half.tan();
        if tan_dist >= l1 * 0.49 || tan_dist >= l2 * 0.49 {
            return Err(CadError::InvalidParameter {
                name: "radius".to_string(),
                reason: "fillet radius too large for adjacent polygon edges".to_string(),
            });
        }
        let t1 = cur.add(u1.scale(tan_dist));
        let t2 = cur.add(u2.scale(tan_dist));
        let bis = u1.add(u2);
        let bis_norm = bis.norm();
        if bis_norm <= 1e-12 {
            out.push(cur);
            continue;
        }
        let center_dist = radius / half.sin();
        let center = cur.add(bis.scale(center_dist / bis_norm));

        let a1 = (t1.1 - center.1).atan2(t1.0 - center.0);
        let a2 = (t2.1 - center.1).atan2(t2.0 - center.0);
        let mut delta = a2 - a1;
        while delta > PI {
            delta -= 2.0 * PI;
        }
        while delta < -PI {
            delta += 2.0 * PI;
        }

        for k in 0..=seg {
            let frac = (k as f64) / (seg as f64);
            let ang = a1 + delta * frac;
            out.push(Vec2(
                center.0 + radius * ang.cos(),
                center.1 + radius * ang.sin(),
            ));
        }
    }
    Ok(out)
}

/// Detect an extruded Z-prism mesh and return `(z_min, z_max, ccw_2d_profile)` if possible.
fn extract_extruded_prism_profile(mesh: &TriangleMesh) -> Option<(f64, f64, Vec<Vec2>)> {
    let m = analyze_mesh(mesh);
    if !m.watertight || m.euler_characteristic != 2 {
        return None;
    }
    let z_min = m.bbox_min[2];
    let z_max = m.bbox_max[2];
    let height = z_max - z_min;
    if height <= 1e-9 {
        return None;
    }
    let tol = 1e-5 * height.max(1.0);
    // All vertices must lie on z_min or z_max
    for v in &mesh.vertices {
        if (v.2 - z_min).abs() > tol && (v.2 - z_max).abs() > tol {
            return None;
        }
    }
    // Extract boundary edges on bottom face (z == z_min) from vertical side triangles
    let mut next_map: BTreeMap<usize, usize> = BTreeMap::new();
    for &[a, b, c] in &mesh.triangles {
        let (Some(&va), Some(&vb), Some(&vc)) = (
            mesh.vertices.get(a),
            mesh.vertices.get(b),
            mesh.vertices.get(c),
        ) else {
            continue;
        };
        let n = vb.sub(va).cross(vc.sub(va));
        if n.2.abs() < 1e-6 * n.norm().max(1e-12) {
            // Vertical wall triangle: find edge with both endpoints on z_min
            for (u, v) in [(a, b), (b, c), (c, a)] {
                if let (Some(&pu), Some(&pv)) = (mesh.vertices.get(u), mesh.vertices.get(v)) {
                    if (pu.2 - z_min).abs() <= tol && (pv.2 - z_min).abs() <= tol {
                        next_map.insert(u, v);
                    }
                }
            }
        }
    }
    if next_map.len() < 3 {
        return None;
    }
    let start = *next_map.keys().next()?;
    let mut ring = Vec::with_capacity(next_map.len());
    let mut cur = start;
    for _ in 0..=next_map.len() {
        let p = mesh.vertices.get(cur)?;
        ring.push(Vec2(p.0, p.1));
        cur = *next_map.get(&cur)?;
        if cur == start {
            break;
        }
    }
    if cur != start || ring.len() != next_map.len() {
        return None;
    }
    Some((z_min, z_max, ring))
}

/// Apply a chamfer operation to a solid mesh (box or Z-extruded prism).
pub fn chamfer_mesh(
    mesh: &TriangleMesh,
    distance: f64,
    edges: EdgeSelector,
) -> CadResult<TriangleMesh> {
    if let Some((origin, size)) = detect_axis_aligned_box(mesh) {
        let c = chamfer_box(size.0, size.1, size.2, distance, edges, false)?;
        return Ok(translate_mesh(c, origin.0, origin.1, origin.2));
    }
    if let Some((z_min, z_max, poly)) = extract_extruded_prism_profile(mesh) {
        let chamfered = chamfer_polygon_2d(&poly, distance)?;
        let padded = pad_polygon(&chamfered, z_max - z_min, false)?;
        return Ok(translate_mesh(padded, 0.0, 0.0, z_min));
    }
    Err(CadError::InvalidGeometry(
        "chamfer_mesh supports axis-aligned boxes and Z-extruded prism solids".to_string(),
    ))
}

/// Apply a smooth multi-segment fillet operation to a solid mesh (box or Z-extruded prism).
pub fn fillet_mesh(
    mesh: &TriangleMesh,
    radius: f64,
    segments: usize,
    edges: EdgeSelector,
) -> CadResult<TriangleMesh> {
    if let Some((origin, size)) = detect_axis_aligned_box(mesh) {
        let f = fillet_box(size.0, size.1, size.2, radius, segments, edges, false)?;
        return Ok(translate_mesh(f, origin.0, origin.1, origin.2));
    }
    if let Some((z_min, z_max, poly)) = extract_extruded_prism_profile(mesh) {
        let filleted = fillet_polygon_2d(&poly, radius, segments)?;
        let padded = pad_polygon(&filleted, z_max - z_min, false)?;
        return Ok(translate_mesh(padded, 0.0, 0.0, z_min));
    }
    Err(CadError::InvalidGeometry(
        "fillet_mesh supports axis-aligned boxes and Z-extruded prism solids".to_string(),
    ))
}

/// Resample a closed 2D polygon uniformly along its perimeter to `target_count` vertices.
fn resample_polygon_2d(pts: &[Vec2], target_count: usize) -> Vec<Vec2> {
    let n = pts.len();
    if n == target_count || n == 0 || target_count == 0 {
        return pts.to_vec();
    }
    let mut cum_len = Vec::with_capacity(n + 1);
    cum_len.push(0.0);
    let mut total = 0.0;
    for i in 0..n {
        let a = pts.get(i).copied().unwrap_or(Vec2::ZERO);
        let b = pts.get((i + 1) % n).copied().unwrap_or(Vec2::ZERO);
        total += b.sub(a).norm();
        cum_len.push(total);
    }
    if total <= 1e-12 {
        return pts.to_vec();
    }

    let mut out = Vec::with_capacity(target_count);
    for k in 0..target_count {
        let target_s = total * (k as f64) / (target_count as f64);
        let mut seg_idx = 0usize;
        while seg_idx + 1 < n {
            if cum_len.get(seg_idx + 1).copied().unwrap_or(total) >= target_s {
                break;
            }
            seg_idx += 1;
        }
        let s0 = cum_len.get(seg_idx).copied().unwrap_or(0.0);
        let s1 = cum_len.get(seg_idx + 1).copied().unwrap_or(total);
        let a = pts.get(seg_idx).copied().unwrap_or(Vec2::ZERO);
        let b = pts.get((seg_idx + 1) % n).copied().unwrap_or(Vec2::ZERO);
        let denom = (s1 - s0).max(1e-12);
        let t = ((target_s - s0) / denom).clamp(0.0, 1.0);
        out.push(Vec2(a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t));
    }
    out
}

/// Align `ring_b` cyclically so total squared vertex distance to `ring_a` is minimized.
fn align_ring_phase(ring_a: &[Vec2], ring_b: &[Vec2]) -> Vec<Vec2> {
    let n = ring_a.len();
    if n == 0 || ring_b.len() != n {
        return ring_b.to_vec();
    }
    let mut best_shift = 0usize;
    let mut best_cost = f64::INFINITY;
    for shift in 0..n {
        let mut cost = 0.0;
        for i in 0..n {
            let pa = ring_a.get(i).copied().unwrap_or(Vec2::ZERO);
            let pb = ring_b.get((i + shift) % n).copied().unwrap_or(Vec2::ZERO);
            cost += pa.sub(pb).norm_sq();
        }
        if cost < best_cost {
            best_cost = cost;
            best_shift = shift;
        }
    }
    let mut aligned = Vec::with_capacity(n);
    for i in 0..n {
        if let Some(&p) = ring_b.get((i + best_shift) % n) {
            aligned.push(p);
        }
    }
    aligned
}

/// Loft a watertight solid through two or more 2D closed cross-sections positioned at Z elevations.
/// Each entry is `(profile_2d, z_elevation)` in strictly increasing `z` order.
pub fn loft_sections(sections: &[(Vec<Vec2>, f64)]) -> CadResult<TriangleMesh> {
    if sections.len() < 2 {
        return Err(CadError::InvalidProfile(
            "loft requires at least 2 cross-sections".to_string(),
        ));
    }

    let mut prev_z = f64::NEG_INFINITY;
    let mut normalized: Vec<(Vec<Vec2>, f64)> = Vec::with_capacity(sections.len());
    let mut max_n = 0usize;

    for (idx, (pts, z)) in sections.iter().enumerate() {
        if !z.is_finite() {
            return Err(CadError::InvalidParameter {
                name: format!("section[{idx}].z"),
                reason: "z elevation must be finite".to_string(),
            });
        }
        if *z <= prev_z + 1e-9 {
            return Err(CadError::InvalidProfile(
                "loft section elevations must be strictly increasing".to_string(),
            ));
        }
        prev_z = *z;
        if pts.len() < 3 {
            return Err(CadError::InvalidProfile(format!(
                "loft section {idx} must have at least 3 vertices"
            )));
        }
        for p in pts {
            if !p.is_finite() {
                return Err(CadError::InvalidProfile(
                    "loft section contains non-finite coordinates".to_string(),
                ));
            }
        }
        let area = polygon_signed_area_2d(pts);
        if area.abs() < 1e-12 {
            return Err(CadError::InvalidProfile(format!(
                "loft section {idx} has zero area"
            )));
        }
        let ccw: Vec<Vec2> = if area > 0.0 {
            pts.clone()
        } else {
            pts.iter().copied().rev().collect()
        };
        max_n = max_n.max(ccw.len());
        normalized.push((ccw, *z));
    }

    // Match vertex counts & align ring phase to avoid twist
    let mut rings: Vec<(Vec<Vec2>, f64)> = Vec::with_capacity(normalized.len());
    for (i, (poly, z)) in normalized.into_iter().enumerate() {
        let resampled = if poly.len() == max_n {
            poly
        } else {
            resample_polygon_2d(&poly, max_n)
        };
        let aligned = if i > 0 {
            if let Some((prev_ring, _)) = rings.get(i - 1) {
                align_ring_phase(prev_ring, &resampled)
            } else {
                resampled
            }
        } else {
            resampled
        };
        rings.push((aligned, z));
    }

    let num_rings = rings.len();
    let n = max_n;
    let mut vertices: Vec<Vec3> = Vec::with_capacity(num_rings * n);
    for (ring, z) in &rings {
        for p in ring {
            vertices.push(Vec3(p.0, p.1, *z));
        }
    }

    let first_ring = rings.first().map(|(r, _)| r.as_slice()).unwrap_or(&[]);
    let last_ring = rings.last().map(|(r, _)| r.as_slice()).unwrap_or(&[]);
    let bottom_tris = triangulate_polygon_2d(first_ring)?;
    let top_tris = triangulate_polygon_2d(last_ring)?;

    let mut triangles: Vec<[usize; 3]> =
        Vec::with_capacity(bottom_tris.len() + top_tris.len() + 2 * (num_rings - 1) * n);

    // Bottom cap (CW when viewed from +Z, outward normal -Z)
    for &[a, b, c] in &bottom_tris {
        triangles.push([a, c, b]);
    }

    // Side strips between consecutive rings
    for r in 0..(num_rings - 1) {
        let base0 = r * n;
        let base1 = (r + 1) * n;
        for i in 0..n {
            let next = (i + 1) % n;
            let b0 = base0 + i;
            let b1 = base0 + next;
            let t0 = base1 + i;
            let t1 = base1 + next;
            triangles.push([b0, b1, t1]);
            triangles.push([b0, t1, t0]);
        }
    }

    // Top cap (CCW when viewed from +Z, outward normal +Z)
    let top_base = (num_rings - 1) * n;
    for &[a, b, c] in &top_tris {
        triangles.push([top_base + a, top_base + b, top_base + c]);
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

/// Create a circular/polar pattern of `count` instances rotated around an axis passing
/// through `axis_origin` with direction `axis_dir` over `total_angle_deg` degrees.
/// When `fuse` is true, merges instances via CSG union; otherwise appends them cleanly.
pub fn polar_pattern(
    mesh: &TriangleMesh,
    axis_origin: Vec3,
    axis_dir: Vec3,
    count: usize,
    total_angle_deg: f64,
    fuse: bool,
) -> CadResult<TriangleMesh> {
    if count == 0 {
        return Err(CadError::InvalidParameter {
            name: "count".to_string(),
            reason: "polar pattern count must be >= 1".to_string(),
        });
    }
    if !total_angle_deg.is_finite() || total_angle_deg <= 0.0 || total_angle_deg > 360.0 + 1e-6 {
        return Err(CadError::InvalidParameter {
            name: "total_angle_deg".to_string(),
            reason: "must be in (0, 360]".to_string(),
        });
    }
    let dir = axis_dir
        .normalized()
        .ok_or_else(|| CadError::InvalidParameter {
            name: "axis_dir".to_string(),
            reason: "polar pattern axis must be non-zero and finite".to_string(),
        })?;

    let step_deg = if (total_angle_deg - 360.0).abs() <= 1e-6 {
        360.0 / (count as f64)
    } else if count > 1 {
        total_angle_deg / ((count - 1) as f64)
    } else {
        0.0
    };

    let mut acc = mesh.clone();
    for i in 1..count {
        let angle = step_deg * (i as f64);
        let shifted = translate_mesh(mesh.clone(), -axis_origin.0, -axis_origin.1, -axis_origin.2);
        let rotated = rotate_mesh(shifted, dir, angle)?;
        let inst = translate_mesh(rotated, axis_origin.0, axis_origin.1, axis_origin.2);
        if fuse {
            acc = csg_union(&acc, &inst)?;
        } else {
            acc.append(&inst);
        }
    }
    Ok(acc)
}

/// Hollow / shell an axis-aligned rectangular box (`sx x sy x sz`) with uniform wall `thickness`.
/// - When `open_top = true`: produces an open-top enclosure (single watertight manifold, Euler = 2,
///   exact volume `sx*sy*sz - (sx-2t)*(sy-2t)*(sz-t)`).
/// - When `open_top = false`: produces a closed hollow box with internal cavity (watertight,
///   2 shells Euler = 4, exact volume `sx*sy*sz - (sx-2t)*(sy-2t)*(sz-2t)`).
pub fn shell_box(
    sx: f64,
    sy: f64,
    sz: f64,
    thickness: f64,
    open_top: bool,
    center: bool,
) -> CadResult<TriangleMesh> {
    validate_positive("sx", sx)?;
    validate_positive("sy", sy)?;
    validate_positive("sz", sz)?;
    validate_positive("thickness", thickness)?;

    let t = thickness;
    if 2.0 * t >= sx - 1e-9 || 2.0 * t >= sy - 1e-9 {
        return Err(CadError::InvalidParameter {
            name: "thickness".to_string(),
            reason: "shell thickness must be < min(sx, sy) / 2".to_string(),
        });
    }
    if open_top {
        if t >= sz - 1e-9 {
            return Err(CadError::InvalidParameter {
                name: "thickness".to_string(),
                reason: "open-top shell thickness must be < sz".to_string(),
            });
        }
        let vertices = vec![
            // Outer bottom (0..4)
            Vec3(0.0, 0.0, 0.0),
            Vec3(sx, 0.0, 0.0),
            Vec3(sx, sy, 0.0),
            Vec3(0.0, sy, 0.0),
            // Outer top (4..8)
            Vec3(0.0, 0.0, sz),
            Vec3(sx, 0.0, sz),
            Vec3(sx, sy, sz),
            Vec3(0.0, sy, sz),
            // Inner top rim (8..12)
            Vec3(t, t, sz),
            Vec3(sx - t, t, sz),
            Vec3(sx - t, sy - t, sz),
            Vec3(t, sy - t, sz),
            // Inner floor (12..16)
            Vec3(t, t, t),
            Vec3(sx - t, t, t),
            Vec3(sx - t, sy - t, t),
            Vec3(t, sy - t, t),
        ];
        let mut triangles = Vec::with_capacity(28);
        // Outer bottom (-Z)
        push_quad(&mut triangles, 0, 3, 2, 1);
        // Outer walls (outward)
        for i in 0..4 {
            let next = (i + 1) % 4;
            push_quad(&mut triangles, i, next, 4 + next, 4 + i);
        }
        // Top rim (+Z): connects outer top 4..8 to inner top 8..12
        for i in 0..4 {
            let next = (i + 1) % 4;
            push_quad(&mut triangles, 4 + i, 4 + next, 8 + next, 8 + i);
        }
        // Inner walls (inward toward cavity)
        for i in 0..4 {
            let next = (i + 1) % 4;
            push_quad(&mut triangles, 8 + i, 8 + next, 12 + next, 12 + i);
        }
        // Inner floor (+Z)
        push_quad(&mut triangles, 12, 13, 14, 15);

        let mut mesh = TriangleMesh {
            vertices,
            triangles,
        };
        if center {
            mesh = translate_mesh(mesh, -sx * 0.5, -sy * 0.5, -sz * 0.5);
        }
        Ok(mesh)
    } else {
        if 2.0 * t >= sz - 1e-9 {
            return Err(CadError::InvalidParameter {
                name: "thickness".to_string(),
                reason: "closed shell thickness must be < sz / 2".to_string(),
            });
        }
        let mut outer = crate::primitives::make_box(sx, sy, sz, false);
        let mut inner =
            crate::primitives::make_box(sx - 2.0 * t, sy - 2.0 * t, sz - 2.0 * t, false);
        inner = translate_mesh(inner, t, t, t);
        inner.flip_winding();
        outer.append(&inner);
        if center {
            outer = translate_mesh(outer, -sx * 0.5, -sy * 0.5, -sz * 0.5);
        }
        Ok(outer)
    }
}

/// Hollow / shell a solid mesh by uniform inward wall offset `thickness`.
/// For axis-aligned boxes, produces an exact analytical open-top or closed shell.
/// For general watertight meshes, builds an inward normal-offset inner cavity.
pub fn shell_mesh(mesh: &TriangleMesh, thickness: f64, open_top: bool) -> CadResult<TriangleMesh> {
    validate_positive("thickness", thickness)?;
    if let Some((origin, size)) = detect_axis_aligned_box(mesh) {
        let s = shell_box(size.0, size.1, size.2, thickness, open_top, false)?;
        return Ok(translate_mesh(s, origin.0, origin.1, origin.2));
    }

    let outer_metrics = analyze_mesh(mesh);
    if !outer_metrics.watertight {
        return Err(CadError::InvalidGeometry(
            "shell_mesh requires a watertight input solid".to_string(),
        ));
    }

    // Compute area-weighted vertex normals for general closed solid offset
    let mut normals = vec![Vec3::ZERO; mesh.vertices.len()];
    for &[i0, i1, i2] in &mesh.triangles {
        if let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) {
            let n = b.sub(a).cross(c.sub(a));
            for idx in [i0, i1, i2] {
                if let Some(slot) = normals.get_mut(idx) {
                    *slot = slot.add(n);
                }
            }
        }
    }

    let mut inner_verts = Vec::with_capacity(mesh.vertices.len());
    for (v, n) in mesh.vertices.iter().zip(normals.iter()) {
        let dir = n.normalized().unwrap_or(Vec3::ZERO);
        inner_verts.push(v.sub(dir.scale(thickness)));
    }
    let mut inner = TriangleMesh {
        vertices: inner_verts,
        triangles: mesh.triangles.clone(),
    };
    let inner_m = analyze_mesh(&inner);
    if inner_m.signed_volume <= 0.0 || inner_m.volume >= outer_metrics.volume {
        return Err(CadError::InvalidParameter {
            name: "thickness".to_string(),
            reason: "shell wall thickness is too large for solid geometry".to_string(),
        });
    }
    inner.flip_winding();
    let mut out = mesh.clone();
    out.append(&inner);
    Ok(out)
}

/// Moving frame strategy along a 3D sweep/pipe spine curve.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum SweepFrameMode {
    /// Rotation-minimizing Bishop parallel-transport frame (eliminates inflection-point twisting).
    #[default]
    Bishop,
    /// Classical Frenet-Serret frame with smooth parallel-transport fallback on straight segments.
    Frenet,
}

fn rodrigues_rotate(v: Vec3, axis: Vec3, angle: f64) -> Vec3 {
    let (c, s) = (angle.cos(), angle.sin());
    v.scale(c)
        .add(axis.cross(v).scale(s))
        .add(axis.scale(axis.dot(v) * (1.0 - c)))
}

/// Compute smooth moving frames `(tangent, normal, binormal)` along a 3D spine polyline.
fn compute_sweep_frames(
    spine: &[Vec3],
    explicit_tangents: Option<&[Vec3]>,
    closed: bool,
    mode: SweepFrameMode,
) -> CadResult<Vec<(Vec3, Vec3, Vec3)>> {
    let m = spine.len();
    if m < 2 {
        return Err(CadError::InvalidGeometry(
            "sweep spine must have at least 2 points".to_string(),
        ));
    }

    let mut tangents = Vec::with_capacity(m);
    for i in 0..m {
        let t_opt = explicit_tangents
            .and_then(|ts| ts.get(i).copied())
            .and_then(|v| v.normalized());
        let t = if let Some(tv) = t_opt {
            tv
        } else if closed {
            let prev = spine.get((i + m - 1) % m).copied().unwrap_or(Vec3::ZERO);
            let next = spine.get((i + 1) % m).copied().unwrap_or(Vec3::ZERO);
            next.sub(prev).normalized().ok_or_else(|| {
                CadError::InvalidGeometry(format!("degenerate closed sweep tangent at station {i}"))
            })?
        } else if i == 0 {
            let p0 = spine.first().copied().unwrap_or(Vec3::ZERO);
            let p1 = spine.get(1).copied().unwrap_or(Vec3::ZERO);
            p1.sub(p0).normalized().ok_or_else(|| {
                CadError::InvalidGeometry("degenerate sweep start segment".to_string())
            })?
        } else if i + 1 == m {
            let p0 = spine.get(m - 2).copied().unwrap_or(Vec3::ZERO);
            let p1 = spine.get(m - 1).copied().unwrap_or(Vec3::ZERO);
            p1.sub(p0).normalized().ok_or_else(|| {
                CadError::InvalidGeometry("degenerate sweep end segment".to_string())
            })?
        } else {
            let prev = spine.get(i - 1).copied().unwrap_or(Vec3::ZERO);
            let next = spine.get(i + 1).copied().unwrap_or(Vec3::ZERO);
            next.sub(prev)
                .normalized()
                .or_else(|| {
                    let cur = spine.get(i).copied().unwrap_or(Vec3::ZERO);
                    next.sub(cur).normalized()
                })
                .ok_or_else(|| {
                    CadError::InvalidGeometry(format!("degenerate sweep tangent at station {i}"))
                })?
        };
        tangents.push(t);
    }

    // Build initial orthonormal frame at station 0
    let t0 = tangents.first().copied().unwrap_or(Vec3(0.0, 0.0, 1.0));
    let seed = if t0.2.abs() < 0.9 {
        Vec3(0.0, 0.0, 1.0)
    } else {
        Vec3(1.0, 0.0, 0.0)
    };
    let mut n_cur = seed
        .sub(t0.scale(seed.dot(t0)))
        .normalized()
        .unwrap_or(Vec3(1.0, 0.0, 0.0));
    let mut b_cur = t0.cross(n_cur).normalized().unwrap_or(Vec3(0.0, 1.0, 0.0));

    let mut frames = Vec::with_capacity(m);
    frames.push((t0, n_cur, b_cur));

    for i in 1..m {
        let t_prev = tangents.get(i - 1).copied().unwrap_or(t0);
        let t_next = tangents.get(i).copied().unwrap_or(t_prev);

        // Parallel transport n_cur from t_prev to t_next
        let cross = t_prev.cross(t_next);
        let sin_a = cross.norm();
        let cos_a = t_prev.dot(t_next).clamp(-1.0, 1.0);
        let mut n_pt = if sin_a > 1e-12 {
            let axis = cross.scale(1.0 / sin_a);
            let angle = sin_a.atan2(cos_a);
            rodrigues_rotate(n_cur, axis, angle)
        } else {
            n_cur
        };
        n_pt = n_pt
            .sub(t_next.scale(n_pt.dot(t_next)))
            .normalized()
            .unwrap_or(n_cur);

        let n_next = match mode {
            SweepFrameMode::Bishop => n_pt,
            SweepFrameMode::Frenet => {
                let dt = t_next.sub(t_prev);
                let ortho = dt.sub(t_next.scale(dt.dot(t_next)));
                if let Some(frenet_n) = ortho.normalized() {
                    // Keep consistent sign with transported frame to avoid 180-deg flip
                    if frenet_n.dot(n_pt) < 0.0 {
                        frenet_n.scale(-1.0)
                    } else {
                        frenet_n
                    }
                } else {
                    n_pt
                }
            }
        };
        let b_next = t_next.cross(n_next).normalized().unwrap_or(b_cur);
        n_cur = n_next;
        b_cur = b_next;
        frames.push((t_next, n_cur, b_cur));
    }

    // For closed spines, smoothly remove any loop holonomy twist so seam aligns cleanly
    if closed && m >= 3 {
        let t_last = tangents.last().copied().unwrap_or(t0);
        let cross = t_last.cross(t0);
        let sin_a = cross.norm();
        let cos_a = t_last.dot(t0).clamp(-1.0, 1.0);
        let n_end = if sin_a > 1e-12 {
            rodrigues_rotate(n_cur, cross.scale(1.0 / sin_a), sin_a.atan2(cos_a))
        } else {
            n_cur
        };
        if let Some((_, n0, b0)) = frames.first().copied() {
            let twist = n_end.dot(b0).atan2(n_end.dot(n0));
            if twist.abs() > 1e-12 {
                for (i, (ti, ni, bi)) in frames.iter_mut().enumerate() {
                    let frac = (i as f64) / (m as f64);
                    let ang = -twist * frac;
                    let n_adj = rodrigues_rotate(*ni, *ti, ang).normalized().unwrap_or(*ni);
                    let b_adj = ti.cross(n_adj).normalized().unwrap_or(*bi);
                    *ni = n_adj;
                    *bi = b_adj;
                }
            }
        }
    }

    Ok(frames)
}

/// Sweep / Pipe a closed 2D profile polygon along a 3D spine polyline.
/// Uses Bishop parallel-transport frame by default to prevent twisting.
pub fn sweep_profile_along_points(
    profile: &[Vec2],
    spine: &[Vec3],
    closed: bool,
    frame_mode: SweepFrameMode,
) -> CadResult<TriangleMesh> {
    sweep_profile_internal(profile, spine, None, closed, frame_mode)
}

/// Sweep / Pipe a closed 2D profile polygon along a 3D NURBS spine curve.
/// Uses analytical curve tangents and Bishop parallel-transport frame by default.
pub fn sweep_profile_along_nurbs(
    profile: &[Vec2],
    curve: &NurbsCurve,
    spine_segments: usize,
    frame_mode: SweepFrameMode,
) -> CadResult<TriangleMesh> {
    curve.validate()?;
    let seg = spine_segments.max(4);
    let (u0, u1) = curve.domain()?;
    let closed = curve.periodic;

    let count = if closed { seg } else { seg + 1 };
    let mut spine = Vec::with_capacity(count);
    let mut tangents = Vec::with_capacity(count);
    for i in 0..count {
        let t = (i as f64) / (seg as f64);
        let u = u0 + (u1 - u0) * t;
        let (pt, d1, _) = curve.evaluate_derivatives(u)?;
        spine.push(pt);
        tangents.push(d1.normalized().unwrap_or(Vec3(0.0, 0.0, 1.0)));
    }
    sweep_profile_internal(profile, &spine, Some(&tangents), closed, frame_mode)
}

fn sweep_profile_internal(
    profile: &[Vec2],
    spine: &[Vec3],
    explicit_tangents: Option<&[Vec3]>,
    closed: bool,
    frame_mode: SweepFrameMode,
) -> CadResult<TriangleMesh> {
    if profile.len() < 3 {
        return Err(CadError::InvalidProfile(
            "sweep profile must have at least 3 vertices".to_string(),
        ));
    }
    let area = polygon_signed_area_2d(profile);
    if !area.is_finite() || area.abs() < 1e-12 {
        return Err(CadError::InvalidProfile(
            "sweep profile has zero or non-finite area".to_string(),
        ));
    }
    for p in profile {
        if !p.is_finite() {
            return Err(CadError::InvalidProfile(
                "sweep profile contains non-finite coordinates".to_string(),
            ));
        }
    }
    for p in spine {
        if !p.is_finite() {
            return Err(CadError::InvalidGeometry(
                "sweep spine contains non-finite coordinates".to_string(),
            ));
        }
    }

    let ccw_profile: Vec<Vec2> = if area > 0.0 {
        profile.to_vec()
    } else {
        profile.iter().copied().rev().collect()
    };

    // Deduplicate consecutive identical spine points
    let mut clean_spine: Vec<Vec3> = Vec::with_capacity(spine.len());
    let mut clean_tangents: Vec<Vec3> = Vec::with_capacity(spine.len());
    for (i, &p) in spine.iter().enumerate() {
        if let Some(&last) = clean_spine.last() {
            if p.dist_sq(last) <= 1e-18 {
                continue;
            }
        }
        clean_spine.push(p);
        if let Some(ts) = explicit_tangents {
            if let Some(&tv) = ts.get(i) {
                clean_tangents.push(tv);
            }
        }
    }
    if closed && clean_spine.len() > 2 {
        if let (Some(&first), Some(&last)) = (clean_spine.first(), clean_spine.last()) {
            if first.dist_sq(last) <= 1e-14 {
                clean_spine.pop();
                if !clean_tangents.is_empty() {
                    clean_tangents.pop();
                }
            }
        }
    }

    let m = clean_spine.len();
    let k = ccw_profile.len();
    if m < 2 || (closed && m < 3) {
        return Err(CadError::InvalidGeometry(
            "sweep spine has insufficient distinct stations".to_string(),
        ));
    }

    let tangent_slice = if clean_tangents.len() == m {
        Some(clean_tangents.as_slice())
    } else {
        None
    };
    let frames = compute_sweep_frames(&clean_spine, tangent_slice, closed, frame_mode)?;

    let mut vertices = Vec::with_capacity(m * k);
    for (s_idx, &center) in clean_spine.iter().enumerate() {
        let (_, n, b) = frames.get(s_idx).copied().unwrap_or((
            Vec3(0.0, 0.0, 1.0),
            Vec3(1.0, 0.0, 0.0),
            Vec3(0.0, 1.0, 0.0),
        ));
        for &q in &ccw_profile {
            vertices.push(center.add(n.scale(q.0)).add(b.scale(q.1)));
        }
    }

    let mut triangles = Vec::new();
    let ring_pairs = if closed { m } else { m - 1 };
    for s in 0..ring_pairs {
        let s_next = (s + 1) % m;
        for j in 0..k {
            let j_next = (j + 1) % k;
            let a = s * k + j;
            let b = s * k + j_next;
            let c = s_next * k + j_next;
            let d = s_next * k + j;
            push_quad(&mut triangles, a, b, c, d);
        }
    }

    if !closed {
        let cap_tris = triangulate_polygon_2d(&ccw_profile)?;
        // Start cap (normal -T[0])
        for &[i0, i1, i2] in &cap_tris {
            triangles.push([i0, i2, i1]);
        }
        // End cap (normal +T[m-1])
        let end_off = (m - 1) * k;
        for &[i0, i1, i2] in &cap_tris {
            triangles.push([end_off + i0, end_off + i1, end_off + i2]);
        }
    }

    let mut mesh = TriangleMesh {
        vertices,
        triangles,
    };
    if analyze_mesh(&mesh).signed_volume < 0.0 {
        mesh.flip_winding();
    }
    Ok(mesh)
}

/// Top-opening head profile of a drilled `Hole` feature.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Default)]
#[serde(tag = "head_type", rename_all = "snake_case")]
pub enum HoleHead {
    /// Straight cylindrical hole.
    #[default]
    Simple,
    /// Stepped cylindrical counterbore recess (`radius > hole_radius`, `depth > 0`).
    Counterbore { radius: f64, depth: f64 },
    /// Conical countersink chamfer (`top_radius > hole_radius`, `angle_deg` included cone angle, e.g. 90 deg).
    Countersink { top_radius: f64, angle_deg: f64 },
}

/// Parameters describing a machined hole feature (through or blind, with optional counterbore/countersink).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct HoleSpec {
    /// Entry center point on the target face.
    pub origin: Vec3,
    /// Drill axis direction pointing INTO the part (e.g. `(0, 0, -1)` from top face).
    pub direction: Vec3,
    /// Main shaft radius.
    pub radius: f64,
    /// Blind depth (`Some(d)`) or through-all (`None`).
    pub depth: Option<f64>,
    /// Head recess type (`Simple`, `Counterbore`, or `Countersink`).
    pub head: HoleHead,
    /// Radial tessellation segments (default 32).
    pub segments: usize,
}

/// Exact analytical removed volume of a `HoleSpec` drilled through material of thickness `material_depth`.
/// For blind holes (`spec.depth == Some(d)`), uses `d.min(material_depth)`.
pub fn hole_analytical_volume(spec: &HoleSpec, material_depth: f64) -> CadResult<f64> {
    validate_positive("radius", spec.radius)?;
    validate_positive("material_depth", material_depth)?;
    let eff_depth = match spec.depth {
        Some(d) => {
            validate_positive("depth", d)?;
            d.min(material_depth)
        }
        None => material_depth,
    };
    let r = spec.radius;
    match spec.head {
        HoleHead::Simple => Ok(PI * r * r * eff_depth),
        HoleHead::Counterbore {
            radius: r_cb,
            depth: d_cb,
        } => {
            validate_positive("cb_radius", r_cb)?;
            validate_positive("cb_depth", d_cb)?;
            if r_cb <= r + 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "cb_radius".to_string(),
                    reason: "counterbore radius must exceed hole radius".to_string(),
                });
            }
            if d_cb >= eff_depth - 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "cb_depth".to_string(),
                    reason: "counterbore depth must be less than effective hole depth".to_string(),
                });
            }
            Ok(PI * r_cb * r_cb * d_cb + PI * r * r * (eff_depth - d_cb))
        }
        HoleHead::Countersink {
            top_radius: r_cs,
            angle_deg,
        } => {
            validate_positive("cs_top_radius", r_cs)?;
            if !angle_deg.is_finite() || angle_deg <= 1.0 || angle_deg >= 179.0 {
                return Err(CadError::InvalidParameter {
                    name: "angle_deg".to_string(),
                    reason: "countersink angle must be in (1, 179) degrees".to_string(),
                });
            }
            if r_cs <= r + 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "cs_top_radius".to_string(),
                    reason: "countersink top_radius must exceed hole radius".to_string(),
                });
            }
            let half_rad = (angle_deg * 0.5).to_radians();
            let d_cs = (r_cs - r) / half_rad.tan();
            if d_cs >= eff_depth - 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "cs_top_radius".to_string(),
                    reason: "countersink depth exceeds effective hole depth".to_string(),
                });
            }
            let v_frustum = (PI / 3.0) * d_cs * (r_cs * r_cs + r_cs * r + r * r);
            let v_shaft = PI * r * r * (eff_depth - d_cs);
            Ok(v_frustum + v_shaft)
        }
    }
}

/// Build a watertight revolved cutter solid along local `+Z` from a monotone `(radius, z)` ring profile.
fn build_stepped_revolved_cutter(rings: &[(f64, f64)], segments: usize) -> CadResult<TriangleMesh> {
    if rings.len() < 2 {
        return Err(CadError::InvalidGeometry(
            "cutter profile requires at least 2 rings".to_string(),
        ));
    }
    let seg = segments.max(12);
    let n_rings = rings.len();
    let mut vertices = Vec::with_capacity(2 + n_rings * seg);

    let z_first = rings.first().map(|r| r.1).unwrap_or(0.0);
    let z_last = rings.last().map(|r| r.1).unwrap_or(1.0);
    // Index 0 = bottom cap center (z_first), Index 1 = top cap center (z_last)
    vertices.push(Vec3(0.0, 0.0, z_first));
    vertices.push(Vec3(0.0, 0.0, z_last));

    for &(rad, z) in rings {
        for i in 0..seg {
            let ang = 2.0 * PI * (i as f64) / (seg as f64);
            vertices.push(Vec3(rad * ang.cos(), rad * ang.sin(), z));
        }
    }

    let ring_v = |r_idx: usize, i: usize| -> usize { 2 + r_idx * seg + (i % seg) };
    let mut triangles = Vec::with_capacity(2 * seg * n_rings);

    // First cap (at z_first, normal -Z)
    for i in 0..seg {
        let a = ring_v(0, i);
        let b = ring_v(0, i + 1);
        triangles.push([0, b, a]);
    }
    // Side walls & horizontal steps between consecutive rings
    for r_idx in 0..(n_rings - 1) {
        for i in 0..seg {
            let a = ring_v(r_idx, i);
            let b = ring_v(r_idx, i + 1);
            let c = ring_v(r_idx + 1, i + 1);
            let d = ring_v(r_idx + 1, i);
            push_quad(&mut triangles, a, b, c, d);
        }
    }
    // Last cap (at z_last, normal +Z)
    let last_ring = n_rings - 1;
    for i in 0..seg {
        let a = ring_v(last_ring, i);
        let b = ring_v(last_ring, i + 1);
        triangles.push([1, a, b]);
    }

    let mut mesh = TriangleMesh {
        vertices,
        triangles,
    };
    if analyze_mesh(&mesh).signed_volume < 0.0 {
        mesh.flip_winding();
    }
    Ok(mesh)
}

/// Drill a through or blind `Hole` (with optional `Counterbore` or `Countersink` head) into `base`
/// via exact BSP CSG subtraction.
pub fn hole_mesh(base: &TriangleMesh, spec: &HoleSpec) -> CadResult<TriangleMesh> {
    if !spec.origin.is_finite() {
        return Err(CadError::InvalidParameter {
            name: "origin".to_string(),
            reason: "hole origin must be finite".to_string(),
        });
    }
    let dir = spec
        .direction
        .normalized()
        .ok_or_else(|| CadError::InvalidParameter {
            name: "direction".to_string(),
            reason: "hole direction must be non-zero and finite".to_string(),
        })?;
    validate_positive("radius", spec.radius)?;

    let m = analyze_mesh(base);
    if !m.watertight {
        return Err(CadError::InvalidGeometry(
            "hole_mesh requires a watertight base solid".to_string(),
        ));
    }

    // Compute maximum projection depth of base vertices along `dir` from `spec.origin`
    let mut max_proj = 0.0f64;
    for &v in &base.vertices {
        let p = v.sub(spec.origin).dot(dir);
        if p > max_proj {
            max_proj = p;
        }
    }
    let overshoot = 0.5;
    let effective_depth = match spec.depth {
        Some(d) => {
            validate_positive("depth", d)?;
            d
        }
        None => max_proj.max(1.0) + overshoot,
    };

    let r = spec.radius;
    let rings: Vec<(f64, f64)> = match spec.head {
        HoleHead::Simple => vec![(r, -overshoot), (r, effective_depth)],
        HoleHead::Counterbore {
            radius: r_cb,
            depth: d_cb,
        } => {
            validate_positive("cb_radius", r_cb)?;
            validate_positive("cb_depth", d_cb)?;
            if r_cb <= r + 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "cb_radius".to_string(),
                    reason: "counterbore radius must exceed hole radius".to_string(),
                });
            }
            if d_cb >= effective_depth - 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "cb_depth".to_string(),
                    reason: "counterbore depth must be less than hole depth".to_string(),
                });
            }
            vec![
                (r_cb, -overshoot),
                (r_cb, d_cb),
                (r, d_cb),
                (r, effective_depth),
            ]
        }
        HoleHead::Countersink {
            top_radius: r_cs,
            angle_deg,
        } => {
            validate_positive("cs_top_radius", r_cs)?;
            if !angle_deg.is_finite() || angle_deg <= 1.0 || angle_deg >= 179.0 {
                return Err(CadError::InvalidParameter {
                    name: "angle_deg".to_string(),
                    reason: "countersink angle must be in (1, 179) degrees".to_string(),
                });
            }
            if r_cs <= r + 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "cs_top_radius".to_string(),
                    reason: "countersink top_radius must exceed hole radius".to_string(),
                });
            }
            let half_rad = (angle_deg * 0.5).to_radians();
            let d_cs = (r_cs - r) / half_rad.tan();
            if d_cs >= effective_depth - 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "cs_top_radius".to_string(),
                    reason: "countersink depth exceeds hole depth".to_string(),
                });
            }
            vec![
                (r_cs, -overshoot),
                (r_cs, 0.0),
                (r, d_cs),
                (r, effective_depth),
            ]
        }
    };

    let mut cutter = build_stepped_revolved_cutter(&rings, spec.segments)?;

    // Build orthonormal basis (u, v, dir) and orient local +Z -> dir, origin -> spec.origin
    let seed = if dir.2.abs() < 0.9 {
        Vec3(0.0, 0.0, 1.0)
    } else {
        Vec3(1.0, 0.0, 0.0)
    };
    let u = seed
        .sub(dir.scale(seed.dot(dir)))
        .normalized()
        .unwrap_or(Vec3(1.0, 0.0, 0.0));
    let v = dir.cross(u).normalized().unwrap_or(Vec3(0.0, 1.0, 0.0));

    for vert in &mut cutter.vertices {
        let p = *vert;
        *vert = spec
            .origin
            .add(u.scale(p.0))
            .add(v.scale(p.1))
            .add(dir.scale(p.2));
    }

    csg_cut(base, &cutter)
}

// =============================================================================
// Mechanical Engineering Features: Helix, ISO Metric Thread, Draft, Pocket, Groove, Rib
// =============================================================================

/// Parameters for a 3D helical sweep (`Helix` / coil spring / auger).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct HelixSpec {
    /// Helix pitch radius measured from the Z axis (mm).
    pub radius: f64,
    /// Axial advance per full 360-degree revolution (mm).
    pub pitch: f64,
    /// Total axial height of the helix (mm).
    pub height: f64,
    /// If true, winds left-handed (clockwise looking from +Z); default is right-handed.
    #[serde(default)]
    pub left_handed: bool,
    /// Optional conical taper angle in degrees (positive expands radius upward).
    #[serde(default)]
    pub taper_angle_deg: f64,
    /// Angular subdivisions per full revolution (clamped >= 12).
    #[serde(default = "default_helix_segs")]
    pub segments_per_turn: usize,
}

fn default_helix_segs() -> usize {
    32
}

/// Exact helical path arc length for a constant-radius helix (`taper_angle_deg == 0`).
pub fn helix_arc_length(spec: &HelixSpec) -> CadResult<f64> {
    validate_positive("radius", spec.radius)?;
    validate_positive("pitch", spec.pitch)?;
    validate_positive("height", spec.height)?;
    let turns = spec.height / spec.pitch;
    let circumference = 2.0 * PI * spec.radius;
    Ok(turns * circumference.hypot(spec.pitch))
}

/// Sweep a closed 2D cross-section polygon along a 3D helical spine using a radial-locked
/// frame (local X points radially outward from the Z axis, local Y is normal to tangent & radial).
/// Produces a watertight, outward-oriented manifold solid (`Euler = 2`).
pub fn helix_sweep(profile: &[Vec2], spec: &HelixSpec) -> CadResult<TriangleMesh> {
    validate_positive("radius", spec.radius)?;
    validate_positive("pitch", spec.pitch)?;
    validate_positive("height", spec.height)?;
    if !spec.taper_angle_deg.is_finite() || spec.taper_angle_deg.abs() >= 75.0 {
        return Err(CadError::InvalidParameter {
            name: "taper_angle_deg".to_string(),
            reason: "must be finite and within (-75, 75) degrees".to_string(),
        });
    }
    if profile.len() < 3 {
        return Err(CadError::InvalidProfile(
            "helix sweep profile requires at least 3 vertices".to_string(),
        ));
    }

    let area = polygon_signed_area_2d(profile);
    if area.abs() <= 1e-12 {
        return Err(CadError::InvalidProfile(
            "helix sweep profile has zero area".to_string(),
        ));
    }
    let poly: Vec<Vec2> = if area > 0.0 {
        profile.to_vec()
    } else {
        profile.iter().copied().rev().collect()
    };

    let turns = spec.height / spec.pitch;
    let seg_per_turn = spec.segments_per_turn.max(12);
    let total_steps = ((turns * (seg_per_turn as f64)).ceil() as usize).max(8);
    let hand = if spec.left_handed { -1.0 } else { 1.0 };
    let tan_taper = spec.taper_angle_deg.to_radians().tan();
    let d_z_d_theta = spec.pitch / (2.0 * PI);

    let m = poly.len();
    let mut vertices = Vec::with_capacity((total_steps + 1) * m);
    let mut triangles = Vec::with_capacity(total_steps * m * 2 + 2 * m);

    for step in 0..=total_steps {
        let u = (step as f64) / (total_steps as f64);
        let z = u * spec.height;
        let theta = hand * 2.0 * PI * turns * u;
        let r = spec.radius + z * tan_taper;
        if r <= 1e-6 {
            return Err(CadError::InvalidParameter {
                name: "taper_angle_deg".to_string(),
                reason: "conical helix radius collapsed to <= 0".to_string(),
            });
        }
        let cos_t = theta.cos();
        let sin_t = theta.sin();
        let center = Vec3(r * cos_t, r * sin_t, z);

        // Derivative wrt u: dr/dtheta = d_z_d_theta * tan_taper * hand
        let dr_dt = d_z_d_theta * tan_taper;
        let raw_tan = Vec3(
            dr_dt * cos_t - hand * r * sin_t,
            dr_dt * sin_t + hand * r * cos_t,
            d_z_d_theta,
        );
        let tangent = raw_tan.normalized().unwrap_or(Vec3(0.0, 0.0, 1.0));
        let radial_raw = Vec3(cos_t, sin_t, 0.0);
        // Orthogonalize radial against tangent (exact when untapered)
        let radial = radial_raw
            .sub(tangent.scale(radial_raw.dot(tangent)))
            .normalized()
            .unwrap_or(Vec3(1.0, 0.0, 0.0));
        let binormal = tangent
            .cross(radial)
            .normalized()
            .unwrap_or(Vec3(0.0, 0.0, 1.0));

        for &q in &poly {
            let p = center.add(radial.scale(q.0)).add(binormal.scale(q.1));
            vertices.push(p);
        }
    }

    // Side quads along the helix
    for step in 0..total_steps {
        let r0 = step * m;
        let r1 = (step + 1) * m;
        for j in 0..m {
            let next = (j + 1) % m;
            push_quad(&mut triangles, r0 + j, r0 + next, r1 + next, r1 + j);
        }
    }

    // Cap start and end cross-sections
    let cap_tris = triangulate_polygon_2d(&poly)?;
    for [a, b, c] in &cap_tris {
        // Start cap (normal -tangent)
        triangles.push([*a, *c, *b]);
        // End cap (normal +tangent)
        let last = total_steps * m;
        triangles.push([last + *a, last + *b, last + *c]);
    }

    let mut mesh = TriangleMesh {
        vertices,
        triangles,
    };
    if analyze_mesh(&mesh).signed_volume < 0.0 {
        mesh.flip_winding();
    }
    Ok(mesh)
}

/// Parameters for an ISO 68-1 / ISO 261 metric 60-degree V-thread shaft or bore cutter.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct ThreadSpec {
    /// Nominal major diameter `D` in mm (e.g. `10.0` for M10).
    pub nominal_diameter: f64,
    /// Thread pitch `P` in mm (e.g. `1.5` for M10x1.5 coarse).
    pub pitch: f64,
    /// Total threaded length along +Z in mm.
    pub length: f64,
    /// If true, creates an internal nut-bore cutter profile; false = external bolt thread.
    #[serde(default)]
    pub internal: bool,
    /// If true, left-handed thread; default right-handed.
    #[serde(default)]
    pub left_handed: bool,
    /// Circumferential segments per turn (clamped >= 16).
    #[serde(default = "default_thread_segs")]
    pub segments_per_turn: usize,
    /// Axial rings per thread pitch (clamped >= 8).
    #[serde(default = "default_thread_axial_steps")]
    pub axial_steps_per_pitch: usize,
}

fn default_thread_segs() -> usize {
    36
}

fn default_thread_axial_steps() -> usize {
    8
}

/// ISO 68-1 normalized crest-to-root profile height in `[0.0, 1.0]` for helical phase `u in [0, 1)`.
/// - Crest flat (`P/8` = `0.125`): `1.0`
/// - Flank down (`5P/16` = `0.3125`): linear `1.0 -> 0.0`
/// - Root flat (`P/4` = `0.25`): `0.0`
/// - Flank up (`5P/16` = `0.3125`): linear `0.0 -> 1.0`
fn iso_68_1_profile_height(phase: f64, internal: bool) -> f64 {
    let u = phase.rem_euclid(1.0);
    let h = if u < 0.125 {
        1.0
    } else if u < 0.4375 {
        1.0 - (u - 0.125) / 0.3125
    } else if u < 0.6875 {
        0.0
    } else {
        (u - 0.6875) / 0.3125
    };
    if internal {
        1.0 - h
    } else {
        h
    }
}

/// Smooth lead-in / lead-out runout envelope in `[0.0, 1.0]` so top and bottom caps are
/// exact planar circles (`r = r_minor`) guaranteeing clean watertight manifold topology.
fn thread_runout_envelope(z: f64, length: f64, pitch: f64) -> f64 {
    let runout = (0.25 * pitch).min(0.2 * length);
    if runout <= 1e-12 {
        return 1.0;
    }
    if z <= 0.0 || z >= length {
        0.0
    } else if z < runout {
        z / runout
    } else if z > length - runout {
        (length - z) / runout
    } else {
        1.0
    }
}

/// Exact ISO 68-1 metric thread minor and major radii `(r_minor, r_major)`.
pub fn iso_metric_thread_radii(nominal_diameter: f64, pitch: f64) -> CadResult<(f64, f64)> {
    validate_positive("nominal_diameter", nominal_diameter)?;
    validate_positive("pitch", pitch)?;
    let fundamental_h = 0.5 * 3.0_f64.sqrt() * pitch;
    let thread_depth = (5.0 / 8.0) * fundamental_h; // ISO 68-1 h3 = 5/8 H
    let r_major = nominal_diameter * 0.5;
    let r_minor = r_major - thread_depth;
    if r_minor <= 0.05 * r_major {
        return Err(CadError::InvalidParameter {
            name: "pitch".to_string(),
            reason: format!("pitch {pitch} is too large for nominal diameter {nominal_diameter}"),
        });
    }
    Ok((r_minor, r_major))
}

/// Exact analytical volume of the ISO 68-1 metric thread produced by `make_iso_metric_thread`,
/// computed by exact Cavalieri cross-sectional area integration along Z.
pub fn iso_metric_thread_analytical_volume(spec: &ThreadSpec) -> CadResult<f64> {
    validate_positive("length", spec.length)?;
    let (r_minor, r_major) = iso_metric_thread_radii(spec.nominal_diameter, spec.pitch)?;
    let dr = r_major - r_minor;

    // Exact integrals over phase u in [0, 1) of h(u) and h(u)^2:
    // External: flat1=1/8 (h=1), two linear flanks total 5/8 (avg h=1/2, avg h^2=1/3), flat0=1/4 (h=0)
    let (mean_h, mean_h2) = if spec.internal {
        // 1 - h_ext: mean = 1 - 7/16 = 9/16; mean((1-h)^2) = 1 - 2*7/16 + 1/3 = 11/24
        (9.0 / 16.0, 11.0 / 24.0)
    } else {
        // mean(h) = 1/8 + (5/8)*(1/2) = 7/16
        // mean(h^2) = 1/8 + (5/8)*(1/3) = 3/24 + 5/24 = 8/24 = 1/3
        (7.0 / 16.0, 1.0 / 3.0)
    };

    // For a given envelope e in [0, 1]:
    // A(e) = pi * (r_minor^2 + 2 * r_minor * dr * e * mean_h + dr^2 * e^2 * mean_h2)
    let runout = (0.25 * spec.pitch).min(0.2 * spec.length);
    let mid_len = (spec.length - 2.0 * runout).max(0.0);

    let area_full = PI * (r_minor * r_minor + 2.0 * r_minor * dr * mean_h + dr * dr * mean_h2);
    // Over each linear ramp e(t) = t from 0..1 of length `runout`:
    // integral_0^1 e dt = 1/2, integral_0^1 e^2 dt = 1/3
    let area_ramp_avg = PI
        * (r_minor * r_minor + 2.0 * r_minor * dr * 0.5 * mean_h + dr * dr * (1.0 / 3.0) * mean_h2);

    Ok(area_full * mid_len + area_ramp_avg * (2.0 * runout))
}

/// Generate a watertight, manifold ISO 68-1 metric 60-degree V-thread solid (`Euler = 2`)
/// centered on the Z axis from `z = 0` to `z = spec.length`.
pub fn make_iso_metric_thread(spec: &ThreadSpec) -> CadResult<TriangleMesh> {
    validate_positive("length", spec.length)?;
    let (r_minor, r_major) = iso_metric_thread_radii(spec.nominal_diameter, spec.pitch)?;
    let dr = r_major - r_minor;

    let seg = spec.segments_per_turn.max(16);
    let steps_per_pitch = spec.axial_steps_per_pitch.max(8);
    let turns = spec.length / spec.pitch;
    let n_z = ((turns * (steps_per_pitch as f64)).ceil() as usize).max(8);
    let hand = if spec.left_handed { -1.0 } else { 1.0 };

    let mut vertices = Vec::with_capacity(2 + (n_z + 1) * seg);
    vertices.push(Vec3(0.0, 0.0, 0.0)); // 0: bottom cap center
    vertices.push(Vec3(0.0, 0.0, spec.length)); // 1: top cap center

    for iz in 0..=n_z {
        let z = spec.length * (iz as f64) / (n_z as f64);
        let env = thread_runout_envelope(z, spec.length, spec.pitch);
        for iu in 0..seg {
            let u_frac = (iu as f64) / (seg as f64);
            let theta = 2.0 * PI * u_frac;
            let phase = (z / spec.pitch) - hand * u_frac;
            let h = iso_68_1_profile_height(phase, spec.internal);
            let r = r_minor + env * h * dr;
            vertices.push(Vec3(r * theta.cos(), r * theta.sin(), z));
        }
    }

    let ring_v = |iz: usize, iu: usize| -> usize { 2 + iz * seg + (iu % seg) };
    let mut triangles = Vec::with_capacity(2 * seg * (n_z + 1));

    // Bottom cap (-Z)
    for iu in 0..seg {
        triangles.push([0, ring_v(0, iu + 1), ring_v(0, iu)]);
    }
    // Helical side surface
    for iz in 0..n_z {
        for iu in 0..seg {
            let a = ring_v(iz, iu);
            let b = ring_v(iz, iu + 1);
            let c = ring_v(iz + 1, iu + 1);
            let d = ring_v(iz + 1, iu);
            if spec.left_handed {
                triangles.push([a, b, d]);
                triangles.push([b, c, d]);
            } else {
                push_quad(&mut triangles, a, b, c, d);
            }
        }
    }
    // Top cap (+Z)
    for iu in 0..seg {
        triangles.push([1, ring_v(n_z, iu), ring_v(n_z, iu + 1)]);
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

/// Offset a simple CCW 2D polygon inward by `inset` (positive shrinks, negative expands)
/// using exact edge-line miter intersections.
pub fn offset_polygon_2d(poly: &[Vec2], inset: f64) -> CadResult<Vec<Vec2>> {
    if poly.len() < 3 {
        return Err(CadError::InvalidProfile(
            "polygon offset requires at least 3 vertices".to_string(),
        ));
    }
    if !inset.is_finite() {
        return Err(CadError::InvalidParameter {
            name: "inset".to_string(),
            reason: "must be finite".to_string(),
        });
    }
    if inset.abs() <= 1e-12 {
        return Ok(poly.to_vec());
    }

    let area = polygon_signed_area_2d(poly);
    if area.abs() <= 1e-12 {
        return Err(CadError::InvalidProfile(
            "cannot offset zero-area polygon".to_string(),
        ));
    }
    let ccw: Vec<Vec2> = if area > 0.0 {
        poly.to_vec()
    } else {
        poly.iter().copied().rev().collect()
    };

    let n = ccw.len();
    let mut shifted_lines: Vec<(Vec2, Vec2)> = Vec::with_capacity(n);
    for i in 0..n {
        let (Some(&a), Some(&b)) = (ccw.get(i), ccw.get((i + 1) % n)) else {
            continue;
        };
        let d = b.sub(a);
        let len = d.norm();
        if len <= 1e-12 {
            return Err(CadError::InvalidProfile(
                "degenerate zero-length edge in polygon offset".to_string(),
            ));
        }
        // Inward left unit normal for CCW edge a -> b
        let inward = Vec2(-d.1 / len, d.0 / len);
        let dir = Vec2(d.0 / len, d.1 / len);
        let p = Vec2(a.0 + inward.0 * inset, a.1 + inward.1 * inset);
        shifted_lines.push((p, dir));
    }

    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let prev = (i + n - 1) % n;
        let (Some(&(p0, d0)), Some(&(p1, d1))) = (shifted_lines.get(prev), shifted_lines.get(i))
        else {
            continue;
        };
        let denom = d0.cross(d1);
        if denom.abs() <= 1e-10 {
            out.push(p1);
        } else {
            let t = p1.sub(p0).cross(d1) / denom;
            out.push(Vec2(p0.0 + d0.0 * t, p0.1 + d0.1 * t));
        }
    }

    // Verify offset did not invert the polygon or collapse any edge direction
    let new_area = polygon_signed_area_2d(&out);
    if new_area <= 1e-9 {
        return Err(CadError::InvalidParameter {
            name: "draft_angle_deg".to_string(),
            reason: "draft offset collapsed or inverted the top profile".to_string(),
        });
    }
    for i in 0..n {
        if let (Some(&a0), Some(&b0), Some(&a1), Some(&b1)) = (
            ccw.get(i),
            ccw.get((i + 1) % n),
            out.get(i),
            out.get((i + 1) % n),
        ) {
            if b0.sub(a0).dot(b1.sub(a1)) <= 1e-9 {
                return Err(CadError::InvalidParameter {
                    name: "draft_angle_deg".to_string(),
                    reason: "draft angle inverted one or more profile edges".to_string(),
                });
            }
        }
    }

    Ok(out)
}

/// Exact analytical volume of a draft-tapered rectangular pad (`sx x sy x sz`) with inward
/// `draft_angle_deg`.
pub fn draft_box_analytical_volume(sx: f64, sy: f64, sz: f64, draft_angle_deg: f64) -> f64 {
    let t = draft_angle_deg.to_radians().tan();
    sx * sy * sz - (sx + sy) * sz * sz * t + (4.0 / 3.0) * sz * sz * sz * t * t
}

/// Extrude a 2D closed polygon by `height` with an inward/outward `draft_angle_deg`
/// (positive = tapers inward from bottom to top, negative = flares outward).
/// Produces a watertight manifold solid (`Euler = 2`).
pub fn pad_polygon_draft(
    profile: &[Vec2],
    height: f64,
    draft_angle_deg: f64,
    symmetric: bool,
) -> CadResult<TriangleMesh> {
    validate_positive("height", height)?;
    if !draft_angle_deg.is_finite() || draft_angle_deg.abs() >= 75.0 {
        return Err(CadError::InvalidParameter {
            name: "draft_angle_deg".to_string(),
            reason: "draft angle must be finite and within (-75, 75) degrees".to_string(),
        });
    }
    if draft_angle_deg.abs() <= 1e-12 {
        return pad_polygon(profile, height, symmetric);
    }

    let area = polygon_signed_area_2d(profile);
    if area.abs() <= 1e-12 {
        return Err(CadError::InvalidProfile(
            "draft pad profile has zero area".to_string(),
        ));
    }
    let bot_poly: Vec<Vec2> = if area > 0.0 {
        profile.to_vec()
    } else {
        profile.iter().copied().rev().collect()
    };

    let inset = height * draft_angle_deg.to_radians().tan();
    let top_poly = offset_polygon_2d(&bot_poly, inset)?;

    let (z0, z1) = if symmetric {
        (-height * 0.5, height * 0.5)
    } else {
        (0.0, height)
    };

    let n = bot_poly.len();
    let mut vertices = Vec::with_capacity(2 * n);
    for p in &bot_poly {
        vertices.push(Vec3(p.0, p.1, z0));
    }
    for p in &top_poly {
        vertices.push(Vec3(p.0, p.1, z1));
    }

    let bot_tris = triangulate_polygon_2d(&bot_poly)?;
    let top_tris = triangulate_polygon_2d(&top_poly)?;
    let mut triangles = Vec::with_capacity(bot_tris.len() + top_tris.len() + 2 * n);

    for [a, b, c] in bot_tris {
        triangles.push([a, c, b]); // -Z outward normal
    }
    for [a, b, c] in top_tris {
        triangles.push([n + a, n + b, n + c]); // +Z outward normal
    }
    for i in 0..n {
        let next = (i + 1) % n;
        push_quad(&mut triangles, i, next, n + next, n + i);
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

/// Apply an inward/outward draft taper angle (`draft_angle_deg`) to the vertical walls of a
/// prismatic or box solid relative to its bottom Z plane.
pub fn draft_mesh(base: &TriangleMesh, draft_angle_deg: f64) -> CadResult<TriangleMesh> {
    if !draft_angle_deg.is_finite() || draft_angle_deg.abs() >= 75.0 {
        return Err(CadError::InvalidParameter {
            name: "draft_angle_deg".to_string(),
            reason: "draft angle must be finite and within (-75, 75) degrees".to_string(),
        });
    }
    let m = analyze_mesh(base);
    if !m.watertight {
        return Err(CadError::InvalidGeometry(
            "draft_mesh requires a watertight base solid".to_string(),
        ));
    }
    if draft_angle_deg.abs() <= 1e-12 {
        return Ok(base.clone());
    }

    // Exact box draft path when base is an axis-aligned rectangular box
    let sx = m.bbox_max[0] - m.bbox_min[0];
    let sy = m.bbox_max[1] - m.bbox_min[1];
    let sz = m.bbox_max[2] - m.bbox_min[2];
    if sx > 1e-9 && sy > 1e-9 && sz > 1e-9 && (m.volume - sx * sy * sz).abs() <= 1e-4 * m.volume {
        let rect = vec![
            Vec2(m.bbox_min[0], m.bbox_min[1]),
            Vec2(m.bbox_max[0], m.bbox_min[1]),
            Vec2(m.bbox_max[0], m.bbox_max[1]),
            Vec2(m.bbox_min[0], m.bbox_max[1]),
        ];
        let tapered = pad_polygon_draft(&rect, sz, draft_angle_deg, false)?;
        return Ok(translate_mesh(tapered, 0.0, 0.0, m.bbox_min[2]));
    }

    // General prismatic mesh draft: radially shrink/expand each vertex toward the XY centroid
    // by `dz * tan(draft_angle_deg)` along its radial direction
    let cx = 0.5 * (m.bbox_min[0] + m.bbox_max[0]);
    let cy = 0.5 * (m.bbox_min[1] + m.bbox_max[1]);
    let z0 = m.bbox_min[2];
    let t = draft_angle_deg.to_radians().tan();
    let mut out = base.clone();
    for v in &mut out.vertices {
        let dz = v.2 - z0;
        let dx = v.0 - cx;
        let dy = v.1 - cy;
        let r = dx.hypot(dy);
        if r > 1e-9 && dz > 1e-9 {
            let new_r = r - dz * t;
            if new_r <= 1e-6 {
                return Err(CadError::InvalidParameter {
                    name: "draft_angle_deg".to_string(),
                    reason: "draft angle collapsed solid cross-section".to_string(),
                });
            }
            let scale = new_r / r;
            v.0 = cx + dx * scale;
            v.1 = cy + dy * scale;
        }
    }
    Ok(out)
}

/// Subtractive Pocket feature (FreeCAD `PartDesign::Pocket`): cuts a 2D closed profile downward
/// into `base` from `z_top` (defaulting to `base.bbox_max.z`) by `depth` (`None` = through-all),
/// optionally with tapered walls (`draft_angle_deg`).
pub fn pocket_mesh(
    base: &TriangleMesh,
    profile: &[Vec2],
    depth: Option<f64>,
    z_top: Option<f64>,
    draft_angle_deg: f64,
) -> CadResult<TriangleMesh> {
    let m = analyze_mesh(base);
    if !m.watertight {
        return Err(CadError::InvalidGeometry(
            "pocket_mesh requires a watertight base solid".to_string(),
        ));
    }
    let top_z = z_top.unwrap_or(m.bbox_max[2]);
    let overshoot = 0.5;

    let (z_bot, eff_height) = match depth {
        Some(d) => {
            validate_positive("depth", d)?;
            (top_z - d, d + overshoot)
        }
        None => {
            let zb = m.bbox_min[2] - overshoot;
            (zb, (top_z + overshoot) - zb)
        }
    };

    // For a pocket cut downward with inward draft (narrower at bottom), bottom is smaller than top.
    // `pad_polygon_draft` tapers from bottom to top by `draft_angle_deg`, so using `-draft_angle_deg`
    // starting from the bottom inset profile keeps the exact profile at `top_z`!
    let cutter = if draft_angle_deg.abs() > 1e-12 {
        let top_cut_z = top_z + overshoot;
        let total_h = top_cut_z - z_bot;
        let depth_actual = top_z - z_bot;
        let tan_a = draft_angle_deg.to_radians().tan();
        let bottom_poly = offset_polygon_2d(profile, depth_actual * tan_a)?;
        let raw = pad_polygon_draft(&bottom_poly, total_h, -draft_angle_deg, false)?;
        translate_mesh(raw, 0.0, 0.0, z_bot)
    } else {
        let raw = pad_polygon(profile, eff_height, false)?;
        translate_mesh(raw, 0.0, 0.0, z_bot)
    };

    csg_cut(base, &cutter)
}

/// Subtractive Groove feature (FreeCAD `PartDesign::Groove`): revolves a 2D closed profile around
/// `axis` and subtracts the revolved volume from `base` via exact BSP CSG cut.
pub fn groove_mesh(
    base: &TriangleMesh,
    profile: &[Vec2],
    axis: RevolveAxis,
    angle_deg: f64,
    segments: usize,
) -> CadResult<TriangleMesh> {
    let m = analyze_mesh(base);
    if !m.watertight {
        return Err(CadError::InvalidGeometry(
            "groove_mesh requires a watertight base solid".to_string(),
        ));
    }
    let cutter = revolve_profile(profile, axis, angle_deg, segments)?;
    csg_cut(base, &cutter)
}

/// Structural Rib / Gusset feature (FreeCAD `PartDesign::Rib` / stiffener): extrudes a closed 2D
/// web profile lying in the plane `(origin, u_axis, v_axis)` symmetrically by `thickness` along
/// `u_axis x v_axis` and fuses it onto `base` via exact BSP CSG union.
pub fn rib_mesh(
    base: &TriangleMesh,
    profile: &[Vec2],
    thickness: f64,
    origin: Vec3,
    u_axis: Vec3,
    v_axis: Vec3,
) -> CadResult<TriangleMesh> {
    validate_positive("thickness", thickness)?;
    if !origin.is_finite() {
        return Err(CadError::InvalidParameter {
            name: "origin".to_string(),
            reason: "rib plane origin must be finite".to_string(),
        });
    }
    let u = u_axis
        .normalized()
        .ok_or_else(|| CadError::InvalidParameter {
            name: "u_axis".to_string(),
            reason: "u_axis must be non-zero and finite".to_string(),
        })?;
    // Gram-Schmidt orthogonalize v_axis against u_axis
    let v_ortho = v_axis.sub(u.scale(v_axis.dot(u)));
    let v = v_ortho
        .normalized()
        .ok_or_else(|| CadError::InvalidParameter {
            name: "v_axis".to_string(),
            reason: "v_axis must be linearly independent of u_axis".to_string(),
        })?;
    let n = u
        .cross(v)
        .normalized()
        .ok_or_else(|| CadError::InvalidGeometry("degenerate rib plane frame".to_string()))?;

    let m = analyze_mesh(base);
    if !m.watertight {
        return Err(CadError::InvalidGeometry(
            "rib_mesh requires a watertight base solid".to_string(),
        ));
    }

    let mut rib = pad_polygon(profile, thickness, true)?;
    for vert in &mut rib.vertices {
        let p = *vert;
        *vert = origin.add(u.scale(p.0)).add(v.scale(p.1)).add(n.scale(p.2));
    }
    if analyze_mesh(&rib).signed_volume < 0.0 {
        rib.flip_winding();
    }

    csg_union(base, &rib)
}

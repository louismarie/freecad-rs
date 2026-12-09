use crate::csg::csg_union;
use crate::error::{CadError, CadResult};
use crate::math::{polygon_signed_area_2d, triangulate_polygon_2d, Vec2, Vec3};
use crate::mesh::{analyze_mesh, TriangleMesh};
use crate::primitives::{pad_polygon, rotate_mesh, translate_mesh};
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

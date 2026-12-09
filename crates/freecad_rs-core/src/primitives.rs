use crate::csg::csg_union;
use crate::error::{CadError, CadResult};
use crate::math::{polygon_signed_area_2d, triangulate_polygon_2d, Vec2, Vec3};
use crate::mesh::{analyze_mesh, TriangleMesh};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use std::ops::{Add, Sub};

/// Axis of revolution for 2D profile revolve operations.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "lowercase")]
pub enum RevolveAxis {
    X,
    Y,
    #[default]
    Z,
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

/// Create an axis-aligned rectangular box mesh (`sx x sy x sz`).
pub fn make_box(sx: f64, sy: f64, sz: f64, center: bool) -> TriangleMesh {
    let (ox, oy, oz) = if center {
        (-sx / 2.0, -sy / 2.0, -sz / 2.0)
    } else {
        (0.0, 0.0, 0.0)
    };
    let vertices = vec![
        Vec3(ox, oy, oz),
        Vec3(ox + sx, oy, oz),
        Vec3(ox + sx, oy + sy, oz),
        Vec3(ox, oy + sy, oz),
        Vec3(ox, oy, oz + sz),
        Vec3(ox + sx, oy, oz + sz),
        Vec3(ox + sx, oy + sy, oz + sz),
        Vec3(ox, oy + sy, oz + sz),
    ];
    let triangles = vec![
        [0, 2, 1],
        [0, 3, 2],
        [4, 5, 6],
        [4, 6, 7],
        [0, 1, 5],
        [0, 5, 4],
        [2, 3, 7],
        [2, 7, 6],
        [0, 4, 7],
        [0, 7, 3],
        [1, 2, 6],
        [1, 6, 5],
    ];
    TriangleMesh {
        vertices,
        triangles,
    }
}

/// Validated box primitive constructor.
pub fn try_make_box(sx: f64, sy: f64, sz: f64, center: bool) -> CadResult<TriangleMesh> {
    validate_positive("sx", sx)?;
    validate_positive("sy", sy)?;
    validate_positive("sz", sz)?;
    Ok(make_box(sx, sy, sz, center))
}

/// Create a cylinder mesh centered on the Z axis from `z = 0` to `z = h`.
pub fn make_cylinder(r: f64, h: f64, segments: usize) -> TriangleMesh {
    let seg = segments.max(8);
    let mut vertices = Vec::with_capacity(2 * seg + 2);
    vertices.push(Vec3(0.0, 0.0, 0.0));
    vertices.push(Vec3(0.0, 0.0, h));
    for i in 0..seg {
        let a = 2.0 * PI * (i as f64) / (seg as f64);
        let (x, y) = (r * a.cos(), r * a.sin());
        vertices.push(Vec3(x, y, 0.0));
        vertices.push(Vec3(x, y, h));
    }
    let mut triangles = Vec::with_capacity(4 * seg);
    for i in 0..seg {
        let next = (i + 1) % seg;
        let b0 = 2 + 2 * i;
        let t0 = b0 + 1;
        let b1 = 2 + 2 * next;
        let t1 = b1 + 1;
        triangles.push([0, b1, b0]);
        triangles.push([1, t0, t1]);
        triangles.push([b0, b1, t1]);
        triangles.push([b0, t1, t0]);
    }
    TriangleMesh {
        vertices,
        triangles,
    }
}

/// Validated cylinder primitive constructor.
pub fn try_make_cylinder(r: f64, h: f64, segments: usize) -> CadResult<TriangleMesh> {
    validate_positive("radius", r)?;
    validate_positive("height", h)?;
    Ok(make_cylinder(r, h, segments))
}

/// Create a watertight UV sphere centered at the origin with radius `r`.
pub fn make_sphere(r: f64, u_segments: usize, v_segments: usize) -> CadResult<TriangleMesh> {
    validate_positive("radius", r)?;
    let u_seg = u_segments.max(8);
    let v_seg = v_segments.max(6);

    let mut vertices = Vec::with_capacity(2 + (v_seg - 1) * u_seg);
    // Index 0: south pole, Index 1: north pole
    vertices.push(Vec3(0.0, 0.0, -r));
    vertices.push(Vec3(0.0, 0.0, r));

    // Rings from south to north: iv in 1..v_seg
    for iv in 1..v_seg {
        let phi = -PI * 0.5 + PI * (iv as f64) / (v_seg as f64);
        let z = r * phi.sin();
        let ring_r = r * phi.cos();
        for iu in 0..u_seg {
            let theta = 2.0 * PI * (iu as f64) / (u_seg as f64);
            vertices.push(Vec3(ring_r * theta.cos(), ring_r * theta.sin(), z));
        }
    }

    let ring_idx = |ring: usize, iu: usize| -> usize { 2 + ring * u_seg + (iu % u_seg) };

    let mut triangles = Vec::with_capacity(2 * u_seg * (v_seg - 1));

    // South pole cap (ring 0)
    for iu in 0..u_seg {
        let a = ring_idx(0, iu);
        let b = ring_idx(0, iu + 1);
        triangles.push([0, b, a]);
    }

    // Middle latitude bands
    for ring in 0..(v_seg - 2) {
        for iu in 0..u_seg {
            let a = ring_idx(ring, iu);
            let b = ring_idx(ring, iu + 1);
            let c = ring_idx(ring + 1, iu + 1);
            let d = ring_idx(ring + 1, iu);
            triangles.push([a, b, c]);
            triangles.push([a, c, d]);
        }
    }

    // North pole cap (last ring = v_seg - 2)
    let top_ring = v_seg - 2;
    for iu in 0..u_seg {
        let a = ring_idx(top_ring, iu);
        let b = ring_idx(top_ring, iu + 1);
        triangles.push([1, a, b]);
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

/// Create a watertight cone or frustum along Z from `z = 0` (`r_bottom`) to `z = h` (`r_top`).
pub fn make_cone(r_bottom: f64, r_top: f64, h: f64, segments: usize) -> CadResult<TriangleMesh> {
    if !r_bottom.is_finite() || r_bottom < 0.0 {
        return Err(CadError::InvalidParameter {
            name: "r_bottom".to_string(),
            reason: "must be finite and non-negative".to_string(),
        });
    }
    if !r_top.is_finite() || r_top < 0.0 {
        return Err(CadError::InvalidParameter {
            name: "r_top".to_string(),
            reason: "must be finite and non-negative".to_string(),
        });
    }
    if r_bottom <= 1e-12 && r_top <= 1e-12 {
        return Err(CadError::InvalidParameter {
            name: "r_bottom/r_top".to_string(),
            reason: "at least one radius must be positive".to_string(),
        });
    }
    validate_positive("height", h)?;
    let seg = segments.max(8);

    let mut vertices = Vec::new();
    let mut triangles = Vec::new();

    if r_top <= 1e-12 {
        // Pointed cone with apex at (0, 0, h)
        vertices.push(Vec3(0.0, 0.0, 0.0)); // 0: bottom center
        vertices.push(Vec3(0.0, 0.0, h)); // 1: apex
        for i in 0..seg {
            let a = 2.0 * PI * (i as f64) / (seg as f64);
            vertices.push(Vec3(r_bottom * a.cos(), r_bottom * a.sin(), 0.0));
        }
        for i in 0..seg {
            let next = (i + 1) % seg;
            let b0 = 2 + i;
            let b1 = 2 + next;
            triangles.push([0, b1, b0]);
            triangles.push([b0, b1, 1]);
        }
    } else if r_bottom <= 1e-12 {
        // Inverted cone with apex at (0, 0, 0)
        vertices.push(Vec3(0.0, 0.0, 0.0)); // 0: apex
        vertices.push(Vec3(0.0, 0.0, h)); // 1: top center
        for i in 0..seg {
            let a = 2.0 * PI * (i as f64) / (seg as f64);
            vertices.push(Vec3(r_top * a.cos(), r_top * a.sin(), h));
        }
        for i in 0..seg {
            let next = (i + 1) % seg;
            let t0 = 2 + i;
            let t1 = 2 + next;
            triangles.push([1, t0, t1]);
            triangles.push([0, t1, t0]);
        }
    } else {
        // Frustum
        vertices.push(Vec3(0.0, 0.0, 0.0)); // 0: bottom center
        vertices.push(Vec3(0.0, 0.0, h)); // 1: top center
        for i in 0..seg {
            let a = 2.0 * PI * (i as f64) / (seg as f64);
            let (ca, sa) = (a.cos(), a.sin());
            vertices.push(Vec3(r_bottom * ca, r_bottom * sa, 0.0));
            vertices.push(Vec3(r_top * ca, r_top * sa, h));
        }
        for i in 0..seg {
            let next = (i + 1) % seg;
            let b0 = 2 + 2 * i;
            let t0 = b0 + 1;
            let b1 = 2 + 2 * next;
            let t1 = b1 + 1;
            triangles.push([0, b1, b0]);
            triangles.push([1, t0, t1]);
            triangles.push([b0, b1, t1]);
            triangles.push([b0, t1, t0]);
        }
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

/// Create a watertight torus centered at the origin in the XY plane (genus 1, Euler = 0).
pub fn make_torus(
    major_r: f64,
    minor_r: f64,
    major_segments: usize,
    minor_segments: usize,
) -> CadResult<TriangleMesh> {
    validate_positive("major_r", major_r)?;
    validate_positive("minor_r", minor_r)?;
    if minor_r >= major_r {
        return Err(CadError::InvalidParameter {
            name: "minor_r".to_string(),
            reason: "minor_r must be strictly less than major_r for a manifold torus".to_string(),
        });
    }
    let maj = major_segments.max(12);
    let min = minor_segments.max(8);

    let mut vertices = Vec::with_capacity(maj * min);
    for i in 0..maj {
        let u = 2.0 * PI * (i as f64) / (maj as f64);
        let (cu, su) = (u.cos(), u.sin());
        for j in 0..min {
            let v = 2.0 * PI * (j as f64) / (min as f64);
            let (cv, sv) = (v.cos(), v.sin());
            let ring_r = major_r + minor_r * cv;
            vertices.push(Vec3(ring_r * cu, ring_r * su, minor_r * sv));
        }
    }

    let idx = |i: usize, j: usize| -> usize { (i % maj) * min + (j % min) };
    let mut triangles = Vec::with_capacity(2 * maj * min);

    for i in 0..maj {
        for j in 0..min {
            let a = idx(i, j);
            let b = idx(i + 1, j);
            let c = idx(i + 1, j + 1);
            let d = idx(i, j + 1);
            triangles.push([a, b, c]);
            triangles.push([a, c, d]);
        }
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

/// Extrude (Pad) a simple closed 2D polygon along the Z axis.
/// Exact volume = `polygon_area * height`, watertight, Euler = 2.
pub fn pad_polygon(profile: &[Vec2], height: f64, symmetric: bool) -> CadResult<TriangleMesh> {
    validate_positive("height", height)?;
    if profile.len() < 3 {
        return Err(CadError::InvalidProfile(
            "pad profile must have at least 3 vertices".to_string(),
        ));
    }
    for p in profile {
        if !p.is_finite() {
            return Err(CadError::InvalidProfile(
                "profile contains non-finite coordinates".to_string(),
            ));
        }
    }

    let area = polygon_signed_area_2d(profile);
    if area.abs() < 1e-12 {
        return Err(CadError::InvalidProfile(
            "profile polygon has zero area".to_string(),
        ));
    }

    // Ensure CCW ordering in XY plane
    let pts: Vec<Vec2> = if area > 0.0 {
        profile.to_vec()
    } else {
        profile.iter().copied().rev().collect()
    };

    let cap_tris = triangulate_polygon_2d(&pts)?;
    let n = pts.len();
    let (z0, z1) = if symmetric {
        (-height * 0.5, height * 0.5)
    } else {
        (0.0, height)
    };

    let mut vertices = Vec::with_capacity(2 * n);
    for p in &pts {
        vertices.push(Vec3(p.0, p.1, z0));
    }
    for p in &pts {
        vertices.push(Vec3(p.0, p.1, z1));
    }

    let mut triangles = Vec::with_capacity(2 * cap_tris.len() + 2 * n);

    // Bottom cap (CW when viewed from +Z, outward normal -Z)
    for &[a, b, c] in &cap_tris {
        triangles.push([a, c, b]);
    }
    // Top cap (CCW when viewed from +Z, outward normal +Z)
    for &[a, b, c] in &cap_tris {
        triangles.push([n + a, n + b, n + c]);
    }
    // Side walls (outward normals)
    for i in 0..n {
        let next = (i + 1) % n;
        let b0 = i;
        let b1 = next;
        let t0 = n + i;
        let t1 = n + next;
        triangles.push([b0, b1, t1]);
        triangles.push([b0, t1, t0]);
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

fn map_revolve_point(r: f64, z: f64, theta: f64, axis: RevolveAxis) -> Vec3 {
    let (c, s) = (theta.cos(), theta.sin());
    match axis {
        RevolveAxis::Z => Vec3(r * c, r * s, z),
        RevolveAxis::Y => Vec3(r * c, z, -r * s),
        RevolveAxis::X => Vec3(z, r * c, r * s),
    }
}

/// Revolve a 2D `(r, z)` profile (`r >= 0`) around the chosen axis by `angle_deg` (up to 360°).
pub fn revolve_profile(
    profile: &[Vec2],
    axis: RevolveAxis,
    angle_deg: f64,
    segments: usize,
) -> CadResult<TriangleMesh> {
    if profile.len() < 3 {
        return Err(CadError::InvalidProfile(
            "revolve profile must have at least 3 vertices".to_string(),
        ));
    }
    if !angle_deg.is_finite() || angle_deg <= 0.0 || angle_deg > 360.0 + 1e-6 {
        return Err(CadError::InvalidParameter {
            name: "angle_deg".to_string(),
            reason: "must be in (0, 360]".to_string(),
        });
    }
    for p in profile {
        if !p.is_finite() {
            return Err(CadError::InvalidProfile(
                "revolve profile contains non-finite coordinates".to_string(),
            ));
        }
        if p.0 < -1e-9 {
            return Err(CadError::InvalidProfile(
                "revolve profile radial coordinate r must be >= 0".to_string(),
            ));
        }
    }

    let area = polygon_signed_area_2d(profile);
    if area.abs() < 1e-12 {
        return Err(CadError::InvalidProfile(
            "revolve profile has zero area".to_string(),
        ));
    }

    // Normalize to CCW in (r, z) plane
    let pts: Vec<Vec2> = if area > 0.0 {
        profile.to_vec()
    } else {
        profile.iter().copied().rev().collect()
    };

    let m = pts.len();
    let full_rev = (angle_deg - 360.0).abs() <= 1e-6;
    let seg = segments.max(8);
    let ring_count = if full_rev { seg } else { seg + 1 };
    let angle_rad = if full_rev {
        2.0 * PI
    } else {
        angle_deg.to_radians()
    };

    // Allocate vertices: axis points (r <= 1e-9) share a single pole vertex!
    let mut vertices: Vec<Vec3> = Vec::new();
    let mut is_pole: Vec<bool> = Vec::with_capacity(m);
    // slot[p] is either the single pole vertex index, or the base index for `ring_count` ring vertices
    let mut base_idx: Vec<usize> = Vec::with_capacity(m);

    for p in &pts {
        let r = p.0.max(0.0);
        if r <= 1e-9 {
            is_pole.push(true);
            base_idx.push(vertices.len());
            vertices.push(map_revolve_point(0.0, p.1, 0.0, axis));
        } else {
            is_pole.push(false);
            base_idx.push(vertices.len());
            for s in 0..ring_count {
                let theta = angle_rad * (s as f64) / (seg as f64);
                vertices.push(map_revolve_point(r, p.1, theta, axis));
            }
        }
    }

    let vert_at = |p: usize, s: usize| -> Option<usize> {
        let pole = *is_pole.get(p)?;
        let base = *base_idx.get(p)?;
        if pole {
            Some(base)
        } else {
            Some(base + (s % ring_count))
        }
    };

    let mut triangles: Vec<[usize; 3]> = Vec::new();

    for p in 0..m {
        let p_next = (p + 1) % m;
        let pole0 = is_pole.get(p).copied().unwrap_or(false);
        let pole1 = is_pole.get(p_next).copied().unwrap_or(false);
        if pole0 && pole1 {
            // Segment lies directly on the axis of revolution; interior to solid
            continue;
        }
        for s in 0..seg {
            let s_next = if full_rev { (s + 1) % seg } else { s + 1 };
            let (Some(v00), Some(v10), Some(v11), Some(v01)) = (
                vert_at(p, s),
                vert_at(p, s_next),
                vert_at(p_next, s_next),
                vert_at(p_next, s),
            ) else {
                continue;
            };

            if pole0 {
                // v00 == v10 is pole
                triangles.push([v00, v11, v01]);
            } else if pole1 {
                // v01 == v11 is pole
                triangles.push([v00, v10, v01]);
            } else {
                triangles.push([v00, v10, v11]);
                triangles.push([v00, v11, v01]);
            }
        }
    }

    // For partial revolution, add start cap (s = 0) and end cap (s = seg)
    if !full_rev {
        let cap_tris = triangulate_polygon_2d(&pts)?;
        for &[a, b, c] in &cap_tris {
            if let (Some(va), Some(vb), Some(vc)) = (vert_at(a, 0), vert_at(b, 0), vert_at(c, 0)) {
                triangles.push([va, vb, vc]);
            }
            if let (Some(va), Some(vb), Some(vc)) =
                (vert_at(a, seg), vert_at(b, seg), vert_at(c, seg))
            {
                triangles.push([va, vc, vb]);
            }
        }
    }

    let mut mesh = TriangleMesh {
        vertices,
        triangles,
    };

    // Guarantee outward normal orientation (positive signed volume)
    if analyze_mesh(&mesh).signed_volume < 0.0 {
        mesh.flip_winding();
    }

    Ok(mesh)
}

/// Translate all vertices of a mesh by `(dx, dy, dz)`.
pub fn translate_mesh(mut mesh: TriangleMesh, dx: f64, dy: f64, dz: f64) -> TriangleMesh {
    for v in &mut mesh.vertices {
        v.0 += dx;
        v.1 += dy;
        v.2 += dz;
    }
    mesh
}

/// Rotate a mesh around an arbitrary axis passing through the origin by `angle_deg` degrees
/// using Rodrigues' rotation formula.
pub fn rotate_mesh(mut mesh: TriangleMesh, axis: Vec3, angle_deg: f64) -> CadResult<TriangleMesh> {
    if !angle_deg.is_finite() {
        return Err(CadError::InvalidParameter {
            name: "angle_deg".to_string(),
            reason: "must be finite".to_string(),
        });
    }
    let k = axis
        .normalized()
        .ok_or_else(|| CadError::InvalidParameter {
            name: "axis".to_string(),
            reason: "rotation axis must be non-zero and finite".to_string(),
        })?;

    let rad = angle_deg.to_radians();
    let (cos_a, sin_a) = (rad.cos(), rad.sin());

    for v in &mut mesh.vertices {
        let p = *v;
        let term1 = p.scale(cos_a);
        let term2 = k.cross(p).scale(sin_a);
        let term3 = k.scale(k.dot(p) * (1.0 - cos_a));
        *v = term1.add(term2).add(term3);
    }

    Ok(mesh)
}

/// Non-uniformly scale a mesh around the origin. Flips triangle winding if determinant is negative.
pub fn scale_mesh(mut mesh: TriangleMesh, sx: f64, sy: f64, sz: f64) -> TriangleMesh {
    for v in &mut mesh.vertices {
        v.0 *= sx;
        v.1 *= sy;
        v.2 *= sz;
    }
    if sx * sy * sz < 0.0 {
        mesh.flip_winding();
    }
    mesh
}

/// Mirror a mesh across the plane passing through `plane_point` with normal `plane_normal`.
/// Automatically flips triangle winding so outward normals and positive volume are preserved.
pub fn mirror_mesh(
    mut mesh: TriangleMesh,
    plane_point: Vec3,
    plane_normal: Vec3,
) -> CadResult<TriangleMesh> {
    let n = plane_normal
        .normalized()
        .ok_or_else(|| CadError::InvalidParameter {
            name: "plane_normal".to_string(),
            reason: "mirror plane normal must be non-zero and finite".to_string(),
        })?;

    for v in &mut mesh.vertices {
        let d = v.sub(plane_point).dot(n);
        *v = v.sub(n.scale(2.0 * d));
    }
    mesh.flip_winding();
    Ok(mesh)
}

/// Create a linear pattern of `count` instances translated along `direction` by `spacing`.
/// When `fuse` is true, merges instances via CSG union; otherwise appends them cleanly.
pub fn linear_pattern(
    mesh: &TriangleMesh,
    direction: Vec3,
    spacing: f64,
    count: usize,
    fuse: bool,
) -> CadResult<TriangleMesh> {
    if count == 0 {
        return Err(CadError::InvalidParameter {
            name: "count".to_string(),
            reason: "linear pattern count must be >= 1".to_string(),
        });
    }
    if !spacing.is_finite() {
        return Err(CadError::InvalidParameter {
            name: "spacing".to_string(),
            reason: "spacing must be finite".to_string(),
        });
    }
    let dir = direction
        .normalized()
        .ok_or_else(|| CadError::InvalidParameter {
            name: "direction".to_string(),
            reason: "pattern direction must be non-zero and finite".to_string(),
        })?;

    let mut acc = mesh.clone();
    for i in 1..count {
        let offset = dir.scale(spacing * (i as f64));
        let inst = translate_mesh(mesh.clone(), offset.0, offset.1, offset.2);
        if fuse {
            acc = csg_union(&acc, &inst)?;
        } else {
            acc.append(&inst);
        }
    }
    Ok(acc)
}

use crate::error::{CadError, CadResult};
use crate::math::{point_to_triangle_dist_sq, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::ops::{Add, Sub};

/// Indexed triangle mesh representation.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct TriangleMesh {
    pub vertices: Vec<Vec3>,
    pub triangles: Vec<[usize; 3]>,
}

impl TriangleMesh {
    pub fn empty() -> Self {
        Self {
            vertices: Vec::new(),
            triangles: Vec::new(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.triangles.is_empty()
    }

    /// Flip winding of all triangles (reverses face normals & signed volume).
    pub fn flip_winding(&mut self) {
        for tri in &mut self.triangles {
            tri.swap(1, 2);
        }
    }

    /// Merge another mesh into this one without CSG intersection (disjoint combine).
    pub fn append(&mut self, other: &TriangleMesh) {
        let offset = self.vertices.len();
        self.vertices.extend_from_slice(&other.vertices);
        for &[a, b, c] in &other.triangles {
            self.triangles.push([a + offset, b + offset, c + offset]);
        }
    }
}

/// Exact geometric and topological invariants of a triangle mesh.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MeshMetrics {
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub vertex_count: usize,
    pub edge_count: usize,
    pub triangle_count: usize,
    pub signed_volume: f64,
    pub volume: f64,
    pub surface_area: f64,
    pub watertight: bool,
    pub boundary_edges: usize,
    pub non_manifold_edges: usize,
    pub euler_characteristic: i64,
}

/// Geometric parity comparison report between two meshes.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MeshDiffReport {
    pub metrics_a: MeshMetrics,
    pub metrics_b: MeshMetrics,
    pub volume_diff: f64,
    pub volume_rel_diff: f64,
    pub area_diff: f64,
    pub bbox_max_diff: f64,
    pub hausdorff_distance: f64,
    pub tolerance: f64,
    pub within_tolerance: bool,
}

/// Compute exact geometric and topological invariants of a triangle mesh.
pub fn analyze_mesh(mesh: &TriangleMesh) -> MeshMetrics {
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];

    let mut used_vertices = BTreeSet::new();
    let mut directed_edges: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    let mut undirected_edges: BTreeSet<(usize, usize)> = BTreeSet::new();

    let mut vol6 = 0.0;
    let mut area = 0.0;
    let mut valid_triangles = 0usize;
    let mut has_invalid_index = false;

    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            has_invalid_index = true;
            continue;
        };

        valid_triangles += 1;
        used_vertices.insert(i0);
        used_vertices.insert(i1);
        used_vertices.insert(i2);

        for v in [a, b, c] {
            min[0] = min[0].min(v.0);
            min[1] = min[1].min(v.1);
            min[2] = min[2].min(v.2);
            max[0] = max[0].max(v.0);
            max[1] = max[1].max(v.1);
            max[2] = max[2].max(v.2);
        }

        vol6 += a.0 * (b.1 * c.2 - b.2 * c.1)
            + a.1 * (b.2 * c.0 - b.0 * c.2)
            + a.2 * (b.0 * c.1 - b.1 * c.0);

        let ab = b.sub(a);
        let ac = c.sub(a);
        area += 0.5 * ab.cross(ac).norm();

        for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
            if u == v {
                has_invalid_index = true;
                continue;
            }
            *directed_edges.entry((u, v)).or_insert(0) += 1;
            undirected_edges.insert((u.min(v), u.max(v)));
        }
    }

    if valid_triangles == 0 {
        min = [0.0, 0.0, 0.0];
        max = [0.0, 0.0, 0.0];
    }

    let mut boundary_edges = 0usize;
    let mut non_manifold_edges = 0usize;
    let mut opposite_winding_ok = true;

    for &(u, v) in &undirected_edges {
        let fwd = directed_edges.get(&(u, v)).copied().unwrap_or(0);
        let rev = directed_edges.get(&(v, u)).copied().unwrap_or(0);
        let total = fwd + rev;
        if total == 1 {
            boundary_edges += 1;
            opposite_winding_ok = false;
        } else if total > 2 {
            non_manifold_edges += 1;
            opposite_winding_ok = false;
        } else if fwd != 1 || rev != 1 {
            // Two triangles share edge with same winding -> non-orientable / flipped face
            non_manifold_edges += 1;
            opposite_winding_ok = false;
        }
    }

    let watertight = valid_triangles > 0
        && !has_invalid_index
        && boundary_edges == 0
        && non_manifold_edges == 0
        && opposite_winding_ok;

    let v_count = used_vertices.len();
    let e_count = undirected_edges.len();
    let f_count = valid_triangles;
    let signed_volume = vol6 / 6.0;

    MeshMetrics {
        bbox_min: min,
        bbox_max: max,
        vertex_count: v_count,
        edge_count: e_count,
        triangle_count: f_count,
        signed_volume,
        volume: signed_volume.abs(),
        surface_area: area,
        watertight,
        boundary_edges,
        non_manifold_edges,
        euler_characteristic: (v_count as i64) - (e_count as i64) + (f_count as i64),
    }
}

/// Weld vertices within `tol` using a deterministic 3D spatial hash grid,
/// drop degenerate triangles, and remove unreferenced vertices.
pub fn weld_vertices(mesh: &TriangleMesh, tol: f64) -> TriangleMesh {
    let tol = tol.max(1e-12);
    let tol_sq = tol * tol;
    let cell = tol * 2.0;

    let mut grid: BTreeMap<(i64, i64, i64), Vec<usize>> = BTreeMap::new();
    let mut new_vertices: Vec<Vec3> = Vec::new();
    let mut remap: Vec<usize> = Vec::with_capacity(mesh.vertices.len());

    let cell_of = |v: Vec3| -> (i64, i64, i64) {
        (
            (v.0 / cell).floor() as i64,
            (v.1 / cell).floor() as i64,
            (v.2 / cell).floor() as i64,
        )
    };

    for &v in &mesh.vertices {
        if !v.is_finite() {
            remap.push(usize::MAX);
            continue;
        }
        let (cx, cy, cz) = cell_of(v);
        let mut found: Option<usize> = None;

        'search: for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(bucket) = grid.get(&(cx + dx, cy + dy, cz + dz)) {
                        for &idx in bucket {
                            if let Some(&existing) = new_vertices.get(idx) {
                                if v.dist_sq(existing) <= tol_sq {
                                    found = Some(idx);
                                    break 'search;
                                }
                            }
                        }
                    }
                }
            }
        }

        let target_idx = match found {
            Some(idx) => idx,
            None => {
                let idx = new_vertices.len();
                new_vertices.push(v);
                grid.entry((cx, cy, cz)).or_default().push(idx);
                idx
            }
        };
        remap.push(target_idx);
    }

    let mut new_triangles: Vec<[usize; 3]> = Vec::with_capacity(mesh.triangles.len());
    let mut seen_tris: BTreeSet<[usize; 3]> = BTreeSet::new();

    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&a), Some(&b), Some(&c)) = (remap.get(i0), remap.get(i1), remap.get(i2)) else {
            continue;
        };
        if a == usize::MAX || b == usize::MAX || c == usize::MAX {
            continue;
        }
        if a == b || b == c || c == a {
            continue;
        }
        let (Some(&va), Some(&vb), Some(&vc)) = (
            new_vertices.get(a),
            new_vertices.get(b),
            new_vertices.get(c),
        ) else {
            continue;
        };
        // Skip zero-area degenerate slivers
        if vb.sub(va).cross(vc.sub(va)).norm_sq() <= 1e-22 {
            continue;
        }
        // Canonical cyclic key to skip exact duplicate triangles
        let key = if a < b && a < c {
            [a, b, c]
        } else if b < c {
            [b, c, a]
        } else {
            [c, a, b]
        };
        if seen_tris.insert(key) {
            new_triangles.push([a, b, c]);
        }
    }

    compact_mesh(&TriangleMesh {
        vertices: new_vertices,
        triangles: new_triangles,
    })
}

/// Remove unreferenced vertices and remap triangle indices cleanly.
pub fn compact_mesh(mesh: &TriangleMesh) -> TriangleMesh {
    let mut used: BTreeSet<usize> = BTreeSet::new();
    for &[a, b, c] in &mesh.triangles {
        if a < mesh.vertices.len() && b < mesh.vertices.len() && c < mesh.vertices.len() {
            used.insert(a);
            used.insert(b);
            used.insert(c);
        }
    }

    let mut old_to_new: BTreeMap<usize, usize> = BTreeMap::new();
    let mut vertices = Vec::with_capacity(used.len());
    for old_idx in used {
        if let Some(&v) = mesh.vertices.get(old_idx) {
            let new_idx = vertices.len();
            old_to_new.insert(old_idx, new_idx);
            vertices.push(v);
        }
    }

    let mut triangles = Vec::with_capacity(mesh.triangles.len());
    for &[a, b, c] in &mesh.triangles {
        if let (Some(&na), Some(&nb), Some(&nc)) =
            (old_to_new.get(&a), old_to_new.get(&b), old_to_new.get(&c))
        {
            if na != nb && nb != nc && nc != na {
                triangles.push([na, nb, nc]);
            }
        }
    }

    TriangleMesh {
        vertices,
        triangles,
    }
}

/// Split triangle edges containing T-junction vertices lying on open/unmatched edges.
/// Restores watertightness after BSP polygon splitting.
pub fn resolve_t_junctions(mesh: &TriangleMesh, tol: f64) -> TriangleMesh {
    let mut current = weld_vertices(mesh, tol);
    let edge_tol = (tol * 5.0).max(1e-5);
    let edge_tol_sq = edge_tol * edge_tol;

    for _pass in 0..16 {
        // Find all directed edges that are not matched cleanly (1 fwd, 1 rev)
        let mut directed: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        let mut undirected: BTreeSet<(usize, usize)> = BTreeSet::new();
        for &[a, b, c] in &current.triangles {
            for (u, v) in [(a, b), (b, c), (c, a)] {
                *directed.entry((u, v)).or_insert(0) += 1;
                undirected.insert((u.min(v), u.max(v)));
            }
        }

        let mut open_verts: BTreeSet<usize> = BTreeSet::new();
        let mut open_edges: BTreeSet<(usize, usize)> = BTreeSet::new();
        for &(u, v) in &undirected {
            let fwd = directed.get(&(u, v)).copied().unwrap_or(0);
            let rev = directed.get(&(v, u)).copied().unwrap_or(0);
            if !(fwd == 1 && rev == 1) {
                open_verts.insert(u);
                open_verts.insert(v);
                open_edges.insert((u, v));
                open_edges.insert((v, u));
            }
        }

        if open_verts.is_empty() {
            break;
        }

        let candidate_verts: Vec<usize> = open_verts.into_iter().collect();
        let mut next_triangles: Vec<[usize; 3]> = Vec::with_capacity(current.triangles.len());
        let mut did_split = false;

        type EdgeSplitPlan = (usize, usize, usize, Vec<(f64, usize)>);
        for &tri in &current.triangles {
            let [i0, i1, i2] = tri;
            let edges = [(i0, i1, i2), (i1, i2, i0), (i2, i0, i1)];
            let mut split_plan: Option<EdgeSplitPlan> = None;

            for (u, v, opp) in edges {
                if !open_edges.contains(&(u, v)) {
                    continue;
                }
                let (Some(&pu), Some(&pv)) = (current.vertices.get(u), current.vertices.get(v))
                else {
                    continue;
                };
                let seg = pv.sub(pu);
                let seg_len_sq = seg.norm_sq();
                if seg_len_sq <= 1e-18 {
                    continue;
                }

                // Collect ALL interior T-junction vertices along edge (u, v)
                let mut hits: Vec<(f64, usize)> = Vec::new();
                for &k in &candidate_verts {
                    if k == u || k == v || k == opp {
                        continue;
                    }
                    let Some(&pk) = current.vertices.get(k) else {
                        continue;
                    };
                    let ap = pk.sub(pu);
                    let t = ap.dot(seg) / seg_len_sq;
                    if t <= 1e-6 || t >= 1.0 - 1e-6 {
                        continue;
                    }
                    let proj = pu.add(seg.scale(t));
                    if pk.dist_sq(proj) <= edge_tol_sq {
                        hits.push((t, k));
                    }
                }

                if !hits.is_empty() {
                    hits.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.cmp(&b.1)));
                    split_plan = Some((u, v, opp, hits));
                    break;
                }
            }

            if let Some((u, v, opp, hits)) = split_plan {
                let mut prev = u;
                for (_, k) in hits {
                    if prev != k && k != opp && prev != opp {
                        next_triangles.push([prev, k, opp]);
                    }
                    prev = k;
                }
                if prev != v && v != opp && prev != opp {
                    next_triangles.push([prev, v, opp]);
                }
                did_split = true;
            } else {
                next_triangles.push(tri);
            }
        }

        if !did_split {
            break;
        }
        current.triangles = next_triangles;
        current = weld_vertices(&current, tol);
    }

    current
}

/// Deterministic point sampling on a triangle mesh for Hausdorff distance estimation.
fn sample_mesh_points(mesh: &TriangleMesh, subdivisions: usize) -> Vec<Vec3> {
    let mut pts = Vec::new();
    let sub = subdivisions.max(1);
    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            continue;
        };
        // Vertices and centroid
        pts.push(a);
        pts.push(b);
        pts.push(c);
        pts.push(Vec3(
            (a.0 + b.0 + c.0) / 3.0,
            (a.1 + b.1 + c.1) / 3.0,
            (a.2 + b.2 + c.2) / 3.0,
        ));
        if sub > 1 {
            for iu in 0..=sub {
                for iv in 0..=(sub - iu) {
                    let u = (iu as f64) / (sub as f64);
                    let v = (iv as f64) / (sub as f64);
                    let w = 1.0 - u - v;
                    pts.push(Vec3(
                        a.0 * w + b.0 * u + c.0 * v,
                        a.1 * w + b.1 * u + c.1 * v,
                        a.2 * w + b.2 * u + c.2 * v,
                    ));
                }
            }
        }
    }
    pts
}

struct TriBBox {
    a: Vec3,
    b: Vec3,
    c: Vec3,
    min: [f64; 3],
    max: [f64; 3],
}

fn build_tri_bboxes(mesh: &TriangleMesh) -> Vec<TriBBox> {
    let mut out = Vec::with_capacity(mesh.triangles.len());
    for &[i0, i1, i2] in &mesh.triangles {
        if let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) {
            out.push(TriBBox {
                a,
                b,
                c,
                min: [
                    a.0.min(b.0).min(c.0),
                    a.1.min(b.1).min(c.1),
                    a.2.min(b.2).min(c.2),
                ],
                max: [
                    a.0.max(b.0).max(c.0),
                    a.1.max(b.1).max(c.1),
                    a.2.max(b.2).max(c.2),
                ],
            });
        }
    }
    out
}

fn point_to_aabb_dist_sq(p: Vec3, min: [f64; 3], max: [f64; 3]) -> f64 {
    let dx = if p.0 < min[0] {
        min[0] - p.0
    } else if p.0 > max[0] {
        p.0 - max[0]
    } else {
        0.0
    };
    let dy = if p.1 < min[1] {
        min[1] - p.1
    } else if p.1 > max[1] {
        p.1 - max[1]
    } else {
        0.0
    };
    let dz = if p.2 < min[2] {
        min[2] - p.2
    } else if p.2 > max[2] {
        p.2 - max[2]
    } else {
        0.0
    };
    dx * dx + dy * dy + dz * dz
}

fn directed_hausdorff(sample_pts: &[Vec3], target_tris: &[TriBBox]) -> f64 {
    if sample_pts.is_empty() || target_tris.is_empty() {
        return 0.0;
    }
    let mut max_min_dist_sq = 0.0f64;
    for &p in sample_pts {
        let mut best_sq = f64::INFINITY;
        for tri in target_tris {
            if point_to_aabb_dist_sq(p, tri.min, tri.max) >= best_sq {
                continue;
            }
            let d_sq = point_to_triangle_dist_sq(p, tri.a, tri.b, tri.c);
            if d_sq < best_sq {
                best_sq = d_sq;
                if best_sq <= 1e-24 {
                    break;
                }
            }
        }
        if best_sq.is_finite() && best_sq > max_min_dist_sq {
            max_min_dist_sq = best_sq;
        }
    }
    max_min_dist_sq.sqrt()
}

/// Compute symmetric approximate Hausdorff distance between two triangle meshes
/// using deterministic barycentric surface sampling and exact point-to-triangle distance.
pub fn hausdorff_distance(a: &TriangleMesh, b: &TriangleMesh) -> f64 {
    if a.triangles.is_empty() && b.triangles.is_empty() {
        return 0.0;
    }
    if a.triangles.is_empty() || b.triangles.is_empty() {
        return f64::INFINITY;
    }
    let subdivisions = if a.triangles.len().max(b.triangles.len()) > 500 {
        1
    } else {
        2
    };
    let pts_a = sample_mesh_points(a, subdivisions);
    let pts_b = sample_mesh_points(b, subdivisions);
    let tris_a = build_tri_bboxes(a);
    let tris_b = build_tri_bboxes(b);

    let hab = directed_hausdorff(&pts_a, &tris_b);
    let hba = directed_hausdorff(&pts_b, &tris_a);
    hab.max(hba)
}

/// Compute a full geometric parity diff between two meshes.
pub fn diff_meshes(a: &TriangleMesh, b: &TriangleMesh, tolerance: f64) -> MeshDiffReport {
    let metrics_a = analyze_mesh(a);
    let metrics_b = analyze_mesh(b);
    let volume_diff = (metrics_a.volume - metrics_b.volume).abs();
    let denom = metrics_a.volume.max(metrics_b.volume).max(1e-12);
    let volume_rel_diff = volume_diff / denom;
    let area_diff = (metrics_a.surface_area - metrics_b.surface_area).abs();

    let mut bbox_max_diff = 0.0f64;
    for (&a_min, &b_min) in metrics_a.bbox_min.iter().zip(metrics_b.bbox_min.iter()) {
        bbox_max_diff = bbox_max_diff.max((a_min - b_min).abs());
    }
    for (&a_max, &b_max) in metrics_a.bbox_max.iter().zip(metrics_b.bbox_max.iter()) {
        bbox_max_diff = bbox_max_diff.max((a_max - b_max).abs());
    }

    let hd = hausdorff_distance(a, b);
    let within_tolerance = hd <= tolerance && bbox_max_diff <= tolerance;

    MeshDiffReport {
        metrics_a,
        metrics_b,
        volume_diff,
        volume_rel_diff,
        area_diff,
        bbox_max_diff,
        hausdorff_distance: hd,
        tolerance,
        within_tolerance,
    }
}

/// Exact engineering mass properties of a solid mesh computed via signed-tetrahedron
/// divergence-theorem integration (shift-stabilized for arbitrary world-space offsets).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MassProperties {
    pub density: f64,
    pub volume: f64,
    pub mass: f64,
    pub surface_area: f64,
    pub center_of_mass: [f64; 3],
    /// Principal-frame-aligned 3x3 inertia tensor about the center of mass:
    /// `[[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]]`,
    /// where `Ixx = rho * int (y^2 + z^2) dV` and `Ixy = -rho * int (x * y) dV`.
    pub inertia_tensor_com: [[f64; 3]; 3],
    pub ixx: f64,
    pub iyy: f64,
    pub izz: f64,
    pub ixy: f64,
    pub ixz: f64,
    pub iyz: f64,
}

/// Compute exact analytical mass, volume, surface area, center of mass, and inertia tensor
/// (`Ixx, Iyy, Izz, Ixy, Ixz, Iyz`) about the center of mass for a closed triangle mesh.
pub fn compute_mass_properties(mesh: &TriangleMesh, density: f64) -> CadResult<MassProperties> {
    if !density.is_finite() || density <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "density".to_string(),
            reason: "density must be finite and strictly positive".to_string(),
        });
    }
    if mesh.triangles.is_empty() || mesh.vertices.is_empty() {
        return Err(CadError::InvalidGeometry(
            "cannot compute mass properties of empty mesh".to_string(),
        ));
    }

    // Shift vertices near the origin using the AABB center to avoid catastrophic cancellation
    let m = analyze_mesh(mesh);
    let shift = Vec3(
        0.5 * (m.bbox_min[0] + m.bbox_max[0]),
        0.5 * (m.bbox_min[1] + m.bbox_max[1]),
        0.5 * (m.bbox_min[2] + m.bbox_max[2]),
    );

    let mut vol6_sum = 0.0;
    let mut cx_sum = 0.0;
    let mut cy_sum = 0.0;
    let mut cz_sum = 0.0;
    let mut m_xx = 0.0;
    let mut m_yy = 0.0;
    let mut m_zz = 0.0;
    let mut m_xy = 0.0;
    let mut m_xz = 0.0;
    let mut m_yz = 0.0;
    let mut area = 0.0;

    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&va), Some(&vb), Some(&vc)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            continue;
        };
        if !va.is_finite() || !vb.is_finite() || !vc.is_finite() {
            return Err(CadError::InvalidGeometry(
                "mesh contains non-finite vertex coordinates".to_string(),
            ));
        }

        let a = va.sub(shift);
        let b = vb.sub(shift);
        let c = vc.sub(shift);

        area += 0.5 * b.sub(a).cross(c.sub(a)).norm();

        let dv6 = a.dot(b.cross(c));
        let dv = dv6 / 6.0;
        vol6_sum += dv6;

        cx_sum += dv6 * (a.0 + b.0 + c.0);
        cy_sum += dv6 * (a.1 + b.1 + c.1);
        cz_sum += dv6 * (a.2 + b.2 + c.2);

        m_xx += dv * (a.0 * a.0 + b.0 * b.0 + c.0 * c.0 + a.0 * b.0 + b.0 * c.0 + c.0 * a.0) / 10.0;
        m_yy += dv * (a.1 * a.1 + b.1 * b.1 + c.1 * c.1 + a.1 * b.1 + b.1 * c.1 + c.1 * a.1) / 10.0;
        m_zz += dv * (a.2 * a.2 + b.2 * b.2 + c.2 * c.2 + a.2 * b.2 + b.2 * c.2 + c.2 * a.2) / 10.0;

        m_xy += dv
            * (2.0 * a.0 * a.1
                + 2.0 * b.0 * b.1
                + 2.0 * c.0 * c.1
                + a.0 * b.1
                + a.1 * b.0
                + b.0 * c.1
                + b.1 * c.0
                + c.0 * a.1
                + c.1 * a.0)
            / 20.0;
        m_xz += dv
            * (2.0 * a.0 * a.2
                + 2.0 * b.0 * b.2
                + 2.0 * c.0 * c.2
                + a.0 * b.2
                + a.2 * b.0
                + b.0 * c.2
                + b.2 * c.0
                + c.0 * a.2
                + c.2 * a.0)
            / 20.0;
        m_yz += dv
            * (2.0 * a.1 * a.2
                + 2.0 * b.1 * b.2
                + 2.0 * c.1 * c.2
                + a.1 * b.2
                + a.2 * b.1
                + b.1 * c.2
                + b.2 * c.1
                + c.1 * a.2
                + c.2 * a.1)
            / 20.0;
    }

    let signed_vol = vol6_sum / 6.0;
    if signed_vol.abs() <= 1e-15 {
        return Err(CadError::InvalidGeometry(
            "mesh has zero enclosed volume; mass properties undefined".to_string(),
        ));
    }

    // Normalize sign if mesh winding was inverted
    let sign = if signed_vol < 0.0 { -1.0 } else { 1.0 };
    let volume = signed_vol * sign;
    let mass = volume * density;

    let com_local = Vec3(
        (cx_sum * sign) / (24.0 * volume),
        (cy_sum * sign) / (24.0 * volume),
        (cz_sum * sign) / (24.0 * volume),
    );
    let com_world = com_local.add(shift);

    // Parallel-axis shift to center of mass
    let s_xx = m_xx * sign - volume * com_local.0 * com_local.0;
    let s_yy = m_yy * sign - volume * com_local.1 * com_local.1;
    let s_zz = m_zz * sign - volume * com_local.2 * com_local.2;
    let s_xy = m_xy * sign - volume * com_local.0 * com_local.1;
    let s_xz = m_xz * sign - volume * com_local.0 * com_local.2;
    let s_yz = m_yz * sign - volume * com_local.1 * com_local.2;

    let clean_zero = |v: f64| if v.abs() < 1e-12 { 0.0 } else { v };
    let ixx = clean_zero(density * (s_yy + s_zz));
    let iyy = clean_zero(density * (s_xx + s_zz));
    let izz = clean_zero(density * (s_xx + s_yy));
    let ixy = clean_zero(-density * s_xy);
    let ixz = clean_zero(-density * s_xz);
    let iyz = clean_zero(-density * s_yz);

    Ok(MassProperties {
        density,
        volume,
        mass,
        surface_area: area,
        center_of_mass: [com_world.0, com_world.1, com_world.2],
        inertia_tensor_com: [[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]],
        ixx,
        iyy,
        izz,
        ixy,
        ixz,
        iyz,
    })
}

/// Topological and geometric health diagnostics for a triangle mesh.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MeshDiagnostics {
    pub metrics: MeshMetrics,
    pub degenerate_triangles: usize,
    pub duplicate_triangles: usize,
    pub connected_components: usize,
    pub inverted_components: usize,
    pub inconsistently_oriented_edges: usize,
}

/// Detailed summary produced by `repair_mesh`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MeshRepairReport {
    pub before: MeshDiagnostics,
    pub after: MeshDiagnostics,
    pub welded_vertices: usize,
    pub dropped_degenerate_triangles: usize,
    pub dropped_duplicate_triangles: usize,
    pub flipped_triangles: usize,
    pub inverted_components_fixed: usize,
}

fn edge_direction_in_tri(tri: [usize; 3], u: usize, v: usize) -> Option<bool> {
    for (a, b) in [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
        if a == u && b == v {
            return Some(true);
        }
        if a == v && b == u {
            return Some(false);
        }
    }
    None
}

/// Analyze mesh manifoldness, connected components, degeneracies, and winding consistency.
pub fn diagnose_mesh(mesh: &TriangleMesh) -> MeshDiagnostics {
    let metrics = analyze_mesh(mesh);
    let mut degenerate_triangles = 0usize;
    let mut duplicate_triangles = 0usize;
    let mut seen_unordered: BTreeSet<[usize; 3]> = BTreeSet::new();
    let mut directed: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    let mut edge_to_tris: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();

    for (t_idx, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            degenerate_triangles += 1;
            continue;
        };
        if !a.is_finite()
            || !b.is_finite()
            || !c.is_finite()
            || i0 == i1
            || i1 == i2
            || i2 == i0
            || b.sub(a).cross(c.sub(a)).norm_sq() <= 1e-22
        {
            degenerate_triangles += 1;
            continue;
        }
        let mut sorted = [i0, i1, i2];
        sorted.sort_unstable();
        if !seen_unordered.insert(sorted) {
            duplicate_triangles += 1;
        }
        for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
            *directed.entry((u, v)).or_insert(0) += 1;
            edge_to_tris
                .entry((u.min(v), u.max(v)))
                .or_default()
                .push(t_idx);
        }
    }

    let mut inconsistently_oriented_edges = 0usize;
    for &(u, v) in edge_to_tris.keys() {
        let fwd = directed.get(&(u, v)).copied().unwrap_or(0);
        let rev = directed.get(&(v, u)).copied().unwrap_or(0);
        if fwd + rev == 2 && (fwd != 1 || rev != 1) {
            inconsistently_oriented_edges += 1;
        }
    }

    // Connected components over shared undirected edges
    let n_tris = mesh.triangles.len();
    let mut visited = vec![false; n_tris];
    let mut connected_components = 0usize;
    let mut inverted_components = 0usize;

    for start in 0..n_tris {
        if visited.get(start).copied().unwrap_or(true) {
            continue;
        }
        connected_components += 1;
        let mut comp_vol6 = 0.0;
        let mut queue = VecDeque::new();
        queue.push_back(start);
        if let Some(slot) = visited.get_mut(start) {
            *slot = true;
        }
        while let Some(t_idx) = queue.pop_front() {
            if let Some(&[i0, i1, i2]) = mesh.triangles.get(t_idx) {
                if let (Some(&a), Some(&b), Some(&c)) = (
                    mesh.vertices.get(i0),
                    mesh.vertices.get(i1),
                    mesh.vertices.get(i2),
                ) {
                    comp_vol6 += a.dot(b.cross(c));
                }
                for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
                    if let Some(adj) = edge_to_tris.get(&(u.min(v), u.max(v))) {
                        for &nb in adj {
                            if !visited.get(nb).copied().unwrap_or(true) {
                                if let Some(slot) = visited.get_mut(nb) {
                                    *slot = true;
                                }
                                queue.push_back(nb);
                            }
                        }
                    }
                }
            }
        }
        if comp_vol6 < -1e-12 {
            inverted_components += 1;
        }
    }

    MeshDiagnostics {
        metrics,
        degenerate_triangles,
        duplicate_triangles,
        connected_components,
        inverted_components,
        inconsistently_oriented_edges,
    }
}

/// Repair a triangle mesh: drop degenerates/duplicates, weld vertices within `weld_tol`,
/// resolve T-junctions, propagate consistent manifold winding per connected component,
/// and orient every closed component so face normals point outward (positive signed volume).
pub fn repair_mesh(mesh: &TriangleMesh, weld_tol: f64) -> (TriangleMesh, MeshRepairReport) {
    let before = diagnose_mesh(mesh);
    let orig_vert_count = mesh.vertices.len();

    // 1. Weld vertices & drop degenerate triangles
    let welded = weld_vertices(mesh, weld_tol);
    let welded_vertices = orig_vert_count.saturating_sub(welded.vertices.len());

    // 2. Drop duplicate triangles ignoring orientation (same unordered vertex triple)
    let mut unique_tris: Vec<[usize; 3]> = Vec::with_capacity(welded.triangles.len());
    let mut seen_unordered: BTreeSet<[usize; 3]> = BTreeSet::new();
    let mut dropped_duplicate_triangles = 0usize;
    for &tri in &welded.triangles {
        let mut sorted = tri;
        sorted.sort_unstable();
        if seen_unordered.insert(sorted) {
            unique_tris.push(tri);
        } else {
            dropped_duplicate_triangles += 1;
        }
    }

    let mut current = TriangleMesh {
        vertices: welded.vertices,
        triangles: unique_tris,
    };

    // 3. Resolve T-junctions if any open edges exist
    if analyze_mesh(&current).boundary_edges > 0 {
        current = resolve_t_junctions(&current, weld_tol);
    }

    // 4. Build undirected edge -> incident triangle adjacency and orient components consistently
    let n_tris = current.triangles.len();
    let mut edge_to_tris: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    for (t_idx, &[i0, i1, i2]) in current.triangles.iter().enumerate() {
        for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
            edge_to_tris
                .entry((u.min(v), u.max(v)))
                .or_default()
                .push(t_idx);
        }
    }

    let mut visited = vec![false; n_tris];
    let mut flipped_triangles = 0usize;
    let mut inverted_components_fixed = 0usize;

    for start in 0..n_tris {
        if visited.get(start).copied().unwrap_or(true) {
            continue;
        }
        let mut comp_tris = Vec::new();
        let mut queue = VecDeque::new();
        queue.push_back(start);
        if let Some(slot) = visited.get_mut(start) {
            *slot = true;
        }

        while let Some(t_idx) = queue.pop_front() {
            comp_tris.push(t_idx);
            let Some(&cur_tri) = current.triangles.get(t_idx) else {
                continue;
            };
            for (u, v) in [
                (cur_tri[0], cur_tri[1]),
                (cur_tri[1], cur_tri[2]),
                (cur_tri[2], cur_tri[0]),
            ] {
                let key = (u.min(v), u.max(v));
                let Some(adj) = edge_to_tris.get(&key) else {
                    continue;
                };
                // Only propagate orientation across clean manifold edges (exactly 2 incident triangles)
                if adj.len() != 2 {
                    continue;
                }
                let Some(cur_dir) = edge_direction_in_tri(cur_tri, key.0, key.1) else {
                    continue;
                };
                for &nb_idx in adj {
                    if nb_idx == t_idx || visited.get(nb_idx).copied().unwrap_or(true) {
                        continue;
                    }
                    if let Some(nb_tri) = current.triangles.get_mut(nb_idx) {
                        if let Some(nb_dir) = edge_direction_in_tri(*nb_tri, key.0, key.1) {
                            // Adjacent triangles must traverse shared edge in OPPOSITE directions
                            if nb_dir == cur_dir {
                                nb_tri.swap(1, 2);
                                flipped_triangles += 1;
                            }
                        }
                    }
                    if let Some(slot) = visited.get_mut(nb_idx) {
                        *slot = true;
                    }
                    queue.push_back(nb_idx);
                }
            }
        }

        // Check component signed volume; if negative, flip whole component outward
        let mut comp_vol6 = 0.0;
        for &t_idx in &comp_tris {
            if let Some(&[i0, i1, i2]) = current.triangles.get(t_idx) {
                if let (Some(&a), Some(&b), Some(&c)) = (
                    current.vertices.get(i0),
                    current.vertices.get(i1),
                    current.vertices.get(i2),
                ) {
                    comp_vol6 += a.dot(b.cross(c));
                }
            }
        }
        if comp_vol6 < -1e-12 {
            inverted_components_fixed += 1;
            for &t_idx in &comp_tris {
                if let Some(tri) = current.triangles.get_mut(t_idx) {
                    tri.swap(1, 2);
                    flipped_triangles += 1;
                }
            }
        }
    }

    let repaired = compact_mesh(&current);
    let after = diagnose_mesh(&repaired);
    let report = MeshRepairReport {
        dropped_degenerate_triangles: before.degenerate_triangles,
        dropped_duplicate_triangles,
        welded_vertices,
        flipped_triangles,
        inverted_components_fixed,
        before,
        after,
    };
    (repaired, report)
}

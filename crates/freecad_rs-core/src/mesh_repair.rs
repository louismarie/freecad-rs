use crate::error::{CadError, CadResult};
use crate::math::{Vec2, Vec3};
use crate::mesh::{
    analyze_mesh, compact_mesh, diagnose_mesh, resolve_t_junctions, MeshDiagnostics, TriangleMesh,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::ops::{Add, Sub};

/// Default spatial tolerance for deterministic vertex welding (mm).
pub const DEFAULT_WELD_TOL: f64 = 1e-6;
/// Default minimum triangle area threshold below which slivers/degenerates are dropped (mm^2).
pub const DEFAULT_MIN_AREA_EPS: f64 = 1e-12;
/// Default maximum boundary-loop edge count eligible for automatic hole capping.
pub const DEFAULT_MAX_HOLE_EDGES: usize = 256;
/// Hard DoS upper bound on boundary-loop edge count for hole filling.
pub const MAX_REPAIR_HOLE_EDGES: usize = 4_096;

fn default_weld_tol() -> f64 {
    DEFAULT_WELD_TOL
}

fn default_min_area() -> f64 {
    DEFAULT_MIN_AREA_EPS
}

fn default_true() -> bool {
    true
}

fn default_max_hole_edges() -> usize {
    DEFAULT_MAX_HOLE_EDGES
}

/// Triangulation strategy for closing open mesh boundary loops.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum HoleFillStrategy {
    /// Dihedral-aware edge-safe ear-clipping for small/concave loops, centroid-fan for large star-shaped caps and collision fallbacks.
    #[default]
    Auto,
    /// Prefer edge-safe dihedral-aware ear-clipping (falls back to centroid-fan only if every chord collides with existing edges).
    EarClipping,
    /// Always cap each loop with a single centroid vertex + radial triangle fan (guarantees zero chord collisions).
    CentroidFan,
}

/// Configuration options for the watertight mesh healing & hole-filling engine.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MeshHealOptions {
    /// Euclidean distance threshold for clustering/welding duplicate or noisy vertices (mm, `>= 0.0`).
    #[serde(default = "default_weld_tol")]
    pub weld_tol: f64,
    /// Minimum acceptable triangle area (mm^2, `>= 0.0`); triangles at or below are dropped as degenerates.
    #[serde(default = "default_min_area")]
    pub min_triangle_area: f64,
    /// Split T-junction boundary cracks before hole filling (default `true`).
    #[serde(default = "default_true")]
    pub resolve_t_junctions: bool,
    /// Strip dangling non-manifold fin triangles attached to a closed surface (default `true`).
    #[serde(default = "default_true")]
    pub remove_non_manifold_fins: bool,
    /// Detect and cap open boundary loops (planar, near-planar, or folded holes; default `true`).
    #[serde(default = "default_true")]
    pub fill_holes: bool,
    /// Maximum boundary edges per hole loop to cap (`3..=4096`, default `256`).
    #[serde(default = "default_max_hole_edges")]
    pub max_hole_edges: usize,
    /// Hole triangulation algorithm (default `Auto`).
    #[serde(default)]
    pub hole_fill_strategy: HoleFillStrategy,
    /// Flip any closed connected shell whose signed volume is negative so normals point outward (default `true`).
    #[serde(default = "default_true")]
    pub orient_outward: bool,
}

impl Default for MeshHealOptions {
    fn default() -> Self {
        Self {
            weld_tol: DEFAULT_WELD_TOL,
            min_triangle_area: DEFAULT_MIN_AREA_EPS,
            resolve_t_junctions: true,
            remove_non_manifold_fins: true,
            fill_holes: true,
            max_hole_edges: DEFAULT_MAX_HOLE_EDGES,
            hole_fill_strategy: HoleFillStrategy::Auto,
            orient_outward: true,
        }
    }
}

/// Summary of an individual open boundary loop detected during mesh healing.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DetectedHoleLoop {
    pub vertex_indices: Vec<usize>,
    pub edge_count: usize,
    pub perimeter_mm: f64,
    pub planarity_deviation_mm: f64,
    pub filled: bool,
    pub triangles_added: usize,
}

/// Comprehensive pre/post diagnostics and repair proof emitted by `heal_mesh`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MeshHealingReport {
    pub before: MeshDiagnostics,
    pub after: MeshDiagnostics,
    pub welded_vertices: usize,
    pub dropped_invalid_triangles: usize,
    pub dropped_degenerate_triangles: usize,
    pub dropped_duplicate_triangles: usize,
    pub removed_non_manifold_fins: usize,
    pub t_junction_splits: usize,
    pub holes_detected: usize,
    pub holes_filled: usize,
    pub hole_cap_triangles_added: usize,
    pub hole_loops: Vec<DetectedHoleLoop>,
    pub flipped_triangles: usize,
    pub inverted_components_fixed: usize,
    pub before_open_edges: usize,
    pub after_open_edges: usize,
    /// True iff post-repair mesh is strictly watertight (`open_edges == 0`, `non_manifold_edges == 0`,
    /// `inconsistently_oriented_edges == 0`, and positive signed volume).
    pub watertight_proven: bool,
}

struct DisjointSet {
    parent: Vec<usize>,
}

impl DisjointSet {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
        }
    }

    fn find(&mut self, mut x: usize) -> usize {
        let mut root = x;
        while let Some(&p) = self.parent.get(root) {
            if p == root {
                break;
            }
            root = p;
        }
        while let Some(&p) = self.parent.get(x) {
            if p == root {
                break;
            }
            if let Some(slot) = self.parent.get_mut(x) {
                *slot = root;
            }
            x = p;
        }
        root
    }

    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra == rb {
            return;
        }
        // Always attach larger index under smaller index for deterministic canonical root
        let (lo, hi) = if ra < rb { (ra, rb) } else { (rb, ra) };
        if let Some(slot) = self.parent.get_mut(hi) {
            *slot = lo;
        }
    }
}

#[inline]
fn f64_canonical_bits(v: f64) -> u64 {
    if v == 0.0 {
        0.0_f64.to_bits()
    } else {
        v.to_bits()
    }
}

/// Deterministic order-invariant spatial-hash Union-Find vertex welding.
fn weld_vertices_union_find(mesh: &TriangleMesh, tol: f64) -> (Vec<Vec3>, Vec<usize>, usize) {
    let n = mesh.vertices.len();
    let mut remap = vec![usize::MAX; n];

    if tol <= 0.0 {
        let mut exact_map: BTreeMap<(u64, u64, u64), usize> = BTreeMap::new();
        let mut out_verts = Vec::with_capacity(n);
        for (i, &v) in mesh.vertices.iter().enumerate() {
            if !v.is_finite() {
                continue;
            }
            let key = (
                f64_canonical_bits(v.0),
                f64_canonical_bits(v.1),
                f64_canonical_bits(v.2),
            );
            let idx = match exact_map.get(&key).copied() {
                Some(existing) => existing,
                None => {
                    let next = out_verts.len();
                    out_verts.push(v);
                    exact_map.insert(key, next);
                    next
                }
            };
            if let Some(slot) = remap.get_mut(i) {
                *slot = idx;
            }
        }
        let finite_count = remap.iter().filter(|&&x| x != usize::MAX).count();
        let welded = finite_count.saturating_sub(out_verts.len());
        return (out_verts, remap, welded);
    }

    let tol_sq = tol * tol;
    let cell = tol.max(1e-12);
    let mut uf = DisjointSet::new(n);
    let mut grid: BTreeMap<(i64, i64, i64), Vec<usize>> = BTreeMap::new();

    let cell_of = |v: Vec3| -> Option<(i64, i64, i64)> {
        let cx = (v.0 / cell).floor();
        let cy = (v.1 / cell).floor();
        let cz = (v.2 / cell).floor();
        let limit = 4.0e15_f64;
        if cx.abs() > limit || cy.abs() > limit || cz.abs() > limit {
            return None;
        }
        Some((cx as i64, cy as i64, cz as i64))
    };

    for (i, &v) in mesh.vertices.iter().enumerate() {
        if !v.is_finite() {
            continue;
        }
        let Some((cx, cy, cz)) = cell_of(v) else {
            continue;
        };
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(bucket) = grid.get(&(cx + dx, cy + dy, cz + dz)) {
                        for &j in bucket {
                            if let Some(&vj) = mesh.vertices.get(j) {
                                if v.dist_sq(vj) <= tol_sq {
                                    uf.union(i, j);
                                }
                            }
                        }
                    }
                }
            }
        }
        grid.entry((cx, cy, cz)).or_default().push(i);
    }

    let mut clusters: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (i, &v) in mesh.vertices.iter().enumerate() {
        if !v.is_finite() {
            continue;
        }
        let root = uf.find(i);
        clusters.entry(root).or_default().push(i);
    }

    let mut out_verts = Vec::with_capacity(clusters.len());
    let mut finite_count = 0usize;
    for members in clusters.values() {
        let Some(&first_idx) = members.first() else {
            continue;
        };
        let Some(&first_v) = mesh.vertices.get(first_idx) else {
            continue;
        };
        let mut identical = true;
        let mut sum = Vec3::ZERO;
        let mut count = 0usize;
        for &m in members {
            if let Some(&mv) = mesh.vertices.get(m) {
                if mv.dist_sq(first_v) > 0.0 {
                    identical = false;
                }
                sum = sum.add(mv);
                count += 1;
            }
        }
        if count == 0 {
            continue;
        }
        finite_count += count;
        let rep_v = if identical {
            first_v
        } else {
            sum.scale(1.0 / (count as f64))
        };
        let new_idx = out_verts.len();
        out_verts.push(rep_v);
        for &m in members {
            if let Some(slot) = remap.get_mut(m) {
                *slot = new_idx;
            }
        }
    }

    let welded = finite_count.saturating_sub(out_verts.len());
    (out_verts, remap, welded)
}

#[inline]
fn edge_key(u: usize, v: usize) -> (usize, usize) {
    if u < v {
        (u, v)
    } else {
        (v, u)
    }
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

/// Remove dangling non-manifold fin triangles (triangles sharing >=1 edge of degree >= 3
/// while having >=1 boundary edge of degree 1).
fn strip_non_manifold_fins(tris: &mut Vec<[usize; 3]>) -> usize {
    let mut total_removed = 0usize;
    let max_rounds = tris.len().min(64) + 1;
    for _ in 0..max_rounds {
        let mut edge_counts: BTreeMap<(usize, usize), usize> = BTreeMap::new();
        for &[i0, i1, i2] in tris.iter() {
            for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
                *edge_counts.entry(edge_key(u, v)).or_insert(0) += 1;
            }
        }
        let mut next_tris = Vec::with_capacity(tris.len());
        let mut removed_round = 0usize;
        for &tri in tris.iter() {
            let e0 = edge_counts
                .get(&edge_key(tri[0], tri[1]))
                .copied()
                .unwrap_or(0);
            let e1 = edge_counts
                .get(&edge_key(tri[1], tri[2]))
                .copied()
                .unwrap_or(0);
            let e2 = edge_counts
                .get(&edge_key(tri[2], tri[0]))
                .copied()
                .unwrap_or(0);
            let has_non_manifold = e0 >= 3 || e1 >= 3 || e2 >= 3;
            let has_open = e0 == 1 || e1 == 1 || e2 == 1;
            if has_non_manifold && has_open {
                removed_round += 1;
            } else {
                next_tris.push(tri);
            }
        }
        if removed_round == 0 || next_tris.is_empty() {
            break;
        }
        *tris = next_tris;
        total_removed += removed_round;
    }
    total_removed
}

/// Propagate consistent manifold winding via BFS across all interior manifold edges (degree == 2),
/// optionally flipping any closed connected shell with negative signed volume outward.
fn orient_components_bfs(mesh: &mut TriangleMesh, orient_outward: bool) -> (usize, usize) {
    let n_tris = mesh.triangles.len();
    let mut edge_to_tris: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    for (t_idx, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
        for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
            edge_to_tris.entry(edge_key(u, v)).or_default().push(t_idx);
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
            let Some(&cur_tri) = mesh.triangles.get(t_idx) else {
                continue;
            };
            for (u, v) in [
                (cur_tri[0], cur_tri[1]),
                (cur_tri[1], cur_tri[2]),
                (cur_tri[2], cur_tri[0]),
            ] {
                let key = edge_key(u, v);
                let Some(adj) = edge_to_tris.get(&key) else {
                    continue;
                };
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
                    if let Some(nb_tri) = mesh.triangles.get_mut(nb_idx) {
                        if let Some(nb_dir) = edge_direction_in_tri(*nb_tri, key.0, key.1) {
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

        if orient_outward {
            // Check if component is closed (no boundary edges) and compute shift-stabilized signed volume
            let mut comp_min = [f64::INFINITY; 3];
            let mut comp_max = [f64::NEG_INFINITY; 3];
            let mut comp_edge_counts: BTreeMap<(usize, usize), usize> = BTreeMap::new();
            for &t_idx in &comp_tris {
                if let Some(&[i0, i1, i2]) = mesh.triangles.get(t_idx) {
                    for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
                        *comp_edge_counts.entry(edge_key(u, v)).or_insert(0) += 1;
                    }
                    for v_idx in [i0, i1, i2] {
                        if let Some(&p) = mesh.vertices.get(v_idx) {
                            comp_min[0] = comp_min[0].min(p.0);
                            comp_min[1] = comp_min[1].min(p.1);
                            comp_min[2] = comp_min[2].min(p.2);
                            comp_max[0] = comp_max[0].max(p.0);
                            comp_max[1] = comp_max[1].max(p.1);
                            comp_max[2] = comp_max[2].max(p.2);
                        }
                    }
                }
            }
            let is_closed = comp_edge_counts.values().all(|&c| c == 2);
            if is_closed && comp_min[0].is_finite() {
                let shift = Vec3(
                    0.5 * (comp_min[0] + comp_max[0]),
                    0.5 * (comp_min[1] + comp_max[1]),
                    0.5 * (comp_min[2] + comp_max[2]),
                );
                let mut comp_vol6 = 0.0;
                for &t_idx in &comp_tris {
                    if let Some(&[i0, i1, i2]) = mesh.triangles.get(t_idx) {
                        if let (Some(&va), Some(&vb), Some(&vc)) = (
                            mesh.vertices.get(i0),
                            mesh.vertices.get(i1),
                            mesh.vertices.get(i2),
                        ) {
                            let a = va.sub(shift);
                            let b = vb.sub(shift);
                            let c = vc.sub(shift);
                            comp_vol6 += a.dot(b.cross(c));
                        }
                    }
                }
                if comp_vol6 < -1e-12 {
                    inverted_components_fixed += 1;
                    for &t_idx in &comp_tris {
                        if let Some(tri) = mesh.triangles.get_mut(t_idx) {
                            tri.swap(1, 2);
                            flipped_triangles += 1;
                        }
                    }
                }
            }
        }
    }

    (flipped_triangles, inverted_components_fixed)
}

fn tri_unit_normal(verts: &[Vec3], tri: [usize; 3]) -> Option<Vec3> {
    let a = verts.get(tri[0]).copied()?;
    let b = verts.get(tri[1]).copied()?;
    let c = verts.get(tri[2]).copied()?;
    b.sub(a).cross(c.sub(a)).normalized()
}

fn tri_area(verts: &[Vec3], a: usize, b: usize, c: usize) -> f64 {
    let (Some(&va), Some(&vb), Some(&vc)) = (verts.get(a), verts.get(b), verts.get(c)) else {
        return 0.0;
    };
    0.5 * vb.sub(va).cross(vc.sub(va)).norm()
}

fn orthonormal_basis(normal: Vec3) -> (Vec3, Vec3) {
    let ref_axis = if normal.0.abs() < 0.9 {
        Vec3(1.0, 0.0, 0.0)
    } else {
        Vec3(0.0, 1.0, 0.0)
    };
    let u = ref_axis
        .cross(normal)
        .normalized()
        .unwrap_or(Vec3(1.0, 0.0, 0.0));
    let v = normal.cross(u).normalized().unwrap_or(Vec3(0.0, 1.0, 0.0));
    (u, v)
}

fn point_in_tri_2d_strict(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> bool {
    let eps = -1e-11;
    let c1 = b.sub(a).cross(p.sub(a));
    let c2 = c.sub(b).cross(p.sub(b));
    let c3 = a.sub(c).cross(p.sub(c));
    c1 >= eps && c2 >= eps && c3 >= eps
}

fn triangle_quality_score(va: Vec3, vb: Vec3, vc: Vec3) -> f64 {
    let ab = vb.sub(va);
    let bc = vc.sub(vb);
    let ca = va.sub(vc);
    let l2 = ab.norm_sq() + bc.norm_sq() + ca.norm_sq();
    if l2 <= 1e-24 {
        return 0.0;
    }
    let area = 0.5 * ab.cross(vc.sub(va)).norm();
    // 4*sqrt(3)*Area / (a^2 + b^2 + c^2) in [0, 1], 1.0 for equilateral triangle
    (4.0 * 3.0_f64.sqrt() * area / l2).clamp(0.0, 1.0)
}

type EdgeNormalMap = BTreeMap<(usize, usize), Vec3>;
type EdgeIncidenceMap = BTreeMap<(usize, usize), Vec<(usize, usize, usize)>>;

/// Extract all closed open-boundary loops as required cap-winding vertex cycles.
/// Also returns the adjacent existing face unit normal for each directed cap half-edge `(u -> v)`.
fn extract_boundary_loops(mesh: &TriangleMesh) -> (Vec<Vec<usize>>, EdgeNormalMap) {
    let mut edge_incident: EdgeIncidenceMap = BTreeMap::new();
    for (t_idx, &[i0, i1, i2]) in mesh.triangles.iter().enumerate() {
        for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
            edge_incident
                .entry(edge_key(u, v))
                .or_default()
                .push((u, v, t_idx));
        }
    }

    // For every open edge (count == 1), the cap must traverse the reversed half-edge (v -> u).
    let mut out_edges: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let mut available_edges: BTreeSet<(usize, usize)> = BTreeSet::new();
    let mut adj_normals: BTreeMap<(usize, usize), Vec3> = BTreeMap::new();

    for inc in edge_incident.values() {
        if inc.len() == 1 {
            if let Some(&(u, v, t_idx)) = inc.first() {
                let cap_u = v;
                let cap_v = u;
                out_edges.entry(cap_u).or_default().push(cap_v);
                available_edges.insert((cap_u, cap_v));
                if let Some(&tri) = mesh.triangles.get(t_idx) {
                    if let Some(n) = tri_unit_normal(&mesh.vertices, tri) {
                        adj_normals.insert((cap_u, cap_v), n);
                    }
                }
            }
        }
    }
    for nexts in out_edges.values_mut() {
        nexts.sort_unstable();
    }

    let mut loops = Vec::new();
    let max_loops = available_edges.len() + 1;

    for _ in 0..max_loops {
        let Some(&(start, first_next)) = available_edges.iter().next() else {
            break;
        };
        let mut trail: Vec<usize> = vec![start, first_next];
        let mut trail_edges: Vec<(usize, usize)> = vec![(start, first_next)];
        let mut visited_pos: BTreeMap<usize, usize> = BTreeMap::new();
        visited_pos.insert(start, 0);
        visited_pos.insert(first_next, 1);

        let mut extracted_cycle: Option<Vec<usize>> = None;
        let step_budget = available_edges.len() + 2;

        for _ in 0..step_budget {
            let cur = trail.last().copied().unwrap_or(start);
            let prev = if trail.len() >= 2 {
                trail.get(trail.len() - 2).copied().unwrap_or(start)
            } else {
                start
            };

            let mut chosen: Option<usize> = None;
            if let Some(candidates) = out_edges.get(&cur) {
                // First prefer an unused outgoing edge that does not immediately backtrack
                for &cand in candidates {
                    let edge = (cur, cand);
                    if available_edges.contains(&edge)
                        && !trail_edges.contains(&edge)
                        && cand != prev
                    {
                        chosen = Some(cand);
                        break;
                    }
                }
                if chosen.is_none() {
                    for &cand in candidates {
                        let edge = (cur, cand);
                        if available_edges.contains(&edge) && !trail_edges.contains(&edge) {
                            chosen = Some(cand);
                            break;
                        }
                    }
                }
            }

            let Some(nxt) = chosen else {
                break;
            };
            trail_edges.push((cur, nxt));

            if let Some(&pos) = visited_pos.get(&nxt) {
                // Found closed simple cycle starting at `pos`
                let cycle: Vec<usize> = trail.get(pos..).map(|s| s.to_vec()).unwrap_or_default();
                if cycle.len() >= 3 {
                    // Consume ONLY the edges belonging to this extracted cycle
                    for i in 0..cycle.len() {
                        if let (Some(&a), Some(&b)) =
                            (cycle.get(i), cycle.get((i + 1) % cycle.len()))
                        {
                            available_edges.remove(&(a, b));
                        }
                    }
                    extracted_cycle = Some(cycle);
                } else {
                    for e in &trail_edges {
                        available_edges.remove(e);
                    }
                }
                break;
            }

            visited_pos.insert(nxt, trail.len());
            trail.push(nxt);
        }

        if let Some(cycle) = extracted_cycle {
            loops.push(cycle);
        } else {
            // Open non-closed boundary chain: consume its traced edges so we terminate cleanly
            for e in &trail_edges {
                available_edges.remove(e);
            }
        }
    }

    (loops, adj_normals)
}

fn loop_geometry_stats(verts: &[Vec3], cycle: &[usize]) -> (Vec3, Vec3, f64, f64, f64) {
    let k = cycle.len();
    let mut centroid = Vec3::ZERO;
    let mut count = 0usize;
    for &idx in cycle {
        if let Some(&p) = verts.get(idx) {
            centroid = centroid.add(p);
            count += 1;
        }
    }
    if count > 0 {
        centroid = centroid.scale(1.0 / (count as f64));
    }

    let mut newell = Vec3::ZERO;
    let mut perimeter = 0.0_f64;
    let mut max_radius = 0.0_f64;
    for i in 0..k {
        if let (Some(&ia), Some(&ib)) = (cycle.get(i), cycle.get((i + 1) % k)) {
            if let (Some(&pa), Some(&pb)) = (verts.get(ia), verts.get(ib)) {
                let da = pa.sub(centroid);
                let db = pb.sub(centroid);
                newell = newell.add(da.cross(db));
                perimeter += pb.sub(pa).norm();
                max_radius = max_radius.max(da.norm());
            }
        }
    }
    let normal = newell.normalized().unwrap_or(Vec3(0.0, 0.0, 1.0));
    let mut max_dev = 0.0_f64;
    for &idx in cycle {
        if let Some(&p) = verts.get(idx) {
            max_dev = max_dev.max(p.sub(centroid).dot(normal).abs());
        }
    }
    (centroid, normal, perimeter, max_dev, 2.0 * max_radius)
}

fn cap_loop_centroid_fan(
    mesh: &mut TriangleMesh,
    cycle: &[usize],
    centroid: Vec3,
    existing_edges: &mut BTreeSet<(usize, usize)>,
) -> usize {
    let c_idx = mesh.vertices.len();
    mesh.vertices.push(centroid);
    let k = cycle.len();
    let mut added = 0usize;
    for i in 0..k {
        if let (Some(&a), Some(&b)) = (cycle.get(i), cycle.get((i + 1) % k)) {
            mesh.triangles.push([c_idx, a, b]);
            existing_edges.insert(edge_key(c_idx, a));
            existing_edges.insert(edge_key(a, b));
            existing_edges.insert(edge_key(b, c_idx));
            added += 1;
        }
    }
    added
}

fn cap_loop_ear_clipping(
    mesh: &mut TriangleMesh,
    cycle: &[usize],
    centroid: Vec3,
    normal: Vec3,
    min_area: f64,
    adj_normals: &BTreeMap<(usize, usize), Vec3>,
    existing_edges: &mut BTreeSet<(usize, usize)>,
) -> Option<Vec<[usize; 3]>> {
    let k = cycle.len();
    if k < 3 {
        return None;
    }
    if k == 3 {
        let a = *cycle.first()?;
        let b = *cycle.get(1)?;
        let c = *cycle.get(2)?;
        if tri_area(&mesh.vertices, a, b, c) > min_area {
            return Some(vec![[a, b, c]]);
        }
        return None;
    }

    let (u_axis, v_axis) = orthonormal_basis(normal);
    let mut proj: BTreeMap<usize, Vec2> = BTreeMap::new();
    for &v_idx in cycle {
        let p = mesh.vertices.get(v_idx).copied()?;
        let d = p.sub(centroid);
        proj.insert(v_idx, Vec2(d.dot(u_axis), d.dot(v_axis)));
    }

    // Special exact handling for k == 4 (quad hole): compare both diagonals using dihedral + quality
    if k == 4 {
        let v0 = *cycle.first()?;
        let v1 = *cycle.get(1)?;
        let v2 = *cycle.get(2)?;
        let v3 = *cycle.get(3)?;
        let candidates = [
            (edge_key(v0, v2), [v0, v1, v2], [v0, v2, v3]),
            (edge_key(v1, v3), [v1, v2, v3], [v1, v3, v0]),
        ];
        let mut best: Option<(f64, Vec<[usize; 3]>)> = None;
        for (diag, t1, t2) in candidates {
            if existing_edges.contains(&diag) {
                continue;
            }
            if tri_area(&mesh.vertices, t1[0], t1[1], t1[2]) <= min_area
                || tri_area(&mesh.vertices, t2[0], t2[1], t2[2]) <= min_area
            {
                continue;
            }
            let (Some(n1), Some(n2)) = (
                tri_unit_normal(&mesh.vertices, t1),
                tri_unit_normal(&mesh.vertices, t2),
            ) else {
                continue;
            };
            // Check 2D concavity: reject inverted ear when projected polygon is concave
            if let (Some(&p0), Some(&p1), Some(&p2), Some(&p3)) = (
                proj.get(&t1[0]),
                proj.get(&t1[1]),
                proj.get(&t1[2]),
                proj.get(&t2[2]),
            ) {
                if p1.sub(p0).cross(p2.sub(p0)) <= 1e-12 || p2.sub(p0).cross(p3.sub(p0)) <= 1e-12 {
                    continue;
                }
            }
            let mut score = 0.0_f64;
            // Dihedral alignment with surrounding existing mesh triangles + internal fold smoothness
            score += n1.dot(n2) * 0.5;
            for (tri, n_tri) in [(t1, n1), (t2, n2)] {
                for (ea, eb) in [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])] {
                    if let Some(&nb_n) = adj_normals.get(&(ea, eb)) {
                        score += nb_n.dot(n_tri) * 2.0;
                    }
                }
                if let (Some(&va), Some(&vb), Some(&vc)) = (
                    mesh.vertices.get(tri[0]),
                    mesh.vertices.get(tri[1]),
                    mesh.vertices.get(tri[2]),
                ) {
                    score += triangle_quality_score(va, vb, vc);
                }
            }
            if best.as_ref().is_none_or(|(bs, _)| score > *bs) {
                best = Some((score, vec![t1, t2]));
            }
        }
        return best.map(|(_, tris)| tris);
    }

    // General k >= 5 dihedral-aware edge-safe ear-clipping
    let mut ring: Vec<usize> = cycle.to_vec();
    let mut added_tris: Vec<[usize; 3]> = Vec::with_capacity(k.saturating_sub(2));
    let mut local_edges: BTreeSet<(usize, usize)> = BTreeSet::new();

    while ring.len() > 3 {
        let m = ring.len();
        let mut best_ear: Option<(f64, usize, [usize; 3])> = None;

        for i in 0..m {
            let a = *ring.get((i + m - 1) % m)?;
            let b = *ring.get(i)?;
            let c = *ring.get((i + 1) % m)?;
            let chord = edge_key(a, c);
            if existing_edges.contains(&chord) || local_edges.contains(&chord) {
                continue;
            }
            let (&qa, &qb, &qc) = (proj.get(&a)?, proj.get(&b)?, proj.get(&c)?);
            if qb.sub(qa).cross(qc.sub(qa)) <= 1e-12 {
                continue;
            }
            let mut contains_other = false;
            for (j, &w) in ring.iter().enumerate() {
                if j == i || j == (i + m - 1) % m || j == (i + 1) % m {
                    continue;
                }
                if let Some(&qw) = proj.get(&w) {
                    if point_in_tri_2d_strict(qw, qa, qb, qc) {
                        contains_other = true;
                        break;
                    }
                }
            }
            if contains_other {
                continue;
            }
            if tri_area(&mesh.vertices, a, b, c) <= min_area {
                continue;
            }
            let (Some(&va), Some(&vb), Some(&vc)) = (
                mesh.vertices.get(a),
                mesh.vertices.get(b),
                mesh.vertices.get(c),
            ) else {
                continue;
            };
            let Some(n_ear) = vb.sub(va).cross(vc.sub(va)).normalized() else {
                continue;
            };

            let mut score = triangle_quality_score(va, vb, vc) + 0.5 * n_ear.dot(normal);
            if let Some(&na) = adj_normals.get(&(a, b)) {
                score += 1.5 * na.dot(n_ear);
            }
            if let Some(&nb) = adj_normals.get(&(b, c)) {
                score += 1.5 * nb.dot(n_ear);
            }
            if best_ear.as_ref().is_none_or(|(bs, _, _)| score > *bs) {
                best_ear = Some((score, i, [a, b, c]));
            }
        }

        let (_, remove_idx, tri) = best_ear?;
        local_edges.insert(edge_key(tri[0], tri[2]));
        added_tris.push(tri);
        ring.remove(remove_idx);
    }

    if ring.len() == 3 {
        let a = *ring.first()?;
        let b = *ring.get(1)?;
        let c = *ring.get(2)?;
        if tri_area(&mesh.vertices, a, b, c) <= min_area {
            return None;
        }
        added_tris.push([a, b, c]);
    }
    Some(added_tris)
}

fn loop_is_star_shaped_2d(verts: &[Vec3], cycle: &[usize], centroid: Vec3, normal: Vec3) -> bool {
    let k = cycle.len();
    if k < 3 {
        return false;
    }
    let (u_axis, v_axis) = orthonormal_basis(normal);
    for i in 0..k {
        let (Some(&ia), Some(&ib)) = (cycle.get(i), cycle.get((i + 1) % k)) else {
            return false;
        };
        let (Some(&pa), Some(&pb)) = (verts.get(ia), verts.get(ib)) else {
            return false;
        };
        let da = pa.sub(centroid);
        let db = pb.sub(centroid);
        let qa = Vec2(da.dot(u_axis), da.dot(v_axis));
        let qb = Vec2(db.dot(u_axis), db.dot(v_axis));
        if qa.cross(qb) <= 1e-10 {
            return false;
        }
    }
    true
}

/// Deterministically heal and repair a noisy/corrupted triangle mesh into a watertight,
/// consistently outward-oriented 2-manifold solid:
/// 1. Order-invariant spatial-hash Union-Find vertex welding within `weld_tol`
/// 2. Removal of invalid, non-finite, zero-area degenerate, and duplicate triangles
/// 3. Dangling non-manifold fin stripping & T-junction crack stitching
/// 4. Pre-capping BFS manifold edge-adjacency orientation propagation
/// 5. Planar / near-planar / folded open boundary loop extraction & hole capping
/// 6. Post-capping BFS orientation & shift-stabilized outward signed-volume verification
pub fn heal_mesh(
    mesh: &TriangleMesh,
    opts: &MeshHealOptions,
) -> CadResult<(TriangleMesh, MeshHealingReport)> {
    if !opts.weld_tol.is_finite() || opts.weld_tol < 0.0 {
        return Err(CadError::InvalidParameter {
            name: "weld_tol".to_string(),
            reason: "must be finite and >= 0".to_string(),
        });
    }
    if !opts.min_triangle_area.is_finite() || opts.min_triangle_area < 0.0 {
        return Err(CadError::InvalidParameter {
            name: "min_triangle_area".to_string(),
            reason: "must be finite and >= 0".to_string(),
        });
    }
    if opts.max_hole_edges < 3 || opts.max_hole_edges > MAX_REPAIR_HOLE_EDGES {
        return Err(CadError::InvalidParameter {
            name: "max_hole_edges".to_string(),
            reason: format!("must be in 3..={MAX_REPAIR_HOLE_EDGES}"),
        });
    }
    if mesh.vertices.is_empty() || mesh.triangles.is_empty() {
        return Err(CadError::InvalidGeometry(
            "cannot heal an empty triangle mesh".to_string(),
        ));
    }

    let before = diagnose_mesh(mesh);
    let before_open_edges = before.metrics.boundary_edges;

    // 1. Pre-weld screening: drop invalid (OOB / NaN / Inf) and zero-area degenerate triangles
    //    using original coordinates so degenerate slivers cannot pollute vertex-welding centroids.
    let mut pre_tris: Vec<[usize; 3]> = Vec::with_capacity(mesh.triangles.len());
    let mut dropped_invalid_triangles = 0usize;
    let mut dropped_degenerate_triangles = 0usize;
    let mut dropped_duplicate_triangles = 0usize;

    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&va), Some(&vb), Some(&vc)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            dropped_invalid_triangles += 1;
            continue;
        };
        if !va.is_finite() || !vb.is_finite() || !vc.is_finite() {
            dropped_invalid_triangles += 1;
            continue;
        }
        if i0 == i1 || i1 == i2 || i2 == i0 {
            dropped_degenerate_triangles += 1;
            continue;
        }
        let area = 0.5 * vb.sub(va).cross(vc.sub(va)).norm();
        if !area.is_finite() || area <= opts.min_triangle_area {
            dropped_degenerate_triangles += 1;
            continue;
        }
        pre_tris.push([i0, i1, i2]);
    }

    if pre_tris.is_empty() {
        return Err(CadError::InvalidGeometry(
            "no valid non-degenerate triangles remain after initial validation".to_string(),
        ));
    }

    let pre_compacted = compact_mesh(&TriangleMesh {
        vertices: mesh.vertices.clone(),
        triangles: pre_tris,
    });

    // 2. Order-invariant Union-Find spatial-hash vertex welding
    let (welded_verts, remap, welded_vertices) =
        weld_vertices_union_find(&pre_compacted, opts.weld_tol);

    // 3. Post-weld cleanup: drop newly collapsed degenerate triangles and unordered duplicates
    let mut clean_tris: Vec<[usize; 3]> = Vec::with_capacity(pre_compacted.triangles.len());
    let mut seen_unordered: BTreeSet<[usize; 3]> = BTreeSet::new();

    for &[i0, i1, i2] in &pre_compacted.triangles {
        let (Some(&a), Some(&b), Some(&c)) = (remap.get(i0), remap.get(i1), remap.get(i2)) else {
            dropped_invalid_triangles += 1;
            continue;
        };
        if a == usize::MAX || b == usize::MAX || c == usize::MAX {
            dropped_invalid_triangles += 1;
            continue;
        }
        if a == b || b == c || c == a {
            dropped_degenerate_triangles += 1;
            continue;
        }
        let area = tri_area(&welded_verts, a, b, c);
        if !area.is_finite() || area <= opts.min_triangle_area {
            dropped_degenerate_triangles += 1;
            continue;
        }
        let mut sorted = [a, b, c];
        sorted.sort_unstable();
        if !seen_unordered.insert(sorted) {
            dropped_duplicate_triangles += 1;
            continue;
        }
        clean_tris.push([a, b, c]);
    }

    if clean_tris.is_empty() {
        return Err(CadError::InvalidGeometry(
            "no valid non-degenerate triangles remain after vertex welding and cleanup".to_string(),
        ));
    }

    // 4. Strip dangling non-manifold fin triangles
    let removed_non_manifold_fins = if opts.remove_non_manifold_fins {
        strip_non_manifold_fins(&mut clean_tris)
    } else {
        0
    };

    let mut current = compact_mesh(&TriangleMesh {
        vertices: welded_verts,
        triangles: clean_tris,
    });

    // 5. Pass-A BFS manifold orientation propagation BEFORE T-junction splitting & hole filling
    //    so flipped interior manifold edges are never misclassified as open boundary edges.
    let (flipped_pre, _) = orient_components_bfs(&mut current, false);

    // 6. Resolve T-junction cracks along true open boundary edges
    let mut t_junction_splits = 0usize;
    if opts.resolve_t_junctions && analyze_mesh(&current).boundary_edges > 0 {
        let prev_tris = current.triangles.len();
        let resolved = resolve_t_junctions(&current, opts.weld_tol.max(1e-6));
        t_junction_splits = resolved.triangles.len().saturating_sub(prev_tris);
        current = resolved;
        // Re-align winding if T-junction splitting introduced new triangles
        if t_junction_splits > 0 {
            let _ = orient_components_bfs(&mut current, false);
        }
    }

    // 7. Open boundary loop detection & planar/near-planar hole capping
    let mut holes_detected = 0usize;
    let mut holes_filled = 0usize;
    let mut hole_cap_triangles_added = 0usize;
    let mut hole_loops = Vec::new();

    if opts.fill_holes && analyze_mesh(&current).boundary_edges > 0 {
        let (cycles, adj_normals) = extract_boundary_loops(&current);
        holes_detected = cycles.len();

        let mut existing_edges: BTreeSet<(usize, usize)> = BTreeSet::new();
        let mut existing_tri_keys: BTreeSet<[usize; 3]> = BTreeSet::new();
        for &[i0, i1, i2] in &current.triangles {
            existing_edges.insert(edge_key(i0, i1));
            existing_edges.insert(edge_key(i1, i2));
            existing_edges.insert(edge_key(i2, i0));
            let mut key = [i0, i1, i2];
            key.sort_unstable();
            existing_tri_keys.insert(key);
        }

        for cycle in cycles {
            let edge_count = cycle.len();
            let (centroid, normal, perimeter_mm, planarity_deviation_mm, diameter) =
                loop_geometry_stats(&current.vertices, &cycle);

            let mut filled = false;
            let mut triangles_added = 0usize;

            // Never cap a 3-edge boundary whose exact triangle already exists (isolated 1-tri sheet)
            let is_duplicate_single_tri = if edge_count == 3 {
                if let (Some(&a), Some(&b), Some(&c)) = (cycle.first(), cycle.get(1), cycle.get(2))
                {
                    let mut key = [a, b, c];
                    key.sort_unstable();
                    existing_tri_keys.contains(&key)
                } else {
                    false
                }
            } else {
                false
            };

            if edge_count >= 3 && edge_count <= opts.max_hole_edges && !is_duplicate_single_tri {
                let star_shaped =
                    loop_is_star_shaped_2d(&current.vertices, &cycle, centroid, normal);
                let use_centroid_first = match opts.hole_fill_strategy {
                    HoleFillStrategy::CentroidFan => edge_count >= 4,
                    HoleFillStrategy::EarClipping => false,
                    HoleFillStrategy::Auto => {
                        edge_count > 6
                            && star_shaped
                            && planarity_deviation_mm <= 0.25 * diameter.max(1e-6)
                    }
                };

                if use_centroid_first {
                    triangles_added =
                        cap_loop_centroid_fan(&mut current, &cycle, centroid, &mut existing_edges);
                    filled = triangles_added > 0;
                } else if let Some(cap_tris) = cap_loop_ear_clipping(
                    &mut current,
                    &cycle,
                    centroid,
                    normal,
                    opts.min_triangle_area,
                    &adj_normals,
                    &mut existing_edges,
                ) {
                    triangles_added = cap_tris.len();
                    for t in cap_tris {
                        existing_edges.insert(edge_key(t[0], t[1]));
                        existing_edges.insert(edge_key(t[1], t[2]));
                        existing_edges.insert(edge_key(t[2], t[0]));
                        let mut key = t;
                        key.sort_unstable();
                        existing_tri_keys.insert(key);
                        current.triangles.push(t);
                    }
                    filled = triangles_added > 0;
                } else {
                    // Guaranteed collision-free centroid-fan fallback
                    triangles_added =
                        cap_loop_centroid_fan(&mut current, &cycle, centroid, &mut existing_edges);
                    filled = triangles_added > 0;
                }

                if filled {
                    holes_filled += 1;
                    hole_cap_triangles_added += triangles_added;
                }
            }

            hole_loops.push(DetectedHoleLoop {
                vertex_indices: cycle,
                edge_count,
                perimeter_mm,
                planarity_deviation_mm,
                filled,
                triangles_added,
            });
        }
    }

    // 8. Pass-B final BFS consistent orientation + shift-stabilized outward signed-volume orientation
    let (flipped_post, inverted_components_fixed) =
        orient_components_bfs(&mut current, opts.orient_outward);

    let repaired = compact_mesh(&current);
    let after = diagnose_mesh(&repaired);
    let after_open_edges = after.metrics.boundary_edges;
    let watertight_proven = after.metrics.watertight
        && after_open_edges == 0
        && after.metrics.non_manifold_edges == 0
        && after.inconsistently_oriented_edges == 0
        && after.metrics.signed_volume > 0.0;

    let report = MeshHealingReport {
        before,
        after,
        welded_vertices,
        dropped_invalid_triangles,
        dropped_degenerate_triangles,
        dropped_duplicate_triangles,
        removed_non_manifold_fins,
        t_junction_splits,
        holes_detected,
        holes_filled,
        hole_cap_triangles_added,
        hole_loops,
        flipped_triangles: flipped_pre + flipped_post,
        inverted_components_fixed,
        before_open_edges,
        after_open_edges,
        watertight_proven,
    };

    Ok((repaired, report))
}

/// Convenience wrapper for `heal_mesh` using default watertight healing options.
pub fn heal_mesh_default(mesh: &TriangleMesh) -> CadResult<(TriangleMesh, MeshHealingReport)> {
    heal_mesh(mesh, &MeshHealOptions::default())
}

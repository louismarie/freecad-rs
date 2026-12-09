use crate::error::{CadError, CadResult};
use crate::math::{Vec2, Vec3};
use crate::mesh::{analyze_mesh, TriangleMesh};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::ops::Sub;

/// Standard orthographic & axonometric engineering drawing projection views.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, PartialOrd, Ord)]
#[serde(rename_all = "snake_case")]
pub enum ProjectionView {
    Top,
    Front,
    Right,
    Isometric,
}

impl ProjectionView {
    pub fn label(self) -> &'static str {
        match self {
            ProjectionView::Top => "TOP (XY)",
            ProjectionView::Front => "FRONT (XZ)",
            ProjectionView::Right => "RIGHT (YZ)",
            ProjectionView::Isometric => "ISOMETRIC",
        }
    }

    /// Returns `(right_axis, up_axis, view_dir_toward_camera)` right-handed orthonormal basis.
    pub fn basis(self) -> (Vec3, Vec3, Vec3) {
        match self {
            ProjectionView::Top => (
                Vec3(1.0, 0.0, 0.0),
                Vec3(0.0, 1.0, 0.0),
                Vec3(0.0, 0.0, 1.0),
            ),
            ProjectionView::Front => (
                Vec3(1.0, 0.0, 0.0),
                Vec3(0.0, 0.0, 1.0),
                Vec3(0.0, -1.0, 0.0),
            ),
            ProjectionView::Right => (
                Vec3(0.0, 1.0, 0.0),
                Vec3(0.0, 0.0, 1.0),
                Vec3(1.0, 0.0, 0.0),
            ),
            ProjectionView::Isometric => {
                let inv_sqrt3 = 1.0 / 3.0_f64.sqrt();
                let view_dir = Vec3(inv_sqrt3, -inv_sqrt3, inv_sqrt3);
                let inv_sqrt2 = 1.0 / 2.0_f64.sqrt();
                let right = Vec3(inv_sqrt2, inv_sqrt2, 0.0);
                let up = view_dir
                    .cross(right)
                    .normalized()
                    .unwrap_or(Vec3(0.0, 0.0, 1.0));
                (right, up, view_dir)
            }
        }
    }
}

/// A single projected 2D edge segment in view coordinates (mm).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct ProjectedEdge2D {
    pub start: Vec2,
    pub end: Vec2,
    pub visible: bool,
}

/// Complete 2D projection of a 3D mesh for one orthographic/isometric view.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ViewProjection {
    pub view: ProjectionView,
    pub label: String,
    pub edges: Vec<ProjectedEdge2D>,
    pub visible_count: usize,
    pub hidden_count: usize,
    pub bbox_min: Vec2,
    pub bbox_max: Vec2,
    pub width: f64,
    pub height: f64,
}

/// Configuration for SVG and DXF R12 2D technical drawing export.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DrawingOptions {
    pub title: String,
    pub views: Vec<ProjectionView>,
    pub include_hidden_lines: bool,
    pub crease_angle_deg: f64,
    pub include_dimensions: bool,
}

impl Default for DrawingOptions {
    fn default() -> Self {
        Self {
            title: "FREECAD-RS TECHNICAL DRAWING".to_string(),
            views: vec![
                ProjectionView::Top,
                ProjectionView::Front,
                ProjectionView::Right,
                ProjectionView::Isometric,
            ],
            include_hidden_lines: true,
            crease_angle_deg: 20.0,
            include_dimensions: true,
        }
    }
}

/// Validation report for exported SVG technical drawings.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SvgValidationReport {
    pub valid: bool,
    pub visible_lines: usize,
    pub hidden_lines: usize,
    pub dimension_lines: usize,
    pub text_elements: usize,
    pub views_found: Vec<String>,
    pub has_iso_a4_title_block: bool,
}

/// Validation report for exported AutoCAD DXF R12 technical drawings.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DxfValidationReport {
    pub valid: bool,
    pub acad_version: String,
    pub sections: Vec<String>,
    pub layers: Vec<String>,
    pub line_count: usize,
    pub visible_line_count: usize,
    pub hidden_line_count: usize,
    pub dimension_line_count: usize,
    pub text_count: usize,
    pub has_iso_a4_title_block: bool,
    pub bbox_min: [f64; 2],
    pub bbox_max: [f64; 2],
}

#[derive(Clone, Copy)]
struct ProjectedTri {
    verts: [usize; 3],
    a: Vec2,
    b: Vec2,
    c: Vec2,
    za: f64,
    zb: f64,
    zc: f64,
    det: f64,
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    max_z: f64,
}

impl ProjectedTri {
    fn shares_edge(&self, u: usize, v: usize) -> bool {
        let has_u = self.verts[0] == u || self.verts[1] == u || self.verts[2] == u;
        let has_v = self.verts[0] == v || self.verts[1] == v || self.verts[2] == v;
        has_u && has_v
    }
}

const DEPTH_EPS: f64 = 1e-4;
const GRID_RES: usize = 24;

struct TriGrid2D {
    min_x: f64,
    min_y: f64,
    inv_cell_x: f64,
    inv_cell_y: f64,
    cells: Vec<Vec<usize>>,
}

impl TriGrid2D {
    fn build(tris: &[ProjectedTri], min_x: f64, max_x: f64, min_y: f64, max_y: f64) -> Self {
        let span_x = (max_x - min_x).max(1e-6);
        let span_y = (max_y - min_y).max(1e-6);
        let inv_cell_x = (GRID_RES as f64) / span_x;
        let inv_cell_y = (GRID_RES as f64) / span_y;
        let mut cells = vec![Vec::new(); GRID_RES * GRID_RES];
        for (idx, t) in tris.iter().enumerate() {
            let ix0 = (((t.min_x - min_x) * inv_cell_x).floor() as isize)
                .clamp(0, (GRID_RES - 1) as isize) as usize;
            let ix1 = (((t.max_x - min_x) * inv_cell_x).floor() as isize)
                .clamp(0, (GRID_RES - 1) as isize) as usize;
            let iy0 = (((t.min_y - min_y) * inv_cell_y).floor() as isize)
                .clamp(0, (GRID_RES - 1) as isize) as usize;
            let iy1 = (((t.max_y - min_y) * inv_cell_y).floor() as isize)
                .clamp(0, (GRID_RES - 1) as isize) as usize;
            for iy in iy0..=iy1 {
                for ix in ix0..=ix1 {
                    if let Some(cell) = cells.get_mut(iy * GRID_RES + ix) {
                        cell.push(idx);
                    }
                }
            }
        }
        Self {
            min_x,
            min_y,
            inv_cell_x,
            inv_cell_y,
            cells,
        }
    }

    fn query_aabb(&self, aabb: [f64; 4], stamp: u32, visited: &mut [u32], out: &mut Vec<usize>) {
        let [q_min_x, q_max_x, q_min_y, q_max_y] = aabb;
        out.clear();
        let ix0 = (((q_min_x - self.min_x) * self.inv_cell_x).floor() as isize)
            .clamp(0, (GRID_RES - 1) as isize) as usize;
        let ix1 = (((q_max_x - self.min_x) * self.inv_cell_x).floor() as isize)
            .clamp(0, (GRID_RES - 1) as isize) as usize;
        let iy0 = (((q_min_y - self.min_y) * self.inv_cell_y).floor() as isize)
            .clamp(0, (GRID_RES - 1) as isize) as usize;
        let iy1 = (((q_max_y - self.min_y) * self.inv_cell_y).floor() as isize)
            .clamp(0, (GRID_RES - 1) as isize) as usize;
        for iy in iy0..=iy1 {
            for ix in ix0..=ix1 {
                if let Some(cell) = self.cells.get(iy * GRID_RES + ix) {
                    for &tri_idx in cell {
                        if let Some(slot) = visited.get_mut(tri_idx) {
                            if *slot != stamp {
                                *slot = stamp;
                                out.push(tri_idx);
                            }
                        }
                    }
                }
            }
        }
    }
}

/// Check if 2D point `p` lies strictly inside projected triangle and return its interpolated depth.
fn projected_tri_depth_strict(tri: &ProjectedTri, p: Vec2) -> Option<f64> {
    if p.0 < tri.min_x - 1e-9
        || p.0 > tri.max_x + 1e-9
        || p.1 < tri.min_y - 1e-9
        || p.1 > tri.max_y + 1e-9
    {
        return None;
    }
    let v0 = tri.b.sub(tri.a);
    let v1 = tri.c.sub(tri.a);
    let v2 = p.sub(tri.a);
    let u = v2.cross(v1) / tri.det;
    let v = v0.cross(v2) / tri.det;
    let w = 1.0 - u - v;
    let eps = 1e-6;
    if u > eps && v > eps && w > eps {
        Some(w * tri.za + u * tri.zb + v * tri.zc)
    } else {
        None
    }
}

/// Collect exact 2D segment-segment intersection parameter `t in (0, 1)` along `p0 -> p1`
/// against triangle edge `e0 -> e1`.
fn collect_edge_splits(p0: Vec2, p1: Vec2, e0: Vec2, e1: Vec2, splits: &mut Vec<f64>) {
    let r = p1.sub(p0);
    let s = e1.sub(e0);
    let denom = r.cross(s);
    let qp = e0.sub(p0);
    if denom.abs() > 1e-12 {
        let t = qp.cross(s) / denom;
        let u = qp.cross(r) / denom;
        if t > 1e-6 && t < 1.0 - 1e-6 && (-1e-6..=1.0 + 1e-6).contains(&u) {
            splits.push(t);
        }
    } else {
        // Collinear/parallel: split at endpoints of e0..e1 that lie on p0..p1
        let r_len_sq = r.norm_sq();
        if r_len_sq > 1e-14 {
            let perp = qp.cross(r).abs() / r_len_sq.sqrt();
            if perp < 1e-5 {
                for ep in [e0, e1] {
                    let t = ep.sub(p0).dot(r) / r_len_sq;
                    if t > 1e-6 && t < 1.0 - 1e-6 {
                        splits.push(t);
                    }
                }
            }
        }
    }
}

/// Determine whether a 2D sample `(sp, sz)` along a feature edge with unit perpendicular `perp`
/// is occluded by any candidate triangle in `candidates`.
fn is_point_occluded(
    sp: Vec2,
    sz: f64,
    perp: Vec2,
    proj_tris: &[ProjectedTri],
    candidates: &[usize],
) -> bool {
    let strictly_occluded = |pt: Vec2| -> bool {
        for &ti in candidates {
            let Some(tri) = proj_tris.get(ti) else {
                continue;
            };
            if tri.max_z <= sz + DEPTH_EPS {
                continue;
            }
            if let Some(tz) = projected_tri_depth_strict(tri, pt) {
                if tz > sz + DEPTH_EPS {
                    return true;
                }
            }
        }
        false
    };

    if strictly_occluded(sp) {
        return true;
    }

    // Handle hidden segments running right along an internal shared diagonal of two front triangles:
    // if BOTH sides of a tiny perpendicular nudge are strictly occluded, the edge lies inside
    // the front surface and is genuinely hidden.
    let delta = 1e-4;
    let p_plus = Vec2(sp.0 + perp.0 * delta, sp.1 + perp.1 * delta);
    let p_minus = Vec2(sp.0 - perp.0 * delta, sp.1 - perp.1 * delta);
    strictly_occluded(p_plus) && strictly_occluded(p_minus)
}

/// Subtract any 2D collinear overlapping portions covered by visible segments from a hidden segment.
fn trim_hidden_against_visible(
    start: Vec2,
    end: Vec2,
    visible_edges: &[ProjectedEdge2D],
) -> Vec<(Vec2, Vec2)> {
    let d = end.sub(start);
    let len = d.norm();
    if len < 1e-5 {
        return Vec::new();
    }
    let dir = Vec2(d.0 / len, d.1 / len);
    let mut covered: Vec<(f64, f64)> = Vec::new();
    let tol_perp = 1e-3;

    for ve in visible_edges {
        let va = ve.start.sub(start);
        let vb = ve.end.sub(start);
        if va.cross(dir).abs() > tol_perp || vb.cross(dir).abs() > tol_perp {
            continue;
        }
        let t0 = (va.dot(dir) / len).clamp(0.0, 1.0);
        let t1 = (vb.dot(dir) / len).clamp(0.0, 1.0);
        let lo = t0.min(t1);
        let hi = t0.max(t1);
        if hi - lo > 1e-5 {
            covered.push((lo, hi));
        }
    }

    if covered.is_empty() {
        return vec![(start, end)];
    }

    covered.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| a.1.total_cmp(&b.1)));
    let mut merged: Vec<(f64, f64)> = Vec::new();
    for (lo, hi) in covered {
        if let Some(last) = merged.last_mut() {
            if lo <= last.1 + 1e-5 {
                last.1 = last.1.max(hi);
                continue;
            }
        }
        merged.push((lo, hi));
    }

    let mut out = Vec::new();
    let mut cursor = 0.0_f64;
    for (lo, hi) in merged {
        if lo > cursor + 1e-4 {
            let p0 = Vec2(start.0 + d.0 * cursor, start.1 + d.1 * cursor);
            let p1 = Vec2(start.0 + d.0 * lo, start.1 + d.1 * lo);
            if p1.sub(p0).norm() > 1e-4 {
                out.push((p0, p1));
            }
        }
        cursor = cursor.max(hi);
    }
    if 1.0 > cursor + 1e-4 {
        let p0 = Vec2(start.0 + d.0 * cursor, start.1 + d.1 * cursor);
        if end.sub(p0).norm() > 1e-4 {
            out.push((p0, end));
        }
    }
    out
}

/// Project a 3D `TriangleMesh` onto a single orthographic or isometric view using exact
/// segment-splitting ray/triangle Hidden-Line Removal (HLR), classifying every visible
/// silhouette/crease edge and occluded hidden edge deterministically.
pub fn project_mesh_view(
    mesh: &TriangleMesh,
    view: ProjectionView,
    crease_angle_deg: f64,
    include_hidden: bool,
) -> CadResult<ViewProjection> {
    if mesh.vertices.is_empty() || mesh.triangles.is_empty() {
        return Err(CadError::InvalidGeometry(
            "cannot project empty mesh to 2D drawing".to_string(),
        ));
    }
    if !crease_angle_deg.is_finite() || !(0.0..=180.0).contains(&crease_angle_deg) {
        return Err(CadError::InvalidParameter {
            name: "crease_angle_deg".to_string(),
            reason: "must be finite in [0, 180]".to_string(),
        });
    }

    let (right, up, view_dir) = view.basis();
    let cos_crease = crease_angle_deg.to_radians().cos();
    let project_pt = |p: Vec3| -> (Vec2, f64) { (Vec2(p.dot(right), p.dot(up)), p.dot(view_dir)) };

    // Map undirected edge -> adjacent triangle normals
    let mut edge_faces: BTreeMap<(usize, usize), Vec<Vec3>> = BTreeMap::new();
    let mut proj_tris: Vec<ProjectedTri> = Vec::with_capacity(mesh.triangles.len());

    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;

    for v in &mesh.vertices {
        let (p2, _) = project_pt(*v);
        if p2.is_finite() {
            min_x = min_x.min(p2.0);
            min_y = min_y.min(p2.1);
            max_x = max_x.max(p2.0);
            max_y = max_y.max(p2.1);
        }
    }

    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            continue;
        };
        let Some(normal) = b.sub(a).cross(c.sub(a)).normalized() else {
            continue;
        };
        for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
            if u != v {
                edge_faces
                    .entry((u.min(v), u.max(v)))
                    .or_default()
                    .push(normal);
            }
        }
        let (pa, za) = project_pt(a);
        let (pb, zb) = project_pt(b);
        let (pc, zc) = project_pt(c);
        let det = pb.sub(pa).cross(pc.sub(pa));
        if det.abs() < 1e-12 {
            // Edge-on triangle has zero 2D area and cannot occlude anything
            continue;
        }
        proj_tris.push(ProjectedTri {
            verts: [i0, i1, i2],
            a: pa,
            b: pb,
            c: pc,
            za,
            zb,
            zc,
            det,
            min_x: pa.0.min(pb.0).min(pc.0),
            max_x: pa.0.max(pb.0).max(pc.0),
            min_y: pa.1.min(pb.1).min(pc.1),
            max_y: pa.1.max(pb.1).max(pc.1),
            max_z: za.max(zb).max(zc),
        });
    }

    if !min_x.is_finite() {
        return Err(CadError::InvalidGeometry(
            "mesh contains no finite projected coordinates".to_string(),
        ));
    }

    let grid = TriGrid2D::build(&proj_tris, min_x, max_x, min_y, max_y);
    let mut visited = vec![0u32; proj_tris.len()];
    let mut stamp = 0u32;
    let mut raw_candidates: Vec<usize> = Vec::new();
    let mut active_candidates: Vec<usize> = Vec::new();
    let mut splits: Vec<f64> = Vec::new();

    // Quantized deterministic deduplication maps for visible and hidden segments
    type QuantKey = ((i64, i64), (i64, i64));
    let quant =
        |p: Vec2| -> (i64, i64) { ((p.0 * 1e4).round() as i64, (p.1 * 1e4).round() as i64) };
    let mut visible_map: BTreeMap<QuantKey, ProjectedEdge2D> = BTreeMap::new();
    let mut raw_hidden: Vec<(Vec2, Vec2)> = Vec::new();

    for ((u, v), normals) in edge_faces {
        let is_feature = match normals.as_slice() {
            [_] => true, // boundary edge
            [n0, n1] => {
                let d0 = n0.dot(view_dir);
                let d1 = n1.dot(view_dir);
                let is_silhouette = (d0 > 1e-7 && d1 <= 1e-7) || (d1 > 1e-7 && d0 <= 1e-7);
                let is_crease = n0.dot(*n1) < cos_crease;
                is_silhouette || is_crease
            }
            _ => true, // non-manifold edge
        };
        if !is_feature {
            continue;
        }

        let (Some(&p0), Some(&p1)) = (mesh.vertices.get(u), mesh.vertices.get(v)) else {
            continue;
        };
        let (q0, z0) = project_pt(p0);
        let (q1, z1) = project_pt(p1);
        let seg_vec = q1.sub(q0);
        let seg_len = seg_vec.norm();
        if seg_len < 1e-5 {
            continue;
        }
        let perp = Vec2(-seg_vec.1 / seg_len, seg_vec.0 / seg_len);

        let e_min_x = q0.0.min(q1.0);
        let e_max_x = q0.0.max(q1.0);
        let e_min_y = q0.1.min(q1.1);
        let e_max_y = q0.1.max(q1.1);
        let e_min_z = z0.min(z1);

        stamp = stamp.wrapping_add(1);
        if stamp == 0 {
            visited.fill(0);
            stamp = 1;
        }
        grid.query_aabb(
            [e_min_x, e_max_x, e_min_y, e_max_y],
            stamp,
            &mut visited,
            &mut raw_candidates,
        );

        active_candidates.clear();
        splits.clear();
        splits.push(0.0);
        splits.push(1.0);

        for &ti in &raw_candidates {
            let Some(tri) = proj_tris.get(ti) else {
                continue;
            };
            if tri.max_z <= e_min_z + DEPTH_EPS {
                continue;
            }
            if tri.max_x < e_min_x - 1e-6
                || tri.min_x > e_max_x + 1e-6
                || tri.max_y < e_min_y - 1e-6
                || tri.min_y > e_max_y + 1e-6
            {
                continue;
            }
            if tri.shares_edge(u, v) {
                continue;
            }
            active_candidates.push(ti);
            collect_edge_splits(q0, q1, tri.a, tri.b, &mut splits);
            collect_edge_splits(q0, q1, tri.b, tri.c, &mut splits);
            collect_edge_splits(q0, q1, tri.c, tri.a, &mut splits);
        }

        splits.sort_by(f64::total_cmp);
        let mut uniq_splits: Vec<f64> = Vec::with_capacity(splits.len());
        for t in &splits {
            if uniq_splits
                .last()
                .map(|prev| (*t - *prev) > 1e-5)
                .unwrap_or(true)
            {
                uniq_splits.push(*t);
            }
        }
        if uniq_splits.len() < 2 {
            continue;
        }

        // Evaluate exact occlusion per atomic interval and merge adjacent identical intervals
        let mut runs: Vec<(f64, f64, bool)> = Vec::new();
        for pair in uniq_splits.windows(2) {
            let (Some(&ta), Some(&tb)) = (pair.first(), pair.get(1)) else {
                continue;
            };
            if tb - ta < 1e-5 {
                continue;
            }
            let tm = 0.5 * (ta + tb);
            let sp = Vec2(q0.0 + seg_vec.0 * tm, q0.1 + seg_vec.1 * tm);
            let sz = z0 + (z1 - z0) * tm;
            let visible = !is_point_occluded(sp, sz, perp, &proj_tris, &active_candidates);
            if let Some(last) = runs.last_mut() {
                if last.2 == visible {
                    last.1 = tb;
                    continue;
                }
            }
            runs.push((ta, tb, visible));
        }

        for (ta, tb, visible) in runs {
            let sa = Vec2(q0.0 + seg_vec.0 * ta, q0.1 + seg_vec.1 * ta);
            let sb = Vec2(q0.0 + seg_vec.0 * tb, q0.1 + seg_vec.1 * tb);
            if sb.sub(sa).norm() < 1e-4 {
                continue;
            }
            if visible {
                let k0 = quant(sa);
                let k1 = quant(sb);
                let (key, edge) = if k0 <= k1 {
                    (
                        (k0, k1),
                        ProjectedEdge2D {
                            start: sa,
                            end: sb,
                            visible: true,
                        },
                    )
                } else {
                    (
                        (k1, k0),
                        ProjectedEdge2D {
                            start: sb,
                            end: sa,
                            visible: true,
                        },
                    )
                };
                visible_map.entry(key).or_insert(edge);
            } else if include_hidden {
                raw_hidden.push((sa, sb));
            }
        }
    }

    let visible_edges: Vec<ProjectedEdge2D> = visible_map.into_values().collect();
    let mut hidden_map: BTreeMap<QuantKey, ProjectedEdge2D> = BTreeMap::new();
    if include_hidden {
        for (ha, hb) in raw_hidden {
            for (ta, tb) in trim_hidden_against_visible(ha, hb, &visible_edges) {
                let k0 = quant(ta);
                let k1 = quant(tb);
                let (key, edge) = if k0 <= k1 {
                    (
                        (k0, k1),
                        ProjectedEdge2D {
                            start: ta,
                            end: tb,
                            visible: false,
                        },
                    )
                } else {
                    (
                        (k1, k0),
                        ProjectedEdge2D {
                            start: tb,
                            end: ta,
                            visible: false,
                        },
                    )
                };
                hidden_map.entry(key).or_insert(edge);
            }
        }
    }

    let visible_count = visible_edges.len();
    let hidden_edges: Vec<ProjectedEdge2D> = hidden_map.into_values().collect();
    let hidden_count = hidden_edges.len();

    let mut edges = Vec::with_capacity(visible_count + hidden_count);
    edges.extend(visible_edges);
    edges.extend(hidden_edges);

    Ok(ViewProjection {
        view,
        label: view.label().to_string(),
        edges,
        visible_count,
        hidden_count,
        bbox_min: Vec2(min_x, min_y),
        bbox_max: Vec2(max_x, max_y),
        width: (max_x - min_x).max(0.0),
        height: (max_y - min_y).max(0.0),
    })
}

/// Project a mesh across all views specified in `DrawingOptions`.
pub fn project_mesh_views(
    mesh: &TriangleMesh,
    options: &DrawingOptions,
) -> CadResult<Vec<ViewProjection>> {
    if options.views.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "views".to_string(),
            reason: "at least one projection view is required".to_string(),
        });
    }
    let mut projections = Vec::with_capacity(options.views.len());
    for &view in &options.views {
        projections.push(project_mesh_view(
            mesh,
            view,
            options.crease_angle_deg,
            options.include_hidden_lines,
        )?);
    }
    Ok(projections)
}

fn escape_xml(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}

/// Export multi-view 2D orthographic/isometric technical drawing as standalone ISO A4 SVG
/// with true visible/hidden HLR edges, overall mm dimensions, and ISO A4 title block.
pub fn export_drawing_svg(mesh: &TriangleMesh, options: &DrawingOptions) -> CadResult<String> {
    let projections = project_mesh_views(mesh, options)?;
    let metrics = analyze_mesh(mesh);

    // ISO A4 Landscape aspect ratio (297 x 210 mm scaled x3 -> 891 x 630 px)
    let svg_w = 891.0_f64;
    let svg_h = 630.0_f64;
    let margin = 20.0_f64;
    let title_h = 64.0_f64;
    let cols = if projections.len() == 1 { 1 } else { 2 };
    let rows = projections.len().div_ceil(cols);
    let inner_w = svg_w - 2.0 * margin;
    let inner_h = svg_h - 2.0 * margin - title_h;
    let cell_w = inner_w / (cols as f64);
    let cell_h = inner_h / (rows as f64);

    // Unified scale across all views so proportions match across Top/Front/Right/Iso
    let max_span = projections
        .iter()
        .map(|p| p.width.max(p.height))
        .fold(1.0_f64, f64::max);
    let usable_w = (cell_w - 92.0).max(40.0);
    let usable_h = (cell_h - 86.0).max(40.0);
    let scale = (usable_w.min(usable_h)) / max_span;

    let mut out = String::with_capacity(8192);
    out.push_str(&format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{svg_w:.1}\" height=\"{svg_h:.1}\" viewBox=\"0 0 {svg_w:.1} {svg_h:.1}\">\n"
    ));
    out.push_str("  <style>\n");
    out.push_str("    .bg { fill: #ffffff; }\n");
    out.push_str("    .border { fill: none; stroke: #000000; stroke-width: 1.5; }\n");
    out.push_str("    .cell { fill: #fcfcfc; stroke: #d0d0d0; stroke-width: 0.7; }\n");
    out.push_str("    .visible { stroke: #000000; stroke-width: 1.4; stroke-linecap: round; }\n");
    out.push_str("    .hidden { stroke: #555555; stroke-width: 0.9; stroke-dasharray: 5 3; stroke-linecap: round; }\n");
    out.push_str("    .dim { stroke: #0055aa; stroke-width: 0.8; }\n");
    out.push_str("    .ext { stroke: #0055aa; stroke-width: 0.6; stroke-opacity: 0.75; }\n");
    out.push_str("    .label { font-family: monospace; font-size: 11px; fill: #000000; }\n");
    out.push_str("    .titlebold { font-family: monospace; font-size: 12px; font-weight: bold; fill: #000000; }\n");
    out.push_str("    .dimtext { font-family: monospace; font-size: 10px; fill: #0055aa; }\n");
    out.push_str("  </style>\n");
    out.push_str(&format!(
        "  <rect class=\"bg\" x=\"0\" y=\"0\" width=\"{svg_w:.1}\" height=\"{svg_h:.1}\"/>\n"
    ));
    out.push_str(&format!(
        "  <rect class=\"border\" x=\"{margin:.1}\" y=\"{margin:.1}\" width=\"{inner_w:.1}\" height=\"{:.1}\"/>\n",
        svg_h - 2.0 * margin
    ));

    for (idx, proj) in projections.iter().enumerate() {
        let col = idx % cols;
        let row = idx / cols;
        let cx = margin + (col as f64) * cell_w;
        let cy = margin + (row as f64) * cell_h;

        out.push_str(&format!(
            "  <g data-view=\"{}\">\n",
            escape_xml(&proj.label)
        ));
        out.push_str(&format!(
            "    <rect class=\"cell\" x=\"{cx:.1}\" y=\"{cy:.1}\" width=\"{cell_w:.1}\" height=\"{cell_h:.1}\"/>\n"
        ));
        out.push_str(&format!(
            "    <text class=\"label\" x=\"{:.1}\" y=\"{:.1}\">{}</text>\n",
            cx + 10.0,
            cy + 16.0,
            escape_xml(&proj.label)
        ));

        let mid_x = 0.5 * (proj.bbox_min.0 + proj.bbox_max.0);
        let mid_y = 0.5 * (proj.bbox_min.1 + proj.bbox_max.1);
        let center_sx = cx + cell_w * 0.46;
        let center_sy = cy + cell_h * 0.48 + 4.0;

        let map_pt = |p: Vec2| -> (f64, f64) {
            (
                center_sx + (p.0 - mid_x) * scale,
                center_sy - (p.1 - mid_y) * scale,
            )
        };

        // Emit hidden dashed edges first, then visible solid black edges on top
        for e in proj.edges.iter().filter(|e| !e.visible) {
            let (x1, y1) = map_pt(e.start);
            let (x2, y2) = map_pt(e.end);
            out.push_str(&format!(
                "    <line class=\"hidden\" x1=\"{x1:.2}\" y1=\"{y1:.2}\" x2=\"{x2:.2}\" y2=\"{y2:.2}\"/>\n"
            ));
        }
        for e in proj.edges.iter().filter(|e| e.visible) {
            let (x1, y1) = map_pt(e.start);
            let (x2, y2) = map_pt(e.end);
            out.push_str(&format!(
                "    <line class=\"visible\" x1=\"{x1:.2}\" y1=\"{y1:.2}\" x2=\"{x2:.2}\" y2=\"{y2:.2}\"/>\n"
            ));
        }

        if options.include_dimensions {
            let (lx, by) = map_pt(Vec2(proj.bbox_min.0, proj.bbox_min.1));
            let (rx, ty) = map_pt(Vec2(proj.bbox_max.0, proj.bbox_max.1));
            // Horizontal overall dimension with extension lines
            let dim_y = by + 16.0;
            out.push_str(&format!(
                "    <line class=\"ext\" x1=\"{lx:.2}\" y1=\"{:.2}\" x2=\"{lx:.2}\" y2=\"{:.2}\"/>\n",
                by + 3.0,
                dim_y + 4.0
            ));
            out.push_str(&format!(
                "    <line class=\"ext\" x1=\"{rx:.2}\" y1=\"{:.2}\" x2=\"{rx:.2}\" y2=\"{:.2}\"/>\n",
                by + 3.0,
                dim_y + 4.0
            ));
            out.push_str(&format!(
                "    <line class=\"dim\" x1=\"{lx:.2}\" y1=\"{dim_y:.2}\" x2=\"{rx:.2}\" y2=\"{dim_y:.2}\"/>\n"
            ));
            out.push_str(&format!(
                "    <text class=\"dimtext\" x=\"{:.2}\" y=\"{:.2}\" text-anchor=\"middle\">{:.2} mm</text>\n",
                0.5 * (lx + rx),
                dim_y + 12.0,
                proj.width
            ));
            // Vertical overall dimension with extension lines
            let dim_x = rx + 16.0;
            out.push_str(&format!(
                "    <line class=\"ext\" x1=\"{:.2}\" y1=\"{ty:.2}\" x2=\"{:.2}\" y2=\"{ty:.2}\"/>\n",
                rx + 3.0,
                dim_x + 4.0
            ));
            out.push_str(&format!(
                "    <line class=\"ext\" x1=\"{:.2}\" y1=\"{by:.2}\" x2=\"{:.2}\" y2=\"{by:.2}\"/>\n",
                rx + 3.0,
                dim_x + 4.0
            ));
            out.push_str(&format!(
                "    <line class=\"dim\" x1=\"{dim_x:.2}\" y1=\"{ty:.2}\" x2=\"{dim_x:.2}\" y2=\"{by:.2}\"/>\n"
            ));
            out.push_str(&format!(
                "    <text class=\"dimtext\" x=\"{:.2}\" y=\"{:.2}\">{:.2} mm</text>\n",
                dim_x + 5.0,
                0.5 * (ty + by) + 3.0,
                proj.height
            ));
        }

        out.push_str("  </g>\n");
    }

    // ISO A4 Engineering Title Block
    let tb_y = margin + inner_h;
    let dx = metrics.bbox_max[0] - metrics.bbox_min[0];
    let dy = metrics.bbox_max[1] - metrics.bbox_min[1];
    let dz = metrics.bbox_max[2] - metrics.bbox_min[2];
    let split_x1 = margin + inner_w * 0.45;
    let split_x2 = margin + inner_w * 0.78;
    let mid_tb_y = tb_y + title_h * 0.5;

    out.push_str("  <g data-titleblock=\"ISO-A4\">\n");
    out.push_str(&format!(
        "    <rect class=\"border\" x=\"{margin:.1}\" y=\"{tb_y:.1}\" width=\"{inner_w:.1}\" height=\"{title_h:.1}\"/>\n"
    ));
    out.push_str(&format!(
        "    <line class=\"border\" x1=\"{split_x1:.1}\" y1=\"{tb_y:.1}\" x2=\"{split_x1:.1}\" y2=\"{:.1}\"/>\n",
        tb_y + title_h
    ));
    out.push_str(&format!(
        "    <line class=\"border\" x1=\"{split_x2:.1}\" y1=\"{tb_y:.1}\" x2=\"{split_x2:.1}\" y2=\"{:.1}\"/>\n",
        tb_y + title_h
    ));
    out.push_str(&format!(
        "    <line class=\"border\" x1=\"{margin:.1}\" y1=\"{mid_tb_y:.1}\" x2=\"{:.1}\" y2=\"{mid_tb_y:.1}\"/>\n",
        margin + inner_w
    ));
    out.push_str(&format!(
        "    <text class=\"titlebold\" x=\"{:.1}\" y=\"{:.1}\">TITLE: {}</text>\n",
        margin + 10.0,
        tb_y + 21.0,
        escape_xml(&options.title)
    ));
    out.push_str(&format!(
        "    <text class=\"label\" x=\"{:.1}\" y=\"{:.1}\">ENVELOPE: {:.2} x {:.2} x {:.2} mm</text>\n",
        margin + 10.0,
        mid_tb_y + 21.0,
        dx,
        dy,
        dz
    ));
    out.push_str(&format!(
        "    <text class=\"label\" x=\"{:.1}\" y=\"{:.1}\">VOLUME: {:.2} mm^3 | AREA: {:.2} mm^2</text>\n",
        split_x1 + 10.0,
        tb_y + 21.0,
        metrics.volume,
        metrics.surface_area
    ));
    out.push_str(&format!(
        "    <text class=\"label\" x=\"{:.1}\" y=\"{:.1}\">SCALE: {:.3}:1 | UNITS: mm | HLR: EXACT</text>\n",
        split_x1 + 10.0,
        mid_tb_y + 21.0,
        scale
    ));
    out.push_str(&format!(
        "    <text class=\"titlebold\" x=\"{:.1}\" y=\"{:.1}\">SHEET: ISO A4 (297x210)</text>\n",
        split_x2 + 10.0,
        tb_y + 21.0
    ));
    out.push_str(&format!(
        "    <text class=\"label\" x=\"{:.1}\" y=\"{:.1}\">FREECAD-RS | 1/1</text>\n",
        split_x2 + 10.0,
        mid_tb_y + 21.0
    ));
    out.push_str("  </g>\n");
    out.push_str("</svg>\n");
    Ok(out)
}

/// Export multi-view 2D orthographic/isometric technical drawing as AutoCAD DXF R12 (`AC1009`)
/// with `VISIBLE` (CONTINUOUS), `HIDDEN` (DASHED), `DIMENSIONS`, `BORDER`, and `TITLE` layers
/// plus an ISO A4 title block.
pub fn export_drawing_dxf(mesh: &TriangleMesh, options: &DrawingOptions) -> CadResult<String> {
    let projections = project_mesh_views(mesh, options)?;
    let metrics = analyze_mesh(mesh);

    let max_w = projections.iter().map(|p| p.width).fold(10.0_f64, f64::max);
    let max_h = projections
        .iter()
        .map(|p| p.height)
        .fold(10.0_f64, f64::max);
    let pad = max_w.max(max_h) * 0.45 + 12.0;
    let step_x = max_w + pad;
    let step_y = max_h + pad;
    let cols = if projections.len() == 1 { 1 } else { 2 };
    let rows = projections.len().div_ceil(cols);

    struct DxfLine {
        layer: &'static str,
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
    }
    struct DxfText {
        layer: &'static str,
        x: f64,
        y: f64,
        height: f64,
        text: String,
    }

    let mut lines: Vec<DxfLine> = Vec::new();
    let mut texts: Vec<DxfText> = Vec::new();
    let mut ext_min = [f64::INFINITY; 2];
    let mut ext_max = [f64::NEG_INFINITY; 2];

    let mut push_line = |layer: &'static str, x1: f64, y1: f64, x2: f64, y2: f64| {
        ext_min[0] = ext_min[0].min(x1).min(x2);
        ext_min[1] = ext_min[1].min(y1).min(y2);
        ext_max[0] = ext_max[0].max(x1).max(x2);
        ext_max[1] = ext_max[1].max(y1).max(y2);
        lines.push(DxfLine {
            layer,
            x1,
            y1,
            x2,
            y2,
        });
    };

    let text_h = (max_w.max(max_h) * 0.055).clamp(1.5, 10.0);

    for (idx, proj) in projections.iter().enumerate() {
        let col = idx % cols;
        let row = idx / cols;
        let vx0 = (col as f64) * step_x;
        let vy0 = -((row as f64) * step_y);
        let ox = vx0 - proj.bbox_min.0;
        let oy = vy0 - proj.bbox_min.1;

        for e in &proj.edges {
            push_line(
                if e.visible { "VISIBLE" } else { "HIDDEN" },
                e.start.0 + ox,
                e.start.1 + oy,
                e.end.0 + ox,
                e.end.1 + oy,
            );
        }

        texts.push(DxfText {
            layer: "TITLE",
            x: vx0,
            y: vy0 + proj.height + text_h * 1.3,
            height: text_h,
            text: proj.label.clone(),
        });

        if options.include_dimensions {
            // Horizontal overall width dimension
            let dim_y = vy0 - text_h * 1.8;
            let vx1 = vx0 + proj.width;
            push_line(
                "DIMENSIONS",
                vx0,
                vy0 - text_h * 0.3,
                vx0,
                dim_y - text_h * 0.4,
            );
            push_line(
                "DIMENSIONS",
                vx1,
                vy0 - text_h * 0.3,
                vx1,
                dim_y - text_h * 0.4,
            );
            push_line("DIMENSIONS", vx0, dim_y, vx1, dim_y);
            texts.push(DxfText {
                layer: "DIMENSIONS",
                x: vx0 + proj.width * 0.35,
                y: dim_y - text_h * 1.2,
                height: text_h * 0.85,
                text: format!("{:.2} mm", proj.width),
            });

            // Vertical overall height dimension
            let dim_x = vx1 + text_h * 1.8;
            let vy1 = vy0 + proj.height;
            push_line(
                "DIMENSIONS",
                vx1 + text_h * 0.3,
                vy0,
                dim_x + text_h * 0.4,
                vy0,
            );
            push_line(
                "DIMENSIONS",
                vx1 + text_h * 0.3,
                vy1,
                dim_x + text_h * 0.4,
                vy1,
            );
            push_line("DIMENSIONS", dim_x, vy0, dim_x, vy1);
            texts.push(DxfText {
                layer: "DIMENSIONS",
                x: dim_x + text_h * 0.5,
                y: vy0 + proj.height * 0.45,
                height: text_h * 0.85,
                text: format!("{:.2} mm", proj.height),
            });
        }
    }

    // ISO A4 Drawing Frame & Title Block
    let frame_x0 = -pad * 0.35;
    let frame_x1 = (cols as f64) * step_x + pad * 0.1;
    let frame_y_top = max_h + text_h * 3.5;
    let tb_h = text_h * 4.5;
    let tb_y_top = -(((rows.saturating_sub(1)) as f64) * step_y) - text_h * 4.0;
    let tb_y_bot = tb_y_top - tb_h;

    push_line("BORDER", frame_x0, tb_y_bot, frame_x1, tb_y_bot);
    push_line("BORDER", frame_x1, tb_y_bot, frame_x1, frame_y_top);
    push_line("BORDER", frame_x1, frame_y_top, frame_x0, frame_y_top);
    push_line("BORDER", frame_x0, frame_y_top, frame_x0, tb_y_bot);
    push_line("BORDER", frame_x0, tb_y_top, frame_x1, tb_y_top);

    let dx = metrics.bbox_max[0] - metrics.bbox_min[0];
    let dy = metrics.bbox_max[1] - metrics.bbox_min[1];
    let dz = metrics.bbox_max[2] - metrics.bbox_min[2];
    texts.push(DxfText {
        layer: "TITLE",
        x: frame_x0 + text_h,
        y: tb_y_top - text_h * 1.6,
        height: text_h,
        text: format!("TITLE: {} | SHEET: ISO A4 (297x210 mm)", options.title),
    });
    texts.push(DxfText {
        layer: "TITLE",
        x: frame_x0 + text_h,
        y: tb_y_bot + text_h * 0.8,
        height: text_h * 0.85,
        text: format!(
            "ENVELOPE: {:.2}x{:.2}x{:.2} mm | VOL: {:.2} mm^3 | AREA: {:.2} mm^2 | UNITS: mm",
            dx, dy, dz, metrics.volume, metrics.surface_area
        ),
    });

    if !ext_min[0].is_finite() {
        ext_min = [0.0, 0.0];
        ext_max = [0.0, 0.0];
    }

    let mut out = String::with_capacity(lines.len() * 96 + 1536);
    // HEADER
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

    // TABLES (LTYPE + LAYER definitions)
    out.push_str("0\nSECTION\n2\nTABLES\n");
    out.push_str("0\nTABLE\n2\nLTYPE\n70\n2\n");
    out.push_str("0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid line\n72\n65\n73\n0\n40\n0.0\n");
    out.push_str(
        "0\nLTYPE\n2\nDASHED\n70\n0\n3\nDashed hidden line\n72\n65\n73\n2\n40\n4.5\n49\n3.0\n49\n-1.5\n",
    );
    out.push_str("0\nENDTAB\n");
    out.push_str("0\nTABLE\n2\nLAYER\n70\n5\n");
    for (name, color, ltype) in [
        ("VISIBLE", 7, "CONTINUOUS"),
        ("HIDDEN", 8, "DASHED"),
        ("DIMENSIONS", 5, "CONTINUOUS"),
        ("TITLE", 7, "CONTINUOUS"),
        ("BORDER", 7, "CONTINUOUS"),
    ] {
        out.push_str(&format!(
            "0\nLAYER\n2\n{name}\n70\n0\n62\n{color}\n6\n{ltype}\n"
        ));
    }
    out.push_str("0\nENDTAB\n0\nENDSEC\n");

    // ENTITIES
    out.push_str("0\nSECTION\n2\nENTITIES\n");
    for l in &lines {
        out.push_str(&format!(
            "0\nLINE\n8\n{}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0\n",
            l.layer, l.x1, l.y1, l.x2, l.y2
        ));
    }
    for t in &texts {
        out.push_str(&format!(
            "0\nTEXT\n8\n{}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n{:.4}\n1\n{}\n",
            t.layer,
            t.x,
            t.y,
            t.height,
            t.text.replace(['\r', '\n'], " ")
        ));
    }
    out.push_str("0\nENDSEC\n0\nEOF\n");
    Ok(out)
}

/// Structurally validate an exported SVG technical drawing.
pub fn validate_svg_drawing(svg: &str) -> CadResult<SvgValidationReport> {
    let has_open = svg.contains("<svg ") && svg.contains("http://www.w3.org/2000/svg");
    let has_close = svg.contains("</svg>");
    let visible_lines = svg.matches("class=\"visible\"").count();
    let hidden_lines = svg.matches("class=\"hidden\"").count();
    let dimension_lines = svg.matches("class=\"dim\"").count();
    let text_elements = svg.matches("<text ").count();
    let has_iso_a4_title_block =
        svg.contains("data-titleblock=\"ISO-A4\"") && svg.contains("ISO A4");

    let mut views_found = Vec::new();
    let mut rest = svg;
    while let Some(pos) = rest.find("data-view=\"") {
        let after = rest.get(pos + 11..).unwrap_or("");
        if let Some(end) = after.find('"') {
            if let Some(name) = after.get(..end) {
                views_found.push(name.to_string());
            }
            rest = after.get(end + 1..).unwrap_or("");
        } else {
            break;
        }
    }

    let valid = has_open && has_close && visible_lines > 0 && !views_found.is_empty();
    Ok(SvgValidationReport {
        valid,
        visible_lines,
        hidden_lines,
        dimension_lines,
        text_elements,
        views_found,
        has_iso_a4_title_block,
    })
}

/// Structurally parse and validate an AutoCAD DXF R12 (`AC1009`) file.
pub fn validate_dxf_r12(dxf: &str) -> CadResult<DxfValidationReport> {
    let raw_lines: Vec<&str> = dxf.lines().map(|l| l.trim()).collect();
    if raw_lines.len() < 4 || !raw_lines.len().is_multiple_of(2) {
        return Err(CadError::IoError(
            "DXF file must contain even number of group-code/value line pairs".to_string(),
        ));
    }

    let mut acad_version = String::new();
    let mut sections: Vec<String> = Vec::new();
    let mut layers: Vec<String> = Vec::new();
    let mut line_count = 0usize;
    let mut visible_line_count = 0usize;
    let mut hidden_line_count = 0usize;
    let mut dimension_line_count = 0usize;
    let mut text_count = 0usize;
    let mut has_iso_a4_title_block = false;
    let mut bbox_min = [f64::INFINITY; 2];
    let mut bbox_max = [f64::NEG_INFINITY; 2];
    let mut saw_eof = false;
    let mut in_section = false;
    let mut current_section = String::new();
    let mut in_entity = String::new();
    let mut expect_acadver = false;

    let mut idx = 0usize;
    while idx + 1 < raw_lines.len() {
        let code_str = raw_lines.get(idx).copied().unwrap_or("");
        let val = raw_lines.get(idx + 1).copied().unwrap_or("");
        let code: i32 = code_str.parse().map_err(|_| {
            CadError::IoError(format!(
                "invalid DXF group code `{code_str}` at line {}",
                idx + 1
            ))
        })?;
        idx += 2;

        if expect_acadver && code == 1 {
            acad_version = val.to_string();
            expect_acadver = false;
            continue;
        }

        match code {
            0 => {
                in_entity.clear();
                match val {
                    "SECTION" => in_section = true,
                    "ENDSEC" => {
                        in_section = false;
                        current_section.clear();
                    }
                    "EOF" => saw_eof = true,
                    "LAYER" => in_entity = "LAYER".to_string(),
                    "LINE" => {
                        in_entity = "LINE".to_string();
                        line_count += 1;
                    }
                    "TEXT" => {
                        in_entity = "TEXT".to_string();
                        text_count += 1;
                    }
                    _ => {}
                }
            }
            1 if in_entity == "TEXT" => {
                if val.contains("ISO A4") {
                    has_iso_a4_title_block = true;
                }
            }
            2 => {
                if in_section && current_section.is_empty() {
                    current_section = val.to_string();
                    sections.push(val.to_string());
                } else if in_entity == "LAYER" {
                    layers.push(val.to_string());
                }
            }
            9 if val == "$ACADVER" => {
                expect_acadver = true;
            }
            8 if in_entity == "LINE" => match val {
                "VISIBLE" => visible_line_count += 1,
                "HIDDEN" => hidden_line_count += 1,
                "DIMENSIONS" => dimension_line_count += 1,
                _ => {}
            },
            10 | 11 if in_entity == "LINE" => {
                if let Ok(x) = val.parse::<f64>() {
                    if x.is_finite() {
                        bbox_min[0] = bbox_min[0].min(x);
                        bbox_max[0] = bbox_max[0].max(x);
                    }
                }
            }
            20 | 21 if in_entity == "LINE" => {
                if let Ok(y) = val.parse::<f64>() {
                    if y.is_finite() {
                        bbox_min[1] = bbox_min[1].min(y);
                        bbox_max[1] = bbox_max[1].max(y);
                    }
                }
            }
            _ => {}
        }
    }

    if !bbox_min[0].is_finite() {
        bbox_min = [0.0, 0.0];
        bbox_max = [0.0, 0.0];
    }

    let valid = saw_eof
        && !in_section
        && acad_version == "AC1009"
        && sections.iter().any(|s| s == "HEADER")
        && sections.iter().any(|s| s == "TABLES")
        && sections.iter().any(|s| s == "ENTITIES")
        && line_count > 0;

    Ok(DxfValidationReport {
        valid,
        acad_version,
        sections,
        layers,
        line_count,
        visible_line_count,
        hidden_line_count,
        dimension_line_count,
        text_count,
        has_iso_a4_title_block,
        bbox_min,
        bbox_max,
    })
}

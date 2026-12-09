use crate::error::{CadError, CadResult};
use crate::math::Vec3;
use crate::mesh::{analyze_mesh, resolve_t_junctions, TriangleMesh};
use std::ops::{Neg, Sub};

const PLANE_EPS: f64 = 1e-6;
const COPLANAR: u8 = 0;
const FRONT: u8 = 1;
const BACK: u8 = 2;
const SPANNING: u8 = 3;

#[derive(Debug, Clone, Copy)]
struct Plane {
    normal: Vec3,
    w: f64,
}

enum SplitResult {
    CoplanarFront(BspPolygon),
    CoplanarBack(BspPolygon),
    Front(BspPolygon),
    Back(BspPolygon),
    Split {
        front: Option<BspPolygon>,
        back: Option<BspPolygon>,
    },
}

impl Plane {
    fn from_points(a: Vec3, b: Vec3, c: Vec3) -> Option<Self> {
        let normal = b.sub(a).cross(c.sub(a)).normalized()?;
        let w = normal.dot(a);
        Some(Self { normal, w })
    }

    fn flip(&mut self) {
        self.normal = self.normal.neg();
        self.w = -self.w;
    }

    fn split_polygon(&self, poly: BspPolygon) -> SplitResult {
        let mut polygon_type = COPLANAR;
        let mut types = Vec::with_capacity(poly.vertices.len());

        for &v in &poly.vertices {
            let t = self.normal.dot(v) - self.w;
            let ty = if t < -PLANE_EPS {
                BACK
            } else if t > PLANE_EPS {
                FRONT
            } else {
                COPLANAR
            };
            polygon_type |= ty;
            types.push(ty);
        }

        match polygon_type {
            COPLANAR => {
                if self.normal.dot(poly.plane.normal) > 0.0 {
                    SplitResult::CoplanarFront(poly)
                } else {
                    SplitResult::CoplanarBack(poly)
                }
            }
            FRONT => SplitResult::Front(poly),
            BACK => SplitResult::Back(poly),
            _ => {
                let mut f_verts: Vec<Vec3> = Vec::new();
                let mut b_verts: Vec<Vec3> = Vec::new();
                let n = poly.vertices.len();

                for i in 0..n {
                    let j = (i + 1) % n;
                    let (Some(&ti), Some(&tj)) = (types.get(i), types.get(j)) else {
                        continue;
                    };
                    let (Some(&vi), Some(&vj)) = (poly.vertices.get(i), poly.vertices.get(j))
                    else {
                        continue;
                    };

                    if ti != BACK {
                        push_unique_vertex(&mut f_verts, vi);
                    }
                    if ti != FRONT {
                        push_unique_vertex(&mut b_verts, vi);
                    }
                    if (ti | tj) == SPANNING {
                        let denom = self.normal.dot(vj.sub(vi));
                        if denom.abs() > 1e-15 {
                            let t = ((self.w - self.normal.dot(vi)) / denom).clamp(0.0, 1.0);
                            let v = vi.lerp(vj, t);
                            push_unique_vertex(&mut f_verts, v);
                            push_unique_vertex(&mut b_verts, v);
                        }
                    }
                }

                clean_ring(&mut f_verts);
                clean_ring(&mut b_verts);

                let f_poly = (f_verts.len() >= 3).then_some(BspPolygon {
                    vertices: f_verts,
                    plane: poly.plane,
                });
                let b_poly = (b_verts.len() >= 3).then_some(BspPolygon {
                    vertices: b_verts,
                    plane: poly.plane,
                });
                SplitResult::Split {
                    front: f_poly,
                    back: b_poly,
                }
            }
        }
    }
}

fn push_unique_vertex(verts: &mut Vec<Vec3>, v: Vec3) {
    if let Some(&last) = verts.last() {
        if last.dist_sq(v) <= 1e-16 {
            return;
        }
    }
    verts.push(v);
}

fn clean_ring(verts: &mut Vec<Vec3>) {
    while verts.len() >= 2 {
        if let (Some(&first), Some(&last)) = (verts.first(), verts.last()) {
            if first.dist_sq(last) <= 1e-16 {
                verts.pop();
                continue;
            }
        }
        break;
    }
}

#[derive(Debug, Clone)]
struct BspPolygon {
    vertices: Vec<Vec3>,
    plane: Plane,
}

impl BspPolygon {
    fn from_triangle(a: Vec3, b: Vec3, c: Vec3) -> Option<Self> {
        let plane = Plane::from_points(a, b, c)?;
        Some(Self {
            vertices: vec![a, b, c],
            plane,
        })
    }

    fn flip(&mut self) {
        self.vertices.reverse();
        self.plane.flip();
    }
}

#[derive(Debug, Clone, Default)]
struct BspNode {
    plane: Option<Plane>,
    front: Option<Box<BspNode>>,
    back: Option<Box<BspNode>>,
    polygons: Vec<BspPolygon>,
}

impl BspNode {
    fn from_polygons(polygons: Vec<BspPolygon>) -> Self {
        let mut node = Self::default();
        node.build(polygons);
        node
    }

    fn invert(&mut self) {
        for p in &mut self.polygons {
            p.flip();
        }
        if let Some(ref mut plane) = self.plane {
            plane.flip();
        }
        if let Some(ref mut f) = self.front {
            f.invert();
        }
        if let Some(ref mut b) = self.back {
            b.invert();
        }
        std::mem::swap(&mut self.front, &mut self.back);
    }

    fn clip_polygons(&self, polygons: Vec<BspPolygon>) -> Vec<BspPolygon> {
        let Some(plane) = self.plane else {
            return polygons;
        };

        let mut front = Vec::new();
        let mut back = Vec::new();

        for poly in polygons {
            match plane.split_polygon(poly) {
                SplitResult::CoplanarFront(p) | SplitResult::Front(p) => front.push(p),
                SplitResult::CoplanarBack(p) | SplitResult::Back(p) => back.push(p),
                SplitResult::Split { front: f, back: b } => {
                    if let Some(p) = f {
                        front.push(p);
                    }
                    if let Some(p) = b {
                        back.push(p);
                    }
                }
            }
        }

        let mut clipped_front = match &self.front {
            Some(f_node) => f_node.clip_polygons(front),
            None => front,
        };
        let clipped_back = match &self.back {
            Some(b_node) => b_node.clip_polygons(back),
            None => Vec::new(),
        };

        clipped_front.extend(clipped_back);
        clipped_front
    }

    fn clip_to(&mut self, other: &BspNode) {
        let taken = std::mem::take(&mut self.polygons);
        self.polygons = other.clip_polygons(taken);
        if let Some(ref mut f) = self.front {
            f.clip_to(other);
        }
        if let Some(ref mut b) = self.back {
            b.clip_to(other);
        }
    }

    fn all_polygons(&self) -> Vec<BspPolygon> {
        let mut out = self.polygons.clone();
        if let Some(ref f) = self.front {
            out.extend(f.all_polygons());
        }
        if let Some(ref b) = self.back {
            out.extend(b.all_polygons());
        }
        out
    }

    fn build(&mut self, polygons: Vec<BspPolygon>) {
        if polygons.is_empty() {
            return;
        }
        if self.plane.is_none() {
            let splitter_idx = pick_splitter_index(&polygons);
            if let Some(p) = polygons.get(splitter_idx) {
                self.plane = Some(p.plane);
            }
        }
        let Some(plane) = self.plane else {
            return;
        };

        let mut front = Vec::new();
        let mut back = Vec::new();

        for poly in polygons {
            match plane.split_polygon(poly) {
                SplitResult::CoplanarFront(p) | SplitResult::CoplanarBack(p) => {
                    self.polygons.push(p);
                }
                SplitResult::Front(p) => front.push(p),
                SplitResult::Back(p) => back.push(p),
                SplitResult::Split { front: f, back: b } => {
                    if let Some(p) = f {
                        front.push(p);
                    }
                    if let Some(p) = b {
                        back.push(p);
                    }
                }
            }
        }

        if !front.is_empty() {
            let child = self
                .front
                .get_or_insert_with(|| Box::new(BspNode::default()));
            child.build(front);
        }
        if !back.is_empty() {
            let child = self
                .back
                .get_or_insert_with(|| Box::new(BspNode::default()));
            child.build(back);
        }
    }
}

/// Deterministic balanced splitter heuristic: samples up to 12 candidate planes
/// and minimizes tree imbalance and polygon splits.
fn pick_splitter_index(polygons: &[BspPolygon]) -> usize {
    let n = polygons.len();
    if n <= 4 {
        return 0;
    }
    let step = (n / 12).max(1);
    let sample_step = (n / 32).max(1);

    let mut best_idx = 0usize;
    let mut best_score = usize::MAX;

    let mut ci = 0usize;
    while ci < n {
        if let Some(cand) = polygons.get(ci) {
            let plane = cand.plane;
            let mut f_cnt = 0usize;
            let mut b_cnt = 0usize;
            let mut s_cnt = 0usize;

            let mut pi = 0usize;
            while pi < n {
                if let Some(poly) = polygons.get(pi) {
                    let mut ptype = COPLANAR;
                    for &v in &poly.vertices {
                        let d = plane.normal.dot(v) - plane.w;
                        if d < -PLANE_EPS {
                            ptype |= BACK;
                        } else if d > PLANE_EPS {
                            ptype |= FRONT;
                        }
                    }
                    match ptype {
                        FRONT => f_cnt += 1,
                        BACK => b_cnt += 1,
                        SPANNING => s_cnt += 1,
                        _ => {}
                    }
                }
                pi += sample_step;
            }

            let imbalance = f_cnt.abs_diff(b_cnt);
            let score = imbalance + s_cnt * 2;
            if score < best_score {
                best_score = score;
                best_idx = ci;
            }
        }
        ci += step;
    }

    best_idx
}

fn mesh_to_polygons(mesh: &TriangleMesh) -> Vec<BspPolygon> {
    let mut polys = Vec::with_capacity(mesh.triangles.len());
    for &[i0, i1, i2] in &mesh.triangles {
        if let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) {
            if let Some(poly) = BspPolygon::from_triangle(a, b, c) {
                polys.push(poly);
            }
        }
    }
    polys
}

fn polygons_to_mesh(polys: Vec<BspPolygon>) -> TriangleMesh {
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();

    for poly in polys {
        let m = poly.vertices.len();
        if m < 3 {
            continue;
        }
        let base = vertices.len();
        vertices.extend_from_slice(&poly.vertices);
        for i in 1..(m - 1) {
            triangles.push([base, base + i, base + i + 1]);
        }
    }

    let raw = TriangleMesh {
        vertices,
        triangles,
    };
    resolve_t_junctions(&raw, 1e-5)
}

fn aabbs_overlap(a: &TriangleMesh, b: &TriangleMesh) -> bool {
    let ma = analyze_mesh(a);
    let mb = analyze_mesh(b);
    let eps = 1e-6;
    ma.bbox_min[0] <= mb.bbox_max[0] + eps
        && ma.bbox_max[0] + eps >= mb.bbox_min[0]
        && ma.bbox_min[1] <= mb.bbox_max[1] + eps
        && ma.bbox_max[1] + eps >= mb.bbox_min[1]
        && ma.bbox_min[2] <= mb.bbox_max[2] + eps
        && ma.bbox_max[2] + eps >= mb.bbox_min[2]
}

/// Boolean CSG Union (`A ∪ B`) using exact BSP plane-splitting.
pub fn csg_union(a: &TriangleMesh, b: &TriangleMesh) -> CadResult<TriangleMesh> {
    if a.is_empty() && b.is_empty() {
        return Err(CadError::CsgError(
            "both input meshes are empty".to_string(),
        ));
    }
    if a.is_empty() {
        return Ok(b.clone());
    }
    if b.is_empty() {
        return Ok(a.clone());
    }
    if !aabbs_overlap(a, b) {
        let mut combined = a.clone();
        combined.append(b);
        return Ok(combined);
    }

    let mut bsp_a = BspNode::from_polygons(mesh_to_polygons(a));
    let mut bsp_b = BspNode::from_polygons(mesh_to_polygons(b));

    bsp_a.clip_to(&bsp_b);
    bsp_b.clip_to(&bsp_a);
    bsp_b.invert();
    bsp_b.clip_to(&bsp_a);
    bsp_b.invert();
    bsp_a.build(bsp_b.all_polygons());

    Ok(polygons_to_mesh(bsp_a.all_polygons()))
}

/// Boolean CSG Cut / Difference (`A \ B`) using exact BSP plane-splitting.
pub fn csg_cut(a: &TriangleMesh, b: &TriangleMesh) -> CadResult<TriangleMesh> {
    if a.is_empty() {
        return Err(CadError::CsgError("base mesh is empty".to_string()));
    }
    if b.is_empty() || !aabbs_overlap(a, b) {
        return Ok(a.clone());
    }

    let mut bsp_a = BspNode::from_polygons(mesh_to_polygons(a));
    let mut bsp_b = BspNode::from_polygons(mesh_to_polygons(b));

    bsp_a.invert();
    bsp_a.clip_to(&bsp_b);
    bsp_b.clip_to(&bsp_a);
    bsp_b.invert();
    bsp_b.clip_to(&bsp_a);
    bsp_b.invert();
    bsp_a.build(bsp_b.all_polygons());
    bsp_a.invert();

    Ok(polygons_to_mesh(bsp_a.all_polygons()))
}

/// Boolean CSG Common / Intersection (`A ∩ B`) using exact BSP plane-splitting.
pub fn csg_common(a: &TriangleMesh, b: &TriangleMesh) -> CadResult<TriangleMesh> {
    if a.is_empty() || b.is_empty() || !aabbs_overlap(a, b) {
        return Ok(TriangleMesh::empty());
    }

    let mut bsp_a = BspNode::from_polygons(mesh_to_polygons(a));
    let mut bsp_b = BspNode::from_polygons(mesh_to_polygons(b));

    bsp_a.invert();
    bsp_b.clip_to(&bsp_a);
    bsp_b.invert();
    bsp_a.clip_to(&bsp_b);
    bsp_b.clip_to(&bsp_a);
    bsp_a.build(bsp_b.all_polygons());
    bsp_a.invert();

    Ok(polygons_to_mesh(bsp_a.all_polygons()))
}

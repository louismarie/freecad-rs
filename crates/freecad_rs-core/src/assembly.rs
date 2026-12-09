use crate::csg::csg_common;
use crate::dag::{Document, DocumentSpec};
use crate::error::{CadError, CadResult};
use crate::math::Vec3;
use crate::mesh::{analyze_mesh, TriangleMesh};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet, VecDeque};
use std::ops::{Add, Sub};

/// Rigid 3D Euclidean transform (`R * p + t`) with orthonormal 3x3 rotation matrix.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Transform3D {
    /// Row-major 3x3 rotation matrix.
    pub rot: [[f64; 3]; 3],
    /// 3D translation vector.
    pub translation: [f64; 3],
}

impl Default for Transform3D {
    fn default() -> Self {
        Self::identity()
    }
}

impl Transform3D {
    pub fn identity() -> Self {
        Self {
            rot: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            translation: [0.0, 0.0, 0.0],
        }
    }

    pub fn from_translation(t: Vec3) -> Self {
        Self {
            rot: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            translation: [t.0, t.1, t.2],
        }
    }

    /// Construct a rigid transform from intrinsic XYZ Euler angles (degrees) and translation.
    pub fn from_euler_deg(rotation_deg: [f64; 3], translation: [f64; 3]) -> Self {
        let rx = rotation_deg[0].to_radians();
        let ry = rotation_deg[1].to_radians();
        let rz = rotation_deg[2].to_radians();
        let (sx, cx) = rx.sin_cos();
        let (sy, cy) = ry.sin_cos();
        let (sz, cz) = rz.sin_cos();

        let mx = [[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]];
        let my = [[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]];
        let mz = [[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]];

        let rot = mat3_mul(mz, mat3_mul(my, mx));
        Self { rot, translation }
    }

    /// Construct a pure rotation around unit `axis` by `angle_rad` (Rodrigues matrix).
    pub fn from_axis_angle(axis: Vec3, angle_rad: f64) -> Self {
        let Some(k) = axis.normalized() else {
            return Self::identity();
        };
        let (s, c) = angle_rad.sin_cos();
        let t = 1.0 - c;
        let (x, y, z) = (k.0, k.1, k.2);
        let rot = [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ];
        Self {
            rot,
            translation: [0.0, 0.0, 0.0],
        }
    }

    /// Minimal rotation matrix mapping unit vector `from` onto unit vector `to`.
    pub fn rotation_between(from: Vec3, to: Vec3) -> Self {
        let (Some(a), Some(b)) = (from.normalized(), to.normalized()) else {
            return Self::identity();
        };
        let dot = a.dot(b).clamp(-1.0, 1.0);
        if dot > 1.0 - 1e-12 {
            return Self::identity();
        }
        if dot < -1.0 + 1e-12 {
            // 180-degree rotation around any axis orthogonal to `a`
            let seed = if a.0.abs() < 0.9 {
                Vec3(1.0, 0.0, 0.0)
            } else {
                Vec3(0.0, 1.0, 0.0)
            };
            let ortho = a.cross(seed).normalized().unwrap_or(Vec3(0.0, 0.0, 1.0));
            return Self::from_axis_angle(ortho, std::f64::consts::PI);
        }
        let axis = a.cross(b);
        let angle = axis.norm().atan2(dot);
        Self::from_axis_angle(axis, angle)
    }

    /// Compose `self * other`.
    pub fn compose(&self, other: &Self) -> Self {
        let rot = mat3_mul(self.rot, other.rot);
        let t_other = Vec3(
            other.translation[0],
            other.translation[1],
            other.translation[2],
        );
        let rt = mat3_vec(self.rot, t_other);
        Self {
            rot,
            translation: [
                self.translation[0] + rt.0,
                self.translation[1] + rt.1,
                self.translation[2] + rt.2,
            ],
        }
    }

    pub fn apply_point(&self, p: Vec3) -> Vec3 {
        let rp = mat3_vec(self.rot, p);
        Vec3(
            rp.0 + self.translation[0],
            rp.1 + self.translation[1],
            rp.2 + self.translation[2],
        )
    }

    pub fn apply_dir(&self, d: Vec3) -> Vec3 {
        mat3_vec(self.rot, d)
    }

    pub fn apply_mesh(&self, mesh: &TriangleMesh) -> TriangleMesh {
        let vertices = mesh.vertices.iter().map(|&v| self.apply_point(v)).collect();
        TriangleMesh {
            vertices,
            triangles: mesh.triangles.clone(),
        }
    }
}

fn mat3_mul(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
        }
    }
    out
}

fn mat3_vec(m: [[f64; 3]; 3], v: Vec3) -> Vec3 {
    Vec3(
        m[0][0] * v.0 + m[0][1] * v.1 + m[0][2] * v.2,
        m[1][0] * v.0 + m[1][1] * v.1 + m[1][2] * v.2,
        m[2][0] * v.0 + m[2][1] * v.1 + m[2][2] * v.2,
    )
}

fn mat3_diff_frobenius(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> f64 {
    let mut sum = 0.0;
    for r in 0..3 {
        for c in 0..3 {
            let d = a[r][c] - b[r][c];
            sum += d * d;
        }
    }
    sum.sqrt()
}

fn default_true() -> bool {
    true
}

/// 3D kinematic mate constraint between two named parts in an assembly.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Mate {
    /// Lock `part_b` rigidly relative to `part_a` with Euler XYZ rotation and offset in `part_a` frame.
    Rigid {
        part_a: String,
        part_b: String,
        #[serde(default)]
        offset: [f64; 3],
        #[serde(default)]
        rotation_deg: [f64; 3],
    },
    /// Align two part axes collinearly (with optional axial offset along `axis_a_dir`).
    Coaxial {
        part_a: String,
        axis_a_origin: [f64; 3],
        axis_a_dir: [f64; 3],
        part_b: String,
        axis_b_origin: [f64; 3],
        axis_b_dir: [f64; 3],
        #[serde(default)]
        offset: Option<f64>,
        #[serde(default)]
        flip: bool,
    },
    /// Mate two planar faces coplanar (anti-aligned normals by default for flush face contact)
    /// with optional signed offset along `plane_a_normal`.
    Coplanar {
        part_a: String,
        plane_a_point: [f64; 3],
        plane_a_normal: [f64; 3],
        part_b: String,
        plane_b_point: [f64; 3],
        plane_b_normal: [f64; 3],
        #[serde(default = "default_true")]
        anti_aligned: bool,
        #[serde(default)]
        offset: f64,
    },
    /// Enforce signed distance between `point_a` (in A) and `point_b` (in B) along `direction` (in A's frame).
    Distance {
        part_a: String,
        point_a: [f64; 3],
        part_b: String,
        point_b: [f64; 3],
        direction: [f64; 3],
        distance: f64,
    },
}

impl Mate {
    pub fn parts(&self) -> (&str, &str) {
        match self {
            Mate::Rigid { part_a, part_b, .. }
            | Mate::Coaxial { part_a, part_b, .. }
            | Mate::Coplanar { part_a, part_b, .. }
            | Mate::Distance { part_a, part_b, .. } => (part_a.as_str(), part_b.as_str()),
        }
    }
}

/// Declarative part specification inside a JSON `AssemblySpec`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct AssemblyPartSpec {
    pub name: String,
    pub document: DocumentSpec,
    #[serde(default)]
    pub fixed: bool,
    #[serde(default)]
    pub initial_translation: [f64; 3],
    #[serde(default)]
    pub initial_rotation_deg: [f64; 3],
}

/// Declarative JSON assembly specification (`freecad-rs check-assembly`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct AssemblySpec {
    #[serde(default = "default_asm_name")]
    pub name: String,
    pub parts: Vec<AssemblyPartSpec>,
    #[serde(default)]
    pub mates: Vec<Mate>,
}

fn default_asm_name() -> String {
    "assembly".to_string()
}

/// Runtime part entry inside an `Assembly`.
#[derive(Debug, Clone)]
pub struct AssemblyPart {
    pub name: String,
    pub mesh: TriangleMesh,
    pub fixed: bool,
    pub initial_transform: Transform3D,
}

/// Per-part solved pose and metrics.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SolvedPartReport {
    pub name: String,
    pub fixed: bool,
    pub transform: Transform3D,
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub volume: f64,
}

/// Per-mate solver verification residual.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MateResidualReport {
    pub index: usize,
    pub mate_type: String,
    pub part_a: String,
    pub part_b: String,
    pub residual: f64,
    pub satisfied: bool,
}

/// Detailed narrowphase collision & volumetric interference pair.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct InterferencePair {
    pub part_a: String,
    pub part_b: String,
    pub intersecting_triangle_pairs: usize,
    pub interference_volume: f64,
    pub overlap_bbox_min: [f64; 3],
    pub overlap_bbox_max: [f64; 3],
}

/// Full assembly mate + collision/interference check report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct AssemblyCheckReport {
    pub name: String,
    pub part_count: usize,
    pub mate_count: usize,
    pub iterations: usize,
    pub mates_satisfied: bool,
    pub max_mate_residual: f64,
    pub mate_residuals: Vec<MateResidualReport>,
    pub parts: Vec<SolvedPartReport>,
    pub broadphase_pairs: usize,
    pub has_interference: bool,
    pub total_interference_volume: f64,
    pub collisions: Vec<InterferencePair>,
}

/// Multi-part 3D CAD assembly with kinematic mate solver and collision/interference engine.
#[derive(Debug, Clone)]
pub struct Assembly {
    pub name: String,
    parts: BTreeMap<String, AssemblyPart>,
    part_order: Vec<String>,
    mates: Vec<Mate>,
}

impl Assembly {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            parts: BTreeMap::new(),
            part_order: Vec::new(),
            mates: Vec::new(),
        }
    }

    pub fn from_spec(spec: AssemblySpec) -> CadResult<Self> {
        let mut asm = Self::new(spec.name);
        for p in spec.parts {
            let mut doc = Document::from_spec(p.document)?;
            doc.recompute()?;
            let mesh = doc.output_mesh()?.clone();
            let t = Transform3D::from_euler_deg(p.initial_rotation_deg, p.initial_translation);
            asm.add_part(p.name, mesh, p.fixed, t)?;
        }
        for m in spec.mates {
            asm.add_mate(m)?;
        }
        Ok(asm)
    }

    pub fn from_json(json: &str) -> CadResult<Self> {
        let spec: AssemblySpec = serde_json::from_str(json)
            .map_err(|e| CadError::IoError(format!("failed to parse assembly JSON: {e}")))?;
        Self::from_spec(spec)
    }

    pub fn add_part(
        &mut self,
        name: impl Into<String>,
        mesh: TriangleMesh,
        fixed: bool,
        initial_transform: Transform3D,
    ) -> CadResult<()> {
        let name = name.into();
        if self.parts.contains_key(&name) {
            return Err(CadError::InvalidParameter {
                name,
                reason: "duplicate part name in assembly".to_string(),
            });
        }
        self.part_order.push(name.clone());
        self.parts.insert(
            name.clone(),
            AssemblyPart {
                name,
                mesh,
                fixed,
                initial_transform,
            },
        );
        Ok(())
    }

    pub fn add_mate(&mut self, mate: Mate) -> CadResult<()> {
        let (a, b) = mate.parts();
        if a == b {
            return Err(CadError::InvalidParameter {
                name: "mate".to_string(),
                reason: format!("self-mate on part `{a}` is invalid"),
            });
        }
        if !self.parts.contains_key(a) {
            return Err(CadError::NodeNotFound(a.to_string()));
        }
        if !self.parts.contains_key(b) {
            return Err(CadError::NodeNotFound(b.to_string()));
        }
        self.mates.push(mate);
        Ok(())
    }

    /// Solve all kinematic mates and run broadphase AABB + narrowphase triangle-mesh
    /// collision & interference volume verification.
    pub fn solve_and_check(
        &self,
        mate_tol: f64,
    ) -> CadResult<(BTreeMap<String, TriangleMesh>, AssemblyCheckReport)> {
        let tol = mate_tol.max(1e-9);
        let mut transforms: BTreeMap<String, Transform3D> = BTreeMap::new();
        let mut fixed_set: BTreeSet<String> = BTreeSet::new();

        for name in &self.part_order {
            if let Some(p) = self.parts.get(name) {
                transforms.insert(name.clone(), p.initial_transform);
                if p.fixed {
                    fixed_set.insert(name.clone());
                }
            }
        }
        // If no part is explicitly grounded, ground the first part deterministically
        if fixed_set.is_empty() {
            if let Some(first) = self.part_order.first() {
                fixed_set.insert(first.clone());
            }
        }

        // Compute BFS hop distance from grounded parts so upstream parts drive downstream parts
        let mut depth: BTreeMap<String, usize> = BTreeMap::new();
        let mut queue: VecDeque<String> = VecDeque::new();
        for f in &fixed_set {
            depth.insert(f.clone(), 0);
            queue.push_back(f.clone());
        }
        while let Some(cur) = queue.pop_front() {
            let d = depth.get(&cur).copied().unwrap_or(0);
            for m in &self.mates {
                let (a, b) = m.parts();
                let neighbor = if a == cur {
                    Some(b)
                } else if b == cur {
                    Some(a)
                } else {
                    None
                };
                if let Some(nb) = neighbor {
                    if !depth.contains_key(nb) {
                        depth.insert(nb.to_string(), d + 1);
                        queue.push_back(nb.to_string());
                    }
                }
            }
        }

        // Iterative Gauss-Seidel constraint projection solver
        let max_iters = 64usize;
        let mut iters_used = 0usize;

        for iter in 0..max_iters {
            iters_used = iter + 1;
            for mate in &self.mates {
                let (a_name, b_name) = mate.parts();
                let a_fixed = fixed_set.contains(a_name);
                let b_fixed = fixed_set.contains(b_name);
                if a_fixed && b_fixed {
                    continue;
                }
                let da = depth.get(a_name).copied().unwrap_or(usize::MAX);
                let db = depth.get(b_name).copied().unwrap_or(usize::MAX);

                if !b_fixed && (a_fixed || da <= db) {
                    if let (Some(&ta), Some(&tb)) = (transforms.get(a_name), transforms.get(b_name))
                    {
                        let new_tb = project_part_b(mate, ta, tb)?;
                        transforms.insert(b_name.to_string(), new_tb);
                    }
                } else if !a_fixed {
                    if let (Some(&ta), Some(&tb)) = (transforms.get(a_name), transforms.get(b_name))
                    {
                        let new_ta = project_part_a(mate, ta, tb)?;
                        transforms.insert(a_name.to_string(), new_ta);
                    }
                }
            }

            let mut iter_max_res = 0.0f64;
            for mate in &self.mates {
                let (a_name, b_name) = mate.parts();
                if let (Some(&ta), Some(&tb)) = (transforms.get(a_name), transforms.get(b_name)) {
                    let r = evaluate_mate_residual(mate, ta, tb)?;
                    iter_max_res = iter_max_res.max(r);
                }
            }
            if iter_max_res <= tol * 0.1 {
                break;
            }
        }

        // Compute final mate residuals
        let mut mate_residuals = Vec::with_capacity(self.mates.len());
        let mut all_satisfied = true;
        let mut max_res = 0.0f64;
        for (idx, mate) in self.mates.iter().enumerate() {
            let (a_name, b_name) = mate.parts();
            let ta = transforms
                .get(a_name)
                .copied()
                .unwrap_or_else(Transform3D::identity);
            let tb = transforms
                .get(b_name)
                .copied()
                .unwrap_or_else(Transform3D::identity);
            let res = evaluate_mate_residual(mate, ta, tb)?;
            let sat = res <= tol;
            if !sat {
                all_satisfied = false;
            }
            max_res = max_res.max(res);
            let mate_type = match mate {
                Mate::Rigid { .. } => "rigid",
                Mate::Coaxial { .. } => "coaxial",
                Mate::Coplanar { .. } => "coplanar",
                Mate::Distance { .. } => "distance",
            }
            .to_string();
            mate_residuals.push(MateResidualReport {
                index: idx,
                mate_type,
                part_a: a_name.to_string(),
                part_b: b_name.to_string(),
                residual: res,
                satisfied: sat,
            });
        }

        // Apply solved transforms to all part meshes and gather AABBs
        let mut world_meshes: BTreeMap<String, TriangleMesh> = BTreeMap::new();
        let mut part_reports: Vec<SolvedPartReport> = Vec::with_capacity(self.part_order.len());
        let mut part_bboxes: Vec<(String, [f64; 3], [f64; 3])> =
            Vec::with_capacity(self.part_order.len());

        for name in &self.part_order {
            if let Some(p) = self.parts.get(name) {
                let tf = transforms
                    .get(name)
                    .copied()
                    .unwrap_or_else(Transform3D::identity);
                let wm = tf.apply_mesh(&p.mesh);
                let met = analyze_mesh(&wm);
                part_reports.push(SolvedPartReport {
                    name: name.clone(),
                    fixed: fixed_set.contains(name),
                    transform: tf,
                    bbox_min: met.bbox_min,
                    bbox_max: met.bbox_max,
                    volume: met.volume,
                });
                part_bboxes.push((name.clone(), met.bbox_min, met.bbox_max));
                world_meshes.insert(name.clone(), wm);
            }
        }

        // Broadphase AABB + Narrowphase triangle-triangle & exact volumetric CSG interference
        let mut broadphase_pairs = 0usize;
        let mut collisions = Vec::new();
        let mut total_interference_volume = 0.0;
        let vol_eps = 1e-5;

        for i in 0..part_bboxes.len() {
            for j in (i + 1)..part_bboxes.len() {
                let (Some((na, min_a, max_a)), Some((nb, min_b, max_b))) =
                    (part_bboxes.get(i), part_bboxes.get(j))
                else {
                    continue;
                };
                if !aabb_overlaps_strict(*min_a, *max_a, *min_b, *max_b, 1e-6) {
                    continue;
                }
                broadphase_pairs += 1;

                let (Some(ma), Some(mb)) = (world_meshes.get(na), world_meshes.get(nb)) else {
                    continue;
                };

                let tri_hits = count_intersecting_triangle_pairs(ma, mb);
                let nested =
                    has_strictly_interior_vertex(ma, mb) || has_strictly_interior_vertex(mb, ma);

                if tri_hits > 0 || nested {
                    let inter_vol = match csg_common(ma, mb) {
                        Ok(inter_mesh) => analyze_mesh(&inter_mesh).volume,
                        Err(_) => 0.0,
                    };
                    if inter_vol > vol_eps {
                        let ov_min = [
                            min_a[0].max(min_b[0]),
                            min_a[1].max(min_b[1]),
                            min_a[2].max(min_b[2]),
                        ];
                        let ov_max = [
                            max_a[0].min(max_b[0]),
                            max_a[1].min(max_b[1]),
                            max_a[2].min(max_b[2]),
                        ];
                        total_interference_volume += inter_vol;
                        collisions.push(InterferencePair {
                            part_a: na.clone(),
                            part_b: nb.clone(),
                            intersecting_triangle_pairs: tri_hits,
                            interference_volume: inter_vol,
                            overlap_bbox_min: ov_min,
                            overlap_bbox_max: ov_max,
                        });
                    }
                }
            }
        }

        let report = AssemblyCheckReport {
            name: self.name.clone(),
            part_count: self.parts.len(),
            mate_count: self.mates.len(),
            iterations: iters_used,
            mates_satisfied: all_satisfied,
            max_mate_residual: max_res,
            mate_residuals,
            parts: part_reports,
            broadphase_pairs,
            has_interference: !collisions.is_empty(),
            total_interference_volume,
            collisions,
        };

        Ok((world_meshes, report))
    }
}

fn project_part_b(mate: &Mate, ta: Transform3D, tb: Transform3D) -> CadResult<Transform3D> {
    match mate {
        Mate::Rigid {
            offset,
            rotation_deg,
            ..
        } => {
            let rel = Transform3D::from_euler_deg(*rotation_deg, *offset);
            Ok(ta.compose(&rel))
        }
        Mate::Coaxial {
            axis_a_origin,
            axis_a_dir,
            axis_b_origin,
            axis_b_dir,
            offset,
            flip,
            ..
        } => {
            let oa_w = ta.apply_point(Vec3(axis_a_origin[0], axis_a_origin[1], axis_a_origin[2]));
            let da_w = ta
                .apply_dir(Vec3(axis_a_dir[0], axis_a_dir[1], axis_a_dir[2]))
                .normalized()
                .ok_or_else(|| CadError::InvalidParameter {
                    name: "axis_a_dir".to_string(),
                    reason: "coaxial axis_a_dir must be non-zero".to_string(),
                })?;
            let target_dir = if *flip { da_w.scale(-1.0) } else { da_w };
            let ob_local = Vec3(axis_b_origin[0], axis_b_origin[1], axis_b_origin[2]);
            let db_w = tb
                .apply_dir(Vec3(axis_b_dir[0], axis_b_dir[1], axis_b_dir[2]))
                .normalized()
                .ok_or_else(|| CadError::InvalidParameter {
                    name: "axis_b_dir".to_string(),
                    reason: "coaxial axis_b_dir must be non-zero".to_string(),
                })?;

            let delta_r = Transform3D::rotation_between(db_w, target_dir);
            let new_rot = mat3_mul(delta_r.rot, tb.rot);
            let mut next = Transform3D {
                rot: new_rot,
                translation: tb.translation,
            };

            let ob_w = next.apply_point(ob_local);
            let diff = ob_w.sub(oa_w);
            let axial = diff.dot(da_w);
            let perp = diff.sub(da_w.scale(axial));
            let shift = if let Some(off) = offset {
                let desired_ob = oa_w.add(da_w.scale(*off));
                desired_ob.sub(ob_w)
            } else {
                perp.scale(-1.0)
            };
            next.translation = [
                next.translation[0] + shift.0,
                next.translation[1] + shift.1,
                next.translation[2] + shift.2,
            ];
            Ok(next)
        }
        Mate::Coplanar {
            plane_a_point,
            plane_a_normal,
            plane_b_point,
            plane_b_normal,
            anti_aligned,
            offset,
            ..
        } => {
            let pa_w = ta.apply_point(Vec3(plane_a_point[0], plane_a_point[1], plane_a_point[2]));
            let na_w = ta
                .apply_dir(Vec3(
                    plane_a_normal[0],
                    plane_a_normal[1],
                    plane_a_normal[2],
                ))
                .normalized()
                .ok_or_else(|| CadError::InvalidParameter {
                    name: "plane_a_normal".to_string(),
                    reason: "coplanar normal must be non-zero".to_string(),
                })?;
            let target_nb = if *anti_aligned {
                na_w.scale(-1.0)
            } else {
                na_w
            };
            let pb_local = Vec3(plane_b_point[0], plane_b_point[1], plane_b_point[2]);
            let nb_w = tb
                .apply_dir(Vec3(
                    plane_b_normal[0],
                    plane_b_normal[1],
                    plane_b_normal[2],
                ))
                .normalized()
                .ok_or_else(|| CadError::InvalidParameter {
                    name: "plane_b_normal".to_string(),
                    reason: "coplanar normal must be non-zero".to_string(),
                })?;

            let delta_r = Transform3D::rotation_between(nb_w, target_nb);
            let new_rot = mat3_mul(delta_r.rot, tb.rot);
            let mut next = Transform3D {
                rot: new_rot,
                translation: tb.translation,
            };

            let pb_w = next.apply_point(pb_local);
            let current_dist = pb_w.sub(pa_w).dot(na_w);
            let shift = na_w.scale(*offset - current_dist);
            next.translation = [
                next.translation[0] + shift.0,
                next.translation[1] + shift.1,
                next.translation[2] + shift.2,
            ];
            Ok(next)
        }
        Mate::Distance {
            point_a,
            point_b,
            direction,
            distance,
            ..
        } => {
            let pa_w = ta.apply_point(Vec3(point_a[0], point_a[1], point_a[2]));
            let pb_w = tb.apply_point(Vec3(point_b[0], point_b[1], point_b[2]));
            let dir_w = ta
                .apply_dir(Vec3(direction[0], direction[1], direction[2]))
                .normalized()
                .ok_or_else(|| CadError::InvalidParameter {
                    name: "direction".to_string(),
                    reason: "distance mate direction must be non-zero".to_string(),
                })?;
            let cur = pb_w.sub(pa_w).dot(dir_w);
            let shift = dir_w.scale(*distance - cur);
            Ok(Transform3D {
                rot: tb.rot,
                translation: [
                    tb.translation[0] + shift.0,
                    tb.translation[1] + shift.1,
                    tb.translation[2] + shift.2,
                ],
            })
        }
    }
}

/// Invert a rigid transform `T^{-1} = (R^T, -R^T t)`.
fn invert_transform(t: Transform3D) -> Transform3D {
    let rt = [
        [t.rot[0][0], t.rot[1][0], t.rot[2][0]],
        [t.rot[0][1], t.rot[1][1], t.rot[2][1]],
        [t.rot[0][2], t.rot[1][2], t.rot[2][2]],
    ];
    let neg_t = mat3_vec(
        rt,
        Vec3(-t.translation[0], -t.translation[1], -t.translation[2]),
    );
    Transform3D {
        rot: rt,
        translation: [neg_t.0, neg_t.1, neg_t.2],
    }
}

fn project_part_a(mate: &Mate, ta: Transform3D, tb: Transform3D) -> CadResult<Transform3D> {
    match mate {
        Mate::Rigid {
            offset,
            rotation_deg,
            ..
        } => {
            let rel = Transform3D::from_euler_deg(*rotation_deg, *offset);
            Ok(tb.compose(&invert_transform(rel)))
        }
        Mate::Coaxial {
            part_a,
            axis_a_origin,
            axis_a_dir,
            part_b,
            axis_b_origin,
            axis_b_dir,
            offset,
            flip,
        } => {
            let swapped = Mate::Coaxial {
                part_a: part_b.clone(),
                axis_a_origin: *axis_b_origin,
                axis_a_dir: *axis_b_dir,
                part_b: part_a.clone(),
                axis_b_origin: *axis_a_origin,
                axis_b_dir: *axis_a_dir,
                offset: offset.map(|o| if *flip { o } else { -o }),
                flip: *flip,
            };
            project_part_b(&swapped, tb, ta)
        }
        Mate::Coplanar {
            part_a,
            plane_a_point,
            plane_a_normal,
            part_b,
            plane_b_point,
            plane_b_normal,
            anti_aligned,
            offset,
        } => {
            let swapped = Mate::Coplanar {
                part_a: part_b.clone(),
                plane_a_point: *plane_b_point,
                plane_a_normal: *plane_b_normal,
                part_b: part_a.clone(),
                plane_b_point: *plane_a_point,
                plane_b_normal: *plane_a_normal,
                anti_aligned: *anti_aligned,
                offset: if *anti_aligned { *offset } else { -*offset },
            };
            project_part_b(&swapped, tb, ta)
        }
        Mate::Distance {
            point_a,
            point_b,
            direction,
            distance,
            ..
        } => {
            let pa_w = ta.apply_point(Vec3(point_a[0], point_a[1], point_a[2]));
            let pb_w = tb.apply_point(Vec3(point_b[0], point_b[1], point_b[2]));
            let dir_w = ta
                .apply_dir(Vec3(direction[0], direction[1], direction[2]))
                .normalized()
                .ok_or_else(|| CadError::InvalidParameter {
                    name: "direction".to_string(),
                    reason: "distance mate direction must be non-zero".to_string(),
                })?;
            let cur = pb_w.sub(pa_w).dot(dir_w);
            let shift = dir_w.scale(cur - *distance);
            Ok(Transform3D {
                rot: ta.rot,
                translation: [
                    ta.translation[0] + shift.0,
                    ta.translation[1] + shift.1,
                    ta.translation[2] + shift.2,
                ],
            })
        }
    }
}

fn evaluate_mate_residual(mate: &Mate, ta: Transform3D, tb: Transform3D) -> CadResult<f64> {
    match mate {
        Mate::Rigid {
            offset,
            rotation_deg,
            ..
        } => {
            let target = ta.compose(&Transform3D::from_euler_deg(*rotation_deg, *offset));
            let dt = Vec3(
                tb.translation[0] - target.translation[0],
                tb.translation[1] - target.translation[1],
                tb.translation[2] - target.translation[2],
            )
            .norm();
            let dr = mat3_diff_frobenius(tb.rot, target.rot);
            Ok(dt + dr)
        }
        Mate::Coaxial {
            axis_a_origin,
            axis_a_dir,
            axis_b_origin,
            axis_b_dir,
            offset,
            flip,
            ..
        } => {
            let oa_w = ta.apply_point(Vec3(axis_a_origin[0], axis_a_origin[1], axis_a_origin[2]));
            let da_w = ta
                .apply_dir(Vec3(axis_a_dir[0], axis_a_dir[1], axis_a_dir[2]))
                .normalized()
                .ok_or_else(|| CadError::InvalidParameter {
                    name: "axis_a_dir".to_string(),
                    reason: "coaxial axis_a_dir must be non-zero".to_string(),
                })?;
            let target_dir = if *flip { da_w.scale(-1.0) } else { da_w };
            let ob_w = tb.apply_point(Vec3(axis_b_origin[0], axis_b_origin[1], axis_b_origin[2]));
            let db_w = tb
                .apply_dir(Vec3(axis_b_dir[0], axis_b_dir[1], axis_b_dir[2]))
                .normalized()
                .ok_or_else(|| CadError::InvalidParameter {
                    name: "axis_b_dir".to_string(),
                    reason: "coaxial axis_b_dir must be non-zero".to_string(),
                })?;

            let dir_err = target_dir.sub(db_w).norm();
            let diff = ob_w.sub(oa_w);
            let axial = diff.dot(da_w);
            let radial_err = diff.sub(da_w.scale(axial)).norm();
            let axial_err = match offset {
                Some(off) => (axial - *off).abs(),
                None => 0.0,
            };
            Ok(dir_err + radial_err + axial_err)
        }
        Mate::Coplanar {
            plane_a_point,
            plane_a_normal,
            plane_b_point,
            plane_b_normal,
            anti_aligned,
            offset,
            ..
        } => {
            let pa_w = ta.apply_point(Vec3(plane_a_point[0], plane_a_point[1], plane_a_point[2]));
            let na_w = ta
                .apply_dir(Vec3(
                    plane_a_normal[0],
                    plane_a_normal[1],
                    plane_a_normal[2],
                ))
                .normalized()
                .ok_or_else(|| CadError::InvalidParameter {
                    name: "plane_a_normal".to_string(),
                    reason: "coplanar normal must be non-zero".to_string(),
                })?;
            let target_nb = if *anti_aligned {
                na_w.scale(-1.0)
            } else {
                na_w
            };
            let pb_w = tb.apply_point(Vec3(plane_b_point[0], plane_b_point[1], plane_b_point[2]));
            let nb_w = tb
                .apply_dir(Vec3(
                    plane_b_normal[0],
                    plane_b_normal[1],
                    plane_b_normal[2],
                ))
                .normalized()
                .ok_or_else(|| CadError::InvalidParameter {
                    name: "plane_b_normal".to_string(),
                    reason: "coplanar normal must be non-zero".to_string(),
                })?;

            let norm_err = target_nb.sub(nb_w).norm();
            let plane_err = (pb_w.sub(pa_w).dot(na_w) - *offset).abs();
            Ok(norm_err + plane_err)
        }
        Mate::Distance {
            point_a,
            point_b,
            direction,
            distance,
            ..
        } => {
            let pa_w = ta.apply_point(Vec3(point_a[0], point_a[1], point_a[2]));
            let pb_w = tb.apply_point(Vec3(point_b[0], point_b[1], point_b[2]));
            let dir_w = ta
                .apply_dir(Vec3(direction[0], direction[1], direction[2]))
                .normalized()
                .ok_or_else(|| CadError::InvalidParameter {
                    name: "direction".to_string(),
                    reason: "distance mate direction must be non-zero".to_string(),
                })?;
            Ok((pb_w.sub(pa_w).dot(dir_w) - *distance).abs())
        }
    }
}

/// Broadphase AABB overlap test requiring strictly positive overlap depth along all 3 axes.
fn aabb_overlaps_strict(
    min_a: [f64; 3],
    max_a: [f64; 3],
    min_b: [f64; 3],
    max_b: [f64; 3],
    eps: f64,
) -> bool {
    (max_a[0] - min_b[0] > eps && max_b[0] - min_a[0] > eps)
        && (max_a[1] - min_b[1] > eps && max_b[1] - min_a[1] > eps)
        && (max_a[2] - min_b[2] > eps && max_b[2] - min_a[2] > eps)
}

fn tri_aabb(a: Vec3, b: Vec3, c: Vec3) -> ([f64; 3], [f64; 3]) {
    (
        [
            a.0.min(b.0).min(c.0),
            a.1.min(b.1).min(c.1),
            a.2.min(b.2).min(c.2),
        ],
        [
            a.0.max(b.0).max(c.0),
            a.1.max(b.1).max(c.1),
            a.2.max(b.2).max(c.2),
        ],
    )
}

/// Segment `(p0, p1)` vs triangle `(v0, v1, v2)` Möller-Trumbore strict piercing test.
fn segment_pierces_triangle(p0: Vec3, p1: Vec3, v0: Vec3, v1: Vec3, v2: Vec3) -> bool {
    let dir = p1.sub(p0);
    let e1 = v1.sub(v0);
    let e2 = v2.sub(v0);
    let h = dir.cross(e2);
    let det = e1.dot(h);
    if det.abs() < 1e-12 {
        return false;
    }
    let inv_det = 1.0 / det;
    let s = p0.sub(v0);
    let u = inv_det * s.dot(h);
    if !(-1e-7..=1.0 + 1e-7).contains(&u) {
        return false;
    }
    let q = s.cross(e1);
    let v = inv_det * dir.dot(q);
    if v < -1e-7 || u + v > 1.0 + 1e-7 {
        return false;
    }
    let t = inv_det * e2.dot(q);
    t > 1e-6 && t < 1.0 - 1e-6
}

/// Narrowphase triangle-triangle intersection test (any edge of A strictly pierces B or vice versa).
fn triangles_strictly_intersect(a: [Vec3; 3], b: [Vec3; 3]) -> bool {
    for (p0, p1) in [(a[0], a[1]), (a[1], a[2]), (a[2], a[0])] {
        if segment_pierces_triangle(p0, p1, b[0], b[1], b[2]) {
            return true;
        }
    }
    for (p0, p1) in [(b[0], b[1]), (b[1], b[2]), (b[2], b[0])] {
        if segment_pierces_triangle(p0, p1, a[0], a[1], a[2]) {
            return true;
        }
    }
    false
}

/// Count narrowphase intersecting triangle pairs using per-triangle AABB culling.
fn count_intersecting_triangle_pairs(a: &TriangleMesh, b: &TriangleMesh) -> usize {
    let mut tris_a = Vec::with_capacity(a.triangles.len());
    for &[i0, i1, i2] in &a.triangles {
        if let (Some(&v0), Some(&v1), Some(&v2)) =
            (a.vertices.get(i0), a.vertices.get(i1), a.vertices.get(i2))
        {
            let (mn, mx) = tri_aabb(v0, v1, v2);
            tris_a.push(([v0, v1, v2], mn, mx));
        }
    }
    let mut tris_b = Vec::with_capacity(b.triangles.len());
    for &[i0, i1, i2] in &b.triangles {
        if let (Some(&v0), Some(&v1), Some(&v2)) =
            (b.vertices.get(i0), b.vertices.get(i1), b.vertices.get(i2))
        {
            let (mn, mx) = tri_aabb(v0, v1, v2);
            tris_b.push(([v0, v1, v2], mn, mx));
        }
    }

    let mut count = 0usize;
    for &(ta, min_a, max_a) in &tris_a {
        for &(tb, min_b, max_b) in &tris_b {
            if max_a[0] < min_b[0] - 1e-6
                || max_b[0] < min_a[0] - 1e-6
                || max_a[1] < min_b[1] - 1e-6
                || max_b[1] < min_a[1] - 1e-6
                || max_a[2] < min_b[2] - 1e-6
                || max_b[2] < min_a[2] - 1e-6
            {
                continue;
            }
            if triangles_strictly_intersect(ta, tb) {
                count += 1;
            }
        }
    }
    count
}

/// Ray-casting point-in-closed-mesh containment check (catches fully nested solids).
fn point_inside_mesh(p: Vec3, mesh: &TriangleMesh) -> bool {
    // Use an irrational-slope ray direction to avoid edge/vertex grazing hits
    let dir = Vec3(0.9138115486, 0.3123475237, 0.2588190451);
    let mut hits = 0usize;
    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&v0), Some(&v1), Some(&v2)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            continue;
        };
        let e1 = v1.sub(v0);
        let e2 = v2.sub(v0);
        let h = dir.cross(e2);
        let det = e1.dot(h);
        if det.abs() < 1e-13 {
            continue;
        }
        let inv_det = 1.0 / det;
        let s = p.sub(v0);
        let u = inv_det * s.dot(h);
        if !(0.0..=1.0).contains(&u) {
            continue;
        }
        let q = s.cross(e1);
        let v = inv_det * dir.dot(q);
        if v < 0.0 || u + v > 1.0 {
            continue;
        }
        let t = inv_det * e2.dot(q);
        if t > 1e-7 {
            hits += 1;
        }
    }
    hits % 2 == 1
}

/// Check if any vertex or triangle centroid of `a` lies strictly inside `b`.
fn has_strictly_interior_vertex(a: &TriangleMesh, b: &TriangleMesh) -> bool {
    let mb = analyze_mesh(b);
    for &v in &a.vertices {
        if v.0 > mb.bbox_min[0] + 1e-5
            && v.0 < mb.bbox_max[0] - 1e-5
            && v.1 > mb.bbox_min[1] + 1e-5
            && v.1 < mb.bbox_max[1] - 1e-5
            && v.2 > mb.bbox_min[2] + 1e-5
            && v.2 < mb.bbox_max[2] - 1e-5
            && point_inside_mesh(v, b)
        {
            return true;
        }
    }
    for &[i0, i1, i2] in &a.triangles {
        if let (Some(&v0), Some(&v1), Some(&v2)) =
            (a.vertices.get(i0), a.vertices.get(i1), a.vertices.get(i2))
        {
            let c = Vec3(
                (v0.0 + v1.0 + v2.0) / 3.0,
                (v0.1 + v1.1 + v2.1) / 3.0,
                (v0.2 + v1.2 + v2.2) / 3.0,
            );
            if c.0 > mb.bbox_min[0] + 1e-5
                && c.0 < mb.bbox_max[0] - 1e-5
                && c.1 > mb.bbox_min[1] + 1e-5
                && c.1 < mb.bbox_max[1] - 1e-5
                && c.2 > mb.bbox_min[2] + 1e-5
                && c.2 < mb.bbox_max[2] - 1e-5
                && point_inside_mesh(c, b)
            {
                return true;
            }
        }
    }
    false
}

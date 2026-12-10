use crate::error::{CadError, CadResult};
use crate::math::Vec3;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// Maximum nodes permitted in a single FEA model to bound dense matrix memory.
pub const MAX_FEA_NODES: usize = 2_000;
/// Maximum elements permitted in a single FEA model.
pub const MAX_FEA_ELEMENTS: usize = 10_000;
/// Maximum total degrees of freedom permitted in a single FEA model.
pub const MAX_FEA_DOFS: usize = 4_000;

/// Structural finite element formulation type.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
pub enum FeaAnalysisType {
    /// 2D pin-jointed truss (2 DOF/node: ux, uy).
    #[serde(rename = "truss_2d")]
    Truss2D,
    /// 3D pin-jointed space truss (3 DOF/node: ux, uy, uz).
    #[serde(rename = "truss_3d")]
    Truss3D,
    /// 2D rigid Euler-Bernoulli frame / beam-column (3 DOF/node: ux, uy, rz).
    #[serde(rename = "frame_2d")]
    Frame2D,
    /// 3D rigid Euler-Bernoulli space frame (6 DOF/node: ux, uy, uz, rx, ry, rz).
    #[serde(rename = "frame_3d")]
    Frame3D,
}

impl FeaAnalysisType {
    /// Number of degrees of freedom per node for this analysis type.
    pub fn dofs_per_node(self) -> usize {
        match self {
            FeaAnalysisType::Truss2D => 2,
            FeaAnalysisType::Truss3D => 3,
            FeaAnalysisType::Frame2D => 3,
            FeaAnalysisType::Frame3D => 6,
        }
    }

    /// Maps a local node DOF slot `0..dofs_per_node` to the canonical 6-DOF slot `[ux, uy, uz, rx, ry, rz]`.
    fn canonical_slot(self, local_dof: usize) -> Option<usize> {
        match self {
            FeaAnalysisType::Truss2D => match local_dof {
                0 => Some(0),
                1 => Some(1),
                _ => None,
            },
            FeaAnalysisType::Truss3D => match local_dof {
                0 => Some(0),
                1 => Some(1),
                2 => Some(2),
                _ => None,
            },
            FeaAnalysisType::Frame2D => match local_dof {
                0 => Some(0),
                1 => Some(1),
                2 => Some(5), // rz
                _ => None,
            },
            FeaAnalysisType::Frame3D => {
                if local_dof < 6 {
                    Some(local_dof)
                } else {
                    None
                }
            }
        }
    }
}

/// Structural node definition in consistent units (e.g. mm/N/MPa or m/N/Pa).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FeaNode {
    pub id: String,
    pub position: Vec3,
}

fn default_buckling_k() -> f64 {
    1.0
}

/// 1D truss or Euler-Bernoulli frame element connecting two nodes.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FeaElement {
    pub id: String,
    pub start_node: String,
    pub end_node: String,
    /// Young's modulus `E` (stress units: MPa if length in mm & force in N, or Pa if m & N).
    pub youngs_modulus: f64,
    /// Cross-sectional area `A` (length^2).
    pub area: f64,
    /// Shear modulus `G` (optional; defaults to `E / 2.6` for 3D frames).
    #[serde(default)]
    pub shear_modulus: Option<f64>,
    /// Second moment of area `Iz` for bending in local XY plane (also used for 2D frame & buckling).
    #[serde(default)]
    pub moment_of_inertia_z: Option<f64>,
    /// Second moment of area `Iy` for out-of-plane bending in local XZ plane (3D frame & buckling).
    #[serde(default)]
    pub moment_of_inertia_y: Option<f64>,
    /// Torsional constant `J` for 3D frames (defaults to `Iy + Iz` if omitted).
    #[serde(default)]
    pub torsional_constant_j: Option<f64>,
    /// Elastic section modulus `Sz = Iz / c_y` for combined bending stress in XY plane.
    #[serde(default)]
    pub section_modulus_z: Option<f64>,
    /// Elastic section modulus `Sy = Iy / c_z` for combined bending stress in XZ plane.
    #[serde(default)]
    pub section_modulus_y: Option<f64>,
    /// Material yield strength `sigma_y` (same stress units as `youngs_modulus`).
    #[serde(default)]
    pub yield_strength: Option<f64>,
    /// Euler buckling effective length factor `K` (1.0 for pin-ended truss members).
    #[serde(default = "default_buckling_k")]
    pub buckling_k_factor: f64,
}

/// Boundary condition (support constraint and optional prescribed displacement) at a node.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct FeaSupport {
    pub node_id: String,
    #[serde(default)]
    pub fix_ux: bool,
    #[serde(default)]
    pub fix_uy: bool,
    #[serde(default)]
    pub fix_uz: bool,
    #[serde(default)]
    pub fix_rx: bool,
    #[serde(default)]
    pub fix_ry: bool,
    #[serde(default)]
    pub fix_rz: bool,
    #[serde(default)]
    pub prescribed_ux: f64,
    #[serde(default)]
    pub prescribed_uy: f64,
    #[serde(default)]
    pub prescribed_uz: f64,
    #[serde(default)]
    pub prescribed_rx: f64,
    #[serde(default)]
    pub prescribed_ry: f64,
    #[serde(default)]
    pub prescribed_rz: f64,
}

impl FeaSupport {
    /// Pin support in 2D (`ux = uy = 0`).
    pub fn pin_2d(node_id: impl Into<String>) -> Self {
        Self {
            node_id: node_id.into(),
            fix_ux: true,
            fix_uy: true,
            ..Self::default()
        }
    }

    /// Roller support in 2D restraining `uy = 0`.
    pub fn roller_y_2d(node_id: impl Into<String>) -> Self {
        Self {
            node_id: node_id.into(),
            fix_uy: true,
            ..Self::default()
        }
    }

    /// Pin support in 3D (`ux = uy = uz = 0`).
    pub fn pin_3d(node_id: impl Into<String>) -> Self {
        Self {
            node_id: node_id.into(),
            fix_ux: true,
            fix_uy: true,
            fix_uz: true,
            ..Self::default()
        }
    }

    /// Fully fixed support in 2D or 3D (all translational & rotational DOFs restrained).
    pub fn fixed_all(node_id: impl Into<String>) -> Self {
        Self {
            node_id: node_id.into(),
            fix_ux: true,
            fix_uy: true,
            fix_uz: true,
            fix_rx: true,
            fix_ry: true,
            fix_rz: true,
            ..Self::default()
        }
    }

    fn fixed_array(&self) -> [bool; 6] {
        [
            self.fix_ux,
            self.fix_uy,
            self.fix_uz,
            self.fix_rx,
            self.fix_ry,
            self.fix_rz,
        ]
    }

    fn prescribed_array(&self) -> [f64; 6] {
        [
            self.prescribed_ux,
            self.prescribed_uy,
            self.prescribed_uz,
            self.prescribed_rx,
            self.prescribed_ry,
            self.prescribed_rz,
        ]
    }
}

/// External concentrated force and/or moment applied at a node.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct FeaNodalLoad {
    pub node_id: String,
    #[serde(default)]
    pub fx: f64,
    #[serde(default)]
    pub fy: f64,
    #[serde(default)]
    pub fz: f64,
    #[serde(default)]
    pub mx: f64,
    #[serde(default)]
    pub my: f64,
    #[serde(default)]
    pub mz: f64,
}

impl FeaNodalLoad {
    fn load_array(&self) -> [f64; 6] {
        [self.fx, self.fy, self.fz, self.mx, self.my, self.mz]
    }
}

/// Complete structural finite element model specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FeaModelSpec {
    pub name: String,
    pub analysis_type: FeaAnalysisType,
    pub nodes: Vec<FeaNode>,
    pub elements: Vec<FeaElement>,
    pub supports: Vec<FeaSupport>,
    pub loads: Vec<FeaNodalLoad>,
}

/// Axial load classification for a structural member.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum MemberForceState {
    Tension,
    Compression,
    ZeroForce,
}

/// Linear solver backend selected during stiffness matrix solution.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum FeaSolverMethod {
    Cholesky,
    GaussianPivoted,
}

/// Solved nodal displacements and support reactions (canonical 6-DOF arrays `[x, y, z, rx, ry, rz]`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FeaNodeResult {
    pub node_id: String,
    pub displacement: [f64; 6],
    pub displacement_mag: f64,
    pub reaction: [f64; 6],
}

/// Solved internal forces, stresses, Euler buckling critical load, and safety factors for one member.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FeaMemberResult {
    pub element_id: String,
    pub start_node: String,
    pub end_node: String,
    pub length: f64,
    /// Axial force `N` (positive = tension, negative = compression).
    pub axial_force: f64,
    pub force_state: MemberForceState,
    /// Axial stress `sigma = N / A`.
    pub axial_stress: f64,
    /// Axial strain `epsilon = delta_L / L`.
    pub axial_strain: f64,
    /// Axial elongation `delta_L`.
    pub elongation: f64,
    /// Peak shear force magnitude across element ends (`0.0` for truss).
    pub max_shear_force: f64,
    /// Peak bending moment magnitude across element ends (`0.0` for truss).
    pub max_bending_moment: f64,
    /// Torsional moment (`0.0` except 3D frame).
    pub torsion_moment: f64,
    /// Peak combined normal stress `|N|/A + |Mz|/Sz + |My|/Sy`.
    pub max_combined_stress: f64,
    /// Euler critical buckling load `P_cr = pi^2 * E * I_min / (K * L)^2` when `I` is provided.
    pub euler_buckling_load: Option<f64>,
    /// Yield safety factor `sigma_y / max_combined_stress` when yield strength is provided and stress > 0.
    pub yield_safety_factor: Option<f64>,
    /// Buckling safety factor `P_cr / |N|` when member is in compression and `I` is provided.
    pub buckling_safety_factor: Option<f64>,
}

/// Global 3D static force & moment equilibrium verification (`sum F = 0`, `sum M = 0`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FeaEquilibriumReport {
    pub sum_fx: f64,
    pub sum_fy: f64,
    pub sum_fz: f64,
    pub sum_mx: f64,
    pub sum_my: f64,
    pub sum_mz: f64,
    pub max_force_residual: f64,
    pub max_moment_residual: f64,
    pub satisfied: bool,
}

/// Complete direct-stiffness FEA solution report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FeaSolutionReport {
    pub name: String,
    pub analysis_type: FeaAnalysisType,
    pub solver_method: FeaSolverMethod,
    pub total_dofs: usize,
    pub free_dofs: usize,
    pub constrained_dofs: usize,
    pub max_displacement: f64,
    pub max_displacement_node: String,
    pub max_axial_tension: f64,
    pub max_axial_compression: f64,
    pub max_abs_stress: f64,
    pub total_strain_energy: f64,
    pub min_yield_safety_factor: Option<f64>,
    pub min_buckling_safety_factor: Option<f64>,
    pub min_overall_safety_factor: Option<f64>,
    pub governing_member_id: Option<String>,
    pub governing_failure_mode: Option<String>,
    pub equilibrium: FeaEquilibriumReport,
    pub nodes: Vec<FeaNodeResult>,
    pub members: Vec<FeaMemberResult>,
}

fn validate_positive_finite(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() || v <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: format!("must be finite and > 0, got {v}"),
        });
    }
    Ok(())
}

fn mat_mul_square(a: &[Vec<f64>], b: &[Vec<f64>]) -> CadResult<Vec<Vec<f64>>> {
    let n = a.len();
    let mut out = vec![vec![0.0; n]; n];
    for i in 0..n {
        let a_row = a
            .get(i)
            .ok_or_else(|| CadError::InvalidGeometry("matrix row out of bounds".to_string()))?;
        for k in 0..n {
            let aik = *a_row.get(k).unwrap_or(&0.0);
            if aik == 0.0 {
                continue;
            }
            let b_row = b
                .get(k)
                .ok_or_else(|| CadError::InvalidGeometry("matrix row out of bounds".to_string()))?;
            if let Some(out_row) = out.get_mut(i) {
                for (j, cell) in out_row.iter_mut().enumerate() {
                    let bkj = *b_row.get(j).unwrap_or(&0.0);
                    *cell += aik * bkj;
                }
            }
        }
    }
    Ok(out)
}

fn mat_transpose(a: &[Vec<f64>]) -> Vec<Vec<f64>> {
    let n = a.len();
    let mut t = vec![vec![0.0; n]; n];
    for (i, row) in a.iter().enumerate() {
        for (j, &val) in row.iter().enumerate() {
            if let Some(tr) = t.get_mut(j) {
                if let Some(slot) = tr.get_mut(i) {
                    *slot = val;
                }
            }
        }
    }
    t
}

fn mat_vec_mul(a: &[Vec<f64>], v: &[f64]) -> Vec<f64> {
    let mut out = vec![0.0; a.len()];
    for (i, row) in a.iter().enumerate() {
        let mut s = 0.0;
        for (j, &val) in row.iter().enumerate() {
            s += val * (*v.get(j).unwrap_or(&0.0));
        }
        if let Some(slot) = out.get_mut(i) {
            *slot = s;
        }
    }
    out
}

type DenseMatrix = Vec<Vec<f64>>;

struct ElementMatrices {
    length: f64,
    k_local: DenseMatrix,
    t_mat: DenseMatrix,
    k_global: DenseMatrix,
}

/// Build local stiffness matrix `k_local` and orthogonal transformation matrix `t_mat` (`u_local = T * u_global`)
/// so that `k_global = T^T * k_local * T`.
fn build_element_matrices(
    analysis_type: FeaAnalysisType,
    el: &FeaElement,
    p1: Vec3,
    p2: Vec3,
) -> CadResult<ElementMatrices> {
    let dx = p2.0 - p1.0;
    let dy = p2.1 - p1.1;
    let dz = match analysis_type {
        FeaAnalysisType::Truss2D | FeaAnalysisType::Frame2D => 0.0,
        FeaAnalysisType::Truss3D | FeaAnalysisType::Frame3D => p2.2 - p1.2,
    };
    let len = (dx * dx + dy * dy + dz * dz).sqrt();
    if !len.is_finite() || len <= 1e-12 {
        return Err(CadError::InvalidGeometry(format!(
            "element `{}` has zero or degenerate length ({len:.3e})",
            el.id
        )));
    }

    let ea_l = el.youngs_modulus * el.area / len;
    if !ea_l.is_finite() || ea_l <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: format!("element.{}.ea_l", el.id),
            reason: "stiffness E*A/L must be positive and finite".to_string(),
        });
    }

    match analysis_type {
        FeaAnalysisType::Truss2D => {
            let c = dx / len;
            let s = dy / len;
            let t = vec![
                vec![c, s, 0.0, 0.0],
                vec![-s, c, 0.0, 0.0],
                vec![0.0, 0.0, c, s],
                vec![0.0, 0.0, -s, c],
            ];
            let mut kl = vec![vec![0.0; 4]; 4];
            if let Some(r) = kl.get_mut(0) {
                if let Some(v) = r.get_mut(0) {
                    *v = ea_l;
                }
                if let Some(v) = r.get_mut(2) {
                    *v = -ea_l;
                }
            }
            if let Some(r) = kl.get_mut(2) {
                if let Some(v) = r.get_mut(0) {
                    *v = -ea_l;
                }
                if let Some(v) = r.get_mut(2) {
                    *v = ea_l;
                }
            }
            let tt = mat_transpose(&t);
            let tmp = mat_mul_square(&tt, &kl)?;
            let kg = mat_mul_square(&tmp, &t)?;
            Ok(ElementMatrices {
                length: len,
                k_local: kl,
                t_mat: t,
                k_global: kg,
            })
        }
        FeaAnalysisType::Truss3D => {
            let lx = dx / len;
            let ly = dy / len;
            let lz = dz / len;
            // Construct right-handed orthonormal local triad [ex, ey, ez]
            let ex = Vec3(lx, ly, lz);
            let ref_v = if ex.2.abs() < 0.999 {
                Vec3(0.0, 0.0, 1.0)
            } else {
                Vec3(0.0, 1.0, 0.0)
            };
            let ey = ref_v.cross(ex).normalized().ok_or_else(|| {
                CadError::InvalidGeometry(format!(
                    "failed to build local basis for 3D truss element `{}`",
                    el.id
                ))
            })?;
            let ez = ex.cross(ey).normalized().ok_or_else(|| {
                CadError::InvalidGeometry(format!(
                    "failed to build local basis for 3D truss element `{}`",
                    el.id
                ))
            })?;
            let r = [[ex.0, ex.1, ex.2], [ey.0, ey.1, ey.2], [ez.0, ez.1, ez.2]];
            let mut t = vec![vec![0.0; 6]; 6];
            for bi in 0..2 {
                let off = bi * 3;
                for (i, r_row) in r.iter().enumerate() {
                    if let Some(row) = t.get_mut(off + i) {
                        for (j, &rv) in r_row.iter().enumerate() {
                            if let Some(slot) = row.get_mut(off + j) {
                                *slot = rv;
                            }
                        }
                    }
                }
            }
            let mut kl = vec![vec![0.0; 6]; 6];
            if let Some(row) = kl.get_mut(0) {
                if let Some(v) = row.get_mut(0) {
                    *v = ea_l;
                }
                if let Some(v) = row.get_mut(3) {
                    *v = -ea_l;
                }
            }
            if let Some(row) = kl.get_mut(3) {
                if let Some(v) = row.get_mut(0) {
                    *v = -ea_l;
                }
                if let Some(v) = row.get_mut(3) {
                    *v = ea_l;
                }
            }
            let tt = mat_transpose(&t);
            let tmp = mat_mul_square(&tt, &kl)?;
            let kg = mat_mul_square(&tmp, &t)?;
            Ok(ElementMatrices {
                length: len,
                k_local: kl,
                t_mat: t,
                k_global: kg,
            })
        }
        FeaAnalysisType::Frame2D => {
            let iz = el
                .moment_of_inertia_z
                .ok_or_else(|| CadError::InvalidParameter {
                    name: format!("element.{}.moment_of_inertia_z", el.id),
                    reason: "required for Frame2D analysis".to_string(),
                })?;
            validate_positive_finite(&format!("element.{}.moment_of_inertia_z", el.id), iz)?;

            let c = dx / len;
            let s = dy / len;
            let t = vec![
                vec![c, s, 0.0, 0.0, 0.0, 0.0],
                vec![-s, c, 0.0, 0.0, 0.0, 0.0],
                vec![0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                vec![0.0, 0.0, 0.0, c, s, 0.0],
                vec![0.0, 0.0, 0.0, -s, c, 0.0],
                vec![0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ];

            let l2 = len * len;
            let l3 = l2 * len;
            let eiz = el.youngs_modulus * iz;
            let k12 = 12.0 * eiz / l3;
            let k6 = 6.0 * eiz / l2;
            let k4 = 4.0 * eiz / len;
            let k2 = 2.0 * eiz / len;

            let kl = vec![
                vec![ea_l, 0.0, 0.0, -ea_l, 0.0, 0.0],
                vec![0.0, k12, k6, 0.0, -k12, k6],
                vec![0.0, k6, k4, 0.0, -k6, k2],
                vec![-ea_l, 0.0, 0.0, ea_l, 0.0, 0.0],
                vec![0.0, -k12, -k6, 0.0, k12, -k6],
                vec![0.0, k6, k2, 0.0, -k6, k4],
            ];
            let tt = mat_transpose(&t);
            let tmp = mat_mul_square(&tt, &kl)?;
            let kg = mat_mul_square(&tmp, &t)?;
            Ok(ElementMatrices {
                length: len,
                k_local: kl,
                t_mat: t,
                k_global: kg,
            })
        }
        FeaAnalysisType::Frame3D => {
            let iz = el
                .moment_of_inertia_z
                .ok_or_else(|| CadError::InvalidParameter {
                    name: format!("element.{}.moment_of_inertia_z", el.id),
                    reason: "required for Frame3D analysis".to_string(),
                })?;
            let iy = el
                .moment_of_inertia_y
                .ok_or_else(|| CadError::InvalidParameter {
                    name: format!("element.{}.moment_of_inertia_y", el.id),
                    reason: "required for Frame3D analysis".to_string(),
                })?;
            validate_positive_finite(&format!("element.{}.moment_of_inertia_z", el.id), iz)?;
            validate_positive_finite(&format!("element.{}.moment_of_inertia_y", el.id), iy)?;

            let g = el.shear_modulus.unwrap_or(el.youngs_modulus / (2.0 * 1.3));
            validate_positive_finite(&format!("element.{}.shear_modulus", el.id), g)?;

            let j_tors = el.torsional_constant_j.unwrap_or(iy + iz);
            validate_positive_finite(&format!("element.{}.torsional_constant_j", el.id), j_tors)?;

            let ex = Vec3(dx / len, dy / len, dz / len);
            let (ey, ez) = if ex.2.abs() < 0.999 {
                let up = Vec3(0.0, 0.0, 1.0);
                let ey = up.cross(ex).normalized().ok_or_else(|| {
                    CadError::InvalidGeometry(format!(
                        "failed to build local basis for Frame3D element `{}`",
                        el.id
                    ))
                })?;
                let ez = ex.cross(ey).normalized().ok_or_else(|| {
                    CadError::InvalidGeometry(format!(
                        "failed to build local basis for Frame3D element `{}`",
                        el.id
                    ))
                })?;
                (ey, ez)
            } else {
                let ref_y = Vec3(0.0, 1.0, 0.0);
                let ez = ex.cross(ref_y).normalized().ok_or_else(|| {
                    CadError::InvalidGeometry(format!(
                        "failed to build vertical local basis for Frame3D element `{}`",
                        el.id
                    ))
                })?;
                let ey = ez.cross(ex).normalized().ok_or_else(|| {
                    CadError::InvalidGeometry(format!(
                        "failed to build vertical local basis for Frame3D element `{}`",
                        el.id
                    ))
                })?;
                (ey, ez)
            };

            let r = [[ex.0, ex.1, ex.2], [ey.0, ey.1, ey.2], [ez.0, ez.1, ez.2]];
            let mut t = vec![vec![0.0; 12]; 12];
            for bi in 0..4 {
                let off = bi * 3;
                for (i, r_row) in r.iter().enumerate() {
                    if let Some(row) = t.get_mut(off + i) {
                        for (j, &rv) in r_row.iter().enumerate() {
                            if let Some(slot) = row.get_mut(off + j) {
                                *slot = rv;
                            }
                        }
                    }
                }
            }

            let l2 = len * len;
            let l3 = l2 * len;
            let gj_l = g * j_tors / len;
            let eiz = el.youngs_modulus * iz;
            let eiy = el.youngs_modulus * iy;

            let kz12 = 12.0 * eiz / l3;
            let kz6 = 6.0 * eiz / l2;
            let kz4 = 4.0 * eiz / len;
            let kz2 = 2.0 * eiz / len;

            let ky12 = 12.0 * eiy / l3;
            let ky6 = 6.0 * eiy / l2;
            let ky4 = 4.0 * eiy / len;
            let ky2 = 2.0 * eiy / len;

            // Local DOF order: [u1, v1, w1, rx1, ry1, rz1, u2, v2, w2, rx2, ry2, rz2]
            let mut kl = vec![vec![0.0; 12]; 12];
            let set_sym = |m: &mut [Vec<f64>], r_idx: usize, c_idx: usize, val: f64| {
                if let Some(row) = m.get_mut(r_idx) {
                    if let Some(slot) = row.get_mut(c_idx) {
                        *slot = val;
                    }
                }
                if let Some(row) = m.get_mut(c_idx) {
                    if let Some(slot) = row.get_mut(r_idx) {
                        *slot = val;
                    }
                }
            };

            // Axial (0, 6)
            set_sym(&mut kl, 0, 0, ea_l);
            set_sym(&mut kl, 6, 6, ea_l);
            set_sym(&mut kl, 0, 6, -ea_l);

            // Torsion (3, 9)
            set_sym(&mut kl, 3, 3, gj_l);
            set_sym(&mut kl, 9, 9, gj_l);
            set_sym(&mut kl, 3, 9, -gj_l);

            // Bending in XY plane: v (1, 7) and rz (5, 11) with dv/dx = +rz
            set_sym(&mut kl, 1, 1, kz12);
            set_sym(&mut kl, 1, 5, kz6);
            set_sym(&mut kl, 1, 7, -kz12);
            set_sym(&mut kl, 1, 11, kz6);
            set_sym(&mut kl, 5, 5, kz4);
            set_sym(&mut kl, 5, 7, -kz6);
            set_sym(&mut kl, 5, 11, kz2);
            set_sym(&mut kl, 7, 7, kz12);
            set_sym(&mut kl, 7, 11, -kz6);
            set_sym(&mut kl, 11, 11, kz4);

            // Bending in XZ plane: w (2, 8) and ry (4, 10) with dw/dx = -ry
            set_sym(&mut kl, 2, 2, ky12);
            set_sym(&mut kl, 2, 4, -ky6);
            set_sym(&mut kl, 2, 8, -ky12);
            set_sym(&mut kl, 2, 10, -ky6);
            set_sym(&mut kl, 4, 4, ky4);
            set_sym(&mut kl, 4, 8, ky6);
            set_sym(&mut kl, 4, 10, ky2);
            set_sym(&mut kl, 8, 8, ky12);
            set_sym(&mut kl, 8, 10, ky6);
            set_sym(&mut kl, 10, 10, ky4);

            let tt = mat_transpose(&t);
            let tmp = mat_mul_square(&tt, &kl)?;
            let kg = mat_mul_square(&tmp, &t)?;
            Ok(ElementMatrices {
                length: len,
                k_local: kl,
                t_mat: t,
                k_global: kg,
            })
        }
    }
}

/// Diagonally equilibrated Cholesky solver for SPD stiffness matrices.
/// Returns `Ok(x)` if `A` is strictly positive definite (all equilibrated pivots > `1e-10`),
/// or `Err` if singular / non-SPD (unconstrained mechanism).
fn solve_spd_equilibrated_cholesky(a: &[Vec<f64>], b: &[f64]) -> CadResult<Vec<f64>> {
    let n = b.len();
    if n == 0 {
        return Ok(Vec::new());
    }
    if a.len() != n {
        return Err(CadError::InvalidGeometry(
            "stiffness matrix dimension mismatch".to_string(),
        ));
    }

    let mut diag_scale = vec![0.0; n];
    for i in 0..n {
        let dii = a.get(i).and_then(|r| r.get(i)).copied().unwrap_or(0.0);
        if !dii.is_finite() || dii <= 1e-15 {
            return Err(CadError::InvalidGeometry(format!(
                "singular stiffness matrix: zero or non-positive diagonal at free DOF {i} (unconstrained mechanism)"
            )));
        }
        if let Some(slot) = diag_scale.get_mut(i) {
            *slot = 1.0 / dii.sqrt();
        }
    }

    // Equilibrated symmetric matrix A_hat = D * A * D has unit diagonal.
    let mut l = vec![vec![0.0; n]; n];
    for i in 0..n {
        let si = *diag_scale.get(i).unwrap_or(&1.0);
        for j in 0..=i {
            let sj = *diag_scale.get(j).unwrap_or(&1.0);
            let aij = a.get(i).and_then(|r| r.get(j)).copied().unwrap_or(0.0) * si * sj;
            let mut sum = aij;
            for k in 0..j {
                let lik = l.get(i).and_then(|r| r.get(k)).copied().unwrap_or(0.0);
                let ljk = l.get(j).and_then(|r| r.get(k)).copied().unwrap_or(0.0);
                sum -= lik * ljk;
            }
            if i == j {
                if !sum.is_finite() || sum <= 1e-10 {
                    return Err(CadError::InvalidGeometry(format!(
                        "singular or unstable structure: Cholesky pivot {sum:.3e} <= 1e-10 at free DOF {i}"
                    )));
                }
                if let Some(row) = l.get_mut(i) {
                    if let Some(slot) = row.get_mut(i) {
                        *slot = sum.sqrt();
                    }
                }
            } else {
                let ljj = l.get(j).and_then(|r| r.get(j)).copied().unwrap_or(0.0);
                if ljj.abs() <= 1e-15 {
                    return Err(CadError::InvalidGeometry(
                        "singular stiffness matrix during Cholesky factorization".to_string(),
                    ));
                }
                if let Some(row) = l.get_mut(i) {
                    if let Some(slot) = row.get_mut(j) {
                        *slot = sum / ljj;
                    }
                }
            }
        }
    }

    // Forward substitution: L * y = D * b
    let mut y = vec![0.0; n];
    for i in 0..n {
        let mut sum = (*b.get(i).unwrap_or(&0.0)) * (*diag_scale.get(i).unwrap_or(&1.0));
        if let Some(row) = l.get(i) {
            for j in 0..i {
                sum -= (*row.get(j).unwrap_or(&0.0)) * (*y.get(j).unwrap_or(&0.0));
            }
            let lii = *row.get(i).unwrap_or(&0.0);
            let val = sum / lii;
            if !val.is_finite() {
                return Err(CadError::InvalidGeometry(
                    "non-finite intermediate value in Cholesky forward solve".to_string(),
                ));
            }
            if let Some(slot) = y.get_mut(i) {
                *slot = val;
            }
        }
    }

    // Back substitution: L^T * z = y
    let mut z = vec![0.0; n];
    for i in (0..n).rev() {
        let mut sum = *y.get(i).unwrap_or(&0.0);
        for j in (i + 1)..n {
            let lji = l.get(j).and_then(|r| r.get(i)).copied().unwrap_or(0.0);
            sum -= lji * (*z.get(j).unwrap_or(&0.0));
        }
        let lii = l.get(i).and_then(|r| r.get(i)).copied().unwrap_or(0.0);
        let val = sum / lii;
        if !val.is_finite() {
            return Err(CadError::InvalidGeometry(
                "non-finite value in Cholesky back substitution".to_string(),
            ));
        }
        if let Some(slot) = z.get_mut(i) {
            *slot = val;
        }
    }

    // Unscale: x = D * z
    let mut x = vec![0.0; n];
    for i in 0..n {
        let val = (*diag_scale.get(i).unwrap_or(&1.0)) * (*z.get(i).unwrap_or(&0.0));
        if !val.is_finite() {
            return Err(CadError::InvalidGeometry(
                "non-finite displacement solution".to_string(),
            ));
        }
        if let Some(slot) = x.get_mut(i) {
            *slot = val;
        }
    }

    Ok(x)
}

/// Solve a 2D or 3D Truss / Frame structural model using the Direct-Stiffness Finite Element Method.
pub fn solve_fea_model(spec: &FeaModelSpec) -> CadResult<FeaSolutionReport> {
    if spec.nodes.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "nodes".to_string(),
            reason: "FEA model must contain at least 2 nodes".to_string(),
        });
    }
    if spec.nodes.len() > MAX_FEA_NODES {
        return Err(CadError::InvalidParameter {
            name: "nodes".to_string(),
            reason: format!(
                "node count {} exceeds limit {MAX_FEA_NODES}",
                spec.nodes.len()
            ),
        });
    }
    if spec.elements.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "elements".to_string(),
            reason: "FEA model must contain at least 1 element".to_string(),
        });
    }
    if spec.elements.len() > MAX_FEA_ELEMENTS {
        return Err(CadError::InvalidParameter {
            name: "elements".to_string(),
            reason: format!(
                "element count {} exceeds limit {MAX_FEA_ELEMENTS}",
                spec.elements.len()
            ),
        });
    }

    let dpn = spec.analysis_type.dofs_per_node();
    let total_dofs = spec.nodes.len() * dpn;
    if total_dofs > MAX_FEA_DOFS {
        return Err(CadError::InvalidParameter {
            name: "total_dofs".to_string(),
            reason: format!("total DOFs {total_dofs} exceeds limit {MAX_FEA_DOFS}"),
        });
    }

    // Validate nodes & build deterministic lookup map
    let mut node_index: BTreeMap<String, usize> = BTreeMap::new();
    for (idx, n) in spec.nodes.iter().enumerate() {
        if n.id.trim().is_empty() {
            return Err(CadError::InvalidParameter {
                name: "node.id".to_string(),
                reason: "node ID must not be empty".to_string(),
            });
        }
        if !n.position.is_finite() {
            return Err(CadError::InvalidParameter {
                name: format!("node.{}.position", n.id),
                reason: "coordinates must be finite".to_string(),
            });
        }
        if node_index.insert(n.id.clone(), idx).is_some() {
            return Err(CadError::InvalidParameter {
                name: "node.id".to_string(),
                reason: format!("duplicate node ID `{}`", n.id),
            });
        }
    }

    // Validate elements & precompute element stiffness matrices
    let mut seen_el_ids: BTreeMap<String, ()> = BTreeMap::new();
    struct PreparedElement {
        idx: usize,
        n1: usize,
        n2: usize,
        length: f64,
        k_local: Vec<Vec<f64>>,
        t_mat: Vec<Vec<f64>>,
        k_global: Vec<Vec<f64>>,
    }
    let mut prepared: Vec<PreparedElement> = Vec::with_capacity(spec.elements.len());

    for (idx, el) in spec.elements.iter().enumerate() {
        if el.id.trim().is_empty() {
            return Err(CadError::InvalidParameter {
                name: "element.id".to_string(),
                reason: "element ID must not be empty".to_string(),
            });
        }
        if seen_el_ids.insert(el.id.clone(), ()).is_some() {
            return Err(CadError::InvalidParameter {
                name: "element.id".to_string(),
                reason: format!("duplicate element ID `{}`", el.id),
            });
        }
        validate_positive_finite(
            &format!("element.{}.youngs_modulus", el.id),
            el.youngs_modulus,
        )?;
        validate_positive_finite(&format!("element.{}.area", el.id), el.area)?;
        validate_positive_finite(
            &format!("element.{}.buckling_k_factor", el.id),
            el.buckling_k_factor,
        )?;
        if let Some(sy) = el.yield_strength {
            validate_positive_finite(&format!("element.{}.yield_strength", el.id), sy)?;
        }
        if let Some(iz) = el.moment_of_inertia_z {
            validate_positive_finite(&format!("element.{}.moment_of_inertia_z", el.id), iz)?;
        }
        if let Some(iy) = el.moment_of_inertia_y {
            validate_positive_finite(&format!("element.{}.moment_of_inertia_y", el.id), iy)?;
        }
        if let Some(sz) = el.section_modulus_z {
            validate_positive_finite(&format!("element.{}.section_modulus_z", el.id), sz)?;
        }
        if let Some(sy_m) = el.section_modulus_y {
            validate_positive_finite(&format!("element.{}.section_modulus_y", el.id), sy_m)?;
        }

        let &n1 = node_index.get(&el.start_node).ok_or_else(|| {
            CadError::NodeNotFound(format!(
                "element `{}` references unknown start_node `{}`",
                el.id, el.start_node
            ))
        })?;
        let &n2 = node_index.get(&el.end_node).ok_or_else(|| {
            CadError::NodeNotFound(format!(
                "element `{}` references unknown end_node `{}`",
                el.id, el.end_node
            ))
        })?;
        if n1 == n2 {
            return Err(CadError::InvalidGeometry(format!(
                "element `{}` connects node `{}` to itself",
                el.id, el.start_node
            )));
        }

        let p1 = spec
            .nodes
            .get(n1)
            .map(|n| n.position)
            .ok_or_else(|| CadError::NodeNotFound(el.start_node.clone()))?;
        let p2 = spec
            .nodes
            .get(n2)
            .map(|n| n.position)
            .ok_or_else(|| CadError::NodeNotFound(el.end_node.clone()))?;

        let em = build_element_matrices(spec.analysis_type, el, p1, p2)?;
        prepared.push(PreparedElement {
            idx,
            n1,
            n2,
            length: em.length,
            k_local: em.k_local,
            t_mat: em.t_mat,
            k_global: em.k_global,
        });
    }

    // Assemble global stiffness matrix K
    let mut k_global_full = vec![vec![0.0; total_dofs]; total_dofs];
    for pe in &prepared {
        let mut dof_map = Vec::with_capacity(2 * dpn);
        for d in 0..dpn {
            dof_map.push(pe.n1 * dpn + d);
        }
        for d in 0..dpn {
            dof_map.push(pe.n2 * dpn + d);
        }
        for (a_local, &a_glob) in dof_map.iter().enumerate() {
            if let (Some(ke_row), Some(kg_row)) =
                (pe.k_global.get(a_local), k_global_full.get_mut(a_glob))
            {
                for (b_local, &b_glob) in dof_map.iter().enumerate() {
                    if let (Some(&val), Some(slot)) = (ke_row.get(b_local), kg_row.get_mut(b_glob))
                    {
                        *slot += val;
                    }
                }
            }
        }
    }

    // Process supports (boundary conditions)
    let mut is_fixed = vec![false; total_dofs];
    let mut prescribed = vec![0.0; total_dofs];
    for sup in &spec.supports {
        let &ni = node_index.get(&sup.node_id).ok_or_else(|| {
            CadError::NodeNotFound(format!("support references unknown node `{}`", sup.node_id))
        })?;
        let fix_arr = sup.fixed_array();
        let pres_arr = sup.prescribed_array();
        for &pv in &pres_arr {
            if !pv.is_finite() {
                return Err(CadError::InvalidParameter {
                    name: format!("support.{}.prescribed", sup.node_id),
                    reason: "prescribed displacement must be finite".to_string(),
                });
            }
        }
        for local_d in 0..dpn {
            if let Some(canon) = spec.analysis_type.canonical_slot(local_d) {
                let gdof = ni * dpn + local_d;
                if fix_arr[canon] {
                    if let Some(slot) = is_fixed.get_mut(gdof) {
                        *slot = true;
                    }
                    if let Some(slot) = prescribed.get_mut(gdof) {
                        *slot = pres_arr[canon];
                    }
                }
            }
        }
    }

    // Process nodal loads into global force vector F and canonical 6-DOF external load array
    let mut f_global = vec![0.0; total_dofs];
    let mut ext_loads_6 = vec![[0.0; 6]; spec.nodes.len()];
    for ld in &spec.loads {
        let &ni = node_index.get(&ld.node_id).ok_or_else(|| {
            CadError::NodeNotFound(format!("load references unknown node `{}`", ld.node_id))
        })?;
        let arr = ld.load_array();
        for &lv in &arr {
            if !lv.is_finite() {
                return Err(CadError::InvalidParameter {
                    name: format!("load.{}", ld.node_id),
                    reason: "nodal load component must be finite".to_string(),
                });
            }
        }
        for local_d in 0..dpn {
            if let Some(canon) = spec.analysis_type.canonical_slot(local_d) {
                let gdof = ni * dpn + local_d;
                if let Some(slot) = f_global.get_mut(gdof) {
                    *slot += arr[canon];
                }
                if let Some(node_ext) = ext_loads_6.get_mut(ni) {
                    node_ext[canon] += arr[canon];
                }
            }
        }
    }

    // Partition DOFs into free vs constrained
    let mut free_dofs_idx: Vec<usize> = Vec::new();
    let mut fixed_dofs_idx: Vec<usize> = Vec::new();
    for (gdof, &fixed) in is_fixed.iter().enumerate() {
        if fixed {
            fixed_dofs_idx.push(gdof);
        } else {
            free_dofs_idx.push(gdof);
        }
    }

    if fixed_dofs_idx.is_empty() {
        return Err(CadError::InvalidGeometry(
            "FEA model has no boundary supports (unconstrained rigid body mechanism)".to_string(),
        ));
    }

    // Assemble reduced system: K_ff * u_f = F_f - K_fp * u_p
    let nf = free_dofs_idx.len();
    let mut k_ff = vec![vec![0.0; nf]; nf];
    let mut rhs_f = vec![0.0; nf];

    for (ri, &gdof_r) in free_dofs_idx.iter().enumerate() {
        let mut rhs_val = *f_global.get(gdof_r).unwrap_or(&0.0);
        if let Some(k_row) = k_global_full.get(gdof_r) {
            for &gdof_p in &fixed_dofs_idx {
                let up = *prescribed.get(gdof_p).unwrap_or(&0.0);
                if up != 0.0 {
                    rhs_val -= (*k_row.get(gdof_p).unwrap_or(&0.0)) * up;
                }
            }
            if let Some(kff_row) = k_ff.get_mut(ri) {
                for (ci, &gdof_c) in free_dofs_idx.iter().enumerate() {
                    if let Some(slot) = kff_row.get_mut(ci) {
                        *slot = *k_row.get(gdof_c).unwrap_or(&0.0);
                    }
                }
            }
        }
        if let Some(slot) = rhs_f.get_mut(ri) {
            *slot = rhs_val;
        }
    }

    // Solve K_ff * u_f = rhs_f using diagonally equilibrated Cholesky
    let u_f = solve_spd_equilibrated_cholesky(&k_ff, &rhs_f)?;
    let solver_method = FeaSolverMethod::Cholesky;

    // Verify linear solver residual
    let ku_f = mat_vec_mul(&k_ff, &u_f);
    let mut max_lin_res = 0.0f64;
    let mut rhs_norm = 0.0f64;
    for i in 0..nf {
        let rv = *rhs_f.get(i).unwrap_or(&0.0);
        let kv = *ku_f.get(i).unwrap_or(&0.0);
        max_lin_res = max_lin_res.max((kv - rv).abs());
        rhs_norm = rhs_norm.max(rv.abs());
    }
    let lin_tol = 1e-6 * rhs_norm.max(1.0);
    if !max_lin_res.is_finite() || max_lin_res > lin_tol {
        return Err(CadError::InvalidGeometry(format!(
            "FEA linear solver residual {max_lin_res:.3e} exceeds tolerance {lin_tol:.3e} (ill-conditioned structure)"
        )));
    }

    // Reconstruct full displacement vector u
    let mut u_full = vec![0.0; total_dofs];
    for (ri, &gdof) in free_dofs_idx.iter().enumerate() {
        if let Some(slot) = u_full.get_mut(gdof) {
            *slot = *u_f.get(ri).unwrap_or(&0.0);
        }
    }
    for &gdof in &fixed_dofs_idx {
        if let Some(slot) = u_full.get_mut(gdof) {
            *slot = *prescribed.get(gdof).unwrap_or(&0.0);
        }
    }

    // Compute exact global nodal reactions R = K * u - F
    let ku_full = mat_vec_mul(&k_global_full, &u_full);
    let mut reactions_full = vec![0.0; total_dofs];
    let mut total_strain_energy = 0.0f64;
    for i in 0..total_dofs {
        let kui = *ku_full.get(i).unwrap_or(&0.0);
        let fi = *f_global.get(i).unwrap_or(&0.0);
        let ui = *u_full.get(i).unwrap_or(&0.0);
        total_strain_energy += 0.5 * ui * kui;
        if let Some(slot) = reactions_full.get_mut(i) {
            *slot = if *is_fixed.get(i).unwrap_or(&false) {
                kui - fi
            } else {
                0.0
            };
        }
    }

    // Build per-node results & check 3D global static equilibrium (sum F = 0, sum M = 0)
    let mut node_results: Vec<FeaNodeResult> = Vec::with_capacity(spec.nodes.len());
    let mut max_displacement = 0.0f64;
    let mut max_displacement_node = spec.nodes.first().map(|n| n.id.clone()).unwrap_or_default();

    let mut sum_fx = 0.0f64;
    let mut sum_fy = 0.0f64;
    let mut sum_fz = 0.0f64;
    let mut sum_mx = 0.0f64;
    let mut sum_my = 0.0f64;
    let mut sum_mz = 0.0f64;
    let mut load_force_scale = 0.0f64;
    let mut load_moment_scale = 0.0f64;

    for (ni, node) in spec.nodes.iter().enumerate() {
        let mut disp6 = [0.0; 6];
        let mut react6 = [0.0; 6];
        for local_d in 0..dpn {
            if let Some(canon) = spec.analysis_type.canonical_slot(local_d) {
                let gdof = ni * dpn + local_d;
                disp6[canon] = *u_full.get(gdof).unwrap_or(&0.0);
                react6[canon] = *reactions_full.get(gdof).unwrap_or(&0.0);
            }
        }
        let dmag = (disp6[0] * disp6[0] + disp6[1] * disp6[1] + disp6[2] * disp6[2]).sqrt();
        if dmag > max_displacement {
            max_displacement = dmag;
            max_displacement_node = node.id.clone();
        }

        let ext = *ext_loads_6.get(ni).unwrap_or(&[0.0; 6]);
        let net_f = Vec3(ext[0] + react6[0], ext[1] + react6[1], ext[2] + react6[2]);
        let net_m = Vec3(ext[3] + react6[3], ext[4] + react6[4], ext[5] + react6[5]);
        let pos = match spec.analysis_type {
            FeaAnalysisType::Truss2D | FeaAnalysisType::Frame2D => {
                Vec3(node.position.0, node.position.1, 0.0)
            }
            FeaAnalysisType::Truss3D | FeaAnalysisType::Frame3D => node.position,
        };
        let r_cross_f = pos.cross(net_f);

        sum_fx += net_f.0;
        sum_fy += net_f.1;
        sum_fz += net_f.2;
        sum_mx += r_cross_f.0 + net_m.0;
        sum_my += r_cross_f.1 + net_m.1;
        sum_mz += r_cross_f.2 + net_m.2;

        let ext_f_mag = (ext[0].abs() + ext[1].abs() + ext[2].abs())
            + (react6[0].abs() + react6[1].abs() + react6[2].abs());
        load_force_scale = load_force_scale.max(ext_f_mag);
        let arm = pos.norm().max(1.0);
        load_moment_scale =
            load_moment_scale.max(ext_f_mag * arm + ext[3].abs() + ext[4].abs() + ext[5].abs());

        node_results.push(FeaNodeResult {
            node_id: node.id.clone(),
            displacement: disp6,
            displacement_mag: dmag,
            reaction: react6,
        });
    }

    let max_force_residual = sum_fx.abs().max(sum_fy.abs()).max(sum_fz.abs());
    let max_moment_residual = sum_mx.abs().max(sum_my.abs()).max(sum_mz.abs());
    let force_tol = 1e-6 * load_force_scale.max(1.0);
    let moment_tol = 1e-6 * load_moment_scale.max(1.0);
    let equilibrium = FeaEquilibriumReport {
        sum_fx,
        sum_fy,
        sum_fz,
        sum_mx,
        sum_my,
        sum_mz,
        max_force_residual,
        max_moment_residual,
        satisfied: max_force_residual <= force_tol && max_moment_residual <= moment_tol,
    };

    // Recover per-member forces, stresses, Euler buckling & safety factors
    let mut member_results: Vec<FeaMemberResult> = Vec::with_capacity(prepared.len());
    let mut max_axial_tension = 0.0f64;
    let mut max_axial_compression = 0.0f64;
    let mut max_abs_stress = 0.0f64;
    let mut min_yield_sf: Option<f64> = None;
    let mut min_buckling_sf: Option<f64> = None;
    let mut min_overall_sf: Option<f64> = None;
    let mut governing_member_id: Option<String> = None;
    let mut governing_failure_mode: Option<String> = None;

    for pe in &prepared {
        let el = spec
            .elements
            .get(pe.idx)
            .ok_or_else(|| CadError::InvalidGeometry("element index out of bounds".to_string()))?;

        // Extract element global displacement vector u_e
        let mut u_e_global = Vec::with_capacity(2 * dpn);
        for d in 0..dpn {
            u_e_global.push(*u_full.get(pe.n1 * dpn + d).unwrap_or(&0.0));
        }
        for d in 0..dpn {
            u_e_global.push(*u_full.get(pe.n2 * dpn + d).unwrap_or(&0.0));
        }

        // Transform to local coordinates: u_local = T * u_global, f_local = K_local * u_local
        let u_local = mat_vec_mul(&pe.t_mat, &u_e_global);
        let f_local = mat_vec_mul(&pe.k_local, &u_local);

        let u1_local = *u_local.first().unwrap_or(&0.0);
        let u2_local = *u_local.get(dpn).unwrap_or(&0.0);
        let elongation = u2_local - u1_local;
        let axial_strain = elongation / pe.length;
        // Local node 2 axial force = +N (positive = tension)
        let axial_force = *f_local.get(dpn).unwrap_or(&0.0);
        let axial_stress = axial_force / el.area;

        let force_state = if axial_force > 1e-9 {
            MemberForceState::Tension
        } else if axial_force < -1e-9 {
            MemberForceState::Compression
        } else {
            MemberForceState::ZeroForce
        };

        if axial_force > max_axial_tension {
            max_axial_tension = axial_force;
        }
        if -axial_force > max_axial_compression {
            max_axial_compression = -axial_force;
        }

        let (max_shear_force, max_bending_moment, torsion_moment, bending_stress) =
            match spec.analysis_type {
                FeaAnalysisType::Truss2D | FeaAnalysisType::Truss3D => (0.0, 0.0, 0.0, 0.0),
                FeaAnalysisType::Frame2D => {
                    let v1 = f_local.get(1).copied().unwrap_or(0.0).abs();
                    let m1 = f_local.get(2).copied().unwrap_or(0.0).abs();
                    let v2 = f_local.get(4).copied().unwrap_or(0.0).abs();
                    let m2 = f_local.get(5).copied().unwrap_or(0.0).abs();
                    let max_v = v1.max(v2);
                    let max_m = m1.max(m2);
                    let bs = match el.section_modulus_z {
                        Some(sz) if sz > 0.0 => max_m / sz,
                        _ => 0.0,
                    };
                    (max_v, max_m, 0.0, bs)
                }
                FeaAnalysisType::Frame3D => {
                    let vy1 = f_local.get(1).copied().unwrap_or(0.0);
                    let vz1 = f_local.get(2).copied().unwrap_or(0.0);
                    let tx2 = f_local.get(9).copied().unwrap_or(0.0);
                    let my1 = f_local.get(4).copied().unwrap_or(0.0).abs();
                    let mz1 = f_local.get(5).copied().unwrap_or(0.0).abs();
                    let vy2 = f_local.get(7).copied().unwrap_or(0.0);
                    let vz2 = f_local.get(8).copied().unwrap_or(0.0);
                    let my2 = f_local.get(10).copied().unwrap_or(0.0).abs();
                    let mz2 = f_local.get(11).copied().unwrap_or(0.0).abs();
                    let max_v = (vy1 * vy1 + vz1 * vz1)
                        .sqrt()
                        .max((vy2 * vy2 + vz2 * vz2).sqrt());
                    let max_my = my1.max(my2);
                    let max_mz = mz1.max(mz2);
                    let max_m = (my1 * my1 + mz1 * mz1)
                        .sqrt()
                        .max((my2 * my2 + mz2 * mz2).sqrt());
                    let bs_z = el.section_modulus_z.map(|sz| max_mz / sz).unwrap_or(0.0);
                    let bs_y = el.section_modulus_y.map(|sy| max_my / sy).unwrap_or(0.0);
                    (max_v, max_m, tx2, bs_z + bs_y)
                }
            };

        let max_combined_stress = axial_stress.abs() + bending_stress;
        if max_combined_stress > max_abs_stress {
            max_abs_stress = max_combined_stress;
        }

        // Minimum moment of inertia for Euler buckling P_cr = pi^2 * E * I_min / (K * L)^2
        let i_min = match (el.moment_of_inertia_y, el.moment_of_inertia_z) {
            (Some(iy), Some(iz)) => Some(iy.min(iz)),
            (Some(iy), None) => Some(iy),
            (None, Some(iz)) => Some(iz),
            (None, None) => None,
        };
        let euler_buckling_load = i_min.map(|i_val| {
            let eff_len = el.buckling_k_factor * pe.length;
            PI * PI * el.youngs_modulus * i_val / (eff_len * eff_len)
        });

        let yield_safety_factor = match el.yield_strength {
            Some(sy) if max_combined_stress > 1e-12 => Some(sy / max_combined_stress),
            _ => None,
        };

        let buckling_safety_factor = match euler_buckling_load {
            Some(p_cr) if axial_force < -1e-12 => Some(p_cr / (-axial_force)),
            _ => None,
        };

        if let Some(ysf) = yield_safety_factor {
            if min_yield_sf.map(|v| ysf < v).unwrap_or(true) {
                min_yield_sf = Some(ysf);
            }
            if min_overall_sf.map(|v| ysf < v).unwrap_or(true) {
                min_overall_sf = Some(ysf);
                governing_member_id = Some(el.id.clone());
                governing_failure_mode = Some("yield".to_string());
            }
        }
        if let Some(bsf) = buckling_safety_factor {
            if min_buckling_sf.map(|v| bsf < v).unwrap_or(true) {
                min_buckling_sf = Some(bsf);
            }
            if min_overall_sf.map(|v| bsf < v).unwrap_or(true) {
                min_overall_sf = Some(bsf);
                governing_member_id = Some(el.id.clone());
                governing_failure_mode = Some("euler_buckling".to_string());
            }
        }

        member_results.push(FeaMemberResult {
            element_id: el.id.clone(),
            start_node: el.start_node.clone(),
            end_node: el.end_node.clone(),
            length: pe.length,
            axial_force,
            force_state,
            axial_stress,
            axial_strain,
            elongation,
            max_shear_force,
            max_bending_moment,
            torsion_moment,
            max_combined_stress,
            euler_buckling_load,
            yield_safety_factor,
            buckling_safety_factor,
        });
    }

    Ok(FeaSolutionReport {
        name: spec.name.clone(),
        analysis_type: spec.analysis_type,
        solver_method,
        total_dofs,
        free_dofs: nf,
        constrained_dofs: fixed_dofs_idx.len(),
        max_displacement,
        max_displacement_node,
        max_axial_tension,
        max_axial_compression,
        max_abs_stress,
        total_strain_energy,
        min_yield_safety_factor: min_yield_sf,
        min_buckling_safety_factor: min_buckling_sf,
        min_overall_safety_factor: min_overall_sf,
        governing_member_id,
        governing_failure_mode,
        equilibrium,
        nodes: node_results,
        members: member_results,
    })
}

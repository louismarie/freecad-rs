use crate::error::{CadError, CadResult};
use crate::math::Vec3;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// Maximum nodes permitted in a 3D 6-DOF frame FEA model (DoS / memory guard).
pub const MAX_FRAME_NODES: usize = 1_000;
/// Maximum beam elements permitted in a 3D 6-DOF frame FEA model.
pub const MAX_FRAME_ELEMENTS: usize = 5_000;
/// Maximum total degrees of freedom permitted in a 3D 6-DOF frame FEA model.
pub const MAX_FRAME_DOFS: usize = 6_000;
/// Default number of internal force/moment/stress sampling stations along each beam element.
pub const DEFAULT_FRAME_STATIONS: usize = 21;

fn validate_positive_finite(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() || v <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    Ok(())
}

fn validate_finite(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: "must be finite".to_string(),
        });
    }
    Ok(())
}

fn validate_vec3_finite(name: &str, v: Vec3) -> CadResult<()> {
    if !v.is_finite() {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: "all coordinates must be finite".to_string(),
        });
    }
    Ok(())
}

fn default_shear_factor() -> f64 {
    1.0
}

fn default_stations_per_element() -> usize {
    DEFAULT_FRAME_STATIONS
}

/// Structural 3D node definition in consistent units (e.g., `m / N / Pa` or `mm / N / MPa`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FrameNode {
    pub id: String,
    pub position: Vec3,
}

/// Cross-section geometric properties for a 3D 6-DOF Euler-Bernoulli beam element.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FrameSectionProperties {
    /// Cross-sectional area `A` (length^2).
    pub area: f64,
    /// Second moment of area `Iz` about local Z-axis (bending in local XY plane).
    pub inertia_z: f64,
    /// Second moment of area `Iy` about local Y-axis (bending in local XZ plane).
    pub inertia_y: f64,
    /// Saint-Venant torsional constant `J` (length^4).
    pub torsional_constant_j: f64,
    /// Elastic section modulus `Sz = Iz / c_y` for XY-plane bending stress.
    #[serde(default)]
    pub section_modulus_z: Option<f64>,
    /// Elastic section modulus `Sy = Iy / c_z` for XZ-plane bending stress.
    #[serde(default)]
    pub section_modulus_y: Option<f64>,
    /// Torsional section modulus `Wt = J / r_max` for shear stress due to torque `Tx`.
    #[serde(default)]
    pub torsional_modulus: Option<f64>,
    /// Peak transverse shear stress factor (`1.5` rectangular, `4/3` solid circle, `2.0` thin tube).
    #[serde(default = "default_shear_factor")]
    pub shear_factor: f64,
}

impl FrameSectionProperties {
    /// Solid rectangular cross-section of width `b` (along local Z) and height `h` (along local Y).
    pub fn rectangular(width_z: f64, height_y: f64) -> CadResult<Self> {
        validate_positive_finite("section.width_z", width_z)?;
        validate_positive_finite("section.height_y", height_y)?;
        let area = width_z * height_y;
        let inertia_z = width_z * height_y.powi(3) / 12.0;
        let inertia_y = height_y * width_z.powi(3) / 12.0;
        let (a_long, b_short) = if height_y >= width_z {
            (height_y, width_z)
        } else {
            (width_z, height_y)
        };
        let ratio = b_short / a_long;
        // Roark Saint-Venant rectangular torsion formula
        let j =
            a_long * b_short.powi(3) * (1.0 / 3.0 - 0.21 * ratio * (1.0 - ratio.powi(4) / 12.0));
        let wt = a_long * b_short.powi(2) / (3.0 + 1.8 * ratio);
        Ok(Self {
            area,
            inertia_z,
            inertia_y,
            torsional_constant_j: j,
            section_modulus_z: Some(width_z * height_y * height_y / 6.0),
            section_modulus_y: Some(height_y * width_z * width_z / 6.0),
            torsional_modulus: Some(wt),
            shear_factor: 1.5,
        })
    }

    /// Solid circular shaft cross-section of diameter `d`.
    pub fn circular(diameter: f64) -> CadResult<Self> {
        validate_positive_finite("section.diameter", diameter)?;
        let area = 0.25 * PI * diameter * diameter;
        let i = PI * diameter.powi(4) / 64.0;
        let j = PI * diameter.powi(4) / 32.0;
        let s = PI * diameter.powi(3) / 32.0;
        let wt = PI * diameter.powi(3) / 16.0;
        Ok(Self {
            area,
            inertia_z: i,
            inertia_y: i,
            torsional_constant_j: j,
            section_modulus_z: Some(s),
            section_modulus_y: Some(s),
            torsional_modulus: Some(wt),
            shear_factor: 4.0 / 3.0,
        })
    }

    /// Concentric hollow circular pipe/tube cross-section (`outer_diameter > inner_diameter >= 0`).
    pub fn hollow_circular(outer_diameter: f64, inner_diameter: f64) -> CadResult<Self> {
        validate_positive_finite("section.outer_diameter", outer_diameter)?;
        if !inner_diameter.is_finite() || inner_diameter < 0.0 || inner_diameter >= outer_diameter {
            return Err(CadError::InvalidParameter {
                name: "section.inner_diameter".to_string(),
                reason: "must be finite, >= 0, and strictly smaller than outer_diameter"
                    .to_string(),
            });
        }
        let d_o = outer_diameter;
        let d_i = inner_diameter;
        let area = 0.25 * PI * (d_o * d_o - d_i * d_i);
        let i = PI * (d_o.powi(4) - d_i.powi(4)) / 64.0;
        let j = PI * (d_o.powi(4) - d_i.powi(4)) / 32.0;
        let s = 2.0 * i / d_o;
        let wt = 2.0 * j / d_o;
        Ok(Self {
            area,
            inertia_z: i,
            inertia_y: i,
            torsional_constant_j: j,
            section_modulus_z: Some(s),
            section_modulus_y: Some(s),
            torsional_modulus: Some(wt),
            shear_factor: 2.0,
        })
    }

    /// Symmetric wide-flange I-beam cross-section (web along local Y, flanges parallel to local Z).
    pub fn i_beam(
        flange_width: f64,
        total_height: f64,
        web_thickness: f64,
        flange_thickness: f64,
    ) -> CadResult<Self> {
        validate_positive_finite("section.flange_width", flange_width)?;
        validate_positive_finite("section.total_height", total_height)?;
        validate_positive_finite("section.web_thickness", web_thickness)?;
        validate_positive_finite("section.flange_thickness", flange_thickness)?;
        let web_h = total_height - 2.0 * flange_thickness;
        if web_h <= 0.0 {
            return Err(CadError::InvalidParameter {
                name: "section.flange_thickness".to_string(),
                reason: "2 * flange_thickness must be strictly smaller than total_height"
                    .to_string(),
            });
        }
        if web_thickness >= flange_width {
            return Err(CadError::InvalidParameter {
                name: "section.web_thickness".to_string(),
                reason: "web_thickness must be strictly smaller than flange_width".to_string(),
            });
        }
        let area = 2.0 * flange_width * flange_thickness + web_h * web_thickness;
        let inertia_z = (flange_width * total_height.powi(3)
            - (flange_width - web_thickness) * web_h.powi(3))
            / 12.0;
        let inertia_y =
            (2.0 * flange_thickness * flange_width.powi(3) + web_h * web_thickness.powi(3)) / 12.0;
        let j =
            (2.0 * flange_width * flange_thickness.powi(3) + web_h * web_thickness.powi(3)) / 3.0;
        let t_max = flange_thickness.max(web_thickness);
        Ok(Self {
            area,
            inertia_z,
            inertia_y,
            torsional_constant_j: j,
            section_modulus_z: Some(2.0 * inertia_z / total_height),
            section_modulus_y: Some(2.0 * inertia_y / flange_width),
            torsional_modulus: Some(j / t_max),
            shear_factor: 1.2,
        })
    }

    pub fn validate(&self, prefix: &str) -> CadResult<()> {
        validate_positive_finite(&format!("{prefix}.area"), self.area)?;
        validate_positive_finite(&format!("{prefix}.inertia_z"), self.inertia_z)?;
        validate_positive_finite(&format!("{prefix}.inertia_y"), self.inertia_y)?;
        validate_positive_finite(
            &format!("{prefix}.torsional_constant_j"),
            self.torsional_constant_j,
        )?;
        if let Some(sz) = self.section_modulus_z {
            validate_positive_finite(&format!("{prefix}.section_modulus_z"), sz)?;
        }
        if let Some(sy) = self.section_modulus_y {
            validate_positive_finite(&format!("{prefix}.section_modulus_y"), sy)?;
        }
        if let Some(wt) = self.torsional_modulus {
            validate_positive_finite(&format!("{prefix}.torsional_modulus"), wt)?;
        }
        validate_positive_finite(&format!("{prefix}.shear_factor"), self.shear_factor)?;
        Ok(())
    }
}

/// 3D 6-DOF Euler-Bernoulli beam/frame element connecting two structural nodes.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FrameBeamElement {
    pub id: String,
    pub start_node: String,
    pub end_node: String,
    /// Young's modulus `E`.
    pub youngs_modulus: f64,
    /// Shear modulus `G` (defaults to `E / 2.6`, corresponding to Poisson's ratio `nu = 0.30`).
    #[serde(default)]
    pub shear_modulus: Option<f64>,
    pub section: FrameSectionProperties,
    /// Optional material yield strength `sigma_y` for safety factor computation.
    #[serde(default)]
    pub yield_strength: Option<f64>,
    /// Optional reference vector defining the local `+Z` orientation plane.
    #[serde(default)]
    pub ref_up: Option<Vec3>,
    /// Optional cross-section roll angle (degrees) about the element longitudinal `+X` axis.
    #[serde(default)]
    pub roll_angle_deg: f64,
}

/// Boundary condition (support constraint + optional prescribed displacements) at a 6-DOF node.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FrameSupport {
    pub node_id: String,
    /// Constraint flags `[ux, uy, uz, rx, ry, rz]`.
    pub fixed_dofs: [bool; 6],
    /// Prescribed displacements/rotations `[ux, uy, uz, rx, ry, rz]` for constrained DOFs.
    #[serde(default)]
    pub prescribed: [f64; 6],
}

impl FrameSupport {
    /// Fully clamped (fixed) 6-DOF support (`ux=uy=uz=rx=ry=rz=0`).
    pub fn fixed(node_id: impl Into<String>) -> Self {
        Self {
            node_id: node_id.into(),
            fixed_dofs: [true; 6],
            prescribed: [0.0; 6],
        }
    }

    /// 3D spherical pinned (hinged) support (`ux=uy=uz=0`, rotations free).
    pub fn pinned(node_id: impl Into<String>) -> Self {
        Self {
            node_id: node_id.into(),
            fixed_dofs: [true, true, true, false, false, false],
            prescribed: [0.0; 6],
        }
    }

    /// 3D pinned support with torsion (`rx`) restrained (useful for 1D beam benchmarks along X).
    pub fn pinned_with_torsion_lock(node_id: impl Into<String>) -> Self {
        Self {
            node_id: node_id.into(),
            fixed_dofs: [true, true, true, true, false, false],
            prescribed: [0.0; 6],
        }
    }

    /// Roller support constraining global `X` translation only (`ux=0`).
    pub fn roller_x(node_id: impl Into<String>) -> Self {
        Self {
            node_id: node_id.into(),
            fixed_dofs: [true, false, false, false, false, false],
            prescribed: [0.0; 6],
        }
    }

    /// Roller support constraining global `Y` translation only (`uy=0`).
    pub fn roller_y(node_id: impl Into<String>) -> Self {
        Self {
            node_id: node_id.into(),
            fixed_dofs: [false, true, false, false, false, false],
            prescribed: [0.0; 6],
        }
    }

    /// Roller support constraining global `Z` translation only (`uz=0`).
    pub fn roller_z(node_id: impl Into<String>) -> Self {
        Self {
            node_id: node_id.into(),
            fixed_dofs: [false, false, true, false, false, false],
            prescribed: [0.0; 6],
        }
    }

    /// Roller support allowing longitudinal `X` expansion while restraining transverse `Y, Z` and torsion `rx`.
    pub fn roller_yz(node_id: impl Into<String>) -> Self {
        Self {
            node_id: node_id.into(),
            fixed_dofs: [false, true, true, true, false, false],
            prescribed: [0.0; 6],
        }
    }

    /// Custom per-DOF support with optional prescribed displacements/rotations.
    pub fn custom(node_id: impl Into<String>, fixed_dofs: [bool; 6], prescribed: [f64; 6]) -> Self {
        Self {
            node_id: node_id.into(),
            fixed_dofs,
            prescribed,
        }
    }
}

fn default_vec3_zero() -> Vec3 {
    Vec3::ZERO
}

/// Concentrated external point force and moment vector applied at a node in global coordinates.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FrameNodalLoad {
    pub node_id: String,
    #[serde(default = "default_vec3_zero")]
    pub force: Vec3,
    #[serde(default = "default_vec3_zero")]
    pub moment: Vec3,
}

/// Coordinate system for distributed beam loads.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum LoadCoordSystem {
    /// Global `(X, Y, Z)` structural coordinates.
    #[default]
    Global,
    /// Element local `(x_axial, y_transverse, z_transverse)` coordinates.
    Local,
}

/// Uniformly distributed load (UDL, force per unit length) applied along a beam element.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FrameDistributedLoad {
    pub element_id: String,
    /// Distributed force vector `(wx, wy, wz)` per unit length.
    pub load_per_length: Vec3,
    #[serde(default)]
    pub coord_system: LoadCoordSystem,
}

/// Complete 3D 6-DOF Euler-Bernoulli frame/beam FEA model specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FrameFeaModelSpec {
    pub name: String,
    pub nodes: Vec<FrameNode>,
    pub elements: Vec<FrameBeamElement>,
    pub supports: Vec<FrameSupport>,
    #[serde(default)]
    pub nodal_loads: Vec<FrameNodalLoad>,
    #[serde(default)]
    pub distributed_loads: Vec<FrameDistributedLoad>,
    /// Number of envelope sampling stations per element (`>= 3`, default `21`).
    #[serde(default = "default_stations_per_element")]
    pub stations_per_element: usize,
}

/// Solved 6-DOF displacement, rotation, and reaction result for a single structural node.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FrameNodeResult {
    pub node_id: String,
    pub displacement: Vec3,
    pub rotation: Vec3,
    pub displacement_magnitude: f64,
    pub rotation_magnitude: f64,
    pub reaction_force: Vec3,
    pub reaction_moment: Vec3,
}

/// Internal forces, moments, transverse deflection, and stresses at a station `x` along a beam.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FrameElementStation {
    pub s_fraction: f64,
    pub x_local: f64,
    /// Internal axial force `N(x)` (positive = tension, negative = compression).
    pub axial_force: f64,
    /// Internal local Y shear force `Vy(x)`.
    pub shear_y: f64,
    /// Internal local Z shear force `Vz(x)`.
    pub shear_z: f64,
    /// Internal torsional moment `Tx(x)`.
    pub torsion: f64,
    /// Internal bending moment `My(x)` (about local Y, bending in XZ plane).
    pub moment_y: f64,
    /// Internal bending moment `Mz(x)` (about local Z, bending in XY plane).
    pub moment_z: f64,
    /// Exact continuous local Y transverse deflection `v(x)` (Hermite + fixed-end UDL particular).
    pub local_disp_y: f64,
    /// Exact continuous local Z transverse deflection `w(x)` (Hermite + fixed-end UDL particular).
    pub local_disp_z: f64,
    /// Combined peak fiber normal stress `|N|/A + |Mz|/Sz + |My|/Sy`.
    pub normal_stress: f64,
    /// Combined shear stress `|Tx|/Wt + k_s * sqrt(Vy^2 + Vz^2) / A`.
    pub shear_stress: f64,
    /// Equivalent von Mises stress `sqrt(sigma^2 + 3 * tau^2)`.
    pub von_mises_stress: f64,
}

/// Solved internal force/moment/deflection/stress envelope for one 3D beam element.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FrameElementResult {
    pub element_id: String,
    pub start_node: String,
    pub end_node: String,
    pub length: f64,
    /// Local element end forces `[Fx1, Fy1, Fz1, Mx1, My1, Mz1]` exerted by start node on element.
    pub local_end_forces_start: [f64; 6],
    /// Local element end forces `[Fx2, Fy2, Fz2, Mx2, My2, Mz2]` exerted by end node on element.
    pub local_end_forces_end: [f64; 6],
    pub max_abs_axial: f64,
    pub max_abs_shear_y: f64,
    pub max_abs_shear_z: f64,
    pub max_abs_torsion: f64,
    pub max_abs_moment_y: f64,
    pub max_abs_moment_z: f64,
    pub max_transverse_deflection: f64,
    pub max_normal_stress: f64,
    pub max_shear_stress: f64,
    pub max_von_mises_stress: f64,
    pub safety_factor: Option<f64>,
    pub stations: Vec<FrameElementStation>,
}

/// Global 6-component static equilibrium verification (`sum F = 0`, `sum M = 0`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FrameEquilibriumReport {
    pub applied_force: Vec3,
    pub reaction_force: Vec3,
    pub residual_force: Vec3,
    pub applied_moment: Vec3,
    pub reaction_moment: Vec3,
    pub residual_moment: Vec3,
    pub max_force_residual: f64,
    pub max_moment_residual: f64,
    pub balanced: bool,
}

/// Full solved 3D 6-DOF Euler-Bernoulli frame FEA solution report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FrameFeaSolutionReport {
    pub name: String,
    pub node_count: usize,
    pub element_count: usize,
    pub total_dofs: usize,
    pub free_dofs: usize,
    pub constrained_dofs: usize,
    pub nodes: Vec<FrameNodeResult>,
    pub elements: Vec<FrameElementResult>,
    pub max_displacement: f64,
    pub max_rotation: f64,
    pub max_von_mises_stress: f64,
    pub min_safety_factor: Option<f64>,
    pub strain_energy: f64,
    pub equilibrium: FrameEquilibriumReport,
}

/// Build the exact 12x12 local stiffness matrix `k_local` for a 3D 6-DOF Euler-Bernoulli beam.
///
/// Local DOF order: `[u1, v1, w1, rx1, ry1, rz1, u2, v2, w2, rx2, ry2, rz2]`.
/// - Axial (`u1, u2`): `EA/L`
/// - Torsion (`rx1, rx2`): `GJ/L`
/// - Local XY bending (`v, rz` with `dv/dx = +rz`): `12 EIz/L^3`, `6 EIz/L^2`, `4 EIz/L`, `2 EIz/L`
/// - Local XZ bending (`w, ry` with `dw/dx = -ry`): `12 EIy/L^3`, `6 EIy/L^2`, `4 EIy/L`, `2 EIy/L`
pub fn local_frame_stiffness_12x12(
    youngs_modulus: f64,
    shear_modulus: f64,
    area: f64,
    inertia_y: f64,
    inertia_z: f64,
    torsional_j: f64,
    length: f64,
) -> CadResult<[[f64; 12]; 12]> {
    validate_positive_finite("youngs_modulus", youngs_modulus)?;
    validate_positive_finite("shear_modulus", shear_modulus)?;
    validate_positive_finite("area", area)?;
    validate_positive_finite("inertia_y", inertia_y)?;
    validate_positive_finite("inertia_z", inertia_z)?;
    validate_positive_finite("torsional_j", torsional_j)?;
    validate_positive_finite("length", length)?;

    let l2 = length * length;
    let l3 = l2 * length;

    let ea_l = youngs_modulus * area / length;
    let gj_l = shear_modulus * torsional_j / length;

    let eiz = youngs_modulus * inertia_z;
    let kz12 = 12.0 * eiz / l3;
    let kz6 = 6.0 * eiz / l2;
    let kz4 = 4.0 * eiz / length;
    let kz2 = 2.0 * eiz / length;

    let eiy = youngs_modulus * inertia_y;
    let ky12 = 12.0 * eiy / l3;
    let ky6 = 6.0 * eiy / l2;
    let ky4 = 4.0 * eiy / length;
    let ky2 = 2.0 * eiy / length;

    let mut k = [[0.0f64; 12]; 12];
    let set_sym = |mat: &mut [[f64; 12]; 12], r: usize, c: usize, val: f64| {
        if let Some(row) = mat.get_mut(r) {
            if let Some(slot) = row.get_mut(c) {
                *slot = val;
            }
        }
        if let Some(row) = mat.get_mut(c) {
            if let Some(slot) = row.get_mut(r) {
                *slot = val;
            }
        }
    };

    // Axial (0, 6)
    set_sym(&mut k, 0, 0, ea_l);
    set_sym(&mut k, 6, 6, ea_l);
    set_sym(&mut k, 0, 6, -ea_l);

    // Torsion (3, 9)
    set_sym(&mut k, 3, 3, gj_l);
    set_sym(&mut k, 9, 9, gj_l);
    set_sym(&mut k, 3, 9, -gj_l);

    // Bending in local XY plane (v: 1,7; rz: 5,11)
    set_sym(&mut k, 1, 1, kz12);
    set_sym(&mut k, 1, 5, kz6);
    set_sym(&mut k, 1, 7, -kz12);
    set_sym(&mut k, 1, 11, kz6);
    set_sym(&mut k, 5, 5, kz4);
    set_sym(&mut k, 5, 7, -kz6);
    set_sym(&mut k, 5, 11, kz2);
    set_sym(&mut k, 7, 7, kz12);
    set_sym(&mut k, 7, 11, -kz6);
    set_sym(&mut k, 11, 11, kz4);

    // Bending in local XZ plane (w: 2,8; ry: 4,10) with dw/dx = -ry
    set_sym(&mut k, 2, 2, ky12);
    set_sym(&mut k, 2, 4, -ky6);
    set_sym(&mut k, 2, 8, -ky12);
    set_sym(&mut k, 2, 10, -ky6);
    set_sym(&mut k, 4, 4, ky4);
    set_sym(&mut k, 4, 8, ky6);
    set_sym(&mut k, 4, 10, ky2);
    set_sym(&mut k, 8, 8, ky12);
    set_sym(&mut k, 8, 10, ky6);
    set_sym(&mut k, 10, 10, ky4);

    Ok(k)
}

/// Result of `frame_rotation_matrix_12x12`: `(T_12x12, R_3x3, element_length)`.
pub type FrameRotationResult = ([[f64; 12]; 12], [[f64; 3]; 3], f64);

/// Build the orthogonal 12x12 direction-cosine rotation matrix `T` (`u_local = T * u_global`),
/// the 3x3 direction-cosine matrix `R`, and element length `L`.
pub fn frame_rotation_matrix_12x12(
    p1: Vec3,
    p2: Vec3,
    ref_up: Option<Vec3>,
    roll_angle_deg: f64,
) -> CadResult<FrameRotationResult> {
    validate_vec3_finite("p1", p1)?;
    validate_vec3_finite("p2", p2)?;
    validate_finite("roll_angle_deg", roll_angle_deg)?;
    if let Some(ru) = ref_up {
        validate_vec3_finite("ref_up", ru)?;
    }

    let delta = Vec3(p2.0 - p1.0, p2.1 - p1.1, p2.2 - p1.2);
    let len = delta.norm();
    if !len.is_finite() || len <= 1e-12 {
        return Err(CadError::InvalidGeometry(format!(
            "beam element has zero or degenerate length ({len:.3e})"
        )));
    }
    let ex = delta.scale(1.0 / len);

    let (ey0, ez0) = if let Some(up_vec) = ref_up {
        let up_norm = up_vec
            .normalized()
            .ok_or_else(|| CadError::InvalidParameter {
                name: "ref_up".to_string(),
                reason: "reference up vector cannot be zero".to_string(),
            })?;
        // Project ref_up orthogonal to ex -> defines local +Z
        let proj = up_norm.dot(ex);
        let z_cand = Vec3(
            up_norm.0 - proj * ex.0,
            up_norm.1 - proj * ex.1,
            up_norm.2 - proj * ex.2,
        );
        let ez = z_cand
            .normalized()
            .ok_or_else(|| CadError::InvalidParameter {
                name: "ref_up".to_string(),
                reason: "ref_up is parallel to beam longitudinal axis".to_string(),
            })?;
        let ey = ez.cross(ex).normalized().ok_or_else(|| {
            CadError::InvalidGeometry("failed to construct local Y axis".to_string())
        })?;
        (ey, ez)
    } else if ex.2.abs() < 0.999 {
        // Horizontal or inclined member: local +Z lies in vertical plane containing global +Z.
        // For beam along +X: ex=(1,0,0), ey=(0,1,0), ez=(0,0,1) -> R = Identity!
        let up = Vec3(0.0, 0.0, 1.0);
        let ey = up.cross(ex).normalized().ok_or_else(|| {
            CadError::InvalidGeometry("failed to construct horizontal local basis".to_string())
        })?;
        let ez = ex.cross(ey).normalized().ok_or_else(|| {
            CadError::InvalidGeometry("failed to construct horizontal local basis".to_string())
        })?;
        (ey, ez)
    } else {
        // Vertical member along ±Z: local +Y aligns with global +Y
        let ref_y = Vec3(0.0, 1.0, 0.0);
        let ez = ex.cross(ref_y).normalized().ok_or_else(|| {
            CadError::InvalidGeometry("failed to construct vertical local basis".to_string())
        })?;
        let ey = ez.cross(ex).normalized().ok_or_else(|| {
            CadError::InvalidGeometry("failed to construct vertical local basis".to_string())
        })?;
        (ey, ez)
    };

    let (ey, ez) = if roll_angle_deg.abs() > 1e-15 {
        let rad = roll_angle_deg.to_radians();
        let (s, c) = rad.sin_cos();
        let ey_r = Vec3(
            c * ey0.0 + s * ez0.0,
            c * ey0.1 + s * ez0.1,
            c * ey0.2 + s * ez0.2,
        );
        let ez_r = Vec3(
            -s * ey0.0 + c * ez0.0,
            -s * ey0.1 + c * ez0.1,
            -s * ey0.2 + c * ez0.2,
        );
        (ey_r, ez_r)
    } else {
        (ey0, ez0)
    };

    let r = [[ex.0, ex.1, ex.2], [ey.0, ey.1, ey.2], [ez.0, ez.1, ez.2]];
    let mut t = [[0.0f64; 12]; 12];
    for block in 0..4 {
        let off = block * 3;
        for (i, r_row) in r.iter().enumerate() {
            if let Some(t_row) = t.get_mut(off + i) {
                for (j, &rv) in r_row.iter().enumerate() {
                    if let Some(slot) = t_row.get_mut(off + j) {
                        *slot = rv;
                    }
                }
            }
        }
    }

    Ok((t, r, len))
}

/// Compute global 12x12 element stiffness matrix `k_global = T^T * k_local * T`.
pub fn global_frame_stiffness_12x12(
    k_local: &[[f64; 12]; 12],
    t: &[[f64; 12]; 12],
) -> [[f64; 12]; 12] {
    // tmp = k_local * T
    let mut tmp = [[0.0f64; 12]; 12];
    for (i, kl_row) in k_local.iter().enumerate() {
        if let Some(tmp_row) = tmp.get_mut(i) {
            for (k_idx, &a) in kl_row.iter().enumerate() {
                if a == 0.0 {
                    continue;
                }
                if let Some(t_row) = t.get(k_idx) {
                    for (j, &b) in t_row.iter().enumerate() {
                        if let Some(slot) = tmp_row.get_mut(j) {
                            *slot += a * b;
                        }
                    }
                }
            }
        }
    }

    // k_global = T^T * tmp
    let mut kg = [[0.0f64; 12]; 12];
    for (k_idx, t_row) in t.iter().enumerate() {
        if let Some(tmp_row) = tmp.get(k_idx) {
            for (i, &ti) in t_row.iter().enumerate() {
                if ti == 0.0 {
                    continue;
                }
                if let Some(kg_row) = kg.get_mut(i) {
                    for (j, &tv) in tmp_row.iter().enumerate() {
                        if let Some(slot) = kg_row.get_mut(j) {
                            *slot += ti * tv;
                        }
                    }
                }
            }
        }
    }
    kg
}

/// Exact consistent equivalent nodal load vector `f_eq_local` (12-DOF) for a uniform distributed
/// load `q_local = (qx, qy, qz)` along a beam of length `L`.
///
/// - Axial `qx`: `[qx*L/2, ..., qx*L/2, ...]`
/// - Local Y transverse `qy`: `[..., qy*L/2, ..., +qy*L^2/12,  ..., qy*L/2, ..., -qy*L^2/12]`
/// - Local Z transverse `qz` (`dw/dx = -ry`): `[..., qz*L/2, ..., -qz*L^2/12, ..., qz*L/2, ..., +qz*L^2/12]`
pub fn uniform_load_equivalent_nodal_12(q_local: Vec3, length: f64) -> [f64; 12] {
    let l2 = length * length;
    [
        0.5 * q_local.0 * length, // u1
        0.5 * q_local.1 * length, // v1
        0.5 * q_local.2 * length, // w1
        0.0,                      // rx1
        -q_local.2 * l2 / 12.0,   // ry1 (dw/dx = -ry)
        q_local.1 * l2 / 12.0,    // rz1 (dv/dx = +rz)
        0.5 * q_local.0 * length, // u2
        0.5 * q_local.1 * length, // v2
        0.5 * q_local.2 * length, // w2
        0.0,                      // rx2
        q_local.2 * l2 / 12.0,    // ry2
        -q_local.1 * l2 / 12.0,   // rz2
    ]
}

fn mat3_mul_vec(r: &[[f64; 3]; 3], v: Vec3) -> Vec3 {
    Vec3(
        r[0][0] * v.0 + r[0][1] * v.1 + r[0][2] * v.2,
        r[1][0] * v.0 + r[1][1] * v.1 + r[1][2] * v.2,
        r[2][0] * v.0 + r[2][1] * v.1 + r[2][2] * v.2,
    )
}

fn mat3_transpose_mul_vec(r: &[[f64; 3]; 3], v: Vec3) -> Vec3 {
    Vec3(
        r[0][0] * v.0 + r[1][0] * v.1 + r[2][0] * v.2,
        r[0][1] * v.0 + r[1][1] * v.1 + r[2][1] * v.2,
        r[0][2] * v.0 + r[1][2] * v.1 + r[2][2] * v.2,
    )
}

fn mat12_mul_vec(m: &[[f64; 12]; 12], v: &[f64; 12]) -> [f64; 12] {
    let mut out = [0.0f64; 12];
    for (i, row) in m.iter().enumerate() {
        let mut s = 0.0;
        for (j, &a) in row.iter().enumerate() {
            if let Some(&b) = v.get(j) {
                s += a * b;
            }
        }
        if let Some(slot) = out.get_mut(i) {
            *slot = s;
        }
    }
    out
}

fn mat12_transpose_mul_vec(m: &[[f64; 12]; 12], v: &[f64; 12]) -> [f64; 12] {
    let mut out = [0.0f64; 12];
    for (i, row) in m.iter().enumerate() {
        let vi = v.get(i).copied().unwrap_or(0.0);
        if vi == 0.0 {
            continue;
        }
        for (j, &a) in row.iter().enumerate() {
            if let Some(slot) = out.get_mut(j) {
                *slot += a * vi;
            }
        }
    }
    out
}

/// Diagonally equilibrated Cholesky solver for SPD stiffness matrices `A * x = b`.
fn solve_spd_equilibrated_cholesky(a: &[Vec<f64>], b: &[f64]) -> CadResult<Vec<f64>> {
    let n = b.len();
    if n == 0 {
        return Ok(Vec::new());
    }

    let mut inv_sqrt_d = vec![0.0f64; n];
    for i in 0..n {
        let diag = a.get(i).and_then(|r| r.get(i)).copied().unwrap_or(0.0);
        if !diag.is_finite() || diag <= 1e-18 {
            return Err(CadError::InvalidGeometry(format!(
                "frame stiffness matrix is singular or unconstrained at free DOF {i} (diagonal={diag:.3e})"
            )));
        }
        if let Some(slot) = inv_sqrt_d.get_mut(i) {
            *slot = 1.0 / diag.sqrt();
        }
    }

    // Build symmetric scaled matrix S = D^(-1/2) A D^(-1/2)
    let mut l = vec![vec![0.0f64; n]; n];
    for i in 0..n {
        let si = inv_sqrt_d.get(i).copied().unwrap_or(1.0);
        for j in 0..=i {
            let sj = inv_sqrt_d.get(j).copied().unwrap_or(1.0);
            let aij = a.get(i).and_then(|r| r.get(j)).copied().unwrap_or(0.0);
            let aji = a.get(j).and_then(|r| r.get(i)).copied().unwrap_or(0.0);
            let mut sum = 0.5 * (aij + aji) * si * sj;
            for k in 0..j {
                let lik = l.get(i).and_then(|r| r.get(k)).copied().unwrap_or(0.0);
                let ljk = l.get(j).and_then(|r| r.get(k)).copied().unwrap_or(0.0);
                sum -= lik * ljk;
            }
            if i == j {
                if !sum.is_finite() || sum <= 1e-11 {
                    return Err(CadError::InvalidGeometry(format!(
                        "frame structure is kinematically unstable or singular (Cholesky pivot {sum:.3e} at free DOF {i})"
                    )));
                }
                if let Some(slot) = l.get_mut(i).and_then(|r| r.get_mut(i)) {
                    *slot = sum.sqrt();
                }
            } else {
                let ljj = l.get(j).and_then(|r| r.get(j)).copied().unwrap_or(1.0);
                if let Some(slot) = l.get_mut(i).and_then(|r| r.get_mut(j)) {
                    *slot = sum / ljj;
                }
            }
        }
    }

    // Forward substitution: L * y = D^(-1/2) * b
    let mut y = vec![0.0f64; n];
    for i in 0..n {
        let bi = b.get(i).copied().unwrap_or(0.0);
        let si = inv_sqrt_d.get(i).copied().unwrap_or(1.0);
        let mut sum = bi * si;
        for j in 0..i {
            let lij = l.get(i).and_then(|r| r.get(j)).copied().unwrap_or(0.0);
            let yj = y.get(j).copied().unwrap_or(0.0);
            sum -= lij * yj;
        }
        let lii = l.get(i).and_then(|r| r.get(i)).copied().unwrap_or(1.0);
        if let Some(slot) = y.get_mut(i) {
            *slot = sum / lii;
        }
    }

    // Backward substitution: L^T * z = y
    let mut z = vec![0.0f64; n];
    for i in (0..n).rev() {
        let mut sum = y.get(i).copied().unwrap_or(0.0);
        for j in (i + 1)..n {
            let lji = l.get(j).and_then(|r| r.get(i)).copied().unwrap_or(0.0);
            let zj = z.get(j).copied().unwrap_or(0.0);
            sum -= lji * zj;
        }
        let lii = l.get(i).and_then(|r| r.get(i)).copied().unwrap_or(1.0);
        if let Some(slot) = z.get_mut(i) {
            *slot = sum / lii;
        }
    }

    // Unscale: x = D^(-1/2) * z
    let mut x = vec![0.0f64; n];
    for i in 0..n {
        let si = inv_sqrt_d.get(i).copied().unwrap_or(1.0);
        let zi = z.get(i).copied().unwrap_or(0.0);
        let xi = si * zi;
        if !xi.is_finite() {
            return Err(CadError::InvalidGeometry(
                "frame FEA solver produced non-finite displacement".to_string(),
            ));
        }
        if let Some(slot) = x.get_mut(i) {
            *slot = xi;
        }
    }
    Ok(x)
}

#[allow(clippy::too_many_arguments)]
fn evaluate_station(
    x: f64,
    len: f64,
    u_local: &[f64; 12],
    f1: &[f64; 6],
    q_local: Vec3,
    e: f64,
    sec: &FrameSectionProperties,
) -> FrameElementStation {
    let xi = (x / len).clamp(0.0, 1.0);
    let xi2 = xi * xi;
    let xi3 = xi2 * xi;

    // Hermite shape functions
    let n1 = 1.0 - 3.0 * xi2 + 2.0 * xi3;
    let n2 = len * (xi - 2.0 * xi2 + xi3);
    let n3 = 3.0 * xi2 - 2.0 * xi3;
    let n4 = len * (-xi2 + xi3);

    // Exact continuous transverse deflections (Hermite + fixed-fixed UDL particular solution)
    let x_rem = len - x;
    let udl_poly = x * x * x_rem * x_rem / 24.0;
    let v_x = n1 * u_local[1]
        + n2 * u_local[5]
        + n3 * u_local[7]
        + n4 * u_local[11]
        + q_local.1 * udl_poly / (e * sec.inertia_z);
    let w_x = n1 * u_local[2] - n2 * u_local[4] + n3 * u_local[8] - n4 * u_local[10]
        + q_local.2 * udl_poly / (e * sec.inertia_y);

    // Exact internal forces & moments by free-body equilibrium of segment [0, x]
    let axial_force = -f1[0] - q_local.0 * x;
    let shear_y = f1[1] + q_local.1 * x;
    let shear_z = f1[2] + q_local.2 * x;
    let torsion = -f1[3];
    let moment_z = -f1[5] + f1[1] * x + 0.5 * q_local.1 * x * x;
    let moment_y = -f1[4] - f1[2] * x - 0.5 * q_local.2 * x * x;

    // Combined stresses
    let mut normal_stress = axial_force.abs() / sec.area;
    if let Some(sz) = sec.section_modulus_z {
        normal_stress += moment_z.abs() / sz;
    }
    if let Some(sy) = sec.section_modulus_y {
        normal_stress += moment_y.abs() / sy;
    }

    let transverse_shear_tau = sec.shear_factor * shear_y.hypot(shear_z) / sec.area;
    let torsion_tau = if let Some(wt) = sec.torsional_modulus {
        torsion.abs() / wt
    } else {
        0.0
    };
    let shear_stress = transverse_shear_tau + torsion_tau;
    let von_mises_stress =
        (normal_stress * normal_stress + 3.0 * shear_stress * shear_stress).sqrt();

    FrameElementStation {
        s_fraction: xi,
        x_local: x,
        axial_force,
        shear_y,
        shear_z,
        torsion,
        moment_y,
        moment_z,
        local_disp_y: v_x,
        local_disp_z: w_x,
        normal_stress,
        shear_stress,
        von_mises_stress,
    }
}

/// Solve a 3D 6-DOF Euler-Bernoulli frame/beam structural model via direct stiffness matrix FEA.
pub fn solve_frame_fea(spec: &FrameFeaModelSpec) -> CadResult<FrameFeaSolutionReport> {
    if spec.nodes.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "nodes".to_string(),
            reason: "frame model must contain at least one node".to_string(),
        });
    }
    if spec.nodes.len() > MAX_FRAME_NODES {
        return Err(CadError::InvalidParameter {
            name: "nodes".to_string(),
            reason: format!(
                "node count {} exceeds MAX_FRAME_NODES ({MAX_FRAME_NODES})",
                spec.nodes.len()
            ),
        });
    }
    if spec.elements.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "elements".to_string(),
            reason: "frame model must contain at least one element".to_string(),
        });
    }
    if spec.elements.len() > MAX_FRAME_ELEMENTS {
        return Err(CadError::InvalidParameter {
            name: "elements".to_string(),
            reason: format!(
                "element count {} exceeds MAX_FRAME_ELEMENTS ({MAX_FRAME_ELEMENTS})",
                spec.elements.len()
            ),
        });
    }
    if spec.stations_per_element < 3 || spec.stations_per_element > 201 {
        return Err(CadError::InvalidParameter {
            name: "stations_per_element".to_string(),
            reason: "must be in range [3, 201]".to_string(),
        });
    }

    let n_dofs = spec.nodes.len() * 6;
    if n_dofs > MAX_FRAME_DOFS {
        return Err(CadError::InvalidParameter {
            name: "total_dofs".to_string(),
            reason: format!("DOF count {n_dofs} exceeds MAX_FRAME_DOFS ({MAX_FRAME_DOFS})"),
        });
    }

    let mut node_index: BTreeMap<String, usize> = BTreeMap::new();
    for (idx, n) in spec.nodes.iter().enumerate() {
        if n.id.trim().is_empty() {
            return Err(CadError::InvalidParameter {
                name: "node.id".to_string(),
                reason: "node ID cannot be empty".to_string(),
            });
        }
        validate_vec3_finite(&format!("node.{}.position", n.id), n.position)?;
        if node_index.insert(n.id.clone(), idx).is_some() {
            return Err(CadError::InvalidParameter {
                name: "node.id".to_string(),
                reason: format!("duplicate node ID `{}`", n.id),
            });
        }
    }

    let mut elem_index: BTreeMap<String, usize> = BTreeMap::new();
    for (idx, el) in spec.elements.iter().enumerate() {
        if el.id.trim().is_empty() {
            return Err(CadError::InvalidParameter {
                name: "element.id".to_string(),
                reason: "element ID cannot be empty".to_string(),
            });
        }
        if elem_index.insert(el.id.clone(), idx).is_some() {
            return Err(CadError::InvalidParameter {
                name: "element.id".to_string(),
                reason: format!("duplicate element ID `{}`", el.id),
            });
        }
        validate_positive_finite(
            &format!("element.{}.youngs_modulus", el.id),
            el.youngs_modulus,
        )?;
        if let Some(g) = el.shear_modulus {
            validate_positive_finite(&format!("element.{}.shear_modulus", el.id), g)?;
        }
        if let Some(sy) = el.yield_strength {
            validate_positive_finite(&format!("element.{}.yield_strength", el.id), sy)?;
        }
        el.section.validate(&format!("element.{}.section", el.id))?;
        if !node_index.contains_key(&el.start_node) {
            return Err(CadError::InvalidParameter {
                name: format!("element.{}.start_node", el.id),
                reason: format!("unknown node `{}`", el.start_node),
            });
        }
        if !node_index.contains_key(&el.end_node) {
            return Err(CadError::InvalidParameter {
                name: format!("element.{}.end_node", el.id),
                reason: format!("unknown node `{}`", el.end_node),
            });
        }
        if el.start_node == el.end_node {
            return Err(CadError::InvalidGeometry(format!(
                "element `{}` connects node `{}` to itself",
                el.id, el.start_node
            )));
        }
    }

    // Accumulate distributed loads per element (in local coordinates, plus global force for equilibrium)
    struct ElemAssembly {
        n1: usize,
        n2: usize,
        length: f64,
        g: f64,
        k_local: [[f64; 12]; 12],
        t: [[f64; 12]; 12],
        r: [[f64; 3]; 3],
        q_local: Vec3,
        q_global: Vec3,
        f_eq_local: [f64; 12],
    }

    let mut elem_data: Vec<ElemAssembly> = Vec::with_capacity(spec.elements.len());
    for el in &spec.elements {
        let n1 = *node_index
            .get(&el.start_node)
            .ok_or_else(|| CadError::InvalidParameter {
                name: "start_node".to_string(),
                reason: "missing start node".to_string(),
            })?;
        let n2 = *node_index
            .get(&el.end_node)
            .ok_or_else(|| CadError::InvalidParameter {
                name: "end_node".to_string(),
                reason: "missing end node".to_string(),
            })?;
        let p1 =
            spec.nodes.get(n1).map(|n| n.position).ok_or_else(|| {
                CadError::InvalidGeometry("missing start node position".to_string())
            })?;
        let p2 =
            spec.nodes.get(n2).map(|n| n.position).ok_or_else(|| {
                CadError::InvalidGeometry("missing end node position".to_string())
            })?;

        let (t, r, length) = frame_rotation_matrix_12x12(p1, p2, el.ref_up, el.roll_angle_deg)?;
        let g = el.shear_modulus.unwrap_or(el.youngs_modulus / 2.6);
        let k_local = local_frame_stiffness_12x12(
            el.youngs_modulus,
            g,
            el.section.area,
            el.section.inertia_y,
            el.section.inertia_z,
            el.section.torsional_constant_j,
            length,
        )?;
        elem_data.push(ElemAssembly {
            n1,
            n2,
            length,
            g,
            k_local,
            t,
            r,
            q_local: Vec3::ZERO,
            q_global: Vec3::ZERO,
            f_eq_local: [0.0; 12],
        });
    }

    for dl in &spec.distributed_loads {
        validate_vec3_finite(
            &format!("distributed_load.{}.load_per_length", dl.element_id),
            dl.load_per_length,
        )?;
        let &e_idx = elem_index
            .get(&dl.element_id)
            .ok_or_else(|| CadError::InvalidParameter {
                name: "distributed_load.element_id".to_string(),
                reason: format!("unknown element `{}`", dl.element_id),
            })?;
        if let Some(ed) = elem_data.get_mut(e_idx) {
            let (ql, qg) = match dl.coord_system {
                LoadCoordSystem::Global => {
                    let ql = mat3_mul_vec(&ed.r, dl.load_per_length);
                    (ql, dl.load_per_length)
                }
                LoadCoordSystem::Local => {
                    let qg = mat3_transpose_mul_vec(&ed.r, dl.load_per_length);
                    (dl.load_per_length, qg)
                }
            };
            ed.q_local = Vec3(
                ed.q_local.0 + ql.0,
                ed.q_local.1 + ql.1,
                ed.q_local.2 + ql.2,
            );
            ed.q_global = Vec3(
                ed.q_global.0 + qg.0,
                ed.q_global.1 + qg.1,
                ed.q_global.2 + qg.2,
            );
        }
    }

    // Assemble global stiffness matrix K and total load vector F_total
    let mut k_global = vec![vec![0.0f64; n_dofs]; n_dofs];
    let mut f_total = vec![0.0f64; n_dofs];

    for ed in &mut elem_data {
        let ke = global_frame_stiffness_12x12(&ed.k_local, &ed.t);
        let f_eq_l = uniform_load_equivalent_nodal_12(ed.q_local, ed.length);
        ed.f_eq_local = f_eq_l;
        let f_eq_g = mat12_transpose_mul_vec(&ed.t, &f_eq_l);

        let dof_map = [
            ed.n1 * 6,
            ed.n1 * 6 + 1,
            ed.n1 * 6 + 2,
            ed.n1 * 6 + 3,
            ed.n1 * 6 + 4,
            ed.n1 * 6 + 5,
            ed.n2 * 6,
            ed.n2 * 6 + 1,
            ed.n2 * 6 + 2,
            ed.n2 * 6 + 3,
            ed.n2 * 6 + 4,
            ed.n2 * 6 + 5,
        ];

        for (li, &gi) in dof_map.iter().enumerate() {
            if let Some(slot) = f_total.get_mut(gi) {
                *slot += f_eq_g.get(li).copied().unwrap_or(0.0);
            }
            if let Some(kg_row) = k_global.get_mut(gi) {
                if let Some(ke_row) = ke.get(li) {
                    for (lj, &gj) in dof_map.iter().enumerate() {
                        if let Some(slot) = kg_row.get_mut(gj) {
                            *slot += ke_row.get(lj).copied().unwrap_or(0.0);
                        }
                    }
                }
            }
        }
    }

    // Apply nodal point forces and moments
    let mut total_applied_force = Vec3::ZERO;
    let mut total_applied_moment = Vec3::ZERO;
    for nl in &spec.nodal_loads {
        validate_vec3_finite(&format!("nodal_load.{}.force", nl.node_id), nl.force)?;
        validate_vec3_finite(&format!("nodal_load.{}.moment", nl.node_id), nl.moment)?;
        let &n_idx = node_index
            .get(&nl.node_id)
            .ok_or_else(|| CadError::InvalidParameter {
                name: "nodal_load.node_id".to_string(),
                reason: format!("unknown node `{}`", nl.node_id),
            })?;
        let base = n_idx * 6;
        let comps = [
            nl.force.0,
            nl.force.1,
            nl.force.2,
            nl.moment.0,
            nl.moment.1,
            nl.moment.2,
        ];
        for (d, &val) in comps.iter().enumerate() {
            if let Some(slot) = f_total.get_mut(base + d) {
                *slot += val;
            }
        }
        let pos = spec
            .nodes
            .get(n_idx)
            .map(|n| n.position)
            .unwrap_or(Vec3::ZERO);
        let rxf = pos.cross(nl.force);
        total_applied_force = Vec3(
            total_applied_force.0 + nl.force.0,
            total_applied_force.1 + nl.force.1,
            total_applied_force.2 + nl.force.2,
        );
        total_applied_moment = Vec3(
            total_applied_moment.0 + rxf.0 + nl.moment.0,
            total_applied_moment.1 + rxf.1 + nl.moment.1,
            total_applied_moment.2 + rxf.2 + nl.moment.2,
        );
    }

    // Add exact integrated UDL force and moment about global origin
    for ed in &elem_data {
        let f_udl = ed.q_global.scale(ed.length);
        let p1 = spec
            .nodes
            .get(ed.n1)
            .map(|n| n.position)
            .unwrap_or(Vec3::ZERO);
        let p2 = spec
            .nodes
            .get(ed.n2)
            .map(|n| n.position)
            .unwrap_or(Vec3::ZERO);
        let p_mid = Vec3(
            0.5 * (p1.0 + p2.0),
            0.5 * (p1.1 + p2.1),
            0.5 * (p1.2 + p2.2),
        );
        let rxf = p_mid.cross(f_udl);
        total_applied_force = Vec3(
            total_applied_force.0 + f_udl.0,
            total_applied_force.1 + f_udl.1,
            total_applied_force.2 + f_udl.2,
        );
        total_applied_moment = Vec3(
            total_applied_moment.0 + rxf.0,
            total_applied_moment.1 + rxf.1,
            total_applied_moment.2 + rxf.2,
        );
    }

    // Parse boundary conditions
    let mut is_fixed = vec![false; n_dofs];
    let mut u_global = vec![0.0f64; n_dofs];

    for sup in &spec.supports {
        let &n_idx = node_index
            .get(&sup.node_id)
            .ok_or_else(|| CadError::InvalidParameter {
                name: "support.node_id".to_string(),
                reason: format!("unknown node `{}`", sup.node_id),
            })?;
        for (d, (&fixed, &pres)) in sup.fixed_dofs.iter().zip(sup.prescribed.iter()).enumerate() {
            validate_finite(&format!("support.{}.prescribed[{d}]", sup.node_id), pres)?;
            if fixed {
                let gdof = n_idx * 6 + d;
                if let Some(slot) = is_fixed.get_mut(gdof) {
                    *slot = true;
                }
                if let Some(slot) = u_global.get_mut(gdof) {
                    *slot = pres;
                }
            }
        }
    }

    let mut free_dofs: Vec<usize> = Vec::new();
    let mut constrained_dofs: Vec<usize> = Vec::new();
    for (gdof, &fixed) in is_fixed.iter().enumerate() {
        if fixed {
            constrained_dofs.push(gdof);
        } else {
            free_dofs.push(gdof);
        }
    }

    if constrained_dofs.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "supports".to_string(),
            reason: "frame model has no support constraints (unconstrained rigid body)".to_string(),
        });
    }

    // Partition and solve K_ff * u_f = F_f - K_fc * u_c
    let nf = free_dofs.len();
    let mut k_ff = vec![vec![0.0f64; nf]; nf];
    let mut rhs = vec![0.0f64; nf];

    for (fi, &gi) in free_dofs.iter().enumerate() {
        let mut r_val = f_total.get(gi).copied().unwrap_or(0.0);
        if let Some(k_row) = k_global.get(gi) {
            for &gc in &constrained_dofs {
                let uc = u_global.get(gc).copied().unwrap_or(0.0);
                if uc != 0.0 {
                    r_val -= k_row.get(gc).copied().unwrap_or(0.0) * uc;
                }
            }
            if let Some(kff_row) = k_ff.get_mut(fi) {
                for (fj, &gj) in free_dofs.iter().enumerate() {
                    if let Some(slot) = kff_row.get_mut(fj) {
                        *slot = k_row.get(gj).copied().unwrap_or(0.0);
                    }
                }
            }
        }
        if let Some(slot) = rhs.get_mut(fi) {
            *slot = r_val;
        }
    }

    let u_f = solve_spd_equilibrated_cholesky(&k_ff, &rhs)?;
    for (fi, &gi) in free_dofs.iter().enumerate() {
        if let Some(slot) = u_global.get_mut(gi) {
            *slot = u_f.get(fi).copied().unwrap_or(0.0);
        }
    }

    // Reactions R = K * u - F_total
    let mut reactions = vec![0.0f64; n_dofs];
    let mut nodal_strain_energy = 0.0f64;
    for i in 0..n_dofs {
        let mut ku_i = 0.0;
        if let Some(k_row) = k_global.get(i) {
            for (j, &kij) in k_row.iter().enumerate() {
                if kij != 0.0 {
                    ku_i += kij * u_global.get(j).copied().unwrap_or(0.0);
                }
            }
        }
        nodal_strain_energy += 0.5 * u_global.get(i).copied().unwrap_or(0.0) * ku_i;
        let fi = f_total.get(i).copied().unwrap_or(0.0);
        let r_val = if is_fixed.get(i).copied().unwrap_or(false) {
            ku_i - fi
        } else {
            0.0
        };
        if let Some(slot) = reactions.get_mut(i) {
            *slot = r_val;
        }
    }

    // Build per-node results and verify global static equilibrium
    let mut node_results = Vec::with_capacity(spec.nodes.len());
    let mut max_disp = 0.0f64;
    let mut max_rot = 0.0f64;
    let mut total_reaction_force = Vec3::ZERO;
    let mut total_reaction_moment = Vec3::ZERO;

    for (n_idx, node) in spec.nodes.iter().enumerate() {
        let b = n_idx * 6;
        let disp = Vec3(
            u_global.get(b).copied().unwrap_or(0.0),
            u_global.get(b + 1).copied().unwrap_or(0.0),
            u_global.get(b + 2).copied().unwrap_or(0.0),
        );
        let rot = Vec3(
            u_global.get(b + 3).copied().unwrap_or(0.0),
            u_global.get(b + 4).copied().unwrap_or(0.0),
            u_global.get(b + 5).copied().unwrap_or(0.0),
        );
        let r_force = Vec3(
            reactions.get(b).copied().unwrap_or(0.0),
            reactions.get(b + 1).copied().unwrap_or(0.0),
            reactions.get(b + 2).copied().unwrap_or(0.0),
        );
        let r_moment = Vec3(
            reactions.get(b + 3).copied().unwrap_or(0.0),
            reactions.get(b + 4).copied().unwrap_or(0.0),
            reactions.get(b + 5).copied().unwrap_or(0.0),
        );

        let dmag = disp.norm();
        let rmag = rot.norm();
        max_disp = max_disp.max(dmag);
        max_rot = max_rot.max(rmag);

        let rxrf = node.position.cross(r_force);
        total_reaction_force = Vec3(
            total_reaction_force.0 + r_force.0,
            total_reaction_force.1 + r_force.1,
            total_reaction_force.2 + r_force.2,
        );
        total_reaction_moment = Vec3(
            total_reaction_moment.0 + rxrf.0 + r_moment.0,
            total_reaction_moment.1 + rxrf.1 + r_moment.1,
            total_reaction_moment.2 + rxrf.2 + r_moment.2,
        );

        node_results.push(FrameNodeResult {
            node_id: node.id.clone(),
            displacement: disp,
            rotation: rot,
            displacement_magnitude: dmag,
            rotation_magnitude: rmag,
            reaction_force: r_force,
            reaction_moment: r_moment,
        });
    }

    let residual_force = Vec3(
        total_applied_force.0 + total_reaction_force.0,
        total_applied_force.1 + total_reaction_force.1,
        total_applied_force.2 + total_reaction_force.2,
    );
    let residual_moment = Vec3(
        total_applied_moment.0 + total_reaction_moment.0,
        total_applied_moment.1 + total_reaction_moment.1,
        total_applied_moment.2 + total_reaction_moment.2,
    );
    let max_force_res = residual_force
        .0
        .abs()
        .max(residual_force.1.abs())
        .max(residual_force.2.abs());
    let max_moment_res = residual_moment
        .0
        .abs()
        .max(residual_moment.1.abs())
        .max(residual_moment.2.abs());
    let force_scale = total_applied_force
        .norm()
        .max(total_reaction_force.norm())
        .max(1.0);
    let moment_scale = total_applied_moment
        .norm()
        .max(total_reaction_moment.norm())
        .max(force_scale);
    let balanced = max_force_res <= 1e-6 * force_scale && max_moment_res <= 1e-6 * moment_scale;

    // Element force recovery, internal envelopes, von Mises stress, and safety factor
    let mut element_results = Vec::with_capacity(spec.elements.len());
    let mut max_vm_global = 0.0f64;
    let mut min_sf_global: Option<f64> = None;
    let mut udl_particular_energy = 0.0f64;

    for (el, ed) in spec.elements.iter().zip(elem_data.iter()) {
        let mut u_elem_g = [0.0f64; 12];
        for d in 0..6 {
            u_elem_g[d] = u_global.get(ed.n1 * 6 + d).copied().unwrap_or(0.0);
            u_elem_g[6 + d] = u_global.get(ed.n2 * 6 + d).copied().unwrap_or(0.0);
        }
        let u_local = mat12_mul_vec(&ed.t, &u_elem_g);
        let ku_local = mat12_mul_vec(&ed.k_local, &u_local);
        let mut f_local = [0.0f64; 12];
        for i in 0..12 {
            f_local[i] = ku_local[i] - ed.f_eq_local[i];
        }
        let f1 = [
            f_local[0], f_local[1], f_local[2], f_local[3], f_local[4], f_local[5],
        ];
        let f2 = [
            f_local[6],
            f_local[7],
            f_local[8],
            f_local[9],
            f_local[10],
            f_local[11],
        ];

        // Add exact fixed-end particular strain energy for UDLs so total strain energy is exact
        let l3 = ed.length.powi(3);
        let l5 = ed.length.powi(5);
        udl_particular_energy += ed.q_local.0 * ed.q_local.0 * l3
            / (24.0 * el.youngs_modulus * el.section.area)
            + ed.q_local.1 * ed.q_local.1 * l5
                / (1440.0 * el.youngs_modulus * el.section.inertia_z)
            + ed.q_local.2 * ed.q_local.2 * l5
                / (1440.0 * el.youngs_modulus * el.section.inertia_y);
        let _ = ed.g;

        // Build uniformly spaced stations
        let n_st = spec.stations_per_element;
        let mut stations = Vec::with_capacity(n_st);
        for s_idx in 0..n_st {
            let frac = (s_idx as f64) / ((n_st - 1) as f64);
            let x = frac * ed.length;
            stations.push(evaluate_station(
                x,
                ed.length,
                &u_local,
                &f1,
                ed.q_local,
                el.youngs_modulus,
                &el.section,
            ));
        }

        // Also check exact analytical interior shear-zero extrema for bending moment & stress peaks
        let mut extra_xs = vec![0.5 * ed.length];
        if ed.q_local.1.abs() > 1e-15 {
            let x_vy0 = -f1[1] / ed.q_local.1;
            if x_vy0 > 0.0 && x_vy0 < ed.length {
                extra_xs.push(x_vy0);
            }
        }
        if ed.q_local.2.abs() > 1e-15 {
            let x_vz0 = -f1[2] / ed.q_local.2;
            if x_vz0 > 0.0 && x_vz0 < ed.length {
                extra_xs.push(x_vz0);
            }
        }

        let mut max_axial = 0.0f64;
        let mut max_vy = 0.0f64;
        let mut max_vz = 0.0f64;
        let mut max_t = 0.0f64;
        let mut max_my = 0.0f64;
        let mut max_mz = 0.0f64;
        let mut max_def = 0.0f64;
        let mut max_sig = 0.0f64;
        let mut max_tau = 0.0f64;
        let mut max_vm = 0.0f64;

        let mut update_env = |st: &FrameElementStation| {
            max_axial = max_axial.max(st.axial_force.abs());
            max_vy = max_vy.max(st.shear_y.abs());
            max_vz = max_vz.max(st.shear_z.abs());
            max_t = max_t.max(st.torsion.abs());
            max_my = max_my.max(st.moment_y.abs());
            max_mz = max_mz.max(st.moment_z.abs());
            max_def = max_def.max(st.local_disp_y.hypot(st.local_disp_z));
            max_sig = max_sig.max(st.normal_stress);
            max_tau = max_tau.max(st.shear_stress);
            max_vm = max_vm.max(st.von_mises_stress);
        };

        for st in &stations {
            update_env(st);
        }
        for x_ex in extra_xs {
            let st_ex = evaluate_station(
                x_ex,
                ed.length,
                &u_local,
                &f1,
                ed.q_local,
                el.youngs_modulus,
                &el.section,
            );
            update_env(&st_ex);
        }

        max_vm_global = max_vm_global.max(max_vm);
        let safety_factor = el.yield_strength.map(|sy| {
            if max_vm <= 1e-18 {
                f64::INFINITY
            } else {
                sy / max_vm
            }
        });
        if let Some(sf) = safety_factor {
            if sf.is_finite() {
                min_sf_global = Some(match min_sf_global {
                    Some(cur) => cur.min(sf),
                    None => sf,
                });
            }
        }

        element_results.push(FrameElementResult {
            element_id: el.id.clone(),
            start_node: el.start_node.clone(),
            end_node: el.end_node.clone(),
            length: ed.length,
            local_end_forces_start: f1,
            local_end_forces_end: f2,
            max_abs_axial: max_axial,
            max_abs_shear_y: max_vy,
            max_abs_shear_z: max_vz,
            max_abs_torsion: max_t,
            max_abs_moment_y: max_my,
            max_abs_moment_z: max_mz,
            max_transverse_deflection: max_def,
            max_normal_stress: max_sig,
            max_shear_stress: max_tau,
            max_von_mises_stress: max_vm,
            safety_factor,
            stations,
        });
    }

    Ok(FrameFeaSolutionReport {
        name: spec.name.clone(),
        node_count: spec.nodes.len(),
        element_count: spec.elements.len(),
        total_dofs: n_dofs,
        free_dofs: free_dofs.len(),
        constrained_dofs: constrained_dofs.len(),
        nodes: node_results,
        elements: element_results,
        max_displacement: max_disp,
        max_rotation: max_rot,
        max_von_mises_stress: max_vm_global,
        min_safety_factor: min_sf_global,
        strain_energy: nodal_strain_energy + udl_particular_energy,
        equilibrium: FrameEquilibriumReport {
            applied_force: total_applied_force,
            reaction_force: total_reaction_force,
            residual_force,
            applied_moment: total_applied_moment,
            reaction_moment: total_reaction_moment,
            residual_moment,
            max_force_residual: max_force_res,
            max_moment_residual: max_moment_res,
            balanced,
        },
    })
}

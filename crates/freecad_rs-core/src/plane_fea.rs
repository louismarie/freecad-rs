use crate::error::{CadError, CadResult};
use crate::math::Vec2;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, VecDeque};
use std::f64::consts::PI;

/// Maximum nodes permitted in a 2D continuum CST FEA model (memory / DoS guard).
pub const MAX_PLANE_FEA_NODES: usize = 4_000;
/// Maximum triangular elements permitted in a 2D continuum CST FEA model.
pub const MAX_PLANE_FEA_ELEMENTS: usize = 8_000;
/// Maximum total degrees of freedom permitted in a 2D continuum CST FEA model.
pub const MAX_PLANE_FEA_DOFS: usize = 8_000;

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

fn validate_poissons_ratio(name: &str, nu: f64) -> CadResult<()> {
    if !nu.is_finite() || !(0.0..0.5).contains(&nu) {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: "Poisson's ratio must be finite and in [0.0, 0.5)".to_string(),
        });
    }
    Ok(())
}

/// 2D continuum elasticity constitutive formulation.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum PlaneAnalysisMode {
    /// Thin plate / membrane assumption: `sigma_z = 0`, `eps_z = -nu/(1-nu) * (eps_x + eps_y)`.
    PlaneStress,
    /// Thick prism / long dam / constrained depth: `eps_z = 0`, `sigma_z = nu * (sigma_x + sigma_y)`.
    PlaneStrain,
}

/// Diagonal triangulation orientation for structured rectangular meshes.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum DiagonalPattern {
    /// Checkerboard alternating diagonals (eliminates directional bias in shear & bending).
    Alternating,
    /// Uniform bottom-left to top-right diagonals.
    RightUp,
    /// Uniform bottom-right to top-left diagonals.
    LeftUp,
}

/// 2D continuum node in consistent units (e.g. `mm / N / MPa` or `m / N / Pa`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlaneFeaNode {
    pub id: String,
    pub position: Vec2,
}

/// Constant-Strain-Triangle (CST / T3) 2D continuum finite element.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlaneCstElement {
    pub id: String,
    /// Three distinct node IDs forming a non-degenerate triangle.
    pub nodes: [String; 3],
    /// Out-of-plane element thickness `t > 0`.
    pub thickness: f64,
    /// Young's modulus `E > 0`.
    pub youngs_modulus: f64,
    /// Poisson's ratio `nu` in `[0.0, 0.5)`.
    pub poissons_ratio: f64,
    /// Optional yield strength `sigma_y` for von Mises safety-factor computation.
    #[serde(default)]
    pub yield_strength: Option<f64>,
}

/// Nodal Dirichlet displacement boundary condition (fixed, roller, or prescribed displacement).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlaneSupport {
    pub node_id: String,
    #[serde(default)]
    pub fix_x: bool,
    #[serde(default)]
    pub fix_y: bool,
    #[serde(default)]
    pub prescribed_ux: f64,
    #[serde(default)]
    pub prescribed_uy: f64,
}

impl PlaneSupport {
    /// Fully pinned node (`ux = 0, uy = 0`).
    pub fn fixed(node_id: impl Into<String>) -> Self {
        Self {
            node_id: node_id.into(),
            fix_x: true,
            fix_y: true,
            prescribed_ux: 0.0,
            prescribed_uy: 0.0,
        }
    }

    /// Roller free to slide along X (`uy = 0`, `ux` free).
    pub fn roller_x(node_id: impl Into<String>) -> Self {
        Self {
            node_id: node_id.into(),
            fix_x: false,
            fix_y: true,
            prescribed_ux: 0.0,
            prescribed_uy: 0.0,
        }
    }

    /// Roller free to slide along Y (`ux = 0`, `uy` free).
    pub fn roller_y(node_id: impl Into<String>) -> Self {
        Self {
            node_id: node_id.into(),
            fix_x: true,
            fix_y: false,
            prescribed_ux: 0.0,
            prescribed_uy: 0.0,
        }
    }

    /// Prescribed displacement `(ux, uy)` on locked DOFs.
    pub fn prescribed(
        node_id: impl Into<String>,
        fix_x: bool,
        fix_y: bool,
        prescribed_ux: f64,
        prescribed_uy: f64,
    ) -> Self {
        Self {
            node_id: node_id.into(),
            fix_x,
            fix_y,
            prescribed_ux,
            prescribed_uy,
        }
    }
}

/// Concentrated nodal force `(fx, fy)`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlaneNodalLoad {
    pub node_id: String,
    #[serde(default)]
    pub fx: f64,
    #[serde(default)]
    pub fy: f64,
}

/// Uniform surface traction `(tx, ty)` (stress units: force / area) applied along edge `node_a -> node_b`.
/// Integrated into exact consistent CST nodal forces `F_a = F_b = 0.5 * L * t * (tx, ty)`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlaneEdgeTraction {
    pub node_a: String,
    pub node_b: String,
    #[serde(default)]
    pub tx: f64,
    #[serde(default)]
    pub ty: f64,
    /// Out-of-plane thickness `t > 0` over which the traction acts.
    pub thickness: f64,
}

/// Complete 2D continuum CST finite element model specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlaneFeaModelSpec {
    pub name: String,
    pub mode: PlaneAnalysisMode,
    pub nodes: Vec<PlaneFeaNode>,
    pub elements: Vec<PlaneCstElement>,
    pub supports: Vec<PlaneSupport>,
    #[serde(default)]
    pub nodal_loads: Vec<PlaneNodalLoad>,
    #[serde(default)]
    pub edge_tractions: Vec<PlaneEdgeTraction>,
}

/// Per-node solution outputs: displacements, support reactions, and area-weighted nodal von Mises stress.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlaneFeaNodeResult {
    pub id: String,
    pub position: Vec2,
    pub ux: f64,
    pub uy: f64,
    pub disp_magnitude: f64,
    pub reaction_fx: f64,
    pub reaction_fy: f64,
    pub nodal_von_mises: f64,
}

/// Per-element constant-strain-triangle (CST) strains, stresses, principals, von Mises, and energy.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlaneCstElementResult {
    pub id: String,
    pub node_indices: [usize; 3],
    pub area: f64,
    pub centroid: Vec2,
    pub thickness: f64,
    pub strain_x: f64,
    pub strain_y: f64,
    pub shear_strain_xy: f64,
    pub strain_z: f64,
    pub stress_x: f64,
    pub stress_y: f64,
    pub shear_stress_xy: f64,
    pub stress_z: f64,
    pub principal_s1: f64,
    pub principal_s2: f64,
    pub principal_angle_deg: f64,
    pub max_shear_stress: f64,
    pub von_mises_stress: f64,
    pub safety_factor_yield: Option<f64>,
    pub strain_energy: f64,
}

/// Global 2D static equilibrium verification (`sum Fx = 0, sum Fy = 0, sum Mz = 0`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlaneEquilibriumReport {
    pub sum_applied_fx: f64,
    pub sum_applied_fy: f64,
    pub sum_reaction_fx: f64,
    pub sum_reaction_fy: f64,
    pub residual_fx: f64,
    pub residual_fy: f64,
    pub residual_mz: f64,
    pub relative_residual: f64,
    pub balanced: bool,
}

/// Complete 2D CST continuum FEA solution report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlaneFeaSolutionReport {
    pub name: String,
    pub mode: PlaneAnalysisMode,
    pub node_count: usize,
    pub element_count: usize,
    pub total_dofs: usize,
    pub free_dofs: usize,
    pub constrained_dofs: usize,
    pub skyline_bandwidth: usize,
    pub nodes: Vec<PlaneFeaNodeResult>,
    pub elements: Vec<PlaneCstElementResult>,
    pub max_displacement: f64,
    pub max_von_mises_stress: f64,
    pub min_von_mises_stress: f64,
    pub max_principal_s1: f64,
    pub min_principal_s2: f64,
    pub max_element_id: String,
    pub min_safety_factor_yield: Option<f64>,
    pub total_strain_energy: f64,
    pub external_work: f64,
    pub equilibrium: PlaneEquilibriumReport,
}

/// Generated 2D triangular continuum mesh with ordered boundary node chains for BCs & tractions.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlaneMesh2D {
    pub nodes: Vec<PlaneFeaNode>,
    pub elements: Vec<PlaneCstElement>,
    pub left_edge: Vec<String>,
    pub right_edge: Vec<String>,
    pub bottom_edge: Vec<String>,
    pub top_edge: Vec<String>,
    pub hole_edge: Vec<String>,
}

impl PlaneMesh2D {
    /// Generate consistent edge tractions along an ordered boundary node chain.
    pub fn edge_tractions_on(
        edge: &[String],
        tx: f64,
        ty: f64,
        thickness: f64,
    ) -> Vec<PlaneEdgeTraction> {
        let mut tractions = Vec::with_capacity(edge.len().saturating_sub(1));
        for pair in edge.windows(2) {
            if let (Some(a), Some(b)) = (pair.first(), pair.get(1)) {
                tractions.push(PlaneEdgeTraction {
                    node_a: a.clone(),
                    node_b: b.clone(),
                    tx,
                    ty,
                    thickness,
                });
            }
        }
        tractions
    }

    /// Package the generated mesh, supports, and loads into a solvable `PlaneFeaModelSpec`.
    pub fn into_model_spec(
        self,
        name: impl Into<String>,
        mode: PlaneAnalysisMode,
        supports: Vec<PlaneSupport>,
        nodal_loads: Vec<PlaneNodalLoad>,
        edge_tractions: Vec<PlaneEdgeTraction>,
    ) -> PlaneFeaModelSpec {
        PlaneFeaModelSpec {
            name: name.into(),
            mode,
            nodes: self.nodes,
            elements: self.elements,
            supports,
            nodal_loads,
            edge_tractions,
        }
    }
}

/// Configuration for color-mapped SVG von Mises stress contour plots.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlaneSvgOptions {
    pub title: String,
    pub width_px: f64,
    pub height_px: f64,
    /// Amplification multiplier applied to nodal displacements (`0.0` = undeformed geometry).
    pub deformation_scale: f64,
    /// Overlay dashed undeformed outline when `deformation_scale > 0`.
    pub show_undeformed_wireframe: bool,
    pub show_mesh_edges: bool,
    pub show_supports_and_loads: bool,
    pub stress_unit_label: String,
}

impl Default for PlaneSvgOptions {
    fn default() -> Self {
        Self {
            title: "2D CST FEA — von Mises Stress Contour".to_string(),
            width_px: 860.0,
            height_px: 520.0,
            deformation_scale: 0.0,
            show_undeformed_wireframe: true,
            show_mesh_edges: true,
            show_supports_and_loads: true,
            stress_unit_label: "MPa".to_string(),
        }
    }
}

/// Exact isotropic 3x3 Hooke's law elasticity matrix `D` for Plane Stress or Plane Strain.
pub fn constitutive_matrix_2d(
    mode: PlaneAnalysisMode,
    youngs_modulus: f64,
    poissons_ratio: f64,
) -> CadResult<[[f64; 3]; 3]> {
    validate_positive_finite("youngs_modulus", youngs_modulus)?;
    validate_poissons_ratio("poissons_ratio", poissons_ratio)?;
    let e = youngs_modulus;
    let nu = poissons_ratio;
    let d = match mode {
        PlaneAnalysisMode::PlaneStress => {
            let c = e / (1.0 - nu * nu);
            [
                [c, c * nu, 0.0],
                [c * nu, c, 0.0],
                [0.0, 0.0, c * 0.5 * (1.0 - nu)],
            ]
        }
        PlaneAnalysisMode::PlaneStrain => {
            let c = e / ((1.0 + nu) * (1.0 - 2.0 * nu));
            [
                [c * (1.0 - nu), c * nu, 0.0],
                [c * nu, c * (1.0 - nu), 0.0],
                [0.0, 0.0, c * 0.5 * (1.0 - 2.0 * nu)],
            ]
        }
    };
    Ok(d)
}

/// Exact Constant-Strain-Triangle (CST) 3x6 strain-displacement matrix `B` and positive area `A`.
///
/// Invariant to CW/CCW node ordering because both `b_i, c_i` and signed `2*A` flip sign together.
pub fn cst_strain_displacement_matrix(
    p1: Vec2,
    p2: Vec2,
    p3: Vec2,
) -> CadResult<([[f64; 6]; 3], f64)> {
    if !p1.is_finite() || !p2.is_finite() || !p3.is_finite() {
        return Err(CadError::InvalidParameter {
            name: "triangle_nodes".to_string(),
            reason: "all node coordinates must be finite".to_string(),
        });
    }
    let two_a = (p2.0 - p1.0) * (p3.1 - p1.1) - (p3.0 - p1.0) * (p2.1 - p1.1);
    let area = 0.5 * two_a.abs();
    if !area.is_finite() || area <= 1e-14 {
        return Err(CadError::InvalidGeometry(
            "degenerate or zero-area CST triangle element".to_string(),
        ));
    }
    let inv = 1.0 / two_a;
    let b1 = (p2.1 - p3.1) * inv;
    let b2 = (p3.1 - p1.1) * inv;
    let b3 = (p1.1 - p2.1) * inv;
    let c1 = (p3.0 - p2.0) * inv;
    let c2 = (p1.0 - p3.0) * inv;
    let c3 = (p2.0 - p1.0) * inv;

    let b = [
        [b1, 0.0, b2, 0.0, b3, 0.0],
        [0.0, c1, 0.0, c2, 0.0, c3],
        [c1, b1, c2, b2, c3, b3],
    ];
    Ok((b, area))
}

/// Exact 6x6 CST element stiffness matrix `k_e = t * A * B^T * D * B`.
pub fn cst_element_stiffness(
    p1: Vec2,
    p2: Vec2,
    p3: Vec2,
    thickness: f64,
    d: &[[f64; 3]; 3],
) -> CadResult<[[f64; 6]; 6]> {
    validate_positive_finite("thickness", thickness)?;
    let (b, area) = cst_strain_displacement_matrix(p1, p2, p3)?;

    // DB = D * B (3x6)
    let mut db = [[0.0f64; 6]; 3];
    for r in 0..3 {
        for c in 0..6 {
            db[r][c] = d[r][0] * b[0][c] + d[r][1] * b[1][c] + d[r][2] * b[2][c];
        }
    }

    // k_e = (t * A) * B^T * DB (6x6 symmetric)
    let factor = thickness * area;
    let mut ke = [[0.0f64; 6]; 6];
    for i in 0..6 {
        for j in i..6 {
            let val = factor * (b[0][i] * db[0][j] + b[1][i] * db[1][j] + b[2][i] * db[2][j]);
            ke[i][j] = val;
            ke[j][i] = val;
        }
    }
    Ok(ke)
}

/// Generate a structured rectangular 2D CST mesh on `[0, width] x [0, height]`.
#[allow(clippy::too_many_arguments)]
pub fn generate_rect_plate_mesh(
    width: f64,
    height: f64,
    nx: usize,
    ny: usize,
    thickness: f64,
    youngs_modulus: f64,
    poissons_ratio: f64,
    yield_strength: Option<f64>,
    pattern: DiagonalPattern,
) -> CadResult<PlaneMesh2D> {
    validate_positive_finite("width", width)?;
    validate_positive_finite("height", height)?;
    validate_positive_finite("thickness", thickness)?;
    validate_positive_finite("youngs_modulus", youngs_modulus)?;
    validate_poissons_ratio("poissons_ratio", poissons_ratio)?;
    if let Some(sy) = yield_strength {
        validate_positive_finite("yield_strength", sy)?;
    }
    if nx == 0 || ny == 0 {
        return Err(CadError::InvalidParameter {
            name: "nx/ny".to_string(),
            reason: "mesh divisions nx and ny must be >= 1".to_string(),
        });
    }
    let n_nodes = (nx + 1).saturating_mul(ny + 1);
    let n_elems = nx.saturating_mul(ny).saturating_mul(2);
    if n_nodes > MAX_PLANE_FEA_NODES || n_elems > MAX_PLANE_FEA_ELEMENTS {
        return Err(CadError::InvalidParameter {
            name: "mesh_size".to_string(),
            reason: format!(
                "requested mesh ({n_nodes} nodes, {n_elems} elems) exceeds limits ({MAX_PLANE_FEA_NODES}/{MAX_PLANE_FEA_ELEMENTS})"
            ),
        });
    }

    let mut nodes = Vec::with_capacity(n_nodes);
    for j in 0..=ny {
        let y = height * (j as f64) / (ny as f64);
        for i in 0..=nx {
            let x = width * (i as f64) / (nx as f64);
            nodes.push(PlaneFeaNode {
                id: format!("n_{i}_{j}"),
                position: Vec2(x, y),
            });
        }
    }

    let node_id = |i: usize, j: usize| -> String { format!("n_{i}_{j}") };
    let mut elements = Vec::with_capacity(n_elems);
    let mut eid = 0usize;
    for j in 0..ny {
        for i in 0..nx {
            let n00 = node_id(i, j);
            let n10 = node_id(i + 1, j);
            let n11 = node_id(i + 1, j + 1);
            let n01 = node_id(i, j + 1);
            let right_up = match pattern {
                DiagonalPattern::Alternating => (i + j) % 2 == 0,
                DiagonalPattern::RightUp => true,
                DiagonalPattern::LeftUp => false,
            };
            let tris = if right_up {
                [[n00.clone(), n10, n11.clone()], [n00, n11, n01]]
            } else {
                [[n00, n10.clone(), n01.clone()], [n10, n11, n01]]
            };
            for tri in tris {
                elements.push(PlaneCstElement {
                    id: format!("e_{eid}"),
                    nodes: tri,
                    thickness,
                    youngs_modulus,
                    poissons_ratio,
                    yield_strength,
                });
                eid += 1;
            }
        }
    }

    let left_edge = (0..=ny).map(|j| node_id(0, j)).collect();
    let right_edge = (0..=ny).map(|j| node_id(nx, j)).collect();
    let bottom_edge = (0..=nx).map(|i| node_id(i, 0)).collect();
    let top_edge = (0..=nx).map(|i| node_id(i, ny)).collect();

    Ok(PlaneMesh2D {
        nodes,
        elements,
        left_edge,
        right_edge,
        bottom_edge,
        top_edge,
        hole_edge: Vec::new(),
    })
}

/// Generate a conformal O-grid 2D CST mesh of a rectangular plate `[-W/2, W/2] x [-H/2, H/2]`
/// with a central circular hole of radius `hole_radius`, radially graded finer near the hole rim.
#[allow(clippy::too_many_arguments)]
pub fn generate_plate_with_hole_mesh(
    width: f64,
    height: f64,
    hole_radius: f64,
    n_radial: usize,
    n_per_side: usize,
    thickness: f64,
    youngs_modulus: f64,
    poissons_ratio: f64,
    yield_strength: Option<f64>,
) -> CadResult<PlaneMesh2D> {
    validate_positive_finite("width", width)?;
    validate_positive_finite("height", height)?;
    validate_positive_finite("hole_radius", hole_radius)?;
    validate_positive_finite("thickness", thickness)?;
    validate_positive_finite("youngs_modulus", youngs_modulus)?;
    validate_poissons_ratio("poissons_ratio", poissons_ratio)?;
    if let Some(sy) = yield_strength {
        validate_positive_finite("yield_strength", sy)?;
    }
    let min_half = 0.5 * width.min(height);
    if hole_radius >= 0.48 * width.min(height) {
        return Err(CadError::InvalidParameter {
            name: "hole_radius".to_string(),
            reason: format!(
                "hole_radius ({hole_radius}) must be strictly smaller than 0.48 * min(width, height) ({:.4})",
                0.48 * width.min(height)
            ),
        });
    }
    if n_radial < 2 || n_per_side < 2 {
        return Err(CadError::InvalidParameter {
            name: "n_radial/n_per_side".to_string(),
            reason: "n_radial and n_per_side must be >= 2".to_string(),
        });
    }

    let n_circ = 4usize.saturating_mul(n_per_side);
    let n_nodes = (n_radial + 1).saturating_mul(n_circ);
    let n_elems = n_radial.saturating_mul(n_circ).saturating_mul(2);
    if n_nodes > MAX_PLANE_FEA_NODES || n_elems > MAX_PLANE_FEA_ELEMENTS {
        return Err(CadError::InvalidParameter {
            name: "mesh_size".to_string(),
            reason: format!(
                "requested hole mesh ({n_nodes} nodes, {n_elems} elems) exceeds limits ({MAX_PLANE_FEA_NODES}/{MAX_PLANE_FEA_ELEMENTS})"
            ),
        });
    }

    let hw = 0.5 * width;
    let hh = 0.5 * height;
    let _ = min_half;
    let alpha = hh.atan2(hw);

    // Outer boundary points in CCW order starting at (hw, -hh) with uniform angular spacing
    // along each sector so elements around the circular hole rim stay uniformly resolved even
    // for high-aspect-ratio plates (W >> H or H >> W).
    let mut outer_pts = Vec::with_capacity(n_circ);
    // Sector 0: East edge (hw, -hh) -> (hw, +hh), theta in [-alpha, +alpha)
    for k in 0..n_per_side {
        let t = (k as f64) / (n_per_side as f64);
        let theta = -alpha + 2.0 * alpha * t;
        let y = if k == 0 { -hh } else { hw * theta.tan() };
        outer_pts.push(Vec2(hw, y));
    }
    // Sector 1: North edge (hw, +hh) -> (-hw, +hh), theta in [+alpha, PI - alpha)
    for k in 0..n_per_side {
        let t = (k as f64) / (n_per_side as f64);
        let theta = alpha + (PI - 2.0 * alpha) * t;
        let x = if k == 0 {
            hw
        } else {
            hh * theta.cos() / theta.sin()
        };
        outer_pts.push(Vec2(x, hh));
    }
    // Sector 2: West edge (-hw, +hh) -> (-hw, -hh), theta in [PI - alpha, PI + alpha)
    for k in 0..n_per_side {
        let t = (k as f64) / (n_per_side as f64);
        let theta = (PI - alpha) + 2.0 * alpha * t;
        let y = if k == 0 { hh } else { -hw * theta.tan() };
        outer_pts.push(Vec2(-hw, y));
    }
    // Sector 3: South edge (-hw, -hh) -> (hw, -hh), theta in [PI + alpha, 2*PI - alpha)
    for k in 0..n_per_side {
        let t = (k as f64) / (n_per_side as f64);
        let theta = (PI + alpha) + (PI - 2.0 * alpha) * t;
        let x = if k == 0 {
            -hw
        } else {
            -hh * theta.cos() / theta.sin()
        };
        outer_pts.push(Vec2(x, -hh));
    }

    let grading_exp = 1.75_f64;
    let mut nodes = Vec::with_capacity(n_nodes);
    for jr in 0..=n_radial {
        let u = (jr as f64) / (n_radial as f64);
        let s = u.powf(grading_exp);
        for (ic, &p_out) in outer_pts.iter().enumerate() {
            let theta = p_out.1.atan2(p_out.0);
            let p_in = Vec2(hole_radius * theta.cos(), hole_radius * theta.sin());
            let pos = Vec2(
                p_in.0 + s * (p_out.0 - p_in.0),
                p_in.1 + s * (p_out.1 - p_in.1),
            );
            nodes.push(PlaneFeaNode {
                id: format!("h_{jr}_{ic}"),
                position: pos,
            });
        }
    }

    let nid = |jr: usize, ic: usize| -> String { format!("h_{jr}_{}", ic % n_circ) };
    let mut elements = Vec::with_capacity(n_elems);
    let mut eid = 0usize;
    for jr in 0..n_radial {
        for ic in 0..n_circ {
            let ic_next = (ic + 1) % n_circ;
            let n00 = nid(jr, ic);
            let n10 = nid(jr + 1, ic);
            let n11 = nid(jr + 1, ic_next);
            let n01 = nid(jr, ic_next);
            let tris = if (jr + ic) % 2 == 0 {
                [[n00.clone(), n10, n11.clone()], [n00, n11, n01]]
            } else {
                [[n00, n10.clone(), n01.clone()], [n10, n11, n01]]
            };
            for tri in tris {
                elements.push(PlaneCstElement {
                    id: format!("e_{eid}"),
                    nodes: tri,
                    thickness,
                    youngs_modulus,
                    poissons_ratio,
                    yield_strength,
                });
                eid += 1;
            }
        }
    }

    let right_edge: Vec<String> = (0..=n_per_side).map(|k| nid(n_radial, k)).collect();
    let top_edge: Vec<String> = (n_per_side..=2 * n_per_side)
        .map(|k| nid(n_radial, k))
        .collect();
    let left_edge: Vec<String> = (2 * n_per_side..=3 * n_per_side)
        .map(|k| nid(n_radial, k))
        .collect();
    let bottom_edge: Vec<String> = (3 * n_per_side..=4 * n_per_side)
        .map(|k| nid(n_radial, k))
        .collect();
    let hole_edge: Vec<String> = (0..n_circ).map(|k| nid(0, k)).collect();

    Ok(PlaneMesh2D {
        nodes,
        elements,
        left_edge,
        right_edge,
        bottom_edge,
        top_edge,
        hole_edge,
    })
}

/// Generate a quarter-symmetry conformal O-grid CST mesh on `[0, half_width] x [0, half_height]`
/// with a quarter circular hole of radius `hole_radius` centered at `(0, 0)`.
///
/// Ideal for high-resolution Kirsch/Howland stress concentration benchmarks:
/// apply `roller_y` (`ux = 0`) on `left_edge` (`x = 0`), `roller_x` (`uy = 0`) on `bottom_edge` (`y = 0`),
/// and uniform tensile traction `tx = sigma_0` on `right_edge` (`x = half_width`).
#[allow(clippy::too_many_arguments)]
pub fn generate_quarter_plate_with_hole_mesh(
    half_width: f64,
    half_height: f64,
    hole_radius: f64,
    n_radial: usize,
    n_per_side: usize,
    thickness: f64,
    youngs_modulus: f64,
    poissons_ratio: f64,
    yield_strength: Option<f64>,
) -> CadResult<PlaneMesh2D> {
    validate_positive_finite("half_width", half_width)?;
    validate_positive_finite("half_height", half_height)?;
    validate_positive_finite("hole_radius", hole_radius)?;
    validate_positive_finite("thickness", thickness)?;
    validate_positive_finite("youngs_modulus", youngs_modulus)?;
    validate_poissons_ratio("poissons_ratio", poissons_ratio)?;
    if let Some(sy) = yield_strength {
        validate_positive_finite("yield_strength", sy)?;
    }
    if hole_radius >= 0.90 * half_width.min(half_height) {
        return Err(CadError::InvalidParameter {
            name: "hole_radius".to_string(),
            reason: "hole_radius must be < 0.90 * min(half_width, half_height)".to_string(),
        });
    }
    if n_radial < 2 || n_per_side < 2 {
        return Err(CadError::InvalidParameter {
            name: "n_radial/n_per_side".to_string(),
            reason: "n_radial and n_per_side must be >= 2".to_string(),
        });
    }

    let n_ang = 2usize.saturating_mul(n_per_side);
    let n_nodes = (n_radial + 1).saturating_mul(n_ang + 1);
    let n_elems = n_radial.saturating_mul(n_ang).saturating_mul(2);
    if n_nodes > MAX_PLANE_FEA_NODES || n_elems > MAX_PLANE_FEA_ELEMENTS {
        return Err(CadError::InvalidParameter {
            name: "mesh_size".to_string(),
            reason: format!(
                "requested quarter-hole mesh ({n_nodes} nodes, {n_elems} elems) exceeds limits"
            ),
        });
    }

    let alpha = half_height.atan2(half_width);
    let mut outer_pts = Vec::with_capacity(n_ang + 1);
    // East edge: (half_width, 0) -> (half_width, half_height), theta in [0, alpha)
    for k in 0..n_per_side {
        let t = (k as f64) / (n_per_side as f64);
        let theta = alpha * t;
        let y = if k == 0 {
            0.0
        } else {
            half_width * theta.tan()
        };
        outer_pts.push(Vec2(half_width, y));
    }
    // North edge: (half_width, half_height) -> (0, half_height), theta in [alpha, PI/2]
    for k in 0..=n_per_side {
        let t = (k as f64) / (n_per_side as f64);
        let theta = alpha + (0.5 * PI - alpha) * t;
        let x = if k == 0 {
            half_width
        } else if k == n_per_side {
            0.0
        } else {
            half_height * theta.cos() / theta.sin()
        };
        outer_pts.push(Vec2(x, half_height));
    }

    let grading_exp = 1.85_f64;
    let mut nodes = Vec::with_capacity(n_nodes);
    for jr in 0..=n_radial {
        let u = (jr as f64) / (n_radial as f64);
        let s = u.powf(grading_exp);
        for (ic, &p_out) in outer_pts.iter().enumerate() {
            let theta = p_out.1.atan2(p_out.0);
            let p_in = Vec2(hole_radius * theta.cos(), hole_radius * theta.sin());
            let mut pos = Vec2(
                p_in.0 + s * (p_out.0 - p_in.0),
                p_in.1 + s * (p_out.1 - p_in.1),
            );
            if ic == 0 {
                pos.1 = 0.0;
            } else if ic == n_ang {
                pos.0 = 0.0;
            }
            nodes.push(PlaneFeaNode {
                id: format!("q_{jr}_{ic}"),
                position: pos,
            });
        }
    }

    let nid = |jr: usize, ic: usize| -> String { format!("q_{jr}_{ic}") };
    let mut elements = Vec::with_capacity(n_elems);
    let mut eid = 0usize;
    for jr in 0..n_radial {
        for ic in 0..n_ang {
            let n00 = nid(jr, ic);
            let n10 = nid(jr + 1, ic);
            let n11 = nid(jr + 1, ic + 1);
            let n01 = nid(jr, ic + 1);
            let tris = if (jr + ic) % 2 == 0 {
                [[n00.clone(), n10, n11.clone()], [n00, n11, n01]]
            } else {
                [[n00, n10.clone(), n01.clone()], [n10, n11, n01]]
            };
            for tri in tris {
                elements.push(PlaneCstElement {
                    id: format!("e_{eid}"),
                    nodes: tri,
                    thickness,
                    youngs_modulus,
                    poissons_ratio,
                    yield_strength,
                });
                eid += 1;
            }
        }
    }

    let bottom_edge: Vec<String> = (0..=n_radial).map(|jr| nid(jr, 0)).collect();
    let left_edge: Vec<String> = (0..=n_radial).map(|jr| nid(jr, n_ang)).collect();
    let right_edge: Vec<String> = (0..=n_per_side).map(|k| nid(n_radial, k)).collect();
    let top_edge: Vec<String> = (n_per_side..=n_ang).map(|k| nid(n_radial, k)).collect();
    let hole_edge: Vec<String> = (0..=n_ang).map(|k| nid(0, k)).collect();

    Ok(PlaneMesh2D {
        nodes,
        elements,
        left_edge,
        right_edge,
        bottom_edge,
        top_edge,
        hole_edge,
    })
}

/// Generate a boundary-fitted 2D CST mesh of a double-edge notched rectangular tensile plate
/// `[0, width] x [0, height]` with symmetric semicircular/semi-elliptical top & bottom notches
/// centered at `x = width / 2`.
#[allow(clippy::too_many_arguments)]
pub fn generate_notched_plate_mesh(
    width: f64,
    height: f64,
    notch_depth: f64,
    notch_radius: f64,
    nx_per_side: usize,
    ny: usize,
    thickness: f64,
    youngs_modulus: f64,
    poissons_ratio: f64,
    yield_strength: Option<f64>,
) -> CadResult<PlaneMesh2D> {
    validate_positive_finite("width", width)?;
    validate_positive_finite("height", height)?;
    validate_positive_finite("notch_depth", notch_depth)?;
    validate_positive_finite("notch_radius", notch_radius)?;
    validate_positive_finite("thickness", thickness)?;
    validate_positive_finite("youngs_modulus", youngs_modulus)?;
    validate_poissons_ratio("poissons_ratio", poissons_ratio)?;
    if let Some(sy) = yield_strength {
        validate_positive_finite("yield_strength", sy)?;
    }
    if notch_depth >= 0.42 * height {
        return Err(CadError::InvalidParameter {
            name: "notch_depth".to_string(),
            reason: "notch_depth must be < 0.42 * height (leave positive net ligament)".to_string(),
        });
    }
    if notch_radius >= 0.42 * width {
        return Err(CadError::InvalidParameter {
            name: "notch_radius".to_string(),
            reason: "notch_radius must be < 0.42 * width".to_string(),
        });
    }
    if nx_per_side < 2 || ny < 4 {
        return Err(CadError::InvalidParameter {
            name: "nx_per_side/ny".to_string(),
            reason: "nx_per_side must be >= 2 and ny >= 4".to_string(),
        });
    }

    let n_notch = (nx_per_side * 2).max(8);
    let nx_total = nx_per_side + n_notch + nx_per_side;
    let n_nodes = (nx_total + 1).saturating_mul(ny + 1);
    let n_elems = nx_total.saturating_mul(ny).saturating_mul(2);
    if n_nodes > MAX_PLANE_FEA_NODES || n_elems > MAX_PLANE_FEA_ELEMENTS {
        return Err(CadError::InvalidParameter {
            name: "mesh_size".to_string(),
            reason: format!(
                "requested notched mesh ({n_nodes} nodes, {n_elems} elems) exceeds limits"
            ),
        });
    }

    let xc = 0.5 * width;
    let x_left_end = xc - notch_radius;
    let x_right_start = xc + notch_radius;

    // Build column (x, indent) stations smoothly clustered toward the notch root
    let mut cols: Vec<(f64, f64)> = Vec::with_capacity(nx_total + 1);
    for i in 0..nx_per_side {
        let u = (i as f64) / (nx_per_side as f64);
        // Slightly denser approaching the notch edge
        let s = 1.0 - (1.0 - u).powf(1.35);
        cols.push((s * x_left_end, 0.0));
    }
    for k in 0..=n_notch {
        let phi = PI * (k as f64) / (n_notch as f64);
        let x = xc - notch_radius * phi.cos();
        let indent = notch_depth * phi.sin();
        cols.push((x, indent));
    }
    for i in 1..=nx_per_side {
        let u = (i as f64) / (nx_per_side as f64);
        let s = u.powf(1.35);
        cols.push((x_right_start + s * (width - x_right_start), 0.0));
    }

    // Symmetric vertical coordinate mapping clustered gently toward top & bottom edges
    let mut v_fracs = Vec::with_capacity(ny + 1);
    for j in 0..=ny {
        let u = (j as f64) / (ny as f64);
        let v = 0.5 * (1.0 - (PI * u).cos());
        let blended = 0.45 * u + 0.55 * v;
        v_fracs.push(blended);
    }

    let mut nodes = Vec::with_capacity(n_nodes);
    for (j, &vf) in v_fracs.iter().enumerate() {
        for (i, &(x, indent)) in cols.iter().enumerate() {
            let y_bot = indent;
            let y_top = height - indent;
            let y = y_bot + vf * (y_top - y_bot);
            nodes.push(PlaneFeaNode {
                id: format!("nt_{i}_{j}"),
                position: Vec2(x, y),
            });
        }
    }

    let nid = |i: usize, j: usize| -> String { format!("nt_{i}_{j}") };
    let mut elements = Vec::with_capacity(n_elems);
    let mut eid = 0usize;
    for j in 0..ny {
        for i in 0..nx_total {
            let n00 = nid(i, j);
            let n10 = nid(i + 1, j);
            let n11 = nid(i + 1, j + 1);
            let n01 = nid(i, j + 1);
            let tris = if (i + j) % 2 == 0 {
                [[n00.clone(), n10, n11.clone()], [n00, n11, n01]]
            } else {
                [[n00, n10.clone(), n01.clone()], [n10, n11, n01]]
            };
            for tri in tris {
                elements.push(PlaneCstElement {
                    id: format!("e_{eid}"),
                    nodes: tri,
                    thickness,
                    youngs_modulus,
                    poissons_ratio,
                    yield_strength,
                });
                eid += 1;
            }
        }
    }

    let left_edge = (0..=ny).map(|j| nid(0, j)).collect();
    let right_edge = (0..=ny).map(|j| nid(nx_total, j)).collect();
    let bottom_edge = (0..=nx_total).map(|i| nid(i, 0)).collect();
    let top_edge = (0..=nx_total).map(|i| nid(i, ny)).collect();

    Ok(PlaneMesh2D {
        nodes,
        elements,
        left_edge,
        right_edge,
        bottom_edge,
        top_edge,
        hole_edge: Vec::new(),
    })
}

/// Compute a deterministic Reverse Cuthill-McKee (RCM) permutation on an undirected graph.
fn compute_rcm_ordering(adj: &[Vec<usize>]) -> (Vec<usize>, Vec<usize>) {
    let n = adj.len();
    let mut visited = vec![false; n];
    let mut perm = Vec::with_capacity(n);

    for _ in 0..n {
        // Find lowest-degree unvisited node (deterministic tie-break by index)
        let mut start_opt: Option<(usize, usize)> = None;
        for (idx, nbrs) in adj.iter().enumerate() {
            if !visited.get(idx).copied().unwrap_or(true) {
                let deg = nbrs.len();
                match start_opt {
                    None => start_opt = Some((deg, idx)),
                    Some((best_deg, best_idx)) if (deg, idx) < (best_deg, best_idx) => {
                        start_opt = Some((deg, idx));
                    }
                    _ => {}
                }
            }
        }
        let Some((_, seed)) = start_opt else {
            break;
        };

        // Pseudo-peripheral node heuristic: 1-step BFS from seed, pick farthest lowest-degree node
        let mut dist = vec![usize::MAX; n];
        let mut q = VecDeque::new();
        if let Some(d) = dist.get_mut(seed) {
            *d = 0;
        }
        q.push_back(seed);
        let mut farthest = seed;
        let mut max_d = 0usize;
        while let Some(u) = q.pop_front() {
            let du = dist.get(u).copied().unwrap_or(0);
            let deg_u = adj.get(u).map_or(0, Vec::len);
            let deg_far = adj.get(farthest).map_or(0, Vec::len);
            if du > max_d || (du == max_d && (deg_u, u) < (deg_far, farthest)) {
                max_d = du;
                farthest = u;
            }
            if let Some(nbrs) = adj.get(u) {
                for &v in nbrs {
                    if !visited.get(v).copied().unwrap_or(true)
                        && dist.get(v).copied().unwrap_or(0) == usize::MAX
                    {
                        if let Some(dv) = dist.get_mut(v) {
                            *dv = du + 1;
                        }
                        q.push_back(v);
                    }
                }
            }
        }

        // Cuthill-McKee BFS from `farthest`
        let mut comp = Vec::new();
        let mut bfs = VecDeque::new();
        if let Some(vis) = visited.get_mut(farthest) {
            *vis = true;
        }
        bfs.push_back(farthest);
        while let Some(u) = bfs.pop_front() {
            comp.push(u);
            if let Some(nbrs) = adj.get(u) {
                let mut unvis: Vec<(usize, usize)> = nbrs
                    .iter()
                    .copied()
                    .filter(|&v| !visited.get(v).copied().unwrap_or(true))
                    .map(|v| (adj.get(v).map_or(0, Vec::len), v))
                    .collect();
                unvis.sort_unstable();
                for (_, v) in unvis {
                    if !visited.get(v).copied().unwrap_or(true) {
                        if let Some(vis) = visited.get_mut(v) {
                            *vis = true;
                        }
                        bfs.push_back(v);
                    }
                }
            }
        }
        comp.reverse();
        perm.extend(comp);
    }

    let mut inv_perm = vec![0usize; n];
    for (new_idx, &old_idx) in perm.iter().enumerate() {
        if let Some(slot) = inv_perm.get_mut(old_idx) {
            *slot = new_idx;
        }
    }
    (perm, inv_perm)
}

/// Diagonally equilibrated Skyline (Profile) Cholesky `L * L^T` solver for SPD finite element matrices.
fn solve_skyline_cholesky(
    col_start: &[usize],
    row_offset: &[usize],
    skyline: &mut [f64],
    rhs: &[f64],
) -> CadResult<Vec<f64>> {
    let n = col_start.len();
    if n == 0 {
        return Ok(Vec::new());
    }

    let idx_of = |i: usize, j: usize| -> Option<usize> {
        let cs = col_start.get(i).copied()?;
        let off = row_offset.get(i).copied()?;
        if j < cs || j > i {
            return None;
        }
        Some(off + (j - cs))
    };

    // Diagonal scaling D^(-1/2) * K * D^(-1/2)
    let mut inv_sqrt_d = vec![1.0f64; n];
    for i in 0..n {
        let d_idx = idx_of(i, i).ok_or_else(|| {
            CadError::InvalidGeometry("internal skyline indexing error".to_string())
        })?;
        let d = skyline.get(d_idx).copied().unwrap_or(0.0);
        if !d.is_finite() || d <= 1e-18 {
            return Err(CadError::InvalidGeometry(
                "singular or unconstrained 2D continuum FEA system (zero stiffness diagonal)"
                    .to_string(),
            ));
        }
        if let Some(slot) = inv_sqrt_d.get_mut(i) {
            *slot = 1.0 / d.sqrt();
        }
    }

    for i in 0..n {
        let cs = col_start.get(i).copied().unwrap_or(i);
        let si = inv_sqrt_d.get(i).copied().unwrap_or(1.0);
        let off = row_offset.get(i).copied().unwrap_or(0);
        for j in cs..=i {
            let sj = inv_sqrt_d.get(j).copied().unwrap_or(1.0);
            if let Some(val) = skyline.get_mut(off + (j - cs)) {
                *val *= si * sj;
            }
        }
    }

    // In-place Skyline Cholesky factorization
    for i in 0..n {
        let cs_i = col_start.get(i).copied().unwrap_or(i);
        let off_i = row_offset.get(i).copied().unwrap_or(0);
        for j in cs_i..=i {
            let cs_j = col_start.get(j).copied().unwrap_or(j);
            let off_j = row_offset.get(j).copied().unwrap_or(0);
            let k_start = cs_i.max(cs_j);
            let mut sum = skyline.get(off_i + (j - cs_i)).copied().unwrap_or(0.0);
            for k in k_start..j {
                let lik = skyline.get(off_i + (k - cs_i)).copied().unwrap_or(0.0);
                let ljk = skyline.get(off_j + (k - cs_j)).copied().unwrap_or(0.0);
                sum -= lik * ljk;
            }
            if i == j {
                if !sum.is_finite() || sum <= 1e-12 {
                    return Err(CadError::InvalidGeometry(
                        "singular or unconstrained 2D continuum FEA system (rigid-body mechanism detected)"
                            .to_string(),
                    ));
                }
                if let Some(slot) = skyline.get_mut(off_i + (i - cs_i)) {
                    *slot = sum.sqrt();
                }
            } else {
                let ljj = skyline.get(off_j + (j - cs_j)).copied().unwrap_or(1.0);
                if let Some(slot) = skyline.get_mut(off_i + (j - cs_i)) {
                    *slot = sum / ljj;
                }
            }
        }
    }

    // Forward substitution: L * y = D^(-1/2) * rhs
    let mut y = vec![0.0f64; n];
    for i in 0..n {
        let cs_i = col_start.get(i).copied().unwrap_or(i);
        let off_i = row_offset.get(i).copied().unwrap_or(0);
        let si = inv_sqrt_d.get(i).copied().unwrap_or(1.0);
        let mut sum = rhs.get(i).copied().unwrap_or(0.0) * si;
        for j in cs_i..i {
            let lij = skyline.get(off_i + (j - cs_i)).copied().unwrap_or(0.0);
            let yj = y.get(j).copied().unwrap_or(0.0);
            sum -= lij * yj;
        }
        let lii = skyline.get(off_i + (i - cs_i)).copied().unwrap_or(1.0);
        if let Some(slot) = y.get_mut(i) {
            *slot = sum / lii;
        }
    }

    // Backward substitution: L^T * z = y (contiguous row scatter)
    let mut z = y;
    for i in (0..n).rev() {
        let cs_i = col_start.get(i).copied().unwrap_or(i);
        let off_i = row_offset.get(i).copied().unwrap_or(0);
        let lii = skyline.get(off_i + (i - cs_i)).copied().unwrap_or(1.0);
        let zi = z.get(i).copied().unwrap_or(0.0) / lii;
        if let Some(slot) = z.get_mut(i) {
            *slot = zi;
        }
        for j in cs_i..i {
            let lij = skyline.get(off_i + (j - cs_i)).copied().unwrap_or(0.0);
            if let Some(slot) = z.get_mut(j) {
                *slot -= lij * zi;
            }
        }
    }

    // Unscale: x = D^(-1/2) * z
    let mut x = vec![0.0f64; n];
    for i in 0..n {
        let val = inv_sqrt_d.get(i).copied().unwrap_or(1.0) * z.get(i).copied().unwrap_or(0.0);
        if !val.is_finite() {
            return Err(CadError::InvalidGeometry(
                "2D continuum FEA solver produced non-finite displacement".to_string(),
            ));
        }
        if let Some(slot) = x.get_mut(i) {
            *slot = val;
        }
    }
    Ok(x)
}

/// Solve a 2D continuum Plane-Stress or Plane-Strain Constant-Strain-Triangle (CST) FEA model.
pub fn solve_plane_fea(spec: &PlaneFeaModelSpec) -> CadResult<PlaneFeaSolutionReport> {
    if spec.nodes.len() < 3 {
        return Err(CadError::InvalidParameter {
            name: "nodes".to_string(),
            reason: "2D continuum model requires at least 3 nodes".to_string(),
        });
    }
    if spec.nodes.len() > MAX_PLANE_FEA_NODES {
        return Err(CadError::InvalidParameter {
            name: "nodes".to_string(),
            reason: format!(
                "node count {} exceeds MAX_PLANE_FEA_NODES ({MAX_PLANE_FEA_NODES})",
                spec.nodes.len()
            ),
        });
    }
    if spec.elements.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "elements".to_string(),
            reason: "2D continuum model requires at least 1 CST element".to_string(),
        });
    }
    if spec.elements.len() > MAX_PLANE_FEA_ELEMENTS {
        return Err(CadError::InvalidParameter {
            name: "elements".to_string(),
            reason: format!(
                "element count {} exceeds MAX_PLANE_FEA_ELEMENTS ({MAX_PLANE_FEA_ELEMENTS})",
                spec.elements.len()
            ),
        });
    }

    let total_dofs = spec.nodes.len() * 2;
    if total_dofs > MAX_PLANE_FEA_DOFS {
        return Err(CadError::InvalidParameter {
            name: "total_dofs".to_string(),
            reason: format!(
                "DOF count {total_dofs} exceeds MAX_PLANE_FEA_DOFS ({MAX_PLANE_FEA_DOFS})"
            ),
        });
    }

    // Index nodes deterministically
    let mut node_map: BTreeMap<String, usize> = BTreeMap::new();
    for (idx, n) in spec.nodes.iter().enumerate() {
        if n.id.trim().is_empty() {
            return Err(CadError::InvalidParameter {
                name: "node.id".to_string(),
                reason: "node ID cannot be empty".to_string(),
            });
        }
        if !n.position.is_finite() {
            return Err(CadError::InvalidParameter {
                name: format!("node.{}.position", n.id),
                reason: "node coordinates must be finite".to_string(),
            });
        }
        if node_map.insert(n.id.clone(), idx).is_some() {
            return Err(CadError::InvalidParameter {
                name: "node.id".to_string(),
                reason: format!("duplicate node ID `{}`", n.id),
            });
        }
    }

    // Precompute element matrices (B, D, ke, area) and verify every element
    struct PreElement {
        node_idx: [usize; 3],
        dofs: [usize; 6],
        area: f64,
        centroid: Vec2,
        b: [[f64; 6]; 3],
        d: [[f64; 3]; 3],
        ke: [[f64; 6]; 6],
    }

    let mut elem_ids: BTreeMap<String, usize> = BTreeMap::new();
    let mut pre_elems = Vec::with_capacity(spec.elements.len());
    for (eidx, el) in spec.elements.iter().enumerate() {
        if el.id.trim().is_empty() {
            return Err(CadError::InvalidParameter {
                name: "element.id".to_string(),
                reason: "element ID cannot be empty".to_string(),
            });
        }
        if elem_ids.insert(el.id.clone(), eidx).is_some() {
            return Err(CadError::InvalidParameter {
                name: "element.id".to_string(),
                reason: format!("duplicate element ID `{}`", el.id),
            });
        }
        validate_positive_finite(&format!("element.{}.thickness", el.id), el.thickness)?;
        validate_positive_finite(
            &format!("element.{}.youngs_modulus", el.id),
            el.youngs_modulus,
        )?;
        validate_poissons_ratio(
            &format!("element.{}.poissons_ratio", el.id),
            el.poissons_ratio,
        )?;
        if let Some(sy) = el.yield_strength {
            validate_positive_finite(&format!("element.{}.yield_strength", el.id), sy)?;
        }

        let i0 = *node_map
            .get(&el.nodes[0])
            .ok_or_else(|| CadError::InvalidParameter {
                name: format!("element.{}.nodes[0]", el.id),
                reason: format!("unknown node `{}`", el.nodes[0]),
            })?;
        let i1 = *node_map
            .get(&el.nodes[1])
            .ok_or_else(|| CadError::InvalidParameter {
                name: format!("element.{}.nodes[1]", el.id),
                reason: format!("unknown node `{}`", el.nodes[1]),
            })?;
        let i2 = *node_map
            .get(&el.nodes[2])
            .ok_or_else(|| CadError::InvalidParameter {
                name: format!("element.{}.nodes[2]", el.id),
                reason: format!("unknown node `{}`", el.nodes[2]),
            })?;
        if i0 == i1 || i1 == i2 || i2 == i0 {
            return Err(CadError::InvalidGeometry(format!(
                "element `{}` references duplicate node indices",
                el.id
            )));
        }

        let p0 = spec
            .nodes
            .get(i0)
            .ok_or_else(|| CadError::InvalidGeometry("missing node".to_string()))?
            .position;
        let p1 = spec
            .nodes
            .get(i1)
            .ok_or_else(|| CadError::InvalidGeometry("missing node".to_string()))?
            .position;
        let p2 = spec
            .nodes
            .get(i2)
            .ok_or_else(|| CadError::InvalidGeometry("missing node".to_string()))?
            .position;

        let d = constitutive_matrix_2d(spec.mode, el.youngs_modulus, el.poissons_ratio)?;
        let (b, area) = cst_strain_displacement_matrix(p0, p1, p2)?;
        let ke = cst_element_stiffness(p0, p1, p2, el.thickness, &d)?;
        let centroid = Vec2((p0.0 + p1.0 + p2.0) / 3.0, (p0.1 + p1.1 + p2.1) / 3.0);

        pre_elems.push(PreElement {
            node_idx: [i0, i1, i2],
            dofs: [2 * i0, 2 * i0 + 1, 2 * i1, 2 * i1 + 1, 2 * i2, 2 * i2 + 1],
            area,
            centroid,
            b,
            d,
            ke,
        });
    }

    // Parse boundary conditions
    let mut is_constrained = vec![false; total_dofs];
    let mut prescribed = vec![0.0f64; total_dofs];
    for sup in &spec.supports {
        let &ni = node_map
            .get(&sup.node_id)
            .ok_or_else(|| CadError::InvalidParameter {
                name: "support.node_id".to_string(),
                reason: format!("unknown node `{}`", sup.node_id),
            })?;
        validate_finite("support.prescribed_ux", sup.prescribed_ux)?;
        validate_finite("support.prescribed_uy", sup.prescribed_uy)?;
        if sup.fix_x {
            if let Some(c) = is_constrained.get_mut(2 * ni) {
                *c = true;
            }
            if let Some(p) = prescribed.get_mut(2 * ni) {
                *p = sup.prescribed_ux;
            }
        }
        if sup.fix_y {
            if let Some(c) = is_constrained.get_mut(2 * ni + 1) {
                *c = true;
            }
            if let Some(p) = prescribed.get_mut(2 * ni + 1) {
                *p = sup.prescribed_uy;
            }
        }
    }

    let constrained_dofs = is_constrained.iter().filter(|&&c| c).count();
    if constrained_dofs < 3 {
        return Err(CadError::InvalidGeometry(format!(
            "2D continuum model requires at least 3 constrained DOFs to prevent rigid-body motion (got {constrained_dofs})"
        )));
    }

    // Assemble external load vector F (nodal forces + consistent edge tractions)
    let mut f_ext = vec![0.0f64; total_dofs];
    for load in &spec.nodal_loads {
        let &ni = node_map
            .get(&load.node_id)
            .ok_or_else(|| CadError::InvalidParameter {
                name: "nodal_load.node_id".to_string(),
                reason: format!("unknown node `{}`", load.node_id),
            })?;
        validate_finite("nodal_load.fx", load.fx)?;
        validate_finite("nodal_load.fy", load.fy)?;
        if let Some(slot) = f_ext.get_mut(2 * ni) {
            *slot += load.fx;
        }
        if let Some(slot) = f_ext.get_mut(2 * ni + 1) {
            *slot += load.fy;
        }
    }
    for tr in &spec.edge_tractions {
        let &ia = node_map
            .get(&tr.node_a)
            .ok_or_else(|| CadError::InvalidParameter {
                name: "edge_traction.node_a".to_string(),
                reason: format!("unknown node `{}`", tr.node_a),
            })?;
        let &ib = node_map
            .get(&tr.node_b)
            .ok_or_else(|| CadError::InvalidParameter {
                name: "edge_traction.node_b".to_string(),
                reason: format!("unknown node `{}`", tr.node_b),
            })?;
        validate_finite("edge_traction.tx", tr.tx)?;
        validate_finite("edge_traction.ty", tr.ty)?;
        validate_positive_finite("edge_traction.thickness", tr.thickness)?;
        let pa = spec
            .nodes
            .get(ia)
            .ok_or_else(|| CadError::InvalidGeometry("missing node".to_string()))?
            .position;
        let pb = spec
            .nodes
            .get(ib)
            .ok_or_else(|| CadError::InvalidGeometry("missing node".to_string()))?
            .position;
        let edge_len = (pb.0 - pa.0).hypot(pb.1 - pa.1);
        if edge_len <= 1e-14 {
            return Err(CadError::InvalidGeometry(
                "edge_traction references coincident nodes with zero edge length".to_string(),
            ));
        }
        let half_area = 0.5 * edge_len * tr.thickness;
        let fx = half_area * tr.tx;
        let fy = half_area * tr.ty;
        if let Some(slot) = f_ext.get_mut(2 * ia) {
            *slot += fx;
        }
        if let Some(slot) = f_ext.get_mut(2 * ia + 1) {
            *slot += fy;
        }
        if let Some(slot) = f_ext.get_mut(2 * ib) {
            *slot += fx;
        }
        if let Some(slot) = f_ext.get_mut(2 * ib + 1) {
            *slot += fy;
        }
    }

    // Partition free DOFs
    let mut free_of_global: Vec<Option<usize>> = vec![None; total_dofs];
    let mut global_of_free: Vec<usize> = Vec::with_capacity(total_dofs - constrained_dofs);
    for g in 0..total_dofs {
        if !is_constrained.get(g).copied().unwrap_or(false) {
            let fi = global_of_free.len();
            if let Some(slot) = free_of_global.get_mut(g) {
                *slot = Some(fi);
            }
            global_of_free.push(g);
        }
    }
    let free_dofs = global_of_free.len();

    let mut u_global = prescribed.clone();
    let mut skyline_bandwidth = 0usize;

    if free_dofs > 0 {
        // Build sparse adjacency of free DOFs for RCM reordering
        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); free_dofs];
        for pe in &pre_elems {
            let mut local_free = [0usize; 6];
            let mut lf_len = 0usize;
            for &g in &pe.dofs {
                if let Some(fi) = free_of_global.get(g).copied().flatten() {
                    if let Some(slot) = local_free.get_mut(lf_len) {
                        *slot = fi;
                        lf_len += 1;
                    }
                }
            }
            for a in 0..lf_len {
                let fa = local_free.get(a).copied().unwrap_or(0);
                for b in (a + 1)..lf_len {
                    let fb = local_free.get(b).copied().unwrap_or(0);
                    if fa != fb {
                        if let Some(list) = adj.get_mut(fa) {
                            list.push(fb);
                        }
                        if let Some(list) = adj.get_mut(fb) {
                            list.push(fa);
                        }
                    }
                }
            }
        }
        for list in &mut adj {
            list.sort_unstable();
            list.dedup();
        }

        let (perm, inv_perm) = compute_rcm_ordering(&adj);

        // Compute skyline profile (first nonzero column per permuted row)
        let mut col_start: Vec<usize> = (0..free_dofs).collect();
        for pe in &pre_elems {
            let mut p_dofs = [0usize; 6];
            let mut p_len = 0usize;
            for &g in &pe.dofs {
                if let Some(fi) = free_of_global.get(g).copied().flatten() {
                    let pi = inv_perm.get(fi).copied().unwrap_or(fi);
                    if let Some(slot) = p_dofs.get_mut(p_len) {
                        *slot = pi;
                        p_len += 1;
                    }
                }
            }
            for a in 0..p_len {
                let pa = p_dofs.get(a).copied().unwrap_or(0);
                for b in 0..p_len {
                    let pb = p_dofs.get(b).copied().unwrap_or(0);
                    if pb < pa {
                        if let Some(cs) = col_start.get_mut(pa) {
                            if pb < *cs {
                                *cs = pb;
                            }
                        }
                    }
                }
            }
        }

        let mut row_offset = Vec::with_capacity(free_dofs);
        let mut total_sky = 0usize;
        for (i, &cs) in col_start.iter().enumerate() {
            row_offset.push(total_sky);
            let bw = i.saturating_sub(cs) + 1;
            if bw > skyline_bandwidth {
                skyline_bandwidth = bw;
            }
            total_sky += bw;
        }

        let mut skyline = vec![0.0f64; total_sky];
        let mut rhs = vec![0.0f64; free_dofs];
        for (pi, &old_fi) in perm.iter().enumerate() {
            let g = global_of_free.get(old_fi).copied().unwrap_or(0);
            if let Some(slot) = rhs.get_mut(pi) {
                *slot = f_ext.get(g).copied().unwrap_or(0.0);
            }
        }

        // Scatter element stiffness matrices into skyline & accumulate prescribed-DOF load contribution
        for pe in &pre_elems {
            for a in 0..6 {
                let ga = pe.dofs[a];
                let Some(fa) = free_of_global.get(ga).copied().flatten() else {
                    continue;
                };
                let pa = inv_perm.get(fa).copied().unwrap_or(fa);
                let cs_a = col_start.get(pa).copied().unwrap_or(pa);
                let off_a = row_offset.get(pa).copied().unwrap_or(0);

                for b in 0..6 {
                    let gb = pe.dofs[b];
                    let kab = pe.ke[a][b];
                    if let Some(fb) = free_of_global.get(gb).copied().flatten() {
                        let pb = inv_perm.get(fb).copied().unwrap_or(fb);
                        if pb <= pa {
                            if let Some(slot) = skyline.get_mut(off_a + (pb - cs_a)) {
                                *slot += kab;
                            }
                        }
                    } else {
                        let ub = prescribed.get(gb).copied().unwrap_or(0.0);
                        if ub != 0.0 {
                            if let Some(slot) = rhs.get_mut(pa) {
                                *slot -= kab * ub;
                            }
                        }
                    }
                }
            }
        }

        let u_perm = solve_skyline_cholesky(&col_start, &row_offset, &mut skyline, &rhs)?;
        for (pi, &old_fi) in perm.iter().enumerate() {
            let g = global_of_free.get(old_fi).copied().unwrap_or(0);
            if let Some(slot) = u_global.get_mut(g) {
                *slot = u_perm.get(pi).copied().unwrap_or(0.0);
            }
        }
    }

    // Recover internal nodal force vector K * u directly element-by-element (exact & O(E))
    let mut ku_global = vec![0.0f64; total_dofs];
    let mut elem_results = Vec::with_capacity(pre_elems.len());
    let mut nodal_vm_sum = vec![0.0f64; spec.nodes.len()];
    let mut nodal_area_sum = vec![0.0f64; spec.nodes.len()];

    let mut max_vm = 0.0f64;
    let mut min_vm = f64::INFINITY;
    let mut max_s1 = f64::NEG_INFINITY;
    let mut min_s2 = f64::INFINITY;
    let mut max_elem_id = String::new();
    let mut min_sf: Option<f64> = None;
    let mut total_strain_energy = 0.0f64;

    for (pe, el) in pre_elems.iter().zip(spec.elements.iter()) {
        let mut ue = [0.0f64; 6];
        for a in 0..6 {
            ue[a] = u_global.get(pe.dofs[a]).copied().unwrap_or(0.0);
        }

        // Accumulate K * u and element strain energy U_e = 0.5 * u_e^T * k_e * u_e
        let mut elem_energy = 0.0f64;
        for a in 0..6 {
            let mut row_dot = 0.0f64;
            for b in 0..6 {
                row_dot += pe.ke[a][b] * ue[b];
            }
            elem_energy += 0.5 * ue[a] * row_dot;
            if let Some(slot) = ku_global.get_mut(pe.dofs[a]) {
                *slot += row_dot;
            }
        }
        total_strain_energy += elem_energy;

        // Strains: eps = B * u_e
        let mut eps = [0.0f64; 3];
        for r in 0..3 {
            let mut s = 0.0;
            for c in 0..6 {
                s += pe.b[r][c] * ue[c];
            }
            eps[r] = s;
        }
        // Stresses: sigma = D * eps
        let mut sig = [0.0f64; 3];
        for r in 0..3 {
            sig[r] = pe.d[r][0] * eps[0] + pe.d[r][1] * eps[1] + pe.d[r][2] * eps[2];
        }

        let (strain_z, stress_z) = match spec.mode {
            PlaneAnalysisMode::PlaneStress => (
                -el.poissons_ratio / (1.0 - el.poissons_ratio) * (eps[0] + eps[1]),
                0.0,
            ),
            PlaneAnalysisMode::PlaneStrain => (0.0, el.poissons_ratio * (sig[0] + sig[1])),
        };

        let sx = sig[0];
        let sy = sig[1];
        let txy = sig[2];
        let s_avg = 0.5 * (sx + sy);
        let radius = (0.5 * (sx - sy)).hypot(txy);
        let s1 = s_avg + radius;
        let s2 = s_avg - radius;
        let principal_angle_deg = 0.5 * (2.0 * txy).atan2(sx - sy).to_degrees();

        // Full 3D von Mises stress (exact for both Plane Stress [sz=0] and Plane Strain [sz=nu*(sx+sy)])
        let vm_sq = 0.5 * ((sx - sy).powi(2) + (sy - stress_z).powi(2) + (stress_z - sx).powi(2))
            + 3.0 * txy * txy;
        let vm = vm_sq.max(0.0).sqrt();

        if vm >= max_vm {
            max_vm = vm;
            max_elem_id = el.id.clone();
        }
        if vm < min_vm {
            min_vm = vm;
        }
        if s1 > max_s1 {
            max_s1 = s1;
        }
        if s2 < min_s2 {
            min_s2 = s2;
        }

        let sf = match el.yield_strength {
            Some(sy_val) if vm > 1e-12 => Some(sy_val / vm),
            _ => None,
        };
        if let Some(sf_val) = sf {
            min_sf = Some(match min_sf {
                Some(cur) => cur.min(sf_val),
                None => sf_val,
            });
        }

        // Accumulate area-weighted nodal von Mises stress
        for &ni in &pe.node_idx {
            if let Some(slot) = nodal_vm_sum.get_mut(ni) {
                *slot += vm * pe.area;
            }
            if let Some(slot) = nodal_area_sum.get_mut(ni) {
                *slot += pe.area;
            }
        }

        elem_results.push(PlaneCstElementResult {
            id: el.id.clone(),
            node_indices: pe.node_idx,
            area: pe.area,
            centroid: pe.centroid,
            thickness: el.thickness,
            strain_x: eps[0],
            strain_y: eps[1],
            shear_strain_xy: eps[2],
            strain_z,
            stress_x: sx,
            stress_y: sy,
            shear_stress_xy: txy,
            stress_z,
            principal_s1: s1,
            principal_s2: s2,
            principal_angle_deg,
            max_shear_stress: radius,
            von_mises_stress: vm,
            safety_factor_yield: sf,
            strain_energy: elem_energy,
        });
    }

    if !min_vm.is_finite() {
        min_vm = 0.0;
    }
    if !max_s1.is_finite() {
        max_s1 = 0.0;
    }
    if !min_s2.is_finite() {
        min_s2 = 0.0;
    }

    // Build nodal results, reactions R = K*u - F_ext on constrained DOFs, and global equilibrium
    let mut node_results = Vec::with_capacity(spec.nodes.len());
    let mut max_disp = 0.0f64;
    let mut sum_app_fx = 0.0f64;
    let mut sum_app_fy = 0.0f64;
    let mut sum_rea_fx = 0.0f64;
    let mut sum_rea_fy = 0.0f64;
    let mut sum_mz = 0.0f64;
    let mut force_scale = 0.0f64;
    let mut external_work = 0.0f64;

    for (ni, n) in spec.nodes.iter().enumerate() {
        let ux = u_global.get(2 * ni).copied().unwrap_or(0.0);
        let uy = u_global.get(2 * ni + 1).copied().unwrap_or(0.0);
        let mag = ux.hypot(uy);
        if mag > max_disp {
            max_disp = mag;
        }

        let fx_app = f_ext.get(2 * ni).copied().unwrap_or(0.0);
        let fy_app = f_ext.get(2 * ni + 1).copied().unwrap_or(0.0);
        let rfx = if is_constrained.get(2 * ni).copied().unwrap_or(false) {
            ku_global.get(2 * ni).copied().unwrap_or(0.0) - fx_app
        } else {
            0.0
        };
        let rfy = if is_constrained.get(2 * ni + 1).copied().unwrap_or(false) {
            ku_global.get(2 * ni + 1).copied().unwrap_or(0.0) - fy_app
        } else {
            0.0
        };

        sum_app_fx += fx_app;
        sum_app_fy += fy_app;
        sum_rea_fx += rfx;
        sum_rea_fy += rfy;
        let tot_fx = fx_app + rfx;
        let tot_fy = fy_app + rfy;
        sum_mz += n.position.0 * tot_fy - n.position.1 * tot_fx;
        force_scale = force_scale
            .max(fx_app.abs())
            .max(fy_app.abs())
            .max(rfx.abs())
            .max(rfy.abs());

        // Total external work by both applied forces & support reactions over prescribed displacements
        external_work += 0.5 * (tot_fx * ux + tot_fy * uy);

        let a_sum = nodal_area_sum.get(ni).copied().unwrap_or(0.0);
        let nodal_vm = if a_sum > 1e-18 {
            nodal_vm_sum.get(ni).copied().unwrap_or(0.0) / a_sum
        } else {
            0.0
        };

        node_results.push(PlaneFeaNodeResult {
            id: n.id.clone(),
            position: n.position,
            ux,
            uy,
            disp_magnitude: mag,
            reaction_fx: rfx,
            reaction_fy: rfy,
            nodal_von_mises: nodal_vm,
        });
    }

    let residual_fx = sum_app_fx + sum_rea_fx;
    let residual_fy = sum_app_fy + sum_rea_fy;
    let residual_mz = sum_mz;
    let char_len = spec.nodes.iter().fold(1.0f64, |acc, n| {
        acc.max(n.position.0.abs()).max(n.position.1.abs())
    });
    let denom = (force_scale * (spec.nodes.len() as f64).sqrt()).max(1.0);
    let rel_res = residual_fx
        .abs()
        .max(residual_fy.abs())
        .max(residual_mz.abs() / char_len)
        / denom;
    let balanced = rel_res < 1e-6;

    Ok(PlaneFeaSolutionReport {
        name: spec.name.clone(),
        mode: spec.mode,
        node_count: spec.nodes.len(),
        element_count: spec.elements.len(),
        total_dofs,
        free_dofs,
        constrained_dofs,
        skyline_bandwidth,
        nodes: node_results,
        elements: elem_results,
        max_displacement: max_disp,
        max_von_mises_stress: max_vm,
        min_von_mises_stress: min_vm,
        max_principal_s1: max_s1,
        min_principal_s2: min_s2,
        max_element_id: max_elem_id,
        min_safety_factor_yield: min_sf,
        total_strain_energy,
        external_work,
        equilibrium: PlaneEquilibriumReport {
            sum_applied_fx: sum_app_fx,
            sum_applied_fy: sum_app_fy,
            sum_reaction_fx: sum_rea_fx,
            sum_reaction_fy: sum_rea_fy,
            residual_fx,
            residual_fy,
            residual_mz,
            relative_residual: rel_res,
            balanced,
        },
    })
}

/// Map normalized stress scalar `t in [0, 1]` to a deterministic engineering thermal/turbo RGB hex color.
pub fn von_mises_color_hex(t: f64) -> String {
    let clamped = if t.is_finite() {
        t.clamp(0.0, 1.0)
    } else {
        0.0
    };
    const STOPS: [(f64, [f64; 3]); 6] = [
        (0.00, [43.0, 92.0, 143.0]),  // Deep engineering blue
        (0.20, [42.0, 168.0, 168.0]), // Cyan-teal
        (0.45, [89.0, 201.0, 89.0]),  // Green
        (0.68, [242.0, 208.0, 59.0]), // Yellow
        (0.86, [232.0, 108.0, 37.0]), // Orange
        (1.00, [201.0, 29.0, 36.0]),  // Crimson red
    ];

    let mut rgb = STOPS[0].1;
    for pair in STOPS.windows(2) {
        if let (Some(&(t0, c0)), Some(&(t1, c1))) = (pair.first(), pair.get(1)) {
            if clamped >= t0 && clamped <= t1 {
                let u = if (t1 - t0).abs() > 1e-12 {
                    (clamped - t0) / (t1 - t0)
                } else {
                    0.0
                };
                rgb = [
                    c0[0] + u * (c1[0] - c0[0]),
                    c0[1] + u * (c1[1] - c0[1]),
                    c0[2] + u * (c1[2] - c0[2]),
                ];
                break;
            }
        }
    }
    let r = (rgb[0].round() as i32).clamp(0, 255);
    let g = (rgb[1].round() as i32).clamp(0, 255);
    let b = (rgb[2].round() as i32).clamp(0, 255);
    format!("#{r:02x}{g:02x}{b:02x}")
}

fn escape_xml(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

/// Export a deterministic, publication-grade color-mapped SVG von Mises stress contour plot.
pub fn export_plane_fea_svg(
    spec: &PlaneFeaModelSpec,
    report: &PlaneFeaSolutionReport,
    options: &PlaneSvgOptions,
) -> CadResult<String> {
    if report.nodes.is_empty() || report.elements.is_empty() {
        return Err(CadError::InvalidGeometry(
            "cannot export SVG contour for empty 2D FEA solution".to_string(),
        ));
    }
    validate_positive_finite("svg.width_px", options.width_px)?;
    validate_positive_finite("svg.height_px", options.height_px)?;
    validate_finite("svg.deformation_scale", options.deformation_scale)?;

    let scale_d = options.deformation_scale;
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for n in &report.nodes {
        for &(x, y) in &[
            (n.position.0, n.position.1),
            (n.position.0 + scale_d * n.ux, n.position.1 + scale_d * n.uy),
        ] {
            min_x = min_x.min(x);
            max_x = max_x.max(x);
            min_y = min_y.min(y);
            max_y = max_y.max(y);
        }
    }

    let span_x = (max_x - min_x).max(1e-9);
    let span_y = (max_y - min_y).max(1e-9);
    let pad_left = 48.0;
    let pad_top = 56.0;
    let pad_bottom = 52.0;
    let legend_w = 138.0;
    let plot_w = (options.width_px - pad_left - legend_w - 24.0).max(80.0);
    let plot_h = (options.height_px - pad_top - pad_bottom).max(80.0);
    let px_scale = (plot_w / span_x).min(plot_h / span_y);
    let ox = pad_left + 0.5 * (plot_w - span_x * px_scale);
    let oy = pad_top + 0.5 * (plot_h - span_y * px_scale);

    let map_pt = |x: f64, y: f64| -> (f64, f64) {
        let sx = ox + (x - min_x) * px_scale;
        let sy = oy + (max_y - y) * px_scale;
        (sx, sy)
    };

    let vm_min = report.min_von_mises_stress;
    let vm_max = report.max_von_mises_stress;
    let vm_span = (vm_max - vm_min).max(1e-12);
    let mode_label = match report.mode {
        PlaneAnalysisMode::PlaneStress => "Plane Stress (CST)",
        PlaneAnalysisMode::PlaneStrain => "Plane Strain (CST)",
    };

    let mut svg = String::with_capacity(report.elements.len() * 140 + 4096);
    svg.push_str(&format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{:.1}\" height=\"{:.1}\" viewBox=\"0 0 {:.1} {:.1}\">\n",
        options.width_px, options.height_px, options.width_px, options.height_px
    ));
    svg.push_str(
        "<defs>\n<linearGradient id=\"vm-grad\" x1=\"0%\" y1=\"100%\" x2=\"0%\" y2=\"0%\">\n",
    );
    for (pct, val) in [
        (0, 0.0),
        (20, 0.20),
        (45, 0.45),
        (68, 0.68),
        (86, 0.86),
        (100, 1.0),
    ] {
        svg.push_str(&format!(
            "  <stop offset=\"{pct}%\" stop-color=\"{}\"/>\n",
            von_mises_color_hex(val)
        ));
    }
    svg.push_str("</linearGradient>\n</defs>\n");

    // Background & header
    svg.push_str(&format!(
        "<rect x=\"0\" y=\"0\" width=\"{:.1}\" height=\"{:.1}\" fill=\"#f8fafc\"/>\n",
        options.width_px, options.height_px
    ));
    svg.push_str(&format!(
        "<text x=\"20\" y=\"28\" font-family=\"monospace\" font-size=\"15\" font-weight=\"bold\" fill=\"#0f172a\">{}</text>\n",
        escape_xml(&options.title)
    ));
    svg.push_str(&format!(
        "<text x=\"20\" y=\"45\" font-family=\"monospace\" font-size=\"11\" fill=\"#475569\">{} | nodes={} elems={} | max_vm={:.3} {} | max_u={:.4e}</text>\n",
        mode_label,
        report.node_count,
        report.element_count,
        report.max_von_mises_stress,
        escape_xml(&options.stress_unit_label),
        report.max_displacement
    ));

    // Optional undeformed wireframe backdrop when displaying magnified deformed geometry
    if options.show_undeformed_wireframe && scale_d.abs() > 1e-12 {
        svg.push_str("<g id=\"undeformed-wireframe\" fill=\"none\" stroke=\"#94a3b8\" stroke-width=\"0.6\" stroke-dasharray=\"3,2\">\n");
        for el in &report.elements {
            if let (Some(n0), Some(n1), Some(n2)) = (
                report.nodes.get(el.node_indices[0]),
                report.nodes.get(el.node_indices[1]),
                report.nodes.get(el.node_indices[2]),
            ) {
                let (x0, y0) = map_pt(n0.position.0, n0.position.1);
                let (x1, y1) = map_pt(n1.position.0, n1.position.1);
                let (x2, y2) = map_pt(n2.position.0, n2.position.1);
                svg.push_str(&format!(
                    "  <polygon points=\"{x0:.2},{y0:.2} {x1:.2},{y1:.2} {x2:.2},{y2:.2}\"/>\n"
                ));
            }
        }
        svg.push_str("</g>\n");
    }

    // Color-mapped CST stress contour triangles
    let edge_stroke = if options.show_mesh_edges {
        " stroke=\"#0f172a\" stroke-opacity=\"0.22\" stroke-width=\"0.45\""
    } else {
        " stroke=\"none\""
    };
    svg.push_str(&format!("<g id=\"contour-mesh\"{edge_stroke}>\n"));
    for el in &report.elements {
        if let (Some(n0), Some(n1), Some(n2)) = (
            report.nodes.get(el.node_indices[0]),
            report.nodes.get(el.node_indices[1]),
            report.nodes.get(el.node_indices[2]),
        ) {
            let (x0, y0) = map_pt(
                n0.position.0 + scale_d * n0.ux,
                n0.position.1 + scale_d * n0.uy,
            );
            let (x1, y1) = map_pt(
                n1.position.0 + scale_d * n1.ux,
                n1.position.1 + scale_d * n1.uy,
            );
            let (x2, y2) = map_pt(
                n2.position.0 + scale_d * n2.ux,
                n2.position.1 + scale_d * n2.uy,
            );
            let t = if (vm_max - vm_min).abs() <= 1e-12 {
                0.5
            } else {
                (el.von_mises_stress - vm_min) / vm_span
            };
            let color = von_mises_color_hex(t);
            svg.push_str(&format!(
                "  <polygon class=\"cst-tri\" data-elem=\"{}\" data-vm=\"{:.4}\" points=\"{x0:.2},{y0:.2} {x1:.2},{y1:.2} {x2:.2},{y2:.2}\" fill=\"{color}\"/>\n",
                escape_xml(&el.id),
                el.von_mises_stress
            ));
        }
    }
    svg.push_str("</g>\n");

    // Supports and nodal force indicators
    if options.show_supports_and_loads {
        let mut node_lookup: BTreeMap<&str, &PlaneFeaNodeResult> = BTreeMap::new();
        for nr in &report.nodes {
            node_lookup.insert(&nr.id, nr);
        }
        svg.push_str("<g id=\"boundary-conditions\">\n");
        for sup in &spec.supports {
            if let Some(nr) = node_lookup.get(sup.node_id.as_str()) {
                let (sx, sy) = map_pt(
                    nr.position.0 + scale_d * nr.ux,
                    nr.position.1 + scale_d * nr.uy,
                );
                if sup.fix_x && sup.fix_y {
                    svg.push_str(&format!(
                        "  <polygon class=\"bc-fixed\" points=\"{sx:.2},{sy:.2} {:.2},{:.2} {:.2},{:.2}\" fill=\"#1e293b\"/>\n",
                        sx - 5.0, sy + 7.0, sx + 5.0, sy + 7.0
                    ));
                } else {
                    svg.push_str(&format!(
                        "  <circle class=\"bc-roller\" cx=\"{sx:.2}\" cy=\"{sy:.2}\" r=\"3.0\" fill=\"#0ea5e9\" stroke=\"#0f172a\" stroke-width=\"0.8\"/>\n"
                    ));
                }
            }
        }
        svg.push_str("</g>\n");
    }

    // Colorbar legend
    let bar_x = options.width_px - legend_w + 14.0;
    let bar_y = pad_top + 10.0;
    let bar_w = 22.0;
    let bar_h = (plot_h - 24.0).max(100.0);
    svg.push_str("<g id=\"colorbar\">\n");
    svg.push_str(&format!(
        "  <text x=\"{bar_x:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"11\" font-weight=\"bold\" fill=\"#0f172a\">von Mises ({})</text>\n",
        bar_y - 8.0,
        escape_xml(&options.stress_unit_label)
    ));
    svg.push_str(&format!(
        "  <rect x=\"{bar_x:.1}\" y=\"{bar_y:.1}\" width=\"{bar_w:.1}\" height=\"{bar_h:.1}\" fill=\"url(#vm-grad)\" stroke=\"#334155\" stroke-width=\"1\"/>\n"
    ));
    for step in 0..=4 {
        let frac = (step as f64) / 4.0;
        let ty = bar_y + (1.0 - frac) * bar_h;
        let val = vm_min + frac * (vm_max - vm_min);
        svg.push_str(&format!(
            "  <line x1=\"{:.1}\" y1=\"{ty:.1}\" x2=\"{:.1}\" y2=\"{ty:.1}\" stroke=\"#334155\" stroke-width=\"1\"/>\n",
            bar_x + bar_w,
            bar_x + bar_w + 5.0
        ));
        svg.push_str(&format!(
            "  <text x=\"{:.1}\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"10\" fill=\"#1e293b\">{val:.3}</text>\n",
            bar_x + bar_w + 8.0,
            ty + 3.5
        ));
    }
    svg.push_str("</g>\n");

    // Footer equilibrium / safety summary
    let sf_text = match report.min_safety_factor_yield {
        Some(sf) => format!("min_SF={sf:.2}"),
        None => "min_SF=n/a".to_string(),
    };
    svg.push_str(&format!(
        "<text x=\"20\" y=\"{:.1}\" font-family=\"monospace\" font-size=\"10\" fill=\"#475569\">equilibrium={} (rel_res={:.2e}) | {} | strain_energy={:.4e} | peak_elem={}</text>\n",
        options.height_px - 16.0,
        report.equilibrium.balanced,
        report.equilibrium.relative_residual,
        sf_text,
        report.total_strain_energy,
        escape_xml(&report.max_element_id)
    ));
    svg.push_str("</svg>\n");
    Ok(svg)
}

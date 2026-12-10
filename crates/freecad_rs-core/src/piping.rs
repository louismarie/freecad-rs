use crate::error::{CadError, CadResult};
use crate::math::Vec3;
use crate::mesh::{analyze_mesh, TriangleMesh};
use serde::{Deserialize, Serialize};
use std::f64::consts::{LN_10, PI};

/// Standard gravitational acceleration `g` (m/s^2).
pub const STANDARD_GRAVITY_M_S2: f64 = 9.80665;
/// Maximum waypoints permitted in a single 3D pipe run.
pub const MAX_PIPE_WAYPOINTS: usize = 2_000;
/// Maximum parallel/series branches permitted in a piping network.
pub const MAX_PIPE_BRANCHES: usize = 256;
/// Maximum total circumferential segments on a swept 3D pipe mesh.
pub const MAX_PIPE_CIRC_SEGMENTS: usize = 128;

/// Built-in engineering fluid property presets.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum FluidPreset {
    Water20C,
    Water60C,
    OilSae30,
    Glycol50,
    Air20C,
}

/// Physical thermophysical properties of an incompressible Newtonian fluid.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FluidProperties {
    pub name: String,
    /// Fluid mass density `rho` (kg/m^3).
    pub density_kg_m3: f64,
    /// Dynamic viscosity `mu` (Pa·s).
    pub dynamic_viscosity_pa_s: f64,
}

impl FluidProperties {
    /// Construct from a standard engineering fluid preset.
    pub fn from_preset(preset: FluidPreset) -> Self {
        match preset {
            FluidPreset::Water20C => Self {
                name: "Water_20C".to_string(),
                density_kg_m3: 998.2,
                dynamic_viscosity_pa_s: 1.002e-3,
            },
            FluidPreset::Water60C => Self {
                name: "Water_60C".to_string(),
                density_kg_m3: 983.2,
                dynamic_viscosity_pa_s: 4.665e-4,
            },
            FluidPreset::OilSae30 => Self {
                name: "Oil_SAE30".to_string(),
                density_kg_m3: 875.0,
                dynamic_viscosity_pa_s: 0.29,
            },
            FluidPreset::Glycol50 => Self {
                name: "Glycol_50pct".to_string(),
                density_kg_m3: 1068.0,
                dynamic_viscosity_pa_s: 3.8e-3,
            },
            FluidPreset::Air20C => Self {
                name: "Air_20C".to_string(),
                density_kg_m3: 1.204,
                dynamic_viscosity_pa_s: 1.825e-5,
            },
        }
    }

    /// Kinematic viscosity `nu = mu / rho` (m^2/s).
    pub fn kinematic_viscosity_m2_s(&self) -> f64 {
        self.dynamic_viscosity_pa_s / self.density_kg_m3
    }

    pub fn validate(&self) -> CadResult<()> {
        if !self.density_kg_m3.is_finite() || self.density_kg_m3 <= 0.0 {
            return Err(CadError::InvalidParameter {
                name: "fluid.density_kg_m3".to_string(),
                reason: "must be finite and > 0".to_string(),
            });
        }
        if !self.dynamic_viscosity_pa_s.is_finite() || self.dynamic_viscosity_pa_s <= 0.0 {
            return Err(CadError::InvalidParameter {
                name: "fluid.dynamic_viscosity_pa_s".to_string(),
                reason: "must be finite and > 0".to_string(),
            });
        }
        Ok(())
    }
}

/// Standard pipe material absolute roughness presets (meters).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum PipeMaterial {
    /// Drawn copper/brass/stainless tubing (`eps = 0.0015 mm`).
    DrawnTubing,
    /// Commercial steel / wrought iron (`eps = 0.045 mm`).
    CommercialSteel,
    /// Galvanized iron (`eps = 0.15 mm`).
    GalvanizedIron,
    /// Cast iron (`eps = 0.26 mm`).
    CastIron,
    /// Smooth PVC / HDPE (`eps = 0.0015 mm`).
    PvcSmooth,
    /// Concrete pipe (`eps = 1.0 mm`).
    Concrete,
}

impl PipeMaterial {
    /// Absolute surface roughness `epsilon` in meters.
    pub fn roughness_m(self) -> f64 {
        match self {
            PipeMaterial::DrawnTubing | PipeMaterial::PvcSmooth => 1.5e-6,
            PipeMaterial::CommercialSteel => 4.5e-5,
            PipeMaterial::GalvanizedIron => 1.5e-4,
            PipeMaterial::CastIron => 2.6e-4,
            PipeMaterial::Concrete => 1.0e-3,
        }
    }
}

/// Standard hydraulic minor-loss fitting & valve types (Crane TP-410 / Munson).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum PipeFittingKind {
    Elbow90Standard,
    Elbow90LongRadius,
    Elbow45Standard,
    TeeLineFlow,
    TeeBranchFlow,
    GateValveOpen,
    BallValveOpen,
    ButterflyValveOpen,
    GlobeValveOpen,
    CheckValveSwing,
    EntranceSharp,
    ExitDischarge,
    Custom { k: f64 },
}

impl PipeFittingKind {
    /// Default dimensionless minor loss coefficient `K`.
    pub fn default_k(self) -> f64 {
        match self {
            PipeFittingKind::Elbow90Standard => 0.90,
            PipeFittingKind::Elbow90LongRadius => 0.60,
            PipeFittingKind::Elbow45Standard => 0.40,
            PipeFittingKind::TeeLineFlow => 0.20,
            PipeFittingKind::TeeBranchFlow => 1.00,
            PipeFittingKind::GateValveOpen => 0.15,
            PipeFittingKind::BallValveOpen => 0.05,
            PipeFittingKind::ButterflyValveOpen => 0.30,
            PipeFittingKind::GlobeValveOpen => 10.00,
            PipeFittingKind::CheckValveSwing => 2.00,
            PipeFittingKind::EntranceSharp => 0.50,
            PipeFittingKind::ExitDischarge => 1.00,
            PipeFittingKind::Custom { k } => k,
        }
    }
}

fn default_fitting_count() -> usize {
    1
}

/// One fitting / valve entry in a pipe run.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PipeFittingSpec {
    pub kind: PipeFittingKind,
    #[serde(default = "default_fitting_count")]
    pub count: usize,
    #[serde(default)]
    pub k_override: Option<f64>,
}

impl PipeFittingSpec {
    pub fn total_k(&self) -> CadResult<f64> {
        let k = self.k_override.unwrap_or_else(|| self.kind.default_k());
        if !k.is_finite() || k < 0.0 {
            return Err(CadError::InvalidParameter {
                name: "fitting.k".to_string(),
                reason: "minor loss coefficient K must be finite and >= 0".to_string(),
            });
        }
        Ok(k * (self.count as f64))
    }
}

/// Pipe internal flow regime classification.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum FlowRegime {
    /// `Re < 2300` (exact Hagen-Poiseuille `f = 64 / Re`).
    Laminar,
    /// `2300 <= Re < 4000` (transitional blend).
    Transitional,
    /// `Re >= 4000` (Colebrook-White turbulent friction).
    Turbulent,
}

/// Exact implicit Colebrook-White turbulent Darcy friction factor solver:
/// `1 / sqrt(f) = -2 * log10( (eps/D) / 3.7 + 2.51 / (Re * sqrt(f)) )`
///
/// Solved in `x = 1 / sqrt(f)` via Haaland-seeded Newton-Raphson to `< 1e-13` residual.
pub fn colebrook_white_friction_factor(reynolds: f64, rel_roughness: f64) -> CadResult<f64> {
    if !reynolds.is_finite() || reynolds <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "reynolds".to_string(),
            reason: "Reynolds number must be finite and > 0".to_string(),
        });
    }
    if !rel_roughness.is_finite() || rel_roughness < 0.0 {
        return Err(CadError::InvalidParameter {
            name: "rel_roughness".to_string(),
            reason: "relative roughness eps/D must be finite and >= 0".to_string(),
        });
    }

    let term_r = rel_roughness / 3.7;
    let haaland_arg = (term_r.powf(1.11) + 6.9 / reynolds).max(1e-30);
    let mut x = (-1.8 * haaland_arg.log10()).max(0.5);

    for _ in 0..40 {
        let arg = (term_r + 2.51 * x / reynolds).max(1e-30);
        let g = x + 2.0 * arg.log10();
        if g.abs() <= 1e-14 {
            break;
        }
        let dg = 1.0 + (2.0 / LN_10) * (2.51 / reynolds) / arg;
        let step = g / dg;
        x = (x - step).max(1e-6);
        if step.abs() <= 1e-14 * x.max(1.0) {
            break;
        }
    }

    let f = 1.0 / (x * x);
    if !f.is_finite() || f <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "friction_factor".to_string(),
            reason: "Colebrook-White solver failed to produce finite positive friction factor"
                .to_string(),
        });
    }
    Ok(f)
}

/// Evaluate exact Darcy-Weisbach friction factor `f` and flow regime for any `Re >= 0`.
pub fn darcy_friction_factor(reynolds: f64, rel_roughness: f64) -> CadResult<(f64, FlowRegime)> {
    if !reynolds.is_finite() || reynolds < 0.0 {
        return Err(CadError::InvalidParameter {
            name: "reynolds".to_string(),
            reason: "Reynolds number must be finite and >= 0".to_string(),
        });
    }
    if !rel_roughness.is_finite() || rel_roughness < 0.0 {
        return Err(CadError::InvalidParameter {
            name: "rel_roughness".to_string(),
            reason: "relative roughness eps/D must be finite and >= 0".to_string(),
        });
    }
    if reynolds <= 1e-15 {
        return Ok((0.0, FlowRegime::Laminar));
    }
    if reynolds < 2300.0 {
        Ok((64.0 / reynolds, FlowRegime::Laminar))
    } else if reynolds >= 4000.0 {
        let f = colebrook_white_friction_factor(reynolds, rel_roughness)?;
        Ok((f, FlowRegime::Turbulent))
    } else {
        let f_lam = 64.0 / 2300.0;
        let f_turb = colebrook_white_friction_factor(4000.0, rel_roughness)?;
        let t = (reynolds - 2300.0) / 1700.0;
        Ok((f_lam + t * (f_turb - f_lam), FlowRegime::Transitional))
    }
}

fn default_gravity() -> f64 {
    STANDARD_GRAVITY_M_S2
}

fn default_pump_efficiency() -> f64 {
    0.75
}

fn default_bend_radius_ratio() -> f64 {
    1.5
}

fn default_circ_segments() -> usize {
    24
}

fn default_elbow_segments() -> usize {
    8
}

fn default_true() -> bool {
    true
}

/// Declarative specification for a single 3D pipe run with fittings, elevation change, and 3D mesh generation.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PipeRunSpec {
    pub name: String,
    pub fluid: FluidProperties,
    /// Volumetric flow rate `Q` in `m^3/s` (must be `>= 0`).
    pub flow_rate_m3_s: f64,
    /// Pipe internal diameter `D` in meters (`> 0`).
    pub inner_diameter_m: f64,
    /// Pipe wall thickness `t` in meters (`> 0`, outer diameter `D_o = D + 2*t`).
    pub wall_thickness_m: f64,
    /// Absolute internal wall roughness `epsilon` in meters (`>= 0`).
    pub roughness_m: f64,
    /// Ordered 3D centerline waypoints in meters (`>= 2` distinct points).
    pub waypoints: Vec<Vec3>,
    /// Explicit valves, tees, entrances, exits, or custom fittings on this run.
    #[serde(default)]
    pub fittings: Vec<PipeFittingSpec>,
    /// Automatically add 90°/45° elbow minor loss coefficients from interior 3D polyline bends.
    #[serde(default = "default_true")]
    pub auto_detect_elbows: bool,
    /// Centerline elbow fillet radius expressed as multiple of outer diameter `D_o` (default `1.5`).
    #[serde(default = "default_bend_radius_ratio")]
    pub bend_radius_ratio: f64,
    /// Pump mechanical/hydraulic efficiency in `(0, 1]` for shaft power calculation.
    #[serde(default = "default_pump_efficiency")]
    pub pump_efficiency: f64,
    /// Gravitational acceleration `g` (m/s^2, default `9.80665`).
    #[serde(default = "default_gravity")]
    pub gravity_m_s2: f64,
    /// Circumferential facets around the swept 3D pipe cross-section.
    #[serde(default = "default_circ_segments")]
    pub circular_segments: usize,
    /// Arc subdivisions per smoothed 3D elbow bend.
    #[serde(default = "default_elbow_segments")]
    pub elbow_arc_segments: usize,
    /// Generate hollow annular pipe mesh (`true`, Euler=0) or solid pipe (`false`, Euler=2).
    #[serde(default = "default_true")]
    pub hollow_mesh: bool,
}

/// Hydraulic analysis report for one 3D pipe run.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PipeRunReport {
    pub name: String,
    pub flow_rate_m3_s: f64,
    pub inner_diameter_m: f64,
    pub outer_diameter_m: f64,
    pub cross_section_area_m2: f64,
    pub velocity_m_s: f64,
    pub velocity_head_m: f64,
    pub reynolds_number: f64,
    pub relative_roughness: f64,
    pub flow_regime: FlowRegime,
    pub friction_factor: f64,
    pub colebrook_residual: f64,
    pub polyline_length_m: f64,
    pub centerline_arc_length_m: f64,
    pub elevation_change_m: f64,
    pub detected_elbow_count: usize,
    pub total_minor_k: f64,
    pub major_head_loss_m: f64,
    pub minor_head_loss_m: f64,
    pub total_head_loss_m: f64,
    pub required_pump_head_m: f64,
    pub pressure_drop_major_pa: f64,
    pub pressure_drop_minor_pa: f64,
    pub pressure_drop_friction_pa: f64,
    pub pressure_drop_elevation_pa: f64,
    pub pressure_drop_total_pa: f64,
    /// Hydraulic pumping power `P = max(0, Q * delta_P_total)` (Watts).
    pub hydraulic_power_w: f64,
    /// Friction dissipation power `P_fric = Q * delta_P_friction` (Watts).
    pub friction_power_loss_w: f64,
    /// Required pump shaft power `P_shaft = P_hyd / eta` (Watts).
    pub pump_shaft_power_w: f64,
    pub mesh_triangles: usize,
    pub mesh_watertight: bool,
    pub mesh_euler: i64,
    pub mesh_volume_m3: f64,
    pub analytical_pipe_wall_volume_m3: f64,
}

/// Combined hydraulic report + generated watertight 3D pipe mesh.
#[derive(Debug, Clone)]
pub struct PipeRunResult {
    pub report: PipeRunReport,
    pub mesh: TriangleMesh,
}

fn validate_pipe_run(spec: &PipeRunSpec) -> CadResult<()> {
    spec.fluid.validate()?;
    if !spec.flow_rate_m3_s.is_finite() || spec.flow_rate_m3_s < 0.0 {
        return Err(CadError::InvalidParameter {
            name: "flow_rate_m3_s".to_string(),
            reason: "must be finite and >= 0".to_string(),
        });
    }
    if !spec.inner_diameter_m.is_finite() || spec.inner_diameter_m <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "inner_diameter_m".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    if !spec.wall_thickness_m.is_finite() || spec.wall_thickness_m <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "wall_thickness_m".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    if !spec.roughness_m.is_finite() || spec.roughness_m < 0.0 {
        return Err(CadError::InvalidParameter {
            name: "roughness_m".to_string(),
            reason: "must be finite and >= 0".to_string(),
        });
    }
    if !spec.pump_efficiency.is_finite()
        || spec.pump_efficiency <= 0.0
        || spec.pump_efficiency > 1.0
    {
        return Err(CadError::InvalidParameter {
            name: "pump_efficiency".to_string(),
            reason: "must be finite in (0.0, 1.0]".to_string(),
        });
    }
    if !spec.gravity_m_s2.is_finite() || spec.gravity_m_s2 <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "gravity_m_s2".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    if !spec.bend_radius_ratio.is_finite() || spec.bend_radius_ratio < 0.6 {
        return Err(CadError::InvalidParameter {
            name: "bend_radius_ratio".to_string(),
            reason: "must be finite and >= 0.6".to_string(),
        });
    }
    if spec.waypoints.len() < 2 || spec.waypoints.len() > MAX_PIPE_WAYPOINTS {
        return Err(CadError::InvalidParameter {
            name: "waypoints".to_string(),
            reason: format!("must contain 2..={MAX_PIPE_WAYPOINTS} 3D points"),
        });
    }
    for (i, p) in spec.waypoints.iter().enumerate() {
        if !p.is_finite() {
            return Err(CadError::InvalidGeometry(format!(
                "waypoint[{i}] contains non-finite coordinate"
            )));
        }
    }
    for i in 0..(spec.waypoints.len() - 1) {
        if let (Some(&a), Some(&b)) = (spec.waypoints.get(i), spec.waypoints.get(i + 1)) {
            if a.dist(b) <= 1e-9 {
                return Err(CadError::InvalidGeometry(format!(
                    "zero-length pipe segment between waypoint {i} and {}",
                    i + 1
                )));
            }
        }
    }
    Ok(())
}

struct SmoothedCenterline {
    stations: Vec<Vec3>,
    tangents: Vec<Vec3>,
    polyline_length: f64,
    arc_length: f64,
    detected_elbows: usize,
    auto_elbow_k: f64,
}

/// Smooth a 3D pipe polyline with exact circular fillet elbows and compute detected elbow losses.
fn build_smoothed_centerline(
    waypoints: &[Vec3],
    outer_diameter: f64,
    bend_radius_ratio: f64,
    elbow_arc_segments: usize,
) -> CadResult<SmoothedCenterline> {
    let m = waypoints.len();
    let mut seg_dirs = Vec::with_capacity(m - 1);
    let mut seg_lens = Vec::with_capacity(m - 1);
    let mut polyline_length = 0.0_f64;

    for i in 0..(m - 1) {
        let a = waypoints.get(i).copied().unwrap_or(Vec3::ZERO);
        let b = waypoints.get(i + 1).copied().unwrap_or(Vec3::ZERO);
        let d = b - a;
        let len = d.norm();
        if len <= 1e-9 {
            return Err(CadError::InvalidGeometry(format!(
                "degenerate pipe segment {i}"
            )));
        }
        polyline_length += len;
        seg_lens.push(len);
        seg_dirs.push(d.scale(1.0 / len));
    }

    let r_out = 0.5 * outer_diameter;
    let r_target = (bend_radius_ratio * outer_diameter).max(1.15 * r_out);
    let arc_segs = elbow_arc_segments.clamp(4, 32);

    // Precompute fillet parameters at each interior vertex i in 1..m-1
    let mut trim_dist = vec![0.0_f64; m];
    let mut fillet_radius = vec![0.0_f64; m];
    let mut bend_angles = vec![0.0_f64; m];
    let mut detected_elbows = 0usize;
    let mut auto_elbow_k = 0.0_f64;

    for i in 1..(m - 1) {
        let d_in = seg_dirs.get(i - 1).copied().unwrap_or(Vec3(1.0, 0.0, 0.0));
        let d_out = seg_dirs.get(i).copied().unwrap_or(Vec3(1.0, 0.0, 0.0));
        let cos_a = d_in.dot(d_out).clamp(-1.0, 1.0);
        let angle = cos_a.acos(); // deflection angle in [0, pi]
        if angle > 175.0_f64.to_radians() {
            return Err(CadError::InvalidGeometry(format!(
                "pipe bend at waypoint {i} exceeds 175 degrees (self-intersecting reversal)"
            )));
        }
        if let Some(slot) = bend_angles.get_mut(i) {
            *slot = angle;
        }
        if angle < 1.0_f64.to_radians() {
            continue;
        }
        detected_elbows += 1;
        // Classify standard elbow K by bend deflection angle
        let deg = angle.to_degrees();
        let k_elbow = if (deg - 90.0).abs() <= 15.0 {
            if bend_radius_ratio >= 1.4 {
                PipeFittingKind::Elbow90LongRadius.default_k()
            } else {
                PipeFittingKind::Elbow90Standard.default_k()
            }
        } else if (deg - 45.0).abs() <= 15.0 {
            PipeFittingKind::Elbow45Standard.default_k()
        } else {
            // Smooth interpolation proportional to bend angle
            PipeFittingKind::Elbow90LongRadius.default_k() * (deg / 90.0)
        };
        auto_elbow_k += k_elbow;

        let half_tan = (0.5 * angle).tan();
        let l_prev = seg_lens.get(i - 1).copied().unwrap_or(0.0);
        let l_next = seg_lens.get(i).copied().unwrap_or(0.0);
        let max_trim = 0.45 * l_prev.min(l_next);
        let desired_trim = r_target * half_tan;
        let actual_trim = desired_trim.min(max_trim);
        let actual_r = actual_trim / half_tan.max(1e-12);
        if actual_r > 1.05 * r_out && actual_trim > 1e-9 {
            if let Some(slot) = trim_dist.get_mut(i) {
                *slot = actual_trim;
            }
            if let Some(slot) = fillet_radius.get_mut(i) {
                *slot = actual_r;
            }
        }
    }

    let mut stations: Vec<Vec3> = Vec::new();
    let mut tangents: Vec<Vec3> = Vec::new();

    // Start station
    let p0 = waypoints.first().copied().unwrap_or(Vec3::ZERO);
    let t0 = seg_dirs.first().copied().unwrap_or(Vec3(1.0, 0.0, 0.0));
    stations.push(p0);
    tangents.push(t0);

    for i in 1..(m - 1) {
        let pi = waypoints.get(i).copied().unwrap_or(Vec3::ZERO);
        let d_in = seg_dirs.get(i - 1).copied().unwrap_or(Vec3(1.0, 0.0, 0.0));
        let d_out = seg_dirs.get(i).copied().unwrap_or(Vec3(1.0, 0.0, 0.0));
        let trim = trim_dist.get(i).copied().unwrap_or(0.0);
        let r = fillet_radius.get(i).copied().unwrap_or(0.0);
        let angle = bend_angles.get(i).copied().unwrap_or(0.0);

        if trim <= 1e-9 || r <= 1e-9 {
            if stations.last().map(|&p| p.dist(pi) > 1e-9).unwrap_or(true) {
                stations.push(pi);
                let avg = (d_in + d_out).normalized().unwrap_or(d_out);
                tangents.push(avg);
            }
            continue;
        }

        // Tangent points along incoming and outgoing segments
        let p_start = pi - d_in.scale(trim);
        // Binormal to bend plane and inward radial unit vector at p_start
        let binormal = d_in
            .cross(d_out)
            .normalized()
            .unwrap_or(Vec3(0.0, 0.0, 1.0));
        let radial_in = binormal
            .cross(d_in)
            .normalized()
            .unwrap_or(Vec3(0.0, 1.0, 0.0));
        let center = p_start + radial_in.scale(r);
        let u_start = (p_start - center).scale(1.0 / r); // = -radial_in
        let v_dir = d_in; // orthogonal unit vector along arc start

        for s in 0..=arc_segs {
            let theta = angle * (s as f64) / (arc_segs as f64);
            let pt = center + u_start.scale(r * theta.cos()) + v_dir.scale(r * theta.sin());
            let tan = (v_dir.scale(theta.cos()) - u_start.scale(theta.sin()))
                .normalized()
                .unwrap_or(d_out);
            if stations.last().map(|&p| p.dist(pt) > 1e-9).unwrap_or(true) {
                stations.push(pt);
                tangents.push(tan);
            }
        }
    }

    // End station
    let p_end = waypoints.last().copied().unwrap_or(Vec3::ZERO);
    let t_end = seg_dirs.last().copied().unwrap_or(Vec3(1.0, 0.0, 0.0));
    if stations
        .last()
        .map(|&p| p.dist(p_end) > 1e-9)
        .unwrap_or(true)
    {
        stations.push(p_end);
        tangents.push(t_end);
    }

    let mut arc_length = 0.0_f64;
    for i in 0..(stations.len().saturating_sub(1)) {
        if let (Some(&a), Some(&b)) = (stations.get(i), stations.get(i + 1)) {
            arc_length += a.dist(b);
        }
    }

    Ok(SmoothedCenterline {
        stations,
        tangents,
        polyline_length,
        arc_length,
        detected_elbows,
        auto_elbow_k,
    })
}

/// Rotate vector `v` around unit axis `axis` by angle `theta` (Rodrigues formula).
fn rotate_around_axis(v: Vec3, axis: Vec3, theta: f64) -> Vec3 {
    let c = theta.cos();
    let s = theta.sin();
    v.scale(c) + axis.cross(v).scale(s) + axis.scale(axis.dot(v) * (1.0 - c))
}

/// Generate a strictly watertight 3D swept pipe mesh (hollow annular Euler=0 or solid Euler=2)
/// using a twist-free Bishop parallel-transport frame.
fn sweep_pipe_mesh(
    stations: &[Vec3],
    tangents: &[Vec3],
    r_out: f64,
    r_in: f64,
    circ_segments: usize,
    hollow: bool,
) -> CadResult<TriangleMesh> {
    let m = stations.len();
    if m < 2 || tangents.len() != m {
        return Err(CadError::InvalidGeometry(
            "pipe centerline must have at least 2 stations".to_string(),
        ));
    }
    let k = circ_segments.clamp(8, MAX_PIPE_CIRC_SEGMENTS);

    // Compute Bishop parallel-transport frames (T_i, N_i, B_i)
    let mut normals = Vec::with_capacity(m);
    let mut binormals = Vec::with_capacity(m);

    let t0 = tangents
        .first()
        .copied()
        .and_then(Vec3::normalized)
        .unwrap_or(Vec3(1.0, 0.0, 0.0));
    let ref_v = if t0.2.abs() < 0.9 {
        Vec3(0.0, 0.0, 1.0)
    } else {
        Vec3(0.0, 1.0, 0.0)
    };
    let n0 = ref_v.cross(t0).normalized().unwrap_or(Vec3(0.0, 1.0, 0.0));
    let b0 = t0.cross(n0).normalized().unwrap_or(Vec3(0.0, 0.0, 1.0));
    normals.push(n0);
    binormals.push(b0);

    for i in 1..m {
        let t_prev = tangents
            .get(i - 1)
            .copied()
            .and_then(Vec3::normalized)
            .unwrap_or(t0);
        let t_curr = tangents
            .get(i)
            .copied()
            .and_then(Vec3::normalized)
            .unwrap_or(t_prev);
        let n_prev = normals.get(i - 1).copied().unwrap_or(n0);

        let cross = t_prev.cross(t_curr);
        let sin_a = cross.norm();
        let cos_a = t_prev.dot(t_curr).clamp(-1.0, 1.0);
        let n_rot = if sin_a > 1e-10 {
            let axis = cross.scale(1.0 / sin_a);
            let angle = sin_a.atan2(cos_a);
            rotate_around_axis(n_prev, axis, angle)
        } else {
            n_prev
        };
        let n_curr = (n_rot - t_curr.scale(n_rot.dot(t_curr)))
            .normalized()
            .unwrap_or(n_prev);
        let b_curr = t_curr.cross(n_curr).normalized().unwrap_or(b0);
        normals.push(n_curr);
        binormals.push(b_curr);
    }

    let mut vertices: Vec<Vec3> = Vec::new();
    let mut triangles: Vec<[usize; 3]> = Vec::new();

    // Emit outer rings: index `i * k + j`
    for i in 0..m {
        let s = stations.get(i).copied().unwrap_or(Vec3::ZERO);
        let n = normals.get(i).copied().unwrap_or(n0);
        let b = binormals.get(i).copied().unwrap_or(b0);
        for j in 0..k {
            let ang = 2.0 * PI * (j as f64) / (k as f64);
            vertices.push(s + n.scale(r_out * ang.cos()) + b.scale(r_out * ang.sin()));
        }
    }

    // Outer wall quads (outward normals)
    for i in 0..(m - 1) {
        let base0 = i * k;
        let base1 = (i + 1) * k;
        for j in 0..k {
            let jn = (j + 1) % k;
            let p00 = base0 + j;
            let p01 = base0 + jn;
            let p10 = base1 + j;
            let p11 = base1 + jn;
            triangles.push([p00, p01, p11]);
            triangles.push([p00, p11, p10]);
        }
    }

    if hollow && r_in > 1e-9 && r_in < r_out {
        let inner_offset = m * k;
        for i in 0..m {
            let s = stations.get(i).copied().unwrap_or(Vec3::ZERO);
            let n = normals.get(i).copied().unwrap_or(n0);
            let b = binormals.get(i).copied().unwrap_or(b0);
            for j in 0..k {
                let ang = 2.0 * PI * (j as f64) / (k as f64);
                vertices.push(s + n.scale(r_in * ang.cos()) + b.scale(r_in * ang.sin()));
            }
        }

        // Inner wall quads (inward normals toward centerline)
        for i in 0..(m - 1) {
            let base0 = inner_offset + i * k;
            let base1 = inner_offset + (i + 1) * k;
            for j in 0..k {
                let jn = (j + 1) % k;
                let q00 = base0 + j;
                let q01 = base0 + jn;
                let q10 = base1 + j;
                let q11 = base1 + jn;
                triangles.push([q00, q11, q01]);
                triangles.push([q00, q10, q11]);
            }
        }

        // Start annular cap (station 0, outward normal = -T_0)
        for j in 0..k {
            let jn = (j + 1) % k;
            let p0 = j;
            let p1 = jn;
            let q0 = inner_offset + j;
            let q1 = inner_offset + jn;
            triangles.push([p0, q0, q1]);
            triangles.push([p0, q1, p1]);
        }

        // End annular cap (station m-1, outward normal = +T_{m-1})
        let outer_end = (m - 1) * k;
        let inner_end = inner_offset + (m - 1) * k;
        for j in 0..k {
            let jn = (j + 1) % k;
            let p0 = outer_end + j;
            let p1 = outer_end + jn;
            let q0 = inner_end + j;
            let q1 = inner_end + jn;
            triangles.push([p0, p1, q1]);
            triangles.push([p0, q1, q0]);
        }
    } else {
        // Solid end caps
        let c0_idx = vertices.len();
        vertices.push(stations.first().copied().unwrap_or(Vec3::ZERO));
        for j in 0..k {
            let jn = (j + 1) % k;
            triangles.push([c0_idx, jn, j]);
        }
        let ce_idx = vertices.len();
        vertices.push(stations.last().copied().unwrap_or(Vec3::ZERO));
        let outer_end = (m - 1) * k;
        for j in 0..k {
            let jn = (j + 1) % k;
            triangles.push([ce_idx, outer_end + j, outer_end + jn]);
        }
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

struct HydraulicEval {
    velocity_m_s: f64,
    velocity_head_m: f64,
    reynolds_number: f64,
    flow_regime: FlowRegime,
    friction_factor: f64,
    colebrook_residual: f64,
    major_head_loss_m: f64,
    minor_head_loss_m: f64,
    pressure_drop_friction_pa: f64,
    pressure_drop_total_pa: f64,
    hydraulic_power_w: f64,
}

/// Evaluate hydraulic losses for a pipe run at its volumetric flow rate without rebuilding geometry.
fn eval_hydraulics_for_run(
    spec: &PipeRunSpec,
    length_m: f64,
    total_minor_k: f64,
    elevation_change_m: f64,
) -> CadResult<HydraulicEval> {
    let area = 0.25 * PI * spec.inner_diameter_m * spec.inner_diameter_m;
    let vel = spec.flow_rate_m3_s / area;
    let vel_head = (vel * vel) / (2.0 * spec.gravity_m_s2);
    let re =
        spec.fluid.density_kg_m3 * vel * spec.inner_diameter_m / spec.fluid.dynamic_viscosity_pa_s;
    let rel_rough = spec.roughness_m / spec.inner_diameter_m;
    let (f, regime) = darcy_friction_factor(re, rel_rough)?;
    let cb_res = if regime == FlowRegime::Turbulent && f > 0.0 && re > 0.0 {
        let inv_sf = 1.0 / f.sqrt();
        let rhs = -2.0 * (rel_rough / 3.7 + 2.51 / (re * f.sqrt())).log10();
        (inv_sf - rhs).abs()
    } else {
        0.0
    };
    let h_major = f * (length_m / spec.inner_diameter_m) * vel_head;
    let h_minor = total_minor_k * vel_head;
    let h_loss = h_major + h_minor;
    let dp_fric = spec.fluid.density_kg_m3 * spec.gravity_m_s2 * h_loss;
    let dp_elev = spec.fluid.density_kg_m3 * spec.gravity_m_s2 * elevation_change_m;
    let dp_total = dp_fric + dp_elev;
    let p_hyd = (spec.flow_rate_m3_s * dp_total).max(0.0);
    Ok(HydraulicEval {
        velocity_m_s: vel,
        velocity_head_m: vel_head,
        reynolds_number: re,
        flow_regime: regime,
        friction_factor: f,
        colebrook_residual: cb_res,
        major_head_loss_m: h_major,
        minor_head_loss_m: h_minor,
        pressure_drop_friction_pa: dp_fric,
        pressure_drop_total_pa: dp_total,
        hydraulic_power_w: p_hyd,
    })
}

/// Solve hydraulic pressure drop & pump power AND build a watertight swept 3D pipe mesh for a pipe run.
pub fn solve_pipe_run(spec: &PipeRunSpec) -> CadResult<PipeRunResult> {
    validate_pipe_run(spec)?;

    let outer_diameter_m = spec.inner_diameter_m + 2.0 * spec.wall_thickness_m;
    let cl = build_smoothed_centerline(
        &spec.waypoints,
        outer_diameter_m,
        spec.bend_radius_ratio,
        spec.elbow_arc_segments,
    )?;

    let mut explicit_k = 0.0_f64;
    for fit in &spec.fittings {
        explicit_k += fit.total_k()?;
    }
    let total_minor_k = explicit_k
        + if spec.auto_detect_elbows {
            cl.auto_elbow_k
        } else {
            0.0
        };

    let z_in = spec.waypoints.first().map(|p| p.2).unwrap_or(0.0);
    let z_out = spec.waypoints.last().map(|p| p.2).unwrap_or(0.0);
    let elevation_change_m = z_out - z_in;

    // Hydraulic length uses smoothed centerline arc length
    let hyd = eval_hydraulics_for_run(spec, cl.arc_length, total_minor_k, elevation_change_m)?;

    let rho_g = spec.fluid.density_kg_m3 * spec.gravity_m_s2;
    let total_head_loss_m = hyd.major_head_loss_m + hyd.minor_head_loss_m;
    let required_pump_head_m = total_head_loss_m + elevation_change_m;
    let pressure_drop_major_pa = rho_g * hyd.major_head_loss_m;
    let pressure_drop_minor_pa = rho_g * hyd.minor_head_loss_m;
    let pressure_drop_elevation_pa = rho_g * elevation_change_m;
    let friction_power_loss_w = spec.flow_rate_m3_s * hyd.pressure_drop_friction_pa;
    let pump_shaft_power_w = hyd.hydraulic_power_w / spec.pump_efficiency;

    let r_out = 0.5 * outer_diameter_m;
    let r_in = 0.5 * spec.inner_diameter_m;
    let mesh = sweep_pipe_mesh(
        &cl.stations,
        &cl.tangents,
        r_out,
        r_in,
        spec.circular_segments,
        spec.hollow_mesh,
    )?;
    let metrics = analyze_mesh(&mesh);

    let analytical_pipe_wall_volume_m3 = if spec.hollow_mesh {
        PI * (r_out * r_out - r_in * r_in) * cl.arc_length
    } else {
        PI * r_out * r_out * cl.arc_length
    };

    let report = PipeRunReport {
        name: spec.name.clone(),
        flow_rate_m3_s: spec.flow_rate_m3_s,
        inner_diameter_m: spec.inner_diameter_m,
        outer_diameter_m,
        cross_section_area_m2: 0.25 * PI * spec.inner_diameter_m * spec.inner_diameter_m,
        velocity_m_s: hyd.velocity_m_s,
        velocity_head_m: hyd.velocity_head_m,
        reynolds_number: hyd.reynolds_number,
        relative_roughness: spec.roughness_m / spec.inner_diameter_m,
        flow_regime: hyd.flow_regime,
        friction_factor: hyd.friction_factor,
        colebrook_residual: hyd.colebrook_residual,
        polyline_length_m: cl.polyline_length,
        centerline_arc_length_m: cl.arc_length,
        elevation_change_m,
        detected_elbow_count: cl.detected_elbows,
        total_minor_k,
        major_head_loss_m: hyd.major_head_loss_m,
        minor_head_loss_m: hyd.minor_head_loss_m,
        total_head_loss_m,
        required_pump_head_m,
        pressure_drop_major_pa,
        pressure_drop_minor_pa,
        pressure_drop_friction_pa: hyd.pressure_drop_friction_pa,
        pressure_drop_elevation_pa,
        pressure_drop_total_pa: hyd.pressure_drop_total_pa,
        hydraulic_power_w: hyd.hydraulic_power_w,
        friction_power_loss_w,
        pump_shaft_power_w,
        mesh_triangles: metrics.triangle_count,
        mesh_watertight: metrics.watertight,
        mesh_euler: metrics.euler_characteristic,
        mesh_volume_m3: metrics.volume,
        analytical_pipe_wall_volume_m3,
    };

    Ok(PipeRunResult { report, mesh })
}

/// Topology of a multi-branch 3D piping network.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum PipeNetworkTopology {
    /// Branches connected end-to-end carrying the same total flow rate `Q_total`; head losses sum.
    Series,
    /// Branches sharing inlet & outlet headers; `sum(Q_i) = Q_total` and `h_L_i(Q_i) = H_common`.
    Parallel,
}

/// One branch inside a multi-branch piping network.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PipeBranchSpec {
    pub id: String,
    pub inner_diameter_m: f64,
    pub wall_thickness_m: f64,
    pub roughness_m: f64,
    pub waypoints: Vec<Vec3>,
    #[serde(default)]
    pub fittings: Vec<PipeFittingSpec>,
    #[serde(default = "default_true")]
    pub auto_detect_elbows: bool,
    #[serde(default = "default_bend_radius_ratio")]
    pub bend_radius_ratio: f64,
}

/// Declarative multi-branch 3D piping network specification (series or parallel flow-balanced).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PipeNetworkSpec {
    pub name: String,
    pub topology: PipeNetworkTopology,
    pub fluid: FluidProperties,
    /// Total network volumetric flow rate `Q_total` in `m^3/s`.
    pub total_flow_rate_m3_s: f64,
    pub branches: Vec<PipeBranchSpec>,
    #[serde(default = "default_pump_efficiency")]
    pub pump_efficiency: f64,
    #[serde(default = "default_gravity")]
    pub gravity_m_s2: f64,
    #[serde(default = "default_circ_segments")]
    pub circular_segments: usize,
    #[serde(default = "default_elbow_segments")]
    pub elbow_arc_segments: usize,
    #[serde(default = "default_true")]
    pub hollow_mesh: bool,
}

/// Complete multi-branch piping network solution report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PipeNetworkReport {
    pub name: String,
    pub topology: PipeNetworkTopology,
    pub total_flow_rate_m3_s: f64,
    pub flow_balance_error_m3_s: f64,
    pub max_parallel_head_mismatch_m: f64,
    pub network_head_loss_m: f64,
    pub network_elevation_change_m: f64,
    pub required_pump_head_m: f64,
    pub total_pressure_drop_pa: f64,
    pub hydraulic_power_w: f64,
    pub pump_shaft_power_w: f64,
    pub branches: Vec<PipeRunReport>,
    pub combined_mesh_triangles: usize,
    pub combined_mesh_watertight: bool,
    pub combined_mesh_volume_m3: f64,
}

/// Combined network hydraulic report + merged 3D watertight pipe mesh.
#[derive(Debug, Clone)]
pub struct PipeNetworkResult {
    pub report: PipeNetworkReport,
    pub mesh: TriangleMesh,
}

struct BranchHydraulicParams<'a> {
    fluid: &'a FluidProperties,
    inner_diameter_m: f64,
    roughness_m: f64,
    arc_length_m: f64,
    total_minor_k: f64,
    gravity_m_s2: f64,
}

fn head_loss_for_branch(params: &BranchHydraulicParams<'_>, q: f64) -> CadResult<f64> {
    if q <= 0.0 {
        return Ok(0.0);
    }
    let area = 0.25 * PI * params.inner_diameter_m * params.inner_diameter_m;
    let v = q / area;
    let re = params.fluid.density_kg_m3 * v * params.inner_diameter_m
        / params.fluid.dynamic_viscosity_pa_s;
    let (f, _) = darcy_friction_factor(re, params.roughness_m / params.inner_diameter_m)?;
    let vh = (v * v) / (2.0 * params.gravity_m_s2);
    Ok((f * (params.arc_length_m / params.inner_diameter_m) + params.total_minor_k) * vh)
}

/// Invert strictly monotonic `h_loss(Q) = target_h` for `Q >= 0` via bisection.
fn flow_for_head_loss(
    params: &BranchHydraulicParams<'_>,
    target_h: f64,
    q_upper_hint: f64,
) -> CadResult<f64> {
    if target_h <= 1e-18 {
        return Ok(0.0);
    }
    let mut lo = 0.0_f64;
    let mut hi = q_upper_hint.max(1e-6);
    for _ in 0..80 {
        let h_hi = head_loss_for_branch(params, hi)?;
        if h_hi >= target_h {
            break;
        }
        hi *= 2.0;
    }
    for _ in 0..90 {
        let mid = 0.5 * (lo + hi);
        let h_mid = head_loss_for_branch(params, mid)?;
        if h_mid < target_h {
            lo = mid;
        } else {
            hi = mid;
        }
        if (hi - lo) <= 1e-14 * hi.max(1e-12) {
            break;
        }
    }
    Ok(0.5 * (lo + hi))
}

fn append_mesh(dst: &mut TriangleMesh, src: &TriangleMesh) {
    let base = dst.vertices.len();
    dst.vertices.extend_from_slice(&src.vertices);
    for &[a, b, c] in &src.triangles {
        dst.triangles.push([base + a, base + b, base + c]);
    }
}

/// Solve a series or parallel 3D piping network and build its combined 3D watertight pipe mesh.
pub fn solve_pipe_network(spec: &PipeNetworkSpec) -> CadResult<PipeNetworkResult> {
    spec.fluid.validate()?;
    if !spec.total_flow_rate_m3_s.is_finite() || spec.total_flow_rate_m3_s < 0.0 {
        return Err(CadError::InvalidParameter {
            name: "total_flow_rate_m3_s".to_string(),
            reason: "must be finite and >= 0".to_string(),
        });
    }
    if spec.branches.is_empty() || spec.branches.len() > MAX_PIPE_BRANCHES {
        return Err(CadError::InvalidParameter {
            name: "branches".to_string(),
            reason: format!("must contain 1..={MAX_PIPE_BRANCHES} branches"),
        });
    }
    if !spec.pump_efficiency.is_finite()
        || spec.pump_efficiency <= 0.0
        || spec.pump_efficiency > 1.0
    {
        return Err(CadError::InvalidParameter {
            name: "pump_efficiency".to_string(),
            reason: "must be finite in (0.0, 1.0]".to_string(),
        });
    }
    if !spec.gravity_m_s2.is_finite() || spec.gravity_m_s2 <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "gravity_m_s2".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }

    // Precompute branch geometry & minor K values
    struct BranchGeom {
        arc_len: f64,
        total_k: f64,
        elev: f64,
    }
    let mut geoms = Vec::with_capacity(spec.branches.len());
    for br in &spec.branches {
        let probe = PipeRunSpec {
            name: br.id.clone(),
            fluid: spec.fluid.clone(),
            flow_rate_m3_s: 0.0,
            inner_diameter_m: br.inner_diameter_m,
            wall_thickness_m: br.wall_thickness_m,
            roughness_m: br.roughness_m,
            waypoints: br.waypoints.clone(),
            fittings: br.fittings.clone(),
            auto_detect_elbows: br.auto_detect_elbows,
            bend_radius_ratio: br.bend_radius_ratio,
            pump_efficiency: spec.pump_efficiency,
            gravity_m_s2: spec.gravity_m_s2,
            circular_segments: spec.circular_segments,
            elbow_arc_segments: spec.elbow_arc_segments,
            hollow_mesh: spec.hollow_mesh,
        };
        validate_pipe_run(&probe)?;
        let outer_d = br.inner_diameter_m + 2.0 * br.wall_thickness_m;
        let cl = build_smoothed_centerline(
            &br.waypoints,
            outer_d,
            br.bend_radius_ratio,
            spec.elbow_arc_segments,
        )?;
        let mut exp_k = 0.0;
        for f in &br.fittings {
            exp_k += f.total_k()?;
        }
        let total_k = exp_k
            + if br.auto_detect_elbows {
                cl.auto_elbow_k
            } else {
                0.0
            };
        let z0 = br.waypoints.first().map(|p| p.2).unwrap_or(0.0);
        let z1 = br.waypoints.last().map(|p| p.2).unwrap_or(0.0);
        geoms.push(BranchGeom {
            arc_len: cl.arc_length,
            total_k,
            elev: z1 - z0,
        });
    }

    let branch_flows: Vec<f64> = match spec.topology {
        PipeNetworkTopology::Series => vec![spec.total_flow_rate_m3_s; spec.branches.len()],
        PipeNetworkTopology::Parallel => {
            if spec.total_flow_rate_m3_s <= 1e-18 {
                vec![0.0; spec.branches.len()]
            } else {
                // Find upper bound on common head loss H
                let mut h_hi = 0.0_f64;
                for (br, g) in spec.branches.iter().zip(geoms.iter()) {
                    let bp = BranchHydraulicParams {
                        fluid: &spec.fluid,
                        inner_diameter_m: br.inner_diameter_m,
                        roughness_m: br.roughness_m,
                        arc_length_m: g.arc_len,
                        total_minor_k: g.total_k,
                        gravity_m_s2: spec.gravity_m_s2,
                    };
                    let h_full = head_loss_for_branch(&bp, spec.total_flow_rate_m3_s)?;
                    h_hi = h_hi.max(h_full);
                }
                let mut h_lo = 0.0_f64;
                let mut flows = vec![0.0; spec.branches.len()];
                for _ in 0..90 {
                    let h_mid = 0.5 * (h_lo + h_hi);
                    let mut q_sum = 0.0;
                    for (idx, (br, g)) in spec.branches.iter().zip(geoms.iter()).enumerate() {
                        let bp = BranchHydraulicParams {
                            fluid: &spec.fluid,
                            inner_diameter_m: br.inner_diameter_m,
                            roughness_m: br.roughness_m,
                            arc_length_m: g.arc_len,
                            total_minor_k: g.total_k,
                            gravity_m_s2: spec.gravity_m_s2,
                        };
                        let qi = flow_for_head_loss(&bp, h_mid, spec.total_flow_rate_m3_s)?;
                        if let Some(slot) = flows.get_mut(idx) {
                            *slot = qi;
                        }
                        q_sum += qi;
                    }
                    if q_sum < spec.total_flow_rate_m3_s {
                        h_lo = h_mid;
                    } else {
                        h_hi = h_mid;
                    }
                    if (h_hi - h_lo) <= 1e-13 * h_hi.max(1e-12) {
                        break;
                    }
                }
                flows
            }
        }
    };

    let mut branch_reports = Vec::with_capacity(spec.branches.len());
    let mut combined_mesh = TriangleMesh {
        vertices: Vec::new(),
        triangles: Vec::new(),
    };

    for (idx, br) in spec.branches.iter().enumerate() {
        let q = branch_flows.get(idx).copied().unwrap_or(0.0);
        let run_spec = PipeRunSpec {
            name: br.id.clone(),
            fluid: spec.fluid.clone(),
            flow_rate_m3_s: q,
            inner_diameter_m: br.inner_diameter_m,
            wall_thickness_m: br.wall_thickness_m,
            roughness_m: br.roughness_m,
            waypoints: br.waypoints.clone(),
            fittings: br.fittings.clone(),
            auto_detect_elbows: br.auto_detect_elbows,
            bend_radius_ratio: br.bend_radius_ratio,
            pump_efficiency: spec.pump_efficiency,
            gravity_m_s2: spec.gravity_m_s2,
            circular_segments: spec.circular_segments,
            elbow_arc_segments: spec.elbow_arc_segments,
            hollow_mesh: spec.hollow_mesh,
        };
        let res = solve_pipe_run(&run_spec)?;
        append_mesh(&mut combined_mesh, &res.mesh);
        branch_reports.push(res.report);
    }

    let (flow_balance_error_m3_s, max_parallel_head_mismatch_m, network_head_loss_m, elev_total) =
        match spec.topology {
            PipeNetworkTopology::Series => {
                let h_sum: f64 = branch_reports.iter().map(|b| b.total_head_loss_m).sum();
                let elev_sum: f64 = geoms.iter().map(|g| g.elev).sum();
                (0.0, 0.0, h_sum, elev_sum)
            }
            PipeNetworkTopology::Parallel => {
                let q_sum: f64 = branch_reports.iter().map(|b| b.flow_rate_m3_s).sum();
                let q_err = (q_sum - spec.total_flow_rate_m3_s).abs();
                let h_min = branch_reports
                    .iter()
                    .map(|b| b.total_head_loss_m)
                    .fold(f64::INFINITY, f64::min);
                let h_max = branch_reports
                    .iter()
                    .map(|b| b.total_head_loss_m)
                    .fold(0.0_f64, f64::max);
                let h_avg = branch_reports
                    .iter()
                    .map(|b| b.total_head_loss_m)
                    .sum::<f64>()
                    / (branch_reports.len().max(1) as f64);
                let elev = geoms.first().map(|g| g.elev).unwrap_or(0.0);
                let mismatch = if h_min.is_finite() {
                    (h_max - h_min).abs()
                } else {
                    0.0
                };
                (q_err, mismatch, h_avg, elev)
            }
        };

    let required_pump_head_m = network_head_loss_m + elev_total;
    let total_pressure_drop_pa =
        spec.fluid.density_kg_m3 * spec.gravity_m_s2 * required_pump_head_m;
    let hydraulic_power_w = (spec.total_flow_rate_m3_s * total_pressure_drop_pa).max(0.0);
    let pump_shaft_power_w = hydraulic_power_w / spec.pump_efficiency;
    let combined_metrics = analyze_mesh(&combined_mesh);

    let report = PipeNetworkReport {
        name: spec.name.clone(),
        topology: spec.topology,
        total_flow_rate_m3_s: spec.total_flow_rate_m3_s,
        flow_balance_error_m3_s,
        max_parallel_head_mismatch_m,
        network_head_loss_m,
        network_elevation_change_m: elev_total,
        required_pump_head_m,
        total_pressure_drop_pa,
        hydraulic_power_w,
        pump_shaft_power_w,
        branches: branch_reports,
        combined_mesh_triangles: combined_metrics.triangle_count,
        combined_mesh_watertight: combined_metrics.watertight,
        combined_mesh_volume_m3: combined_metrics.volume,
    };

    Ok(PipeNetworkResult {
        report,
        mesh: combined_mesh,
    })
}

use crate::error::{CadError, CadResult};
use crate::math::Vec3;
use crate::mesh::{analyze_mesh, TriangleMesh};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Minimum physically feasible spring index `C = D / d` (prevents wire self-intersection).
pub const MIN_SPRING_INDEX: f64 = 1.6;
/// Maximum permitted turns in 3D spring mesh generation (memory / DoS guard).
pub const MAX_SPRING_COILS: f64 = 200.0;

fn validate_positive(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() || v <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    Ok(())
}

fn validate_non_negative(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() || v < 0.0 {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: "must be finite and >= 0".to_string(),
        });
    }
    Ok(())
}

/// Standard ASTM / Shigley spring wire material presets.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SpringMaterialPreset {
    /// ASTM A228 Music Wire (high-carbon cold-drawn steel).
    MusicWireA228,
    /// ASTM A229 Oil-Tempered Carbon Steel wire.
    OilTemperedA229,
    /// ASTM A231 Chrome-Vanadium alloy spring steel (high fatigue resistance).
    ChromeVanadiumA231,
    /// ASTM A313 Type 302 Stainless Steel spring wire.
    Stainless302A313,
    /// ASTM B159 Phosphor Bronze spring wire (non-magnetic, corrosion-resistant).
    PhosphorBronzeB159,
}

/// Spring wire mechanical & fatigue properties (MPa, g/cm^3).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SpringMaterialSpec {
    pub name: String,
    /// Shear modulus `G` (MPa).
    pub shear_modulus_mpa: f64,
    /// Young's modulus `E` (MPa).
    pub youngs_modulus_mpa: f64,
    /// Material density (g/cm^3).
    pub density_g_cm3: f64,
    /// Ultimate tensile strength `S_ut` (MPa).
    pub ultimate_tensile_mpa: f64,
    /// Torsional yield strength `S_sy` (MPa) for compression spring static yield check.
    pub shear_yield_mpa: f64,
    /// Torsional ultimate strength `S_su` (MPa) for shear Modified Goodman fatigue check.
    pub shear_ultimate_mpa: f64,
    /// Torsional endurance limit `S_se` (MPa) for infinite-life shear fatigue check.
    pub shear_endurance_mpa: f64,
    /// Bending yield strength `S_y` (MPa) for torsion spring static yield check.
    pub bending_yield_mpa: f64,
    /// Bending endurance limit `S_e` (MPa) for torsion spring Modified Goodman fatigue check.
    pub bending_endurance_mpa: f64,
}

impl SpringMaterialSpec {
    /// Construct standard engineering properties for a built-in ASTM spring wire material.
    pub fn from_preset(preset: SpringMaterialPreset) -> Self {
        match preset {
            SpringMaterialPreset::MusicWireA228 => Self {
                name: "MusicWire_A228".to_string(),
                shear_modulus_mpa: 79_300.0,
                youngs_modulus_mpa: 207_000.0,
                density_g_cm3: 7.85,
                ultimate_tensile_mpa: 1_850.0,
                shear_yield_mpa: 832.5,
                shear_ultimate_mpa: 1_239.5,
                shear_endurance_mpa: 310.0,
                bending_yield_mpa: 1_443.0,
                bending_endurance_mpa: 550.0,
            },
            SpringMaterialPreset::OilTemperedA229 => Self {
                name: "OilTempered_A229".to_string(),
                shear_modulus_mpa: 77_200.0,
                youngs_modulus_mpa: 200_000.0,
                density_g_cm3: 7.85,
                ultimate_tensile_mpa: 1_550.0,
                shear_yield_mpa: 697.5,
                shear_ultimate_mpa: 1_038.5,
                shear_endurance_mpa: 290.0,
                bending_yield_mpa: 1_162.5,
                bending_endurance_mpa: 480.0,
            },
            SpringMaterialPreset::ChromeVanadiumA231 => Self {
                name: "ChromeVanadium_A231".to_string(),
                shear_modulus_mpa: 77_200.0,
                youngs_modulus_mpa: 203_400.0,
                density_g_cm3: 7.85,
                ultimate_tensile_mpa: 1_650.0,
                shear_yield_mpa: 742.5,
                shear_ultimate_mpa: 1_105.5,
                shear_endurance_mpa: 330.0,
                bending_yield_mpa: 1_287.0,
                bending_endurance_mpa: 520.0,
            },
            SpringMaterialPreset::Stainless302A313 => Self {
                name: "Stainless302_A313".to_string(),
                shear_modulus_mpa: 69_000.0,
                youngs_modulus_mpa: 193_000.0,
                density_g_cm3: 7.92,
                ultimate_tensile_mpa: 1_400.0,
                shear_yield_mpa: 490.0,
                shear_ultimate_mpa: 938.0,
                shear_endurance_mpa: 240.0,
                bending_yield_mpa: 980.0,
                bending_endurance_mpa: 420.0,
            },
            SpringMaterialPreset::PhosphorBronzeB159 => Self {
                name: "PhosphorBronze_B159".to_string(),
                shear_modulus_mpa: 41_400.0,
                youngs_modulus_mpa: 103_400.0,
                density_g_cm3: 8.86,
                ultimate_tensile_mpa: 900.0,
                shear_yield_mpa: 315.0,
                shear_ultimate_mpa: 603.0,
                shear_endurance_mpa: 170.0,
                bending_yield_mpa: 630.0,
                bending_endurance_mpa: 280.0,
            },
        }
    }

    fn validate(&self) -> CadResult<()> {
        validate_positive("material.shear_modulus_mpa", self.shear_modulus_mpa)?;
        validate_positive("material.youngs_modulus_mpa", self.youngs_modulus_mpa)?;
        if self.youngs_modulus_mpa <= self.shear_modulus_mpa {
            return Err(CadError::InvalidParameter {
                name: "material.youngs_modulus_mpa".to_string(),
                reason: "Young's modulus E must exceed shear modulus G for isotropic wire"
                    .to_string(),
            });
        }
        validate_positive("material.density_g_cm3", self.density_g_cm3)?;
        validate_positive("material.ultimate_tensile_mpa", self.ultimate_tensile_mpa)?;
        validate_positive("material.shear_yield_mpa", self.shear_yield_mpa)?;
        validate_positive("material.shear_ultimate_mpa", self.shear_ultimate_mpa)?;
        validate_positive("material.shear_endurance_mpa", self.shear_endurance_mpa)?;
        validate_positive("material.bending_yield_mpa", self.bending_yield_mpa)?;
        validate_positive("material.bending_endurance_mpa", self.bending_endurance_mpa)?;
        Ok(())
    }
}

impl Default for SpringMaterialSpec {
    fn default() -> Self {
        Self::from_preset(SpringMaterialPreset::MusicWireA228)
    }
}

/// Compression spring end geometry (Shigley Table 10-1).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum CompressionEndStyle {
    /// Plain open ends (`N_t = N_a`, `L_s = d*(N_t + 1)`).
    Plain,
    /// Plain and ground ends (`N_t = N_a + 1`, `L_s = d*N_t`).
    PlainGround,
    /// Squared (closed) ends (`N_t = N_a + 2`, `L_s = d*(N_t + 1)`).
    Squared,
    /// Squared and ground ends (`N_t = N_a + 2`, `L_s = d*N_t`).
    SquaredGround,
}

/// End-fixity condition for compression spring elastic buckling (Shigley Table 10-2).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SpringEndCondition {
    /// Spring compressed between flat parallel surfaces (`alpha = 0.5`).
    FixedFixed,
    /// One end fixed on flat surface, other end pivoted (`alpha = 0.707`).
    FixedHinged,
    /// Both ends pivoted/hinged (`alpha = 1.0`).
    HingedHinged,
    /// One end clamped, other end completely free to sway (`alpha = 2.0`).
    FixedFree,
}

impl SpringEndCondition {
    /// Shigley end-condition constant `alpha`.
    pub fn alpha(self) -> f64 {
        match self {
            SpringEndCondition::FixedFixed => 0.5,
            SpringEndCondition::FixedHinged => 0.707,
            SpringEndCondition::HingedHinged => 1.0,
            SpringEndCondition::FixedFree => 2.0,
        }
    }
}

fn default_end_style() -> CompressionEndStyle {
    CompressionEndStyle::SquaredGround
}

fn default_end_condition() -> SpringEndCondition {
    SpringEndCondition::FixedFixed
}

fn default_segments_per_turn() -> usize {
    24
}

fn default_wire_segments() -> usize {
    14
}

fn default_build_3d() -> bool {
    true
}

/// Specification for a parametric helical compression spring.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CompressionSpringSpec {
    pub name: String,
    /// Wire diameter `d` (mm).
    pub wire_diameter_mm: f64,
    /// Mean coil diameter `D` (mm).
    pub mean_diameter_mm: f64,
    /// Number of active coils `N_a`.
    pub active_coils: f64,
    /// Unloaded free length `L_0` (mm).
    pub free_length_mm: f64,
    /// End coil style (`Plain`, `PlainGround`, `Squared`, `SquaredGround`).
    #[serde(default = "default_end_style")]
    pub end_style: CompressionEndStyle,
    /// End fixity condition for buckling stability (`FixedFixed`, `FixedHinged`, `HingedHinged`, `FixedFree`).
    #[serde(default = "default_end_condition")]
    pub end_condition: SpringEndCondition,
    /// Wire material & fatigue strengths.
    #[serde(default)]
    pub material: SpringMaterialSpec,
    /// Minimum cyclic / preload axial force `F_min` (N, default `0.0`).
    #[serde(default)]
    pub min_load_n: f64,
    /// Maximum working axial force `F_max` (N).
    pub max_load_n: f64,
    /// Winding handedness (false = right-hand, true = left-hand).
    #[serde(default)]
    pub left_handed: bool,
    /// Helix discretization segments per full turn (default `24`, range `[12, 72]`).
    #[serde(default = "default_segments_per_turn")]
    pub segments_per_turn: usize,
    /// Circular wire cross-section segments (default `14`, range `[8, 48]`).
    #[serde(default = "default_wire_segments")]
    pub wire_segments: usize,
    /// Build watertight 3D swept helical coil mesh (default `true`).
    #[serde(default = "default_build_3d")]
    pub build_3d_mesh: bool,
}

/// Engineering design report for a helical compression spring.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CompressionSpringReport {
    pub name: String,
    pub wire_diameter_mm: f64,
    pub mean_diameter_mm: f64,
    pub outer_diameter_mm: f64,
    pub inner_diameter_mm: f64,
    /// Spring index `C = D / d`.
    pub spring_index_c: f64,
    /// Wahl curvature-shear correction factor `K_w = (4C - 1)/(4C - 4) + 0.615/C`.
    pub wahl_factor_kw: f64,
    /// Bergsträsser curvature-shear correction factor `K_B = (4C + 2)/(4C - 3)`.
    pub bergstrasser_factor_kb: f64,
    /// True when `4.0 <= C <= 12.0` (preferred manufacturing & stress range).
    pub spring_index_recommended: bool,
    pub end_style: CompressionEndStyle,
    pub end_condition: SpringEndCondition,
    pub active_coils: f64,
    pub total_coils: f64,
    pub free_length_mm: f64,
    pub solid_height_mm: f64,
    pub pitch_mm: f64,
    pub helix_angle_deg: f64,
    /// Axial spring stiffness `k = G * d^4 / (8 * D^3 * N_a)` (N/mm).
    pub spring_rate_n_per_mm: f64,
    pub min_load_n: f64,
    pub max_load_n: f64,
    pub solid_load_n: f64,
    pub min_deflection_mm: f64,
    pub max_deflection_mm: f64,
    pub solid_deflection_mm: f64,
    pub operating_height_mm: f64,
    /// Remaining fractional travel margin before coil bind: `(y_s - y_max) / y_s`.
    pub clash_allowance_ratio: f64,
    /// True when working deflection reaches or exceeds solid deflection (`y_max >= y_s`).
    pub clashes_solid: bool,
    pub tau_min_mpa: f64,
    pub tau_max_mpa: f64,
    pub tau_solid_mpa: f64,
    pub tau_mean_mpa: f64,
    pub tau_alt_mpa: f64,
    /// Static shear yield safety factor `S_sy / tau_max` (`None` if zero load).
    pub static_yield_safety_factor: Option<f64>,
    /// Shear yield safety factor if compressed completely solid `S_sy / tau_solid`.
    pub solid_yield_safety_factor: f64,
    /// Modified Goodman fatigue safety factor `1 / (tau_a / S_se + tau_m / S_su)` (`None` if zero load).
    pub goodman_fatigue_safety_factor: Option<f64>,
    /// Slenderness ratio `L_0 / D`.
    pub slenderness_ratio: f64,
    /// Critical buckling slenderness `(L_0 / D)_crit = (pi / alpha) * sqrt(2(E - G) / (2G + E))`.
    pub critical_slenderness_ratio: f64,
    /// Buckling safety margin `(L_0 / D)_crit / (L_0 / D)`.
    pub buckling_margin: f64,
    /// True when `L_0 / D < critical_slenderness_ratio`.
    pub buckling_safe: bool,
    pub active_wire_length_mm: f64,
    pub total_wire_length_mm: f64,
    pub active_mass_g: f64,
    pub total_mass_g: f64,
    /// Fundamental fixed-fixed longitudinal surge frequency `f_1 = 0.5 * sqrt(k / m_active)` (Hz).
    pub fundamental_surge_freq_hz: f64,
    pub analytical_volume_mm3: f64,
    pub mesh_volume_mm3: Option<f64>,
    pub mesh_watertight: bool,
    pub mesh_euler: Option<i64>,
    pub triangle_count: usize,
    pub design_safe: bool,
}

/// Complete compression spring design result (engineering report + optional watertight 3D mesh).
#[derive(Debug, Clone)]
pub struct CompressionSpringResult {
    pub report: CompressionSpringReport,
    pub mesh: Option<TriangleMesh>,
}

/// Specification for a parametric helical torsion spring with straight tangential legs.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct TorsionSpringSpec {
    pub name: String,
    /// Wire diameter `d` (mm).
    pub wire_diameter_mm: f64,
    /// Mean coil diameter `D` (mm).
    pub mean_diameter_mm: f64,
    /// Number of helical body coils `N_b`.
    pub body_coils: f64,
    /// Optional axial coil pitch (mm, defaults to `1.08 * d`, must be `>= 1.02 * d`).
    #[serde(default)]
    pub coil_pitch_mm: Option<f64>,
    /// First straight tangential leg length `l_1` (mm).
    #[serde(default)]
    pub leg1_length_mm: f64,
    /// Second straight tangential leg length `l_2` (mm).
    #[serde(default)]
    pub leg2_length_mm: f64,
    /// Wire material & fatigue properties.
    #[serde(default)]
    pub material: SpringMaterialSpec,
    /// Minimum cyclic torque `M_min` (N·mm, default `0.0`).
    #[serde(default)]
    pub min_torque_n_mm: f64,
    /// Maximum working torque `M_max` (N·mm).
    pub max_torque_n_mm: f64,
    /// Winding handedness (false = right-hand, true = left-hand).
    #[serde(default)]
    pub left_handed: bool,
    /// Helix discretization segments per turn (default `24`, range `[12, 72]`).
    #[serde(default = "default_segments_per_turn")]
    pub segments_per_turn: usize,
    /// Circular wire cross-section segments (default `14`, range `[8, 48]`).
    #[serde(default = "default_wire_segments")]
    pub wire_segments: usize,
    /// Build watertight 3D swept torsion spring + legs mesh (default `true`).
    #[serde(default = "default_build_3d")]
    pub build_3d_mesh: bool,
}

/// Engineering design report for a helical torsion spring.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct TorsionSpringReport {
    pub name: String,
    pub wire_diameter_mm: f64,
    pub mean_diameter_mm: f64,
    pub outer_diameter_mm: f64,
    pub inner_diameter_mm: f64,
    pub spring_index_c: f64,
    /// Inner-fiber bending curvature factor `K_i = (4C^2 - C - 1) / (4C(C - 1))`.
    pub inner_curvature_factor_ki: f64,
    /// Outer-fiber bending curvature factor `K_o = (4C^2 + C - 1) / (4C(C + 1))`.
    pub outer_curvature_factor_ko: f64,
    pub body_coils: f64,
    /// Effective active turns including bending compliance of straight legs: `N_e = N_b + (l_1 + l_2)/(3*pi*D)`.
    pub effective_coils_ne: f64,
    pub coil_pitch_mm: f64,
    pub body_length_mm: f64,
    /// Exact angular spring rate `k_theta = E * d^4 / (64 * D * N_e)` (N·mm/rad).
    pub angular_rate_n_mm_per_rad: f64,
    pub angular_rate_n_mm_per_deg: f64,
    pub angular_rate_n_mm_per_rev: f64,
    pub min_torque_n_mm: f64,
    pub max_torque_n_mm: f64,
    pub deflection_rad: f64,
    pub deflection_deg: f64,
    pub deflection_revs: f64,
    /// Reduced mean coil diameter when wound up by `deflection_revs`: `D' = D * N_b / (N_b + theta_rev)`.
    pub wound_mean_diameter_mm: f64,
    pub wound_inner_diameter_mm: f64,
    pub sigma_min_mpa: f64,
    pub sigma_max_mpa: f64,
    pub sigma_mean_mpa: f64,
    pub sigma_alt_mpa: f64,
    pub static_yield_safety_factor: Option<f64>,
    pub goodman_fatigue_safety_factor: Option<f64>,
    pub total_wire_length_mm: f64,
    pub total_mass_g: f64,
    pub analytical_volume_mm3: f64,
    pub mesh_volume_mm3: Option<f64>,
    pub mesh_watertight: bool,
    pub mesh_euler: Option<i64>,
    pub triangle_count: usize,
    pub design_safe: bool,
}

/// Complete torsion spring design result (engineering report + optional watertight 3D mesh).
#[derive(Debug, Clone)]
pub struct TorsionSpringResult {
    pub report: TorsionSpringReport,
    pub mesh: Option<TriangleMesh>,
}

/// Exact spring index `C = D / d` (validates `C >= MIN_SPRING_INDEX`).
pub fn spring_index(mean_diameter_mm: f64, wire_diameter_mm: f64) -> CadResult<f64> {
    validate_positive("mean_diameter_mm", mean_diameter_mm)?;
    validate_positive("wire_diameter_mm", wire_diameter_mm)?;
    let c = mean_diameter_mm / wire_diameter_mm;
    if !c.is_finite() || c < MIN_SPRING_INDEX {
        return Err(CadError::InvalidParameter {
            name: "spring_index".to_string(),
            reason: format!(
                "spring index C = D/d ({c:.3}) must be >= {MIN_SPRING_INDEX} to avoid wire self-intersection"
            ),
        });
    }
    Ok(c)
}

/// Exact Wahl curvature-shear stress factor `K_w = (4C - 1) / (4C - 4) + 0.615 / C`.
pub fn wahl_factor(spring_index_c: f64) -> CadResult<f64> {
    if !spring_index_c.is_finite() || spring_index_c <= 1.0 {
        return Err(CadError::InvalidParameter {
            name: "spring_index_c".to_string(),
            reason: "spring index C must be finite and > 1.0".to_string(),
        });
    }
    Ok((4.0 * spring_index_c - 1.0) / (4.0 * spring_index_c - 4.0) + 0.615 / spring_index_c)
}

/// Exact Bergsträsser curvature-shear stress factor `K_B = (4C + 2) / (4C - 3)`.
pub fn bergstrasser_factor(spring_index_c: f64) -> CadResult<f64> {
    if !spring_index_c.is_finite() || spring_index_c <= 0.75 {
        return Err(CadError::InvalidParameter {
            name: "spring_index_c".to_string(),
            reason: "spring index C must be finite and > 0.75".to_string(),
        });
    }
    Ok((4.0 * spring_index_c + 2.0) / (4.0 * spring_index_c - 3.0))
}

/// Exact Wahl-type inner-fiber bending stress factor for helical torsion springs:
/// `K_i = (4C^2 - C - 1) / (4C(C - 1))`.
pub fn torsion_inner_factor(spring_index_c: f64) -> CadResult<f64> {
    if !spring_index_c.is_finite() || spring_index_c <= 1.0 {
        return Err(CadError::InvalidParameter {
            name: "spring_index_c".to_string(),
            reason: "spring index C must be finite and > 1.0".to_string(),
        });
    }
    Ok(
        (4.0 * spring_index_c * spring_index_c - spring_index_c - 1.0)
            / (4.0 * spring_index_c * (spring_index_c - 1.0)),
    )
}

/// Exact helical compression spring rate `k = G * d^4 / (8 * D^3 * N_a)` (N/mm).
pub fn compression_spring_rate(
    shear_modulus_mpa: f64,
    wire_diameter_mm: f64,
    mean_diameter_mm: f64,
    active_coils: f64,
) -> CadResult<f64> {
    validate_positive("shear_modulus_mpa", shear_modulus_mpa)?;
    validate_positive("wire_diameter_mm", wire_diameter_mm)?;
    validate_positive("mean_diameter_mm", mean_diameter_mm)?;
    validate_positive("active_coils", active_coils)?;
    Ok(shear_modulus_mpa * wire_diameter_mm.powi(4)
        / (8.0 * mean_diameter_mm.powi(3) * active_coils))
}

/// Rotate vector `v` around unit axis `axis` by angle `angle` using Rodrigues' rotation formula.
fn rotate_rodrigues(v: Vec3, axis: Vec3, angle: f64) -> Vec3 {
    let (s, c) = angle.sin_cos();
    let term1 = v.scale(c);
    let term2 = axis.cross(v).scale(s);
    let term3 = axis.scale(axis.dot(v) * (1.0 - c));
    term1 + term2 + term3
}

/// Sweep a circular wire of radius `wire_radius` along an arbitrary smooth 3D polyline spine
/// using a rotation-minimizing Bishop parallel-transport frame.
///
/// Guarantees a watertight, outward-oriented manifold solid (`Euler = 2`).
fn sweep_circular_wire_spine(
    spine: &[Vec3],
    wire_radius: f64,
    wire_segments: usize,
) -> CadResult<(TriangleMesh, f64)> {
    if spine.len() < 2 {
        return Err(CadError::InvalidGeometry(
            "wire sweep spine requires at least 2 points".to_string(),
        ));
    }
    validate_positive("wire_radius", wire_radius)?;
    let nw = wire_segments.clamp(8, 48);

    // Filter out any near-duplicate consecutive spine points while accumulating arc length
    let mut pts: Vec<Vec3> = Vec::with_capacity(spine.len());
    let mut arc_len = 0.0f64;
    for &p in spine {
        if !p.is_finite() {
            return Err(CadError::InvalidGeometry(
                "non-finite point on wire spine".to_string(),
            ));
        }
        if let Some(&prev) = pts.last() {
            let d = (p - prev).norm();
            if d > 1e-9 {
                arc_len += d;
                pts.push(p);
            }
        } else {
            pts.push(p);
        }
    }
    if pts.len() < 2 || arc_len <= 1e-9 {
        return Err(CadError::InvalidGeometry(
            "degenerate wire sweep spine with zero length".to_string(),
        ));
    }

    let m = pts.len();
    let mut tangents: Vec<Vec3> = Vec::with_capacity(m);
    for i in 0..m {
        let t = if i == 0 {
            let p0 = pts
                .first()
                .copied()
                .ok_or_else(|| CadError::InvalidGeometry("missing spine point".to_string()))?;
            let p1 = pts
                .get(1)
                .copied()
                .ok_or_else(|| CadError::InvalidGeometry("missing spine point".to_string()))?;
            (p1 - p0).normalized().unwrap_or(Vec3(0.0, 0.0, 1.0))
        } else if i + 1 == m {
            let pm = pts
                .get(m - 1)
                .copied()
                .ok_or_else(|| CadError::InvalidGeometry("missing spine point".to_string()))?;
            let pm1 = pts
                .get(m - 2)
                .copied()
                .ok_or_else(|| CadError::InvalidGeometry("missing spine point".to_string()))?;
            (pm - pm1).normalized().unwrap_or(Vec3(0.0, 0.0, 1.0))
        } else {
            let p_prev = pts
                .get(i - 1)
                .copied()
                .ok_or_else(|| CadError::InvalidGeometry("missing spine point".to_string()))?;
            let p_cur = pts
                .get(i)
                .copied()
                .ok_or_else(|| CadError::InvalidGeometry("missing spine point".to_string()))?;
            let p_next = pts
                .get(i + 1)
                .copied()
                .ok_or_else(|| CadError::InvalidGeometry("missing spine point".to_string()))?;
            let t_in = (p_cur - p_prev).normalized().unwrap_or(Vec3(0.0, 0.0, 1.0));
            let t_out = (p_next - p_cur).normalized().unwrap_or(t_in);
            (t_in + t_out).normalized().unwrap_or(t_out)
        };
        tangents.push(t);
    }

    // Initialize Bishop frame (N_0, B_0, T_0) right-handed (N x B = T)
    let t0 = tangents
        .first()
        .copied()
        .ok_or_else(|| CadError::InvalidGeometry("missing initial tangent".to_string()))?;
    let ref_v = if t0.0.abs() < 0.9 {
        Vec3(1.0, 0.0, 0.0)
    } else {
        Vec3(0.0, 1.0, 0.0)
    };
    let mut normal = (ref_v - t0.scale(ref_v.dot(t0)))
        .normalized()
        .unwrap_or(Vec3(0.0, 1.0, 0.0));
    let mut binormal = t0.cross(normal).normalized().unwrap_or(Vec3(0.0, 0.0, 1.0));

    let mut vertices = Vec::with_capacity(m * nw + 2);
    let mut triangles = Vec::with_capacity((m - 1) * nw * 2 + 2 * nw);

    for i in 0..m {
        if i > 0 {
            let t_prev = tangents
                .get(i - 1)
                .copied()
                .ok_or_else(|| CadError::InvalidGeometry("missing tangent".to_string()))?;
            let t_cur = tangents
                .get(i)
                .copied()
                .ok_or_else(|| CadError::InvalidGeometry("missing tangent".to_string()))?;
            let cross = t_prev.cross(t_cur);
            let s = cross.norm();
            let c = t_prev.dot(t_cur).clamp(-1.0, 1.0);
            if s > 1e-12 {
                let axis = cross.scale(1.0 / s);
                let angle = s.atan2(c);
                normal = rotate_rodrigues(normal, axis, angle);
            }
            // Re-orthogonalize Bishop frame against t_cur
            normal = (normal - t_cur.scale(normal.dot(t_cur)))
                .normalized()
                .unwrap_or(normal);
            binormal = t_cur.cross(normal).normalized().unwrap_or(binormal);
        }

        let center = pts
            .get(i)
            .copied()
            .ok_or_else(|| CadError::InvalidGeometry("missing spine point".to_string()))?;
        for j in 0..nw {
            let ang = 2.0 * PI * (j as f64) / (nw as f64);
            let (sa, ca) = ang.sin_cos();
            let offset = normal.scale(wire_radius * ca) + binormal.scale(wire_radius * sa);
            vertices.push(center + offset);
        }
    }

    // Center cap vertices
    let start_center_idx = vertices.len();
    if let Some(&p_start) = pts.first() {
        vertices.push(p_start);
    }
    let end_center_idx = vertices.len();
    if let Some(&p_end) = pts.last() {
        vertices.push(p_end);
    }

    // Side tube quads (outward normals)
    for i in 0..(m - 1) {
        let r0 = i * nw;
        let r1 = (i + 1) * nw;
        for j in 0..nw {
            let jn = (j + 1) % nw;
            triangles.push([r0 + j, r0 + jn, r1 + jn]);
            triangles.push([r0 + j, r1 + jn, r1 + j]);
        }
    }

    // Start cap (normal -T_0) and End cap (normal +T_last)
    let last_ring = (m - 1) * nw;
    for j in 0..nw {
        let jn = (j + 1) % nw;
        triangles.push([start_center_idx, jn, j]);
        triangles.push([end_center_idx, last_ring + j, last_ring + jn]);
    }

    let mut mesh = TriangleMesh {
        vertices,
        triangles,
    };
    if analyze_mesh(&mesh).signed_volume < 0.0 {
        for tri in &mut mesh.triangles {
            tri.swap(1, 2);
        }
    }
    Ok((mesh, arc_len))
}

/// Design and verify a parametric helical compression spring (Shigley Ch. 10) and optionally
/// generate its watertight 3D swept helical coil solid (`Euler = 2`).
pub fn design_compression_spring(
    spec: &CompressionSpringSpec,
) -> CadResult<CompressionSpringResult> {
    if spec.name.trim().is_empty() {
        return Err(CadError::InvalidParameter {
            name: "name".to_string(),
            reason: "spring name cannot be empty".to_string(),
        });
    }
    spec.material.validate()?;
    let d = spec.wire_diameter_mm;
    let big_d = spec.mean_diameter_mm;
    let c = spring_index(big_d, d)?;
    validate_positive("active_coils", spec.active_coils)?;
    if spec.active_coils < 1.0 || spec.active_coils > MAX_SPRING_COILS {
        return Err(CadError::InvalidParameter {
            name: "active_coils".to_string(),
            reason: format!("active_coils must be in [1.0, {MAX_SPRING_COILS}]"),
        });
    }
    validate_positive("free_length_mm", spec.free_length_mm)?;
    validate_non_negative("min_load_n", spec.min_load_n)?;
    validate_non_negative("max_load_n", spec.max_load_n)?;
    if spec.min_load_n > spec.max_load_n {
        return Err(CadError::InvalidParameter {
            name: "min_load_n".to_string(),
            reason: "min_load_n cannot exceed max_load_n".to_string(),
        });
    }
    if !(12..=72).contains(&spec.segments_per_turn) {
        return Err(CadError::InvalidParameter {
            name: "segments_per_turn".to_string(),
            reason: "segments_per_turn must be in [12, 72]".to_string(),
        });
    }
    if !(8..=48).contains(&spec.wire_segments) {
        return Err(CadError::InvalidParameter {
            name: "wire_segments".to_string(),
            reason: "wire_segments must be in [8, 48]".to_string(),
        });
    }

    let na = spec.active_coils;
    let l0 = spec.free_length_mm;
    let (nt, ls, pitch) = match spec.end_style {
        CompressionEndStyle::Plain => (na, d * (na + 1.0), (l0 - d) / na),
        CompressionEndStyle::PlainGround => (na + 1.0, d * (na + 1.0), l0 / (na + 1.0)),
        CompressionEndStyle::Squared => (na + 2.0, d * (na + 3.0), (l0 - 3.0 * d) / na),
        CompressionEndStyle::SquaredGround => (na + 2.0, d * (na + 2.0), (l0 - 2.0 * d) / na),
    };
    if l0 <= ls + 1e-6 || pitch <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "free_length_mm".to_string(),
            reason: format!(
                "free_length_mm ({l0:.3}) must be strictly greater than solid height L_s ({ls:.3})"
            ),
        });
    }

    let kw = wahl_factor(c)?;
    let kb = bergstrasser_factor(c)?;
    let k = compression_spring_rate(spec.material.shear_modulus_mpa, d, big_d, na)?;

    let y_min = spec.min_load_n / k;
    let y_max = spec.max_load_n / k;
    let y_solid = l0 - ls;
    let f_solid = k * y_solid;
    let operating_height = (l0 - y_max).max(ls);
    let clash_allowance_ratio = (y_solid - y_max) / y_solid;
    let clashes_solid = y_max >= y_solid - 1e-9;

    let stress_coeff = kw * 8.0 * big_d / (PI * d.powi(3));
    let tau_min = stress_coeff * spec.min_load_n;
    let tau_max = stress_coeff * spec.max_load_n;
    let tau_solid = stress_coeff * f_solid;
    let tau_mean = 0.5 * (tau_max + tau_min);
    let tau_alt = 0.5 * (tau_max - tau_min);

    let static_yield_sf = if tau_max > 1e-12 {
        Some(spec.material.shear_yield_mpa / tau_max)
    } else {
        None
    };
    let solid_yield_sf = spec.material.shear_yield_mpa / tau_solid.max(1e-12);

    let goodman_sf = if tau_max > 1e-12 {
        let denom = tau_alt / spec.material.shear_endurance_mpa
            + tau_mean / spec.material.shear_ultimate_mpa;
        if denom > 1e-15 {
            Some(1.0 / denom)
        } else {
            None
        }
    } else {
        None
    };

    // Elastic buckling slenderness check (Shigley Eq. 10-13)
    let e_mod = spec.material.youngs_modulus_mpa;
    let g_mod = spec.material.shear_modulus_mpa;
    let alpha = spec.end_condition.alpha();
    let crit_slenderness = (PI / alpha) * (2.0 * (e_mod - g_mod) / (2.0 * g_mod + e_mod)).sqrt();
    let slenderness = l0 / big_d;
    let buckling_margin = crit_slenderness / slenderness;
    let buckling_safe = slenderness < crit_slenderness;

    let helix_angle_deg = (pitch / (PI * big_d)).atan().to_degrees();
    let active_wire_len = na * (PI * big_d).hypot(pitch);
    let inactive_coils = (nt - na).max(0.0);
    let total_wire_len = active_wire_len + inactive_coils * (PI * big_d).hypot(d);
    let wire_area_mm2 = 0.25 * PI * d * d;
    let active_vol_mm3 = wire_area_mm2 * active_wire_len;
    let active_mass_g = active_vol_mm3 * spec.material.density_g_cm3 * 1e-3;
    let total_mass_g = wire_area_mm2 * total_wire_len * spec.material.density_g_cm3 * 1e-3;

    // Fundamental fixed-fixed surge frequency f_1 = 0.5 * sqrt(k [N/m] / m_active [kg])
    let k_n_per_m = k * 1_000.0;
    let m_active_kg = active_mass_g * 1e-3;
    let surge_freq_hz = 0.5 * (k_n_per_m / m_active_kg.max(1e-18)).sqrt();

    let (mesh, mesh_vol, mesh_wt, mesh_euler, tri_count, analytical_vol_mm3) = if spec.build_3d_mesh
    {
        // Build guaranteed non-self-intersecting smooth helical centerline with exact Z envelope [0, L_0]
        let r_coil = 0.5 * big_d;
        let r_wire = 0.5 * d;
        let z_span = (l0 - d).max(1e-6);
        let geom_turns = match spec.end_style {
            CompressionEndStyle::Plain => na,
            CompressionEndStyle::PlainGround => na,
            CompressionEndStyle::Squared => nt,
            CompressionEndStyle::SquaredGround => (nt - 1.0).max(na),
        };
        let hand = if spec.left_handed { -1.0 } else { 1.0 };
        let steps = ((geom_turns * (spec.segments_per_turn as f64)).ceil() as usize).max(16);
        let mut spine = Vec::with_capacity(steps + 1);
        for s in 0..=steps {
            let u = (s as f64) / (steps as f64);
            let theta = hand * 2.0 * PI * geom_turns * u;
            let z = r_wire + u * z_span;
            spine.push(Vec3(r_coil * theta.cos(), r_coil * theta.sin(), z));
        }
        let (m, spine_len) = sweep_circular_wire_spine(&spine, r_wire, spec.wire_segments)?;
        let met = analyze_mesh(&m);
        let exact_swept_vol = wire_area_mm2 * spine_len;
        (
            Some(m),
            Some(met.volume),
            met.watertight,
            Some(met.euler_characteristic),
            met.triangle_count,
            exact_swept_vol,
        )
    } else {
        (None, None, false, None, 0, wire_area_mm2 * total_wire_len)
    };

    let static_ok = static_yield_sf.is_none_or(|sf| sf >= 1.0);
    let fatigue_ok = goodman_sf.is_none_or(|sf| sf >= 1.0);
    let design_safe = !clashes_solid && buckling_safe && static_ok && fatigue_ok;

    Ok(CompressionSpringResult {
        report: CompressionSpringReport {
            name: spec.name.clone(),
            wire_diameter_mm: d,
            mean_diameter_mm: big_d,
            outer_diameter_mm: big_d + d,
            inner_diameter_mm: big_d - d,
            spring_index_c: c,
            wahl_factor_kw: kw,
            bergstrasser_factor_kb: kb,
            spring_index_recommended: (4.0..=12.0).contains(&c),
            end_style: spec.end_style,
            end_condition: spec.end_condition,
            active_coils: na,
            total_coils: nt,
            free_length_mm: l0,
            solid_height_mm: ls,
            pitch_mm: pitch,
            helix_angle_deg,
            spring_rate_n_per_mm: k,
            min_load_n: spec.min_load_n,
            max_load_n: spec.max_load_n,
            solid_load_n: f_solid,
            min_deflection_mm: y_min,
            max_deflection_mm: y_max,
            solid_deflection_mm: y_solid,
            operating_height_mm: operating_height,
            clash_allowance_ratio,
            clashes_solid,
            tau_min_mpa: tau_min,
            tau_max_mpa: tau_max,
            tau_solid_mpa: tau_solid,
            tau_mean_mpa: tau_mean,
            tau_alt_mpa: tau_alt,
            static_yield_safety_factor: static_yield_sf,
            solid_yield_safety_factor: solid_yield_sf,
            goodman_fatigue_safety_factor: goodman_sf,
            slenderness_ratio: slenderness,
            critical_slenderness_ratio: crit_slenderness,
            buckling_margin,
            buckling_safe,
            active_wire_length_mm: active_wire_len,
            total_wire_length_mm: total_wire_len,
            active_mass_g,
            total_mass_g,
            fundamental_surge_freq_hz: surge_freq_hz,
            analytical_volume_mm3: analytical_vol_mm3,
            mesh_volume_mm3: mesh_vol,
            mesh_watertight: mesh_wt,
            mesh_euler,
            triangle_count: tri_count,
            design_safe,
        },
        mesh,
    })
}

/// Design and verify a parametric helical torsion spring with straight tangential legs (Shigley Ch. 10-12)
/// and optionally generate its watertight 3D swept solid (`Euler = 2`).
pub fn design_torsion_spring(spec: &TorsionSpringSpec) -> CadResult<TorsionSpringResult> {
    if spec.name.trim().is_empty() {
        return Err(CadError::InvalidParameter {
            name: "name".to_string(),
            reason: "spring name cannot be empty".to_string(),
        });
    }
    spec.material.validate()?;
    let d = spec.wire_diameter_mm;
    let big_d = spec.mean_diameter_mm;
    let c = spring_index(big_d, d)?;
    validate_positive("body_coils", spec.body_coils)?;
    if spec.body_coils < 1.0 || spec.body_coils > MAX_SPRING_COILS {
        return Err(CadError::InvalidParameter {
            name: "body_coils".to_string(),
            reason: format!("body_coils must be in [1.0, {MAX_SPRING_COILS}]"),
        });
    }
    validate_non_negative("leg1_length_mm", spec.leg1_length_mm)?;
    validate_non_negative("leg2_length_mm", spec.leg2_length_mm)?;
    validate_non_negative("min_torque_n_mm", spec.min_torque_n_mm)?;
    validate_non_negative("max_torque_n_mm", spec.max_torque_n_mm)?;
    if spec.min_torque_n_mm > spec.max_torque_n_mm {
        return Err(CadError::InvalidParameter {
            name: "min_torque_n_mm".to_string(),
            reason: "min_torque_n_mm cannot exceed max_torque_n_mm".to_string(),
        });
    }
    let pitch = spec.coil_pitch_mm.unwrap_or(1.08 * d);
    if !pitch.is_finite() || pitch < 1.02 * d {
        return Err(CadError::InvalidParameter {
            name: "coil_pitch_mm".to_string(),
            reason: format!(
                "coil_pitch_mm ({pitch}) must be finite and >= 1.02 * wire_diameter_mm ({:.3})",
                1.02 * d
            ),
        });
    }
    if !(12..=72).contains(&spec.segments_per_turn) {
        return Err(CadError::InvalidParameter {
            name: "segments_per_turn".to_string(),
            reason: "segments_per_turn must be in [12, 72]".to_string(),
        });
    }
    if !(8..=48).contains(&spec.wire_segments) {
        return Err(CadError::InvalidParameter {
            name: "wire_segments".to_string(),
            reason: "wire_segments must be in [8, 48]".to_string(),
        });
    }

    let nb = spec.body_coils;
    let l1 = spec.leg1_length_mm;
    let l2 = spec.leg2_length_mm;
    let ki = torsion_inner_factor(c)?;
    let ko = (4.0 * c * c + c - 1.0) / (4.0 * c * (c + 1.0));
    let ne = nb + (l1 + l2) / (3.0 * PI * big_d);
    let k_rad = spec.material.youngs_modulus_mpa * d.powi(4) / (64.0 * big_d * ne);
    let k_deg = k_rad * PI / 180.0;
    let k_rev = k_rad * 2.0 * PI;

    let theta_rad = spec.max_torque_n_mm / k_rad;
    let theta_deg = theta_rad.to_degrees();
    let theta_revs = theta_rad / (2.0 * PI);
    let wound_d = big_d * nb / (nb + theta_revs);
    let wound_id = (wound_d - d).max(0.0);

    let bend_coeff = ki * 32.0 / (PI * d.powi(3));
    let sig_min = bend_coeff * spec.min_torque_n_mm;
    let sig_max = bend_coeff * spec.max_torque_n_mm;
    let sig_mean = 0.5 * (sig_max + sig_min);
    let sig_alt = 0.5 * (sig_max - sig_min);

    let static_yield_sf = if sig_max > 1e-12 {
        Some(spec.material.bending_yield_mpa / sig_max)
    } else {
        None
    };
    let goodman_sf = if sig_max > 1e-12 {
        let denom = sig_alt / spec.material.bending_endurance_mpa
            + sig_mean / spec.material.ultimate_tensile_mpa;
        if denom > 1e-15 {
            Some(1.0 / denom)
        } else {
            None
        }
    } else {
        None
    };

    let body_length = nb * pitch + d;
    let coil_wire_len = nb * (PI * big_d).hypot(pitch);
    let total_wire_len = coil_wire_len + l1 + l2;
    let wire_area = 0.25 * PI * d * d;
    let total_mass_g = wire_area * total_wire_len * spec.material.density_g_cm3 * 1e-3;

    let (mesh, mesh_vol, mesh_wt, mesh_euler, tri_count, analytical_vol) = if spec.build_3d_mesh {
        let r_coil = 0.5 * big_d;
        let r_wire = 0.5 * d;
        let hand = if spec.left_handed { -1.0 } else { 1.0 };
        let coil_steps = ((nb * (spec.segments_per_turn as f64)).ceil() as usize).max(16);
        let leg_steps = 6usize;
        let mut spine = Vec::with_capacity(coil_steps + 2 * leg_steps + 3);

        // Straight tangential entry leg (extends backward from theta = 0 along -tangent)
        if l1 > 1e-6 {
            let p_start = Vec3(r_coil, 0.0, r_wire);
            let dir_back = Vec3(0.0, -hand, 0.0);
            for k in 0..leg_steps {
                let frac = 1.0 - (k as f64) / (leg_steps as f64);
                spine.push(p_start + dir_back.scale(frac * l1));
            }
        }

        // Helical coil body
        for s in 0..=coil_steps {
            let u = (s as f64) / (coil_steps as f64);
            let theta = hand * 2.0 * PI * nb * u;
            let z = r_wire + u * nb * pitch;
            spine.push(Vec3(r_coil * theta.cos(), r_coil * theta.sin(), z));
        }

        // Straight tangential exit leg (extends forward from theta_end along +tangent)
        if l2 > 1e-6 {
            let theta_end = hand * 2.0 * PI * nb;
            let p_end = Vec3(
                r_coil * theta_end.cos(),
                r_coil * theta_end.sin(),
                r_wire + nb * pitch,
            );
            let dir_fwd = Vec3(-hand * theta_end.sin(), hand * theta_end.cos(), 0.0);
            for k in 1..=leg_steps {
                let frac = (k as f64) / (leg_steps as f64);
                spine.push(p_end + dir_fwd.scale(frac * l2));
            }
        }

        let (m, spine_len) = sweep_circular_wire_spine(&spine, r_wire, spec.wire_segments)?;
        let met = analyze_mesh(&m);
        (
            Some(m),
            Some(met.volume),
            met.watertight,
            Some(met.euler_characteristic),
            met.triangle_count,
            wire_area * spine_len,
        )
    } else {
        (None, None, false, None, 0, wire_area * total_wire_len)
    };

    let static_ok = static_yield_sf.is_none_or(|sf| sf >= 1.0);
    let fatigue_ok = goodman_sf.is_none_or(|sf| sf >= 1.0);
    let design_safe = static_ok && fatigue_ok && wound_id > 0.0;

    Ok(TorsionSpringResult {
        report: TorsionSpringReport {
            name: spec.name.clone(),
            wire_diameter_mm: d,
            mean_diameter_mm: big_d,
            outer_diameter_mm: big_d + d,
            inner_diameter_mm: big_d - d,
            spring_index_c: c,
            inner_curvature_factor_ki: ki,
            outer_curvature_factor_ko: ko,
            body_coils: nb,
            effective_coils_ne: ne,
            coil_pitch_mm: pitch,
            body_length_mm: body_length,
            angular_rate_n_mm_per_rad: k_rad,
            angular_rate_n_mm_per_deg: k_deg,
            angular_rate_n_mm_per_rev: k_rev,
            min_torque_n_mm: spec.min_torque_n_mm,
            max_torque_n_mm: spec.max_torque_n_mm,
            deflection_rad: theta_rad,
            deflection_deg: theta_deg,
            deflection_revs: theta_revs,
            wound_mean_diameter_mm: wound_d,
            wound_inner_diameter_mm: wound_id,
            sigma_min_mpa: sig_min,
            sigma_max_mpa: sig_max,
            sigma_mean_mpa: sig_mean,
            sigma_alt_mpa: sig_alt,
            static_yield_safety_factor: static_yield_sf,
            goodman_fatigue_safety_factor: goodman_sf,
            total_wire_length_mm: total_wire_len,
            total_mass_g,
            analytical_volume_mm3: analytical_vol,
            mesh_volume_mm3: mesh_vol,
            mesh_watertight: mesh_wt,
            mesh_euler,
            triangle_count: tri_count,
            design_safe,
        },
        mesh,
    })
}

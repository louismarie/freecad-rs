use crate::assembly::{Assembly, Transform3D};
use crate::error::{CadError, CadResult};
use crate::geartrain::lewis_form_factor;
use crate::math::{Vec2, Vec3};
use crate::mesh::{analyze_mesh, TriangleMesh};
use crate::primitives::{rotate_mesh, translate_mesh};
use crate::standards::{count_mesh_triangle_collisions, InvoluteGearSpec};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Maximum number of planets supported in a single epicyclic planetary stage.
pub const MAX_PLANET_COUNT: u32 = 12;
/// Maximum number of parallel belts in a multi-belt drive.
pub const MAX_BELT_COUNT: u32 = 16;

fn default_pressure_angle_deg() -> f64 {
    20.0
}

fn default_allowable_bending_mpa() -> f64 {
    250.0
}

fn default_true() -> bool {
    true
}

fn default_one_u32() -> u32 {
    1
}

fn default_service_factor() -> f64 {
    1.0
}

fn default_backlash_fraction() -> f64 {
    0.04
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

fn involute(alpha_rad: f64) -> f64 {
    alpha_rad.tan() - alpha_rad
}

fn merge_meshes(parts: &[TriangleMesh]) -> TriangleMesh {
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    for part in parts {
        let base = vertices.len();
        vertices.extend_from_slice(&part.vertices);
        for &[a, b, c] in &part.triangles {
            triangles.push([base + a, base + b, base + c]);
        }
    }
    TriangleMesh {
        vertices,
        triangles,
    }
}

// ============================================================================
// 1. Epicyclic Planetary Gearbox Synthesizer & Watertight 3D Assembly
// ============================================================================

/// Epicyclic planetary gearbox kinematic operating mode (all 6 input/output/fixed permutations).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum PlanetaryDriveMode {
    /// Fixed ring, sun input, carrier output (`i = 1 + Zr / Zs`, high reduction, same direction).
    #[default]
    RingFixedSunInput,
    /// Fixed ring, carrier input, sun output (`i = Zs / (Zs + Zr)`, overdrive, same direction).
    RingFixedCarrierInput,
    /// Fixed carrier (star gear), sun input, ring output (`i = -Zr / Zs`, reversing reduction).
    CarrierFixedSunInput,
    /// Fixed carrier (star gear), ring input, sun output (`i = -Zs / Zr`, reversing overdrive).
    CarrierFixedRingInput,
    /// Fixed sun, ring input, carrier output (`i = 1 + Zs / Zr`, slight reduction, same direction).
    SunFixedRingInput,
    /// Fixed sun, carrier input, ring output (`i = Zr / (Zs + Zr)`, slight overdrive, same direction).
    SunFixedCarrierInput,
}

/// Geometric assembly-constraint diagnostics for an epicyclic planetary gear stage.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlanetaryConstraintCheck {
    pub sun_teeth: u32,
    pub planet_teeth: u32,
    pub ring_teeth: u32,
    pub planet_count: u32,
    /// Exact coaxial condition: `Z_ring == Z_sun + 2 * Z_planet`.
    pub coaxial_ok: bool,
    /// Exact equal-spacing assembly phasing condition: `(Z_sun + Z_ring) % N_planets == 0`.
    pub phasing_ok: bool,
    pub phasing_remainder: u32,
    /// Adjacent planet tip-to-tip clearance condition: `(Z_p + 2) < (Z_s + Z_p) * sin(pi / N_p)`.
    pub planet_clearance_ok: bool,
    /// Adjacent planet tip-to-tip clearance gap in units of module `m` (`> 0` when clear).
    pub planet_clearance_modules: f64,
    pub all_valid: bool,
}

/// Check the three fundamental planetary gearbox geometric assembly constraints:
/// 1. Coaxiality: `Z_ring == Z_sun + 2 * Z_planet`
/// 2. Equal-spacing phasing: `(Z_sun + Z_ring) % N_planets == 0`
/// 3. Adjacent planet clearance: `(Z_p + 2) < (Z_s + Z_p) * sin(pi / N_p)` (for `N_p >= 2`)
pub fn check_planetary_constraints(
    sun_teeth: u32,
    planet_teeth: u32,
    ring_teeth: u32,
    planet_count: u32,
) -> CadResult<PlanetaryConstraintCheck> {
    if sun_teeth < 8 || planet_teeth < 8 || ring_teeth < 24 {
        return Err(CadError::InvalidParameter {
            name: "teeth".to_string(),
            reason: "sun_teeth >= 8, planet_teeth >= 8, and ring_teeth >= 24 are required"
                .to_string(),
        });
    }
    if planet_count == 0 || planet_count > MAX_PLANET_COUNT {
        return Err(CadError::InvalidParameter {
            name: "planet_count".to_string(),
            reason: format!("must be in 1..={MAX_PLANET_COUNT}, got {planet_count}"),
        });
    }

    let coaxial_ok = ring_teeth == sun_teeth.saturating_add(2 * planet_teeth);
    let sum_sr = sun_teeth.saturating_add(ring_teeth);
    let phasing_remainder = sum_sr % planet_count;
    let phasing_ok = phasing_remainder == 0;

    let zs = sun_teeth as f64;
    let zp = planet_teeth as f64;
    let (planet_clearance_ok, planet_clearance_modules) = if planet_count <= 1 {
        (true, f64::INFINITY)
    } else {
        let center_chord_mod = (zs + zp) * (PI / (planet_count as f64)).sin();
        let tip_diam_mod = zp + 2.0;
        let gap_mod = center_chord_mod - tip_diam_mod;
        (gap_mod > 1e-9, gap_mod)
    };

    let all_valid = coaxial_ok && phasing_ok && planet_clearance_ok;
    Ok(PlanetaryConstraintCheck {
        sun_teeth,
        planet_teeth,
        ring_teeth,
        planet_count,
        coaxial_ok,
        phasing_ok,
        phasing_remainder,
        planet_clearance_ok,
        planet_clearance_modules: if planet_clearance_modules.is_finite() {
            planet_clearance_modules
        } else {
            999.0
        },
        all_valid,
    })
}

/// Complete planetary gearbox synthesis specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlanetaryDriveSpec {
    pub name: String,
    pub module_mm: f64,
    pub sun_teeth: u32,
    pub planet_teeth: u32,
    pub ring_teeth: u32,
    pub planet_count: u32,
    #[serde(default = "default_pressure_angle_deg")]
    pub pressure_angle_deg: f64,
    pub face_width_mm: f64,
    /// Radial wall thickness of the ring gear housing outside the internal root circle (mm).
    #[serde(default)]
    pub ring_wall_thickness_mm: Option<f64>,
    #[serde(default)]
    pub sun_bore_diameter_mm: f64,
    #[serde(default)]
    pub planet_bore_diameter_mm: f64,
    /// Circumferential backlash expressed as a fraction of module `m` (default `0.04`).
    #[serde(default = "default_backlash_fraction")]
    pub backlash_module_fraction: f64,
    #[serde(default)]
    pub mode: PlanetaryDriveMode,
    pub input_rpm: f64,
    pub input_torque_nm: f64,
    /// Stage mechanical efficiency in `(0.0, 1.0]` (default `0.97`).
    #[serde(default)]
    pub efficiency: Option<f64>,
    /// Planet load-sharing factor `K_gamma >= 1.0` (defaults to `1.0` for `<=3` planets, `1.10` for `>3`).
    #[serde(default)]
    pub load_sharing_factor: Option<f64>,
    #[serde(default = "default_allowable_bending_mpa")]
    pub allowable_bending_stress_mpa: f64,
    /// If `true` (default), returns an error whenever coaxial, phasing, or clearance checks fail.
    #[serde(default = "default_true")]
    pub strict_assembly_constraints: bool,
    /// Whether to construct the watertight 3D sun + planets + internal ring + carrier assembly.
    #[serde(default = "default_true")]
    pub build_3d_assembly: bool,
}

/// Per-planet placement & spin phasing metadata.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlanetPlacementReport {
    pub index: u32,
    pub orbit_angle_deg: f64,
    pub center_xy_mm: [f64; 2],
    pub spin_phase_deg: f64,
}

/// Complete planetary gearbox engineering report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlanetaryDriveReport {
    pub name: String,
    pub mode: PlanetaryDriveMode,
    pub constraints: PlanetaryConstraintCheck,
    pub module_mm: f64,
    pub sun_pitch_diameter_mm: f64,
    pub planet_pitch_diameter_mm: f64,
    pub ring_pitch_diameter_mm: f64,
    pub ring_outer_diameter_mm: f64,
    pub orbit_radius_mm: f64,
    pub planet_tip_clearance_mm: f64,
    /// Exact Willis transmission ratio `omega_in / omega_out`.
    pub gear_ratio: f64,
    pub ratio_magnitude: f64,
    pub direction_reversed: bool,
    pub efficiency: f64,
    pub input_rpm: f64,
    pub output_rpm: f64,
    pub sun_rpm: f64,
    pub carrier_rpm: f64,
    pub ring_rpm: f64,
    /// Planet rotational speed relative to the carrier (bearing speed, RPM).
    pub planet_relative_rpm: f64,
    pub input_torque_nm: f64,
    pub output_torque_nm: f64,
    pub sun_torque_nm: f64,
    pub carrier_torque_nm: f64,
    pub ring_torque_nm: f64,
    pub input_power_w: f64,
    pub output_power_w: f64,
    pub load_sharing_factor: f64,
    pub tangential_load_per_planet_n: f64,
    pub sun_lewis_stress_mpa: f64,
    pub planet_lewis_stress_mpa: f64,
    pub min_bending_safety_factor: f64,
    pub ring_phase_deg: f64,
    pub planets: Vec<PlanetPlacementReport>,
    pub all_parts_watertight: bool,
    pub assembly_watertight: bool,
    pub collision_free: bool,
    pub intersecting_triangle_pairs: usize,
    pub assembly_volume_mm3: f64,
    pub assembly_euler: i64,
    pub assembly_triangle_count: usize,
}

/// Complete planetary gearbox synthesis deliverable (report + watertight 3D STL/STEP assembly).
#[derive(Debug, Clone)]
pub struct PlanetaryDriveResult {
    pub report: PlanetaryDriveReport,
    pub sun_mesh: Option<TriangleMesh>,
    pub planet_meshes: Vec<TriangleMesh>,
    pub ring_mesh: Option<TriangleMesh>,
    pub combined_mesh: Option<TriangleMesh>,
    pub assembly: Option<Assembly>,
}

/// Build a guaranteed-watertight genus-1 (`Euler = 0`) internal involute ring gear mesh
/// with `teeth` inward-pointing teeth (internal tooth centers at `k * 2*pi/Z`, spaces at `(k+0.5)*2*pi/Z`).
pub fn build_internal_ring_gear_mesh(
    module_mm: f64,
    teeth: u32,
    pressure_angle_deg: f64,
    face_width_mm: f64,
    outer_wall_thickness_mm: f64,
    backlash_mm: f64,
    flank_points: usize,
) -> CadResult<TriangleMesh> {
    validate_positive("module_mm", module_mm)?;
    validate_positive("face_width_mm", face_width_mm)?;
    validate_positive("outer_wall_thickness_mm", outer_wall_thickness_mm)?;
    validate_non_negative("backlash_mm", backlash_mm)?;
    if teeth < 18 {
        return Err(CadError::InvalidParameter {
            name: "ring_teeth".to_string(),
            reason: "internal ring gear requires at least 18 teeth".to_string(),
        });
    }

    let z = teeth as usize;
    let zf = teeth as f64;
    let pitch_angle = 2.0 * PI / zf;
    let half_slot = PI / zf;

    let alpha = pressure_angle_deg.to_radians();
    let r_p = 0.5 * module_mm * zf;
    let r_b = r_p * alpha.cos();
    let r_a = r_p - 1.0 * module_mm; // internal tip circle (innermost)
    let r_f = r_p + 1.25 * module_mm; // internal root circle (outermost of tooth space)
    let r_out = r_f + outer_wall_thickness_mm;

    // Half angular width of internal tooth SPACE at pitch circle (widened by backlash)
    let space_pitch_w = module_mm * PI * 0.5 + backlash_mm;
    let half_space_pitch = (space_pitch_w / (2.0 * r_p)).clamp(1e-4, half_slot * 0.92);
    let half_space_base = half_space_pitch + involute(alpha);

    let steps = flank_points.clamp(3, 12);
    let r_inv_start = r_a.max(r_b);

    // Sample flank of internal tooth space from r_inv_start (near inner tip) outward to r_f (root)
    let mut flank_samples: Vec<(f64, f64)> = Vec::with_capacity(steps + 1);
    for s in 0..=steps {
        let frac = (s as f64) / (steps as f64);
        let r = r_inv_start + (r_f - r_inv_start) * frac;
        let phi = (r_b / r).clamp(-1.0, 1.0).acos();
        let ang_from_space = (half_space_base - involute(phi)).clamp(1e-4, half_slot * 0.94);
        flank_samples.push((r, ang_from_space));
    }

    // Build monotonically increasing polar-angle inner contour (tooth k centered at k*pitch_angle,
    // space k centered at k*pitch_angle + half_slot)
    let mut inner_profile: Vec<Vec2> = Vec::with_capacity(z * (2 * steps + 6));
    let mut inner_angles: Vec<f64> = Vec::with_capacity(z * (2 * steps + 6));

    let push_polar = |r: f64, a: f64, prof: &mut Vec<Vec2>, angs: &mut Vec<f64>| {
        if let Some(&last_a) = angs.last() {
            if a <= last_a + 1e-8 {
                return;
            }
        }
        prof.push(Vec2(r * a.cos(), r * a.sin()));
        angs.push(a);
    };

    for k in 0..z {
        let tc = (k as f64) * pitch_angle;
        let sc = tc + half_slot;

        // 1. Mid-tip of internal tooth k at `tc`
        push_polar(r_a, tc, &mut inner_profile, &mut inner_angles);

        // 2. Leading flank into space `sc` (angle increases from tip to root!)
        if let Some(&(_, a_tip)) = flank_samples.first() {
            if r_a < r_b - 1e-6 {
                push_polar(r_a, sc - a_tip, &mut inner_profile, &mut inner_angles);
            }
        }
        for &(r, ang_s) in &flank_samples {
            push_polar(r, sc - ang_s, &mut inner_profile, &mut inner_angles);
        }

        // 3. Mid-root of internal space `sc`
        push_polar(r_f, sc, &mut inner_profile, &mut inner_angles);

        // 4. Trailing flank leaving space `sc` back inward to tooth `k + 1` tip
        for &(r, ang_s) in flank_samples.iter().rev() {
            push_polar(r, sc + ang_s, &mut inner_profile, &mut inner_angles);
        }
        if let Some(&(_, a_tip)) = flank_samples.first() {
            if r_a < r_b - 1e-6 {
                push_polar(r_a, sc + a_tip, &mut inner_profile, &mut inner_angles);
            }
        }
    }

    let n = inner_profile.len();
    if n < 12 {
        return Err(CadError::InvalidGeometry(
            "internal ring gear profile collapsed".to_string(),
        ));
    }

    // Angle-matched annular solid: 4 rings of n vertices
    // 0..n: outer bottom (z=0)
    // n..2n: outer top (z=h)
    // 2n..3n: inner bottom (z=0)
    // 3n..4n: inner top (z=h)
    let mut vertices = Vec::with_capacity(4 * n);
    for &a in &inner_angles {
        vertices.push(Vec3(r_out * a.cos(), r_out * a.sin(), 0.0));
    }
    for &a in &inner_angles {
        vertices.push(Vec3(r_out * a.cos(), r_out * a.sin(), face_width_mm));
    }
    for p in &inner_profile {
        vertices.push(Vec3(p.0, p.1, 0.0));
    }
    for p in &inner_profile {
        vertices.push(Vec3(p.0, p.1, face_width_mm));
    }

    let mut triangles = Vec::with_capacity(8 * n);
    for i in 0..n {
        let j = (i + 1) % n;
        let ob0 = i;
        let ob1 = j;
        let ot0 = n + i;
        let ot1 = n + j;
        let ib0 = 2 * n + i;
        let ib1 = 2 * n + j;
        let it0 = 3 * n + i;
        let it1 = 3 * n + j;

        // Bottom annular cap (outward -Z)
        triangles.push([ib0, ob1, ob0]);
        triangles.push([ib0, ib1, ob1]);
        // Top annular cap (outward +Z)
        triangles.push([it0, ot0, ot1]);
        triangles.push([it0, ot1, it1]);
        // Outer cylindrical wall (outward radial)
        triangles.push([ob0, ob1, ot1]);
        triangles.push([ob0, ot1, ot0]);
        // Inner toothed wall (inward radial toward Z axis)
        triangles.push([ib0, it1, ib1]);
        triangles.push([ib0, it0, it1]);
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

/// Synthesize a complete epicyclic planetary gearbox: exact Willis ratios for all 6 fixed-member
/// modes, strict coaxial/phasing/clearance verification, torque/power/speed decomposition,
/// Lewis bending stress with load-sharing factor, and watertight 3D STL/STEP assembly.
pub fn synthesize_planetary_drive(spec: &PlanetaryDriveSpec) -> CadResult<PlanetaryDriveResult> {
    validate_positive("module_mm", spec.module_mm)?;
    validate_positive("face_width_mm", spec.face_width_mm)?;
    validate_finite("pressure_angle_deg", spec.pressure_angle_deg)?;
    if !(14.5..=25.0).contains(&spec.pressure_angle_deg) {
        return Err(CadError::InvalidParameter {
            name: "pressure_angle_deg".to_string(),
            reason: "must be in [14.5, 25.0] degrees".to_string(),
        });
    }
    validate_non_negative("sun_bore_diameter_mm", spec.sun_bore_diameter_mm)?;
    validate_non_negative("planet_bore_diameter_mm", spec.planet_bore_diameter_mm)?;
    validate_non_negative("backlash_module_fraction", spec.backlash_module_fraction)?;
    if spec.backlash_module_fraction >= 0.35 {
        return Err(CadError::InvalidParameter {
            name: "backlash_module_fraction".to_string(),
            reason: "must be < 0.35".to_string(),
        });
    }
    validate_finite("input_rpm", spec.input_rpm)?;
    if spec.input_rpm.abs() <= 1e-12 {
        return Err(CadError::InvalidParameter {
            name: "input_rpm".to_string(),
            reason: "must be non-zero".to_string(),
        });
    }
    validate_positive("input_torque_nm", spec.input_torque_nm)?;
    validate_positive(
        "allowable_bending_stress_mpa",
        spec.allowable_bending_stress_mpa,
    )?;

    let eff = spec.efficiency.unwrap_or(0.97);
    if !eff.is_finite() || eff <= 0.0 || eff > 1.0 {
        return Err(CadError::InvalidParameter {
            name: "efficiency".to_string(),
            reason: "must be in (0.0, 1.0]".to_string(),
        });
    }

    let k_gamma = spec
        .load_sharing_factor
        .unwrap_or(if spec.planet_count > 3 { 1.10 } else { 1.0 });
    if !k_gamma.is_finite() || k_gamma < 1.0 {
        return Err(CadError::InvalidParameter {
            name: "load_sharing_factor".to_string(),
            reason: "must be finite and >= 1.0".to_string(),
        });
    }

    let constraints = check_planetary_constraints(
        spec.sun_teeth,
        spec.planet_teeth,
        spec.ring_teeth,
        spec.planet_count,
    )?;
    if spec.strict_assembly_constraints && !constraints.all_valid {
        let mut reasons = Vec::new();
        if !constraints.coaxial_ok {
            reasons.push(format!(
                "coaxial condition failed: Z_ring ({}) != Z_sun ({}) + 2*Z_planet ({})",
                spec.ring_teeth, spec.sun_teeth, spec.planet_teeth
            ));
        }
        if !constraints.phasing_ok {
            reasons.push(format!(
                "equal-spacing phasing failed: (Z_sun + Z_ring) % N_planets = ({} + {}) % {} = {} != 0",
                spec.sun_teeth, spec.ring_teeth, spec.planet_count, constraints.phasing_remainder
            ));
        }
        if !constraints.planet_clearance_ok {
            reasons.push(format!(
                "adjacent planet interference: tip clearance = {:.3} * m <= 0",
                constraints.planet_clearance_modules
            ));
        }
        return Err(CadError::InvalidGeometry(reasons.join("; ")));
    }

    let m = spec.module_mm;
    let zs = spec.sun_teeth as f64;
    let zp = spec.planet_teeth as f64;
    let zr = spec.ring_teeth as f64;
    let np = spec.planet_count as f64;

    let d_sun = m * zs;
    let d_planet = m * zp;
    let d_ring = m * zr;
    let orbit_radius = 0.5 * m * (zs + zp);
    let wall_t = spec.ring_wall_thickness_mm.unwrap_or(3.0 * m);
    validate_positive("ring_wall_thickness_mm", wall_t)?;
    let d_ring_outer = d_ring + 2.5 * m + 2.0 * wall_t;
    let planet_tip_clearance_mm = constraints.planet_clearance_modules * m;

    // Exact Willis equation: (omega_s - omega_c) / (omega_r - omega_c) = -Zr / Zs
    let (gear_ratio, sun_rpm, carrier_rpm, ring_rpm) = match spec.mode {
        PlanetaryDriveMode::RingFixedSunInput => {
            let ratio = 1.0 + zr / zs;
            let wc = spec.input_rpm / ratio;
            (ratio, spec.input_rpm, wc, 0.0)
        }
        PlanetaryDriveMode::RingFixedCarrierInput => {
            let ratio = zs / (zs + zr);
            let ws = spec.input_rpm / ratio;
            (ratio, ws, spec.input_rpm, 0.0)
        }
        PlanetaryDriveMode::CarrierFixedSunInput => {
            let ratio = -(zr / zs);
            let wr = spec.input_rpm / ratio;
            (ratio, spec.input_rpm, 0.0, wr)
        }
        PlanetaryDriveMode::CarrierFixedRingInput => {
            let ratio = -(zs / zr);
            let ws = spec.input_rpm / ratio;
            (ratio, ws, 0.0, spec.input_rpm)
        }
        PlanetaryDriveMode::SunFixedRingInput => {
            let ratio = 1.0 + zs / zr;
            let wc = spec.input_rpm / ratio;
            (ratio, 0.0, wc, spec.input_rpm)
        }
        PlanetaryDriveMode::SunFixedCarrierInput => {
            let ratio = zr / (zs + zr);
            let wr = spec.input_rpm / ratio;
            (ratio, 0.0, spec.input_rpm, wr)
        }
    };

    let output_rpm = spec.input_rpm / gear_ratio;
    // Relative planet bearing spin speed about its pin: omega_p_rel = -(Zs / Zp) * (omega_s - omega_c)
    let planet_relative_rpm = -(zs / zp) * (sun_rpm - carrier_rpm);

    let output_torque_nm = spec.input_torque_nm * gear_ratio * eff;
    let input_power_w = spec.input_torque_nm * (spec.input_rpm.abs() * 2.0 * PI / 60.0);
    let output_power_w = output_torque_nm.abs() * (output_rpm.abs() * 2.0 * PI / 60.0);

    // Static equilibrium of torques on ideal epicyclic stage: T_s + T_r + T_c = 0, T_r / T_s = Zr / Zs
    let sun_torque_nm = match spec.mode {
        PlanetaryDriveMode::RingFixedSunInput | PlanetaryDriveMode::CarrierFixedSunInput => {
            spec.input_torque_nm
        }
        PlanetaryDriveMode::RingFixedCarrierInput => output_torque_nm.abs(),
        PlanetaryDriveMode::CarrierFixedRingInput => output_torque_nm.abs(),
        PlanetaryDriveMode::SunFixedRingInput => spec.input_torque_nm * (zs / zr),
        PlanetaryDriveMode::SunFixedCarrierInput => spec.input_torque_nm * (zs / (zs + zr)),
    };
    let ring_torque_nm = sun_torque_nm * (zr / zs);
    let carrier_torque_nm = sun_torque_nm + ring_torque_nm;

    // Tangential force per planet mesh & Shigley Lewis bending stress
    let wt_per_planet = (2.0 * sun_torque_nm * 1_000.0 / (d_sun * np)) * k_gamma;
    let y_sun = lewis_form_factor(zs, spec.pressure_angle_deg)?;
    let y_planet = lewis_form_factor(zp, spec.pressure_angle_deg)?;
    let sun_lewis_stress_mpa = wt_per_planet / (spec.face_width_mm * m * y_sun);
    let planet_lewis_stress_mpa = wt_per_planet / (spec.face_width_mm * m * y_planet);
    let max_stress = sun_lewis_stress_mpa.max(planet_lewis_stress_mpa).max(1e-12);
    let min_bending_safety_factor = spec.allowable_bending_stress_mpa / max_stress;

    // Exact planet orbital positions & meshing phase angles
    let ring_phase_rad = if spec.planet_teeth % 2 == 1 {
        -PI / zr
    } else {
        0.0
    };

    let mut planet_reports = Vec::with_capacity(spec.planet_count as usize);
    for k in 0..spec.planet_count {
        let theta_k = 2.0 * PI * (k as f64) / np;
        let phi_k = theta_k * (1.0 + zs / zp) + PI - PI / zp;
        planet_reports.push(PlanetPlacementReport {
            index: k,
            orbit_angle_deg: theta_k.to_degrees(),
            center_xy_mm: [orbit_radius * theta_k.cos(), orbit_radius * theta_k.sin()],
            spin_phase_deg: phi_k.to_degrees().rem_euclid(360.0),
        });
    }

    // Optional watertight 3D assembly build
    let mut sun_mesh_opt = None;
    let mut planet_meshes = Vec::new();
    let mut ring_mesh_opt = None;
    let mut combined_mesh_opt = None;
    let mut assembly_opt = None;
    let mut all_parts_watertight = true;
    let mut assembly_watertight = true;
    let mut collision_free = true;
    let mut intersecting_pairs = 0usize;
    let mut assembly_volume = 0.0;
    let mut assembly_euler = 0i64;
    let mut assembly_tris = 0usize;

    if spec.build_3d_assembly {
        let backlash_mm = spec.backlash_module_fraction * m;
        let sun_spec = InvoluteGearSpec {
            module_mm: m,
            teeth: spec.sun_teeth,
            pressure_angle_deg: spec.pressure_angle_deg,
            face_width_mm: spec.face_width_mm,
            helix_angle_deg: 0.0,
            profile_shift: 0.0,
            bore_diameter_mm: spec.sun_bore_diameter_mm,
            backlash_mm,
            flank_points: 3,
        };
        let sun = sun_spec.build()?.mesh;

        let planet_spec = InvoluteGearSpec {
            module_mm: m,
            teeth: spec.planet_teeth,
            pressure_angle_deg: spec.pressure_angle_deg,
            face_width_mm: spec.face_width_mm,
            helix_angle_deg: 0.0,
            profile_shift: 0.0,
            bore_diameter_mm: spec.planet_bore_diameter_mm,
            backlash_mm,
            flank_points: 3,
        };
        let planet_base = planet_spec.build()?.mesh;

        let ring_raw = build_internal_ring_gear_mesh(
            m,
            spec.ring_teeth,
            spec.pressure_angle_deg,
            spec.face_width_mm,
            wall_t,
            backlash_mm,
            3,
        )?;
        let ring = if ring_phase_rad.abs() > 1e-12 {
            rotate_mesh(ring_raw, Vec3(0.0, 0.0, 1.0), ring_phase_rad.to_degrees())?
        } else {
            ring_raw
        };

        let mut placed_planets = Vec::with_capacity(planet_reports.len());
        for pr in &planet_reports {
            let rotated = rotate_mesh(planet_base.clone(), Vec3(0.0, 0.0, 1.0), pr.spin_phase_deg)?;
            let placed = translate_mesh(rotated, pr.center_xy_mm[0], pr.center_xy_mm[1], 0.0);
            placed_planets.push(placed);
        }

        // Verify watertightness & 0 collisions across sun, all planets, and internal ring
        let sun_m = analyze_mesh(&sun);
        let ring_m = analyze_mesh(&ring);
        if !sun_m.watertight || !ring_m.watertight {
            all_parts_watertight = false;
        }
        for pm in &placed_planets {
            if !analyze_mesh(pm).watertight {
                all_parts_watertight = false;
            }
            // Check sun-planet & planet-ring 3D collision
            intersecting_pairs += count_mesh_triangle_collisions(&sun, pm);
            intersecting_pairs += count_mesh_triangle_collisions(pm, &ring);
        }
        // Check planet-planet collisions
        for i in 0..placed_planets.len() {
            for j in (i + 1)..placed_planets.len() {
                if let (Some(pi), Some(pj)) = (placed_planets.get(i), placed_planets.get(j)) {
                    intersecting_pairs += count_mesh_triangle_collisions(pi, pj);
                }
            }
        }
        collision_free = intersecting_pairs == 0;

        let mut asm = Assembly::new(&spec.name);
        asm.add_part_with_meta(
            "sun_gear",
            sun.clone(),
            true,
            Transform3D::identity(),
            "Steel_4140".to_string(),
            7.85,
            1,
            Some("PLANETARY-SUN".to_string()),
        )?;
        for (idx, pm) in placed_planets.iter().enumerate() {
            asm.add_part_with_meta(
                format!("planet_gear_{idx}"),
                pm.clone(),
                false,
                Transform3D::identity(),
                "Steel_4140".to_string(),
                7.85,
                1,
                Some("PLANETARY-PLANET".to_string()),
            )?;
        }
        asm.add_part_with_meta(
            "ring_gear",
            ring.clone(),
            true,
            Transform3D::identity(),
            "Steel_4140".to_string(),
            7.85,
            1,
            Some("PLANETARY-RING".to_string()),
        )?;

        let mut all_parts = Vec::with_capacity(2 + placed_planets.len());
        all_parts.push(sun.clone());
        all_parts.extend(placed_planets.iter().cloned());
        all_parts.push(ring.clone());
        let combined = merge_meshes(&all_parts);
        let cm = analyze_mesh(&combined);
        assembly_watertight = cm.watertight;
        assembly_volume = cm.volume;
        assembly_euler = cm.euler_characteristic;
        assembly_tris = cm.triangle_count;

        sun_mesh_opt = Some(sun);
        planet_meshes = placed_planets;
        ring_mesh_opt = Some(ring);
        combined_mesh_opt = Some(combined);
        assembly_opt = Some(asm);
    }

    let report = PlanetaryDriveReport {
        name: spec.name.clone(),
        mode: spec.mode,
        constraints,
        module_mm: m,
        sun_pitch_diameter_mm: d_sun,
        planet_pitch_diameter_mm: d_planet,
        ring_pitch_diameter_mm: d_ring,
        ring_outer_diameter_mm: d_ring_outer,
        orbit_radius_mm: orbit_radius,
        planet_tip_clearance_mm,
        gear_ratio,
        ratio_magnitude: gear_ratio.abs(),
        direction_reversed: gear_ratio < 0.0,
        efficiency: eff,
        input_rpm: spec.input_rpm,
        output_rpm,
        sun_rpm,
        carrier_rpm,
        ring_rpm,
        planet_relative_rpm,
        input_torque_nm: spec.input_torque_nm,
        output_torque_nm,
        sun_torque_nm,
        carrier_torque_nm,
        ring_torque_nm,
        input_power_w,
        output_power_w,
        load_sharing_factor: k_gamma,
        tangential_load_per_planet_n: wt_per_planet,
        sun_lewis_stress_mpa,
        planet_lewis_stress_mpa,
        min_bending_safety_factor,
        ring_phase_deg: ring_phase_rad.to_degrees(),
        planets: planet_reports,
        all_parts_watertight,
        assembly_watertight,
        collision_free,
        intersecting_triangle_pairs: intersecting_pairs,
        assembly_volume_mm3: assembly_volume,
        assembly_euler,
        assembly_triangle_count: assembly_tris,
    };

    Ok(PlanetaryDriveResult {
        report,
        sun_mesh: sun_mesh_opt,
        planet_meshes,
        ring_mesh: ring_mesh_opt,
        combined_mesh: combined_mesh_opt,
        assembly: assembly_opt,
    })
}

// ============================================================================
// 2. V-Belt, Flat-Belt & Timing-Belt / Pulley Drive Synthesizer
// ============================================================================

/// Belt cross-section & engagement mechanics family.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum BeltKind {
    /// Classical / narrow wedge V-belt with groove included angle `groove_angle_deg` (`2*beta`, typically `34°..40°`).
    VBelt {
        /// Included sheave groove angle `2 * beta` in degrees (standard `38.0`).
        groove_angle_deg: f64,
        /// Belt-to-sheave coefficient of friction `mu` (typically `0.25..0.35`).
        friction_coeff: f64,
        /// Linear mass density `m'` in `kg/m` (for centrifugal tension `Fc = m' * v^2`).
        belt_mass_per_m_kg: f64,
        /// Maximum allowable tight-side tension `T_max` per belt (N).
        max_tension_n: f64,
        /// Top width of single V-belt (mm, e.g. `13.0` for A-section, `17.0` for B-section).
        belt_width_mm: f64,
        /// Radial thickness/height of V-belt (mm, e.g. `8.0` for A-section, `11.0` for B-section).
        belt_height_mm: f64,
    },
    /// Flat friction belt (`mu_eff = mu`, no wedge amplification).
    FlatBelt {
        friction_coeff: f64,
        belt_mass_per_m_kg: f64,
        max_tension_n: f64,
        belt_width_mm: f64,
        belt_thickness_mm: f64,
    },
    /// Positive-engagement synchronous toothed timing belt (zero slip, exact tooth pitch `p`).
    TimingBelt {
        /// Tooth pitch `p` (mm, e.g. `2.0` GT2, `5.0` HTD5M, `8.0` HTD8M).
        tooth_pitch_mm: f64,
        belt_mass_per_m_kg: f64,
        max_tension_n: f64,
        belt_width_mm: f64,
        belt_thickness_mm: f64,
        /// Minimum slack-side preload fraction of effective tension (default `0.15`).
        #[serde(default = "default_timing_slack_ratio")]
        slack_tension_ratio: f64,
    },
}

fn default_timing_slack_ratio() -> f64 {
    0.15
}

impl BeltKind {
    /// Standard ISO/RMA classical A-section V-belt (`13 x 8 mm`, `38°`, `mu = 0.30`).
    pub fn vbelt_a() -> Self {
        BeltKind::VBelt {
            groove_angle_deg: 38.0,
            friction_coeff: 0.30,
            belt_mass_per_m_kg: 0.115,
            max_tension_n: 550.0,
            belt_width_mm: 13.0,
            belt_height_mm: 8.0,
        }
    }

    /// Standard ISO/RMA classical B-section V-belt (`17 x 11 mm`, `38°`, `mu = 0.30`).
    pub fn vbelt_b() -> Self {
        BeltKind::VBelt {
            groove_angle_deg: 38.0,
            friction_coeff: 0.30,
            belt_mass_per_m_kg: 0.195,
            max_tension_n: 900.0,
            belt_width_mm: 17.0,
            belt_height_mm: 11.0,
        }
    }

    /// Standard HTD 5M synchronous timing belt (`5 mm` pitch, `15 mm` wide).
    pub fn timing_htd_5m(width_mm: f64) -> Self {
        BeltKind::TimingBelt {
            tooth_pitch_mm: 5.0,
            belt_mass_per_m_kg: 0.0048 * width_mm,
            max_tension_n: 42.0 * width_mm,
            belt_width_mm: width_mm,
            belt_thickness_mm: 3.8,
            slack_tension_ratio: 0.15,
        }
    }
}

/// Geometry constraint specifying either exact center distance `C` or standard belt pitch length `L`.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum BeltLengthSpec {
    /// Specify center-to-center shaft distance `C` (mm) and compute exact pitch length `L`.
    CenterDistance { center_distance_mm: f64 },
    /// Specify standard belt pitch length `L` (mm) and solve exact center distance `C` via Newton-Raphson.
    PitchLength { pitch_length_mm: f64 },
}

/// Complete belt & pulley drive synthesis specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BeltDriveSpec {
    pub name: String,
    pub belt: BeltKind,
    /// Driver pulley pitch diameter (mm). For `TimingBelt`, optional if `driver_teeth` is given.
    #[serde(default)]
    pub driver_pitch_diameter_mm: f64,
    /// Driven pulley pitch diameter (mm). For `TimingBelt`, optional if `driven_teeth` is given.
    #[serde(default)]
    pub driven_pitch_diameter_mm: f64,
    /// Driver sprocket tooth count (required or inferred for `TimingBelt`).
    #[serde(default)]
    pub driver_teeth: Option<u32>,
    /// Driven sprocket tooth count (required or inferred for `TimingBelt`).
    #[serde(default)]
    pub driven_teeth: Option<u32>,
    /// Exact center distance or exact pitch length constraint.
    pub geometry: BeltLengthSpec,
    /// Number of parallel belts (`>= 1`, default `1`).
    #[serde(default = "default_one_u32")]
    pub belt_count: u32,
    /// Driver shaft rotational speed (RPM, `> 0`).
    pub driver_rpm: f64,
    /// Transmitted mechanical power (W, `> 0`).
    pub transmitted_power_w: f64,
    /// Application service factor `K_s >= 1.0` (default `1.0`).
    #[serde(default = "default_service_factor")]
    pub service_factor: f64,
    /// Optional explicit static installation tension `F_i` per belt (N). If `None`, uses minimum non-slip tension.
    #[serde(default)]
    pub initial_tension_n: Option<f64>,
    #[serde(default)]
    pub driver_bore_diameter_mm: f64,
    #[serde(default)]
    pub driven_bore_diameter_mm: f64,
    /// Whether to generate watertight 3D pulleys + closed continuous belt loop assembly.
    #[serde(default = "default_true")]
    pub build_3d_assembly: bool,
}

/// Complete belt & pulley engineering report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BeltDriveReport {
    pub name: String,
    pub belt_kind_name: String,
    pub belt_count: u32,
    pub driver_pitch_diameter_mm: f64,
    pub driven_pitch_diameter_mm: f64,
    pub driver_teeth: Option<u32>,
    pub driven_teeth: Option<u32>,
    pub belt_teeth: Option<u32>,
    pub center_distance_mm: f64,
    /// Exact trigonometric belt pitch length `L_exact` (mm).
    pub pitch_length_mm: f64,
    /// Classical parabolic belt length approximation `L_approx` (mm) for reference.
    pub pitch_length_parabolic_approx_mm: f64,
    /// Single straight tangent span length `C * cos(alpha)` (mm).
    pub tangent_span_mm: f64,
    /// Belt span inclination half-angle `alpha = asin(|D2 - D1| / (2*C))` (degrees).
    pub span_angle_deg: f64,
    /// Wrap / contact angle on driver pulley (degrees).
    pub driver_wrap_angle_deg: f64,
    /// Wrap / contact angle on driven pulley (degrees).
    pub driven_wrap_angle_deg: f64,
    /// Governing minimum wrap angle `min(theta_1, theta_2)` (radians).
    pub min_wrap_angle_rad: f64,
    /// Speed ratio `D_driven / D_driver` (`omega_driver / omega_driven`).
    pub speed_ratio: f64,
    pub driver_rpm: f64,
    pub driven_rpm: f64,
    /// Belt pitch-line linear speed `v` (m/s).
    pub belt_speed_m_s: f64,
    /// Effective friction coefficient (`mu / sin(beta)` for V-belt, `mu` for flat belt, `0` for timing).
    pub effective_friction_coeff: f64,
    /// Capstan / Euler-Eytelwein tension ratio `exp(mu_eff * theta_min)` (`None` for timing belt).
    pub capstan_ratio: Option<f64>,
    /// Centrifugal belt tension `F_c = m' * v^2` per belt (N).
    pub centrifugal_tension_n: f64,
    /// Effective net driving tension `Delta_T = T1 - T2` per belt (N).
    pub effective_tension_per_belt_n: f64,
    /// Tight-side tension `T1` per belt (N).
    pub tight_side_tension_t1_n: f64,
    /// Slack-side tension `T2` per belt (N).
    pub slack_side_tension_t2_n: f64,
    /// Required static installation tension `F_i = (T1 + T2)/2 - F_c` per belt (N).
    pub static_initial_tension_n: f64,
    /// Resultant radial bearing load on each shaft from all belts (N).
    pub shaft_radial_load_n: f64,
    pub driver_torque_nm: f64,
    pub driven_torque_nm: f64,
    pub transmitted_power_w: f64,
    pub design_power_w: f64,
    /// Maximum rated transmissible power per belt at `T1 = T_max` (W).
    pub rated_power_per_belt_w: f64,
    /// Total rated power across `belt_count` parallel belts (W).
    pub total_rated_power_w: f64,
    /// Power safety factor `total_rated_power_w / design_power_w`.
    pub power_safety_factor: f64,
    /// Tight-side tension safety factor `T_max / T1`.
    pub tension_safety_factor: f64,
    /// Number of teeth simultaneously in mesh on the smaller sprocket (timing belts only).
    pub teeth_in_mesh_small: Option<u32>,
    /// True if timing belt has `>= 6` teeth in mesh (always `true` for friction belts).
    pub teeth_in_mesh_ok: bool,
    pub all_parts_watertight: bool,
    pub assembly_watertight: bool,
    pub assembly_volume_mm3: f64,
    pub assembly_euler: i64,
    pub assembly_triangle_count: usize,
}

/// Complete belt drive deliverable (report + watertight 3D pulleys & belt loop assembly).
#[derive(Debug, Clone)]
pub struct BeltDriveResult {
    pub report: BeltDriveReport,
    pub driver_pulley_mesh: Option<TriangleMesh>,
    pub driven_pulley_mesh: Option<TriangleMesh>,
    pub belt_meshes: Vec<TriangleMesh>,
    pub combined_mesh: Option<TriangleMesh>,
    pub assembly: Option<Assembly>,
}

/// Exact open-belt pitch length `L(D1, D2, C)` (mm) using exact tangent arcs & spans.
pub fn exact_open_belt_pitch_length(d1_mm: f64, d2_mm: f64, center_dist_mm: f64) -> CadResult<f64> {
    validate_positive("d1_mm", d1_mm)?;
    validate_positive("d2_mm", d2_mm)?;
    validate_positive("center_dist_mm", center_dist_mm)?;
    let min_c = 0.5 * (d1_mm + d2_mm);
    if center_dist_mm <= min_c + 1e-6 {
        return Err(CadError::InvalidParameter {
            name: "center_dist_mm".to_string(),
            reason: format!(
                "center distance ({center_dist_mm:.3} mm) must exceed (D1 + D2)/2 ({min_c:.3} mm)"
            ),
        });
    }
    let diff = (d2_mm - d1_mm).abs();
    let sin_alpha = (diff / (2.0 * center_dist_mm)).clamp(0.0, 1.0 - 1e-12);
    let alpha = sin_alpha.asin();
    let cos_alpha = (1.0 - sin_alpha * sin_alpha).max(0.0).sqrt();
    Ok(2.0 * center_dist_mm * cos_alpha + 0.5 * PI * (d1_mm + d2_mm) + diff * alpha)
}

/// Solve exact open-belt center distance `C` (mm) from exact pitch length `L` via Newton-Raphson
/// (`dL/dC = 2 * cos(alpha)` exact!).
pub fn solve_open_belt_center_distance(
    d1_mm: f64,
    d2_mm: f64,
    pitch_length_mm: f64,
) -> CadResult<f64> {
    validate_positive("d1_mm", d1_mm)?;
    validate_positive("d2_mm", d2_mm)?;
    validate_positive("pitch_length_mm", pitch_length_mm)?;

    let min_c = 0.5 * (d1_mm + d2_mm) + 1e-4;
    let l_min = exact_open_belt_pitch_length(d1_mm, d2_mm, min_c)?;
    if pitch_length_mm <= l_min + 1e-6 {
        return Err(CadError::InvalidParameter {
            name: "pitch_length_mm".to_string(),
            reason: format!(
                "pitch length ({pitch_length_mm:.3} mm) is too short for pulleys D1={d1_mm}, D2={d2_mm} (min > {l_min:.3} mm)"
            ),
        });
    }

    let diff = (d2_mm - d1_mm).abs();
    // Shigley quadratic initial guess
    let b = 4.0 * pitch_length_mm - 2.0 * PI * (d1_mm + d2_mm);
    let disc = (b * b - 32.0 * diff * diff).max(0.0);
    let mut c = ((b + disc.sqrt()) / 16.0).max(min_c * 1.01);

    for _ in 0..40 {
        let sin_a = (diff / (2.0 * c)).clamp(0.0, 1.0 - 1e-12);
        let alpha = sin_a.asin();
        let cos_a = (1.0 - sin_a * sin_a).max(1e-12).sqrt();
        let f = 2.0 * c * cos_a + 0.5 * PI * (d1_mm + d2_mm) + diff * alpha - pitch_length_mm;
        if f.abs() < 1e-12 {
            break;
        }
        let df_dc = 2.0 * cos_a;
        let next_c = c - f / df_dc;
        c = if next_c > min_c {
            next_c
        } else {
            0.5 * (c + min_c)
        };
    }

    let check_l = exact_open_belt_pitch_length(d1_mm, d2_mm, c)?;
    if (check_l - pitch_length_mm).abs() > 1e-7 {
        return Err(CadError::InvalidGeometry(format!(
            "center distance Newton solver did not converge: residual {:.3e} mm",
            (check_l - pitch_length_mm).abs()
        )));
    }
    Ok(c)
}

/// Build a guaranteed-watertight revolved grooved/flanged pulley mesh centered on Z.
fn build_revolved_pulley_mesh(
    profile_rz: &[(f64, f64)],
    closed_bored_loop: bool,
    segments: usize,
) -> CadResult<TriangleMesh> {
    let seg = segments.max(16);
    let m = profile_rz.len();
    if m < 3 {
        return Err(CadError::InvalidProfile(
            "pulley revolve profile requires >= 3 vertices".to_string(),
        ));
    }

    let mut vertices = Vec::new();
    let mut triangles = Vec::new();

    if closed_bored_loop {
        // Closed (r, z) polygon with all r > 0 revolved around Z -> genus-1 torus (Euler = 0).
        // Verify signed 2D area in (r, z) plane so normals point strictly outward!
        let mut area2 = 0.0;
        for i in 0..m {
            if let (Some(&(r0, z0)), Some(&(r1, z1))) =
                (profile_rz.get(i), profile_rz.get((i + 1) % m))
            {
                area2 += r0 * z1 - r1 * z0;
            }
        }
        let prof: Vec<(f64, f64)> = if area2 < 0.0 {
            profile_rz.iter().rev().copied().collect()
        } else {
            profile_rz.to_vec()
        };

        for s in 0..seg {
            let a = 2.0 * PI * (s as f64) / (seg as f64);
            let (sa, ca) = a.sin_cos();
            for &(r, z) in &prof {
                vertices.push(Vec3(r * ca, r * sa, z));
            }
        }
        for s in 0..seg {
            let s_next = (s + 1) % seg;
            for i in 0..m {
                let i_next = (i + 1) % m;
                let a0 = s * m + i;
                let a1 = s_next * m + i;
                let b1 = s_next * m + i_next;
                let b0 = s * m + i_next;
                // With CCW (r, z) profile, tangent along +i is (dr, 0, dz), along +s is (0, r, 0).
                // Outward normal is (+dz, 0, -dr) = (+s) x (+i) => triangle [a0, a1, b1], [a0, b1, b0]
                triangles.push([a0, a1, b1]);
                triangles.push([a0, b1, b0]);
            }
        }
    } else {
        // Solid pulley (no bore): profile runs from bottom center z_bot up outer rim to top center z_top (Euler = 2)
        let z_bot = profile_rz.first().map(|p| p.1).unwrap_or(-5.0);
        let z_top = profile_rz.last().map(|p| p.1).unwrap_or(5.0);
        vertices.push(Vec3(0.0, 0.0, z_bot)); // idx 0
        vertices.push(Vec3(0.0, 0.0, z_top)); // idx 1

        for s in 0..seg {
            let a = 2.0 * PI * (s as f64) / (seg as f64);
            let (sa, ca) = a.sin_cos();
            for &(r, z) in profile_rz {
                vertices.push(Vec3(r * ca, r * sa, z));
            }
        }
        let v_idx = |s: usize, i: usize| 2 + (s % seg) * m + i;

        // Bottom cap (outward -Z)
        for s in 0..seg {
            triangles.push([0, v_idx(s + 1, 0), v_idx(s, 0)]);
        }
        // Top cap (outward +Z)
        for s in 0..seg {
            triangles.push([1, v_idx(s, m - 1), v_idx(s + 1, m - 1)]);
        }
        // Outer revolved profile strips
        for s in 0..seg {
            for i in 0..(m - 1) {
                let a0 = v_idx(s, i);
                let a1 = v_idx(s + 1, i);
                let b1 = v_idx(s + 1, i + 1);
                let b0 = v_idx(s, i + 1);
                triangles.push([a0, a1, b1]);
                triangles.push([a0, b1, b0]);
            }
        }
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

/// Build a pulley mesh for a V-belt, flat belt, or timing belt drive.
fn build_pulley_mesh(
    belt: &BeltKind,
    pitch_diam_mm: f64,
    bore_diam_mm: f64,
    belt_count: u32,
    teeth_opt: Option<u32>,
) -> CadResult<(TriangleMesh, Vec<f64>)> {
    let r_p = 0.5 * pitch_diam_mm;
    let r_bore = 0.5 * bore_diam_mm;
    let nb = belt_count as usize;

    match *belt {
        BeltKind::VBelt {
            groove_angle_deg,
            belt_width_mm,
            belt_height_mm,
            ..
        } => {
            let groove_pitch = belt_width_mm * 1.25;
            let flange_w = (belt_width_mm * 0.25).max(2.0);
            let total_w = (nb as f64) * groove_pitch + 2.0 * flange_w;
            let z0 = -0.5 * total_w;

            let r_outer = r_p + 0.45 * belt_height_mm;
            let r_root = (r_p - 0.80 * belt_height_mm).max(r_bore + 2.0);
            let half_beta = (0.5 * groove_angle_deg).to_radians();
            let depth = (r_outer - r_root).max(0.5);
            let groove_half_top = (0.54 * belt_width_mm).min(0.47 * groove_pitch);
            let groove_half_bot =
                (groove_half_top - depth * half_beta.tan()).max(0.16 * belt_width_mm);

            let mut belt_z_centers = Vec::with_capacity(nb);
            let mut outer_rz = Vec::new();
            outer_rz.push((r_outer, z0));
            for b in 0..nb {
                let zc = z0 + flange_w + ((b as f64) + 0.5) * groove_pitch;
                belt_z_centers.push(zc);
                outer_rz.push((r_outer, zc - groove_half_top));
                outer_rz.push((r_root, zc - groove_half_bot));
                outer_rz.push((r_root, zc + groove_half_bot));
                outer_rz.push((r_outer, zc + groove_half_top));
            }
            outer_rz.push((r_outer, -z0));

            let mesh = if r_bore > 1e-6 {
                if r_bore >= r_root - 0.5 {
                    return Err(CadError::InvalidParameter {
                        name: "bore_diameter_mm".to_string(),
                        reason: format!(
                            "pulley bore radius ({r_bore:.2}) too large for groove root radius ({r_root:.2})"
                        ),
                    });
                }
                let mut closed = outer_rz;
                closed.push((r_bore, -z0));
                closed.push((r_bore, z0));
                build_revolved_pulley_mesh(&closed, true, 48)?
            } else {
                build_revolved_pulley_mesh(&outer_rz, false, 48)?
            };
            Ok((mesh, belt_z_centers))
        }
        BeltKind::FlatBelt {
            belt_width_mm,
            belt_thickness_mm,
            ..
        } => {
            let slot_w = belt_width_mm * 1.15;
            let flange_w = (belt_width_mm * 0.15).max(2.0);
            let total_w = (nb as f64) * slot_w + 2.0 * flange_w;
            let z0 = -0.5 * total_w;
            let r_rim = (r_p - 0.55 * belt_thickness_mm).max(r_bore + 2.0);
            let r_flange = r_rim + (belt_thickness_mm * 1.35).max(2.0);

            let mut belt_z_centers = Vec::with_capacity(nb);
            for b in 0..nb {
                belt_z_centers.push(z0 + flange_w + ((b as f64) + 0.5) * slot_w);
            }

            let outer_rz = vec![
                (r_flange, z0),
                (r_flange, z0 + flange_w),
                (r_rim, z0 + flange_w),
                (r_rim, -z0 - flange_w),
                (r_flange, -z0 - flange_w),
                (r_flange, -z0),
            ];
            let mesh = if r_bore > 1e-6 {
                if r_bore >= r_rim - 0.5 {
                    return Err(CadError::InvalidParameter {
                        name: "bore_diameter_mm".to_string(),
                        reason: format!(
                            "pulley bore radius ({r_bore:.2}) too large for rim radius ({r_rim:.2})"
                        ),
                    });
                }
                let mut closed = outer_rz;
                closed.push((r_bore, -z0));
                closed.push((r_bore, z0));
                build_revolved_pulley_mesh(&closed, true, 48)?
            } else {
                build_revolved_pulley_mesh(&outer_rz, false, 48)?
            };
            Ok((mesh, belt_z_centers))
        }
        BeltKind::TimingBelt {
            tooth_pitch_mm,
            belt_width_mm,
            belt_thickness_mm,
            ..
        } => {
            let z_teeth =
                teeth_opt.unwrap_or(((PI * pitch_diam_mm / tooth_pitch_mm).round() as u32).max(10));
            let face_w = (nb as f64) * (belt_width_mm * 1.15) + 4.0;
            let z0 = -0.5 * face_w;
            let mut belt_z_centers = Vec::with_capacity(nb);
            for b in 0..nb {
                belt_z_centers.push(z0 + 2.0 + ((b as f64) + 0.5) * belt_width_mm * 1.15);
            }

            // Extruded toothed timing sprocket using watertight polar ring solid
            let r_outer = (r_p - 0.58 * belt_thickness_mm).max(r_bore + 2.0);
            let r_root = (r_outer - 0.32 * tooth_pitch_mm).max(r_bore + 1.0);
            if r_bore > 1e-6 && r_bore >= r_root - 0.5 {
                return Err(CadError::InvalidParameter {
                    name: "bore_diameter_mm".to_string(),
                    reason: format!(
                        "timing pulley bore radius ({r_bore:.2}) too large for tooth root radius ({r_root:.2})"
                    ),
                });
            }

            let z_cnt = z_teeth as usize;
            let pa = 2.0 * PI / (z_teeth as f64);
            let mut profile = Vec::with_capacity(z_cnt * 4);
            let mut angles = Vec::with_capacity(z_cnt * 4);
            for k in 0..z_cnt {
                let base_a = (k as f64) * pa;
                for &(frac, r) in &[
                    (0.15, r_outer),
                    (0.35, r_root),
                    (0.65, r_root),
                    (0.85, r_outer),
                ] {
                    let a = base_a + frac * pa;
                    profile.push(Vec2(r * a.cos(), r * a.sin()));
                    angles.push(a);
                }
            }

            let n = profile.len();
            let mut vertices = Vec::new();
            let mut triangles = Vec::new();
            if r_bore <= 1e-6 {
                vertices.push(Vec3(0.0, 0.0, z0));
                vertices.push(Vec3(0.0, 0.0, -z0));
                for p in &profile {
                    vertices.push(Vec3(p.0, p.1, z0));
                }
                for p in &profile {
                    vertices.push(Vec3(p.0, p.1, -z0));
                }
                for i in 0..n {
                    let j = (i + 1) % n;
                    let b0 = 2 + i;
                    let b1 = 2 + j;
                    let t0 = 2 + n + i;
                    let t1 = 2 + n + j;
                    triangles.push([0, b1, b0]);
                    triangles.push([1, t0, t1]);
                    triangles.push([b0, b1, t1]);
                    triangles.push([b0, t1, t0]);
                }
            } else {
                for p in &profile {
                    vertices.push(Vec3(p.0, p.1, z0));
                }
                for p in &profile {
                    vertices.push(Vec3(p.0, p.1, -z0));
                }
                for &a in &angles {
                    vertices.push(Vec3(r_bore * a.cos(), r_bore * a.sin(), z0));
                }
                for &a in &angles {
                    vertices.push(Vec3(r_bore * a.cos(), r_bore * a.sin(), -z0));
                }
                for i in 0..n {
                    let j = (i + 1) % n;
                    let ob0 = i;
                    let ob1 = j;
                    let ot0 = n + i;
                    let ot1 = n + j;
                    let ib0 = 2 * n + i;
                    let ib1 = 2 * n + j;
                    let it0 = 3 * n + i;
                    let it1 = 3 * n + j;
                    triangles.push([ib0, ob1, ob0]);
                    triangles.push([ib0, ib1, ob1]);
                    triangles.push([it0, ot0, ot1]);
                    triangles.push([it0, ot1, it1]);
                    triangles.push([ob0, ob1, ot1]);
                    triangles.push([ob0, ot1, ot0]);
                    triangles.push([ib0, it1, ib1]);
                    triangles.push([ib0, it0, it1]);
                }
            }

            Ok((
                TriangleMesh {
                    vertices,
                    triangles,
                },
                belt_z_centers,
            ))
        }
    }
}

/// Build a guaranteed-watertight closed 3D belt loop (`Euler = 0`) wrapping cleanly along
/// the exact tangent arcs & straight spans of driver (at `(0, 0)`) and driven (at `(C, 0)`).
fn build_belt_loop_mesh(
    belt: &BeltKind,
    d1_mm: f64,
    d2_mm: f64,
    center_dist_mm: f64,
    z_center_mm: f64,
) -> CadResult<TriangleMesh> {
    let r1 = 0.5 * d1_mm;
    let r2 = 0.5 * d2_mm;
    let sin_a = ((r2 - r1) / center_dist_mm).clamp(-0.999, 0.999);
    let alpha = sin_a.asin();

    // Exact CCW loop around driver (left) and driven (right):
    // 1. Driver arc from (pi/2 + alpha) to (3*pi/2 - alpha)
    // 2. Lower span to driven lower tangent at (-pi/2 - alpha)
    // 3. Driven arc from (-pi/2 - alpha) to (pi/2 + alpha)
    // 4. Upper span back to driver upper tangent
    let a1_start = 0.5 * PI + alpha;
    let a1_end = 1.5 * PI - alpha;
    let a2_start = -0.5 * PI - alpha;
    let a2_end = 0.5 * PI + alpha;

    let mut path_pts: Vec<(Vec2, Vec2)> = Vec::new(); // (centerline_xy, outward_unit_normal_xy)
    let arc_steps = 36usize;
    let span_steps = 8usize;

    // 1. Driver wrap arc
    for i in 0..=arc_steps {
        let frac = (i as f64) / (arc_steps as f64);
        let a = a1_start + frac * (a1_end - a1_start);
        let n = Vec2(a.cos(), a.sin());
        path_pts.push((Vec2(r1 * n.0, r1 * n.1), n));
    }

    // 2. Lower tangent span (skip endpoints already added)
    let n_bot = Vec2(a2_start.cos(), a2_start.sin());
    let p1_bot = Vec2(r1 * n_bot.0, r1 * n_bot.1);
    let p2_bot = Vec2(center_dist_mm + r2 * n_bot.0, r2 * n_bot.1);
    for i in 1..span_steps {
        let t = (i as f64) / (span_steps as f64);
        let p = Vec2(
            p1_bot.0 + t * (p2_bot.0 - p1_bot.0),
            p1_bot.1 + t * (p2_bot.1 - p1_bot.1),
        );
        path_pts.push((p, n_bot));
    }

    // 3. Driven wrap arc
    for i in 0..=arc_steps {
        let frac = (i as f64) / (arc_steps as f64);
        let a = a2_start + frac * (a2_end - a2_start);
        let n = Vec2(a.cos(), a.sin());
        path_pts.push((Vec2(center_dist_mm + r2 * n.0, r2 * n.1), n));
    }

    // 4. Upper tangent span (skip endpoints already added)
    let n_top = Vec2(a1_start.cos(), a1_start.sin());
    let p2_top = Vec2(center_dist_mm + r2 * n_top.0, r2 * n_top.1);
    let p1_top = Vec2(r1 * n_top.0, r1 * n_top.1);
    for i in 1..span_steps {
        let t = (i as f64) / (span_steps as f64);
        let p = Vec2(
            p2_top.0 + t * (p1_top.0 - p2_top.0),
            p2_top.1 + t * (p1_top.1 - p2_top.1),
        );
        path_pts.push((p, n_top));
    }

    // Belt cross-section offsets (dr along outward normal, dz along Z) in CCW order when viewed along path tangent
    let section: [(f64, f64); 4] = match *belt {
        BeltKind::VBelt {
            groove_angle_deg,
            belt_width_mm,
            belt_height_mm,
            ..
        } => {
            let half_beta = (0.5 * groove_angle_deg).to_radians();
            let w_top = 0.46 * belt_width_mm;
            let h_out = 0.32 * belt_height_mm;
            let h_in = -0.55 * belt_height_mm;
            let w_bot = (w_top - (h_out - h_in) * half_beta.tan()).max(0.28 * w_top);
            // Ordered so (+tangent) x (+section_edge) points strictly outward!
            // Tangent is CCW in XY; (outward_n) x (+Z) = +tangent => (+tangent) x (outward_n) = -Z
            // Let's verify: for point on +X moving +Y (tangent = +Y, n = +X, z = +Z):
            // Cross-section in (n, z) plane:
            //   v0 = (h_out, -w_top), v1 = (h_out, +w_top), v2 = (h_in, +w_bot), v3 = (h_in, -w_bot)
            // Edge v0->v1 is (0, 0, +2*w_top); (+tangent = +Y) x (+Z) = +X = outward!
            // Edge v1->v2 goes toward -n => (+Y) x (-X) = +Z = outward top!
            [
                (h_out, -w_top),
                (h_out, w_top),
                (h_in, w_bot),
                (h_in, -w_bot),
            ]
        }
        BeltKind::FlatBelt {
            belt_width_mm,
            belt_thickness_mm,
            ..
        }
        | BeltKind::TimingBelt {
            belt_width_mm,
            belt_thickness_mm,
            ..
        } => {
            let hw = 0.5 * belt_width_mm;
            let hh = 0.5 * belt_thickness_mm;
            [(hh, -hw), (hh, hw), (-hh, hw), (-hh, -hw)]
        }
    };

    let m = path_pts.len();
    let k = section.len();
    let mut vertices = Vec::with_capacity(m * k);
    for &(c, n) in &path_pts {
        for &(dr, dz) in &section {
            vertices.push(Vec3(c.0 + dr * n.0, c.1 + dr * n.1, z_center_mm + dz));
        }
    }

    let mut triangles = Vec::with_capacity(2 * m * k);
    for i in 0..m {
        let i_next = (i + 1) % m;
        for j in 0..k {
            let j_next = (j + 1) % k;
            let a0 = i * k + j;
            let a1 = i_next * k + j;
            let b1 = i_next * k + j_next;
            let b0 = i * k + j_next;
            triangles.push([a0, a1, b1]);
            triangles.push([a0, b1, b0]);
        }
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

/// Synthesize a complete V-belt, flat-belt, or synchronous timing-belt power-transmission drive:
/// exact center distance / pitch length, wrap angles, centrifugal tension `Fc`, tight/slack side
/// tensions `(T1, T2)`, Euler-Eytelwein power rating, shaft radial load, and watertight 3D STL/STEP assembly.
pub fn synthesize_belt_drive(spec: &BeltDriveSpec) -> CadResult<BeltDriveResult> {
    if spec.belt_count == 0 || spec.belt_count > MAX_BELT_COUNT {
        return Err(CadError::InvalidParameter {
            name: "belt_count".to_string(),
            reason: format!("must be in 1..={MAX_BELT_COUNT}, got {}", spec.belt_count),
        });
    }
    validate_positive("driver_rpm", spec.driver_rpm)?;
    validate_positive("transmitted_power_w", spec.transmitted_power_w)?;
    validate_positive("service_factor", spec.service_factor)?;
    if spec.service_factor < 1.0 {
        return Err(CadError::InvalidParameter {
            name: "service_factor".to_string(),
            reason: "must be >= 1.0".to_string(),
        });
    }
    validate_non_negative("driver_bore_diameter_mm", spec.driver_bore_diameter_mm)?;
    validate_non_negative("driven_bore_diameter_mm", spec.driven_bore_diameter_mm)?;
    if let Some(fi) = spec.initial_tension_n {
        validate_positive("initial_tension_n", fi)?;
    }

    // Validate belt material/geometry parameters and resolve pitch diameters
    let (
        belt_kind_name,
        d1,
        d2,
        z1_opt,
        z2_opt,
        belt_mass_per_m,
        max_tension_n,
        mu_eff,
        is_timing,
        timing_slack_ratio,
        tooth_pitch_opt,
    ) = match spec.belt {
        BeltKind::VBelt {
            groove_angle_deg,
            friction_coeff,
            belt_mass_per_m_kg,
            max_tension_n,
            belt_width_mm,
            belt_height_mm,
        } => {
            validate_positive("groove_angle_deg", groove_angle_deg)?;
            if !(20.0..=60.0).contains(&groove_angle_deg) {
                return Err(CadError::InvalidParameter {
                    name: "groove_angle_deg".to_string(),
                    reason: "V-belt groove included angle must be in [20, 60] degrees".to_string(),
                });
            }
            validate_positive("friction_coeff", friction_coeff)?;
            validate_non_negative("belt_mass_per_m_kg", belt_mass_per_m_kg)?;
            validate_positive("max_tension_n", max_tension_n)?;
            validate_positive("belt_width_mm", belt_width_mm)?;
            validate_positive("belt_height_mm", belt_height_mm)?;
            validate_positive("driver_pitch_diameter_mm", spec.driver_pitch_diameter_mm)?;
            validate_positive("driven_pitch_diameter_mm", spec.driven_pitch_diameter_mm)?;
            let half_beta = (0.5 * groove_angle_deg).to_radians();
            let mu_eff = friction_coeff / half_beta.sin();
            (
                "v_belt".to_string(),
                spec.driver_pitch_diameter_mm,
                spec.driven_pitch_diameter_mm,
                None,
                None,
                belt_mass_per_m_kg,
                max_tension_n,
                mu_eff,
                false,
                0.0,
                None,
            )
        }
        BeltKind::FlatBelt {
            friction_coeff,
            belt_mass_per_m_kg,
            max_tension_n,
            belt_width_mm,
            belt_thickness_mm,
        } => {
            validate_positive("friction_coeff", friction_coeff)?;
            validate_non_negative("belt_mass_per_m_kg", belt_mass_per_m_kg)?;
            validate_positive("max_tension_n", max_tension_n)?;
            validate_positive("belt_width_mm", belt_width_mm)?;
            validate_positive("belt_thickness_mm", belt_thickness_mm)?;
            validate_positive("driver_pitch_diameter_mm", spec.driver_pitch_diameter_mm)?;
            validate_positive("driven_pitch_diameter_mm", spec.driven_pitch_diameter_mm)?;
            (
                "flat_belt".to_string(),
                spec.driver_pitch_diameter_mm,
                spec.driven_pitch_diameter_mm,
                None,
                None,
                belt_mass_per_m_kg,
                max_tension_n,
                friction_coeff,
                false,
                0.0,
                None,
            )
        }
        BeltKind::TimingBelt {
            tooth_pitch_mm,
            belt_mass_per_m_kg,
            max_tension_n,
            belt_width_mm,
            belt_thickness_mm,
            slack_tension_ratio,
        } => {
            validate_positive("tooth_pitch_mm", tooth_pitch_mm)?;
            validate_non_negative("belt_mass_per_m_kg", belt_mass_per_m_kg)?;
            validate_positive("max_tension_n", max_tension_n)?;
            validate_positive("belt_width_mm", belt_width_mm)?;
            validate_positive("belt_thickness_mm", belt_thickness_mm)?;
            validate_non_negative("slack_tension_ratio", slack_tension_ratio)?;
            let (z1, d1_res) = match spec.driver_teeth {
                Some(z) => {
                    if z < 10 {
                        return Err(CadError::InvalidParameter {
                            name: "driver_teeth".to_string(),
                            reason: "timing sprocket requires >= 10 teeth".to_string(),
                        });
                    }
                    (z, (z as f64) * tooth_pitch_mm / PI)
                }
                None => {
                    validate_positive("driver_pitch_diameter_mm", spec.driver_pitch_diameter_mm)?;
                    let z = (PI * spec.driver_pitch_diameter_mm / tooth_pitch_mm).round() as u32;
                    if z < 10 {
                        return Err(CadError::InvalidParameter {
                            name: "driver_pitch_diameter_mm".to_string(),
                            reason: "implies < 10 timing teeth".to_string(),
                        });
                    }
                    (z, (z as f64) * tooth_pitch_mm / PI)
                }
            };
            let (z2, d2_res) = match spec.driven_teeth {
                Some(z) => {
                    if z < 10 {
                        return Err(CadError::InvalidParameter {
                            name: "driven_teeth".to_string(),
                            reason: "timing sprocket requires >= 10 teeth".to_string(),
                        });
                    }
                    (z, (z as f64) * tooth_pitch_mm / PI)
                }
                None => {
                    validate_positive("driven_pitch_diameter_mm", spec.driven_pitch_diameter_mm)?;
                    let z = (PI * spec.driven_pitch_diameter_mm / tooth_pitch_mm).round() as u32;
                    if z < 10 {
                        return Err(CadError::InvalidParameter {
                            name: "driven_pitch_diameter_mm".to_string(),
                            reason: "implies < 10 timing teeth".to_string(),
                        });
                    }
                    (z, (z as f64) * tooth_pitch_mm / PI)
                }
            };
            (
                "timing_belt".to_string(),
                d1_res,
                d2_res,
                Some(z1),
                Some(z2),
                belt_mass_per_m_kg,
                max_tension_n,
                0.0,
                true,
                slack_tension_ratio,
                Some(tooth_pitch_mm),
            )
        }
    };

    // Exact center distance C and pitch length L
    let (center_dist, pitch_length) = match spec.geometry {
        BeltLengthSpec::CenterDistance { center_distance_mm } => {
            let l = exact_open_belt_pitch_length(d1, d2, center_distance_mm)?;
            (center_distance_mm, l)
        }
        BeltLengthSpec::PitchLength { pitch_length_mm } => {
            let c = solve_open_belt_center_distance(d1, d2, pitch_length_mm)?;
            (c, pitch_length_mm)
        }
    };

    let diff = (d2 - d1).abs();
    let pitch_length_parabolic_approx_mm =
        2.0 * center_dist + 0.5 * PI * (d1 + d2) + (diff * diff) / (4.0 * center_dist);
    let sin_alpha = (diff / (2.0 * center_dist)).clamp(0.0, 1.0 - 1e-12);
    let alpha = sin_alpha.asin();
    let cos_alpha = (1.0 - sin_alpha * sin_alpha).max(0.0).sqrt();
    let tangent_span_mm = center_dist * cos_alpha;

    let theta_small = PI - 2.0 * alpha;
    let theta_large = PI + 2.0 * alpha;
    let (theta1, theta2) = if d1 <= d2 {
        (theta_small, theta_large)
    } else {
        (theta_large, theta_small)
    };
    let min_wrap_rad = theta_small;

    let speed_ratio = d2 / d1;
    let driven_rpm = spec.driver_rpm / speed_ratio;
    let omega1 = spec.driver_rpm * 2.0 * PI / 60.0;
    let omega2 = driven_rpm * 2.0 * PI / 60.0;
    let belt_speed_m_s = PI * d1 * spec.driver_rpm / 60_000.0;
    if belt_speed_m_s <= 1e-12 {
        return Err(CadError::InvalidParameter {
            name: "driver_rpm".to_string(),
            reason: "belt linear speed must be > 0".to_string(),
        });
    }

    let centrifugal_tension_n = belt_mass_per_m * belt_speed_m_s * belt_speed_m_s;
    if centrifugal_tension_n >= max_tension_n - 1e-6 {
        return Err(CadError::InvalidParameter {
            name: "driver_rpm".to_string(),
            reason: format!(
                "belt overspeed: centrifugal tension Fc ({centrifugal_tension_n:.2} N) >= max_tension_n ({max_tension_n:.2} N)"
            ),
        });
    }

    let nb = spec.belt_count as f64;
    let design_power_w = spec.transmitted_power_w * spec.service_factor;
    let total_delta_t = spec.transmitted_power_w / belt_speed_m_s;
    let delta_t_per_belt = total_delta_t / nb;
    let driver_torque_nm = spec.transmitted_power_w / omega1;
    let driven_torque_nm = spec.transmitted_power_w / omega2;

    let (capstan_ratio, t1, t2, rated_power_per_belt_w) = if is_timing {
        let t2_min = centrifugal_tension_n + timing_slack_ratio * delta_t_per_belt;
        let (t1_op, t2_op) = if let Some(fi) = spec.initial_tension_n {
            let t2_c =
                (fi + centrifugal_tension_n - 0.5 * delta_t_per_belt).max(centrifugal_tension_n);
            (t2_c + delta_t_per_belt, t2_c)
        } else {
            (t2_min + delta_t_per_belt, t2_min)
        };
        let delta_t_max = (max_tension_n - centrifugal_tension_n) / (1.0 + timing_slack_ratio);
        let p_rated_1 = delta_t_max * belt_speed_m_s;
        (None, t1_op, t2_op, p_rated_1)
    } else {
        let exp_arg = (mu_eff * min_wrap_rad).min(60.0);
        let k_belt = exp_arg.exp();
        if k_belt <= 1.0 + 1e-12 {
            return Err(CadError::InvalidGeometry(
                "capstan ratio exp(mu_eff * theta) must exceed 1.0".to_string(),
            ));
        }
        let t2_impending = centrifugal_tension_n + delta_t_per_belt / (k_belt - 1.0);
        let t1_impending = t2_impending + delta_t_per_belt;

        let (t1_op, t2_op) = if let Some(fi) = spec.initial_tension_n {
            let fi_min = 0.5 * (t1_impending + t2_impending) - centrifugal_tension_n;
            let fi_use = fi.max(fi_min);
            (
                fi_use + centrifugal_tension_n + 0.5 * delta_t_per_belt,
                fi_use + centrifugal_tension_n - 0.5 * delta_t_per_belt,
            )
        } else {
            (t1_impending, t2_impending)
        };

        let delta_t_max = (max_tension_n - centrifugal_tension_n) * (1.0 - 1.0 / k_belt);
        let p_rated_1 = delta_t_max * belt_speed_m_s;
        (Some(k_belt), t1_op, t2_op, p_rated_1)
    };

    let static_initial_tension_n = 0.5 * (t1 + t2) - centrifugal_tension_n;
    let total_rated_power_w = rated_power_per_belt_w * nb;
    let power_safety_factor = total_rated_power_w / design_power_w;
    let tension_safety_factor = max_tension_n / t1.max(1e-12);

    // Exact resultant radial bearing load on each shaft:
    // F_x = N * (T1 + T2) * cos(alpha), F_y = N * (T1 - T2) * sin(alpha)
    let shaft_radial_load_n = nb * (((t1 + t2) * cos_alpha).hypot((t1 - t2) * sin_alpha));

    let belt_teeth = tooth_pitch_opt.map(|p| (pitch_length / p).round() as u32);
    let (teeth_in_mesh_small, teeth_in_mesh_ok) = match (z1_opt, z2_opt) {
        (Some(z1), Some(z2)) => {
            let z_small = z1.min(z2) as f64;
            let z_mesh = (z_small * theta_small / (2.0 * PI)).floor() as u32;
            (Some(z_mesh), z_mesh >= 6)
        }
        _ => (None, true),
    };

    // Optional watertight 3D assembly
    let mut driver_mesh_opt = None;
    let mut driven_mesh_opt = None;
    let mut belt_meshes = Vec::new();
    let mut combined_mesh_opt = None;
    let mut assembly_opt = None;
    let mut all_parts_watertight = true;
    let mut assembly_watertight = true;
    let mut assembly_volume = 0.0;
    let mut assembly_euler = 0i64;
    let mut assembly_tris = 0usize;

    if spec.build_3d_assembly {
        let (driver_pulley, z_centers) = build_pulley_mesh(
            &spec.belt,
            d1,
            spec.driver_bore_diameter_mm,
            spec.belt_count,
            z1_opt,
        )?;
        let (driven_raw, _) = build_pulley_mesh(
            &spec.belt,
            d2,
            spec.driven_bore_diameter_mm,
            spec.belt_count,
            z2_opt,
        )?;
        let driven_pulley = translate_mesh(driven_raw, center_dist, 0.0, 0.0);

        if !analyze_mesh(&driver_pulley).watertight || !analyze_mesh(&driven_pulley).watertight {
            all_parts_watertight = false;
        }

        let mut belts = Vec::with_capacity(z_centers.len());
        for &zc in &z_centers {
            let bm = build_belt_loop_mesh(&spec.belt, d1, d2, center_dist, zc)?;
            if !analyze_mesh(&bm).watertight {
                all_parts_watertight = false;
            }
            belts.push(bm);
        }

        let mut asm = Assembly::new(&spec.name);
        asm.add_part_with_meta(
            "driver_pulley",
            driver_pulley.clone(),
            true,
            Transform3D::identity(),
            "Al_6061_T6".to_string(),
            2.70,
            1,
            Some("PULLEY-DRIVER".to_string()),
        )?;
        asm.add_part_with_meta(
            "driven_pulley",
            driven_pulley.clone(),
            false,
            Transform3D::identity(),
            "Al_6061_T6".to_string(),
            2.70,
            1,
            Some("PULLEY-DRIVEN".to_string()),
        )?;
        for (idx, bm) in belts.iter().enumerate() {
            asm.add_part_with_meta(
                format!("belt_{idx}"),
                bm.clone(),
                false,
                Transform3D::identity(),
                "ABS".to_string(),
                1.20,
                1,
                Some("BELT-ELEMENT".to_string()),
            )?;
        }

        let mut all_parts = Vec::with_capacity(2 + belts.len());
        all_parts.push(driver_pulley.clone());
        all_parts.push(driven_pulley.clone());
        all_parts.extend(belts.iter().cloned());
        let combined = merge_meshes(&all_parts);
        let cm = analyze_mesh(&combined);
        assembly_watertight = cm.watertight;
        assembly_volume = cm.volume;
        assembly_euler = cm.euler_characteristic;
        assembly_tris = cm.triangle_count;

        driver_mesh_opt = Some(driver_pulley);
        driven_mesh_opt = Some(driven_pulley);
        belt_meshes = belts;
        combined_mesh_opt = Some(combined);
        assembly_opt = Some(asm);
    }

    let report = BeltDriveReport {
        name: spec.name.clone(),
        belt_kind_name,
        belt_count: spec.belt_count,
        driver_pitch_diameter_mm: d1,
        driven_pitch_diameter_mm: d2,
        driver_teeth: z1_opt,
        driven_teeth: z2_opt,
        belt_teeth,
        center_distance_mm: center_dist,
        pitch_length_mm: pitch_length,
        pitch_length_parabolic_approx_mm,
        tangent_span_mm,
        span_angle_deg: alpha.to_degrees(),
        driver_wrap_angle_deg: theta1.to_degrees(),
        driven_wrap_angle_deg: theta2.to_degrees(),
        min_wrap_angle_rad: min_wrap_rad,
        speed_ratio,
        driver_rpm: spec.driver_rpm,
        driven_rpm,
        belt_speed_m_s,
        effective_friction_coeff: mu_eff,
        capstan_ratio,
        centrifugal_tension_n,
        effective_tension_per_belt_n: delta_t_per_belt,
        tight_side_tension_t1_n: t1,
        slack_side_tension_t2_n: t2,
        static_initial_tension_n,
        shaft_radial_load_n,
        driver_torque_nm,
        driven_torque_nm,
        transmitted_power_w: spec.transmitted_power_w,
        design_power_w,
        rated_power_per_belt_w,
        total_rated_power_w,
        power_safety_factor,
        tension_safety_factor,
        teeth_in_mesh_small,
        teeth_in_mesh_ok,
        all_parts_watertight,
        assembly_watertight,
        assembly_volume_mm3: assembly_volume,
        assembly_euler,
        assembly_triangle_count: assembly_tris,
    };

    Ok(BeltDriveResult {
        report,
        driver_pulley_mesh: driver_mesh_opt,
        driven_pulley_mesh: driven_mesh_opt,
        belt_meshes,
        combined_mesh: combined_mesh_opt,
        assembly: assembly_opt,
    })
}

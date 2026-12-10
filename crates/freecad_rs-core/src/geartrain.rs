use crate::assembly::{Assembly, Transform3D};
use crate::error::{CadError, CadResult};
use crate::math::{Vec2, Vec3};
use crate::mesh::{analyze_mesh, TriangleMesh};
use crate::primitives::{rotate_mesh, translate_mesh};
use crate::standards::InvoluteGearSpec;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Maximum stages permitted in a compound gear-train specification.
pub const MAX_GEAR_TRAIN_STAGES: usize = 8;
/// Minimum recommended transverse contact ratio for smooth continuous gear tooth action.
pub const MIN_CONTACT_RATIO_RECOMMENDED: f64 = 1.20;

fn default_pressure_angle_deg() -> f64 {
    20.0
}

fn default_allowable_bending_mpa() -> f64 {
    250.0
}

fn default_axial_spacing_mm() -> f64 {
    8.0
}

fn default_build_3d() -> bool {
    true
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

/// Gear tooth geometry family for a single reduction/overdrive stage.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum GearStageKind {
    /// Parallel-shaft involute spur gear pair (`beta = 0`).
    Spur,
    /// Parallel-shaft involute helical gear pair (driver `+helix_angle_deg`, driven `-helix_angle_deg`).
    Helical { helix_angle_deg: f64 },
    /// Intersecting-shaft straight bevel gear pair (typically `shaft_angle_deg = 90.0`).
    Bevel { shaft_angle_deg: f64 },
}

/// Specification for a single meshing gear stage in a multi-stage compound gear train.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CompoundGearStageSpec {
    pub name: String,
    pub kind: GearStageKind,
    /// Normal module `m_n` (mm) for helical, module `m` for spur, outer transverse module for bevel.
    pub module_mm: f64,
    /// Driver (pinion) tooth count `z1 >= 8`.
    pub driver_teeth: u32,
    /// Driven (gear/wheel) tooth count `z2 >= 8`.
    pub driven_teeth: u32,
    /// Normal pressure angle `alpha_n` in degrees (`14.5`, `20.0`, or `25.0`, default `20.0`).
    #[serde(default = "default_pressure_angle_deg")]
    pub pressure_angle_deg: f64,
    /// Gear face width `b` (mm).
    pub face_width_mm: f64,
    /// Optional shaft bore diameter (mm, `0.0` for solid hub).
    #[serde(default)]
    pub bore_diameter_mm: f64,
    /// Stage mechanical efficiency in `(0.0, 1.0]` (defaults to `0.98` spur/helical, `0.96` bevel).
    #[serde(default)]
    pub efficiency: Option<f64>,
    /// Allowable tooth root bending stress `sigma_allow` (MPa, default `250.0`).
    #[serde(default = "default_allowable_bending_mpa")]
    pub allowable_bending_stress_mpa: f64,
    /// If `true`, applies Barth dynamic velocity factor `K_v = (6.1 + v) / 6.1`; else `K_v = 1.0`.
    #[serde(default)]
    pub use_dynamic_factor: bool,
}

/// Complete multi-stage compound gear-train specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CompoundGearTrainSpec {
    pub name: String,
    pub stages: Vec<CompoundGearStageSpec>,
    /// Input shaft rotational speed (RPM, must be finite and non-zero).
    pub input_rpm: f64,
    /// Input shaft torque (N·m, must be finite and > 0).
    pub input_torque_nm: f64,
    /// Axial clearance gap between consecutive compound stages (mm, default `8.0`).
    #[serde(default = "default_axial_spacing_mm")]
    pub axial_stage_spacing_mm: f64,
    /// Whether to construct watertight 3D meshing gear meshes & assembly (default `true`).
    #[serde(default = "default_build_3d")]
    pub build_3d_assembly: bool,
}

/// Per-stage kinematic, geometric, contact-ratio, and Lewis bending-stress metrics.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CompoundStageReport {
    pub name: String,
    pub kind: GearStageKind,
    pub module_normal_mm: f64,
    pub module_transverse_mm: f64,
    pub driver_teeth: u32,
    pub driven_teeth: u32,
    pub stage_ratio: f64,
    pub stage_efficiency: f64,
    pub input_rpm: f64,
    pub output_rpm: f64,
    pub input_torque_nm: f64,
    pub output_torque_nm: f64,
    pub output_power_w: f64,
    pub driver_pitch_diameter_mm: f64,
    pub driven_pitch_diameter_mm: f64,
    /// Center distance `a` (mm) for parallel spur/helical stages, or outer cone distance `R_e` for bevel.
    pub center_or_cone_distance_mm: f64,
    /// Pitch cone half-angles `(delta_1, delta_2)` in degrees for bevel stages (`None` for parallel).
    pub bevel_pitch_cone_angles_deg: Option<(f64, f64)>,
    pub transverse_contact_ratio: f64,
    pub overlap_contact_ratio: f64,
    pub total_contact_ratio: f64,
    pub contact_ratio_ok: bool,
    pub pitch_line_velocity_m_s: f64,
    pub tangential_load_n: f64,
    pub radial_load_n: f64,
    pub axial_load_n: f64,
    pub dynamic_factor_kv: f64,
    pub lewis_factor_driver: f64,
    pub lewis_factor_driven: f64,
    pub driver_lewis_stress_mpa: f64,
    pub driven_lewis_stress_mpa: f64,
    pub stage_bending_safety_factor: f64,
}

/// Complete multi-stage gear-train engineering calculation report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CompoundGearTrainReport {
    pub name: String,
    pub stage_count: usize,
    pub total_gear_count: usize,
    /// Signed overall transmission ratio `omega_in / omega_out`.
    pub overall_ratio_signed: f64,
    /// Magnitude of overall transmission ratio `|omega_in / omega_out|`.
    pub overall_ratio_magnitude: f64,
    pub direction_reversed: bool,
    pub overall_efficiency: f64,
    pub input_rpm: f64,
    pub output_rpm: f64,
    pub input_torque_nm: f64,
    pub output_torque_nm: f64,
    pub input_power_w: f64,
    pub output_power_w: f64,
    pub total_parallel_center_distance_mm: f64,
    pub min_transverse_contact_ratio: f64,
    pub all_contact_ratios_ok: bool,
    pub max_lewis_bending_stress_mpa: f64,
    pub min_bending_safety_factor: f64,
    pub all_gears_watertight: bool,
    pub assembly_watertight: bool,
    pub assembly_volume_mm3: f64,
    pub assembly_triangle_count: usize,
    pub stages: Vec<CompoundStageReport>,
}

/// Complete gear-train deliverable: analytical report + watertight 3D meshing gear assembly.
#[derive(Debug, Clone)]
pub struct CompoundGearTrainResult {
    pub report: CompoundGearTrainReport,
    pub combined_mesh: Option<TriangleMesh>,
    pub assembly: Option<Assembly>,
}

/// Standard Shigley / Machinery's Handbook full-depth Lewis form factor `Y`
/// (`sigma_b = W_t * K_v / (b * m * Y)`), interpolated smoothly on virtual tooth count `z_v`
/// and normal pressure angle (`14.5°`, `20.0°`, or `25.0°`).
pub fn lewis_form_factor(virtual_teeth: f64, pressure_angle_deg: f64) -> CadResult<f64> {
    if !virtual_teeth.is_finite() || virtual_teeth < 6.0 {
        return Err(CadError::InvalidParameter {
            name: "virtual_teeth".to_string(),
            reason: "must be finite and >= 6".to_string(),
        });
    }
    if !pressure_angle_deg.is_finite() || !(14.0..=26.0).contains(&pressure_angle_deg) {
        return Err(CadError::InvalidParameter {
            name: "pressure_angle_deg".to_string(),
            reason: "must be in [14.0, 26.0] degrees".to_string(),
        });
    }

    // Standard full-depth Lewis Y = pi * y tables
    const TABLE_20: &[(f64, f64)] = &[
        (12.0, 0.245),
        (13.0, 0.261),
        (14.0, 0.277),
        (15.0, 0.290),
        (16.0, 0.296),
        (17.0, 0.303),
        (18.0, 0.309),
        (19.0, 0.314),
        (20.0, 0.322),
        (22.0, 0.331),
        (24.0, 0.337),
        (26.0, 0.346),
        (28.0, 0.353),
        (30.0, 0.359),
        (34.0, 0.371),
        (38.0, 0.384),
        (43.0, 0.397),
        (50.0, 0.409),
        (60.0, 0.422),
        (75.0, 0.435),
        (100.0, 0.447),
        (150.0, 0.460),
        (300.0, 0.472),
        (1000.0, 0.484),
    ];

    #[allow(clippy::approx_constant)]
    const TABLE_14_5: &[(f64, f64)] = &[
        (12.0, 0.210),
        (14.0, 0.226),
        (16.0, 0.242),
        (18.0, 0.261),
        (20.0, 0.283),
        (24.0, 0.298),
        (30.0, 0.318),
        (40.0, 0.336),
        (60.0, 0.355),
        (100.0, 0.371),
        (300.0, 0.383),
        (1000.0, 0.390),
    ];

    const TABLE_25: &[(f64, f64)] = &[
        (12.0, 0.276),
        (14.0, 0.308),
        (16.0, 0.332),
        (18.0, 0.352),
        (20.0, 0.368),
        (24.0, 0.391),
        (30.0, 0.415),
        (40.0, 0.441),
        (60.0, 0.469),
        (100.0, 0.494),
        (300.0, 0.520),
        (1000.0, 0.535),
    ];

    let interp_table = |table: &[(f64, f64)], zv: f64| -> f64 {
        if let Some(&(z0, y0)) = table.first() {
            if zv <= z0 {
                let slope = 0.015;
                return (y0 - slope * (z0 - zv)).max(0.15);
            }
        }
        for w in table.windows(2) {
            let (za, ya) = w[0];
            let (zb, yb) = w[1];
            if zv >= za && zv <= zb {
                let t = (zv - za) / (zb - za);
                return ya + t * (yb - ya);
            }
        }
        table.last().map(|&(_, y)| y).unwrap_or(0.484)
    };

    let y = if (pressure_angle_deg - 20.0).abs() < 1e-9 {
        interp_table(TABLE_20, virtual_teeth)
    } else if pressure_angle_deg < 20.0 {
        let t = ((pressure_angle_deg - 14.5) / (20.0 - 14.5)).clamp(0.0, 1.0);
        let y14 = interp_table(TABLE_14_5, virtual_teeth);
        let y20 = interp_table(TABLE_20, virtual_teeth);
        y14 + t * (y20 - y14)
    } else {
        let t = ((pressure_angle_deg - 20.0) / (25.0 - 20.0)).clamp(0.0, 1.0);
        let y20 = interp_table(TABLE_20, virtual_teeth);
        let y25 = interp_table(TABLE_25, virtual_teeth);
        y20 + t * (y25 - y20)
    };

    Ok(y)
}

/// Build a guaranteed-watertight 3D straight bevel gear frustum mesh whose pitch-cone apex
/// lies at the local origin `(0, 0, 0)` and whose shaft axis runs along `+Z`.
fn build_bevel_gear_mesh(
    module_mm: f64,
    teeth: u32,
    pressure_angle_deg: f64,
    pitch_cone_angle_rad: f64,
    outer_cone_dist_mm: f64,
    face_width_mm: f64,
    bore_diameter_mm: f64,
) -> CadResult<TriangleMesh> {
    let spec = InvoluteGearSpec {
        module_mm,
        teeth,
        pressure_angle_deg,
        face_width_mm: 1.0,
        helix_angle_deg: 0.0,
        profile_shift: 0.0,
        bore_diameter_mm: 0.0,
        backlash_mm: 0.05 * module_mm,
        flank_points: 4,
    };
    let built = spec.build()?;
    let outer_profile: &[Vec2] = &built.profile_2d;
    let n = outer_profile.len();
    if n < 3 {
        return Err(CadError::InvalidProfile(
            "bevel gear profile requires >= 3 points".to_string(),
        ));
    }

    let taper = (outer_cone_dist_mm - face_width_mm) / outer_cone_dist_mm;
    if !taper.is_finite() || taper <= 0.25 || taper >= 1.0 {
        return Err(CadError::InvalidParameter {
            name: "face_width_mm".to_string(),
            reason: format!(
                "bevel gear face width ({face_width_mm:.2}) must be strictly < 0.75 * outer cone distance ({outer_cone_dist_mm:.2})"
            ),
        });
    }

    // Place heel (large end) at z_heel = R_e * cos(delta) and toe (small end) at z_toe = (R_e - b) * cos(delta)
    // Wait: z_toe < z_heel when delta < 90 deg, so z runs from z_toe (bottom) to z_heel (top) along +Z!
    let cos_d = pitch_cone_angle_rad.cos();
    let (z_low, s_low, z_high, s_high) = if cos_d >= 0.0 {
        (
            (outer_cone_dist_mm - face_width_mm) * cos_d,
            taper,
            outer_cone_dist_mm * cos_d,
            1.0,
        )
    } else {
        (
            outer_cone_dist_mm * cos_d,
            1.0,
            (outer_cone_dist_mm - face_width_mm) * cos_d,
            taper,
        )
    };
    let z_span = (z_high - z_low).abs();
    let (z0, s0, z1, s1) = if z_span > 1e-4 {
        (z_low, s_low, z_high, s_high)
    } else {
        // Crown bevel gear (delta ~ 90 deg): give axial thickness equal to face_width_mm * 0.4
        (-0.2 * face_width_mm, taper, 0.2 * face_width_mm, 1.0)
    };

    let bore_r = 0.5 * bore_diameter_mm;
    let min_profile_r = outer_profile
        .iter()
        .map(|p| p.0.hypot(p.1) * s0.min(s1))
        .fold(f64::INFINITY, f64::min);

    let use_bore = bore_r > 1e-6 && bore_r < min_profile_r - 0.5;
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();

    if !use_bore {
        // Solid watertight frustum gear (Euler = 2)
        vertices.push(Vec3(0.0, 0.0, z0)); // 0: bottom center
        vertices.push(Vec3(0.0, 0.0, z1)); // 1: top center
        for p in outer_profile {
            vertices.push(Vec3(p.0 * s0, p.1 * s0, z0));
        }
        for p in outer_profile {
            vertices.push(Vec3(p.0 * s1, p.1 * s1, z1));
        }
        let bot = |i: usize| -> usize { 2 + (i % n) };
        let top = |i: usize| -> usize { 2 + n + (i % n) };

        for i in 0..n {
            // Bottom cap (outward -Z)
            triangles.push([0, bot(i + 1), bot(i)]);
            // Top cap (outward +Z)
            triangles.push([1, top(i), top(i + 1)]);
            // Tapered conical tooth flank quad
            let b0 = bot(i);
            let b1 = bot(i + 1);
            let t1 = top(i + 1);
            let t0 = top(i);
            triangles.push([b0, b1, t1]);
            triangles.push([b0, t1, t0]);
        }
    } else {
        // Bored watertight frustum gear (Euler = 0)
        let mut angles = Vec::with_capacity(n);
        for p in outer_profile {
            angles.push(p.1.atan2(p.0));
        }
        for p in outer_profile {
            vertices.push(Vec3(p.0 * s0, p.1 * s0, z0));
        }
        for p in outer_profile {
            vertices.push(Vec3(p.0 * s1, p.1 * s1, z1));
        }
        for &a in &angles {
            vertices.push(Vec3(bore_r * a.cos(), bore_r * a.sin(), z0));
        }
        for &a in &angles {
            vertices.push(Vec3(bore_r * a.cos(), bore_r * a.sin(), z1));
        }
        let ob = |i: usize| -> usize { i % n };
        let ot = |i: usize| -> usize { n + (i % n) };
        let ib = |i: usize| -> usize { 2 * n + (i % n) };
        let it = |i: usize| -> usize { 3 * n + (i % n) };

        for i in 0..n {
            // Outer tapered flank
            triangles.push([ob(i), ob(i + 1), ot(i + 1)]);
            triangles.push([ob(i), ot(i + 1), ot(i)]);
            // Inner cylindrical bore
            triangles.push([ib(i), it(i + 1), ib(i + 1)]);
            triangles.push([ib(i), it(i), it(i + 1)]);
            // Bottom annular cap (-Z)
            triangles.push([ob(i), ib(i), ib(i + 1)]);
            triangles.push([ob(i), ib(i + 1), ob(i + 1)]);
            // Top annular cap (+Z)
            triangles.push([ot(i), ot(i + 1), it(i + 1)]);
            triangles.push([ot(i), it(i + 1), it(i)]);
        }
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

/// Synthesize and analyze a complete multi-stage spur, helical, and/or bevel compound gear train,
/// computing transmission ratio, output RPM & torque, center/cone distances, transverse & total
/// contact ratios (`>= 1.2` check), Lewis tooth bending stresses, safety factors, and optional
/// watertight 3D meshing gear-train assembly export.
pub fn synthesize_compound_gear_train(
    spec: &CompoundGearTrainSpec,
) -> CadResult<CompoundGearTrainResult> {
    if spec.name.trim().is_empty() {
        return Err(CadError::InvalidParameter {
            name: "name".to_string(),
            reason: "gear train name cannot be empty".to_string(),
        });
    }
    if spec.stages.is_empty() || spec.stages.len() > MAX_GEAR_TRAIN_STAGES {
        return Err(CadError::InvalidParameter {
            name: "stages".to_string(),
            reason: format!("must contain between 1 and {MAX_GEAR_TRAIN_STAGES} stages"),
        });
    }
    if !spec.input_rpm.is_finite() || spec.input_rpm.abs() <= 1e-12 {
        return Err(CadError::InvalidParameter {
            name: "input_rpm".to_string(),
            reason: "must be finite and non-zero".to_string(),
        });
    }
    validate_positive("input_torque_nm", spec.input_torque_nm)?;
    validate_non_negative("axial_stage_spacing_mm", spec.axial_stage_spacing_mm)?;

    let input_omega = spec.input_rpm * 2.0 * PI / 60.0;
    let input_power_w = (spec.input_torque_nm * input_omega).abs();

    let mut cur_rpm = spec.input_rpm;
    let mut cur_torque = spec.input_torque_nm;
    let mut total_ratio_signed = 1.0f64;
    let mut total_eff = 1.0f64;
    let mut total_parallel_cd = 0.0f64;
    let mut min_contact_ratio = f64::INFINITY;
    let mut all_cr_ok = true;
    let mut max_lewis_stress = 0.0f64;
    let mut min_sf = f64::INFINITY;

    let mut stage_reports = Vec::with_capacity(spec.stages.len());
    let mut combined_verts: Vec<Vec3> = Vec::new();
    let mut combined_tris: Vec<[usize; 3]> = Vec::new();
    let mut asm = Assembly::new(&spec.name);
    let mut all_gears_wt = true;

    // 3D placement cursor along parallel X-centers and axial Z-offsets
    let mut cur_x = 0.0f64;
    let mut cur_z = 0.0f64;

    for (s_idx, st) in spec.stages.iter().enumerate() {
        if st.name.trim().is_empty() {
            return Err(CadError::InvalidParameter {
                name: format!("stages[{s_idx}].name"),
                reason: "stage name cannot be empty".to_string(),
            });
        }
        validate_positive(&format!("stage.{}.module_mm", st.name), st.module_mm)?;
        validate_positive(
            &format!("stage.{}.face_width_mm", st.name),
            st.face_width_mm,
        )?;
        validate_non_negative(
            &format!("stage.{}.bore_diameter_mm", st.name),
            st.bore_diameter_mm,
        )?;
        validate_positive(
            &format!("stage.{}.allowable_bending_stress_mpa", st.name),
            st.allowable_bending_stress_mpa,
        )?;
        if st.driver_teeth < 8 || st.driven_teeth < 8 {
            return Err(CadError::InvalidParameter {
                name: format!("stage.{}.teeth", st.name),
                reason: "driver and driven teeth must be >= 8".to_string(),
            });
        }
        if !st.pressure_angle_deg.is_finite() || !(14.0..=26.0).contains(&st.pressure_angle_deg) {
            return Err(CadError::InvalidParameter {
                name: format!("stage.{}.pressure_angle_deg", st.name),
                reason: "must be in [14.0, 26.0] degrees".to_string(),
            });
        }

        let default_eff = match st.kind {
            GearStageKind::Spur | GearStageKind::Helical { .. } => 0.98,
            GearStageKind::Bevel { .. } => 0.96,
        };
        let eff = st.efficiency.unwrap_or(default_eff);
        if !eff.is_finite() || eff <= 0.0 || eff > 1.0 {
            return Err(CadError::InvalidParameter {
                name: format!("stage.{}.efficiency", st.name),
                reason: "must be in (0.0, 1.0]".to_string(),
            });
        }

        let z1 = st.driver_teeth as f64;
        let z2 = st.driven_teeth as f64;
        let stage_ratio_mag = z2 / z1;
        // External parallel gear meshes reverse rotational direction; bevel mesh reverses sense as well
        let stage_ratio_signed = -stage_ratio_mag;

        let out_rpm = cur_rpm / stage_ratio_signed;
        let out_torque = cur_torque * stage_ratio_mag * eff;
        let out_power = (out_torque * out_rpm * 2.0 * PI / 60.0).abs();

        let alpha_n = st.pressure_angle_deg.to_radians();

        let (
            m_t,
            d1,
            d2,
            center_or_cone,
            bevel_angles,
            eps_alpha,
            eps_beta,
            z_v1,
            z_v2,
            wt_n,
            wr_n,
            wa_n,
            bevel_taper_factor,
        ) = match st.kind {
            GearStageKind::Spur => {
                let m_t = st.module_mm;
                let d1 = m_t * z1;
                let d2 = m_t * z2;
                let a = 0.5 * (d1 + d2);
                let r1 = 0.5 * d1;
                let r2 = 0.5 * d2;
                let ra1 = r1 + m_t;
                let ra2 = r2 + m_t;
                let rb1 = r1 * alpha_n.cos();
                let rb2 = r2 * alpha_n.cos();
                let path = ((ra1 * ra1 - rb1 * rb1).max(0.0).sqrt()
                    + (ra2 * ra2 - rb2 * rb2).max(0.0).sqrt()
                    - a * alpha_n.sin())
                .max(0.0);
                let pb = PI * m_t * alpha_n.cos();
                let eps_a = path / pb;
                let wt = 2000.0 * cur_torque / d1;
                let wr = wt * alpha_n.tan();
                total_parallel_cd += a;
                (m_t, d1, d2, a, None, eps_a, 0.0, z1, z2, wt, wr, 0.0, 1.0)
            }
            GearStageKind::Helical { helix_angle_deg } => {
                if !helix_angle_deg.is_finite() || helix_angle_deg.abs() > 45.0 {
                    return Err(CadError::InvalidParameter {
                        name: format!("stage.{}.helix_angle_deg", st.name),
                        reason: "must be in [-45.0, 45.0] degrees".to_string(),
                    });
                }
                let beta = helix_angle_deg.to_radians();
                let cos_b = beta.cos();
                let m_t = st.module_mm / cos_b;
                let alpha_t = (alpha_n.tan() / cos_b).atan();
                let d1 = m_t * z1;
                let d2 = m_t * z2;
                let a = 0.5 * (d1 + d2);
                let r1 = 0.5 * d1;
                let r2 = 0.5 * d2;
                let ra1 = r1 + st.module_mm;
                let ra2 = r2 + st.module_mm;
                let rb1 = r1 * alpha_t.cos();
                let rb2 = r2 * alpha_t.cos();
                let path = ((ra1 * ra1 - rb1 * rb1).max(0.0).sqrt()
                    + (ra2 * ra2 - rb2 * rb2).max(0.0).sqrt()
                    - a * alpha_t.sin())
                .max(0.0);
                let pb_t = PI * m_t * alpha_t.cos();
                let eps_a = path / pb_t;
                let eps_b = st.face_width_mm * beta.abs().sin() / (PI * st.module_mm);
                let cos_b3 = cos_b.powi(3);
                let zv1 = z1 / cos_b3;
                let zv2 = z2 / cos_b3;
                let wt = 2000.0 * cur_torque / d1;
                let wr = wt * alpha_t.tan();
                let wa = wt * beta.abs().tan();
                total_parallel_cd += a;
                (
                    m_t, d1, d2, a, None, eps_a, eps_b, zv1, zv2, wt, wr, wa, 1.0,
                )
            }
            GearStageKind::Bevel { shaft_angle_deg } => {
                if !shaft_angle_deg.is_finite() || !(20.0..=160.0).contains(&shaft_angle_deg) {
                    return Err(CadError::InvalidParameter {
                        name: format!("stage.{}.shaft_angle_deg", st.name),
                        reason: "must be in [20.0, 160.0] degrees".to_string(),
                    });
                }
                let sigma = shaft_angle_deg.to_radians();
                let delta1 = sigma.sin().atan2((z2 / z1) + sigma.cos());
                let delta2 = sigma - delta1;
                if delta1 <= 1e-4 || delta2 <= 1e-4 {
                    return Err(CadError::InvalidGeometry(format!(
                        "bevel stage `{}` produced degenerate pitch cone angle",
                        st.name
                    )));
                }
                let m = st.module_mm;
                let d1 = m * z1;
                let d2 = m * z2;
                let r_e = d1 / (2.0 * delta1.sin());
                if st.face_width_mm >= 0.45 * r_e {
                    return Err(CadError::InvalidParameter {
                        name: format!("stage.{}.face_width_mm", st.name),
                        reason: format!(
                            "bevel face width ({:.2}) must be < 0.45 * outer cone distance ({r_e:.2})",
                            st.face_width_mm
                        ),
                    });
                }
                // Tredgold virtual equivalent spur gears
                let zv1 = z1 / delta1.cos().abs().max(0.1);
                let zv2 = z2 / delta2.cos().abs().max(0.1);
                let rv1 = 0.5 * m * zv1;
                let rv2 = 0.5 * m * zv2;
                let av = rv1 + rv2;
                let rav1 = rv1 + m;
                let rav2 = rv2 + m;
                let rbv1 = rv1 * alpha_n.cos();
                let rbv2 = rv2 * alpha_n.cos();
                let path = ((rav1 * rav1 - rbv1 * rbv1).max(0.0).sqrt()
                    + (rav2 * rav2 - rbv2 * rbv2).max(0.0).sqrt()
                    - av * alpha_n.sin())
                .max(0.0);
                let pb = PI * m * alpha_n.cos();
                let eps_a = path / pb;

                let taper_fac = 1.0 - st.face_width_mm / r_e;
                let wt = 2000.0 * cur_torque / d1;
                let wr = wt * alpha_n.tan() * delta1.cos();
                let wa = wt * alpha_n.tan() * delta1.sin();
                (
                    m,
                    d1,
                    d2,
                    r_e,
                    Some((delta1.to_degrees(), delta2.to_degrees())),
                    eps_a,
                    0.0,
                    zv1,
                    zv2,
                    wt,
                    wr,
                    wa,
                    taper_fac,
                )
            }
        };

        let eps_gamma = eps_alpha + eps_beta;
        let cr_ok = eps_alpha >= MIN_CONTACT_RATIO_RECOMMENDED;
        min_contact_ratio = min_contact_ratio.min(eps_alpha);
        if !cr_ok {
            all_cr_ok = false;
        }

        // Pitch-line velocity v (m/s) & optional Barth velocity factor K_v
        let v_ms = PI * d1 * cur_rpm.abs() / 60_000.0;
        let kv = if st.use_dynamic_factor {
            (6.1 + v_ms) / 6.1
        } else {
            1.0
        };

        let y1 = lewis_form_factor(z_v1, st.pressure_angle_deg)?;
        let y2 = lewis_form_factor(z_v2, st.pressure_angle_deg)?;

        // Lewis bending stress: sigma_b = W_t * K_v / (b * m_n * Y * bevel_taper_factor)
        let denom_base = st.face_width_mm * st.module_mm * bevel_taper_factor;
        let sig_driver = (wt_n * kv) / (denom_base * y1);
        let sig_driven = (wt_n * kv) / (denom_base * y2);
        let max_stage_sig = sig_driver.max(sig_driven);
        let stage_sf = if max_stage_sig <= 1e-18 {
            f64::INFINITY
        } else {
            st.allowable_bending_stress_mpa / max_stage_sig
        };
        max_lewis_stress = max_lewis_stress.max(max_stage_sig);
        if stage_sf.is_finite() {
            min_sf = min_sf.min(stage_sf);
        }

        // Build watertight 3D meshing gear meshes for this stage
        if spec.build_3d_assembly {
            match st.kind {
                GearStageKind::Spur | GearStageKind::Helical { .. } => {
                    let helix_deg = match st.kind {
                        GearStageKind::Helical { helix_angle_deg } => helix_angle_deg,
                        _ => 0.0,
                    };
                    let g1_spec = InvoluteGearSpec {
                        module_mm: st.module_mm,
                        teeth: st.driver_teeth,
                        pressure_angle_deg: st.pressure_angle_deg,
                        face_width_mm: st.face_width_mm,
                        helix_angle_deg: helix_deg,
                        profile_shift: 0.0,
                        bore_diameter_mm: st.bore_diameter_mm,
                        backlash_mm: 0.04 * st.module_mm,
                        flank_points: 3,
                    };
                    let g2_spec = InvoluteGearSpec {
                        module_mm: st.module_mm,
                        teeth: st.driven_teeth,
                        pressure_angle_deg: st.pressure_angle_deg,
                        face_width_mm: st.face_width_mm,
                        helix_angle_deg: -helix_deg,
                        profile_shift: 0.0,
                        bore_diameter_mm: st.bore_diameter_mm,
                        backlash_mm: 0.04 * st.module_mm,
                        flank_points: 3,
                    };
                    let g1_built = g1_spec.build()?;
                    let g2_built = g2_spec.build()?;
                    let gear2_phase_deg = if st.driven_teeth.is_multiple_of(2) {
                        180.0 / (st.driven_teeth as f64)
                    } else {
                        0.0
                    };

                    let m1 = translate_mesh(g1_built.mesh, cur_x, 0.0, cur_z);
                    let g2_rot = rotate_mesh(g2_built.mesh, Vec3(0.0, 0.0, 1.0), gear2_phase_deg)?;
                    let next_x = cur_x + center_or_cone;
                    let m2 = translate_mesh(g2_rot, next_x, 0.0, cur_z);

                    let met1 = analyze_mesh(&m1);
                    let met2 = analyze_mesh(&m2);
                    if !met1.watertight || !met2.watertight {
                        all_gears_wt = false;
                    }

                    let off1 = combined_verts.len();
                    combined_verts.extend_from_slice(&m1.vertices);
                    for &[a, b, c] in &m1.triangles {
                        combined_tris.push([a + off1, b + off1, c + off1]);
                    }
                    let off2 = combined_verts.len();
                    combined_verts.extend_from_slice(&m2.vertices);
                    for &[a, b, c] in &m2.triangles {
                        combined_tris.push([a + off2, b + off2, c + off2]);
                    }

                    asm.add_part(
                        format!("{}_driver_z{}", st.name, st.driver_teeth),
                        m1,
                        false,
                        Transform3D::identity(),
                    )?;
                    asm.add_part(
                        format!("{}_driven_z{}", st.name, st.driven_teeth),
                        m2,
                        false,
                        Transform3D::identity(),
                    )?;

                    cur_x = next_x;
                    cur_z += st.face_width_mm + spec.axial_stage_spacing_mm;
                }
                GearStageKind::Bevel { shaft_angle_deg } => {
                    let (d1_deg, d2_deg) = bevel_angles.unwrap_or((45.0, 45.0));
                    let g1_raw = build_bevel_gear_mesh(
                        st.module_mm,
                        st.driver_teeth,
                        st.pressure_angle_deg,
                        d1_deg.to_radians(),
                        center_or_cone,
                        st.face_width_mm,
                        st.bore_diameter_mm,
                    )?;
                    let g2_raw = build_bevel_gear_mesh(
                        st.module_mm,
                        st.driven_teeth,
                        st.pressure_angle_deg,
                        d2_deg.to_radians(),
                        center_or_cone,
                        st.face_width_mm,
                        st.bore_diameter_mm,
                    )?;
                    let phase2 = 180.0 / (st.driven_teeth as f64);
                    let g2_phased = rotate_mesh(g2_raw, Vec3(0.0, 0.0, 1.0), phase2)?;
                    let g2_angled = rotate_mesh(g2_phased, Vec3(0.0, 1.0, 0.0), shaft_angle_deg)?;

                    let m1 = translate_mesh(g1_raw, cur_x, 0.0, cur_z);
                    let m2 = translate_mesh(g2_angled, cur_x, 0.0, cur_z);

                    let met1 = analyze_mesh(&m1);
                    let met2 = analyze_mesh(&m2);
                    if !met1.watertight || !met2.watertight {
                        all_gears_wt = false;
                    }

                    let off1 = combined_verts.len();
                    combined_verts.extend_from_slice(&m1.vertices);
                    for &[a, b, c] in &m1.triangles {
                        combined_tris.push([a + off1, b + off1, c + off1]);
                    }
                    let off2 = combined_verts.len();
                    combined_verts.extend_from_slice(&m2.vertices);
                    for &[a, b, c] in &m2.triangles {
                        combined_tris.push([a + off2, b + off2, c + off2]);
                    }

                    asm.add_part(
                        format!("{}_bevel_pinion_z{}", st.name, st.driver_teeth),
                        m1,
                        false,
                        Transform3D::identity(),
                    )?;
                    asm.add_part(
                        format!("{}_bevel_wheel_z{}", st.name, st.driven_teeth),
                        m2,
                        false,
                        Transform3D::identity(),
                    )?;

                    cur_x += center_or_cone + spec.axial_stage_spacing_mm;
                    cur_z +=
                        center_or_cone * d1_deg.to_radians().cos() + spec.axial_stage_spacing_mm;
                }
            }
        }

        stage_reports.push(CompoundStageReport {
            name: st.name.clone(),
            kind: st.kind,
            module_normal_mm: st.module_mm,
            module_transverse_mm: m_t,
            driver_teeth: st.driver_teeth,
            driven_teeth: st.driven_teeth,
            stage_ratio: stage_ratio_mag,
            stage_efficiency: eff,
            input_rpm: cur_rpm,
            output_rpm: out_rpm,
            input_torque_nm: cur_torque,
            output_torque_nm: out_torque,
            output_power_w: out_power,
            driver_pitch_diameter_mm: d1,
            driven_pitch_diameter_mm: d2,
            center_or_cone_distance_mm: center_or_cone,
            bevel_pitch_cone_angles_deg: bevel_angles,
            transverse_contact_ratio: eps_alpha,
            overlap_contact_ratio: eps_beta,
            total_contact_ratio: eps_gamma,
            contact_ratio_ok: cr_ok,
            pitch_line_velocity_m_s: v_ms,
            tangential_load_n: wt_n,
            radial_load_n: wr_n,
            axial_load_n: wa_n,
            dynamic_factor_kv: kv,
            lewis_factor_driver: y1,
            lewis_factor_driven: y2,
            driver_lewis_stress_mpa: sig_driver,
            driven_lewis_stress_mpa: sig_driven,
            stage_bending_safety_factor: stage_sf,
        });

        total_ratio_signed *= stage_ratio_signed;
        total_eff *= eff;
        cur_rpm = out_rpm;
        cur_torque = out_torque;
    }

    let (combined_mesh, assembly, asm_wt, asm_vol, asm_tris) = if spec.build_3d_assembly {
        let mesh = TriangleMesh {
            vertices: combined_verts,
            triangles: combined_tris,
        };
        let met = analyze_mesh(&mesh);
        (
            Some(mesh),
            Some(asm),
            met.watertight,
            met.volume,
            met.triangle_count,
        )
    } else {
        (None, None, true, 0.0, 0)
    };

    let output_power_w = (cur_torque * cur_rpm * 2.0 * PI / 60.0).abs();

    let report = CompoundGearTrainReport {
        name: spec.name.clone(),
        stage_count: stage_reports.len(),
        total_gear_count: stage_reports.len() * 2,
        overall_ratio_signed: total_ratio_signed,
        overall_ratio_magnitude: total_ratio_signed.abs(),
        direction_reversed: total_ratio_signed < 0.0,
        overall_efficiency: total_eff,
        input_rpm: spec.input_rpm,
        output_rpm: cur_rpm,
        input_torque_nm: spec.input_torque_nm,
        output_torque_nm: cur_torque,
        input_power_w,
        output_power_w,
        total_parallel_center_distance_mm: total_parallel_cd,
        min_transverse_contact_ratio: if min_contact_ratio.is_finite() {
            min_contact_ratio
        } else {
            0.0
        },
        all_contact_ratios_ok: all_cr_ok,
        max_lewis_bending_stress_mpa: max_lewis_stress,
        min_bending_safety_factor: if min_sf.is_finite() { min_sf } else { 0.0 },
        all_gears_watertight: all_gears_wt,
        assembly_watertight: asm_wt,
        assembly_volume_mm3: asm_vol,
        assembly_triangle_count: asm_tris,
        stages: stage_reports,
    };

    Ok(CompoundGearTrainResult {
        report,
        combined_mesh,
        assembly,
    })
}

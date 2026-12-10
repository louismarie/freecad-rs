use crate::assembly::{Assembly, Transform3D};
use crate::error::{CadError, CadResult};
use crate::math::Vec3;
use crate::mesh::{analyze_mesh, TriangleMesh};
use crate::primitives::translate_mesh;
use crate::standards::{
    iso_metric_size_row, make_iso4017_hex_bolt, make_iso4032_hex_nut, make_iso7089_washer,
    Iso4017HexBoltSpec, Iso4032HexNutSpec, Iso7089WasherSpec,
};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Maximum bolts permitted in a single bolted flange joint (memory / DoS guard).
pub const MAX_FLANGE_BOLTS: usize = 64;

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

fn default_bolt_proof_mpa() -> f64 {
    600.0 // ISO 898-1 Property Class 8.8
}

fn default_bolt_yield_mpa() -> f64 {
    640.0 // ISO 898-1 Property Class 8.8
}

fn default_preload_ratio() -> f64 {
    0.75
}

fn default_steel_modulus_mpa() -> f64 {
    207_000.0
}

fn default_flange_yield_mpa() -> f64 {
    250.0
}

fn default_friction_coeff() -> f64 {
    0.15
}

fn default_nut_torque_factor() -> f64 {
    0.20
}

fn default_include_washers() -> bool {
    true
}

fn default_build_3d() -> bool {
    true
}

fn default_sector_subdivisions() -> usize {
    6
}

fn default_gasket_modulus_mpa() -> f64 {
    1_200.0
}

fn default_gasket_min_seating_mpa() -> f64 {
    20.0
}

fn default_gasket_max_crush_mpa() -> f64 {
    160.0
}

fn default_gasket_m_factor() -> f64 {
    2.5
}

/// Gasket ring geometry and ASME Section VIII Div. 1 sealing/crush properties.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct GasketSpec {
    /// Gasket inner diameter `d_gi` (mm, must satisfy `d_gi >= bore_diameter_mm`).
    pub inner_diameter_mm: f64,
    /// Gasket outer diameter `d_go` (mm, must fit inside bolt hole circle).
    pub outer_diameter_mm: f64,
    /// Uncompressed gasket thickness `t_g` (mm).
    pub thickness_mm: f64,
    /// Effective gasket compressive modulus `E_g` (MPa, default `1200.0` for compressed fiber).
    #[serde(default = "default_gasket_modulus_mpa")]
    pub youngs_modulus_mpa: f64,
    /// ASME minimum initial seating pressure `y` (MPa, default `20.0`).
    #[serde(default = "default_gasket_min_seating_mpa")]
    pub min_seating_pressure_mpa: f64,
    /// Maximum allowable gasket compressive stress before crushing (MPa, default `160.0`).
    #[serde(default = "default_gasket_max_crush_mpa")]
    pub max_crush_pressure_mpa: f64,
    /// ASME gasket maintenance factor `m` (`p_g,oper >= m * P_internal`, default `2.5`).
    #[serde(default = "default_gasket_m_factor")]
    pub gasket_factor_m: f64,
}

/// Complete ASME / VDI 2230 bolted pipe or shaft flange joint specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BoltedFlangeSpec {
    pub name: String,
    /// Inner pipe or shaft bore diameter `D_i` (mm).
    pub bore_diameter_mm: f64,
    /// Outer flange plate diameter `D_o` (mm).
    pub outer_diameter_mm: f64,
    /// Thickness of each flange plate `t_f` (mm).
    pub flange_thickness_mm: f64,
    /// Optional raised hub outer diameter `D_hub` (mm; active when `hub_height_mm > 0`).
    #[serde(default)]
    pub hub_outer_diameter_mm: f64,
    /// Optional raised hub axial height `h_hub` (mm, `0.0` for flat plate flange).
    #[serde(default)]
    pub hub_height_mm: f64,
    /// Optional explicit bolt circle diameter `D_bc` (mm; auto-centered if `None`).
    #[serde(default)]
    pub bolt_circle_diameter_mm: Option<f64>,
    /// Number of equally spaced bolts `N_b` (`3..=64`).
    pub bolt_count: usize,
    /// ISO metric bolt designation (`M3`..`M24`, e.g. `"M12"`, `"M16"`).
    pub bolt_size: String,
    /// Optional radial/diametral bolt hole clearance over nominal bolt diameter (mm; defaults to ISO 273 medium).
    #[serde(default)]
    pub bolt_hole_clearance_mm: Option<f64>,
    /// Bolt material proof strength `S_p` (MPa, default `600.0` for ISO 898-1 Class 8.8).
    #[serde(default = "default_bolt_proof_mpa")]
    pub bolt_proof_strength_mpa: f64,
    /// Bolt material yield strength `S_y` (MPa, default `640.0` for Class 8.8).
    #[serde(default = "default_bolt_yield_mpa")]
    pub bolt_yield_strength_mpa: f64,
    /// Fraction of bolt proof load used as assembly preload `F_i = preload_ratio * S_p * A_t` (in `(0, 1]`, default `0.75`).
    #[serde(default = "default_preload_ratio")]
    pub preload_ratio: f64,
    /// Optional explicit preload per bolt (N), overriding `preload_ratio * S_p * A_t`.
    #[serde(default)]
    pub explicit_bolt_preload_n: Option<f64>,
    /// Bolt Young's modulus `E_b` (MPa, default `207000.0`).
    #[serde(default = "default_steel_modulus_mpa")]
    pub bolt_youngs_modulus_mpa: f64,
    /// Flange plate Young's modulus `E_f` (MPa, default `207000.0`).
    #[serde(default = "default_steel_modulus_mpa")]
    pub flange_youngs_modulus_mpa: f64,
    /// Flange plate yield strength (MPa, default `250.0`).
    #[serde(default = "default_flange_yield_mpa")]
    pub flange_yield_strength_mpa: f64,
    /// Interface friction coefficient `mu` for slip resistance under shear/torque (default `0.15`).
    #[serde(default = "default_friction_coeff")]
    pub friction_coefficient: f64,
    /// Nut torque-preload coefficient `K` (`T = K * F_i * d`, default `0.20`).
    #[serde(default = "default_nut_torque_factor")]
    pub nut_torque_factor: f64,
    /// Gasket ring specification.
    pub gasket: GasketSpec,
    /// Internal fluid gauge pressure `P_int` (MPa, >= 0).
    #[serde(default)]
    pub internal_pressure_mpa: f64,
    /// Additional external axial separating force `F_ext` (N, >= 0).
    #[serde(default)]
    pub external_axial_tension_n: f64,
    /// External transverse shear load across flange interface `V_ext` (N, >= 0).
    #[serde(default)]
    pub external_shear_force_n: f64,
    /// External shaft/pipe torque transmitted across flange `T_ext` (N·m, >= 0).
    #[serde(default)]
    pub external_torque_nm: f64,
    /// External overturning bending moment across flange `M_ext` (N·m, >= 0).
    #[serde(default)]
    pub external_bending_moment_nm: f64,
    /// Include ISO 7089 plain washers under bolt head & nut in 3D assembly (default `true`).
    #[serde(default = "default_include_washers")]
    pub include_washers: bool,
    /// Subdivisions per sector side for 3D flange O-grid tessellation (default `6`, range `[4, 16]`).
    #[serde(default = "default_sector_subdivisions")]
    pub sector_subdivisions: usize,
    /// Construct watertight 3D bolted flange assembly (default `true`).
    #[serde(default = "default_build_3d")]
    pub build_3d_assembly: bool,
}

/// Complete ASME / VDI 2230 bolted flange joint mechanical & geometric report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BoltedFlangeReport {
    pub name: String,
    pub bore_diameter_mm: f64,
    pub outer_diameter_mm: f64,
    pub flange_thickness_mm: f64,
    pub hub_outer_diameter_mm: f64,
    pub hub_height_mm: f64,
    pub bolt_circle_diameter_mm: f64,
    pub bolt_count: usize,
    pub bolt_size: String,
    pub bolt_nominal_diameter_mm: f64,
    pub bolt_pitch_mm: f64,
    pub bolt_hole_diameter_mm: f64,
    /// ISO 898-1 tensile stress area `A_t = (pi/4) * (d - 0.938194 * p)^2` (mm^2).
    pub bolt_tensile_area_mm2: f64,
    /// Nominal unthreaded shank area `A_s = (pi/4) * d^2` (mm^2).
    pub bolt_shank_area_mm2: f64,
    /// Angular circumferential spacing between adjacent bolts on `D_bc` (mm).
    pub bolt_pitch_spacing_mm: f64,
    /// True when spacing accommodates wrench clearance (`>= 1.8 * across_flats`).
    pub wrench_clearance_ok: bool,
    pub grip_length_mm: f64,
    pub bolt_stiffness_n_per_mm: f64,
    pub member_stiffness_n_per_mm: f64,
    /// VDI 2230 / Shigley joint stiffness load factor `C_j = k_b / (k_b + k_m)`.
    pub joint_stiffness_factor_c: f64,
    /// Single-bolt proof load `F_p = S_p * A_t` (N).
    pub bolt_proof_load_n: f64,
    /// Assembly preload per bolt `F_i` (N).
    pub bolt_preload_n: f64,
    /// Total clamping preload `N_b * F_i` (N).
    pub total_preload_n: f64,
    /// Required tightening torque per bolt `T = K * F_i * d / 1000` (N·m).
    pub tightening_torque_nm: f64,
    pub gasket_area_mm2: f64,
    pub gasket_effective_diameter_mm: f64,
    /// Hydrostatic end pressure force `F_H = P_int * (pi/4) * G_eff^2` (N).
    pub hydrostatic_end_force_n: f64,
    /// Total average axial separating force `F_H + F_ext` (N).
    pub total_axial_separating_force_n: f64,
    /// Peak axial external load carried by worst-loaded bolt (including bending moment) (N).
    pub peak_axial_load_per_bolt_n: f64,
    /// Operating bolt tensile force `F_b = F_i + C_j * P_bolt` (N).
    pub operating_bolt_tension_n: f64,
    /// Residual gasket clamping force per worst-loaded bolt `F_m = F_i - (1 - C_j) * P_bolt` (N).
    pub residual_clamp_per_bolt_n: f64,
    /// Assembly gasket seating pressure `F_i,total / A_g` (MPa).
    pub gasket_seating_pressure_mpa: f64,
    /// Operating average gasket pressure `[F_i,total - (1 - C_j)(F_H + F_ext)] / A_g` (MPa).
    pub gasket_operating_pressure_mpa: f64,
    /// Minimum required ASME operating gasket pressure `m * P_int` (MPa).
    pub gasket_required_operating_pressure_mpa: f64,
    pub gasket_seated: bool,
    pub gasket_not_crushed: bool,
    pub gasket_operating_seal_ok: bool,
    /// Joint separation safety factor `n_sep = F_i / ((1 - C_j) * P_bolt)` (`None` if zero axial load).
    pub separation_safety_factor: Option<f64>,
    /// Operating bolt tensile stress `sigma_b = F_b / A_t` (MPa).
    pub bolt_tensile_stress_mpa: f64,
    /// Shear force per bolt from transverse shear + shaft torque (N).
    pub bolt_shear_force_n: f64,
    /// Conservative bolt shear stress `tau_b = V_b / A_t` (MPa).
    pub bolt_shear_stress_mpa: f64,
    /// Combined bolt von Mises stress `sqrt(sigma_b^2 + 3 * tau_b^2)` (MPa).
    pub bolt_von_mises_stress_mpa: f64,
    /// Bolt stress safety factor against proof strength `S_p / sigma_vm`.
    pub bolt_proof_safety_factor: f64,
    /// Bolt stress safety factor against yield strength `S_y / sigma_vm`.
    pub bolt_yield_safety_factor: f64,
    /// Bolt direct-shear safety factor `(S_y / sqrt(3)) / tau_b` (`None` if zero shear).
    pub bolt_shear_safety_factor: Option<f64>,
    /// Shigley external load safety factor `(S_p * A_t - F_i) / (C_j * P_bolt)` (`None` if zero axial load).
    pub bolt_load_safety_factor: Option<f64>,
    /// Friction-grip slip resistance safety factor (`None` if zero shear/torque).
    pub slip_safety_factor: Option<f64>,
    /// Analytical single-flange volume (mm^3).
    pub analytical_single_flange_volume_mm3: f64,
    pub lower_flange_volume_mm3: Option<f64>,
    pub lower_flange_euler: Option<i64>,
    pub upper_flange_euler: Option<i64>,
    pub gasket_euler: Option<i64>,
    pub all_components_watertight: bool,
    pub total_triangle_count: usize,
    pub joint_safe: bool,
}

/// Complete bolted flange joint design result (report + optional watertight 3D assembly & parts).
#[derive(Debug, Clone)]
pub struct BoltedFlangeResult {
    pub report: BoltedFlangeReport,
    pub lower_flange_mesh: Option<TriangleMesh>,
    pub upper_flange_mesh: Option<TriangleMesh>,
    pub gasket_mesh: Option<TriangleMesh>,
    pub combined_mesh: Option<TriangleMesh>,
    pub assembly: Option<Assembly>,
}

/// ISO 898-1 tensile stress area `A_t = (pi / 4) * (d - 0.938194 * p)^2` (mm^2).
pub fn iso_bolt_tensile_stress_area(nominal_diameter_mm: f64, pitch_mm: f64) -> CadResult<f64> {
    validate_positive("nominal_diameter_mm", nominal_diameter_mm)?;
    validate_positive("pitch_mm", pitch_mm)?;
    let d_eff = nominal_diameter_mm - 0.938194 * pitch_mm;
    if d_eff <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "pitch_mm".to_string(),
            reason: "pitch too large relative to nominal diameter".to_string(),
        });
    }
    Ok(0.25 * PI * d_eff * d_eff)
}

/// ISO 273 medium clearance hole increment over nominal metric diameter (mm).
fn default_iso273_clearance(d: f64) -> f64 {
    if d <= 5.0 {
        0.5
    } else if d <= 10.0 {
        1.0
    } else if d <= 16.0 {
        1.5
    } else {
        2.0
    }
}

/// Build a watertight annular cylinder ring `[r_in, r_out]` spanning `z in [z0, z1]` (`Euler = 0`).
fn build_annular_ring(
    r_in: f64,
    r_out: f64,
    z0: f64,
    z1: f64,
    segments: usize,
) -> CadResult<TriangleMesh> {
    let seg = segments.max(16);
    if r_in <= 0.0 || r_out <= r_in + 1e-6 || z1 <= z0 + 1e-9 {
        return Err(CadError::InvalidGeometry(
            "invalid annular ring radii or height".to_string(),
        ));
    }
    let mut vertices = Vec::with_capacity(4 * seg);
    let mut triangles = Vec::with_capacity(8 * seg);

    // 4 rings: outer_bot (0..seg), outer_top (seg..2seg), inner_bot (2seg..3seg), inner_top (3seg..4seg)
    for &r in &[r_out, r_in] {
        for &z in &[z0, z1] {
            for i in 0..seg {
                let a = 2.0 * PI * (i as f64) / (seg as f64);
                vertices.push(Vec3(r * a.cos(), r * a.sin(), z));
            }
        }
    }

    let ob = |i: usize| i % seg;
    let ot = |i: usize| seg + (i % seg);
    let ib = |i: usize| 2 * seg + (i % seg);
    let it = |i: usize| 3 * seg + (i % seg);

    for i in 0..seg {
        // Outer wall (+radial)
        triangles.push([ob(i), ob(i + 1), ot(i + 1)]);
        triangles.push([ob(i), ot(i + 1), ot(i)]);
        // Inner wall (-radial)
        triangles.push([ib(i), it(i + 1), ib(i + 1)]);
        triangles.push([ib(i), it(i), it(i + 1)]);
        // Bottom cap (-Z)
        triangles.push([ib(i), ob(i + 1), ob(i)]);
        triangles.push([ib(i), ib(i + 1), ob(i + 1)]);
        // Top cap (+Z)
        triangles.push([it(i), ot(i), ot(i + 1)]);
        triangles.push([it(i), ot(i + 1), it(i + 1)]);
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

/// Build a guaranteed-watertight perforated annular flange plate (`z in [z0, z1]`) with `bolt_count`
/// equally spaced circular bolt holes on `r_bc` and optional integral raised hub (`Euler = -2 * bolt_count`).
///
/// Uses an exact conformal `(r, theta)` polar O-grid per angular sector with canonical vertex sharing
/// along all radial seams and hub transitions — zero CSG fragility and zero T-junctions.
#[allow(clippy::too_many_arguments)]
fn build_perforated_flange_mesh(
    r_bore: f64,
    r_hub: f64,
    hub_height: f64,
    hub_extends_up: bool,
    r_outer: f64,
    r_bc: f64,
    r_hole: f64,
    bolt_count: usize,
    z0: f64,
    z1: f64,
    ns: usize,
) -> CadResult<TriangleMesh> {
    let has_hub = hub_height > 1e-6 && r_hub > r_bore + 1e-6;
    let r_plate_in = if has_hub { r_hub } else { r_bore };
    if r_plate_in <= 0.0 || r_bc - r_hole <= r_plate_in + 1e-6 || r_bc + r_hole >= r_outer - 1e-6 {
        return Err(CadError::InvalidGeometry(
            "bolt hole does not fit cleanly between inner bore/hub and outer flange diameter"
                .to_string(),
        ));
    }

    let nb = bolt_count;
    let dth = 2.0 * PI / (nb as f64);
    let n_ring = nb * ns;
    let perim_len = 4 * ns;

    // Helper: compute 2D XY points for one horizontal layer of the perforated flange plate
    // Canonical vertex layout per layer (size = layer_size):
    //   [0 .. n_ring):                     outer ring (k * ns + t)
    //   [n_ring .. 2*n_ring):              plate-inner ring (k * ns + t)
    //   [2*n_ring .. 2*n_ring + nb*(ns-1)): radial seam interior points (k*(ns-1) + (s-1))
    //   [interior_base ..):                 per sector k: ring0 (4*ns) + ring1 (4*ns)
    let seam_base = 2 * n_ring;
    let seam_interior_count = nb * (ns - 1);
    let interior_base = seam_base + seam_interior_count;
    let sector_interior_stride = 2 * perim_len;
    let layer_size = interior_base + nb * sector_interior_stride;

    let mut layer_xy = vec![(0.0f64, 0.0f64); layer_size];

    // 1. Outer & plate-inner rings
    for k in 0..nb {
        let th_start = (k as f64 - 0.5) * dth;
        for t in 0..ns {
            let ang = th_start + ((t as f64) / (ns as f64)) * dth;
            let (sa, ca) = ang.sin_cos();
            let idx_out = k * ns + t;
            let idx_in = n_ring + k * ns + t;
            if let Some(slot) = layer_xy.get_mut(idx_out) {
                *slot = (r_outer * ca, r_outer * sa);
            }
            if let Some(slot) = layer_xy.get_mut(idx_in) {
                *slot = (r_plate_in * ca, r_plate_in * sa);
            }
        }
    }

    // 2. Radial seam interior points (seam k sits at angle (k - 0.5) * dth)
    for k in 0..nb {
        let ang = (k as f64 - 0.5) * dth;
        let (sa, ca) = ang.sin_cos();
        for s in 1..ns {
            let frac = (s as f64) / (ns as f64);
            let r = r_plate_in + frac * (r_outer - r_plate_in);
            let idx = seam_base + k * (ns - 1) + (s - 1);
            if let Some(slot) = layer_xy.get_mut(idx) {
                *slot = (r * ca, r * sa);
            }
        }
    }

    // 3. Sector interior O-grid rings (ring 0 = exact bolt hole circle, ring 1 = mid O-grid ring)
    for k in 0..nb {
        let th_center = (k as f64) * dth;
        let base_k = interior_base + k * sector_interior_stride;
        for m in 0..perim_len {
            // Outer sector perimeter point in local polar (r2, dth2 in [-dth/2, +dth/2])
            let (r2, th2) = if m < ns {
                let t = (m as f64) / (ns as f64);
                (r_outer, -0.5 * dth + t * dth)
            } else if m < 2 * ns {
                let t = ((m - ns) as f64) / (ns as f64);
                (r_outer + t * (r_plate_in - r_outer), 0.5 * dth)
            } else if m < 3 * ns {
                let t = ((m - 2 * ns) as f64) / (ns as f64);
                (r_plate_in, 0.5 * dth - t * dth)
            } else {
                let t = ((m - 3 * ns) as f64) / (ns as f64);
                (r_plate_in + t * (r_outer - r_plate_in), -0.5 * dth)
            };

            // Inner hole point on exact circle centered at (r_bc, 0)
            let phi = -0.25 * PI + 2.0 * PI * (m as f64) / (perim_len as f64);
            let x_loc = r_bc + r_hole * phi.cos();
            let y_loc = r_hole * phi.sin();
            let r0 = x_loc.hypot(y_loc);
            let th0 = y_loc.atan2(x_loc);

            let g0 = th_center + th0;
            let (s0, c0) = g0.sin_cos();
            if let Some(slot) = layer_xy.get_mut(base_k + m) {
                *slot = (r0 * c0, r0 * s0);
            }

            // Midpoint ring in polar (r, theta) space
            let r1 = 0.5 * (r0 + r2);
            let th1 = 0.5 * (th0 + th2);
            let g1 = th_center + th1;
            let (s1, c1) = g1.sin_cos();
            if let Some(slot) = layer_xy.get_mut(base_k + perim_len + m) {
                *slot = (r1 * c1, r1 * s1);
            }
        }
    }

    // Map sector perimeter index m in 0..perim_len to canonical 2D layer vertex index
    let outer_ring_v = |k: usize, t: usize| -> usize {
        if t == ns {
            ((k + 1) % nb) * ns
        } else {
            k * ns + t
        }
    };
    let inner_ring_v = |k: usize, t: usize| -> usize {
        if t == ns {
            n_ring + ((k + 1) % nb) * ns
        } else {
            n_ring + k * ns + t
        }
    };
    let sector_perim_v = |k: usize, m_raw: usize| -> usize {
        let m = m_raw % perim_len;
        if m < ns {
            outer_ring_v(k, m)
        } else if m == ns {
            outer_ring_v(k, ns)
        } else if m < 2 * ns {
            let s = 2 * ns - m; // 1..ns (distance from inner)
            seam_base + ((k + 1) % nb) * (ns - 1) + (s - 1)
        } else if m == 2 * ns {
            inner_ring_v(k, ns)
        } else if m < 3 * ns {
            let t = 3 * ns - m; // 1..ns
            inner_ring_v(k, t)
        } else if m == 3 * ns {
            inner_ring_v(k, 0)
        } else {
            let s = m - 3 * ns; // 1..ns
            seam_base + k * (ns - 1) + (s - 1)
        }
    };
    let sector_ring_v = |k: usize, ring: usize, m_raw: usize| -> usize {
        let m = m_raw % perim_len;
        let base_k = interior_base + k * sector_interior_stride;
        match ring {
            0 => base_k + m,
            1 => base_k + perim_len + m,
            _ => sector_perim_v(k, m),
        }
    };

    // Instantiate bottom layer [0..layer_size) at z0 and top layer [layer_size..2*layer_size) at z1
    let mut vertices = Vec::with_capacity(2 * layer_size + if has_hub { 3 * n_ring } else { 0 });
    for &(x, y) in &layer_xy {
        vertices.push(Vec3(x, y, z0));
    }
    for &(x, y) in &layer_xy {
        vertices.push(Vec3(x, y, z1));
    }
    let bot = |i: usize| i;
    let top = |i: usize| layer_size + i;

    let mut triangles: Vec<[usize; 3]> = Vec::new();

    // Emit top (+Z) and bottom (-Z) perforated plate faces across all sectors & O-grid rings
    for k in 0..nb {
        for r in 0..2 {
            for m in 0..perim_len {
                let a = sector_ring_v(k, r, m);
                let b = sector_ring_v(k, r + 1, m);
                let c = sector_ring_v(k, r + 1, m + 1);
                let d = sector_ring_v(k, r, m + 1);

                // Top face (+Z)
                triangles.push([top(a), top(b), top(c)]);
                triangles.push([top(a), top(c), top(d)]);
                // Bottom face (-Z)
                triangles.push([bot(a), bot(c), bot(b)]);
                triangles.push([bot(a), bot(d), bot(c)]);
            }
        }
    }

    // Outer cylindrical flange perimeter wall (+radial outward)
    for p in 0..n_ring {
        let pn = (p + 1) % n_ring;
        triangles.push([bot(p), bot(pn), top(pn)]);
        triangles.push([bot(p), top(pn), top(p)]);
    }

    // Bolt-hole cylindrical walls (outward normal points INTO each bolt hole)
    for k in 0..nb {
        for m in 0..perim_len {
            let v0 = sector_ring_v(k, 0, m);
            let v1 = sector_ring_v(k, 0, m + 1);
            triangles.push([bot(v0), top(v1), bot(v1)]);
            triangles.push([bot(v0), top(v0), top(v1)]);
        }
    }

    if !has_hub {
        // Simple flat plate flange: close inner pipe bore cylindrical wall directly
        for p in 0..n_ring {
            let pn = (p + 1) % n_ring;
            let i0 = n_ring + p;
            let i1 = n_ring + pn;
            triangles.push([bot(i0), top(i1), bot(i1)]);
            triangles.push([bot(i0), top(i0), top(i1)]);
        }
    } else {
        // Integral raised hub collar sharing the exact `n_ring` seam at r = r_hub!
        let (z_flush, z_hub_end) = if hub_extends_up {
            (z0, z1 + hub_height)
        } else {
            (z1, z0 - hub_height)
        };

        let bore_flush_base = vertices.len();
        for p in 0..n_ring {
            let ang = ((p as f64) / (ns as f64) - 0.5) * dth;
            let (sa, ca) = ang.sin_cos();
            vertices.push(Vec3(r_bore * ca, r_bore * sa, z_flush));
        }
        let bore_end_base = vertices.len();
        for p in 0..n_ring {
            let ang = ((p as f64) / (ns as f64) - 0.5) * dth;
            let (sa, ca) = ang.sin_cos();
            vertices.push(Vec3(r_bore * ca, r_bore * sa, z_hub_end));
        }
        let hub_out_end_base = vertices.len();
        for p in 0..n_ring {
            let ang = ((p as f64) / (ns as f64) - 0.5) * dth;
            let (sa, ca) = ang.sin_cos();
            vertices.push(Vec3(r_hub * ca, r_hub * sa, z_hub_end));
        }

        if hub_extends_up {
            // Flush face at z0 (-Z), hub rises from z1 to z1 + hub_height (+Z)
            for p in 0..n_ring {
                let pn = (p + 1) % n_ring;
                let plate_in_bot_0 = bot(n_ring + p);
                let plate_in_bot_1 = bot(n_ring + pn);
                let plate_in_top_0 = top(n_ring + p);
                let plate_in_top_1 = top(n_ring + pn);
                let bf0 = bore_flush_base + p;
                let bf1 = bore_flush_base + pn;
                let be0 = bore_end_base + p;
                let be1 = bore_end_base + pn;
                let he0 = hub_out_end_base + p;
                let he1 = hub_out_end_base + pn;

                // Flush bottom annulus [r_bore, r_hub] at z0 (outward -Z)
                triangles.push([bf0, plate_in_bot_1, plate_in_bot_0]);
                triangles.push([bf0, bf1, plate_in_bot_1]);
                // Hub outer cylinder [z1 -> z_hub_end] (outward +radial)
                triangles.push([plate_in_top_0, plate_in_top_1, he1]);
                triangles.push([plate_in_top_0, he1, he0]);
                // Hub top end annulus [r_bore, r_hub] at z_hub_end (outward +Z)
                triangles.push([be0, he0, he1]);
                triangles.push([be0, he1, be1]);
                // Full inner bore cylinder [z0 -> z_hub_end] (outward -radial)
                triangles.push([bf0, be1, bf1]);
                triangles.push([bf0, be0, be1]);
            }
        } else {
            // Flush face at z1 (+Z), hub extends downward from z0 to z0 - hub_height (-Z)
            for p in 0..n_ring {
                let pn = (p + 1) % n_ring;
                let plate_in_bot_0 = bot(n_ring + p);
                let plate_in_bot_1 = bot(n_ring + pn);
                let plate_in_top_0 = top(n_ring + p);
                let plate_in_top_1 = top(n_ring + pn);
                let bf0 = bore_flush_base + p;
                let bf1 = bore_flush_base + pn;
                let be0 = bore_end_base + p;
                let be1 = bore_end_base + pn;
                let he0 = hub_out_end_base + p;
                let he1 = hub_out_end_base + pn;

                // Flush top annulus [r_bore, r_hub] at z1 (outward +Z)
                triangles.push([bf0, plate_in_top_0, plate_in_top_1]);
                triangles.push([bf0, plate_in_top_1, bf1]);
                // Hub outer cylinder [z_hub_end -> z0] (outward +radial)
                triangles.push([he0, he1, plate_in_bot_1]);
                triangles.push([he0, plate_in_bot_1, plate_in_bot_0]);
                // Hub bottom end annulus [r_bore, r_hub] at z_hub_end (outward -Z)
                triangles.push([be0, he1, he0]);
                triangles.push([be0, be1, he1]);
                // Full inner bore cylinder [z_hub_end -> z1] (outward -radial)
                triangles.push([be0, bf1, be1]);
                triangles.push([be0, bf0, bf1]);
            }
        }
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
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

/// Design and verify an ASME / VDI 2230 bolted pipe/shaft flange joint and optionally generate its
/// watertight 3D assembly (lower & upper perforated flanges + optional hubs + gasket + ISO bolts, nuts & washers).
pub fn design_bolted_flange(spec: &BoltedFlangeSpec) -> CadResult<BoltedFlangeResult> {
    if spec.name.trim().is_empty() {
        return Err(CadError::InvalidParameter {
            name: "name".to_string(),
            reason: "flange name cannot be empty".to_string(),
        });
    }
    validate_positive("bore_diameter_mm", spec.bore_diameter_mm)?;
    validate_positive("outer_diameter_mm", spec.outer_diameter_mm)?;
    validate_positive("flange_thickness_mm", spec.flange_thickness_mm)?;
    validate_non_negative("hub_outer_diameter_mm", spec.hub_outer_diameter_mm)?;
    validate_non_negative("hub_height_mm", spec.hub_height_mm)?;
    validate_positive("bolt_proof_strength_mpa", spec.bolt_proof_strength_mpa)?;
    validate_positive("bolt_yield_strength_mpa", spec.bolt_yield_strength_mpa)?;
    validate_positive("bolt_youngs_modulus_mpa", spec.bolt_youngs_modulus_mpa)?;
    validate_positive("flange_youngs_modulus_mpa", spec.flange_youngs_modulus_mpa)?;
    validate_positive("flange_yield_strength_mpa", spec.flange_yield_strength_mpa)?;
    validate_positive("friction_coefficient", spec.friction_coefficient)?;
    validate_positive("nut_torque_factor", spec.nut_torque_factor)?;
    validate_non_negative("internal_pressure_mpa", spec.internal_pressure_mpa)?;
    validate_non_negative("external_axial_tension_n", spec.external_axial_tension_n)?;
    validate_non_negative("external_shear_force_n", spec.external_shear_force_n)?;
    validate_non_negative("external_torque_nm", spec.external_torque_nm)?;
    validate_non_negative(
        "external_bending_moment_nm",
        spec.external_bending_moment_nm,
    )?;

    if !(3..=MAX_FLANGE_BOLTS).contains(&spec.bolt_count) {
        return Err(CadError::InvalidParameter {
            name: "bolt_count".to_string(),
            reason: format!("bolt_count must be in [3, {MAX_FLANGE_BOLTS}]"),
        });
    }
    if !(4..=16).contains(&spec.sector_subdivisions) {
        return Err(CadError::InvalidParameter {
            name: "sector_subdivisions".to_string(),
            reason: "sector_subdivisions must be in [4, 16]".to_string(),
        });
    }
    if !spec.preload_ratio.is_finite() || spec.preload_ratio <= 0.0 || spec.preload_ratio > 1.0 {
        return Err(CadError::InvalidParameter {
            name: "preload_ratio".to_string(),
            reason: "preload_ratio must be finite and in (0.0, 1.0]".to_string(),
        });
    }
    if let Some(p_exp) = spec.explicit_bolt_preload_n {
        validate_positive("explicit_bolt_preload_n", p_exp)?;
    }

    // Validate gasket specification
    let g = &spec.gasket;
    validate_positive("gasket.inner_diameter_mm", g.inner_diameter_mm)?;
    validate_positive("gasket.outer_diameter_mm", g.outer_diameter_mm)?;
    validate_positive("gasket.thickness_mm", g.thickness_mm)?;
    validate_positive("gasket.youngs_modulus_mpa", g.youngs_modulus_mpa)?;
    validate_non_negative(
        "gasket.min_seating_pressure_mpa",
        g.min_seating_pressure_mpa,
    )?;
    validate_positive("gasket.max_crush_pressure_mpa", g.max_crush_pressure_mpa)?;
    validate_non_negative("gasket.gasket_factor_m", g.gasket_factor_m)?;
    if g.inner_diameter_mm < spec.bore_diameter_mm - 1e-9 {
        return Err(CadError::InvalidParameter {
            name: "gasket.inner_diameter_mm".to_string(),
            reason: "gasket inner diameter must be >= flange bore_diameter_mm".to_string(),
        });
    }
    if g.outer_diameter_mm <= g.inner_diameter_mm + 1e-6 {
        return Err(CadError::InvalidParameter {
            name: "gasket.outer_diameter_mm".to_string(),
            reason: "gasket outer diameter must be strictly > gasket inner diameter".to_string(),
        });
    }
    if g.max_crush_pressure_mpa <= g.min_seating_pressure_mpa {
        return Err(CadError::InvalidParameter {
            name: "gasket.max_crush_pressure_mpa".to_string(),
            reason: "gasket max_crush_pressure_mpa must exceed min_seating_pressure_mpa"
                .to_string(),
        });
    }

    let bolt_row = iso_metric_size_row(&spec.bolt_size)?;
    let d_bolt = bolt_row.nominal_diameter_mm;
    let p_bolt = bolt_row.pitch_mm;
    let clearance = match spec.bolt_hole_clearance_mm {
        Some(c) => {
            validate_positive("bolt_hole_clearance_mm", c)?;
            c
        }
        None => default_iso273_clearance(d_bolt),
    };
    let d_hole = d_bolt + clearance;

    let has_hub = spec.hub_height_mm > 1e-6;
    let hub_od = if has_hub {
        if spec.hub_outer_diameter_mm <= spec.bore_diameter_mm + 1e-6 {
            return Err(CadError::InvalidParameter {
                name: "hub_outer_diameter_mm".to_string(),
                reason: "hub_outer_diameter_mm must be > bore_diameter_mm when hub_height_mm > 0"
                    .to_string(),
            });
        }
        spec.hub_outer_diameter_mm
    } else {
        spec.bore_diameter_mm
    };

    // Determine and validate bolt circle diameter D_bc
    let inner_clear_d = g.outer_diameter_mm.max(hub_od);
    let d_bc = match spec.bolt_circle_diameter_mm {
        Some(v) => {
            validate_positive("bolt_circle_diameter_mm", v)?;
            v
        }
        None => 0.5 * (inner_clear_d + d_hole + spec.outer_diameter_mm - d_hole),
    };
    if spec.outer_diameter_mm <= spec.bore_diameter_mm + 2.0 * d_hole {
        return Err(CadError::InvalidParameter {
            name: "outer_diameter_mm".to_string(),
            reason: "outer_diameter_mm is too small to accommodate bore and bolt ring".to_string(),
        });
    }
    if d_bc - d_hole <= inner_clear_d + 1e-6 {
        return Err(CadError::InvalidParameter {
            name: "bolt_circle_diameter_mm".to_string(),
            reason: format!(
                "bolt hole inner edge (D_bc - d_hole = {:.3}) must clear gasket OD & hub OD ({inner_clear_d:.3})",
                d_bc - d_hole
            ),
        });
    }
    if d_bc + d_hole >= spec.outer_diameter_mm - 1e-6 {
        return Err(CadError::InvalidParameter {
            name: "bolt_circle_diameter_mm".to_string(),
            reason: format!(
                "bolt hole outer edge (D_bc + d_hole = {:.3}) must stay inside outer_diameter_mm ({:.3})",
                d_bc + d_hole,
                spec.outer_diameter_mm
            ),
        });
    }

    // Verify adjacent bolt holes do not overlap circumferentially
    let r_bc = 0.5 * d_bc;
    let r_hole = 0.5 * d_hole;
    let nb = spec.bolt_count;
    let chord_between_bolts = 2.0 * r_bc * (PI / (nb as f64)).sin();
    if chord_between_bolts <= d_hole + 1e-3 {
        return Err(CadError::InvalidParameter {
            name: "bolt_count".to_string(),
            reason: format!(
                "{nb} bolts of hole diameter {d_hole:.2} mm collide on D_bc = {d_bc:.2} mm"
            ),
        });
    }

    let bolt_pitch_spacing = PI * d_bc / (nb as f64);
    let wrench_clearance_ok = bolt_pitch_spacing >= 1.8 * bolt_row.across_flats_mm;

    // Exact ISO 898-1 bolt areas & preload
    let a_t = iso_bolt_tensile_stress_area(d_bolt, p_bolt)?;
    let a_s = 0.25 * PI * d_bolt * d_bolt;
    let f_proof = spec.bolt_proof_strength_mpa * a_t;
    let f_i = spec
        .explicit_bolt_preload_n
        .unwrap_or(spec.preload_ratio * f_proof);
    let f_i_total = (nb as f64) * f_i;
    let tightening_torque_nm = spec.nut_torque_factor * f_i * d_bolt * 1e-3;

    // Joint stiffnesses k_b, k_m and VDI 2230 load factor C_j = k_b / (k_b + k_m)
    let grip_len = 2.0 * spec.flange_thickness_mm + g.thickness_mm;
    let k_b = a_t * spec.bolt_youngs_modulus_mpa / grip_len;

    let gasket_area = 0.25 * PI * (g.outer_diameter_mm.powi(2) - g.inner_diameter_mm.powi(2));
    let gasket_area_per_bolt = gasket_area / (nb as f64);

    let flange_annulus_per_bolt =
        (0.25 * PI * (spec.outer_diameter_mm.powi(2) - spec.bore_diameter_mm.powi(2))
            / (nb as f64)
            - 0.25 * PI * d_hole * d_hole)
            .max(0.25 * PI * d_bolt * d_bolt);
    let frustum_outer_d = 1.5 * d_bolt + 0.5 * grip_len;
    let frustum_area = (0.25 * PI * (frustum_outer_d * frustum_outer_d - d_hole * d_hole)).max(a_s);
    let a_m_flange = flange_annulus_per_bolt.min(frustum_area);

    let compliance_flange =
        (2.0 * spec.flange_thickness_mm) / (spec.flange_youngs_modulus_mpa * a_m_flange);
    let compliance_gasket = g.thickness_mm / (g.youngs_modulus_mpa * gasket_area_per_bolt);
    let k_m = 1.0 / (compliance_flange + compliance_gasket);
    let c_joint = k_b / (k_b + k_m);

    // Separating forces: hydrostatic pressure end force + external tension + overturning moment
    let g_eff = 0.5 * (g.inner_diameter_mm + g.outer_diameter_mm);
    let f_hydrostatic = spec.internal_pressure_mpa * 0.25 * PI * g_eff * g_eff;
    let total_axial_sep = f_hydrostatic + spec.external_axial_tension_n;
    let bending_bolt_increment =
        4.0 * (spec.external_bending_moment_nm * 1_000.0) / ((nb as f64) * d_bc);
    let peak_axial_per_bolt = total_axial_sep / (nb as f64) + bending_bolt_increment;

    // Operating bolt force & residual gasket clamp force
    let f_bolt_oper = f_i + c_joint * peak_axial_per_bolt;
    let f_clamp_resid = f_i - (1.0 - c_joint) * peak_axial_per_bolt;

    // Gasket seating & operating pressure checks
    let p_g_seat = f_i_total / gasket_area;
    let total_resid_clamp = f_i_total - (1.0 - c_joint) * total_axial_sep;
    let p_g_oper = total_resid_clamp / gasket_area;
    let p_g_req_oper = g.gasket_factor_m * spec.internal_pressure_mpa;

    let gasket_seated = p_g_seat >= g.min_seating_pressure_mpa - 1e-9;
    let gasket_not_crushed = p_g_seat <= g.max_crush_pressure_mpa + 1e-9;
    let gasket_operating_seal_ok = p_g_oper >= p_g_req_oper - 1e-9 && f_clamp_resid > 0.0;

    let sep_sf = if peak_axial_per_bolt > 1e-12 {
        Some(f_i / ((1.0 - c_joint) * peak_axial_per_bolt))
    } else {
        None
    };

    // Bolt tensile, shear, and combined von Mises stress checks
    let sigma_b = f_bolt_oper / a_t;
    let v_direct_per_bolt = spec.external_shear_force_n / (nb as f64);
    let v_torque_per_bolt = 2.0 * (spec.external_torque_nm * 1_000.0) / ((nb as f64) * d_bc);
    let v_bolt = v_direct_per_bolt + v_torque_per_bolt;
    let tau_b = v_bolt / a_t;
    let sigma_vm = (sigma_b * sigma_b + 3.0 * tau_b * tau_b).sqrt();

    let bolt_proof_sf = spec.bolt_proof_strength_mpa / sigma_vm.max(1e-12);
    let bolt_yield_sf = spec.bolt_yield_strength_mpa / sigma_vm.max(1e-12);
    let bolt_shear_sf = if tau_b > 1e-12 {
        Some((spec.bolt_yield_strength_mpa / 3.0_f64.sqrt()) / tau_b)
    } else {
        None
    };
    let bolt_load_sf = if peak_axial_per_bolt > 1e-12 {
        Some((f_proof - f_i) / (c_joint * peak_axial_per_bolt))
    } else {
        None
    };

    let total_shear =
        spec.external_shear_force_n + 2.0 * (spec.external_torque_nm * 1_000.0) / d_bc;
    let slip_sf = if total_shear > 1e-12 {
        let slip_capacity = spec.friction_coefficient * total_resid_clamp.max(0.0);
        Some(slip_capacity / total_shear)
    } else {
        None
    };

    // Exact analytical single-flange volume
    let r_bore = 0.5 * spec.bore_diameter_mm;
    let r_outer = 0.5 * spec.outer_diameter_mm;
    let r_hub = 0.5 * hub_od;
    let plate_vol = (PI * (r_outer * r_outer - r_bore * r_bore)
        - (nb as f64) * PI * r_hole * r_hole)
        * spec.flange_thickness_mm;
    let hub_vol = if has_hub {
        PI * (r_hub * r_hub - r_bore * r_bore) * spec.hub_height_mm
    } else {
        0.0
    };
    let analytical_flange_vol = plate_vol + hub_vol;

    let (
        lower_mesh,
        upper_mesh,
        gasket_mesh,
        combined_mesh,
        assembly,
        lower_vol,
        lower_euler,
        upper_euler,
        gasket_euler,
        all_wt,
        total_tris,
    ) = if spec.build_3d_assembly {
        let tf = spec.flange_thickness_mm;
        let tg = g.thickness_mm;
        let ns = spec.sector_subdivisions;

        let lower = build_perforated_flange_mesh(
            r_bore,
            r_hub,
            spec.hub_height_mm,
            false,
            r_outer,
            r_bc,
            r_hole,
            nb,
            -tf,
            0.0,
            ns,
        )?;
        let upper = build_perforated_flange_mesh(
            r_bore,
            r_hub,
            spec.hub_height_mm,
            true,
            r_outer,
            r_bc,
            r_hole,
            nb,
            tg,
            tg + tf,
            ns,
        )?;
        let gasket_m = build_annular_ring(
            0.5 * g.inner_diameter_mm,
            0.5 * g.outer_diameter_mm,
            0.0,
            tg,
            (nb * ns).max(24),
        )?;

        let m_low = analyze_mesh(&lower);
        let m_up = analyze_mesh(&upper);
        let m_gask = analyze_mesh(&gasket_m);
        let mut wt_all = m_low.watertight && m_up.watertight && m_gask.watertight;

        let w_thick = if spec.include_washers {
            bolt_row.washer_thickness_mm
        } else {
            0.0
        };
        let shank_len = grip_len + 2.0 * w_thick + bolt_row.nut_height_mm + 2.0 * p_bolt;
        let (base_bolt, _) = make_iso4017_hex_bolt(&Iso4017HexBoltSpec {
            size: bolt_row.designation.to_string(),
            length_mm: shank_len,
            tip_chamfer_mm: None,
            segments: 24,
        })?;
        let (base_nut, _) = make_iso4032_hex_nut(&Iso4032HexNutSpec {
            size: bolt_row.designation.to_string(),
            clearance_bore: true,
            segments: 24,
        })?;
        let base_washer = if spec.include_washers {
            Some(
                make_iso7089_washer(&Iso7089WasherSpec {
                    size: bolt_row.designation.to_string(),
                    segments: 24,
                })?
                .0,
            )
        } else {
            None
        };

        wt_all = wt_all
            && analyze_mesh(&base_bolt).watertight
            && analyze_mesh(&base_nut).watertight
            && base_washer
                .as_ref()
                .is_none_or(|w| analyze_mesh(w).watertight);

        let mut all_parts = Vec::with_capacity(3 + nb * if spec.include_washers { 4 } else { 2 });
        all_parts.push(lower.clone());
        all_parts.push(upper.clone());
        all_parts.push(gasket_m.clone());

        let mut asm = Assembly::new(&spec.name);
        asm.add_part_with_meta(
            "lower_flange",
            lower.clone(),
            true,
            Transform3D::identity(),
            "Steel_Flange".to_string(),
            7.85,
            1,
            Some("FLANGE-LOWER".to_string()),
        )?;
        asm.add_part_with_meta(
            "gasket",
            gasket_m.clone(),
            true,
            Transform3D::identity(),
            "Gasket_Fiber".to_string(),
            1.60,
            1,
            Some("GASKET-RING".to_string()),
        )?;
        asm.add_part_with_meta(
            "upper_flange",
            upper.clone(),
            true,
            Transform3D::identity(),
            "Steel_Flange".to_string(),
            7.85,
            1,
            Some("FLANGE-UPPER".to_string()),
        )?;

        let bolt_z = -tf - w_thick;
        let nut_z = tg + tf + w_thick;
        for k in 0..nb {
            let ang = 2.0 * PI * (k as f64) / (nb as f64);
            let bx = r_bc * ang.cos();
            let by = r_bc * ang.sin();

            let b_mesh = translate_mesh(base_bolt.clone(), bx, by, bolt_z);
            let n_mesh = translate_mesh(base_nut.clone(), bx, by, nut_z);
            all_parts.push(b_mesh.clone());
            all_parts.push(n_mesh.clone());

            asm.add_part_with_meta(
                format!("bolt_{k}"),
                b_mesh,
                true,
                Transform3D::identity(),
                "Steel_8_8".to_string(),
                7.85,
                1,
                Some(format!("ISO4017-{}", bolt_row.designation)),
            )?;
            asm.add_part_with_meta(
                format!("nut_{k}"),
                n_mesh,
                true,
                Transform3D::identity(),
                "Steel_8_8".to_string(),
                7.85,
                1,
                Some(format!("ISO4032-{}", bolt_row.designation)),
            )?;

            if let Some(ref w) = base_washer {
                let w_bot = translate_mesh(w.clone(), bx, by, -tf - w_thick);
                let w_top = translate_mesh(w.clone(), bx, by, tg + tf);
                all_parts.push(w_bot.clone());
                all_parts.push(w_top.clone());
                asm.add_part_with_meta(
                    format!("washer_bot_{k}"),
                    w_bot,
                    true,
                    Transform3D::identity(),
                    "Steel_Washer".to_string(),
                    7.85,
                    1,
                    Some(format!("ISO7089-{}", bolt_row.designation)),
                )?;
                asm.add_part_with_meta(
                    format!("washer_top_{k}"),
                    w_top,
                    true,
                    Transform3D::identity(),
                    "Steel_Washer".to_string(),
                    7.85,
                    1,
                    Some(format!("ISO7089-{}", bolt_row.designation)),
                )?;
            }
        }

        let combined = merge_meshes(&all_parts);
        let m_comb = analyze_mesh(&combined);
        wt_all = wt_all && m_comb.watertight;

        (
            Some(lower),
            Some(upper),
            Some(gasket_m),
            Some(combined),
            Some(asm),
            Some(m_low.volume),
            Some(m_low.euler_characteristic),
            Some(m_up.euler_characteristic),
            Some(m_gask.euler_characteristic),
            wt_all,
            m_comb.triangle_count,
        )
    } else {
        (
            None, None, None, None, None, None, None, None, None, false, 0,
        )
    };

    let sep_ok = sep_sf.is_none_or(|sf| sf > 1.0);
    let bolt_ok = bolt_proof_sf >= 1.0 && bolt_yield_sf >= 1.0;
    let joint_safe = gasket_seated
        && gasket_not_crushed
        && gasket_operating_seal_ok
        && sep_ok
        && bolt_ok
        && wrench_clearance_ok;

    Ok(BoltedFlangeResult {
        report: BoltedFlangeReport {
            name: spec.name.clone(),
            bore_diameter_mm: spec.bore_diameter_mm,
            outer_diameter_mm: spec.outer_diameter_mm,
            flange_thickness_mm: spec.flange_thickness_mm,
            hub_outer_diameter_mm: hub_od,
            hub_height_mm: spec.hub_height_mm,
            bolt_circle_diameter_mm: d_bc,
            bolt_count: nb,
            bolt_size: bolt_row.designation.to_string(),
            bolt_nominal_diameter_mm: d_bolt,
            bolt_pitch_mm: p_bolt,
            bolt_hole_diameter_mm: d_hole,
            bolt_tensile_area_mm2: a_t,
            bolt_shank_area_mm2: a_s,
            bolt_pitch_spacing_mm: bolt_pitch_spacing,
            wrench_clearance_ok,
            grip_length_mm: grip_len,
            bolt_stiffness_n_per_mm: k_b,
            member_stiffness_n_per_mm: k_m,
            joint_stiffness_factor_c: c_joint,
            bolt_proof_load_n: f_proof,
            bolt_preload_n: f_i,
            total_preload_n: f_i_total,
            tightening_torque_nm,
            gasket_area_mm2: gasket_area,
            gasket_effective_diameter_mm: g_eff,
            hydrostatic_end_force_n: f_hydrostatic,
            total_axial_separating_force_n: total_axial_sep,
            peak_axial_load_per_bolt_n: peak_axial_per_bolt,
            operating_bolt_tension_n: f_bolt_oper,
            residual_clamp_per_bolt_n: f_clamp_resid,
            gasket_seating_pressure_mpa: p_g_seat,
            gasket_operating_pressure_mpa: p_g_oper,
            gasket_required_operating_pressure_mpa: p_g_req_oper,
            gasket_seated,
            gasket_not_crushed,
            gasket_operating_seal_ok,
            separation_safety_factor: sep_sf,
            bolt_tensile_stress_mpa: sigma_b,
            bolt_shear_force_n: v_bolt,
            bolt_shear_stress_mpa: tau_b,
            bolt_von_mises_stress_mpa: sigma_vm,
            bolt_proof_safety_factor: bolt_proof_sf,
            bolt_yield_safety_factor: bolt_yield_sf,
            bolt_shear_safety_factor: bolt_shear_sf,
            bolt_load_safety_factor: bolt_load_sf,
            slip_safety_factor: slip_sf,
            analytical_single_flange_volume_mm3: analytical_flange_vol,
            lower_flange_volume_mm3: lower_vol,
            lower_flange_euler: lower_euler,
            upper_flange_euler: upper_euler,
            gasket_euler,
            all_components_watertight: all_wt,
            total_triangle_count: total_tris,
            joint_safe,
        },
        lower_flange_mesh: lower_mesh,
        upper_flange_mesh: upper_mesh,
        gasket_mesh,
        combined_mesh,
        assembly,
    })
}

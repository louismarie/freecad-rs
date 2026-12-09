use crate::error::{CadError, CadResult};
use crate::math::Vec3;
use crate::mesh::TriangleMesh;
use crate::section::{analyze_mesh_section, CrossSectionProperties, SectionPlane};
use serde::{Deserialize, Serialize};

/// Engineering material mechanical & physical properties (SI/mm units: MPa = N/mm^2, g/cm^3).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct MaterialProperties {
    pub name: String,
    /// Young's elastic modulus `E` (MPa = N/mm^2).
    pub youngs_modulus_mpa: f64,
    /// Tensile/bending yield strength `sigma_y` (MPa).
    pub yield_strength_mpa: f64,
    /// Ultimate tensile strength `sigma_uts` (MPa).
    pub ultimate_strength_mpa: f64,
    /// Mass density `rho` (g/cm^3).
    pub density_g_cm3: f64,
    /// Poisson's ratio `nu`.
    pub poissons_ratio: f64,
}

impl MaterialProperties {
    pub fn validate(&self) -> CadResult<()> {
        for (field, val) in [
            ("youngs_modulus_mpa", self.youngs_modulus_mpa),
            ("yield_strength_mpa", self.yield_strength_mpa),
            ("ultimate_strength_mpa", self.ultimate_strength_mpa),
            ("density_g_cm3", self.density_g_cm3),
        ] {
            if !val.is_finite() || val <= 0.0 {
                return Err(CadError::InvalidParameter {
                    name: format!("material.{field}"),
                    reason: "must be finite and > 0".to_string(),
                });
            }
        }
        if !self.poissons_ratio.is_finite()
            || self.poissons_ratio <= -1.0
            || self.poissons_ratio >= 0.5
        {
            return Err(CadError::InvalidParameter {
                name: "material.poissons_ratio".to_string(),
                reason: "must be in (-1.0, 0.5)".to_string(),
            });
        }
        Ok(())
    }
}

/// Built-in engineering materials library (metals + additive polymers).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
pub enum MaterialPreset {
    #[serde(rename = "Al_6061_T6")]
    Al6061T6,
    #[serde(rename = "Steel_1018")]
    Steel1018,
    #[serde(rename = "Steel_4140")]
    Steel4140,
    #[serde(rename = "Ti_6Al_4V")]
    Ti6Al4V,
    #[serde(rename = "PLA")]
    Pla,
    #[serde(rename = "PETG")]
    Petg,
    #[serde(rename = "ABS")]
    Abs,
}

impl MaterialPreset {
    pub fn properties(self) -> MaterialProperties {
        match self {
            MaterialPreset::Al6061T6 => MaterialProperties {
                name: "Al_6061_T6".to_string(),
                youngs_modulus_mpa: 68_900.0,
                yield_strength_mpa: 276.0,
                ultimate_strength_mpa: 310.0,
                density_g_cm3: 2.70,
                poissons_ratio: 0.33,
            },
            MaterialPreset::Steel1018 => MaterialProperties {
                name: "Steel_1018".to_string(),
                youngs_modulus_mpa: 205_000.0,
                yield_strength_mpa: 370.0,
                ultimate_strength_mpa: 440.0,
                density_g_cm3: 7.87,
                poissons_ratio: 0.29,
            },
            MaterialPreset::Steel4140 => MaterialProperties {
                name: "Steel_4140".to_string(),
                youngs_modulus_mpa: 205_000.0,
                yield_strength_mpa: 655.0,
                ultimate_strength_mpa: 1_020.0,
                density_g_cm3: 7.85,
                poissons_ratio: 0.29,
            },
            MaterialPreset::Ti6Al4V => MaterialProperties {
                name: "Ti_6Al_4V".to_string(),
                youngs_modulus_mpa: 113_800.0,
                yield_strength_mpa: 880.0,
                ultimate_strength_mpa: 950.0,
                density_g_cm3: 4.43,
                poissons_ratio: 0.342,
            },
            MaterialPreset::Pla => MaterialProperties {
                name: "PLA".to_string(),
                youngs_modulus_mpa: 3_500.0,
                yield_strength_mpa: 60.0,
                ultimate_strength_mpa: 65.0,
                density_g_cm3: 1.24,
                poissons_ratio: 0.36,
            },
            MaterialPreset::Petg => MaterialProperties {
                name: "PETG".to_string(),
                youngs_modulus_mpa: 2_100.0,
                yield_strength_mpa: 50.0,
                ultimate_strength_mpa: 53.0,
                density_g_cm3: 1.27,
                poissons_ratio: 0.37,
            },
            MaterialPreset::Abs => MaterialProperties {
                name: "ABS".to_string(),
                youngs_modulus_mpa: 2_300.0,
                yield_strength_mpa: 40.0,
                ultimate_strength_mpa: 45.0,
                density_g_cm3: 1.04,
                poissons_ratio: 0.35,
            },
        }
    }

    pub fn parse_name(name: &str) -> CadResult<Self> {
        let key: String = name
            .trim()
            .chars()
            .filter(|c| !matches!(c, '_' | '-' | ' '))
            .map(|c| c.to_ascii_lowercase())
            .collect();
        match key.as_str() {
            "al6061t6" | "al6061" | "aluminum6061t6" | "aluminium6061t6" => {
                Ok(MaterialPreset::Al6061T6)
            }
            "steel1018" | "aisi1018" | "1018" => Ok(MaterialPreset::Steel1018),
            "steel4140" | "aisi4140" | "4140" => Ok(MaterialPreset::Steel4140),
            "ti6al4v" | "ti64" | "titanium" | "grade5ti" => Ok(MaterialPreset::Ti6Al4V),
            "pla" => Ok(MaterialPreset::Pla),
            "petg" => Ok(MaterialPreset::Petg),
            "abs" => Ok(MaterialPreset::Abs),
            _ => Err(CadError::InvalidParameter {
                name: "material".to_string(),
                reason: format!(
                    "unknown material `{name}` (available: Al_6061_T6, Steel_1018, Steel_4140, Ti_6Al_4V, PLA, PETG, ABS)"
                ),
            }),
        }
    }
}

/// Look up a built-in material by name (case- and separator-insensitive).
pub fn material_by_name(name: &str) -> CadResult<MaterialProperties> {
    Ok(MaterialPreset::parse_name(name)?.properties())
}

/// List all built-in engineering materials in deterministic order.
pub fn builtin_materials() -> Vec<MaterialProperties> {
    vec![
        MaterialPreset::Al6061T6.properties(),
        MaterialPreset::Steel1018.properties(),
        MaterialPreset::Steel4140.properties(),
        MaterialPreset::Ti6Al4V.properties(),
        MaterialPreset::Pla.properties(),
        MaterialPreset::Petg.properties(),
        MaterialPreset::Abs.properties(),
    ]
}

/// Euler-Bernoulli static beam support and loading configuration.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum BeamSupportCase {
    /// Fixed at `x = 0`, free at `x = L`, concentrated transverse tip load `P` (N) at `x = L`.
    CantileverTipLoad,
    /// Fixed at `x = 0`, free at `x = L`, uniformly distributed load `w` (N/mm) over `L`.
    CantileverUdl,
    /// Pinned at `x = 0` and `x = L`, concentrated transverse load `P` (N) at midspan `x = L/2`.
    SimplySupportedMidpoint,
    /// Pinned at `x = 0` and `x = L`, uniformly distributed load `w` (N/mm) over `L`.
    SimplySupportedUdl,
}

impl BeamSupportCase {
    pub fn parse_str(s: &str) -> CadResult<Self> {
        let key: String = s
            .trim()
            .chars()
            .filter(|c| !matches!(c, '_' | '-' | ' '))
            .map(|c| c.to_ascii_lowercase())
            .collect();
        match key.as_str() {
            "cantilevertip" | "cantilevertipload" | "cantileverpoint" | "cantilever" => {
                Ok(BeamSupportCase::CantileverTipLoad)
            }
            "cantileverudl" | "cantileverdistributed" => Ok(BeamSupportCase::CantileverUdl),
            "simplysupportedmid"
            | "simplysupportedmidpoint"
            | "simplysupportedpoint"
            | "simplemid"
            | "simplepoint" => Ok(BeamSupportCase::SimplySupportedMidpoint),
            "simplysupportedudl" | "simpleudl" | "simplysupporteddistributed" => {
                Ok(BeamSupportCase::SimplySupportedUdl)
            }
            _ => Err(CadError::InvalidParameter {
                name: "support".to_string(),
                reason: format!(
                    "unknown beam support case `{s}` (use cantilever-tip, cantilever-udl, simply-supported-mid, simply-supported-udl)"
                ),
            }),
        }
    }
}

/// Cross-section neutral bending axis selection.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum BendingAxis {
    /// Bending about local centroidal U-axis (`Ix`, `Sx`) — load acts along V.
    #[default]
    X,
    /// Bending about local centroidal V-axis (`Iy`, `Sy`) — load acts along U.
    Y,
    /// Bending about the major principal axis (`I_max`).
    MajorPrincipal,
    /// Bending about the minor principal axis (`I_min`).
    MinorPrincipal,
}

impl BendingAxis {
    pub fn parse_str(s: &str) -> CadResult<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "x" | "u" | "ix" => Ok(BendingAxis::X),
            "y" | "v" | "iy" => Ok(BendingAxis::Y),
            "major" | "major_principal" | "imax" | "strong" => Ok(BendingAxis::MajorPrincipal),
            "minor" | "minor_principal" | "imin" | "weak" => Ok(BendingAxis::MinorPrincipal),
            other => Err(CadError::InvalidParameter {
                name: "axis".to_string(),
                reason: format!("unknown bending axis `{other}` (use x, y, major, or minor)"),
            }),
        }
    }
}

fn default_required_sf() -> f64 {
    1.5
}

/// Input specification for Euler-Bernoulli static beam stress & deflection analysis.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BeamLoadSpec {
    pub support: BeamSupportCase,
    /// Beam span length `L` in mm. If `None` during mesh analysis, inferred from mesh extent along
    /// the section plane normal.
    #[serde(default)]
    pub span_length_mm: Option<f64>,
    /// Applied transverse load magnitude:
    /// - For `CantileverTipLoad` / `SimplySupportedMidpoint`: concentrated force `P` in Newtons (N).
    /// - For `CantileverUdl` / `SimplySupportedUdl`: distributed load intensity `w` in N/mm.
    pub load_value: f64,
    /// Optional axial force `F_axial` in Newtons (positive = tension, negative = compression).
    #[serde(default)]
    pub axial_load_n: f64,
    /// Cross-section neutral bending axis (default `X`, using `Ix` and `Sx`).
    #[serde(default)]
    pub bending_axis: BendingAxis,
    /// Minimum acceptable yield safety factor (default `1.5`).
    #[serde(default = "default_required_sf")]
    pub required_safety_factor: f64,
}

/// Complete Euler-Bernoulli beam stress, deflection, and safety-factor report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BeamStressReport {
    pub material: MaterialProperties,
    pub support: BeamSupportCase,
    pub bending_axis: BendingAxis,
    pub span_length_mm: f64,
    pub cross_section_area_mm2: f64,
    /// Second moment of area `I` about chosen neutral axis (mm^4).
    pub effective_moment_of_inertia_mm4: f64,
    /// Elastic section modulus `S = I / c_max` (mm^3).
    pub effective_section_modulus_mm3: f64,
    /// Distance from neutral axis to extreme fiber `c_max` (mm).
    pub extreme_fiber_distance_mm: f64,
    /// Total transverse applied force (`P` for point loads, `w * L` for UDL) in Newtons.
    pub total_transverse_load_n: f64,
    /// Applied axial force in Newtons.
    pub axial_load_n: f64,
    /// Maximum internal shear force `V_max` (N).
    pub max_shear_force_n: f64,
    /// Maximum internal bending moment `M_max` (N*mm).
    pub max_bending_moment_n_mm: f64,
    /// Maximum extreme-fiber bending stress `sigma_b = M_max * c / I` (MPa).
    pub max_bending_stress_mpa: f64,
    /// Uniform axial normal stress `sigma_a = F_axial / A` (MPa).
    pub axial_stress_mpa: f64,
    /// Peak combined normal stress `sigma_max = sigma_b + |sigma_a|` (MPa).
    pub max_combined_stress_mpa: f64,
    /// Maximum static transverse deflection `delta_max` (mm).
    pub max_deflection_mm: f64,
    /// Maximum end/tip elastic rotation slope `theta_max` (radians).
    pub max_slope_rad: f64,
    /// Span-to-deflection stiffness ratio `L / delta_max` (e.g., 360 means `L/360`).
    pub deflection_span_ratio: f64,
    /// Yield safety factor `SF = sigma_yield / sigma_max`.
    pub safety_factor_yield: f64,
    /// Ultimate safety factor `SF_u = sigma_uts / sigma_max`.
    pub safety_factor_ultimate: f64,
    pub required_safety_factor: f64,
    pub passes_yield: bool,
    /// Prismatic beam mass `A * L * rho` (grams).
    pub beam_mass_g: f64,
    /// Gravitational self-weight `m * g` (Newtons).
    pub self_weight_n: f64,
    pub section: CrossSectionProperties,
}

fn select_section_bending_props(
    sec: &CrossSectionProperties,
    axis: BendingAxis,
) -> CadResult<(f64, f64, f64)> {
    let (i_val, c_max) = match axis {
        BendingAxis::X => {
            let cy = sec.centroid[1];
            let c = (sec.bbox_max[1] - cy)
                .abs()
                .max((cy - sec.bbox_min[1]).abs());
            (sec.ix, c)
        }
        BendingAxis::Y => {
            let cx = sec.centroid[0];
            let c = (sec.bbox_max[0] - cx)
                .abs()
                .max((cx - sec.bbox_min[0]).abs());
            (sec.iy, c)
        }
        BendingAxis::MajorPrincipal | BendingAxis::MinorPrincipal => {
            let theta = sec.principal_angle_deg.to_radians();
            // Principal axis angle rotates U -> U' by theta; minor bends about V' (theta + pi/2)
            let axis_angle = match axis {
                BendingAxis::MajorPrincipal => theta,
                _ => theta + std::f64::consts::FRAC_PI_2,
            };
            let (s, c_ang) = axis_angle.sin_cos();
            let cx = sec.centroid[0];
            let cy = sec.centroid[1];
            let mut c_dist = 0.0_f64;
            for contour in &sec.contours {
                for p in &contour.points {
                    let dx = p.0 - cx;
                    let dy = p.1 - cy;
                    // Perpendicular distance to neutral axis rotated by axis_angle
                    let perp = (-dx * s + dy * c_ang).abs();
                    c_dist = c_dist.max(perp);
                }
            }
            let i = match axis {
                BendingAxis::MajorPrincipal => sec.i_max,
                _ => sec.i_min,
            };
            (i, c_dist)
        }
    };

    if !i_val.is_finite() || i_val <= 1e-12 {
        return Err(CadError::InvalidGeometry(
            "cross-section second moment of area I is zero or invalid".to_string(),
        ));
    }
    if !c_max.is_finite() || c_max <= 1e-12 {
        return Err(CadError::InvalidGeometry(
            "cross-section extreme fiber distance c is zero or invalid".to_string(),
        ));
    }
    let s_val = i_val / c_max;
    Ok((i_val, s_val, c_max))
}

/// Solve closed-form Euler-Bernoulli beam bending & axial stress from precomputed cross-section
/// properties and engineering material data.
pub fn analyze_beam_from_section(
    section: &CrossSectionProperties,
    material: &MaterialProperties,
    spec: &BeamLoadSpec,
) -> CadResult<BeamStressReport> {
    material.validate()?;

    let span = spec
        .span_length_mm
        .ok_or_else(|| CadError::InvalidParameter {
            name: "span_length_mm".to_string(),
            reason: "span_length_mm is required when analyzing from a 2D cross-section".to_string(),
        })?;
    if !span.is_finite() || span <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "span_length_mm".to_string(),
            reason: "span_length_mm must be finite and > 0".to_string(),
        });
    }
    if !spec.load_value.is_finite() || spec.load_value < 0.0 {
        return Err(CadError::InvalidParameter {
            name: "load_value".to_string(),
            reason: "load_value must be finite and >= 0".to_string(),
        });
    }
    if !spec.axial_load_n.is_finite() {
        return Err(CadError::InvalidParameter {
            name: "axial_load_n".to_string(),
            reason: "axial_load_n must be finite".to_string(),
        });
    }
    if spec.load_value <= 0.0 && spec.axial_load_n.abs() <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "load_value".to_string(),
            reason: "at least one of transverse load_value or axial_load_n must be non-zero"
                .to_string(),
        });
    }
    if !spec.required_safety_factor.is_finite() || spec.required_safety_factor <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "required_safety_factor".to_string(),
            reason: "required_safety_factor must be finite and > 0".to_string(),
        });
    }
    if !section.area.is_finite() || section.area <= 1e-10 {
        return Err(CadError::InvalidGeometry(
            "cross-section area must be positive".to_string(),
        ));
    }

    let (i_eff, s_eff, c_max) = select_section_bending_props(section, spec.bending_axis)?;
    let e = material.youngs_modulus_mpa;
    let ei = e * i_eff;

    // Exact closed-form Roark / Timoshenko Euler-Bernoulli beam formulas
    let (total_load, v_max, m_max, delta_max, slope_max) = match spec.support {
        BeamSupportCase::CantileverTipLoad => {
            let p = spec.load_value;
            (
                p,
                p,
                p * span,
                p * span.powi(3) / (3.0 * ei),
                p * span.powi(2) / (2.0 * ei),
            )
        }
        BeamSupportCase::CantileverUdl => {
            let w = spec.load_value;
            (
                w * span,
                w * span,
                0.5 * w * span.powi(2),
                w * span.powi(4) / (8.0 * ei),
                w * span.powi(3) / (6.0 * ei),
            )
        }
        BeamSupportCase::SimplySupportedMidpoint => {
            let p = spec.load_value;
            (
                p,
                0.5 * p,
                0.25 * p * span,
                p * span.powi(3) / (48.0 * ei),
                p * span.powi(2) / (16.0 * ei),
            )
        }
        BeamSupportCase::SimplySupportedUdl => {
            let w = spec.load_value;
            (
                w * span,
                0.5 * w * span,
                w * span.powi(2) / 8.0,
                5.0 * w * span.powi(4) / (384.0 * ei),
                w * span.powi(3) / (24.0 * ei),
            )
        }
    };

    let sigma_b = m_max * c_max / i_eff;
    let sigma_a = spec.axial_load_n / section.area;
    let sigma_max = sigma_b + sigma_a.abs();

    let sf_yield = if sigma_max > 1e-15 {
        material.yield_strength_mpa / sigma_max
    } else {
        1e9
    };
    let sf_ult = if sigma_max > 1e-15 {
        material.ultimate_strength_mpa / sigma_max
    } else {
        1e9
    };
    let deflection_span_ratio = if delta_max > 1e-15 {
        span / delta_max
    } else {
        0.0
    };

    let beam_mass_g = section.area * span * material.density_g_cm3 * 1e-3;
    let self_weight_n = beam_mass_g * 1e-3 * 9.80665;

    Ok(BeamStressReport {
        material: material.clone(),
        support: spec.support,
        bending_axis: spec.bending_axis,
        span_length_mm: span,
        cross_section_area_mm2: section.area,
        effective_moment_of_inertia_mm4: i_eff,
        effective_section_modulus_mm3: s_eff,
        extreme_fiber_distance_mm: c_max,
        total_transverse_load_n: total_load,
        axial_load_n: spec.axial_load_n,
        max_shear_force_n: v_max,
        max_bending_moment_n_mm: m_max,
        max_bending_stress_mpa: sigma_b,
        axial_stress_mpa: sigma_a,
        max_combined_stress_mpa: sigma_max,
        max_deflection_mm: delta_max,
        max_slope_rad: slope_max,
        deflection_span_ratio,
        safety_factor_yield: sf_yield,
        safety_factor_ultimate: sf_ult,
        required_safety_factor: spec.required_safety_factor,
        passes_yield: sf_yield >= spec.required_safety_factor,
        beam_mass_g,
        self_weight_n,
        section: section.clone(),
    })
}

/// Extract exact 3D mesh cross-section on `plane`, infer beam span length along the plane normal
/// if `spec.span_length_mm` is `None`, and compute full Euler-Bernoulli stress & deflection.
pub fn analyze_mesh_beam_stress(
    mesh: &TriangleMesh,
    plane: &SectionPlane,
    material: &MaterialProperties,
    spec: &BeamLoadSpec,
) -> CadResult<BeamStressReport> {
    let section = analyze_mesh_section(mesh, plane)?;
    let mut resolved = spec.clone();
    if resolved.span_length_mm.is_none() {
        let n = Vec3(
            section.plane_normal[0],
            section.plane_normal[1],
            section.plane_normal[2],
        );
        let mut min_p = f64::INFINITY;
        let mut max_p = f64::NEG_INFINITY;
        for &v in &mesh.vertices {
            if v.is_finite() {
                let d = v.dot(n);
                min_p = min_p.min(d);
                max_p = max_p.max(d);
            }
        }
        let inferred = max_p - min_p;
        if !inferred.is_finite() || inferred <= 1e-6 {
            return Err(CadError::InvalidGeometry(
                "could not infer positive beam span length along section plane normal".to_string(),
            ));
        }
        resolved.span_length_mm = Some(inferred);
    }
    analyze_beam_from_section(&section, material, &resolved)
}

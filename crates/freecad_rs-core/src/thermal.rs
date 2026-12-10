use crate::error::{CadError, CadResult};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// Maximum layers allowed in 1D composite wall or cylindrical pipe networks.
pub const MAX_THERMAL_LAYERS: usize = 256;
/// Maximum total nodes allowed in a 2D steady-state thermal grid.
pub const MAX_THERMAL_2D_GRID_NODES: usize = 4_096;
/// Maximum total nodes allowed in a 3D steady-state thermal grid.
pub const MAX_THERMAL_3D_GRID_NODES: usize = 8_000;

fn validate_pos(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() || v <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: format!("must be finite and > 0, got {v}"),
        });
    }
    Ok(())
}

fn validate_finite(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: format!("must be finite, got {v}"),
        });
    }
    Ok(())
}

/// One layer in a 1D composite wall (optionally with a parallel thermal bridge branch).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct WallLayerSpec {
    pub name: String,
    /// Layer thickness `L` in meters.
    pub thickness_m: f64,
    /// Thermal conductivity `k` in `W/(m*K)`.
    pub conductivity_w_mk: f64,
    /// Optional parallel material conductivity `k_par` (e.g. structural studs across insulation).
    #[serde(default)]
    pub parallel_conductivity_w_mk: Option<f64>,
    /// Area fraction in `(0, 1)` occupied by the parallel material (used when `parallel_conductivity_w_mk` is set).
    #[serde(default)]
    pub parallel_area_fraction: Option<f64>,
}

/// 1D steady-state composite wall thermal resistance network specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CompositeWallSpec {
    pub name: String,
    /// Cross-sectional wall area `A` (`m^2`).
    pub area_m2: f64,
    /// Hot-side temperature (fluid ambient if `h_hot_w_m2k` is `Some`, otherwise surface temp), in °C (or K).
    pub t_hot_c: f64,
    /// Cold-side temperature (fluid ambient if `h_cold_w_m2k` is `Some`, otherwise surface temp), in °C (or K).
    pub t_cold_c: f64,
    /// Optional hot-side convective heat transfer coefficient `h_hot` (`W/(m^2*K)`).
    #[serde(default)]
    pub h_hot_w_m2k: Option<f64>,
    /// Optional cold-side convective heat transfer coefficient `h_cold` (`W/(m^2*K)`).
    #[serde(default)]
    pub h_cold_w_m2k: Option<f64>,
    /// Ordered series wall layers from hot side to cold side.
    pub layers: Vec<WallLayerSpec>,
}

/// Solved 1D composite wall thermal resistance & temperature profile report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CompositeWallReport {
    pub name: String,
    pub area_m2: f64,
    pub r_conv_hot_kw: f64,
    pub r_conv_cold_kw: f64,
    pub layer_resistances_kw: Vec<(String, f64)>,
    /// Total thermal resistance `R_total` (`K/W`).
    pub r_total_kw: f64,
    /// Overall heat transfer coefficient `U = 1 / (R_total * A)` (`W/(m^2*K)`).
    pub u_value_w_m2k: f64,
    /// Steady-state heat transfer rate `Q` (`W`, positive from hot to cold).
    pub heat_rate_w: f64,
    /// Steady-state heat flux `q'' = Q / A` (`W/m^2`).
    pub heat_flux_w_m2: f64,
    /// Surface & interface temperatures `[T_s0, T_s1, ..., T_sn]` across the wall layers.
    pub interface_temperatures_c: Vec<f64>,
}

/// Solve 1D steady-state heat conduction through a multi-layer composite wall with optional convection.
pub fn solve_composite_wall(spec: &CompositeWallSpec) -> CadResult<CompositeWallReport> {
    validate_pos("area_m2", spec.area_m2)?;
    validate_finite("t_hot_c", spec.t_hot_c)?;
    validate_finite("t_cold_c", spec.t_cold_c)?;
    if spec.layers.is_empty() || spec.layers.len() > MAX_THERMAL_LAYERS {
        return Err(CadError::InvalidParameter {
            name: "layers".to_string(),
            reason: format!(
                "layer count must be in 1..={MAX_THERMAL_LAYERS}, got {}",
                spec.layers.len()
            ),
        });
    }

    let r_conv_hot_kw = match spec.h_hot_w_m2k {
        Some(h) => {
            validate_pos("h_hot_w_m2k", h)?;
            1.0 / (h * spec.area_m2)
        }
        None => 0.0,
    };
    let r_conv_cold_kw = match spec.h_cold_w_m2k {
        Some(h) => {
            validate_pos("h_cold_w_m2k", h)?;
            1.0 / (h * spec.area_m2)
        }
        None => 0.0,
    };

    let mut layer_resistances_kw: Vec<(String, f64)> = Vec::with_capacity(spec.layers.len());
    let mut r_cond_sum = 0.0f64;

    for (idx, layer) in spec.layers.iter().enumerate() {
        validate_pos(&format!("layers[{idx}].thickness_m"), layer.thickness_m)?;
        validate_pos(
            &format!("layers[{idx}].conductivity_w_mk"),
            layer.conductivity_w_mk,
        )?;
        let r_layer = match (
            layer.parallel_conductivity_w_mk,
            layer.parallel_area_fraction,
        ) {
            (Some(k_par), Some(frac)) => {
                validate_pos(&format!("layers[{idx}].parallel_conductivity_w_mk"), k_par)?;
                if !frac.is_finite() || frac <= 0.0 || frac >= 1.0 {
                    return Err(CadError::InvalidParameter {
                        name: format!("layers[{idx}].parallel_area_fraction"),
                        reason: format!("must be in (0, 1), got {frac}"),
                    });
                }
                let k_eff = (1.0 - frac) * layer.conductivity_w_mk + frac * k_par;
                layer.thickness_m / (k_eff * spec.area_m2)
            }
            (None, None) => layer.thickness_m / (layer.conductivity_w_mk * spec.area_m2),
            _ => {
                return Err(CadError::InvalidParameter {
                    name: format!("layers[{idx}].parallel"),
                    reason: "parallel_conductivity_w_mk and parallel_area_fraction must both be set or both omitted".to_string(),
                });
            }
        };
        r_cond_sum += r_layer;
        layer_resistances_kw.push((layer.name.clone(), r_layer));
    }

    let r_total_kw = r_conv_hot_kw + r_cond_sum + r_conv_cold_kw;
    let u_value_w_m2k = 1.0 / (r_total_kw * spec.area_m2);
    let heat_rate_w = (spec.t_hot_c - spec.t_cold_c) / r_total_kw;
    let heat_flux_w_m2 = heat_rate_w / spec.area_m2;

    let mut interface_temperatures_c = Vec::with_capacity(spec.layers.len() + 1);
    let mut t_cur = spec.t_hot_c - heat_rate_w * r_conv_hot_kw;
    interface_temperatures_c.push(t_cur);
    for (_, r_l) in &layer_resistances_kw {
        t_cur -= heat_rate_w * (*r_l);
        interface_temperatures_c.push(t_cur);
    }

    Ok(CompositeWallReport {
        name: spec.name.clone(),
        area_m2: spec.area_m2,
        r_conv_hot_kw,
        r_conv_cold_kw,
        layer_resistances_kw,
        r_total_kw,
        u_value_w_m2k,
        heat_rate_w,
        heat_flux_w_m2,
        interface_temperatures_c,
    })
}

/// One concentric radial layer of a cylindrical pipe or insulation shell.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PipeLayerSpec {
    pub name: String,
    /// Outer radius of this concentric shell (m), strictly larger than previous radius.
    pub outer_radius_m: f64,
    /// Thermal conductivity `k` (`W/(m*K)`).
    pub conductivity_w_mk: f64,
}

/// 1D steady-state radial heat conduction through a concentric multi-layer cylindrical pipe.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CylindricalPipeSpec {
    pub name: String,
    pub inner_radius_m: f64,
    pub length_m: f64,
    pub t_inner_c: f64,
    pub t_outer_c: f64,
    #[serde(default)]
    pub h_inner_w_m2k: Option<f64>,
    #[serde(default)]
    pub h_outer_w_m2k: Option<f64>,
    pub layers: Vec<PipeLayerSpec>,
}

/// Solved radial cylindrical conduction report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CylindricalPipeReport {
    pub name: String,
    pub r_conv_inner_kw: f64,
    pub r_conv_outer_kw: f64,
    pub layer_resistances_kw: Vec<(String, f64)>,
    pub r_total_kw: f64,
    pub heat_rate_w: f64,
    pub heat_rate_per_meter_w_m: f64,
    /// Critical radius of insulation `r_cr = k_outer / h_outer` when outer convection is specified.
    pub critical_insulation_radius_m: Option<f64>,
    /// Radial temperatures from inner pipe wall `r_0` to outermost wall `r_n`.
    pub interface_temperatures_c: Vec<f64>,
}

/// Solve 1D radial steady-state conduction in a concentric multi-layer cylindrical pipe.
pub fn solve_cylindrical_pipe(spec: &CylindricalPipeSpec) -> CadResult<CylindricalPipeReport> {
    validate_pos("inner_radius_m", spec.inner_radius_m)?;
    validate_pos("length_m", spec.length_m)?;
    validate_finite("t_inner_c", spec.t_inner_c)?;
    validate_finite("t_outer_c", spec.t_outer_c)?;
    if spec.layers.is_empty() || spec.layers.len() > MAX_THERMAL_LAYERS {
        return Err(CadError::InvalidParameter {
            name: "layers".to_string(),
            reason: format!(
                "layer count must be in 1..={MAX_THERMAL_LAYERS}, got {}",
                spec.layers.len()
            ),
        });
    }

    let r_conv_inner_kw = match spec.h_inner_w_m2k {
        Some(h) => {
            validate_pos("h_inner_w_m2k", h)?;
            1.0 / (2.0 * PI * spec.inner_radius_m * spec.length_m * h)
        }
        None => 0.0,
    };

    let mut r_prev = spec.inner_radius_m;
    let mut layer_resistances_kw = Vec::with_capacity(spec.layers.len());
    let mut r_cond_sum = 0.0f64;
    let mut outer_k = 0.0f64;

    for (idx, layer) in spec.layers.iter().enumerate() {
        validate_pos(
            &format!("layers[{idx}].outer_radius_m"),
            layer.outer_radius_m,
        )?;
        validate_pos(
            &format!("layers[{idx}].conductivity_w_mk"),
            layer.conductivity_w_mk,
        )?;
        if layer.outer_radius_m <= r_prev {
            return Err(CadError::InvalidParameter {
                name: format!("layers[{idx}].outer_radius_m"),
                reason: format!(
                    "outer radius ({}) must be strictly greater than inner radius ({r_prev})",
                    layer.outer_radius_m
                ),
            });
        }
        let r_layer = (layer.outer_radius_m / r_prev).ln()
            / (2.0 * PI * layer.conductivity_w_mk * spec.length_m);
        r_cond_sum += r_layer;
        layer_resistances_kw.push((layer.name.clone(), r_layer));
        r_prev = layer.outer_radius_m;
        outer_k = layer.conductivity_w_mk;
    }

    let (r_conv_outer_kw, critical_insulation_radius_m) = match spec.h_outer_w_m2k {
        Some(h) => {
            validate_pos("h_outer_w_m2k", h)?;
            (
                1.0 / (2.0 * PI * r_prev * spec.length_m * h),
                Some(outer_k / h),
            )
        }
        None => (0.0, None),
    };

    let r_total_kw = r_conv_inner_kw + r_cond_sum + r_conv_outer_kw;
    let heat_rate_w = (spec.t_inner_c - spec.t_outer_c) / r_total_kw;
    let heat_rate_per_meter_w_m = heat_rate_w / spec.length_m;

    let mut interface_temperatures_c = Vec::with_capacity(spec.layers.len() + 1);
    let mut t_cur = spec.t_inner_c - heat_rate_w * r_conv_inner_kw;
    interface_temperatures_c.push(t_cur);
    for (_, r_l) in &layer_resistances_kw {
        t_cur -= heat_rate_w * (*r_l);
        interface_temperatures_c.push(t_cur);
    }

    Ok(CylindricalPipeReport {
        name: spec.name.clone(),
        r_conv_inner_kw,
        r_conv_outer_kw,
        layer_resistances_kw,
        r_total_kw,
        heat_rate_w,
        heat_rate_per_meter_w_m,
        critical_insulation_radius_m,
        interface_temperatures_c,
    })
}

/// Fin tip thermal boundary condition.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum FinTipCondition {
    Adiabatic,
    Convective,
    FixedTemp { temperature_c: f64 },
    Infinite,
}

fn default_fin_count() -> usize {
    1
}

/// 1D extended-surface fin / multi-fin heat-sink array specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FinHeatSinkSpec {
    pub name: String,
    pub t_base_c: f64,
    pub t_ambient_c: f64,
    pub conductivity_w_mk: f64,
    pub h_conv_w_m2k: f64,
    pub fin_length_m: f64,
    /// Cross-sectional area of a single fin `A_c` (`m^2`).
    pub fin_cross_section_m2: f64,
    /// Perimeter of a single fin cross-section `P` (`m`).
    pub fin_perimeter_m: f64,
    pub tip_condition: FinTipCondition,
    #[serde(default = "default_fin_count")]
    pub fin_count: usize,
    #[serde(default)]
    pub exposed_base_area_m2: f64,
}

/// Solved extended-surface fin / heat-sink performance report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FinHeatSinkReport {
    pub name: String,
    /// Fin parameter `m = sqrt(h * P / (k * A_c))` (`1/m`).
    pub fin_parameter_m: f64,
    /// Dimensionless fin length `m * L`.
    pub m_l: f64,
    /// Single-fin heat dissipation rate `q_f` (`W`).
    pub single_fin_heat_w: f64,
    /// Fin tip temperature `T(L)` (°C).
    pub fin_tip_temperature_c: f64,
    /// Fin efficiency `eta_f = q_f / q_max` (0..1 for standard cooling fins).
    pub fin_efficiency: f64,
    /// Fin effectiveness `epsilon_f = q_f / (h * A_c * theta_b)`.
    pub fin_effectiveness: f64,
    /// Total heat-sink array dissipation `Q_total = N * q_f + h * A_base_exposed * theta_b` (`W`).
    pub total_heat_rate_w: f64,
    /// Overall heat-sink thermal resistance `R_th = (T_base - T_ambient) / Q_total` (`K/W`).
    pub heatsink_r_th_kw: Option<f64>,
}

/// Solve analytical 1D extended-surface fin & multi-fin heat-sink performance.
pub fn solve_fin_heatsink(spec: &FinHeatSinkSpec) -> CadResult<FinHeatSinkReport> {
    validate_finite("t_base_c", spec.t_base_c)?;
    validate_finite("t_ambient_c", spec.t_ambient_c)?;
    validate_pos("conductivity_w_mk", spec.conductivity_w_mk)?;
    validate_pos("h_conv_w_m2k", spec.h_conv_w_m2k)?;
    validate_pos("fin_length_m", spec.fin_length_m)?;
    validate_pos("fin_cross_section_m2", spec.fin_cross_section_m2)?;
    validate_pos("fin_perimeter_m", spec.fin_perimeter_m)?;
    if spec.fin_count == 0 || spec.fin_count > 100_000 {
        return Err(CadError::InvalidParameter {
            name: "fin_count".to_string(),
            reason: format!("must be in 1..=100000, got {}", spec.fin_count),
        });
    }
    if !spec.exposed_base_area_m2.is_finite() || spec.exposed_base_area_m2 < 0.0 {
        return Err(CadError::InvalidParameter {
            name: "exposed_base_area_m2".to_string(),
            reason: "must be finite and >= 0".to_string(),
        });
    }

    let k = spec.conductivity_w_mk;
    let h = spec.h_conv_w_m2k;
    let ac = spec.fin_cross_section_m2;
    let p = spec.fin_perimeter_m;
    let l = spec.fin_length_m;
    let theta_b = spec.t_base_c - spec.t_ambient_c;

    let m = (h * p / (k * ac)).sqrt();
    let ml = m * l;
    let cap_m_unit = (h * p * k * ac).sqrt();

    let (single_fin_heat_w, fin_tip_temperature_c, fin_surface_area) = match spec.tip_condition {
        FinTipCondition::Adiabatic => {
            let q = cap_m_unit * theta_b * ml.tanh();
            let t_tip = spec.t_ambient_c + theta_b / ml.cosh();
            (q, t_tip, p * l)
        }
        FinTipCondition::Convective => {
            let ratio = h / (m * k);
            let s = ml.sinh();
            let c = ml.cosh();
            let denom = c + ratio * s;
            let q = cap_m_unit * theta_b * (s + ratio * c) / denom;
            let t_tip = spec.t_ambient_c + theta_b / denom;
            (q, t_tip, p * l + ac)
        }
        FinTipCondition::FixedTemp { temperature_c } => {
            validate_finite("tip_condition.temperature_c", temperature_c)?;
            let theta_l = temperature_c - spec.t_ambient_c;
            let s = ml.sinh();
            if s.abs() < 1e-15 {
                return Err(CadError::InvalidParameter {
                    name: "fin_length_m".to_string(),
                    reason: "m*L too small for FixedTemp tip condition".to_string(),
                });
            }
            let q = cap_m_unit * (theta_b * ml.cosh() - theta_l) / s;
            (q, temperature_c, p * l)
        }
        FinTipCondition::Infinite => {
            let q = cap_m_unit * theta_b;
            (q, spec.t_ambient_c, p * l)
        }
    };

    let q_max = h * fin_surface_area * theta_b;
    let q_base_no_fin = h * ac * theta_b;
    let fin_efficiency = if q_max.abs() > 1e-15 {
        single_fin_heat_w / q_max
    } else {
        1.0
    };
    let fin_effectiveness = if q_base_no_fin.abs() > 1e-15 {
        single_fin_heat_w / q_base_no_fin
    } else {
        1.0
    };

    let total_heat_rate_w =
        (spec.fin_count as f64) * single_fin_heat_w + h * spec.exposed_base_area_m2 * theta_b;
    let heatsink_r_th_kw = if total_heat_rate_w.abs() > 1e-12 && theta_b.abs() > 1e-12 {
        Some(theta_b / total_heat_rate_w)
    } else {
        None
    };

    Ok(FinHeatSinkReport {
        name: spec.name.clone(),
        fin_parameter_m: m,
        m_l: ml,
        single_fin_heat_w,
        fin_tip_temperature_c,
        fin_efficiency,
        fin_effectiveness,
        total_heat_rate_w,
        heatsink_r_th_kw,
    })
}

/// Boundary condition for an edge of a 2D steady-state thermal conduction domain.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ThermalBoundary2D {
    /// Fixed temperature `T = temperature_c` along the edge.
    Dirichlet { temperature_c: f64 },
    /// Sinusoidal temperature profile `T(s) = base_c + amplitude_c * sin(pi * s / L_edge)` along the edge.
    DirichletSinusoidal { base_c: f64, amplitude_c: f64 },
    /// Prescribed inward heat flux `q''` (`W/m^2`); `0.0` corresponds to an adiabatic insulated boundary.
    NeumannFlux { heat_flux_w_m2: f64 },
    /// Convective Robin boundary `-k dT/dn_out = h (T - t_ambient_c)`.
    Convective { h_w_m2k: f64, t_ambient_c: f64 },
}

impl ThermalBoundary2D {
    fn validate(&self, name: &str) -> CadResult<()> {
        match *self {
            ThermalBoundary2D::Dirichlet { temperature_c } => {
                validate_finite(&format!("{name}.temperature_c"), temperature_c)
            }
            ThermalBoundary2D::DirichletSinusoidal {
                base_c,
                amplitude_c,
            } => {
                validate_finite(&format!("{name}.base_c"), base_c)?;
                validate_finite(&format!("{name}.amplitude_c"), amplitude_c)
            }
            ThermalBoundary2D::NeumannFlux { heat_flux_w_m2 } => {
                validate_finite(&format!("{name}.heat_flux_w_m2"), heat_flux_w_m2)
            }
            ThermalBoundary2D::Convective {
                h_w_m2k,
                t_ambient_c,
            } => {
                validate_pos(&format!("{name}.h_w_m2k"), h_w_m2k)?;
                validate_finite(&format!("{name}.t_ambient_c"), t_ambient_c)
            }
        }
    }

    fn is_anchor(&self) -> bool {
        !matches!(self, ThermalBoundary2D::NeumannFlux { .. })
    }

    fn dirichlet_value(&self, u_norm: f64) -> Option<f64> {
        match *self {
            ThermalBoundary2D::Dirichlet { temperature_c } => Some(temperature_c),
            ThermalBoundary2D::DirichletSinusoidal {
                base_c,
                amplitude_c,
            } => Some(base_c + amplitude_c * (PI * u_norm).sin()),
            ThermalBoundary2D::NeumannFlux { .. } | ThermalBoundary2D::Convective { .. } => None,
        }
    }
}

fn default_plate_thickness() -> f64 {
    1.0
}

/// 2D steady-state finite-volume / finite-difference rectangular heat conduction specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ThermalGrid2DSpec {
    pub name: String,
    pub width_m: f64,
    pub height_m: f64,
    #[serde(default = "default_plate_thickness")]
    pub thickness_m: f64,
    pub nx: usize,
    pub ny: usize,
    pub conductivity_w_mk: f64,
    /// Optional uniform volumetric heat generation `q_dot` (`W/m^3`).
    #[serde(default)]
    pub heat_generation_w_m3: f64,
    pub left: ThermalBoundary2D,
    pub right: ThermalBoundary2D,
    pub bottom: ThermalBoundary2D,
    pub top: ThermalBoundary2D,
}

/// Solved 2D steady-state thermal conduction report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ThermalGrid2DReport {
    pub name: String,
    pub nx: usize,
    pub ny: usize,
    pub dx_m: f64,
    pub dy_m: f64,
    /// Row-major (`j * nx + i`) nodal temperatures (°C).
    pub temperatures_c: Vec<f64>,
    pub t_min_c: f64,
    pub t_max_c: f64,
    pub t_center_c: f64,
    /// Heat entering domain through each edge (`W`, positive = into plate).
    pub q_left_w: f64,
    pub q_right_w: f64,
    pub q_bottom_w: f64,
    pub q_top_w: f64,
    pub q_generated_w: f64,
    /// Global discrete energy conservation residual `|Q_left + Q_right + Q_bottom + Q_top + Q_gen|` (`W`).
    pub energy_balance_residual_w: f64,
    /// Effective thermal resistance `(T_max - T_min) / Q_in` (`K/W`) when net heat flows.
    pub effective_r_th_kw: Option<f64>,
    /// Maximum interior heat flux magnitude `| -k * grad(T) |` (`W/m^2`).
    pub max_heat_flux_w_m2: f64,
}

/// Exact analytical Fourier/Laplace solution for a 2D rectangle `W x H` with
/// `T(x, H) = t_base + t_amp * sin(pi * x / W)` and `T = t_base` on the other 3 edges.
pub fn laplace_2d_analytical_sinusoidal(
    x: f64,
    y: f64,
    width_m: f64,
    height_m: f64,
    t_base: f64,
    t_amp: f64,
) -> f64 {
    let denom = (PI * height_m / width_m).sinh();
    if denom.abs() < 1e-15 {
        return t_base;
    }
    t_base + t_amp * (PI * x / width_m).sin() * (PI * y / width_m).sinh() / denom
}

/// Banded Gaussian elimination with partial pivoting for `A x = b` where `A` has lower & upper
/// half-bandwidth `bw`. Storage layout: `band[row][col - row + bw]` with width `3 * bw + 1`.
fn solve_banded_linear_system(
    n: usize,
    bw: usize,
    mut band: Vec<Vec<f64>>,
    mut rhs: Vec<f64>,
) -> CadResult<Vec<f64>> {
    let width = 3 * bw + 1;
    for k in 0..n {
        let max_row = (k + bw).min(n - 1);
        let mut pivot_row = k;
        let mut max_val = band
            .get(k)
            .and_then(|r| r.get(bw))
            .map(|v| v.abs())
            .unwrap_or(0.0);

        for r in (k + 1)..=max_row {
            let col_idx = bw + k - r;
            let val = band
                .get(r)
                .and_then(|row| row.get(col_idx))
                .map(|v| v.abs())
                .unwrap_or(0.0);
            if val > max_val {
                max_val = val;
                pivot_row = r;
            }
        }

        if !max_val.is_finite() || max_val <= 1e-14 {
            return Err(CadError::InvalidGeometry(format!(
                "singular thermal conduction matrix at row {k} (pivot={max_val:.3e})"
            )));
        }

        if pivot_row != k {
            // Swap logical rows k and pivot_row within band storage:
            // column c in row r is at slot (c + bw - r).
            let c_start = k;
            let c_end = (k + 2 * bw).min(n - 1);
            for c in c_start..=c_end {
                let idx_k = c + bw - k;
                let idx_p = c + bw - pivot_row;
                if idx_k < width && idx_p < width {
                    let vk = band
                        .get(k)
                        .and_then(|r| r.get(idx_k))
                        .copied()
                        .unwrap_or(0.0);
                    let vp = band
                        .get(pivot_row)
                        .and_then(|r| r.get(idx_p))
                        .copied()
                        .unwrap_or(0.0);
                    if let Some(rk) = band.get_mut(k) {
                        if let Some(slot) = rk.get_mut(idx_k) {
                            *slot = vp;
                        }
                    }
                    if let Some(rp) = band.get_mut(pivot_row) {
                        if let Some(slot) = rp.get_mut(idx_p) {
                            *slot = vk;
                        }
                    }
                }
            }
            rhs.swap(k, pivot_row);
        }

        let pivot = band.get(k).and_then(|r| r.get(bw)).copied().unwrap_or(0.0);
        let pivot_rhs = *rhs.get(k).unwrap_or(&0.0);
        let c_end = (k + 2 * bw).min(n - 1);
        let mut pivot_entries = Vec::with_capacity(c_end - k + 1);
        if let Some(rk) = band.get(k) {
            for c in k..=c_end {
                let idx = c + bw - k;
                pivot_entries.push(rk.get(idx).copied().unwrap_or(0.0));
            }
        }

        for r in (k + 1)..=max_row {
            let idx_rk = bw + k - r;
            let a_rk = band
                .get(r)
                .and_then(|row| row.get(idx_rk))
                .copied()
                .unwrap_or(0.0);
            if a_rk == 0.0 {
                continue;
            }
            let factor = a_rk / pivot;
            if let Some(row_r) = band.get_mut(r) {
                for (offset, &pv) in pivot_entries.iter().enumerate() {
                    let c = k + offset;
                    let idx_rc = c + bw - r;
                    if let Some(slot) = row_r.get_mut(idx_rc) {
                        *slot -= factor * pv;
                    }
                }
            }
            if let Some(slot) = rhs.get_mut(r) {
                *slot -= factor * pivot_rhs;
            }
        }
    }

    // Back substitution
    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        let mut sum = *rhs.get(i).unwrap_or(&0.0);
        let c_end = (i + 2 * bw).min(n - 1);
        if let Some(row_i) = band.get(i) {
            for c in (i + 1)..=c_end {
                let idx = c + bw - i;
                let a_ic = row_i.get(idx).copied().unwrap_or(0.0);
                sum -= a_ic * (*x.get(c).unwrap_or(&0.0));
            }
            let diag = row_i.get(bw).copied().unwrap_or(0.0);
            if diag.abs() <= 1e-14 {
                return Err(CadError::InvalidGeometry(
                    "singular thermal matrix in back substitution".to_string(),
                ));
            }
            let val = sum / diag;
            if !val.is_finite() {
                return Err(CadError::InvalidGeometry(
                    "non-finite temperature in thermal solve".to_string(),
                ));
            }
            if let Some(slot) = x.get_mut(i) {
                *slot = val;
            }
        }
    }
    Ok(x)
}

/// Solve a 2D steady-state finite-volume heat conduction grid with Dirichlet, Neumann, and Convective BCs.
pub fn solve_thermal_2d_grid(spec: &ThermalGrid2DSpec) -> CadResult<ThermalGrid2DReport> {
    validate_pos("width_m", spec.width_m)?;
    validate_pos("height_m", spec.height_m)?;
    validate_pos("thickness_m", spec.thickness_m)?;
    validate_pos("conductivity_w_mk", spec.conductivity_w_mk)?;
    validate_finite("heat_generation_w_m3", spec.heat_generation_w_m3)?;
    spec.left.validate("left")?;
    spec.right.validate("right")?;
    spec.bottom.validate("bottom")?;
    spec.top.validate("top")?;

    if spec.nx < 3 || spec.ny < 3 {
        return Err(CadError::InvalidParameter {
            name: "nx/ny".to_string(),
            reason: format!(
                "2D thermal grid requires nx >= 3 and ny >= 3, got {}x{}",
                spec.nx, spec.ny
            ),
        });
    }
    let total_nodes = spec.nx.saturating_mul(spec.ny);
    if total_nodes > MAX_THERMAL_2D_GRID_NODES {
        return Err(CadError::InvalidParameter {
            name: "grid_size".to_string(),
            reason: format!(
                "2D grid node count {total_nodes} exceeds limit {MAX_THERMAL_2D_GRID_NODES}"
            ),
        });
    }
    if !spec.left.is_anchor()
        && !spec.right.is_anchor()
        && !spec.bottom.is_anchor()
        && !spec.top.is_anchor()
    {
        return Err(CadError::InvalidGeometry(
            "2D thermal conduction problem is singular: at least one Dirichlet or Convective boundary is required".to_string(),
        ));
    }

    let nx = spec.nx;
    let ny = spec.ny;
    let dx = spec.width_m / ((nx - 1) as f64);
    let dy = spec.height_m / ((ny - 1) as f64);
    let k = spec.conductivity_w_mk;
    let thick = spec.thickness_m;

    // Choose ordering with smaller half-bandwidth
    let transpose_order = ny < nx;
    let bw = if transpose_order { ny } else { nx };
    let node_id = |i: usize, j: usize| -> usize {
        if transpose_order {
            i * ny + j
        } else {
            j * nx + i
        }
    };

    let width = 3 * bw + 1;
    let mut band = vec![vec![0.0; width]; total_nodes];
    let mut rhs = vec![0.0; total_nodes];

    let mut set_entry = |r: usize, c: usize, delta: f64| {
        if let Some(slot_col) = (c + bw).checked_sub(r) {
            if let Some(row) = band.get_mut(r) {
                if let Some(cell) = row.get_mut(slot_col) {
                    *cell += delta;
                }
            }
        }
    };

    for j in 0..ny {
        let v_norm = (j as f64) / ((ny - 1) as f64);
        let wy = if j == 0 || j == ny - 1 { 0.5 * dy } else { dy };
        for i in 0..nx {
            let u_norm = (i as f64) / ((nx - 1) as f64);
            let wx = if i == 0 || i == nx - 1 { 0.5 * dx } else { dx };
            let r = node_id(i, j);

            // Check if node lies on one or more Dirichlet edges
            let mut dir_vals = Vec::new();
            if i == 0 {
                if let Some(tv) = spec.left.dirichlet_value(v_norm) {
                    dir_vals.push(tv);
                }
            }
            if i == nx - 1 {
                if let Some(tv) = spec.right.dirichlet_value(v_norm) {
                    dir_vals.push(tv);
                }
            }
            if j == 0 {
                if let Some(tv) = spec.bottom.dirichlet_value(u_norm) {
                    dir_vals.push(tv);
                }
            }
            if j == ny - 1 {
                if let Some(tv) = spec.top.dirichlet_value(u_norm) {
                    dir_vals.push(tv);
                }
            }

            if !dir_vals.is_empty() {
                let avg = dir_vals.iter().sum::<f64>() / (dir_vals.len() as f64);
                set_entry(r, r, 1.0);
                if let Some(slot) = rhs.get_mut(r) {
                    *slot = avg;
                }
                continue;
            }

            // Finite-volume balance around (i, j)
            let mut diag = 0.0f64;
            let mut b_val = spec.heat_generation_w_m3 * (wx * wy * thick);

            // Interior neighbor conductances
            if i + 1 < nx {
                let g = k * (wy * thick) / dx;
                diag += g;
                set_entry(r, node_id(i + 1, j), -g);
            }
            if i > 0 {
                let g = k * (wy * thick) / dx;
                diag += g;
                set_entry(r, node_id(i - 1, j), -g);
            }
            if j + 1 < ny {
                let g = k * (wx * thick) / dy;
                diag += g;
                set_entry(r, node_id(i, j + 1), -g);
            }
            if j > 0 {
                let g = k * (wx * thick) / dy;
                diag += g;
                set_entry(r, node_id(i, j - 1), -g);
            }

            // External Neumann / Convective boundary faces
            let apply_bc =
                |bc: ThermalBoundary2D, area: f64, diag_acc: &mut f64, b_acc: &mut f64| match bc {
                    ThermalBoundary2D::NeumannFlux { heat_flux_w_m2 } => {
                        *b_acc += heat_flux_w_m2 * area;
                    }
                    ThermalBoundary2D::Convective {
                        h_w_m2k,
                        t_ambient_c,
                    } => {
                        let g_conv = h_w_m2k * area;
                        *diag_acc += g_conv;
                        *b_acc += g_conv * t_ambient_c;
                    }
                    ThermalBoundary2D::Dirichlet { .. }
                    | ThermalBoundary2D::DirichletSinusoidal { .. } => {}
                };

            if i == 0 {
                apply_bc(spec.left, wy * thick, &mut diag, &mut b_val);
            }
            if i == nx - 1 {
                apply_bc(spec.right, wy * thick, &mut diag, &mut b_val);
            }
            if j == 0 {
                apply_bc(spec.bottom, wx * thick, &mut diag, &mut b_val);
            }
            if j == ny - 1 {
                apply_bc(spec.top, wx * thick, &mut diag, &mut b_val);
            }

            set_entry(r, r, diag);
            if let Some(slot) = rhs.get_mut(r) {
                *slot = b_val;
            }
        }
    }

    let sol = solve_banded_linear_system(total_nodes, bw, band, rhs)?;

    // Convert back to row-major (j * nx + i)
    let mut temps = vec![0.0; total_nodes];
    let mut t_min_c = f64::INFINITY;
    let mut t_max_c = f64::NEG_INFINITY;
    for j in 0..ny {
        for i in 0..nx {
            let t_val = *sol.get(node_id(i, j)).unwrap_or(&0.0);
            t_min_c = t_min_c.min(t_val);
            t_max_c = t_max_c.max(t_val);
            if let Some(slot) = temps.get_mut(j * nx + i) {
                *slot = t_val;
            }
        }
    }
    let t_at = |i: usize, j: usize| -> f64 { *temps.get(j * nx + i).unwrap_or(&0.0) };
    let t_center_c = t_at(nx / 2, ny / 2);

    // Exact finite-volume heat flows entering through each of the 4 boundaries.
    // For interior face conduction at half-cell distance from each boundary:
    // Q_left = sum_j [ k*(wy*thick)/dx * (T(0,j) - T(1,j)) ] adjusted for boundary CV heat gen & tangentials.
    // Even better: use exact discrete nodal residual on each boundary segment so energy conservation is exact!
    let mut q_left_w = 0.0f64;
    let mut q_right_w = 0.0f64;
    let mut q_bottom_w = 0.0f64;
    let mut q_top_w = 0.0f64;

    // Left edge (i = 0) and Right edge (i = nx - 1): heat entering through the vertical face between cell 0 and cell 1
    // plus boundary control volume balance gives exact flux at x=0 and x=W.
    for j in 0..ny {
        let wy = if j == 0 || j == ny - 1 { 0.5 * dy } else { dy };
        let area_x = wy * thick;
        let q_l_cell = match spec.left {
            ThermalBoundary2D::NeumannFlux { heat_flux_w_m2 } => heat_flux_w_m2 * area_x,
            ThermalBoundary2D::Convective {
                h_w_m2k,
                t_ambient_c,
            } => h_w_m2k * area_x * (t_ambient_c - t_at(0, j)),
            _ => {
                // Conduction leaving CV(0, j) to interior + tangential conduction - CV generation
                let mut q_out = k * area_x / dx * (t_at(0, j) - t_at(1, j));
                if j + 1 < ny {
                    q_out += k * (0.5 * dx * thick) / dy * (t_at(0, j) - t_at(0, j + 1));
                }
                if j > 0 {
                    q_out += k * (0.5 * dx * thick) / dy * (t_at(0, j) - t_at(0, j - 1));
                }
                if j == 0 {
                    match spec.bottom {
                        ThermalBoundary2D::NeumannFlux { heat_flux_w_m2 } => {
                            q_out -= heat_flux_w_m2 * (0.5 * dx * thick);
                        }
                        ThermalBoundary2D::Convective {
                            h_w_m2k,
                            t_ambient_c,
                        } => {
                            q_out -= h_w_m2k * (0.5 * dx * thick) * (t_ambient_c - t_at(0, 0));
                        }
                        _ => {}
                    }
                } else if j == ny - 1 {
                    match spec.top {
                        ThermalBoundary2D::NeumannFlux { heat_flux_w_m2 } => {
                            q_out -= heat_flux_w_m2 * (0.5 * dx * thick);
                        }
                        ThermalBoundary2D::Convective {
                            h_w_m2k,
                            t_ambient_c,
                        } => {
                            q_out -= h_w_m2k * (0.5 * dx * thick) * (t_ambient_c - t_at(0, ny - 1));
                        }
                        _ => {}
                    }
                }
                q_out - spec.heat_generation_w_m3 * (0.5 * dx * wy * thick)
            }
        };
        q_left_w += q_l_cell;

        let q_r_cell = match spec.right {
            ThermalBoundary2D::NeumannFlux { heat_flux_w_m2 } => heat_flux_w_m2 * area_x,
            ThermalBoundary2D::Convective {
                h_w_m2k,
                t_ambient_c,
            } => h_w_m2k * area_x * (t_ambient_c - t_at(nx - 1, j)),
            _ => {
                let mut q_out = k * area_x / dx * (t_at(nx - 1, j) - t_at(nx - 2, j));
                if j + 1 < ny {
                    q_out += k * (0.5 * dx * thick) / dy * (t_at(nx - 1, j) - t_at(nx - 1, j + 1));
                }
                if j > 0 {
                    q_out += k * (0.5 * dx * thick) / dy * (t_at(nx - 1, j) - t_at(nx - 1, j - 1));
                }
                if j == 0 {
                    match spec.bottom {
                        ThermalBoundary2D::NeumannFlux { heat_flux_w_m2 } => {
                            q_out -= heat_flux_w_m2 * (0.5 * dx * thick);
                        }
                        ThermalBoundary2D::Convective {
                            h_w_m2k,
                            t_ambient_c,
                        } => {
                            q_out -= h_w_m2k * (0.5 * dx * thick) * (t_ambient_c - t_at(nx - 1, 0));
                        }
                        _ => {}
                    }
                } else if j == ny - 1 {
                    match spec.top {
                        ThermalBoundary2D::NeumannFlux { heat_flux_w_m2 } => {
                            q_out -= heat_flux_w_m2 * (0.5 * dx * thick);
                        }
                        ThermalBoundary2D::Convective {
                            h_w_m2k,
                            t_ambient_c,
                        } => {
                            q_out -=
                                h_w_m2k * (0.5 * dx * thick) * (t_ambient_c - t_at(nx - 1, ny - 1));
                        }
                        _ => {}
                    }
                }
                q_out - spec.heat_generation_w_m3 * (0.5 * dx * wy * thick)
            }
        };
        q_right_w += q_r_cell;
    }

    for i in 0..nx {
        let wx = if i == 0 || i == nx - 1 { 0.5 * dx } else { dx };
        let area_y = wx * thick;
        // Avoid double-counting corner CV balance when both touching edges are Dirichlet:
        // attribute corner nodal balance half to horizontal edge, half to vertical edge if both Dirichlet;
        // otherwise attribute to the Dirichlet edge (non-Dirichlet edge already uses exact Neumann/Convective formula).
        let is_corner = i == 0 || i == nx - 1;
        let horiz_dir_left = i == 0 && spec.left.dirichlet_value(0.0).is_some();
        let horiz_dir_right = i == nx - 1 && spec.right.dirichlet_value(0.0).is_some();

        let q_b_cell = match spec.bottom {
            ThermalBoundary2D::NeumannFlux { heat_flux_w_m2 } => heat_flux_w_m2 * area_y,
            ThermalBoundary2D::Convective {
                h_w_m2k,
                t_ambient_c,
            } => h_w_m2k * area_y * (t_ambient_c - t_at(i, 0)),
            _ => {
                if is_corner && (horiz_dir_left || horiz_dir_right) {
                    // Already accounted in left/right corner balance
                    0.0
                } else {
                    let mut q_out = k * area_y / dy * (t_at(i, 0) - t_at(i, 1));
                    if i + 1 < nx {
                        q_out += k * (0.5 * dy * thick) / dx * (t_at(i, 0) - t_at(i + 1, 0));
                    }
                    if i > 0 {
                        q_out += k * (0.5 * dy * thick) / dx * (t_at(i, 0) - t_at(i - 1, 0));
                    }
                    if i == 0 {
                        match spec.left {
                            ThermalBoundary2D::NeumannFlux { heat_flux_w_m2 } => {
                                q_out -= heat_flux_w_m2 * (0.5 * dy * thick);
                            }
                            ThermalBoundary2D::Convective {
                                h_w_m2k,
                                t_ambient_c,
                            } => {
                                q_out -= h_w_m2k * (0.5 * dy * thick) * (t_ambient_c - t_at(0, 0));
                            }
                            _ => {}
                        }
                    } else if i == nx - 1 {
                        match spec.right {
                            ThermalBoundary2D::NeumannFlux { heat_flux_w_m2 } => {
                                q_out -= heat_flux_w_m2 * (0.5 * dy * thick);
                            }
                            ThermalBoundary2D::Convective {
                                h_w_m2k,
                                t_ambient_c,
                            } => {
                                q_out -=
                                    h_w_m2k * (0.5 * dy * thick) * (t_ambient_c - t_at(nx - 1, 0));
                            }
                            _ => {}
                        }
                    }
                    q_out - spec.heat_generation_w_m3 * (wx * 0.5 * dy * thick)
                }
            }
        };
        q_bottom_w += q_b_cell;

        let q_t_cell = match spec.top {
            ThermalBoundary2D::NeumannFlux { heat_flux_w_m2 } => heat_flux_w_m2 * area_y,
            ThermalBoundary2D::Convective {
                h_w_m2k,
                t_ambient_c,
            } => h_w_m2k * area_y * (t_ambient_c - t_at(i, ny - 1)),
            _ => {
                if is_corner && (horiz_dir_left || horiz_dir_right) {
                    0.0
                } else {
                    let mut q_out = k * area_y / dy * (t_at(i, ny - 1) - t_at(i, ny - 2));
                    if i + 1 < nx {
                        q_out +=
                            k * (0.5 * dy * thick) / dx * (t_at(i, ny - 1) - t_at(i + 1, ny - 1));
                    }
                    if i > 0 {
                        q_out +=
                            k * (0.5 * dy * thick) / dx * (t_at(i, ny - 1) - t_at(i - 1, ny - 1));
                    }
                    if i == 0 {
                        match spec.left {
                            ThermalBoundary2D::NeumannFlux { heat_flux_w_m2 } => {
                                q_out -= heat_flux_w_m2 * (0.5 * dy * thick);
                            }
                            ThermalBoundary2D::Convective {
                                h_w_m2k,
                                t_ambient_c,
                            } => {
                                q_out -=
                                    h_w_m2k * (0.5 * dy * thick) * (t_ambient_c - t_at(0, ny - 1));
                            }
                            _ => {}
                        }
                    } else if i == nx - 1 {
                        match spec.right {
                            ThermalBoundary2D::NeumannFlux { heat_flux_w_m2 } => {
                                q_out -= heat_flux_w_m2 * (0.5 * dy * thick);
                            }
                            ThermalBoundary2D::Convective {
                                h_w_m2k,
                                t_ambient_c,
                            } => {
                                q_out -= h_w_m2k
                                    * (0.5 * dy * thick)
                                    * (t_ambient_c - t_at(nx - 1, ny - 1));
                            }
                            _ => {}
                        }
                    }
                    q_out - spec.heat_generation_w_m3 * (wx * 0.5 * dy * thick)
                }
            }
        };
        q_top_w += q_t_cell;
    }

    let q_generated_w = spec.heat_generation_w_m3 * spec.width_m * spec.height_m * thick;
    let energy_balance_residual_w =
        (q_left_w + q_right_w + q_bottom_w + q_top_w + q_generated_w).abs();

    let q_in_total = q_left_w.max(0.0)
        + q_right_w.max(0.0)
        + q_bottom_w.max(0.0)
        + q_top_w.max(0.0)
        + q_generated_w.max(0.0);
    let effective_r_th_kw = if q_in_total > 1e-12 && (t_max_c - t_min_c) > 1e-12 {
        Some((t_max_c - t_min_c) / q_in_total)
    } else {
        None
    };

    // Maximum heat flux magnitude across interior nodes
    let mut max_heat_flux_w_m2 = 0.0f64;
    for j in 1..(ny - 1) {
        for i in 1..(nx - 1) {
            let dtdx = (t_at(i + 1, j) - t_at(i - 1, j)) / (2.0 * dx);
            let dtdy = (t_at(i, j + 1) - t_at(i, j - 1)) / (2.0 * dy);
            let qmag = k * (dtdx * dtdx + dtdy * dtdy).sqrt();
            max_heat_flux_w_m2 = max_heat_flux_w_m2.max(qmag);
        }
    }

    Ok(ThermalGrid2DReport {
        name: spec.name.clone(),
        nx,
        ny,
        dx_m: dx,
        dy_m: dy,
        temperatures_c: temps,
        t_min_c,
        t_max_c,
        t_center_c,
        q_left_w,
        q_right_w,
        q_bottom_w,
        q_top_w,
        q_generated_w,
        energy_balance_residual_w,
        effective_r_th_kw,
        max_heat_flux_w_m2,
    })
}

/// Boundary condition for one of the 6 faces of a 3D steady-state thermal conduction block.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum ThermalBoundary3D {
    Dirichlet { temperature_c: f64 },
    NeumannFlux { heat_flux_w_m2: f64 },
    Convective { h_w_m2k: f64, t_ambient_c: f64 },
}

impl ThermalBoundary3D {
    fn validate(&self, name: &str) -> CadResult<()> {
        match *self {
            ThermalBoundary3D::Dirichlet { temperature_c } => {
                validate_finite(&format!("{name}.temperature_c"), temperature_c)
            }
            ThermalBoundary3D::NeumannFlux { heat_flux_w_m2 } => {
                validate_finite(&format!("{name}.heat_flux_w_m2"), heat_flux_w_m2)
            }
            ThermalBoundary3D::Convective {
                h_w_m2k,
                t_ambient_c,
            } => {
                validate_pos(&format!("{name}.h_w_m2k"), h_w_m2k)?;
                validate_finite(&format!("{name}.t_ambient_c"), t_ambient_c)
            }
        }
    }

    fn is_anchor(&self) -> bool {
        !matches!(self, ThermalBoundary3D::NeumannFlux { .. })
    }
}

/// 3D steady-state finite-volume heat conduction block specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ThermalGrid3DSpec {
    pub name: String,
    pub length_x_m: f64,
    pub length_y_m: f64,
    pub length_z_m: f64,
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    pub conductivity_w_mk: f64,
    #[serde(default)]
    pub heat_generation_w_m3: f64,
    pub x_min: ThermalBoundary3D,
    pub x_max: ThermalBoundary3D,
    pub y_min: ThermalBoundary3D,
    pub y_max: ThermalBoundary3D,
    pub z_min: ThermalBoundary3D,
    pub z_max: ThermalBoundary3D,
}

/// Solved 3D steady-state thermal conduction report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ThermalGrid3DReport {
    pub name: String,
    pub nx: usize,
    pub ny: usize,
    pub nz: usize,
    pub iterations: usize,
    pub residual_norm: f64,
    pub t_min_c: f64,
    pub t_max_c: f64,
    pub t_center_c: f64,
    pub q_x_min_w: f64,
    pub q_x_max_w: f64,
    pub effective_r_th_kw: Option<f64>,
}

/// Solve 3D steady-state heat conduction on a rectangular block via Jacobi-preconditioned Conjugate Gradient.
pub fn solve_thermal_3d_grid(spec: &ThermalGrid3DSpec) -> CadResult<ThermalGrid3DReport> {
    validate_pos("length_x_m", spec.length_x_m)?;
    validate_pos("length_y_m", spec.length_y_m)?;
    validate_pos("length_z_m", spec.length_z_m)?;
    validate_pos("conductivity_w_mk", spec.conductivity_w_mk)?;
    validate_finite("heat_generation_w_m3", spec.heat_generation_w_m3)?;
    spec.x_min.validate("x_min")?;
    spec.x_max.validate("x_max")?;
    spec.y_min.validate("y_min")?;
    spec.y_max.validate("y_max")?;
    spec.z_min.validate("z_min")?;
    spec.z_max.validate("z_max")?;

    if spec.nx < 3 || spec.ny < 3 || spec.nz < 3 {
        return Err(CadError::InvalidParameter {
            name: "nx/ny/nz".to_string(),
            reason: "3D thermal grid requires nx, ny, nz >= 3".to_string(),
        });
    }
    let total = spec.nx.saturating_mul(spec.ny).saturating_mul(spec.nz);
    if total > MAX_THERMAL_3D_GRID_NODES {
        return Err(CadError::InvalidParameter {
            name: "grid_size".to_string(),
            reason: format!("3D grid node count {total} exceeds limit {MAX_THERMAL_3D_GRID_NODES}"),
        });
    }
    if !spec.x_min.is_anchor()
        && !spec.x_max.is_anchor()
        && !spec.y_min.is_anchor()
        && !spec.y_max.is_anchor()
        && !spec.z_min.is_anchor()
        && !spec.z_max.is_anchor()
    {
        return Err(CadError::InvalidGeometry(
            "3D thermal conduction problem is singular: at least one Dirichlet or Convective face is required".to_string(),
        ));
    }

    let nx = spec.nx;
    let ny = spec.ny;
    let nz = spec.nz;
    let dx = spec.length_x_m / ((nx - 1) as f64);
    let dy = spec.length_y_m / ((ny - 1) as f64);
    let dz = spec.length_z_m / ((nz - 1) as f64);
    let k = spec.conductivity_w_mk;

    let idx3 = |i: usize, j: usize, m: usize| -> usize { (m * ny + j) * nx + i };

    // Identify Dirichlet nodes and their fixed temperatures
    let mut is_dir = vec![false; total];
    let mut t_fixed = vec![0.0; total];
    for m in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let mut sum = 0.0;
                let mut cnt = 0usize;
                if i == 0 {
                    if let ThermalBoundary3D::Dirichlet { temperature_c } = spec.x_min {
                        sum += temperature_c;
                        cnt += 1;
                    }
                }
                if i == nx - 1 {
                    if let ThermalBoundary3D::Dirichlet { temperature_c } = spec.x_max {
                        sum += temperature_c;
                        cnt += 1;
                    }
                }
                if j == 0 {
                    if let ThermalBoundary3D::Dirichlet { temperature_c } = spec.y_min {
                        sum += temperature_c;
                        cnt += 1;
                    }
                }
                if j == ny - 1 {
                    if let ThermalBoundary3D::Dirichlet { temperature_c } = spec.y_max {
                        sum += temperature_c;
                        cnt += 1;
                    }
                }
                if m == 0 {
                    if let ThermalBoundary3D::Dirichlet { temperature_c } = spec.z_min {
                        sum += temperature_c;
                        cnt += 1;
                    }
                }
                if m == nz - 1 {
                    if let ThermalBoundary3D::Dirichlet { temperature_c } = spec.z_max {
                        sum += temperature_c;
                        cnt += 1;
                    }
                }
                if cnt > 0 {
                    let id = idx3(i, j, m);
                    if let Some(s) = is_dir.get_mut(id) {
                        *s = true;
                    }
                    if let Some(s) = t_fixed.get_mut(id) {
                        *s = sum / (cnt as f64);
                    }
                }
            }
        }
    }

    // Build symmetric positive-definite sparse 7-point operator on free nodes
    let mut free_map: Vec<Option<usize>> = vec![None; total];
    let mut free_coords: Vec<(usize, usize, usize)> = Vec::new();
    for m in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let id = idx3(i, j, m);
                if !*is_dir.get(id).unwrap_or(&false) {
                    let fid = free_coords.len();
                    if let Some(slot) = free_map.get_mut(id) {
                        *slot = Some(fid);
                    }
                    free_coords.push((i, j, m));
                }
            }
        }
    }

    let nf = free_coords.len();
    let mut diag = vec![0.0; nf];
    let mut rhs = vec![0.0; nf];
    let mut neighbors: Vec<Vec<(usize, f64)>> = vec![Vec::new(); nf];

    for (fid, &(i, j, m)) in free_coords.iter().enumerate() {
        let wx = if i == 0 || i == nx - 1 { 0.5 * dx } else { dx };
        let wy = if j == 0 || j == ny - 1 { 0.5 * dy } else { dy };
        let wz = if m == 0 || m == nz - 1 { 0.5 * dz } else { dz };

        let mut d_val = 0.0f64;
        let mut b_val = spec.heat_generation_w_m3 * (wx * wy * wz);
        let mut nbr_list = Vec::with_capacity(6);

        let mut add_nbr = |ni: usize, nj: usize, nm: usize, g: f64| {
            d_val += g;
            let nid = idx3(ni, nj, nm);
            if *is_dir.get(nid).unwrap_or(&false) {
                b_val += g * (*t_fixed.get(nid).unwrap_or(&0.0));
            } else if let Some(Some(nfid)) = free_map.get(nid) {
                nbr_list.push((*nfid, -g));
            }
        };

        if i + 1 < nx {
            add_nbr(i + 1, j, m, k * (wy * wz) / dx);
        }
        if i > 0 {
            add_nbr(i - 1, j, m, k * (wy * wz) / dx);
        }
        if j + 1 < ny {
            add_nbr(i, j + 1, m, k * (wx * wz) / dy);
        }
        if j > 0 {
            add_nbr(i, j - 1, m, k * (wx * wz) / dy);
        }
        if m + 1 < nz {
            add_nbr(i, j, m + 1, k * (wx * wy) / dz);
        }
        if m > 0 {
            add_nbr(i, j, m - 1, k * (wx * wy) / dz);
        }

        let apply_face =
            |bc: ThermalBoundary3D, area: f64, d_acc: &mut f64, b_acc: &mut f64| match bc {
                ThermalBoundary3D::NeumannFlux { heat_flux_w_m2 } => {
                    *b_acc += heat_flux_w_m2 * area;
                }
                ThermalBoundary3D::Convective {
                    h_w_m2k,
                    t_ambient_c,
                } => {
                    let g_c = h_w_m2k * area;
                    *d_acc += g_c;
                    *b_acc += g_c * t_ambient_c;
                }
                ThermalBoundary3D::Dirichlet { .. } => {}
            };

        if i == 0 {
            apply_face(spec.x_min, wy * wz, &mut d_val, &mut b_val);
        }
        if i == nx - 1 {
            apply_face(spec.x_max, wy * wz, &mut d_val, &mut b_val);
        }
        if j == 0 {
            apply_face(spec.y_min, wx * wz, &mut d_val, &mut b_val);
        }
        if j == ny - 1 {
            apply_face(spec.y_max, wx * wz, &mut d_val, &mut b_val);
        }
        if m == 0 {
            apply_face(spec.z_min, wx * wy, &mut d_val, &mut b_val);
        }
        if m == nz - 1 {
            apply_face(spec.z_max, wx * wy, &mut d_val, &mut b_val);
        }

        if let Some(slot) = diag.get_mut(fid) {
            *slot = d_val;
        }
        if let Some(slot) = rhs.get_mut(fid) {
            *slot = b_val;
        }
        if let Some(slot) = neighbors.get_mut(fid) {
            *slot = nbr_list;
        }
    }

    // Solve A * x = rhs via Jacobi-preconditioned Conjugate Gradient
    let mut x = vec![0.0; nf];
    let mut r = rhs.clone();
    let mut z = vec![0.0; nf];
    for idx in 0..nf {
        let di = *diag.get(idx).unwrap_or(&1.0);
        if di <= 1e-15 {
            return Err(CadError::InvalidGeometry(
                "singular 3D thermal system".to_string(),
            ));
        }
        if let Some(slot) = z.get_mut(idx) {
            *slot = (*r.get(idx).unwrap_or(&0.0)) / di;
        }
    }
    let mut p = z.clone();
    let mut rz_old: f64 = r.iter().zip(z.iter()).map(|(a, b)| a * b).sum();
    let rhs_norm = rhs.iter().map(|v| v * v).sum::<f64>().sqrt().max(1.0);
    let tol = 1e-11 * rhs_norm;

    let mut iterations = 0usize;
    let mut residual_norm = r.iter().map(|v| v * v).sum::<f64>().sqrt();
    let max_iters = (nf * 4).clamp(500, 10_000);

    while residual_norm > tol && iterations < max_iters {
        iterations += 1;
        // ap = A * p
        let mut ap = vec![0.0; nf];
        for idx in 0..nf {
            let mut sum = (*diag.get(idx).unwrap_or(&0.0)) * (*p.get(idx).unwrap_or(&0.0));
            if let Some(nbrs) = neighbors.get(idx) {
                for &(nidx, coeff) in nbrs {
                    sum += coeff * (*p.get(nidx).unwrap_or(&0.0));
                }
            }
            if let Some(slot) = ap.get_mut(idx) {
                *slot = sum;
            }
        }
        let pap: f64 = p.iter().zip(ap.iter()).map(|(a, b)| a * b).sum();
        if !pap.is_finite() || pap <= 1e-30 {
            break;
        }
        let alpha = rz_old / pap;
        let mut r_sq = 0.0f64;
        for idx in 0..nf {
            if let Some(xv) = x.get_mut(idx) {
                *xv += alpha * (*p.get(idx).unwrap_or(&0.0));
            }
            if let Some(rv) = r.get_mut(idx) {
                *rv -= alpha * (*ap.get(idx).unwrap_or(&0.0));
                r_sq += (*rv) * (*rv);
            }
        }
        residual_norm = r_sq.sqrt();
        if residual_norm <= tol {
            break;
        }
        let mut rz_new = 0.0f64;
        for idx in 0..nf {
            let di = *diag.get(idx).unwrap_or(&1.0);
            let zv = (*r.get(idx).unwrap_or(&0.0)) / di;
            if let Some(slot) = z.get_mut(idx) {
                *slot = zv;
            }
            rz_new += (*r.get(idx).unwrap_or(&0.0)) * zv;
        }
        let beta = if rz_old.abs() > 1e-30 {
            rz_new / rz_old
        } else {
            0.0
        };
        for idx in 0..nf {
            if let Some(pv) = p.get_mut(idx) {
                *pv = (*z.get(idx).unwrap_or(&0.0)) + beta * (*pv);
            }
        }
        rz_old = rz_new;
    }

    // Reconstruct full 3D temperature field
    let mut temps = t_fixed;
    for (fid, &(i, j, m)) in free_coords.iter().enumerate() {
        let id = idx3(i, j, m);
        if let Some(slot) = temps.get_mut(id) {
            *slot = *x.get(fid).unwrap_or(&0.0);
        }
    }

    let mut t_min_c = f64::INFINITY;
    let mut t_max_c = f64::NEG_INFINITY;
    for &tv in &temps {
        t_min_c = t_min_c.min(tv);
        t_max_c = t_max_c.max(tv);
    }
    let t_at = |i: usize, j: usize, m: usize| -> f64 { *temps.get(idx3(i, j, m)).unwrap_or(&0.0) };
    let t_center_c = t_at(nx / 2, ny / 2, nz / 2);

    // Compute heat entering through x_min and x_max faces
    let mut q_x_min_w = 0.0f64;
    let mut q_x_max_w = 0.0f64;
    for m in 0..nz {
        let wz = if m == 0 || m == nz - 1 { 0.5 * dz } else { dz };
        for j in 0..ny {
            let wy = if j == 0 || j == ny - 1 { 0.5 * dy } else { dy };
            let area = wy * wz;
            q_x_min_w += match spec.x_min {
                ThermalBoundary3D::NeumannFlux { heat_flux_w_m2 } => heat_flux_w_m2 * area,
                ThermalBoundary3D::Convective {
                    h_w_m2k,
                    t_ambient_c,
                } => h_w_m2k * area * (t_ambient_c - t_at(0, j, m)),
                ThermalBoundary3D::Dirichlet { .. } => {
                    k * area / dx * (t_at(0, j, m) - t_at(1, j, m))
                }
            };
            q_x_max_w += match spec.x_max {
                ThermalBoundary3D::NeumannFlux { heat_flux_w_m2 } => heat_flux_w_m2 * area,
                ThermalBoundary3D::Convective {
                    h_w_m2k,
                    t_ambient_c,
                } => h_w_m2k * area * (t_ambient_c - t_at(nx - 1, j, m)),
                ThermalBoundary3D::Dirichlet { .. } => {
                    k * area / dx * (t_at(nx - 1, j, m) - t_at(nx - 2, j, m))
                }
            };
        }
    }

    let q_ref = q_x_min_w.abs().max(q_x_max_w.abs());
    let effective_r_th_kw = if q_ref > 1e-12 && (t_max_c - t_min_c) > 1e-12 {
        Some((t_max_c - t_min_c) / q_ref)
    } else {
        None
    };

    Ok(ThermalGrid3DReport {
        name: spec.name.clone(),
        nx,
        ny,
        nz,
        iterations,
        residual_norm,
        t_min_c,
        t_max_c,
        t_center_c,
        q_x_min_w,
        q_x_max_w,
        effective_r_th_kw,
    })
}

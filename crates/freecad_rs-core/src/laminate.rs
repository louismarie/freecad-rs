use crate::error::{CadError, CadResult};
use crate::mesh::TriangleMesh;
use crate::primitives::make_box;
use serde::{Deserialize, Serialize};

/// Maximum number of plies permitted in a single composite laminate specification.
pub const MAX_LAMINATE_PLIES: usize = 512;

/// Default Tsai-Hahn interaction parameter `F12* = -0.5` (`F12 = F12* * sqrt(F11 * F22)`).
pub const DEFAULT_TSAI_WU_F12_STAR: f64 = -0.5;

fn default_tsai_wu_f12_star() -> f64 {
    DEFAULT_TSAI_WU_F12_STAR
}

fn default_density_g_cm3() -> f64 {
    1.60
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

/// Built-in aerospace & industrial composite ply material presets.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum CompositeMaterialPreset {
    /// T300/5208 graphite-epoxy (classic Jones / Tsai-Pagano aerospace benchmark).
    CarbonEpoxyT3005208,
    /// AS4/3501-6 aerospace carbon-epoxy (asymmetric tension/compression strengths).
    CarbonEpoxyAs435016,
    /// IM7/8552 high-modulus aerospace carbon-epoxy.
    CarbonEpoxyIm78552,
    /// E-Glass/Epoxy structural fiberglass lamina.
    EGlassEpoxy,
    /// Kevlar-49/Epoxy aramid-fiber lamina (low compressive strength).
    Kevlar49Epoxy,
    /// Isotropic Aluminum 6061-T6 reference lamina (for isotropic plate & von Mises verification).
    IsotropicAl6061,
}

impl CompositeMaterialPreset {
    /// Return standard engineering elastic, strength, and thermal properties for this preset.
    pub fn properties(self) -> OrthotropicPlyMaterial {
        match self {
            CompositeMaterialPreset::CarbonEpoxyT3005208 => OrthotropicPlyMaterial {
                name: "CarbonEpoxy_T300_5208".to_string(),
                e1_mpa: 181_000.0,
                e2_mpa: 10_300.0,
                nu12: 0.28,
                g12_mpa: 7_170.0,
                xt_mpa: 1_500.0,
                xc_mpa: 1_500.0,
                yt_mpa: 40.0,
                yc_mpa: 246.0,
                s12_mpa: 68.0,
                tsai_wu_f12_star: DEFAULT_TSAI_WU_F12_STAR,
                density_g_cm3: 1.60,
                alpha1_per_c: 0.02e-6,
                alpha2_per_c: 22.5e-6,
            },
            CompositeMaterialPreset::CarbonEpoxyAs435016 => OrthotropicPlyMaterial {
                name: "CarbonEpoxy_AS4_3501_6".to_string(),
                e1_mpa: 142_000.0,
                e2_mpa: 10_300.0,
                nu12: 0.27,
                g12_mpa: 7_200.0,
                xt_mpa: 2_280.0,
                xc_mpa: 1_440.0,
                yt_mpa: 57.0,
                yc_mpa: 228.0,
                s12_mpa: 71.0,
                tsai_wu_f12_star: DEFAULT_TSAI_WU_F12_STAR,
                density_g_cm3: 1.58,
                alpha1_per_c: -0.9e-6,
                alpha2_per_c: 27.0e-6,
            },
            CompositeMaterialPreset::CarbonEpoxyIm78552 => OrthotropicPlyMaterial {
                name: "CarbonEpoxy_IM7_8552".to_string(),
                e1_mpa: 161_000.0,
                e2_mpa: 11_380.0,
                nu12: 0.32,
                g12_mpa: 5_170.0,
                xt_mpa: 2_723.0,
                xc_mpa: 1_690.0,
                yt_mpa: 111.0,
                yc_mpa: 250.0,
                s12_mpa: 120.0,
                tsai_wu_f12_star: DEFAULT_TSAI_WU_F12_STAR,
                density_g_cm3: 1.59,
                alpha1_per_c: -0.5e-6,
                alpha2_per_c: 25.0e-6,
            },
            CompositeMaterialPreset::EGlassEpoxy => OrthotropicPlyMaterial {
                name: "EGlass_Epoxy".to_string(),
                e1_mpa: 38_600.0,
                e2_mpa: 8_270.0,
                nu12: 0.26,
                g12_mpa: 4_140.0,
                xt_mpa: 1_062.0,
                xc_mpa: 610.0,
                yt_mpa: 31.0,
                yc_mpa: 118.0,
                s12_mpa: 72.0,
                tsai_wu_f12_star: DEFAULT_TSAI_WU_F12_STAR,
                density_g_cm3: 1.80,
                alpha1_per_c: 8.6e-6,
                alpha2_per_c: 22.1e-6,
            },
            CompositeMaterialPreset::Kevlar49Epoxy => OrthotropicPlyMaterial {
                name: "Kevlar49_Epoxy".to_string(),
                e1_mpa: 76_000.0,
                e2_mpa: 5_500.0,
                nu12: 0.34,
                g12_mpa: 2_300.0,
                xt_mpa: 1_400.0,
                xc_mpa: 235.0,
                yt_mpa: 12.0,
                yc_mpa: 53.0,
                s12_mpa: 34.0,
                tsai_wu_f12_star: DEFAULT_TSAI_WU_F12_STAR,
                density_g_cm3: 1.46,
                alpha1_per_c: -4.0e-6,
                alpha2_per_c: 79.0e-6,
            },
            CompositeMaterialPreset::IsotropicAl6061 => {
                let e = 68_900.0;
                let nu = 0.33;
                let g = e / (2.0 * (1.0 + nu));
                let sy = 276.0;
                OrthotropicPlyMaterial {
                    name: "Isotropic_Al6061_T6".to_string(),
                    e1_mpa: e,
                    e2_mpa: e,
                    nu12: nu,
                    g12_mpa: g,
                    xt_mpa: sy,
                    xc_mpa: sy,
                    yt_mpa: sy,
                    yc_mpa: sy,
                    s12_mpa: sy / 3.0_f64.sqrt(),
                    tsai_wu_f12_star: DEFAULT_TSAI_WU_F12_STAR,
                    density_g_cm3: 2.70,
                    alpha1_per_c: 23.6e-6,
                    alpha2_per_c: 23.6e-6,
                }
            }
        }
    }
}

/// Orthotropic unidirectional composite ply material properties (units: MPa, g/cm^3, 1/degC).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct OrthotropicPlyMaterial {
    pub name: String,
    /// Longitudinal (fiber-direction) elastic modulus `E1` (MPa).
    pub e1_mpa: f64,
    /// Transverse (matrix-direction) elastic modulus `E2` (MPa).
    pub e2_mpa: f64,
    /// Major Poisson's ratio `nu12` (`nu21 = nu12 * E2 / E1`).
    pub nu12: f64,
    /// In-plane shear modulus `G12` (MPa).
    pub g12_mpa: f64,
    /// Longitudinal tensile strength `Xt` (MPa, > 0).
    pub xt_mpa: f64,
    /// Longitudinal compressive strength magnitude `Xc` (MPa, > 0).
    pub xc_mpa: f64,
    /// Transverse tensile strength `Yt` (MPa, > 0).
    pub yt_mpa: f64,
    /// Transverse compressive strength magnitude `Yc` (MPa, > 0).
    pub yc_mpa: f64,
    /// In-plane shear strength `S12` (MPa, > 0).
    pub s12_mpa: f64,
    /// Normalized Tsai-Wu interaction parameter `F12*` in `(-1, 1)` (default `-0.5`).
    #[serde(default = "default_tsai_wu_f12_star")]
    pub tsai_wu_f12_star: f64,
    /// Material density in `g/cm^3` (default `1.60`).
    #[serde(default = "default_density_g_cm3")]
    pub density_g_cm3: f64,
    /// Longitudinal coefficient of thermal expansion `alpha_1` (`1/degC`, default `0.0`).
    #[serde(default)]
    pub alpha1_per_c: f64,
    /// Transverse coefficient of thermal expansion `alpha_2` (`1/degC`, default `0.0`).
    #[serde(default)]
    pub alpha2_per_c: f64,
}

impl OrthotropicPlyMaterial {
    /// Construct an isotropic ply from `(E, nu, yield_strength)` where Tsai-Hill and Tsai-Wu
    /// (`F12* = -0.5`, `S12 = sy / sqrt(3)`) reduce identically to the von Mises criterion.
    pub fn isotropic(name: impl Into<String>, e_mpa: f64, nu: f64, yield_mpa: f64) -> Self {
        let g = e_mpa / (2.0 * (1.0 + nu));
        Self {
            name: name.into(),
            e1_mpa: e_mpa,
            e2_mpa: e_mpa,
            nu12: nu,
            g12_mpa: g,
            xt_mpa: yield_mpa,
            xc_mpa: yield_mpa,
            yt_mpa: yield_mpa,
            yc_mpa: yield_mpa,
            s12_mpa: yield_mpa / 3.0_f64.sqrt(),
            tsai_wu_f12_star: DEFAULT_TSAI_WU_F12_STAR,
            density_g_cm3: 2.70,
            alpha1_per_c: 0.0,
            alpha2_per_c: 0.0,
        }
    }

    /// Minor Poisson's ratio `nu21 = nu12 * E2 / E1`.
    pub fn nu21(&self) -> f64 {
        self.nu12 * (self.e2_mpa / self.e1_mpa)
    }

    /// Validate thermodynamic positive-definiteness and strength positivity.
    pub fn validate(&self) -> CadResult<()> {
        validate_positive("e1_mpa", self.e1_mpa)?;
        validate_positive("e2_mpa", self.e2_mpa)?;
        validate_positive("g12_mpa", self.g12_mpa)?;
        validate_finite("nu12", self.nu12)?;
        validate_positive("xt_mpa", self.xt_mpa)?;
        validate_positive("xc_mpa", self.xc_mpa)?;
        validate_positive("yt_mpa", self.yt_mpa)?;
        validate_positive("yc_mpa", self.yc_mpa)?;
        validate_positive("s12_mpa", self.s12_mpa)?;
        validate_positive("density_g_cm3", self.density_g_cm3)?;
        validate_finite("alpha1_per_c", self.alpha1_per_c)?;
        validate_finite("alpha2_per_c", self.alpha2_per_c)?;
        validate_finite("tsai_wu_f12_star", self.tsai_wu_f12_star)?;

        let nu21 = self.nu21();
        let delta = 1.0 - self.nu12 * nu21;
        if !delta.is_finite() || delta <= 1e-9 {
            return Err(CadError::InvalidParameter {
                name: "nu12".to_string(),
                reason: format!(
                    "violates orthotropic positive-definiteness (1 - nu12*nu21 = {delta:.6e} <= 0)"
                ),
            });
        }
        if self.tsai_wu_f12_star <= -1.0 + 1e-9 || self.tsai_wu_f12_star >= 1.0 - 1e-9 {
            return Err(CadError::InvalidParameter {
                name: "tsai_wu_f12_star".to_string(),
                reason: format!(
                    "must satisfy |F12*| < 1 for closed Tsai-Wu failure envelope, got {}",
                    self.tsai_wu_f12_star
                ),
            });
        }
        Ok(())
    }
}

/// Single ply inside a laminated composite plate (ordered bottom `-H/2` to top `+H/2`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct LaminatePlySpec {
    /// Fiber orientation angle `theta` in degrees measured CCW from global X axis.
    pub angle_deg: f64,
    /// Ply thickness `t_k` in mm (`> 0`).
    pub thickness_mm: f64,
    /// Optional per-ply material override (falls back to `LaminateSpec.default_material` if `None`).
    #[serde(default)]
    pub material: Option<OrthotropicPlyMaterial>,
}

/// Applied mechanical resultants (`N` in N/mm, `M` in N*mm/mm = N) and optional uniform thermal delta.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Default)]
pub struct LaminateLoads {
    /// In-plane membrane force resultants `[Nx, Ny, Nxy]` in `N/mm`.
    #[serde(default)]
    pub n_n_per_mm: [f64; 3],
    /// Bending & twisting moment resultants `[Mx, My, Mxy]` in `N*mm/mm` (`N`).
    #[serde(default)]
    pub m_n_mm_per_mm: [f64; 3],
    /// Uniform cure/operating temperature change `delta_T` in `degC` (default `0.0`).
    #[serde(default)]
    pub delta_t_c: f64,
}

/// Complete specification of a composite laminate plate for Classical Lamination Theory (CLT) analysis.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct LaminateSpec {
    pub name: String,
    /// Default ply material used for any ply whose `material` field is `None`.
    #[serde(default)]
    pub default_material: Option<OrthotropicPlyMaterial>,
    /// Ordered ply stack from bottom (`z = -H/2`) to top (`z = +H/2`).
    pub plies: Vec<LaminatePlySpec>,
    /// Applied in-plane forces, moments, and optional temperature delta.
    #[serde(default)]
    pub loads: LaminateLoads,
}

impl LaminateSpec {
    /// Build a laminate from an explicit bottom-to-top angle sequence and uniform ply thickness.
    pub fn from_angles(
        name: impl Into<String>,
        material: OrthotropicPlyMaterial,
        angles_deg: &[f64],
        ply_thickness_mm: f64,
        loads: LaminateLoads,
    ) -> Self {
        let plies = angles_deg
            .iter()
            .map(|&angle_deg| LaminatePlySpec {
                angle_deg,
                thickness_mm: ply_thickness_mm,
                material: None,
            })
            .collect();
        Self {
            name: name.into(),
            default_material: Some(material),
            plies,
            loads,
        }
    }

    /// Build a symmetric laminate `[theta_1/.../theta_m]s` by mirroring `half_angles_deg`.
    pub fn symmetric(
        name: impl Into<String>,
        material: OrthotropicPlyMaterial,
        half_angles_deg: &[f64],
        ply_thickness_mm: f64,
        loads: LaminateLoads,
    ) -> Self {
        let mut full = Vec::with_capacity(half_angles_deg.len() * 2);
        full.extend_from_slice(half_angles_deg);
        full.extend(half_angles_deg.iter().rev().copied());
        Self::from_angles(name, material, &full, ply_thickness_mm, loads)
    }

    /// Build a laminate directly from standard aerospace layup notation, e.g.
    /// `"[0/45/-45/90]s"`, `"[0/±45/90]s"`, `"[0/90]2s"`, `"[0_2/90]s"`, `"[0/90]"`.
    pub fn from_layup_code(
        name: impl Into<String>,
        material: OrthotropicPlyMaterial,
        layup_code: &str,
        ply_thickness_mm: f64,
        loads: LaminateLoads,
    ) -> CadResult<Self> {
        let angles = parse_layup_code(layup_code)?;
        Ok(Self::from_angles(
            name,
            material,
            &angles,
            ply_thickness_mm,
            loads,
        ))
    }
}

/// Dominant Maximum-Stress failure mode.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum FailureMode {
    None,
    FiberTension,
    FiberCompression,
    MatrixTension,
    MatrixCompression,
    InPlaneShear,
}

/// Location within a ply where the worst-case failure index occurs.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum PlySurface {
    Bottom,
    Mid,
    Top,
}

/// Failure evaluation at a single point `(sigma_1, sigma_2, tau_12)` under Max-Stress, Tsai-Hill,
/// and Tsai-Wu criteria.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct PlyFailureEvaluation {
    /// Material-axis stresses `[sigma_1, sigma_2, tau_12]` (MPa).
    pub stress_12_mpa: [f64; 3],
    /// Maximum-Stress failure index (`>= 1.0` indicates failure).
    pub max_stress_fi: f64,
    /// Maximum-Stress reserve factor / strength ratio (`RF = 1 / FI`, `None` at zero stress).
    pub max_stress_rf: Option<f64>,
    /// Dominant Maximum-Stress mode.
    pub max_stress_mode: FailureMode,
    /// Tsai-Hill quadratic failure index (`>= 1.0` indicates failure).
    pub tsai_hill_fi: f64,
    /// Tsai-Hill reserve factor / strength ratio (`RF = 1 / sqrt(FI)`, `None` at zero stress).
    pub tsai_hill_rf: Option<f64>,
    /// Tsai-Wu tensor-polynomial failure index (`a + b`, `>= 1.0` indicates failure).
    pub tsai_wu_fi: f64,
    /// Exact Tsai-Wu reserve factor / strength ratio (unique positive root of `a R^2 + b R - 1 = 0`).
    pub tsai_wu_rf: Option<f64>,
}

/// Per-ply solved stress/strain and failure analysis across bottom, mid, and top surfaces.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlyStressReport {
    /// 0-based ply index from bottom (`z = -H/2`) to top (`z = +H/2`).
    pub ply_index: usize,
    pub material_name: String,
    pub angle_deg: f64,
    pub thickness_mm: f64,
    pub z_bottom_mm: f64,
    pub z_mid_mm: f64,
    pub z_top_mm: f64,
    /// Rotated reduced stiffness matrix `[Q_bar(theta)]` (MPa).
    pub q_bar_mpa: [[f64; 3]; 3],
    /// Global strains `[eps_x, eps_y, gamma_xy]` at bottom and top of ply.
    pub strain_xy_bottom: [f64; 3],
    pub strain_xy_top: [f64; 3],
    /// Global stresses `[sigma_x, sigma_y, tau_xy]` (MPa) at bottom and top of ply.
    pub stress_xy_bottom_mpa: [f64; 3],
    pub stress_xy_top_mpa: [f64; 3],
    /// Fiber-axis strains `[eps_1, eps_2, gamma_12]` at bottom and top of ply.
    pub strain_12_bottom: [f64; 3],
    pub strain_12_top: [f64; 3],
    /// Fiber-axis stresses `[sigma_1, sigma_2, tau_12]` (MPa) at bottom, mid, and top of ply.
    pub stress_12_bottom_mpa: [f64; 3],
    pub stress_12_mid_mpa: [f64; 3],
    pub stress_12_top_mpa: [f64; 3],
    /// Failure evaluations at ply bottom and top surfaces.
    pub failure_bottom: PlyFailureEvaluation,
    pub failure_top: PlyFailureEvaluation,
    /// Worst-case (maximum FI / minimum RF) failure metrics across the ply.
    pub max_stress_fi: f64,
    pub max_stress_rf: Option<f64>,
    pub max_stress_mode: FailureMode,
    pub tsai_hill_fi: f64,
    pub tsai_hill_rf: Option<f64>,
    pub tsai_wu_fi: f64,
    pub tsai_wu_rf: Option<f64>,
    pub critical_surface_tsai_wu: PlySurface,
}

/// Complete Classical Lamination Theory (CLT) `[A][B][D]` and First-Ply Failure (FPF) report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct LaminateReport {
    pub name: String,
    pub ply_count: usize,
    pub total_thickness_mm: f64,
    pub areal_density_g_m2: f64,
    /// Extensional stiffness matrix `[A]` (`N/mm`).
    pub a_matrix: [[f64; 3]; 3],
    /// Bending-extension coupling stiffness matrix `[B]` (`N`).
    pub b_matrix: [[f64; 3]; 3],
    /// Bending stiffness matrix `[D]` (`N*mm`).
    pub d_matrix: [[f64; 3]; 3],
    /// Full 6x6 `[A B; B D]` stiffness matrix.
    pub abd_matrix: [[f64; 6]; 6],
    /// Full 6x6 inverse compliance matrix `[a b; b^T d] = [ABD]^{-1}`.
    pub abd_compliance: [[f64; 6]; 6],
    /// Maximum absolute entry of `[B]` (`N`).
    pub b_max_abs: f64,
    /// Dimensionless norm `max|B| / (max|A| * H)` (zero `< 1e-10` for symmetric laminates).
    pub b_relative_norm: f64,
    /// True if stacking sequence is symmetric ply-by-ply.
    pub is_layup_symmetric: bool,
    /// True if `[B] == 0` numerically (`b_relative_norm < 1e-10`).
    pub is_symmetric_matrix: bool,
    /// True if laminate is balanced (`|A16|, |A26| < 1e-10 * max|A|`).
    pub is_balanced: bool,
    /// True if laminate is in-plane quasi-isotropic (`A11 == A22`, `A16 == A26 == 0`, `A66 == (A11 - A12)/2`).
    pub is_quasi_isotropic_in_plane: bool,
    /// Effective laminate in-plane moduli `[Ex_eff, Ey_eff, Gxy_eff]` (MPa) and Poisson's ratio `nu_xy_eff`.
    pub ex_eff_mpa: f64,
    pub ey_eff_mpa: f64,
    pub gxy_eff_mpa: f64,
    pub nu_xy_eff: f64,
    /// Effective laminate flexural moduli `[Ex_flex, Ey_flex, Gxy_flex]` (MPa).
    pub ex_flex_mpa: f64,
    pub ey_flex_mpa: f64,
    pub gxy_flex_mpa: f64,
    /// Applied mechanical loads `[Nx, Ny, Nxy]` (`N/mm`) and `[Mx, My, Mxy]` (`N`).
    pub applied_n: [f64; 3],
    pub applied_m: [f64; 3],
    /// Equivalent thermal force & moment resultants `[N_th, M_th]` when `delta_t_c != 0`.
    pub thermal_n: [f64; 3],
    pub thermal_m: [f64; 3],
    /// Solved mid-plane engineering strains `[eps_x0, eps_y0, gamma_xy0]`.
    pub midplane_strain: [f64; 3],
    /// Solved plate curvatures `[kappa_x, kappa_y, kappa_xy]` (`1/mm`).
    pub curvature_per_mm: [f64; 3],
    /// Infinity-norm residual of `[ABD] * [eps0; kappa] - [N_tot; M_tot]`.
    pub equilibrium_residual: f64,
    /// Reconstructed stress resultants integrated back from ply stresses (`[N_int, M_int]`).
    pub integrated_n: [f64; 3],
    pub integrated_m: [f64; 3],
    /// Strain energy per unit laminate area (`N*mm / mm^2 = N/mm`).
    pub strain_energy_per_area: f64,
    /// First-Ply Failure (FPF) summary under Tsai-Wu criterion.
    pub fpf_tsai_wu_max_fi: f64,
    pub fpf_tsai_wu_rf: Option<f64>,
    pub fpf_tsai_wu_ply: Option<usize>,
    pub is_safe_tsai_wu: bool,
    /// First-Ply Failure (FPF) summary under Tsai-Hill criterion.
    pub fpf_tsai_hill_max_fi: f64,
    pub fpf_tsai_hill_rf: Option<f64>,
    pub fpf_tsai_hill_ply: Option<usize>,
    pub is_safe_tsai_hill: bool,
    /// First-Ply Failure (FPF) summary under Maximum-Stress criterion.
    pub fpf_max_stress_max_fi: f64,
    pub fpf_max_stress_rf: Option<f64>,
    pub fpf_max_stress_ply: Option<usize>,
    pub fpf_max_stress_mode: FailureMode,
    pub is_safe_max_stress: bool,
    /// Applied mechanical loads scaled by `fpf_tsai_wu_rf` (exact FPF load envelope point when `delta_t == 0`).
    pub fpf_loads_tsai_wu_n: Option<[f64; 3]>,
    pub fpf_loads_tsai_wu_m: Option<[f64; 3]>,
    /// Detailed per-ply stress, strain, and failure evaluations.
    pub plies: Vec<PlyStressReport>,
}

/// Parse standard aerospace composite layup shorthand into bottom-to-top ply angles in degrees.
///
/// Supported forms include:
/// - `[0/45/-45/90]s` (symmetric mirror)
/// - `[0/±45/90]s` or `[0/+-45/90]s` (plus-minus pair expansion)
/// - `[0/90]2s` (sublaminate repeat `2` followed by symmetric mirror)
/// - `[0_2/90_3]s` (individual ply repeat)
/// - `[0/90_bar]s` (odd symmetric layup with middle ply not duplicated)
/// - `[0/45/-45/90]` or `[0/45/-45/90]T` (explicit full stack)
pub fn parse_layup_code(code: &str) -> CadResult<Vec<f64>> {
    let trimmed = code.trim();
    if trimmed.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "layup_code".to_string(),
            reason: "layup code cannot be empty".to_string(),
        });
    }

    let open = trimmed
        .find('[')
        .ok_or_else(|| CadError::InvalidParameter {
            name: "layup_code".to_string(),
            reason: "expected opening '[' in layup code".to_string(),
        })?;
    let close = trimmed
        .rfind(']')
        .ok_or_else(|| CadError::InvalidParameter {
            name: "layup_code".to_string(),
            reason: "expected closing ']' in layup code".to_string(),
        })?;
    if open != 0 || close <= open + 1 {
        return Err(CadError::InvalidParameter {
            name: "layup_code".to_string(),
            reason: format!("malformed bracket syntax in layup code `{trimmed}`"),
        });
    }

    let body = trimmed.get(open + 1..close).unwrap_or("");
    let suffix = trimmed.get(close + 1..).unwrap_or("").trim();

    let mut repeat: usize = 1;
    let mut symmetric = false;
    if !suffix.is_empty() {
        let mut s_rem = suffix;
        if let Some(stripped) = s_rem.strip_suffix('s').or_else(|| s_rem.strip_suffix('S')) {
            symmetric = true;
            s_rem = stripped;
        } else if let Some(stripped) = s_rem.strip_suffix('t').or_else(|| s_rem.strip_suffix('T')) {
            s_rem = stripped;
        }
        if !s_rem.is_empty() {
            repeat = s_rem
                .parse::<usize>()
                .map_err(|_| CadError::InvalidParameter {
                    name: "layup_code".to_string(),
                    reason: format!("invalid layup suffix `{suffix}`"),
                })?;
            if repeat == 0 || repeat > MAX_LAMINATE_PLIES {
                return Err(CadError::InvalidParameter {
                    name: "layup_code".to_string(),
                    reason: format!(
                        "repeat count {repeat} out of valid range 1..={MAX_LAMINATE_PLIES}"
                    ),
                });
            }
        }
    }

    let mut base_angles = Vec::new();
    let mut last_is_bar = false;
    let tokens: Vec<&str> = body.split('/').collect();
    if tokens.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "layup_code".to_string(),
            reason: "layup contains no ply angles".to_string(),
        });
    }

    for (idx, raw_tok) in tokens.iter().enumerate() {
        let mut tok = raw_tok.trim();
        if tok.is_empty() {
            return Err(CadError::InvalidParameter {
                name: "layup_code".to_string(),
                reason: "empty ply token between '/' separators".to_string(),
            });
        }

        // Check `_bar` odd-symmetric center ply marker (only valid on last token of symmetric layup)
        let is_bar = if let Some(stripped) = tok.strip_suffix("_bar") {
            if !symmetric || idx + 1 != tokens.len() {
                return Err(CadError::InvalidParameter {
                    name: "layup_code".to_string(),
                    reason: "`_bar` center-ply marker is only valid on the final token of a symmetric `[...]s` layup".to_string(),
                });
            }
            tok = stripped;
            true
        } else {
            false
        };

        // Check `_N` individual ply repetition
        let (angle_str, ply_rep) = if let Some((lhs, rhs)) = tok.rsplit_once('_') {
            let n = rhs
                .parse::<usize>()
                .map_err(|_| CadError::InvalidParameter {
                    name: "layup_code".to_string(),
                    reason: format!("invalid ply repetition `{rhs}` in token `{raw_tok}`"),
                })?;
            if n == 0 || n > MAX_LAMINATE_PLIES {
                return Err(CadError::InvalidParameter {
                    name: "layup_code".to_string(),
                    reason: format!("ply repetition {n} out of range 1..={MAX_LAMINATE_PLIES}"),
                });
            }
            (lhs.trim(), n)
        } else {
            (tok, 1usize)
        };

        // Check `±` or `+-` expansion
        let (pm, num_str) = if let Some(s) = angle_str.strip_prefix('±') {
            (true, s.trim())
        } else if let Some(s) = angle_str.strip_prefix("+-") {
            (true, s.trim())
        } else if let Some(s) = angle_str.strip_prefix("-+") {
            (true, s.trim())
        } else {
            (false, angle_str)
        };

        let val = num_str
            .parse::<f64>()
            .map_err(|_| CadError::InvalidParameter {
                name: "layup_code".to_string(),
                reason: format!("invalid ply angle `{raw_tok}`"),
            })?;
        if !val.is_finite() {
            return Err(CadError::InvalidParameter {
                name: "layup_code".to_string(),
                reason: format!("non-finite ply angle `{raw_tok}`"),
            });
        }

        for _ in 0..ply_rep {
            if pm {
                if angle_str.starts_with("-+") {
                    base_angles.push(-val);
                    base_angles.push(val);
                } else {
                    base_angles.push(val);
                    base_angles.push(-val);
                }
            } else {
                base_angles.push(val);
            }
            if base_angles.len() > MAX_LAMINATE_PLIES {
                return Err(CadError::InvalidParameter {
                    name: "layup_code".to_string(),
                    reason: format!("layup exceeds maximum of {MAX_LAMINATE_PLIES} plies"),
                });
            }
        }

        if is_bar {
            if pm || ply_rep != 1 {
                return Err(CadError::InvalidParameter {
                    name: "layup_code".to_string(),
                    reason: "`_bar` marker cannot be combined with `±` or ply repetition"
                        .to_string(),
                });
            }
            last_is_bar = true;
        }
    }

    let mut half = Vec::new();
    for _ in 0..repeat {
        if half.len() + base_angles.len() > MAX_LAMINATE_PLIES {
            return Err(CadError::InvalidParameter {
                name: "layup_code".to_string(),
                reason: format!("layup exceeds maximum of {MAX_LAMINATE_PLIES} plies"),
            });
        }
        half.extend_from_slice(&base_angles);
    }

    if symmetric {
        let mirror_len = if last_is_bar {
            half.len().saturating_sub(1)
        } else {
            half.len()
        };
        if half.len() + mirror_len > MAX_LAMINATE_PLIES {
            return Err(CadError::InvalidParameter {
                name: "layup_code".to_string(),
                reason: format!("symmetric layup exceeds maximum of {MAX_LAMINATE_PLIES} plies"),
            });
        }
        let mut full = Vec::with_capacity(half.len() + mirror_len);
        full.extend_from_slice(&half);
        for &a in half.iter().take(mirror_len).rev() {
            full.push(a);
        }
        Ok(full)
    } else {
        Ok(half)
    }
}

/// Exact orthotropic reduced stiffness matrix `[Q]` in ply principal material axes `(1, 2, 12)` (MPa).
pub fn orthotropic_reduced_stiffness_q(mat: &OrthotropicPlyMaterial) -> CadResult<[[f64; 3]; 3]> {
    mat.validate()?;
    let nu21 = mat.nu21();
    let delta = 1.0 - mat.nu12 * nu21;
    let q11 = mat.e1_mpa / delta;
    let q22 = mat.e2_mpa / delta;
    let q12 = mat.nu12 * mat.e2_mpa / delta;
    let q66 = mat.g12_mpa;
    Ok([[q11, q12, 0.0], [q12, q22, 0.0], [0.0, 0.0, q66]])
}

/// Stress transformation matrix `[T_sigma(theta)]` mapping global `[sigma_x, sigma_y, tau_xy]`
/// into ply fiber axes `[sigma_1, sigma_2, tau_12]`.
pub fn stress_transform_matrix(angle_deg: f64) -> [[f64; 3]; 3] {
    let rad = angle_deg.to_radians();
    let (s, c) = rad.sin_cos();
    let c2 = c * c;
    let s2 = s * s;
    let sc = s * c;
    [[c2, s2, 2.0 * sc], [s2, c2, -2.0 * sc], [-sc, sc, c2 - s2]]
}

/// Engineering strain transformation matrix `[T_eps(theta)]` mapping global
/// `[eps_x, eps_y, gamma_xy]` into ply fiber axes `[eps_1, eps_2, gamma_12]`.
pub fn strain_transform_matrix(angle_deg: f64) -> [[f64; 3]; 3] {
    let rad = angle_deg.to_radians();
    let (s, c) = rad.sin_cos();
    let c2 = c * c;
    let s2 = s * s;
    let sc = s * c;
    [[c2, s2, sc], [s2, c2, -sc], [-2.0 * sc, 2.0 * sc, c2 - s2]]
}

fn mat3_mul(a: &[[f64; 3]; 3], b: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
        }
    }
    out
}

fn mat3_transpose(a: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    [
        [a[0][0], a[1][0], a[2][0]],
        [a[0][1], a[1][1], a[2][1]],
        [a[0][2], a[1][2], a[2][2]],
    ]
}

fn mat3_vec(m: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

/// Exact rotated reduced stiffness matrix `[Q_bar(theta)] = [T_eps]^T * [Q] * [T_eps]` (MPa).
///
/// Using the congruent transformation `[T_eps]^T [Q] [T_eps]` guarantees exact symmetry and
/// positive-definiteness for all ply angles `theta`.
pub fn rotated_reduced_stiffness_q_bar(
    mat: &OrthotropicPlyMaterial,
    angle_deg: f64,
) -> CadResult<[[f64; 3]; 3]> {
    validate_finite("angle_deg", angle_deg)?;
    let q = orthotropic_reduced_stiffness_q(mat)?;
    let t_eps = strain_transform_matrix(angle_deg);
    let t_eps_t = mat3_transpose(&t_eps);
    let mut q_bar = mat3_mul(&t_eps_t, &mat3_mul(&q, &t_eps));
    // Enforce exact floating-point symmetry
    q_bar[0][1] = 0.5 * (q_bar[0][1] + q_bar[1][0]);
    q_bar[1][0] = q_bar[0][1];
    q_bar[0][2] = 0.5 * (q_bar[0][2] + q_bar[2][0]);
    q_bar[2][0] = q_bar[0][2];
    q_bar[1][2] = 0.5 * (q_bar[1][2] + q_bar[2][1]);
    q_bar[2][1] = q_bar[1][2];
    Ok(q_bar)
}

/// Transform ply thermal expansion coefficients `[alpha_1, alpha_2, 0]` to global `[alpha_x, alpha_y, alpha_xy]`.
fn rotated_thermal_expansion(alpha1: f64, alpha2: f64, angle_deg: f64) -> [f64; 3] {
    let rad = angle_deg.to_radians();
    let (s, c) = rad.sin_cos();
    let c2 = c * c;
    let s2 = s * s;
    let sc = s * c;
    [
        alpha1 * c2 + alpha2 * s2,
        alpha1 * s2 + alpha2 * c2,
        2.0 * (alpha1 - alpha2) * sc,
    ]
}

/// Evaluate Maximum-Stress, Tsai-Hill, and Tsai-Wu failure indices & exact reserve factors
/// (strength ratios `R`) for a ply stress state `[sigma_1, sigma_2, tau_12]` in material axes (MPa).
pub fn evaluate_ply_failure(
    mat: &OrthotropicPlyMaterial,
    stress_12_mpa: [f64; 3],
) -> CadResult<PlyFailureEvaluation> {
    mat.validate()?;
    for (i, &s) in stress_12_mpa.iter().enumerate() {
        validate_finite(&format!("stress_12_mpa[{i}]"), s)?;
    }

    let s1 = stress_12_mpa[0];
    let s2 = stress_12_mpa[1];
    let t12 = stress_12_mpa[2];

    let stress_norm = s1.abs().max(s2.abs()).max(t12.abs());
    if stress_norm <= 1e-18 {
        return Ok(PlyFailureEvaluation {
            stress_12_mpa,
            max_stress_fi: 0.0,
            max_stress_rf: None,
            max_stress_mode: FailureMode::None,
            tsai_hill_fi: 0.0,
            tsai_hill_rf: None,
            tsai_wu_fi: 0.0,
            tsai_wu_rf: None,
        });
    }

    // 1. Maximum Stress Criterion
    let (r1, mode1) = if s1 >= 0.0 {
        (s1 / mat.xt_mpa, FailureMode::FiberTension)
    } else {
        (-s1 / mat.xc_mpa, FailureMode::FiberCompression)
    };
    let (r2, mode2) = if s2 >= 0.0 {
        (s2 / mat.yt_mpa, FailureMode::MatrixTension)
    } else {
        (-s2 / mat.yc_mpa, FailureMode::MatrixCompression)
    };
    let r12 = t12.abs() / mat.s12_mpa;

    let (max_stress_fi, max_stress_mode) = if r1 >= r2 && r1 >= r12 {
        (r1, mode1)
    } else if r2 >= r12 {
        (r2, mode2)
    } else {
        (r12, FailureMode::InPlaneShear)
    };
    let max_stress_rf = if max_stress_fi > 1e-18 {
        Some(1.0 / max_stress_fi)
    } else {
        None
    };

    // 2. Tsai-Hill Criterion (sign-dependent active normal strengths X, Y)
    let x_act = if s1 >= 0.0 { mat.xt_mpa } else { mat.xc_mpa };
    let y_act = if s2 >= 0.0 { mat.yt_mpa } else { mat.yc_mpa };
    let tsai_hill_fi = (s1 / x_act).powi(2) - (s1 * s2) / (x_act * x_act)
        + (s2 / y_act).powi(2)
        + (t12 / mat.s12_mpa).powi(2);
    let tsai_hill_rf = if tsai_hill_fi > 1e-30 {
        Some(1.0 / tsai_hill_fi.sqrt())
    } else {
        None
    };

    // 3. Tsai-Wu Tensor Polynomial Criterion
    let f1 = 1.0 / mat.xt_mpa - 1.0 / mat.xc_mpa;
    let f2 = 1.0 / mat.yt_mpa - 1.0 / mat.yc_mpa;
    let f11 = 1.0 / (mat.xt_mpa * mat.xc_mpa);
    let f22 = 1.0 / (mat.yt_mpa * mat.yc_mpa);
    let f66 = 1.0 / (mat.s12_mpa * mat.s12_mpa);
    let f12 = mat.tsai_wu_f12_star * (f11 * f22).sqrt();

    let quad_a = f11 * s1 * s1 + f22 * s2 * s2 + f66 * t12 * t12 + 2.0 * f12 * s1 * s2;
    let lin_b = f1 * s1 + f2 * s2;
    let tsai_wu_fi = quad_a + lin_b;

    // Unique positive root R > 0 of `quad_a * R^2 + lin_b * R - 1 = 0`
    let tsai_wu_rf = if quad_a > 1e-30 {
        let disc = (lin_b * lin_b + 4.0 * quad_a).max(0.0).sqrt();
        let r = if lin_b >= 0.0 {
            2.0 / (lin_b + disc)
        } else {
            (-lin_b + disc) / (2.0 * quad_a)
        };
        if r.is_finite() && r > 0.0 {
            Some(r)
        } else {
            None
        }
    } else if lin_b > 1e-30 {
        Some(1.0 / lin_b)
    } else {
        None
    };

    Ok(PlyFailureEvaluation {
        stress_12_mpa,
        max_stress_fi,
        max_stress_rf,
        max_stress_mode,
        tsai_hill_fi,
        tsai_hill_rf,
        tsai_wu_fi,
        tsai_wu_rf,
    })
}

/// Diagonally equilibrated 6x6 dense linear solver (`A x = b`) via Gaussian elimination with partial pivoting.
fn solve_6x6_equilibrated(mat: &[[f64; 6]; 6], rhs: [f64; 6]) -> CadResult<[f64; 6]> {
    let mut scale = [1.0; 6];
    for i in 0..6 {
        let d = mat[i][i].abs();
        if !d.is_finite() || d <= 1e-30 {
            return Err(CadError::InvalidGeometry(format!(
                "singular or zero diagonal entry ABD[{i}][{i}] = {}",
                mat[i][i]
            )));
        }
        scale[i] = 1.0 / d.sqrt();
    }

    let mut a = [[0.0; 6]; 6];
    let mut b = [0.0; 6];
    for r in 0..6 {
        b[r] = rhs[r] * scale[r];
        for c in 0..6 {
            a[r][c] = mat[r][c] * scale[r] * scale[c];
        }
    }

    for col in 0..6 {
        let mut pivot_row = col;
        let mut max_val = a[col][col].abs();
        for (row, r_vals) in a.iter().enumerate().skip(col + 1) {
            let v = r_vals[col].abs();
            if v > max_val {
                max_val = v;
                pivot_row = row;
            }
        }
        if !max_val.is_finite() || max_val < 1e-14 {
            return Err(CadError::InvalidGeometry(
                "laminate [ABD] matrix is singular or ill-conditioned".to_string(),
            ));
        }
        if pivot_row != col {
            a.swap(col, pivot_row);
            b.swap(col, pivot_row);
        }
        let diag = a[col][col];
        for row in (col + 1)..6 {
            let factor = a[row][col] / diag;
            a[row][col] = 0.0;
            for k in (col + 1)..6 {
                a[row][k] -= factor * a[col][k];
            }
            b[row] -= factor * b[col];
        }
    }

    let mut y = [0.0; 6];
    for i in (0..6).rev() {
        let mut sum = b[i];
        for k in (i + 1)..6 {
            sum -= a[i][k] * y[k];
        }
        let diag = a[i][i];
        if !diag.is_finite() || diag.abs() < 1e-14 {
            return Err(CadError::InvalidGeometry(
                "laminate [ABD] back-substitution encountered zero pivot".to_string(),
            ));
        }
        let val = sum / diag;
        if !val.is_finite() {
            return Err(CadError::InvalidGeometry(
                "laminate [ABD] solve produced non-finite value".to_string(),
            ));
        }
        y[i] = val;
    }

    let mut x = [0.0; 6];
    for i in 0..6 {
        x[i] = y[i] * scale[i];
    }
    Ok(x)
}

/// Compute exact 6x6 inverse `[abd] = [ABD]^{-1}`.
fn invert_6x6_equilibrated(mat: &[[f64; 6]; 6]) -> CadResult<[[f64; 6]; 6]> {
    let mut inv = [[0.0; 6]; 6];
    for col in 0..6 {
        let mut e = [0.0; 6];
        e[col] = 1.0;
        let x = solve_6x6_equilibrated(mat, e)?;
        for row in 0..6 {
            inv[row][col] = x[row];
        }
    }
    Ok(inv)
}

fn mat6_vec(m: &[[f64; 6]; 6], v: [f64; 6]) -> [f64; 6] {
    let mut out = [0.0; 6];
    for r in 0..6 {
        let mut s = 0.0;
        for c in 0..6 {
            s += m[r][c] * v[c];
        }
        out[r] = s;
    }
    out
}

/// Solve a composite laminate using exact Classical Lamination Theory (CLT):
/// builds `[Q]`, `[Q_bar(theta)]`, full 6x6 `[A][B][D]` stiffness and `[abd]` compliance matrices,
/// solves `[N; M] = [A B; B D] [eps_0; kappa]`, recovers fiber-axis ply stresses `(sigma_1, sigma_2, tau_12)`,
/// and evaluates exact First-Ply Failure (FPF) reserve factors for Tsai-Wu, Tsai-Hill, and Maximum Stress.
pub fn solve_laminate(spec: &LaminateSpec) -> CadResult<LaminateReport> {
    if spec.plies.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "plies".to_string(),
            reason: "laminate must contain at least 1 ply".to_string(),
        });
    }
    if spec.plies.len() > MAX_LAMINATE_PLIES {
        return Err(CadError::InvalidParameter {
            name: "plies".to_string(),
            reason: format!(
                "ply count {} exceeds maximum {MAX_LAMINATE_PLIES}",
                spec.plies.len()
            ),
        });
    }

    for (i, &n_val) in spec.loads.n_n_per_mm.iter().enumerate() {
        validate_finite(&format!("loads.n_n_per_mm[{i}]"), n_val)?;
    }
    for (i, &m_val) in spec.loads.m_n_mm_per_mm.iter().enumerate() {
        validate_finite(&format!("loads.m_n_mm_per_mm[{i}]"), m_val)?;
    }
    validate_finite("loads.delta_t_c", spec.loads.delta_t_c)?;

    if let Some(ref def_mat) = spec.default_material {
        def_mat.validate()?;
    }

    // Resolve and validate all plies
    let mut resolved_mats: Vec<&OrthotropicPlyMaterial> = Vec::with_capacity(spec.plies.len());
    let mut total_thickness = 0.0;
    let mut areal_density_g_m2 = 0.0;

    for (idx, ply) in spec.plies.iter().enumerate() {
        validate_finite(&format!("plies[{idx}].angle_deg"), ply.angle_deg)?;
        validate_positive(&format!("plies[{idx}].thickness_mm"), ply.thickness_mm)?;
        let mat = ply
            .material
            .as_ref()
            .or(spec.default_material.as_ref())
            .ok_or_else(|| CadError::InvalidParameter {
                name: format!("plies[{idx}].material"),
                reason: "ply has no material and spec.default_material is None".to_string(),
            })?;
        mat.validate()?;
        resolved_mats.push(mat);
        total_thickness += ply.thickness_mm;
        // rho (g/cm^3) * t (mm) * 1000 = g/m^2
        areal_density_g_m2 += mat.density_g_cm3 * ply.thickness_mm * 1_000.0;
    }

    // Check explicit ply-by-ply layup symmetry
    let n_plies = spec.plies.len();
    let mut is_layup_symmetric = true;
    for k in 0..(n_plies / 2) {
        let j = n_plies - 1 - k;
        let (Some(pk), Some(pj), Some(mk), Some(mj)) = (
            spec.plies.get(k),
            spec.plies.get(j),
            resolved_mats.get(k),
            resolved_mats.get(j),
        ) else {
            is_layup_symmetric = false;
            break;
        };
        let ang_diff = ((pk.angle_deg - pj.angle_deg).rem_euclid(180.0))
            .min((pj.angle_deg - pk.angle_deg).rem_euclid(180.0));
        let thick_diff = (pk.thickness_mm - pj.thickness_mm).abs();
        let mat_same = (mk.e1_mpa - mj.e1_mpa).abs() < 1e-9
            && (mk.e2_mpa - mj.e2_mpa).abs() < 1e-9
            && (mk.nu12 - mj.nu12).abs() < 1e-12
            && (mk.g12_mpa - mj.g12_mpa).abs() < 1e-9;
        if ang_diff > 1e-9 || thick_diff > 1e-12 || !mat_same {
            is_layup_symmetric = false;
            break;
        }
    }

    // Assemble [A], [B], [D] and thermal resultants [N_th], [M_th]
    let mut a_mat = [[0.0; 3]; 3];
    let mut b_mat = [[0.0; 3]; 3];
    let mut d_mat = [[0.0; 3]; 3];
    let mut thermal_n = [0.0; 3];
    let mut thermal_m = [0.0; 3];

    let mut ply_z_bounds: Vec<(f64, f64, f64)> = Vec::with_capacity(n_plies);
    let mut ply_q_bars: Vec<[[f64; 3]; 3]> = Vec::with_capacity(n_plies);

    let mut cum_h = 0.0;
    for (idx, ply) in spec.plies.iter().enumerate() {
        let mat = *resolved_mats.get(idx).ok_or_else(|| {
            CadError::InvalidGeometry("internal ply material lookup failure".to_string())
        })?;
        let t = ply.thickness_mm;
        let z_bot = -0.5 * total_thickness + cum_h;
        let z_top = z_bot + t;
        let z_mid = 0.5 * (z_bot + z_top);
        cum_h += t;

        let q_bar = rotated_reduced_stiffness_q_bar(mat, ply.angle_deg)?;
        let dz = t;
        let dz2_half = t * z_mid; // exact: 0.5 * (z_top^2 - z_bot^2)
        let dz3_third = t * (z_mid * z_mid + t * t / 12.0); // exact: (z_top^3 - z_bot^3) / 3

        for r in 0..3 {
            for c in 0..3 {
                a_mat[r][c] += q_bar[r][c] * dz;
                b_mat[r][c] += q_bar[r][c] * dz2_half;
                d_mat[r][c] += q_bar[r][c] * dz3_third;
            }
        }

        if spec.loads.delta_t_c.abs() > 0.0 {
            let alpha_xy =
                rotated_thermal_expansion(mat.alpha1_per_c, mat.alpha2_per_c, ply.angle_deg);
            let eps_th = [
                alpha_xy[0] * spec.loads.delta_t_c,
                alpha_xy[1] * spec.loads.delta_t_c,
                alpha_xy[2] * spec.loads.delta_t_c,
            ];
            let q_eps_th = mat3_vec(&q_bar, eps_th);
            for r in 0..3 {
                thermal_n[r] += q_eps_th[r] * dz;
                thermal_m[r] += q_eps_th[r] * dz2_half;
            }
        }

        ply_z_bounds.push((z_bot, z_mid, z_top));
        ply_q_bars.push(q_bar);
    }

    // Build full 6x6 [ABD]
    let mut abd_matrix = [[0.0; 6]; 6];
    for r in 0..3 {
        for c in 0..3 {
            abd_matrix[r][c] = a_mat[r][c];
            abd_matrix[r][c + 3] = b_mat[r][c];
            abd_matrix[r + 3][c] = b_mat[r][c];
            abd_matrix[r + 3][c + 3] = d_mat[r][c];
        }
    }

    let abd_compliance = invert_6x6_equilibrated(&abd_matrix)?;

    // Solve [ABD] [eps_0; kappa] = [N + N_th; M + M_th]
    let total_rhs = [
        spec.loads.n_n_per_mm[0] + thermal_n[0],
        spec.loads.n_n_per_mm[1] + thermal_n[1],
        spec.loads.n_n_per_mm[2] + thermal_n[2],
        spec.loads.m_n_mm_per_mm[0] + thermal_m[0],
        spec.loads.m_n_mm_per_mm[1] + thermal_m[1],
        spec.loads.m_n_mm_per_mm[2] + thermal_m[2],
    ];
    let sol = solve_6x6_equilibrated(&abd_matrix, total_rhs)?;
    let midplane_strain = [sol[0], sol[1], sol[2]];
    let curvature_per_mm = [sol[3], sol[4], sol[5]];

    let lhs_check = mat6_vec(&abd_matrix, sol);
    let mut equilibrium_residual = 0.0_f64;
    for i in 0..6 {
        equilibrium_residual = equilibrium_residual.max((lhs_check[i] - total_rhs[i]).abs());
    }

    // Matrix classification flags
    let mut a_max_abs = 0.0_f64;
    let mut b_max_abs = 0.0_f64;
    for r in 0..3 {
        for c in 0..3 {
            a_max_abs = a_max_abs.max(a_mat[r][c].abs());
            b_max_abs = b_max_abs.max(b_mat[r][c].abs());
        }
    }
    let b_relative_norm = b_max_abs / (a_max_abs * total_thickness).max(1e-15);
    let is_symmetric_matrix = b_relative_norm < 1e-10;
    let is_balanced =
        a_mat[0][2].abs() <= 1e-10 * a_max_abs && a_mat[1][2].abs() <= 1e-10 * a_max_abs;
    let is_quasi_isotropic_in_plane = is_balanced
        && (a_mat[0][0] - a_mat[1][1]).abs() <= 1e-9 * a_max_abs
        && (a_mat[2][2] - 0.5 * (a_mat[0][0] - a_mat[0][1])).abs() <= 1e-9 * a_max_abs;

    // Effective laminate engineering constants from compliance [a] and [d]
    let a11_inv = abd_compliance[0][0];
    let a12_inv = abd_compliance[0][1];
    let a22_inv = abd_compliance[1][1];
    let a66_inv = abd_compliance[2][2];
    let d11_inv = abd_compliance[3][3];
    let d22_inv = abd_compliance[4][4];
    let d66_inv = abd_compliance[5][5];

    let h = total_thickness;
    let h3 = h * h * h;
    let ex_eff_mpa = 1.0 / (h * a11_inv);
    let ey_eff_mpa = 1.0 / (h * a22_inv);
    let gxy_eff_mpa = 1.0 / (h * a66_inv);
    let nu_xy_eff = -a12_inv / a11_inv;
    let ex_flex_mpa = 12.0 / (h3 * d11_inv);
    let ey_flex_mpa = 12.0 / (h3 * d22_inv);
    let gxy_flex_mpa = 12.0 / (h3 * d66_inv);

    // Recover per-ply stresses, strains, failure criteria, and integrate back [N_int, M_int]
    let mut ply_reports = Vec::with_capacity(n_plies);
    let mut integrated_n = [0.0; 3];
    let mut integrated_m = [0.0; 3];
    let mut strain_energy_per_area = 0.0;

    let mut fpf_tsai_wu_max_fi = 0.0_f64;
    let mut fpf_tsai_wu_rf: Option<f64> = None;
    let mut fpf_tsai_wu_ply: Option<usize> = None;

    let mut fpf_tsai_hill_max_fi = 0.0_f64;
    let mut fpf_tsai_hill_rf: Option<f64> = None;
    let mut fpf_tsai_hill_ply: Option<usize> = None;

    let mut fpf_max_stress_max_fi = 0.0_f64;
    let mut fpf_max_stress_rf: Option<f64> = None;
    let mut fpf_max_stress_ply: Option<usize> = None;
    let mut fpf_max_stress_mode = FailureMode::None;

    for (idx, ply) in spec.plies.iter().enumerate() {
        let mat = *resolved_mats.get(idx).ok_or_else(|| {
            CadError::InvalidGeometry("internal ply material lookup failure".to_string())
        })?;
        let &(z_bot, z_mid, z_top) = ply_z_bounds.get(idx).ok_or_else(|| {
            CadError::InvalidGeometry("internal ply z-bounds lookup failure".to_string())
        })?;
        let &q_bar = ply_q_bars.get(idx).ok_or_else(|| {
            CadError::InvalidGeometry("internal ply Q_bar lookup failure".to_string())
        })?;

        let t_sigma = stress_transform_matrix(ply.angle_deg);
        let t_eps = strain_transform_matrix(ply.angle_deg);

        let alpha_xy = rotated_thermal_expansion(mat.alpha1_per_c, mat.alpha2_per_c, ply.angle_deg);
        let eps_th_xy = [
            alpha_xy[0] * spec.loads.delta_t_c,
            alpha_xy[1] * spec.loads.delta_t_c,
            alpha_xy[2] * spec.loads.delta_t_c,
        ];

        let eval_at_z = |z: f64| -> ([f64; 3], [f64; 3], [f64; 3], [f64; 3]) {
            let eps_xy = [
                midplane_strain[0] + z * curvature_per_mm[0],
                midplane_strain[1] + z * curvature_per_mm[1],
                midplane_strain[2] + z * curvature_per_mm[2],
            ];
            let eps_mech_xy = [
                eps_xy[0] - eps_th_xy[0],
                eps_xy[1] - eps_th_xy[1],
                eps_xy[2] - eps_th_xy[2],
            ];
            let sig_xy = mat3_vec(&q_bar, eps_mech_xy);
            let eps_12 = mat3_vec(&t_eps, eps_xy);
            let sig_12 = mat3_vec(&t_sigma, sig_xy);
            (eps_xy, sig_xy, eps_12, sig_12)
        };

        let (eps_xy_bot, sig_xy_bot, eps_12_bot, sig_12_bot) = eval_at_z(z_bot);
        let (eps_xy_mid, sig_xy_mid, _eps_12_mid, sig_12_mid) = eval_at_z(z_mid);
        let (eps_xy_top, sig_xy_top, eps_12_top, sig_12_top) = eval_at_z(z_top);

        // Exact Gauss / Simpson integration of linear stress through ply thickness:
        // int_{z_bot}^{z_top} sigma(z) dz = t * sigma_mid
        // int_{z_bot}^{z_top} z * sigma(z) dz = t * (z_bot*s_bot + 4*z_mid*s_mid + z_top*s_top) / 6
        let t = ply.thickness_mm;
        for c in 0..3 {
            integrated_n[c] += t * sig_xy_mid[c];
            integrated_m[c] += (t / 6.0)
                * (z_bot * sig_xy_bot[c] + 4.0 * z_mid * sig_xy_mid[c] + z_top * sig_xy_top[c]);
        }

        // Exact Simpson integration of 0.5 * sigma_xy(z) . eps_mech_xy(z) (quadratic in z -> Simpson is exact!)
        let dot_mech = |sig: [f64; 3], eps: [f64; 3]| -> f64 {
            sig[0] * (eps[0] - eps_th_xy[0])
                + sig[1] * (eps[1] - eps_th_xy[1])
                + sig[2] * (eps[2] - eps_th_xy[2])
        };
        let u_bot = dot_mech(sig_xy_bot, eps_xy_bot);
        let u_mid = dot_mech(sig_xy_mid, eps_xy_mid);
        let u_top = dot_mech(sig_xy_top, eps_xy_top);
        strain_energy_per_area += 0.5 * (t / 6.0) * (u_bot + 4.0 * u_mid + u_top);

        let fail_bot = evaluate_ply_failure(mat, sig_12_bot)?;
        let fail_top = evaluate_ply_failure(mat, sig_12_top)?;

        let (ply_ms_fi, ply_ms_rf, ply_ms_mode) = if fail_top.max_stress_fi > fail_bot.max_stress_fi
        {
            (
                fail_top.max_stress_fi,
                fail_top.max_stress_rf,
                fail_top.max_stress_mode,
            )
        } else {
            (
                fail_bot.max_stress_fi,
                fail_bot.max_stress_rf,
                fail_bot.max_stress_mode,
            )
        };

        let (ply_th_fi, ply_th_rf) = if fail_top.tsai_hill_fi > fail_bot.tsai_hill_fi {
            (fail_top.tsai_hill_fi, fail_top.tsai_hill_rf)
        } else {
            (fail_bot.tsai_hill_fi, fail_bot.tsai_hill_rf)
        };

        // Pick critical surface by minimum reserve factor (and maximum FI tie-break)
        let top_worse_tw = match (fail_bot.tsai_wu_rf, fail_top.tsai_wu_rf) {
            (Some(rb), Some(rt)) => rt < rb - 1e-15,
            (None, Some(_)) => true,
            (Some(_), None) => false,
            (None, None) => fail_top.tsai_wu_fi > fail_bot.tsai_wu_fi,
        };
        let (ply_tw_fi, ply_tw_rf, critical_surface_tsai_wu) = if top_worse_tw {
            (fail_top.tsai_wu_fi, fail_top.tsai_wu_rf, PlySurface::Top)
        } else if (fail_top.tsai_wu_fi - fail_bot.tsai_wu_fi).abs() <= 1e-12 {
            (fail_bot.tsai_wu_fi, fail_bot.tsai_wu_rf, PlySurface::Mid)
        } else {
            (fail_bot.tsai_wu_fi, fail_bot.tsai_wu_rf, PlySurface::Bottom)
        };

        // Update laminate-level FPF trackers
        if ply_tw_fi > fpf_tsai_wu_max_fi {
            fpf_tsai_wu_max_fi = ply_tw_fi;
        }
        if let Some(rf) = ply_tw_rf {
            if fpf_tsai_wu_rf.is_none_or(|cur| rf < cur) {
                fpf_tsai_wu_rf = Some(rf);
                fpf_tsai_wu_ply = Some(idx);
            }
        }

        if ply_th_fi > fpf_tsai_hill_max_fi {
            fpf_tsai_hill_max_fi = ply_th_fi;
        }
        if let Some(rf) = ply_th_rf {
            if fpf_tsai_hill_rf.is_none_or(|cur| rf < cur) {
                fpf_tsai_hill_rf = Some(rf);
                fpf_tsai_hill_ply = Some(idx);
            }
        }

        if ply_ms_fi > fpf_max_stress_max_fi {
            fpf_max_stress_max_fi = ply_ms_fi;
        }
        if let Some(rf) = ply_ms_rf {
            if fpf_max_stress_rf.is_none_or(|cur| rf < cur) {
                fpf_max_stress_rf = Some(rf);
                fpf_max_stress_ply = Some(idx);
                fpf_max_stress_mode = ply_ms_mode;
            }
        }

        ply_reports.push(PlyStressReport {
            ply_index: idx,
            material_name: mat.name.clone(),
            angle_deg: ply.angle_deg,
            thickness_mm: t,
            z_bottom_mm: z_bot,
            z_mid_mm: z_mid,
            z_top_mm: z_top,
            q_bar_mpa: q_bar,
            strain_xy_bottom: eps_xy_bot,
            strain_xy_top: eps_xy_top,
            stress_xy_bottom_mpa: sig_xy_bot,
            stress_xy_top_mpa: sig_xy_top,
            strain_12_bottom: eps_12_bot,
            strain_12_top: eps_12_top,
            stress_12_bottom_mpa: sig_12_bot,
            stress_12_mid_mpa: sig_12_mid,
            stress_12_top_mpa: sig_12_top,
            failure_bottom: fail_bot,
            failure_top: fail_top,
            max_stress_fi: ply_ms_fi,
            max_stress_rf: ply_ms_rf,
            max_stress_mode: ply_ms_mode,
            tsai_hill_fi: ply_th_fi,
            tsai_hill_rf: ply_th_rf,
            tsai_wu_fi: ply_tw_fi,
            tsai_wu_rf: ply_tw_rf,
            critical_surface_tsai_wu,
        });
    }

    let is_safe_tsai_wu = fpf_tsai_wu_rf.is_none_or(|rf| rf >= 1.0);
    let is_safe_tsai_hill = fpf_tsai_hill_rf.is_none_or(|rf| rf >= 1.0);
    let is_safe_max_stress = fpf_max_stress_rf.is_none_or(|rf| rf >= 1.0);

    let (fpf_loads_tsai_wu_n, fpf_loads_tsai_wu_m) = if spec.loads.delta_t_c.abs() <= 1e-15 {
        if let Some(rf) = fpf_tsai_wu_rf {
            (
                Some([
                    spec.loads.n_n_per_mm[0] * rf,
                    spec.loads.n_n_per_mm[1] * rf,
                    spec.loads.n_n_per_mm[2] * rf,
                ]),
                Some([
                    spec.loads.m_n_mm_per_mm[0] * rf,
                    spec.loads.m_n_mm_per_mm[1] * rf,
                    spec.loads.m_n_mm_per_mm[2] * rf,
                ]),
            )
        } else {
            (None, None)
        }
    } else {
        (None, None)
    };

    Ok(LaminateReport {
        name: spec.name.clone(),
        ply_count: n_plies,
        total_thickness_mm: total_thickness,
        areal_density_g_m2,
        a_matrix: a_mat,
        b_matrix: b_mat,
        d_matrix: d_mat,
        abd_matrix,
        abd_compliance,
        b_max_abs,
        b_relative_norm,
        is_layup_symmetric,
        is_symmetric_matrix,
        is_balanced,
        is_quasi_isotropic_in_plane,
        ex_eff_mpa,
        ey_eff_mpa,
        gxy_eff_mpa,
        nu_xy_eff,
        ex_flex_mpa,
        ey_flex_mpa,
        gxy_flex_mpa,
        applied_n: spec.loads.n_n_per_mm,
        applied_m: spec.loads.m_n_mm_per_mm,
        thermal_n,
        thermal_m,
        midplane_strain,
        curvature_per_mm,
        equilibrium_residual,
        integrated_n,
        integrated_m,
        strain_energy_per_area,
        fpf_tsai_wu_max_fi,
        fpf_tsai_wu_rf,
        fpf_tsai_wu_ply,
        is_safe_tsai_wu,
        fpf_tsai_hill_max_fi,
        fpf_tsai_hill_rf,
        fpf_tsai_hill_ply,
        is_safe_tsai_hill,
        fpf_max_stress_max_fi,
        fpf_max_stress_rf,
        fpf_max_stress_ply,
        fpf_max_stress_mode,
        is_safe_max_stress,
        fpf_loads_tsai_wu_n,
        fpf_loads_tsai_wu_m,
        plies: ply_reports,
    })
}

/// Build a guaranteed-watertight 3D solid laminate coupon plate mesh (`Euler = 2`) with dimensions
/// `length_x_mm x width_y_mm x total_thickness_mm`.
pub fn build_laminate_plate_mesh(
    spec: &LaminateSpec,
    length_x_mm: f64,
    width_y_mm: f64,
) -> CadResult<TriangleMesh> {
    validate_positive("length_x_mm", length_x_mm)?;
    validate_positive("width_y_mm", width_y_mm)?;
    if spec.plies.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "plies".to_string(),
            reason: "laminate must contain at least 1 ply".to_string(),
        });
    }
    let mut total_h = 0.0;
    for (i, p) in spec.plies.iter().enumerate() {
        validate_positive(&format!("plies[{i}].thickness_mm"), p.thickness_mm)?;
        total_h += p.thickness_mm;
    }
    Ok(make_box(length_x_mm, width_y_mm, total_h, true))
}

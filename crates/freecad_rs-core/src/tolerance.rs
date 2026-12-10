use crate::error::{CadError, CadResult};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

fn validate_finite(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: "must be finite".to_string(),
        });
    }
    Ok(())
}

// ============================================================================
// 1. 1D & 3D Tolerance Stack-Up Analyzer (Worst-Case, RSS, Monte-Carlo 10k)
// ============================================================================

/// Statistical distribution assumption for a tolerance contributor.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "snake_case")]
pub enum ToleranceDistribution {
    /// Gaussian normal distribution where the half-tolerance corresponds to `sigma_level * sigma` (typically `3.0`).
    Normal { sigma_level: f64 },
    /// Uniform distribution over `[nominal + lower_dev, nominal + upper_dev]`.
    Uniform,
    /// Symmetric triangular distribution over `[nominal + lower_dev, nominal + upper_dev]`.
    Triangular,
}

impl Default for ToleranceDistribution {
    fn default() -> Self {
        Self::Normal { sigma_level: 3.0 }
    }
}

/// Single dimensional contributor in a 1D or 3D tolerance stack-up chain.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ToleranceContributor {
    pub name: String,
    /// Nominal dimension value (mm).
    pub nominal: f64,
    /// Upper tolerance deviation (`>= lower_dev`, e.g. `+0.05` mm).
    pub upper_dev: f64,
    /// Lower tolerance deviation (`<= upper_dev`, e.g. `-0.05` mm).
    pub lower_dev: f64,
    /// 1D directional sensitivity coefficient (`+1.0` adds to gap, `-1.0` subtracts from gap).
    #[serde(default = "default_sensitivity_1d")]
    pub sensitivity: f64,
    /// Optional 3D directional sensitivity vector `[sx, sy, sz]` (used by 3D vector stack-up).
    #[serde(default)]
    pub direction_3d: Option<[f64; 3]>,
    /// Statistical distribution model (default `Normal { sigma_level: 3.0 }`).
    #[serde(default)]
    pub distribution: ToleranceDistribution,
}

fn default_sensitivity_1d() -> f64 {
    1.0
}

/// 1D or 3D tolerance stack-up chain specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ToleranceChainSpec {
    pub name: String,
    pub contributors: Vec<ToleranceContributor>,
    /// Optional lower specification limit (LSL) for gap/resultant (mm).
    #[serde(default)]
    pub spec_min: Option<f64>,
    /// Optional upper specification limit (USL) for gap/resultant (mm).
    #[serde(default)]
    pub spec_max: Option<f64>,
    /// Number of deterministic Monte-Carlo samples (default `10_000`).
    #[serde(default = "default_mc_samples")]
    pub monte_carlo_samples: usize,
    /// Deterministic PRNG seed for Monte-Carlo simulation (default `42`).
    #[serde(default = "default_mc_seed")]
    pub seed: u64,
}

fn default_mc_samples() -> usize {
    10_000
}

fn default_mc_seed() -> u64 {
    42
}

/// Per-contributor sensitivity and variance contribution breakdown.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ContributorBreakdown {
    pub name: String,
    pub nominal_contribution: f64,
    pub mean_contribution: f64,
    pub wc_half_band: f64,
    pub sigma: f64,
    pub variance_pct: f64,
}

/// Complete 1D tolerance stack-up report (Worst-Case + RSS + Monte-Carlo + Cp/Cpk/Pp/Ppk).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ToleranceStackReport {
    pub name: String,
    pub contributor_count: usize,
    /// Nominal algebraic sum `sum(sensitivity_i * nominal_i)`.
    pub nominal_sum: f64,
    /// Mean algebraic sum accounting for asymmetric tolerances.
    pub mean_sum: f64,
    /// Worst-case minimum value (mm).
    pub wc_min: f64,
    /// Worst-case maximum value (mm).
    pub wc_max: f64,
    /// Worst-case total band `wc_max - wc_min` (mm).
    pub wc_total_band: f64,
    /// True if `[wc_min, wc_max]` lies completely inside `[spec_min, spec_max]` (or true if no spec).
    pub wc_pass: bool,
    /// Analytical RSS standard deviation `sigma_rss` (mm).
    pub rss_sigma: f64,
    /// Analytical RSS `3 * sigma_rss` half-band (mm).
    pub rss_3sigma: f64,
    pub rss_min_3sigma: f64,
    pub rss_max_3sigma: f64,
    /// Deterministic Monte-Carlo sample count (`N`).
    pub mc_samples: usize,
    pub mc_seed: u64,
    pub mc_mean: f64,
    pub mc_std_dev: f64,
    pub mc_min: f64,
    pub mc_max: f64,
    pub mc_p0_135: f64,
    pub mc_p50: f64,
    pub mc_p99_865: f64,
    pub mc_in_spec_count: usize,
    pub mc_yield_pct: f64,
    pub mc_ppm_out_of_spec: f64,
    /// Analytical process capability `Cp = (USL - LSL) / (6 * rss_sigma)` when both limits exist.
    pub cp: Option<f64>,
    /// Analytical process capability index `Cpk = min((USL - mean)/(3*rss_sigma), (mean - LSL)/(3*rss_sigma))`.
    pub cpk: Option<f64>,
    /// Monte-Carlo empirical performance index `Pp = (USL - LSL) / (6 * mc_std_dev)`.
    pub pp: Option<f64>,
    /// Monte-Carlo empirical performance index `Ppk`.
    pub ppk: Option<f64>,
    pub breakdown: Vec<ContributorBreakdown>,
}

/// Complete 3D vector tolerance stack-up report (per-axis WC/RSS + Euclidean resultant Monte-Carlo).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ToleranceStack3DReport {
    pub name: String,
    pub contributor_count: usize,
    pub nominal_vec: [f64; 3],
    pub mean_vec: [f64; 3],
    pub wc_min: [f64; 3],
    pub wc_max: [f64; 3],
    pub rss_sigma: [f64; 3],
    pub rss_3sigma: [f64; 3],
    /// Euclidean norm of nominal 3D vector.
    pub nominal_magnitude: f64,
    /// Worst-case upper bound on 3D Euclidean deviation from nominal `sqrt(dx_wc^2 + dy_wc^2 + dz_wc^2)`.
    pub wc_radial_bound: f64,
    /// Analytical RSS 3D radial 3-sigma bound `3 * sqrt(sx^2 + sy^2 + sz^2)`.
    pub rss_radial_3sigma: f64,
    pub mc_samples: usize,
    pub mc_seed: u64,
    pub mc_mean_vec: [f64; 3],
    pub mc_mean_radial_error: f64,
    pub mc_max_radial_error: f64,
    pub mc_p99_radial_error: f64,
    pub mc_in_spec_pct: f64,
}

/// Pure-Rust deterministic SplitMix64 PRNG (zero unsafe, zero external crates).
struct SplitMix64 {
    state: u64,
}

impl SplitMix64 {
    fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    fn next_f64(&mut self) -> f64 {
        let u = ((self.next_u64() >> 11) as f64) / ((1u64 << 53) as f64);
        u.clamp(1e-15, 1.0 - 1e-15)
    }

    fn next_normal(&mut self) -> f64 {
        let u1 = self.next_f64();
        let u2 = self.next_f64();
        (-2.0 * u1.ln()).sqrt() * (2.0 * PI * u2).cos()
    }
}

fn validate_contributor(c: &ToleranceContributor, idx: usize) -> CadResult<()> {
    validate_finite(&format!("contributors[{idx}].nominal"), c.nominal)?;
    validate_finite(&format!("contributors[{idx}].upper_dev"), c.upper_dev)?;
    validate_finite(&format!("contributors[{idx}].lower_dev"), c.lower_dev)?;
    validate_finite(&format!("contributors[{idx}].sensitivity"), c.sensitivity)?;
    if c.lower_dev > c.upper_dev + 1e-15 {
        return Err(CadError::InvalidParameter {
            name: format!("contributors[{idx}]"),
            reason: format!(
                "lower_dev ({}) exceeds upper_dev ({})",
                c.lower_dev, c.upper_dev
            ),
        });
    }
    if let ToleranceDistribution::Normal { sigma_level } = c.distribution {
        if !sigma_level.is_finite() || sigma_level <= 0.0 {
            return Err(CadError::InvalidParameter {
                name: format!("contributors[{idx}].sigma_level"),
                reason: "must be finite and > 0".to_string(),
            });
        }
    }
    if let Some(dir) = c.direction_3d {
        for (axis, v) in dir.iter().enumerate() {
            validate_finite(&format!("contributors[{idx}].direction_3d[{axis}]"), *v)?;
        }
    }
    Ok(())
}

fn contributor_stats(c: &ToleranceContributor) -> (f64, f64, f64) {
    let mid = c.nominal + 0.5 * (c.lower_dev + c.upper_dev);
    let half = 0.5 * (c.upper_dev - c.lower_dev);
    let sigma = match c.distribution {
        ToleranceDistribution::Normal { sigma_level } => half / sigma_level,
        ToleranceDistribution::Uniform => (2.0 * half) / 12.0_f64.sqrt(),
        ToleranceDistribution::Triangular => (2.0 * half) / 24.0_f64.sqrt(),
    };
    (mid, half, sigma)
}

fn sample_contributor(c: &ToleranceContributor, rng: &mut SplitMix64) -> f64 {
    let (mid, half, sigma) = contributor_stats(c);
    if half <= 1e-15 {
        return mid;
    }
    match c.distribution {
        ToleranceDistribution::Normal { .. } => mid + sigma * rng.next_normal(),
        ToleranceDistribution::Uniform => (mid - half) + (2.0 * half) * rng.next_f64(),
        ToleranceDistribution::Triangular => {
            (mid - half) + half * (rng.next_f64() + rng.next_f64())
        }
    }
}

fn quantile_sorted(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx_f = p.clamp(0.0, 1.0) * ((sorted.len() - 1) as f64);
    let lo = idx_f.floor() as usize;
    let hi = (lo + 1).min(sorted.len() - 1);
    let frac = idx_f - (lo as f64);
    let a = sorted.get(lo).copied().unwrap_or(0.0);
    let b = sorted.get(hi).copied().unwrap_or(a);
    a + (b - a) * frac
}

/// Analyze a 1D tolerance stack-up chain via Worst-Case, RSS, and deterministic Monte-Carlo (`N` runs).
pub fn analyze_tolerance_stack_1d(spec: &ToleranceChainSpec) -> CadResult<ToleranceStackReport> {
    if spec.contributors.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "contributors".to_string(),
            reason: "tolerance chain must have at least 1 contributor".to_string(),
        });
    }
    if spec.monte_carlo_samples < 10 || spec.monte_carlo_samples > 1_000_000 {
        return Err(CadError::InvalidParameter {
            name: "monte_carlo_samples".to_string(),
            reason: "must be in 10..=1_000_000".to_string(),
        });
    }
    if let Some(lo) = spec.spec_min {
        validate_finite("spec_min", lo)?;
    }
    if let Some(hi) = spec.spec_max {
        validate_finite("spec_max", hi)?;
    }
    if let (Some(lo), Some(hi)) = (spec.spec_min, spec.spec_max) {
        if lo >= hi {
            return Err(CadError::InvalidParameter {
                name: "spec_min/spec_max".to_string(),
                reason: "spec_min must be strictly less than spec_max".to_string(),
            });
        }
    }

    for (idx, c) in spec.contributors.iter().enumerate() {
        validate_contributor(c, idx)?;
    }

    let mut nominal_sum = 0.0;
    let mut mean_sum = 0.0;
    let mut wc_min = 0.0;
    let mut wc_max = 0.0;
    let mut total_var = 0.0;

    let mut raw_rows: Vec<(String, f64, f64, f64, f64)> =
        Vec::with_capacity(spec.contributors.len());
    for c in &spec.contributors {
        let s = c.sensitivity;
        let (mid, half, sigma) = contributor_stats(c);
        let nom_c = s * c.nominal;
        let mean_c = s * mid;
        let wc_half = s.abs() * half;
        let eff_sigma = s.abs() * sigma;

        nominal_sum += nom_c;
        mean_sum += mean_c;
        wc_min += mean_c - wc_half;
        wc_max += mean_c + wc_half;
        total_var += eff_sigma * eff_sigma;
        raw_rows.push((c.name.clone(), nom_c, mean_c, wc_half, eff_sigma));
    }

    let rss_sigma = total_var.sqrt();
    let rss_3sigma = 3.0 * rss_sigma;
    let rss_min_3sigma = mean_sum - rss_3sigma;
    let rss_max_3sigma = mean_sum + rss_3sigma;

    let breakdown = raw_rows
        .into_iter()
        .map(|(name, nom_c, mean_c, wc_half, eff_sigma)| {
            let variance_pct = if total_var > 1e-18 {
                (eff_sigma * eff_sigma / total_var) * 100.0
            } else {
                0.0
            };
            ContributorBreakdown {
                name,
                nominal_contribution: nom_c,
                mean_contribution: mean_c,
                wc_half_band: wc_half,
                sigma: eff_sigma,
                variance_pct,
            }
        })
        .collect();

    let wc_pass = spec.spec_min.is_none_or(|lo| wc_min >= lo - 1e-12)
        && spec.spec_max.is_none_or(|hi| wc_max <= hi + 1e-12);

    // Deterministic Monte-Carlo simulation
    let n = spec.monte_carlo_samples;
    let mut rng = SplitMix64::new(spec.seed);
    let mut samples = Vec::with_capacity(n);
    let mut sum = 0.0;
    let mut in_spec = 0usize;

    for _ in 0..n {
        let mut total = 0.0;
        for c in &spec.contributors {
            total += c.sensitivity * sample_contributor(c, &mut rng);
        }
        sum += total;
        let ok_lo = spec.spec_min.is_none_or(|lo| total >= lo);
        let ok_hi = spec.spec_max.is_none_or(|hi| total <= hi);
        if ok_lo && ok_hi {
            in_spec += 1;
        }
        samples.push(total);
    }

    let mc_mean = sum / (n as f64);
    let mut sq_diff = 0.0;
    for &x in &samples {
        let d = x - mc_mean;
        sq_diff += d * d;
    }
    let mc_std_dev = (sq_diff / ((n - 1).max(1) as f64)).sqrt();

    samples.sort_by(|a, b| a.total_cmp(b));
    let mc_min = samples.first().copied().unwrap_or(0.0);
    let mc_max = samples.last().copied().unwrap_or(0.0);
    let mc_p0_135 = quantile_sorted(&samples, 0.00135);
    let mc_p50 = quantile_sorted(&samples, 0.5);
    let mc_p99_865 = quantile_sorted(&samples, 0.99865);
    let mc_yield_pct = 100.0 * (in_spec as f64) / (n as f64);
    let mc_ppm_out_of_spec = 1_000_000.0 * ((n - in_spec) as f64) / (n as f64);

    let (cp, cpk) = compute_capability(mean_sum, rss_sigma, spec.spec_min, spec.spec_max);
    let (pp, ppk) = compute_capability(mc_mean, mc_std_dev, spec.spec_min, spec.spec_max);

    Ok(ToleranceStackReport {
        name: spec.name.clone(),
        contributor_count: spec.contributors.len(),
        nominal_sum,
        mean_sum,
        wc_min,
        wc_max,
        wc_total_band: wc_max - wc_min,
        wc_pass,
        rss_sigma,
        rss_3sigma,
        rss_min_3sigma,
        rss_max_3sigma,
        mc_samples: n,
        mc_seed: spec.seed,
        mc_mean,
        mc_std_dev,
        mc_min,
        mc_max,
        mc_p0_135,
        mc_p50,
        mc_p99_865,
        mc_in_spec_count: in_spec,
        mc_yield_pct,
        mc_ppm_out_of_spec,
        cp,
        cpk,
        pp,
        ppk,
        breakdown,
    })
}

fn compute_capability(
    mean: f64,
    sigma: f64,
    lsl: Option<f64>,
    usl: Option<f64>,
) -> (Option<f64>, Option<f64>) {
    if sigma <= 1e-15 {
        return (None, None);
    }
    match (lsl, usl) {
        (Some(lo), Some(hi)) => {
            let cp = (hi - lo) / (6.0 * sigma);
            let cpu = (hi - mean) / (3.0 * sigma);
            let cpl = (mean - lo) / (3.0 * sigma);
            (Some(cp), Some(cpu.min(cpl)))
        }
        (Some(lo), None) => (None, Some((mean - lo) / (3.0 * sigma))),
        (None, Some(hi)) => (None, Some((hi - mean) / (3.0 * sigma))),
        (None, None) => (None, None),
    }
}

/// Analyze a 3D vector tolerance stack-up chain via per-axis Worst-Case, RSS, and deterministic
/// Monte-Carlo Euclidean radial error distribution.
pub fn analyze_tolerance_stack_3d(spec: &ToleranceChainSpec) -> CadResult<ToleranceStack3DReport> {
    if spec.contributors.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "contributors".to_string(),
            reason: "tolerance chain must have at least 1 contributor".to_string(),
        });
    }
    if spec.monte_carlo_samples < 10 || spec.monte_carlo_samples > 1_000_000 {
        return Err(CadError::InvalidParameter {
            name: "monte_carlo_samples".to_string(),
            reason: "must be in 10..=1_000_000".to_string(),
        });
    }
    for (idx, c) in spec.contributors.iter().enumerate() {
        validate_contributor(c, idx)?;
    }

    let mut nominal_vec = [0.0; 3];
    let mut mean_vec = [0.0; 3];
    let mut wc_half = [0.0; 3];
    let mut var_axis = [0.0; 3];

    for c in &spec.contributors {
        let dir = c.direction_3d.unwrap_or([c.sensitivity, 0.0, 0.0]);
        let (mid, half, sigma) = contributor_stats(c);
        for k in 0..3 {
            nominal_vec[k] += dir[k] * c.nominal;
            mean_vec[k] += dir[k] * mid;
            wc_half[k] += dir[k].abs() * half;
            let sk = dir[k].abs() * sigma;
            var_axis[k] += sk * sk;
        }
    }

    let wc_min = [
        mean_vec[0] - wc_half[0],
        mean_vec[1] - wc_half[1],
        mean_vec[2] - wc_half[2],
    ];
    let wc_max = [
        mean_vec[0] + wc_half[0],
        mean_vec[1] + wc_half[1],
        mean_vec[2] + wc_half[2],
    ];
    let rss_sigma = [var_axis[0].sqrt(), var_axis[1].sqrt(), var_axis[2].sqrt()];
    let rss_3sigma = [3.0 * rss_sigma[0], 3.0 * rss_sigma[1], 3.0 * rss_sigma[2]];
    let nominal_magnitude = (nominal_vec[0] * nominal_vec[0]
        + nominal_vec[1] * nominal_vec[1]
        + nominal_vec[2] * nominal_vec[2])
        .sqrt();
    let wc_radial_bound =
        (wc_half[0] * wc_half[0] + wc_half[1] * wc_half[1] + wc_half[2] * wc_half[2]).sqrt();
    let rss_radial_3sigma = 3.0 * (var_axis[0] + var_axis[1] + var_axis[2]).sqrt();

    let n = spec.monte_carlo_samples;
    let mut rng = SplitMix64::new(spec.seed);
    let mut sum_vec = [0.0; 3];
    let mut radial_errs = Vec::with_capacity(n);
    let mut in_spec = 0usize;

    for _ in 0..n {
        let mut v = [0.0; 3];
        for c in &spec.contributors {
            let dir = c.direction_3d.unwrap_or([c.sensitivity, 0.0, 0.0]);
            let val = sample_contributor(c, &mut rng);
            v[0] += dir[0] * val;
            v[1] += dir[1] * val;
            v[2] += dir[2] * val;
        }
        for k in 0..3 {
            sum_vec[k] += v[k];
        }
        let dx = v[0] - nominal_vec[0];
        let dy = v[1] - nominal_vec[1];
        let dz = v[2] - nominal_vec[2];
        let r_err = (dx * dx + dy * dy + dz * dz).sqrt();
        if spec.spec_max.is_none_or(|max_r| r_err <= max_r) {
            in_spec += 1;
        }
        radial_errs.push(r_err);
    }

    let mc_mean_vec = [
        sum_vec[0] / (n as f64),
        sum_vec[1] / (n as f64),
        sum_vec[2] / (n as f64),
    ];
    let mc_mean_radial_error = radial_errs.iter().sum::<f64>() / (n as f64);
    radial_errs.sort_by(|a, b| a.total_cmp(b));
    let mc_max_radial_error = radial_errs.last().copied().unwrap_or(0.0);
    let mc_p99_radial_error = quantile_sorted(&radial_errs, 0.99);
    let mc_in_spec_pct = 100.0 * (in_spec as f64) / (n as f64);

    Ok(ToleranceStack3DReport {
        name: spec.name.clone(),
        contributor_count: spec.contributors.len(),
        nominal_vec,
        mean_vec,
        wc_min,
        wc_max,
        rss_sigma,
        rss_3sigma,
        nominal_magnitude,
        wc_radial_bound,
        rss_radial_3sigma,
        mc_samples: n,
        mc_seed: spec.seed,
        mc_mean_vec,
        mc_mean_radial_error,
        mc_max_radial_error,
        mc_p99_radial_error,
        mc_in_spec_pct,
    })
}

// ============================================================================
// 2. ISO 286-1 / ISO 286-2 Hole/Shaft Fit Calculator
// ============================================================================

/// ISO 286 hole/shaft fit classification.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Iso286FitKind {
    /// Positive clearance across the entire tolerance zone (`min_clearance_um >= 0`).
    Clearance,
    /// Overlapping tolerance zones (`min_clearance_um < 0 && max_clearance_um > 0`).
    Transition,
    /// Guaranteed interference across the entire tolerance zone (`max_clearance_um <= 0`).
    Interference,
}

/// Complete ISO 286-1 / ISO 286-2 hole/shaft fit report (exact micrometers + millimeters).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Iso286FitReport {
    pub nominal_mm: f64,
    pub fit_designation: String,
    pub hole_zone: String,
    pub shaft_zone: String,
    pub fit_kind: Iso286FitKind,
    /// Hole lower deviation `EI` (µm).
    pub hole_ei_um: f64,
    /// Hole upper deviation `ES` (µm).
    pub hole_es_um: f64,
    pub hole_it_um: f64,
    pub hole_min_mm: f64,
    pub hole_max_mm: f64,
    /// Shaft lower deviation `ei` (µm).
    pub shaft_ei_um: f64,
    /// Shaft upper deviation `es` (µm).
    pub shaft_es_um: f64,
    pub shaft_it_um: f64,
    pub shaft_min_mm: f64,
    pub shaft_max_mm: f64,
    /// Minimum clearance `hole_ei_um - shaft_es_um` (µm; negative = interference).
    pub min_clearance_um: f64,
    /// Maximum clearance `hole_es_um - shaft_ei_um` (µm; negative = interference).
    pub max_clearance_um: f64,
    /// Minimum guaranteed interference (µm; `0.0` unless pure interference fit).
    pub min_interference_um: f64,
    /// Maximum possible interference (µm; `0.0` for pure clearance fit).
    pub max_interference_um: f64,
    pub min_clearance_mm: f64,
    pub max_clearance_mm: f64,
}

/// ISO 286-1 diameter step upper bounds (mm).
const ISO286_SIZE_UPPER: [f64; 13] = [
    3.0, 6.0, 10.0, 18.0, 30.0, 50.0, 80.0, 120.0, 180.0, 250.0, 315.0, 400.0, 500.0,
];

/// ISO 286-1 IT grades 5..=11 in micrometers across the 13 basic size steps.
const ISO286_IT5: [f64; 13] = [
    4.0, 5.0, 6.0, 8.0, 9.0, 11.0, 13.0, 15.0, 18.0, 20.0, 23.0, 25.0, 27.0,
];
const ISO286_IT6: [f64; 13] = [
    6.0, 8.0, 9.0, 11.0, 13.0, 16.0, 19.0, 22.0, 25.0, 29.0, 32.0, 36.0, 40.0,
];
const ISO286_IT7: [f64; 13] = [
    10.0, 12.0, 15.0, 18.0, 21.0, 25.0, 30.0, 35.0, 40.0, 46.0, 52.0, 57.0, 63.0,
];
const ISO286_IT8: [f64; 13] = [
    14.0, 18.0, 22.0, 27.0, 33.0, 39.0, 46.0, 54.0, 63.0, 72.0, 81.0, 89.0, 97.0,
];
const ISO286_IT9: [f64; 13] = [
    25.0, 30.0, 36.0, 43.0, 52.0, 62.0, 74.0, 87.0, 100.0, 115.0, 130.0, 140.0, 155.0,
];
const ISO286_IT10: [f64; 13] = [
    40.0, 48.0, 58.0, 70.0, 84.0, 100.0, 120.0, 140.0, 160.0, 185.0, 210.0, 230.0, 250.0,
];
const ISO286_IT11: [f64; 13] = [
    60.0, 75.0, 90.0, 110.0, 130.0, 160.0, 190.0, 220.0, 250.0, 290.0, 320.0, 360.0, 400.0,
];

// ISO 286-2 shaft fundamental deviations (um)
const SHAFT_C_ES: [f64; 13] = [
    -60.0, -70.0, -80.0, -95.0, -110.0, -120.0, -140.0, -170.0, -200.0, -230.0, -280.0, -330.0,
    -400.0,
];
const SHAFT_D_ES: [f64; 13] = [
    -20.0, -30.0, -40.0, -50.0, -65.0, -80.0, -100.0, -120.0, -145.0, -170.0, -190.0, -210.0,
    -230.0,
];
const SHAFT_E_ES: [f64; 13] = [
    -14.0, -20.0, -25.0, -32.0, -40.0, -50.0, -60.0, -72.0, -85.0, -100.0, -110.0, -125.0, -135.0,
];
const SHAFT_F_ES: [f64; 13] = [
    -6.0, -10.0, -13.0, -16.0, -20.0, -25.0, -30.0, -36.0, -43.0, -50.0, -56.0, -62.0, -68.0,
];
const SHAFT_G_ES: [f64; 13] = [
    -2.0, -4.0, -5.0, -6.0, -7.0, -9.0, -10.0, -12.0, -14.0, -15.0, -17.0, -18.0, -20.0,
];
const SHAFT_K_EI: [f64; 13] = [
    0.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0, 3.0, 3.0, 4.0, 4.0, 4.0, 5.0,
];
const SHAFT_M_EI: [f64; 13] = [
    2.0, 4.0, 6.0, 7.0, 8.0, 9.0, 11.0, 13.0, 15.0, 17.0, 20.0, 21.0, 23.0,
];
const SHAFT_N_EI: [f64; 13] = [
    4.0, 8.0, 10.0, 12.0, 15.0, 17.0, 20.0, 23.0, 27.0, 31.0, 34.0, 37.0, 40.0,
];
const SHAFT_P_EI: [f64; 13] = [
    6.0, 12.0, 15.0, 18.0, 22.0, 26.0, 32.0, 37.0, 43.0, 50.0, 56.0, 62.0, 68.0,
];
const SHAFT_R_EI: [f64; 13] = [
    10.0, 15.0, 19.0, 23.0, 28.0, 34.0, 41.0, 51.0, 63.0, 77.0, 94.0, 108.0, 126.0,
];
const SHAFT_S_EI: [f64; 13] = [
    14.0, 19.0, 23.0, 28.0, 35.0, 43.0, 53.0, 71.0, 85.0, 122.0, 150.0, 190.0, 232.0,
];

fn iso286_size_band(nominal_mm: f64) -> CadResult<usize> {
    if !nominal_mm.is_finite() || nominal_mm <= 0.0 || nominal_mm > 500.0 {
        return Err(CadError::InvalidParameter {
            name: "nominal_mm".to_string(),
            reason: "ISO 286 basic size must be in (0, 500] mm".to_string(),
        });
    }
    for (idx, &upper) in ISO286_SIZE_UPPER.iter().enumerate() {
        if nominal_mm <= upper {
            return Ok(idx);
        }
    }
    Ok(ISO286_SIZE_UPPER.len() - 1)
}

fn iso286_it_um(grade: u8, band: usize) -> CadResult<f64> {
    let table = match grade {
        5 => &ISO286_IT5,
        6 => &ISO286_IT6,
        7 => &ISO286_IT7,
        8 => &ISO286_IT8,
        9 => &ISO286_IT9,
        10 => &ISO286_IT10,
        11 => &ISO286_IT11,
        _ => {
            return Err(CadError::InvalidParameter {
                name: "it_grade".to_string(),
                reason: format!("unsupported ISO 286 IT grade `{grade}` (supported: IT5..IT11)"),
            })
        }
    };
    table
        .get(band)
        .copied()
        .ok_or_else(|| CadError::InvalidParameter {
            name: "size_band".to_string(),
            reason: "out of ISO 286 band range".to_string(),
        })
}

fn parse_iso286_zone(zone: &str) -> CadResult<(String, u8, bool)> {
    let trimmed = zone.trim();
    if trimmed.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "zone".to_string(),
            reason: "empty ISO 286 tolerance zone".to_string(),
        });
    }
    let split =
        trimmed
            .find(|c: char| c.is_ascii_digit())
            .ok_or_else(|| CadError::InvalidParameter {
                name: "zone".to_string(),
                reason: format!("missing IT grade digits in `{zone}`"),
            })?;
    let letters = trimmed.get(..split).unwrap_or("");
    let digits = trimmed.get(split..).unwrap_or("");
    if letters.is_empty() || !letters.chars().all(|c| c.is_ascii_alphabetic()) {
        return Err(CadError::InvalidParameter {
            name: "zone".to_string(),
            reason: format!("invalid ISO 286 letter code in `{zone}`"),
        });
    }
    let is_hole = letters.chars().all(|c| c.is_ascii_uppercase());
    let is_shaft = letters.chars().all(|c| c.is_ascii_lowercase());
    if !is_hole && !is_shaft {
        return Err(CadError::InvalidParameter {
            name: "zone".to_string(),
            reason: format!(
                "mixed case in ISO 286 zone `{zone}` (UPPERCASE=hole, lowercase=shaft)"
            ),
        });
    }
    let grade = digits
        .parse::<u8>()
        .map_err(|_| CadError::InvalidParameter {
            name: "zone".to_string(),
            reason: format!("invalid IT grade `{digits}` in `{zone}`"),
        })?;
    Ok((letters.to_string(), grade, is_hole))
}

/// Compute ISO 286 lower and upper deviations `(lower_um, upper_um, it_um)` for a single hole or shaft zone.
pub fn iso286_zone_deviations_um(nominal_mm: f64, zone: &str) -> CadResult<(f64, f64, f64)> {
    let band = iso286_size_band(nominal_mm)?;
    let (letters, grade, is_hole) = parse_iso286_zone(zone)?;
    let it = iso286_it_um(grade, band)?;

    if !is_hole {
        // Shaft deviations (ei, es)
        let (ei, es) = match letters.as_str() {
            "c" => {
                let es = SHAFT_C_ES[band];
                (es - it, es)
            }
            "d" => {
                let es = SHAFT_D_ES[band];
                (es - it, es)
            }
            "e" => {
                let es = SHAFT_E_ES[band];
                (es - it, es)
            }
            "f" => {
                let es = SHAFT_F_ES[band];
                (es - it, es)
            }
            "g" => {
                let es = SHAFT_G_ES[band];
                (es - it, es)
            }
            "h" => (-it, 0.0),
            "js" => (-0.5 * it, 0.5 * it),
            "k" => {
                let ei = if grade <= 7 { SHAFT_K_EI[band] } else { 0.0 };
                (ei, ei + it)
            }
            "m" => {
                let ei = SHAFT_M_EI[band];
                (ei, ei + it)
            }
            "n" => {
                let ei = SHAFT_N_EI[band];
                (ei, ei + it)
            }
            "p" => {
                let ei = SHAFT_P_EI[band];
                (ei, ei + it)
            }
            "r" => {
                let ei = SHAFT_R_EI[band];
                (ei, ei + it)
            }
            "s" => {
                let ei = SHAFT_S_EI[band];
                (ei, ei + it)
            }
            _ => {
                return Err(CadError::InvalidParameter {
                    name: "shaft_zone".to_string(),
                    reason: format!(
                        "unsupported shaft fundamental deviation `{letters}` (supported: c, d, e, f, g, h, js, k, m, n, p, r, s)"
                    ),
                })
            }
        };
        Ok((ei, es, it))
    } else {
        // Hole deviations (EI, ES) via ISO 286-1 mirror rules + delta adjustment
        let delta = if (6..=8).contains(&grade) {
            it - iso286_it_um(grade - 1, band)?
        } else {
            0.0
        };
        let (ei, es) = match letters.as_str() {
            "C" => {
                let ei = -SHAFT_C_ES[band];
                (ei, ei + it)
            }
            "D" => {
                let ei = -SHAFT_D_ES[band];
                (ei, ei + it)
            }
            "E" => {
                let ei = -SHAFT_E_ES[band];
                (ei, ei + it)
            }
            "F" => {
                let ei = -SHAFT_F_ES[band];
                (ei, ei + it)
            }
            "G" => {
                let ei = -SHAFT_G_ES[band];
                (ei, ei + it)
            }
            "H" => (0.0, it),
            "JS" => (-0.5 * it, 0.5 * it),
            "K" => {
                let es = if grade <= 8 {
                    -SHAFT_K_EI[band] + delta
                } else {
                    0.0
                };
                (es - it, es)
            }
            "M" => {
                let es = -SHAFT_M_EI[band] + if grade <= 8 { delta } else { 0.0 };
                (es - it, es)
            }
            "N" => {
                let es = -SHAFT_N_EI[band] + if grade <= 8 { delta } else { 0.0 };
                (es - it, es)
            }
            "P" => {
                let es = -SHAFT_P_EI[band] + if grade <= 7 { delta } else { 0.0 };
                (es - it, es)
            }
            "R" => {
                let es = -SHAFT_R_EI[band] + if grade <= 7 { delta } else { 0.0 };
                (es - it, es)
            }
            "S" => {
                let es = -SHAFT_S_EI[band] + if grade <= 7 { delta } else { 0.0 };
                (es - it, es)
            }
            _ => {
                return Err(CadError::InvalidParameter {
                    name: "hole_zone".to_string(),
                    reason: format!(
                        "unsupported hole fundamental deviation `{letters}` (supported: C, D, E, F, G, H, JS, K, M, N, P, R, S)"
                    ),
                })
            }
        };
        Ok((ei, es, it))
    }
}

/// Calculate an exact ISO 286 hole/shaft fit (e.g., `nominal_mm = 20.0`, `fit = "H7/g6"` or `"H7/p6"`).
pub fn calculate_iso286_fit(nominal_mm: f64, fit_designation: &str) -> CadResult<Iso286FitReport> {
    let cleaned = fit_designation.trim();
    let (hole_str, shaft_str) = cleaned.split_once('/').ok_or_else(|| {
        CadError::InvalidParameter {
            name: "fit_designation".to_string(),
            reason: format!(
                "expected `HOLE/shaft` format like `H7/g6`, `H7/k6`, `H7/p6`, got `{fit_designation}`"
            ),
        }
    })?;

    let (_, _, hole_is_upper) = parse_iso286_zone(hole_str)?;
    let (_, _, shaft_is_upper) = parse_iso286_zone(shaft_str)?;
    if !hole_is_upper {
        return Err(CadError::InvalidParameter {
            name: "hole_zone".to_string(),
            reason: format!("hole tolerance zone `{hole_str}` must be UPPERCASE (e.g. `H7`)"),
        });
    }
    if shaft_is_upper {
        return Err(CadError::InvalidParameter {
            name: "shaft_zone".to_string(),
            reason: format!("shaft tolerance zone `{shaft_str}` must be lowercase (e.g. `g6`)"),
        });
    }

    let (hole_ei_um, hole_es_um, hole_it_um) = iso286_zone_deviations_um(nominal_mm, hole_str)?;
    let (shaft_ei_um, shaft_es_um, shaft_it_um) = iso286_zone_deviations_um(nominal_mm, shaft_str)?;

    let min_clearance_um = hole_ei_um - shaft_es_um;
    let max_clearance_um = hole_es_um - shaft_ei_um;

    let fit_kind = if min_clearance_um >= 0.0 {
        Iso286FitKind::Clearance
    } else if max_clearance_um <= 0.0 {
        Iso286FitKind::Interference
    } else {
        Iso286FitKind::Transition
    };

    let min_interference_um = if max_clearance_um < 0.0 {
        -max_clearance_um
    } else {
        0.0
    };
    let max_interference_um = if min_clearance_um < 0.0 {
        -min_clearance_um
    } else {
        0.0
    };

    Ok(Iso286FitReport {
        nominal_mm,
        fit_designation: format!("{}/{}", hole_str.trim(), shaft_str.trim()),
        hole_zone: hole_str.trim().to_string(),
        shaft_zone: shaft_str.trim().to_string(),
        fit_kind,
        hole_ei_um,
        hole_es_um,
        hole_it_um,
        hole_min_mm: nominal_mm + hole_ei_um * 1e-3,
        hole_max_mm: nominal_mm + hole_es_um * 1e-3,
        shaft_ei_um,
        shaft_es_um,
        shaft_it_um,
        shaft_min_mm: nominal_mm + shaft_ei_um * 1e-3,
        shaft_max_mm: nominal_mm + shaft_es_um * 1e-3,
        min_clearance_um,
        max_clearance_um,
        min_interference_um,
        max_interference_um,
        min_clearance_mm: min_clearance_um * 1e-3,
        max_clearance_mm: max_clearance_um * 1e-3,
    })
}

// ============================================================================
// 3. GD&T / PMI Structured Metadata for STEP AP242 Export & Round-Trip
// ============================================================================

/// Standard ASME Y14.5 / ISO 1101 geometric tolerance characteristic symbols.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum GdtSymbol {
    Flatness,
    Straightness,
    Circularity,
    Cylindricity,
    Parallelism,
    Perpendicularity,
    Angularity,
    Position,
    Concentricity,
    CircularRunout,
    TotalRunout,
    ProfileSurface,
}

impl GdtSymbol {
    /// Exact ISO-10303-21 STEP AP242 entity name for this GD&T characteristic.
    pub fn step_entity_name(self) -> &'static str {
        match self {
            GdtSymbol::Flatness => "FLATNESS_TOLERANCE",
            GdtSymbol::Straightness => "STRAIGHTNESS_TOLERANCE",
            GdtSymbol::Circularity => "ROUNDNESS_TOLERANCE",
            GdtSymbol::Cylindricity => "CYLINDRICITY_TOLERANCE",
            GdtSymbol::Parallelism => "PARALLELISM_TOLERANCE",
            GdtSymbol::Perpendicularity => "PERPENDICULARITY_TOLERANCE",
            GdtSymbol::Angularity => "ANGULARITY_TOLERANCE",
            GdtSymbol::Position => "POSITION_TOLERANCE",
            GdtSymbol::Concentricity => "CONCENTRICITY_TOLERANCE",
            GdtSymbol::CircularRunout => "CIRCULAR_RUNOUT_TOLERANCE",
            GdtSymbol::TotalRunout => "TOTAL_RUNOUT_TOLERANCE",
            GdtSymbol::ProfileSurface => "SURFACE_PROFILE_TOLERANCE",
        }
    }

    pub fn from_step_entity_name(name: &str) -> Option<Self> {
        match name {
            "FLATNESS_TOLERANCE" => Some(GdtSymbol::Flatness),
            "STRAIGHTNESS_TOLERANCE" => Some(GdtSymbol::Straightness),
            "ROUNDNESS_TOLERANCE" => Some(GdtSymbol::Circularity),
            "CYLINDRICITY_TOLERANCE" => Some(GdtSymbol::Cylindricity),
            "PARALLELISM_TOLERANCE" => Some(GdtSymbol::Parallelism),
            "PERPENDICULARITY_TOLERANCE" => Some(GdtSymbol::Perpendicularity),
            "ANGULARITY_TOLERANCE" => Some(GdtSymbol::Angularity),
            "POSITION_TOLERANCE" => Some(GdtSymbol::Position),
            "CONCENTRICITY_TOLERANCE" => Some(GdtSymbol::Concentricity),
            "CIRCULAR_RUNOUT_TOLERANCE" => Some(GdtSymbol::CircularRunout),
            "TOTAL_RUNOUT_TOLERANCE" => Some(GdtSymbol::TotalRunout),
            "SURFACE_PROFILE_TOLERANCE" => Some(GdtSymbol::ProfileSurface),
            _ => None,
        }
    }
}

/// Material condition modifier for GD&T feature control frames.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "UPPERCASE")]
pub enum MaterialCondition {
    /// Regardless of Feature Size (default).
    #[default]
    Rfs,
    /// Maximum Material Condition (MMC).
    Mmc,
    /// Least Material Condition (LMC).
    Lmc,
}

impl MaterialCondition {
    pub fn code(self) -> &'static str {
        match self {
            MaterialCondition::Rfs => "RFS",
            MaterialCondition::Mmc => "MMC",
            MaterialCondition::Lmc => "LMC",
        }
    }

    pub fn from_code(s: &str) -> Self {
        match s.trim().to_ascii_uppercase().as_str() {
            "MMC" => MaterialCondition::Mmc,
            "LMC" => MaterialCondition::Lmc,
            _ => MaterialCondition::Rfs,
        }
    }
}

/// Product Manufacturing Information (PMI) annotation embedded in STEP AP242.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum PmiAnnotation {
    /// Datum feature reference label (`A`, `B`, `C`, ...).
    Datum {
        label: String,
        #[serde(default)]
        description: String,
    },
    /// Linear or diametral dimension with bilateral/unilateral tolerances and optional ISO 286 fit tag.
    LinearDimension {
        name: String,
        nominal_mm: f64,
        upper_tol_mm: f64,
        lower_tol_mm: f64,
        #[serde(default)]
        iso_fit: Option<String>,
    },
    /// Geometric dimensioning & tolerancing (GD&T) feature control frame.
    GeometricTolerance {
        name: String,
        symbol: GdtSymbol,
        tolerance_mm: f64,
        #[serde(default)]
        datums: Vec<String>,
        #[serde(default)]
        material_condition: MaterialCondition,
    },
}

impl PmiAnnotation {
    pub fn validate(&self) -> CadResult<()> {
        match self {
            PmiAnnotation::Datum { label, .. } => {
                if label.trim().is_empty() {
                    return Err(CadError::InvalidParameter {
                        name: "pmi.datum.label".to_string(),
                        reason: "must be non-empty".to_string(),
                    });
                }
            }
            PmiAnnotation::LinearDimension {
                name,
                nominal_mm,
                upper_tol_mm,
                lower_tol_mm,
                ..
            } => {
                if name.trim().is_empty() {
                    return Err(CadError::InvalidParameter {
                        name: "pmi.dimension.name".to_string(),
                        reason: "must be non-empty".to_string(),
                    });
                }
                validate_finite("pmi.nominal_mm", *nominal_mm)?;
                validate_finite("pmi.upper_tol_mm", *upper_tol_mm)?;
                validate_finite("pmi.lower_tol_mm", *lower_tol_mm)?;
                if *lower_tol_mm > *upper_tol_mm + 1e-12 {
                    return Err(CadError::InvalidParameter {
                        name: "pmi.tolerance".to_string(),
                        reason: "lower_tol_mm must be <= upper_tol_mm".to_string(),
                    });
                }
            }
            PmiAnnotation::GeometricTolerance {
                name, tolerance_mm, ..
            } => {
                if name.trim().is_empty() {
                    return Err(CadError::InvalidParameter {
                        name: "pmi.gdt.name".to_string(),
                        reason: "must be non-empty".to_string(),
                    });
                }
                if !tolerance_mm.is_finite() || *tolerance_mm <= 0.0 {
                    return Err(CadError::InvalidParameter {
                        name: "pmi.gdt.tolerance_mm".to_string(),
                        reason: "must be finite and > 0".to_string(),
                    });
                }
            }
        }
        Ok(())
    }
}

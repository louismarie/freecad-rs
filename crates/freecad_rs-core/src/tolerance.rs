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
// 1. 1D & 3D Tolerance Stack-Up Analyzer
//    (Worst-Case, RSS, Modified RSS, Deterministic Xoshiro256**/PCG64 Monte Carlo)
// ============================================================================

/// Default Bender/Gilson Modified-RSS inflation factor (`C_f = 1.5`).
pub const DEFAULT_MODIFIED_RSS_FACTOR: f64 = 1.5;
/// Default Monte-Carlo sample count (`100,000` samples for tight variance & DPMO convergence).
pub const DEFAULT_MONTE_CARLO_SAMPLES: usize = 100_000;
/// Maximum permitted Monte-Carlo sample count (DoS/memory guard).
pub const MAX_MONTE_CARLO_SAMPLES: usize = 1_000_000;

/// Deterministic pure-Rust pseudo-random number generator backend for Monte-Carlo stack-up.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum MonteCarloPrng {
    /// Blackman & Vigna `xoshiro256**` (period `2^256 - 1`, SplitMix64 seeded).
    #[default]
    Xoshiro256StarStar,
    /// O'Neill `PCG64` (XSL-RR 128-bit LCG state -> 64-bit output, period `2^128`).
    Pcg64,
    /// Deterministic `SplitMix64` generator.
    SplitMix64,
}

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

fn default_modified_rss_factor() -> f64 {
    DEFAULT_MODIFIED_RSS_FACTOR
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
    /// Number of deterministic Monte-Carlo samples (default `100_000`, range `10..=1_000_000`).
    #[serde(default = "default_mc_samples")]
    pub monte_carlo_samples: usize,
    /// Deterministic PRNG seed for Monte-Carlo simulation (default `42`).
    #[serde(default = "default_mc_seed")]
    pub seed: u64,
    /// Bender/Gilson Modified-RSS inflation factor `C_f` in `[1.0, 3.0]` (default `1.5`).
    #[serde(default = "default_modified_rss_factor")]
    pub modified_rss_factor: f64,
    /// Deterministic PRNG algorithm (`xoshiro256_star_star`, `pcg64`, or `split_mix64`).
    #[serde(default)]
    pub prng: MonteCarloPrng,
}

impl Default for ToleranceChainSpec {
    fn default() -> Self {
        Self {
            name: String::new(),
            contributors: Vec::new(),
            spec_min: None,
            spec_max: None,
            monte_carlo_samples: DEFAULT_MONTE_CARLO_SAMPLES,
            seed: default_mc_seed(),
            modified_rss_factor: DEFAULT_MODIFIED_RSS_FACTOR,
            prng: MonteCarloPrng::Xoshiro256StarStar,
        }
    }
}

fn default_mc_samples() -> usize {
    DEFAULT_MONTE_CARLO_SAMPLES
}

fn default_mc_seed() -> u64 {
    42
}

/// Per-contributor sensitivity and variance contribution breakdown (input order).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ContributorBreakdown {
    pub name: String,
    pub nominal_contribution: f64,
    pub mean_contribution: f64,
    pub wc_half_band: f64,
    pub wc_pct: f64,
    pub sigma: f64,
    pub variance_pct: f64,
}

/// Ranked sensitivity entry sorted descending by `%` variance contribution.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SensitivityRankEntry {
    /// 1-based importance rank (`1` = largest variance driver).
    pub rank: usize,
    pub name: String,
    pub variance_pct: f64,
    pub wc_pct: f64,
    pub effective_sigma: f64,
    pub sensitivity_magnitude: f64,
}

/// Per-contributor 3D vector variance and worst-case contribution breakdown.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Contributor3DBreakdown {
    pub name: String,
    pub nominal_vec: [f64; 3],
    pub mean_vec: [f64; 3],
    pub wc_half_vec: [f64; 3],
    pub sigma_vec: [f64; 3],
    pub total_variance: f64,
    pub variance_pct: f64,
    pub wc_pct: f64,
}

/// Complete 1D tolerance stack-up report
/// (Worst-Case + RSS + Modified RSS + Seeded Monte-Carlo + Cp/Cpk/Pp/Ppk + DPMO + Sensitivity Ranking).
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
    /// Bender/Gilson Modified-RSS inflation factor `C_f`.
    pub modified_rss_factor: f64,
    /// Modified-RSS effective standard deviation `min(T_wc, C_f * 3*sigma_rss) / 3` (mm).
    pub modified_rss_sigma: f64,
    /// Modified-RSS 3-sigma half-band `min(T_wc, C_f * 3*sigma_rss)` (mm).
    pub modified_rss_half_band: f64,
    pub modified_rss_min: f64,
    pub modified_rss_max: f64,
    pub modified_rss_pass: bool,
    /// Deterministic PRNG backend used for Monte-Carlo sampling.
    pub prng: MonteCarloPrng,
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
    /// Empirical Monte-Carlo defect rate in PPM / DPMO (`1e6 * out_of_spec / N`).
    pub mc_ppm_out_of_spec: f64,
    /// Alias of empirical Monte-Carlo defects per million opportunities (DPMO).
    pub mc_dpmo: f64,
    pub mc_dpmo_lower: f64,
    pub mc_dpmo_upper: f64,
    /// Exact analytical normal-model predicted defect rate (DPMO) from `(mean_sum, rss_sigma)`.
    pub analytical_dpmo: f64,
    /// Exact analytical normal-model yield `%` (`100 * (1 - analytical_dpmo / 1e6)`).
    pub analytical_yield_pct: f64,
    /// Modified-RSS predicted defect rate (DPMO) from `(mean_sum, modified_rss_sigma)`.
    pub modified_rss_dpmo: f64,
    /// Equivalent short-term sigma quality level (`3 * Cpk`).
    pub sigma_level: Option<f64>,
    /// Analytical process capability `Cp = (USL - LSL) / (6 * rss_sigma)` when both limits exist.
    pub cp: Option<f64>,
    /// Analytical process capability index `Cpk = min((USL - mean)/(3*rss_sigma), (mean - LSL)/(3*rss_sigma))`.
    pub cpk: Option<f64>,
    /// Modified-RSS process capability `Cp_mrss`.
    pub modified_rss_cp: Option<f64>,
    /// Modified-RSS process capability index `Cpk_mrss`.
    pub modified_rss_cpk: Option<f64>,
    /// Monte-Carlo empirical performance index `Pp = (USL - LSL) / (6 * mc_std_dev)`.
    pub pp: Option<f64>,
    /// Monte-Carlo empirical performance index `Ppk`.
    pub ppk: Option<f64>,
    /// Per-contributor breakdown in original chain order.
    pub breakdown: Vec<ContributorBreakdown>,
    /// Per-contributor sensitivity ranking sorted descending by `%` variance contribution.
    pub sensitivity_ranking: Vec<SensitivityRankEntry>,
}

/// Complete 3D vector tolerance stack-up report
/// (per-axis WC/RSS/Modified-RSS + Euclidean resultant Monte-Carlo + DPMO + 3D sensitivity ranking).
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
    pub modified_rss_factor: f64,
    pub modified_rss_3sigma: [f64; 3],
    /// Euclidean norm of nominal 3D vector.
    pub nominal_magnitude: f64,
    /// Worst-case upper bound on 3D Euclidean deviation from nominal `sqrt(dx_wc^2 + dy_wc^2 + dz_wc^2)`.
    pub wc_radial_bound: f64,
    /// True if `wc_radial_bound <= spec_max` (or true if no `spec_max`).
    pub wc_pass: bool,
    /// Analytical RSS 3D radial 3-sigma bound `3 * sqrt(sx^2 + sy^2 + sz^2)`.
    pub rss_radial_3sigma: f64,
    /// Modified-RSS 3D radial bound `min(wc_radial_bound, C_f * rss_radial_3sigma)`.
    pub modified_rss_radial_3sigma: f64,
    pub prng: MonteCarloPrng,
    pub mc_samples: usize,
    pub mc_seed: u64,
    pub mc_mean_vec: [f64; 3],
    pub mc_mean_radial_error: f64,
    pub mc_radial_std_dev: f64,
    pub mc_max_radial_error: f64,
    pub mc_p99_radial_error: f64,
    pub mc_in_spec_pct: f64,
    pub mc_dpmo: f64,
    /// Empirical radial capability index `(spec_max - mc_mean_radial_error) / (3 * mc_radial_std_dev)` when `spec_max` is provided.
    pub radial_cpk: Option<f64>,
    pub breakdown: Vec<Contributor3DBreakdown>,
    pub sensitivity_ranking: Vec<SensitivityRankEntry>,
}

/// High-precision complementary error function `erfc(x)` accurate to `< 1e-13` across all finite `x`.
pub fn erfc_exact(x: f64) -> f64 {
    if !x.is_finite() {
        return if x.is_sign_positive() { 0.0 } else { 2.0 };
    }
    if x < 0.0 {
        return 2.0 - erfc_exact(-x);
    }
    if x == 0.0 {
        return 1.0;
    }
    if x > 27.0 {
        return 0.0;
    }
    let inv_sqrt_pi = 1.0 / PI.sqrt();
    if x < 2.0 {
        // Positive-term convergent series: erf(x) = (2/sqrt(pi)) * exp(-x^2) * sum (2x^2)^k * x / (2k+1)!!
        let two_x2 = 2.0 * x * x;
        let mut term = x;
        let mut sum = term;
        for k in 1..100 {
            term *= two_x2 / ((2 * k + 1) as f64);
            sum += term;
            if term <= sum * 1e-16 {
                break;
            }
        }
        let erf_val = (2.0 * inv_sqrt_pi) * (-x * x).exp() * sum;
        (1.0 - erf_val).max(0.0)
    } else {
        // Laplace continued fraction via modified Lentz algorithm (zero cancellation in far tail)
        let tiny = 1e-300;
        let mut f = x;
        let mut c = f;
        let mut d = 0.0;
        for n in 1..200 {
            let a_n = 0.5 * (n as f64);
            d = x + a_n * d;
            if d.abs() < tiny {
                d = tiny;
            }
            c = x + a_n / c;
            if c.abs() < tiny {
                c = tiny;
            }
            d = 1.0 / d;
            let delta = c * d;
            f *= delta;
            if (delta - 1.0).abs() < 1e-15 {
                break;
            }
        }
        (inv_sqrt_pi * (-x * x).exp() / f).max(0.0)
    }
}

/// Standard normal cumulative distribution function `Phi(z) = P(Z <= z)`.
pub fn normal_cdf(z: f64) -> f64 {
    0.5 * erfc_exact(-z / 2.0_f64.sqrt())
}

/// Exact analytical out-of-spec defect rate in DPMO (Defects Per Million Opportunities) for a
/// normal distribution `N(mean, sigma^2)` against optional `(LSL, USL)` specification bounds.
pub fn normal_dpmo(mean: f64, sigma: f64, lsl: Option<f64>, usl: Option<f64>) -> f64 {
    if lsl.is_none() && usl.is_none() {
        return 0.0;
    }
    if sigma <= 1e-15 {
        let out_lo = lsl.is_some_and(|lo| mean < lo);
        let out_hi = usl.is_some_and(|hi| mean > hi);
        return if out_lo || out_hi { 1_000_000.0 } else { 0.0 };
    }
    let inv_sqrt2 = 1.0 / 2.0_f64.sqrt();
    let p_low = lsl.map_or(0.0, |lo| {
        0.5 * erfc_exact(((mean - lo) / sigma) * inv_sqrt2)
    });
    let p_high = usl.map_or(0.0, |hi| {
        0.5 * erfc_exact(((hi - mean) / sigma) * inv_sqrt2)
    });
    ((p_low + p_high).clamp(0.0, 1.0)) * 1_000_000.0
}

/// Pure-Rust deterministic SplitMix64 state generator (zero unsafe, zero external crates).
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
}

/// Pure-Rust Blackman & Vigna `xoshiro256**` PRNG (period `2^256 - 1`).
struct Xoshiro256StarStar {
    s: [u64; 4],
}

impl Xoshiro256StarStar {
    fn from_seed(seed: u64) -> Self {
        let mut sm = SplitMix64::new(seed);
        let mut s = [sm.next_u64(), sm.next_u64(), sm.next_u64(), sm.next_u64()];
        if s == [0, 0, 0, 0] {
            s[0] = 0x9e37_79b9_7f4a_7c15;
        }
        Self { s }
    }

    #[inline]
    fn next_u64(&mut self) -> u64 {
        let result = self.s[1].wrapping_mul(5).rotate_left(7).wrapping_mul(9);
        let t = self.s[1] << 17;
        self.s[2] ^= self.s[0];
        self.s[3] ^= self.s[1];
        self.s[1] ^= self.s[2];
        self.s[0] ^= self.s[3];
        self.s[2] ^= t;
        self.s[3] = self.s[3].rotate_left(45);
        result
    }
}

/// Pure-Rust O'Neill `PCG64` (XSL-RR 128-bit state -> 64-bit output).
struct Pcg64 {
    state: u128,
    inc: u128,
}

impl Pcg64 {
    const MULT: u128 = 0x2360_ED05_1FC6_5DA4_4385_DF64_9FCC_F645;

    fn from_seed(seed: u64) -> Self {
        let mut sm = SplitMix64::new(seed);
        let hi = sm.next_u64() as u128;
        let lo = sm.next_u64() as u128;
        let init_state = (hi << 64) | lo;
        let stream_hi = sm.next_u64() as u128;
        let stream_lo = sm.next_u64() as u128;
        let inc = (((stream_hi << 64) | stream_lo) << 1) | 1;
        let mut rng = Self { state: 0, inc };
        let _ = rng.next_u64();
        rng.state = rng.state.wrapping_add(init_state);
        let _ = rng.next_u64();
        rng
    }

    #[inline]
    fn next_u64(&mut self) -> u64 {
        let old = self.state;
        self.state = old.wrapping_mul(Self::MULT).wrapping_add(self.inc);
        let xored = ((old >> 64) ^ old) as u64;
        let rot = (old >> 122) as u32;
        xored.rotate_right(rot)
    }
}

enum RngCore {
    Xoshiro(Xoshiro256StarStar),
    Pcg(Pcg64),
    SplitMix(SplitMix64),
}

struct FastRng {
    core: RngCore,
    spare_normal: Option<f64>,
}

impl FastRng {
    fn new(kind: MonteCarloPrng, seed: u64) -> Self {
        let core = match kind {
            MonteCarloPrng::Xoshiro256StarStar => {
                RngCore::Xoshiro(Xoshiro256StarStar::from_seed(seed))
            }
            MonteCarloPrng::Pcg64 => RngCore::Pcg(Pcg64::from_seed(seed)),
            MonteCarloPrng::SplitMix64 => RngCore::SplitMix(SplitMix64::new(seed)),
        };
        Self {
            core,
            spare_normal: None,
        }
    }

    #[inline]
    fn next_u64(&mut self) -> u64 {
        match &mut self.core {
            RngCore::Xoshiro(r) => r.next_u64(),
            RngCore::Pcg(r) => r.next_u64(),
            RngCore::SplitMix(r) => r.next_u64(),
        }
    }

    #[inline]
    fn next_f64(&mut self) -> f64 {
        let u = ((self.next_u64() >> 11) as f64) * (1.0 / ((1u64 << 53) as f64));
        u.clamp(1e-15, 1.0 - 1e-15)
    }

    #[inline]
    fn next_normal(&mut self) -> f64 {
        if let Some(z) = self.spare_normal.take() {
            return z;
        }
        let u1 = self.next_f64();
        let u2 = self.next_f64();
        let mag = (-2.0 * u1.ln()).sqrt();
        let theta = 2.0 * PI * u2;
        let (s, c) = theta.sin_cos();
        self.spare_normal = Some(mag * s);
        mag * c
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

fn validate_modified_rss_factor(factor: f64) -> CadResult<()> {
    if !factor.is_finite() || !(1.0..=3.0).contains(&factor) {
        return Err(CadError::InvalidParameter {
            name: "modified_rss_factor".to_string(),
            reason: "must be finite and in [1.0, 3.0]".to_string(),
        });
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

#[derive(Clone, Copy)]
struct PreparedContributor1D {
    sensitivity: f64,
    mid: f64,
    half: f64,
    sigma: f64,
    dist: ToleranceDistribution,
}

#[derive(Clone, Copy)]
struct PreparedContributor3D {
    dir: [f64; 3],
    mid: f64,
    half: f64,
    sigma: f64,
    dist: ToleranceDistribution,
}

#[inline]
fn sample_prepared(
    mid: f64,
    half: f64,
    sigma: f64,
    dist: ToleranceDistribution,
    rng: &mut FastRng,
) -> f64 {
    if half <= 1e-15 {
        return mid;
    }
    match dist {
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

fn build_sensitivity_ranking(
    entries: Vec<(String, f64, f64, f64, f64)>,
) -> Vec<SensitivityRankEntry> {
    let mut ranked = entries;
    ranked.sort_by(|a, b| b.1.total_cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
    ranked
        .into_iter()
        .enumerate()
        .map(
            |(idx, (name, variance_pct, wc_pct, effective_sigma, sensitivity_magnitude))| {
                SensitivityRankEntry {
                    rank: idx + 1,
                    name,
                    variance_pct,
                    wc_pct,
                    effective_sigma,
                    sensitivity_magnitude,
                }
            },
        )
        .collect()
}

/// Analyze a 1D tolerance stack-up chain via Worst-Case, RSS, Modified RSS (Bender/Gilson),
/// and deterministic seeded Monte-Carlo (`Xoshiro256**` / `PCG64` / `SplitMix64`) with
/// `Cp`/`Cpk`/`Pp`/`Ppk`, predicted & empirical DPMO, and ranked per-feature `%` variance contribution.
pub fn analyze_tolerance_stack_1d(spec: &ToleranceChainSpec) -> CadResult<ToleranceStackReport> {
    if spec.contributors.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "contributors".to_string(),
            reason: "tolerance chain must have at least 1 contributor".to_string(),
        });
    }
    if spec.monte_carlo_samples < 10 || spec.monte_carlo_samples > MAX_MONTE_CARLO_SAMPLES {
        return Err(CadError::InvalidParameter {
            name: "monte_carlo_samples".to_string(),
            reason: format!("must be in 10..={MAX_MONTE_CARLO_SAMPLES}"),
        });
    }
    validate_modified_rss_factor(spec.modified_rss_factor)?;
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
    let mut wc_half_total = 0.0;
    let mut total_var = 0.0;

    let mut raw_rows: Vec<(String, f64, f64, f64, f64, f64)> =
        Vec::with_capacity(spec.contributors.len());
    let mut prepared: Vec<PreparedContributor1D> = Vec::with_capacity(spec.contributors.len());

    for c in &spec.contributors {
        let s = c.sensitivity;
        let (mid, half, sigma) = contributor_stats(c);
        let nom_c = s * c.nominal;
        let mean_c = s * mid;
        let wc_half = s.abs() * half;
        let eff_sigma = s.abs() * sigma;

        nominal_sum += nom_c;
        mean_sum += mean_c;
        wc_half_total += wc_half;
        total_var += eff_sigma * eff_sigma;
        raw_rows.push((c.name.clone(), nom_c, mean_c, wc_half, eff_sigma, s.abs()));
        prepared.push(PreparedContributor1D {
            sensitivity: s,
            mid,
            half,
            sigma,
            dist: c.distribution,
        });
    }

    let wc_min = mean_sum - wc_half_total;
    let wc_max = mean_sum + wc_half_total;
    let rss_sigma = total_var.sqrt();
    let rss_3sigma = 3.0 * rss_sigma;
    let rss_min_3sigma = mean_sum - rss_3sigma;
    let rss_max_3sigma = mean_sum + rss_3sigma;

    // Modified RSS (Bender/Gilson): T_mrss = min(T_wc, C_f * T_rss)
    let modified_rss_half_band = (spec.modified_rss_factor * rss_3sigma).min(wc_half_total);
    let modified_rss_sigma = modified_rss_half_band / 3.0;
    let modified_rss_min = mean_sum - modified_rss_half_band;
    let modified_rss_max = mean_sum + modified_rss_half_band;

    let mut breakdown = Vec::with_capacity(raw_rows.len());
    let mut rank_inputs = Vec::with_capacity(raw_rows.len());
    for (name, nom_c, mean_c, wc_half, eff_sigma, sens_abs) in raw_rows {
        let variance_pct = if total_var > 1e-18 {
            (eff_sigma * eff_sigma / total_var) * 100.0
        } else {
            0.0
        };
        let wc_pct = if wc_half_total > 1e-18 {
            (wc_half / wc_half_total) * 100.0
        } else {
            0.0
        };
        rank_inputs.push((name.clone(), variance_pct, wc_pct, eff_sigma, sens_abs));
        breakdown.push(ContributorBreakdown {
            name,
            nominal_contribution: nom_c,
            mean_contribution: mean_c,
            wc_half_band: wc_half,
            wc_pct,
            sigma: eff_sigma,
            variance_pct,
        });
    }
    let sensitivity_ranking = build_sensitivity_ranking(rank_inputs);

    let wc_pass = spec.spec_min.is_none_or(|lo| wc_min >= lo - 1e-12)
        && spec.spec_max.is_none_or(|hi| wc_max <= hi + 1e-12);
    let modified_rss_pass = spec
        .spec_min
        .is_none_or(|lo| modified_rss_min >= lo - 1e-12)
        && spec
            .spec_max
            .is_none_or(|hi| modified_rss_max <= hi + 1e-12);

    // Deterministic Monte-Carlo simulation
    let n = spec.monte_carlo_samples;
    let mut rng = FastRng::new(spec.prng, spec.seed);
    let mut samples = Vec::with_capacity(n);
    let mut sum_shift = 0.0;
    let mut sq_shift = 0.0;
    let mut in_spec = 0usize;
    let mut out_low = 0usize;
    let mut out_high = 0usize;

    for _ in 0..n {
        let mut total = 0.0;
        for pc in &prepared {
            total += pc.sensitivity * sample_prepared(pc.mid, pc.half, pc.sigma, pc.dist, &mut rng);
        }
        let d = total - mean_sum;
        sum_shift += d;
        sq_shift += d * d;
        let low_fail = spec.spec_min.is_some_and(|lo| total < lo);
        let high_fail = spec.spec_max.is_some_and(|hi| total > hi);
        if low_fail {
            out_low += 1;
        }
        if high_fail {
            out_high += 1;
        }
        if !low_fail && !high_fail {
            in_spec += 1;
        }
        samples.push(total);
    }

    let nf = n as f64;
    let delta_mean = sum_shift / nf;
    let mc_mean = mean_sum + delta_mean;
    let var_num = (sq_shift - nf * delta_mean * delta_mean).max(0.0);
    let mc_std_dev = (var_num / ((n - 1).max(1) as f64)).sqrt();

    samples.sort_unstable_by(|a, b| a.total_cmp(b));
    let mc_min = samples.first().copied().unwrap_or(0.0);
    let mc_max = samples.last().copied().unwrap_or(0.0);
    let mc_p0_135 = quantile_sorted(&samples, 0.00135);
    let mc_p50 = quantile_sorted(&samples, 0.5);
    let mc_p99_865 = quantile_sorted(&samples, 0.99865);
    let mc_yield_pct = 100.0 * (in_spec as f64) / nf;
    let mc_ppm_out_of_spec = 1_000_000.0 * ((n - in_spec) as f64) / nf;
    let mc_dpmo_lower = 1_000_000.0 * (out_low as f64) / nf;
    let mc_dpmo_upper = 1_000_000.0 * (out_high as f64) / nf;

    let analytical_dpmo = normal_dpmo(mean_sum, rss_sigma, spec.spec_min, spec.spec_max);
    let analytical_yield_pct = 100.0 * (1.0 - analytical_dpmo / 1_000_000.0);
    let modified_rss_dpmo = normal_dpmo(mean_sum, modified_rss_sigma, spec.spec_min, spec.spec_max);

    let (cp, cpk) = compute_capability(mean_sum, rss_sigma, spec.spec_min, spec.spec_max);
    let (modified_rss_cp, modified_rss_cpk) =
        compute_capability(mean_sum, modified_rss_sigma, spec.spec_min, spec.spec_max);
    let (pp, ppk) = compute_capability(mc_mean, mc_std_dev, spec.spec_min, spec.spec_max);
    let sigma_level = cpk.map(|v| 3.0 * v);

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
        modified_rss_factor: spec.modified_rss_factor,
        modified_rss_sigma,
        modified_rss_half_band,
        modified_rss_min,
        modified_rss_max,
        modified_rss_pass,
        prng: spec.prng,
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
        mc_dpmo: mc_ppm_out_of_spec,
        mc_dpmo_lower,
        mc_dpmo_upper,
        analytical_dpmo,
        analytical_yield_pct,
        modified_rss_dpmo,
        sigma_level,
        cp,
        cpk,
        modified_rss_cp,
        modified_rss_cpk,
        pp,
        ppk,
        breakdown,
        sensitivity_ranking,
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

/// Analyze a 3D vector tolerance stack-up chain via per-axis Worst-Case, RSS, Modified RSS,
/// deterministic seeded Monte-Carlo Euclidean radial error distribution, DPMO, and 3D sensitivity ranking.
pub fn analyze_tolerance_stack_3d(spec: &ToleranceChainSpec) -> CadResult<ToleranceStack3DReport> {
    if spec.contributors.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "contributors".to_string(),
            reason: "tolerance chain must have at least 1 contributor".to_string(),
        });
    }
    if spec.monte_carlo_samples < 10 || spec.monte_carlo_samples > MAX_MONTE_CARLO_SAMPLES {
        return Err(CadError::InvalidParameter {
            name: "monte_carlo_samples".to_string(),
            reason: format!("must be in 10..={MAX_MONTE_CARLO_SAMPLES}"),
        });
    }
    validate_modified_rss_factor(spec.modified_rss_factor)?;
    if let Some(hi) = spec.spec_max {
        validate_finite("spec_max", hi)?;
        if hi <= 0.0 {
            return Err(CadError::InvalidParameter {
                name: "spec_max".to_string(),
                reason: "3D radial spec_max must be > 0".to_string(),
            });
        }
    }
    for (idx, c) in spec.contributors.iter().enumerate() {
        validate_contributor(c, idx)?;
    }

    let mut nominal_vec = [0.0; 3];
    let mut mean_vec = [0.0; 3];
    let mut wc_half = [0.0; 3];
    let mut var_axis = [0.0; 3];
    let mut total_wc_mag = 0.0_f64;

    struct Raw3D {
        name: String,
        nom: [f64; 3],
        mean: [f64; 3],
        wc: [f64; 3],
        sig: [f64; 3],
        var: f64,
        wc_mag: f64,
        dir_mag: f64,
    }
    let mut raw_rows = Vec::with_capacity(spec.contributors.len());
    let mut prepared = Vec::with_capacity(spec.contributors.len());

    for c in &spec.contributors {
        let dir = c.direction_3d.unwrap_or([c.sensitivity, 0.0, 0.0]);
        let (mid, half, sigma) = contributor_stats(c);
        let mut nom_c = [0.0; 3];
        let mut mean_c = [0.0; 3];
        let mut wc_c = [0.0; 3];
        let mut sig_c = [0.0; 3];
        let mut c_var = 0.0;
        for k in 0..3 {
            nom_c[k] = dir[k] * c.nominal;
            mean_c[k] = dir[k] * mid;
            wc_c[k] = dir[k].abs() * half;
            sig_c[k] = dir[k].abs() * sigma;
            nominal_vec[k] += nom_c[k];
            mean_vec[k] += mean_c[k];
            wc_half[k] += wc_c[k];
            let v_k = sig_c[k] * sig_c[k];
            var_axis[k] += v_k;
            c_var += v_k;
        }
        let dir_mag = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
        let wc_mag = dir_mag * half;
        total_wc_mag += wc_mag;
        raw_rows.push(Raw3D {
            name: c.name.clone(),
            nom: nom_c,
            mean: mean_c,
            wc: wc_c,
            sig: sig_c,
            var: c_var,
            wc_mag,
            dir_mag,
        });
        prepared.push(PreparedContributor3D {
            dir,
            mid,
            half,
            sigma,
            dist: c.distribution,
        });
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
    let modified_rss_3sigma = [
        (spec.modified_rss_factor * rss_3sigma[0]).min(wc_half[0]),
        (spec.modified_rss_factor * rss_3sigma[1]).min(wc_half[1]),
        (spec.modified_rss_factor * rss_3sigma[2]).min(wc_half[2]),
    ];
    let nominal_magnitude = (nominal_vec[0] * nominal_vec[0]
        + nominal_vec[1] * nominal_vec[1]
        + nominal_vec[2] * nominal_vec[2])
        .sqrt();
    let wc_radial_bound =
        (wc_half[0] * wc_half[0] + wc_half[1] * wc_half[1] + wc_half[2] * wc_half[2]).sqrt();
    let wc_pass = spec
        .spec_max
        .is_none_or(|max_r| wc_radial_bound <= max_r + 1e-12);
    let total_var_3d = var_axis[0] + var_axis[1] + var_axis[2];
    let rss_radial_3sigma = 3.0 * total_var_3d.sqrt();
    let modified_rss_radial_3sigma =
        (spec.modified_rss_factor * rss_radial_3sigma).min(wc_radial_bound);

    let mut breakdown = Vec::with_capacity(raw_rows.len());
    let mut rank_inputs = Vec::with_capacity(raw_rows.len());
    for row in raw_rows {
        let variance_pct = if total_var_3d > 1e-18 {
            (row.var / total_var_3d) * 100.0
        } else {
            0.0
        };
        let wc_pct = if total_wc_mag > 1e-18 {
            (row.wc_mag / total_wc_mag) * 100.0
        } else {
            0.0
        };
        rank_inputs.push((
            row.name.clone(),
            variance_pct,
            wc_pct,
            row.var.sqrt(),
            row.dir_mag,
        ));
        breakdown.push(Contributor3DBreakdown {
            name: row.name,
            nominal_vec: row.nom,
            mean_vec: row.mean,
            wc_half_vec: row.wc,
            sigma_vec: row.sig,
            total_variance: row.var,
            variance_pct,
            wc_pct,
        });
    }
    let sensitivity_ranking = build_sensitivity_ranking(rank_inputs);

    let n = spec.monte_carlo_samples;
    let mut rng = FastRng::new(spec.prng, spec.seed);
    let mut sum_vec = [0.0; 3];
    let mut radial_errs = Vec::with_capacity(n);
    let mut r_sum = 0.0;
    let mut r_sq_sum = 0.0;
    let mut in_spec = 0usize;

    for _ in 0..n {
        let mut v = [0.0; 3];
        for pc in &prepared {
            let val = sample_prepared(pc.mid, pc.half, pc.sigma, pc.dist, &mut rng);
            v[0] += pc.dir[0] * val;
            v[1] += pc.dir[1] * val;
            v[2] += pc.dir[2] * val;
        }
        sum_vec[0] += v[0];
        sum_vec[1] += v[1];
        sum_vec[2] += v[2];
        let dx = v[0] - nominal_vec[0];
        let dy = v[1] - nominal_vec[1];
        let dz = v[2] - nominal_vec[2];
        let r_err = (dx * dx + dy * dy + dz * dz).sqrt();
        r_sum += r_err;
        r_sq_sum += r_err * r_err;
        if spec.spec_max.is_none_or(|max_r| r_err <= max_r) {
            in_spec += 1;
        }
        radial_errs.push(r_err);
    }

    let nf = n as f64;
    let mc_mean_vec = [sum_vec[0] / nf, sum_vec[1] / nf, sum_vec[2] / nf];
    let mc_mean_radial_error = r_sum / nf;
    let r_var_num = (r_sq_sum - nf * mc_mean_radial_error * mc_mean_radial_error).max(0.0);
    let mc_radial_std_dev = (r_var_num / ((n - 1).max(1) as f64)).sqrt();
    radial_errs.sort_unstable_by(|a, b| a.total_cmp(b));
    let mc_max_radial_error = radial_errs.last().copied().unwrap_or(0.0);
    let mc_p99_radial_error = quantile_sorted(&radial_errs, 0.99);
    let mc_in_spec_pct = 100.0 * (in_spec as f64) / nf;
    let mc_dpmo = 1_000_000.0 * ((n - in_spec) as f64) / nf;
    let radial_cpk = spec.spec_max.and_then(|max_r| {
        if mc_radial_std_dev > 1e-15 {
            Some((max_r - mc_mean_radial_error) / (3.0 * mc_radial_std_dev))
        } else {
            None
        }
    });

    Ok(ToleranceStack3DReport {
        name: spec.name.clone(),
        contributor_count: spec.contributors.len(),
        nominal_vec,
        mean_vec,
        wc_min,
        wc_max,
        rss_sigma,
        rss_3sigma,
        modified_rss_factor: spec.modified_rss_factor,
        modified_rss_3sigma,
        nominal_magnitude,
        wc_radial_bound,
        wc_pass,
        rss_radial_3sigma,
        modified_rss_radial_3sigma,
        prng: spec.prng,
        mc_samples: n,
        mc_seed: spec.seed,
        mc_mean_vec,
        mc_mean_radial_error,
        mc_radial_std_dev,
        mc_max_radial_error,
        mc_p99_radial_error,
        mc_in_spec_pct,
        mc_dpmo,
        radial_cpk,
        breakdown,
        sensitivity_ranking,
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

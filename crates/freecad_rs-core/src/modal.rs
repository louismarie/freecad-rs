use crate::error::{CadError, CadResult};
use crate::fea::{FeaAnalysisType, FeaModelSpec};
use crate::math::Vec3;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// Maximum degrees of freedom supported by the dense generalized Cholesky-Jacobi eigen-solver.
pub const MAX_MODAL_DOFS: usize = 320;
/// Maximum beam elements permitted in a discrete Euler-Bernoulli modal beam model.
pub const MAX_MODAL_BEAM_ELEMENTS: usize = 128;
/// Maximum Jacobi sweeps before reporting non-convergence.
const MAX_JACOBI_SWEEPS: usize = 250;

/// Dense square matrix stored in flat row-major order (`n * n`).
#[derive(Debug, Clone)]
struct FlatMat {
    n: usize,
    data: Vec<f64>,
}

impl FlatMat {
    fn zeros(n: usize) -> Self {
        Self {
            n,
            data: vec![0.0; n.saturating_mul(n)],
        }
    }

    fn identity(n: usize) -> Self {
        let mut m = Self::zeros(n);
        for i in 0..n {
            m.set(i, i, 1.0);
        }
        m
    }

    fn from_rows(rows: &[Vec<f64>], name: &str) -> CadResult<Self> {
        let n = rows.len();
        if n == 0 {
            return Err(CadError::InvalidParameter {
                name: name.to_string(),
                reason: "matrix must be non-empty".to_string(),
            });
        }
        if n > MAX_MODAL_DOFS {
            return Err(CadError::InvalidParameter {
                name: name.to_string(),
                reason: format!("dimension {n} exceeds MAX_MODAL_DOFS ({MAX_MODAL_DOFS})"),
            });
        }
        let mut data = Vec::with_capacity(n * n);
        for (r_idx, row) in rows.iter().enumerate() {
            if row.len() != n {
                return Err(CadError::InvalidParameter {
                    name: name.to_string(),
                    reason: format!("row {r_idx} has length {}, expected {n}", row.len()),
                });
            }
            for &v in row {
                if !v.is_finite() {
                    return Err(CadError::InvalidParameter {
                        name: name.to_string(),
                        reason: "matrix contains non-finite value".to_string(),
                    });
                }
                data.push(v);
            }
        }
        Ok(Self { n, data })
    }

    #[inline]
    fn get(&self, r: usize, c: usize) -> f64 {
        self.data.get(r * self.n + c).copied().unwrap_or(0.0)
    }

    #[inline]
    fn set(&mut self, r: usize, c: usize, val: f64) {
        if let Some(slot) = self.data.get_mut(r * self.n + c) {
            *slot = val;
        }
    }

    #[inline]
    fn add_assign(&mut self, r: usize, c: usize, delta: f64) {
        if let Some(slot) = self.data.get_mut(r * self.n + c) {
            *slot += delta;
        }
    }

    fn max_abs(&self) -> f64 {
        self.data
            .iter()
            .copied()
            .map(f64::abs)
            .fold(0.0_f64, f64::max)
    }

    fn frob_norm(&self) -> f64 {
        self.data.iter().map(|&v| v * v).sum::<f64>().sqrt()
    }

    fn verify_and_symmetrize(&mut self, name: &str) -> CadResult<()> {
        let scale = self.max_abs().max(1.0);
        let asym_tol = 1e-6 * scale;
        for i in 0..self.n {
            for j in (i + 1)..self.n {
                let a = self.get(i, j);
                let b = self.get(j, i);
                if (a - b).abs() > asym_tol {
                    return Err(CadError::InvalidParameter {
                        name: name.to_string(),
                        reason: format!("matrix is not symmetric at ({i},{j}): {a:.6e} vs {b:.6e}"),
                    });
                }
                let avg = 0.5 * (a + b);
                self.set(i, j, avg);
                self.set(j, i, avg);
            }
        }
        Ok(())
    }

    fn mul_vec(&self, v: &[f64]) -> Vec<f64> {
        let mut out = vec![0.0; self.n];
        for (i, slot) in out.iter_mut().enumerate() {
            let mut sum = 0.0;
            for (j, &vj) in v.iter().enumerate().take(self.n) {
                sum += self.get(i, j) * vj;
            }
            *slot = sum;
        }
        out
    }
}

/// Cholesky factorization `M = L * L^T` for symmetric positive-definite `M`.
fn cholesky_lower(m: &FlatMat) -> CadResult<FlatMat> {
    let n = m.n;
    let mut l = FlatMat::zeros(n);
    let scale = m.max_abs().max(1e-30);
    let piv_eps = 1e-15 * scale;

    for i in 0..n {
        for j in 0..=i {
            let mut sum = m.get(i, j);
            for k in 0..j {
                sum -= l.get(i, k) * l.get(j, k);
            }
            if i == j {
                if !sum.is_finite() || sum <= piv_eps {
                    return Err(CadError::InvalidParameter {
                        name: "mass_matrix".to_string(),
                        reason: format!(
                            "mass matrix is not strictly positive definite (pivot {sum:.3e} at DOF {i})"
                        ),
                    });
                }
                l.set(i, i, sum.sqrt());
            } else {
                let ljj = l.get(j, j);
                if ljj.abs() <= 1e-30 {
                    return Err(CadError::InvalidParameter {
                        name: "mass_matrix".to_string(),
                        reason: "singular mass matrix Cholesky factor".to_string(),
                    });
                }
                l.set(i, j, sum / ljj);
            }
        }
    }
    Ok(l)
}

/// Solve `L * x = b` where `L` is lower triangular.
fn forward_sub(l: &FlatMat, b: &[f64]) -> CadResult<Vec<f64>> {
    let n = l.n;
    let mut x = vec![0.0; n];
    for i in 0..n {
        let mut sum = b.get(i).copied().unwrap_or(0.0);
        for j in 0..i {
            sum -= l.get(i, j) * x.get(j).copied().unwrap_or(0.0);
        }
        let diag = l.get(i, i);
        if !diag.is_finite() || diag.abs() <= 1e-30 {
            return Err(CadError::InvalidParameter {
                name: "mass_matrix".to_string(),
                reason: "singular lower-triangular Cholesky factor".to_string(),
            });
        }
        let val = sum / diag;
        if !val.is_finite() {
            return Err(CadError::InvalidParameter {
                name: "mass_matrix".to_string(),
                reason: "non-finite value during forward substitution".to_string(),
            });
        }
        if let Some(slot) = x.get_mut(i) {
            *slot = val;
        }
    }
    Ok(x)
}

/// Solve `L^T * x = b` where `L` is lower triangular.
fn backward_sub_transpose(l: &FlatMat, b: &[f64]) -> CadResult<Vec<f64>> {
    let n = l.n;
    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        let mut sum = b.get(i).copied().unwrap_or(0.0);
        for j in (i + 1)..n {
            sum -= l.get(j, i) * x.get(j).copied().unwrap_or(0.0);
        }
        let diag = l.get(i, i);
        if !diag.is_finite() || diag.abs() <= 1e-30 {
            return Err(CadError::InvalidParameter {
                name: "mass_matrix".to_string(),
                reason: "singular upper-triangular Cholesky factor".to_string(),
            });
        }
        let val = sum / diag;
        if !val.is_finite() {
            return Err(CadError::InvalidParameter {
                name: "mass_matrix".to_string(),
                reason: "non-finite value during backward substitution".to_string(),
            });
        }
        if let Some(slot) = x.get_mut(i) {
            *slot = val;
        }
    }
    Ok(x)
}

/// Classical cyclic Symmetric Jacobi eigensolver on symmetric `n x n` matrix `A`.
/// Returns `(eigenvalues, eigenvectors_columns, sweeps_used)`.
fn symmetric_jacobi_eigen(a_in: &FlatMat) -> CadResult<(Vec<f64>, Vec<Vec<f64>>, usize)> {
    let n = a_in.n;
    let mut a = a_in.clone();
    let mut v = FlatMat::identity(n);

    if n == 1 {
        return Ok((vec![a.get(0, 0)], vec![vec![1.0]], 0));
    }

    let mut sweeps_used = 0usize;
    for sweep in 0..MAX_JACOBI_SWEEPS {
        sweeps_used = sweep + 1;
        let mut max_diag = 0.0_f64;
        for i in 0..n {
            max_diag = max_diag.max(a.get(i, i).abs());
        }
        let abs_floor = 1e-28 * max_diag.max(1.0);
        let mut converged = true;
        for p in 0..(n - 1) {
            let app = a.get(p, p).abs();
            for q in (p + 1)..n {
                let aqq = a.get(q, q).abs();
                let rel_scale = (app * aqq).sqrt().max(1e-15 * max_diag.max(1.0));
                if a.get(p, q).abs() > 1e-14 * rel_scale + abs_floor {
                    converged = false;
                    break;
                }
            }
            if !converged {
                break;
            }
        }
        if converged {
            break;
        }

        for p in 0..(n - 1) {
            for q in (p + 1)..n {
                let apq = a.get(p, q);
                let app = a.get(p, p);
                let aqq = a.get(q, q);
                let rel_scale = (app.abs() * aqq.abs())
                    .sqrt()
                    .max(1e-16 * max_diag.max(1.0));
                if apq.abs() <= 1e-15 * rel_scale + abs_floor {
                    continue;
                }
                let tau = (aqq - app) / (2.0 * apq);
                let t = if tau >= 0.0 {
                    1.0 / (tau + (1.0 + tau * tau).sqrt())
                } else {
                    -1.0 / (-tau + (1.0 + tau * tau).sqrt())
                };
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = t * c;
                let rho = s / (1.0 + c);

                let h = t * apq;
                a.set(p, p, app - h);
                a.set(q, q, aqq + h);
                a.set(p, q, 0.0);
                a.set(q, p, 0.0);

                for r in 0..n {
                    if r == p || r == q {
                        continue;
                    }
                    let arp = a.get(r, p);
                    let arq = a.get(r, q);
                    let new_rp = arp - s * (arq + rho * arp);
                    let new_rq = arq + s * (arp - rho * arq);
                    a.set(r, p, new_rp);
                    a.set(p, r, new_rp);
                    a.set(r, q, new_rq);
                    a.set(q, r, new_rq);
                }

                for r in 0..n {
                    let vrp = v.get(r, p);
                    let vrq = v.get(r, q);
                    v.set(r, p, vrp - s * (vrq + rho * vrp));
                    v.set(r, q, vrq + s * (vrp - rho * vrq));
                }
            }
        }
    }

    let mut evals = Vec::with_capacity(n);
    let mut evecs = Vec::with_capacity(n);
    for col in 0..n {
        let lam = a.get(col, col);
        if !lam.is_finite() {
            return Err(CadError::InvalidParameter {
                name: "stiffness_matrix".to_string(),
                reason: "Jacobi solver produced non-finite eigenvalue".to_string(),
            });
        }
        evals.push(lam);
        let mut vec_col = Vec::with_capacity(n);
        for row in 0..n {
            vec_col.push(v.get(row, col));
        }
        evecs.push(vec_col);
    }
    Ok((evals, evecs, sweeps_used))
}

fn vec_dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b.iter()).map(|(x, y)| x * y).sum()
}

fn vec_norm2(a: &[f64]) -> f64 {
    vec_dot(a, a).sqrt()
}

/// Deterministic sign canonicalization: make the largest-magnitude component positive.
fn canonicalize_mode_sign(phi: &mut [f64]) {
    let mut best_idx = 0usize;
    let mut best_abs = -1.0_f64;
    for (i, &v) in phi.iter().enumerate() {
        let av = v.abs();
        if av > best_abs + 1e-12 {
            best_abs = av;
            best_idx = i;
        }
    }
    if let Some(&pivot) = phi.get(best_idx) {
        if pivot < 0.0 {
            for v in phi.iter_mut() {
                *v = -*v;
            }
        }
    }
}

/// One extracted structural vibration mode.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ModalMode {
    /// 1-based mode index sorted in ascending frequency order.
    pub mode_number: usize,
    /// Generalized eigenvalue `lambda = omega^2` `(rad/s)^2`.
    pub eigenvalue: f64,
    /// Circular natural frequency `omega = sqrt(lambda)` `(rad/s)`.
    pub omega_rad_s: f64,
    /// Natural frequency `f = omega / (2*pi)` `(Hz)`.
    pub frequency_hz: f64,
    /// Natural period `T = 1 / f` `(s)`, `None` for zero-frequency rigid-body modes.
    pub period_s: Option<f64>,
    /// True if mode is a near-zero-frequency rigid-body mode.
    pub is_rigid_body: bool,
    /// Mass-normalized eigenvector `phi` satisfying `phi^T * M * phi = 1` over active DOFs.
    pub mode_shape: Vec<f64>,
    /// Unit-peak normalized mode shape (`max(|phi_i|) == 1.0`) for visualization.
    pub unit_peak_shape: Vec<f64>,
    /// Generalized Rayleigh quotient residual `||K*phi - lambda*M*phi|| / (||K*phi|| + |lambda|*||M*phi|| + 1)`.
    pub eigen_residual: f64,
    /// Optional modal participation factor along unit excitation direction (when applicable).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub effective_modal_mass: Option<f64>,
}

/// Complete modal analysis report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ModalSolutionReport {
    pub name: String,
    pub total_dofs: usize,
    pub active_dofs: usize,
    pub jacobi_sweeps: usize,
    pub modes: Vec<ModalMode>,
    /// Max relative eigenvalue residual across all returned modes.
    pub max_eigen_residual: f64,
    /// Max `|phi_i^T * M * phi_j - delta_ij|` over all returned modes.
    pub max_mass_orthogonality_error: f64,
    /// Max `|phi_i^T * K * phi_j| / (sqrt(lam_i*lam_j) + 1)` for `i != j`.
    pub max_stiffness_orthogonality_error: f64,
    /// Optional analytical reference natural frequencies (Hz) when known (e.g. Euler-Bernoulli beams).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub analytical_frequencies_hz: Vec<f64>,
    /// Optional max relative frequency error against analytical closed-form solution (first 3 flexible modes).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_analytical_rel_error: Option<f64>,
}

/// Core generalized symmetric eigenvalue solver: `K * phi = omega^2 * M * phi`.
///
/// Uses exact Cholesky reduction `M = L * L^T`, transforms to `A = L^-1 * K * L^-T`,
/// solves `A * y = lambda * y` via cyclic Symmetric Jacobi, and back-transforms
/// `phi = L^-T * y` so eigenvectors satisfy exact mass orthonormality `Phi^T * M * Phi = I`.
pub fn solve_modal_matrices(
    name: &str,
    k_rows: &[Vec<f64>],
    m_rows: &[Vec<f64>],
    max_modes: Option<usize>,
    excitation_influence: Option<&[f64]>,
) -> CadResult<ModalSolutionReport> {
    let mut k = FlatMat::from_rows(k_rows, "stiffness_matrix")?;
    let mut m = FlatMat::from_rows(m_rows, "mass_matrix")?;
    if k.n != m.n {
        return Err(CadError::InvalidParameter {
            name: "mass_matrix".to_string(),
            reason: format!(
                "dimension mismatch: stiffness is {}x{} but mass is {}x{}",
                k.n, k.n, m.n, m.n
            ),
        });
    }
    let n = k.n;
    k.verify_and_symmetrize("stiffness_matrix")?;
    m.verify_and_symmetrize("mass_matrix")?;

    // 1. Cholesky M = L * L^T
    let l = cholesky_lower(&m)?;

    // 2. Transform A = L^-1 * K * L^-T
    // First compute Z = L^-1 * K column-by-column
    let mut z = FlatMat::zeros(n);
    for col in 0..n {
        let mut k_col = Vec::with_capacity(n);
        for row in 0..n {
            k_col.push(k.get(row, col));
        }
        let z_col = forward_sub(&l, &k_col)?;
        for (row, &val) in z_col.iter().enumerate() {
            z.set(row, col, val);
        }
    }
    // Next compute A = Z * L^-T via L * A^T = Z^T (column col of Z^T is row col of Z)
    let mut a = FlatMat::zeros(n);
    for row_idx in 0..n {
        let mut z_row = Vec::with_capacity(n);
        for col in 0..n {
            z_row.push(z.get(row_idx, col));
        }
        let a_row = forward_sub(&l, &z_row)?;
        for (col, &val) in a_row.iter().enumerate() {
            a.set(row_idx, col, val);
        }
    }
    // Force exact symmetry on transformed matrix A
    for i in 0..n {
        for j in (i + 1)..n {
            let avg = 0.5 * (a.get(i, j) + a.get(j, i));
            a.set(i, j, avg);
            a.set(j, i, avg);
        }
    }

    // 3. Solve standard symmetric eigenproblem A * y = lambda * y
    let (evals, y_vecs, sweeps) = symmetric_jacobi_eigen(&a)?;

    // 4. Sort modes by ascending eigenvalue deterministically
    let mut order: Vec<usize> = (0..n).collect();
    order.sort_by(|&ia, &ib| {
        let ea = evals.get(ia).copied().unwrap_or(0.0);
        let eb = evals.get(ib).copied().unwrap_or(0.0);
        ea.total_cmp(&eb).then_with(|| ia.cmp(&ib))
    });

    let max_eval = evals
        .iter()
        .copied()
        .map(f64::abs)
        .fold(0.0_f64, f64::max)
        .max(1.0);
    let k_scale = k.max_abs().max(1.0);
    let k_frob = k.frob_norm();
    let m_frob = m.frob_norm();
    let rigid_eval_tol = 1e-8 * max_eval;
    let neg_tol = -1e-6 * max_eval;

    let keep_count = max_modes.unwrap_or(n).clamp(1, n);
    let mut modes = Vec::with_capacity(keep_count);
    let mut max_eigen_residual = 0.0_f64;

    for (rank, &orig_idx) in order.iter().take(keep_count).enumerate() {
        let raw_lam = evals.get(orig_idx).copied().unwrap_or(0.0);
        if raw_lam < neg_tol {
            return Err(CadError::InvalidParameter {
                name: "stiffness_matrix".to_string(),
                reason: format!(
                    "stiffness matrix is indefinite (negative eigenvalue {raw_lam:.6e})"
                ),
            });
        }
        let y = y_vecs
            .get(orig_idx)
            .cloned()
            .unwrap_or_else(|| vec![0.0; n]);
        let mut phi = backward_sub_transpose(&l, &y)?;

        // Normalize precisely against M to eliminate tiny Cholesky drift
        let m_phi = m.mul_vec(&phi);
        let modal_m = vec_dot(&phi, &m_phi);
        if !modal_m.is_finite() || modal_m <= 1e-30 {
            return Err(CadError::InvalidParameter {
                name: "mass_matrix".to_string(),
                reason: "zero modal mass during eigenvector normalization".to_string(),
            });
        }
        let inv_sqrt_m = 1.0 / modal_m.sqrt();
        for v in &mut phi {
            *v *= inv_sqrt_m;
        }
        canonicalize_mode_sign(&mut phi);

        // Distinguish true rigid-body modes (K*phi ≈ 0) from low-frequency flexible modes
        // on stiff multi-element meshes where lambda_1 / lambda_max can be < 1e-8.
        let k_phi = k.mul_vec(&phi);
        let phi_norm = vec_norm2(&phi).max(1e-30);
        let k_phi_rel = vec_norm2(&k_phi) / (k_scale * phi_norm);
        let is_rigid = raw_lam <= 0.0 || (raw_lam < rigid_eval_tol && k_phi_rel < 1e-9);
        let lam = if is_rigid { 0.0 } else { raw_lam };

        // Unit-peak normalized shape
        let peak = phi.iter().copied().map(f64::abs).fold(0.0_f64, f64::max);
        let unit_peak_shape: Vec<f64> = if peak > 1e-30 {
            phi.iter().map(|&v| v / peak).collect()
        } else {
            vec![0.0; n]
        };

        // Backward-stable generalized eigenpair residual (Golub-Van Loan / LAPACK):
        // ||K*phi - lam*M*phi||_2 / (||K||_F*||phi||_2 + |lam|*||M||_F*||phi||_2 + 1)
        let m_phi_norm = m.mul_vec(&phi);
        let mut diff_sq = 0.0;
        for i in 0..n {
            let d = k_phi.get(i).copied().unwrap_or(0.0)
                - lam * m_phi_norm.get(i).copied().unwrap_or(0.0);
            diff_sq += d * d;
        }
        let denom = k_frob * phi_norm + lam.abs() * m_frob * phi_norm + 1.0;
        let eigen_residual = diff_sq.sqrt() / denom;
        max_eigen_residual = max_eigen_residual.max(eigen_residual);

        let omega = lam.sqrt();
        let freq_hz = omega / (2.0 * PI);
        let period_s = if freq_hz > 1e-12 {
            Some(1.0 / freq_hz)
        } else {
            None
        };

        let effective_modal_mass = excitation_influence.and_then(|r| {
            if r.len() == n {
                let gamma = vec_dot(&phi, &m.mul_vec(r));
                Some(gamma * gamma)
            } else {
                None
            }
        });

        modes.push(ModalMode {
            mode_number: rank + 1,
            eigenvalue: lam,
            omega_rad_s: omega,
            frequency_hz: freq_hz,
            period_s,
            is_rigid_body: is_rigid,
            mode_shape: phi,
            unit_peak_shape,
            eigen_residual,
            effective_modal_mass,
        });
    }

    // 5. Verify M-orthogonality and K-orthogonality across all returned modes
    let mut max_m_orth_err = 0.0_f64;
    let mut max_k_orth_err = 0.0_f64;
    let m_phis: Vec<Vec<f64>> = modes.iter().map(|md| m.mul_vec(&md.mode_shape)).collect();
    let k_phis: Vec<Vec<f64>> = modes.iter().map(|md| k.mul_vec(&md.mode_shape)).collect();

    for (i, mi) in modes.iter().enumerate() {
        for (j, mj) in modes.iter().enumerate() {
            let mij = m_phis
                .get(j)
                .map(|v| vec_dot(&mi.mode_shape, v))
                .unwrap_or(0.0);
            let target = if i == j { 1.0 } else { 0.0 };
            max_m_orth_err = max_m_orth_err.max((mij - target).abs());

            if i != j {
                let kij = k_phis
                    .get(j)
                    .map(|v| vec_dot(&mi.mode_shape, v))
                    .unwrap_or(0.0);
                let scale = (mi.eigenvalue * mj.eigenvalue).max(0.0).sqrt() + 1.0;
                max_k_orth_err = max_k_orth_err.max(kij.abs() / scale);
            }
        }
    }

    Ok(ModalSolutionReport {
        name: name.to_string(),
        total_dofs: n,
        active_dofs: n,
        jacobi_sweeps: sweeps,
        modes,
        max_eigen_residual,
        max_mass_orthogonality_error: max_m_orth_err,
        max_stiffness_orthogonality_error: max_k_orth_err,
        analytical_frequencies_hz: Vec::new(),
        max_analytical_rel_error: None,
    })
}

/// Spring connector in a multi-DOF spring-mass vibration system.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SpringConnection {
    /// First DOF index (`0..masses.len()`).
    pub dof_a: usize,
    /// Optional second DOF index (`None` connects `dof_a` to rigid ground).
    #[serde(default)]
    pub dof_b: Option<usize>,
    /// Linear spring stiffness `k` (N/m).
    pub stiffness: f64,
}

/// Declarative multi-DOF spring-mass modal system specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SpringMassModalSpec {
    pub name: String,
    /// Point masses `m_i > 0` (kg) for each DOF `0..N`.
    pub masses: Vec<f64>,
    /// Linear springs connecting DOFs or connecting DOFs to ground.
    pub springs: Vec<SpringConnection>,
    /// Optional cap on number of lowest modes to return.
    #[serde(default)]
    pub max_modes: Option<usize>,
}

/// Solve natural frequencies and mass-orthonormal mode shapes for a multi-DOF spring-mass system.
pub fn solve_spring_mass_modal(spec: &SpringMassModalSpec) -> CadResult<ModalSolutionReport> {
    let n = spec.masses.len();
    if n == 0 {
        return Err(CadError::InvalidParameter {
            name: "masses".to_string(),
            reason: "must contain at least 1 DOF".to_string(),
        });
    }
    if n > MAX_MODAL_DOFS {
        return Err(CadError::InvalidParameter {
            name: "masses".to_string(),
            reason: format!("DOF count {n} exceeds MAX_MODAL_DOFS ({MAX_MODAL_DOFS})"),
        });
    }

    let mut m = vec![vec![0.0; n]; n];
    for (i, &mass) in spec.masses.iter().enumerate() {
        if !mass.is_finite() || mass <= 0.0 {
            return Err(CadError::InvalidParameter {
                name: format!("masses[{i}]"),
                reason: "mass must be finite and > 0".to_string(),
            });
        }
        if let Some(row) = m.get_mut(i) {
            if let Some(cell) = row.get_mut(i) {
                *cell = mass;
            }
        }
    }

    let mut k = vec![vec![0.0; n]; n];
    for (idx, sp) in spec.springs.iter().enumerate() {
        if !sp.stiffness.is_finite() || sp.stiffness < 0.0 {
            return Err(CadError::InvalidParameter {
                name: format!("springs[{idx}].stiffness"),
                reason: "stiffness must be finite and >= 0".to_string(),
            });
        }
        if sp.dof_a >= n {
            return Err(CadError::InvalidParameter {
                name: format!("springs[{idx}].dof_a"),
                reason: format!("index {} out of bounds for {n} DOFs", sp.dof_a),
            });
        }
        match sp.dof_b {
            None => {
                if let Some(row) = k.get_mut(sp.dof_a) {
                    if let Some(cell) = row.get_mut(sp.dof_a) {
                        *cell += sp.stiffness;
                    }
                }
            }
            Some(b) => {
                if b >= n {
                    return Err(CadError::InvalidParameter {
                        name: format!("springs[{idx}].dof_b"),
                        reason: format!("index {b} out of bounds for {n} DOFs"),
                    });
                }
                if b == sp.dof_a {
                    return Err(CadError::InvalidParameter {
                        name: format!("springs[{idx}]"),
                        reason: "self-loop spring between identical DOFs is invalid".to_string(),
                    });
                }
                if let Some(row) = k.get_mut(sp.dof_a) {
                    if let Some(cell) = row.get_mut(sp.dof_a) {
                        *cell += sp.stiffness;
                    }
                    if let Some(cell) = row.get_mut(b) {
                        *cell -= sp.stiffness;
                    }
                }
                if let Some(row) = k.get_mut(b) {
                    if let Some(cell) = row.get_mut(b) {
                        *cell += sp.stiffness;
                    }
                    if let Some(cell) = row.get_mut(sp.dof_a) {
                        *cell -= sp.stiffness;
                    }
                }
            }
        }
    }

    let influence = vec![1.0; n];
    solve_modal_matrices(&spec.name, &k, &m, spec.max_modes, Some(&influence))
}

/// Boundary condition type for a 1D Euler-Bernoulli continuous beam modal analysis.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum BeamModalBoundary {
    /// Fixed at `x = 0`, free at `x = L` (`beta_1 = 1.87510407`).
    Cantilever,
    /// Pinned at `x = 0` and `x = L` (`beta_n = n * pi`).
    SimplySupported,
    /// Clamped at `x = 0` and `x = L` (`beta_1 = 4.73004074`).
    FixedFixed,
    /// Clamped at `x = 0`, pinned at `x = L` (`beta_1 = 3.92660231`).
    FixedPinned,
    /// Free at both ends (2 zero-frequency rigid-body modes + flexible bending modes).
    FreeFree,
}

/// Mass matrix discretization choice for Euler-Bernoulli beam elements.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum BeamMassFormulation {
    /// Exact Hermitian cubic consistent element mass matrix (4th-order frequency accuracy).
    #[default]
    Consistent,
    /// Diagonal lumped element mass matrix (`m/2` translational + `m*L^2/420` rotational inertia).
    Lumped,
}

/// Optional point mass attached to a beam at normalized position `x / L in [0, 1]`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BeamLumpedMass {
    /// Position along beam `x` (m), snapped to nearest mesh node.
    pub position_m: f64,
    /// Added translational mass (kg).
    pub mass_kg: f64,
    /// Optional added rotary inertia (kg*m^2).
    #[serde(default)]
    pub rotary_inertia_kg_m2: f64,
}

fn default_beam_elements() -> usize {
    16
}

/// Declarative Euler-Bernoulli beam modal analysis specification (SI units: m, Pa, m^4, kg/m^3, m^2).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BeamModalSpec {
    pub name: String,
    pub boundary: BeamModalBoundary,
    /// Beam span length `L` (m).
    pub length_m: f64,
    /// Young's modulus `E` (Pa).
    pub youngs_modulus_pa: f64,
    /// Second moment of area `I` (m^4).
    pub moment_of_inertia_m4: f64,
    /// Material density `rho` (kg/m^3).
    pub density_kg_m3: f64,
    /// Cross-sectional area `A` (m^2).
    pub area_m2: f64,
    /// Number of equal-length Euler-Bernoulli beam finite elements (default 16).
    #[serde(default = "default_beam_elements")]
    pub num_elements: usize,
    #[serde(default)]
    pub mass_formulation: BeamMassFormulation,
    #[serde(default)]
    pub lumped_masses: Vec<BeamLumpedMass>,
    #[serde(default)]
    pub max_modes: Option<usize>,
}

/// Exact closed-form analytical natural frequencies `f_n (Hz)` for a uniform Euler-Bernoulli beam:
/// `f_n = (beta_n^2 / (2 * pi * L^2)) * sqrt(E * I / (rho * A))`.
pub fn analytical_beam_natural_frequencies(
    boundary: BeamModalBoundary,
    length_m: f64,
    youngs_modulus_pa: f64,
    moment_of_inertia_m4: f64,
    density_kg_m3: f64,
    area_m2: f64,
    n_modes: usize,
) -> CadResult<Vec<f64>> {
    validate_beam_physical_params(
        length_m,
        youngs_modulus_pa,
        moment_of_inertia_m4,
        density_kg_m3,
        area_m2,
    )?;
    let factor = ((youngs_modulus_pa * moment_of_inertia_m4) / (density_kg_m3 * area_m2)).sqrt()
        / (2.0 * PI * length_m * length_m);
    let mut freqs = Vec::with_capacity(n_modes);

    for k in 1..=n_modes {
        let beta = match boundary {
            BeamModalBoundary::Cantilever => match k {
                1 => 1.875_104_068_711_961_1,
                2 => 4.694_091_132_974_174,
                3 => 7.854_757_438_237_613,
                4 => 10.995_540_734_875_467,
                5 => 14.137_168_391_046_47,
                _ => ((k as f64) - 0.5) * PI,
            },
            BeamModalBoundary::SimplySupported => (k as f64) * PI,
            BeamModalBoundary::FixedFixed | BeamModalBoundary::FreeFree => match k {
                1 => 4.730_040_744_862_704,
                2 => 7.853_204_624_095_838,
                3 => 10.995_607_838_001_671,
                4 => 14.137_165_491_257_464,
                5 => 17.278_759_657_399_48,
                _ => ((k as f64) + 0.5) * PI,
            },
            BeamModalBoundary::FixedPinned => match k {
                1 => 3.926_602_312_047_919,
                2 => 7.068_582_745_628_732,
                3 => 10.210_176_122_813_03,
                4 => 13.351_768_777_754_094,
                5 => 16.493_361_431_346_41,
                _ => ((k as f64) + 0.25) * PI,
            },
        };
        freqs.push(beta * beta * factor);
    }
    Ok(freqs)
}

fn validate_beam_physical_params(
    length_m: f64,
    youngs_modulus_pa: f64,
    moment_of_inertia_m4: f64,
    density_kg_m3: f64,
    area_m2: f64,
) -> CadResult<()> {
    for (name, val) in [
        ("length_m", length_m),
        ("youngs_modulus_pa", youngs_modulus_pa),
        ("moment_of_inertia_m4", moment_of_inertia_m4),
        ("density_kg_m3", density_kg_m3),
        ("area_m2", area_m2),
    ] {
        if !val.is_finite() || val <= 0.0 {
            return Err(CadError::InvalidParameter {
                name: name.to_string(),
                reason: "must be finite and > 0".to_string(),
            });
        }
    }
    Ok(())
}

/// Assemble and solve natural frequencies and mode shapes of a discretized Euler-Bernoulli beam.
pub fn solve_beam_modal(spec: &BeamModalSpec) -> CadResult<ModalSolutionReport> {
    validate_beam_physical_params(
        spec.length_m,
        spec.youngs_modulus_pa,
        spec.moment_of_inertia_m4,
        spec.density_kg_m3,
        spec.area_m2,
    )?;
    if spec.num_elements == 0 || spec.num_elements > MAX_MODAL_BEAM_ELEMENTS {
        return Err(CadError::InvalidParameter {
            name: "num_elements".to_string(),
            reason: format!("must be in 1..={MAX_MODAL_BEAM_ELEMENTS}"),
        });
    }

    let ne = spec.num_elements;
    let n_nodes = ne + 1;
    let total_dofs = 2 * n_nodes;
    let le = spec.length_m / (ne as f64);
    let ei = spec.youngs_modulus_pa * spec.moment_of_inertia_m4;
    let rho_a = spec.density_kg_m3 * spec.area_m2;

    let mut k_full = FlatMat::zeros(total_dofs);
    let mut m_full = FlatMat::zeros(total_dofs);

    // Local 4x4 Euler-Bernoulli stiffness matrix
    let k_fac = ei / (le * le * le);
    let ke = [
        [12.0, 6.0 * le, -12.0, 6.0 * le],
        [6.0 * le, 4.0 * le * le, -6.0 * le, 2.0 * le * le],
        [-12.0, -6.0 * le, 12.0, -6.0 * le],
        [6.0 * le, 2.0 * le * le, -6.0 * le, 4.0 * le * le],
    ];

    // Local 4x4 consistent or lumped mass matrix
    let me = match spec.mass_formulation {
        BeamMassFormulation::Consistent => {
            let mf = rho_a * le / 420.0;
            [
                [156.0 * mf, 22.0 * le * mf, 54.0 * mf, -13.0 * le * mf],
                [
                    22.0 * le * mf,
                    4.0 * le * le * mf,
                    13.0 * le * mf,
                    -3.0 * le * le * mf,
                ],
                [54.0 * mf, 13.0 * le * mf, 156.0 * mf, -22.0 * le * mf],
                [
                    -13.0 * le * mf,
                    -3.0 * le * le * mf,
                    -22.0 * le * mf,
                    4.0 * le * le * mf,
                ],
            ]
        }
        BeamMassFormulation::Lumped => {
            let mt = 0.5 * rho_a * le;
            let mr = rho_a * le * le * le / 420.0;
            [
                [mt, 0.0, 0.0, 0.0],
                [0.0, mr, 0.0, 0.0],
                [0.0, 0.0, mt, 0.0],
                [0.0, 0.0, 0.0, mr],
            ]
        }
    };

    for e_idx in 0..ne {
        let base = 2 * e_idx;
        for a in 0..4 {
            for b in 0..4 {
                k_full.add_assign(base + a, base + b, k_fac * ke[a][b]);
                m_full.add_assign(base + a, base + b, me[a][b]);
            }
        }
    }

    // Add optional point lumped masses
    for (idx, lm) in spec.lumped_masses.iter().enumerate() {
        if !lm.position_m.is_finite()
            || lm.position_m < -1e-9
            || lm.position_m > spec.length_m + 1e-9
        {
            return Err(CadError::InvalidParameter {
                name: format!("lumped_masses[{idx}].position_m"),
                reason: "must lie within [0, length_m]".to_string(),
            });
        }
        if !lm.mass_kg.is_finite() || lm.mass_kg < 0.0 {
            return Err(CadError::InvalidParameter {
                name: format!("lumped_masses[{idx}].mass_kg"),
                reason: "must be finite and >= 0".to_string(),
            });
        }
        if !lm.rotary_inertia_kg_m2.is_finite() || lm.rotary_inertia_kg_m2 < 0.0 {
            return Err(CadError::InvalidParameter {
                name: format!("lumped_masses[{idx}].rotary_inertia_kg_m2"),
                reason: "must be finite and >= 0".to_string(),
            });
        }
        let node = ((lm.position_m / le).round() as usize).min(ne);
        m_full.add_assign(2 * node, 2 * node, lm.mass_kg);
        m_full.add_assign(2 * node + 1, 2 * node + 1, lm.rotary_inertia_kg_m2);
    }

    // Constrained DOFs by boundary condition
    let mut fixed = vec![false; total_dofs];
    match spec.boundary {
        BeamModalBoundary::Cantilever => {
            if let Some(s) = fixed.get_mut(0) {
                *s = true; // w(0) = 0
            }
            if let Some(s) = fixed.get_mut(1) {
                *s = true; // theta(0) = 0
            }
        }
        BeamModalBoundary::SimplySupported => {
            if let Some(s) = fixed.get_mut(0) {
                *s = true; // w(0) = 0
            }
            if let Some(s) = fixed.get_mut(2 * ne) {
                *s = true; // w(L) = 0
            }
        }
        BeamModalBoundary::FixedFixed => {
            for idx in [0, 1, 2 * ne, 2 * ne + 1] {
                if let Some(s) = fixed.get_mut(idx) {
                    *s = true;
                }
            }
        }
        BeamModalBoundary::FixedPinned => {
            for idx in [0, 1, 2 * ne] {
                if let Some(s) = fixed.get_mut(idx) {
                    *s = true;
                }
            }
        }
        BeamModalBoundary::FreeFree => {}
    }

    let free_dofs: Vec<usize> = (0..total_dofs)
        .filter(|&d| !fixed.get(d).copied().unwrap_or(false))
        .collect();
    if free_dofs.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "num_elements".to_string(),
            reason: "no free DOFs remain after applying boundary conditions".to_string(),
        });
    }

    let nf = free_dofs.len();
    let mut k_red = vec![vec![0.0; nf]; nf];
    let mut m_red = vec![vec![0.0; nf]; nf];
    // Transverse base-excitation influence vector (1 on w DOFs, 0 on theta DOFs)
    let mut influence = vec![0.0; nf];

    for (ri, &di) in free_dofs.iter().enumerate() {
        if di % 2 == 0 {
            if let Some(slot) = influence.get_mut(ri) {
                *slot = 1.0;
            }
        }
        for (ci, &dj) in free_dofs.iter().enumerate() {
            if let Some(row) = k_red.get_mut(ri) {
                if let Some(cell) = row.get_mut(ci) {
                    *cell = k_full.get(di, dj);
                }
            }
            if let Some(row) = m_red.get_mut(ri) {
                if let Some(cell) = row.get_mut(ci) {
                    *cell = m_full.get(di, dj);
                }
            }
        }
    }

    let mut report =
        solve_modal_matrices(&spec.name, &k_red, &m_red, spec.max_modes, Some(&influence))?;
    report.total_dofs = total_dofs;
    report.active_dofs = nf;

    // Attach analytical comparison when beam is uniform (no point lumped masses)
    if spec.lumped_masses.is_empty() {
        let flexible_modes: Vec<f64> = report
            .modes
            .iter()
            .filter(|md| !md.is_rigid_body)
            .map(|md| md.frequency_hz)
            .collect();
        let cmp_n = flexible_modes.len().min(5);
        if cmp_n > 0 {
            let anal = analytical_beam_natural_frequencies(
                spec.boundary,
                spec.length_m,
                spec.youngs_modulus_pa,
                spec.moment_of_inertia_m4,
                spec.density_kg_m3,
                spec.area_m2,
                cmp_n,
            )?;
            let check_n = cmp_n.min(3);
            let mut max_err = 0.0_f64;
            for i in 0..check_n {
                if let (Some(&f_num), Some(&f_ref)) = (flexible_modes.get(i), anal.get(i)) {
                    if f_ref > 1e-12 {
                        max_err = max_err.max((f_num - f_ref).abs() / f_ref);
                    }
                }
            }
            report.analytical_frequencies_hz = anal;
            report.max_analytical_rel_error = Some(max_err);
        }
    }

    Ok(report)
}

fn default_unit_scale() -> f64 {
    1.0
}

/// Optional lumped nodal mass for structural FEA modal analysis.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FeaNodalMass {
    pub node_id: String,
    /// Translational mass in kg applied to all active translational DOFs at this node.
    pub mass_kg: f64,
    /// Optional rotational mass inertia in kg*m^2 applied to rotational DOFs.
    #[serde(default)]
    pub rotary_inertia_kg_m2: f64,
}

/// Structural modal analysis derived directly from an `FeaModelSpec` (Truss2D, Truss3D, Frame2D, Frame3D).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FeaModalSpec {
    pub model: FeaModelSpec,
    /// Default material density `rho` in `kg/m^3` applied to all elements unless overridden.
    pub default_density_kg_m3: f64,
    /// Optional per-element density overrides (`element_id -> kg/m^3`).
    #[serde(default)]
    pub element_densities_kg_m3: BTreeMap<String, f64>,
    /// Scale factor converting model length coordinates to meters (`1.0` for m, `1e-3` for mm).
    #[serde(default = "default_unit_scale")]
    pub length_to_meters: f64,
    /// Scale factor converting model Young's modulus to Pascals (`1.0` for Pa, `1e6` for MPa).
    #[serde(default = "default_unit_scale")]
    pub stress_to_pascals: f64,
    /// Optional lumped point masses at FEA nodes.
    #[serde(default)]
    pub nodal_masses: Vec<FeaNodalMass>,
    #[serde(default)]
    pub max_modes: Option<usize>,
}

fn mat_mul_sq(a: &[Vec<f64>], b: &[Vec<f64>]) -> Vec<Vec<f64>> {
    let n = a.len();
    let mut out = vec![vec![0.0; n]; n];
    for i in 0..n {
        for k in 0..n {
            let aik = a.get(i).and_then(|r| r.get(k)).copied().unwrap_or(0.0);
            if aik == 0.0 {
                continue;
            }
            for j in 0..n {
                let bkj = b.get(k).and_then(|r| r.get(j)).copied().unwrap_or(0.0);
                if let Some(row) = out.get_mut(i) {
                    if let Some(cell) = row.get_mut(j) {
                        *cell += aik * bkj;
                    }
                }
            }
        }
    }
    out
}

fn mat_transpose_sq(a: &[Vec<f64>]) -> Vec<Vec<f64>> {
    let n = a.len();
    let mut out = vec![vec![0.0; n]; n];
    for (i, row) in a.iter().enumerate() {
        for (j, &val) in row.iter().enumerate() {
            if let Some(orow) = out.get_mut(j) {
                if let Some(cell) = orow.get_mut(i) {
                    *cell = val;
                }
            }
        }
    }
    out
}

/// Solve natural frequencies and mode shapes directly for a structural FEA model (`Truss2D`, `Truss3D`, `Frame2D`, `Frame3D`).
pub fn solve_fea_modal(spec: &FeaModalSpec) -> CadResult<ModalSolutionReport> {
    if !spec.default_density_kg_m3.is_finite() || spec.default_density_kg_m3 <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "default_density_kg_m3".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    if !spec.length_to_meters.is_finite() || spec.length_to_meters <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "length_to_meters".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    if !spec.stress_to_pascals.is_finite() || spec.stress_to_pascals <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "stress_to_pascals".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }

    let model = &spec.model;
    if model.nodes.is_empty() || model.elements.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "model".to_string(),
            reason: "FEA modal model requires at least one node and element".to_string(),
        });
    }

    let dpn = model.analysis_type.dofs_per_node();
    let total_dofs = model.nodes.len() * dpn;
    if total_dofs > MAX_MODAL_DOFS {
        return Err(CadError::InvalidParameter {
            name: "model".to_string(),
            reason: format!("total DOFs ({total_dofs}) exceed MAX_MODAL_DOFS ({MAX_MODAL_DOFS})"),
        });
    }

    let ls = spec.length_to_meters;
    let ss = spec.stress_to_pascals;
    let a_scale = ls * ls;
    let i_scale = ls * ls * ls * ls;

    let mut node_index: BTreeMap<&str, usize> = BTreeMap::new();
    let mut positions_m: Vec<Vec3> = Vec::with_capacity(model.nodes.len());
    for (idx, n) in model.nodes.iter().enumerate() {
        if !n.position.is_finite() {
            return Err(CadError::InvalidGeometry(format!(
                "node `{}` has non-finite position",
                n.id
            )));
        }
        if node_index.insert(n.id.as_str(), idx).is_some() {
            return Err(CadError::InvalidParameter {
                name: "nodes".to_string(),
                reason: format!("duplicate node id `{}`", n.id),
            });
        }
        positions_m.push(n.position.scale(ls));
    }

    let mut k_full = FlatMat::zeros(total_dofs);
    let mut m_full = FlatMat::zeros(total_dofs);

    for el in &model.elements {
        let &i1 = node_index
            .get(el.start_node.as_str())
            .ok_or_else(|| CadError::NodeNotFound(el.start_node.clone()))?;
        let &i2 = node_index
            .get(el.end_node.as_str())
            .ok_or_else(|| CadError::NodeNotFound(el.end_node.clone()))?;
        let p1 = positions_m.get(i1).copied().unwrap_or(Vec3::ZERO);
        let p2 = positions_m.get(i2).copied().unwrap_or(Vec3::ZERO);

        let rho = spec
            .element_densities_kg_m3
            .get(&el.id)
            .copied()
            .unwrap_or(spec.default_density_kg_m3);
        if !rho.is_finite() || rho <= 0.0 {
            return Err(CadError::InvalidParameter {
                name: format!("density.{}", el.id),
                reason: "must be finite and > 0".to_string(),
            });
        }

        let dx = p2.0 - p1.0;
        let dy = p2.1 - p1.1;
        let dz = match model.analysis_type {
            FeaAnalysisType::Truss2D | FeaAnalysisType::Frame2D => 0.0,
            FeaAnalysisType::Truss3D | FeaAnalysisType::Frame3D => p2.2 - p1.2,
        };
        let len = (dx * dx + dy * dy + dz * dz).sqrt();
        if !len.is_finite() || len <= 1e-12 {
            return Err(CadError::InvalidGeometry(format!(
                "element `{}` has zero length",
                el.id
            )));
        }

        let e_pa = el.youngs_modulus * ss;
        let area_m2 = el.area * a_scale;
        if !e_pa.is_finite() || e_pa <= 0.0 || !area_m2.is_finite() || area_m2 <= 0.0 {
            return Err(CadError::InvalidParameter {
                name: format!("element.{}", el.id),
                reason: "E and A must be positive and finite".to_string(),
            });
        }

        let (k_local, m_local, t_mat) = match model.analysis_type {
            FeaAnalysisType::Truss2D => {
                let c = dx / len;
                let s = dy / len;
                let ea_l = e_pa * area_m2 / len;
                let ma = rho * area_m2 * len / 6.0;
                let kl = vec![
                    vec![ea_l, 0.0, -ea_l, 0.0],
                    vec![0.0, 0.0, 0.0, 0.0],
                    vec![-ea_l, 0.0, ea_l, 0.0],
                    vec![0.0, 0.0, 0.0, 0.0],
                ];
                // Consistent 2D truss bar mass matrix (both axial and transverse inertia)
                let ml = vec![
                    vec![2.0 * ma, 0.0, ma, 0.0],
                    vec![0.0, 2.0 * ma, 0.0, ma],
                    vec![ma, 0.0, 2.0 * ma, 0.0],
                    vec![0.0, ma, 0.0, 2.0 * ma],
                ];
                let t = vec![
                    vec![c, s, 0.0, 0.0],
                    vec![-s, c, 0.0, 0.0],
                    vec![0.0, 0.0, c, s],
                    vec![0.0, 0.0, -s, c],
                ];
                (kl, ml, t)
            }
            FeaAnalysisType::Truss3D => {
                let ex = Vec3(dx / len, dy / len, dz / len);
                let ref_v = if ex.2.abs() < 0.999 {
                    Vec3(0.0, 0.0, 1.0)
                } else {
                    Vec3(0.0, 1.0, 0.0)
                };
                let ey = ref_v.cross(ex).normalized().unwrap_or(Vec3(0.0, 1.0, 0.0));
                let ez = ex.cross(ey).normalized().unwrap_or(Vec3(0.0, 0.0, 1.0));
                let r = [[ex.0, ex.1, ex.2], [ey.0, ey.1, ey.2], [ez.0, ez.1, ez.2]];
                let ea_l = e_pa * area_m2 / len;
                let ma = rho * area_m2 * len / 6.0;
                let mut kl = vec![vec![0.0; 6]; 6];
                if let Some(row) = kl.get_mut(0) {
                    if let Some(v) = row.get_mut(0) {
                        *v = ea_l;
                    }
                    if let Some(v) = row.get_mut(3) {
                        *v = -ea_l;
                    }
                }
                if let Some(row) = kl.get_mut(3) {
                    if let Some(v) = row.get_mut(0) {
                        *v = -ea_l;
                    }
                    if let Some(v) = row.get_mut(3) {
                        *v = ea_l;
                    }
                }
                let mut ml = vec![vec![0.0; 6]; 6];
                for axis in 0..3 {
                    if let Some(row) = ml.get_mut(axis) {
                        if let Some(v) = row.get_mut(axis) {
                            *v = 2.0 * ma;
                        }
                        if let Some(v) = row.get_mut(axis + 3) {
                            *v = ma;
                        }
                    }
                    if let Some(row) = ml.get_mut(axis + 3) {
                        if let Some(v) = row.get_mut(axis) {
                            *v = ma;
                        }
                        if let Some(v) = row.get_mut(axis + 3) {
                            *v = 2.0 * ma;
                        }
                    }
                }
                let mut t = vec![vec![0.0; 6]; 6];
                for b in 0..2 {
                    let off = b * 3;
                    for (ri, rrow) in r.iter().enumerate() {
                        if let Some(row) = t.get_mut(off + ri) {
                            for (cj, &rv) in rrow.iter().enumerate() {
                                if let Some(cell) = row.get_mut(off + cj) {
                                    *cell = rv;
                                }
                            }
                        }
                    }
                }
                (kl, ml, t)
            }
            FeaAnalysisType::Frame2D => {
                let iz_m4 = el
                    .moment_of_inertia_z
                    .ok_or_else(|| CadError::InvalidParameter {
                        name: format!("element.{}.moment_of_inertia_z", el.id),
                        reason: "required for Frame2D modal analysis".to_string(),
                    })?
                    * i_scale;
                if !iz_m4.is_finite() || iz_m4 <= 0.0 {
                    return Err(CadError::InvalidParameter {
                        name: format!("element.{}.moment_of_inertia_z", el.id),
                        reason: "must be positive and finite".to_string(),
                    });
                }
                let c = dx / len;
                let s = dy / len;
                let ea_l = e_pa * area_m2 / len;
                let ei = e_pa * iz_m4;
                let l2 = len * len;
                let l3 = l2 * len;
                let k1 = 12.0 * ei / l3;
                let k2 = 6.0 * ei / l2;
                let k3 = 4.0 * ei / len;
                let k4 = 2.0 * ei / len;
                let kl = vec![
                    vec![ea_l, 0.0, 0.0, -ea_l, 0.0, 0.0],
                    vec![0.0, k1, k2, 0.0, -k1, k2],
                    vec![0.0, k2, k3, 0.0, -k2, k4],
                    vec![-ea_l, 0.0, 0.0, ea_l, 0.0, 0.0],
                    vec![0.0, -k1, -k2, 0.0, k1, -k2],
                    vec![0.0, k2, k4, 0.0, -k2, k3],
                ];
                let mf = rho * area_m2 * len / 420.0;
                let ml = vec![
                    vec![140.0 * mf, 0.0, 0.0, 70.0 * mf, 0.0, 0.0],
                    vec![
                        0.0,
                        156.0 * mf,
                        22.0 * len * mf,
                        0.0,
                        54.0 * mf,
                        -13.0 * len * mf,
                    ],
                    vec![
                        0.0,
                        22.0 * len * mf,
                        4.0 * l2 * mf,
                        0.0,
                        13.0 * len * mf,
                        -3.0 * l2 * mf,
                    ],
                    vec![70.0 * mf, 0.0, 0.0, 140.0 * mf, 0.0, 0.0],
                    vec![
                        0.0,
                        54.0 * mf,
                        13.0 * len * mf,
                        0.0,
                        156.0 * mf,
                        -22.0 * len * mf,
                    ],
                    vec![
                        0.0,
                        -13.0 * len * mf,
                        -3.0 * l2 * mf,
                        0.0,
                        -22.0 * len * mf,
                        4.0 * l2 * mf,
                    ],
                ];
                let t = vec![
                    vec![c, s, 0.0, 0.0, 0.0, 0.0],
                    vec![-s, c, 0.0, 0.0, 0.0, 0.0],
                    vec![0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                    vec![0.0, 0.0, 0.0, c, s, 0.0],
                    vec![0.0, 0.0, 0.0, -s, c, 0.0],
                    vec![0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
                ];
                (kl, ml, t)
            }
            FeaAnalysisType::Frame3D => {
                let iz_m4 = el
                    .moment_of_inertia_z
                    .ok_or_else(|| CadError::InvalidParameter {
                        name: format!("element.{}.moment_of_inertia_z", el.id),
                        reason: "required for Frame3D modal analysis".to_string(),
                    })?
                    * i_scale;
                let iy_m4 = el
                    .moment_of_inertia_y
                    .unwrap_or(el.moment_of_inertia_z.unwrap_or(0.0))
                    * i_scale;
                let j_m4 = el
                    .torsional_constant_j
                    .map(|j| j * i_scale)
                    .unwrap_or(iy_m4 + iz_m4);
                let g_pa = el.shear_modulus.map(|g| g * ss).unwrap_or(e_pa / 2.6);
                let ex = Vec3(dx / len, dy / len, dz / len);
                let ref_v = if ex.2.abs() < 0.999 {
                    Vec3(0.0, 0.0, 1.0)
                } else {
                    Vec3(0.0, 1.0, 0.0)
                };
                let ey = ref_v.cross(ex).normalized().unwrap_or(Vec3(0.0, 1.0, 0.0));
                let ez = ex.cross(ey).normalized().unwrap_or(Vec3(0.0, 0.0, 1.0));
                let r = [[ex.0, ex.1, ex.2], [ey.0, ey.1, ey.2], [ez.0, ez.1, ez.2]];
                let ea_l = e_pa * area_m2 / len;
                let gj_l = g_pa * j_m4 / len;
                let l2 = len * len;
                let l3 = l2 * len;
                let eiz = e_pa * iz_m4;
                let eiy = e_pa * iy_m4;
                let mut kl = vec![vec![0.0; 12]; 12];
                let set_sym = |mat: &mut [Vec<f64>], a: usize, b: usize, v: f64| {
                    if let Some(row) = mat.get_mut(a) {
                        if let Some(c) = row.get_mut(b) {
                            *c = v;
                        }
                    }
                    if let Some(row) = mat.get_mut(b) {
                        if let Some(c) = row.get_mut(a) {
                            *c = v;
                        }
                    }
                };
                // Axial (0, 6)
                set_sym(&mut kl, 0, 0, ea_l);
                set_sym(&mut kl, 0, 6, -ea_l);
                set_sym(&mut kl, 6, 6, ea_l);
                // Torsion (3, 9)
                set_sym(&mut kl, 3, 3, gj_l);
                set_sym(&mut kl, 3, 9, -gj_l);
                set_sym(&mut kl, 9, 9, gj_l);
                // Bending XY (1, 5, 7, 11)
                set_sym(&mut kl, 1, 1, 12.0 * eiz / l3);
                set_sym(&mut kl, 1, 5, 6.0 * eiz / l2);
                set_sym(&mut kl, 1, 7, -12.0 * eiz / l3);
                set_sym(&mut kl, 1, 11, 6.0 * eiz / l2);
                set_sym(&mut kl, 5, 5, 4.0 * eiz / len);
                set_sym(&mut kl, 5, 7, -6.0 * eiz / l2);
                set_sym(&mut kl, 5, 11, 2.0 * eiz / len);
                set_sym(&mut kl, 7, 7, 12.0 * eiz / l3);
                set_sym(&mut kl, 7, 11, -6.0 * eiz / l2);
                set_sym(&mut kl, 11, 11, 4.0 * eiz / len);
                // Bending XZ (2, 4, 8, 10)
                set_sym(&mut kl, 2, 2, 12.0 * eiy / l3);
                set_sym(&mut kl, 2, 4, -6.0 * eiy / l2);
                set_sym(&mut kl, 2, 8, -12.0 * eiy / l3);
                set_sym(&mut kl, 2, 10, -6.0 * eiy / l2);
                set_sym(&mut kl, 4, 4, 4.0 * eiy / len);
                set_sym(&mut kl, 4, 8, 6.0 * eiy / l2);
                set_sym(&mut kl, 4, 10, 2.0 * eiy / len);
                set_sym(&mut kl, 8, 8, 12.0 * eiy / l3);
                set_sym(&mut kl, 8, 10, 6.0 * eiy / l2);
                set_sym(&mut kl, 10, 10, 4.0 * eiy / len);

                // Consistent 3D beam mass matrix
                let mf = rho * area_m2 * len / 420.0;
                let rx_sq = j_m4 / area_m2;
                let mut ml = vec![vec![0.0; 12]; 12];
                // Axial
                set_sym(&mut ml, 0, 0, 140.0 * mf);
                set_sym(&mut ml, 0, 6, 70.0 * mf);
                set_sym(&mut ml, 6, 6, 140.0 * mf);
                // Torsional rotary inertia
                set_sym(&mut ml, 3, 3, 140.0 * rx_sq * mf);
                set_sym(&mut ml, 3, 9, 70.0 * rx_sq * mf);
                set_sym(&mut ml, 9, 9, 140.0 * rx_sq * mf);
                // Bending XY
                set_sym(&mut ml, 1, 1, 156.0 * mf);
                set_sym(&mut ml, 1, 5, 22.0 * len * mf);
                set_sym(&mut ml, 1, 7, 54.0 * mf);
                set_sym(&mut ml, 1, 11, -13.0 * len * mf);
                set_sym(&mut ml, 5, 5, 4.0 * l2 * mf);
                set_sym(&mut ml, 5, 7, 13.0 * len * mf);
                set_sym(&mut ml, 5, 11, -3.0 * l2 * mf);
                set_sym(&mut ml, 7, 7, 156.0 * mf);
                set_sym(&mut ml, 7, 11, -22.0 * len * mf);
                set_sym(&mut ml, 11, 11, 4.0 * l2 * mf);
                // Bending XZ
                set_sym(&mut ml, 2, 2, 156.0 * mf);
                set_sym(&mut ml, 2, 4, -22.0 * len * mf);
                set_sym(&mut ml, 2, 8, 54.0 * mf);
                set_sym(&mut ml, 2, 10, 13.0 * len * mf);
                set_sym(&mut ml, 4, 4, 4.0 * l2 * mf);
                set_sym(&mut ml, 4, 8, -13.0 * len * mf);
                set_sym(&mut ml, 4, 10, -3.0 * l2 * mf);
                set_sym(&mut ml, 8, 8, 156.0 * mf);
                set_sym(&mut ml, 8, 10, 22.0 * len * mf);
                set_sym(&mut ml, 10, 10, 4.0 * l2 * mf);

                let mut t = vec![vec![0.0; 12]; 12];
                for b in 0..4 {
                    let off = b * 3;
                    for (ri, rrow) in r.iter().enumerate() {
                        if let Some(row) = t.get_mut(off + ri) {
                            for (cj, &rv) in rrow.iter().enumerate() {
                                if let Some(cell) = row.get_mut(off + cj) {
                                    *cell = rv;
                                }
                            }
                        }
                    }
                }
                (kl, ml, t)
            }
        };

        let tt = mat_transpose_sq(&t_mat);
        let kg = mat_mul_sq(&mat_mul_sq(&tt, &k_local), &t_mat);
        let mg = mat_mul_sq(&mat_mul_sq(&tt, &m_local), &t_mat);

        let mut dof_map = Vec::with_capacity(2 * dpn);
        for d in 0..dpn {
            dof_map.push(i1 * dpn + d);
        }
        for d in 0..dpn {
            dof_map.push(i2 * dpn + d);
        }

        for (a, &ga) in dof_map.iter().enumerate() {
            for (b, &gb) in dof_map.iter().enumerate() {
                let kv = kg.get(a).and_then(|r| r.get(b)).copied().unwrap_or(0.0);
                let mv = mg.get(a).and_then(|r| r.get(b)).copied().unwrap_or(0.0);
                k_full.add_assign(ga, gb, kv);
                m_full.add_assign(ga, gb, mv);
            }
        }
    }

    // Add optional nodal lumped masses
    for nm in &spec.nodal_masses {
        if !nm.mass_kg.is_finite() || nm.mass_kg < 0.0 {
            return Err(CadError::InvalidParameter {
                name: format!("nodal_mass.{}", nm.node_id),
                reason: "mass must be finite and >= 0".to_string(),
            });
        }
        let &ni = node_index
            .get(nm.node_id.as_str())
            .ok_or_else(|| CadError::NodeNotFound(nm.node_id.clone()))?;
        let trans_dofs = match model.analysis_type {
            FeaAnalysisType::Truss2D | FeaAnalysisType::Frame2D => 2,
            FeaAnalysisType::Truss3D | FeaAnalysisType::Frame3D => 3,
        };
        for d in 0..trans_dofs {
            m_full.add_assign(ni * dpn + d, ni * dpn + d, nm.mass_kg);
        }
        for d in trans_dofs..dpn {
            m_full.add_assign(ni * dpn + d, ni * dpn + d, nm.rotary_inertia_kg_m2);
        }
    }

    // Apply boundary supports
    let mut fixed = vec![false; total_dofs];
    for sup in &model.supports {
        let &ni = node_index
            .get(sup.node_id.as_str())
            .ok_or_else(|| CadError::NodeNotFound(sup.node_id.clone()))?;
        let flags: &[bool] = match model.analysis_type {
            FeaAnalysisType::Truss2D => &[sup.fix_ux, sup.fix_uy],
            FeaAnalysisType::Truss3D => &[sup.fix_ux, sup.fix_uy, sup.fix_uz],
            FeaAnalysisType::Frame2D => &[sup.fix_ux, sup.fix_uy, sup.fix_rz],
            FeaAnalysisType::Frame3D => &[
                sup.fix_ux, sup.fix_uy, sup.fix_uz, sup.fix_rx, sup.fix_ry, sup.fix_rz,
            ],
        };
        for (d, &is_fixed) in flags.iter().enumerate() {
            if is_fixed {
                if let Some(slot) = fixed.get_mut(ni * dpn + d) {
                    *slot = true;
                }
            }
        }
    }

    let free_dofs: Vec<usize> = (0..total_dofs)
        .filter(|&d| !fixed.get(d).copied().unwrap_or(false))
        .collect();
    if free_dofs.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "supports".to_string(),
            reason: "all DOFs are constrained; no free DOFs remain for modal analysis".to_string(),
        });
    }

    let nf = free_dofs.len();
    let mut k_red = vec![vec![0.0; nf]; nf];
    let mut m_red = vec![vec![0.0; nf]; nf];
    for (ri, &di) in free_dofs.iter().enumerate() {
        for (ci, &dj) in free_dofs.iter().enumerate() {
            if let Some(row) = k_red.get_mut(ri) {
                if let Some(cell) = row.get_mut(ci) {
                    *cell = k_full.get(di, dj);
                }
            }
            if let Some(row) = m_red.get_mut(ri) {
                if let Some(cell) = row.get_mut(ci) {
                    *cell = m_full.get(di, dj);
                }
            }
        }
    }

    let mut report = solve_modal_matrices(&model.name, &k_red, &m_red, spec.max_modes, None)?;
    report.total_dofs = total_dofs;
    report.active_dofs = nf;
    Ok(report)
}

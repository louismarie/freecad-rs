use crate::error::{CadError, CadResult};
use crate::math::Vec3;
use crate::mesh::TriangleMesh;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;
use std::ops::{Add, Sub};

/// Maximum supported B-spline degree to prevent runaway computation on adversarial inputs.
pub const MAX_NURBS_DEGREE: usize = 16;
/// Maximum control points per curve or surface axis.
pub const MAX_NURBS_CONTROL_POINTS: usize = 10_000;

/// Validate a B-spline knot vector for `n_ctrl` control points and `degree`.
pub fn validate_knot_vector(n_ctrl: usize, degree: usize, knots: &[f64]) -> CadResult<(f64, f64)> {
    if n_ctrl < 2 {
        return Err(CadError::InvalidGeometry(
            "NURBS requires at least 2 control points".to_string(),
        ));
    }
    if n_ctrl > MAX_NURBS_CONTROL_POINTS {
        return Err(CadError::InvalidGeometry(format!(
            "NURBS control point count {n_ctrl} exceeds limit {MAX_NURBS_CONTROL_POINTS}"
        )));
    }
    if degree == 0 || degree > MAX_NURBS_DEGREE {
        return Err(CadError::InvalidParameter {
            name: "degree".to_string(),
            reason: format!("must be in 1..={MAX_NURBS_DEGREE}, got {degree}"),
        });
    }
    if degree >= n_ctrl {
        return Err(CadError::InvalidParameter {
            name: "degree".to_string(),
            reason: format!(
                "degree ({degree}) must be strictly less than control point count ({n_ctrl})"
            ),
        });
    }
    let expected_knots = n_ctrl + degree + 1;
    if knots.len() != expected_knots {
        return Err(CadError::InvalidParameter {
            name: "knots".to_string(),
            reason: format!(
                "expected {expected_knots} knots (n_ctrl + degree + 1), got {}",
                knots.len()
            ),
        });
    }
    for (i, &k) in knots.iter().enumerate() {
        if !k.is_finite() {
            return Err(CadError::InvalidParameter {
                name: "knots".to_string(),
                reason: format!("non-finite knot at index {i}"),
            });
        }
        if i > 0 {
            if let Some(&prev) = knots.get(i - 1) {
                if k < prev - 1e-14 {
                    return Err(CadError::InvalidParameter {
                        name: "knots".to_string(),
                        reason: format!(
                            "knot vector must be non-decreasing: knots[{}]={} < knots[{}]={}",
                            i,
                            k,
                            i - 1,
                            prev
                        ),
                    });
                }
            }
        }
    }

    let u_min = knots
        .get(degree)
        .copied()
        .ok_or_else(|| CadError::InvalidParameter {
            name: "knots".to_string(),
            reason: "knot vector too short for domain start".to_string(),
        })?;
    let u_max = knots
        .get(n_ctrl)
        .copied()
        .ok_or_else(|| CadError::InvalidParameter {
            name: "knots".to_string(),
            reason: "knot vector too short for domain end".to_string(),
        })?;
    if u_max <= u_min + 1e-14 || !u_max.is_finite() || !u_min.is_finite() {
        return Err(CadError::InvalidParameter {
            name: "knots".to_string(),
            reason: format!("degenerate knot domain [{u_min}, {u_max}]"),
        });
    }

    Ok((u_min, u_max))
}

/// Generate a standard clamped uniform knot vector on `[0.0, 1.0]` for `n_ctrl` control points and `degree`.
pub fn clamped_uniform_knots(n_ctrl: usize, degree: usize) -> CadResult<Vec<f64>> {
    if n_ctrl < 2 || degree == 0 || degree >= n_ctrl || degree > MAX_NURBS_DEGREE {
        return Err(CadError::InvalidParameter {
            name: "degree".to_string(),
            reason: format!("invalid clamped knot config: n_ctrl={n_ctrl}, degree={degree}"),
        });
    }
    let m = n_ctrl + degree + 1;
    let mut knots = Vec::with_capacity(m);
    let interior_spans = n_ctrl - degree;
    knots.extend(std::iter::repeat_n(0.0, degree + 1));
    for j in 1..interior_spans {
        knots.push((j as f64) / (interior_spans as f64));
    }
    knots.extend(std::iter::repeat_n(1.0, degree + 1));
    Ok(knots)
}

/// Piegl & Tiller Algorithm A2.1: find knot span index `i` such that `knots[i] <= u < knots[i+1]`.
pub fn find_knot_span(n_ctrl: usize, degree: usize, u: f64, knots: &[f64]) -> CadResult<usize> {
    let (u_min, u_max) = validate_knot_vector(n_ctrl, degree, knots)?;
    if !u.is_finite() {
        return Err(CadError::InvalidParameter {
            name: "u".to_string(),
            reason: "parameter u must be finite".to_string(),
        });
    }

    let eps = 1e-12 * (u_max - u_min).max(1.0);
    let u_clamped = if u < u_min && u >= u_min - eps {
        u_min
    } else if u > u_max && u <= u_max + eps {
        u_max
    } else if u < u_min || u > u_max {
        return Err(CadError::InvalidParameter {
            name: "u".to_string(),
            reason: format!("parameter {u} outside knot domain [{u_min}, {u_max}]"),
        });
    } else {
        u
    };

    // Right-endpoint special case: find largest span with strictly positive length
    if (u_clamped - u_max).abs() <= eps {
        let mut span = n_ctrl - 1;
        while span > degree {
            let k_cur = knots.get(span).copied().unwrap_or(u_max);
            let k_next = knots.get(span + 1).copied().unwrap_or(u_max);
            if k_next > k_cur + 1e-15 {
                return Ok(span);
            }
            span -= 1;
        }
        return Ok(span);
    }

    let mut low = degree;
    let mut high = n_ctrl;
    let mut mid = (low + high) / 2;

    for _ in 0..128 {
        let k_mid = knots.get(mid).copied().unwrap_or(u_min);
        let k_mid1 = knots.get(mid + 1).copied().unwrap_or(u_max);
        if u_clamped >= k_mid && u_clamped < k_mid1 {
            return Ok(mid);
        }
        if u_clamped < k_mid {
            high = mid;
        } else {
            low = mid;
        }
        let next_mid = (low + high) / 2;
        if next_mid == mid {
            break;
        }
        mid = next_mid;
    }

    // Linear fallback for flat/repeated knots
    for idx in degree..n_ctrl {
        let k0 = knots.get(idx).copied().unwrap_or(u_min);
        let k1 = knots.get(idx + 1).copied().unwrap_or(u_max);
        if u_clamped >= k0 && u_clamped < k1 {
            return Ok(idx);
        }
    }
    Ok(n_ctrl - 1)
}

/// Piegl & Tiller Algorithm A2.2: evaluate non-vanishing Cox–de Boor B-spline basis functions
/// `N_{span-p, p}(u) .. N_{span, p}(u)`.
pub fn cox_de_boor_basis(span: usize, u: f64, degree: usize, knots: &[f64]) -> CadResult<Vec<f64>> {
    if span < degree || span + degree >= knots.len() {
        return Err(CadError::InvalidParameter {
            name: "span".to_string(),
            reason: format!(
                "span {span} out of bounds for degree {degree} and {} knots",
                knots.len()
            ),
        });
    }
    let mut basis = vec![0.0; degree + 1];
    let mut left = vec![0.0; degree + 1];
    let mut right = vec![0.0; degree + 1];
    if let Some(b0) = basis.first_mut() {
        *b0 = 1.0;
    }

    for j in 1..=degree {
        let l_val = u - knots.get(span + 1 - j).copied().unwrap_or(u);
        let r_val = knots.get(span + j).copied().unwrap_or(u) - u;
        if let Some(slot) = left.get_mut(j) {
            *slot = l_val;
        }
        if let Some(slot) = right.get_mut(j) {
            *slot = r_val;
        }
        let mut saved = 0.0;
        for r in 0..j {
            let rv = right.get(r + 1).copied().unwrap_or(0.0);
            let lv = left.get(j - r).copied().unwrap_or(0.0);
            let denom = rv + lv;
            let br = basis.get(r).copied().unwrap_or(0.0);
            let temp = if denom.abs() > 1e-15 { br / denom } else { 0.0 };
            if let Some(slot) = basis.get_mut(r) {
                *slot = saved + rv * temp;
            }
            saved = lv * temp;
        }
        if let Some(slot) = basis.get_mut(j) {
            *slot = saved;
        }
    }
    Ok(basis)
}

/// Piegl & Tiller Algorithm A2.3: compute non-vanishing B-spline basis functions and their
/// derivatives up to order `n_ders` (`0 <= n_ders <= degree`).
/// Returns `ders[k][j] = d^k/du^k N_{span - degree + j, degree}(u)`.
pub fn cox_de_boor_basis_ders(
    span: usize,
    u: f64,
    degree: usize,
    knots: &[f64],
    n_ders: usize,
) -> CadResult<Vec<Vec<f64>>> {
    if span < degree || span + degree >= knots.len() {
        return Err(CadError::InvalidParameter {
            name: "span".to_string(),
            reason: format!(
                "span {span} out of bounds for degree {degree} and {} knots",
                knots.len()
            ),
        });
    }
    let max_k = n_ders.min(degree);
    let p1 = degree + 1;

    let mut ndu = vec![vec![0.0; p1]; p1];
    let mut left = vec![0.0; p1];
    let mut right = vec![0.0; p1];
    if let Some(cell) = ndu.get_mut(0).and_then(|r| r.get_mut(0)) {
        *cell = 1.0;
    }

    for j in 1..=degree {
        if let Some(slot) = left.get_mut(j) {
            *slot = u - knots.get(span + 1 - j).copied().unwrap_or(u);
        }
        if let Some(slot) = right.get_mut(j) {
            *slot = knots.get(span + j).copied().unwrap_or(u) - u;
        }
        let mut saved = 0.0;
        for r in 0..j {
            let rv = right.get(r + 1).copied().unwrap_or(0.0);
            let lv = left.get(j - r).copied().unwrap_or(0.0);
            let denom = rv + lv;
            if let Some(cell) = ndu.get_mut(j).and_then(|row| row.get_mut(r)) {
                *cell = denom;
            }
            let prev = ndu
                .get(r)
                .and_then(|row| row.get(j - 1))
                .copied()
                .unwrap_or(0.0);
            let temp = if denom.abs() > 1e-15 {
                prev / denom
            } else {
                0.0
            };
            if let Some(cell) = ndu.get_mut(r).and_then(|row| row.get_mut(j)) {
                *cell = saved + rv * temp;
            }
            saved = lv * temp;
        }
        if let Some(cell) = ndu.get_mut(j).and_then(|row| row.get_mut(j)) {
            *cell = saved;
        }
    }

    let mut ders = vec![vec![0.0; p1]; n_ders + 1];
    for j in 0..=degree {
        let val = ndu
            .get(j)
            .and_then(|row| row.get(degree))
            .copied()
            .unwrap_or(0.0);
        if let Some(cell) = ders.get_mut(0).and_then(|row| row.get_mut(j)) {
            *cell = val;
        }
    }

    let mut a = [vec![0.0; p1], vec![0.0; p1]];
    for r in 0..=degree {
        let mut s1 = 0usize;
        let mut s2 = 1usize;
        if let Some(c) = a.get_mut(0).and_then(|row| row.get_mut(0)) {
            *c = 1.0;
        }

        for k in 1..=max_k {
            let mut d = 0.0;
            let rk = r as isize - k as isize;
            let pk = degree as isize - k as isize;

            if r >= k {
                let denom = ndu
                    .get((pk + 1) as usize)
                    .and_then(|row| row.get(rk as usize))
                    .copied()
                    .unwrap_or(0.0);
                let prev_a = a
                    .get(s1)
                    .and_then(|row| row.first())
                    .copied()
                    .unwrap_or(0.0);
                let v = if denom.abs() > 1e-15 {
                    prev_a / denom
                } else {
                    0.0
                };
                if let Some(c) = a.get_mut(s2).and_then(|row| row.get_mut(0)) {
                    *c = v;
                }
                let nd = ndu
                    .get(rk as usize)
                    .and_then(|row| row.get(pk as usize))
                    .copied()
                    .unwrap_or(0.0);
                d = v * nd;
            }

            let j1: usize = if rk >= -1 { 1 } else { (-rk) as usize };
            let j2: usize = if (r as isize) - 1 <= pk {
                k - 1
            } else {
                degree - r
            };

            for j in j1..=j2 {
                let denom = ndu
                    .get((pk + 1) as usize)
                    .and_then(|row| row.get((rk + j as isize) as usize))
                    .copied()
                    .unwrap_or(0.0);
                let a_j = a.get(s1).and_then(|row| row.get(j)).copied().unwrap_or(0.0);
                let a_jm1 = a
                    .get(s1)
                    .and_then(|row| row.get(j - 1))
                    .copied()
                    .unwrap_or(0.0);
                let v = if denom.abs() > 1e-15 {
                    (a_j - a_jm1) / denom
                } else {
                    0.0
                };
                if let Some(c) = a.get_mut(s2).and_then(|row| row.get_mut(j)) {
                    *c = v;
                }
                let nd = ndu
                    .get((rk + j as isize) as usize)
                    .and_then(|row| row.get(pk as usize))
                    .copied()
                    .unwrap_or(0.0);
                d += v * nd;
            }

            if (r as isize) <= pk {
                let denom = ndu
                    .get((pk + 1) as usize)
                    .and_then(|row| row.get(r))
                    .copied()
                    .unwrap_or(0.0);
                let a_km1 = a
                    .get(s1)
                    .and_then(|row| row.get(k - 1))
                    .copied()
                    .unwrap_or(0.0);
                let v = if denom.abs() > 1e-15 {
                    -a_km1 / denom
                } else {
                    0.0
                };
                if let Some(c) = a.get_mut(s2).and_then(|row| row.get_mut(k)) {
                    *c = v;
                }
                let nd = ndu
                    .get(r)
                    .and_then(|row| row.get(pk as usize))
                    .copied()
                    .unwrap_or(0.0);
                d += v * nd;
            }

            if let Some(c) = ders.get_mut(k).and_then(|row| row.get_mut(r)) {
                *c = d;
            }
            std::mem::swap(&mut s1, &mut s2);
        }
    }

    // Multiply through by correct factorial factors p! / (p - k)!
    let mut factor = degree as f64;
    for k in 1..=max_k {
        if let Some(row) = ders.get_mut(k) {
            for cell in row.iter_mut() {
                *cell *= factor;
            }
        }
        factor *= (degree - k) as f64;
    }

    Ok(ders)
}

/// Rational B-Spline (NURBS) curve in 3D space.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct NurbsCurve {
    pub control_points: Vec<Vec3>,
    #[serde(default)]
    pub weights: Vec<f64>,
    pub degree: usize,
    pub knots: Vec<f64>,
    #[serde(default)]
    pub periodic: bool,
}

impl NurbsCurve {
    /// Construct and validate a NURBS curve.
    pub fn new(
        control_points: Vec<Vec3>,
        weights: Vec<f64>,
        degree: usize,
        knots: Vec<f64>,
        periodic: bool,
    ) -> CadResult<Self> {
        let weights = if weights.is_empty() {
            vec![1.0; control_points.len()]
        } else {
            weights
        };
        let curve = Self {
            control_points,
            weights,
            degree,
            knots,
            periodic,
        };
        curve.validate()?;
        Ok(curve)
    }

    /// Construct a clamped uniform NURBS curve on `[0.0, 1.0]`.
    pub fn clamped_uniform(
        control_points: Vec<Vec3>,
        weights: Option<Vec<f64>>,
        degree: usize,
    ) -> CadResult<Self> {
        let n = control_points.len();
        let knots = clamped_uniform_knots(n, degree)?;
        let w = weights.unwrap_or_else(|| vec![1.0; n]);
        Self::new(control_points, w, degree, knots, false)
    }

    /// Construct a smooth closed periodic uniform B-spline curve (`C^{degree-1}` continuous)
    /// from unique loop control points.
    pub fn periodic_uniform(mut control_points: Vec<Vec3>, degree: usize) -> CadResult<Self> {
        let n_unique = control_points.len();
        if n_unique < 3 {
            return Err(CadError::InvalidGeometry(
                "periodic NURBS curve requires at least 3 unique control points".to_string(),
            ));
        }
        if degree == 0 || degree > MAX_NURBS_DEGREE || degree >= n_unique {
            return Err(CadError::InvalidParameter {
                name: "degree".to_string(),
                reason: format!(
                    "periodic curve degree ({degree}) must be in 1..min({n_unique}, {MAX_NURBS_DEGREE})"
                ),
            });
        }
        // Wrap first `degree` control points for smooth periodicity
        for i in 0..degree {
            if let Some(&pt) = control_points.get(i) {
                control_points.push(pt);
            }
        }
        let n_ctrl = control_points.len();
        let m = n_ctrl + degree + 1;
        let knots: Vec<f64> = (0..m).map(|i| i as f64).collect();
        let weights = vec![1.0; n_ctrl];
        Self::new(control_points, weights, degree, knots, true)
    }

    /// Construct an exact rational quadratic NURBS circular arc or full circle
    /// in the plane spanned by orthonormal `(x_axis, y_axis)` around `center`.
    pub fn rational_circle_arc(
        center: Vec3,
        x_axis: Vec3,
        y_axis: Vec3,
        radius: f64,
        start_angle: f64,
        sweep_angle: f64,
    ) -> CadResult<Self> {
        if !radius.is_finite() || radius <= 0.0 {
            return Err(CadError::InvalidParameter {
                name: "radius".to_string(),
                reason: "circle arc radius must be finite and positive".to_string(),
            });
        }
        if !start_angle.is_finite() || !sweep_angle.is_finite() || sweep_angle.abs() < 1e-12 {
            return Err(CadError::InvalidParameter {
                name: "sweep_angle".to_string(),
                reason: "sweep angle must be finite and non-zero".to_string(),
            });
        }
        let ux = x_axis.normalized().ok_or_else(|| {
            CadError::InvalidGeometry("circle x_axis must be non-zero".to_string())
        })?;
        let uy_raw = y_axis.sub(ux.scale(y_axis.dot(ux)));
        let uy = uy_raw.normalized().ok_or_else(|| {
            CadError::InvalidGeometry("circle y_axis must not be collinear with x_axis".to_string())
        })?;

        let n_arcs = ((sweep_angle.abs() / (PI * 0.5)).ceil() as usize).clamp(1, 4);
        let d_theta = sweep_angle / (n_arcs as f64);
        let w1 = (d_theta * 0.5).cos();

        let point_on_circle = |ang: f64| -> Vec3 {
            center
                .add(ux.scale(radius * ang.cos()))
                .add(uy.scale(radius * ang.sin()))
        };
        let tangent_dir = |ang: f64| -> Vec3 { ux.scale(-ang.sin()).add(uy.scale(ang.cos())) };

        let mut control_points = Vec::with_capacity(2 * n_arcs + 1);
        let mut weights = Vec::with_capacity(2 * n_arcs + 1);
        let mut p0 = point_on_circle(start_angle);
        let mut t0 = tangent_dir(start_angle);
        control_points.push(p0);
        weights.push(1.0);

        for i in 0..n_arcs {
            let a1 = start_angle + d_theta * ((i + 1) as f64);
            let p2 = point_on_circle(a1);
            let t2 = tangent_dir(a1);
            // Intersection of tangent rays p0 + s*t0 and p2 + t*t2 in the (ux, uy) plane:
            // distance from p0 along t0 is radius * tan(d_theta / 2)
            let s = radius * (d_theta * 0.5).tan();
            let p1 = p0.add(t0.scale(s));
            control_points.push(p1);
            weights.push(w1);
            control_points.push(p2);
            weights.push(1.0);
            p0 = p2;
            t0 = t2;
        }

        let mut knots = Vec::with_capacity(2 * n_arcs + 4);
        knots.extend_from_slice(&[0.0, 0.0, 0.0]);
        for i in 1..n_arcs {
            let kv = (i as f64) / (n_arcs as f64);
            knots.push(kv);
            knots.push(kv);
        }
        knots.extend_from_slice(&[1.0, 1.0, 1.0]);

        Self::new(control_points, weights, 2, knots, false)
    }

    /// Validate control points, positive finite weights, degree, and knot vector.
    pub fn validate(&self) -> CadResult<()> {
        let n_ctrl = self.control_points.len();
        validate_knot_vector(n_ctrl, self.degree, &self.knots)?;
        for (i, p) in self.control_points.iter().enumerate() {
            if !p.is_finite() {
                return Err(CadError::InvalidGeometry(format!(
                    "non-finite NURBS control point at index {i}"
                )));
            }
        }
        if !self.weights.is_empty() && self.weights.len() != n_ctrl {
            return Err(CadError::InvalidParameter {
                name: "weights".to_string(),
                reason: format!(
                    "expected {n_ctrl} weights matching control points, got {}",
                    self.weights.len()
                ),
            });
        }
        for (i, &w) in self.weights.iter().enumerate() {
            if !w.is_finite() || w <= 0.0 {
                return Err(CadError::InvalidParameter {
                    name: "weights".to_string(),
                    reason: format!("NURBS weight[{i}]={w} must be finite and strictly positive"),
                });
            }
        }
        Ok(())
    }

    /// Valid parameter domain `[u_min, u_max]`.
    pub fn domain(&self) -> CadResult<(f64, f64)> {
        validate_knot_vector(self.control_points.len(), self.degree, &self.knots)
    }

    fn effective_weight(&self, idx: usize) -> f64 {
        if self.weights.is_empty() {
            1.0
        } else {
            self.weights.get(idx).copied().unwrap_or(1.0)
        }
    }

    fn wrap_parameter(&self, u: f64) -> CadResult<f64> {
        let (u_min, u_max) = self.domain()?;
        if !u.is_finite() {
            return Err(CadError::InvalidParameter {
                name: "u".to_string(),
                reason: "parameter u must be finite".to_string(),
            });
        }
        if self.periodic {
            let period = u_max - u_min;
            let wrapped = u_min + (u - u_min).rem_euclid(period);
            Ok(wrapped)
        } else {
            Ok(u)
        }
    }

    /// Evaluate exact rational curve position `C(u)` using Cox–de Boor basis functions.
    pub fn evaluate(&self, u: f64) -> CadResult<Vec3> {
        self.validate()?;
        let u_eval = self.wrap_parameter(u)?;
        let span = find_knot_span(self.control_points.len(), self.degree, u_eval, &self.knots)?;
        let basis = cox_de_boor_basis(span, u_eval, self.degree, &self.knots)?;

        let mut num = Vec3::ZERO;
        let mut denom = 0.0;
        for (j, &nb) in basis.iter().enumerate() {
            let idx = span - self.degree + j;
            if let Some(&pt) = self.control_points.get(idx) {
                let w = self.effective_weight(idx);
                let bw = nb * w;
                num = num.add(pt.scale(bw));
                denom += bw;
            }
        }
        if !denom.is_finite() || denom.abs() <= 1e-15 {
            return Err(CadError::InvalidGeometry(
                "NURBS rational denominator vanished".to_string(),
            ));
        }
        Ok(num.scale(1.0 / denom))
    }

    /// Evaluate `(C(u), C'(u), C''(u))` via exact rational homogeneous derivatives.
    pub fn evaluate_derivatives(&self, u: f64) -> CadResult<(Vec3, Vec3, Vec3)> {
        self.validate()?;
        let u_eval = self.wrap_parameter(u)?;
        let span = find_knot_span(self.control_points.len(), self.degree, u_eval, &self.knots)?;
        let ders = cox_de_boor_basis_ders(span, u_eval, self.degree, &self.knots, 2)?;

        let mut a = [Vec3::ZERO; 3];
        let mut w = [0.0; 3];

        for k in 0..=2 {
            if let Some(row) = ders.get(k) {
                for (j, &dn) in row.iter().enumerate() {
                    let idx = span - self.degree + j;
                    if let Some(&pt) = self.control_points.get(idx) {
                        let wi = self.effective_weight(idx);
                        let dnw = dn * wi;
                        if let Some(ak) = a.get_mut(k) {
                            *ak = ak.add(pt.scale(dnw));
                        }
                        if let Some(wk) = w.get_mut(k) {
                            *wk += dnw;
                        }
                    }
                }
            }
        }

        if !w[0].is_finite() || w[0].abs() <= 1e-15 {
            return Err(CadError::InvalidGeometry(
                "NURBS rational denominator vanished".to_string(),
            ));
        }
        let inv_w0 = 1.0 / w[0];
        let c0 = a[0].scale(inv_w0);
        let c1 = a[1].sub(c0.scale(w[1])).scale(inv_w0);
        let c2 = a[2]
            .sub(c1.scale(2.0 * w[1]))
            .sub(c0.scale(w[2]))
            .scale(inv_w0);
        Ok((c0, c1, c2))
    }

    /// First derivative `C'(u)`.
    pub fn derivative(&self, u: f64) -> CadResult<Vec3> {
        Ok(self.evaluate_derivatives(u)?.1)
    }

    /// Second derivative `C''(u)`.
    pub fn second_derivative(&self, u: f64) -> CadResult<Vec3> {
        Ok(self.evaluate_derivatives(u)?.2)
    }

    /// Unit tangent vector `T(u) = C'(u) / ||C'(u)||`.
    pub fn tangent(&self, u: f64) -> CadResult<Vec3> {
        let d1 = self.derivative(u)?;
        d1.normalized().ok_or_else(|| {
            CadError::InvalidGeometry("NURBS curve has zero derivative at parameter u".to_string())
        })
    }

    /// Uniformly sample `segments + 1` points across the curve domain.
    pub fn sample(&self, segments: usize) -> CadResult<Vec<Vec3>> {
        self.validate()?;
        let seg = segments.max(2);
        let (u_min, u_max) = self.domain()?;
        let mut pts = Vec::with_capacity(seg + 1);
        for i in 0..=seg {
            let t = (i as f64) / (seg as f64);
            let u = u_min + (u_max - u_min) * t;
            pts.push(self.evaluate(u)?);
        }
        Ok(pts)
    }

    /// Estimate curve arc length via polyline integration with `samples` segments.
    pub fn arc_length(&self, samples: usize) -> CadResult<f64> {
        let pts = self.sample(samples.max(16))?;
        let mut len = 0.0;
        for pair in pts.windows(2) {
            if let [a, b] = pair {
                len += a.dist(*b);
            }
        }
        Ok(len)
    }
}

/// Rational B-Spline (NURBS) tensor-product surface in 3D space.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct NurbsSurface {
    /// Control net `[u_idx][v_idx]`.
    pub control_points: Vec<Vec<Vec3>>,
    /// Weight net `[u_idx][v_idx]` (defaults to all `1.0` if empty).
    #[serde(default)]
    pub weights: Vec<Vec<f64>>,
    pub degree_u: usize,
    pub degree_v: usize,
    pub knots_u: Vec<f64>,
    pub knots_v: Vec<f64>,
}

impl NurbsSurface {
    /// Construct and validate a NURBS surface.
    pub fn new(
        control_points: Vec<Vec<Vec3>>,
        weights: Vec<Vec<f64>>,
        degree_u: usize,
        degree_v: usize,
        knots_u: Vec<f64>,
        knots_v: Vec<f64>,
    ) -> CadResult<Self> {
        let weights = if weights.is_empty() {
            control_points
                .iter()
                .map(|row| vec![1.0; row.len()])
                .collect()
        } else {
            weights
        };
        let surf = Self {
            control_points,
            weights,
            degree_u,
            degree_v,
            knots_u,
            knots_v,
        };
        surf.validate()?;
        Ok(surf)
    }

    /// Construct a clamped uniform NURBS surface on `[0, 1] x [0, 1]`.
    pub fn clamped_uniform(
        control_points: Vec<Vec<Vec3>>,
        weights: Option<Vec<Vec<f64>>>,
        degree_u: usize,
        degree_v: usize,
    ) -> CadResult<Self> {
        let nu = control_points.len();
        let nv = control_points.first().map(|r| r.len()).unwrap_or(0);
        let knots_u = clamped_uniform_knots(nu, degree_u)?;
        let knots_v = clamped_uniform_knots(nv, degree_v)?;
        let w = weights.unwrap_or_else(|| vec![vec![1.0; nv]; nu]);
        Self::new(control_points, w, degree_u, degree_v, knots_u, knots_v)
    }

    /// Validate control net dimensions, finite coordinates, positive weights, and knot vectors.
    pub fn validate(&self) -> CadResult<()> {
        let nu = self.control_points.len();
        let nv = self.control_points.first().map(|r| r.len()).unwrap_or(0);
        validate_knot_vector(nu, self.degree_u, &self.knots_u)?;
        validate_knot_vector(nv, self.degree_v, &self.knots_v)?;

        for (i, row) in self.control_points.iter().enumerate() {
            if row.len() != nv {
                return Err(CadError::InvalidGeometry(format!(
                    "ragged NURBS surface control grid at row {i}: expected {nv}, got {}",
                    row.len()
                )));
            }
            for (j, p) in row.iter().enumerate() {
                if !p.is_finite() {
                    return Err(CadError::InvalidGeometry(format!(
                        "non-finite NURBS surface control point at ({i}, {j})"
                    )));
                }
            }
        }

        if !self.weights.is_empty() {
            if self.weights.len() != nu {
                return Err(CadError::InvalidParameter {
                    name: "weights".to_string(),
                    reason: format!("expected {nu} weight rows, got {}", self.weights.len()),
                });
            }
            for (i, row) in self.weights.iter().enumerate() {
                if row.len() != nv {
                    return Err(CadError::InvalidParameter {
                        name: "weights".to_string(),
                        reason: format!("weight row {i} length {} != {nv}", row.len()),
                    });
                }
                for (j, &w) in row.iter().enumerate() {
                    if !w.is_finite() || w <= 0.0 {
                        return Err(CadError::InvalidParameter {
                            name: "weights".to_string(),
                            reason: format!(
                                "NURBS surface weight({i},{j})={w} must be finite and positive"
                            ),
                        });
                    }
                }
            }
        }
        Ok(())
    }

    /// Valid `(u_domain, v_domain)` intervals.
    pub fn domain(&self) -> CadResult<((f64, f64), (f64, f64))> {
        let nu = self.control_points.len();
        let nv = self.control_points.first().map(|r| r.len()).unwrap_or(0);
        let du = validate_knot_vector(nu, self.degree_u, &self.knots_u)?;
        let dv = validate_knot_vector(nv, self.degree_v, &self.knots_v)?;
        Ok((du, dv))
    }

    fn effective_weight(&self, iu: usize, iv: usize) -> f64 {
        if self.weights.is_empty() {
            1.0
        } else {
            self.weights
                .get(iu)
                .and_then(|r| r.get(iv))
                .copied()
                .unwrap_or(1.0)
        }
    }

    /// Evaluate exact surface point `S(u, v)`.
    pub fn evaluate(&self, u: f64, v: f64) -> CadResult<Vec3> {
        self.validate()?;
        let nu = self.control_points.len();
        let nv = self.control_points.first().map(|r| r.len()).unwrap_or(0);
        let span_u = find_knot_span(nu, self.degree_u, u, &self.knots_u)?;
        let span_v = find_knot_span(nv, self.degree_v, v, &self.knots_v)?;
        let bu = cox_de_boor_basis(span_u, u, self.degree_u, &self.knots_u)?;
        let bv = cox_de_boor_basis(span_v, v, self.degree_v, &self.knots_v)?;

        let mut num = Vec3::ZERO;
        let mut denom = 0.0;
        for (i, &nu_i) in bu.iter().enumerate() {
            let iu = span_u - self.degree_u + i;
            let Some(row) = self.control_points.get(iu) else {
                continue;
            };
            for (j, &nv_j) in bv.iter().enumerate() {
                let iv = span_v - self.degree_v + j;
                if let Some(&pt) = row.get(iv) {
                    let bw = nu_i * nv_j * self.effective_weight(iu, iv);
                    num = num.add(pt.scale(bw));
                    denom += bw;
                }
            }
        }
        if !denom.is_finite() || denom.abs() <= 1e-15 {
            return Err(CadError::InvalidGeometry(
                "NURBS surface rational denominator vanished".to_string(),
            ));
        }
        Ok(num.scale(1.0 / denom))
    }

    /// Evaluate `(S(u, v), dS/du, dS/dv)` via exact rational partial derivatives.
    pub fn derivatives(&self, u: f64, v: f64) -> CadResult<(Vec3, Vec3, Vec3)> {
        self.validate()?;
        let nu = self.control_points.len();
        let nv = self.control_points.first().map(|r| r.len()).unwrap_or(0);
        let span_u = find_knot_span(nu, self.degree_u, u, &self.knots_u)?;
        let span_v = find_knot_span(nv, self.degree_v, v, &self.knots_v)?;
        let du = cox_de_boor_basis_ders(span_u, u, self.degree_u, &self.knots_u, 1)?;
        let dv = cox_de_boor_basis_ders(span_v, v, self.degree_v, &self.knots_v, 1)?;

        let mut a00 = Vec3::ZERO;
        let mut a10 = Vec3::ZERO;
        let mut a01 = Vec3::ZERO;
        let mut w00 = 0.0;
        let mut w10 = 0.0;
        let mut w01 = 0.0;

        let u0 = du.first().map(|r| r.as_slice()).unwrap_or(&[]);
        let u1 = du.get(1).map(|r| r.as_slice()).unwrap_or(&[]);
        let v0 = dv.first().map(|r| r.as_slice()).unwrap_or(&[]);
        let v1 = dv.get(1).map(|r| r.as_slice()).unwrap_or(&[]);

        for i in 0..=self.degree_u {
            let iu = span_u - self.degree_u + i;
            let Some(row) = self.control_points.get(iu) else {
                continue;
            };
            let nu0 = u0.get(i).copied().unwrap_or(0.0);
            let nu1 = u1.get(i).copied().unwrap_or(0.0);
            for j in 0..=self.degree_v {
                let iv = span_v - self.degree_v + j;
                if let Some(&pt) = row.get(iv) {
                    let nv0 = v0.get(j).copied().unwrap_or(0.0);
                    let nv1 = v1.get(j).copied().unwrap_or(0.0);
                    let wi = self.effective_weight(iu, iv);

                    let b00 = nu0 * nv0 * wi;
                    let b10 = nu1 * nv0 * wi;
                    let b01 = nu0 * nv1 * wi;

                    a00 = a00.add(pt.scale(b00));
                    a10 = a10.add(pt.scale(b10));
                    a01 = a01.add(pt.scale(b01));
                    w00 += b00;
                    w10 += b10;
                    w01 += b01;
                }
            }
        }

        if !w00.is_finite() || w00.abs() <= 1e-15 {
            return Err(CadError::InvalidGeometry(
                "NURBS surface rational denominator vanished".to_string(),
            ));
        }
        let inv_w = 1.0 / w00;
        let s = a00.scale(inv_w);
        let su = a10.sub(s.scale(w10)).scale(inv_w);
        let sv = a01.sub(s.scale(w01)).scale(inv_w);
        Ok((s, su, sv))
    }

    /// Unit surface normal `normalize(dS/du x dS/dv)`.
    pub fn normal(&self, u: f64, v: f64) -> CadResult<Vec3> {
        let (_, su, sv) = self.derivatives(u, v)?;
        su.cross(sv)
            .normalized()
            .ok_or_else(|| CadError::InvalidGeometry("degenerate NURBS surface normal".to_string()))
    }

    /// Tessellate the surface over its parameter domain into an open triangle mesh.
    pub fn tessellate(&self, u_segments: usize, v_segments: usize) -> CadResult<TriangleMesh> {
        self.validate()?;
        let su = u_segments.max(2);
        let sv = v_segments.max(2);
        let ((u0, u1), (v0, v1)) = self.domain()?;

        let mut vertices = Vec::with_capacity((su + 1) * (sv + 1));
        for iu in 0..=su {
            let u = u0 + (u1 - u0) * (iu as f64) / (su as f64);
            for iv in 0..=sv {
                let v = v0 + (v1 - v0) * (iv as f64) / (sv as f64);
                vertices.push(self.evaluate(u, v)?);
            }
        }

        let stride = sv + 1;
        let mut triangles = Vec::with_capacity(2 * su * sv);
        for iu in 0..su {
            for iv in 0..sv {
                let a = iu * stride + iv;
                let b = (iu + 1) * stride + iv;
                let c = (iu + 1) * stride + (iv + 1);
                let d = iu * stride + (iv + 1);
                triangles.push([a, b, c]);
                triangles.push([a, c, d]);
            }
        }

        Ok(TriangleMesh {
            vertices,
            triangles,
        })
    }
}

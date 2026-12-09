use crate::error::{CadError, CadResult};
use serde::{Deserialize, Serialize};
use std::ops::{Add, Neg, Sub};

/// 2D Euclidean vector / point.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Vec2(pub f64, pub f64);

impl Add for Vec2 {
    type Output = Self;
    fn add(self, other: Self) -> Self {
        Self(self.0 + other.0, self.1 + other.1)
    }
}

impl Sub for Vec2 {
    type Output = Self;
    fn sub(self, other: Self) -> Self {
        Self(self.0 - other.0, self.1 - other.1)
    }
}

impl Neg for Vec2 {
    type Output = Self;
    fn neg(self) -> Self {
        Self(-self.0, -self.1)
    }
}

impl Vec2 {
    pub const ZERO: Self = Self(0.0, 0.0);

    pub fn scale(self, s: f64) -> Self {
        Self(self.0 * s, self.1 * s)
    }

    pub fn dot(self, other: Self) -> f64 {
        self.0 * other.0 + self.1 * other.1
    }

    pub fn cross(self, other: Self) -> f64 {
        self.0 * other.1 - self.1 * other.0
    }

    pub fn norm_sq(self) -> f64 {
        self.dot(self)
    }

    pub fn norm(self) -> f64 {
        self.norm_sq().sqrt()
    }

    pub fn is_finite(self) -> bool {
        self.0.is_finite() && self.1.is_finite()
    }
}

/// 3D Euclidean vector / point.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Vec3(pub f64, pub f64, pub f64);

impl Add for Vec3 {
    type Output = Self;
    fn add(self, other: Self) -> Self {
        Self(self.0 + other.0, self.1 + other.1, self.2 + other.2)
    }
}

impl Sub for Vec3 {
    type Output = Self;
    fn sub(self, other: Self) -> Self {
        Self(self.0 - other.0, self.1 - other.1, self.2 - other.2)
    }
}

impl Neg for Vec3 {
    type Output = Self;
    fn neg(self) -> Self {
        Self(-self.0, -self.1, -self.2)
    }
}

impl Vec3 {
    pub const ZERO: Self = Self(0.0, 0.0, 0.0);

    pub fn scale(self, s: f64) -> Self {
        Self(self.0 * s, self.1 * s, self.2 * s)
    }

    pub fn dot(self, other: Self) -> f64 {
        self.0 * other.0 + self.1 * other.1 + self.2 * other.2
    }

    pub fn cross(self, other: Self) -> Self {
        Self(
            self.1 * other.2 - self.2 * other.1,
            self.2 * other.0 - self.0 * other.2,
            self.0 * other.1 - self.1 * other.0,
        )
    }

    pub fn norm_sq(self) -> f64 {
        self.dot(self)
    }

    pub fn norm(self) -> f64 {
        self.norm_sq().sqrt()
    }

    pub fn normalized(self) -> Option<Self> {
        let n = self.norm();
        if n > 1e-15 && n.is_finite() {
            Some(self.scale(1.0 / n))
        } else {
            None
        }
    }

    pub fn lerp(self, other: Self, t: f64) -> Self {
        Self(
            self.0 + (other.0 - self.0) * t,
            self.1 + (other.1 - self.1) * t,
            self.2 + (other.2 - self.2) * t,
        )
    }

    pub fn dist_sq(self, other: Self) -> f64 {
        self.sub(other).norm_sq()
    }

    pub fn dist(self, other: Self) -> f64 {
        self.dist_sq(other).sqrt()
    }

    pub fn is_finite(self) -> bool {
        self.0.is_finite() && self.1.is_finite() && self.2.is_finite()
    }
}

/// Signed area of a 2D polygon (positive for CCW, negative for CW).
pub fn polygon_signed_area_2d(pts: &[Vec2]) -> f64 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let next = (i + 1) % n;
        if let (Some(a), Some(b)) = (pts.get(i), pts.get(next)) {
            sum += a.0 * b.1 - b.0 * a.1;
        }
    }
    0.5 * sum
}

fn point_in_triangle_2d(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> bool {
    let eps = 1e-11;
    let c1 = b.sub(a).cross(p.sub(a));
    let c2 = c.sub(b).cross(p.sub(b));
    let c3 = a.sub(c).cross(p.sub(c));
    c1 >= -eps && c2 >= -eps && c3 >= -eps
}

/// Triangulate a simple closed 2D polygon (assumed CCW) via ear-clipping.
/// Returns triangle index triples into `pts`, guaranteed CCW.
pub fn triangulate_polygon_2d(pts: &[Vec2]) -> CadResult<Vec<[usize; 3]>> {
    let n = pts.len();
    if n < 3 {
        return Err(CadError::InvalidProfile(
            "polygon must have at least 3 vertices".to_string(),
        ));
    }
    let area = polygon_signed_area_2d(pts);
    if !area.is_finite() || area.abs() < 1e-12 {
        return Err(CadError::InvalidProfile(
            "polygon has zero or non-finite area".to_string(),
        ));
    }

    // Work on CCW index ring
    let mut ring: Vec<usize> = if area > 0.0 {
        (0..n).collect()
    } else {
        (0..n).rev().collect()
    };

    let mut triangles = Vec::with_capacity(n.saturating_sub(2));
    let mut guard = 0usize;
    let max_iters = n * n + 8;

    while ring.len() > 3 {
        guard += 1;
        if guard > max_iters {
            return Err(CadError::InvalidProfile(
                "ear-clipping failed (possibly self-intersecting polygon)".to_string(),
            ));
        }

        let m = ring.len();
        let mut clipped = false;

        for i in 0..m {
            let prev_idx = (i + m - 1) % m;
            let next_idx = (i + 1) % m;
            let (Some(&ia), Some(&ib), Some(&ic)) =
                (ring.get(prev_idx), ring.get(i), ring.get(next_idx))
            else {
                continue;
            };
            let (Some(&a), Some(&b), Some(&c)) = (pts.get(ia), pts.get(ib), pts.get(ic)) else {
                continue;
            };

            // Must be strictly convex corner (CCW)
            let cross = b.sub(a).cross(c.sub(a));
            if cross <= 1e-12 {
                continue;
            }

            // Check no other vertex lies inside triangle (a, b, c)
            let mut contains_other = false;
            for (j, &id) in ring.iter().enumerate() {
                if j == prev_idx || j == i || j == next_idx {
                    continue;
                }
                if let Some(&p) = pts.get(id) {
                    if p.sub(a).norm_sq() < 1e-18
                        || p.sub(b).norm_sq() < 1e-18
                        || p.sub(c).norm_sq() < 1e-18
                    {
                        continue;
                    }
                    if point_in_triangle_2d(p, a, b, c) {
                        contains_other = true;
                        break;
                    }
                }
            }

            if !contains_other {
                triangles.push([ia, ib, ic]);
                ring.remove(i);
                clipped = true;
                break;
            }
        }

        if !clipped {
            // Handle collinear vertex gracefully if present
            let mut removed_collinear = false;
            for i in 0..m {
                let prev_idx = (i + m - 1) % m;
                let next_idx = (i + 1) % m;
                if let (Some(&ia), Some(&ib), Some(&ic)) =
                    (ring.get(prev_idx), ring.get(i), ring.get(next_idx))
                {
                    if let (Some(&a), Some(&b), Some(&c)) = (pts.get(ia), pts.get(ib), pts.get(ic))
                    {
                        if b.sub(a).cross(c.sub(a)).abs() <= 1e-11 {
                            ring.remove(i);
                            removed_collinear = true;
                            break;
                        }
                    }
                }
            }
            if !removed_collinear {
                return Err(CadError::InvalidProfile(
                    "could not find valid ear (possibly self-intersecting polygon)".to_string(),
                ));
            }
        }
    }

    if ring.len() == 3 {
        if let (Some(&ia), Some(&ib), Some(&ic)) = (ring.first(), ring.get(1), ring.get(2)) {
            if let (Some(&a), Some(&b), Some(&c)) = (pts.get(ia), pts.get(ib), pts.get(ic)) {
                if b.sub(a).cross(c.sub(a)).abs() > 1e-14 {
                    triangles.push([ia, ib, ic]);
                }
            }
        }
    }

    if triangles.is_empty() {
        return Err(CadError::InvalidProfile(
            "triangulation produced zero triangles".to_string(),
        ));
    }

    Ok(triangles)
}

/// Exact distance from 3D point `p` to triangle `(a, b, c)`.
/// Standard Voronoi-region method (Ericson, Real-Time Collision Detection).
pub fn point_to_triangle_dist_sq(p: Vec3, a: Vec3, b: Vec3, c: Vec3) -> f64 {
    let ab = b.sub(a);
    let ac = c.sub(a);
    let ap = p.sub(a);

    let d1 = ab.dot(ap);
    let d2 = ac.dot(ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return p.dist_sq(a);
    }

    let bp = p.sub(b);
    let d3 = ab.dot(bp);
    let d4 = ac.dot(bp);
    if d3 >= 0.0 && d4 <= d3 {
        return p.dist_sq(b);
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let denom = d1 - d3;
        let v = if denom.abs() > 1e-15 { d1 / denom } else { 0.0 };
        let closest = a.add(ab.scale(v));
        return p.dist_sq(closest);
    }

    let cp = p.sub(c);
    let d5 = ab.dot(cp);
    let d6 = ac.dot(cp);
    if d6 >= 0.0 && d5 <= d6 {
        return p.dist_sq(c);
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let denom = d2 - d6;
        let w = if denom.abs() > 1e-15 { d2 / denom } else { 0.0 };
        let closest = a.add(ac.scale(w));
        return p.dist_sq(closest);
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let denom = (d4 - d3) + (d5 - d6);
        let w = if denom.abs() > 1e-15 {
            (d4 - d3) / denom
        } else {
            0.0
        };
        let closest = b.add(c.sub(b).scale(w));
        return p.dist_sq(closest);
    }

    let denom_sum = va + vb + vc;
    if denom_sum.abs() <= 1e-15 {
        return p.dist_sq(a);
    }
    let denom = 1.0 / denom_sum;
    let v = vb * denom;
    let w = vc * denom;
    let closest = a.add(ab.scale(v)).add(ac.scale(w));
    p.dist_sq(closest)
}

/// Solve a dense linear system `A x = b` (`n x n`) using Gaussian elimination with partial pivoting.
/// Returns `None` if singular.
pub fn solve_linear_system(a: &[Vec<f64>], b: &[f64]) -> Option<Vec<f64>> {
    let n = b.len();
    if n == 0 || a.len() != n {
        return Some(Vec::new());
    }
    let mut aug: Vec<Vec<f64>> = Vec::with_capacity(n);
    for i in 0..n {
        let row = a.get(i)?;
        if row.len() != n {
            return None;
        }
        let mut r = Vec::with_capacity(n + 1);
        r.extend_from_slice(row);
        r.push(*b.get(i)?);
        aug.push(r);
    }

    for col in 0..n {
        // Partial pivoting
        let mut pivot_row = col;
        let mut max_val = aug
            .get(col)
            .and_then(|r| r.get(col))
            .map(|v| v.abs())
            .unwrap_or(0.0);
        for row in (col + 1)..n {
            let val = aug
                .get(row)
                .and_then(|r| r.get(col))
                .map(|v| v.abs())
                .unwrap_or(0.0);
            if val > max_val {
                max_val = val;
                pivot_row = row;
            }
        }
        if max_val < 1e-15 || !max_val.is_finite() {
            return None;
        }
        if pivot_row != col {
            aug.swap(col, pivot_row);
        }

        let pivot = *aug.get(col)?.get(col)?;
        let pivot_snapshot: Vec<f64> = aug.get(col)?.clone();

        for row in (col + 1)..n {
            let factor = *aug.get(row)?.get(col)? / pivot;
            if factor == 0.0 {
                continue;
            }
            let target_row = aug.get_mut(row)?;
            for (k, &pv) in pivot_snapshot.iter().enumerate().skip(col) {
                if let Some(cell) = target_row.get_mut(k) {
                    *cell -= factor * pv;
                }
            }
        }
    }

    // Back substitution
    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        let row = aug.get(i)?;
        let mut sum = *row.get(n)?;
        for j in (i + 1)..n {
            sum -= (*row.get(j)?) * (*x.get(j)?);
        }
        let diag = *row.get(i)?;
        if diag.abs() < 1e-15 {
            return None;
        }
        let val = sum / diag;
        if !val.is_finite() {
            return None;
        }
        if let Some(slot) = x.get_mut(i) {
            *slot = val;
        }
    }
    Some(x)
}

/// Compute numerical rank of an `m x n` matrix via Gaussian elimination with full pivoting.
pub fn numerical_rank(matrix: &[Vec<f64>], tol: f64) -> usize {
    let m = matrix.len();
    if m == 0 {
        return 0;
    }
    let n = matrix.first().map(|r| r.len()).unwrap_or(0);
    if n == 0 {
        return 0;
    }

    let mut a: Vec<Vec<f64>> = matrix.to_vec();
    let mut max_entry = 0.0f64;
    for row in &a {
        for &v in row {
            if v.is_finite() {
                max_entry = max_entry.max(v.abs());
            }
        }
    }
    if max_entry <= 1e-15 {
        return 0;
    }
    let threshold = tol * max_entry;

    let mut rank = 0usize;
    let max_rank = m.min(n);
    for k in 0..max_rank {
        let mut best_r = k;
        let mut best_c = k;
        let mut best_val = 0.0f64;
        for (r, row) in a.iter().enumerate().skip(k) {
            for (c, &val) in row.iter().enumerate().skip(k) {
                let av = val.abs();
                if av > best_val {
                    best_val = av;
                    best_r = r;
                    best_c = c;
                }
            }
        }
        if best_val <= threshold {
            break;
        }
        if best_r != k {
            a.swap(k, best_r);
        }
        if best_c != k {
            for row in &mut a {
                if k < row.len() && best_c < row.len() {
                    row.swap(k, best_c);
                }
            }
        }

        let pivot = a.get(k).and_then(|r| r.get(k)).copied().unwrap_or(0.0);
        if pivot.abs() <= threshold {
            break;
        }
        let pivot_row: Vec<f64> = a.get(k).cloned().unwrap_or_default();
        for r in (k + 1)..m {
            let factor = a.get(r).and_then(|row| row.get(k)).copied().unwrap_or(0.0) / pivot;
            if let Some(target_row) = a.get_mut(r) {
                for (c, &pv) in pivot_row.iter().enumerate().skip(k) {
                    if let Some(cell) = target_row.get_mut(c) {
                        *cell -= factor * pv;
                    }
                }
            }
        }
        rank += 1;
    }

    rank
}

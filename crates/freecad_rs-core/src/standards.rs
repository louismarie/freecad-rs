use crate::error::{CadError, CadResult};
use crate::math::{Vec2, Vec3};
use crate::mesh::{analyze_mesh, TriangleMesh};
use crate::primitives::{make_sphere, rotate_mesh, translate_mesh};
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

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

/// Build a guaranteed-watertight 3D extruded solid or twisted helical solid from a star-shaped
/// 2D outer contour (monotonically increasing polar angle) with optional concentric circular bore.
fn build_polar_ring_solid(
    outer_profile: &[Vec2],
    bore_radius: f64,
    height: f64,
    total_twist_rad: f64,
    z_slices: usize,
) -> CadResult<TriangleMesh> {
    let n = outer_profile.len();
    if n < 3 {
        return Err(CadError::InvalidProfile(
            "polar ring profile requires at least 3 points".to_string(),
        ));
    }
    validate_positive("height", height)?;
    let slices = z_slices.max(1);
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();

    if bore_radius <= 1e-12 {
        // Solid genus-0 gear/part (Euler = 2)
        vertices.push(Vec3(0.0, 0.0, 0.0)); // 0: bottom center
        vertices.push(Vec3(0.0, 0.0, height)); // 1: top center

        for s in 0..=slices {
            let frac = (s as f64) / (slices as f64);
            let z = height * frac;
            let twist = total_twist_rad * frac;
            let (st, ct) = twist.sin_cos();
            for p in outer_profile {
                let x = p.0 * ct - p.1 * st;
                let y = p.0 * st + p.1 * ct;
                vertices.push(Vec3(x, y, z));
            }
        }

        let ring_v = |s: usize, i: usize| -> usize { 2 + s * n + (i % n) };

        // Bottom cap (outward -Z -> CW from +Z)
        for i in 0..n {
            triangles.push([0, ring_v(0, i + 1), ring_v(0, i)]);
        }
        // Top cap (outward +Z -> CCW from +Z)
        for i in 0..n {
            triangles.push([1, ring_v(slices, i), ring_v(slices, i + 1)]);
        }
        // Side walls
        for s in 0..slices {
            for i in 0..n {
                let b0 = ring_v(s, i);
                let b1 = ring_v(s, i + 1);
                let t1 = ring_v(s + 1, i + 1);
                let t0 = ring_v(s + 1, i);
                triangles.push([b0, b1, t1]);
                triangles.push([b0, t1, t0]);
            }
        }
    } else {
        // Bored genus-1 gear/part (Euler = 0) with exact angle-matched inner & outer rings
        let mut angles = Vec::with_capacity(n);
        for p in outer_profile {
            let r = p.0.hypot(p.1);
            if r <= bore_radius + 1e-6 {
                return Err(CadError::InvalidParameter {
                    name: "bore_diameter".to_string(),
                    reason: format!(
                        "bore radius ({bore_radius:.4}) must be strictly smaller than minimum profile radius ({r:.4})"
                    ),
                });
            }
            angles.push(p.1.atan2(p.0));
        }

        // Outer rings: slices + 1 rings of n vertices
        for s in 0..=slices {
            let frac = (s as f64) / (slices as f64);
            let z = height * frac;
            let twist = total_twist_rad * frac;
            let (st, ct) = twist.sin_cos();
            for p in outer_profile {
                let x = p.0 * ct - p.1 * st;
                let y = p.0 * st + p.1 * ct;
                vertices.push(Vec3(x, y, z));
            }
        }
        let inner_base = (slices + 1) * n;
        for s in 0..=slices {
            let frac = (s as f64) / (slices as f64);
            let z = height * frac;
            let twist = total_twist_rad * frac;
            for &ang in &angles {
                let a = ang + twist;
                vertices.push(Vec3(bore_radius * a.cos(), bore_radius * a.sin(), z));
            }
        }

        let outer_v = |s: usize, i: usize| -> usize { s * n + (i % n) };
        let inner_v = |s: usize, i: usize| -> usize { inner_base + s * n + (i % n) };

        // Bottom annular cap (outward -Z)
        for i in 0..n {
            let o0 = outer_v(0, i);
            let o1 = outer_v(0, i + 1);
            let i0 = inner_v(0, i);
            let i1 = inner_v(0, i + 1);
            triangles.push([i0, o1, o0]);
            triangles.push([i0, i1, o1]);
        }
        // Top annular cap (outward +Z)
        for i in 0..n {
            let o0 = outer_v(slices, i);
            let o1 = outer_v(slices, i + 1);
            let i0 = inner_v(slices, i);
            let i1 = inner_v(slices, i + 1);
            triangles.push([i0, o0, o1]);
            triangles.push([i0, o1, i1]);
        }
        // Outer wall (outward)
        for s in 0..slices {
            for i in 0..n {
                let b0 = outer_v(s, i);
                let b1 = outer_v(s, i + 1);
                let t1 = outer_v(s + 1, i + 1);
                let t0 = outer_v(s + 1, i);
                triangles.push([b0, b1, t1]);
                triangles.push([b0, t1, t0]);
            }
        }
        // Inner bore wall (inward toward Z axis)
        for s in 0..slices {
            for i in 0..n {
                let b0 = inner_v(s, i);
                let b1 = inner_v(s, i + 1);
                let t1 = inner_v(s + 1, i + 1);
                let t0 = inner_v(s + 1, i);
                triangles.push([b0, t1, b1]);
                triangles.push([b0, t0, t1]);
            }
        }
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

/// Merge multiple disjoint watertight meshes into one compound `TriangleMesh`.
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

/// Build a watertight annular ring (cylinder with concentric through-hole) along Z `[z0, z1]`.
fn build_annular_cylinder(
    r_inner: f64,
    r_outer: f64,
    z0: f64,
    z1: f64,
    segments: usize,
) -> CadResult<TriangleMesh> {
    let seg = segments.max(12);
    if !r_inner.is_finite() || !r_outer.is_finite() || r_inner <= 0.0 || r_outer <= r_inner + 1e-6 {
        return Err(CadError::InvalidParameter {
            name: "annular_radii".to_string(),
            reason: "must satisfy 0 < r_inner < r_outer".to_string(),
        });
    }
    if !z0.is_finite() || !z1.is_finite() || z1 <= z0 + 1e-9 {
        return Err(CadError::InvalidParameter {
            name: "annular_height".to_string(),
            reason: "must satisfy z1 > z0".to_string(),
        });
    }
    let mut profile = Vec::with_capacity(seg);
    for i in 0..seg {
        let a = 2.0 * PI * (i as f64) / (seg as f64);
        profile.push(Vec2(r_outer * a.cos(), r_outer * a.sin()));
    }
    let m = build_polar_ring_solid(&profile, r_inner, z1 - z0, 0.0, 1)?;
    if z0.abs() > 1e-12 {
        Ok(translate_mesh(m, 0.0, 0.0, z0))
    } else {
        Ok(m)
    }
}

// ============================================================================
// 1. ISO 21771 Parametric Involute Spur & Helical Gears
// ============================================================================

/// Parametric ISO 21771 involute spur or helical gear specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct InvoluteGearSpec {
    /// Normal module `m_n` (mm).
    pub module_mm: f64,
    /// Number of teeth `z` (`>= 6`).
    pub teeth: u32,
    /// Normal pressure angle `alpha_n` in degrees (standard ISO 21771 = `20.0`).
    #[serde(default = "default_pressure_angle_deg")]
    pub pressure_angle_deg: f64,
    /// Face width `b` (mm).
    pub face_width_mm: f64,
    /// Helix angle `beta` in degrees (`0.0` for spur gear; positive = right-hand, negative = left-hand).
    #[serde(default)]
    pub helix_angle_deg: f64,
    /// Profile shift coefficient `x` (default `0.0`).
    #[serde(default)]
    pub profile_shift: f64,
    /// Optional center bore diameter (mm, `0.0` for solid gear).
    #[serde(default)]
    pub bore_diameter_mm: f64,
    /// Circumferential backlash allowance at pitch circle (mm, default `0.0`).
    #[serde(default)]
    pub backlash_mm: f64,
    /// Involute flank discretization points per flank (default `6`).
    #[serde(default = "default_flank_points")]
    pub flank_points: usize,
}

fn default_pressure_angle_deg() -> f64 {
    20.0
}

fn default_flank_points() -> usize {
    6
}

/// Exact ISO 21771 gear geometry metrics.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct InvoluteGearMetrics {
    pub module_normal_mm: f64,
    pub module_transverse_mm: f64,
    pub teeth: u32,
    pub pressure_angle_normal_deg: f64,
    pub pressure_angle_transverse_deg: f64,
    pub helix_angle_deg: f64,
    pub face_width_mm: f64,
    pub pitch_diameter_mm: f64,
    pub base_diameter_mm: f64,
    pub tip_diameter_mm: f64,
    pub root_diameter_mm: f64,
    pub addendum_mm: f64,
    pub dedendum_mm: f64,
    pub circular_pitch_mm: f64,
    pub tooth_thickness_pitch_mm: f64,
    pub bore_diameter_mm: f64,
    pub helix_twist_deg: f64,
    pub profile_points: usize,
}

/// Generated ISO 21771 involute gear solid and metrics.
#[derive(Debug, Clone)]
pub struct InvoluteGearResult {
    pub metrics: InvoluteGearMetrics,
    pub profile_2d: Vec<Vec2>,
    pub mesh: TriangleMesh,
}

/// Meshing pair verification report for two ISO 21771 involute gears.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct GearPairMeshReport {
    pub gear1: InvoluteGearMetrics,
    pub gear2: InvoluteGearMetrics,
    pub center_distance_mm: f64,
    pub gear_ratio: f64,
    /// Transverse contact ratio `epsilon_alpha` (ISO 21771; `>= 1.2` recommended for smooth meshing).
    pub transverse_contact_ratio: f64,
    /// Axial overlap ratio `epsilon_beta` (`0` for spur gears, `> 0` for helical gears).
    pub overlap_contact_ratio: f64,
    /// Total contact ratio `epsilon_gamma = epsilon_alpha + epsilon_beta`.
    pub total_contact_ratio: f64,
    /// Radial tip-to-root bottom clearance `min(a - r_a1 - r_f2, a - r_a2 - r_f1)` (mm).
    pub radial_clearance_mm: f64,
    /// Phase angle applied to gear 2 (degrees) so gear 1 tooth meshes into gear 2 tooth space.
    pub gear2_phase_deg: f64,
    /// True when the 3D positioned meshes have zero solid triangle-triangle intersection.
    pub collision_free: bool,
    /// Number of penetrating triangle pairs found during 3D collision check (0 when collision-free).
    pub intersecting_triangle_pairs: usize,
    /// True when both gears are watertight, contact ratio > 1.0, clearance > 0, and collision-free.
    pub mesh_valid: bool,
}

fn involute(alpha_rad: f64) -> f64 {
    alpha_rad.tan() - alpha_rad
}

impl InvoluteGearSpec {
    pub fn validate(&self) -> CadResult<()> {
        validate_positive("module_mm", self.module_mm)?;
        validate_positive("face_width_mm", self.face_width_mm)?;
        validate_non_negative("bore_diameter_mm", self.bore_diameter_mm)?;
        validate_non_negative("backlash_mm", self.backlash_mm)?;
        if self.teeth < 6 || self.teeth > 400 {
            return Err(CadError::InvalidParameter {
                name: "teeth".to_string(),
                reason: "must be in 6..=400".to_string(),
            });
        }
        if !self.pressure_angle_deg.is_finite()
            || self.pressure_angle_deg < 10.0
            || self.pressure_angle_deg > 35.0
        {
            return Err(CadError::InvalidParameter {
                name: "pressure_angle_deg".to_string(),
                reason: "must be in [10.0, 35.0] degrees".to_string(),
            });
        }
        if !self.helix_angle_deg.is_finite() || self.helix_angle_deg.abs() > 45.0 {
            return Err(CadError::InvalidParameter {
                name: "helix_angle_deg".to_string(),
                reason: "must be in [-45.0, 45.0] degrees".to_string(),
            });
        }
        if !self.profile_shift.is_finite() || self.profile_shift < -0.5 || self.profile_shift > 1.0
        {
            return Err(CadError::InvalidParameter {
                name: "profile_shift".to_string(),
                reason: "must be in [-0.5, 1.0]".to_string(),
            });
        }
        let beta = self.helix_angle_deg.to_radians();
        let m_t = self.module_mm / beta.cos();
        if self.backlash_mm >= 0.4 * m_t {
            return Err(CadError::InvalidParameter {
                name: "backlash_mm".to_string(),
                reason: "must be < 0.4 * transverse module".to_string(),
            });
        }
        let d_p = (self.teeth as f64) * m_t;
        let d_f = d_p - 2.0 * self.module_mm * (1.25 - self.profile_shift);
        if d_f <= 0.2 * self.module_mm {
            return Err(CadError::InvalidGeometry(
                "root diameter is non-positive for chosen teeth/module/profile shift".to_string(),
            ));
        }
        if self.bore_diameter_mm > 0.0 && self.bore_diameter_mm >= d_f - 0.1 * self.module_mm {
            return Err(CadError::InvalidParameter {
                name: "bore_diameter_mm".to_string(),
                reason: format!(
                    "bore ({:.3} mm) must be smaller than root diameter ({d_f:.3} mm)",
                    self.bore_diameter_mm
                ),
            });
        }
        Ok(())
    }

    /// Compute exact ISO 21771 involute gear metrics.
    pub fn compute_metrics(&self) -> CadResult<InvoluteGearMetrics> {
        self.validate()?;
        let z = self.teeth as f64;
        let m_n = self.module_mm;
        let alpha_n = self.pressure_angle_deg.to_radians();
        let beta = self.helix_angle_deg.to_radians();
        let m_t = m_n / beta.cos();
        let alpha_t = (alpha_n.tan() / beta.cos()).atan();

        let pitch_d = z * m_t;
        let base_d = pitch_d * alpha_t.cos();
        let addendum = m_n * (1.0 + self.profile_shift);
        let dedendum = m_n * (1.25 - self.profile_shift);
        let tip_d = pitch_d + 2.0 * addendum;
        let root_d = pitch_d - 2.0 * dedendum;
        let circular_pitch = PI * m_t;
        let tooth_thickness =
            m_t * (PI * 0.5 + 2.0 * self.profile_shift * alpha_n.tan()) - self.backlash_mm;
        let helix_twist_rad = self.face_width_mm * beta.tan() / (pitch_d * 0.5);

        Ok(InvoluteGearMetrics {
            module_normal_mm: m_n,
            module_transverse_mm: m_t,
            teeth: self.teeth,
            pressure_angle_normal_deg: self.pressure_angle_deg,
            pressure_angle_transverse_deg: alpha_t.to_degrees(),
            helix_angle_deg: self.helix_angle_deg,
            face_width_mm: self.face_width_mm,
            pitch_diameter_mm: pitch_d,
            base_diameter_mm: base_d,
            tip_diameter_mm: tip_d,
            root_diameter_mm: root_d,
            addendum_mm: addendum,
            dedendum_mm: dedendum,
            circular_pitch_mm: circular_pitch,
            tooth_thickness_pitch_mm: tooth_thickness,
            bore_diameter_mm: self.bore_diameter_mm,
            helix_twist_deg: helix_twist_rad.to_degrees(),
            profile_points: 0,
        })
    }

    /// Generate the exact star-shaped 2D involute tooth contour and watertight 3D gear mesh.
    pub fn build(&self) -> CadResult<InvoluteGearResult> {
        let mut metrics = self.compute_metrics()?;
        let z = self.teeth as usize;
        let zf = self.teeth as f64;
        let pitch_angle = 2.0 * PI / zf;
        let half_slot = PI / zf;

        let r_p = metrics.pitch_diameter_mm * 0.5;
        let r_b = metrics.base_diameter_mm * 0.5;
        let r_a = metrics.tip_diameter_mm * 0.5;
        let r_f = metrics.root_diameter_mm * 0.5;
        let alpha_t = metrics.pressure_angle_transverse_deg.to_radians();

        let half_pitch_angle = (metrics.tooth_thickness_pitch_mm / (2.0 * r_p)).max(1e-4);
        let half_base_angle = half_pitch_angle + involute(alpha_t);

        let flank_steps = self.flank_points.clamp(3, 24);
        let r_start = r_b.max(r_f);

        // Compute involute sample radii and angular offsets from tooth centerline
        let mut flank_samples: Vec<(f64, f64)> = Vec::with_capacity(flank_steps + 1);
        for s in 0..=flank_steps {
            let frac = (s as f64) / (flank_steps as f64);
            let r = r_start + (r_a - r_start) * frac;
            let phi = (r_b / r).clamp(-1.0, 1.0).acos();
            let ang_from_center = (half_base_angle - involute(phi)).max(1e-4);
            flank_samples.push((r, ang_from_center));
        }

        // Clamp root flank angle strictly inside the tooth sector (-half_slot, +half_slot)
        let root_angle_limit = half_slot * 0.96;
        let root_flank_ang = flank_samples
            .first()
            .map(|&(_, a)| a.min(root_angle_limit))
            .unwrap_or(half_pitch_angle.min(root_angle_limit));

        let mut profile = Vec::with_capacity(z * (2 * flank_steps + 6));
        for k in 0..z {
            let tc = (k as f64) * pitch_angle;
            // 1. Mid-root point before tooth k
            let a_mid_root = tc - half_slot;
            profile.push(Vec2(r_f * a_mid_root.cos(), r_f * a_mid_root.sin()));

            // 2. Root fillet transition to base circle if r_f < r_b
            if r_f < r_b - 1e-6 {
                let a_root_right = tc - root_flank_ang;
                if a_root_right > a_mid_root + 1e-6 {
                    profile.push(Vec2(r_f * a_root_right.cos(), r_f * a_root_right.sin()));
                }
            }

            // 3. Ascending involute flank (bottom -> tip)
            let mut prev_a = a_mid_root;
            for &(r, ang_off) in &flank_samples {
                let a = tc - ang_off.min(root_angle_limit);
                let a_safe = if a <= prev_a + 1e-7 { prev_a + 1e-7 } else { a };
                profile.push(Vec2(r * a_safe.cos(), r * a_safe.sin()));
                prev_a = a_safe;
            }

            // 4. Tip center point (keeps tip arc crisp)
            if tc > prev_a + 1e-6 {
                profile.push(Vec2(r_a * tc.cos(), r_a * tc.sin()));
                prev_a = tc;
            }

            // 5. Descending involute flank (tip -> bottom)
            for &(r, ang_off) in flank_samples.iter().rev() {
                let a = tc + ang_off.min(root_angle_limit);
                let a_safe = if a <= prev_a + 1e-7 { prev_a + 1e-7 } else { a };
                profile.push(Vec2(r * a_safe.cos(), r * a_safe.sin()));
                prev_a = a_safe;
            }

            // 6. Root transition after tooth k if r_f < r_b
            if r_f < r_b - 1e-6 {
                let a_root_left = (tc + root_flank_ang).max(prev_a + 1e-7);
                let next_mid = tc + half_slot;
                if a_root_left < next_mid - 1e-6 {
                    profile.push(Vec2(r_f * a_root_left.cos(), r_f * a_root_left.sin()));
                }
            }
        }

        metrics.profile_points = profile.len();

        let twist_rad = metrics.helix_twist_deg.to_radians();
        let z_slices = if twist_rad.abs() < 1e-7 {
            1
        } else {
            ((twist_rad.abs().to_degrees() / 4.0).ceil() as usize).clamp(8, 32)
        };

        let mesh = build_polar_ring_solid(
            &profile,
            self.bore_diameter_mm * 0.5,
            self.face_width_mm,
            twist_rad,
            z_slices,
        )?;

        Ok(InvoluteGearResult {
            metrics,
            profile_2d: profile,
            mesh,
        })
    }
}

/// Fast exact 3D Möller-style triangle-triangle strict piercing check (for non-coplanar interior intersections).
fn tri_aabb(m: &TriangleMesh, t: [usize; 3]) -> ([f64; 3], [f64; 3]) {
    let a = m.vertices.get(t[0]).copied().unwrap_or(Vec3::ZERO);
    let b = m.vertices.get(t[1]).copied().unwrap_or(Vec3::ZERO);
    let c = m.vertices.get(t[2]).copied().unwrap_or(Vec3::ZERO);
    (
        [
            a.0.min(b.0).min(c.0),
            a.1.min(b.1).min(c.1),
            a.2.min(b.2).min(c.2),
        ],
        [
            a.0.max(b.0).max(c.0),
            a.1.max(b.1).max(c.1),
            a.2.max(b.2).max(c.2),
        ],
    )
}

fn aabb_overlaps(min_a: [f64; 3], max_a: [f64; 3], min_b: [f64; 3], max_b: [f64; 3]) -> bool {
    let eps = 1e-7;
    min_a[0] <= max_b[0] - eps
        && max_a[0] >= min_b[0] + eps
        && min_a[1] <= max_b[1] - eps
        && max_a[1] >= min_b[1] + eps
        && min_a[2] <= max_b[2] - eps
        && max_a[2] >= min_b[2] + eps
}

/// Test whether open segment `(p0, p1)` strictly pierces the interior of triangle `(a, b, c)`.
fn segment_pierces_triangle(p0: Vec3, p1: Vec3, a: Vec3, b: Vec3, c: Vec3) -> bool {
    let dir = p1 - p0;
    let e1 = b - a;
    let e2 = c - a;
    let h = dir.cross(e2);
    let det = e1.dot(h);
    if det.abs() < 1e-12 {
        return false;
    }
    let inv_det = 1.0 / det;
    let s = p0 - a;
    let u = inv_det * s.dot(h);
    let eps = 1e-5;
    if u <= eps || u >= 1.0 - eps {
        return false;
    }
    let q = s.cross(e1);
    let v = inv_det * dir.dot(q);
    if v <= eps || u + v >= 1.0 - eps {
        return false;
    }
    let t = inv_det * e2.dot(q);
    t > eps && t < 1.0 - eps
}

fn triangles_strictly_intersect(
    a0: Vec3,
    a1: Vec3,
    a2: Vec3,
    b0: Vec3,
    b1: Vec3,
    b2: Vec3,
) -> bool {
    for (p0, p1) in [(a0, a1), (a1, a2), (a2, a0)] {
        if segment_pierces_triangle(p0, p1, b0, b1, b2) {
            return true;
        }
    }
    for (p0, p1) in [(b0, b1), (b1, b2), (b2, b0)] {
        if segment_pierces_triangle(p0, p1, a0, a1, a2) {
            return true;
        }
    }
    false
}

/// Count strictly intersecting triangle pairs between two 3D meshes using AABB broadphase pruning.
pub fn count_mesh_triangle_collisions(mesh_a: &TriangleMesh, mesh_b: &TriangleMesh) -> usize {
    let ma = analyze_mesh(mesh_a);
    let mb = analyze_mesh(mesh_b);
    if !aabb_overlaps(ma.bbox_min, ma.bbox_max, mb.bbox_min, mb.bbox_max) {
        return 0;
    }

    // Collect only triangles intersecting the mutual overlap AABB
    let ov_min = [
        ma.bbox_min[0].max(mb.bbox_min[0]),
        ma.bbox_min[1].max(mb.bbox_min[1]),
        ma.bbox_min[2].max(mb.bbox_min[2]),
    ];
    let ov_max = [
        ma.bbox_max[0].min(mb.bbox_max[0]),
        ma.bbox_max[1].min(mb.bbox_max[1]),
        ma.bbox_max[2].min(mb.bbox_max[2]),
    ];

    let mut tris_a = Vec::new();
    for &t in &mesh_a.triangles {
        let (bmin, bmax) = tri_aabb(mesh_a, t);
        if aabb_overlaps(bmin, bmax, ov_min, ov_max) {
            tris_a.push((t, bmin, bmax));
        }
    }
    let mut tris_b = Vec::new();
    for &t in &mesh_b.triangles {
        let (bmin, bmax) = tri_aabb(mesh_b, t);
        if aabb_overlaps(bmin, bmax, ov_min, ov_max) {
            tris_b.push((t, bmin, bmax));
        }
    }

    let mut hits = 0usize;
    for &(ta, min_a, max_a) in &tris_a {
        let (Some(&a0), Some(&a1), Some(&a2)) = (
            mesh_a.vertices.get(ta[0]),
            mesh_a.vertices.get(ta[1]),
            mesh_a.vertices.get(ta[2]),
        ) else {
            continue;
        };
        for &(tb, min_b, max_b) in &tris_b {
            if !aabb_overlaps(min_a, max_a, min_b, max_b) {
                continue;
            }
            let (Some(&b0), Some(&b1), Some(&b2)) = (
                mesh_b.vertices.get(tb[0]),
                mesh_b.vertices.get(tb[1]),
                mesh_b.vertices.get(tb[2]),
            ) else {
                continue;
            };
            if triangles_strictly_intersect(a0, a1, a2, b0, b1, b2) {
                hits += 1;
            }
        }
    }
    hits
}

/// Analyze and verify an external meshing pair of ISO 21771 involute gears (center distance,
/// contact ratio `epsilon_alpha`, radial clearance, and 3D collision-free meshing).
pub fn analyze_gear_mesh_pair(
    spec1: &InvoluteGearSpec,
    spec2: &InvoluteGearSpec,
) -> CadResult<(GearPairMeshReport, TriangleMesh, TriangleMesh)> {
    let g1 = spec1.build()?;
    let g2 = spec2.build()?;

    if (spec1.module_mm - spec2.module_mm).abs() > 1e-6 {
        return Err(CadError::InvalidParameter {
            name: "module_mm".to_string(),
            reason: "meshing gears must have identical normal module".to_string(),
        });
    }
    if (spec1.pressure_angle_deg - spec2.pressure_angle_deg).abs() > 1e-6 {
        return Err(CadError::InvalidParameter {
            name: "pressure_angle_deg".to_string(),
            reason: "meshing gears must have identical pressure angle".to_string(),
        });
    }
    if (spec1.helix_angle_deg + spec2.helix_angle_deg).abs() > 1e-6 {
        return Err(CadError::InvalidParameter {
            name: "helix_angle_deg".to_string(),
            reason:
                "external meshing helical gears must have opposite helix angles (beta2 = -beta1)"
                    .to_string(),
        });
    }

    let m_t = g1.metrics.module_transverse_mm;
    let alpha_t = g1.metrics.pressure_angle_transverse_deg.to_radians();
    let center_distance_mm = ((spec1.teeth + spec2.teeth) as f64) * m_t * 0.5;
    let gear_ratio = (spec2.teeth as f64) / (spec1.teeth as f64);

    let ra1 = g1.metrics.tip_diameter_mm * 0.5;
    let rb1 = g1.metrics.base_diameter_mm * 0.5;
    let rf1 = g1.metrics.root_diameter_mm * 0.5;
    let ra2 = g2.metrics.tip_diameter_mm * 0.5;
    let rb2 = g2.metrics.base_diameter_mm * 0.5;
    let rf2 = g2.metrics.root_diameter_mm * 0.5;

    let path_of_contact = (ra1 * ra1 - rb1 * rb1).max(0.0).sqrt()
        + (ra2 * ra2 - rb2 * rb2).max(0.0).sqrt()
        - center_distance_mm * alpha_t.sin();
    let base_pitch = PI * m_t * alpha_t.cos();
    let transverse_contact_ratio = path_of_contact / base_pitch;

    let overlap_width = spec1.face_width_mm.min(spec2.face_width_mm);
    let overlap_contact_ratio =
        overlap_width * spec1.helix_angle_deg.abs().to_radians().sin() / (PI * spec1.module_mm);
    let total_contact_ratio = transverse_contact_ratio + overlap_contact_ratio;

    let radial_clearance_mm = (center_distance_mm - ra1 - rf2).min(center_distance_mm - ra2 - rf1);

    // Phase-align gear 2 so its tooth space faces -X (gear 1 tooth at +X)
    let gear2_phase_deg = if spec2.teeth.is_multiple_of(2) {
        180.0 / (spec2.teeth as f64)
    } else {
        0.0
    };
    let gear2_rot = rotate_mesh(g2.mesh, Vec3(0.0, 0.0, 1.0), gear2_phase_deg)?;
    let gear2_placed = translate_mesh(gear2_rot, center_distance_mm, 0.0, 0.0);

    let hits = count_mesh_triangle_collisions(&g1.mesh, &gear2_placed);
    let collision_free = hits == 0;

    let m1 = analyze_mesh(&g1.mesh);
    let m2 = analyze_mesh(&gear2_placed);
    let mesh_valid = m1.watertight
        && m2.watertight
        && transverse_contact_ratio > 1.0
        && radial_clearance_mm > 0.0
        && collision_free;

    let report = GearPairMeshReport {
        gear1: g1.metrics,
        gear2: g2.metrics,
        center_distance_mm,
        gear_ratio,
        transverse_contact_ratio,
        overlap_contact_ratio,
        total_contact_ratio,
        radial_clearance_mm,
        gear2_phase_deg,
        collision_free,
        intersecting_triangle_pairs: hits,
        mesh_valid,
    };

    Ok((report, g1.mesh, gear2_placed))
}

// ============================================================================
// 2. ISO 4017 Hex Bolts, ISO 4032 Hex Nuts, ISO 7089 Plain Washers
// ============================================================================

/// Standard ISO metric coarse size dimensions (mm).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct IsoMetricSizeRow {
    pub designation: &'static str,
    pub nominal_diameter_mm: f64,
    pub pitch_mm: f64,
    /// Width across flats `s` (ISO 4017 / ISO 4032).
    pub across_flats_mm: f64,
    /// Hex bolt head height `k` (ISO 4017).
    pub bolt_head_height_mm: f64,
    /// Hex nut thickness `m` (ISO 4032).
    pub nut_height_mm: f64,
    /// Washer inner diameter `d1` (ISO 7089).
    pub washer_id_mm: f64,
    /// Washer outer diameter `d2` (ISO 7089).
    pub washer_od_mm: f64,
    /// Washer thickness `h` (ISO 7089).
    pub washer_thickness_mm: f64,
}

const ISO_METRIC_TABLE: &[IsoMetricSizeRow] = &[
    IsoMetricSizeRow {
        designation: "M3",
        nominal_diameter_mm: 3.0,
        pitch_mm: 0.5,
        across_flats_mm: 5.5,
        bolt_head_height_mm: 2.0,
        nut_height_mm: 2.4,
        washer_id_mm: 3.2,
        washer_od_mm: 7.0,
        washer_thickness_mm: 0.5,
    },
    IsoMetricSizeRow {
        designation: "M4",
        nominal_diameter_mm: 4.0,
        pitch_mm: 0.7,
        across_flats_mm: 7.0,
        bolt_head_height_mm: 2.8,
        nut_height_mm: 3.2,
        washer_id_mm: 4.3,
        washer_od_mm: 9.0,
        washer_thickness_mm: 0.8,
    },
    IsoMetricSizeRow {
        designation: "M5",
        nominal_diameter_mm: 5.0,
        pitch_mm: 0.8,
        across_flats_mm: 8.0,
        bolt_head_height_mm: 3.5,
        nut_height_mm: 4.7,
        washer_id_mm: 5.3,
        washer_od_mm: 10.0,
        washer_thickness_mm: 1.0,
    },
    IsoMetricSizeRow {
        designation: "M6",
        nominal_diameter_mm: 6.0,
        pitch_mm: 1.0,
        across_flats_mm: 10.0,
        bolt_head_height_mm: 4.0,
        nut_height_mm: 5.2,
        washer_id_mm: 6.4,
        washer_od_mm: 12.0,
        washer_thickness_mm: 1.6,
    },
    IsoMetricSizeRow {
        designation: "M8",
        nominal_diameter_mm: 8.0,
        pitch_mm: 1.25,
        across_flats_mm: 13.0,
        bolt_head_height_mm: 5.3,
        nut_height_mm: 6.8,
        washer_id_mm: 8.4,
        washer_od_mm: 16.0,
        washer_thickness_mm: 1.6,
    },
    IsoMetricSizeRow {
        designation: "M10",
        nominal_diameter_mm: 10.0,
        pitch_mm: 1.5,
        across_flats_mm: 16.0,
        bolt_head_height_mm: 6.4,
        nut_height_mm: 8.4,
        washer_id_mm: 10.5,
        washer_od_mm: 20.0,
        washer_thickness_mm: 2.0,
    },
    IsoMetricSizeRow {
        designation: "M12",
        nominal_diameter_mm: 12.0,
        pitch_mm: 1.75,
        across_flats_mm: 18.0,
        bolt_head_height_mm: 7.5,
        nut_height_mm: 10.8,
        washer_id_mm: 13.0,
        washer_od_mm: 24.0,
        washer_thickness_mm: 2.5,
    },
    IsoMetricSizeRow {
        designation: "M16",
        nominal_diameter_mm: 16.0,
        pitch_mm: 2.0,
        across_flats_mm: 24.0,
        bolt_head_height_mm: 10.0,
        nut_height_mm: 14.8,
        washer_id_mm: 17.0,
        washer_od_mm: 30.0,
        washer_thickness_mm: 3.0,
    },
    IsoMetricSizeRow {
        designation: "M20",
        nominal_diameter_mm: 20.0,
        pitch_mm: 2.5,
        across_flats_mm: 30.0,
        bolt_head_height_mm: 12.5,
        nut_height_mm: 18.0,
        washer_id_mm: 21.0,
        washer_od_mm: 37.0,
        washer_thickness_mm: 3.0,
    },
    IsoMetricSizeRow {
        designation: "M24",
        nominal_diameter_mm: 24.0,
        pitch_mm: 3.0,
        across_flats_mm: 36.0,
        bolt_head_height_mm: 15.0,
        nut_height_mm: 21.5,
        washer_id_mm: 25.0,
        washer_od_mm: 44.0,
        washer_thickness_mm: 4.0,
    },
];

/// Look up standard ISO metric fastener dimensions (`M3`..`M24`).
pub fn iso_metric_size_row(size: &str) -> CadResult<IsoMetricSizeRow> {
    let norm = size.trim().to_ascii_uppercase();
    for &row in ISO_METRIC_TABLE {
        if row.designation == norm {
            return Ok(row);
        }
    }
    Err(CadError::InvalidParameter {
        name: "size".to_string(),
        reason: format!(
            "unsupported ISO metric size `{size}` (supported: M3, M4, M5, M6, M8, M10, M12, M16, M20, M24)"
        ),
    })
}

/// Exact polar radius of a regular hexagon with width across flats `s` (corners at `k * 60°`).
fn hex_radius_at_angle(across_flats: f64, theta: f64) -> f64 {
    let sector = PI / 3.0;
    let rem = theta.rem_euclid(sector);
    let phi = rem - sector * 0.5;
    (across_flats * 0.5) / phi.cos()
}

/// Parametric ISO 4017 hex head bolt specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Iso4017HexBoltSpec {
    /// Standard size designation (`M3`..`M24`).
    pub size: String,
    /// Shank length under head `l` (mm).
    pub length_mm: f64,
    /// Optional 45° tip chamfer length (default `0.5 * pitch`).
    #[serde(default)]
    pub tip_chamfer_mm: Option<f64>,
    /// Circumferential segments (rounded to multiple of 6, default `48`).
    #[serde(default = "default_fastener_segments")]
    pub segments: usize,
}

fn default_fastener_segments() -> usize {
    48
}

/// Dimensional & geometric summary of a generated ISO 4017 hex bolt.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Iso4017HexBoltMetrics {
    pub standard: String,
    pub size: String,
    pub nominal_diameter_mm: f64,
    pub pitch_mm: f64,
    pub across_flats_mm: f64,
    pub across_corners_mm: f64,
    pub head_height_mm: f64,
    pub shank_length_mm: f64,
    pub total_length_mm: f64,
    pub analytical_volume_mm3: f64,
}

/// Build a watertight ISO 4017 hex bolt (`Euler = 2`): head spans `z in [-k, 0]`, shank spans `z in [0, length]`.
pub fn make_iso4017_hex_bolt(
    spec: &Iso4017HexBoltSpec,
) -> CadResult<(TriangleMesh, Iso4017HexBoltMetrics)> {
    let row = iso_metric_size_row(&spec.size)?;
    validate_positive("length_mm", spec.length_mm)?;
    let chamfer = spec.tip_chamfer_mm.unwrap_or(row.pitch_mm * 0.5).clamp(
        0.0,
        (row.nominal_diameter_mm * 0.25).min(spec.length_mm * 0.25),
    );
    let seg = spec.segments.clamp(12, 120).div_ceil(6) * 6;

    let k = row.bolt_head_height_mm;
    let s = row.across_flats_mm;
    let r_shank = row.nominal_diameter_mm * 0.5;
    let l = spec.length_mm;

    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    vertices.push(Vec3(0.0, 0.0, -k)); // 0: bottom head center
    vertices.push(Vec3(0.0, 0.0, l)); // 1: top shank center

    let mut rings: Vec<(f64, Vec<Vec2>)> = Vec::new();
    let mut hex_pts = Vec::with_capacity(seg);
    let mut shank_pts = Vec::with_capacity(seg);
    let mut tip_pts = Vec::with_capacity(seg);
    for i in 0..seg {
        let a = 2.0 * PI * (i as f64) / (seg as f64);
        let rh = hex_radius_at_angle(s, a);
        hex_pts.push(Vec2(rh * a.cos(), rh * a.sin()));
        shank_pts.push(Vec2(r_shank * a.cos(), r_shank * a.sin()));
        let rt = (r_shank - chamfer).max(1e-3);
        tip_pts.push(Vec2(rt * a.cos(), rt * a.sin()));
    }

    rings.push((-k, hex_pts.clone()));
    rings.push((0.0, hex_pts));
    rings.push((0.0, shank_pts.clone()));
    if chamfer > 1e-6 {
        rings.push((l - chamfer, shank_pts));
        rings.push((l, tip_pts));
    } else {
        rings.push((l, shank_pts));
    }

    for (z, pts) in &rings {
        for p in pts {
            vertices.push(Vec3(p.0, p.1, *z));
        }
    }

    let ring_idx = |r: usize, i: usize| -> usize { 2 + r * seg + (i % seg) };

    // Bottom head cap (outward -Z)
    for i in 0..seg {
        triangles.push([0, ring_idx(0, i + 1), ring_idx(0, i)]);
    }
    // Stacked ring bands (hex sides -> head-to-shank shoulder -> shank -> chamfer)
    for r in 0..(rings.len() - 1) {
        for i in 0..seg {
            let b0 = ring_idx(r, i);
            let b1 = ring_idx(r, i + 1);
            let t1 = ring_idx(r + 1, i + 1);
            let t0 = ring_idx(r + 1, i);
            triangles.push([b0, b1, t1]);
            triangles.push([b0, t1, t0]);
        }
    }
    // Top shank cap (outward +Z)
    let top_r = rings.len() - 1;
    for i in 0..seg {
        triangles.push([1, ring_idx(top_r, i), ring_idx(top_r, i + 1)]);
    }

    let hex_area = 0.5 * 3.0_f64.sqrt() * s * s;
    let v_head = hex_area * k;
    let v_shank = if chamfer > 1e-6 {
        let rt = r_shank - chamfer;
        PI * r_shank * r_shank * (l - chamfer)
            + (PI * chamfer / 3.0) * (r_shank * r_shank + r_shank * rt + rt * rt)
    } else {
        PI * r_shank * r_shank * l
    };

    let metrics = Iso4017HexBoltMetrics {
        standard: "ISO 4017".to_string(),
        size: row.designation.to_string(),
        nominal_diameter_mm: row.nominal_diameter_mm,
        pitch_mm: row.pitch_mm,
        across_flats_mm: s,
        across_corners_mm: 2.0 * s / 3.0_f64.sqrt(),
        head_height_mm: k,
        shank_length_mm: l,
        total_length_mm: k + l,
        analytical_volume_mm3: v_head + v_shank,
    };

    Ok((
        TriangleMesh {
            vertices,
            triangles,
        },
        metrics,
    ))
}

/// Parametric ISO 4032 hex nut specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Iso4032HexNutSpec {
    pub size: String,
    /// Optional bore diameter override (defaults to nominal clearance `d + 0.05` if `clearance_bore` is true, or minor thread diameter `d - 1.08253 * p`).
    #[serde(default)]
    pub clearance_bore: bool,
    #[serde(default = "default_fastener_segments")]
    pub segments: usize,
}

/// Dimensional & geometric summary of a generated ISO 4032 hex nut.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Iso4032HexNutMetrics {
    pub standard: String,
    pub size: String,
    pub nominal_diameter_mm: f64,
    pub pitch_mm: f64,
    pub across_flats_mm: f64,
    pub across_corners_mm: f64,
    pub nut_height_mm: f64,
    pub bore_diameter_mm: f64,
    pub analytical_volume_mm3: f64,
}

/// Build a watertight ISO 4032 hex nut (`Euler = 0`) spanning `z in [0, m]`.
pub fn make_iso4032_hex_nut(
    spec: &Iso4032HexNutSpec,
) -> CadResult<(TriangleMesh, Iso4032HexNutMetrics)> {
    let row = iso_metric_size_row(&spec.size)?;
    let seg = spec.segments.clamp(12, 120).div_ceil(6) * 6;
    let s = row.across_flats_mm;
    let m = row.nut_height_mm;
    let bore_d = if spec.clearance_bore {
        row.nominal_diameter_mm + 0.1
    } else {
        (row.nominal_diameter_mm - 1.08253175 * row.pitch_mm).max(0.5)
    };
    let r_bore = bore_d * 0.5;

    let mut hex_profile = Vec::with_capacity(seg);
    for i in 0..seg {
        let a = 2.0 * PI * (i as f64) / (seg as f64);
        let rh = hex_radius_at_angle(s, a);
        hex_profile.push(Vec2(rh * a.cos(), rh * a.sin()));
    }

    let mesh = build_polar_ring_solid(&hex_profile, r_bore, m, 0.0, 1)?;
    let hex_area = 0.5 * 3.0_f64.sqrt() * s * s;
    let bore_area = PI * r_bore * r_bore;

    let metrics = Iso4032HexNutMetrics {
        standard: "ISO 4032".to_string(),
        size: row.designation.to_string(),
        nominal_diameter_mm: row.nominal_diameter_mm,
        pitch_mm: row.pitch_mm,
        across_flats_mm: s,
        across_corners_mm: 2.0 * s / 3.0_f64.sqrt(),
        nut_height_mm: m,
        bore_diameter_mm: bore_d,
        analytical_volume_mm3: (hex_area - bore_area) * m,
    };
    Ok((mesh, metrics))
}

/// Parametric ISO 7089 plain washer specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Iso7089WasherSpec {
    pub size: String,
    #[serde(default = "default_fastener_segments")]
    pub segments: usize,
}

/// Dimensional & geometric summary of a generated ISO 7089 plain washer.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Iso7089WasherMetrics {
    pub standard: String,
    pub size: String,
    pub inner_diameter_mm: f64,
    pub outer_diameter_mm: f64,
    pub thickness_mm: f64,
    pub analytical_volume_mm3: f64,
}

/// Build a watertight ISO 7089 plain washer (`Euler = 0`) spanning `z in [0, h]`.
pub fn make_iso7089_washer(
    spec: &Iso7089WasherSpec,
) -> CadResult<(TriangleMesh, Iso7089WasherMetrics)> {
    let row = iso_metric_size_row(&spec.size)?;
    let seg = spec.segments.clamp(16, 128);
    let r_in = row.washer_id_mm * 0.5;
    let r_out = row.washer_od_mm * 0.5;
    let h = row.washer_thickness_mm;

    let mesh = build_annular_cylinder(r_in, r_out, 0.0, h, seg)?;
    let analytical_volume_mm3 = PI * (r_out * r_out - r_in * r_in) * h;

    let metrics = Iso7089WasherMetrics {
        standard: "ISO 7089".to_string(),
        size: row.designation.to_string(),
        inner_diameter_mm: row.washer_id_mm,
        outer_diameter_mm: row.washer_od_mm,
        thickness_mm: h,
        analytical_volume_mm3,
    };
    Ok((mesh, metrics))
}

// ============================================================================
// 3. DIN 625 Deep-Groove Ball Bearings
// ============================================================================

/// Standard DIN 625 deep-groove ball bearing catalog entry.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Din625BearingRow {
    pub designation: &'static str,
    pub bore_diameter_mm: f64,
    pub outer_diameter_mm: f64,
    pub width_mm: f64,
    pub ball_count: usize,
}

const DIN_625_TABLE: &[Din625BearingRow] = &[
    Din625BearingRow {
        designation: "608",
        bore_diameter_mm: 8.0,
        outer_diameter_mm: 22.0,
        width_mm: 7.0,
        ball_count: 7,
    },
    Din625BearingRow {
        designation: "6000",
        bore_diameter_mm: 10.0,
        outer_diameter_mm: 26.0,
        width_mm: 8.0,
        ball_count: 7,
    },
    Din625BearingRow {
        designation: "6001",
        bore_diameter_mm: 12.0,
        outer_diameter_mm: 28.0,
        width_mm: 8.0,
        ball_count: 8,
    },
    Din625BearingRow {
        designation: "6002",
        bore_diameter_mm: 15.0,
        outer_diameter_mm: 32.0,
        width_mm: 9.0,
        ball_count: 9,
    },
    Din625BearingRow {
        designation: "6004",
        bore_diameter_mm: 20.0,
        outer_diameter_mm: 42.0,
        width_mm: 12.0,
        ball_count: 9,
    },
    Din625BearingRow {
        designation: "6200",
        bore_diameter_mm: 10.0,
        outer_diameter_mm: 30.0,
        width_mm: 9.0,
        ball_count: 7,
    },
    Din625BearingRow {
        designation: "6201",
        bore_diameter_mm: 12.0,
        outer_diameter_mm: 32.0,
        width_mm: 10.0,
        ball_count: 7,
    },
    Din625BearingRow {
        designation: "6202",
        bore_diameter_mm: 15.0,
        outer_diameter_mm: 35.0,
        width_mm: 11.0,
        ball_count: 8,
    },
    Din625BearingRow {
        designation: "6203",
        bore_diameter_mm: 17.0,
        outer_diameter_mm: 40.0,
        width_mm: 12.0,
        ball_count: 8,
    },
    Din625BearingRow {
        designation: "6204",
        bore_diameter_mm: 20.0,
        outer_diameter_mm: 47.0,
        width_mm: 14.0,
        ball_count: 8,
    },
    Din625BearingRow {
        designation: "6205",
        bore_diameter_mm: 25.0,
        outer_diameter_mm: 52.0,
        width_mm: 15.0,
        ball_count: 9,
    },
    Din625BearingRow {
        designation: "6206",
        bore_diameter_mm: 30.0,
        outer_diameter_mm: 62.0,
        width_mm: 16.0,
        ball_count: 9,
    },
];

/// Look up standard DIN 625 deep-groove ball bearing dimensions.
pub fn din625_bearing_row(designation: &str) -> CadResult<Din625BearingRow> {
    let norm = designation.trim().to_ascii_uppercase();
    for &row in DIN_625_TABLE {
        if row.designation == norm {
            return Ok(row);
        }
    }
    Err(CadError::InvalidParameter {
        name: "designation".to_string(),
        reason: format!(
            "unsupported DIN 625 bearing `{designation}` (supported: 608, 6000, 6001, 6002, 6004, 6200, 6201, 6202, 6203, 6204, 6205, 6206)"
        ),
    })
}

/// Parametric DIN 625 deep-groove ball bearing specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Din625BearingSpec {
    /// Catalog designation (`608`, `6204`, etc.) or `"custom"` when custom dimensions are supplied.
    pub designation: String,
    #[serde(default)]
    pub bore_diameter_mm: Option<f64>,
    #[serde(default)]
    pub outer_diameter_mm: Option<f64>,
    #[serde(default)]
    pub width_mm: Option<f64>,
    #[serde(default)]
    pub ball_count: Option<usize>,
    #[serde(default = "default_bearing_segments")]
    pub segments: usize,
}

fn default_bearing_segments() -> usize {
    36
}

/// Dimensional & geometric summary of a DIN 625 ball bearing.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Din625BearingMetrics {
    pub standard: String,
    pub designation: String,
    pub bore_diameter_mm: f64,
    pub outer_diameter_mm: f64,
    pub width_mm: f64,
    pub pitch_diameter_mm: f64,
    pub ball_diameter_mm: f64,
    pub ball_count: usize,
    pub inner_ring_od_mm: f64,
    pub outer_ring_id_mm: f64,
    pub internal_collision_free: bool,
    pub expected_compound_euler: i64,
}

/// Generated DIN 625 deep-groove ball bearing with both compound and per-body watertight meshes.
#[derive(Debug, Clone)]
pub struct Din625BearingResult {
    pub metrics: Din625BearingMetrics,
    pub compound_mesh: TriangleMesh,
    pub inner_ring: TriangleMesh,
    pub outer_ring: TriangleMesh,
    pub balls: Vec<TriangleMesh>,
}

/// Build a watertight DIN 625 deep-groove ball bearing spanning `z in [0, B]`.
pub fn make_din625_ball_bearing(spec: &Din625BearingSpec) -> CadResult<Din625BearingResult> {
    let (bore_d, outer_d, width_b, ball_count, label) = if spec.bore_diameter_mm.is_some()
        || spec.outer_diameter_mm.is_some()
        || spec.width_mm.is_some()
    {
        let bd = spec
            .bore_diameter_mm
            .ok_or_else(|| CadError::InvalidParameter {
                name: "bore_diameter_mm".to_string(),
                reason: "required for custom bearing".to_string(),
            })?;
        let od = spec
            .outer_diameter_mm
            .ok_or_else(|| CadError::InvalidParameter {
                name: "outer_diameter_mm".to_string(),
                reason: "required for custom bearing".to_string(),
            })?;
        let w = spec.width_mm.ok_or_else(|| CadError::InvalidParameter {
            name: "width_mm".to_string(),
            reason: "required for custom bearing".to_string(),
        })?;
        let bc = spec.ball_count.unwrap_or(8);
        (bd, od, w, bc, spec.designation.clone())
    } else {
        let row = din625_bearing_row(&spec.designation)?;
        (
            row.bore_diameter_mm,
            row.outer_diameter_mm,
            row.width_mm,
            spec.ball_count.unwrap_or(row.ball_count),
            row.designation.to_string(),
        )
    };

    validate_positive("bore_diameter_mm", bore_d)?;
    validate_positive("outer_diameter_mm", outer_d)?;
    validate_positive("width_mm", width_b)?;
    if outer_d <= bore_d + 4.0 {
        return Err(CadError::InvalidParameter {
            name: "outer_diameter_mm".to_string(),
            reason: "must exceed bore_diameter_mm by at least 4 mm".to_string(),
        });
    }
    if !(4..=32).contains(&ball_count) {
        return Err(CadError::InvalidParameter {
            name: "ball_count".to_string(),
            reason: "must be in 4..=32".to_string(),
        });
    }

    let seg = spec.segments.clamp(16, 96);
    let r_bore = bore_d * 0.5;
    let r_outer = outer_d * 0.5;
    let radial_section = r_outer - r_bore;
    let r_pitch = 0.5 * (r_bore + r_outer);

    // Ball radius sized for realistic proportion, axial containment inside B, and non-overlapping spacing
    let max_ball_from_width = width_b * 0.36;
    let max_ball_from_radial = radial_section * 0.28;
    let max_ball_from_chord = r_pitch * (PI / (ball_count as f64)).sin() * 0.78;
    let r_ball = max_ball_from_width
        .min(max_ball_from_radial)
        .min(max_ball_from_chord)
        .max(0.25);

    let radial_clearance = (radial_section * 0.025).max(0.05);
    let r_inner_od = (r_pitch - r_ball - radial_clearance).max(r_bore + 0.4);
    let r_outer_id = (r_pitch + r_ball + radial_clearance).min(r_outer - 0.4);

    if r_inner_od >= r_pitch - r_ball - 1e-4 || r_outer_id <= r_pitch + r_ball + 1e-4 {
        return Err(CadError::InvalidGeometry(
            "bearing proportions leave insufficient raceway clearance".to_string(),
        ));
    }

    let inner_ring = build_annular_cylinder(r_bore, r_inner_od, 0.0, width_b, seg)?;
    let outer_ring = build_annular_cylinder(r_outer_id, r_outer, 0.0, width_b, seg)?;

    let base_ball = make_sphere(r_ball, 16, 10)?;
    let mut balls = Vec::with_capacity(ball_count);
    for i in 0..ball_count {
        let ang = 2.0 * PI * (i as f64) / (ball_count as f64);
        let center = Vec3(r_pitch * ang.cos(), r_pitch * ang.sin(), width_b * 0.5);
        balls.push(translate_mesh(
            base_ball.clone(),
            center.0,
            center.1,
            center.2,
        ));
    }

    // Verify internal collision-free clearances between rings and balls
    let mut collisions = count_mesh_triangle_collisions(&inner_ring, &outer_ring);
    if let Some(first_ball) = balls.first() {
        collisions += count_mesh_triangle_collisions(&inner_ring, first_ball);
        collisions += count_mesh_triangle_collisions(&outer_ring, first_ball);
    }
    if balls.len() >= 2 {
        if let (Some(b0), Some(b1)) = (balls.first(), balls.get(1)) {
            collisions += count_mesh_triangle_collisions(b0, b1);
        }
    }

    let mut all_parts = Vec::with_capacity(ball_count + 2);
    all_parts.push(inner_ring.clone());
    all_parts.push(outer_ring.clone());
    all_parts.extend(balls.iter().cloned());
    let compound_mesh = merge_meshes(&all_parts);

    let metrics = Din625BearingMetrics {
        standard: "DIN 625".to_string(),
        designation: label,
        bore_diameter_mm: bore_d,
        outer_diameter_mm: outer_d,
        width_mm: width_b,
        pitch_diameter_mm: r_pitch * 2.0,
        ball_diameter_mm: r_ball * 2.0,
        ball_count,
        inner_ring_od_mm: r_inner_od * 2.0,
        outer_ring_id_mm: r_outer_id * 2.0,
        internal_collision_free: collisions == 0,
        expected_compound_euler: 2 * (ball_count as i64),
    };

    Ok(Din625BearingResult {
        metrics,
        compound_mesh,
        inner_ring,
        outer_ring,
        balls,
    })
}

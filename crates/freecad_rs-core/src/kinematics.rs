use crate::assembly::Transform3D;
use crate::error::{CadError, CadResult};
use crate::math::{Vec2, Vec3};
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

fn validate_positive(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() || v <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    Ok(())
}

// ============================================================================
// 1. Planar 4-Bar Linkage Solver (Grashof, Coupler Curve, Transmission Angle)
// ============================================================================

/// Assembly branch of a planar 4-bar linkage circle-circle intersection.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum FourBarAssemblyMode {
    /// Open configuration (coupler-rocker joint above ground-crank chord).
    #[default]
    Open,
    /// Crossed configuration (coupler-rocker joint below ground-crank chord).
    Crossed,
}

/// Exact Grashof kinematic classification of a planar 4-bar linkage.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum GrashofClass {
    /// Shortest link is the input crank (`S + L < P + Q`): crank rotates 360°, rocker oscillates.
    CrankRocker,
    /// Shortest link is the fixed ground link (`S + L < P + Q`): drag-link, both crank and rocker rotate 360°.
    DoubleCrank,
    /// Shortest link is the coupler (`S + L < P + Q`): neither grounded link rotates 360°.
    DoubleRocker,
    /// Shortest link is the output rocker (`S + L < P + Q`): inverted crank-rocker.
    RockerCrank,
    /// Change-point / folding linkage (`S + L == P + Q`, e.g. parallelogram).
    ChangePoint,
    /// Non-Grashof triple-rocker (`S + L > P + Q`): no link can complete a full 360° revolution.
    NonGrashof,
}

/// Planar 4-bar linkage specification (`O2-A` crank, `A-B` coupler, `B-O4` rocker, `O2-O4` ground).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FourBarLinkage {
    /// Ground link length `d = |O2 O4|` (mm).
    pub ground: f64,
    /// Input crank length `a = |O2 A|` (mm).
    pub crank: f64,
    /// Coupler link length `b = |A B|` (mm).
    pub coupler: f64,
    /// Output rocker/follower length `c = |O4 B|` (mm).
    pub rocker: f64,
    /// Optional coupler tracer point `[px, py]` in local coupler frame (`+x` along `A -> B`).
    #[serde(default)]
    pub coupler_point: Option<[f64; 2]>,
    /// Open vs crossed assembly closure branch.
    #[serde(default)]
    pub assembly_mode: FourBarAssemblyMode,
}

/// Grashof mobility & analytical transmission-angle report for a 4-bar linkage.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FourBarClassification {
    pub grashof_class: GrashofClass,
    pub is_grashof: bool,
    pub shortest_link: f64,
    pub longest_link: f64,
    pub grashof_margin: f64,
    pub crank_fully_rotatable: bool,
    /// Exact analytical minimum acute transmission angle (deg, `[0, 90]`) when crank is fully rotatable.
    pub analytical_min_transmission_deg: Option<f64>,
    /// Exact analytical maximum interior coupler-rocker angle (deg, `[0, 180]`) when crank is fully rotatable.
    pub analytical_max_interior_deg: Option<f64>,
    /// Exact analytical minimum interior coupler-rocker angle (deg, `[0, 180]`) when crank is fully rotatable.
    pub analytical_min_interior_deg: Option<f64>,
}

/// Instantaneous planar 4-bar linkage kinematic solution at a given crank angle.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FourBarPose {
    pub crank_angle_deg: f64,
    pub coupler_angle_deg: f64,
    pub rocker_angle_deg: f64,
    pub joint_o2: Vec2,
    pub joint_a: Vec2,
    pub joint_b: Vec2,
    pub joint_o4: Vec2,
    pub coupler_point: Vec2,
    /// Interior angle between coupler `B->A` and rocker `B->O4` in `[0, 180]` degrees.
    pub interior_angle_deg: f64,
    /// Acute transmission angle `mu = min(gamma, 180 - gamma)` in `[0, 90]` degrees (90° is optimal).
    pub transmission_angle_deg: f64,
    /// Coupler angular velocity `omega3` (rad/s).
    pub coupler_omega_rad_s: f64,
    /// Rocker angular velocity `omega4` (rad/s).
    pub rocker_omega_rad_s: f64,
    /// Exact geometric loop-closure residual (mm).
    pub loop_residual: f64,
}

/// Full crank-angle sweep and coupler curve trace report for a 4-bar linkage.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct FourBarSweepReport {
    pub classification: FourBarClassification,
    pub sample_count: usize,
    pub valid_poses: usize,
    pub poses: Vec<FourBarPose>,
    pub coupler_curve: Vec<Vec2>,
    pub coupler_curve_length: f64,
    pub coupler_bbox_min: [f64; 2],
    pub coupler_bbox_max: [f64; 2],
    pub min_transmission_angle_deg: f64,
    pub max_transmission_angle_deg: f64,
    pub min_interior_angle_deg: f64,
    pub max_interior_angle_deg: f64,
    pub rocker_min_deg: f64,
    pub rocker_max_deg: f64,
    pub rocker_sweep_deg: f64,
    pub max_loop_residual: f64,
}

impl FourBarLinkage {
    pub fn validate(&self) -> CadResult<()> {
        validate_positive("ground", self.ground)?;
        validate_positive("crank", self.crank)?;
        validate_positive("coupler", self.coupler)?;
        validate_positive("rocker", self.rocker)?;
        if let Some([px, py]) = self.coupler_point {
            validate_finite("coupler_point.x", px)?;
            validate_finite("coupler_point.y", py)?;
        }
        let sum = self.ground + self.crank + self.coupler + self.rocker;
        let max_l = self
            .ground
            .max(self.crank)
            .max(self.coupler)
            .max(self.rocker);
        if max_l >= sum - max_l - 1e-12 {
            return Err(CadError::InvalidGeometry(
                "4-bar linkage violates assembly inequality (longest link >= sum of other 3 links)"
                    .to_string(),
            ));
        }
        Ok(())
    }

    /// Classify the 4-bar linkage using Grashof's law and compute analytical extreme transmission angles.
    pub fn classify(&self) -> CadResult<FourBarClassification> {
        self.validate()?;
        let mut sorted = [self.ground, self.crank, self.coupler, self.rocker];
        sorted.sort_by(|a, b| a.total_cmp(b));
        let s = sorted[0];
        let p = sorted[1];
        let q = sorted[2];
        let l = sorted[3];
        let grashof_margin = (p + q) - (s + l);
        let tol = 1e-9 * l.max(1.0);

        let (grashof_class, is_grashof) = if grashof_margin < -tol {
            (GrashofClass::NonGrashof, false)
        } else if grashof_margin.abs() <= tol {
            (GrashofClass::ChangePoint, true)
        } else if (self.ground - s).abs() <= tol {
            (GrashofClass::DoubleCrank, true)
        } else if (self.crank - s).abs() <= tol {
            (GrashofClass::CrankRocker, true)
        } else if (self.rocker - s).abs() <= tol {
            (GrashofClass::RockerCrank, true)
        } else {
            (GrashofClass::DoubleRocker, true)
        };

        let crank_fully_rotatable = matches!(
            grashof_class,
            GrashofClass::CrankRocker | GrashofClass::DoubleCrank | GrashofClass::ChangePoint
        ) && (self.ground + self.crank
            <= self.coupler + self.rocker + tol)
            && ((self.ground - self.crank).abs() >= (self.coupler - self.rocker).abs() - tol);

        let (
            analytical_min_transmission_deg,
            analytical_min_interior_deg,
            analytical_max_interior_deg,
        ) = if crank_fully_rotatable {
            let d0 = (self.ground - self.crank).abs();
            let d180 = self.ground + self.crank;
            let denom = 2.0 * self.coupler * self.rocker;
            let cos0 = ((self.coupler * self.coupler + self.rocker * self.rocker - d0 * d0)
                / denom)
                .clamp(-1.0, 1.0);
            let cos180 = ((self.coupler * self.coupler + self.rocker * self.rocker - d180 * d180)
                / denom)
                .clamp(-1.0, 1.0);
            let g0 = cos0.acos().to_degrees();
            let g180 = cos180.acos().to_degrees();
            let g_min = g0.min(g180);
            let g_max = g0.max(g180);
            let mu0 = g0.min(180.0 - g0);
            let mu180 = g180.min(180.0 - g180);
            (Some(mu0.min(mu180)), Some(g_min), Some(g_max))
        } else {
            (None, None, None)
        };

        Ok(FourBarClassification {
            grashof_class,
            is_grashof,
            shortest_link: s,
            longest_link: l,
            grashof_margin,
            crank_fully_rotatable,
            analytical_min_transmission_deg,
            analytical_max_interior_deg,
            analytical_min_interior_deg,
        })
    }

    /// Solve exact instantaneous kinematics at input crank angle `crank_angle_deg` and speed `crank_omega_rad_s`.
    pub fn solve_pose(
        &self,
        crank_angle_deg: f64,
        crank_omega_rad_s: f64,
    ) -> CadResult<FourBarPose> {
        self.validate()?;
        validate_finite("crank_angle_deg", crank_angle_deg)?;
        validate_finite("crank_omega_rad_s", crank_omega_rad_s)?;

        let t2 = crank_angle_deg.to_radians();
        let o2 = Vec2(0.0, 0.0);
        let o4 = Vec2(self.ground, 0.0);
        let a = Vec2(self.crank * t2.cos(), self.crank * t2.sin());

        let dx = o4.0 - a.0;
        let dy = o4.1 - a.1;
        let diag = dx.hypot(dy);
        if diag <= 1e-12 {
            return Err(CadError::InvalidGeometry(
                "crank pin coincides with ground rocker pivot O4".to_string(),
            ));
        }

        let b_len = self.coupler;
        let c_len = self.rocker;
        let tol = 1e-9 * (b_len + c_len);
        if diag > b_len + c_len + tol || diag < (b_len - c_len).abs() - tol {
            return Err(CadError::InvalidGeometry(format!(
                "4-bar linkage cannot assemble at crank angle {crank_angle_deg:.3} deg (diag={diag:.4}, range=[{:.4}, {:.4}])",
                (b_len - c_len).abs(),
                b_len + c_len
            )));
        }

        let a_proj = (b_len * b_len - c_len * c_len + diag * diag) / (2.0 * diag);
        let h_sq = (b_len * b_len - a_proj * a_proj).max(0.0);
        let h = h_sq.sqrt();
        let ux = dx / diag;
        let uy = dy / diag;
        let vx = -uy;
        let vy = ux;
        let branch = match self.assembly_mode {
            FourBarAssemblyMode::Open => 1.0,
            FourBarAssemblyMode::Crossed => -1.0,
        };

        let b = Vec2(
            a.0 + a_proj * ux + branch * h * vx,
            a.1 + a_proj * uy + branch * h * vy,
        );

        let t3 = (b.1 - a.1).atan2(b.0 - a.0);
        let t4 = (b.1 - o4.1).atan2(b.0 - o4.0);

        let [px, py] = self.coupler_point.unwrap_or([b_len * 0.5, 0.0]);
        let (st3, ct3) = t3.sin_cos();
        let coupler_pt = Vec2(a.0 + px * ct3 - py * st3, a.1 + px * st3 + py * ct3);

        // Interior angle at joint B between coupler (B->A) and rocker (B->O4)
        let u_ba = Vec2((a.0 - b.0) / b_len, (a.1 - b.1) / b_len);
        let u_bo4 = Vec2((o4.0 - b.0) / c_len, (o4.1 - b.1) / c_len);
        let cos_gamma = u_ba.dot(u_bo4).clamp(-1.0, 1.0);
        let interior_angle_deg = cos_gamma.acos().to_degrees();
        let transmission_angle_deg = interior_angle_deg.min(180.0 - interior_angle_deg);

        // Exact angular velocity loop equations
        let denom = (t3 - t4).sin();
        let (coupler_omega_rad_s, rocker_omega_rad_s) = if denom.abs() > 1e-12 {
            let w3 = (self.crank * crank_omega_rad_s / b_len) * (t4 - t2).sin() / denom;
            let w4 = (self.crank * crank_omega_rad_s / c_len) * (t3 - t2).sin() / denom;
            (w3, w4)
        } else {
            (0.0, 0.0)
        };

        let err_ab = ((b.0 - a.0).hypot(b.1 - a.1) - b_len).abs();
        let err_bo4 = ((b.0 - o4.0).hypot(b.1 - o4.1) - c_len).abs();
        let loop_residual = err_ab.max(err_bo4);

        Ok(FourBarPose {
            crank_angle_deg,
            coupler_angle_deg: t3.to_degrees(),
            rocker_angle_deg: t4.to_degrees(),
            joint_o2: o2,
            joint_a: a,
            joint_b: b,
            joint_o4: o4,
            coupler_point: coupler_pt,
            interior_angle_deg,
            transmission_angle_deg,
            coupler_omega_rad_s,
            rocker_omega_rad_s,
            loop_residual,
        })
    }

    /// Trace the coupler curve and transmission-angle envelope across `[start_deg, end_deg]`.
    pub fn trace_coupler_curve(
        &self,
        start_deg: f64,
        end_deg: f64,
        steps: usize,
        crank_omega_rad_s: f64,
    ) -> CadResult<FourBarSweepReport> {
        let classification = self.classify()?;
        validate_finite("start_deg", start_deg)?;
        validate_finite("end_deg", end_deg)?;
        validate_finite("crank_omega_rad_s", crank_omega_rad_s)?;
        if !(2..=10_000).contains(&steps) {
            return Err(CadError::InvalidParameter {
                name: "steps".to_string(),
                reason: "must be in 2..=10000".to_string(),
            });
        }

        let mut poses = Vec::with_capacity(steps);
        let mut coupler_curve = Vec::with_capacity(steps);
        for i in 0..steps {
            let frac = (i as f64) / ((steps - 1) as f64);
            let angle = start_deg + (end_deg - start_deg) * frac;
            if let Ok(pose) = self.solve_pose(angle, crank_omega_rad_s) {
                coupler_curve.push(pose.coupler_point);
                poses.push(pose);
            }
        }

        if poses.is_empty() {
            return Err(CadError::InvalidGeometry(
                "no valid 4-bar assembly poses in requested crank angle range".to_string(),
            ));
        }

        let mut curve_len = 0.0;
        let mut bmin = [f64::INFINITY, f64::INFINITY];
        let mut bmax = [f64::NEG_INFINITY, f64::NEG_INFINITY];
        let mut min_mu = f64::INFINITY;
        let mut max_mu = f64::NEG_INFINITY;
        let mut min_gamma = f64::INFINITY;
        let mut max_gamma = f64::NEG_INFINITY;
        let mut r_min = f64::INFINITY;
        let mut r_max = f64::NEG_INFINITY;
        let mut max_res = 0.0f64;

        for (idx, p) in poses.iter().enumerate() {
            bmin[0] = bmin[0].min(p.coupler_point.0);
            bmin[1] = bmin[1].min(p.coupler_point.1);
            bmax[0] = bmax[0].max(p.coupler_point.0);
            bmax[1] = bmax[1].max(p.coupler_point.1);
            min_mu = min_mu.min(p.transmission_angle_deg);
            max_mu = max_mu.max(p.transmission_angle_deg);
            min_gamma = min_gamma.min(p.interior_angle_deg);
            max_gamma = max_gamma.max(p.interior_angle_deg);
            r_min = r_min.min(p.rocker_angle_deg);
            r_max = r_max.max(p.rocker_angle_deg);
            max_res = max_res.max(p.loop_residual);
            if idx > 0 {
                if let Some(prev) = poses.get(idx - 1) {
                    curve_len += (p.coupler_point.0 - prev.coupler_point.0)
                        .hypot(p.coupler_point.1 - prev.coupler_point.1);
                }
            }
        }

        Ok(FourBarSweepReport {
            classification,
            sample_count: steps,
            valid_poses: poses.len(),
            poses,
            coupler_curve,
            coupler_curve_length: curve_len,
            coupler_bbox_min: bmin,
            coupler_bbox_max: bmax,
            min_transmission_angle_deg: min_mu,
            max_transmission_angle_deg: max_mu,
            min_interior_angle_deg: min_gamma,
            max_interior_angle_deg: max_gamma,
            rocker_min_deg: r_min,
            rocker_max_deg: r_max,
            rocker_sweep_deg: r_max - r_min,
            max_loop_residual: max_res,
        })
    }
}

// ============================================================================
// 2. Slider-Crank Piston Kinematics
// ============================================================================

/// Planar slider-crank mechanism (inline when `offset == 0`, offset when `offset != 0`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SliderCrankMechanism {
    /// Crank radius `r` (mm).
    pub crank_radius: f64,
    /// Connecting rod length `l` (mm), must satisfy `l > r + |offset|`.
    pub rod_length: f64,
    /// Slider axis eccentricity `e` perpendicular to slider line (mm, default `0.0`).
    #[serde(default)]
    pub offset: f64,
}

/// Instantaneous slider-crank kinematic state.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SliderCrankState {
    pub crank_angle_deg: f64,
    pub rod_angle_deg: f64,
    pub crank_pin: Vec2,
    pub piston_position: f64,
    pub piston_velocity: f64,
    pub piston_acceleration: f64,
    /// Kinematic derivative `dx / dtheta` (mm/rad).
    pub dx_dtheta: f64,
    /// Kinematic second derivative `d^2x / dtheta^2` (mm/rad^2).
    pub d2x_dtheta2: f64,
}

/// Full cycle slider-crank kinematic report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SliderCrankReport {
    pub crank_radius: f64,
    pub rod_length: f64,
    pub offset: f64,
    pub x_tdc: f64,
    pub x_bdc: f64,
    pub stroke: f64,
    pub tdc_angle_deg: f64,
    pub bdc_angle_deg: f64,
    pub peak_velocity: f64,
    pub peak_acceleration: f64,
    pub samples: Vec<SliderCrankState>,
}

impl SliderCrankMechanism {
    pub fn validate(&self) -> CadResult<()> {
        validate_positive("crank_radius", self.crank_radius)?;
        validate_positive("rod_length", self.rod_length)?;
        validate_finite("offset", self.offset)?;
        if self.rod_length <= self.crank_radius + self.offset.abs() + 1e-9 {
            return Err(CadError::InvalidGeometry(format!(
                "slider-crank requires rod_length ({}) > crank_radius ({}) + |offset| ({})",
                self.rod_length,
                self.crank_radius,
                self.offset.abs()
            )));
        }
        Ok(())
    }

    /// Exact analytical TDC, BDC, and piston stroke.
    pub fn stroke_metrics(&self) -> CadResult<(f64, f64, f64, f64, f64)> {
        self.validate()?;
        let r = self.crank_radius;
        let l = self.rod_length;
        let e = self.offset;
        let x_tdc = ((l + r) * (l + r) - e * e).max(0.0).sqrt();
        let x_bdc = ((l - r) * (l - r) - e * e).max(0.0).sqrt();
        let stroke = x_tdc - x_bdc;
        let tdc_angle_deg = (e / (l + r)).clamp(-1.0, 1.0).asin().to_degrees();
        let bdc_angle_deg = 180.0 - (e / (l - r)).clamp(-1.0, 1.0).asin().to_degrees();
        Ok((x_tdc, x_bdc, stroke, tdc_angle_deg, bdc_angle_deg))
    }

    /// Solve exact analytical piston displacement, velocity, and acceleration at `crank_angle_deg`.
    pub fn solve_state(
        &self,
        crank_angle_deg: f64,
        omega_rad_s: f64,
        alpha_rad_s2: f64,
    ) -> CadResult<SliderCrankState> {
        self.validate()?;
        validate_finite("crank_angle_deg", crank_angle_deg)?;
        validate_finite("omega_rad_s", omega_rad_s)?;
        validate_finite("alpha_rad_s2", alpha_rad_s2)?;

        let r = self.crank_radius;
        let l = self.rod_length;
        let e = self.offset;
        let theta = crank_angle_deg.to_radians();
        let (s, c) = theta.sin_cos();

        let y_pin = r * s - e;
        let c_sq = (l * l - y_pin * y_pin).max(1e-18);
        let c_term = c_sq.sqrt();
        let rod_angle_deg = (y_pin / l).clamp(-1.0, 1.0).asin().to_degrees();

        let piston_position = r * c + c_term;
        let u = y_pin * r * c;
        let dx_dtheta = -r * s - u / c_term;
        let du_dtheta = r * r * c * c - y_pin * r * s;
        let d2x_dtheta2 = -r * c - (du_dtheta * c_sq + u * u) / (c_sq * c_term);

        let piston_velocity = dx_dtheta * omega_rad_s;
        let piston_acceleration =
            d2x_dtheta2 * omega_rad_s * omega_rad_s + dx_dtheta * alpha_rad_s2;

        Ok(SliderCrankState {
            crank_angle_deg,
            rod_angle_deg,
            crank_pin: Vec2(r * c, r * s),
            piston_position,
            piston_velocity,
            piston_acceleration,
            dx_dtheta,
            d2x_dtheta2,
        })
    }

    /// Sweep a full 360° crank revolution and compute peak kinematics.
    pub fn sweep_cycle(
        &self,
        steps: usize,
        omega_rad_s: f64,
        alpha_rad_s2: f64,
    ) -> CadResult<SliderCrankReport> {
        let (x_tdc, x_bdc, stroke, tdc_angle_deg, bdc_angle_deg) = self.stroke_metrics()?;
        if !(4..=10_000).contains(&steps) {
            return Err(CadError::InvalidParameter {
                name: "steps".to_string(),
                reason: "must be in 4..=10000".to_string(),
            });
        }
        let mut samples = Vec::with_capacity(steps);
        let mut peak_v = 0.0f64;
        let mut peak_a = 0.0f64;
        for i in 0..steps {
            let deg = 360.0 * (i as f64) / (steps as f64);
            let st = self.solve_state(deg, omega_rad_s, alpha_rad_s2)?;
            peak_v = peak_v.max(st.piston_velocity.abs());
            peak_a = peak_a.max(st.piston_acceleration.abs());
            samples.push(st);
        }
        Ok(SliderCrankReport {
            crank_radius: self.crank_radius,
            rod_length: self.rod_length,
            offset: self.offset,
            x_tdc,
            x_bdc,
            stroke,
            tdc_angle_deg,
            bdc_angle_deg,
            peak_velocity: peak_v,
            peak_acceleration: peak_a,
            samples,
        })
    }
}

// ============================================================================
// 3. Multi-Stage Gear Train & Planetary Gearbox Solver
// ============================================================================

/// Single gear-mesh stage specification (`driver -> [optional idler] -> driven`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct GearStageSpec {
    pub name: String,
    pub driver_teeth: u32,
    pub driven_teeth: u32,
    /// Optional idler gear teeth (preserves speed ratio magnitude while reversing direction once more).
    #[serde(default)]
    pub idler_teeth: Option<u32>,
    /// True if meshing with an internal ring gear (preserves rotation direction per mesh).
    #[serde(default)]
    pub internal_mesh: bool,
    /// Per-mesh mechanical efficiency in `(0.0, 1.0]` (default `0.98`).
    #[serde(default = "default_gear_efficiency")]
    pub efficiency: f64,
}

fn default_gear_efficiency() -> f64 {
    0.98
}

/// Multi-stage gear train specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct GearTrainSpec {
    pub stages: Vec<GearStageSpec>,
    pub input_rpm: f64,
    pub input_torque_nm: f64,
}

/// Per-stage solved gear train metrics.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct GearStageReport {
    pub name: String,
    pub stage_ratio: f64,
    pub stage_efficiency: f64,
    pub output_rpm: f64,
    pub output_torque_nm: f64,
    pub output_power_w: f64,
}

/// Solved multi-stage gear train report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct GearTrainReport {
    /// Signed total reduction ratio `omega_in / omega_out`.
    pub total_ratio: f64,
    pub ratio_magnitude: f64,
    pub direction_reversed: bool,
    pub total_efficiency: f64,
    pub input_rpm: f64,
    pub output_rpm: f64,
    pub input_torque_nm: f64,
    pub output_torque_nm: f64,
    pub input_power_w: f64,
    pub output_power_w: f64,
    pub stages: Vec<GearStageReport>,
}

/// Solve a multi-stage compound gear train for ratio, RPM, torque, and power transmission.
pub fn solve_gear_train(spec: &GearTrainSpec) -> CadResult<GearTrainReport> {
    if spec.stages.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "stages".to_string(),
            reason: "gear train must have at least one stage".to_string(),
        });
    }
    validate_finite("input_rpm", spec.input_rpm)?;
    validate_finite("input_torque_nm", spec.input_torque_nm)?;

    let mut total_ratio = 1.0f64;
    let mut total_eff = 1.0f64;
    let mut cur_rpm = spec.input_rpm;
    let mut cur_torque = spec.input_torque_nm;
    let mut stage_reports = Vec::with_capacity(spec.stages.len());

    let input_omega = spec.input_rpm * 2.0 * PI / 60.0;
    let input_power_w = spec.input_torque_nm * input_omega;

    for st in &spec.stages {
        if st.driver_teeth < 6 || st.driven_teeth < 6 {
            return Err(CadError::InvalidParameter {
                name: format!("stage.{}.teeth", st.name),
                reason: "driver and driven teeth must be >= 6".to_string(),
            });
        }
        if let Some(zi) = st.idler_teeth {
            if zi < 6 {
                return Err(CadError::InvalidParameter {
                    name: format!("stage.{}.idler_teeth", st.name),
                    reason: "idler teeth must be >= 6".to_string(),
                });
            }
        }
        if !st.efficiency.is_finite() || st.efficiency <= 0.0 || st.efficiency > 1.0 {
            return Err(CadError::InvalidParameter {
                name: format!("stage.{}.efficiency", st.name),
                reason: "must be in (0.0, 1.0]".to_string(),
            });
        }

        let base_sign = if st.internal_mesh { 1.0 } else { -1.0 };
        let (sign, stage_eff) = if st.idler_teeth.is_some() {
            // Two meshes: driver->idler (external: -1) and idler->driven (base_sign)
            (-base_sign, st.efficiency * st.efficiency)
        } else {
            (base_sign, st.efficiency)
        };
        let stage_ratio = sign * (st.driven_teeth as f64) / (st.driver_teeth as f64);

        total_ratio *= stage_ratio;
        total_eff *= stage_eff;
        cur_rpm /= stage_ratio;
        cur_torque = cur_torque * stage_ratio * stage_eff;
        let out_omega = cur_rpm * 2.0 * PI / 60.0;
        let out_power = cur_torque * out_omega;

        stage_reports.push(GearStageReport {
            name: st.name.clone(),
            stage_ratio,
            stage_efficiency: stage_eff,
            output_rpm: cur_rpm,
            output_torque_nm: cur_torque,
            output_power_w: out_power,
        });
    }

    let output_omega = cur_rpm * 2.0 * PI / 60.0;
    let output_power_w = cur_torque * output_omega;

    Ok(GearTrainReport {
        total_ratio,
        ratio_magnitude: total_ratio.abs(),
        direction_reversed: total_ratio < 0.0,
        total_efficiency: total_eff,
        input_rpm: spec.input_rpm,
        output_rpm: cur_rpm,
        input_torque_nm: spec.input_torque_nm,
        output_torque_nm: cur_torque,
        input_power_w,
        output_power_w,
        stages: stage_reports,
    })
}

/// Operating mode of a single-stage planetary (epicyclic) gearbox.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum PlanetaryMode {
    /// Ring fixed, sun input, carrier output: `i = 1 + Z_r / Z_s`.
    #[default]
    RingFixedSunInput,
    /// Sun fixed, ring input, carrier output: `i = 1 + Z_s / Z_r`.
    SunFixedRingInput,
    /// Carrier fixed, sun input, ring output: `i = -Z_r / Z_s`.
    CarrierFixedSunInput,
    /// Ring fixed, carrier input, sun output (overdrive): `i = Z_s / (Z_s + Z_r)`.
    RingFixedCarrierInput,
}

/// Planetary (epicyclic) gearbox specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlanetaryGearboxSpec {
    pub sun_teeth: u32,
    pub planet_teeth: u32,
    pub ring_teeth: u32,
    pub planet_count: u32,
    #[serde(default)]
    pub mode: PlanetaryMode,
    #[serde(default = "default_planetary_efficiency")]
    pub efficiency: f64,
    pub input_rpm: f64,
    pub input_torque_nm: f64,
}

fn default_planetary_efficiency() -> f64 {
    0.97
}

/// Solved planetary gearbox report with Willis ratio and geometric assembly checks.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlanetaryGearboxReport {
    pub mode: PlanetaryMode,
    pub coaxial_ok: bool,
    pub equal_spacing_ok: bool,
    pub planet_clearance_ok: bool,
    pub assembly_valid: bool,
    pub gear_ratio: f64,
    pub ratio_magnitude: f64,
    pub direction_reversed: bool,
    pub efficiency: f64,
    pub input_rpm: f64,
    pub output_rpm: f64,
    pub input_torque_nm: f64,
    pub output_torque_nm: f64,
    pub input_power_w: f64,
    pub output_power_w: f64,
}

/// Solve a planetary (epicyclic) gearbox using the exact Willis equation and assembly constraints.
pub fn solve_planetary_gearbox(spec: &PlanetaryGearboxSpec) -> CadResult<PlanetaryGearboxReport> {
    if spec.sun_teeth < 6 || spec.planet_teeth < 6 || spec.ring_teeth < 18 {
        return Err(CadError::InvalidParameter {
            name: "planetary.teeth".to_string(),
            reason: "sun/planet teeth must be >= 6 and ring teeth >= 18".to_string(),
        });
    }
    if spec.planet_count == 0 {
        return Err(CadError::InvalidParameter {
            name: "planet_count".to_string(),
            reason: "must be >= 1".to_string(),
        });
    }
    if !spec.efficiency.is_finite() || spec.efficiency <= 0.0 || spec.efficiency > 1.0 {
        return Err(CadError::InvalidParameter {
            name: "efficiency".to_string(),
            reason: "must be in (0.0, 1.0]".to_string(),
        });
    }
    validate_finite("input_rpm", spec.input_rpm)?;
    validate_finite("input_torque_nm", spec.input_torque_nm)?;

    let zs = spec.sun_teeth as f64;
    let zp = spec.planet_teeth as f64;
    let zr = spec.ring_teeth as f64;

    let coaxial_ok = spec.ring_teeth == spec.sun_teeth + 2 * spec.planet_teeth;
    let equal_spacing_ok = (spec.sun_teeth + spec.ring_teeth).is_multiple_of(spec.planet_count);
    let planet_clearance_ok = if spec.planet_count <= 1 {
        true
    } else {
        (zp + 2.0) < (zs + zp) * (PI / (spec.planet_count as f64)).sin()
    };
    let assembly_valid = coaxial_ok && equal_spacing_ok && planet_clearance_ok;

    let gear_ratio = match spec.mode {
        PlanetaryMode::RingFixedSunInput => 1.0 + zr / zs,
        PlanetaryMode::SunFixedRingInput => 1.0 + zs / zr,
        PlanetaryMode::CarrierFixedSunInput => -(zr / zs),
        PlanetaryMode::RingFixedCarrierInput => zs / (zs + zr),
    };

    let output_rpm = spec.input_rpm / gear_ratio;
    let output_torque_nm = spec.input_torque_nm * gear_ratio * spec.efficiency;
    let input_power_w = spec.input_torque_nm * (spec.input_rpm * 2.0 * PI / 60.0);
    let output_power_w = output_torque_nm * (output_rpm * 2.0 * PI / 60.0);

    Ok(PlanetaryGearboxReport {
        mode: spec.mode,
        coaxial_ok,
        equal_spacing_ok,
        planet_clearance_ok,
        assembly_valid,
        gear_ratio,
        ratio_magnitude: gear_ratio.abs(),
        direction_reversed: gear_ratio < 0.0,
        efficiency: spec.efficiency,
        input_rpm: spec.input_rpm,
        output_rpm,
        input_torque_nm: spec.input_torque_nm,
        output_torque_nm,
        input_power_w,
        output_power_w,
    })
}

// ============================================================================
// 4. Articulated Arm Forward & Inverse Kinematics (Standard DH + LM-DLS IK)
// ============================================================================

/// Kinematic joint actuation type.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum JointKind {
    /// Revolute joint rotating about local Z axis (joint value `q` in radians).
    #[default]
    Revolute,
    /// Prismatic joint translating along local Z axis (joint value `q` in mm).
    Prismatic,
}

/// Single joint of an articulated kinematic chain parameterized by Standard Denavit-Hartenberg (DH).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct KinematicJoint {
    pub name: String,
    #[serde(default)]
    pub kind: JointKind,
    /// DH link length `a` along `X_i` (mm).
    #[serde(default)]
    pub a: f64,
    /// DH link twist `alpha` about `X_i` (radians).
    #[serde(default)]
    pub alpha_rad: f64,
    /// DH link offset `d` along `Z_{i-1}` (mm); for Prismatic joints, `d_eff = d + q`.
    #[serde(default)]
    pub d: f64,
    /// DH joint angle offset `theta_offset` about `Z_{i-1}` (radians); for Revolute joints, `theta_eff = theta_offset + q`.
    #[serde(default)]
    pub theta_offset_rad: f64,
    /// Lower joint limit (radians for Revolute, mm for Prismatic).
    pub min_limit: f64,
    /// Upper joint limit (radians for Revolute, mm for Prismatic).
    pub max_limit: f64,
}

/// Multi-DOF articulated kinematic chain.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct KinematicChain {
    pub name: String,
    #[serde(default)]
    pub base_transform: Transform3D,
    pub joints: Vec<KinematicJoint>,
    /// Tool center point (TCP) offset in the final link frame (mm).
    #[serde(default = "default_vec3_zero")]
    pub tool_offset: Vec3,
}

fn default_vec3_zero() -> Vec3 {
    Vec3::ZERO
}

/// Forward kinematics result for a kinematic chain.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ForwardKinematicsResult {
    pub joint_values: Vec<f64>,
    /// World transforms of every joint frame (`len == joints.len()`).
    pub joint_frames: Vec<Transform3D>,
    /// World positions: `[base_origin, joint_1_origin, ..., end_effector_tcp]`.
    pub joint_positions: Vec<Vec3>,
    /// World transform of the end-effector TCP.
    pub end_effector_pose: Transform3D,
    /// End-effector world position (mm).
    pub end_effector_position: Vec3,
    /// True if all joint values lie within `[min_limit, max_limit]`.
    pub within_limits: bool,
}

/// Workspace reachability summary for an articulated kinematic chain.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct WorkspaceReachReport {
    pub base_origin: Vec3,
    pub dof: usize,
    pub max_reach: f64,
    pub target_distance: f64,
    pub within_max_reach: bool,
}

/// Configuration for the Damped-Least-Squares (Levenberg-Marquardt) numerical IK solver.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct IkOptions {
    #[serde(default = "default_ik_max_iters")]
    pub max_iterations: usize,
    #[serde(default = "default_ik_pos_tol")]
    pub pos_tolerance: f64,
    #[serde(default = "default_ik_rot_tol")]
    pub rot_tolerance_rad: f64,
    #[serde(default = "default_ik_damping")]
    pub initial_damping: f64,
    #[serde(default = "default_true")]
    pub enforce_limits: bool,
    #[serde(default = "default_true")]
    pub multi_start: bool,
}

fn default_ik_max_iters() -> usize {
    250
}
fn default_ik_pos_tol() -> f64 {
    1e-6
}
fn default_ik_rot_tol() -> f64 {
    1e-5
}
fn default_ik_damping() -> f64 {
    1e-2
}
fn default_true() -> bool {
    true
}

impl Default for IkOptions {
    fn default() -> Self {
        Self {
            max_iterations: default_ik_max_iters(),
            pos_tolerance: default_ik_pos_tol(),
            rot_tolerance_rad: default_ik_rot_tol(),
            initial_damping: default_ik_damping(),
            enforce_limits: true,
            multi_start: true,
        }
    }
}

/// Inverse kinematics solver report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct IkSolution {
    pub converged: bool,
    pub reachable: bool,
    pub within_limits: bool,
    pub iterations: usize,
    pub position_error: f64,
    pub orientation_error_rad: f64,
    pub solved_joints: Vec<f64>,
    pub fk_result: ForwardKinematicsResult,
    pub workspace: WorkspaceReachReport,
}

fn dh_transform(a: f64, alpha_rad: f64, d: f64, theta_rad: f64) -> Transform3D {
    let (st, ct) = theta_rad.sin_cos();
    let (sa, ca) = alpha_rad.sin_cos();
    Transform3D {
        rot: [
            [ct, -st * ca, st * sa],
            [st, ct * ca, -ct * sa],
            [0.0, sa, ca],
        ],
        translation: [a * ct, a * st, d],
    }
}

fn mat3_mul(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
        }
    }
    out
}

fn mat3_transpose(a: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    [
        [a[0][0], a[1][0], a[2][0]],
        [a[0][1], a[1][1], a[2][1]],
        [a[0][2], a[1][2], a[2][2]],
    ]
}

/// Exact SO(3) axis-angle rotation error vector mapping `r_cur` to `r_target` (`log(R_target * R_cur^T)`).
fn rotation_error_vec(r_cur: [[f64; 3]; 3], r_target: [[f64; 3]; 3]) -> Vec3 {
    let r_err = mat3_mul(r_target, mat3_transpose(r_cur));
    let trace = r_err[0][0] + r_err[1][1] + r_err[2][2];
    let cos_theta = ((trace - 1.0) * 0.5).clamp(-1.0, 1.0);
    let theta = cos_theta.acos();

    let vee = Vec3(
        r_err[2][1] - r_err[1][2],
        r_err[0][2] - r_err[2][0],
        r_err[1][0] - r_err[0][1],
    );

    if theta < 1e-7 {
        vee.scale(0.5)
    } else if (PI - theta).abs() > 1e-5 {
        let sin_t = theta.sin();
        if sin_t.abs() > 1e-12 {
            vee.scale(theta / (2.0 * sin_t))
        } else {
            vee.scale(0.5)
        }
    } else {
        // Near 180-degree rotation: extract unit axis from diagonal of (R_err + I) / 2
        let ax = ((r_err[0][0] + 1.0) * 0.5).max(0.0).sqrt();
        let ay = ((r_err[1][1] + 1.0) * 0.5).max(0.0).sqrt();
        let az = ((r_err[2][2] + 1.0) * 0.5).max(0.0).sqrt();
        let axis = if ax >= ay && ax >= az && ax > 1e-9 {
            Vec3(
                ax,
                (r_err[0][1] + r_err[1][0]) / (4.0 * ax),
                (r_err[0][2] + r_err[2][0]) / (4.0 * ax),
            )
        } else if ay >= az && ay > 1e-9 {
            Vec3(
                (r_err[0][1] + r_err[1][0]) / (4.0 * ay),
                ay,
                (r_err[1][2] + r_err[2][1]) / (4.0 * ay),
            )
        } else if az > 1e-9 {
            Vec3(
                (r_err[0][2] + r_err[2][0]) / (4.0 * az),
                (r_err[1][2] + r_err[2][1]) / (4.0 * az),
                az,
            )
        } else {
            Vec3(1.0, 0.0, 0.0)
        };
        axis.normalized()
            .unwrap_or(Vec3(1.0, 0.0, 0.0))
            .scale(theta)
    }
}

/// Solve small dense symmetric positive-definite linear system `A x = b` (`dim <= 6`)
/// via Gaussian elimination with partial pivoting (zero panics, zero unsafe).
fn solve_linear_system<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> Option<[f64; N]> {
    for col in 0..N {
        let mut pivot_row = col;
        let mut max_val = a[col][col].abs();
        for (row, r_vals) in a.iter().enumerate().skip(col + 1) {
            let v = r_vals[col].abs();
            if v > max_val {
                max_val = v;
                pivot_row = row;
            }
        }
        if !max_val.is_finite() || max_val < 1e-18 {
            return None;
        }
        if pivot_row != col {
            a.swap(col, pivot_row);
            b.swap(col, pivot_row);
        }
        let diag = a[col][col];
        for row in (col + 1)..N {
            let factor = a[row][col] / diag;
            a[row][col] = 0.0;
            for k in (col + 1)..N {
                a[row][k] -= factor * a[col][k];
            }
            b[row] -= factor * b[col];
        }
    }

    let mut x = [0.0; N];
    for i in (0..N).rev() {
        let mut sum = b[i];
        for k in (i + 1)..N {
            sum -= a[i][k] * x[k];
        }
        let diag = a[i][i];
        if !diag.is_finite() || diag.abs() < 1e-18 {
            return None;
        }
        let val = sum / diag;
        if !val.is_finite() {
            return None;
        }
        x[i] = val;
    }
    Some(x)
}

impl KinematicChain {
    pub fn validate(&self) -> CadResult<()> {
        if self.joints.is_empty() {
            return Err(CadError::InvalidParameter {
                name: "joints".to_string(),
                reason: "kinematic chain must have at least 1 joint".to_string(),
            });
        }
        if !self.tool_offset.is_finite() {
            return Err(CadError::InvalidParameter {
                name: "tool_offset".to_string(),
                reason: "must be finite".to_string(),
            });
        }
        for (idx, j) in self.joints.iter().enumerate() {
            validate_finite(&format!("joints[{idx}].a"), j.a)?;
            validate_finite(&format!("joints[{idx}].alpha_rad"), j.alpha_rad)?;
            validate_finite(&format!("joints[{idx}].d"), j.d)?;
            validate_finite(
                &format!("joints[{idx}].theta_offset_rad"),
                j.theta_offset_rad,
            )?;
            validate_finite(&format!("joints[{idx}].min_limit"), j.min_limit)?;
            validate_finite(&format!("joints[{idx}].max_limit"), j.max_limit)?;
            if j.min_limit > j.max_limit {
                return Err(CadError::InvalidParameter {
                    name: format!("joints[{idx}].limits"),
                    reason: format!("min_limit ({}) > max_limit ({})", j.min_limit, j.max_limit),
                });
            }
        }
        Ok(())
    }

    /// Estimate theoretical workspace maximum radial reach from base origin.
    pub fn check_workspace(&self, target_pos: Vec3) -> CadResult<WorkspaceReachReport> {
        self.validate()?;
        if !target_pos.is_finite() {
            return Err(CadError::InvalidParameter {
                name: "target_pos".to_string(),
                reason: "must be finite".to_string(),
            });
        }
        let mut max_reach = self.tool_offset.norm();
        for j in &self.joints {
            let max_d = match j.kind {
                JointKind::Revolute => j.d.abs(),
                JointKind::Prismatic => (j.d + j.min_limit).abs().max((j.d + j.max_limit).abs()),
            };
            max_reach += j.a.hypot(max_d);
        }
        let base_origin = Vec3(
            self.base_transform.translation[0],
            self.base_transform.translation[1],
            self.base_transform.translation[2],
        );
        let target_distance = target_pos.dist(base_origin);
        let within_max_reach = target_distance <= max_reach + 1e-6;
        Ok(WorkspaceReachReport {
            base_origin,
            dof: self.joints.len(),
            max_reach,
            target_distance,
            within_max_reach,
        })
    }

    /// Compute exact Denavit-Hartenberg forward kinematics for joint vector `q`.
    pub fn forward_kinematics(&self, q: &[f64]) -> CadResult<ForwardKinematicsResult> {
        self.validate()?;
        if q.len() != self.joints.len() {
            return Err(CadError::InvalidParameter {
                name: "q".to_string(),
                reason: format!(
                    "expected {} joint values, got {}",
                    self.joints.len(),
                    q.len()
                ),
            });
        }

        let mut cur = self.base_transform;
        let mut joint_frames = Vec::with_capacity(self.joints.len());
        let mut joint_positions = Vec::with_capacity(self.joints.len() + 2);
        joint_positions.push(Vec3(
            cur.translation[0],
            cur.translation[1],
            cur.translation[2],
        ));

        let mut within_limits = true;
        for (idx, (j, &qi)) in self.joints.iter().zip(q.iter()).enumerate() {
            validate_finite(&format!("q[{idx}]"), qi)?;
            if qi < j.min_limit - 1e-9 || qi > j.max_limit + 1e-9 {
                within_limits = false;
            }
            let (d_eff, theta_eff) = match j.kind {
                JointKind::Revolute => (j.d, j.theta_offset_rad + qi),
                JointKind::Prismatic => (j.d + qi, j.theta_offset_rad),
            };
            let local_tf = dh_transform(j.a, j.alpha_rad, d_eff, theta_eff);
            cur = cur.compose(&local_tf);
            joint_frames.push(cur);
            joint_positions.push(Vec3(
                cur.translation[0],
                cur.translation[1],
                cur.translation[2],
            ));
        }

        let end_effector_pose = cur.compose(&Transform3D::from_translation(self.tool_offset));
        let end_effector_position = Vec3(
            end_effector_pose.translation[0],
            end_effector_pose.translation[1],
            end_effector_pose.translation[2],
        );
        if self.tool_offset.norm_sq() > 0.0 {
            joint_positions.push(end_effector_position);
        }

        Ok(ForwardKinematicsResult {
            joint_values: q.to_vec(),
            joint_frames,
            joint_positions,
            end_effector_pose,
            end_effector_position,
            within_limits,
        })
    }

    /// Compute the exact geometric Jacobian `6 x N` (`[vx, vy, vz, wx, wy, wz]` per joint column)
    /// at joint configuration `q`.
    pub fn geometric_jacobian(&self, q: &[f64]) -> CadResult<Vec<[f64; 6]>> {
        let fk = self.forward_kinematics(q)?;
        let pe = fk.end_effector_position;
        let mut cols = Vec::with_capacity(self.joints.len());

        for (i, j) in self.joints.iter().enumerate() {
            let prev_frame = if i == 0 {
                self.base_transform
            } else {
                fk.joint_frames
                    .get(i - 1)
                    .copied()
                    .unwrap_or(self.base_transform)
            };
            let z_axis = prev_frame.apply_dir(Vec3(0.0, 0.0, 1.0));
            let p_prev = Vec3(
                prev_frame.translation[0],
                prev_frame.translation[1],
                prev_frame.translation[2],
            );
            let col = match j.kind {
                JointKind::Revolute => {
                    let jv = z_axis.cross(pe - p_prev);
                    [jv.0, jv.1, jv.2, z_axis.0, z_axis.1, z_axis.2]
                }
                JointKind::Prismatic => [z_axis.0, z_axis.1, z_axis.2, 0.0, 0.0, 0.0],
            };
            cols.push(col);
        }
        Ok(cols)
    }

    fn clamp_joints(&self, q: &mut [f64], enforce: bool) {
        if !enforce {
            return;
        }
        for (qi, j) in q.iter_mut().zip(self.joints.iter()) {
            *qi = qi.clamp(j.min_limit, j.max_limit);
        }
    }

    fn build_seeds(
        &self,
        initial_q: Option<&[f64]>,
        multi_start: bool,
    ) -> CadResult<Vec<Vec<f64>>> {
        let n = self.joints.len();
        let mut seeds = Vec::new();
        if let Some(q0) = initial_q {
            if q0.len() != n {
                return Err(CadError::InvalidParameter {
                    name: "initial_q".to_string(),
                    reason: format!("expected {n} joint values, got {}", q0.len()),
                });
            }
            for (idx, &v) in q0.iter().enumerate() {
                validate_finite(&format!("initial_q[{idx}]"), v)?;
            }
            seeds.push(q0.to_vec());
        } else {
            let mid: Vec<f64> = self
                .joints
                .iter()
                .map(|j| 0.5 * (j.min_limit + j.max_limit))
                .collect();
            seeds.push(mid);
        }

        if multi_start {
            // Deterministic diversified seeds to avoid elbow/wrist singularities and local minima
            let patterns: [&[f64]; 7] = [
                &[0.35, -0.55, 0.45, -0.35, 0.45, -0.25],
                &[-0.45, 0.65, -0.55, 0.35, -0.45, 0.35],
                &[0.8, 0.4, -0.8, 0.2, 0.6, -0.4],
                &[-0.9, -0.3, 0.9, -0.5, -0.6, 0.5],
                &[1.2, -0.7, 0.5, 0.8, -0.7, 0.3],
                &[-1.2, 0.7, -0.5, -0.8, 0.7, -0.3],
                &[0.15, 0.25, 0.15, 0.25, 0.15, 0.25],
            ];
            for pat in patterns {
                let mut s = Vec::with_capacity(n);
                for (i, j) in self.joints.iter().enumerate() {
                    let mid = 0.5 * (j.min_limit + j.max_limit);
                    let half = 0.5 * (j.max_limit - j.min_limit);
                    let p = pat[i % pat.len()];
                    let val = match j.kind {
                        JointKind::Revolute => {
                            let span = half.min(PI);
                            (mid + 0.5 * p * span).clamp(j.min_limit, j.max_limit)
                        }
                        JointKind::Prismatic => {
                            (mid + 0.4 * p * half).clamp(j.min_limit, j.max_limit)
                        }
                    };
                    s.push(val);
                }
                seeds.push(s);
            }
        }

        Ok(seeds)
    }

    /// Solve 3-DOF target position Inverse Kinematics via Levenberg-Marquardt Damped Least Squares
    /// with joint-limit clamping and workspace reachability verification.
    pub fn solve_ik_position(
        &self,
        target_pos: Vec3,
        initial_q: Option<&[f64]>,
        options: &IkOptions,
    ) -> CadResult<IkSolution> {
        let workspace = self.check_workspace(target_pos)?;
        validate_positive("pos_tolerance", options.pos_tolerance)?;
        validate_positive("initial_damping", options.initial_damping)?;

        let seeds = self.build_seeds(initial_q, options.multi_start)?;
        let mut best: Option<(f64, usize, Vec<f64>, ForwardKinematicsResult)> = None;

        for mut q in seeds {
            self.clamp_joints(&mut q, options.enforce_limits);
            let mut lambda = options.initial_damping;
            let mut fk = self.forward_kinematics(&q)?;
            let mut err_vec = target_pos - fk.end_effector_position;
            let mut err_norm = err_vec.norm();
            let mut used_iters = 0usize;

            for iter in 0..options.max_iterations {
                used_iters = iter + 1;
                if err_norm <= options.pos_tolerance {
                    break;
                }
                let jac = self.geometric_jacobian(&q)?;
                let mut jjt = [[0.0f64; 3]; 3];
                for col in &jac {
                    for r in 0..3 {
                        for c in 0..3 {
                            jjt[r][c] += col[r] * col[c];
                        }
                    }
                }
                let lam2 = lambda * lambda;
                jjt[0][0] += lam2;
                jjt[1][1] += lam2;
                jjt[2][2] += lam2;

                let rhs = [err_vec.0, err_vec.1, err_vec.2];
                let Some(y) = solve_linear_system::<3>(jjt, rhs) else {
                    lambda = (lambda * 4.0).min(1e4);
                    continue;
                };

                let mut dq = Vec::with_capacity(q.len());
                let mut max_step = 0.0f64;
                for (i, col) in jac.iter().enumerate() {
                    let step = col[0] * y[0] + col[1] * y[1] + col[2] * y[2];
                    let clamped_step = match self.joints.get(i).map(|j| j.kind) {
                        Some(JointKind::Revolute) => step.clamp(-0.5, 0.5),
                        _ => step,
                    };
                    max_step = max_step.max(clamped_step.abs());
                    dq.push(clamped_step);
                }
                if max_step < 1e-13 {
                    break;
                }

                let mut accepted = false;
                for scale in [1.0, 0.5, 0.25] {
                    let mut q_try = q.clone();
                    for (qi, &dqi) in q_try.iter_mut().zip(dq.iter()) {
                        *qi += dqi * scale;
                    }
                    self.clamp_joints(&mut q_try, options.enforce_limits);
                    let fk_try = self.forward_kinematics(&q_try)?;
                    let e_try = target_pos - fk_try.end_effector_position;
                    let n_try = e_try.norm();
                    if n_try < err_norm - 1e-13 {
                        q = q_try;
                        fk = fk_try;
                        err_vec = e_try;
                        err_norm = n_try;
                        lambda = (lambda * 0.5).max(1e-7);
                        accepted = true;
                        break;
                    }
                }
                if !accepted {
                    lambda = (lambda * 4.0).min(1e4);
                    if lambda >= 1e4 {
                        break;
                    }
                }
            }

            let is_better = match &best {
                None => true,
                Some((best_err, _, _, _)) => err_norm < *best_err,
            };
            if is_better {
                best = Some((err_norm, used_iters, q, fk));
            }
            if err_norm <= options.pos_tolerance {
                break;
            }
        }

        let (position_error, iterations, solved_joints, fk_result) = best.ok_or_else(|| {
            CadError::InvalidGeometry("IK solver produced no candidate solution".to_string())
        })?;
        let converged = position_error <= options.pos_tolerance;
        let reachable = workspace.within_max_reach && converged;
        let within_limits = fk_result.within_limits;

        Ok(IkSolution {
            converged,
            reachable,
            within_limits,
            iterations,
            position_error,
            orientation_error_rad: 0.0,
            solved_joints,
            fk_result,
            workspace,
        })
    }

    /// Solve 6-DOF full pose (position + orientation) Inverse Kinematics via Levenberg-Marquardt
    /// Damped Least Squares with joint-limit clamping and workspace reachability verification.
    pub fn solve_ik_pose(
        &self,
        target_pose: &Transform3D,
        initial_q: Option<&[f64]>,
        options: &IkOptions,
    ) -> CadResult<IkSolution> {
        let target_pos = Vec3(
            target_pose.translation[0],
            target_pose.translation[1],
            target_pose.translation[2],
        );
        let workspace = self.check_workspace(target_pos)?;
        validate_positive("pos_tolerance", options.pos_tolerance)?;
        validate_positive("rot_tolerance_rad", options.rot_tolerance_rad)?;
        validate_positive("initial_damping", options.initial_damping)?;

        // Characteristic length scale to balance mm position error and radian orientation error
        let char_len = workspace.max_reach.max(10.0);
        let seeds = self.build_seeds(initial_q, options.multi_start)?;
        let mut best: Option<(f64, f64, f64, usize, Vec<f64>, ForwardKinematicsResult)> = None;

        for mut q in seeds {
            self.clamp_joints(&mut q, options.enforce_limits);
            let mut lambda = options.initial_damping;
            let mut fk = self.forward_kinematics(&q)?;
            let mut ep = target_pos - fk.end_effector_position;
            let mut ew = rotation_error_vec(fk.end_effector_pose.rot, target_pose.rot);
            let mut pos_err = ep.norm();
            let mut rot_err = ew.norm();
            let mut cost = (pos_err / char_len).hypot(rot_err);
            let mut used_iters = 0usize;

            for iter in 0..options.max_iterations {
                used_iters = iter + 1;
                if pos_err <= options.pos_tolerance && rot_err <= options.rot_tolerance_rad {
                    break;
                }
                let jac = self.geometric_jacobian(&q)?;
                // Scale linear rows by 1 / char_len for well-conditioned 6x6 normal equations
                let inv_l = 1.0 / char_len;
                let mut jjt = [[0.0f64; 6]; 6];
                for col in &jac {
                    let s_col = [
                        col[0] * inv_l,
                        col[1] * inv_l,
                        col[2] * inv_l,
                        col[3],
                        col[4],
                        col[5],
                    ];
                    for r in 0..6 {
                        for c in 0..6 {
                            jjt[r][c] += s_col[r] * s_col[c];
                        }
                    }
                }
                let lam2 = lambda * lambda;
                for (d, row) in jjt.iter_mut().enumerate() {
                    row[d] += lam2;
                }
                let rhs = [ep.0 * inv_l, ep.1 * inv_l, ep.2 * inv_l, ew.0, ew.1, ew.2];
                let Some(y) = solve_linear_system::<6>(jjt, rhs) else {
                    lambda = (lambda * 4.0).min(1e4);
                    continue;
                };

                let mut dq = Vec::with_capacity(q.len());
                let mut max_step = 0.0f64;
                for (i, col) in jac.iter().enumerate() {
                    let s_col = [
                        col[0] * inv_l,
                        col[1] * inv_l,
                        col[2] * inv_l,
                        col[3],
                        col[4],
                        col[5],
                    ];
                    let mut step = 0.0;
                    for k in 0..6 {
                        step += s_col[k] * y[k];
                    }
                    let clamped = match self.joints.get(i).map(|j| j.kind) {
                        Some(JointKind::Revolute) => step.clamp(-0.5, 0.5),
                        _ => step,
                    };
                    max_step = max_step.max(clamped.abs());
                    dq.push(clamped);
                }
                if max_step < 1e-13 {
                    break;
                }

                let mut accepted = false;
                for scale in [1.0, 0.5, 0.25] {
                    let mut q_try = q.clone();
                    for (qi, &dqi) in q_try.iter_mut().zip(dq.iter()) {
                        *qi += dqi * scale;
                    }
                    self.clamp_joints(&mut q_try, options.enforce_limits);
                    let fk_try = self.forward_kinematics(&q_try)?;
                    let ep_try = target_pos - fk_try.end_effector_position;
                    let ew_try = rotation_error_vec(fk_try.end_effector_pose.rot, target_pose.rot);
                    let pe_try = ep_try.norm();
                    let re_try = ew_try.norm();
                    let cost_try = (pe_try / char_len).hypot(re_try);
                    if cost_try < cost - 1e-13 {
                        q = q_try;
                        fk = fk_try;
                        ep = ep_try;
                        ew = ew_try;
                        pos_err = pe_try;
                        rot_err = re_try;
                        cost = cost_try;
                        lambda = (lambda * 0.5).max(1e-7);
                        accepted = true;
                        break;
                    }
                }
                if !accepted {
                    lambda = (lambda * 4.0).min(1e4);
                    if lambda >= 1e4 {
                        break;
                    }
                }
            }

            let is_better = match &best {
                None => true,
                Some((best_cost, _, _, _, _, _)) => cost < *best_cost,
            };
            if is_better {
                best = Some((cost, pos_err, rot_err, used_iters, q, fk));
            }
            if pos_err <= options.pos_tolerance && rot_err <= options.rot_tolerance_rad {
                break;
            }
        }

        let (_, position_error, orientation_error_rad, iterations, solved_joints, fk_result) = best
            .ok_or_else(|| {
                CadError::InvalidGeometry("IK pose solver produced no candidate".to_string())
            })?;
        let converged = position_error <= options.pos_tolerance
            && orientation_error_rad <= options.rot_tolerance_rad;
        let reachable = workspace.within_max_reach && converged;
        let within_limits = fk_result.within_limits;

        Ok(IkSolution {
            converged,
            reachable,
            within_limits,
            iterations,
            position_error,
            orientation_error_rad,
            solved_joints,
            fk_result,
            workspace,
        })
    }
}

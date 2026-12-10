use crate::error::{CadError, CadResult};
use crate::math::Vec3;
use crate::mesh::TriangleMesh;
use crate::nurbs::NurbsSurface;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// Maximum number of finishing passes permitted per 3-axis CAM job.
pub const MAX_SURFACE_CAM_PASSES: usize = 2_000;
/// Maximum number of cutter-location (CL) points permitted per 3-axis CAM job.
pub const MAX_SURFACE_CAM_CL_POINTS: usize = 200_000;
/// Default chordal tolerance (mm) used for adaptive linear-segment refinement.
pub const DEFAULT_CHORD_TOLERANCE_MM: f64 = 0.0005;
/// Default gouge detection threshold (mm, 1 micron = 0.001 mm).
pub const DEFAULT_GOUGE_TOLERANCE_MM: f64 = 0.001;

fn default_safe_z_clearance_mm() -> f64 {
    10.0
}

fn default_chord_tolerance_mm() -> f64 {
    DEFAULT_CHORD_TOLERANCE_MM
}

fn default_gouge_tolerance_mm() -> f64 {
    DEFAULT_GOUGE_TOLERANCE_MM
}

fn default_taper_ratio() -> f64 {
    1.0
}

fn default_true() -> bool {
    true
}

fn default_rapid_rate() -> f64 {
    3_000.0
}

fn default_verify_grid() -> usize {
    64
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

/// Target 3D surface for 3-axis ball-end surface finishing CAM.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum SurfaceCamTarget {
    /// Spherical dome cap of sphere radius `sphere_radius_mm` rising `dome_height_mm` above `base_z_mm`,
    /// bounded inside a square stock footprint `[-half_span, +half_span]^2`.
    SphericalDome {
        sphere_radius_mm: f64,
        dome_height_mm: f64,
        #[serde(default)]
        base_z_mm: f64,
        /// Optional radial padding around dome footprint on the flat base (mm, default `2.0`).
        #[serde(default = "default_dome_margin")]
        margin_mm: f64,
    },
    /// Cylindrical fillet (concave trough when `concave = true`, or convex ridge when `concave = false`)
    /// extruded along the Y axis over `[-width_x_mm/2, width_x_mm/2] x [-length_y_mm/2, length_y_mm/2]`.
    CylindricalFillet {
        fillet_radius_mm: f64,
        /// Half-width of the circular arc zone in X (must be `> 0` and `<= 0.98 * fillet_radius_mm`).
        arc_half_width_mm: f64,
        /// Total stock width in X (`>= 2 * arc_half_width_mm`).
        width_x_mm: f64,
        /// Stock length along Y (`> 0`).
        length_y_mm: f64,
        #[serde(default)]
        base_z_mm: f64,
        #[serde(default = "default_true")]
        concave: bool,
    },
    /// Hyperbolic paraboloid saddle `z(x, y) = base_z_mm + coeff_x * x^2 - coeff_y * y^2`
    /// over `[-width_x_mm/2, width_x_mm/2] x [-length_y_mm/2, length_y_mm/2]`.
    SaddleParaboloid {
        width_x_mm: f64,
        length_y_mm: f64,
        coeff_x: f64,
        coeff_y: f64,
        #[serde(default)]
        base_z_mm: f64,
    },
    /// NACA 4-digit airfoil wing surface (e.g. `"2412"`, `"0012"`, `"4415"`) over chord `X in [0, chord]`
    /// and span `Y in [0, span]` with optional linear taper `taper_ratio in (0.1, 1.0]`.
    NacaAirfoilWing {
        naca_code: String,
        chord_mm: f64,
        span_mm: f64,
        #[serde(default = "default_taper_ratio")]
        taper_ratio: f64,
        #[serde(default)]
        base_z_mm: f64,
    },
    /// Freeform tensor-product B-Spline / NURBS surface (`NurbsSurface`).
    BSplineSurface {
        surface: NurbsSurface,
        /// Tessellation grid density per axis for exact drop-cutter evaluation (default `48`).
        #[serde(default = "default_nurbs_grid")]
        grid_resolution: usize,
    },
}

fn default_dome_margin() -> f64 {
    2.0
}

fn default_nurbs_grid() -> usize {
    48
}

/// 3-axis ball-end finishing toolpath strategy.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum SurfaceCamStrategy {
    /// Parallel raster scanlines at `raster_angle_deg` (`0` = passes along X stepping in Y).
    RasterParallel {
        /// Horizontal stepover `s` (mm); if `None`, computed automatically from `target_scallop_mm`.
        #[serde(default)]
        stepover_mm: Option<f64>,
        /// Target theoretical scallop height `h` (mm) used when `stepover_mm` is `None`.
        #[serde(default)]
        target_scallop_mm: Option<f64>,
        /// Raster orientation angle in degrees (default `0.0`).
        #[serde(default)]
        raster_angle_deg: f64,
        /// Alternate pass direction (true = ZigZag, false = OneWay with rapid retract).
        #[serde(default = "default_true")]
        zigzag: bool,
        /// Maximum nominal sample spacing along each pass (mm, default `1.5`).
        #[serde(default = "default_sample_step")]
        sample_step_mm: f64,
    },
    /// Constant-Z waterline iso-contour slices stepped downward by `stepdown_mm`.
    ConstantZWaterline {
        /// Vertical stepdown `dz` between waterlines (mm); if `None`, computed from `target_scallop_mm`.
        #[serde(default)]
        stepdown_mm: Option<f64>,
        /// Target scallop height `h` (mm) on a vertical wall used when `stepdown_mm` is `None`.
        #[serde(default)]
        target_scallop_mm: Option<f64>,
        /// XY marching-squares grid resolution per axis (default `64`).
        #[serde(default = "default_waterline_grid")]
        grid_resolution: usize,
    },
}

fn default_sample_step() -> f64 {
    1.5
}

fn default_waterline_grid() -> usize {
    64
}

/// Output CNC G-code controller dialect.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum GCodeDialect {
    #[default]
    Grbl,
    Fanuc,
}

/// Ball-end mill cutting tool and machining feed parameters.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct BallEndToolSpec {
    /// Ball-end mill radius `R = D / 2` (mm, `> 0`).
    pub ball_radius_mm: f64,
    /// Cutting feed rate `F` (mm/min, `> 0`).
    pub feed_rate_mm_min: f64,
    /// Vertical plunge feed rate `F_plunge` (mm/min, `> 0`).
    pub plunge_rate_mm_min: f64,
    /// Rapid traverse rate (mm/min, `> 0`, default `3000.0`).
    #[serde(default = "default_rapid_rate")]
    pub rapid_rate_mm_min: f64,
    /// Spindle speed (RPM, `> 0`).
    pub spindle_rpm: f64,
    /// Rapid clearance height above maximum surface Z (mm, default `10.0`).
    #[serde(default = "default_safe_z_clearance_mm")]
    pub safe_z_clearance_mm: f64,
}

/// Complete specification for a 3-axis ball-end surface finishing CAM job.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SurfaceCamJobSpec {
    pub name: String,
    pub target: SurfaceCamTarget,
    pub tool: BallEndToolSpec,
    pub strategy: SurfaceCamStrategy,
    #[serde(default)]
    pub dialect: GCodeDialect,
    /// Adaptive linear chord tolerance (mm, default `0.0005`).
    #[serde(default = "default_chord_tolerance_mm")]
    pub chord_tolerance_mm: f64,
    /// Independent verifier gouge threshold (mm, default `0.001`).
    #[serde(default = "default_gouge_tolerance_mm")]
    pub gouge_tolerance_mm: f64,
    /// Independent verification grid resolution per axis (default `64`).
    #[serde(default = "default_verify_grid")]
    pub verify_grid_resolution: usize,
}

/// Parsed 4-digit NACA airfoil parameters.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Naca4Params {
    /// Max camber fraction `m = d1 / 100`.
    pub max_camber_frac: f64,
    /// Chordwise position of max camber `p = d2 / 10`.
    pub camber_pos_frac: f64,
    /// Max thickness fraction `t = d34 / 100`.
    pub max_thickness_frac: f64,
}

/// Sampled NACA 4-digit airfoil station at normalized chord `xi in [0, 1]`.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Naca4Sample {
    pub xi: f64,
    pub camber_z_mm: f64,
    pub half_thickness_mm: f64,
    pub upper_x_mm: f64,
    pub upper_z_mm: f64,
    pub lower_x_mm: f64,
    pub lower_z_mm: f64,
}

/// Parse a 4-digit NACA airfoil designation (e.g. `"2412"`, `"0012"`, `"4415"`).
pub fn parse_naca4_code(code: &str) -> CadResult<Naca4Params> {
    let trimmed = code.trim();
    let trimmed = trimmed
        .strip_prefix("NACA")
        .or_else(|| trimmed.strip_prefix("naca"))
        .unwrap_or(trimmed)
        .trim();
    let [b0, b1, b2, b3] = match trimmed.as_bytes() {
        [b0, b1, b2, b3]
            if b0.is_ascii_digit()
                && b1.is_ascii_digit()
                && b2.is_ascii_digit()
                && b3.is_ascii_digit() =>
        {
            [*b0, *b1, *b2, *b3]
        }
        _ => {
            return Err(CadError::InvalidParameter {
                name: "naca_code".to_string(),
                reason: format!("expected 4 ASCII digits (e.g. \"2412\"), got `{code}`"),
            });
        }
    };
    let d1 = (b0 - b'0') as f64;
    let d2 = (b1 - b'0') as f64;
    let d34 = ((b2 - b'0') as u32 * 10 + (b3 - b'0') as u32) as f64;
    if d34 < 1.0 || d34 > 40.0 {
        return Err(CadError::InvalidParameter {
            name: "naca_code".to_string(),
            reason: format!("thickness ratio {d34:.0}% must be in 1..=40%"),
        });
    }
    if d1 > 0.0 && (d2 < 1.0 || d2 > 9.0) {
        return Err(CadError::InvalidParameter {
            name: "naca_code".to_string(),
            reason: format!(
                "cambered NACA airfoil requires max camber position digit 1..=9, got {d2:.0}"
            ),
        });
    }
    Ok(Naca4Params {
        max_camber_frac: d1 / 100.0,
        camber_pos_frac: d2 / 10.0,
        max_thickness_frac: d34 / 100.0,
    })
}

/// Evaluate exact closed-trailing-edge NACA 4-digit airfoil coordinates at `xi in [0, 1]`.
pub fn eval_naca4_profile(code: &str, chord_mm: f64, xi: f64) -> CadResult<Naca4Sample> {
    validate_positive("chord_mm", chord_mm)?;
    validate_finite("xi", xi)?;
    if !(0.0..=1.0).contains(&xi) {
        return Err(CadError::InvalidParameter {
            name: "xi".to_string(),
            reason: format!("normalized chord xi must be in [0, 1], got {xi}"),
        });
    }
    let p = parse_naca4_code(code)?;
    Ok(eval_naca4_raw(p, chord_mm, xi))
}

fn eval_naca4_raw(p: Naca4Params, chord_mm: f64, xi: f64) -> Naca4Sample {
    let x = xi.clamp(0.0, 1.0);
    // Standard closed-trailing-edge NACA 4-digit thickness polynomial
    let yt = 5.0
        * p.max_thickness_frac
        * chord_mm
        * (0.2969 * x.sqrt() - 0.1260 * x - 0.3516 * x * x + 0.2843 * x.powi(3)
            - 0.1036 * x.powi(4));

    let (yc, dyc_dx) = if p.max_camber_frac <= 0.0 || p.camber_pos_frac <= 0.0 {
        (0.0, 0.0)
    } else if x < p.camber_pos_frac {
        let m = p.max_camber_frac;
        let pp = p.camber_pos_frac;
        (
            (m * chord_mm / (pp * pp)) * (2.0 * pp * x - x * x),
            (2.0 * m / (pp * pp)) * (pp - x),
        )
    } else {
        let m = p.max_camber_frac;
        let pp = p.camber_pos_frac;
        let om = 1.0 - pp;
        (
            (m * chord_mm / (om * om)) * ((1.0 - 2.0 * pp) + 2.0 * pp * x - x * x),
            (2.0 * m / (om * om)) * (pp - x),
        )
    };

    let theta = dyc_dx.atan();
    let (st, ct) = theta.sin_cos();
    let x_chord = x * chord_mm;
    Naca4Sample {
        xi: x,
        camber_z_mm: yc,
        half_thickness_mm: yt,
        upper_x_mm: x_chord - yt * st,
        upper_z_mm: yc + yt * ct,
        lower_x_mm: x_chord + yt * st,
        lower_z_mm: yc - yt * ct,
    }
}

/// Exact ball-end mill cusp / scallop height on a planar surface:
/// `h = R - sqrt(R^2 - (s / 2)^2)`.
pub fn ball_end_scallop_height(ball_radius_mm: f64, stepover_mm: f64) -> CadResult<f64> {
    validate_positive("ball_radius_mm", ball_radius_mm)?;
    validate_finite("stepover_mm", stepover_mm)?;
    if stepover_mm < 0.0 || stepover_mm > 2.0 * ball_radius_mm + 1e-12 {
        return Err(CadError::InvalidParameter {
            name: "stepover_mm".to_string(),
            reason: format!(
                "must be in [0, 2*R] = [0, {:.6}], got {stepover_mm}",
                2.0 * ball_radius_mm
            ),
        });
    }
    let half_s = 0.5 * stepover_mm;
    let rad_sq = (ball_radius_mm * ball_radius_mm - half_s * half_s).max(0.0);
    // Numerically stable evaluation avoiding cancellation when s << R:
    // R - sqrt(R^2 - (s/2)^2) = (s/2)^2 / (R + sqrt(R^2 - (s/2)^2))
    Ok((half_s * half_s) / (ball_radius_mm + rad_sq.sqrt()))
}

/// Exact stepover `s` required to achieve target scallop height `h` with ball radius `R`:
/// `s = 2 * sqrt(2 * R * h - h^2)`.
pub fn stepover_for_scallop(ball_radius_mm: f64, target_scallop_mm: f64) -> CadResult<f64> {
    validate_positive("ball_radius_mm", ball_radius_mm)?;
    validate_positive("target_scallop_mm", target_scallop_mm)?;
    if target_scallop_mm > ball_radius_mm + 1e-12 {
        return Err(CadError::InvalidParameter {
            name: "target_scallop_mm".to_string(),
            reason: format!(
                "target scallop ({target_scallop_mm}) cannot exceed ball radius ({ball_radius_mm})"
            ),
        });
    }
    let h = target_scallop_mm.min(ball_radius_mm);
    let inner = (2.0 * ball_radius_mm * h - h * h).max(0.0);
    Ok(2.0 * inner.sqrt())
}

/// Single 3-axis cutter-location (CL) point along a finishing pass.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct SurfaceClPoint {
    /// Ball sphere center `(x_c, y_c, z_c)` (mm).
    pub ball_center: Vec3,
    /// Programmed tool tip `(x_c, y_c, z_c - R)` (mm) emitted in G-code.
    pub tool_tip: Vec3,
    /// Local surface tilt angle from horizontal (degrees) used for slope-adjusted scallop estimate.
    pub local_slope_deg: f64,
}

/// Single continuous cutting pass (rapid lead-in -> plunge -> G1 CL polyline -> retract).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SurfaceToolpathPass {
    pub pass_index: usize,
    /// Nominal Z level for constant-Z waterline passes (`None` for raster parallel).
    pub waterline_z_mm: Option<f64>,
    pub closed_loop: bool,
    pub points: Vec<SurfaceClPoint>,
}

/// Independent geometric gouge verification report across all CL points & cutting segments.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SurfaceGougeReport {
    pub checked_cl_points: usize,
    pub checked_segment_subsamples: usize,
    pub checked_surface_samples: usize,
    pub gouge_tolerance_mm: f64,
    pub gouge_count: usize,
    pub max_gouge_depth_mm: f64,
    pub min_clearance_mm: f64,
    pub gouge_free: bool,
}

/// Complete 3-axis ball-end surface finishing CAM report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SurfaceCamReport {
    pub name: String,
    pub strategy_name: String,
    pub dialect: GCodeDialect,
    pub ball_radius_mm: f64,
    pub effective_step_mm: f64,
    /// Exact planar cusp/scallop height `h = R - sqrt(R^2 - (s/2)^2)` (mm).
    pub theoretical_scallop_height_mm: f64,
    /// Slope-adjusted maximum estimated scallop height across all sampled CL points (mm).
    pub max_estimated_surface_scallop_mm: f64,
    /// Slope-adjusted mean estimated scallop height across all sampled CL points (mm).
    pub mean_estimated_surface_scallop_mm: f64,
    pub safe_z_mm: f64,
    pub domain_min: [f64; 3],
    pub domain_max: [f64; 3],
    pub pass_count: usize,
    pub cl_point_count: usize,
    pub rapid_distance_mm: f64,
    pub plunge_distance_mm: f64,
    pub cutting_distance_mm: f64,
    pub total_distance_mm: f64,
    pub estimated_cycle_time_sec: f64,
    pub estimated_cycle_time_min: f64,
    pub gcode_line_count: usize,
    pub gouge_report: SurfaceGougeReport,
}

/// Full output of 3-axis ball-end surface finishing CAM synthesis.
#[derive(Debug, Clone)]
pub struct SurfaceCamResult {
    pub report: SurfaceCamReport,
    pub passes: Vec<SurfaceToolpathPass>,
    pub gcode: String,
}

// ============================================================================
// Internal Surface Evaluator & Exact Drop-Cutter Kernel
// ============================================================================

struct SurfaceTriGrid {
    tris: Vec<[Vec3; 3]>,
    tri_normals: Vec<Vec3>,
    tri_uvs: Vec<(f64, f64)>,
    u_domain: (f64, f64),
    v_domain: (f64, f64),
    du_cell: f64,
    dv_cell: f64,
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
    cell_size: f64,
    buckets: BTreeMap<(i32, i32), Vec<usize>>,
}

impl SurfaceTriGrid {
    fn from_nurbs(surface: &NurbsSurface, res: usize, cell_hint: f64) -> CadResult<Self> {
        let nu = res.clamp(8, 128);
        let nv = res.clamp(8, 128);
        let ((u_min, u_max), (v_min, v_max)) = surface.domain()?;
        let du_cell = (u_max - u_min) / (nu as f64);
        let dv_cell = (v_max - v_min) / (nv as f64);

        let mut grid = Vec::with_capacity((nu + 1) * (nv + 1));
        let mut bmin = [f64::INFINITY; 3];
        let mut bmax = [f64::NEG_INFINITY; 3];

        for iu in 0..=nu {
            let u = u_min + du_cell * (iu as f64);
            for iv in 0..=nv {
                let v = v_min + dv_cell * (iv as f64);
                let p = surface.evaluate(u, v)?;
                bmin[0] = bmin[0].min(p.0);
                bmin[1] = bmin[1].min(p.1);
                bmin[2] = bmin[2].min(p.2);
                bmax[0] = bmax[0].max(p.0);
                bmax[1] = bmax[1].max(p.1);
                bmax[2] = bmax[2].max(p.2);
                grid.push(p);
            }
        }

        let stride = nv + 1;
        let mut tris = Vec::with_capacity(nu * nv * 2);
        let mut tri_normals = Vec::with_capacity(nu * nv * 2);
        let mut tri_uvs = Vec::with_capacity(nu * nv * 2);
        let cell_size = cell_hint.max(1.0);
        let mut buckets: BTreeMap<(i32, i32), Vec<usize>> = BTreeMap::new();

        let mut push_tri = |a: Vec3, b: Vec3, c: Vec3, uc: f64, vc: f64| {
            let n = (b - a).cross(c - a);
            let len = n.norm();
            if len <= 1e-14 {
                return;
            }
            let mut unit_n = n.scale(1.0 / len);
            if unit_n.2 < 0.0 {
                unit_n = unit_n.scale(-1.0);
            }
            let idx = tris.len();
            let min_x = a.0.min(b.0).min(c.0);
            let max_x = a.0.max(b.0).max(c.0);
            let min_y = a.1.min(b.1).min(c.1);
            let max_y = a.1.max(b.1).max(c.1);
            let ix0 = (min_x / cell_size).floor() as i32;
            let ix1 = (max_x / cell_size).floor() as i32;
            let iy0 = (min_y / cell_size).floor() as i32;
            let iy1 = (max_y / cell_size).floor() as i32;
            for ix in ix0..=ix1 {
                for iy in iy0..=iy1 {
                    buckets.entry((ix, iy)).or_default().push(idx);
                }
            }
            tris.push([a, b, c]);
            tri_normals.push(unit_n);
            tri_uvs.push((uc, vc));
        };

        for iu in 0..nu {
            let u0 = u_min + du_cell * (iu as f64);
            let u_mid = u0 + 0.5 * du_cell;
            for iv in 0..nv {
                let v0 = v_min + dv_cell * (iv as f64);
                let v_mid = v0 + 0.5 * dv_cell;
                if let (Some(&p00), Some(&p10), Some(&p01), Some(&p11)) = (
                    grid.get(iu * stride + iv),
                    grid.get((iu + 1) * stride + iv),
                    grid.get(iu * stride + iv + 1),
                    grid.get((iu + 1) * stride + iv + 1),
                ) {
                    push_tri(p00, p10, p11, u_mid, v_mid);
                    push_tri(p00, p11, p01, u_mid, v_mid);
                }
            }
        }

        if tris.is_empty() {
            return Err(CadError::InvalidGeometry(
                "B-Spline surface produced zero non-degenerate triangles".to_string(),
            ));
        }

        Ok(Self {
            tris,
            tri_normals,
            tri_uvs,
            u_domain: (u_min, u_max),
            v_domain: (v_min, v_max),
            du_cell,
            dv_cell,
            bbox_min: bmin,
            bbox_max: bmax,
            cell_size,
            buckets,
        })
    }

    /// Exact OpenCAMLib ball-cutter drop height onto triangle `(p0, p1, p2)` at XY `(cx, cy)`.
    fn drop_ball_on_triangle(cx: f64, cy: f64, r: f64, tri: [Vec3; 3], n: Vec3) -> f64 {
        let r2 = r * r;
        let mut z_best = f64::NEG_INFINITY;

        // 1. Vertex drop
        for p in tri {
            let dx = cx - p.0;
            let dy = cy - p.1;
            let d2 = dx * dx + dy * dy;
            if d2 <= r2 {
                let zc = p.2 + (r2 - d2).max(0.0).sqrt();
                if zc > z_best {
                    z_best = zc;
                }
            }
        }

        // 2. Edge drop (exact 1D maximization along edge segment)
        let edges = [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])];
        for (a, b) in edges {
            let zc = drop_ball_on_segment(cx, cy, r, a, b);
            if zc > z_best {
                z_best = zc;
            }
        }

        // 3. Facet interior drop: ball tangent point q = C - R * n => (qx, qy) = (cx - R*nx, cy - R*ny)
        if n.2 > 1e-9 {
            let qx = cx - r * n.0;
            let qy = cy - r * n.1;
            if point_in_triangle_xy(qx, qy, tri[0], tri[1], tri[2]) {
                let plane_d = n.dot(tri[0]);
                let qz = (plane_d - n.0 * qx - n.1 * qy) / n.2;
                let zc = qz + r * n.2;
                if zc > z_best {
                    z_best = zc;
                }
            }
        }

        z_best
    }

    fn drop_ball_height(&self, surface: &NurbsSurface, cx: f64, cy: f64, r: f64) -> (f64, f64) {
        let ix0 = ((cx - r) / self.cell_size).floor() as i32;
        let ix1 = ((cx + r) / self.cell_size).floor() as i32;
        let iy0 = ((cy - r) / self.cell_size).floor() as i32;
        let iy1 = ((cy + r) / self.cell_size).floor() as i32;

        let mut z_best = self.bbox_min[2] + r;
        let mut best_slope_deg = 0.0;
        let mut best_uv: Option<(f64, f64)> = None;
        for ix in ix0..=ix1 {
            for iy in iy0..=iy1 {
                if let Some(list) = self.buckets.get(&(ix, iy)) {
                    for &ti in list {
                        if let (Some(&tri), Some(&n), Some(&uv)) = (
                            self.tris.get(ti),
                            self.tri_normals.get(ti),
                            self.tri_uvs.get(ti),
                        ) {
                            let zc = Self::drop_ball_on_triangle(cx, cy, r, tri, n);
                            if zc > z_best {
                                z_best = zc;
                                best_slope_deg = n.2.clamp(-1.0, 1.0).acos().to_degrees();
                                best_uv = Some(uv);
                            }
                        }
                    }
                }
            }
        }

        // Exact smooth NURBS refinement from the winning triangle's (u, v) eliminates
        // all flat-facet sagitta error on convex B-Spline regions!
        if let Some((mut u, mut v)) = best_uv {
            let r2 = r * r;
            let (u_min, u_max) = self.u_domain;
            let (v_min, v_max) = self.v_domain;
            let eval_uv = |uu: f64, vv: f64| -> f64 {
                let Ok(p) = surface.evaluate(uu, vv) else {
                    return f64::NEG_INFINITY;
                };
                let dx = cx - p.0;
                let dy = cy - p.1;
                let d2 = dx * dx + dy * dy;
                if d2 <= r2 {
                    p.2 + (r2 - d2).max(0.0).sqrt()
                } else {
                    f64::NEG_INFINITY
                }
            };

            // Seed with a 5-point cross stencil around the winning cell center
            let mut z_exact = eval_uv(u, v);
            for &(du_f, dv_f) in &[(0.5, 0.0), (-0.5, 0.0), (0.0, 0.5), (0.0, -0.5)] {
                let nu = (u + du_f * self.du_cell).clamp(u_min, u_max);
                let nv = (v + dv_f * self.dv_cell).clamp(v_min, v_max);
                let z = eval_uv(nu, nv);
                if z > z_exact {
                    z_exact = z;
                    u = nu;
                    v = nv;
                }
            }

            let mut step_u = 0.4 * self.du_cell;
            let mut step_v = 0.4 * self.dv_cell;
            for _ in 0..10 {
                let mut improved = false;
                for &(su, sv) in &[(step_u, 0.0), (-step_u, 0.0), (0.0, step_v), (0.0, -step_v)] {
                    let nu = (u + su).clamp(u_min, u_max);
                    let nv = (v + sv).clamp(v_min, v_max);
                    let z = eval_uv(nu, nv);
                    if z > z_exact {
                        z_exact = z;
                        u = nu;
                        v = nv;
                        improved = true;
                    }
                }
                if !improved {
                    step_u *= 0.5;
                    step_v *= 0.5;
                    if step_u < 1e-5 && step_v < 1e-5 {
                        break;
                    }
                }
            }
            if z_exact > z_best {
                z_best = z_exact;
            }
        }

        (z_best, best_slope_deg)
    }
}

fn point_in_triangle_xy(px: f64, py: f64, a: Vec3, b: Vec3, c: Vec3) -> bool {
    let v0x = c.0 - a.0;
    let v0y = c.1 - a.1;
    let v1x = b.0 - a.0;
    let v1y = b.1 - a.1;
    let v2x = px - a.0;
    let v2y = py - a.1;

    let dot00 = v0x * v0x + v0y * v0y;
    let dot01 = v0x * v1x + v0y * v1y;
    let dot02 = v0x * v2x + v0y * v2y;
    let dot11 = v1x * v1x + v1y * v1y;
    let dot12 = v1x * v2x + v1y * v2y;

    let denom = dot00 * dot11 - dot01 * dot01;
    if denom.abs() <= 1e-18 {
        return false;
    }
    let inv = 1.0 / denom;
    let u = (dot11 * dot02 - dot01 * dot12) * inv;
    let v = (dot00 * dot12 - dot01 * dot02) * inv;
    u >= -1e-9 && v >= -1e-9 && (u + v) <= 1.0 + 1e-9
}

/// Exact ball drop height onto a 3D line segment `a -> b` at vertical tool axis `(cx, cy)`.
fn drop_ball_on_segment(cx: f64, cy: f64, r: f64, a: Vec3, b: Vec3) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let dz = b.2 - a.2;
    let len_xy2 = dx * dx + dy * dy;
    let r2 = r * r;

    if len_xy2 <= 1e-18 {
        let d2 = (cx - a.0).powi(2) + (cy - a.1).powi(2);
        if d2 <= r2 {
            return a.2.max(b.2) + (r2 - d2).max(0.0).sqrt();
        }
        return f64::NEG_INFINITY;
    }

    // Closest point on infinite XY line to (cx, cy)
    let ox = a.0 - cx;
    let oy = a.1 - cy;
    let t_closest = -(ox * dx + oy * dy) / len_xy2;
    let perp_x = ox + t_closest * dx;
    let perp_y = oy + t_closest * dy;
    let perp_d2 = perp_x * perp_x + perp_y * perp_y;
    if perp_d2 >= r2 {
        return f64::NEG_INFINITY;
    }

    // Valid interval of t where horizontal distance <= r
    let half_span = ((r2 - perp_d2) / len_xy2).sqrt();
    let t_lo = (t_closest - half_span).clamp(0.0, 1.0);
    let t_hi = (t_closest + half_span).clamp(0.0, 1.0);
    if t_hi < t_lo {
        return f64::NEG_INFINITY;
    }

    let eval_t = |t: f64| -> f64 {
        let px = a.0 + t * dx;
        let py = a.1 + t * dy;
        let pz = a.2 + t * dz;
        let d2 = (cx - px).powi(2) + (cy - py).powi(2);
        if d2 <= r2 {
            pz + (r2 - d2).max(0.0).sqrt()
        } else {
            f64::NEG_INFINITY
        }
    };

    // Exact interior maximizer of f(t) = a.z + t*dz + sqrt(R^2 - perp_d2 - len_xy2 * (t - t_closest)^2):
    // f'(t) = dz - len_xy2 * (t - t_closest) / sqrt(...) = 0
    // => (t - t_closest) = dz * sqrt((R^2 - perp_d2) / (len_xy2 * (len_xy2 + dz^2)))
    let denom = len_xy2 * (len_xy2 + dz * dz);
    let mut best = eval_t(t_lo).max(eval_t(t_hi));
    if denom > 1e-24 {
        let dt = dz * ((r2 - perp_d2) / denom).sqrt();
        let t_star = (t_closest + dt).clamp(t_lo, t_hi);
        best = best.max(eval_t(t_star));
    }
    best
}

enum CompiledSurface {
    SphericalDome {
        r_sphere: f64,
        dome_height: f64,
        base_z: f64,
        z_center: f64,
        r_foot: f64,
        half_span: f64,
    },
    CylindricalFillet {
        r_fillet: f64,
        arc_half_w: f64,
        half_w: f64,
        half_l: f64,
        base_z: f64,
        rim_z: f64,
        concave: bool,
    },
    Saddle {
        half_w: f64,
        half_l: f64,
        coeff_x: f64,
        coeff_y: f64,
        base_z: f64,
        z_min: f64,
        z_max: f64,
    },
    NacaWing {
        params: Naca4Params,
        chord_root: f64,
        span: f64,
        taper: f64,
        base_z: f64,
        z_min: f64,
        z_max: f64,
    },
    BSpline {
        surface: Box<NurbsSurface>,
        tri_grid: Box<SurfaceTriGrid>,
    },
}

impl CompiledSurface {
    fn compile(target: &SurfaceCamTarget, ball_radius: f64) -> CadResult<Self> {
        match target {
            SurfaceCamTarget::SphericalDome {
                sphere_radius_mm,
                dome_height_mm,
                base_z_mm,
                margin_mm,
            } => {
                validate_positive("sphere_radius_mm", *sphere_radius_mm)?;
                validate_positive("dome_height_mm", *dome_height_mm)?;
                validate_finite("base_z_mm", *base_z_mm)?;
                validate_finite("margin_mm", *margin_mm)?;
                if *dome_height_mm > *sphere_radius_mm + 1e-9 {
                    return Err(CadError::InvalidParameter {
                        name: "dome_height_mm".to_string(),
                        reason: format!(
                            "dome_height_mm ({dome_height_mm}) cannot exceed sphere_radius_mm ({sphere_radius_mm})"
                        ),
                    });
                }
                if *margin_mm < 0.0 {
                    return Err(CadError::InvalidParameter {
                        name: "margin_mm".to_string(),
                        reason: "must be >= 0".to_string(),
                    });
                }
                let h = dome_height_mm.min(*sphere_radius_mm);
                let z_center = base_z_mm + h - sphere_radius_mm;
                let r_foot = (2.0 * sphere_radius_mm * h - h * h).max(0.0).sqrt();
                let half_span = r_foot + margin_mm;
                Ok(CompiledSurface::SphericalDome {
                    r_sphere: *sphere_radius_mm,
                    dome_height: h,
                    base_z: *base_z_mm,
                    z_center,
                    r_foot,
                    half_span,
                })
            }
            SurfaceCamTarget::CylindricalFillet {
                fillet_radius_mm,
                arc_half_width_mm,
                width_x_mm,
                length_y_mm,
                base_z_mm,
                concave,
            } => {
                validate_positive("fillet_radius_mm", *fillet_radius_mm)?;
                validate_positive("arc_half_width_mm", *arc_half_width_mm)?;
                validate_positive("width_x_mm", *width_x_mm)?;
                validate_positive("length_y_mm", *length_y_mm)?;
                validate_finite("base_z_mm", *base_z_mm)?;
                if *arc_half_width_mm > 0.98 * fillet_radius_mm {
                    return Err(CadError::InvalidParameter {
                        name: "arc_half_width_mm".to_string(),
                        reason: format!(
                            "must be <= 0.98 * fillet_radius_mm ({:.4})",
                            0.98 * fillet_radius_mm
                        ),
                    });
                }
                if *width_x_mm < 2.0 * arc_half_width_mm - 1e-9 {
                    return Err(CadError::InvalidParameter {
                        name: "width_x_mm".to_string(),
                        reason: "must be >= 2 * arc_half_width_mm".to_string(),
                    });
                }
                let rim_z = if *concave {
                    base_z_mm + fillet_radius_mm
                        - (fillet_radius_mm * fillet_radius_mm
                            - arc_half_width_mm * arc_half_width_mm)
                            .max(0.0)
                            .sqrt()
                } else {
                    *base_z_mm
                };
                Ok(CompiledSurface::CylindricalFillet {
                    r_fillet: *fillet_radius_mm,
                    arc_half_w: *arc_half_width_mm,
                    half_w: 0.5 * width_x_mm,
                    half_l: 0.5 * length_y_mm,
                    base_z: *base_z_mm,
                    rim_z,
                    concave: *concave,
                })
            }
            SurfaceCamTarget::SaddleParaboloid {
                width_x_mm,
                length_y_mm,
                coeff_x,
                coeff_y,
                base_z_mm,
            } => {
                validate_positive("width_x_mm", *width_x_mm)?;
                validate_positive("length_y_mm", *length_y_mm)?;
                validate_finite("coeff_x", *coeff_x)?;
                validate_finite("coeff_y", *coeff_y)?;
                validate_finite("base_z_mm", *base_z_mm)?;
                let hw = 0.5 * width_x_mm;
                let hl = 0.5 * length_y_mm;
                let corners = [
                    base_z_mm + coeff_x * hw * hw,
                    base_z_mm - coeff_y * hl * hl,
                    base_z_mm + coeff_x * hw * hw - coeff_y * hl * hl,
                    *base_z_mm,
                ];
                let mut z_min = f64::INFINITY;
                let mut z_max = f64::NEG_INFINITY;
                for c in corners {
                    z_min = z_min.min(c);
                    z_max = z_max.max(c);
                }
                Ok(CompiledSurface::Saddle {
                    half_w: hw,
                    half_l: hl,
                    coeff_x: *coeff_x,
                    coeff_y: *coeff_y,
                    base_z: *base_z_mm,
                    z_min,
                    z_max,
                })
            }
            SurfaceCamTarget::NacaAirfoilWing {
                naca_code,
                chord_mm,
                span_mm,
                taper_ratio,
                base_z_mm,
            } => {
                let params = parse_naca4_code(naca_code)?;
                validate_positive("chord_mm", *chord_mm)?;
                validate_positive("span_mm", *span_mm)?;
                validate_finite("taper_ratio", *taper_ratio)?;
                validate_finite("base_z_mm", *base_z_mm)?;
                if *taper_ratio < 0.1 || *taper_ratio > 1.0 {
                    return Err(CadError::InvalidParameter {
                        name: "taper_ratio".to_string(),
                        reason: "must be in [0.1, 1.0]".to_string(),
                    });
                }
                let mut z_max = *base_z_mm;
                for i in 0..=100 {
                    let xi = (i as f64) / 100.0;
                    let s = eval_naca4_raw(params, *chord_mm, xi);
                    z_max = z_max.max(base_z_mm + s.upper_z_mm);
                }
                Ok(CompiledSurface::NacaWing {
                    params,
                    chord_root: *chord_mm,
                    span: *span_mm,
                    taper: *taper_ratio,
                    base_z: *base_z_mm,
                    z_min: *base_z_mm,
                    z_max,
                })
            }
            SurfaceCamTarget::BSplineSurface {
                surface,
                grid_resolution,
            } => {
                surface.validate()?;
                let tri_grid = SurfaceTriGrid::from_nurbs(surface, *grid_resolution, ball_radius)?;
                Ok(CompiledSurface::BSpline {
                    surface: Box::new(surface.clone()),
                    tri_grid: Box::new(tri_grid),
                })
            }
        }
    }

    fn domain_bounds(&self) -> ([f64; 3], [f64; 3]) {
        match self {
            CompiledSurface::SphericalDome {
                base_z,
                dome_height,
                half_span,
                ..
            } => (
                [-half_span, -half_span, *base_z],
                [*half_span, *half_span, base_z + dome_height],
            ),
            CompiledSurface::CylindricalFillet {
                r_fillet,
                arc_half_w,
                half_w,
                half_l,
                base_z,
                rim_z,
                concave,
            } => {
                let z_max = if *concave {
                    *rim_z
                } else {
                    base_z + r_fillet
                        - (r_fillet * r_fillet - arc_half_w * arc_half_w)
                            .max(0.0)
                            .sqrt()
                };
                ([-half_w, -half_l, *base_z], [*half_w, *half_l, z_max])
            }
            CompiledSurface::Saddle {
                half_w,
                half_l,
                z_min,
                z_max,
                ..
            } => ([-half_w, -half_l, *z_min], [*half_w, *half_l, *z_max]),
            CompiledSurface::NacaWing {
                chord_root,
                span,
                z_min,
                z_max,
                ..
            } => ([0.0, 0.0, *z_min], [*chord_root, *span, *z_max]),
            CompiledSurface::BSpline { tri_grid, .. } => (tri_grid.bbox_min, tri_grid.bbox_max),
        }
    }

    /// Evaluate exact surface height `z(x, y)` (mm) for analytical heightfield targets.
    fn eval_height_xy(&self, x: f64, y: f64) -> f64 {
        match self {
            CompiledSurface::SphericalDome {
                r_sphere,
                base_z,
                z_center,
                r_foot,
                ..
            } => {
                let r = x.hypot(y);
                if r <= *r_foot {
                    (z_center + (r_sphere * r_sphere - r * r).max(0.0).sqrt()).max(*base_z)
                } else {
                    *base_z
                }
            }
            CompiledSurface::CylindricalFillet {
                r_fillet,
                arc_half_w,
                base_z,
                rim_z,
                concave,
                ..
            } => {
                let ax = x.abs();
                if ax <= *arc_half_w {
                    if *concave {
                        base_z + r_fillet - (r_fillet * r_fillet - ax * ax).max(0.0).sqrt()
                    } else {
                        let base_drop = (r_fillet * r_fillet - arc_half_w * arc_half_w)
                            .max(0.0)
                            .sqrt();
                        base_z + (r_fillet * r_fillet - ax * ax).max(0.0).sqrt() - base_drop
                    }
                } else if *concave {
                    *rim_z
                } else {
                    *base_z
                }
            }
            CompiledSurface::Saddle {
                coeff_x,
                coeff_y,
                base_z,
                ..
            } => base_z + coeff_x * x * x - coeff_y * y * y,
            CompiledSurface::NacaWing {
                params,
                chord_root,
                span,
                taper,
                base_z,
                ..
            } => {
                let yf = (y / span).clamp(0.0, 1.0);
                let chord = chord_root * (1.0 - (1.0 - taper) * yf);
                if x <= 0.0 || x >= chord || chord <= 1e-12 {
                    return *base_z;
                }
                // Solve upper_x_mm(xi) == x via bisection + secant on monotonic xi in [0, 1]
                let mut lo = 0.0_f64;
                let mut hi = 1.0_f64;
                for _ in 0..28 {
                    let mid = 0.5 * (lo + hi);
                    let s = eval_naca4_raw(*params, chord, mid);
                    if s.upper_x_mm < x {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                let s = eval_naca4_raw(*params, chord, 0.5 * (lo + hi));
                (base_z + s.upper_z_mm).max(*base_z)
            }
            CompiledSurface::BSpline { tri_grid, .. } => {
                // Direct vertical ray intersection with triangle grid (used for reference checks)
                let ix = (x / tri_grid.cell_size).floor() as i32;
                let iy = (y / tri_grid.cell_size).floor() as i32;
                let mut best = tri_grid.bbox_min[2];
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        if let Some(list) = tri_grid.buckets.get(&(ix + dx, iy + dy)) {
                            for &ti in list {
                                if let (Some(&tri), Some(&n)) =
                                    (tri_grid.tris.get(ti), tri_grid.tri_normals.get(ti))
                                {
                                    if n.2 > 1e-9
                                        && point_in_triangle_xy(x, y, tri[0], tri[1], tri[2])
                                    {
                                        let plane_d = n.dot(tri[0]);
                                        let z = (plane_d - n.0 * x - n.1 * y) / n.2;
                                        if z > best {
                                            best = z;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                best
            }
        }
    }

    /// Exact gouge-free 3-axis ball-end drop-cutter ball-center height `z_c*(x, y)` and
    /// local surface slope angle (degrees).
    fn drop_ball_center(&self, x: f64, y: f64, ball_r: f64) -> (f64, f64) {
        match self {
            CompiledSurface::SphericalDome {
                r_sphere,
                base_z,
                z_center,
                ..
            } => {
                let r_xy = x.hypot(y);
                let r_off = r_sphere + ball_r;
                let z_floor = base_z + ball_r;
                if r_xy < r_off {
                    let z_dome = z_center + (r_off * r_off - r_xy * r_xy).max(0.0).sqrt();
                    if z_dome > z_floor {
                        let sin_alpha = (r_xy / r_off).clamp(0.0, 1.0);
                        let slope_deg = sin_alpha.asin().to_degrees();
                        return (z_dome, slope_deg);
                    }
                }
                (z_floor, 0.0)
            }
            CompiledSurface::CylindricalFillet {
                r_fillet,
                arc_half_w,
                base_z,
                rim_z,
                concave,
                ..
            } => {
                let ax = x.abs();
                let r2 = ball_r * ball_r;
                if *concave {
                    let mut z_best = base_z + ball_r;
                    let mut slope_deg = 0.0;

                    // 1. Flat shoulder at |xs| >= arc_half_w
                    if ax >= *arc_half_w {
                        z_best = z_best.max(rim_z + ball_r);
                    } else if *arc_half_w - ax <= ball_r {
                        let d = arc_half_w - ax;
                        let z_rim = rim_z + (r2 - d * d).max(0.0).sqrt();
                        if z_rim > z_best {
                            z_best = z_rim;
                            slope_deg = (d / ball_r).clamp(0.0, 1.0).asin().to_degrees();
                        }
                    }

                    // 2. Concave circular arc |xs| <= arc_half_w
                    if ball_r < *r_fillet {
                        let r_inner = r_fillet - ball_r;
                        let x_tan_max = arc_half_w * (r_inner / r_fillet);
                        if ax <= x_tan_max {
                            let z_arc =
                                base_z + r_fillet - (r_inner * r_inner - ax * ax).max(0.0).sqrt();
                            if z_arc > z_best {
                                z_best = z_arc;
                                slope_deg = (ax / r_inner).clamp(0.0, 1.0).asin().to_degrees();
                            }
                        }
                    } else {
                        // Oversized ball (R >= R_fillet): sample the arc + check both rim endpoints
                        // to guarantee zero penetration even for asymmetric x positions.
                        let x_lo = (x - ball_r).max(-*arc_half_w);
                        let x_hi = (x + ball_r).min(*arc_half_w);
                        if x_hi >= x_lo {
                            let n_samp = 32usize;
                            for i in 0..=n_samp {
                                let xs = x_lo + (x_hi - x_lo) * (i as f64) / (n_samp as f64);
                                let dx = x - xs;
                                let rad = (r2 - dx * dx).max(0.0).sqrt();
                                let zs = base_z + r_fillet
                                    - (r_fillet * r_fillet - xs * xs).max(0.0).sqrt();
                                let zc = zs + rad;
                                if zc > z_best {
                                    z_best = zc;
                                    slope_deg =
                                        (xs.abs() / r_fillet).clamp(0.0, 1.0).asin().to_degrees();
                                }
                            }
                        }
                    }

                    // Also check opposite rim point (important when ball diameter > 2*arc_half_w)
                    for rim_x in [-*arc_half_w, *arc_half_w] {
                        let d = (x - rim_x).abs();
                        if d <= ball_r {
                            let z_rim = rim_z + (r2 - d * d).max(0.0).sqrt();
                            if z_rim > z_best {
                                z_best = z_rim;
                                slope_deg = (d / ball_r).clamp(0.0, 1.0).asin().to_degrees();
                            }
                        }
                    }

                    (z_best, slope_deg)
                } else {
                    // Convex cylindrical ridge
                    let base_drop = (r_fillet * r_fillet - arc_half_w * arc_half_w)
                        .max(0.0)
                        .sqrt();
                    let r_off = r_fillet + ball_r;
                    let z_floor = base_z + ball_r;
                    if ax < r_off {
                        let z_ridge =
                            base_z - base_drop + (r_off * r_off - ax * ax).max(0.0).sqrt();
                        if z_ridge > z_floor {
                            let slope_deg = (ax / r_off).clamp(0.0, 1.0).asin().to_degrees();
                            return (z_ridge, slope_deg);
                        }
                    }
                    (z_floor, 0.0)
                }
            }
            CompiledSurface::Saddle {
                half_w,
                half_l,
                coeff_x,
                coeff_y,
                base_z,
                ..
            } => {
                let r2 = ball_r * ball_r;
                let x_lo = (x - ball_r).max(-*half_w);
                let x_hi = (x + ball_r).min(*half_w);
                let y_lo = (y - ball_r).max(-*half_l);
                let y_hi = (y + ball_r).min(*half_l);

                let eval_obj = |xs: f64, ys: f64| -> f64 {
                    let dx = x - xs;
                    let dy = y - ys;
                    let d2 = dx * dx + dy * dy;
                    if d2 > r2 {
                        return f64::NEG_INFINITY;
                    }
                    let zs = base_z + coeff_x * xs * xs - coeff_y * ys * ys;
                    zs + (r2 - d2).max(0.0).sqrt()
                };

                // Coarse 15x15 local stencil inside ball disk to catch concave multi-contact maxima
                let mut best_x = x.clamp(-*half_w, *half_w);
                let mut best_y = y.clamp(-*half_l, *half_l);
                let mut best_z = eval_obj(best_x, best_y);
                let n = 14usize;
                for ix in 0..=n {
                    let xs = x_lo + (x_hi - x_lo) * (ix as f64) / (n as f64);
                    for iy in 0..=n {
                        let ys = y_lo + (y_hi - y_lo) * (iy as f64) / (n as f64);
                        let zc = eval_obj(xs, ys);
                        if zc > best_z {
                            best_z = zc;
                            best_x = xs;
                            best_y = ys;
                        }
                    }
                }

                // Multi-scale pattern search refinement to < 1e-8 mm accuracy
                let mut step = (ball_r / (n as f64)).max(1e-3);
                for _ in 0..22 {
                    let mut improved = false;
                    for &(dx, dy) in &[
                        (step, 0.0),
                        (-step, 0.0),
                        (0.0, step),
                        (0.0, -step),
                        (step, step),
                        (step, -step),
                        (-step, step),
                        (-step, -step),
                    ] {
                        let nx = (best_x + dx).clamp(-*half_w, *half_w);
                        let ny = (best_y + dy).clamp(-*half_l, *half_l);
                        let zc = eval_obj(nx, ny);
                        if zc > best_z {
                            best_z = zc;
                            best_x = nx;
                            best_y = ny;
                            improved = true;
                        }
                    }
                    if !improved {
                        step *= 0.5;
                        if step < 1e-8 {
                            break;
                        }
                    }
                }

                let gx = 2.0 * coeff_x * best_x;
                let gy = -2.0 * coeff_y * best_y;
                let slope_deg = gx.hypot(gy).atan().to_degrees();
                (best_z, slope_deg)
            }
            CompiledSurface::NacaWing {
                params,
                chord_root,
                span,
                taper,
                base_z,
                ..
            } => {
                // Evaluate exact parametric NACA upper surface within ball footprint.
                // Parameterizing s = sqrt(xi) gives uniform resolution near the steep leading edge,
                // and joint 2D (s, y_s) pattern refinement finds the exact contact on tapered wings.
                let r2 = ball_r * ball_r;
                let y_lo = (y - ball_r).max(0.0);
                let y_hi = (y + ball_r).min(*span);

                let eval_sy = |s_param: f64, ys: f64| -> f64 {
                    let dy = y - ys;
                    let rem_r2 = r2 - dy * dy;
                    if rem_r2 < 0.0 {
                        return f64::NEG_INFINITY;
                    }
                    let yf = (ys / span).clamp(0.0, 1.0);
                    let chord = chord_root * (1.0 - (1.0 - taper) * yf);
                    if chord <= 1e-9 {
                        return f64::NEG_INFINITY;
                    }
                    let xi = (s_param * s_param).clamp(0.0, 1.0);
                    let sample = eval_naca4_raw(*params, chord, xi);
                    let dx = x - sample.upper_x_mm;
                    let d2 = dx * dx + dy * dy;
                    if d2 > r2 {
                        return f64::NEG_INFINITY;
                    }
                    base_z + sample.upper_z_mm + (r2 - d2).max(0.0).sqrt()
                };

                let mut best_z = f64::NEG_INFINITY;
                let mut best_s = 0.0_f64;
                let mut best_y = y.clamp(0.0, *span);
                let mut found_contact = false;

                // Build initial Y candidates explicitly including y.clamp(0, span) so dy == 0 is always tested
                let mut y_samples = Vec::with_capacity(10);
                y_samples.push(y.clamp(0.0, *span));
                if (*taper - 1.0).abs() > 1e-12 && y_hi > y_lo + 1e-9 {
                    let ny = 8usize;
                    for iy in 0..=ny {
                        y_samples.push(y_lo + (y_hi - y_lo) * (iy as f64) / (ny as f64));
                    }
                }

                let n_s = 24usize;
                for &ys in &y_samples {
                    let dy = y - ys;
                    let rem_r2 = r2 - dy * dy;
                    if rem_r2 < 0.0 {
                        continue;
                    }
                    let rem_r = rem_r2.sqrt();
                    let yf = (ys / span).clamp(0.0, 1.0);
                    let chord = chord_root * (1.0 - (1.0 - taper) * yf);
                    if chord <= 1e-9 {
                        continue;
                    }
                    let xi_lo = ((x - rem_r - 0.1 * chord) / chord).clamp(0.0, 1.0);
                    let xi_hi = ((x + rem_r + 0.1 * chord) / chord).clamp(0.0, 1.0);
                    let s_lo = xi_lo.sqrt();
                    let s_hi = xi_hi.sqrt();

                    for i in 0..=n_s {
                        let sp = s_lo + (s_hi - s_lo) * (i as f64) / (n_s as f64);
                        let zc = eval_sy(sp, ys);
                        if zc > best_z {
                            best_z = zc;
                            best_s = sp;
                            best_y = ys;
                            found_contact = true;
                        }
                    }
                }

                // Joint 2D 8-direction pattern-search refinement over (s_param, ys) so tapered
                // diagonal wing ridges converge cleanly to < 1e-7 accuracy.
                if found_contact {
                    let mut step_s = (1.0 / (n_s as f64)).max(1e-3);
                    let mut step_y = if (*taper - 1.0).abs() > 1e-12 {
                        ((y_hi - y_lo) / 8.0).max(1e-3)
                    } else {
                        0.0
                    };
                    for _ in 0..18 {
                        let mut improved = false;
                        let dirs: [(f64, f64); 8] = [
                            (step_s, 0.0),
                            (-step_s, 0.0),
                            (0.0, step_y),
                            (0.0, -step_y),
                            (step_s, step_y),
                            (step_s, -step_y),
                            (-step_s, step_y),
                            (-step_s, -step_y),
                        ];
                        for &(ds, dy_s) in &dirs {
                            if ds == 0.0 && dy_s == 0.0 {
                                continue;
                            }
                            let ns = (best_s + ds).clamp(0.0, 1.0);
                            let ny_val = (best_y + dy_s).clamp(y_lo, y_hi);
                            let zc = eval_sy(ns, ny_val);
                            if zc > best_z {
                                best_z = zc;
                                best_s = ns;
                                best_y = ny_val;
                                improved = true;
                            }
                        }
                        if !improved {
                            step_s *= 0.5;
                            step_y *= 0.5;
                            if step_s < 1e-7 && step_y < 1e-7 {
                                break;
                            }
                        }
                    }
                }

                let z_floor = base_z + ball_r;
                let (final_z, best_slope) = if found_contact && best_z > z_floor {
                    let yf = (best_y / span).clamp(0.0, 1.0);
                    let chord = chord_root * (1.0 - (1.0 - taper) * yf);
                    let eps = 1e-4;
                    let s0 = eval_naca4_raw(*params, chord, (best_s - eps).max(0.0).powi(2));
                    let s1 = eval_naca4_raw(*params, chord, (best_s + eps).min(1.0).powi(2));
                    let dz = s1.upper_z_mm - s0.upper_z_mm;
                    let dx = (s1.upper_x_mm - s0.upper_x_mm).abs().max(1e-9);
                    (best_z, (dz.abs() / dx).atan().to_degrees())
                } else {
                    (z_floor, 0.0)
                };

                (final_z, best_slope)
            }
            CompiledSurface::BSpline { surface, tri_grid } => {
                tri_grid.drop_ball_height(surface, x, y, ball_r)
            }
        }
    }

    /// Generate an independent dense 3D surface point cloud for gouge verification.
    fn sample_verification_cloud(&self, grid_res: usize) -> CadResult<Vec<Vec3>> {
        let n = grid_res.clamp(16, 160);
        let (bmin, bmax) = self.domain_bounds();
        let mut pts = Vec::with_capacity((n + 1) * (n + 1));

        match self {
            CompiledSurface::BSpline { surface, .. } => {
                let ((u_min, u_max), (v_min, v_max)) = surface.domain()?;
                for iu in 0..=n {
                    let u = u_min + (u_max - u_min) * (iu as f64) / (n as f64);
                    for iv in 0..=n {
                        let v = v_min + (v_max - v_min) * (iv as f64) / (n as f64);
                        pts.push(surface.evaluate(u, v)?);
                    }
                }
            }
            CompiledSurface::NacaWing {
                params,
                chord_root,
                span,
                taper,
                base_z,
                ..
            } => {
                for iy in 0..=n {
                    let yf = (iy as f64) / (n as f64);
                    let y = span * yf;
                    let chord = chord_root * (1.0 - (1.0 - taper) * yf);
                    for ix in 0..=n {
                        // Cosine spacing captures leading and trailing edges tightly
                        let theta = PI * (ix as f64) / (n as f64);
                        let xi = 0.5 * (1.0 - theta.cos());
                        let s = eval_naca4_raw(*params, chord, xi);
                        pts.push(Vec3(s.upper_x_mm, y, (base_z + s.upper_z_mm).max(*base_z)));
                    }
                }
            }
            _ => {
                for ix in 0..=n {
                    let x = bmin[0] + (bmax[0] - bmin[0]) * (ix as f64) / (n as f64);
                    for iy in 0..=n {
                        let y = bmin[1] + (bmax[1] - bmin[1]) * (iy as f64) / (n as f64);
                        let z = self.eval_height_xy(x, y);
                        pts.push(Vec3(x, y, z));
                    }
                }
            }
        }
        Ok(pts)
    }
}

/// Tessellate any `SurfaceCamTarget` into a watertight solid block (`Euler = 2`) whose top face
/// is the target 3D machined surface, for STL/STEP/GLB inspection or visualization.
pub fn surface_target_to_mesh(
    target: &SurfaceCamTarget,
    grid_res: usize,
    base_thickness_mm: f64,
) -> CadResult<TriangleMesh> {
    validate_positive("base_thickness_mm", base_thickness_mm)?;
    let n = grid_res.clamp(8, 128);
    let compiled = CompiledSurface::compile(target, 2.0)?;
    let (bmin, bmax) = compiled.domain_bounds();
    let z_bottom = bmin[2] - base_thickness_mm;

    // Build top surface grid (n+1) x (n+1)
    let stride = n + 1;
    let mut top_grid = Vec::with_capacity(stride * stride);

    match &compiled {
        CompiledSurface::BSpline { surface, .. } => {
            let ((u_min, u_max), (v_min, v_max)) = surface.domain()?;
            for ix in 0..=n {
                let u = u_min + (u_max - u_min) * (ix as f64) / (n as f64);
                for iy in 0..=n {
                    let v = v_min + (v_max - v_min) * (iy as f64) / (n as f64);
                    top_grid.push(surface.evaluate(u, v)?);
                }
            }
        }
        CompiledSurface::NacaWing {
            params,
            chord_root,
            span,
            taper,
            base_z,
            ..
        } => {
            for ix in 0..=n {
                let theta = PI * (ix as f64) / (n as f64);
                let xi = 0.5 * (1.0 - theta.cos());
                for iy in 0..=n {
                    let yf = (iy as f64) / (n as f64);
                    let y = span * yf;
                    let chord = chord_root * (1.0 - (1.0 - taper) * yf);
                    let s = eval_naca4_raw(*params, chord, xi);
                    top_grid.push(Vec3(s.upper_x_mm, y, (base_z + s.upper_z_mm).max(*base_z)));
                }
            }
        }
        _ => {
            for ix in 0..=n {
                let x = bmin[0] + (bmax[0] - bmin[0]) * (ix as f64) / (n as f64);
                for iy in 0..=n {
                    let y = bmin[1] + (bmax[1] - bmin[1]) * (iy as f64) / (n as f64);
                    top_grid.push(Vec3(x, y, compiled.eval_height_xy(x, y)));
                }
            }
        }
    }

    // Bottom grid is XY-matched projection onto z = z_bottom
    let bot_offset = top_grid.len();
    let mut vertices = Vec::with_capacity(2 * bot_offset);
    vertices.extend_from_slice(&top_grid);
    for p in &top_grid {
        vertices.push(Vec3(p.0, p.1, z_bottom));
    }

    let mut triangles = Vec::with_capacity(4 * n * n + 8 * n);
    let top_v = |ix: usize, iy: usize| ix * stride + iy;
    let bot_v = |ix: usize, iy: usize| bot_offset + ix * stride + iy;

    // Check top orientation (whether (p10 - p00) x (p01 - p00) points +Z)
    let flip_top = if let (Some(&p00), Some(&p10), Some(&p01)) =
        (top_grid.first(), top_grid.get(stride), top_grid.get(1))
    {
        (p10 - p00).cross(p01 - p00).2 < 0.0
    } else {
        false
    };

    // Top & bottom surfaces
    for ix in 0..n {
        for iy in 0..n {
            let t00 = top_v(ix, iy);
            let t10 = top_v(ix + 1, iy);
            let t01 = top_v(ix, iy + 1);
            let t11 = top_v(ix + 1, iy + 1);
            let b00 = bot_v(ix, iy);
            let b10 = bot_v(ix + 1, iy);
            let b01 = bot_v(ix, iy + 1);
            let b11 = bot_v(ix + 1, iy + 1);
            if !flip_top {
                triangles.push([t00, t10, t11]);
                triangles.push([t00, t11, t01]);
                triangles.push([b00, b11, b10]);
                triangles.push([b00, b01, b11]);
            } else {
                triangles.push([t00, t11, t10]);
                triangles.push([t00, t01, t11]);
                triangles.push([b00, b10, b11]);
                triangles.push([b00, b11, b01]);
            }
        }
    }

    // 4 perimeter side walls (matching orientation so all edges are cleanly shared in opposite directions)
    let mut add_wall = |t0: usize, t1: usize, b0: usize, b1: usize| {
        if !flip_top {
            triangles.push([t0, t1, b1]);
            triangles.push([t0, b1, b0]);
        } else {
            triangles.push([t0, b1, t1]);
            triangles.push([t0, b0, b1]);
        }
    };

    // iy = 0 boundary: top edge goes t00 -> t10, so wall uses reversed t10 -> t00? Wait:
    // Top triangle [t00, t10, t11] traverses t00 -> t10, so wall must traverse t10 -> t00!
    for ix in 0..n {
        add_wall(
            top_v(ix + 1, 0),
            top_v(ix, 0),
            bot_v(ix + 1, 0),
            bot_v(ix, 0),
        );
    }
    // ix = n boundary: top edge goes t10 -> t11, so wall traverses t11 -> t10
    for iy in 0..n {
        add_wall(
            top_v(n, iy + 1),
            top_v(n, iy),
            bot_v(n, iy + 1),
            bot_v(n, iy),
        );
    }
    // iy = n boundary: top edge goes t11 -> t01, so wall traverses t01 -> t11
    for ix in (0..n).rev() {
        add_wall(
            top_v(ix, n),
            top_v(ix + 1, n),
            bot_v(ix, n),
            bot_v(ix + 1, n),
        );
    }
    // ix = 0 boundary: top edge goes t01 -> t00, so wall traverses t00 -> t01
    for iy in (0..n).rev() {
        add_wall(
            top_v(0, iy),
            top_v(0, iy + 1),
            bot_v(0, iy),
            bot_v(0, iy + 1),
        );
    }

    Ok(TriangleMesh {
        vertices,
        triangles,
    })
}

// ============================================================================
// Independent Gouge Verifier
// ============================================================================

/// Independently verify a 3-axis ball-end toolpath against `target` across all CL points
/// AND intermediate sub-samples along every G1 linear cutting move segment.
pub fn verify_surface_toolpath_gouges(
    target: &SurfaceCamTarget,
    ball_radius_mm: f64,
    passes: &[SurfaceToolpathPass],
    gouge_tolerance_mm: f64,
    verify_grid_resolution: usize,
) -> CadResult<SurfaceGougeReport> {
    validate_positive("ball_radius_mm", ball_radius_mm)?;
    validate_positive("gouge_tolerance_mm", gouge_tolerance_mm)?;
    let compiled = CompiledSurface::compile(target, ball_radius_mm)?;
    let cloud = compiled.sample_verification_cloud(verify_grid_resolution)?;

    // Build 2D spatial hash grid of surface points with cell size = ball_radius_mm
    let cell = ball_radius_mm.max(0.5);
    let mut buckets: BTreeMap<(i32, i32), Vec<usize>> = BTreeMap::new();
    for (i, p) in cloud.iter().enumerate() {
        let ix = (p.0 / cell).floor() as i32;
        let iy = (p.1 / cell).floor() as i32;
        buckets.entry((ix, iy)).or_default().push(i);
    }

    let (bmin, bmax) = compiled.domain_bounds();
    let mut checked_cl_points = 0usize;
    let mut checked_segment_subsamples = 0usize;
    let mut gouge_count = 0usize;
    let mut max_gouge_depth_mm = 0.0_f64;
    let mut min_clearance_mm = f64::INFINITY;

    let check_ball =
        |center: Vec3, gouge_count: &mut usize, max_gouge: &mut f64, min_clear: &mut f64| {
            let mut local_min_clear = f64::INFINITY;

            // 1. Direct analytical surface point check right under (cx, cy)
            if center.0 >= bmin[0] - 1e-9
                && center.0 <= bmax[0] + 1e-9
                && center.1 >= bmin[1] - 1e-9
                && center.1 <= bmax[1] + 1e-9
            {
                let z_surf = compiled.eval_height_xy(center.0, center.1);
                let clear = (center.2 - z_surf) - ball_radius_mm;
                if clear < local_min_clear {
                    local_min_clear = clear;
                }
            }

            // 2. Spatial-hash neighborhood check against full ball hemisphere + cylindrical shank
            let ix0 = ((center.0 - ball_radius_mm) / cell).floor() as i32;
            let ix1 = ((center.0 + ball_radius_mm) / cell).floor() as i32;
            let iy0 = ((center.1 - ball_radius_mm) / cell).floor() as i32;
            let iy1 = ((center.1 + ball_radius_mm) / cell).floor() as i32;

            for ix in ix0..=ix1 {
                for iy in iy0..=iy1 {
                    if let Some(indices) = buckets.get(&(ix, iy)) {
                        for &qi in indices {
                            if let Some(&q) = cloud.get(qi) {
                                let dx = q.0 - center.0;
                                let dy = q.1 - center.1;
                                let d_xy2 = dx * dx + dy * dy;
                                if d_xy2 > (ball_radius_mm + 1e-6).powi(2) {
                                    continue;
                                }
                                let clear = if q.2 <= center.2 {
                                    // Hemispherical ball nose zone
                                    let dz = q.2 - center.2;
                                    (d_xy2 + dz * dz).sqrt() - ball_radius_mm
                                } else {
                                    // Cylindrical shank above ball equator
                                    d_xy2.sqrt() - ball_radius_mm
                                };
                                if clear < local_min_clear {
                                    local_min_clear = clear;
                                }
                            }
                        }
                    }
                }
            }

            if local_min_clear < *min_clear {
                *min_clear = local_min_clear;
            }
            if local_min_clear < -gouge_tolerance_mm {
                *gouge_count += 1;
                let depth = -local_min_clear;
                if depth > *max_gouge {
                    *max_gouge = depth;
                }
            }
        };

    for pass in passes {
        for pt in &pass.points {
            checked_cl_points += 1;
            check_ball(
                pt.ball_center,
                &mut gouge_count,
                &mut max_gouge_depth_mm,
                &mut min_clearance_mm,
            );
        }
        // Check intermediate sub-samples along every linear cutting move segment
        for w in pass.points.windows(2) {
            let a = w[0].ball_center;
            let b = w[1].ball_center;
            let seg_len = a.dist(b);
            let sub = ((seg_len / (0.25 * ball_radius_mm).max(0.25)).ceil() as usize).clamp(1, 16);
            for k in 1..sub {
                let t = (k as f64) / (sub as f64);
                let mid = Vec3(
                    a.0 + t * (b.0 - a.0),
                    a.1 + t * (b.1 - a.1),
                    a.2 + t * (b.2 - a.2),
                );
                checked_segment_subsamples += 1;
                check_ball(
                    mid,
                    &mut gouge_count,
                    &mut max_gouge_depth_mm,
                    &mut min_clearance_mm,
                );
            }
        }
    }

    if !min_clearance_mm.is_finite() {
        min_clearance_mm = 0.0;
    }

    Ok(SurfaceGougeReport {
        checked_cl_points,
        checked_segment_subsamples,
        checked_surface_samples: cloud.len(),
        gouge_tolerance_mm,
        gouge_count,
        max_gouge_depth_mm,
        min_clearance_mm,
        gouge_free: gouge_count == 0,
    })
}

// ============================================================================
// Toolpath Generators: Raster Parallel & Constant-Z Waterline
// ============================================================================

fn adaptive_subdivide_raster_segment(
    compiled: &CompiledSurface,
    ball_r: f64,
    a: SurfaceClPoint,
    b: SurfaceClPoint,
    chord_tol: f64,
    depth: usize,
    out: &mut Vec<SurfaceClPoint>,
) {
    if depth >= 9 || out.len() >= MAX_SURFACE_CAM_CL_POINTS {
        out.push(b);
        return;
    }
    let seg_len = a.ball_center.dist(b.ball_center);
    if seg_len <= 2.0 * chord_tol {
        out.push(b);
        return;
    }

    // Check quarter-points t = 0.25, 0.50, 0.75 to catch both convex arcs AND S-curve inflections
    // (e.g., concave fillet valleys transitioning over a convex shoulder rim).
    let mut needs_split = false;
    let mut mid_pt_cache = None;
    for &t in &[0.5_f64, 0.25, 0.75] {
        let qx = a.ball_center.0 + t * (b.ball_center.0 - a.ball_center.0);
        let qy = a.ball_center.1 + t * (b.ball_center.1 - a.ball_center.1);
        let chord_z = a.ball_center.2 + t * (b.ball_center.2 - a.ball_center.2);
        let (qz_c, q_slope) = compiled.drop_ball_center(qx, qy, ball_r);
        if (t - 0.5).abs() < 1e-12 {
            mid_pt_cache = Some(SurfaceClPoint {
                ball_center: Vec3(qx, qy, qz_c),
                tool_tip: Vec3(qx, qy, qz_c - ball_r),
                local_slope_deg: q_slope,
            });
        }
        if (qz_c - chord_z).abs() > chord_tol {
            needs_split = true;
            break;
        }
    }

    if needs_split {
        if let Some(mid) = mid_pt_cache {
            adaptive_subdivide_raster_segment(compiled, ball_r, a, mid, chord_tol, depth + 1, out);
            adaptive_subdivide_raster_segment(compiled, ball_r, mid, b, chord_tol, depth + 1, out);
            return;
        }
    }
    out.push(b);
}

/// Clip a 2D line `origin + t * dir` against axis-aligned rectangle `[bmin[0], bmax[0]] x [bmin[1], bmax[1]]`.
fn clip_line_to_rect(
    origin: (f64, f64),
    dir: (f64, f64),
    bmin: [f64; 3],
    bmax: [f64; 3],
) -> Option<(f64, f64)> {
    let mut t0 = f64::NEG_INFINITY;
    let mut t1 = f64::INFINITY;

    let clip_axis = |o: f64, d: f64, lo: f64, hi: f64, t0: &mut f64, t1: &mut f64| -> bool {
        if d.abs() <= 1e-15 {
            o >= lo - 1e-12 && o <= hi + 1e-12
        } else {
            let mut a = (lo - o) / d;
            let mut b = (hi - o) / d;
            if a > b {
                std::mem::swap(&mut a, &mut b);
            }
            *t0 = t0.max(a);
            *t1 = t1.min(b);
            *t0 <= *t1
        }
    };

    if !clip_axis(origin.0, dir.0, bmin[0], bmax[0], &mut t0, &mut t1) {
        return None;
    }
    if !clip_axis(origin.1, dir.1, bmin[1], bmax[1], &mut t0, &mut t1) {
        return None;
    }
    if t1 - t0 <= 1e-9 {
        return None;
    }
    Some((t0, t1))
}

fn generate_raster_passes(
    compiled: &CompiledSurface,
    ball_r: f64,
    stepover: f64,
    raster_angle_deg: f64,
    zigzag: bool,
    sample_step_mm: f64,
    chord_tol: f64,
) -> CadResult<Vec<SurfaceToolpathPass>> {
    let (bmin, bmax) = compiled.domain_bounds();
    let cx = 0.5 * (bmin[0] + bmax[0]);
    let cy = 0.5 * (bmin[1] + bmax[1]);

    let rad = raster_angle_deg.to_radians();
    let (sin_a, cos_a) = rad.sin_cos();
    let dir_x = cos_a;
    let dir_y = sin_a;
    let perp_x = -sin_a;
    let perp_y = cos_a;

    // Project 4 domain corners onto perpendicular axis to find exact pass offset range
    let corners = [
        (bmin[0] - cx, bmin[1] - cy),
        (bmax[0] - cx, bmin[1] - cy),
        (bmin[0] - cx, bmax[1] - cy),
        (bmax[0] - cx, bmax[1] - cy),
    ];
    let mut v_min = f64::INFINITY;
    let mut v_max = f64::NEG_INFINITY;
    for (px, py) in corners {
        let v = px * perp_x + py * perp_y;
        v_min = v_min.min(v);
        v_max = v_max.max(v);
    }

    let span_v = (v_max - v_min).max(0.0);
    let n_steps = (span_v / stepover).ceil() as usize;
    if n_steps + 1 > MAX_SURFACE_CAM_PASSES {
        return Err(CadError::InvalidParameter {
            name: "stepover_mm".to_string(),
            reason: format!(
                "pass count {} exceeds maximum {MAX_SURFACE_CAM_PASSES}",
                n_steps + 1
            ),
        });
    }

    let mut passes = Vec::new();
    let mut total_cl = 0usize;

    for pi in 0..=n_steps {
        let v = if n_steps == 0 {
            0.5 * (v_min + v_max)
        } else {
            v_min + span_v * (pi as f64) / (n_steps as f64)
        };
        let ox = cx + v * perp_x;
        let oy = cy + v * perp_y;

        let Some((t0, t1)) = clip_line_to_rect((ox, oy), (dir_x, dir_y), bmin, bmax) else {
            continue;
        };

        let pass_len = t1 - t0;
        let n_seg = ((pass_len / sample_step_mm).ceil() as usize).max(2);
        let reverse = zigzag && (passes.len() % 2 == 1);

        let mut coarse = Vec::with_capacity(n_seg + 1);
        for si in 0..=n_seg {
            let frac = (si as f64) / (n_seg as f64);
            let t = if reverse {
                t1 - frac * pass_len
            } else {
                t0 + frac * pass_len
            };
            let x = (ox + t * dir_x).clamp(bmin[0], bmax[0]);
            let y = (oy + t * dir_y).clamp(bmin[1], bmax[1]);
            let (zc, slope_deg) = compiled.drop_ball_center(x, y, ball_r);
            coarse.push(SurfaceClPoint {
                ball_center: Vec3(x, y, zc),
                tool_tip: Vec3(x, y, zc - ball_r),
                local_slope_deg: slope_deg,
            });
        }

        // Adaptively subdivide any segment whose midpoint sags below the exact ball envelope
        let mut refined = Vec::with_capacity(coarse.len());
        if let Some(&first) = coarse.first() {
            refined.push(first);
            for w in coarse.windows(2) {
                adaptive_subdivide_raster_segment(
                    compiled,
                    ball_r,
                    w[0],
                    w[1],
                    chord_tol,
                    0,
                    &mut refined,
                );
            }
        }

        total_cl += refined.len();
        if total_cl > MAX_SURFACE_CAM_CL_POINTS {
            return Err(CadError::InvalidParameter {
                name: "sample_step_mm".to_string(),
                reason: format!(
                    "CL point count {total_cl} exceeds maximum {MAX_SURFACE_CAM_CL_POINTS}"
                ),
            });
        }

        if refined.len() >= 2 {
            passes.push(SurfaceToolpathPass {
                pass_index: passes.len(),
                waterline_z_mm: None,
                closed_loop: false,
                points: refined,
            });
        }
    }

    if passes.is_empty() {
        return Err(CadError::InvalidGeometry(
            "raster finishing generated zero valid passes".to_string(),
        ));
    }

    Ok(passes)
}

/// Quantize a 2D point for deterministic Marching Squares segment chaining.
fn quant_xy(x: f64, y: f64) -> (i64, i64) {
    ((x * 1e5).round() as i64, (y * 1e5).round() as i64)
}

/// Refine a crossing point along segment `(p0 -> p1)` where `z_tip(p) == z_level` via bisection
/// on the exact drop-cutter, returning a guaranteed non-gouging XY position on the waterline.
fn refine_waterline_crossing(
    compiled: &CompiledSurface,
    ball_r: f64,
    p0: (f64, f64),
    z0: f64,
    p1: (f64, f64),
    z1: f64,
    z_level: f64,
) -> (f64, f64) {
    let mut lo = 0.0_f64;
    let mut hi = 1.0_f64;
    let f0 = z0 - z_level;
    let f1 = z1 - z_level;
    if (f0 - f1).abs() <= 1e-15 {
        return (0.5 * (p0.0 + p1.0), 0.5 * (p0.1 + p1.1));
    }
    let rising = f1 > f0;
    for _ in 0..14 {
        let mid = 0.5 * (lo + hi);
        let mx = p0.0 + mid * (p1.0 - p0.0);
        let my = p0.1 + mid * (p1.1 - p0.1);
        let (zc, _) = compiled.drop_ball_center(mx, my, ball_r);
        let fm = (zc - ball_r) - z_level;
        if (rising && fm < 0.0) || (!rising && fm > 0.0) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    // Pick the endpoint on the SAFE (outside / lower-surface) side so z_tip(p) <= z_level!
    let t_safe = if rising { lo } else { hi };
    (p0.0 + t_safe * (p1.0 - p0.0), p0.1 + t_safe * (p1.1 - p0.1))
}

/// Push a constant-Z waterline point outward along `-grad(z_c*)` if it slightly intrudes into
/// the exact offset surface, ensuring zero chordal gouge while keeping exact `z_tip == z_level`.
fn project_waterline_point_safe(
    compiled: &CompiledSurface,
    ball_r: f64,
    mut x: f64,
    mut y: f64,
    z_level: f64,
    bmin: [f64; 3],
    bmax: [f64; 3],
) -> SurfaceClPoint {
    let z_target_c = z_level + ball_r;
    let eps = 1e-3;
    let mut slope_deg = 0.0;

    for _ in 0..10 {
        let (zc, sl) = compiled.drop_ball_center(x, y, ball_r);
        slope_deg = sl;
        let pen = zc - z_target_c;
        if pen <= 1e-6 {
            break;
        }
        let (zxp, _) = compiled.drop_ball_center((x + eps).min(bmax[0]), y, ball_r);
        let (zxm, _) = compiled.drop_ball_center((x - eps).max(bmin[0]), y, ball_r);
        let (zyp, _) = compiled.drop_ball_center(x, (y + eps).min(bmax[1]), ball_r);
        let (zym, _) = compiled.drop_ball_center(x, (y - eps).max(bmin[1]), ball_r);
        let dx_span = ((x + eps).min(bmax[0]) - (x - eps).max(bmin[0])).max(1e-9);
        let dy_span = ((y + eps).min(bmax[1]) - (y - eps).max(bmin[1])).max(1e-9);
        let gx = (zxp - zxm) / dx_span;
        let gy = (zyp - zym) / dy_span;
        let g2 = gx * gx + gy * gy;
        if g2 <= 1e-14 {
            break;
        }
        // Newton step toward z_c(x, y) == z_target_c (with slight safety factor 1.05)
        let step = 1.05 * pen / g2;
        x = (x - step * gx).clamp(bmin[0], bmax[0]);
        y = (y - step * gy).clamp(bmin[1], bmax[1]);
    }

    // Final safety guarantee: never allow ball center below z_c*(x, y)
    let (zc_final, sl_final) = compiled.drop_ball_center(x, y, ball_r);
    if sl_final > slope_deg {
        slope_deg = sl_final;
    }
    let z_c = if zc_final <= z_target_c + 1e-5 {
        z_target_c
    } else {
        zc_final
    };
    SurfaceClPoint {
        ball_center: Vec3(x, y, z_c),
        tool_tip: Vec3(x, y, z_c - ball_r),
        local_slope_deg: slope_deg,
    }
}

struct WaterlineSubdivCtx<'a> {
    compiled: &'a CompiledSurface,
    ball_r: f64,
    z_level: f64,
    bmin: [f64; 3],
    bmax: [f64; 3],
    chord_tol: f64,
}

fn subdivide_waterline_segment(
    ctx: &WaterlineSubdivCtx<'_>,
    a: SurfaceClPoint,
    b: SurfaceClPoint,
    depth: usize,
    out: &mut Vec<SurfaceClPoint>,
) {
    if depth >= 8 || out.len() >= MAX_SURFACE_CAM_CL_POINTS {
        out.push(b);
        return;
    }
    if a.ball_center.dist(b.ball_center) <= 2.0 * ctx.chord_tol {
        out.push(b);
        return;
    }
    let z_target_c = ctx.z_level + ctx.ball_r;
    let mut needs_split = false;
    for &t in &[0.5_f64, 0.25, 0.75] {
        let qx = a.ball_center.0 + t * (b.ball_center.0 - a.ball_center.0);
        let qy = a.ball_center.1 + t * (b.ball_center.1 - a.ball_center.1);
        let (qz_c, _) = ctx.compiled.drop_ball_center(qx, qy, ctx.ball_r);
        if (qz_c - z_target_c) > ctx.chord_tol {
            needs_split = true;
            break;
        }
    }
    if needs_split {
        let mx = 0.5 * (a.ball_center.0 + b.ball_center.0);
        let my = 0.5 * (a.ball_center.1 + b.ball_center.1);
        let mid = project_waterline_point_safe(
            ctx.compiled,
            ctx.ball_r,
            mx,
            my,
            ctx.z_level,
            ctx.bmin,
            ctx.bmax,
        );
        subdivide_waterline_segment(ctx, a, mid, depth + 1, out);
        subdivide_waterline_segment(ctx, mid, b, depth + 1, out);
    } else {
        out.push(b);
    }
}

type Seg2D = ((f64, f64), (f64, f64));
type Chain2D = (Vec<(f64, f64)>, bool);

fn chain_segments_2d(segments: &[Seg2D]) -> Vec<Chain2D> {
    if segments.is_empty() {
        return Vec::new();
    }
    let mut adj: BTreeMap<(i64, i64), Vec<usize>> = BTreeMap::new();
    for (idx, &(a, b)) in segments.iter().enumerate() {
        let ka = quant_xy(a.0, a.1);
        let kb = quant_xy(b.0, b.1);
        if ka == kb {
            continue;
        }
        adj.entry(ka).or_default().push(idx);
        adj.entry(kb).or_default().push(idx);
    }

    let mut used = vec![false; segments.len()];
    let mut chains = Vec::new();

    // Helper to walk greedily from a start endpoint
    let walk = |start_seg: usize,
                start_at_b: bool,
                used: &mut [bool],
                adj: &BTreeMap<(i64, i64), Vec<usize>>|
     -> (Vec<(f64, f64)>, bool) {
        let Some(&(a0, b0)) = segments.get(start_seg) else {
            return (Vec::new(), false);
        };
        if let Some(u) = used.get_mut(start_seg) {
            *u = true;
        }
        let mut pts = if start_at_b {
            vec![b0, a0]
        } else {
            vec![a0, b0]
        };
        let start_key = pts.first().map(|p| quant_xy(p.0, p.1));

        while let Some(&cur) = pts.last() {
            let cur_key = quant_xy(cur.0, cur.1);
            let next_seg = adj.get(&cur_key).and_then(|list| {
                list.iter()
                    .copied()
                    .find(|&si| !used.get(si).copied().unwrap_or(true))
            });
            let Some(si) = next_seg else {
                break;
            };
            if let Some(u) = used.get_mut(si) {
                *u = true;
            }
            if let Some(&(sa, sb)) = segments.get(si) {
                let next_pt = if quant_xy(sa.0, sa.1) == cur_key {
                    sb
                } else {
                    sa
                };
                pts.push(next_pt);
            }
        }

        let closed = pts.len() >= 4
            && start_key
                .zip(pts.last().map(|p| quant_xy(p.0, p.1)))
                .is_some_and(|(s, e)| s == e);
        (pts, closed)
    };

    // 1. Start from open-chain degree-1 vertices first (deterministic order via BTreeMap)
    let degree1_keys: Vec<(i64, i64)> = adj
        .iter()
        .filter_map(|(&k, list)| if list.len() == 1 { Some(k) } else { None })
        .collect();

    for key in degree1_keys {
        let Some(seg_idx) = adj.get(&key).and_then(|list| {
            list.iter()
                .copied()
                .find(|&si| !used.get(si).copied().unwrap_or(true))
        }) else {
            continue;
        };
        if let Some(&(sa, _)) = segments.get(seg_idx) {
            let start_at_b = quant_xy(sa.0, sa.1) != key;
            let (pts, closed) = walk(seg_idx, start_at_b, &mut used, &adj);
            if pts.len() >= 2 {
                chains.push((pts, closed));
            }
        }
    }

    // 2. Remaining unused segments belong to closed loops
    for seg_idx in 0..segments.len() {
        if used.get(seg_idx).copied().unwrap_or(true) {
            continue;
        }
        let (pts, closed) = walk(seg_idx, false, &mut used, &adj);
        if pts.len() >= 2 {
            chains.push((pts, closed));
        }
    }

    chains
}

fn generate_waterline_passes(
    compiled: &CompiledSurface,
    ball_r: f64,
    stepdown: f64,
    grid_resolution: usize,
    chord_tol: f64,
) -> CadResult<Vec<SurfaceToolpathPass>> {
    let n = grid_resolution.clamp(16, 128);
    let (bmin, bmax) = compiled.domain_bounds();
    let dx = (bmax[0] - bmin[0]) / (n as f64);
    let dy = (bmax[1] - bmin[1]) / (n as f64);
    let stride = n + 1;

    // Sample gouge-free tip heightfield Z_tip(ix, iy) = z_c*(x, y) - R
    let mut z_grid = Vec::with_capacity(stride * stride);
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    for ix in 0..=n {
        let x = bmin[0] + dx * (ix as f64);
        for iy in 0..=n {
            let y = bmin[1] + dy * (iy as f64);
            let (zc, _) = compiled.drop_ball_center(x, y, ball_r);
            let z_tip = zc - ball_r;
            z_min = z_min.min(z_tip);
            z_max = z_max.max(z_tip);
            z_grid.push(z_tip);
        }
    }

    let z_span = z_max - z_min;
    if z_span <= 1e-6 {
        return Err(CadError::InvalidGeometry(
            "surface has zero Z relief for constant-Z waterline machining".to_string(),
        ));
    }

    let n_levels = ((z_span / stepdown).floor() as usize).max(1);
    if n_levels > MAX_SURFACE_CAM_PASSES {
        return Err(CadError::InvalidParameter {
            name: "stepdown_mm".to_string(),
            reason: format!(
                "waterline level count {n_levels} exceeds maximum {MAX_SURFACE_CAM_PASSES}"
            ),
        });
    }

    let mut passes = Vec::new();
    let mut total_cl = 0usize;

    for li in 0..n_levels {
        // Place slices cleanly inside (z_min, z_max) stepping downward from top
        let z_level = z_max - (li as f64 + 0.5) * stepdown;
        if z_level <= z_min + 1e-4 {
            break;
        }

        let mut segs: Vec<((f64, f64), (f64, f64))> = Vec::new();
        for ix in 0..n {
            let x0 = bmin[0] + dx * (ix as f64);
            let x1 = bmin[0] + dx * ((ix + 1) as f64);
            for iy in 0..n {
                let y0 = bmin[1] + dy * (iy as f64);
                let y1 = bmin[1] + dy * ((iy + 1) as f64);
                let (Some(&z00), Some(&z10), Some(&z11), Some(&z01)) = (
                    z_grid.get(ix * stride + iy),
                    z_grid.get((ix + 1) * stride + iy),
                    z_grid.get((ix + 1) * stride + iy + 1),
                    z_grid.get(ix * stride + iy + 1),
                ) else {
                    continue;
                };

                // Bitmask of corners strictly above z_level (symbolic perturbation avoids exact-vertex ambiguity)
                let eps_z = 1e-11;
                let b0 = z00 > z_level + eps_z;
                let b1 = z10 > z_level + eps_z;
                let b2 = z11 > z_level + eps_z;
                let b3 = z01 > z_level + eps_z;
                let mask = (b0 as u8) | ((b1 as u8) << 1) | ((b2 as u8) << 2) | ((b3 as u8) << 3);
                if mask == 0 || mask == 15 {
                    continue;
                }

                // Edge crossings: 0=bottom(00-10), 1=right(10-11), 2=top(11-01), 3=left(01-00)
                let edge_pt = |edge: u8| -> (f64, f64) {
                    match edge {
                        0 => refine_waterline_crossing(
                            compiled,
                            ball_r,
                            (x0, y0),
                            z00,
                            (x1, y0),
                            z10,
                            z_level,
                        ),
                        1 => refine_waterline_crossing(
                            compiled,
                            ball_r,
                            (x1, y0),
                            z10,
                            (x1, y1),
                            z11,
                            z_level,
                        ),
                        2 => refine_waterline_crossing(
                            compiled,
                            ball_r,
                            (x1, y1),
                            z11,
                            (x0, y1),
                            z01,
                            z_level,
                        ),
                        _ => refine_waterline_crossing(
                            compiled,
                            ball_r,
                            (x0, y1),
                            z01,
                            (x0, y0),
                            z00,
                            z_level,
                        ),
                    }
                };

                let z_center_avg = 0.25 * (z00 + z10 + z11 + z01);
                let pairs: &[(u8, u8)] = match mask {
                    1 | 14 => &[(3, 0)],
                    2 | 13 => &[(0, 1)],
                    3 | 12 => &[(3, 1)],
                    4 | 11 => &[(1, 2)],
                    6 | 9 => &[(0, 2)],
                    7 | 8 => &[(3, 2)],
                    5 => {
                        if z_center_avg > z_level {
                            &[(3, 2), (0, 1)]
                        } else {
                            &[(3, 0), (1, 2)]
                        }
                    }
                    10 => {
                        if z_center_avg > z_level {
                            &[(3, 0), (1, 2)]
                        } else {
                            &[(3, 2), (0, 1)]
                        }
                    }
                    _ => &[],
                };

                for &(ea, eb) in pairs {
                    let pa = edge_pt(ea);
                    let pb = edge_pt(eb);
                    if (pa.0 - pb.0).hypot(pa.1 - pb.1) > 1e-7 {
                        segs.push((pa, pb));
                    }
                }
            }
        }

        let chains = chain_segments_2d(&segs);
        for (raw_pts, closed_loop) in chains {
            let projected: Vec<SurfaceClPoint> = raw_pts
                .iter()
                .map(|&(px, py)| {
                    project_waterline_point_safe(compiled, ball_r, px, py, z_level, bmin, bmax)
                })
                .collect();

            let subdiv_ctx = WaterlineSubdivCtx {
                compiled,
                ball_r,
                z_level,
                bmin,
                bmax,
                chord_tol,
            };
            let mut refined = Vec::with_capacity(projected.len());
            if let Some(&first) = projected.first() {
                refined.push(first);
                for w in projected.windows(2) {
                    subdivide_waterline_segment(&subdiv_ctx, w[0], w[1], 0, &mut refined);
                }
            }

            total_cl += refined.len();
            if total_cl > MAX_SURFACE_CAM_CL_POINTS {
                return Err(CadError::InvalidParameter {
                    name: "grid_resolution".to_string(),
                    reason: format!(
                        "waterline CL point count {total_cl} exceeds maximum {MAX_SURFACE_CAM_CL_POINTS}"
                    ),
                });
            }

            if refined.len() >= 2 {
                passes.push(SurfaceToolpathPass {
                    pass_index: passes.len(),
                    waterline_z_mm: Some(z_level),
                    closed_loop,
                    points: refined,
                });
            }
        }
    }

    if passes.is_empty() {
        return Err(CadError::InvalidGeometry(
            "constant-Z waterline generated zero valid contours".to_string(),
        ));
    }

    Ok(passes)
}

// ============================================================================
// G-Code Emitter & Cycle Time Estimator
// ============================================================================

fn emit_3axis_gcode(
    job_name: &str,
    dialect: GCodeDialect,
    tool: &BallEndToolSpec,
    safe_z: f64,
    passes: &[SurfaceToolpathPass],
) -> (String, f64, f64, f64, usize) {
    let mut lines: Vec<String> = Vec::new();
    let clean_name: String = job_name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
                c
            } else {
                '_'
            }
        })
        .collect();

    lines.push("%".to_string());
    match dialect {
        GCodeDialect::Grbl => {
            lines.push(format!(
                "(freecad-rs 3-axis ball-end finishing: {clean_name} R={:.3}mm TIP-REF)",
                tool.ball_radius_mm
            ));
            lines.push("G21".to_string());
            lines.push("G90".to_string());
            lines.push("G17".to_string());
            lines.push("G94".to_string());
            lines.push(format!("M3 S{:.0}", tool.spindle_rpm));
        }
        GCodeDialect::Fanuc => {
            lines.push(format!("O0001 ({clean_name})"));
            lines.push(format!(
                "(BALL END MILL R={:.3}MM PROGRAMMED AT TOOL TIP)",
                tool.ball_radius_mm
            ));
            lines.push("G17 G21 G40 G49 G80 G90".to_string());
            lines.push("T01 M6".to_string());
            lines.push("G54".to_string());
            lines.push(format!("S{:.0} M3", tool.spindle_rpm));
        }
    }

    lines.push(format!("G0 Z{safe_z:.4}"));

    let mut cur = Vec3(0.0, 0.0, safe_z);
    let mut rapid_dist = 0.0_f64;
    let mut plunge_dist = 0.0_f64;
    let mut cutting_dist = 0.0_f64;

    for pass in passes {
        let Some(&first) = pass.points.first() else {
            continue;
        };
        let p0 = first.tool_tip;

        // Check if we can stay down and link smoothly (adjacent ZigZag raster passes) or retract
        let xy_link = (cur.0 - p0.0).hypot(cur.1 - p0.1);
        let at_safe_z = (cur.2 - safe_z).abs() < 1e-6;

        if !at_safe_z {
            // Retract to safe Z before moving to next pass
            rapid_dist += (safe_z - cur.2).abs();
            lines.push(format!("G0 Z{safe_z:.4}"));
            cur.2 = safe_z;
        }

        if xy_link > 1e-6 || pass.pass_index == 0 {
            rapid_dist += (cur.0 - p0.0).hypot(cur.1 - p0.1);
            lines.push(format!("G0 X{:.4} Y{:.4}", p0.0, p0.1));
            cur.0 = p0.0;
            cur.1 = p0.1;
        }

        // Plunge to pass start Z
        plunge_dist += (cur.2 - p0.2).abs();
        lines.push(format!("G1 Z{:.4} F{:.1}", p0.2, tool.plunge_rate_mm_min));
        cur.2 = p0.2;

        // Cutting moves along pass
        let mut feed_emitted = false;
        for pt in pass.points.iter().skip(1) {
            let p = pt.tool_tip;
            let seg = cur.dist(p);
            if seg <= 1e-9 {
                continue;
            }
            cutting_dist += seg;
            if !feed_emitted {
                lines.push(format!(
                    "G1 X{:.4} Y{:.4} Z{:.4} F{:.1}",
                    p.0, p.1, p.2, tool.feed_rate_mm_min
                ));
                feed_emitted = true;
            } else {
                lines.push(format!("G1 X{:.4} Y{:.4} Z{:.4}", p.0, p.1, p.2));
            }
            cur = p;
        }
    }

    // Final retract & program end
    if (safe_z - cur.2).abs() > 1e-6 {
        rapid_dist += (safe_z - cur.2).abs();
        lines.push(format!("G0 Z{safe_z:.4}"));
    }
    lines.push("M5".to_string());
    lines.push("M30".to_string());
    lines.push("%".to_string());

    let line_count = lines.len();
    let mut gcode = lines.join("\n");
    gcode.push('\n');
    (gcode, rapid_dist, plunge_dist, cutting_dist, line_count)
}

/// Generate a complete, gouge-verified 3-axis ball-end surface finishing toolpath & GRBL/Fanuc G-code.
pub fn generate_surface_cam_toolpath(spec: &SurfaceCamJobSpec) -> CadResult<SurfaceCamResult> {
    validate_positive("tool.ball_radius_mm", spec.tool.ball_radius_mm)?;
    validate_positive("tool.feed_rate_mm_min", spec.tool.feed_rate_mm_min)?;
    validate_positive("tool.plunge_rate_mm_min", spec.tool.plunge_rate_mm_min)?;
    validate_positive("tool.rapid_rate_mm_min", spec.tool.rapid_rate_mm_min)?;
    validate_positive("tool.spindle_rpm", spec.tool.spindle_rpm)?;
    validate_positive("tool.safe_z_clearance_mm", spec.tool.safe_z_clearance_mm)?;
    validate_positive("chord_tolerance_mm", spec.chord_tolerance_mm)?;
    validate_positive("gouge_tolerance_mm", spec.gouge_tolerance_mm)?;

    let ball_r = spec.tool.ball_radius_mm;
    let compiled = CompiledSurface::compile(&spec.target, ball_r)?;
    let (domain_min, domain_max) = compiled.domain_bounds();
    let safe_z = domain_max[2] + spec.tool.safe_z_clearance_mm;

    let (strategy_name, effective_step, is_waterline, passes) = match spec.strategy {
        SurfaceCamStrategy::RasterParallel {
            stepover_mm,
            target_scallop_mm,
            raster_angle_deg,
            zigzag,
            sample_step_mm,
        } => {
            validate_finite("raster_angle_deg", raster_angle_deg)?;
            validate_positive("sample_step_mm", sample_step_mm)?;
            let stepover = match (stepover_mm, target_scallop_mm) {
                (Some(s), _) => {
                    validate_positive("stepover_mm", s)?;
                    if s >= 2.0 * ball_r {
                        return Err(CadError::InvalidParameter {
                            name: "stepover_mm".to_string(),
                            reason: format!(
                                "stepover ({s}) must be strictly less than ball diameter ({:.4})",
                                2.0 * ball_r
                            ),
                        });
                    }
                    s
                }
                (None, Some(h)) => stepover_for_scallop(ball_r, h)?,
                (None, None) => {
                    return Err(CadError::InvalidParameter {
                        name: "stepover_mm".to_string(),
                        reason: "provide either stepover_mm or target_scallop_mm".to_string(),
                    });
                }
            };
            let passes = generate_raster_passes(
                &compiled,
                ball_r,
                stepover,
                raster_angle_deg,
                zigzag,
                sample_step_mm,
                spec.chord_tolerance_mm,
            )?;
            (
                if zigzag {
                    "raster_parallel_zigzag"
                } else {
                    "raster_parallel_oneway"
                }
                .to_string(),
                stepover,
                false,
                passes,
            )
        }
        SurfaceCamStrategy::ConstantZWaterline {
            stepdown_mm,
            target_scallop_mm,
            grid_resolution,
        } => {
            let stepdown = match (stepdown_mm, target_scallop_mm) {
                (Some(dz), _) => {
                    validate_positive("stepdown_mm", dz)?;
                    if dz >= 2.0 * ball_r {
                        return Err(CadError::InvalidParameter {
                            name: "stepdown_mm".to_string(),
                            reason: format!(
                                "stepdown ({dz}) must be strictly less than ball diameter ({:.4})",
                                2.0 * ball_r
                            ),
                        });
                    }
                    dz
                }
                (None, Some(h)) => stepover_for_scallop(ball_r, h)?,
                (None, None) => {
                    return Err(CadError::InvalidParameter {
                        name: "stepdown_mm".to_string(),
                        reason: "provide either stepdown_mm or target_scallop_mm".to_string(),
                    });
                }
            };
            let passes = generate_waterline_passes(
                &compiled,
                ball_r,
                stepdown,
                grid_resolution,
                spec.chord_tolerance_mm,
            )?;
            ("constant_z_waterline".to_string(), stepdown, true, passes)
        }
    };

    // Exact theoretical scallop height h = R - sqrt(R^2 - (s/2)^2)
    let theoretical_scallop_height_mm = ball_end_scallop_height(ball_r, effective_step)?;

    // Slope-adjusted surface scallop statistics
    let mut max_surf_scallop = theoretical_scallop_height_mm;
    let mut sum_surf_scallop = 0.0;
    let mut cl_point_count = 0usize;
    for pass in &passes {
        for pt in &pass.points {
            cl_point_count += 1;
            let alpha = pt.local_slope_deg.to_radians();
            let denom = if is_waterline {
                alpha.sin().max(0.25)
            } else {
                alpha.cos().max(0.25)
            };
            let s_eff = (effective_step / denom).min(2.0 * ball_r);
            let h_eff = ball_end_scallop_height(ball_r, s_eff).unwrap_or(ball_r);
            max_surf_scallop = max_surf_scallop.max(h_eff);
            sum_surf_scallop += h_eff;
        }
    }
    let mean_surf_scallop = if cl_point_count > 0 {
        sum_surf_scallop / (cl_point_count as f64)
    } else {
        theoretical_scallop_height_mm
    };

    // Independent gouge verification across all CL points & linear segment sub-samples
    let gouge_report = verify_surface_toolpath_gouges(
        &spec.target,
        ball_r,
        &passes,
        spec.gouge_tolerance_mm,
        spec.verify_grid_resolution,
    )?;

    // Emit clean deterministic GRBL or Fanuc 3-axis G0/G1 G-code
    let (gcode, rapid_dist, plunge_dist, cutting_dist, gcode_line_count) =
        emit_3axis_gcode(&spec.name, spec.dialect, &spec.tool, safe_z, &passes);

    let total_dist = rapid_dist + plunge_dist + cutting_dist;
    let estimated_cycle_time_sec = (rapid_dist / spec.tool.rapid_rate_mm_min
        + plunge_dist / spec.tool.plunge_rate_mm_min
        + cutting_dist / spec.tool.feed_rate_mm_min)
        * 60.0;

    let report = SurfaceCamReport {
        name: spec.name.clone(),
        strategy_name,
        dialect: spec.dialect,
        ball_radius_mm: ball_r,
        effective_step_mm: effective_step,
        theoretical_scallop_height_mm,
        max_estimated_surface_scallop_mm: max_surf_scallop,
        mean_estimated_surface_scallop_mm: mean_surf_scallop,
        safe_z_mm: safe_z,
        domain_min,
        domain_max,
        pass_count: passes.len(),
        cl_point_count,
        rapid_distance_mm: rapid_dist,
        plunge_distance_mm: plunge_dist,
        cutting_distance_mm: cutting_dist,
        total_distance_mm: total_dist,
        estimated_cycle_time_sec,
        estimated_cycle_time_min: estimated_cycle_time_sec / 60.0,
        gcode_line_count,
        gouge_report,
    };

    Ok(SurfaceCamResult {
        report,
        passes,
        gcode,
    })
}

/// Export a clean deterministic top-down XY SVG toolpath preview colored by tool tip Z elevation.
pub fn export_surface_cam_svg(result: &SurfaceCamResult) -> String {
    let r = &result.report;
    let w = (r.domain_max[0] - r.domain_min[0]).max(1.0);
    let h = (r.domain_max[1] - r.domain_min[1]).max(1.0);
    let margin = 0.08 * w.max(h);
    let vb_x = r.domain_min[0] - margin;
    let vb_y = -(r.domain_max[1] + margin);
    let vb_w = w + 2.0 * margin;
    let vb_h = h + 2.0 * margin;
    let stroke = (0.003 * w.max(h)).max(0.05);

    let z_lo = r.domain_min[2];
    let z_span = (r.domain_max[2] - r.domain_min[2]).max(1e-6);

    let mut out = String::new();
    out.push_str(&format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"{vb_x:.3} {vb_y:.3} {vb_w:.3} {vb_h:.3}\" width=\"800\" height=\"800\">\n"
    ));
    out.push_str(&format!(
        "  <rect x=\"{vb_x:.3}\" y=\"{vb_y:.3}\" width=\"{vb_w:.3}\" height=\"{vb_h:.3}\" fill=\"#0f172a\"/>\n"
    ));
    out.push_str(&format!(
        "  <rect x=\"{:.3}\" y=\"{:.3}\" width=\"{w:.3}\" height=\"{h:.3}\" fill=\"none\" stroke=\"#475569\" stroke-width=\"{:.3}\" stroke-dasharray=\"{:.3},{:.3}\"/>\n",
        r.domain_min[0],
        -r.domain_max[1],
        stroke,
        stroke * 3.0,
        stroke * 2.0
    ));

    for pass in &result.passes {
        if pass.points.len() < 2 {
            continue;
        }
        let avg_z: f64 =
            pass.points.iter().map(|p| p.tool_tip.2).sum::<f64>() / (pass.points.len() as f64);
        let t = ((avg_z - z_lo) / z_span).clamp(0.0, 1.0);
        let red = (30.0 + 215.0 * t).round() as u8;
        let green = (140.0 + 90.0 * (1.0 - (2.0 * t - 1.0).abs())).round() as u8;
        let blue = (240.0 - 180.0 * t).round() as u8;

        let mut pts = String::new();
        for (i, pt) in pass.points.iter().enumerate() {
            if i > 0 {
                pts.push(' ');
            }
            pts.push_str(&format!("{:.3},{:.3}", pt.tool_tip.0, -pt.tool_tip.1));
        }
        out.push_str(&format!(
            "  <polyline points=\"{pts}\" fill=\"none\" stroke=\"#{red:02x}{green:02x}{blue:02x}\" stroke-width=\"{stroke:.3}\" stroke-linejoin=\"round\"/>\n"
        ));
    }

    out.push_str("</svg>\n");
    out
}

use crate::error::{CadError, CadResult};
use crate::fea::{FeaAnalysisType, FeaElement, FeaModelSpec, FeaNodalLoad, FeaNode, FeaSupport};
use crate::math::{polygon_signed_area_2d, Vec2, Vec3};
use crate::mesh::{analyze_mesh, compact_mesh, MeshMetrics, TriangleMesh};
use crate::primitives::{pad_polygon, rotate_mesh, translate_mesh};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::ops::Sub;

/// Maximum walls permitted in an architectural BIM model.
pub const MAX_ARCH_WALLS: usize = 2_000;
/// Maximum openings permitted in an architectural BIM model.
pub const MAX_ARCH_OPENINGS: usize = 5_000;
/// Maximum roof trusses permitted in an architectural BIM model.
pub const MAX_ARCH_TRUSSES: usize = 500;

fn validate_pos(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() || v <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: format!("must be finite and > 0, got {v}"),
        });
    }
    Ok(())
}

fn validate_nonneg(name: &str, v: f64) -> CadResult<()> {
    if !v.is_finite() || v < 0.0 {
        return Err(CadError::InvalidParameter {
            name: name.to_string(),
            reason: format!("must be finite and >= 0, got {v}"),
        });
    }
    Ok(())
}

fn default_wall_material() -> String {
    "concrete".to_string()
}

/// Parametric architectural wall defined by centerline endpoints (mm), thickness, and height.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ArchWallSpec {
    pub id: String,
    pub start: Vec2,
    pub end: Vec2,
    pub thickness_mm: f64,
    pub height_mm: f64,
    #[serde(default)]
    pub base_z_mm: f64,
    #[serde(default = "default_wall_material")]
    pub material: String,
}

/// Architectural wall opening kind.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum ArchOpeningKind {
    Door,
    Window,
}

/// Parametric door or window Boolean-cut into a parent wall.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ArchOpeningSpec {
    pub id: String,
    pub wall_id: String,
    pub kind: ArchOpeningKind,
    /// Distance along the parent wall centerline from `wall.start` to the start edge of the opening (mm).
    pub offset_mm: f64,
    /// Clear opening width (mm).
    pub width_mm: f64,
    /// Clear opening height (mm).
    pub height_mm: f64,
    /// Elevation above the parent wall's `base_z_mm` (`0.0` for standard doors, `> 0` for windows).
    #[serde(default)]
    pub sill_height_mm: f64,
}

/// Parametric floor or ceiling slab extruded from a 2D polygon footprint (mm).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ArchSlabSpec {
    pub id: String,
    pub footprint: Vec<Vec2>,
    pub thickness_mm: f64,
    #[serde(default)]
    pub base_z_mm: f64,
    #[serde(default = "default_wall_material")]
    pub material: String,
}

fn default_waist_thickness() -> f64 {
    150.0
}

/// Parametric straight-run concrete/timber staircase flight (mm).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ArchStairsSpec {
    pub id: String,
    pub origin: Vec3,
    /// Heading angle in XY plane (degrees, 0 = +X, 90 = +Y).
    #[serde(default)]
    pub direction_deg: f64,
    pub width_mm: f64,
    pub total_rise_mm: f64,
    pub tread_depth_mm: f64,
    pub num_risers: usize,
    #[serde(default = "default_waist_thickness")]
    pub waist_thickness_mm: f64,
    #[serde(default = "default_wall_material")]
    pub material: String,
}

fn default_truss_material() -> String {
    "timber".to_string()
}

fn default_true() -> bool {
    true
}

/// Parametric gabled king-post / Fink roof truss array spanning along local X and arrayed along local Y.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ArchRoofTrussSpec {
    pub id: String,
    /// Origin of the first truss left eave support (mm).
    pub origin: Vec3,
    /// Rotation around Z axis in degrees (0 = span along +X, array along +Y).
    #[serde(default)]
    pub direction_deg: f64,
    /// Clear span between left and right eave supports (mm).
    pub span_mm: f64,
    /// Peak ridge height above eave chord centerline (mm).
    pub ridge_height_mm: f64,
    /// Building length over which trusses are arrayed (mm).
    pub building_length_mm: f64,
    /// Number of trusses arrayed across `building_length_mm` (>= 1).
    pub truss_count: usize,
    /// Timber/steel chord width out-of-plane (mm).
    pub chord_width_mm: f64,
    /// Timber/steel chord depth in-plane (mm).
    pub chord_depth_mm: f64,
    /// Include diagonal web struts (king-post + two inclined struts) in addition to king-post.
    #[serde(default = "default_true")]
    pub include_webs: bool,
    #[serde(default = "default_truss_material")]
    pub material: String,
}

impl ArchRoofTrussSpec {
    /// Validate roof truss dimensions.
    pub fn validate(&self) -> CadResult<()> {
        if !self.origin.is_finite() || !self.direction_deg.is_finite() {
            return Err(CadError::InvalidParameter {
                name: format!("truss.{}.origin", self.id),
                reason: "origin and direction must be finite".to_string(),
            });
        }
        validate_pos(&format!("truss.{}.span_mm", self.id), self.span_mm)?;
        validate_pos(
            &format!("truss.{}.ridge_height_mm", self.id),
            self.ridge_height_mm,
        )?;
        validate_nonneg(
            &format!("truss.{}.building_length_mm", self.id),
            self.building_length_mm,
        )?;
        validate_pos(
            &format!("truss.{}.chord_width_mm", self.id),
            self.chord_width_mm,
        )?;
        validate_pos(
            &format!("truss.{}.chord_depth_mm", self.id),
            self.chord_depth_mm,
        )?;
        if self.truss_count == 0 || self.truss_count > MAX_ARCH_TRUSSES {
            return Err(CadError::InvalidParameter {
                name: format!("truss.{}.truss_count", self.id),
                reason: format!(
                    "must be in 1..={MAX_ARCH_TRUSSES}, got {}",
                    self.truss_count
                ),
            });
        }
        Ok(())
    }

    /// Convert a single gabled roof truss into a 2D pin-jointed structural `FeaModelSpec`
    /// (consistent mm / N / MPa units) for direct deflection, stress, and Euler buckling analysis.
    pub fn to_fea_model(
        &self,
        youngs_modulus_mpa: f64,
        yield_strength_mpa: f64,
        total_vertical_load_n: f64,
    ) -> CadResult<FeaModelSpec> {
        self.validate()?;
        validate_pos("youngs_modulus_mpa", youngs_modulus_mpa)?;
        validate_pos("yield_strength_mpa", yield_strength_mpa)?;
        if !total_vertical_load_n.is_finite() {
            return Err(CadError::InvalidParameter {
                name: "total_vertical_load_n".to_string(),
                reason: "must be finite".to_string(),
            });
        }

        let s = self.span_mm;
        let h = self.ridge_height_mm;
        let area = self.chord_width_mm * self.chord_depth_mm;
        let iy = self.chord_depth_mm * self.chord_width_mm.powi(3) / 12.0;
        let iz = self.chord_width_mm * self.chord_depth_mm.powi(3) / 12.0;

        let make_el = |id: &str, a: &str, b: &str| FeaElement {
            id: id.to_string(),
            start_node: a.to_string(),
            end_node: b.to_string(),
            youngs_modulus: youngs_modulus_mpa,
            area,
            shear_modulus: None,
            moment_of_inertia_z: Some(iz),
            moment_of_inertia_y: Some(iy),
            torsional_constant_j: None,
            section_modulus_z: None,
            section_modulus_y: None,
            yield_strength: Some(yield_strength_mpa),
            buckling_k_factor: 1.0,
        };

        let (nodes, elements, loads) = if self.include_webs {
            // 6-node King-post + two inclined strut roof truss (fully triangulated)
            let nodes = vec![
                FeaNode {
                    id: "L_EAVE".into(),
                    position: Vec3(0.0, 0.0, 0.0),
                },
                FeaNode {
                    id: "MID_BOT".into(),
                    position: Vec3(0.5 * s, 0.0, 0.0),
                },
                FeaNode {
                    id: "R_EAVE".into(),
                    position: Vec3(s, 0.0, 0.0),
                },
                FeaNode {
                    id: "L_RAFTER_MID".into(),
                    position: Vec3(0.25 * s, 0.5 * h, 0.0),
                },
                FeaNode {
                    id: "RIDGE".into(),
                    position: Vec3(0.5 * s, h, 0.0),
                },
                FeaNode {
                    id: "R_RAFTER_MID".into(),
                    position: Vec3(0.75 * s, 0.5 * h, 0.0),
                },
            ];
            let elements = vec![
                make_el("BOT_L", "L_EAVE", "MID_BOT"),
                make_el("BOT_R", "MID_BOT", "R_EAVE"),
                make_el("TOP_L1", "L_EAVE", "L_RAFTER_MID"),
                make_el("TOP_L2", "L_RAFTER_MID", "RIDGE"),
                make_el("TOP_R1", "RIDGE", "R_RAFTER_MID"),
                make_el("TOP_R2", "R_RAFTER_MID", "R_EAVE"),
                make_el("KING_POST", "MID_BOT", "RIDGE"),
                make_el("WEB_L", "MID_BOT", "L_RAFTER_MID"),
                make_el("WEB_R", "MID_BOT", "R_RAFTER_MID"),
            ];
            // Distribute downward snow/dead load across top chord panel joints (1/4, 1/2, 1/4)
            let loads = vec![
                FeaNodalLoad {
                    node_id: "L_RAFTER_MID".into(),
                    fy: -0.25 * total_vertical_load_n,
                    ..FeaNodalLoad::default()
                },
                FeaNodalLoad {
                    node_id: "RIDGE".into(),
                    fy: -0.50 * total_vertical_load_n,
                    ..FeaNodalLoad::default()
                },
                FeaNodalLoad {
                    node_id: "R_RAFTER_MID".into(),
                    fy: -0.25 * total_vertical_load_n,
                    ..FeaNodalLoad::default()
                },
            ];
            (nodes, elements, loads)
        } else {
            // Classic 4-node King-post roof truss
            let nodes = vec![
                FeaNode {
                    id: "L_EAVE".into(),
                    position: Vec3(0.0, 0.0, 0.0),
                },
                FeaNode {
                    id: "MID_BOT".into(),
                    position: Vec3(0.5 * s, 0.0, 0.0),
                },
                FeaNode {
                    id: "R_EAVE".into(),
                    position: Vec3(s, 0.0, 0.0),
                },
                FeaNode {
                    id: "RIDGE".into(),
                    position: Vec3(0.5 * s, h, 0.0),
                },
            ];
            let elements = vec![
                make_el("BOT_L", "L_EAVE", "MID_BOT"),
                make_el("BOT_R", "MID_BOT", "R_EAVE"),
                make_el("TOP_L", "L_EAVE", "RIDGE"),
                make_el("TOP_R", "RIDGE", "R_EAVE"),
                make_el("KING_POST", "MID_BOT", "RIDGE"),
            ];
            let loads = vec![FeaNodalLoad {
                node_id: "RIDGE".into(),
                fy: -total_vertical_load_n,
                ..FeaNodalLoad::default()
            }];
            (nodes, elements, loads)
        };

        Ok(FeaModelSpec {
            name: format!("{}_fea", self.id),
            analysis_type: FeaAnalysisType::Truss2D,
            nodes,
            elements,
            supports: vec![
                FeaSupport::pin_2d("L_EAVE"),
                FeaSupport::roller_y_2d("R_EAVE"),
            ],
            loads,
        })
    }
}

/// Optional named room annotation for 2D architectural floorplan labels.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ArchRoomLabel {
    pub name: String,
    pub position: Vec2,
    pub area_m2: Option<f64>,
}

/// Complete parametric architectural BIM building specification (FreeCAD Arch Workbench parity).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ArchBuildingSpec {
    pub name: String,
    pub walls: Vec<ArchWallSpec>,
    #[serde(default)]
    pub openings: Vec<ArchOpeningSpec>,
    #[serde(default)]
    pub slabs: Vec<ArchSlabSpec>,
    #[serde(default)]
    pub stairs: Vec<ArchStairsSpec>,
    #[serde(default)]
    pub roof_trusses: Vec<ArchRoofTrussSpec>,
    #[serde(default)]
    pub room_labels: Vec<ArchRoomLabel>,
}

/// Resolved 2D mitered plan footprint of one wall segment (CCW quad: `start_right, end_right, end_left, start_left`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BuiltWallPlan {
    pub id: String,
    pub start: Vec2,
    pub end: Vec2,
    pub length_mm: f64,
    pub thickness_mm: f64,
    pub height_mm: f64,
    pub quad_ccw: [Vec2; 4],
    pub gross_area_m2: f64,
    pub openings_area_m2: f64,
    pub net_area_m2: f64,
    pub net_volume_m3: f64,
    pub material: String,
}

/// Resolved staircase ergonomic & geometric metrics.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BuiltStairsMetrics {
    pub id: String,
    pub riser_height_mm: f64,
    pub tread_depth_mm: f64,
    pub total_run_mm: f64,
    /// Blondel ergonomic rule `2 * R + T` (ideal range 600..650 mm).
    pub blondel_mm: f64,
    pub slope_deg: f64,
    pub volume_m3: f64,
}

/// Architectural BIM Material Take-Off Bill of Materials (`m^2` wall area, `m^3` concrete & timber volumes).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ArchBomReport {
    pub building_name: String,
    pub wall_count: usize,
    pub door_count: usize,
    pub window_count: usize,
    pub slab_count: usize,
    pub stair_count: usize,
    pub roof_truss_count: usize,
    pub gross_wall_area_m2: f64,
    pub openings_area_m2: f64,
    pub net_wall_area_m2: f64,
    pub floor_area_m2: f64,
    pub wall_volume_m3: f64,
    pub slab_volume_m3: f64,
    pub stairs_volume_m3: f64,
    pub roof_truss_volume_m3: f64,
    pub roof_truss_linear_m: f64,
    pub total_concrete_volume_m3: f64,
    pub total_building_volume_m3: f64,
    pub volume_by_material_m3: BTreeMap<String, f64>,
}

/// Complete generated Arch BIM 3D building + 2D floorplan data + Material Take-Off BOM.
#[derive(Debug, Clone)]
pub struct ArchBuildResult {
    pub spec: ArchBuildingSpec,
    pub mesh: TriangleMesh,
    pub mesh_metrics: MeshMetrics,
    pub wall_plans: Vec<BuiltWallPlan>,
    pub stairs_metrics: Vec<BuiltStairsMetrics>,
    pub bom: ArchBomReport,
}

fn quantize_pt(p: Vec2) -> (i64, i64) {
    ((p.0 * 100.0).round() as i64, (p.1 * 100.0).round() as i64)
}

/// Compute mitered quad `[start_right, end_right, end_left, start_left]` for every wall.
fn compute_mitered_wall_quads(walls: &[ArchWallSpec]) -> CadResult<Vec<[Vec2; 4]>> {
    // Map quantized endpoint -> list of (wall_index, is_start_endpoint)
    let mut adjacency: BTreeMap<(i64, i64), Vec<(usize, bool)>> = BTreeMap::new();
    for (idx, w) in walls.iter().enumerate() {
        adjacency
            .entry(quantize_pt(w.start))
            .or_default()
            .push((idx, true));
        adjacency
            .entry(quantize_pt(w.end))
            .or_default()
            .push((idx, false));
    }

    let mut quads = Vec::with_capacity(walls.len());
    for (idx, w) in walls.iter().enumerate() {
        let dir = Vec2(w.end.0 - w.start.0, w.end.1 - w.start.1);
        let len = dir.norm();
        if !len.is_finite() || len <= 1e-6 {
            return Err(CadError::InvalidGeometry(format!(
                "wall `{}` has zero or degenerate length",
                w.id
            )));
        }
        let t = Vec2(dir.0 / len, dir.1 / len);
        let h = 0.5 * w.thickness_mm;

        // Helper: compute miter point at junction P between this wall (tangent t_this pointing AWAY from P,
        // left normal n_this = (-t_this.y, t_this.x)) and neighbor wall (tangent t_other pointing AWAY from P).
        let miter_endpoint =
            |p_junc: Vec2, t_this_away: Vec2, h_this: f64, is_start: bool| -> (Vec2, Vec2) {
                let n_this = Vec2(-t_this_away.1, t_this_away.0);
                let default_r = Vec2(p_junc.0 - n_this.0 * h_this, p_junc.1 - n_this.1 * h_this);
                let default_l = Vec2(p_junc.0 + n_this.0 * h_this, p_junc.1 + n_this.1 * h_this);

                let Some(incident) = adjacency.get(&quantize_pt(p_junc)) else {
                    return if is_start {
                        (default_r, default_l)
                    } else {
                        // Flip because for end endpoint, t_this_away = -t, so left/right are swapped
                        (default_l, default_r)
                    };
                };
                if incident.len() != 2 {
                    return if is_start {
                        (default_r, default_l)
                    } else {
                        (default_l, default_r)
                    };
                }
                let other = incident.iter().find(|&&(wi, _)| wi != idx).copied();
                let Some((other_idx, other_is_start)) = other else {
                    return if is_start {
                        (default_r, default_l)
                    } else {
                        (default_l, default_r)
                    };
                };
                let Some(ow) = walls.get(other_idx) else {
                    return if is_start {
                        (default_r, default_l)
                    } else {
                        (default_l, default_r)
                    };
                };

                let odir = if other_is_start {
                    Vec2(ow.end.0 - ow.start.0, ow.end.1 - ow.start.1)
                } else {
                    Vec2(ow.start.0 - ow.end.0, ow.start.1 - ow.end.1)
                };
                let olen = odir.norm();
                if olen <= 1e-6 {
                    return if is_start {
                        (default_r, default_l)
                    } else {
                        (default_l, default_r)
                    };
                }
                let t_other_away = Vec2(odir.0 / olen, odir.1 / olen);
                let h_other = 0.5 * ow.thickness_mm;

                // When walking along other -> P -> this:
                // incoming dir is -t_other_away, outgoing dir is t_this_away.
                // Incoming left normal is n_in = (t_other_away.1, -t_other_away.0) = -n_other_away.
                // So `this`'s left side (+n_this) meets `other`'s right side (-n_other_away),
                // and `this`'s right side (-n_this) meets `other`'s left side (+n_other_away).
                let n_other_away = Vec2(-t_other_away.1, t_other_away.0);
                let denom = t_this_away.cross(t_other_away);
                if denom.abs() < 1e-4 {
                    return if is_start {
                        (default_r, default_l)
                    } else {
                        (default_l, default_r)
                    };
                }

                let miter_limit = 2.5 * h_this.max(h_other);
                let intersect_side = |p1: Vec2, p2: Vec2, fallback: Vec2| -> Vec2 {
                    let s = Vec2(p2.0 - p1.0, p2.1 - p1.1).cross(t_other_away) / denom;
                    if s.is_finite() && s.abs() <= miter_limit {
                        Vec2(p1.0 + s * t_this_away.0, p1.1 + s * t_this_away.1)
                    } else {
                        fallback
                    }
                };

                let p_this_l = default_l;
                let p_other_r = Vec2(
                    p_junc.0 - n_other_away.0 * h_other,
                    p_junc.1 - n_other_away.1 * h_other,
                );
                let m_left = intersect_side(p_this_l, p_other_r, default_l);

                let p_this_r = default_r;
                let p_other_l = Vec2(
                    p_junc.0 + n_other_away.0 * h_other,
                    p_junc.1 + n_other_away.1 * h_other,
                );
                let m_right = intersect_side(p_this_r, p_other_l, default_r);

                if is_start {
                    (m_right, m_left)
                } else {
                    (m_left, m_right)
                }
            };

        let (start_right, start_left) = miter_endpoint(w.start, t, h, true);
        let (end_right, end_left) = miter_endpoint(w.end, Vec2(-t.0, -t.1), h, false);

        let quad = [start_right, end_right, end_left, start_left];
        let area = polygon_signed_area_2d(&quad);
        if !area.is_finite() || area <= 1e-3 {
            return Err(CadError::InvalidGeometry(format!(
                "wall `{}` produced degenerate mitered footprint (area={area:.3e})",
                w.id
            )));
        }
        quads.push(quad);
    }
    Ok(quads)
}

/// Construct a guaranteed watertight 3D mesh for one mitered wall with exact Boolean-cut openings.
fn build_wall_mesh_with_openings(
    w: &ArchWallSpec,
    quad: [Vec2; 4],
    openings: &[&ArchOpeningSpec],
) -> CadResult<(TriangleMesh, f64, f64)> {
    let dir = Vec2(w.end.0 - w.start.0, w.end.1 - w.start.1);
    let len = dir.norm();
    let t = Vec2(dir.0 / len, dir.1 / len);
    let n = Vec2(-t.1, t.0);
    let half_t = 0.5 * w.thickness_mm;

    let [start_right, end_right, end_left, start_left] = quad;

    // Validate openings against wall bounds and pairwise non-overlap
    let mut u_breaks = vec![0.0f64, len];
    let mut z_breaks = vec![0.0f64, w.height_mm];
    let mut validated_rects: Vec<(f64, f64, f64, f64)> = Vec::with_capacity(openings.len());

    // Compute miter clearance so openings don't slice through mitered corner bevels
    let miter_margin_start = (start_right.sub(w.start).dot(t))
        .abs()
        .max((start_left.sub(w.start).dot(t)).abs());
    let miter_margin_end = (end_right.sub(w.end).dot(t))
        .abs()
        .max((end_left.sub(w.end).dot(t)).abs());

    for op in openings {
        validate_pos(&format!("opening.{}.width_mm", op.id), op.width_mm)?;
        validate_pos(&format!("opening.{}.height_mm", op.id), op.height_mm)?;
        validate_nonneg(&format!("opening.{}.offset_mm", op.id), op.offset_mm)?;
        validate_nonneg(
            &format!("opening.{}.sill_height_mm", op.id),
            op.sill_height_mm,
        )?;
        let u0 = op.offset_mm;
        let u1 = op.offset_mm + op.width_mm;
        let z0 = op.sill_height_mm;
        let z1 = op.sill_height_mm + op.height_mm;

        if u0 <= miter_margin_start + 1e-3 || u1 >= len - miter_margin_end - 1e-3 {
            return Err(CadError::InvalidParameter {
                name: format!("opening.{}", op.id),
                reason: format!(
                    "opening [{u0}, {u1}] exceeds clear span [{:.1}, {:.1}] of wall `{}`",
                    miter_margin_start,
                    len - miter_margin_end,
                    w.id
                ),
            });
        }
        if z1 >= w.height_mm - 1e-3 {
            return Err(CadError::InvalidParameter {
                name: format!("opening.{}", op.id),
                reason: format!(
                    "opening top ({z1} mm) must be strictly below wall height ({} mm) on wall `{}`",
                    w.height_mm, w.id
                ),
            });
        }
        for &(pu0, pu1, pz0, pz1) in &validated_rects {
            let overlap_u = u0 < pu1 - 1e-6 && u1 > pu0 + 1e-6;
            let overlap_z = z0 < pz1 - 1e-6 && z1 > pz0 + 1e-6;
            if overlap_u && overlap_z {
                return Err(CadError::InvalidParameter {
                    name: format!("opening.{}", op.id),
                    reason: format!("overlaps another opening on wall `{}`", w.id),
                });
            }
        }
        validated_rects.push((u0, u1, z0, z1));
        u_breaks.push(u0);
        u_breaks.push(u1);
        z_breaks.push(z0);
        z_breaks.push(z1);
    }

    let dedup_sorted = |mut vals: Vec<f64>| -> Vec<f64> {
        vals.sort_by(|a, b| a.total_cmp(b));
        let mut out: Vec<f64> = Vec::with_capacity(vals.len());
        for v in vals {
            if out.last().map(|&p| (v - p).abs() > 1e-6).unwrap_or(true) {
                out.push(v);
            }
        }
        out
    };
    let u_grid = dedup_sorted(u_breaks);
    let z_grid = dedup_sorted(z_breaks);
    let nu = u_grid.len().saturating_sub(1);
    let nz = z_grid.len().saturating_sub(1);

    // Map each u-station to (outer_xy, inner_xy)
    let mut station_out = Vec::with_capacity(u_grid.len());
    let mut station_in = Vec::with_capacity(u_grid.len());
    for (idx, &u) in u_grid.iter().enumerate() {
        if idx == 0 {
            station_out.push(start_right);
            station_in.push(start_left);
        } else if idx + 1 == u_grid.len() {
            station_out.push(end_right);
            station_in.push(end_left);
        } else {
            let center = Vec2(w.start.0 + t.0 * u, w.start.1 + t.1 * u);
            station_out.push(Vec2(center.0 - n.0 * half_t, center.1 - n.1 * half_t));
            station_in.push(Vec2(center.0 + n.0 * half_t, center.1 + n.1 * half_t));
        }
    }

    // Determine solidity of each cell (cu, cz)
    let mut solid = vec![vec![true; nz]; nu];
    for cu in 0..nu {
        let um = 0.5
            * (u_grid.get(cu).copied().unwrap_or(0.0) + u_grid.get(cu + 1).copied().unwrap_or(0.0));
        for cz in 0..nz {
            let zm = 0.5
                * (z_grid.get(cz).copied().unwrap_or(0.0)
                    + z_grid.get(cz + 1).copied().unwrap_or(0.0));
            for &(u0, u1, z0, z1) in &validated_rects {
                if um > u0 && um < u1 && zm > z0 && zm < z1 {
                    if let Some(col) = solid.get_mut(cu) {
                        if let Some(cell) = col.get_mut(cz) {
                            *cell = false;
                        }
                    }
                    break;
                }
            }
        }
    }

    // Allocate shared vertex grid: vid(iu, iz, side) where side 0 = outer (right), 1 = inner (left)
    let u_cnt = u_grid.len();
    let z_cnt = z_grid.len();
    let mut vertices = Vec::with_capacity(u_cnt * z_cnt * 2);
    for side in 0..2 {
        for iz in 0..z_cnt {
            let z = w.base_z_mm + z_grid.get(iz).copied().unwrap_or(0.0);
            for iu in 0..u_cnt {
                let xy = if side == 0 {
                    station_out.get(iu).copied().unwrap_or(Vec2::ZERO)
                } else {
                    station_in.get(iu).copied().unwrap_or(Vec2::ZERO)
                };
                vertices.push(Vec3(xy.0, xy.1, z));
            }
        }
    }

    let vid = |iu: usize, iz: usize, side: usize| -> usize { (side * z_cnt + iz) * u_cnt + iu };
    let mut triangles: Vec<[usize; 3]> = Vec::new();
    let mut push_quad = |a: usize, b: usize, c: usize, d: usize| {
        triangles.push([a, b, c]);
        triangles.push([a, c, d]);
    };

    let is_solid = |cu: usize, cz: usize| -> bool {
        solid
            .get(cu)
            .and_then(|col| col.get(cz))
            .copied()
            .unwrap_or(false)
    };

    for cu in 0..nu {
        for cz in 0..nz {
            if !is_solid(cu, cz) {
                continue;
            }
            let o00 = vid(cu, cz, 0);
            let o10 = vid(cu + 1, cz, 0);
            let o11 = vid(cu + 1, cz + 1, 0);
            let o01 = vid(cu, cz + 1, 0);

            let i00 = vid(cu, cz, 1);
            let i10 = vid(cu + 1, cz, 1);
            let i11 = vid(cu + 1, cz + 1, 1);
            let i01 = vid(cu, cz + 1, 1);

            // Outer face (-n outward): (o00, o10, o11, o01)
            // Verify right-hand normal: (o10 - o00) x (o01 - o00) = (+t) x (+z) = (t.y, -t.x, 0) = -n!
            push_quad(o00, o10, o11, o01);

            // Inner face (+n outward): (i10, i00, i01, i11)
            // (-t) x (+z) = +n!
            push_quad(i10, i00, i01, i11);

            // Start face / left jamb (-t outward): (i00, o00, o01, i01)
            // (o00 - i00) x (+z) = (-n) x (+z) = (-t)!
            if cu == 0 || !is_solid(cu - 1, cz) {
                push_quad(i00, o00, o01, i01);
            }

            // End face / right jamb (+t outward): (o10, i10, i11, o11)
            // (+n) x (+z) = (+t)!
            if cu + 1 == nu || !is_solid(cu + 1, cz) {
                push_quad(o10, i10, i11, o11);
            }

            // Bottom face / lintel soffit (-z outward): (i00, i10, o10, o00)
            // (+t) x (-n) = -z!
            if cz == 0 || !is_solid(cu, cz - 1) {
                push_quad(i00, i10, o10, o00);
            }

            // Top face / window sill (+z outward): (o01, o11, i11, i01)
            // (+t) x (+n) = +z!
            if cz + 1 == nz || !is_solid(cu, cz + 1) {
                push_quad(o01, o11, i11, i01);
            }
        }
    }

    let mesh = compact_mesh(&TriangleMesh {
        vertices,
        triangles,
    });

    let openings_area_mm2: f64 = validated_rects
        .iter()
        .map(|&(u0, u1, z0, z1)| (u1 - u0) * (z1 - z0))
        .sum();
    let gross_area_mm2 = len * w.height_mm;
    Ok((mesh, gross_area_mm2 * 1e-6, openings_area_mm2 * 1e-6))
}

/// Build a watertight 3D stepped staircase mesh and compute Blondel ergonomic metrics.
fn build_stairs_mesh(spec: &ArchStairsSpec) -> CadResult<(TriangleMesh, BuiltStairsMetrics)> {
    if !spec.origin.is_finite() || !spec.direction_deg.is_finite() {
        return Err(CadError::InvalidParameter {
            name: format!("stairs.{}.origin", spec.id),
            reason: "origin and direction must be finite".to_string(),
        });
    }
    validate_pos(&format!("stairs.{}.width_mm", spec.id), spec.width_mm)?;
    validate_pos(
        &format!("stairs.{}.total_rise_mm", spec.id),
        spec.total_rise_mm,
    )?;
    validate_pos(
        &format!("stairs.{}.tread_depth_mm", spec.id),
        spec.tread_depth_mm,
    )?;
    validate_pos(
        &format!("stairs.{}.waist_thickness_mm", spec.id),
        spec.waist_thickness_mm,
    )?;
    if spec.num_risers == 0 || spec.num_risers > 200 {
        return Err(CadError::InvalidParameter {
            name: format!("stairs.{}.num_risers", spec.id),
            reason: format!("must be in 1..=200, got {}", spec.num_risers),
        });
    }

    let n = spec.num_risers;
    let r = spec.total_rise_mm / (n as f64);
    let t = spec.tread_depth_mm;
    let total_run = (n as f64) * t;
    let slope_rad = r.atan2(t);
    let waist_vert = spec.waist_thickness_mm / slope_rad.cos().max(0.2);

    // Build CCW 2D side profile in (run_x, rise_z) plane:
    // Bottom edge along z=0 -> sloped soffit up to top -> back down stepped treads!
    // Wait: trace CW vs CCW cleanly:
    // Start at (0, 0), go right along floor to (waist_x, 0), up sloped soffit to (total_run, total_rise - waist_vert_clamped),
    // up vertical back face to (total_run, total_rise), then step backwards to (0, r) -> (0, 0)!
    let waist_x = (waist_vert * t / r).min(total_run * 0.8).max(t * 0.5);
    let back_soffit_z = (spec.total_rise_mm - waist_vert).max(r * 0.25);

    let mut profile: Vec<Vec2> = Vec::with_capacity(2 * n + 4);
    profile.push(Vec2(0.0, 0.0));
    profile.push(Vec2(waist_x, 0.0));
    if (total_run - waist_x).abs() > 1e-3 && back_soffit_z > 1e-3 {
        profile.push(Vec2(total_run, back_soffit_z));
    }
    profile.push(Vec2(total_run, spec.total_rise_mm));
    for step in (0..n).rev() {
        let x0 = (step as f64) * t;
        let z_top = ((step + 1) as f64) * r;
        let z_bot = (step as f64) * r;
        profile.push(Vec2(x0, z_top));
        if step > 0 {
            profile.push(Vec2(x0, z_bot));
        }
    }

    // Extrude 2D (x, z) profile by width along +Z, then rotate +90° around X so local Y -> +Z and Z -> -Y,
    // shift Y by +width so stair occupies [0, total_run] x [0, width] x [0, total_rise].
    let raw = pad_polygon(&profile, spec.width_mm, false)?;
    let upright = rotate_mesh(raw, Vec3(1.0, 0.0, 0.0), 90.0)?;
    let shifted = translate_mesh(upright, 0.0, spec.width_mm, 0.0);
    let oriented = if spec.direction_deg.abs() > 1e-9 {
        rotate_mesh(shifted, Vec3(0.0, 0.0, 1.0), spec.direction_deg)?
    } else {
        shifted
    };
    let placed = translate_mesh(oriented, spec.origin.0, spec.origin.1, spec.origin.2);

    let vol_m3 = analyze_mesh(&placed).volume * 1e-9;
    let metrics = BuiltStairsMetrics {
        id: spec.id.clone(),
        riser_height_mm: r,
        tread_depth_mm: t,
        total_run_mm: total_run,
        blondel_mm: 2.0 * r + t,
        slope_deg: slope_rad.to_degrees(),
        volume_m3: vol_m3,
    };
    Ok((placed, metrics))
}

/// Build a single watertight rectangular structural member from `p1` to `p2` in the XZ plane
/// (extruded by `width_y` out-of-plane along Y, depth `depth_in_plane` perpendicular to axis in XZ).
fn build_truss_member_prism(
    p1: Vec2,
    p2: Vec2,
    depth_in_plane: f64,
    width_y: f64,
    y_center: f64,
) -> CadResult<(TriangleMesh, f64)> {
    let dx = p2.0 - p1.0;
    let dz = p2.1 - p1.1;
    let len = (dx * dx + dz * dz).sqrt();
    if len <= 1e-6 {
        return Err(CadError::InvalidGeometry(
            "degenerate zero-length roof truss member".to_string(),
        ));
    }
    let nx = -dz / len;
    let nz = dx / len;
    let hd = 0.5 * depth_in_plane;
    let quad_xz = vec![
        Vec2(p1.0 - nx * hd, p1.1 - nz * hd),
        Vec2(p2.0 - nx * hd, p2.1 - nz * hd),
        Vec2(p2.0 + nx * hd, p2.1 + nz * hd),
        Vec2(p1.0 + nx * hd, p1.1 + nz * hd),
    ];
    let raw = pad_polygon(&quad_xz, width_y, true)?;
    let upright = rotate_mesh(raw, Vec3(1.0, 0.0, 0.0), 90.0)?;
    let placed = translate_mesh(upright, 0.0, y_center, 0.0);
    Ok((placed, len))
}

/// Build watertight 3D gabled roof truss array and return `(mesh, total_linear_m, volume_m3)`.
fn build_roof_trusses_mesh(spec: &ArchRoofTrussSpec) -> CadResult<(TriangleMesh, f64, f64)> {
    spec.validate()?;
    let s = spec.span_mm;
    let h = spec.ridge_height_mm;
    let d = spec.chord_depth_mm;
    let w = spec.chord_width_mm;

    let mut members_2d: Vec<(Vec2, Vec2)> = vec![
        (Vec2(0.0, 0.0), Vec2(s, 0.0)),         // bottom tie chord
        (Vec2(0.0, 0.0), Vec2(0.5 * s, h)),     // left rafter
        (Vec2(0.5 * s, h), Vec2(s, 0.0)),       // right rafter
        (Vec2(0.5 * s, 0.0), Vec2(0.5 * s, h)), // central king-post
    ];
    if spec.include_webs {
        members_2d.push((Vec2(0.5 * s, 0.0), Vec2(0.25 * s, 0.5 * h)));
        members_2d.push((Vec2(0.5 * s, 0.0), Vec2(0.75 * s, 0.5 * h)));
    }

    let mut combined = TriangleMesh::empty();
    let mut total_linear_mm = 0.0f64;

    for idx in 0..spec.truss_count {
        let y_pos = if spec.truss_count == 1 {
            0.0
        } else {
            spec.building_length_mm * (idx as f64) / ((spec.truss_count - 1) as f64)
        };
        for &(p1, p2) in &members_2d {
            let (m, len) = build_truss_member_prism(p1, p2, d, w, y_pos)?;
            combined.append(&m);
            total_linear_mm += len;
        }
    }

    let oriented = if spec.direction_deg.abs() > 1e-9 {
        rotate_mesh(combined, Vec3(0.0, 0.0, 1.0), spec.direction_deg)?
    } else {
        combined
    };
    let placed = translate_mesh(oriented, spec.origin.0, spec.origin.1, spec.origin.2);
    let vol_m3 = analyze_mesh(&placed).volume * 1e-9;
    Ok((placed, total_linear_mm * 1e-3, vol_m3))
}

/// Build a complete parametric Architectural BIM building (watertight 3D solid + floorplan data + BOM).
pub fn build_arch_building(spec: &ArchBuildingSpec) -> CadResult<ArchBuildResult> {
    if spec.walls.is_empty()
        && spec.slabs.is_empty()
        && spec.stairs.is_empty()
        && spec.roof_trusses.is_empty()
    {
        return Err(CadError::InvalidParameter {
            name: "building".to_string(),
            reason: "building must contain at least one wall, slab, stair, or roof truss"
                .to_string(),
        });
    }
    if spec.walls.len() > MAX_ARCH_WALLS {
        return Err(CadError::InvalidParameter {
            name: "walls".to_string(),
            reason: format!(
                "wall count {} exceeds limit {MAX_ARCH_WALLS}",
                spec.walls.len()
            ),
        });
    }
    if spec.openings.len() > MAX_ARCH_OPENINGS {
        return Err(CadError::InvalidParameter {
            name: "openings".to_string(),
            reason: format!(
                "opening count {} exceeds limit {MAX_ARCH_OPENINGS}",
                spec.openings.len()
            ),
        });
    }

    // Validate walls and index by ID
    let mut wall_index: BTreeMap<String, usize> = BTreeMap::new();
    for (idx, w) in spec.walls.iter().enumerate() {
        if w.id.trim().is_empty() {
            return Err(CadError::InvalidParameter {
                name: "wall.id".to_string(),
                reason: "wall ID must not be empty".to_string(),
            });
        }
        if !w.start.is_finite() || !w.end.is_finite() || !w.base_z_mm.is_finite() {
            return Err(CadError::InvalidParameter {
                name: format!("wall.{}", w.id),
                reason: "wall coordinates must be finite".to_string(),
            });
        }
        validate_pos(&format!("wall.{}.thickness_mm", w.id), w.thickness_mm)?;
        validate_pos(&format!("wall.{}.height_mm", w.id), w.height_mm)?;
        if wall_index.insert(w.id.clone(), idx).is_some() {
            return Err(CadError::InvalidParameter {
                name: "wall.id".to_string(),
                reason: format!("duplicate wall ID `{}`", w.id),
            });
        }
    }

    // Group openings by parent wall
    let mut openings_by_wall: BTreeMap<usize, Vec<&ArchOpeningSpec>> = BTreeMap::new();
    let mut door_count = 0usize;
    let mut window_count = 0usize;
    for op in &spec.openings {
        let &wi = wall_index.get(&op.wall_id).ok_or_else(|| {
            CadError::NodeNotFound(format!(
                "opening `{}` references unknown wall `{}`",
                op.id, op.wall_id
            ))
        })?;
        match op.kind {
            ArchOpeningKind::Door => door_count += 1,
            ArchOpeningKind::Window => window_count += 1,
        }
        openings_by_wall.entry(wi).or_default().push(op);
    }

    let quads = compute_mitered_wall_quads(&spec.walls)?;
    let mut building_mesh = TriangleMesh::empty();
    let mut wall_plans = Vec::with_capacity(spec.walls.len());
    let mut volume_by_material: BTreeMap<String, f64> = BTreeMap::new();

    let mut gross_wall_area_m2 = 0.0f64;
    let mut openings_area_m2 = 0.0f64;
    let mut wall_volume_m3 = 0.0f64;

    for (idx, w) in spec.walls.iter().enumerate() {
        let quad = quads
            .get(idx)
            .copied()
            .ok_or_else(|| CadError::InvalidGeometry("missing wall quad".to_string()))?;
        let ops = openings_by_wall.get(&idx).map(Vec::as_slice).unwrap_or(&[]);
        let (wall_mesh, gross_m2, ops_m2) = build_wall_mesh_with_openings(w, quad, ops)?;
        let vol_m3 = analyze_mesh(&wall_mesh).volume * 1e-9;
        building_mesh.append(&wall_mesh);

        let len = Vec2(w.end.0 - w.start.0, w.end.1 - w.start.1).norm();
        gross_wall_area_m2 += gross_m2;
        openings_area_m2 += ops_m2;
        wall_volume_m3 += vol_m3;
        *volume_by_material
            .entry(w.material.to_lowercase())
            .or_insert(0.0) += vol_m3;

        wall_plans.push(BuiltWallPlan {
            id: w.id.clone(),
            start: w.start,
            end: w.end,
            length_mm: len,
            thickness_mm: w.thickness_mm,
            height_mm: w.height_mm,
            quad_ccw: quad,
            gross_area_m2: gross_m2,
            openings_area_m2: ops_m2,
            net_area_m2: (gross_m2 - ops_m2).max(0.0),
            net_volume_m3: vol_m3,
            material: w.material.clone(),
        });
    }

    // Build slabs
    let mut floor_area_m2 = 0.0f64;
    let mut slab_volume_m3 = 0.0f64;
    for slab in &spec.slabs {
        validate_pos(&format!("slab.{}.thickness_mm", slab.id), slab.thickness_mm)?;
        if !slab.base_z_mm.is_finite() {
            return Err(CadError::InvalidParameter {
                name: format!("slab.{}.base_z_mm", slab.id),
                reason: "must be finite".to_string(),
            });
        }
        let area_mm2 = polygon_signed_area_2d(&slab.footprint).abs();
        if !area_mm2.is_finite() || area_mm2 <= 1e-3 {
            return Err(CadError::InvalidProfile(format!(
                "slab `{}` footprint has zero or invalid area",
                slab.id
            )));
        }
        let raw = pad_polygon(&slab.footprint, slab.thickness_mm, false)?;
        let placed = translate_mesh(raw, 0.0, 0.0, slab.base_z_mm);
        let vol_m3 = analyze_mesh(&placed).volume * 1e-9;
        building_mesh.append(&placed);

        floor_area_m2 += area_mm2 * 1e-6;
        slab_volume_m3 += vol_m3;
        *volume_by_material
            .entry(slab.material.to_lowercase())
            .or_insert(0.0) += vol_m3;
    }

    // Build stairs
    let mut stairs_metrics = Vec::with_capacity(spec.stairs.len());
    let mut stairs_volume_m3 = 0.0f64;
    for st in &spec.stairs {
        let (st_mesh, metrics) = build_stairs_mesh(st)?;
        building_mesh.append(&st_mesh);
        stairs_volume_m3 += metrics.volume_m3;
        *volume_by_material
            .entry(st.material.to_lowercase())
            .or_insert(0.0) += metrics.volume_m3;
        stairs_metrics.push(metrics);
    }

    // Build roof trusses
    let mut roof_truss_volume_m3 = 0.0f64;
    let mut roof_truss_linear_m = 0.0f64;
    let mut total_truss_count = 0usize;
    for rt in &spec.roof_trusses {
        let (rt_mesh, lin_m, vol_m3) = build_roof_trusses_mesh(rt)?;
        building_mesh.append(&rt_mesh);
        roof_truss_linear_m += lin_m;
        roof_truss_volume_m3 += vol_m3;
        total_truss_count += rt.truss_count;
        *volume_by_material
            .entry(rt.material.to_lowercase())
            .or_insert(0.0) += vol_m3;
    }

    let mesh_metrics = analyze_mesh(&building_mesh);
    let total_concrete_volume_m3: f64 = volume_by_material
        .iter()
        .filter(|(mat, _)| mat.contains("concrete"))
        .map(|(_, &v)| v)
        .sum();
    let total_building_volume_m3 = mesh_metrics.volume * 1e-9;

    let bom = ArchBomReport {
        building_name: spec.name.clone(),
        wall_count: spec.walls.len(),
        door_count,
        window_count,
        slab_count: spec.slabs.len(),
        stair_count: spec.stairs.len(),
        roof_truss_count: total_truss_count,
        gross_wall_area_m2,
        openings_area_m2,
        net_wall_area_m2: (gross_wall_area_m2 - openings_area_m2).max(0.0),
        floor_area_m2,
        wall_volume_m3,
        slab_volume_m3,
        stairs_volume_m3,
        roof_truss_volume_m3,
        roof_truss_linear_m,
        total_concrete_volume_m3,
        total_building_volume_m3,
        volume_by_material_m3: volume_by_material,
    };

    Ok(ArchBuildResult {
        spec: spec.clone(),
        mesh: building_mesh,
        mesh_metrics,
        wall_plans,
        stairs_metrics,
        bom,
    })
}

/// Export a dimensioned 2D architectural floorplan SVG (walls, door swings, windows, stairs,
/// room labels, millimeter dimension chains, and BIM take-off title block).
pub fn export_arch_floorplan_svg(result: &ArchBuildResult, title: &str) -> String {
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;

    let mut include_pt = |p: Vec2| {
        min_x = min_x.min(p.0);
        min_y = min_y.min(p.1);
        max_x = max_x.max(p.0);
        max_y = max_y.max(p.1);
    };

    for wp in &result.wall_plans {
        for &p in &wp.quad_ccw {
            include_pt(p);
        }
    }
    for sl in &result.spec.slabs {
        for &p in &sl.footprint {
            include_pt(p);
        }
    }
    if !min_x.is_finite() {
        min_x = 0.0;
        min_y = 0.0;
        max_x = 1000.0;
        max_y = 1000.0;
    }

    let span_x = (max_x - min_x).max(100.0);
    let span_y = (max_y - min_y).max(100.0);
    let sheet_w = 297.0f64;
    let sheet_h = 210.0f64;
    let draw_x0 = 24.0f64;
    let draw_y0 = 22.0f64;
    let draw_w = 249.0f64;
    let draw_h = 148.0f64;
    let scale = (draw_w / span_x).min(draw_h / span_y) * 0.88;
    let off_x = draw_x0 + 0.5 * (draw_w - span_x * scale);
    let off_y = draw_y0 + 0.5 * (draw_h - span_y * scale);

    let map_x = |x: f64| -> f64 { off_x + (x - min_x) * scale };
    let map_y = |y: f64| -> f64 { off_y + (max_y - y) * scale };

    let mut svg = String::new();
    svg.push_str(&format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{sheet_w}mm\" height=\"{sheet_h}mm\" viewBox=\"0 0 {sheet_w} {sheet_h}\">\n"
    ));
    svg.push_str(&format!(
        "  <rect x=\"0\" y=\"0\" width=\"{sheet_w}\" height=\"{sheet_h}\" fill=\"#ffffff\"/>\n"
    ));
    svg.push_str("  <rect x=\"6\" y=\"6\" width=\"285\" height=\"198\" fill=\"none\" stroke=\"#111111\" stroke-width=\"0.5\"/>\n");
    svg.push_str("  <g data-view=\"FLOORPLAN\">\n");

    // Floor slab outline
    for sl in &result.spec.slabs {
        let pts: Vec<String> = sl
            .footprint
            .iter()
            .map(|p| format!("{:.2},{:.2}", map_x(p.0), map_y(p.1)))
            .collect();
        svg.push_str(&format!(
            "  <polygon points=\"{}\" fill=\"#f7f8fa\" stroke=\"#9aa4b2\" stroke-width=\"0.25\"/>\n",
            pts.join(" ")
        ));
    }

    // Mitered wall polygons
    let mut wall_map: BTreeMap<&str, &BuiltWallPlan> = BTreeMap::new();
    for wp in &result.wall_plans {
        wall_map.insert(wp.id.as_str(), wp);
        let pts: Vec<String> = wp
            .quad_ccw
            .iter()
            .map(|p| format!("{:.2},{:.2}", map_x(p.0), map_y(p.1)))
            .collect();
        svg.push_str(&format!(
            "  <polygon class=\"visible\" points=\"{}\" fill=\"#cfd6df\" stroke=\"#111827\" stroke-width=\"0.45\"/>\n",
            pts.join(" ")
        ));
    }

    // Door & window symbols
    for op in &result.spec.openings {
        let Some(wp) = wall_map.get(op.wall_id.as_str()) else {
            continue;
        };
        let dir = Vec2(wp.end.0 - wp.start.0, wp.end.1 - wp.start.1);
        let len = dir.norm().max(1e-6);
        let t = Vec2(dir.0 / len, dir.1 / len);
        let n = Vec2(-t.1, t.0);
        let ht = 0.5 * wp.thickness_mm;

        let p0 = Vec2(
            wp.start.0 + t.0 * op.offset_mm,
            wp.start.1 + t.1 * op.offset_mm,
        );
        let p1 = Vec2(p0.0 + t.0 * op.width_mm, p0.1 + t.1 * op.width_mm);
        let q0 = Vec2(p0.0 - n.0 * ht, p0.1 - n.1 * ht);
        let q1 = Vec2(p1.0 - n.0 * ht, p1.1 - n.1 * ht);
        let q2 = Vec2(p1.0 + n.0 * ht, p1.1 + n.1 * ht);
        let q3 = Vec2(p0.0 + n.0 * ht, p0.1 + n.1 * ht);

        // Clear wall fill across opening
        svg.push_str(&format!(
            "  <polygon points=\"{:.2},{:.2} {:.2},{:.2} {:.2},{:.2} {:.2},{:.2}\" fill=\"#ffffff\" stroke=\"none\"/>\n",
            map_x(q0.0), map_y(q0.1),
            map_x(q1.0), map_y(q1.1),
            map_x(q2.0), map_y(q2.1),
            map_x(q3.0), map_y(q3.1)
        ));

        match op.kind {
            ArchOpeningKind::Door => {
                // Door leaf swung 90 deg inward (+n) + dashed quarter-circle swing arc
                let hinge = Vec2(p0.0 + n.0 * ht, p0.1 + n.1 * ht);
                let latch_closed = Vec2(p1.0 + n.0 * ht, p1.1 + n.1 * ht);
                let latch_open = Vec2(hinge.0 + n.0 * op.width_mm, hinge.1 + n.1 * op.width_mm);
                let r_svg = op.width_mm * scale;
                svg.push_str(&format!(
                    "  <line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\" stroke=\"#b45309\" stroke-width=\"0.55\"/>\n",
                    map_x(hinge.0), map_y(hinge.1),
                    map_x(latch_open.0), map_y(latch_open.1)
                ));
                svg.push_str(&format!(
                    "  <path d=\"M {:.2} {:.2} A {:.2} {:.2} 0 0 0 {:.2} {:.2}\" fill=\"none\" stroke=\"#b45309\" stroke-width=\"0.3\" stroke-dasharray=\"1.5,1.2\"/>\n",
                    map_x(latch_closed.0), map_y(latch_closed.1),
                    r_svg, r_svg,
                    map_x(latch_open.0), map_y(latch_open.1)
                ));
            }
            ArchOpeningKind::Window => {
                // Window outer frame & double glazing centerlines
                svg.push_str(&format!(
                    "  <line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\" stroke=\"#0284c7\" stroke-width=\"0.4\"/>\n",
                    map_x(q0.0), map_y(q0.1), map_x(q1.0), map_y(q1.1)
                ));
                svg.push_str(&format!(
                    "  <line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\" stroke=\"#0284c7\" stroke-width=\"0.4\"/>\n",
                    map_x(q3.0), map_y(q3.1), map_x(q2.0), map_y(q2.1)
                ));
                svg.push_str(&format!(
                    "  <line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\" stroke=\"#0369a1\" stroke-width=\"0.55\"/>\n",
                    map_x(p0.0), map_y(p0.1), map_x(p1.0), map_y(p1.1)
                ));
            }
        }
    }

    // Stair tread lines in plan view
    for st in &result.spec.stairs {
        let ang = st.direction_deg.to_radians();
        let dir = Vec2(ang.cos(), ang.sin());
        let perp = Vec2(-dir.1, dir.0);
        for k in 0..=st.num_risers {
            let dist = (k as f64) * st.tread_depth_mm;
            let a = Vec2(st.origin.0 + dir.0 * dist, st.origin.1 + dir.1 * dist);
            let b = Vec2(a.0 + perp.0 * st.width_mm, a.1 + perp.1 * st.width_mm);
            svg.push_str(&format!(
                "  <line x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\" stroke=\"#475569\" stroke-width=\"0.3\"/>\n",
                map_x(a.0), map_y(a.1), map_x(b.0), map_y(b.1)
            ));
        }
    }

    // Room labels
    for rl in &result.spec.room_labels {
        let text = match rl.area_m2 {
            Some(a) => format!("{} ({a:.1} m²)", rl.name),
            None => rl.name.clone(),
        };
        svg.push_str(&format!(
            "  <text x=\"{:.2}\" y=\"{:.2}\" font-family=\"monospace\" font-size=\"3.4\" text-anchor=\"middle\" fill=\"#1e293b\">{}</text>\n",
            map_x(rl.position.0), map_y(rl.position.1), text
        ));
    }

    // Overall millimeter dimension lines (top horizontal & right vertical)
    let dim_top_y = map_y(max_y) - 7.0;
    let x_l = map_x(min_x);
    let x_r = map_x(max_x);
    svg.push_str(&format!(
        "  <line class=\"dim\" x1=\"{x_l:.2}\" y1=\"{dim_top_y:.2}\" x2=\"{x_r:.2}\" y2=\"{dim_top_y:.2}\" stroke=\"#2563eb\" stroke-width=\"0.35\"/>\n"
    ));
    svg.push_str(&format!(
        "  <text x=\"{:.2}\" y=\"{:.2}\" font-family=\"monospace\" font-size=\"3.2\" text-anchor=\"middle\" fill=\"#1d4ed8\">{:.0} mm</text>\n",
        0.5 * (x_l + x_r), dim_top_y - 1.5, span_x
    ));

    let dim_right_x = map_x(max_x) + 7.0;
    let y_t = map_y(max_y);
    let y_b = map_y(min_y);
    svg.push_str(&format!(
        "  <line class=\"dim\" x1=\"{dim_right_x:.2}\" y1=\"{y_t:.2}\" x2=\"{dim_right_x:.2}\" y2=\"{y_b:.2}\" stroke=\"#2563eb\" stroke-width=\"0.35\"/>\n"
    ));
    svg.push_str(&format!(
        "  <text x=\"{:.2}\" y=\"{:.2}\" font-family=\"monospace\" font-size=\"3.2\" fill=\"#1d4ed8\">{:.0} mm</text>\n",
        dim_right_x + 1.5, 0.5 * (y_t + y_b), span_y
    ));
    svg.push_str("  </g>\n");

    // Engineering Arch BIM Title Block & Take-Off BOM
    svg.push_str("  <g data-titleblock=\"ISO-A4\">\n");
    svg.push_str("  <rect x=\"6\" y=\"178\" width=\"285\" height=\"26\" fill=\"#f8fafc\" stroke=\"#111111\" stroke-width=\"0.4\"/>\n");
    svg.push_str(&format!(
        "  <text x=\"10\" y=\"186\" font-family=\"monospace\" font-size=\"4.2\" font-weight=\"bold\" fill=\"#0f172a\">{title} — ARCH BIM FLOORPLAN (ISO A4)</text>\n"
    ));
    svg.push_str(&format!(
        "  <text x=\"10\" y=\"193\" font-family=\"monospace\" font-size=\"3.0\" fill=\"#334155\">Walls: {} | Doors: {} | Windows: {} | Net Wall Area: {:.2} m² | Floor Area: {:.2} m²</text>\n",
        result.bom.wall_count,
        result.bom.door_count,
        result.bom.window_count,
        result.bom.net_wall_area_m2,
        result.bom.floor_area_m2
    ));
    svg.push_str(&format!(
        "  <text x=\"10\" y=\"199\" font-family=\"monospace\" font-size=\"3.0\" fill=\"#334155\">Concrete Volume: {:.3} m³ | Total Building Volume: {:.3} m³ | Units: mm</text>\n",
        result.bom.total_concrete_volume_m3, result.bom.total_building_volume_m3
    ));
    svg.push_str("  </g>\n");
    svg.push_str("</svg>\n");
    svg
}

/// Export a layered AutoCAD DXF R12 2D architectural floorplan (`WALLS`, `DOORS`, `WINDOWS`, `STAIRS`, `DIMENSIONS`).
pub fn export_arch_floorplan_dxf(result: &ArchBuildResult) -> String {
    let mut dxf = String::new();
    dxf.push_str("0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n0\nENDSEC\n");
    dxf.push_str("0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLAYER\n70\n5\n");
    for (name, color) in [
        ("WALLS", 7),
        ("DOORS", 3),
        ("WINDOWS", 5),
        ("STAIRS", 8),
        ("DIMENSIONS", 1),
    ] {
        dxf.push_str(&format!(
            "0\nLAYER\n2\n{name}\n70\n0\n62\n{color}\n6\nCONTINUOUS\n"
        ));
    }
    dxf.push_str("0\nENDTAB\n0\nENDSEC\n");
    dxf.push_str("0\nSECTION\n2\nENTITIES\n");

    let emit_line = |out: &mut String, layer: &str, a: Vec2, b: Vec2| {
        out.push_str(&format!(
            "0\nLINE\n8\n{layer}\n10\n{:.4}\n20\n{:.4}\n30\n0.0\n11\n{:.4}\n21\n{:.4}\n31\n0.0\n",
            a.0, a.1, b.0, b.1
        ));
    };

    let mut wall_map: BTreeMap<&str, &BuiltWallPlan> = BTreeMap::new();
    for wp in &result.wall_plans {
        wall_map.insert(wp.id.as_str(), wp);
        for i in 0..4 {
            let a = wp.quad_ccw[i];
            let b = wp.quad_ccw[(i + 1) % 4];
            emit_line(&mut dxf, "WALLS", a, b);
        }
    }

    for op in &result.spec.openings {
        let Some(wp) = wall_map.get(op.wall_id.as_str()) else {
            continue;
        };
        let dir = Vec2(wp.end.0 - wp.start.0, wp.end.1 - wp.start.1);
        let len = dir.norm().max(1e-6);
        let t = Vec2(dir.0 / len, dir.1 / len);
        let n = Vec2(-t.1, t.0);
        let ht = 0.5 * wp.thickness_mm;

        let p0 = Vec2(
            wp.start.0 + t.0 * op.offset_mm,
            wp.start.1 + t.1 * op.offset_mm,
        );
        let p1 = Vec2(p0.0 + t.0 * op.width_mm, p0.1 + t.1 * op.width_mm);

        match op.kind {
            ArchOpeningKind::Door => {
                let hinge = Vec2(p0.0 + n.0 * ht, p0.1 + n.1 * ht);
                let latch_open = Vec2(hinge.0 + n.0 * op.width_mm, hinge.1 + n.1 * op.width_mm);
                emit_line(&mut dxf, "DOORS", hinge, latch_open);
                let start_ang = t.1.atan2(t.0).to_degrees().rem_euclid(360.0);
                let end_ang = (start_ang + 90.0).rem_euclid(360.0);
                dxf.push_str(&format!(
                    "0\nARC\n8\nDOORS\n10\n{:.4}\n20\n{:.4}\n30\n0.0\n40\n{:.4}\n50\n{:.4}\n51\n{:.4}\n",
                    hinge.0, hinge.1, op.width_mm, start_ang, end_ang
                ));
            }
            ArchOpeningKind::Window => {
                emit_line(&mut dxf, "WINDOWS", p0, p1);
                emit_line(
                    &mut dxf,
                    "WINDOWS",
                    Vec2(p0.0 - n.0 * ht, p0.1 - n.1 * ht),
                    Vec2(p1.0 - n.0 * ht, p1.1 - n.1 * ht),
                );
                emit_line(
                    &mut dxf,
                    "WINDOWS",
                    Vec2(p0.0 + n.0 * ht, p0.1 + n.1 * ht),
                    Vec2(p1.0 + n.0 * ht, p1.1 + n.1 * ht),
                );
            }
        }
    }

    for st in &result.spec.stairs {
        let ang = st.direction_deg.to_radians();
        let dir = Vec2(ang.cos(), ang.sin());
        let perp = Vec2(-dir.1, dir.0);
        for k in 0..=st.num_risers {
            let dist = (k as f64) * st.tread_depth_mm;
            let a = Vec2(st.origin.0 + dir.0 * dist, st.origin.1 + dir.1 * dist);
            let b = Vec2(a.0 + perp.0 * st.width_mm, a.1 + perp.1 * st.width_mm);
            emit_line(&mut dxf, "STAIRS", a, b);
        }
    }

    // Centerline dimension reference lines
    for wp in &result.wall_plans {
        emit_line(&mut dxf, "DIMENSIONS", wp.start, wp.end);
    }

    dxf.push_str("0\nENDSEC\n0\nEOF\n");
    dxf
}

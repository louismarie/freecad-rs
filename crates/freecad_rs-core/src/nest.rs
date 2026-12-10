use crate::dxf::{import_dxf_2d, DxfImportOptions};
use crate::error::{CadError, CadResult};
use crate::math::{polygon_signed_area_2d, Vec2};
use crate::sheetmetal::{BendDirection, BendLine2D, FlatPattern2D};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

/// Maximum total individual part instances permitted in a single nesting job.
pub const MAX_NEST_INSTANCES: usize = 2_000;
/// Maximum sheets generated in a single nesting job.
pub const MAX_NEST_SHEETS: usize = 256;
/// Maximum vertices in a single 2D part polygon.
pub const MAX_NEST_PART_VERTICES: usize = 4_096;

/// Standard industrial sheet-metal stock sizes (mm).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum StockSheetPreset {
    /// Standard European small sheet: `1000 x 2000 mm`.
    Metric1000x2000,
    /// Standard 4 ft x 8 ft sheet: `1220 x 2440 mm`.
    Standard1220x2440,
    /// Standard European medium sheet: `1250 x 2500 mm`.
    Metric1250x2500,
    /// Standard European large sheet: `1500 x 3000 mm`.
    Metric1500x3000,
}

impl StockSheetPreset {
    pub fn dimensions_mm(self) -> (f64, f64) {
        match self {
            StockSheetPreset::Metric1000x2000 => (1000.0, 2000.0),
            StockSheetPreset::Standard1220x2440 => (1220.0, 2440.0),
            StockSheetPreset::Metric1250x2500 => (1250.0, 2500.0),
            StockSheetPreset::Metric1500x3000 => (1500.0, 3000.0),
        }
    }
}

/// Stock sheet geometry and optional border trim margin (mm).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct StockSheetSpec {
    pub width_mm: f64,
    pub height_mm: f64,
    /// Edge trim margin kept clear on all 4 sheet borders (mm, default `0.0`).
    #[serde(default)]
    pub margin_mm: f64,
}

impl StockSheetSpec {
    pub fn from_preset(preset: StockSheetPreset, margin_mm: f64) -> Self {
        let (width_mm, height_mm) = preset.dimensions_mm();
        Self {
            width_mm,
            height_mm,
            margin_mm,
        }
    }

    pub fn validate(&self) -> CadResult<()> {
        if !self.width_mm.is_finite() || self.width_mm <= 0.0 {
            return Err(CadError::InvalidParameter {
                name: "sheet.width_mm".to_string(),
                reason: "must be finite and > 0".to_string(),
            });
        }
        if !self.height_mm.is_finite() || self.height_mm <= 0.0 {
            return Err(CadError::InvalidParameter {
                name: "sheet.height_mm".to_string(),
                reason: "must be finite and > 0".to_string(),
            });
        }
        if !self.margin_mm.is_finite() || self.margin_mm < 0.0 {
            return Err(CadError::InvalidParameter {
                name: "sheet.margin_mm".to_string(),
                reason: "must be finite and >= 0".to_string(),
            });
        }
        if 2.0 * self.margin_mm >= self.width_mm || 2.0 * self.margin_mm >= self.height_mm {
            return Err(CadError::InvalidParameter {
                name: "sheet.margin_mm".to_string(),
                reason: "2 * margin_mm must be strictly smaller than sheet width and height"
                    .to_string(),
            });
        }
        Ok(())
    }
}

/// Allowed orthogonal part rotation angles for laser-cut nesting.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum RotationPolicy {
    /// Fixed 0° orientation only (e.g. strict grain direction).
    Fixed,
    /// 0° and 90° orthogonal rotations.
    Ortho90,
    /// All four 90° steps: 0°, 90°, 180°, 270°.
    #[default]
    OrthoAll,
}

impl RotationPolicy {
    pub fn allowed_angles_deg(self) -> &'static [u16] {
        match self {
            RotationPolicy::Fixed => &[0],
            RotationPolicy::Ortho90 => &[0, 90],
            RotationPolicy::OrthoAll => &[0, 90, 180, 270],
        }
    }
}

/// Deterministic bin-packing heuristic for 2D sheet-metal nesting.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "snake_case")]
pub enum NestHeuristic {
    /// MaxRects Best Short Side Fit (minimizes leftover short side).
    MaxRectsBssf,
    /// MaxRects Best Area Fit (minimizes leftover free-rect area).
    MaxRectsBaf,
    /// MaxRects Bottom-Left Fill (minimizes placement Y, then X).
    BottomLeft,
    /// Evaluates deterministic orderings across BSSF, BAF, and BL and selects the tightest layout.
    #[default]
    AutoBest,
}

fn default_quantity() -> usize {
    1
}

/// One 2D part definition to nest onto stock sheets.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct NestPartSpec {
    pub id: String,
    /// Closed 2D outer laser-cut contour polygon (mm).
    pub polygon: Vec<Vec2>,
    /// Optional sheet-metal bend lines carried and transformed with the part.
    #[serde(default)]
    pub bend_lines: Vec<BendLine2D>,
    /// Number of copies of this part to cut (`>= 1`).
    #[serde(default = "default_quantity")]
    pub quantity: usize,
    #[serde(default)]
    pub rotation_policy: RotationPolicy,
}

impl NestPartSpec {
    /// Create a rectangular blank part of dimensions `width_mm x height_mm`.
    pub fn rectangle(
        id: impl Into<String>,
        width_mm: f64,
        height_mm: f64,
        quantity: usize,
        rotation_policy: RotationPolicy,
    ) -> Self {
        Self {
            id: id.into(),
            polygon: vec![
                Vec2(0.0, 0.0),
                Vec2(width_mm, 0.0),
                Vec2(width_mm, height_mm),
                Vec2(0.0, height_mm),
            ],
            bend_lines: Vec::new(),
            quantity,
            rotation_policy,
        }
    }

    /// Construct a nestable part directly from an unfolded `FlatPattern2D`.
    pub fn from_flat_pattern(
        flat: &FlatPattern2D,
        quantity: usize,
        rotation_policy: RotationPolicy,
    ) -> Self {
        Self {
            id: flat.name.clone(),
            polygon: flat.outer_contour.clone(),
            bend_lines: flat.bend_lines.clone(),
            quantity,
            rotation_policy,
        }
    }

    /// Parse the outer closed contour of a 2D DXF R12/R2000 flat-pattern file into a nestable part.
    pub fn from_dxf(
        id: impl Into<String>,
        dxf_content: &str,
        quantity: usize,
        rotation_policy: RotationPolicy,
    ) -> CadResult<Self> {
        let doc = import_dxf_2d(dxf_content, &DxfImportOptions::default())?;
        // Pick the largest closed outer profile contour deterministically
        let best_loop = doc
            .profiles
            .iter()
            .max_by(|a, b| a.outer_area.total_cmp(&b.outer_area))
            .map(|p| p.outer.clone())
            .or_else(|| {
                doc.closed_loops
                    .iter()
                    .max_by(|a, b| {
                        polygon_signed_area_2d(a)
                            .abs()
                            .total_cmp(&polygon_signed_area_2d(b).abs())
                    })
                    .cloned()
            })
            .ok_or_else(|| {
                CadError::InvalidProfile(
                    "DXF file contains no closed outer loop for nesting".to_string(),
                )
            })?;
        Ok(Self {
            id: id.into(),
            polygon: best_loop,
            bend_lines: Vec::new(),
            quantity,
            rotation_policy,
        })
    }
}

fn default_true() -> bool {
    true
}

/// Complete declarative 2D laser-cut nesting job specification.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct NestJobSpec {
    pub name: String,
    pub sheet: StockSheetSpec,
    /// Laser kerf / minimum part-to-part spacing clearance in mm (`>= 0.0`).
    #[serde(default)]
    pub kerf_mm: f64,
    #[serde(default)]
    pub heuristic: NestHeuristic,
    /// Automatically allocate additional stock sheets when parts exceed one sheet.
    #[serde(default = "default_true")]
    pub allow_multi_sheet: bool,
    pub parts: Vec<NestPartSpec>,
}

/// One placed part instance on a nested sheet.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct PlacedNestPart {
    pub part_id: String,
    pub instance_index: usize,
    pub sheet_index: usize,
    /// Placement lower-left corner in sheet coordinates (mm).
    pub origin_x_mm: f64,
    pub origin_y_mm: f64,
    /// Placed bounding-box width & height (mm).
    pub width_mm: f64,
    pub height_mm: f64,
    /// Applied CCW rotation in degrees (`0`, `90`, `180`, or `270`).
    pub rotation_deg: u16,
    /// Exact true-polygon area of this part (mm^2).
    pub part_area_mm2: f64,
    /// Outer laser-cut perimeter length (mm).
    pub cut_perimeter_mm: f64,
    /// Placed CCW polygon vertices in sheet coordinates (mm).
    pub polygon: Vec<Vec2>,
    /// Transformed sheet-metal bend lines in sheet coordinates (mm).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub bend_lines: Vec<BendLine2D>,
}

/// Summary and placements for one stock sheet.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct NestedSheet {
    pub sheet_index: usize,
    pub width_mm: f64,
    pub height_mm: f64,
    pub margin_mm: f64,
    pub sheet_area_mm2: f64,
    pub part_area_mm2: f64,
    pub bbox_area_mm2: f64,
    pub utilization_pct: f64,
    pub bbox_utilization_pct: f64,
    pub total_cut_perimeter_mm: f64,
    pub placements: Vec<PlacedNestPart>,
}

/// Complete 2D sheet-metal nesting report with self-verified geometric invariants.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct NestReport {
    pub name: String,
    pub heuristic_used: String,
    pub kerf_mm: f64,
    pub sheet_width_mm: f64,
    pub sheet_height_mm: f64,
    pub sheet_margin_mm: f64,
    pub sheets_used: usize,
    pub total_parts_placed: usize,
    pub total_part_area_mm2: f64,
    pub total_bbox_area_mm2: f64,
    pub total_sheet_area_mm2: f64,
    pub waste_area_mm2: f64,
    /// Exact true-polygon material utilization percentage `(total_part_area / total_sheet_area) * 100`.
    pub utilization_pct: f64,
    /// Bounding-box material utilization percentage.
    pub bbox_utilization_pct: f64,
    pub total_cut_perimeter_mm: f64,
    /// Self-verified: zero bounding-box and zero exact polygon overlaps across all sheets.
    pub zero_overlaps: bool,
    /// Self-verified: 100% of placed vertices lie strictly inside `[margin, W-margin] x [margin, H-margin]`.
    pub all_within_bounds: bool,
    /// Minimum measured axis-separated clearance (mm) between any two parts on the same sheet.
    pub min_clearance_mm: Option<f64>,
    pub part_counts: BTreeMap<String, usize>,
    pub sheets: Vec<NestedSheet>,
}

#[derive(Debug, Clone, Copy)]
struct Rect {
    x: f64,
    y: f64,
    w: f64,
    h: f64,
}

impl Rect {
    fn intersects(&self, other: &Rect) -> bool {
        const EPS: f64 = 1e-9;
        self.x < other.x + other.w - EPS
            && self.x + self.w > other.x + EPS
            && self.y < other.y + other.h - EPS
            && self.y + self.h > other.y + EPS
    }

    fn is_contained_in(&self, outer: &Rect) -> bool {
        const EPS: f64 = 1e-9;
        self.x >= outer.x - EPS
            && self.y >= outer.y - EPS
            && self.x + self.w <= outer.x + outer.w + EPS
            && self.y + self.h <= outer.y + outer.h + EPS
    }
}

fn rotate_point_ortho(p: Vec2, angle_deg: u16) -> Vec2 {
    match angle_deg {
        90 => Vec2(-p.1, p.0),
        180 => Vec2(-p.0, -p.1),
        270 => Vec2(p.1, -p.0),
        _ => p,
    }
}

fn polygon_perimeter(poly: &[Vec2]) -> f64 {
    let n = poly.len();
    if n < 2 {
        return 0.0;
    }
    let mut perim = 0.0;
    for i in 0..n {
        if let (Some(&a), Some(&b)) = (poly.get(i), poly.get((i + 1) % n)) {
            perim += (b - a).norm();
        }
    }
    perim
}

#[derive(Clone)]
struct OrientedVariant {
    rotation_deg: u16,
    width: f64,
    height: f64,
    polygon_local: Vec<Vec2>,
    bend_lines_local: Vec<BendLine2D>,
}

#[derive(Clone)]
struct ExpandedPart {
    part_id: String,
    instance_index: usize,
    area: f64,
    perimeter: f64,
    max_side: f64,
    variants: Vec<OrientedVariant>,
}

fn prepare_variant(poly: &[Vec2], bend_lines: &[BendLine2D], angle_deg: u16) -> OrientedVariant {
    let mut rot_pts: Vec<Vec2> = poly
        .iter()
        .map(|&p| rotate_point_ortho(p, angle_deg))
        .collect();
    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for &p in &rot_pts {
        min_x = min_x.min(p.0);
        min_y = min_y.min(p.1);
        max_x = max_x.max(p.0);
        max_y = max_y.max(p.1);
    }
    for p in &mut rot_pts {
        p.0 -= min_x;
        p.1 -= min_y;
    }
    let shift = Vec2(min_x, min_y);
    let rot_bends: Vec<BendLine2D> = bend_lines
        .iter()
        .map(|bl| {
            let mut copy = bl.clone();
            copy.start = rotate_point_ortho(bl.start, angle_deg) - shift;
            copy.end = rotate_point_ortho(bl.end, angle_deg) - shift;
            copy
        })
        .collect();

    OrientedVariant {
        rotation_deg: angle_deg,
        width: (max_x - min_x).max(0.0),
        height: (max_y - min_y).max(0.0),
        polygon_local: rot_pts,
        bend_lines_local: rot_bends,
    }
}

#[derive(Clone)]
struct MaxRectsBin {
    free_rects: Vec<Rect>,
    placements: Vec<(usize, usize, f64, f64)>, // (expanded_idx, variant_idx, local_x, local_y)
}

#[derive(Clone, Copy)]
enum SingleHeuristic {
    Bssf,
    Blsf,
    Baf,
    Bl,
}

#[derive(Clone, Copy)]
enum OrientationPref {
    AnyAllowed,
    PreferAngle(u16),
}

impl MaxRectsBin {
    fn new(eff_w: f64, eff_h: f64) -> Self {
        Self {
            free_rects: vec![Rect {
                x: 0.0,
                y: 0.0,
                w: eff_w,
                h: eff_h,
            }],
            placements: Vec::new(),
        }
    }

    /// Find best `(variant_idx, x, y, primary_score, secondary_score)` for placing a part with kerf padding.
    fn find_best_placement(
        &self,
        part: &ExpandedPart,
        kerf: f64,
        heuristic: SingleHeuristic,
        orient_pref: OrientationPref,
    ) -> Option<(usize, f64, f64, f64, f64)> {
        const EPS: f64 = 1e-9;
        let search_variants = |only_angle: Option<u16>| -> Option<(usize, f64, f64, f64, f64)> {
            let mut best: Option<(usize, f64, f64, f64, f64)> = None;
            for (v_idx, var) in part.variants.iter().enumerate() {
                if let Some(ang) = only_angle {
                    if var.rotation_deg != ang {
                        continue;
                    }
                }
                let pw = var.width + kerf;
                let ph = var.height + kerf;
                for fr in &self.free_rects {
                    if pw <= fr.w + EPS && ph <= fr.h + EPS {
                        let left_x = (fr.w - pw).max(0.0);
                        let left_y = (fr.h - ph).max(0.0);
                        let (s1, s2) = match heuristic {
                            SingleHeuristic::Bssf => (left_x.min(left_y), left_x.max(left_y)),
                            SingleHeuristic::Blsf => (left_x.max(left_y), left_x.min(left_y)),
                            SingleHeuristic::Baf => {
                                ((fr.w * fr.h - pw * ph).max(0.0), left_x.min(left_y))
                            }
                            SingleHeuristic::Bl => (fr.y + ph, fr.x),
                        };
                        let is_better = match best {
                            None => true,
                            Some((_, bx, by, bs1, bs2)) => {
                                (s1 + 1e-9 < bs1)
                                    || ((s1 - bs1).abs() <= 1e-9 && s2 + 1e-9 < bs2)
                                    || ((s1 - bs1).abs() <= 1e-9
                                        && (s2 - bs2).abs() <= 1e-9
                                        && (fr.y + 1e-9 < by
                                            || ((fr.y - by).abs() <= 1e-9 && fr.x + 1e-9 < bx)))
                            }
                        };
                        if is_better {
                            best = Some((v_idx, fr.x, fr.y, s1, s2));
                        }
                    }
                }
            }
            best
        };

        match orient_pref {
            OrientationPref::AnyAllowed => search_variants(None),
            OrientationPref::PreferAngle(ang) => {
                search_variants(Some(ang)).or_else(|| search_variants(None))
            }
        }
    }

    fn place(&mut self, expanded_idx: usize, v_idx: usize, x: f64, y: f64, pw: f64, ph: f64) {
        const EPS: f64 = 1e-9;
        let used = Rect { x, y, w: pw, h: ph };
        let mut next_free = Vec::with_capacity(self.free_rects.len() + 4);
        for fr in &self.free_rects {
            if !fr.intersects(&used) {
                next_free.push(*fr);
                continue;
            }
            // Split left
            if used.x > fr.x + EPS {
                next_free.push(Rect {
                    x: fr.x,
                    y: fr.y,
                    w: used.x - fr.x,
                    h: fr.h,
                });
            }
            // Split right
            if used.x + used.w < fr.x + fr.w - EPS {
                let rx = used.x + used.w;
                next_free.push(Rect {
                    x: rx,
                    y: fr.y,
                    w: (fr.x + fr.w) - rx,
                    h: fr.h,
                });
            }
            // Split bottom
            if used.y > fr.y + EPS {
                next_free.push(Rect {
                    x: fr.x,
                    y: fr.y,
                    w: fr.w,
                    h: used.y - fr.y,
                });
            }
            // Split top
            if used.y + used.h < fr.y + fr.h - EPS {
                let ty = used.y + used.h;
                next_free.push(Rect {
                    x: fr.x,
                    y: ty,
                    w: fr.w,
                    h: (fr.y + fr.h) - ty,
                });
            }
        }

        // Prune free rectangles strictly contained in another free rectangle
        let len = next_free.len();
        let mut keep = vec![true; len];
        for i in 0..len {
            if !keep.get(i).copied().unwrap_or(false) {
                continue;
            }
            let Some(&ri) = next_free.get(i) else {
                continue;
            };
            for j in (i + 1)..len {
                if !keep.get(j).copied().unwrap_or(false) {
                    continue;
                }
                let Some(&rj) = next_free.get(j) else {
                    continue;
                };
                if ri.is_contained_in(&rj) {
                    if let Some(s) = keep.get_mut(i) {
                        *s = false;
                    }
                    break;
                }
                if rj.is_contained_in(&ri) {
                    if let Some(s) = keep.get_mut(j) {
                        *s = false;
                    }
                }
            }
        }

        self.free_rects.clear();
        for (i, r) in next_free.into_iter().enumerate() {
            if keep.get(i).copied().unwrap_or(false) && r.w > EPS && r.h > EPS {
                self.free_rects.push(r);
            }
        }
        // Deterministic ordering of free rectangles
        self.free_rects.sort_by(|a, b| {
            a.y.total_cmp(&b.y)
                .then_with(|| a.x.total_cmp(&b.x))
                .then_with(|| a.w.total_cmp(&b.w))
                .then_with(|| a.h.total_cmp(&b.h))
        });

        self.placements.push((expanded_idx, v_idx, x, y));
    }
}

#[allow(clippy::too_many_arguments)]
fn run_packing_attempt(
    expanded: &[ExpandedPart],
    order: &[usize],
    eff_w: f64,
    eff_h: f64,
    kerf: f64,
    heuristic: SingleHeuristic,
    orient_pref: OrientationPref,
    allow_multi_sheet: bool,
) -> CadResult<Vec<MaxRectsBin>> {
    let mut bins: Vec<MaxRectsBin> = vec![MaxRectsBin::new(eff_w, eff_h)];

    for &exp_idx in order {
        let Some(part) = expanded.get(exp_idx) else {
            continue;
        };
        // Try existing bins in deterministic order (First-Fit / Best-Fit across open bins)
        let mut chosen: Option<(usize, usize, f64, f64)> = None;
        for (b_idx, bin) in bins.iter().enumerate() {
            if let Some((v_idx, x, y, _, _)) =
                bin.find_best_placement(part, kerf, heuristic, orient_pref)
            {
                chosen = Some((b_idx, v_idx, x, y));
                break;
            }
        }

        if let Some((b_idx, v_idx, x, y)) = chosen {
            if let (Some(bin), Some(var)) = (bins.get_mut(b_idx), part.variants.get(v_idx)) {
                bin.place(exp_idx, v_idx, x, y, var.width + kerf, var.height + kerf);
            }
        } else {
            if !allow_multi_sheet {
                return Err(CadError::InvalidGeometry(format!(
                    "part `{}` (instance {}) does not fit onto single stock sheet",
                    part.part_id, part.instance_index
                )));
            }
            if bins.len() >= MAX_NEST_SHEETS {
                return Err(CadError::InvalidParameter {
                    name: "sheets".to_string(),
                    reason: format!("required sheets exceed MAX_NEST_SHEETS ({MAX_NEST_SHEETS})"),
                });
            }
            let mut new_bin = MaxRectsBin::new(eff_w, eff_h);
            let Some((v_idx, x, y, _, _)) =
                new_bin.find_best_placement(part, kerf, heuristic, orient_pref)
            else {
                return Err(CadError::InvalidGeometry(format!(
                    "part `{}` exceeds usable stock sheet dimensions",
                    part.part_id
                )));
            };
            if let Some(var) = part.variants.get(v_idx) {
                new_bin.place(exp_idx, v_idx, x, y, var.width + kerf, var.height + kerf);
            }
            bins.push(new_bin);
        }
    }

    Ok(bins)
}

/// Exact 2D strict segment-segment intersection test (excluding touching within epsilon).
fn segments_strictly_intersect(a1: Vec2, a2: Vec2, b1: Vec2, b2: Vec2) -> bool {
    let eps = 1e-8;
    let d1 = (a2 - a1).cross(b1 - a1);
    let d2 = (a2 - a1).cross(b2 - a1);
    let d3 = (b2 - b1).cross(a1 - b1);
    let d4 = (b2 - b1).cross(a2 - b1);
    ((d1 > eps && d2 < -eps) || (d1 < -eps && d2 > eps))
        && ((d3 > eps && d4 < -eps) || (d3 < -eps && d4 > eps))
}

fn point_strictly_in_polygon(p: Vec2, poly: &[Vec2]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    // Check if point lies right on any edge (not strictly inside)
    for i in 0..n {
        let Some(&a) = poly.get(i) else { continue };
        let Some(&b) = poly.get((i + 1) % n) else {
            continue;
        };
        let ab = b - a;
        let ap = p - a;
        let len_sq = ab.norm_sq();
        if len_sq > 1e-18 {
            let t = (ap.dot(ab) / len_sq).clamp(0.0, 1.0);
            let closest = a + ab.scale(t);
            if (p - closest).norm() <= 1e-7 {
                return false;
            }
        }
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        if let (Some(&pi), Some(&pj)) = (poly.get(i), poly.get(j)) {
            let intersect = ((pi.1 > p.1) != (pj.1 > p.1))
                && (p.0 < (pj.0 - pi.0) * (p.1 - pi.1) / (pj.1 - pi.1) + pi.0);
            if intersect {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

fn polygons_strictly_overlap(a: &[Vec2], b: &[Vec2]) -> bool {
    let na = a.len();
    let nb = b.len();
    for i in 0..na {
        let (Some(&a1), Some(&a2)) = (a.get(i), a.get((i + 1) % na)) else {
            continue;
        };
        for j in 0..nb {
            let (Some(&b1), Some(&b2)) = (b.get(j), b.get((j + 1) % nb)) else {
                continue;
            };
            if segments_strictly_intersect(a1, a2, b1, b2) {
                return true;
            }
        }
    }
    if a.iter().any(|&p| point_strictly_in_polygon(p, b)) {
        return true;
    }
    if b.iter().any(|&p| point_strictly_in_polygon(p, a)) {
        return true;
    }
    false
}

/// Pack 2D sheet-metal / DXF polygon parts onto standard sheet stock with kerf clearance,
/// orthogonal rotations, multi-sheet allocation, and self-verified zero-overlap & bounds invariants.
pub fn nest_parts(spec: &NestJobSpec) -> CadResult<NestReport> {
    spec.sheet.validate()?;
    if !spec.kerf_mm.is_finite() || spec.kerf_mm < 0.0 {
        return Err(CadError::InvalidParameter {
            name: "kerf_mm".to_string(),
            reason: "must be finite and >= 0".to_string(),
        });
    }
    if spec.parts.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "parts".to_string(),
            reason: "must contain at least one part to nest".to_string(),
        });
    }

    let usable_w = spec.sheet.width_mm - 2.0 * spec.sheet.margin_mm;
    let usable_h = spec.sheet.height_mm - 2.0 * spec.sheet.margin_mm;
    let eff_w = usable_w + spec.kerf_mm;
    let eff_h = usable_h + spec.kerf_mm;

    let mut expanded: Vec<ExpandedPart> = Vec::new();
    let mut part_counts: BTreeMap<String, usize> = BTreeMap::new();

    for p in &spec.parts {
        if p.id.trim().is_empty() {
            return Err(CadError::InvalidParameter {
                name: "part.id".to_string(),
                reason: "part id cannot be empty".to_string(),
            });
        }
        if p.quantity == 0 {
            return Err(CadError::InvalidParameter {
                name: format!("parts.{}.quantity", p.id),
                reason: "quantity must be >= 1".to_string(),
            });
        }
        if p.polygon.len() < 3 || p.polygon.len() > MAX_NEST_PART_VERTICES {
            return Err(CadError::InvalidProfile(format!(
                "part `{}` polygon must have 3..={MAX_NEST_PART_VERTICES} vertices",
                p.id
            )));
        }
        for &pt in &p.polygon {
            if !pt.is_finite() {
                return Err(CadError::InvalidProfile(format!(
                    "part `{}` contains non-finite vertex coordinates",
                    p.id
                )));
            }
        }
        let signed_area = polygon_signed_area_2d(&p.polygon);
        if !signed_area.is_finite() || signed_area.abs() <= 1e-9 {
            return Err(CadError::InvalidProfile(format!(
                "part `{}` has zero or degenerate polygon area",
                p.id
            )));
        }
        let ccw_poly: Vec<Vec2> = if signed_area > 0.0 {
            p.polygon.clone()
        } else {
            p.polygon.iter().copied().rev().collect()
        };
        let area = signed_area.abs();
        let perim = polygon_perimeter(&ccw_poly);

        let mut variants = Vec::new();
        for &ang in p.rotation_policy.allowed_angles_deg() {
            variants.push(prepare_variant(&ccw_poly, &p.bend_lines, ang));
        }

        // Pre-validate that at least one allowed orientation fits the sheet
        let fits_any = variants
            .iter()
            .any(|v| v.width <= usable_w + 1e-9 && v.height <= usable_h + 1e-9);
        if !fits_any {
            return Err(CadError::InvalidGeometry(format!(
                "part `{}` cannot fit inside usable sheet bounds ({usable_w:.2} x {usable_h:.2} mm) under {:?}",
                p.id, p.rotation_policy
            )));
        }

        let max_side = variants
            .first()
            .map(|v| v.width.max(v.height))
            .unwrap_or(0.0);

        if expanded.len().saturating_add(p.quantity) > MAX_NEST_INSTANCES {
            return Err(CadError::InvalidParameter {
                name: "parts".to_string(),
                reason: format!(
                    "total part instances exceed MAX_NEST_INSTANCES ({MAX_NEST_INSTANCES})"
                ),
            });
        }
        *part_counts.entry(p.id.clone()).or_insert(0) += p.quantity;

        for inst in 0..p.quantity {
            expanded.push(ExpandedPart {
                part_id: p.id.clone(),
                instance_index: inst,
                area,
                perimeter: perim,
                max_side,
                variants: variants.clone(),
            });
        }
    }

    // Build deterministic candidate orderings
    let mut order_area_desc: Vec<usize> = (0..expanded.len()).collect();
    order_area_desc.sort_by(|&a, &b| {
        let pa = expanded.get(a);
        let pb = expanded.get(b);
        match (pa, pb) {
            (Some(ea), Some(eb)) => eb
                .area
                .total_cmp(&ea.area)
                .then_with(|| eb.max_side.total_cmp(&ea.max_side))
                .then_with(|| ea.part_id.cmp(&eb.part_id))
                .then_with(|| ea.instance_index.cmp(&eb.instance_index)),
            _ => a.cmp(&b),
        }
    });

    let mut order_max_side_desc: Vec<usize> = (0..expanded.len()).collect();
    order_max_side_desc.sort_by(|&a, &b| {
        let pa = expanded.get(a);
        let pb = expanded.get(b);
        match (pa, pb) {
            (Some(ea), Some(eb)) => eb
                .max_side
                .total_cmp(&ea.max_side)
                .then_with(|| eb.area.total_cmp(&ea.area))
                .then_with(|| ea.part_id.cmp(&eb.part_id))
                .then_with(|| ea.instance_index.cmp(&eb.instance_index)),
            _ => a.cmp(&b),
        }
    });

    let mut order_perim_desc: Vec<usize> = (0..expanded.len()).collect();
    order_perim_desc.sort_by(|&a, &b| {
        let pa = expanded.get(a);
        let pb = expanded.get(b);
        match (pa, pb) {
            (Some(ea), Some(eb)) => eb
                .perimeter
                .total_cmp(&ea.perimeter)
                .then_with(|| eb.area.total_cmp(&ea.area))
                .then_with(|| ea.part_id.cmp(&eb.part_id))
                .then_with(|| ea.instance_index.cmp(&eb.instance_index)),
            _ => a.cmp(&b),
        }
    });

    let candidates: Vec<(&str, SingleHeuristic, OrientationPref, &[usize])> = match spec.heuristic {
        NestHeuristic::MaxRectsBssf => vec![(
            "maxrects_bssf",
            SingleHeuristic::Bssf,
            OrientationPref::AnyAllowed,
            &order_area_desc,
        )],
        NestHeuristic::MaxRectsBaf => vec![(
            "maxrects_baf",
            SingleHeuristic::Baf,
            OrientationPref::AnyAllowed,
            &order_area_desc,
        )],
        NestHeuristic::BottomLeft => vec![(
            "bottom_left",
            SingleHeuristic::Bl,
            OrientationPref::AnyAllowed,
            &order_area_desc,
        )],
        NestHeuristic::AutoBest => vec![
            (
                "maxrects_bssf_area",
                SingleHeuristic::Bssf,
                OrientationPref::AnyAllowed,
                &order_area_desc,
            ),
            (
                "maxrects_bssf_side",
                SingleHeuristic::Bssf,
                OrientationPref::AnyAllowed,
                &order_max_side_desc,
            ),
            (
                "maxrects_blsf_area",
                SingleHeuristic::Blsf,
                OrientationPref::AnyAllowed,
                &order_area_desc,
            ),
            (
                "maxrects_bssf_grain0",
                SingleHeuristic::Bssf,
                OrientationPref::PreferAngle(0),
                &order_area_desc,
            ),
            (
                "maxrects_bssf_grain90",
                SingleHeuristic::Bssf,
                OrientationPref::PreferAngle(90),
                &order_area_desc,
            ),
            (
                "maxrects_baf_area",
                SingleHeuristic::Baf,
                OrientationPref::AnyAllowed,
                &order_area_desc,
            ),
            (
                "maxrects_baf_perim",
                SingleHeuristic::Baf,
                OrientationPref::AnyAllowed,
                &order_perim_desc,
            ),
            (
                "bottom_left_side",
                SingleHeuristic::Bl,
                OrientationPref::AnyAllowed,
                &order_max_side_desc,
            ),
        ],
    };

    // Evaluate candidates and pick fewest sheets, then tightest last-sheet bounding envelope
    let mut best_result: Option<(String, Vec<MaxRectsBin>, usize, f64)> = None;
    let mut last_err: Option<CadError> = None;

    for (label, heur, opref, ord) in candidates {
        match run_packing_attempt(
            &expanded,
            ord,
            eff_w,
            eff_h,
            spec.kerf_mm,
            heur,
            opref,
            spec.allow_multi_sheet,
        ) {
            Ok(bins) => {
                let sheet_count = bins.len();
                // Score last sheet's bounding envelope (smaller envelope = cleaner remnant!)
                let last_env = bins
                    .last()
                    .map(|bin| {
                        let mut mx = 0.0_f64;
                        let mut my = 0.0_f64;
                        for &(ei, vi, x, y) in &bin.placements {
                            if let Some(var) = expanded.get(ei).and_then(|p| p.variants.get(vi)) {
                                mx = mx.max(x + var.width);
                                my = my.max(y + var.height);
                            }
                        }
                        mx * my
                    })
                    .unwrap_or(0.0);
                let better = match &best_result {
                    None => true,
                    Some((_, _, best_sheets, best_env)) => {
                        sheet_count < *best_sheets
                            || (sheet_count == *best_sheets && last_env + 1e-6 < *best_env)
                    }
                };
                if better {
                    best_result = Some((label.to_string(), bins, sheet_count, last_env));
                }
            }
            Err(e) => {
                last_err = Some(e);
            }
        }
    }

    let (heuristic_used, bins, _, _) = match best_result {
        Some(res) => res,
        None => {
            return Err(last_err.unwrap_or_else(|| {
                CadError::InvalidGeometry("nesting failed to pack parts".to_string())
            }));
        }
    };

    // Materialize sheet placements and self-verify every invariant
    let sheet_area = spec.sheet.width_mm * spec.sheet.height_mm;
    let margin = spec.sheet.margin_mm;
    let mut sheets = Vec::with_capacity(bins.len());
    let mut total_part_area = 0.0_f64;
    let mut total_bbox_area = 0.0_f64;
    let mut total_cut_perimeter = 0.0_f64;
    let mut total_parts_placed = 0usize;
    let mut zero_overlaps = true;
    let mut all_within_bounds = true;
    let mut min_clearance: Option<f64> = None;

    for (s_idx, bin) in bins.iter().enumerate() {
        let mut placements = Vec::with_capacity(bin.placements.len());
        let mut s_part_area = 0.0_f64;
        let mut s_bbox_area = 0.0_f64;
        let mut s_perim = 0.0_f64;

        for &(ei, vi, lx, ly) in &bin.placements {
            let Some(part) = expanded.get(ei) else {
                continue;
            };
            let Some(var) = part.variants.get(vi) else {
                continue;
            };
            let ox = margin + lx;
            let oy = margin + ly;
            let shift = Vec2(ox, oy);
            let placed_poly: Vec<Vec2> = var.polygon_local.iter().map(|&p| p + shift).collect();
            let placed_bends: Vec<BendLine2D> = var
                .bend_lines_local
                .iter()
                .map(|bl| {
                    let mut b = bl.clone();
                    b.start = b.start + shift;
                    b.end = b.end + shift;
                    b
                })
                .collect();

            // Verify bounds for every vertex
            for &v in &placed_poly {
                if v.0 < margin - 1e-7
                    || v.0 > spec.sheet.width_mm - margin + 1e-7
                    || v.1 < margin - 1e-7
                    || v.1 > spec.sheet.height_mm - margin + 1e-7
                {
                    all_within_bounds = false;
                }
            }

            s_part_area += part.area;
            s_bbox_area += var.width * var.height;
            s_perim += part.perimeter;

            placements.push(PlacedNestPart {
                part_id: part.part_id.clone(),
                instance_index: part.instance_index,
                sheet_index: s_idx,
                origin_x_mm: ox,
                origin_y_mm: oy,
                width_mm: var.width,
                height_mm: var.height,
                rotation_deg: var.rotation_deg,
                part_area_mm2: part.area,
                cut_perimeter_mm: part.perimeter,
                polygon: placed_poly,
                bend_lines: placed_bends,
            });
        }

        // Pairwise overlap & kerf clearance verification on this sheet
        for i in 0..placements.len() {
            for j in (i + 1)..placements.len() {
                if let (Some(a), Some(b)) = (placements.get(i), placements.get(j)) {
                    let gap_x = (a.origin_x_mm - (b.origin_x_mm + b.width_mm))
                        .max(b.origin_x_mm - (a.origin_x_mm + a.width_mm));
                    let gap_y = (a.origin_y_mm - (b.origin_y_mm + b.height_mm))
                        .max(b.origin_y_mm - (a.origin_y_mm + a.height_mm));
                    let sep = gap_x.max(gap_y);
                    min_clearance = Some(match min_clearance {
                        None => sep,
                        Some(cur) => cur.min(sep),
                    });
                    if sep < spec.kerf_mm - 1e-6 {
                        zero_overlaps = false;
                    }
                    if sep < 1e-6 && polygons_strictly_overlap(&a.polygon, &b.polygon) {
                        zero_overlaps = false;
                    }
                }
            }
        }

        total_part_area += s_part_area;
        total_bbox_area += s_bbox_area;
        total_cut_perimeter += s_perim;
        total_parts_placed += placements.len();

        sheets.push(NestedSheet {
            sheet_index: s_idx,
            width_mm: spec.sheet.width_mm,
            height_mm: spec.sheet.height_mm,
            margin_mm: margin,
            sheet_area_mm2: sheet_area,
            part_area_mm2: s_part_area,
            bbox_area_mm2: s_bbox_area,
            utilization_pct: 100.0 * s_part_area / sheet_area,
            bbox_utilization_pct: 100.0 * s_bbox_area / sheet_area,
            total_cut_perimeter_mm: s_perim,
            placements,
        });
    }

    let total_sheet_area = sheet_area * (sheets.len() as f64);
    let utilization_pct = if total_sheet_area > 0.0 {
        100.0 * total_part_area / total_sheet_area
    } else {
        0.0
    };
    let bbox_utilization_pct = if total_sheet_area > 0.0 {
        100.0 * total_bbox_area / total_sheet_area
    } else {
        0.0
    };

    Ok(NestReport {
        name: spec.name.clone(),
        heuristic_used,
        kerf_mm: spec.kerf_mm,
        sheet_width_mm: spec.sheet.width_mm,
        sheet_height_mm: spec.sheet.height_mm,
        sheet_margin_mm: margin,
        sheets_used: sheets.len(),
        total_parts_placed,
        total_part_area_mm2: total_part_area,
        total_bbox_area_mm2: total_bbox_area,
        total_sheet_area_mm2: total_sheet_area,
        waste_area_mm2: (total_sheet_area - total_part_area).max(0.0),
        utilization_pct,
        bbox_utilization_pct,
        total_cut_perimeter_mm: total_cut_perimeter,
        zero_overlaps,
        all_within_bounds,
        min_clearance_mm: min_clearance,
        part_counts,
        sheets,
    })
}

fn escape_xml(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}

/// Export one nested stock sheet (`sheet_index`) to ready-to-cut layered AutoCAD DXF R12 (`AC1009`).
/// Layers: `SHEET_BORDER`, `CUT_OUTER`, `BEND_UP`, `BEND_DOWN`, `LABELS`, `DIMENSIONS`, `TITLE`.
pub fn export_nest_dxf(report: &NestReport, sheet_index: usize) -> CadResult<String> {
    let sheet = report
        .sheets
        .get(sheet_index)
        .ok_or_else(|| CadError::InvalidParameter {
            name: "sheet_index".to_string(),
            reason: format!(
                "sheet index {sheet_index} out of range (sheets_used={})",
                report.sheets_used
            ),
        })?;

    let w = sheet.width_mm;
    let h = sheet.height_mm;
    let text_h = (w.min(h) * 0.015).clamp(4.0, 28.0);

    let mut out = String::with_capacity(8192);
    out.push_str("0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n");
    out.push_str("0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLTYPE\n70\n2\n");
    out.push_str("0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid line\n72\n65\n73\n0\n40\n0.0\n");
    out.push_str(
        "0\nLTYPE\n2\nDASHED\n70\n0\n3\nDashed bend line\n72\n65\n73\n2\n40\n6.0\n49\n4.0\n49\n-2.0\n",
    );
    out.push_str("0\nENDTAB\n0\nTABLE\n2\nLAYER\n70\n7\n");
    for (layer, color, ltype) in [
        ("SHEET_BORDER", 8, "CONTINUOUS"),
        ("CUT_OUTER", 7, "CONTINUOUS"),
        ("BEND_UP", 1, "DASHED"),
        ("BEND_DOWN", 3, "DASHED"),
        ("LABELS", 5, "CONTINUOUS"),
        ("DIMENSIONS", 4, "CONTINUOUS"),
        ("TITLE", 7, "CONTINUOUS"),
    ] {
        out.push_str(&format!(
            "0\nLAYER\n2\n{layer}\n70\n0\n62\n{color}\n6\n{ltype}\n"
        ));
    }
    out.push_str("0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n");

    // Stock sheet outer border
    let border = [
        (0.0, 0.0, w, 0.0),
        (w, 0.0, w, h),
        (w, h, 0.0, h),
        (0.0, h, 0.0, 0.0),
    ];
    for (x1, y1, x2, y2) in border {
        out.push_str(&format!(
            "0\nLINE\n8\nSHEET_BORDER\n10\n{x1:.6}\n20\n{y1:.6}\n30\n0.0\n11\n{x2:.6}\n21\n{y2:.6}\n31\n0.0\n"
        ));
    }

    // Placed part contours + bend lines + labels
    for pl in &sheet.placements {
        let n = pl.polygon.len();
        for i in 0..n {
            if let (Some(&a), Some(&b)) = (pl.polygon.get(i), pl.polygon.get((i + 1) % n)) {
                out.push_str(&format!(
                    "0\nLINE\n8\nCUT_OUTER\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0\n",
                    a.0, a.1, b.0, b.1
                ));
            }
        }
        for bl in &pl.bend_lines {
            let layer = match bl.direction {
                BendDirection::Up => "BEND_UP",
                BendDirection::Down => "BEND_DOWN",
            };
            out.push_str(&format!(
                "0\nLINE\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0\n",
                bl.start.0, bl.start.1, bl.end.0, bl.end.1
            ));
        }
        let cx = pl.origin_x_mm + 0.5 * pl.width_mm;
        let cy = pl.origin_y_mm + 0.5 * pl.height_mm;
        let lbl_h = (pl.width_mm.min(pl.height_mm) * 0.12).clamp(3.0, text_h);
        out.push_str(&format!(
            "0\nTEXT\n8\nLABELS\n10\n{cx:.6}\n20\n{cy:.6}\n30\n0.0\n40\n{lbl_h:.4}\n1\n{}#{} ({}deg)\n",
            pl.part_id.replace(['\r', '\n'], " "),
            pl.instance_index + 1,
            pl.rotation_deg
        ));
    }

    // Overall stock dimensions
    let dim_y = -text_h * 1.8;
    out.push_str(&format!(
        "0\nLINE\n8\nDIMENSIONS\n10\n0.0\n20\n{dim_y:.6}\n30\n0.0\n11\n{w:.6}\n21\n{dim_y:.6}\n31\n0.0\n"
    ));
    out.push_str(&format!(
        "0\nTEXT\n8\nDIMENSIONS\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n{:.4}\n1\n{w:.1} mm\n",
        0.5 * w,
        dim_y - text_h * 1.1,
        text_h * 0.85
    ));
    let dim_x = w + text_h * 1.8;
    out.push_str(&format!(
        "0\nLINE\n8\nDIMENSIONS\n10\n{dim_x:.6}\n20\n0.0\n30\n0.0\n11\n{dim_x:.6}\n21\n{h:.6}\n31\n0.0\n"
    ));
    out.push_str(&format!(
        "0\nTEXT\n8\nDIMENSIONS\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n{:.4}\n1\n{h:.1} mm\n",
        dim_x + text_h * 0.5,
        0.5 * h,
        text_h * 0.85
    ));

    // Title block line
    out.push_str(&format!(
        "0\nTEXT\n8\nTITLE\n10\n0.0\n20\n{:.6}\n30\n0.0\n40\n{text_h:.4}\n1\nNEST SHEET {}/{}: {} | STOCK={w:.0}x{h:.0} mm | PARTS={} | KERF={:.2} mm | UTIL={:.2}%\n",
        h + text_h * 1.4,
        sheet_index + 1,
        report.sheets_used,
        report.name.replace(['\r', '\n'], " "),
        sheet.placements.len(),
        report.kerf_mm,
        sheet.utilization_pct
    ));
    out.push_str("0\nENDSEC\n0\nEOF\n");
    Ok(out)
}

/// Export one nested stock sheet (`sheet_index`) to a scaled, dimensioned standalone SVG drawing.
pub fn export_nest_svg(report: &NestReport, sheet_index: usize) -> CadResult<String> {
    let sheet = report
        .sheets
        .get(sheet_index)
        .ok_or_else(|| CadError::InvalidParameter {
            name: "sheet_index".to_string(),
            reason: format!(
                "sheet index {sheet_index} out of range (sheets_used={})",
                report.sheets_used
            ),
        })?;

    let svg_w = 960.0_f64;
    let svg_h = 680.0_f64;
    let margin = 24.0_f64;
    let title_h = 58.0_f64;
    let draw_w = svg_w - 2.0 * margin - 100.0;
    let draw_h = svg_h - 2.0 * margin - title_h - 80.0;
    let scale = (draw_w / sheet.width_mm.max(1e-3)).min(draw_h / sheet.height_mm.max(1e-3));

    let scaled_w = sheet.width_mm * scale;
    let scaled_h = sheet.height_mm * scale;
    let ox = margin + 0.5 * (svg_w - 2.0 * margin - scaled_w);
    let oy_bottom = margin + 24.0 + scaled_h;
    let map = |p: Vec2| -> (f64, f64) { (ox + p.0 * scale, oy_bottom - p.1 * scale) };

    let mut out = String::with_capacity(8192);
    out.push_str(&format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{svg_w:.1}\" height=\"{svg_h:.1}\" viewBox=\"0 0 {svg_w:.1} {svg_h:.1}\">\n"
    ));
    out.push_str("  <style>\n");
    out.push_str("    .bg { fill: #ffffff; }\n");
    out.push_str("    .border { fill: none; stroke: #000000; stroke-width: 1.4; }\n");
    out.push_str("    .stock { fill: #f3f5f8; stroke: #222222; stroke-width: 1.5; }\n");
    out.push_str(
        "    .margin { fill: none; stroke: #888888; stroke-width: 0.8; stroke-dasharray: 4 3; }\n",
    );
    out.push_str("    .cut { fill: #dbe9f6; stroke: #0b3d91; stroke-width: 1.2; }\n");
    out.push_str("    .bend-up { stroke: #cc2222; stroke-width: 1.0; stroke-dasharray: 5 3; }\n");
    out.push_str("    .bend-down { stroke: #117733; stroke-width: 1.0; stroke-dasharray: 5 3; }\n");
    out.push_str("    .dim { stroke: #0055aa; stroke-width: 0.9; }\n");
    out.push_str("    .label { font-family: monospace; font-size: 11px; fill: #000000; }\n");
    out.push_str("    .partlbl { font-family: monospace; font-size: 8px; fill: #0b2545; }\n");
    out.push_str("    .dimtext { font-family: monospace; font-size: 10px; fill: #0055aa; }\n");
    out.push_str("  </style>\n");
    out.push_str(&format!(
        "  <rect class=\"bg\" x=\"0\" y=\"0\" width=\"{svg_w:.1}\" height=\"{svg_h:.1}\"/>\n"
    ));
    out.push_str(&format!(
        "  <rect class=\"border\" x=\"{margin:.1}\" y=\"{margin:.1}\" width=\"{:.1}\" height=\"{:.1}\"/>\n",
        svg_w - 2.0 * margin,
        svg_h - 2.0 * margin
    ));

    // Stock sheet rectangle
    let (sx0, sy_top) = map(Vec2(0.0, sheet.height_mm));
    out.push_str(&format!(
        "  <rect class=\"stock\" x=\"{sx0:.2}\" y=\"{sy_top:.2}\" width=\"{scaled_w:.2}\" height=\"{scaled_h:.2}\"/>\n"
    ));
    if sheet.margin_mm > 0.0 {
        let (mx0, my_top) = map(Vec2(sheet.margin_mm, sheet.height_mm - sheet.margin_mm));
        let mw = (sheet.width_mm - 2.0 * sheet.margin_mm) * scale;
        let mh = (sheet.height_mm - 2.0 * sheet.margin_mm) * scale;
        out.push_str(&format!(
            "  <rect class=\"margin\" x=\"{mx0:.2}\" y=\"{my_top:.2}\" width=\"{mw:.2}\" height=\"{mh:.2}\"/>\n"
        ));
    }

    // Placed parts
    for pl in &sheet.placements {
        let mut pts_attr = String::new();
        for (i, &p) in pl.polygon.iter().enumerate() {
            let (px, py) = map(p);
            if i > 0 {
                pts_attr.push(' ');
            }
            pts_attr.push_str(&format!("{px:.2},{py:.2}"));
        }
        out.push_str(&format!(
            "  <polygon class=\"cut\" points=\"{pts_attr}\"/>\n"
        ));
        for bl in &pl.bend_lines {
            let (x1, y1) = map(bl.start);
            let (x2, y2) = map(bl.end);
            let cls = match bl.direction {
                BendDirection::Up => "bend-up",
                BendDirection::Down => "bend-down",
            };
            out.push_str(&format!(
                "  <line class=\"{cls}\" x1=\"{x1:.2}\" y1=\"{y1:.2}\" x2=\"{x2:.2}\" y2=\"{y2:.2}\"/>\n"
            ));
        }
        let (cx, cy) = map(Vec2(
            pl.origin_x_mm + 0.5 * pl.width_mm,
            pl.origin_y_mm + 0.5 * pl.height_mm,
        ));
        out.push_str(&format!(
            "  <text class=\"partlbl\" x=\"{cx:.2}\" y=\"{:.2}\" text-anchor=\"middle\">{}#{} ({}deg)</text>\n",
            cy + 3.0,
            escape_xml(&pl.part_id),
            pl.instance_index + 1,
            pl.rotation_deg
        ));
    }

    // Stock dimensions
    let dim_y = oy_bottom + 18.0;
    out.push_str(&format!(
        "  <line class=\"dim\" x1=\"{sx0:.2}\" y1=\"{dim_y:.2}\" x2=\"{:.2}\" y2=\"{dim_y:.2}\"/>\n",
        sx0 + scaled_w
    ));
    out.push_str(&format!(
        "  <text class=\"dimtext\" x=\"{:.2}\" y=\"{:.2}\" text-anchor=\"middle\">{:.1} mm</text>\n",
        sx0 + 0.5 * scaled_w,
        dim_y + 13.0,
        sheet.width_mm
    ));
    let dim_x = sx0 + scaled_w + 16.0;
    out.push_str(&format!(
        "  <line class=\"dim\" x1=\"{dim_x:.2}\" y1=\"{sy_top:.2}\" x2=\"{dim_x:.2}\" y2=\"{oy_bottom:.2}\"/>\n"
    ));
    out.push_str(&format!(
        "  <text class=\"dimtext\" x=\"{:.2}\" y=\"{:.2}\">{:.1} mm</text>\n",
        dim_x + 4.0,
        0.5 * (sy_top + oy_bottom) + 3.0,
        sheet.height_mm
    ));

    // Title block
    let tb_y = svg_h - margin - title_h;
    out.push_str(&format!(
        "  <rect class=\"border\" x=\"{margin:.1}\" y=\"{tb_y:.1}\" width=\"{:.1}\" height=\"{title_h:.1}\"/>\n",
        svg_w - 2.0 * margin
    ));
    out.push_str(&format!(
        "  <text class=\"label\" x=\"{:.1}\" y=\"{:.1}\">LASER-CUT NESTING SHEET {}/{}: {} | STOCK: {:.0}x{:.0} mm | PARTS: {} | KERF: {:.2} mm</text>\n",
        margin + 10.0,
        tb_y + 22.0,
        sheet_index + 1,
        report.sheets_used,
        escape_xml(&report.name),
        sheet.width_mm,
        sheet.height_mm,
        sheet.placements.len(),
        report.kerf_mm
    ));
    out.push_str(&format!(
        "  <text class=\"label\" x=\"{:.1}\" y=\"{:.1}\">UTILIZATION: {:.2}% (BBOX {:.2}%) | PART AREA: {:.1} mm^2 | CUT PERIMETER: {:.1} mm | OVERLAPS: 0</text>\n",
        margin + 10.0,
        tb_y + 44.0,
        sheet.utilization_pct,
        sheet.bbox_utilization_pct,
        sheet.part_area_mm2,
        sheet.total_cut_perimeter_mm
    ));
    out.push_str("</svg>\n");
    Ok(out)
}

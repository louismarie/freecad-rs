use crate::csg::{csg_cut, csg_union};
use crate::error::{CadError, CadResult};
use crate::math::{polygon_signed_area_2d, Vec2};
use crate::mesh::TriangleMesh;
use crate::primitives::{pad_polygon, revolve_profile, translate_mesh, RevolveAxis};
use crate::sketch::Sketch2D;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;
use std::f64::consts::PI;

/// Maximum DXF input size in bytes (DoS guard).
pub const MAX_DXF_INPUT_BYTES: usize = 32 * 1024 * 1024;
/// Maximum number of parsed DXF entities (DoS guard).
pub const MAX_DXF_ENTITIES: usize = 200_000;

/// Options controlling 2D DXF R12/R2000 import and curve discretization.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct DxfImportOptions {
    /// Number of segments for a full 360-degree circle/arc discretization.
    pub curve_segments: usize,
    /// Endpoint distance tolerance (mm) when chaining `LINE` and `ARC` segments into closed loops.
    pub weld_tol: f64,
    /// Maximum entities accepted before returning an error.
    pub max_entities: usize,
}

impl Default for DxfImportOptions {
    fn default() -> Self {
        Self {
            curve_segments: 48,
            weld_tol: 1e-3,
            max_entities: MAX_DXF_ENTITIES,
        }
    }
}

/// Supported 2D DXF geometric entities.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum DxfEntity2D {
    Line {
        layer: String,
        start: Vec2,
        end: Vec2,
    },
    Arc {
        layer: String,
        center: Vec2,
        radius: f64,
        start_angle_deg: f64,
        end_angle_deg: f64,
    },
    Circle {
        layer: String,
        center: Vec2,
        radius: f64,
    },
    LwPolyline {
        layer: String,
        /// `(point, bulge)` pairs where `bulge = tan(included_angle / 4)`.
        vertices: Vec<(Vec2, f64)>,
        closed: bool,
    },
}

/// Classified closed 2D profile extracted from a DXF file (outer contour + optional inner holes).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DxfLoopProfile {
    pub outer: Vec<Vec2>,
    pub holes: Vec<Vec<Vec2>>,
    pub outer_area: f64,
    pub net_area: f64,
}

/// Parsed 2D DXF R12/R2000 document summary and extracted entities/loops.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DxfDocument2D {
    pub acad_version: String,
    pub layers: Vec<String>,
    pub entities: Vec<DxfEntity2D>,
    pub closed_loops: Vec<Vec<Vec2>>,
    pub profiles: Vec<DxfLoopProfile>,
    pub bbox_min: Vec2,
    pub bbox_max: Vec2,
}

fn parse_finite_f64(s: &str, context: &str) -> CadResult<f64> {
    let v: f64 = s
        .trim()
        .parse()
        .map_err(|_| CadError::IoError(format!("invalid float `{s}` in DXF {context}")))?;
    if !v.is_finite() {
        return Err(CadError::IoError(format!(
            "non-finite float in DXF {context}"
        )));
    }
    Ok(v)
}

/// Discretize a circular arc (always CCW from `start_deg` to `end_deg` per AutoCAD DXF spec).
fn sample_dxf_arc(
    center: Vec2,
    radius: f64,
    start_deg: f64,
    end_deg: f64,
    full_circle_segments: usize,
) -> Vec<Vec2> {
    let mut sweep_deg = (end_deg - start_deg).rem_euclid(360.0);
    if sweep_deg <= 1e-9 {
        sweep_deg = 360.0;
    }
    let segs =
        (((sweep_deg / 360.0) * (full_circle_segments.max(8) as f64)).ceil() as usize).max(2);
    let a0 = start_deg.to_radians();
    let sweep = sweep_deg.to_radians();
    let mut pts = Vec::with_capacity(segs + 1);
    for i in 0..=segs {
        let ang = a0 + sweep * (i as f64) / (segs as f64);
        pts.push(Vec2(
            center.0 + radius * ang.cos(),
            center.1 + radius * ang.sin(),
        ));
    }
    pts
}

/// Discretize a single LWPOLYLINE edge from `p0` to `p1` with DXF bulge factor `b = tan(theta/4)`.
/// Returns points starting at `p0` and ending at `p1` (inclusive).
fn sample_bulge_segment(p0: Vec2, p1: Vec2, bulge: f64, full_circle_segments: usize) -> Vec<Vec2> {
    let dx = p1.0 - p0.0;
    let dy = p1.1 - p0.1;
    let chord = dx.hypot(dy);
    if chord <= 1e-12 || bulge.abs() <= 1e-9 {
        return vec![p0, p1];
    }
    let theta = 4.0 * bulge.atan();
    let mid = Vec2((p0.0 + p1.0) * 0.5, (p0.1 + p1.1) * 0.5);
    let left_normal = Vec2(-dy / chord, dx / chord);
    let h = chord * (1.0 - bulge * bulge) / (4.0 * bulge);
    let center = Vec2(mid.0 + left_normal.0 * h, mid.1 + left_normal.1 * h);
    let radius = ((p0.0 - center.0).hypot(p0.1 - center.1)).max(1e-12);
    let a0 = (p0.1 - center.1).atan2(p0.0 - center.0);

    let segs = (((theta.abs() / (2.0 * PI)) * (full_circle_segments.max(8) as f64)).ceil()
        as usize)
        .max(2);
    let mut pts = Vec::with_capacity(segs + 1);
    pts.push(p0);
    for i in 1..segs {
        let ang = a0 + theta * (i as f64) / (segs as f64);
        pts.push(Vec2(
            center.0 + radius * ang.cos(),
            center.1 + radius * ang.sin(),
        ));
    }
    pts.push(p1);
    pts
}

fn sample_lwpolyline(
    vertices: &[(Vec2, f64)],
    closed: bool,
    full_circle_segments: usize,
) -> Vec<Vec2> {
    if vertices.len() < 2 {
        return vertices.iter().map(|(p, _)| *p).collect();
    }
    let mut out = Vec::new();
    let seg_count = if closed {
        vertices.len()
    } else {
        vertices.len() - 1
    };
    for i in 0..seg_count {
        let Some(&(p0, bulge)) = vertices.get(i) else {
            continue;
        };
        let Some(&(p1, _)) = vertices.get((i + 1) % vertices.len()) else {
            continue;
        };
        let sampled = sample_bulge_segment(p0, p1, bulge, full_circle_segments);
        for (k, pt) in sampled.into_iter().enumerate() {
            if k == 0 && !out.is_empty() {
                continue;
            }
            out.push(pt);
        }
    }
    if closed && out.len() >= 2 {
        if let (Some(&first), Some(&last)) = (out.first(), out.last()) {
            if (first.0 - last.0).hypot(first.1 - last.1) <= 1e-7 {
                out.pop();
            }
        }
    }
    out
}

fn clean_closed_polygon(raw: &[Vec2], tol: f64) -> Vec<Vec2> {
    let mut out: Vec<Vec2> = Vec::with_capacity(raw.len());
    for &p in raw {
        if let Some(&prev) = out.last() {
            if (p.0 - prev.0).hypot(p.1 - prev.1) <= tol {
                continue;
            }
        }
        out.push(p);
    }
    while out.len() >= 2 {
        let same = match (out.first(), out.last()) {
            (Some(&a), Some(&b)) => (a.0 - b.0).hypot(a.1 - b.1) <= tol,
            _ => false,
        };
        if same {
            out.pop();
        } else {
            break;
        }
    }
    out
}

/// Ray-casting point-in-polygon test in 2D.
fn point_in_polygon_2d(p: Vec2, poly: &[Vec2]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        if let (Some(&pi), Some(&pj)) = (poly.get(i), poly.get(j)) {
            let cond = ((pi.1 > p.1) != (pj.1 > p.1))
                && (p.0 < (pj.0 - pi.0) * (p.1 - pi.1) / (pj.1 - pi.1 + 1e-30) + pi.0);
            if cond {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// Chain open 2D polyline segments into closed loops within `weld_tol`.
fn chain_open_segments_into_loops(segments: Vec<Vec<Vec2>>, weld_tol: f64) -> Vec<Vec<Vec2>> {
    let mut unused: Vec<Vec<Vec2>> = segments.into_iter().filter(|s| s.len() >= 2).collect();
    let mut loops = Vec::new();
    let tol2 = weld_tol * weld_tol;

    while !unused.is_empty() {
        let mut chain = unused.remove(0);

        while let (Some(&head), Some(&tail)) = (chain.first(), chain.last()) {
            if chain.len() >= 3 && (head.0 - tail.0).powi(2) + (head.1 - tail.1).powi(2) <= tol2 {
                let cleaned = clean_closed_polygon(&chain, weld_tol * 0.25);
                if cleaned.len() >= 3 && polygon_signed_area_2d(&cleaned).abs() > 1e-9 {
                    loops.push(cleaned);
                }
                break;
            }

            // Find closest unused segment endpoint matching `tail`
            let mut best_match: Option<(usize, bool, f64)> = None;
            for (idx, seg) in unused.iter().enumerate() {
                let (Some(&s0), Some(&s1)) = (seg.first(), seg.last()) else {
                    continue;
                };
                let d_start = (tail.0 - s0.0).powi(2) + (tail.1 - s0.1).powi(2);
                if d_start <= tol2 && best_match.map(|(_, _, bd)| d_start < bd).unwrap_or(true) {
                    best_match = Some((idx, false, d_start));
                }
                let d_end = (tail.0 - s1.0).powi(2) + (tail.1 - s1.1).powi(2);
                if d_end <= tol2 && best_match.map(|(_, _, bd)| d_end < bd).unwrap_or(true) {
                    best_match = Some((idx, true, d_end));
                }
            }

            if let Some((idx, reverse, _)) = best_match {
                let mut next = unused.remove(idx);
                if reverse {
                    next.reverse();
                }
                for pt in next.into_iter().skip(1) {
                    chain.push(pt);
                }
            } else {
                // Also try matching against `head` (prepending)
                let mut head_match: Option<(usize, bool, f64)> = None;
                for (idx, seg) in unused.iter().enumerate() {
                    let (Some(&s0), Some(&s1)) = (seg.first(), seg.last()) else {
                        continue;
                    };
                    let d_end = (head.0 - s1.0).powi(2) + (head.1 - s1.1).powi(2);
                    if d_end <= tol2 && head_match.map(|(_, _, bd)| d_end < bd).unwrap_or(true) {
                        head_match = Some((idx, false, d_end));
                    }
                    let d_start = (head.0 - s0.0).powi(2) + (head.1 - s0.1).powi(2);
                    if d_start <= tol2 && head_match.map(|(_, _, bd)| d_start < bd).unwrap_or(true)
                    {
                        head_match = Some((idx, true, d_start));
                    }
                }
                if let Some((idx, reverse, _)) = head_match {
                    let mut prev = unused.remove(idx);
                    if reverse {
                        prev.reverse();
                    }
                    prev.pop();
                    prev.extend(chain);
                    chain = prev;
                } else {
                    break;
                }
            }
        }
    }

    loops
}

/// Group closed loops into outer profiles + contained inner hole loops.
fn classify_loops_into_profiles(loops: &[Vec<Vec2>]) -> Vec<DxfLoopProfile> {
    // Normalize every loop to CCW and sort largest-area first (deterministic)
    let mut normalized: Vec<(f64, Vec<Vec2>)> = loops
        .iter()
        .filter_map(|lp| {
            let area = polygon_signed_area_2d(lp);
            if area.abs() <= 1e-9 || lp.len() < 3 {
                return None;
            }
            let ccw = if area >= 0.0 {
                lp.clone()
            } else {
                lp.iter().copied().rev().collect()
            };
            Some((area.abs(), ccw))
        })
        .collect();

    normalized.sort_by(|a, b| b.0.total_cmp(&a.0));

    let n = normalized.len();
    let mut parent: Vec<Option<usize>> = vec![None; n];
    for i in 0..n {
        let Some(sample_pt) = normalized.get(i).and_then(|(_, lp)| lp.first()).copied() else {
            continue;
        };
        // Smallest enclosing loop among 0..i (since sorted descending, last enclosing is tightest)
        for j in (0..i).rev() {
            if let Some((_, outer_lp)) = normalized.get(j) {
                if point_in_polygon_2d(sample_pt, outer_lp) {
                    if let Some(p) = parent.get_mut(i) {
                        *p = Some(j);
                    }
                    break;
                }
            }
        }
    }

    // Depth 0, 2, ... are outer contours; depth 1, 3, ... are holes of their immediate parent
    let depth_of = |mut idx: usize| -> usize {
        let mut d = 0usize;
        let mut guard = 0usize;
        while let Some(Some(p)) = parent.get(idx) {
            d += 1;
            idx = *p;
            guard += 1;
            if guard > n {
                break;
            }
        }
        d
    };

    let mut profiles = Vec::new();
    for i in 0..n {
        if depth_of(i) % 2 != 0 {
            continue;
        }
        let Some((outer_area, outer)) = normalized.get(i) else {
            continue;
        };
        let mut holes = Vec::new();
        let mut hole_area_sum = 0.0;
        for j in (i + 1)..n {
            if parent.get(j).copied().flatten() == Some(i) {
                if let Some((ha, h_lp)) = normalized.get(j) {
                    holes.push(h_lp.clone());
                    hole_area_sum += *ha;
                }
            }
        }
        profiles.push(DxfLoopProfile {
            outer: outer.clone(),
            holes,
            outer_area: *outer_area,
            net_area: (*outer_area - hole_area_sum).max(0.0),
        });
    }

    profiles
}

/// Parse an ASCII AutoCAD DXF R12 (`AC1009`) or R2000+ (`AC1015`..`AC1032`) file into
/// structured 2D entities (`LINE`, `ARC`, `CIRCLE`, `LWPOLYLINE`, `POLYLINE`/`VERTEX`)
/// and extracted closed 2D profiles.
pub fn import_dxf_2d(text: &str, options: &DxfImportOptions) -> CadResult<DxfDocument2D> {
    if text.len() > MAX_DXF_INPUT_BYTES {
        return Err(CadError::IoError(format!(
            "DXF input size {} exceeds limit {} bytes",
            text.len(),
            MAX_DXF_INPUT_BYTES
        )));
    }
    let lines: Vec<&str> = text.lines().collect();
    if lines.len() < 4 {
        return Err(CadError::IoError(
            "DXF input too short to contain valid group-code pairs".to_string(),
        ));
    }

    // Parse (group_code, value) pairs
    let mut pairs: Vec<(i32, &str)> = Vec::with_capacity(lines.len() / 2);
    let mut idx = 0usize;
    while idx + 1 < lines.len() {
        let code_str = lines.get(idx).copied().unwrap_or("").trim();
        let val_str = lines.get(idx + 1).copied().unwrap_or("").trim();
        if code_str.is_empty() && val_str.is_empty() {
            idx += 2;
            continue;
        }
        let code: i32 = code_str.parse().map_err(|_| {
            CadError::IoError(format!(
                "invalid DXF group code `{code_str}` at line {}",
                idx + 1
            ))
        })?;
        pairs.push((code, val_str));
        idx += 2;
    }

    let mut acad_version = "AC1009".to_string();
    let mut entities: Vec<DxfEntity2D> = Vec::new();
    let mut layers: BTreeSet<String> = BTreeSet::new();

    let mut p = 0usize;
    let mut in_header = false;
    let mut in_entities = false;
    let mut saw_entities = false;
    let mut expect_acadver = false;

    while let Some(&(code, val)) = pairs.get(p) {
        if code == 0 && val.eq_ignore_ascii_case("SECTION") {
            p += 1;
            if let Some(&(2, sec_name)) = pairs.get(p) {
                in_header = sec_name.eq_ignore_ascii_case("HEADER");
                in_entities = sec_name.eq_ignore_ascii_case("ENTITIES");
                if in_entities {
                    saw_entities = true;
                }
                p += 1;
            }
            continue;
        }
        if code == 0 && val.eq_ignore_ascii_case("ENDSEC") {
            in_header = false;
            in_entities = false;
            p += 1;
            continue;
        }
        if code == 0 && val.eq_ignore_ascii_case("EOF") {
            break;
        }

        if in_header {
            if code == 9 && val.eq_ignore_ascii_case("$ACADVER") {
                expect_acadver = true;
            } else if expect_acadver && code == 1 {
                acad_version = val.to_string();
                expect_acadver = false;
            }
            p += 1;
            continue;
        }

        if in_entities && code == 0 {
            if entities.len() >= options.max_entities {
                return Err(CadError::IoError(format!(
                    "DXF entity count exceeds limit of {}",
                    options.max_entities
                )));
            }
            let etype = val.to_ascii_uppercase();
            p += 1;

            match etype.as_str() {
                "LINE" => {
                    let mut layer = "0".to_string();
                    let (mut x0, mut y0, mut x1, mut y1) = (0.0, 0.0, 0.0, 0.0);
                    while let Some(&(c, v)) = pairs.get(p) {
                        if c == 0 {
                            break;
                        }
                        match c {
                            8 => layer = v.to_string(),
                            10 => x0 = parse_finite_f64(v, "LINE x0")?,
                            20 => y0 = parse_finite_f64(v, "LINE y0")?,
                            11 => x1 = parse_finite_f64(v, "LINE x1")?,
                            21 => y1 = parse_finite_f64(v, "LINE y1")?,
                            _ => {}
                        }
                        p += 1;
                    }
                    layers.insert(layer.clone());
                    entities.push(DxfEntity2D::Line {
                        layer,
                        start: Vec2(x0, y0),
                        end: Vec2(x1, y1),
                    });
                }
                "ARC" => {
                    let mut layer = "0".to_string();
                    let (mut cx, mut cy, mut r, mut a0, mut a1) = (0.0, 0.0, 0.0, 0.0, 0.0);
                    while let Some(&(c, v)) = pairs.get(p) {
                        if c == 0 {
                            break;
                        }
                        match c {
                            8 => layer = v.to_string(),
                            10 => cx = parse_finite_f64(v, "ARC cx")?,
                            20 => cy = parse_finite_f64(v, "ARC cy")?,
                            40 => r = parse_finite_f64(v, "ARC radius")?,
                            50 => a0 = parse_finite_f64(v, "ARC start_angle")?,
                            51 => a1 = parse_finite_f64(v, "ARC end_angle")?,
                            _ => {}
                        }
                        p += 1;
                    }
                    if r <= 0.0 {
                        return Err(CadError::InvalidGeometry(format!(
                            "DXF ARC has non-positive radius {r}"
                        )));
                    }
                    layers.insert(layer.clone());
                    entities.push(DxfEntity2D::Arc {
                        layer,
                        center: Vec2(cx, cy),
                        radius: r,
                        start_angle_deg: a0,
                        end_angle_deg: a1,
                    });
                }
                "CIRCLE" => {
                    let mut layer = "0".to_string();
                    let (mut cx, mut cy, mut r) = (0.0, 0.0, 0.0);
                    while let Some(&(c, v)) = pairs.get(p) {
                        if c == 0 {
                            break;
                        }
                        match c {
                            8 => layer = v.to_string(),
                            10 => cx = parse_finite_f64(v, "CIRCLE cx")?,
                            20 => cy = parse_finite_f64(v, "CIRCLE cy")?,
                            40 => r = parse_finite_f64(v, "CIRCLE radius")?,
                            _ => {}
                        }
                        p += 1;
                    }
                    if r <= 0.0 {
                        return Err(CadError::InvalidGeometry(format!(
                            "DXF CIRCLE has non-positive radius {r}"
                        )));
                    }
                    layers.insert(layer.clone());
                    entities.push(DxfEntity2D::Circle {
                        layer,
                        center: Vec2(cx, cy),
                        radius: r,
                    });
                }
                "LWPOLYLINE" => {
                    let mut layer = "0".to_string();
                    let mut closed = false;
                    let mut verts: Vec<(Vec2, f64)> = Vec::new();
                    let mut cur_x: Option<f64> = None;
                    let mut cur_y: Option<f64> = None;
                    let mut cur_bulge = 0.0f64;

                    let flush_vert = |verts: &mut Vec<(Vec2, f64)>,
                                      cx: &mut Option<f64>,
                                      cy: &mut Option<f64>,
                                      cb: &mut f64| {
                        if let (Some(x), Some(y)) = (*cx, *cy) {
                            verts.push((Vec2(x, y), *cb));
                            *cx = None;
                            *cy = None;
                            *cb = 0.0;
                        }
                    };

                    while let Some(&(c, v)) = pairs.get(p) {
                        if c == 0 {
                            break;
                        }
                        match c {
                            8 => layer = v.to_string(),
                            70 => {
                                let flags: i32 = v.parse().unwrap_or(0);
                                closed = (flags & 1) != 0;
                            }
                            10 => {
                                flush_vert(&mut verts, &mut cur_x, &mut cur_y, &mut cur_bulge);
                                cur_x = Some(parse_finite_f64(v, "LWPOLYLINE x")?);
                            }
                            20 => {
                                cur_y = Some(parse_finite_f64(v, "LWPOLYLINE y")?);
                            }
                            42 => {
                                cur_bulge = parse_finite_f64(v, "LWPOLYLINE bulge")?;
                            }
                            _ => {}
                        }
                        p += 1;
                    }
                    flush_vert(&mut verts, &mut cur_x, &mut cur_y, &mut cur_bulge);
                    if verts.len() >= 2 {
                        // Also detect implicitly closed polyline where last == first
                        if !closed && verts.len() >= 4 {
                            if let (Some(&(a, _)), Some(&(b, _))) = (verts.first(), verts.last()) {
                                if (a.0 - b.0).hypot(a.1 - b.1) <= options.weld_tol {
                                    verts.pop();
                                    closed = true;
                                }
                            }
                        }
                        layers.insert(layer.clone());
                        entities.push(DxfEntity2D::LwPolyline {
                            layer,
                            vertices: verts,
                            closed,
                        });
                    }
                }
                "POLYLINE" => {
                    let mut layer = "0".to_string();
                    let mut closed = false;
                    let mut verts: Vec<(Vec2, f64)> = Vec::new();
                    while let Some(&(c, v)) = pairs.get(p) {
                        if c == 0 {
                            break;
                        }
                        match c {
                            8 => layer = v.to_string(),
                            70 => {
                                let flags: i32 = v.parse().unwrap_or(0);
                                closed = (flags & 1) != 0;
                            }
                            _ => {}
                        }
                        p += 1;
                    }
                    // Consume subsequent VERTEX entities until SEQEND
                    while let Some(&(0, sub)) = pairs.get(p) {
                        if sub.eq_ignore_ascii_case("VERTEX") {
                            p += 1;
                            let (mut vx, mut vy, mut vb) = (0.0, 0.0, 0.0);
                            while let Some(&(c, v)) = pairs.get(p) {
                                if c == 0 {
                                    break;
                                }
                                match c {
                                    10 => vx = parse_finite_f64(v, "VERTEX x")?,
                                    20 => vy = parse_finite_f64(v, "VERTEX y")?,
                                    42 => vb = parse_finite_f64(v, "VERTEX bulge")?,
                                    _ => {}
                                }
                                p += 1;
                            }
                            verts.push((Vec2(vx, vy), vb));
                        } else if sub.eq_ignore_ascii_case("SEQEND") {
                            p += 1;
                            while let Some(&(c, _)) = pairs.get(p) {
                                if c == 0 {
                                    break;
                                }
                                p += 1;
                            }
                            break;
                        } else {
                            break;
                        }
                    }
                    if verts.len() >= 2 {
                        layers.insert(layer.clone());
                        entities.push(DxfEntity2D::LwPolyline {
                            layer,
                            vertices: verts,
                            closed,
                        });
                    }
                }
                _ => {
                    // Skip unrecognized entity attributes
                    while let Some(&(c, _)) = pairs.get(p) {
                        if c == 0 {
                            break;
                        }
                        p += 1;
                    }
                }
            }
            continue;
        }

        p += 1;
    }

    if !saw_entities {
        return Err(CadError::IoError(
            "DXF file missing ENTITIES section".to_string(),
        ));
    }
    if entities.is_empty() {
        return Err(CadError::IoError(
            "DXF ENTITIES section contains no supported 2D geometry".to_string(),
        ));
    }

    // Discretize entities into direct closed loops & open segments to chain
    let segs = options.curve_segments.max(8);
    let mut closed_loops: Vec<Vec<Vec2>> = Vec::new();
    let mut open_segments: Vec<Vec<Vec2>> = Vec::new();

    for ent in &entities {
        match ent {
            DxfEntity2D::Circle { center, radius, .. } => {
                let mut lp = Vec::with_capacity(segs);
                for i in 0..segs {
                    let ang = 2.0 * PI * (i as f64) / (segs as f64);
                    lp.push(Vec2(
                        center.0 + radius * ang.cos(),
                        center.1 + radius * ang.sin(),
                    ));
                }
                closed_loops.push(lp);
            }
            DxfEntity2D::Line { start, end, .. } => {
                if (end.0 - start.0).hypot(end.1 - start.1) > 1e-9 {
                    open_segments.push(vec![*start, *end]);
                }
            }
            DxfEntity2D::Arc {
                center,
                radius,
                start_angle_deg,
                end_angle_deg,
                ..
            } => {
                let pts = sample_dxf_arc(*center, *radius, *start_angle_deg, *end_angle_deg, segs);
                if pts.len() >= 2 {
                    open_segments.push(pts);
                }
            }
            DxfEntity2D::LwPolyline {
                vertices, closed, ..
            } => {
                let pts = sample_lwpolyline(vertices, *closed, segs);
                if *closed {
                    let cleaned = clean_closed_polygon(&pts, options.weld_tol * 0.25);
                    if cleaned.len() >= 3 {
                        closed_loops.push(cleaned);
                    }
                } else if pts.len() >= 2 {
                    open_segments.push(pts);
                }
            }
        }
    }

    closed_loops.extend(chain_open_segments_into_loops(
        open_segments,
        options.weld_tol,
    ));

    let profiles = classify_loops_into_profiles(&closed_loops);

    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for lp in &closed_loops {
        for &pt in lp {
            min_x = min_x.min(pt.0);
            min_y = min_y.min(pt.1);
            max_x = max_x.max(pt.0);
            max_y = max_y.max(pt.1);
        }
    }
    if !min_x.is_finite() {
        for ent in &entities {
            match ent {
                DxfEntity2D::Line { start, end, .. } => {
                    for pt in [*start, *end] {
                        min_x = min_x.min(pt.0);
                        min_y = min_y.min(pt.1);
                        max_x = max_x.max(pt.0);
                        max_y = max_y.max(pt.1);
                    }
                }
                DxfEntity2D::Circle { center, radius, .. }
                | DxfEntity2D::Arc { center, radius, .. } => {
                    min_x = min_x.min(center.0 - radius);
                    min_y = min_y.min(center.1 - radius);
                    max_x = max_x.max(center.0 + radius);
                    max_y = max_y.max(center.1 + radius);
                }
                DxfEntity2D::LwPolyline { vertices, .. } => {
                    for &(pt, _) in vertices {
                        min_x = min_x.min(pt.0);
                        min_y = min_y.min(pt.1);
                        max_x = max_x.max(pt.0);
                        max_y = max_y.max(pt.1);
                    }
                }
            }
        }
    }

    Ok(DxfDocument2D {
        acad_version,
        layers: layers.into_iter().collect(),
        entities,
        closed_loops,
        profiles,
        bbox_min: Vec2(
            if min_x.is_finite() { min_x } else { 0.0 },
            if min_y.is_finite() { min_y } else { 0.0 },
        ),
        bbox_max: Vec2(
            if max_x.is_finite() { max_x } else { 0.0 },
            if max_y.is_finite() { max_y } else { 0.0 },
        ),
    })
}

/// Convert an imported 2D DXF document into a parametric `Sketch2D` (preserving points, lines,
/// circles, arcs, and primary closed wire profile).
pub fn dxf_to_sketch(doc: &DxfDocument2D) -> CadResult<Sketch2D> {
    let mut sk = Sketch2D::new();
    let mut pt_counter = 0usize;

    if let Some(primary) = doc.profiles.first() {
        let mut profile_ids = Vec::with_capacity(primary.outer.len());
        for pt in &primary.outer {
            let pid = format!("p{pt_counter}");
            pt_counter += 1;
            sk.add_point(pid.clone(), pt.0, pt.1);
            profile_ids.push(pid);
        }
        for i in 0..profile_ids.len() {
            if let (Some(a), Some(b)) = (
                profile_ids.get(i),
                profile_ids.get((i + 1) % profile_ids.len()),
            ) {
                sk.add_line(format!("l{i}"), a.clone(), b.clone());
            }
        }
        sk.profile = profile_ids;
    } else {
        for (idx, ent) in doc.entities.iter().enumerate() {
            match ent {
                DxfEntity2D::Line { start, end, .. } => {
                    let p0 = format!("p{pt_counter}");
                    pt_counter += 1;
                    let p1 = format!("p{pt_counter}");
                    pt_counter += 1;
                    sk.add_point(p0.clone(), start.0, start.1);
                    sk.add_point(p1.clone(), end.0, end.1);
                    sk.add_line(format!("l{idx}"), p0, p1);
                }
                DxfEntity2D::Circle { center, radius, .. } => {
                    let c = format!("c{pt_counter}");
                    pt_counter += 1;
                    sk.add_point(c.clone(), center.0, center.1);
                    sk.add_circle(format!("circle{idx}"), c, *radius);
                }
                DxfEntity2D::Arc {
                    center,
                    radius,
                    start_angle_deg,
                    end_angle_deg,
                    ..
                } => {
                    let c = format!("c{pt_counter}");
                    pt_counter += 1;
                    let s = format!("s{pt_counter}");
                    pt_counter += 1;
                    let e = format!("e{pt_counter}");
                    pt_counter += 1;
                    let a0 = start_angle_deg.to_radians();
                    let a1 = end_angle_deg.to_radians();
                    sk.add_point(c.clone(), center.0, center.1);
                    sk.add_point(
                        s.clone(),
                        center.0 + radius * a0.cos(),
                        center.1 + radius * a0.sin(),
                    );
                    sk.add_point(
                        e.clone(),
                        center.0 + radius * a1.cos(),
                        center.1 + radius * a1.sin(),
                    );
                    sk.add_arc(format!("arc{idx}"), c, s, e, *radius);
                }
                DxfEntity2D::LwPolyline { vertices, .. } => {
                    let mut ids = Vec::with_capacity(vertices.len());
                    for &(pt, _) in vertices {
                        let pid = format!("p{pt_counter}");
                        pt_counter += 1;
                        sk.add_point(pid.clone(), pt.0, pt.1);
                        ids.push(pid);
                    }
                    for i in 0..ids.len().saturating_sub(1) {
                        if let (Some(a), Some(b)) = (ids.get(i), ids.get(i + 1)) {
                            sk.add_line(format!("pl{idx}_{i}"), a.clone(), b.clone());
                        }
                    }
                }
            }
        }
    }

    // Preserve explicit circles as sketch circle entities too
    for (idx, ent) in doc.entities.iter().enumerate() {
        if let DxfEntity2D::Circle { center, radius, .. } = ent {
            let cid = format!("dxf_c{idx}");
            sk.add_point(cid.clone(), center.0, center.1);
            sk.add_circle(format!("dxf_circle{idx}"), cid, *radius);
        }
    }

    Ok(sk)
}

/// Import a 2D DXF R12/R2000 drawing and extrude (Pad) its closed profile(s) — automatically
/// subtracting any inner hole contours (e.g. circles/slots) — into a watertight 3D solid.
pub fn dxf_to_pad(
    text: &str,
    height: f64,
    symmetric: bool,
    options: &DxfImportOptions,
) -> CadResult<(TriangleMesh, DxfDocument2D)> {
    let doc = import_dxf_2d(text, options)?;
    if doc.profiles.is_empty() {
        return Err(CadError::InvalidProfile(
            "DXF file contains no closed 2D loops suitable for 3D extrusion".to_string(),
        ));
    }

    let mut solid_opt: Option<TriangleMesh> = None;
    let margin = (height.abs() * 0.1).clamp(0.5, 5.0);

    for prof in &doc.profiles {
        let mut part = pad_polygon(&prof.outer, height, symmetric)?;
        for hole in &prof.holes {
            let mut cutter = pad_polygon(hole, height + 2.0 * margin, symmetric)?;
            if !symmetric {
                cutter = translate_mesh(cutter, 0.0, 0.0, -margin);
            }
            part = csg_cut(&part, &cutter)?;
        }
        solid_opt = match solid_opt {
            None => Some(part),
            Some(prev) => Some(csg_union(&prev, &part)?),
        };
    }

    let solid = solid_opt
        .ok_or_else(|| CadError::InvalidProfile("failed to extrude any DXF profile".to_string()))?;
    Ok((solid, doc))
}

/// Import a 2D DXF R12/R2000 drawing and revolve its primary closed profile around `axis`
/// into a watertight 3D solid.
pub fn dxf_to_revolve(
    text: &str,
    axis: RevolveAxis,
    angle_deg: f64,
    segments: usize,
    options: &DxfImportOptions,
) -> CadResult<(TriangleMesh, DxfDocument2D)> {
    let doc = import_dxf_2d(text, options)?;
    let primary = doc.profiles.first().ok_or_else(|| {
        CadError::InvalidProfile(
            "DXF file contains no closed 2D profile suitable for 3D revolve".to_string(),
        )
    })?;
    let mesh = revolve_profile(&primary.outer, axis, angle_deg, segments)?;
    Ok((mesh, doc))
}

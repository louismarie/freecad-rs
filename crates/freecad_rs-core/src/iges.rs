use crate::error::{CadError, CadResult};
use crate::math::{polygon_signed_area_2d, Vec2, Vec3};
use crate::mesh::TriangleMesh;
use crate::nurbs::NurbsCurve;
use crate::primitives::pad_polygon;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;

/// Maximum IGES input size in bytes (32 MiB).
pub const MAX_IGES_BYTES: usize = 32 * 1024 * 1024;
/// Maximum IGES 80-column record lines allowed.
pub const MAX_IGES_LINES: usize = 200_000;
/// Maximum IGES Directory Entry entities allowed.
pub const MAX_IGES_ENTITIES: usize = 50_000;
/// Maximum chained Type 124 transformation depth before rejecting.
pub const MAX_IGES_TRANSFORM_DEPTH: usize = 32;
/// Maximum parameter tokens per entity.
pub const MAX_IGES_PARAMS_PER_ENTITY: usize = 20_000;

/// Parsed IGES Global (`G`) section metadata.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct IgesGlobalHeader {
    pub param_delimiter: char,
    pub record_delimiter: char,
    pub product_id: String,
    pub file_name: String,
    pub native_system: String,
    pub units_flag: i32,
    pub units_name: String,
    pub model_scale: f64,
    pub iges_version: i32,
    pub author: String,
}

/// IGES Type 124 affine transformation matrix (`p' = R * p + t`).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct IgesTransformMatrix {
    pub r: [[f64; 3]; 3],
    pub t: [f64; 3],
}

impl Default for IgesTransformMatrix {
    fn default() -> Self {
        Self::identity()
    }
}

impl IgesTransformMatrix {
    pub fn identity() -> Self {
        Self {
            r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            t: [0.0, 0.0, 0.0],
        }
    }

    pub fn determinant(&self) -> f64 {
        let m = &self.r;
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
    }

    pub fn apply_point(&self, p: Vec3) -> Vec3 {
        Vec3(
            self.r[0][0] * p.0 + self.r[0][1] * p.1 + self.r[0][2] * p.2 + self.t[0],
            self.r[1][0] * p.0 + self.r[1][1] * p.1 + self.r[1][2] * p.2 + self.t[1],
            self.r[2][0] * p.0 + self.r[2][1] * p.1 + self.r[2][2] * p.2 + self.t[2],
        )
    }

    /// Compose `self(inner(p))` = `self * inner`.
    pub fn compose(&self, inner: &Self) -> Self {
        let mut r = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                r[i][j] = self.r[i][0] * inner.r[0][j]
                    + self.r[i][1] * inner.r[1][j]
                    + self.r[i][2] * inner.r[2][j];
            }
        }
        let t_in = Vec3(inner.t[0], inner.t[1], inner.t[2]);
        let t_out = self.apply_point(t_in);
        Self {
            r,
            t: [t_out.0, t_out.1, t_out.2],
        }
    }
}

/// Parsed IGES geometric & transformation entities (with resolved Type 124 world transforms).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum IgesEntity {
    /// Type 116 — 3D Point.
    Point {
        de_index: usize,
        label: String,
        local: Vec3,
        world: Vec3,
    },
    /// Type 110 — 3D Line Segment.
    Line {
        de_index: usize,
        label: String,
        local_start: Vec3,
        local_end: Vec3,
        world_start: Vec3,
        world_end: Vec3,
        length: f64,
    },
    /// Type 100 — Circular Arc (defined in local XY plane at `zt`, transformed to 3D world space).
    CircularArc {
        de_index: usize,
        label: String,
        zt: f64,
        local_center: Vec2,
        local_start: Vec2,
        local_end: Vec2,
        radius: f64,
        start_angle_rad: f64,
        sweep_angle_rad: f64,
        arc_length: f64,
        world_center: Vec3,
        world_start: Vec3,
        world_end: Vec3,
        transform: IgesTransformMatrix,
    },
    /// Type 124 — Transformation Matrix.
    Transform {
        de_index: usize,
        label: String,
        matrix: IgesTransformMatrix,
        parent_de_ptr: usize,
    },
    /// Type 126 — Rational B-Spline (NURBS) Curve.
    NurbsCurve {
        de_index: usize,
        label: String,
        degree: usize,
        is_planar: bool,
        is_closed: bool,
        is_polynomial: bool,
        knots: Vec<f64>,
        weights: Vec<f64>,
        local_control_points: Vec<Vec3>,
        world_control_points: Vec<Vec3>,
        param_start: f64,
        param_end: f64,
        arc_length: f64,
    },
}

/// Complete parsed ISO IGES 5.3 document.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct IgesDocument {
    pub start_lines: Vec<String>,
    pub global: IgesGlobalHeader,
    pub entities: Vec<IgesEntity>,
    pub section_counts: [usize; 4], // [S, G, D, P]
    pub entity_type_counts: BTreeMap<u32, usize>,
    pub unsupported_entity_counts: BTreeMap<u32, usize>,
    pub total_curve_length: f64,
    pub bbox_min: Option<Vec3>,
    pub bbox_max: Option<Vec3>,
}

impl IgesDocument {
    /// Extract all Type 126 Rational B-Spline entities as validated world-space `NurbsCurve`s.
    pub fn nurbs_curves(&self) -> CadResult<Vec<NurbsCurve>> {
        let mut out = Vec::new();
        for e in &self.entities {
            if let IgesEntity::NurbsCurve {
                degree,
                knots,
                weights,
                world_control_points,
                ..
            } = e
            {
                let c = NurbsCurve::new(
                    world_control_points.clone(),
                    weights.clone(),
                    *degree,
                    knots.clone(),
                    false,
                )?;
                out.push(c);
            }
        }
        Ok(out)
    }
}

#[derive(Debug, Clone)]
struct RawDirEntry {
    de_line: usize,
    entity_type: u32,
    param_data_ptr: usize,
    transform_de_ptr: usize,
    param_line_count: usize,
    label: String,
}

fn parse_iges_float(token: &str) -> CadResult<f64> {
    let trimmed = token.trim();
    if trimmed.is_empty() {
        return Ok(0.0);
    }
    let normalized = trimmed.replace(['D', 'd'], "E");
    let v: f64 = normalized.parse().map_err(|_| {
        CadError::InvalidGeometry(format!("invalid IGES floating-point token `{trimmed}`"))
    })?;
    if !v.is_finite() {
        return Err(CadError::InvalidGeometry(format!(
            "non-finite IGES floating-point token `{trimmed}`"
        )));
    }
    Ok(v)
}

fn parse_iges_int(token: &str) -> CadResult<i64> {
    let trimmed = token.trim();
    if trimmed.is_empty() {
        return Ok(0);
    }
    trimmed
        .parse::<i64>()
        .map_err(|_| CadError::InvalidGeometry(format!("invalid IGES integer token `{trimmed}`")))
}

/// Parse an IGES Hollerith string (`<n>H<exact n chars>`) starting at `bytes[pos]`.
fn parse_hollerith(s: &str) -> CadResult<String> {
    let trimmed = s.trim();
    if trimmed.is_empty() {
        return Ok(String::new());
    }
    let Some(h_idx) = trimmed.find('H') else {
        return Ok(trimmed.to_string());
    };
    let len_str = trimmed.get(..h_idx).unwrap_or("");
    let expected_len: usize = len_str.trim().parse().map_err(|_| {
        CadError::InvalidGeometry(format!("invalid IGES Hollerith prefix `{trimmed}`"))
    })?;
    let payload = trimmed.get(h_idx + 1..).unwrap_or("");
    if payload.len() < expected_len {
        return Err(CadError::InvalidGeometry(format!(
            "truncated IGES Hollerith string: declared {expected_len} bytes, got {}",
            payload.len()
        )));
    }
    Ok(payload.get(..expected_len).unwrap_or("").to_string())
}

/// Split an IGES parameter record string on `p_delim` up to `r_delim`, respecting Hollerith `<n>H...` fields.
fn split_iges_params(record: &str, p_delim: char, r_delim: char) -> CadResult<Vec<String>> {
    let bytes = record.as_bytes();
    let len = bytes.len();
    let mut pos = 0usize;
    let mut tokens: Vec<String> = Vec::new();
    let mut current = String::new();
    let mut reached_record_end = false;

    while pos < len {
        let ch = bytes.get(pos).copied().unwrap_or(b' ') as char;
        if ch == r_delim {
            reached_record_end = true;
            tokens.push(current.trim().to_string());
            break;
        }
        if ch == p_delim {
            tokens.push(current.trim().to_string());
            if tokens.len() > MAX_IGES_PARAMS_PER_ENTITY {
                return Err(CadError::InvalidGeometry(format!(
                    "IGES entity parameter count exceeds limit {MAX_IGES_PARAMS_PER_ENTITY}"
                )));
            }
            current.clear();
            pos += 1;
            continue;
        }
        // Detect Hollerith string `<digits>H` at the start of a token
        if ch == 'H'
            && !current.trim().is_empty()
            && current.trim().chars().all(|c| c.is_ascii_digit())
        {
            let h_len: usize = current.trim().parse().map_err(|_| {
                CadError::InvalidGeometry(format!("invalid Hollerith length `{current}`"))
            })?;
            let start = pos + 1;
            let end = start.checked_add(h_len).ok_or_else(|| {
                CadError::InvalidGeometry("IGES Hollerith length overflow".to_string())
            })?;
            if end > len {
                return Err(CadError::InvalidGeometry(format!(
                    "truncated IGES Hollerith field: declared {h_len} chars, only {} remaining",
                    len.saturating_sub(start)
                )));
            }
            current.push('H');
            current.push_str(record.get(start..end).unwrap_or(""));
            pos = end;
            continue;
        }
        current.push(ch);
        pos += 1;
    }

    if !reached_record_end && !current.trim().is_empty() {
        tokens.push(current.trim().to_string());
    }
    Ok(tokens)
}

/// Parse the Global (`G`) section header including custom delimiters (`1H,`, `1H;`).
fn parse_global_section(g_lines: &[&str]) -> CadResult<IgesGlobalHeader> {
    let mut raw = String::new();
    for line in g_lines {
        raw.push_str(line.get(..72).unwrap_or(""));
    }
    let trimmed = raw.trim_start();
    if trimmed.is_empty() {
        return Err(CadError::InvalidGeometry(
            "IGES Global section is empty".to_string(),
        ));
    }

    // Parse parameter 1 (parameter delimiter) & parameter 2 (record delimiter)
    let mut p_delim = ',';
    let mut r_delim = ';';
    let mut rest = trimmed;

    if let Some(after) = rest.strip_prefix("1H") {
        let mut chars = after.chars();
        p_delim = chars.next().ok_or_else(|| {
            CadError::InvalidGeometry("truncated IGES parameter delimiter".to_string())
        })?;
        rest = chars.as_str();
        // Expect p_delim after 1H<c>
        if let Some(stripped) = rest.strip_prefix(p_delim) {
            rest = stripped;
        }
    } else if let Some(stripped) = rest.strip_prefix(',') {
        rest = stripped;
    }

    let rest_t = rest.trim_start();
    if let Some(after) = rest_t.strip_prefix("1H") {
        let mut chars = after.chars();
        r_delim = chars.next().ok_or_else(|| {
            CadError::InvalidGeometry("truncated IGES record delimiter".to_string())
        })?;
        rest = chars.as_str();
        if let Some(stripped) = rest.strip_prefix(p_delim) {
            rest = stripped;
        }
    } else if let Some(stripped) = rest_t.strip_prefix(p_delim) {
        rest = stripped;
    }

    let params = split_iges_params(rest, p_delim, r_delim)?;
    // params[0] is Global Parameter #3 (product_id), etc.
    let get_str = |idx: usize| -> CadResult<String> {
        match params.get(idx) {
            Some(tok) if !tok.is_empty() => parse_hollerith(tok),
            _ => Ok(String::new()),
        }
    };
    let product_id = get_str(0)?;
    let file_name = get_str(1)?;
    let native_system = get_str(2)?;
    let model_scale = match params.get(10) {
        Some(tok) if !tok.is_empty() => parse_iges_float(tok)?,
        _ => 1.0,
    };
    let units_flag = match params.get(11) {
        Some(tok) if !tok.is_empty() => parse_iges_int(tok)? as i32,
        _ => 2, // mm default
    };
    let units_name = get_str(12)?;
    let author = get_str(18)?;
    let iges_version = match params.get(20) {
        Some(tok) if !tok.is_empty() => parse_iges_int(tok)? as i32,
        _ => 11, // IGES 5.3
    };

    Ok(IgesGlobalHeader {
        param_delimiter: p_delim,
        record_delimiter: r_delim,
        product_id,
        file_name,
        native_system,
        units_flag,
        units_name,
        model_scale,
        iges_version,
        author,
    })
}

fn parse_terminate_count(chunk: &str, expected_tag: char) -> CadResult<usize> {
    let tag = chunk
        .chars()
        .next()
        .ok_or_else(|| CadError::InvalidGeometry("malformed IGES Terminate section".to_string()))?;
    if tag != expected_tag {
        return Err(CadError::InvalidGeometry(format!(
            "IGES Terminate section expected `{expected_tag}`, found `{tag}`"
        )));
    }
    chunk
        .get(1..)
        .unwrap_or("")
        .trim()
        .parse::<usize>()
        .map_err(|_| {
            CadError::InvalidGeometry(format!("invalid count in IGES Terminate field `{chunk}`"))
        })
}

/// Parse a fixed 80-column ISO IGES 5.3 text document with strict bounds and cycle guards.
pub fn parse_iges(content: &str) -> CadResult<IgesDocument> {
    if content.len() > MAX_IGES_BYTES {
        return Err(CadError::InvalidGeometry(format!(
            "IGES size {} bytes exceeds limit {MAX_IGES_BYTES}",
            content.len()
        )));
    }
    if content.trim().is_empty() {
        return Err(CadError::InvalidGeometry("IGES input is empty".to_string()));
    }

    let mut s_lines: Vec<&str> = Vec::new();
    let mut g_lines: Vec<&str> = Vec::new();
    let mut d_lines: Vec<&str> = Vec::new();
    let mut p_lines: Vec<&str> = Vec::new();
    let mut t_lines: Vec<&str> = Vec::new();

    let mut section_stage: u8 = 0; // 0=S, 1=G, 2=D, 3=P, 4=T
    let mut total_lines = 0usize;

    for (line_no, raw_line) in content.lines().enumerate() {
        let line = raw_line.strip_suffix('\r').unwrap_or(raw_line);
        if line.is_empty() {
            continue;
        }
        total_lines += 1;
        if total_lines > MAX_IGES_LINES {
            return Err(CadError::InvalidGeometry(format!(
                "IGES line count exceeds limit {MAX_IGES_LINES}"
            )));
        }
        if !line.is_ascii() || line.len() != 80 {
            return Err(CadError::InvalidGeometry(format!(
                "IGES line {} must be exact 80 ASCII columns, got {} bytes",
                line_no + 1,
                line.len()
            )));
        }

        let sec_char = line.as_bytes().get(72).copied().unwrap_or(0) as char;
        let seq_str = line.get(73..80).unwrap_or("").trim();
        let _seq: usize = seq_str.parse().map_err(|_| {
            CadError::InvalidGeometry(format!(
                "IGES line {} has invalid sequence number `{seq_str}`",
                line_no + 1
            ))
        })?;

        let new_stage = match sec_char {
            'S' => 0u8,
            'G' => 1u8,
            'D' => 2u8,
            'P' => 3u8,
            'T' => 4u8,
            other => {
                return Err(CadError::InvalidGeometry(format!(
                    "IGES line {} has unknown section flag `{other}` in col 73",
                    line_no + 1
                )));
            }
        };
        if new_stage < section_stage {
            return Err(CadError::InvalidGeometry(format!(
                "IGES section `{sec_char}` out of order on line {}",
                line_no + 1
            )));
        }
        section_stage = new_stage;

        match sec_char {
            'S' => s_lines.push(line),
            'G' => g_lines.push(line),
            'D' => d_lines.push(line),
            'P' => p_lines.push(line),
            'T' => t_lines.push(line),
            _ => {}
        }
    }

    if g_lines.is_empty() {
        return Err(CadError::InvalidGeometry(
            "IGES missing required Global (G) section".to_string(),
        ));
    }
    if t_lines.len() != 1 {
        return Err(CadError::InvalidGeometry(format!(
            "IGES must contain exactly 1 Terminate (T) line, got {}",
            t_lines.len()
        )));
    }
    if !d_lines.len().is_multiple_of(2) {
        return Err(CadError::InvalidGeometry(format!(
            "IGES Directory Entry (D) section must have an even line count, got {}",
            d_lines.len()
        )));
    }

    // Validate Terminate (T) line counts
    let t_line = t_lines
        .first()
        .copied()
        .ok_or_else(|| CadError::InvalidGeometry("missing Terminate line".to_string()))?;
    let t_s = parse_terminate_count(t_line.get(0..8).unwrap_or(""), 'S')?;
    let t_g = parse_terminate_count(t_line.get(8..16).unwrap_or(""), 'G')?;
    let t_d = parse_terminate_count(t_line.get(16..24).unwrap_or(""), 'D')?;
    let t_p = parse_terminate_count(t_line.get(24..32).unwrap_or(""), 'P')?;
    if t_s != s_lines.len() || t_g != g_lines.len() || t_d != d_lines.len() || t_p != p_lines.len()
    {
        return Err(CadError::InvalidGeometry(format!(
            "IGES Terminate counts (S={t_s}, G={t_g}, D={t_d}, P={t_p}) do not match actual (S={}, G={}, D={}, P={})",
            s_lines.len(),
            g_lines.len(),
            d_lines.len(),
            p_lines.len()
        )));
    }

    let global = parse_global_section(&g_lines)?;
    let entity_count = d_lines.len() / 2;
    if entity_count > MAX_IGES_ENTITIES {
        return Err(CadError::InvalidGeometry(format!(
            "IGES entity count {entity_count} exceeds limit {MAX_IGES_ENTITIES}"
        )));
    }

    // Parse Directory Entry (D) pairs
    let mut dir_entries: Vec<RawDirEntry> = Vec::with_capacity(entity_count);
    let mut de_by_line: BTreeMap<usize, usize> = BTreeMap::new();

    let parse_de_field_usize = |s: &str, field: &str, de_line: usize| -> CadResult<usize> {
        let tr = s.trim();
        if tr.is_empty() {
            return Ok(0);
        }
        tr.parse::<usize>().map_err(|_| {
            CadError::InvalidGeometry(format!("IGES DE line {de_line} invalid {field} `{tr}`"))
        })
    };

    for idx in 0..entity_count {
        let l1 = d_lines
            .get(2 * idx)
            .copied()
            .ok_or_else(|| CadError::InvalidGeometry("DE pair out of bounds".to_string()))?;
        let l2 = d_lines
            .get(2 * idx + 1)
            .copied()
            .ok_or_else(|| CadError::InvalidGeometry("DE pair out of bounds".to_string()))?;
        let de_line = 2 * idx + 1;

        let et1 = parse_de_field_usize(l1.get(0..8).unwrap_or(""), "entity_type", de_line)? as u32;
        let et2 =
            parse_de_field_usize(l2.get(0..8).unwrap_or(""), "entity_type_2", de_line + 1)? as u32;
        if et1 != et2 {
            return Err(CadError::InvalidGeometry(format!(
                "IGES DE line {de_line} entity type mismatch ({et1} != {et2})"
            )));
        }
        let param_data_ptr =
            parse_de_field_usize(l1.get(8..16).unwrap_or(""), "param_data_ptr", de_line)?;
        let transform_de_ptr =
            parse_de_field_usize(l1.get(48..56).unwrap_or(""), "transform_ptr", de_line)?;
        let param_line_count = parse_de_field_usize(
            l2.get(24..32).unwrap_or(""),
            "param_line_count",
            de_line + 1,
        )?;
        let label = l2.get(56..64).unwrap_or("").trim().to_string();

        if param_data_ptr == 0
            || param_line_count == 0
            || param_data_ptr - 1 + param_line_count > p_lines.len()
        {
            return Err(CadError::InvalidGeometry(format!(
                "IGES DE line {de_line} has out-of-range Parameter Data pointer (ptr={param_data_ptr}, count={param_line_count}, p_lines={})",
                p_lines.len()
            )));
        }

        de_by_line.insert(de_line, idx);
        dir_entries.push(RawDirEntry {
            de_line,
            entity_type: et1,
            param_data_ptr,
            transform_de_ptr,
            param_line_count,
            label,
        });
    }

    // Extract Parameter Data tokens for each Directory Entry
    let mut entity_params: Vec<Vec<String>> = Vec::with_capacity(entity_count);
    for de in &dir_entries {
        let mut combined = String::new();
        for offset in 0..de.param_line_count {
            let p_idx = de.param_data_ptr - 1 + offset;
            let p_line = p_lines.get(p_idx).copied().ok_or_else(|| {
                CadError::InvalidGeometry(format!(
                    "IGES PD line {} out of bounds for DE {}",
                    p_idx + 1,
                    de.de_line
                ))
            })?;
            let back_ptr_str = p_line.get(64..72).unwrap_or("").trim();
            let back_ptr: usize = back_ptr_str.parse().map_err(|_| {
                CadError::InvalidGeometry(format!(
                    "IGES PD line {} invalid DE back-pointer `{back_ptr_str}`",
                    p_idx + 1
                ))
            })?;
            if back_ptr != de.de_line {
                return Err(CadError::InvalidGeometry(format!(
                    "IGES PD line {} back-pointer ({back_ptr}) does not match DE line ({})",
                    p_idx + 1,
                    de.de_line
                )));
            }
            combined.push_str(p_line.get(..64).unwrap_or(""));
        }

        let tokens = split_iges_params(&combined, global.param_delimiter, global.record_delimiter)?;
        let first_type = tokens
            .first()
            .ok_or_else(|| {
                CadError::InvalidGeometry(format!("empty parameter data for DE {}", de.de_line))
            })
            .and_then(|t| parse_iges_int(t))? as u32;
        if first_type != de.entity_type {
            return Err(CadError::InvalidGeometry(format!(
                "IGES DE {} parameter entity type ({first_type}) != DE type ({})",
                de.de_line, de.entity_type
            )));
        }
        entity_params.push(tokens);
    }

    // First pass: parse all Type 124 Transformation Matrices
    let mut raw_transforms: BTreeMap<usize, (IgesTransformMatrix, usize)> = BTreeMap::new();
    for (idx, de) in dir_entries.iter().enumerate() {
        if de.entity_type != 124 {
            continue;
        }
        let params = entity_params
            .get(idx)
            .ok_or_else(|| CadError::InvalidGeometry("missing PD for Type 124".to_string()))?;
        if params.len() < 13 {
            return Err(CadError::InvalidGeometry(format!(
                "IGES Type 124 (DE {}) requires 12 matrix coefficients, got {}",
                de.de_line,
                params.len().saturating_sub(1)
            )));
        }
        let f = |k: usize| -> CadResult<f64> {
            let tok = params.get(k).map(String::as_str).unwrap_or("");
            parse_iges_float(tok)
        };
        let mat = IgesTransformMatrix {
            r: [
                [f(1)?, f(2)?, f(3)?],
                [f(5)?, f(6)?, f(7)?],
                [f(9)?, f(10)?, f(11)?],
            ],
            t: [f(4)?, f(8)?, f(12)?],
        };
        let det = mat.determinant();
        if !det.is_finite() || det.abs() < 1e-9 {
            return Err(CadError::InvalidGeometry(format!(
                "IGES Type 124 (DE {}) has singular transformation matrix (det={det:.3e})",
                de.de_line
            )));
        }
        raw_transforms.insert(de.de_line, (mat, de.transform_de_ptr));
    }

    // Resolve chained Type 124 transformation pointers with strict cycle & depth detection
    let resolve_transform = |start_ptr: usize| -> CadResult<IgesTransformMatrix> {
        if start_ptr == 0 {
            return Ok(IgesTransformMatrix::identity());
        }
        let mut chain: Vec<IgesTransformMatrix> = Vec::new();
        let mut visited: BTreeSet<usize> = BTreeSet::new();
        let mut cur = start_ptr;
        while cur != 0 {
            if !visited.insert(cur) {
                let cycle_ids: Vec<String> = visited.iter().map(|d| format!("DE:{d}")).collect();
                return Err(CadError::CycleDetected(cycle_ids));
            }
            if chain.len() >= MAX_IGES_TRANSFORM_DEPTH {
                return Err(CadError::InvalidGeometry(format!(
                    "IGES Type 124 transformation chain depth exceeds limit {MAX_IGES_TRANSFORM_DEPTH}"
                )));
            }
            let &(mat, parent) = raw_transforms.get(&cur).ok_or_else(|| {
                CadError::InvalidGeometry(format!(
                    "IGES dangling or non-124 transformation pointer DE:{cur}"
                ))
            })?;
            chain.push(mat);
            cur = parent;
        }
        // Compose from innermost (first in chain) to outermost (last in chain):
        // p_world = M_outer(... M_inner(p_local))
        let mut acc = IgesTransformMatrix::identity();
        for m in chain.iter().rev() {
            acc = acc.compose(m);
        }
        Ok(acc)
    };

    // Validate all Type 124 chains up front (even if no geometry references a cyclic 124!)
    for &de_line in raw_transforms.keys() {
        let _ = resolve_transform(de_line)?;
    }

    // Second pass: parse all geometric entities & compute bounds / curve lengths
    let mut entities: Vec<IgesEntity> = Vec::with_capacity(entity_count);
    let mut entity_type_counts: BTreeMap<u32, usize> = BTreeMap::new();
    let mut unsupported_entity_counts: BTreeMap<u32, usize> = BTreeMap::new();
    let mut total_curve_length = 0.0f64;
    let mut bbox_min: Option<Vec3> = None;
    let mut bbox_max: Option<Vec3> = None;

    let mut expand_bbox = |p: Vec3| {
        bbox_min = Some(match bbox_min {
            Some(mn) => Vec3(mn.0.min(p.0), mn.1.min(p.1), mn.2.min(p.2)),
            None => p,
        });
        bbox_max = Some(match bbox_max {
            Some(mx) => Vec3(mx.0.max(p.0), mx.1.max(p.1), mx.2.max(p.2)),
            None => p,
        });
    };

    for (idx, de) in dir_entries.iter().enumerate() {
        *entity_type_counts.entry(de.entity_type).or_insert(0) += 1;
        let params = entity_params
            .get(idx)
            .ok_or_else(|| CadError::InvalidGeometry("missing PD entry".to_string()))?;
        let pf = |k: usize| -> CadResult<f64> {
            let tok = params.get(k).ok_or_else(|| {
                CadError::InvalidGeometry(format!(
                    "IGES DE {} (type {}) missing parameter #{k}",
                    de.de_line, de.entity_type
                ))
            })?;
            parse_iges_float(tok)
        };
        let pi = |k: usize| -> CadResult<i64> {
            let tok = params.get(k).ok_or_else(|| {
                CadError::InvalidGeometry(format!(
                    "IGES DE {} (type {}) missing integer parameter #{k}",
                    de.de_line, de.entity_type
                ))
            })?;
            parse_iges_int(tok)
        };

        let xform = resolve_transform(de.transform_de_ptr)?;

        match de.entity_type {
            116 => {
                // Point: X, Y, Z
                let local = Vec3(pf(1)?, pf(2)?, pf(3)?);
                let world = xform.apply_point(local);
                expand_bbox(world);
                entities.push(IgesEntity::Point {
                    de_index: de.de_line,
                    label: de.label.clone(),
                    local,
                    world,
                });
            }
            110 => {
                // Line: X1, Y1, Z1, X2, Y2, Z2
                let local_start = Vec3(pf(1)?, pf(2)?, pf(3)?);
                let local_end = Vec3(pf(4)?, pf(5)?, pf(6)?);
                let world_start = xform.apply_point(local_start);
                let world_end = xform.apply_point(local_end);
                let length = world_start.dist(world_end);
                total_curve_length += length;
                expand_bbox(world_start);
                expand_bbox(world_end);
                entities.push(IgesEntity::Line {
                    de_index: de.de_line,
                    label: de.label.clone(),
                    local_start,
                    local_end,
                    world_start,
                    world_end,
                    length,
                });
            }
            100 => {
                // Circular Arc: ZT, X1, Y1, X2, Y2, X3, Y3
                let zt = pf(1)?;
                let cx = pf(2)?;
                let cy = pf(3)?;
                let sx = pf(4)?;
                let sy = pf(5)?;
                let ex = pf(6)?;
                let ey = pf(7)?;

                let r_start = ((sx - cx).powi(2) + (sy - cy).powi(2)).sqrt();
                let r_end = ((ex - cx).powi(2) + (ey - cy).powi(2)).sqrt();
                if r_start <= 1e-12 || (r_start - r_end).abs() > 1e-3 * r_start.max(1.0) {
                    return Err(CadError::InvalidGeometry(format!(
                        "IGES Type 100 (DE {}) inconsistent arc radii (r_start={r_start:.6}, r_end={r_end:.6})",
                        de.de_line
                    )));
                }
                let radius = 0.5 * (r_start + r_end);
                let start_ang = (sy - cy).atan2(sx - cx);
                let end_ang = (ey - cy).atan2(ex - cx);
                let mut sweep = (end_ang - start_ang).rem_euclid(2.0 * PI);
                if sweep <= 1e-9 || ((sx - ex).hypot(sy - ey) <= 1e-9 * radius.max(1.0)) {
                    sweep = 2.0 * PI;
                }

                // Sample transformed arc for world bbox & arc length under general transform
                let n_samples = 64usize;
                let mut arc_len = 0.0f64;
                let mut prev_w: Option<Vec3> = None;
                for s_i in 0..=n_samples {
                    let ang = start_ang + sweep * (s_i as f64) / (n_samples as f64);
                    let lp = Vec3(cx + radius * ang.cos(), cy + radius * ang.sin(), zt);
                    let wp = xform.apply_point(lp);
                    expand_bbox(wp);
                    if let Some(pw) = prev_w {
                        arc_len += pw.dist(wp);
                    }
                    prev_w = Some(wp);
                }
                // For pure rigid rotation+translation (unit scale), exact analytical radius * sweep
                let det_abs = xform.determinant().abs();
                if (det_abs - 1.0).abs() < 1e-6 {
                    arc_len = radius * sweep;
                }
                total_curve_length += arc_len;

                let world_center = xform.apply_point(Vec3(cx, cy, zt));
                let world_start = xform.apply_point(Vec3(sx, sy, zt));
                let world_end = xform.apply_point(Vec3(ex, ey, zt));

                entities.push(IgesEntity::CircularArc {
                    de_index: de.de_line,
                    label: de.label.clone(),
                    zt,
                    local_center: Vec2(cx, cy),
                    local_start: Vec2(sx, sy),
                    local_end: Vec2(ex, ey),
                    radius,
                    start_angle_rad: start_ang,
                    sweep_angle_rad: sweep,
                    arc_length: arc_len,
                    world_center,
                    world_start,
                    world_end,
                    transform: xform,
                });
            }
            124 => {
                if let Some(&(mat, parent)) = raw_transforms.get(&de.de_line) {
                    entities.push(IgesEntity::Transform {
                        de_index: de.de_line,
                        label: de.label.clone(),
                        matrix: mat,
                        parent_de_ptr: parent,
                    });
                }
            }
            126 => {
                // Rational B-Spline Curve:
                // 1: K (upper sum index, n_ctrl = K + 1)
                // 2: M (degree)
                // 3..6: PROP1..PROP4 (planar, closed, polynomial, periodic)
                // knots: K + M + 2 values
                // weights: K + 1 values
                // control points: 3 * (K + 1) values
                // V(0), V(1)
                let k_upper = pi(1)?;
                let m_deg = pi(2)?;
                if k_upper < 1 || m_deg < 1 || m_deg > k_upper {
                    return Err(CadError::InvalidGeometry(format!(
                        "IGES Type 126 (DE {}) invalid K={k_upper}, M={m_deg}",
                        de.de_line
                    )));
                }
                let n_ctrl = (k_upper as usize) + 1;
                let degree = m_deg as usize;
                let is_planar = pi(3)? != 0;
                let is_closed = pi(4)? != 0;
                let is_polynomial = pi(5)? != 0;
                let _is_periodic = pi(6)?;

                let n_knots = n_ctrl + degree + 1;
                let expected_min = 7 + n_knots + n_ctrl + 3 * n_ctrl + 2;
                if params.len() < expected_min {
                    return Err(CadError::InvalidGeometry(format!(
                        "IGES Type 126 (DE {}) truncated: expected >= {expected_min} params, got {}",
                        de.de_line,
                        params.len()
                    )));
                }

                let mut cursor = 7usize;
                let mut knots = Vec::with_capacity(n_knots);
                for _ in 0..n_knots {
                    knots.push(pf(cursor)?);
                    cursor += 1;
                }
                let mut weights = Vec::with_capacity(n_ctrl);
                for _ in 0..n_ctrl {
                    weights.push(pf(cursor)?);
                    cursor += 1;
                }
                let mut local_control_points = Vec::with_capacity(n_ctrl);
                let mut world_control_points = Vec::with_capacity(n_ctrl);
                for _ in 0..n_ctrl {
                    let x = pf(cursor)?;
                    let y = pf(cursor + 1)?;
                    let z = pf(cursor + 2)?;
                    cursor += 3;
                    let lp = Vec3(x, y, z);
                    let wp = xform.apply_point(lp);
                    local_control_points.push(lp);
                    world_control_points.push(wp);
                }
                let param_start = pf(cursor)?;
                let param_end = pf(cursor + 1)?;
                if param_end <= param_start {
                    return Err(CadError::InvalidGeometry(format!(
                        "IGES Type 126 (DE {}) degenerate parameter range [{param_start}, {param_end}]",
                        de.de_line
                    )));
                }

                // Validate via NurbsCurve & compute arc length & tight curve bounding box
                let curve = NurbsCurve::new(
                    world_control_points.clone(),
                    weights.clone(),
                    degree,
                    knots.clone(),
                    false,
                )?;
                let n_eval = 64usize;
                let mut arc_len = 0.0f64;
                let mut prev_p: Option<Vec3> = None;
                for s_i in 0..=n_eval {
                    let u =
                        param_start + (param_end - param_start) * (s_i as f64) / (n_eval as f64);
                    let pt = curve.evaluate(u)?;
                    expand_bbox(pt);
                    if let Some(pp) = prev_p {
                        arc_len += pp.dist(pt);
                    }
                    prev_p = Some(pt);
                }
                total_curve_length += arc_len;

                entities.push(IgesEntity::NurbsCurve {
                    de_index: de.de_line,
                    label: de.label.clone(),
                    degree,
                    is_planar,
                    is_closed,
                    is_polynomial,
                    knots,
                    weights,
                    local_control_points,
                    world_control_points,
                    param_start,
                    param_end,
                    arc_length: arc_len,
                });
            }
            other => {
                *unsupported_entity_counts.entry(other).or_insert(0) += 1;
            }
        }
    }

    Ok(IgesDocument {
        start_lines: s_lines
            .iter()
            .map(|l| l.get(..72).unwrap_or("").trim_end().to_string())
            .collect(),
        global,
        entities,
        section_counts: [s_lines.len(), g_lines.len(), d_lines.len(), p_lines.len()],
        entity_type_counts,
        unsupported_entity_counts,
        total_curve_length,
        bbox_min,
        bbox_max,
    })
}

/// Chain planar XY curves (`Line`, `CircularArc`, `NurbsCurve`) from a parsed `IgesDocument`
/// into a closed 2D loop and extrude into a watertight 3D solid via `pad_polygon`.
pub fn iges_to_pad(
    doc: &IgesDocument,
    height_mm: f64,
    curve_segments: usize,
) -> CadResult<TriangleMesh> {
    if !height_mm.is_finite() || height_mm <= 0.0 {
        return Err(CadError::InvalidParameter {
            name: "height_mm".to_string(),
            reason: "must be finite and > 0".to_string(),
        });
    }
    let segs = curve_segments.clamp(4, 256);

    // Collect directed 2D polylines from all curve entities
    let mut polylines: Vec<Vec<Vec2>> = Vec::new();
    for entity in &doc.entities {
        match entity {
            IgesEntity::Line {
                world_start,
                world_end,
                ..
            } => {
                polylines.push(vec![
                    Vec2(world_start.0, world_start.1),
                    Vec2(world_end.0, world_end.1),
                ]);
            }
            IgesEntity::CircularArc {
                zt,
                local_center,
                radius,
                start_angle_rad,
                sweep_angle_rad,
                transform,
                ..
            } => {
                let mut pts = Vec::with_capacity(segs + 1);
                for i in 0..=segs {
                    let ang = start_angle_rad + sweep_angle_rad * (i as f64) / (segs as f64);
                    let lp = Vec3(
                        local_center.0 + radius * ang.cos(),
                        local_center.1 + radius * ang.sin(),
                        *zt,
                    );
                    let wp = transform.apply_point(lp);
                    pts.push(Vec2(wp.0, wp.1));
                }
                polylines.push(pts);
            }
            IgesEntity::NurbsCurve {
                degree,
                knots,
                weights,
                world_control_points,
                param_start,
                param_end,
                ..
            } => {
                let curve = NurbsCurve::new(
                    world_control_points.clone(),
                    weights.clone(),
                    *degree,
                    knots.clone(),
                    false,
                )?;
                let mut pts = Vec::with_capacity(segs + 1);
                for i in 0..=segs {
                    let u = param_start + (param_end - param_start) * (i as f64) / (segs as f64);
                    let wp = curve.evaluate(u)?;
                    pts.push(Vec2(wp.0, wp.1));
                }
                polylines.push(pts);
            }
            IgesEntity::Point { .. } | IgesEntity::Transform { .. } => {}
        }
    }

    if polylines.is_empty() {
        return Err(CadError::InvalidProfile(
            "IGES document contains no curve entities to extrude".to_string(),
        ));
    }

    // Chain polylines end-to-end into a closed 2D polygon
    let mut used = vec![false; polylines.len()];
    let mut loop_pts: Vec<Vec2> = polylines.first().cloned().unwrap_or_default();
    if let Some(u0) = used.first_mut() {
        *u0 = true;
    }

    let tol = 1e-2;
    while let Some(&tail) = loop_pts.last() {
        let mut extended = false;
        for (idx, poly) in polylines.iter().enumerate() {
            if *used.get(idx).unwrap_or(&true) {
                continue;
            }
            let (Some(&first), Some(&last)) = (poly.first(), poly.last()) else {
                continue;
            };
            if Vec2(tail.0 - first.0, tail.1 - first.1).norm() <= tol {
                loop_pts.extend(poly.iter().skip(1).copied());
                if let Some(u) = used.get_mut(idx) {
                    *u = true;
                }
                extended = true;
                break;
            } else if Vec2(tail.0 - last.0, tail.1 - last.1).norm() <= tol {
                loop_pts.extend(poly.iter().rev().skip(1).copied());
                if let Some(u) = used.get_mut(idx) {
                    *u = true;
                }
                extended = true;
                break;
            }
        }
        if !extended {
            break;
        }
    }

    if let (Some(&first), Some(&last)) = (loop_pts.first(), loop_pts.last()) {
        if Vec2(first.0 - last.0, first.1 - last.1).norm() <= tol {
            loop_pts.pop();
        }
    }
    if loop_pts.len() < 3 || polygon_signed_area_2d(&loop_pts).abs() <= 1e-6 {
        return Err(CadError::InvalidProfile(
            "IGES curves did not form a valid closed 2D profile".to_string(),
        ));
    }

    pad_polygon(&loop_pts, height_mm, false)
}

/// Entity descriptor for exporting ISO IGES 5.3 files via `export_iges`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum IgesExportEntity {
    Point {
        label: String,
        point: Vec3,
        #[serde(default)]
        transform_index: Option<usize>,
    },
    Line {
        label: String,
        start: Vec3,
        end: Vec3,
        #[serde(default)]
        transform_index: Option<usize>,
    },
    CircularArc {
        label: String,
        zt: f64,
        center: Vec2,
        start: Vec2,
        end: Vec2,
        #[serde(default)]
        transform_index: Option<usize>,
    },
    Transform {
        label: String,
        matrix: IgesTransformMatrix,
        #[serde(default)]
        parent_transform_index: Option<usize>,
    },
    NurbsCurve {
        label: String,
        degree: usize,
        knots: Vec<f64>,
        weights: Vec<f64>,
        control_points: Vec<Vec3>,
        param_start: f64,
        param_end: f64,
        #[serde(default)]
        transform_index: Option<usize>,
    },
}

/// Export specification for generating a valid fixed 80-column ISO IGES 5.3 file.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct IgesExportSpec {
    pub product_id: String,
    pub author: String,
    pub entities: Vec<IgesExportEntity>,
}

fn hollerith(s: &str) -> String {
    format!("{}H{}", s.len(), s)
}

fn format_80col(payload: &str, section: char, seq: usize) -> String {
    let truncated: String = payload
        .chars()
        .map(|c| if c.is_ascii() { c } else { '-' })
        .take(72)
        .collect();
    format!("{truncated:<72}{section}{seq:>7}\n")
}

/// Export a strictly conforming fixed 80-column ISO IGES 5.3 file.
pub fn export_iges(spec: &IgesExportSpec) -> CadResult<String> {
    let mut out = String::new();

    // Start (S) section
    let s_lines = [format!(
        "freecad-rs ISO IGES 5.3 export - {}",
        spec.product_id
    )];
    for (i, line) in s_lines.iter().enumerate() {
        out.push_str(&format_80col(line, 'S', i + 1));
    }

    // Global (G) section
    let prod_h = hollerith(&spec.product_id);
    let file_h = hollerith(&format!("{}.igs", spec.product_id));
    let sys_h = hollerith("freecad-rs");
    let pre_h = hollerith("freecad-rs 0.3.0");
    let units_h = hollerith("MM");
    let date_h = hollerith("20261210.000000");
    let author_h = hollerith(&spec.author);
    let org_h = hollerith("freecad-rs");
    let global_body = format!(
        "1H,,1H;,{prod_h},{file_h},{sys_h},{pre_h},32,38,6,308,15,{prod_h},1.0,2,{units_h},1,0.0,{date_h},1.0E-06,10000.0,{author_h},{org_h},11,0,{date_h};"
    );

    let mut g_chunks: Vec<String> = Vec::new();
    let mut remaining = global_body.as_str();
    while !remaining.is_empty() {
        let take = remaining.len().min(72);
        g_chunks.push(remaining.get(..take).unwrap_or("").to_string());
        remaining = remaining.get(take..).unwrap_or("");
    }
    for (i, chunk) in g_chunks.iter().enumerate() {
        out.push_str(&format_80col(chunk, 'G', i + 1));
    }

    // Precompute DE line number for each entity index (1, 3, 5, ...)
    let de_line_of = |idx: usize| -> usize { 2 * idx + 1 };

    // Build Parameter Data (P) lines and Directory Entry (D) records
    let mut d_records: Vec<String> = Vec::with_capacity(spec.entities.len() * 2);
    let mut p_records: Vec<String> = Vec::new();

    for (idx, ent) in spec.entities.iter().enumerate() {
        let de_line = de_line_of(idx);
        let (et, label, xform_ptr, param_body) = match ent {
            IgesExportEntity::Point {
                label,
                point,
                transform_index,
            } => (
                116u32,
                label.as_str(),
                transform_index.map(de_line_of).unwrap_or(0),
                format!("116,{:.12},{:.12},{:.12},0;", point.0, point.1, point.2),
            ),
            IgesExportEntity::Line {
                label,
                start,
                end,
                transform_index,
            } => (
                110u32,
                label.as_str(),
                transform_index.map(de_line_of).unwrap_or(0),
                format!(
                    "110,{:.12},{:.12},{:.12},{:.12},{:.12},{:.12};",
                    start.0, start.1, start.2, end.0, end.1, end.2
                ),
            ),
            IgesExportEntity::CircularArc {
                label,
                zt,
                center,
                start,
                end,
                transform_index,
            } => (
                100u32,
                label.as_str(),
                transform_index.map(de_line_of).unwrap_or(0),
                format!(
                    "100,{:.12},{:.12},{:.12},{:.12},{:.12},{:.12},{:.12};",
                    zt, center.0, center.1, start.0, start.1, end.0, end.1
                ),
            ),
            IgesExportEntity::Transform {
                label,
                matrix,
                parent_transform_index,
            } => (
                124u32,
                label.as_str(),
                parent_transform_index.map(de_line_of).unwrap_or(0),
                format!(
                    "124,{:.12},{:.12},{:.12},{:.12},{:.12},{:.12},{:.12},{:.12},{:.12},{:.12},{:.12},{:.12};",
                    matrix.r[0][0],
                    matrix.r[0][1],
                    matrix.r[0][2],
                    matrix.t[0],
                    matrix.r[1][0],
                    matrix.r[1][1],
                    matrix.r[1][2],
                    matrix.t[1],
                    matrix.r[2][0],
                    matrix.r[2][1],
                    matrix.r[2][2],
                    matrix.t[2]
                ),
            ),
            IgesExportEntity::NurbsCurve {
                label,
                degree,
                knots,
                weights,
                control_points,
                param_start,
                param_end,
                transform_index,
            } => {
                if control_points.len() < 2 {
                    return Err(CadError::InvalidGeometry(
                        "IGES Type 126 export requires >= 2 control points".to_string(),
                    ));
                }
                let k_upper = control_points.len() - 1;
                let mut s = format!("126,{k_upper},{degree},1,0,0,0");
                for &kv in knots {
                    s.push_str(&format!(",{kv:.12}"));
                }
                for &wv in weights {
                    s.push_str(&format!(",{wv:.12}"));
                }
                for cp in control_points {
                    s.push_str(&format!(",{:.12},{:.12},{:.12}", cp.0, cp.1, cp.2));
                }
                s.push_str(&format!(",{param_start:.12},{param_end:.12},0.0,0.0,1.0;"));
                (
                    126u32,
                    label.as_str(),
                    transform_index.map(de_line_of).unwrap_or(0),
                    s,
                )
            }
        };

        let p_start = p_records.len() + 1;
        let mut p_rem = param_body.as_str();
        let mut p_count = 0usize;
        while !p_rem.is_empty() {
            let take = p_rem.len().min(64);
            let chunk = p_rem.get(..take).unwrap_or("");
            p_rem = p_rem.get(take..).unwrap_or("");
            let p_seq = p_records.len() + 1;
            let p_line = format!("{chunk:<64}{de_line:>8}P{p_seq:>7}\n");
            p_records.push(p_line);
            p_count += 1;
        }

        let lbl: String = label.chars().take(8).collect();
        let d_line1 = format!(
            "{et:>8}{p_start:>8}{:>8}{:>8}{:>8}{:>8}{xform_ptr:>8}{:>8}{:>8}D{:>7}\n",
            0, 1, 0, 0, 0, "00000000", de_line
        );
        let d_line2 = format!(
            "{et:>8}{:>8}{:>8}{p_count:>8}{:>8}{:>8}{:>8}{lbl:>8}{:>8}D{:>7}\n",
            0,
            0,
            0,
            "",
            "",
            0,
            de_line + 1
        );
        d_records.push(d_line1);
        d_records.push(d_line2);
    }

    for line in &d_records {
        out.push_str(line);
    }
    for line in &p_records {
        out.push_str(line);
    }

    let t_payload = format!(
        "S{:>7}G{:>7}D{:>7}P{:>7}",
        s_lines.len(),
        g_chunks.len(),
        d_records.len(),
        p_records.len()
    );
    out.push_str(&format_80col(&t_payload, 'T', 1));
    Ok(out)
}

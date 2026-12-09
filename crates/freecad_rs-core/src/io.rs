use crate::error::{CadError, CadResult};
use crate::math::Vec3;
use crate::mesh::{analyze_mesh, weld_vertices, TriangleMesh};
use serde::{Deserialize, Serialize};
use std::ops::Sub;

fn triangle_normal(a: Vec3, b: Vec3, c: Vec3) -> Vec3 {
    b.sub(a).cross(c.sub(a)).normalized().unwrap_or(Vec3::ZERO)
}

/// Write a triangle mesh to standard binary STL bytes.
pub fn write_stl_binary(mesh: &TriangleMesh, header_text: &str) -> CadResult<Vec<u8>> {
    let tri_count: u32 = u32::try_from(mesh.triangles.len())
        .map_err(|_| CadError::IoError("mesh has too many triangles for binary STL".to_string()))?;

    let mut buf = Vec::with_capacity(84 + mesh.triangles.len() * 50);

    // 80-byte deterministic header (never starts with "solid " to avoid parser ambiguity)
    let mut header = [0u8; 80];
    let safe_header = if header_text.trim_start().starts_with("solid") {
        format!("freecad-rs binary STL: {}", header_text)
    } else if header_text.is_empty() {
        "freecad-rs binary STL".to_string()
    } else {
        header_text.to_string()
    };
    let hbytes = safe_header.as_bytes();
    let copy_len = hbytes.len().min(80);
    if let (Some(dst), Some(src)) = (header.get_mut(..copy_len), hbytes.get(..copy_len)) {
        dst.copy_from_slice(src);
    }
    buf.extend_from_slice(&header);
    buf.extend_from_slice(&tri_count.to_le_bytes());

    let push_vec3 = |out: &mut Vec<u8>, v: Vec3| {
        out.extend_from_slice(&(v.0 as f32).to_le_bytes());
        out.extend_from_slice(&(v.1 as f32).to_le_bytes());
        out.extend_from_slice(&(v.2 as f32).to_le_bytes());
    };

    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            return Err(CadError::IoError(
                "triangle references out-of-bounds vertex".to_string(),
            ));
        };
        let n = triangle_normal(a, b, c);
        push_vec3(&mut buf, n);
        push_vec3(&mut buf, a);
        push_vec3(&mut buf, b);
        push_vec3(&mut buf, c);
        buf.extend_from_slice(&0u16.to_le_bytes());
    }

    Ok(buf)
}

fn read_f32_le(bytes: &[u8], offset: usize) -> CadResult<f64> {
    let slice = bytes
        .get(offset..offset + 4)
        .ok_or_else(|| CadError::IoError("unexpected EOF in binary STL".to_string()))?;
    let arr: [u8; 4] = slice
        .try_into()
        .map_err(|_| CadError::IoError("failed to decode f32 in binary STL".to_string()))?;
    let v = f32::from_le_bytes(arr) as f64;
    if !v.is_finite() {
        return Err(CadError::IoError(
            "non-finite float in binary STL".to_string(),
        ));
    }
    Ok(v)
}

/// Read a binary STL buffer and weld shared vertices into a topological `TriangleMesh`.
pub fn read_stl_binary(bytes: &[u8]) -> CadResult<TriangleMesh> {
    if bytes.len() < 84 {
        return Err(CadError::IoError(
            "binary STL buffer shorter than 84-byte header".to_string(),
        ));
    }
    let count_slice = bytes
        .get(80..84)
        .ok_or_else(|| CadError::IoError("missing triangle count in binary STL".to_string()))?;
    let count_arr: [u8; 4] = count_slice
        .try_into()
        .map_err(|_| CadError::IoError("invalid triangle count bytes".to_string()))?;
    let tri_count = u32::from_le_bytes(count_arr) as usize;
    let expected_len =
        84usize
            .checked_add(tri_count.checked_mul(50).ok_or_else(|| {
                CadError::IoError("binary STL triangle count overflow".to_string())
            })?)
            .ok_or_else(|| CadError::IoError("binary STL size overflow".to_string()))?;

    if bytes.len() != expected_len {
        return Err(CadError::IoError(format!(
            "binary STL byte length mismatch: expected {expected_len}, got {}",
            bytes.len()
        )));
    }

    let mut vertices = Vec::with_capacity(tri_count * 3);
    let mut triangles = Vec::with_capacity(tri_count);

    for i in 0..tri_count {
        let base = 84 + i * 50;
        // Skip normal (12 bytes), read 3 vertices (36 bytes)
        let a = Vec3(
            read_f32_le(bytes, base + 12)?,
            read_f32_le(bytes, base + 16)?,
            read_f32_le(bytes, base + 20)?,
        );
        let b = Vec3(
            read_f32_le(bytes, base + 24)?,
            read_f32_le(bytes, base + 28)?,
            read_f32_le(bytes, base + 32)?,
        );
        let c = Vec3(
            read_f32_le(bytes, base + 36)?,
            read_f32_le(bytes, base + 40)?,
            read_f32_le(bytes, base + 44)?,
        );
        let idx = vertices.len();
        vertices.push(a);
        vertices.push(b);
        vertices.push(c);
        triangles.push([idx, idx + 1, idx + 2]);
    }

    Ok(weld_vertices(
        &TriangleMesh {
            vertices,
            triangles,
        },
        1e-5,
    ))
}

/// Write a triangle mesh to deterministic ASCII STL format.
pub fn write_stl_ascii(mesh: &TriangleMesh, solid_name: &str) -> CadResult<String> {
    let name = if solid_name.trim().is_empty() {
        "freecad_rs_solid"
    } else {
        solid_name.trim()
    };
    let mut out = String::with_capacity(mesh.triangles.len() * 160 + 64);
    out.push_str(&format!("solid {name}\n"));

    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            return Err(CadError::IoError(
                "triangle references out-of-bounds vertex".to_string(),
            ));
        };
        let n = triangle_normal(a, b, c);
        out.push_str(&format!(
            "  facet normal {:.8e} {:.8e} {:.8e}\n",
            n.0, n.1, n.2
        ));
        out.push_str("    outer loop\n");
        out.push_str(&format!(
            "      vertex {:.8e} {:.8e} {:.8e}\n",
            a.0, a.1, a.2
        ));
        out.push_str(&format!(
            "      vertex {:.8e} {:.8e} {:.8e}\n",
            b.0, b.1, b.2
        ));
        out.push_str(&format!(
            "      vertex {:.8e} {:.8e} {:.8e}\n",
            c.0, c.1, c.2
        ));
        out.push_str("    endloop\n");
        out.push_str("  endfacet\n");
    }

    out.push_str(&format!("endsolid {name}\n"));
    Ok(out)
}

/// Read an ASCII STL string and weld shared vertices into a topological `TriangleMesh`.
pub fn read_stl_ascii(text: &str) -> CadResult<TriangleMesh> {
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    let mut facet_verts: Vec<Vec3> = Vec::with_capacity(3);
    let mut saw_solid = false;

    for raw_line in text.lines() {
        let line = raw_line.trim();
        if line.is_empty() {
            continue;
        }
        let mut parts = line.split_whitespace();
        let Some(keyword) = parts.next() else {
            continue;
        };
        if keyword.eq_ignore_ascii_case("solid") {
            saw_solid = true;
        } else if keyword.eq_ignore_ascii_case("vertex") {
            let x: f64 = parts
                .next()
                .ok_or_else(|| CadError::IoError("missing vertex x in ASCII STL".to_string()))?
                .parse()
                .map_err(|_| CadError::IoError("invalid vertex x in ASCII STL".to_string()))?;
            let y: f64 = parts
                .next()
                .ok_or_else(|| CadError::IoError("missing vertex y in ASCII STL".to_string()))?
                .parse()
                .map_err(|_| CadError::IoError("invalid vertex y in ASCII STL".to_string()))?;
            let z: f64 = parts
                .next()
                .ok_or_else(|| CadError::IoError("missing vertex z in ASCII STL".to_string()))?
                .parse()
                .map_err(|_| CadError::IoError("invalid vertex z in ASCII STL".to_string()))?;
            let v = Vec3(x, y, z);
            if !v.is_finite() {
                return Err(CadError::IoError(
                    "non-finite vertex in ASCII STL".to_string(),
                ));
            }
            facet_verts.push(v);
        } else if keyword.eq_ignore_ascii_case("endfacet") {
            if facet_verts.len() != 3 {
                return Err(CadError::IoError(format!(
                    "ASCII STL facet expected 3 vertices, got {}",
                    facet_verts.len()
                )));
            }
            let base = vertices.len();
            vertices.extend_from_slice(&facet_verts);
            triangles.push([base, base + 1, base + 2]);
            facet_verts.clear();
        }
    }

    if !saw_solid || triangles.is_empty() {
        return Err(CadError::IoError(
            "invalid or empty ASCII STL content".to_string(),
        ));
    }

    Ok(weld_vertices(
        &TriangleMesh {
            vertices,
            triangles,
        },
        1e-6,
    ))
}

/// Auto-detect binary vs ASCII STL and parse into a `TriangleMesh`.
pub fn read_stl_auto(bytes: &[u8]) -> CadResult<TriangleMesh> {
    let looks_ascii = std::str::from_utf8(bytes)
        .ok()
        .map(|s| {
            let trimmed = s.trim_start();
            trimmed.starts_with("solid") && s.contains("facet normal") && s.contains("endsolid")
        })
        .unwrap_or(false);

    if looks_ascii {
        let text = std::str::from_utf8(bytes)
            .map_err(|_| CadError::IoError("invalid UTF-8 in ASCII STL".to_string()))?;
        read_stl_ascii(text)
    } else {
        read_stl_binary(bytes)
    }
}

/// Write a triangle mesh to deterministic Wavefront OBJ format.
pub fn write_obj(mesh: &TriangleMesh, object_name: &str) -> CadResult<String> {
    let name = if object_name.trim().is_empty() {
        "freecad_rs_object"
    } else {
        object_name.trim()
    };
    let mut out = String::with_capacity(mesh.vertices.len() * 48 + mesh.triangles.len() * 24 + 64);
    out.push_str("# Generated by freecad-rs\n");
    out.push_str(&format!("o {name}\n"));
    for v in &mesh.vertices {
        out.push_str(&format!("v {:.10} {:.10} {:.10}\n", v.0, v.1, v.2));
    }
    for &[i0, i1, i2] in &mesh.triangles {
        if i0 >= mesh.vertices.len() || i1 >= mesh.vertices.len() || i2 >= mesh.vertices.len() {
            return Err(CadError::IoError(
                "triangle references out-of-bounds vertex in OBJ export".to_string(),
            ));
        }
        out.push_str(&format!("f {} {} {}\n", i0 + 1, i1 + 1, i2 + 1));
    }
    Ok(out)
}

/// Read a Wavefront OBJ string into a `TriangleMesh` (supports v, f with v/vt/vn, negative indices, n-gons).
pub fn read_obj(text: &str) -> CadResult<TriangleMesh> {
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();

    for raw_line in text.lines() {
        let line = raw_line.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        let mut parts = line.split_whitespace();
        let Some(tag) = parts.next() else {
            continue;
        };
        match tag {
            "v" => {
                let x: f64 = parts
                    .next()
                    .ok_or_else(|| CadError::IoError("missing OBJ vertex x".to_string()))?
                    .parse()
                    .map_err(|_| CadError::IoError("invalid OBJ vertex x".to_string()))?;
                let y: f64 = parts
                    .next()
                    .ok_or_else(|| CadError::IoError("missing OBJ vertex y".to_string()))?
                    .parse()
                    .map_err(|_| CadError::IoError("invalid OBJ vertex y".to_string()))?;
                let z: f64 = parts
                    .next()
                    .ok_or_else(|| CadError::IoError("missing OBJ vertex z".to_string()))?
                    .parse()
                    .map_err(|_| CadError::IoError("invalid OBJ vertex z".to_string()))?;
                let v = Vec3(x, y, z);
                if !v.is_finite() {
                    return Err(CadError::IoError("non-finite OBJ vertex".to_string()));
                }
                vertices.push(v);
            }
            "f" => {
                let mut face_indices = Vec::new();
                for token in parts {
                    let v_part = token.split('/').next().unwrap_or("");
                    let raw_idx: isize = v_part.parse().map_err(|_| {
                        CadError::IoError(format!("invalid OBJ face vertex index `{token}`"))
                    })?;
                    let idx = if raw_idx > 0 {
                        (raw_idx - 1) as usize
                    } else if raw_idx < 0 {
                        let resolved = (vertices.len() as isize) + raw_idx;
                        if resolved < 0 {
                            return Err(CadError::IoError(
                                "negative OBJ vertex index out of range".to_string(),
                            ));
                        }
                        resolved as usize
                    } else {
                        return Err(CadError::IoError(
                            "OBJ vertex index cannot be 0".to_string(),
                        ));
                    };
                    if idx >= vertices.len() {
                        return Err(CadError::IoError(
                            "OBJ face references out-of-bounds vertex".to_string(),
                        ));
                    }
                    face_indices.push(idx);
                }
                if face_indices.len() >= 3 {
                    let first = face_indices.first().copied().unwrap_or(0);
                    for i in 1..(face_indices.len() - 1) {
                        if let (Some(&b), Some(&c)) = (face_indices.get(i), face_indices.get(i + 1))
                        {
                            triangles.push([first, b, c]);
                        }
                    }
                }
            }
            _ => {}
        }
    }

    if triangles.is_empty() {
        return Err(CadError::IoError("OBJ file contains no faces".to_string()));
    }

    Ok(weld_vertices(
        &TriangleMesh {
            vertices,
            triangles,
        },
        1e-7,
    ))
}

/// Summary metadata extracted from or written to a STEP AP214/AP242 ISO-10303-21 exchange file.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct StepSummary {
    pub schema: String,
    pub product_name: String,
    pub vertex_count: usize,
    pub face_count: usize,
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub volume: f64,
    pub surface_area: f64,
    pub watertight: bool,
    pub euler_characteristic: i64,
}

/// Emit a deterministic ISO-10303-21 STEP AP214 faceted B-rep summary text for a mesh.
pub fn write_step_summary(mesh: &TriangleMesh, product_name: &str) -> CadResult<String> {
    let m = analyze_mesh(mesh);
    let name = if product_name.trim().is_empty() {
        "FREECAD_RS_PART"
    } else {
        product_name.trim()
    };

    let mut out = String::new();
    out.push_str("ISO-10303-21;\n");
    out.push_str("HEADER;\n");
    out.push_str(&format!(
        "FILE_DESCRIPTION(('freecad-rs STEP summary; vol={:.6}; area={:.6}; watertight={}; euler={}'),'2;1');\n",
        m.volume, m.surface_area, m.watertight, m.euler_characteristic
    ));
    out.push_str(&format!(
        "FILE_NAME('{name}.step','2026-01-01T00:00:00',('freecad-rs'),('freecad-rs'),'freecad-rs 0.3.0','freecad-rs','');\n"
    ));
    out.push_str("FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\n");
    out.push_str("ENDSEC;\n");
    out.push_str("DATA;\n");
    out.push_str(&format!("#1=PRODUCT('{name}','{name}','',(#2));\n"));
    out.push_str("#2=PRODUCT_CONTEXT('',#3,'mechanical');\n");
    out.push_str("#3=APPLICATION_CONTEXT('automotive design');\n");
    out.push_str(&format!(
        "/* BBOX_MIN=({:.6},{:.6},{:.6}) BBOX_MAX=({:.6},{:.6},{:.6}) */\n",
        m.bbox_min[0], m.bbox_min[1], m.bbox_min[2], m.bbox_max[0], m.bbox_max[1], m.bbox_max[2]
    ));

    let mut next_id = 10usize;
    let first_pt_id = next_id;
    for v in &mesh.vertices {
        out.push_str(&format!(
            "#{next_id}=CARTESIAN_POINT('',({:.8},{:.8},{:.8}));\n",
            v.0, v.1, v.2
        ));
        next_id += 1;
    }
    for &[i0, i1, i2] in &mesh.triangles {
        out.push_str(&format!(
            "#{next_id}=POLY_LOOP('',(#{},#{},#{}));\n",
            first_pt_id + i0,
            first_pt_id + i1,
            first_pt_id + i2
        ));
        next_id += 1;
    }

    out.push_str("ENDSEC;\n");
    out.push_str("END-ISO-10303-21;\n");
    Ok(out)
}

/// Parse an ISO-10303-21 STEP file/summary into a structured `StepSummary`.
pub fn parse_step_summary(text: &str) -> CadResult<StepSummary> {
    if !text.contains("ISO-10303-21") {
        return Err(CadError::IoError(
            "not a valid ISO-10303-21 STEP file".to_string(),
        ));
    }

    let mut schema = "UNKNOWN".to_string();
    let mut product_name = "UNNAMED".to_string();
    let mut points: Vec<Vec3> = Vec::new();
    let mut face_count = 0usize;
    let mut parsed_vol: Option<f64> = None;
    let mut parsed_area: Option<f64> = None;
    let mut parsed_watertight: Option<bool> = None;
    let mut parsed_euler: Option<i64> = None;

    for raw in text.lines() {
        let line = raw.trim();
        if line.starts_with("FILE_SCHEMA") {
            if let Some(s) = extract_first_quoted(line) {
                schema = s;
            }
        } else if line.starts_with("FILE_DESCRIPTION") {
            if let Some(desc) = extract_first_quoted(line) {
                for part in desc.split(';') {
                    let kv = part.trim();
                    if let Some(v) = kv.strip_prefix("vol=") {
                        parsed_vol = v.trim().parse().ok();
                    } else if let Some(v) = kv.strip_prefix("area=") {
                        parsed_area = v.trim().parse().ok();
                    } else if let Some(v) = kv.strip_prefix("watertight=") {
                        parsed_watertight = v.trim().parse().ok();
                    } else if let Some(v) = kv.strip_prefix("euler=") {
                        parsed_euler = v.trim().parse().ok();
                    }
                }
            }
        } else if line.contains("=PRODUCT(") {
            if let Some(name) = extract_first_quoted(line) {
                product_name = name;
            }
        } else if line.contains("=CARTESIAN_POINT(") {
            if let Some(v) = parse_cartesian_point(line) {
                points.push(v);
            }
        } else if line.contains("=POLY_LOOP(") || line.contains("=ADVANCED_FACE(") {
            face_count += 1;
        }
    }

    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for p in &points {
        min[0] = min[0].min(p.0);
        min[1] = min[1].min(p.1);
        min[2] = min[2].min(p.2);
        max[0] = max[0].max(p.0);
        max[1] = max[1].max(p.1);
        max[2] = max[2].max(p.2);
    }
    if points.is_empty() {
        min = [0.0, 0.0, 0.0];
        max = [0.0, 0.0, 0.0];
    }

    Ok(StepSummary {
        schema,
        product_name,
        vertex_count: points.len(),
        face_count,
        bbox_min: min,
        bbox_max: max,
        volume: parsed_vol.unwrap_or(0.0),
        surface_area: parsed_area.unwrap_or(0.0),
        watertight: parsed_watertight.unwrap_or(false),
        euler_characteristic: parsed_euler.unwrap_or(0),
    })
}

fn extract_first_quoted(s: &str) -> Option<String> {
    let start = s.find('\'')?;
    let rest = s.get(start + 1..)?;
    let end = rest.find('\'')?;
    Some(rest.get(..end)?.to_string())
}

fn parse_cartesian_point(line: &str) -> Option<Vec3> {
    let open = line.rfind('(')?;
    let rest = line.get(open + 1..)?;
    let close = rest.find(')')?;
    let coords = rest.get(..close)?;
    let mut nums = coords.split(',').map(|s| s.trim().parse::<f64>().ok());
    let x = nums.next()??;
    let y = nums.next()??;
    let z = nums.next()??;
    if x.is_finite() && y.is_finite() && z.is_finite() {
        Some(Vec3(x, y, z))
    } else {
        None
    }
}

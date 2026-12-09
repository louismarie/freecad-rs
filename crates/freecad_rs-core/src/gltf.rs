use crate::error::{CadError, CadResult};
use crate::math::Vec3;
use crate::mesh::{compact_mesh, weld_vertices, TriangleMesh};
use serde::{Deserialize, Serialize};
use serde_json::json;
use std::io::{Cursor, Read, Write};
use std::ops::Sub;
use zip::write::SimpleFileOptions;
use zip::{CompressionMethod, ZipArchive, ZipWriter};

const GLB_MAGIC: u32 = 0x4654_6C67; // "glTF"
const GLB_VERSION: u32 = 2;
const GLB_CHUNK_JSON: u32 = 0x4E4F_534A; // "JSON"
const GLB_CHUNK_BIN: u32 = 0x004E_4942; // "BIN\0"
const MAX_GLTF_BYTES: usize = 64 * 1024 * 1024;
const MAX_3MF_UNCOMPRESSED_BYTES: u64 = 64 * 1024 * 1024;
const MAX_3MF_RATIO: u64 = 100;

/// Validation & schema report produced when reading/validating a glTF 2.0 or GLB file.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct GltfValidationReport {
    pub valid: bool,
    pub format: String,
    pub version: String,
    pub generator: String,
    pub vertex_count: usize,
    pub normal_count: usize,
    pub index_count: usize,
    pub triangle_count: usize,
    pub position_min: [f32; 3],
    pub position_max: [f32; 3],
    pub buffer_byte_length: usize,
    pub json_chunk_bytes: usize,
    pub bin_chunk_bytes: usize,
}

/// Summary produced when reading a 3MF OPC ZIP package.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ThreeMfSummary {
    pub unit: String,
    pub object_count: usize,
    pub vertex_count: usize,
    pub triangle_count: usize,
    pub entries: Vec<String>,
}

/// Build flat-shaded per-triangle-corner buffers `(positions, normals, indices, pos_min, pos_max)`
/// so sharp CAD edges render crisply in glTF 2.0 viewers while conserving exact geometry.
#[allow(clippy::type_complexity)]
fn build_gltf_buffers(
    mesh: &TriangleMesh,
) -> CadResult<(
    Vec<f32>,
    Vec<f32>,
    Vec<u32>,
    [f32; 3],
    [f32; 3],
    [f32; 3],
    [f32; 3],
)> {
    let clean = compact_mesh(mesh);
    if clean.vertices.is_empty() || clean.triangles.is_empty() {
        return Err(CadError::IoError(
            "cannot export empty mesh to glTF/GLB".to_string(),
        ));
    }

    let vert_count = clean
        .triangles
        .len()
        .checked_mul(3)
        .ok_or_else(|| CadError::IoError("mesh triangle count overflow".to_string()))?;
    if vert_count > u32::MAX as usize {
        return Err(CadError::IoError(
            "mesh vertex count exceeds glTF u32 index limit".to_string(),
        ));
    }

    let mut positions = Vec::with_capacity(vert_count * 3);
    let mut normals = Vec::with_capacity(vert_count * 3);
    let mut indices = Vec::with_capacity(vert_count);

    let mut pmin = [f32::INFINITY; 3];
    let mut pmax = [f32::NEG_INFINITY; 3];
    let mut nmin = [f32::INFINITY; 3];
    let mut nmax = [f32::NEG_INFINITY; 3];

    for &[i0, i1, i2] in &clean.triangles {
        let (Some(&a), Some(&b), Some(&c)) = (
            clean.vertices.get(i0),
            clean.vertices.get(i1),
            clean.vertices.get(i2),
        ) else {
            return Err(CadError::IoError(
                "triangle references out-of-bounds vertex in glTF export".to_string(),
            ));
        };
        if !a.is_finite() || !b.is_finite() || !c.is_finite() {
            return Err(CadError::IoError(
                "non-finite vertex coordinate in glTF export".to_string(),
            ));
        }
        let n = b
            .sub(a)
            .cross(c.sub(a))
            .normalized()
            .unwrap_or(Vec3(0.0, 0.0, 1.0));
        let nf = [n.0 as f32, n.1 as f32, n.2 as f32];
        for axis in 0..3 {
            nmin[axis] = nmin[axis].min(nf[axis]);
            nmax[axis] = nmax[axis].max(nf[axis]);
        }

        for v in [a, b, c] {
            let idx = (positions.len() / 3) as u32;
            let vf = [v.0 as f32, v.1 as f32, v.2 as f32];
            for axis in 0..3 {
                pmin[axis] = pmin[axis].min(vf[axis]);
                pmax[axis] = pmax[axis].max(vf[axis]);
            }
            positions.extend_from_slice(&vf);
            normals.extend_from_slice(&nf);
            indices.push(idx);
        }
    }

    Ok((positions, normals, indices, pmin, pmax, nmin, nmax))
}

fn assemble_gltf_payload(
    mesh: &TriangleMesh,
    name: &str,
    embed_uri: bool,
) -> CadResult<(String, Vec<u8>)> {
    let (positions, normals, indices, pmin, pmax, nmin, nmax) = build_gltf_buffers(mesh)?;
    let v_count = positions.len() / 3;
    let i_count = indices.len();
    let max_idx = i_count.saturating_sub(1);

    let pos_bytes_len = positions.len() * 4;
    let norm_bytes_len = normals.len() * 4;
    let idx_bytes_len = indices.len() * 4;
    let total_bin = pos_bytes_len + norm_bytes_len + idx_bytes_len;

    let mut bin = Vec::with_capacity(total_bin + 4);
    for &f in &positions {
        bin.extend_from_slice(&f.to_le_bytes());
    }
    for &f in &normals {
        bin.extend_from_slice(&f.to_le_bytes());
    }
    for &u in &indices {
        bin.extend_from_slice(&u.to_le_bytes());
    }

    let safe_name = if name.trim().is_empty() {
        "freecad_rs_solid"
    } else {
        name.trim()
    };

    let buffer_obj = if embed_uri {
        let b64 = base64_encode(&bin);
        json!({
            "byteLength": bin.len(),
            "uri": format!("data:application/octet-stream;base64,{b64}")
        })
    } else {
        json!({
            "byteLength": bin.len()
        })
    };

    let doc = json!({
        "asset": {
            "version": "2.0",
            "generator": "freecad-rs"
        },
        "scene": 0,
        "scenes": [
            {
                "name": safe_name,
                "nodes": [0]
            }
        ],
        "nodes": [
            {
                "name": safe_name,
                "mesh": 0
            }
        ],
        "meshes": [
            {
                "name": safe_name,
                "primitives": [
                    {
                        "attributes": {
                            "POSITION": 0,
                            "NORMAL": 1
                        },
                        "indices": 2,
                        "mode": 4
                    }
                ]
            }
        ],
        "buffers": [buffer_obj],
        "bufferViews": [
            {
                "buffer": 0,
                "byteOffset": 0,
                "byteLength": pos_bytes_len,
                "target": 34962
            },
            {
                "buffer": 0,
                "byteOffset": pos_bytes_len,
                "byteLength": norm_bytes_len,
                "target": 34962
            },
            {
                "buffer": 0,
                "byteOffset": pos_bytes_len + norm_bytes_len,
                "byteLength": idx_bytes_len,
                "target": 34963
            }
        ],
        "accessors": [
            {
                "bufferView": 0,
                "byteOffset": 0,
                "componentType": 5126,
                "count": v_count,
                "type": "VEC3",
                "min": [pmin[0], pmin[1], pmin[2]],
                "max": [pmax[0], pmax[1], pmax[2]]
            },
            {
                "bufferView": 1,
                "byteOffset": 0,
                "componentType": 5126,
                "count": v_count,
                "type": "VEC3",
                "min": [nmin[0], nmin[1], nmin[2]],
                "max": [nmax[0], nmax[1], nmax[2]]
            },
            {
                "bufferView": 2,
                "byteOffset": 0,
                "componentType": 5125,
                "count": i_count,
                "type": "SCALAR",
                "min": [0],
                "max": [max_idx]
            }
        ]
    });

    let json_str = if embed_uri {
        serde_json::to_string_pretty(&doc)
    } else {
        serde_json::to_string(&doc)
    }
    .map_err(|e| CadError::IoError(format!("failed to serialize glTF JSON: {e}")))?;

    Ok((json_str, bin))
}

/// Export a `TriangleMesh` to standalone ASCII glTF 2.0 JSON (with embedded base64 binary buffer,
/// `POSITION`, `NORMAL`, `INDICES` accessors, and exact bounding `min`/`max`).
pub fn write_gltf(mesh: &TriangleMesh, name: &str) -> CadResult<String> {
    let (json_str, _) = assemble_gltf_payload(mesh, name, true)?;
    Ok(json_str)
}

/// Export a `TriangleMesh` to binary glTF 2.0 (`.glb` container with 12-byte header,
/// 4-byte aligned `JSON` chunk, and 4-byte aligned `BIN\0` chunk).
pub fn write_glb(mesh: &TriangleMesh, name: &str) -> CadResult<Vec<u8>> {
    let (json_str, mut bin) = assemble_gltf_payload(mesh, name, false)?;
    let mut json_bytes = json_str.into_bytes();
    while json_bytes.len() % 4 != 0 {
        json_bytes.push(0x20); // space padding required by glTF 2.0 spec §4.4
    }
    while bin.len() % 4 != 0 {
        bin.push(0x00); // zero padding required by glTF 2.0 spec §4.4
    }

    let total_len = 12usize
        .checked_add(8 + json_bytes.len())
        .and_then(|v| v.checked_add(8 + bin.len()))
        .ok_or_else(|| CadError::IoError("GLB byte length overflow".to_string()))?;
    let total_len_u32 = u32::try_from(total_len)
        .map_err(|_| CadError::IoError("GLB exceeds 4 GiB limit".to_string()))?;
    let json_len_u32 = u32::try_from(json_bytes.len())
        .map_err(|_| CadError::IoError("GLB JSON chunk too large".to_string()))?;
    let bin_len_u32 = u32::try_from(bin.len())
        .map_err(|_| CadError::IoError("GLB BIN chunk too large".to_string()))?;

    let mut out = Vec::with_capacity(total_len);
    out.extend_from_slice(&GLB_MAGIC.to_le_bytes());
    out.extend_from_slice(&GLB_VERSION.to_le_bytes());
    out.extend_from_slice(&total_len_u32.to_le_bytes());

    out.extend_from_slice(&json_len_u32.to_le_bytes());
    out.extend_from_slice(&GLB_CHUNK_JSON.to_le_bytes());
    out.extend_from_slice(&json_bytes);

    out.extend_from_slice(&bin_len_u32.to_le_bytes());
    out.extend_from_slice(&GLB_CHUNK_BIN.to_le_bytes());
    out.extend_from_slice(&bin);

    Ok(out)
}

fn read_u32_le(bytes: &[u8], off: usize) -> CadResult<u32> {
    let slice = bytes
        .get(off..off + 4)
        .ok_or_else(|| CadError::IoError("unexpected EOF reading u32 in GLB".to_string()))?;
    let arr: [u8; 4] = slice
        .try_into()
        .map_err(|_| CadError::IoError("invalid u32 bytes in GLB".to_string()))?;
    Ok(u32::from_le_bytes(arr))
}

fn read_u16_le(bytes: &[u8], off: usize) -> CadResult<u16> {
    let slice = bytes
        .get(off..off + 2)
        .ok_or_else(|| CadError::IoError("unexpected EOF reading u16 in GLB".to_string()))?;
    let arr: [u8; 2] = slice
        .try_into()
        .map_err(|_| CadError::IoError("invalid u16 bytes in GLB".to_string()))?;
    Ok(u16::from_le_bytes(arr))
}

fn read_f32_le(bytes: &[u8], off: usize) -> CadResult<f32> {
    let slice = bytes
        .get(off..off + 4)
        .ok_or_else(|| CadError::IoError("unexpected EOF reading f32 in GLB".to_string()))?;
    let arr: [u8; 4] = slice
        .try_into()
        .map_err(|_| CadError::IoError("invalid f32 bytes in GLB".to_string()))?;
    let v = f32::from_le_bytes(arr);
    if !v.is_finite() {
        return Err(CadError::IoError(
            "non-finite f32 in glTF buffer".to_string(),
        ));
    }
    Ok(v)
}

fn parse_gltf_json_and_bin(
    doc: &serde_json::Value,
    bin: &[u8],
    format: &str,
    json_chunk_bytes: usize,
) -> CadResult<(TriangleMesh, GltfValidationReport)> {
    let version = doc
        .get("asset")
        .and_then(|a| a.get("version"))
        .and_then(|v| v.as_str())
        .ok_or_else(|| CadError::IoError("glTF missing asset.version".to_string()))?
        .to_string();
    if !version.starts_with("2.") {
        return Err(CadError::IoError(format!(
            "unsupported glTF version `{version}` (expected 2.x)"
        )));
    }
    let generator = doc
        .get("asset")
        .and_then(|a| a.get("generator"))
        .and_then(|v| v.as_str())
        .unwrap_or("")
        .to_string();

    let accessors = doc
        .get("accessors")
        .and_then(|v| v.as_array())
        .ok_or_else(|| CadError::IoError("glTF missing accessors array".to_string()))?;
    let buffer_views = doc
        .get("bufferViews")
        .and_then(|v| v.as_array())
        .ok_or_else(|| CadError::IoError("glTF missing bufferViews array".to_string()))?;
    let meshes = doc
        .get("meshes")
        .and_then(|v| v.as_array())
        .ok_or_else(|| CadError::IoError("glTF missing meshes array".to_string()))?;

    let prim = meshes
        .first()
        .and_then(|m| m.get("primitives"))
        .and_then(|p| p.as_array())
        .and_then(|arr| arr.first())
        .ok_or_else(|| CadError::IoError("glTF has no mesh primitives".to_string()))?;

    let pos_acc_idx = prim
        .get("attributes")
        .and_then(|a| a.get("POSITION"))
        .and_then(|v| v.as_u64())
        .ok_or_else(|| CadError::IoError("glTF primitive missing POSITION attribute".to_string()))?
        as usize;
    let norm_acc_idx = prim
        .get("attributes")
        .and_then(|a| a.get("NORMAL"))
        .and_then(|v| v.as_u64())
        .map(|v| v as usize);
    let idx_acc_idx = prim
        .get("indices")
        .and_then(|v| v.as_u64())
        .map(|v| v as usize);

    let read_accessor_slice =
        |acc_idx: usize| -> CadResult<(&serde_json::Value, &[u8], usize, usize)> {
            let acc = accessors.get(acc_idx).ok_or_else(|| {
                CadError::IoError(format!("glTF accessor index {acc_idx} out of bounds"))
            })?;
            let bv_idx = acc
                .get("bufferView")
                .and_then(|v| v.as_u64())
                .ok_or_else(|| CadError::IoError("glTF accessor missing bufferView".to_string()))?
                as usize;
            let bv = buffer_views.get(bv_idx).ok_or_else(|| {
                CadError::IoError(format!("glTF bufferView index {bv_idx} out of bounds"))
            })?;
            let bv_off = bv.get("byteOffset").and_then(|v| v.as_u64()).unwrap_or(0) as usize;
            let bv_len = bv
                .get("byteLength")
                .and_then(|v| v.as_u64())
                .ok_or_else(|| {
                    CadError::IoError("glTF bufferView missing byteLength".to_string())
                })? as usize;
            let acc_off = acc.get("byteOffset").and_then(|v| v.as_u64()).unwrap_or(0) as usize;
            let count = acc
                .get("count")
                .and_then(|v| v.as_u64())
                .ok_or_else(|| CadError::IoError("glTF accessor missing count".to_string()))?
                as usize;
            let stride = bv.get("byteStride").and_then(|v| v.as_u64()).unwrap_or(0) as usize;
            let start = bv_off
                .checked_add(acc_off)
                .ok_or_else(|| CadError::IoError("glTF buffer offset overflow".to_string()))?;
            let end = bv_off
                .checked_add(bv_len)
                .ok_or_else(|| CadError::IoError("glTF buffer end overflow".to_string()))?;
            let slice = bin.get(start..end).ok_or_else(|| {
                CadError::IoError("glTF bufferView slice exceeds binary buffer".to_string())
            })?;
            Ok((acc, slice, count, stride))
        };

    // Decode POSITION
    let (pos_acc, pos_slice, pos_count, pos_stride) = read_accessor_slice(pos_acc_idx)?;
    let pos_step = if pos_stride == 0 { 12 } else { pos_stride };
    if pos_step < 12 || pos_count == 0 {
        return Err(CadError::IoError(
            "invalid glTF POSITION accessor".to_string(),
        ));
    }
    let mut vertices = Vec::with_capacity(pos_count);
    let mut actual_min = [f32::INFINITY; 3];
    let mut actual_max = [f32::NEG_INFINITY; 3];
    for i in 0..pos_count {
        let base = i
            .checked_mul(pos_step)
            .ok_or_else(|| CadError::IoError("glTF position offset overflow".to_string()))?;
        let x = read_f32_le(pos_slice, base)?;
        let y = read_f32_le(pos_slice, base + 4)?;
        let z = read_f32_le(pos_slice, base + 8)?;
        actual_min[0] = actual_min[0].min(x);
        actual_min[1] = actual_min[1].min(y);
        actual_min[2] = actual_min[2].min(z);
        actual_max[0] = actual_max[0].max(x);
        actual_max[1] = actual_max[1].max(y);
        actual_max[2] = actual_max[2].max(z);
        vertices.push(Vec3(x as f64, y as f64, z as f64));
    }

    // Verify declared min/max on POSITION accessor (required by glTF 2.0 spec)
    let mut min_max_ok = false;
    if let (Some(dmin), Some(dmax)) = (
        pos_acc.get("min").and_then(|v| v.as_array()),
        pos_acc.get("max").and_then(|v| v.as_array()),
    ) {
        if dmin.len() == 3 && dmax.len() == 3 {
            min_max_ok = true;
            for k in 0..3 {
                let Some(mn) = dmin.get(k).and_then(|v| v.as_f64()) else {
                    min_max_ok = false;
                    break;
                };
                let Some(mx) = dmax.get(k).and_then(|v| v.as_f64()) else {
                    min_max_ok = false;
                    break;
                };
                if ((mn as f32) - actual_min[k]).abs() > 1e-4
                    || ((mx as f32) - actual_max[k]).abs() > 1e-4
                {
                    min_max_ok = false;
                    break;
                }
            }
        }
    }

    // Validate NORMAL accessor if present
    let mut normal_count = 0usize;
    if let Some(n_idx) = norm_acc_idx {
        let (_, norm_slice, n_count, n_stride) = read_accessor_slice(n_idx)?;
        let n_step = if n_stride == 0 { 12 } else { n_stride };
        if n_step < 12 || n_count != pos_count {
            return Err(CadError::IoError(
                "glTF NORMAL accessor count does not match POSITION".to_string(),
            ));
        }
        for i in 0..n_count {
            let base = i
                .checked_mul(n_step)
                .ok_or_else(|| CadError::IoError("glTF normal offset overflow".to_string()))?;
            let _ = read_f32_le(norm_slice, base)?;
            let _ = read_f32_le(norm_slice, base + 4)?;
            let _ = read_f32_le(norm_slice, base + 8)?;
        }
        normal_count = n_count;
    }

    // Decode INDICES (or implicit sequential triples)
    let mut indices = Vec::new();
    if let Some(i_idx) = idx_acc_idx {
        let (idx_acc, idx_slice, i_count, _) = read_accessor_slice(i_idx)?;
        let comp_type = idx_acc
            .get("componentType")
            .and_then(|v| v.as_u64())
            .unwrap_or(0);
        indices.reserve(i_count);
        for i in 0..i_count {
            let v_idx = match comp_type {
                5125 => read_u32_le(idx_slice, i * 4)? as usize,
                5123 => read_u16_le(idx_slice, i * 2)? as usize,
                5121 => *idx_slice
                    .get(i)
                    .ok_or_else(|| CadError::IoError("unexpected EOF in u8 indices".to_string()))?
                    as usize,
                other => {
                    return Err(CadError::IoError(format!(
                        "unsupported glTF index componentType {other}"
                    )));
                }
            };
            if v_idx >= vertices.len() {
                return Err(CadError::IoError(format!(
                    "glTF index {v_idx} out of bounds for {} vertices",
                    vertices.len()
                )));
            }
            indices.push(v_idx);
        }
    } else {
        indices.extend(0..vertices.len());
    }

    if indices.len() < 3 || indices.len() % 3 != 0 {
        return Err(CadError::IoError(format!(
            "glTF triangle index count {} is invalid",
            indices.len()
        )));
    }

    let mut triangles = Vec::with_capacity(indices.len() / 3);
    for &[a, b, c] in indices.as_chunks::<3>().0 {
        triangles.push([a, b, c]);
    }

    let report = GltfValidationReport {
        valid: min_max_ok && !triangles.is_empty(),
        format: format.to_string(),
        version,
        generator,
        vertex_count: vertices.len(),
        normal_count,
        index_count: indices.len(),
        triangle_count: triangles.len(),
        position_min: actual_min,
        position_max: actual_max,
        buffer_byte_length: bin.len(),
        json_chunk_bytes,
        bin_chunk_bytes: bin.len(),
    };

    let welded = weld_vertices(
        &TriangleMesh {
            vertices,
            triangles,
        },
        1e-5,
    );
    Ok((welded, report))
}

/// Read, validate, and reconstruct a `TriangleMesh` from a binary glTF 2.0 (`.glb`) buffer.
pub fn read_glb(bytes: &[u8]) -> CadResult<(TriangleMesh, GltfValidationReport)> {
    if bytes.len() > MAX_GLTF_BYTES {
        return Err(CadError::IoError(format!(
            "GLB size {} exceeds limit {}",
            bytes.len(),
            MAX_GLTF_BYTES
        )));
    }
    if bytes.len() < 20 {
        return Err(CadError::IoError(
            "GLB buffer too short for header".to_string(),
        ));
    }
    let magic = read_u32_le(bytes, 0)?;
    if magic != GLB_MAGIC {
        return Err(CadError::IoError(format!(
            "invalid GLB magic header 0x{magic:08X} (expected 0x{GLB_MAGIC:08X})"
        )));
    }
    let version = read_u32_le(bytes, 4)?;
    if version != GLB_VERSION {
        return Err(CadError::IoError(format!(
            "unsupported GLB version {version} (expected 2)"
        )));
    }
    let declared_len = read_u32_le(bytes, 8)? as usize;
    if declared_len > bytes.len() || declared_len < 20 {
        return Err(CadError::IoError(format!(
            "GLB declared length {declared_len} invalid for buffer size {}",
            bytes.len()
        )));
    }

    let mut pos = 12usize;
    let mut json_slice: Option<&[u8]> = None;
    let mut bin_slice: Option<&[u8]> = None;

    while pos + 8 <= declared_len {
        let chunk_len = read_u32_le(bytes, pos)? as usize;
        let chunk_type = read_u32_le(bytes, pos + 4)?;
        let data_start = pos + 8;
        let data_end = data_start
            .checked_add(chunk_len)
            .ok_or_else(|| CadError::IoError("GLB chunk length overflow".to_string()))?;
        if data_end > declared_len {
            return Err(CadError::IoError(
                "GLB chunk extends beyond declared file length".to_string(),
            ));
        }
        let slice = bytes
            .get(data_start..data_end)
            .ok_or_else(|| CadError::IoError("GLB chunk slice out of bounds".to_string()))?;
        match chunk_type {
            GLB_CHUNK_JSON if json_slice.is_none() => json_slice = Some(slice),
            GLB_CHUNK_BIN if bin_slice.is_none() => bin_slice = Some(slice),
            _ => {}
        }
        pos = data_end;
    }

    let jbytes =
        json_slice.ok_or_else(|| CadError::IoError("GLB missing JSON chunk".to_string()))?;
    let bbytes = bin_slice.ok_or_else(|| CadError::IoError("GLB missing BIN chunk".to_string()))?;
    let doc: serde_json::Value = serde_json::from_slice(jbytes)
        .map_err(|e| CadError::IoError(format!("invalid GLB JSON chunk: {e}")))?;

    parse_gltf_json_and_bin(&doc, bbytes, "glb", jbytes.len())
}

/// Read, validate, and reconstruct a `TriangleMesh` from an ASCII glTF 2.0 JSON string
/// containing an embedded base64 data URI buffer.
pub fn read_gltf(text: &str) -> CadResult<(TriangleMesh, GltfValidationReport)> {
    if text.len() > MAX_GLTF_BYTES {
        return Err(CadError::IoError(format!(
            "glTF size {} exceeds limit {}",
            text.len(),
            MAX_GLTF_BYTES
        )));
    }
    let doc: serde_json::Value = serde_json::from_str(text)
        .map_err(|e| CadError::IoError(format!("invalid glTF JSON: {e}")))?;
    let uri = doc
        .get("buffers")
        .and_then(|b| b.as_array())
        .and_then(|arr| arr.first())
        .and_then(|b0| b0.get("uri"))
        .and_then(|u| u.as_str())
        .ok_or_else(|| {
            CadError::IoError("glTF buffer[0] missing embedded base64 `uri`".to_string())
        })?;
    let b64 = uri
        .split_once(";base64,")
        .map(|(_, data)| data)
        .ok_or_else(|| {
            CadError::IoError("glTF buffer uri must be a `;base64,` data URI".to_string())
        })?;
    let bin = base64_decode(b64)?;
    parse_gltf_json_and_bin(&doc, &bin, "gltf", text.len())
}

// =============================================================================
// 3MF (3D Manufacturing Format — OPC ZIP Package)
// =============================================================================

fn xml_escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}

/// Export a `TriangleMesh` as a standards-compliant 3MF OPC ZIP package (`[Content_Types].xml`,
/// `_rels/.rels`, `3D/3dmodel.model` in millimeter units).
pub fn write_3mf_bytes(mesh: &TriangleMesh, name: &str) -> CadResult<Vec<u8>> {
    let clean = compact_mesh(mesh);
    if clean.vertices.is_empty() || clean.triangles.is_empty() {
        return Err(CadError::IoError(
            "cannot export empty mesh to 3MF".to_string(),
        ));
    }
    for v in &clean.vertices {
        if !v.is_finite() {
            return Err(CadError::IoError(
                "non-finite vertex in 3MF export".to_string(),
            ));
        }
    }

    let safe_name = xml_escape(if name.trim().is_empty() {
        "freecad_rs_solid"
    } else {
        name.trim()
    });

    let content_types = r#"<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>
"#;

    let rels = r#"<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>
"#;

    let mut model =
        String::with_capacity(clean.vertices.len() * 48 + clean.triangles.len() * 40 + 512);
    model.push_str("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    model.push_str("<model unit=\"millimeter\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n");
    model.push_str("  <metadata name=\"Application\">freecad-rs</metadata>\n");
    model.push_str(&format!(
        "  <metadata name=\"Title\">{safe_name}</metadata>\n"
    ));
    model.push_str("  <resources>\n");
    model.push_str(&format!(
        "    <object id=\"1\" name=\"{safe_name}\" type=\"model\">\n"
    ));
    model.push_str("      <mesh>\n");
    model.push_str("        <vertices>\n");
    for v in &clean.vertices {
        model.push_str(&format!(
            "          <vertex x=\"{:.8}\" y=\"{:.8}\" z=\"{:.8}\"/>\n",
            v.0, v.1, v.2
        ));
    }
    model.push_str("        </vertices>\n");
    model.push_str("        <triangles>\n");
    for &[a, b, c] in &clean.triangles {
        model.push_str(&format!(
            "          <triangle v1=\"{a}\" v2=\"{b}\" v3=\"{c}\"/>\n"
        ));
    }
    model.push_str("        </triangles>\n");
    model.push_str("      </mesh>\n");
    model.push_str("    </object>\n");
    model.push_str("  </resources>\n");
    model.push_str("  <build>\n");
    model.push_str("    <item objectid=\"1\"/>\n");
    model.push_str("  </build>\n");
    model.push_str("</model>\n");

    let mut cursor = Cursor::new(Vec::new());
    {
        let mut zw = ZipWriter::new(&mut cursor);
        let opts = SimpleFileOptions::default().compression_method(CompressionMethod::Deflated);
        zw.start_file("[Content_Types].xml", opts)
            .map_err(|e| CadError::IoError(format!("3MF zip write error: {e}")))?;
        zw.write_all(content_types.as_bytes())
            .map_err(|e| CadError::IoError(format!("3MF zip write error: {e}")))?;

        zw.start_file("_rels/.rels", opts)
            .map_err(|e| CadError::IoError(format!("3MF zip write error: {e}")))?;
        zw.write_all(rels.as_bytes())
            .map_err(|e| CadError::IoError(format!("3MF zip write error: {e}")))?;

        zw.start_file("3D/3dmodel.model", opts)
            .map_err(|e| CadError::IoError(format!("3MF zip write error: {e}")))?;
        zw.write_all(model.as_bytes())
            .map_err(|e| CadError::IoError(format!("3MF zip write error: {e}")))?;

        zw.finish()
            .map_err(|e| CadError::IoError(format!("3MF zip finish error: {e}")))?;
    }

    Ok(cursor.into_inner())
}

fn extract_xml_attr<'a>(tag: &'a str, attr: &str) -> Option<&'a str> {
    let needle = format!("{attr}=\"");
    let start = tag.find(&needle)? + needle.len();
    let rest = tag.get(start..)?;
    let end = rest.find('"')?;
    rest.get(..end)
}

/// Read, security-validate, and reconstruct a `TriangleMesh` from a 3MF OPC ZIP package.
pub fn read_3mf_bytes(bytes: &[u8]) -> CadResult<(TriangleMesh, ThreeMfSummary)> {
    let cursor = Cursor::new(bytes);
    let mut archive = ZipArchive::new(cursor)
        .map_err(|e| CadError::IoError(format!("invalid 3MF ZIP archive: {e}")))?;

    let mut entries = Vec::new();
    let mut model_xml: Option<String> = None;
    let mut total_uncompressed = 0u64;

    for i in 0..archive.len() {
        let mut entry = archive
            .by_index(i)
            .map_err(|e| CadError::IoError(format!("3MF entry read error: {e}")))?;
        let name = entry.name().to_string();
        if name.starts_with('/') || name.starts_with('\\') || name.contains("..") {
            return Err(CadError::IoError(format!(
                "3MF security guard rejected path traversal entry `{name}`"
            )));
        }
        let uncomp = entry.size();
        let comp = entry.compressed_size().max(1);
        total_uncompressed = total_uncompressed.saturating_add(uncomp);
        if total_uncompressed > MAX_3MF_UNCOMPRESSED_BYTES
            || (uncomp > 64 * 1024 && uncomp / comp > MAX_3MF_RATIO)
        {
            return Err(CadError::IoError(
                "3MF zip-bomb guard triggered: excessive decompression size or ratio".to_string(),
            ));
        }
        entries.push(name.clone());
        if name.eq_ignore_ascii_case("3D/3dmodel.model") || name.ends_with(".model") {
            let mut buf = Vec::new();
            let mut limited = (&mut entry).take(MAX_3MF_UNCOMPRESSED_BYTES + 1);
            limited
                .read_to_end(&mut buf)
                .map_err(|e| CadError::IoError(format!("3MF model read error: {e}")))?;
            if buf.len() as u64 > MAX_3MF_UNCOMPRESSED_BYTES {
                return Err(CadError::IoError(
                    "3MF zip-bomb guard triggered during model stream read".to_string(),
                ));
            }
            model_xml =
                Some(String::from_utf8(buf).map_err(|_| {
                    CadError::IoError("3MF model XML is not valid UTF-8".to_string())
                })?);
        }
    }

    let xml = model_xml
        .ok_or_else(|| CadError::IoError("3MF archive missing 3D/3dmodel.model".to_string()))?;

    let mut unit = "millimeter".to_string();
    let mut object_count = 0usize;
    let mut vertices = Vec::new();
    let mut triangles = Vec::new();
    let mut base_vertex = 0usize;

    for raw_tag in xml.split('<') {
        let tag = raw_tag.trim();
        if tag.starts_with("model ") {
            if let Some(u) = extract_xml_attr(tag, "unit") {
                unit = u.to_string();
            }
        } else if tag.starts_with("object ") {
            object_count += 1;
            base_vertex = vertices.len();
        } else if tag.starts_with("vertex ") {
            let x: f64 = extract_xml_attr(tag, "x")
                .ok_or_else(|| CadError::IoError("3MF vertex missing x".to_string()))?
                .parse()
                .map_err(|_| CadError::IoError("invalid 3MF vertex x".to_string()))?;
            let y: f64 = extract_xml_attr(tag, "y")
                .ok_or_else(|| CadError::IoError("3MF vertex missing y".to_string()))?
                .parse()
                .map_err(|_| CadError::IoError("invalid 3MF vertex y".to_string()))?;
            let z: f64 = extract_xml_attr(tag, "z")
                .ok_or_else(|| CadError::IoError("3MF vertex missing z".to_string()))?
                .parse()
                .map_err(|_| CadError::IoError("invalid 3MF vertex z".to_string()))?;
            let v = Vec3(x, y, z);
            if !v.is_finite() {
                return Err(CadError::IoError("non-finite 3MF vertex".to_string()));
            }
            vertices.push(v);
        } else if tag.starts_with("triangle ") {
            let v1: usize = extract_xml_attr(tag, "v1")
                .ok_or_else(|| CadError::IoError("3MF triangle missing v1".to_string()))?
                .parse()
                .map_err(|_| CadError::IoError("invalid 3MF triangle v1".to_string()))?;
            let v2: usize = extract_xml_attr(tag, "v2")
                .ok_or_else(|| CadError::IoError("3MF triangle missing v2".to_string()))?
                .parse()
                .map_err(|_| CadError::IoError("invalid 3MF triangle v2".to_string()))?;
            let v3: usize = extract_xml_attr(tag, "v3")
                .ok_or_else(|| CadError::IoError("3MF triangle missing v3".to_string()))?
                .parse()
                .map_err(|_| CadError::IoError("invalid 3MF triangle v3".to_string()))?;
            let (i1, i2, i3) = (base_vertex + v1, base_vertex + v2, base_vertex + v3);
            if i1 >= vertices.len() || i2 >= vertices.len() || i3 >= vertices.len() {
                return Err(CadError::IoError(
                    "3MF triangle references out-of-bounds vertex".to_string(),
                ));
            }
            triangles.push([i1, i2, i3]);
        }
    }

    if triangles.is_empty() {
        return Err(CadError::IoError(
            "3MF model contains no triangles".to_string(),
        ));
    }

    let summary = ThreeMfSummary {
        unit,
        object_count,
        vertex_count: vertices.len(),
        triangle_count: triangles.len(),
        entries,
    };

    let mesh = weld_vertices(
        &TriangleMesh {
            vertices,
            triangles,
        },
        1e-6,
    );
    Ok((mesh, summary))
}

// =============================================================================
// Minimal Zero-Dependency Standard Base64 Codec (RFC 4648)
// =============================================================================

const B64_TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

fn base64_encode(input: &[u8]) -> String {
    let mut out = String::with_capacity(input.len().div_ceil(3) * 4);
    for chunk in input.chunks(3) {
        let b0 = chunk.first().copied().unwrap_or(0) as u32;
        let b1 = chunk.get(1).copied().unwrap_or(0) as u32;
        let b2 = chunk.get(2).copied().unwrap_or(0) as u32;
        let triple = (b0 << 16) | (b1 << 8) | b2;

        let i0 = ((triple >> 18) & 0x3F) as usize;
        let i1 = ((triple >> 12) & 0x3F) as usize;
        let i2 = ((triple >> 6) & 0x3F) as usize;
        let i3 = (triple & 0x3F) as usize;

        out.push(B64_TABLE.get(i0).copied().unwrap_or(b'A') as char);
        out.push(B64_TABLE.get(i1).copied().unwrap_or(b'A') as char);
        if chunk.len() > 1 {
            out.push(B64_TABLE.get(i2).copied().unwrap_or(b'A') as char);
        } else {
            out.push('=');
        }
        if chunk.len() > 2 {
            out.push(B64_TABLE.get(i3).copied().unwrap_or(b'A') as char);
        } else {
            out.push('=');
        }
    }
    out
}

fn b64_val(b: u8) -> Option<u8> {
    match b {
        b'A'..=b'Z' => Some(b - b'A'),
        b'a'..=b'z' => Some(b - b'a' + 26),
        b'0'..=b'9' => Some(b - b'0' + 52),
        b'+' => Some(62),
        b'/' => Some(63),
        _ => None,
    }
}

fn base64_decode(input: &str) -> CadResult<Vec<u8>> {
    let clean: Vec<u8> = input.bytes().filter(|b| !b.is_ascii_whitespace()).collect();
    if !clean.len().is_multiple_of(4) {
        return Err(CadError::IoError(
            "invalid base64 payload length in glTF data URI".to_string(),
        ));
    }
    let mut out = Vec::with_capacity((clean.len() / 4) * 3);
    for &[q0, q1, q2, q3] in clean.as_chunks::<4>().0 {
        let v0 = b64_val(q0)
            .ok_or_else(|| CadError::IoError("invalid base64 byte in glTF URI".to_string()))?;
        let v1 = b64_val(q1)
            .ok_or_else(|| CadError::IoError("invalid base64 byte in glTF URI".to_string()))?;
        out.push((v0 << 2) | (v1 >> 4));
        if q2 != b'=' {
            let v2 = b64_val(q2)
                .ok_or_else(|| CadError::IoError("invalid base64 byte in glTF URI".to_string()))?;
            out.push((v1 << 4) | (v2 >> 2));
            if q3 != b'=' {
                let v3 = b64_val(q3).ok_or_else(|| {
                    CadError::IoError("invalid base64 byte in glTF URI".to_string())
                })?;
                out.push((v2 << 6) | v3);
            }
        }
    }
    Ok(out)
}

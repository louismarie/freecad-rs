use crate::error::{CadError, CadResult};
use crate::math::Vec3;
use crate::mesh::{compact_mesh, weld_vertices, TriangleMesh};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::ops::Sub;

/// Supported ISO-10303-21 STEP Application Protocols.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, Default)]
#[serde(rename_all = "lowercase")]
pub enum StepSchema {
    /// STEP AP214 (`AUTOMOTIVE_DESIGN`).
    #[default]
    Ap214,
    /// STEP AP242 (`AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF`).
    Ap242,
}

impl StepSchema {
    pub fn schema_identifier(self) -> &'static str {
        match self {
            StepSchema::Ap214 => "AUTOMOTIVE_DESIGN",
            StepSchema::Ap242 => "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF",
        }
    }

    fn application_context(self) -> &'static str {
        match self {
            StepSchema::Ap214 => "automotive design",
            StepSchema::Ap242 => "managed model based 3d engineering",
        }
    }

    fn protocol_name(self) -> &'static str {
        match self {
            StepSchema::Ap214 => "automotive_design",
            StepSchema::Ap242 => "ap242_managed_model_based_3d_engineering",
        }
    }

    fn protocol_year(self) -> u32 {
        match self {
            StepSchema::Ap214 => 2001,
            StepSchema::Ap242 => 2014,
        }
    }
}

/// Configuration for ISO-10303-21 STEP B-Rep export.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct StepExportOptions {
    pub schema: StepSchema,
    pub product_name: String,
    pub author: String,
    pub organization: String,
}

impl Default for StepExportOptions {
    fn default() -> Self {
        Self {
            schema: StepSchema::Ap214,
            product_name: "FREECAD_RS_PART".to_string(),
            author: "freecad-rs".to_string(),
            organization: "freecad-rs".to_string(),
        }
    }
}

/// Structural & topological validation report produced by parsing an ISO-10303-21 STEP file.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct StepValidationReport {
    pub valid: bool,
    pub schema: String,
    pub product_name: String,
    pub total_entities: usize,
    pub entity_counts: BTreeMap<String, usize>,
    pub dangling_refs: Vec<(usize, usize)>,
    pub duplicate_ids: Vec<usize>,
    pub has_closed_shell: bool,
    pub has_manifold_solid_brep: bool,
    pub vertex_count: usize,
    pub edge_curve_count: usize,
    pub oriented_edge_count: usize,
    pub advanced_face_count: usize,
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub errors: Vec<String>,
}

fn sanitize_step_string(s: &str, fallback: &str) -> String {
    let trimmed = s.trim();
    if trimmed.is_empty() {
        return fallback.to_string();
    }
    trimmed.replace('\'', "''").replace(['\r', '\n'], " ")
}

fn fmt_f64(v: f64) -> String {
    let clean = if v.abs() < 1e-12 { 0.0 } else { v };
    format!("{clean:.8}")
}

/// Export a solid triangle mesh as a valid ISO-10303-21 STEP AP214 file.
pub fn export_step_ap214(mesh: &TriangleMesh, product_name: &str) -> CadResult<String> {
    let opts = StepExportOptions {
        schema: StepSchema::Ap214,
        product_name: product_name.to_string(),
        ..StepExportOptions::default()
    };
    export_step(mesh, &opts)
}

/// Export a solid triangle mesh as a valid ISO-10303-21 STEP AP242 file.
pub fn export_step_ap242(mesh: &TriangleMesh, product_name: &str) -> CadResult<String> {
    let opts = StepExportOptions {
        schema: StepSchema::Ap242,
        product_name: product_name.to_string(),
        ..StepExportOptions::default()
    };
    export_step(mesh, &opts)
}

/// Export a solid `TriangleMesh` as a full ISO-10303-21 STEP AP214/AP242 faceted B-Rep
/// (`MANIFOLD_SOLID_BREP` -> `CLOSED_SHELL` -> `ADVANCED_FACE` -> `FACE_OUTER_BOUND`
/// -> `EDGE_LOOP` -> `ORIENTED_EDGE` -> `EDGE_CURVE` -> `VERTEX_POINT` -> `CARTESIAN_POINT`).
pub fn export_step(mesh: &TriangleMesh, options: &StepExportOptions) -> CadResult<String> {
    let clean = compact_mesh(mesh);
    if clean.vertices.is_empty() || clean.triangles.is_empty() {
        return Err(CadError::StepError(
            "cannot export empty mesh to STEP".to_string(),
        ));
    }
    for v in &clean.vertices {
        if !v.is_finite() {
            return Err(CadError::StepError(
                "mesh contains non-finite vertex coordinates".to_string(),
            ));
        }
    }

    let prod_name = sanitize_step_string(&options.product_name, "FREECAD_RS_PART");
    let author = sanitize_step_string(&options.author, "freecad-rs");
    let org = sanitize_step_string(&options.organization, "freecad-rs");
    let schema_id = options.schema.schema_identifier();

    let mut out = String::with_capacity(clean.triangles.len() * 512 + 2048);
    out.push_str("ISO-10303-21;\n");
    out.push_str("HEADER;\n");
    out.push_str(&format!(
        "FILE_DESCRIPTION(('freecad-rs STEP {schema_id} faceted B-Rep solid'),'2;1');\n"
    ));
    out.push_str(&format!(
        "FILE_NAME('{prod_name}.step','2026-01-01T00:00:00',('{author}'),('{org}'),'freecad-rs 0.3.0','freecad-rs','');\n"
    ));
    out.push_str(&format!("FILE_SCHEMA(('{schema_id}'));\n"));
    out.push_str("ENDSEC;\n");
    out.push_str("DATA;\n");

    let mut next_id = 1usize;
    let mut emit = |out: &mut String, body: String| -> usize {
        let id = next_id;
        next_id += 1;
        out.push_str(&format!("#{id}={body};\n"));
        id
    };

    // Product structure & geometric context
    let app_ctx = emit(
        &mut out,
        format!(
            "APPLICATION_CONTEXT('{}')",
            options.schema.application_context()
        ),
    );
    let _app_proto = emit(
        &mut out,
        format!(
            "APPLICATION_PROTOCOL_DEFINITION('international standard','{}',{},#{app_ctx})",
            options.schema.protocol_name(),
            options.schema.protocol_year()
        ),
    );
    let prod_ctx = emit(
        &mut out,
        format!("PRODUCT_CONTEXT('',#{app_ctx},'mechanical')"),
    );
    let product = emit(
        &mut out,
        format!("PRODUCT('{prod_name}','{prod_name}','',(#{prod_ctx}))"),
    );
    let pdf = emit(
        &mut out,
        format!("PRODUCT_DEFINITION_FORMATION('','',#{product})"),
    );
    let pdc = emit(
        &mut out,
        format!("PRODUCT_DEFINITION_CONTEXT('part definition',#{app_ctx},'design')"),
    );
    let pd = emit(
        &mut out,
        format!("PRODUCT_DEFINITION('design','',#{pdf},#{pdc})"),
    );
    let pds = emit(&mut out, format!("PRODUCT_DEFINITION_SHAPE('','',#{pd})"));

    // Global placement and SI millimeter units
    let origin_cp = emit(&mut out, "CARTESIAN_POINT('',(0.0,0.0,0.0))".to_string());
    let z_dir = emit(&mut out, "DIRECTION('',(0.0,0.0,1.0))".to_string());
    let x_dir = emit(&mut out, "DIRECTION('',(1.0,0.0,0.0))".to_string());
    let global_axis = emit(
        &mut out,
        format!("AXIS2_PLACEMENT_3D('',#{origin_cp},#{z_dir},#{x_dir})"),
    );

    let len_unit = emit(
        &mut out,
        "(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))".to_string(),
    );
    let ang_unit = emit(
        &mut out,
        "(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))".to_string(),
    );
    let sol_unit = emit(
        &mut out,
        "(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.))".to_string(),
    );
    let unc = emit(
        &mut out,
        format!(
            "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.0E-06),#{len_unit},'distance_accuracy_value','confusion accuracy')"
        ),
    );
    let geom_ctx = emit(
        &mut out,
        format!(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{len_unit},#{ang_unit},#{sol_unit}))REPRESENTATION_CONTEXT('Context #1','3D Context with UNIT and UNCERTAINTY'))"
        ),
    );

    // 1. Emit CARTESIAN_POINT + VERTEX_POINT for every mesh vertex
    let mut cp_ids: Vec<usize> = Vec::with_capacity(clean.vertices.len());
    let mut vp_ids: Vec<usize> = Vec::with_capacity(clean.vertices.len());
    for v in &clean.vertices {
        let cp = emit(
            &mut out,
            format!(
                "CARTESIAN_POINT('',({},{},{}))",
                fmt_f64(v.0),
                fmt_f64(v.1),
                fmt_f64(v.2)
            ),
        );
        let vp = emit(&mut out, format!("VERTEX_POINT('',#{cp})"));
        cp_ids.push(cp);
        vp_ids.push(vp);
    }

    // 2. Collect unique undirected edges deterministically and emit LINE + EDGE_CURVE
    let mut unique_edges: BTreeSet<(usize, usize)> = BTreeSet::new();
    for &[i0, i1, i2] in &clean.triangles {
        for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
            if u != v {
                unique_edges.insert((u.min(v), u.max(v)));
            }
        }
    }

    let mut edge_curve_map: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    for (u, v) in unique_edges {
        let (Some(&pu), Some(&pv), Some(&cp_u), Some(&vp_u), Some(&vp_v)) = (
            clean.vertices.get(u),
            clean.vertices.get(v),
            cp_ids.get(u),
            vp_ids.get(u),
            vp_ids.get(v),
        ) else {
            return Err(CadError::StepError(
                "edge references out-of-bounds vertex".to_string(),
            ));
        };
        let dir = pv.sub(pu).normalized().unwrap_or(Vec3(1.0, 0.0, 0.0));
        let dir_id = emit(
            &mut out,
            format!(
                "DIRECTION('',({},{},{}))",
                fmt_f64(dir.0),
                fmt_f64(dir.1),
                fmt_f64(dir.2)
            ),
        );
        let vec_id = emit(&mut out, format!("VECTOR('',#{dir_id},1.0)"));
        let line_id = emit(&mut out, format!("LINE('',#{cp_u},#{vec_id})"));
        let ec_id = emit(
            &mut out,
            format!("EDGE_CURVE('',#{vp_u},#{vp_v},#{line_id},.T.)"),
        );
        edge_curve_map.insert((u, v), ec_id);
    }

    // 3. Emit PLANE + ORIENTED_EDGE + EDGE_LOOP + FACE_OUTER_BOUND + ADVANCED_FACE per triangle
    let mut face_ids: Vec<usize> = Vec::with_capacity(clean.triangles.len());
    for &[i0, i1, i2] in &clean.triangles {
        let (Some(&a), Some(&b), Some(&c), Some(&cp_a)) = (
            clean.vertices.get(i0),
            clean.vertices.get(i1),
            clean.vertices.get(i2),
            cp_ids.get(i0),
        ) else {
            return Err(CadError::StepError(
                "triangle references out-of-bounds vertex".to_string(),
            ));
        };
        let ab = b.sub(a);
        let ac = c.sub(a);
        let normal = ab.cross(ac).normalized().unwrap_or(Vec3(0.0, 0.0, 1.0));
        let ref_dir = ab.normalized().unwrap_or(Vec3(1.0, 0.0, 0.0));

        let n_id = emit(
            &mut out,
            format!(
                "DIRECTION('',({},{},{}))",
                fmt_f64(normal.0),
                fmt_f64(normal.1),
                fmt_f64(normal.2)
            ),
        );
        let r_id = emit(
            &mut out,
            format!(
                "DIRECTION('',({},{},{}))",
                fmt_f64(ref_dir.0),
                fmt_f64(ref_dir.1),
                fmt_f64(ref_dir.2)
            ),
        );
        let ax_id = emit(
            &mut out,
            format!("AXIS2_PLACEMENT_3D('',#{cp_a},#{n_id},#{r_id})"),
        );
        let plane_id = emit(&mut out, format!("PLANE('',#{ax_id})"));

        let mut oe_ids = Vec::with_capacity(3);
        for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
            let key = (u.min(v), u.max(v));
            let Some(&ec_id) = edge_curve_map.get(&key) else {
                return Err(CadError::StepError(
                    "missing EDGE_CURVE for face edge".to_string(),
                ));
            };
            let sense = if u < v { ".T." } else { ".F." };
            let oe_id = emit(&mut out, format!("ORIENTED_EDGE('',*,*,#{ec_id},{sense})"));
            oe_ids.push(oe_id);
        }

        let oe_list = oe_ids
            .iter()
            .map(|id| format!("#{id}"))
            .collect::<Vec<_>>()
            .join(",");
        let loop_id = emit(&mut out, format!("EDGE_LOOP('',({oe_list}))"));
        let fob_id = emit(&mut out, format!("FACE_OUTER_BOUND('',#{loop_id},.T.)"));
        let af_id = emit(
            &mut out,
            format!("ADVANCED_FACE('',(#{fob_id}),#{plane_id},.T.)"),
        );
        face_ids.push(af_id);
    }

    // 4. Emit CLOSED_SHELL, MANIFOLD_SOLID_BREP, and SHAPE_DEFINITION_REPRESENTATION
    let face_list = face_ids
        .iter()
        .map(|id| format!("#{id}"))
        .collect::<Vec<_>>()
        .join(",");
    let shell_id = emit(&mut out, format!("CLOSED_SHELL('',({face_list}))"));
    let solid_id = emit(
        &mut out,
        format!("MANIFOLD_SOLID_BREP('{prod_name}',#{shell_id})"),
    );
    let brep_rep = emit(
        &mut out,
        format!("ADVANCED_BREP_SHAPE_REPRESENTATION('{prod_name}',(#{global_axis},#{solid_id}),#{geom_ctx})"),
    );
    let _sdr = emit(
        &mut out,
        format!("SHAPE_DEFINITION_REPRESENTATION(#{pds},#{brep_rep})"),
    );

    out.push_str("ENDSEC;\n");
    out.push_str("END-ISO-10303-21;\n");
    Ok(out)
}

/// Parsed single STEP DATA entity `#id = ENTITY_NAME(args...);`.
#[derive(Debug, Clone)]
struct ParsedStepEntity {
    id: usize,
    entity_type: String,
    args: String,
    refs: Vec<usize>,
}

/// Strip ISO-10303-21 block comments `/* ... */` while preserving single-quoted strings.
fn strip_step_comments(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = String::with_capacity(input.len());
    let mut i = 0usize;
    let mut in_string = false;

    while let Some(&b) = bytes.get(i) {
        if in_string {
            out.push(b as char);
            if b == b'\'' {
                if bytes.get(i + 1) == Some(&b'\'') {
                    out.push('\'');
                    i += 2;
                    continue;
                }
                in_string = false;
            }
            i += 1;
            continue;
        }
        if b == b'\'' {
            in_string = true;
            out.push('\'');
            i += 1;
            continue;
        }
        if b == b'/' && bytes.get(i + 1) == Some(&b'*') {
            i += 2;
            while i + 1 < bytes.len() {
                if bytes.get(i) == Some(&b'*') && bytes.get(i + 1) == Some(&b'/') {
                    i += 2;
                    break;
                }
                i += 1;
            }
            continue;
        }
        out.push(b as char);
        i += 1;
    }
    out
}

/// Split STEP section text into `;`-terminated statements outside single-quoted strings.
fn split_step_statements(section: &str) -> Vec<String> {
    let mut stmts = Vec::new();
    let mut cur = String::new();
    let mut chars = section.chars().peekable();
    let mut in_string = false;

    while let Some(ch) = chars.next() {
        if in_string {
            cur.push(ch);
            if ch == '\'' {
                if chars.peek() == Some(&'\'') {
                    if let Some(next_q) = chars.next() {
                        cur.push(next_q);
                    }
                } else {
                    in_string = false;
                }
            }
        } else if ch == '\'' {
            in_string = true;
            cur.push(ch);
        } else if ch == ';' {
            let trimmed = cur.trim();
            if !trimmed.is_empty() {
                stmts.push(trimmed.to_string());
            }
            cur.clear();
        } else {
            cur.push(ch);
        }
    }
    let trimmed = cur.trim();
    if !trimmed.is_empty() {
        stmts.push(trimmed.to_string());
    }
    stmts
}

/// Extract all `#<digits>` entity references outside single-quoted string literals.
fn extract_entity_refs(args: &str) -> Vec<usize> {
    let mut refs = Vec::new();
    let chars: Vec<char> = args.chars().collect();
    let mut i = 0usize;
    let mut in_string = false;

    while let Some(&ch) = chars.get(i) {
        if in_string {
            if ch == '\'' {
                if chars.get(i + 1) == Some(&'\'') {
                    i += 2;
                    continue;
                }
                in_string = false;
            }
            i += 1;
            continue;
        }
        if ch == '\'' {
            in_string = true;
            i += 1;
            continue;
        }
        if ch == '#' {
            let start = i + 1;
            let mut end = start;
            while let Some(&d) = chars.get(end) {
                if d.is_ascii_digit() {
                    end += 1;
                } else {
                    break;
                }
            }
            if end > start {
                let num_str: String = chars.get(start..end).unwrap_or(&[]).iter().collect();
                if let Ok(id) = num_str.parse::<usize>() {
                    refs.push(id);
                }
            }
            i = end;
            continue;
        }
        i += 1;
    }
    refs
}

fn extract_first_step_quoted(s: &str) -> Option<String> {
    let chars: Vec<char> = s.chars().collect();
    let start = chars.iter().position(|&c| c == '\'')?;
    let mut out = String::new();
    let mut i = start + 1;
    while let Some(&ch) = chars.get(i) {
        if ch == '\'' {
            if chars.get(i + 1) == Some(&'\'') {
                out.push('\'');
                i += 2;
                continue;
            }
            return Some(out);
        }
        out.push(ch);
        i += 1;
    }
    None
}

/// Split top-level comma-separated arguments inside outer `(...)`.
fn split_top_level_args(args: &str) -> Vec<String> {
    let trimmed = args.trim();
    let inner = trimmed
        .strip_prefix('(')
        .and_then(|s| s.strip_suffix(')'))
        .unwrap_or(trimmed);

    let mut out = Vec::new();
    let mut cur = String::new();
    let mut depth = 0usize;
    let mut in_string = false;
    let mut chars = inner.chars().peekable();

    while let Some(ch) = chars.next() {
        if in_string {
            cur.push(ch);
            if ch == '\'' {
                if chars.peek() == Some(&'\'') {
                    if let Some(q) = chars.next() {
                        cur.push(q);
                    }
                } else {
                    in_string = false;
                }
            }
            continue;
        }
        match ch {
            '\'' => {
                in_string = true;
                cur.push(ch);
            }
            '(' => {
                depth += 1;
                cur.push(ch);
            }
            ')' => {
                depth = depth.saturating_sub(1);
                cur.push(ch);
            }
            ',' if depth == 0 => {
                out.push(cur.trim().to_string());
                cur.clear();
            }
            _ => cur.push(ch),
        }
    }
    let tail = cur.trim();
    if !tail.is_empty() {
        out.push(tail.to_string());
    }
    out
}

fn parse_ref_token(tok: &str) -> Option<usize> {
    tok.trim().strip_prefix('#')?.trim().parse::<usize>().ok()
}

fn parse_cartesian_point_args(args: &str) -> Option<Vec3> {
    let top = split_top_level_args(args);
    let coords_arg = top.get(1)?;
    let inner = coords_arg.trim().strip_prefix('(')?.strip_suffix(')')?;
    let mut parts = inner.split(',').map(|s| s.trim().parse::<f64>().ok());
    let x = parts.next()??;
    let y = parts.next()??;
    let z = parts.next()??;
    if x.is_finite() && y.is_finite() && z.is_finite() {
        Some(Vec3(x, y, z))
    } else {
        None
    }
}

struct ParsedStepDocument {
    schema: String,
    product_name: String,
    entities: BTreeMap<usize, ParsedStepEntity>,
    duplicate_ids: Vec<usize>,
    errors: Vec<String>,
}

fn parse_step_document(text: &str) -> CadResult<ParsedStepDocument> {
    let cleaned = strip_step_comments(text);
    let stmts = split_step_statements(&cleaned);

    let mut errors: Vec<String> = Vec::new();

    if stmts.first().map(|s| s.trim()) != Some("ISO-10303-21") {
        return Err(CadError::StepError(
            "missing leading `ISO-10303-21;` marker".to_string(),
        ));
    }
    if stmts.last().map(|s| s.trim()) != Some("END-ISO-10303-21") {
        return Err(CadError::StepError(
            "missing trailing `END-ISO-10303-21;` marker".to_string(),
        ));
    }

    #[derive(Clone, Copy, PartialEq, Eq)]
    enum Section {
        Outside,
        Header,
        Data,
    }

    let mut section = Section::Outside;
    let mut saw_header = false;
    let mut saw_data = false;
    let mut schema = "UNKNOWN".to_string();
    let mut product_name = "UNNAMED".to_string();
    let mut entities: BTreeMap<usize, ParsedStepEntity> = BTreeMap::new();
    let mut duplicate_ids: Vec<usize> = Vec::new();

    for stmt in stmts.iter().skip(1).take(stmts.len().saturating_sub(2)) {
        let s = stmt.trim();
        if s == "HEADER" {
            section = Section::Header;
            saw_header = true;
            continue;
        }
        if s == "DATA" {
            section = Section::Data;
            saw_data = true;
            continue;
        }
        if s == "ENDSEC" {
            section = Section::Outside;
            continue;
        }

        match section {
            Section::Header => {
                if s.starts_with("FILE_SCHEMA") {
                    if let Some(sc) = extract_first_step_quoted(s) {
                        schema = sc;
                    }
                }
            }
            Section::Data => {
                let Some(rest) = s.strip_prefix('#') else {
                    errors.push(format!("malformed DATA statement without `#id`: `{s}`"));
                    continue;
                };
                let Some((id_str, rhs)) = rest.split_once('=') else {
                    errors.push(format!("malformed DATA statement without `=`: `{s}`"));
                    continue;
                };
                let Ok(id) = id_str.trim().parse::<usize>() else {
                    errors.push(format!("invalid entity id `#{id_str}`"));
                    continue;
                };
                let rhs = rhs.trim();
                let (entity_type, args) = if rhs.starts_with('(') {
                    ("COMPLEX_ENTITY".to_string(), rhs.to_string())
                } else if let Some(paren) = rhs.find('(') {
                    let et = rhs.get(..paren).unwrap_or("").trim().to_ascii_uppercase();
                    let ar = rhs.get(paren..).unwrap_or("").trim().to_string();
                    (et, ar)
                } else {
                    errors.push(format!("malformed entity body for `#{id}`: `{rhs}`"));
                    continue;
                };

                if entity_type == "PRODUCT" {
                    if let Some(name) = extract_first_step_quoted(&args) {
                        if !name.is_empty() {
                            product_name = name;
                        }
                    }
                }

                let refs = extract_entity_refs(&args);
                if entities.contains_key(&id) {
                    duplicate_ids.push(id);
                }
                entities.insert(
                    id,
                    ParsedStepEntity {
                        id,
                        entity_type,
                        args,
                        refs,
                    },
                );
            }
            Section::Outside => {
                errors.push(format!("unexpected statement outside HEADER/DATA: `{s}`"));
            }
        }
    }

    if !saw_header {
        errors.push("missing HEADER section".to_string());
    }
    if !saw_data {
        errors.push("missing DATA section".to_string());
    }

    Ok(ParsedStepDocument {
        schema,
        product_name,
        entities,
        duplicate_ids,
        errors,
    })
}

/// Structurally parse and validate an ISO-10303-21 STEP file, verifying all `#id` references,
/// `CLOSED_SHELL` / `MANIFOLD_SOLID_BREP` topology chain, and bounding box.
pub fn parse_and_validate_step(text: &str) -> CadResult<StepValidationReport> {
    let (_, report) = import_step_internal(text, false)?;
    Ok(report)
}

/// Parse, validate, and reconstruct a `TriangleMesh` from an ISO-10303-21 STEP B-Rep file.
pub fn import_step_mesh(text: &str) -> CadResult<(TriangleMesh, StepValidationReport)> {
    let (mesh_opt, report) = import_step_internal(text, true)?;
    let mesh = mesh_opt.ok_or_else(|| {
        CadError::StepError(format!(
            "failed to reconstruct solid mesh from STEP: {:?}",
            report.errors
        ))
    })?;
    Ok((mesh, report))
}

fn import_step_internal(
    text: &str,
    reconstruct_mesh: bool,
) -> CadResult<(Option<TriangleMesh>, StepValidationReport)> {
    let ParsedStepDocument {
        schema,
        product_name,
        entities,
        duplicate_ids,
        mut errors,
    } = parse_step_document(text)?;

    let mut entity_counts: BTreeMap<String, usize> = BTreeMap::new();
    let mut dangling_refs: Vec<(usize, usize)> = Vec::new();

    for ent in entities.values() {
        *entity_counts.entry(ent.entity_type.clone()).or_insert(0) += 1;
        for &target in &ent.refs {
            if !entities.contains_key(&target) {
                dangling_refs.push((ent.id, target));
            }
        }
    }

    if !duplicate_ids.is_empty() {
        errors.push(format!("duplicate entity IDs: {duplicate_ids:?}"));
    }
    if !dangling_refs.is_empty() {
        errors.push(format!(
            "found {} dangling #id reference(s)",
            dangling_refs.len()
        ));
    }

    // Parse all CARTESIAN_POINT coordinates & map VERTEX_POINT -> Vec3
    let mut cp_coords: BTreeMap<usize, Vec3> = BTreeMap::new();
    for ent in entities.values() {
        if ent.entity_type == "CARTESIAN_POINT" {
            if let Some(p) = parse_cartesian_point_args(&ent.args) {
                cp_coords.insert(ent.id, p);
            } else {
                errors.push(format!(
                    "failed to parse CARTESIAN_POINT coordinates in #{}",
                    ent.id
                ));
            }
        }
    }

    let mut vp_coords: BTreeMap<usize, Vec3> = BTreeMap::new();
    for ent in entities.values() {
        if ent.entity_type == "VERTEX_POINT" {
            let args = split_top_level_args(&ent.args);
            if let Some(cp_id) = args.get(1).and_then(|t| parse_ref_token(t)) {
                if let Some(&coord) = cp_coords.get(&cp_id) {
                    vp_coords.insert(ent.id, coord);
                } else {
                    errors.push(format!(
                        "VERTEX_POINT #{} does not reference a valid CARTESIAN_POINT",
                        ent.id
                    ));
                }
            } else {
                errors.push(format!(
                    "VERTEX_POINT #{} missing CARTESIAN_POINT reference",
                    ent.id
                ));
            }
        }
    }

    // Parse EDGE_CURVE -> (start_vp, end_vp)
    let mut edge_curves: BTreeMap<usize, (usize, usize)> = BTreeMap::new();
    for ent in entities.values() {
        if ent.entity_type == "EDGE_CURVE" {
            let args = split_top_level_args(&ent.args);
            let v1 = args.get(1).and_then(|t| parse_ref_token(t));
            let v2 = args.get(2).and_then(|t| parse_ref_token(t));
            match (v1, v2) {
                (Some(a), Some(b)) if vp_coords.contains_key(&a) && vp_coords.contains_key(&b) => {
                    edge_curves.insert(ent.id, (a, b));
                }
                _ => {
                    errors.push(format!(
                        "EDGE_CURVE #{} has invalid VERTEX_POINT references",
                        ent.id
                    ));
                }
            }
        }
    }

    // Parse ORIENTED_EDGE -> (edge_curve_id, same_sense)
    let mut oriented_edges: BTreeMap<usize, (usize, bool)> = BTreeMap::new();
    for ent in entities.values() {
        if ent.entity_type == "ORIENTED_EDGE" {
            let args = split_top_level_args(&ent.args);
            let ec_id = args.get(3).and_then(|t| parse_ref_token(t));
            let orient = args.get(4).map(|s| s.trim());
            match (ec_id, orient) {
                (Some(ec), Some(".T.")) if edge_curves.contains_key(&ec) => {
                    oriented_edges.insert(ent.id, (ec, true));
                }
                (Some(ec), Some(".F.")) if edge_curves.contains_key(&ec) => {
                    oriented_edges.insert(ent.id, (ec, false));
                }
                _ => {
                    errors.push(format!(
                        "ORIENTED_EDGE #{} has invalid EDGE_CURVE or orientation",
                        ent.id
                    ));
                }
            }
        }
    }

    // Parse EDGE_LOOP -> Vec<oriented_edge_id>
    let mut edge_loops: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for ent in entities.values() {
        if ent.entity_type == "EDGE_LOOP" {
            let args = split_top_level_args(&ent.args);
            let oe_refs = args
                .get(1)
                .map(|s| extract_entity_refs(s))
                .unwrap_or_default();
            if oe_refs.len() < 3 {
                errors.push(format!(
                    "EDGE_LOOP #{} has fewer than 3 oriented edges",
                    ent.id
                ));
            }
            edge_loops.insert(ent.id, oe_refs);
        }
    }

    // Parse FACE_OUTER_BOUND / FACE_BOUND -> (loop_id, same_sense)
    let mut face_bounds: BTreeMap<usize, (usize, bool)> = BTreeMap::new();
    for ent in entities.values() {
        if ent.entity_type == "FACE_OUTER_BOUND" || ent.entity_type == "FACE_BOUND" {
            let args = split_top_level_args(&ent.args);
            let loop_id = args.get(1).and_then(|t| parse_ref_token(t));
            let sense = args.get(2).map(|s| s.trim() != ".F.").unwrap_or(true);
            if let Some(lid) = loop_id {
                face_bounds.insert(ent.id, (lid, sense));
            } else {
                errors.push(format!("{} #{} missing loop ref", ent.entity_type, ent.id));
            }
        }
    }

    // Validate MANIFOLD_SOLID_BREP -> CLOSED_SHELL -> ADVANCED_FACE chain
    let closed_shells: Vec<&ParsedStepEntity> = entities
        .values()
        .filter(|e| e.entity_type == "CLOSED_SHELL")
        .collect();
    let manifold_solids: Vec<&ParsedStepEntity> = entities
        .values()
        .filter(|e| e.entity_type == "MANIFOLD_SOLID_BREP")
        .collect();

    let has_closed_shell = !closed_shells.is_empty();
    let has_manifold_solid_brep = !manifold_solids.is_empty();

    if !has_closed_shell {
        errors.push("missing CLOSED_SHELL entity".to_string());
    }
    if !has_manifold_solid_brep {
        errors.push("missing MANIFOLD_SOLID_BREP entity".to_string());
    }

    for solid in &manifold_solids {
        let args = split_top_level_args(&solid.args);
        let shell_ref = args.get(1).and_then(|t| parse_ref_token(t));
        match shell_ref.and_then(|id| entities.get(&id)) {
            Some(ent) if ent.entity_type == "CLOSED_SHELL" => {}
            _ => errors.push(format!(
                "MANIFOLD_SOLID_BREP #{} does not reference a CLOSED_SHELL",
                solid.id
            )),
        }
    }

    // Reconstruct vertex bounding box from VERTEX_POINT coordinates
    let mut bbox_min = [f64::INFINITY; 3];
    let mut bbox_max = [f64::NEG_INFINITY; 3];
    for p in vp_coords.values() {
        bbox_min[0] = bbox_min[0].min(p.0);
        bbox_min[1] = bbox_min[1].min(p.1);
        bbox_min[2] = bbox_min[2].min(p.2);
        bbox_max[0] = bbox_max[0].max(p.0);
        bbox_max[1] = bbox_max[1].max(p.1);
        bbox_max[2] = bbox_max[2].max(p.2);
    }
    if vp_coords.is_empty() {
        bbox_min = [0.0, 0.0, 0.0];
        bbox_max = [0.0, 0.0, 0.0];
    }

    // Walk CLOSED_SHELL -> ADVANCED_FACE loops (both to validate loop continuity & rebuild mesh)
    let mut mesh_vertices: Vec<Vec3> = Vec::new();
    let mut vp_to_mesh_idx: BTreeMap<usize, usize> = BTreeMap::new();
    let mut mesh_triangles: Vec<[usize; 3]> = Vec::new();

    for (&vp_id, &pos) in &vp_coords {
        let idx = mesh_vertices.len();
        mesh_vertices.push(pos);
        vp_to_mesh_idx.insert(vp_id, idx);
    }

    for shell in &closed_shells {
        let args = split_top_level_args(&shell.args);
        let face_refs = args
            .get(1)
            .map(|s| extract_entity_refs(s))
            .unwrap_or_default();
        if face_refs.is_empty() {
            errors.push(format!("CLOSED_SHELL #{} contains zero faces", shell.id));
            continue;
        }
        for af_id in face_refs {
            let Some(af_ent) = entities.get(&af_id) else {
                continue;
            };
            if af_ent.entity_type != "ADVANCED_FACE" {
                errors.push(format!(
                    "CLOSED_SHELL #{} references non-ADVANCED_FACE #{}",
                    shell.id, af_id
                ));
                continue;
            }
            let af_args = split_top_level_args(&af_ent.args);
            let bound_refs = af_args
                .get(1)
                .map(|s| extract_entity_refs(s))
                .unwrap_or_default();
            let face_same_sense = af_args.get(3).map(|s| s.trim() != ".F.").unwrap_or(true);

            let Some(&first_bound_id) = bound_refs.first() else {
                errors.push(format!("ADVANCED_FACE #{af_id} has no face bounds"));
                continue;
            };
            let Some(&(loop_id, bound_sense)) = face_bounds.get(&first_bound_id) else {
                errors.push(format!(
                    "ADVANCED_FACE #{af_id} references unknown bound #{first_bound_id}"
                ));
                continue;
            };
            let Some(oe_list) = edge_loops.get(&loop_id) else {
                errors.push(format!(
                    "FACE_OUTER_BOUND #{first_bound_id} references unknown EDGE_LOOP #{loop_id}"
                ));
                continue;
            };

            let mut loop_vps: Vec<usize> = Vec::with_capacity(oe_list.len());
            let mut prev_end: Option<usize> = None;
            let mut loop_valid = true;

            for &oe_id in oe_list {
                let Some(&(ec_id, oe_sense)) = oriented_edges.get(&oe_id) else {
                    loop_valid = false;
                    break;
                };
                let Some(&(v_start, v_end)) = edge_curves.get(&ec_id) else {
                    loop_valid = false;
                    break;
                };
                let (s, e) = if oe_sense {
                    (v_start, v_end)
                } else {
                    (v_end, v_start)
                };
                if let Some(pe) = prev_end {
                    if pe != s {
                        errors.push(format!(
                            "discontinuous EDGE_LOOP #{loop_id} in ADVANCED_FACE #{af_id}"
                        ));
                        loop_valid = false;
                        break;
                    }
                }
                loop_vps.push(s);
                prev_end = Some(e);
            }

            if loop_valid {
                if let (Some(&first_vp), Some(last_end)) = (loop_vps.first(), prev_end) {
                    if first_vp != last_end {
                        errors.push(format!(
                            "unclosed EDGE_LOOP #{loop_id} in ADVANCED_FACE #{af_id}"
                        ));
                        loop_valid = false;
                    }
                }
            }

            if loop_valid && reconstruct_mesh && loop_vps.len() >= 3 {
                let mut ring: Vec<usize> = Vec::with_capacity(loop_vps.len());
                for vp in &loop_vps {
                    if let Some(&idx) = vp_to_mesh_idx.get(vp) {
                        ring.push(idx);
                    }
                }
                let flip = face_same_sense != bound_sense;
                if flip {
                    ring.reverse();
                }
                if ring.len() >= 3 {
                    let v0 = ring.first().copied().unwrap_or(0);
                    for i in 1..(ring.len() - 1) {
                        if let (Some(&v1), Some(&v2)) = (ring.get(i), ring.get(i + 1)) {
                            mesh_triangles.push([v0, v1, v2]);
                        }
                    }
                }
            }
        }
    }

    let advanced_face_count = entity_counts.get("ADVANCED_FACE").copied().unwrap_or(0);
    let valid = errors.is_empty()
        && duplicate_ids.is_empty()
        && dangling_refs.is_empty()
        && has_closed_shell
        && has_manifold_solid_brep
        && advanced_face_count > 0;

    let report = StepValidationReport {
        valid,
        schema,
        product_name,
        total_entities: entities.len(),
        entity_counts,
        dangling_refs,
        duplicate_ids,
        has_closed_shell,
        has_manifold_solid_brep,
        vertex_count: vp_coords.len(),
        edge_curve_count: edge_curves.len(),
        oriented_edge_count: oriented_edges.len(),
        advanced_face_count,
        bbox_min,
        bbox_max,
        errors,
    };

    let mesh_opt = if reconstruct_mesh && valid && !mesh_triangles.is_empty() {
        Some(weld_vertices(
            &TriangleMesh {
                vertices: mesh_vertices,
                triangles: mesh_triangles,
            },
            1e-6,
        ))
    } else {
        None
    };

    Ok((mesh_opt, report))
}

use crate::error::{CadError, CadResult};
use crate::math::{polygon_signed_area_2d, triangulate_polygon_2d, Vec2, Vec3};
use crate::mesh::{analyze_mesh, compact_mesh, diff_meshes, weld_vertices, TriangleMesh};
use crate::nurbs::{NurbsCurve, NurbsSurface};
use crate::tolerance::{GdtSymbol, MaterialCondition, PmiAnnotation};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::PI;
use std::ops::{Add, Sub};

/// Default maximum entity count accepted by the STEP parser (DoS guard).
pub const DEFAULT_MAX_STEP_ENTITIES: usize = 250_000;
/// Maximum input byte size accepted by the STEP parser (64 MiB).
pub const MAX_STEP_INPUT_BYTES: usize = 64 * 1024 * 1024;
/// Maximum parenthesis nesting depth accepted in STEP entity arguments (stack/DoS guard).
pub const MAX_STEP_PAREN_DEPTH: usize = 64;
/// Default discretization segments for analytical `CIRCLE`, `B_SPLINE_CURVE_WITH_KNOTS`,
/// and analytical curved surfaces.
pub const DEFAULT_STEP_CURVE_SEGMENTS: usize = 32;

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

/// Configuration & safety limits for ISO-10303-21 STEP import.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
pub struct StepImportOptions {
    /// Maximum allowed `#id` entities before rejecting with `CadError::StepError`.
    pub max_entities: usize,
    /// Angular/curve subdivision count for analytical `CIRCLE`, `B_SPLINE_CURVE_WITH_KNOTS`,
    /// and `CYLINDRICAL_SURFACE` entities.
    pub curve_segments: usize,
}

impl Default for StepImportOptions {
    fn default() -> Self {
        Self {
            max_entities: DEFAULT_MAX_STEP_ENTITIES,
            curve_segments: DEFAULT_STEP_CURVE_SEGMENTS,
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
    pub shell_count: usize,
    pub product_count: usize,
    pub assembly_occurrence_count: usize,
    pub surface_types: BTreeMap<String, usize>,
    pub vertex_count: usize,
    pub edge_curve_count: usize,
    pub oriented_edge_count: usize,
    pub advanced_face_count: usize,
    pub bbox_min: [f64; 3],
    pub bbox_max: [f64; 3],
    pub errors: Vec<String>,
}

/// Bidirectional STEP round-trip conservation report (`mesh -> STEP -> mesh`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct StepRoundTripReport {
    pub schema: String,
    pub valid: bool,
    pub entity_count: usize,
    pub original_volume: f64,
    pub imported_volume: f64,
    pub volume_rel_diff: f64,
    pub original_area: f64,
    pub imported_area: f64,
    pub area_rel_diff: f64,
    pub bbox_max_diff: f64,
    pub hausdorff_distance: f64,
    pub original_watertight: bool,
    pub imported_watertight: bool,
    pub original_euler: i64,
    pub imported_euler: i64,
    pub conserved: bool,
}

/// Bidirectional STEP AP242 PMI round-trip conservation report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct StepPmiRoundTripReport {
    pub geometry: StepRoundTripReport,
    pub pmi_exported_count: usize,
    pub pmi_extracted_count: usize,
    pub pmi_exact_match: bool,
    pub extracted_pmi: Vec<PmiAnnotation>,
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
    export_step_with_pmi(mesh, options, &[])
}

/// Export a solid triangle mesh as a valid ISO-10303-21 STEP AP242 file with embedded semantic PMI
/// annotations (linear/ISO-286 tolerances, GD&T feature control frames, and datum features).
pub fn export_step_ap242_with_pmi(
    mesh: &TriangleMesh,
    product_name: &str,
    pmi: &[PmiAnnotation],
) -> CadResult<String> {
    let opts = StepExportOptions {
        schema: StepSchema::Ap242,
        product_name: product_name.to_string(),
        ..StepExportOptions::default()
    };
    export_step_with_pmi(mesh, &opts, pmi)
}

/// Export a solid `TriangleMesh` as a full ISO-10303-21 STEP B-Rep with optional semantic PMI entities.
pub fn export_step_with_pmi(
    mesh: &TriangleMesh,
    options: &StepExportOptions,
    pmi: &[PmiAnnotation],
) -> CadResult<String> {
    for ann in pmi {
        ann.validate()?;
    }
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
        format!(
            "ADVANCED_BREP_SHAPE_REPRESENTATION('{prod_name}',(#{global_axis},#{solid_id}),#{geom_ctx})"
        ),
    );
    let _sdr = emit(
        &mut out,
        format!("SHAPE_DEFINITION_REPRESENTATION(#{pds},#{brep_rep})"),
    );

    // 5. Optional STEP AP242 Product Manufacturing Information (PMI) semantic entities + comments
    if !pmi.is_empty() {
        out.push_str("/* STEP AP242 PMI ANNOTATIONS */\n");
        for ann in pmi {
            match ann {
                PmiAnnotation::Datum { label, description } => {
                    let lbl = sanitize_step_string(label, "A");
                    let desc = if description.trim().is_empty() {
                        String::new()
                    } else {
                        sanitize_step_string(description, "")
                    };
                    out.push_str(&format!("/* PMI DATUM [{lbl}] {desc} */\n"));
                    let _df = emit(
                        &mut out,
                        format!("DATUM_FEATURE('{lbl}','{desc}',#{pds},.T.)"),
                    );
                }
                PmiAnnotation::LinearDimension {
                    name,
                    nominal_mm,
                    upper_tol_mm,
                    lower_tol_mm,
                    iso_fit,
                } => {
                    let nm = sanitize_step_string(name, "DIM");
                    let fit_tag = iso_fit
                        .as_deref()
                        .map(|f| format!("ISO286:{}", sanitize_step_string(f, "")))
                        .unwrap_or_default();
                    let fit_comment = iso_fit.as_deref().unwrap_or("-");
                    out.push_str(&format!(
                        "/* PMI DIM {nm}: {nominal_mm:.4} (+{upper_tol_mm:.4}/{lower_tol_mm:.4}) mm fit={fit_comment} */\n"
                    ));
                    let sa = emit(
                        &mut out,
                        format!("SHAPE_ASPECT('{nm}','{fit_tag}',#{pds},.T.)"),
                    );
                    let nom_mwu = emit(
                        &mut out,
                        format!(
                            "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({}),#{len_unit})",
                            fmt_f64(*nominal_mm)
                        ),
                    );
                    let lo_mwu = emit(
                        &mut out,
                        format!(
                            "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({}),#{len_unit})",
                            fmt_f64(*lower_tol_mm)
                        ),
                    );
                    let hi_mwu = emit(
                        &mut out,
                        format!(
                            "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({}),#{len_unit})",
                            fmt_f64(*upper_tol_mm)
                        ),
                    );
                    let ds = emit(&mut out, format!("DIMENSIONAL_SIZE(#{sa},'{nm}')"));
                    let _dcr = emit(
                        &mut out,
                        format!("DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#{ds},#{nom_mwu})"),
                    );
                    let tv = emit(&mut out, format!("TOLERANCE_VALUE(#{lo_mwu},#{hi_mwu})"));
                    let _pmt = emit(&mut out, format!("PLUS_MINUS_TOLERANCE(#{tv},#{ds})"));
                    if let Some(fit_str) = iso_fit {
                        let fs = sanitize_step_string(fit_str, "");
                        let _dri = emit(
                            &mut out,
                            format!("DESCRIPTIVE_REPRESENTATION_ITEM('ISO_286_FIT','{nm}:{fs}')"),
                        );
                    }
                }
                PmiAnnotation::GeometricTolerance {
                    name,
                    symbol,
                    tolerance_mm,
                    datums,
                    material_condition,
                } => {
                    let nm = sanitize_step_string(name, "GDT");
                    let datum_list = datums
                        .iter()
                        .map(|d| sanitize_step_string(d, ""))
                        .filter(|d| !d.is_empty())
                        .collect::<Vec<_>>()
                        .join(",");
                    let mc = material_condition.code();
                    let ent = symbol.step_entity_name();
                    out.push_str(&format!(
                        "/* PMI GDT {nm}: {ent} {tolerance_mm:.4} mm [{mc}] datums=[{datum_list}] */\n"
                    ));
                    let sa = emit(
                        &mut out,
                        format!("SHAPE_ASPECT('{nm}','gdt_target',#{pds},.T.)"),
                    );
                    let tol_mwu = emit(
                        &mut out,
                        format!(
                            "LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE({}),#{len_unit})",
                            fmt_f64(*tolerance_mm)
                        ),
                    );
                    let meta = format!("datums={datum_list}|mc={mc}");
                    let _gdt = emit(&mut out, format!("{ent}('{nm}','{meta}',#{tol_mwu},#{sa})"));
                }
            }
        }
    }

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

/// Orthonormal 3D frame decoded from `AXIS2_PLACEMENT_3D`.
#[derive(Debug, Clone, Copy)]
struct Axis2Placement3D {
    origin: Vec3,
    axis: Vec3,    // local Z
    ref_dir: Vec3, // local X
    y_dir: Vec3,   // local Y = axis x ref_dir
}

impl Axis2Placement3D {
    fn from_vectors(origin: Vec3, axis_opt: Option<Vec3>, ref_opt: Option<Vec3>) -> Self {
        let axis = axis_opt
            .and_then(|v| v.normalized())
            .unwrap_or(Vec3(0.0, 0.0, 1.0));
        let candidate = ref_opt.unwrap_or_else(|| {
            if axis.0.abs() < 0.9 {
                Vec3(1.0, 0.0, 0.0)
            } else {
                Vec3(0.0, 1.0, 0.0)
            }
        });
        let ortho = candidate.sub(axis.scale(candidate.dot(axis)));
        let ref_dir = ortho.normalized().unwrap_or_else(|| {
            let alt = if axis.0.abs() < 0.9 {
                Vec3(1.0, 0.0, 0.0)
            } else {
                Vec3(0.0, 1.0, 0.0)
            };
            alt.sub(axis.scale(alt.dot(axis)))
                .normalized()
                .unwrap_or(Vec3(1.0, 0.0, 0.0))
        });
        let y_dir = axis
            .cross(ref_dir)
            .normalized()
            .unwrap_or(Vec3(0.0, 1.0, 0.0));
        Self {
            origin,
            axis,
            ref_dir,
            y_dir,
        }
    }
    fn apply_point(self, local: Vec3) -> Vec3 {
        self.origin
            .add(self.ref_dir.scale(local.0))
            .add(self.y_dir.scale(local.1))
            .add(self.axis.scale(local.2))
    }

    /// Map a point from `self` frame coordinates into `target` frame coordinates
    /// (STEP `ITEM_DEFINED_TRANSFORMATION(#from, #to)`).
    fn transform_to(self, target: Axis2Placement3D, p: Vec3) -> Vec3 {
        let rel = p.sub(self.origin);
        let lx = rel.dot(self.ref_dir);
        let ly = rel.dot(self.y_dir);
        let lz = rel.dot(self.axis);
        target.apply_point(Vec3(lx, ly, lz))
    }
}

/// Decoded STEP curve geometry referenced by `EDGE_CURVE`.
#[derive(Debug, Clone)]
enum StepCurve {
    Line {
        #[allow(dead_code)]
        point: Vec3,
        #[allow(dead_code)]
        dir: Vec3,
    },
    Circle {
        placement: Axis2Placement3D,
        radius: f64,
    },
    BSpline(NurbsCurve),
}

/// Decoded STEP surface geometry referenced by `ADVANCED_FACE`.
#[derive(Debug, Clone)]
enum StepSurface {
    Plane(Axis2Placement3D),
    Cylindrical {
        placement: Axis2Placement3D,
        radius: f64,
    },
    Conical {
        placement: Axis2Placement3D,
        radius: f64,
        semi_angle: f64,
    },
    Spherical {
        placement: Axis2Placement3D,
        radius: f64,
    },
    Toroidal {
        placement: Axis2Placement3D,
        major_radius: f64,
        minor_radius: f64,
    },
    BSpline(NurbsSurface),
}

/// Decoded `EDGE_CURVE` record.
#[derive(Debug, Clone, Copy)]
struct StepEdgeCurve {
    start_vp: usize,
    end_vp: usize,
    curve_id: Option<usize>,
    same_sense: bool,
}

/// Strip ISO-10303-21 block comments `/* ... */` while preserving single-quoted strings
/// and rejecting unterminated strings or comments.
fn strip_step_comments(input: &str) -> CadResult<String> {
    if input.len() > MAX_STEP_INPUT_BYTES {
        return Err(CadError::StepError(format!(
            "STEP input size {} exceeds maximum {} bytes",
            input.len(),
            MAX_STEP_INPUT_BYTES
        )));
    }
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
            let mut closed = false;
            while i + 1 < bytes.len() {
                if bytes.get(i) == Some(&b'*') && bytes.get(i + 1) == Some(&b'/') {
                    i += 2;
                    closed = true;
                    break;
                }
                i += 1;
            }
            if !closed {
                return Err(CadError::StepError(
                    "unterminated block comment `/*` in STEP file".to_string(),
                ));
            }
            continue;
        }
        out.push(b as char);
        i += 1;
    }
    if in_string {
        return Err(CadError::StepError(
            "unterminated single-quoted string literal in STEP file".to_string(),
        ));
    }
    Ok(out)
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

/// Verify balanced parentheses and enforce strict maximum nesting depth outside single-quoted strings.
fn validate_parens_and_depth(s: &str, max_depth: usize) -> Result<(), &'static str> {
    let mut depth: i64 = 0;
    let mut in_string = false;
    let mut chars = s.chars().peekable();
    while let Some(ch) = chars.next() {
        if in_string {
            if ch == '\'' {
                if chars.peek() == Some(&'\'') {
                    let _ = chars.next();
                } else {
                    in_string = false;
                }
            }
            continue;
        }
        match ch {
            '\'' => in_string = true,
            '(' => {
                depth += 1;
                if depth as usize > max_depth {
                    return Err("nesting_depth");
                }
            }
            ')' => {
                depth -= 1;
                if depth < 0 {
                    return Err("unbalanced");
                }
            }
            _ => {}
        }
    }
    if in_string || depth != 0 {
        Err("unbalanced")
    } else {
        Ok(())
    }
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

fn parse_step_f64(tok: &str) -> Option<f64> {
    let t = tok.trim();
    if t.is_empty() {
        return None;
    }
    let normalized = if t.contains('D') || t.contains('d') {
        t.replace(['D', 'd'], "E")
    } else {
        t.to_string()
    };
    let v = normalized.parse::<f64>().ok()?;
    if v.is_finite() {
        Some(v)
    } else {
        None
    }
}

fn parse_f64_list(tok: &str) -> Option<Vec<f64>> {
    let inner = tok.trim().strip_prefix('(')?.strip_suffix(')')?.trim();
    if inner.is_empty() {
        return Some(Vec::new());
    }
    let mut out = Vec::new();
    for part in inner.split(',') {
        out.push(parse_step_f64(part)?);
    }
    Some(out)
}

fn parse_usize_list(tok: &str) -> Option<Vec<usize>> {
    let inner = tok.trim().strip_prefix('(')?.strip_suffix(')')?.trim();
    if inner.is_empty() {
        return Some(Vec::new());
    }
    let mut out = Vec::new();
    for part in inner.split(',') {
        let v = part.trim().parse::<usize>().ok()?;
        out.push(v);
    }
    Some(out)
}

fn parse_vec3_arg(args: &str) -> Option<Vec3> {
    let top = split_top_level_args(args);
    let coords_arg = top.get(1)?;
    let vals = parse_f64_list(coords_arg)?;
    let (&x, &y, &z) = (vals.first()?, vals.get(1)?, vals.get(2)?);
    if x.is_finite() && y.is_finite() && z.is_finite() {
        Some(Vec3(x, y, z))
    } else {
        None
    }
}

/// Iterative 3-color DFS cycle detector over the `#id` entity reference graph.
/// Uses zero recursion so arbitrarily deep entity chains can never overflow the stack.
fn detect_entity_ref_cycle(entities: &BTreeMap<usize, ParsedStepEntity>) -> Option<Vec<usize>> {
    // 0 = unvisited, 1 = visiting (on stack), 2 = finished
    let mut color: BTreeMap<usize, u8> = BTreeMap::new();
    let mut stack: Vec<(usize, usize)> = Vec::new();
    let mut path: Vec<usize> = Vec::new();

    for &start_id in entities.keys() {
        if color.get(&start_id).copied().unwrap_or(0) != 0 {
            continue;
        }
        color.insert(start_id, 1);
        stack.push((start_id, 0));
        path.push(start_id);

        while let Some((node_id, edge_idx)) = stack.last_mut() {
            let cur_id = *node_id;
            let idx = *edge_idx;
            let next_ref = entities.get(&cur_id).and_then(|e| e.refs.get(idx).copied());

            if let Some(target) = next_ref {
                *edge_idx += 1;
                if !entities.contains_key(&target) {
                    continue;
                }
                let c = color.get(&target).copied().unwrap_or(0);
                if c == 1 {
                    // Found cycle: extract cycle slice from `path`
                    let pos = path.iter().position(|&id| id == target).unwrap_or(0);
                    let mut cycle = path.get(pos..).unwrap_or(&[]).to_vec();
                    cycle.push(target);
                    return Some(cycle);
                } else if c == 0 {
                    color.insert(target, 1);
                    stack.push((target, 0));
                    path.push(target);
                }
            } else {
                color.insert(cur_id, 2);
                stack.pop();
                path.pop();
            }
        }
    }

    None
}

struct ParsedStepDocument {
    schema: String,
    product_name: String,
    entities: BTreeMap<usize, ParsedStepEntity>,
    duplicate_ids: Vec<usize>,
    errors: Vec<String>,
}

fn parse_step_document(text: &str, options: StepImportOptions) -> CadResult<ParsedStepDocument> {
    let cleaned = strip_step_comments(text)?;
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
                if entities.len() >= options.max_entities {
                    return Err(CadError::StepError(format!(
                        "STEP entity count exceeds limit of {}",
                        options.max_entities
                    )));
                }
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
                    match validate_parens_and_depth(rhs, MAX_STEP_PAREN_DEPTH) {
                        Err("nesting_depth") => {
                            return Err(CadError::StepError(format!(
                                "parenthesis nesting depth in entity `#{id}` exceeds limit of {MAX_STEP_PAREN_DEPTH}"
                            )));
                        }
                        Err(_) => {
                            errors
                                .push(format!("unbalanced parentheses in complex entity `#{id}`"));
                            continue;
                        }
                        Ok(()) => ("COMPLEX_ENTITY".to_string(), rhs.to_string()),
                    }
                } else if let Some(paren) = rhs.find('(') {
                    let et = rhs.get(..paren).unwrap_or("").trim().to_ascii_uppercase();
                    let ar = rhs.get(paren..).unwrap_or("").trim().to_string();
                    if et.is_empty() {
                        errors.push(format!("malformed entity header for `#{id}`"));
                        continue;
                    }
                    match validate_parens_and_depth(&ar, MAX_STEP_PAREN_DEPTH) {
                        Err("nesting_depth") => {
                            return Err(CadError::StepError(format!(
                                "parenthesis nesting depth in entity `#{id}` exceeds limit of {MAX_STEP_PAREN_DEPTH}"
                            )));
                        }
                        Err(_) => {
                            errors.push(format!("unbalanced parens for `#{id}`"));
                            continue;
                        }
                        Ok(()) => (et, ar),
                    }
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

    // Strict cycle guard on the `#id` entity reference graph (iterative DFS, zero recursion).
    if let Some(cycle) = detect_entity_ref_cycle(&entities) {
        let chain = cycle
            .iter()
            .map(|id| format!("#{id}"))
            .collect::<Vec<_>>()
            .join(" -> ");
        return Err(CadError::StepError(format!(
            "cyclic entity reference detected: {chain}"
        )));
    }

    Ok(ParsedStepDocument {
        schema,
        product_name,
        entities,
        duplicate_ids,
        errors,
    })
}

/// Structurally parse and validate an ISO-10303-21 STEP file using default limits.
pub fn parse_and_validate_step(text: &str) -> CadResult<StepValidationReport> {
    parse_and_validate_step_with_options(text, StepImportOptions::default())
}

/// Structurally parse and validate an ISO-10303-21 STEP file with explicit options/limits.
pub fn parse_and_validate_step_with_options(
    text: &str,
    options: StepImportOptions,
) -> CadResult<StepValidationReport> {
    let (_, report) = import_step_internal(text, false, options)?;
    Ok(report)
}

/// Parse, validate, and reconstruct a `TriangleMesh` from an ISO-10303-21 STEP B-Rep file.
pub fn import_step_mesh(text: &str) -> CadResult<(TriangleMesh, StepValidationReport)> {
    import_step_mesh_with_options(text, StepImportOptions::default())
}

/// Parse, validate, and reconstruct a `TriangleMesh` from a STEP B-Rep file with explicit options.
pub fn import_step_mesh_with_options(
    text: &str,
    options: StepImportOptions,
) -> CadResult<(TriangleMesh, StepValidationReport)> {
    let (mesh_opt, report) = import_step_internal(text, true, options)?;
    let mesh = mesh_opt.ok_or_else(|| {
        CadError::StepError(format!(
            "failed to reconstruct solid mesh from STEP: {:?}",
            report.errors
        ))
    })?;
    Ok((mesh, report))
}

/// Perform an end-to-end bidirectional STEP round-trip conservation check:
/// `mesh -> export_step -> import_step_mesh -> compare volume, area, bbox, watertightness, Hausdorff`.
pub fn verify_step_roundtrip(
    mesh: &TriangleMesh,
    export_opts: &StepExportOptions,
    tol: f64,
) -> CadResult<StepRoundTripReport> {
    let m_orig = analyze_mesh(mesh);
    let step_text = export_step(mesh, export_opts)?;
    let (imported, val_report) = import_step_mesh(&step_text)?;
    let diff = diff_meshes(mesh, &imported, tol);
    let m_imp = diff.metrics_b;
    let area_denom = m_orig.surface_area.max(m_imp.surface_area).max(1e-12);
    let area_rel_diff = diff.area_diff / area_denom;

    let conserved = val_report.valid
        && val_report.dangling_refs.is_empty()
        && val_report.duplicate_ids.is_empty()
        && diff.within_tolerance
        && diff.volume_rel_diff <= 1e-4
        && area_rel_diff <= 1e-4
        && m_imp.watertight == m_orig.watertight
        && m_imp.euler_characteristic == m_orig.euler_characteristic;

    Ok(StepRoundTripReport {
        schema: val_report.schema,
        valid: val_report.valid,
        entity_count: val_report.total_entities,
        original_volume: m_orig.volume,
        imported_volume: m_imp.volume,
        volume_rel_diff: diff.volume_rel_diff,
        original_area: m_orig.surface_area,
        imported_area: m_imp.surface_area,
        area_rel_diff,
        bbox_max_diff: diff.bbox_max_diff,
        hausdorff_distance: diff.hausdorff_distance,
        original_watertight: m_orig.watertight,
        imported_watertight: m_imp.watertight,
        original_euler: m_orig.euler_characteristic,
        imported_euler: m_imp.euler_characteristic,
        conserved,
    })
}

fn parse_length_measure_value(args: &str) -> Option<f64> {
    let top = split_top_level_args(args);
    let first = top.first()?.trim();
    if let Some(inner) = first
        .strip_prefix("LENGTH_MEASURE(")
        .and_then(|s| s.strip_suffix(')'))
    {
        parse_step_f64(inner)
    } else {
        parse_step_f64(first)
    }
}

fn unquote_step_arg(arg: &str) -> String {
    extract_first_step_quoted(arg).unwrap_or_default()
}

/// Extract semantic STEP AP242 PMI annotations (Datums, Linear/ISO-286 Dimensions, GD&T Frames)
/// directly from the parsed ISO-10303-21 DATA entities.
pub fn extract_step_pmi(text: &str) -> CadResult<Vec<PmiAnnotation>> {
    let doc = parse_step_document(text, StepImportOptions::default())?;

    let mut length_measures: BTreeMap<usize, f64> = BTreeMap::new();
    let mut shape_aspects: BTreeMap<usize, (String, String)> = BTreeMap::new();
    let mut dim_sizes: BTreeMap<usize, (usize, String)> = BTreeMap::new();
    let mut dim_nominals: BTreeMap<usize, f64> = BTreeMap::new();
    let mut tol_values: BTreeMap<usize, (f64, f64)> = BTreeMap::new();

    for ent in doc.entities.values() {
        match ent.entity_type.as_str() {
            "LENGTH_MEASURE_WITH_UNIT" => {
                if let Some(v) = parse_length_measure_value(&ent.args) {
                    length_measures.insert(ent.id, v);
                }
            }
            "SHAPE_ASPECT" => {
                let top = split_top_level_args(&ent.args);
                if let (Some(n), Some(d)) = (top.first(), top.get(1)) {
                    shape_aspects.insert(ent.id, (unquote_step_arg(n), unquote_step_arg(d)));
                }
            }
            "DIMENSIONAL_SIZE" => {
                let top = split_top_level_args(&ent.args);
                if let (Some(sa_tok), Some(name_tok)) = (top.first(), top.get(1)) {
                    if let Some(sa_id) = parse_ref_token(sa_tok) {
                        dim_sizes.insert(ent.id, (sa_id, unquote_step_arg(name_tok)));
                    }
                }
            }
            _ => {}
        }
    }

    for ent in doc.entities.values() {
        match ent.entity_type.as_str() {
            "DIMENSIONAL_CHARACTERISTIC_REPRESENTATION" => {
                let top = split_top_level_args(&ent.args);
                if let (Some(ds_tok), Some(nom_tok)) = (top.first(), top.get(1)) {
                    if let (Some(ds_id), Some(nom_id)) =
                        (parse_ref_token(ds_tok), parse_ref_token(nom_tok))
                    {
                        if let Some(&val) = length_measures.get(&nom_id) {
                            dim_nominals.insert(ds_id, val);
                        }
                    }
                }
            }
            "TOLERANCE_VALUE" => {
                let top = split_top_level_args(&ent.args);
                if let (Some(lo_tok), Some(hi_tok)) = (top.first(), top.get(1)) {
                    if let (Some(lo_id), Some(hi_id)) =
                        (parse_ref_token(lo_tok), parse_ref_token(hi_tok))
                    {
                        if let (Some(&lo), Some(&hi)) =
                            (length_measures.get(&lo_id), length_measures.get(&hi_id))
                        {
                            tol_values.insert(ent.id, (lo, hi));
                        }
                    }
                }
            }
            _ => {}
        }
    }

    let mut out = Vec::new();
    for ent in doc.entities.values() {
        if ent.entity_type == "DATUM_FEATURE" {
            let top = split_top_level_args(&ent.args);
            let label = top.first().map(|s| unquote_step_arg(s)).unwrap_or_default();
            let description = top.get(1).map(|s| unquote_step_arg(s)).unwrap_or_default();
            if !label.is_empty() {
                out.push(PmiAnnotation::Datum { label, description });
            }
        } else if ent.entity_type == "PLUS_MINUS_TOLERANCE" {
            let top = split_top_level_args(&ent.args);
            if let (Some(tv_tok), Some(ds_tok)) = (top.first(), top.get(1)) {
                if let (Some(tv_id), Some(ds_id)) =
                    (parse_ref_token(tv_tok), parse_ref_token(ds_tok))
                {
                    if let (Some(&(lo, hi)), Some((sa_id, name))) =
                        (tol_values.get(&tv_id), dim_sizes.get(&ds_id))
                    {
                        let nominal_mm = dim_nominals.get(&ds_id).copied().unwrap_or(0.0);
                        let iso_fit = shape_aspects.get(sa_id).and_then(|(_, desc)| {
                            desc.strip_prefix("ISO286:")
                                .filter(|s| !s.is_empty())
                                .map(ToString::to_string)
                        });
                        out.push(PmiAnnotation::LinearDimension {
                            name: name.clone(),
                            nominal_mm,
                            upper_tol_mm: hi,
                            lower_tol_mm: lo,
                            iso_fit,
                        });
                    }
                }
            }
        } else if let Some(symbol) = GdtSymbol::from_step_entity_name(&ent.entity_type) {
            let top = split_top_level_args(&ent.args);
            let name = top.first().map(|s| unquote_step_arg(s)).unwrap_or_default();
            let meta = top.get(1).map(|s| unquote_step_arg(s)).unwrap_or_default();
            let tol_mm = top
                .get(2)
                .and_then(|t| parse_ref_token(t))
                .and_then(|id| length_measures.get(&id).copied())
                .unwrap_or(0.0);
            let mut datums = Vec::new();
            let mut mc = MaterialCondition::Rfs;
            for part in meta.split('|') {
                if let Some(dlist) = part.strip_prefix("datums=") {
                    for d in dlist.split(',') {
                        let dt = d.trim();
                        if !dt.is_empty() {
                            datums.push(dt.to_string());
                        }
                    }
                } else if let Some(mc_str) = part.strip_prefix("mc=") {
                    mc = MaterialCondition::from_code(mc_str);
                }
            }
            if !name.is_empty() && tol_mm > 0.0 {
                out.push(PmiAnnotation::GeometricTolerance {
                    name,
                    symbol,
                    tolerance_mm: tol_mm,
                    datums,
                    material_condition: mc,
                });
            }
        }
    }

    Ok(out)
}

fn pmi_approx_eq(a: &PmiAnnotation, b: &PmiAnnotation) -> bool {
    match (a, b) {
        (
            PmiAnnotation::Datum {
                label: l1,
                description: d1,
            },
            PmiAnnotation::Datum {
                label: l2,
                description: d2,
            },
        ) => l1 == l2 && d1 == d2,
        (
            PmiAnnotation::LinearDimension {
                name: n1,
                nominal_mm: nom1,
                upper_tol_mm: hi1,
                lower_tol_mm: lo1,
                iso_fit: f1,
            },
            PmiAnnotation::LinearDimension {
                name: n2,
                nominal_mm: nom2,
                upper_tol_mm: hi2,
                lower_tol_mm: lo2,
                iso_fit: f2,
            },
        ) => {
            n1 == n2
                && (nom1 - nom2).abs() <= 1e-6
                && (hi1 - hi2).abs() <= 1e-6
                && (lo1 - lo2).abs() <= 1e-6
                && f1 == f2
        }
        (
            PmiAnnotation::GeometricTolerance {
                name: n1,
                symbol: s1,
                tolerance_mm: t1,
                datums: d1,
                material_condition: m1,
            },
            PmiAnnotation::GeometricTolerance {
                name: n2,
                symbol: s2,
                tolerance_mm: t2,
                datums: d2,
                material_condition: m2,
            },
        ) => n1 == n2 && s1 == s2 && (t1 - t2).abs() <= 1e-6 && d1 == d2 && m1 == m2,
        _ => false,
    }
}

/// Export a solid to STEP AP242 with semantic PMI annotations, re-import and validate both
/// B-Rep geometry conservation and exact PMI annotation round-trip fidelity.
pub fn verify_step_pmi_roundtrip(
    mesh: &TriangleMesh,
    product_name: &str,
    pmi: &[PmiAnnotation],
    tol: f64,
) -> CadResult<StepPmiRoundTripReport> {
    let m_orig = analyze_mesh(mesh);
    let step_text = export_step_ap242_with_pmi(mesh, product_name, pmi)?;
    let (imported, val_report) = import_step_mesh(&step_text)?;
    let extracted_pmi = extract_step_pmi(&step_text)?;

    let diff = diff_meshes(mesh, &imported, tol);
    let m_imp = diff.metrics_b;
    let area_denom = m_orig.surface_area.max(m_imp.surface_area).max(1e-12);
    let area_rel_diff = diff.area_diff / area_denom;

    let conserved = val_report.valid
        && val_report.dangling_refs.is_empty()
        && val_report.duplicate_ids.is_empty()
        && diff.within_tolerance
        && diff.volume_rel_diff <= 1e-4
        && area_rel_diff <= 1e-4
        && m_imp.watertight == m_orig.watertight
        && m_imp.euler_characteristic == m_orig.euler_characteristic;

    let pmi_exact_match = extracted_pmi.len() == pmi.len()
        && pmi
            .iter()
            .zip(extracted_pmi.iter())
            .all(|(a, b)| pmi_approx_eq(a, b));

    Ok(StepPmiRoundTripReport {
        geometry: StepRoundTripReport {
            schema: val_report.schema,
            valid: val_report.valid,
            entity_count: val_report.total_entities,
            original_volume: m_orig.volume,
            imported_volume: m_imp.volume,
            volume_rel_diff: diff.volume_rel_diff,
            original_area: m_orig.surface_area,
            imported_area: m_imp.surface_area,
            area_rel_diff,
            bbox_max_diff: diff.bbox_max_diff,
            hausdorff_distance: diff.hausdorff_distance,
            original_watertight: m_orig.watertight,
            imported_watertight: m_imp.watertight,
            original_euler: m_orig.euler_characteristic,
            imported_euler: m_imp.euler_characteristic,
            conserved,
        },
        pmi_exported_count: pmi.len(),
        pmi_extracted_count: extracted_pmi.len(),
        pmi_exact_match,
        extracted_pmi,
    })
}

/// Parse `B_SPLINE_CURVE_WITH_KNOTS` arguments into a validated `NurbsCurve`.
fn parse_bspline_curve(args: &str, cp_coords: &BTreeMap<usize, Vec3>) -> Option<NurbsCurve> {
    // B_SPLINE_CURVE_WITH_KNOTS('name', degree, (#cp1,...), .UNSPECIFIED., .F., .F., (m1,...), (k1,...), .UNSPECIFIED.)
    let top = split_top_level_args(args);
    let degree = top.get(1)?.trim().parse::<usize>().ok()?;
    let cp_refs = extract_entity_refs(top.get(2)?);
    if cp_refs.len() < 2 {
        return None;
    }
    let mut control_points = Vec::with_capacity(cp_refs.len());
    for id in cp_refs {
        control_points.push(*cp_coords.get(&id)?);
    }
    let mults = parse_usize_list(top.get(6)?)?;
    let unique_knots = parse_f64_list(top.get(7)?)?;
    if mults.len() != unique_knots.len() {
        return None;
    }
    let mut knots = Vec::new();
    for (&m, &k) in mults.iter().zip(unique_knots.iter()) {
        for _ in 0..m {
            knots.push(k);
        }
    }
    let weights = vec![1.0; control_points.len()];
    NurbsCurve::new(control_points, weights, degree, knots, false).ok()
}

/// Parse `B_SPLINE_SURFACE_WITH_KNOTS` arguments into a validated `NurbsSurface`.
fn parse_bspline_surface(args: &str, cp_coords: &BTreeMap<usize, Vec3>) -> Option<NurbsSurface> {
    // B_SPLINE_SURFACE_WITH_KNOTS('name', u_deg, v_deg, ((#c00,#c01,...),(#c10,...)),
    //   .UNSPECIFIED., u_closed, v_closed, self_intersect, (u_mults), (v_mults), (u_knots), (v_knots), .UNSPECIFIED.)
    let top = split_top_level_args(args);
    let u_deg = top.get(1)?.trim().parse::<usize>().ok()?;
    let v_deg = top.get(2)?.trim().parse::<usize>().ok()?;
    let rows_arg = top.get(3)?;
    let row_strs = split_top_level_args(rows_arg);
    if row_strs.len() < 2 {
        return None;
    }
    let mut control_points: Vec<Vec<Vec3>> = Vec::with_capacity(row_strs.len());
    let mut expected_cols: Option<usize> = None;
    for rstr in row_strs {
        let refs = extract_entity_refs(&rstr);
        if refs.len() < 2 {
            return None;
        }
        if let Some(ec) = expected_cols {
            if refs.len() != ec {
                return None;
            }
        } else {
            expected_cols = Some(refs.len());
        }
        let mut row = Vec::with_capacity(refs.len());
        for id in refs {
            row.push(*cp_coords.get(&id)?);
        }
        control_points.push(row);
    }

    let u_mults = parse_usize_list(top.get(8)?)?;
    let v_mults = parse_usize_list(top.get(9)?)?;
    let u_unique = parse_f64_list(top.get(10)?)?;
    let v_unique = parse_f64_list(top.get(11)?)?;
    if u_mults.len() != u_unique.len() || v_mults.len() != v_unique.len() {
        return None;
    }
    let mut u_knots = Vec::new();
    for (&m, &k) in u_mults.iter().zip(u_unique.iter()) {
        for _ in 0..m {
            u_knots.push(k);
        }
    }
    let mut v_knots = Vec::new();
    for (&m, &k) in v_mults.iter().zip(v_unique.iter()) {
        for _ in 0..m {
            v_knots.push(k);
        }
    }
    let cols = expected_cols.unwrap_or(0);
    let weights = vec![vec![1.0; cols]; control_points.len()];
    NurbsSurface::new(control_points, weights, u_deg, v_deg, u_knots, v_knots).ok()
}

/// Sample a single directed STEP edge into a sequence of 3D points `[start, ..., end]`.
fn sample_step_edge(
    ec: StepEdgeCurve,
    oe_sense: bool,
    vp_coords: &BTreeMap<usize, Vec3>,
    curves: &BTreeMap<usize, StepCurve>,
    curve_segments: usize,
) -> Option<Vec<Vec3>> {
    let p_start_ec = *vp_coords.get(&ec.start_vp)?;
    let p_end_ec = *vp_coords.get(&ec.end_vp)?;
    let (p_start, p_end) = if oe_sense {
        (p_start_ec, p_end_ec)
    } else {
        (p_end_ec, p_start_ec)
    };
    let effective_sense = ec.same_sense == oe_sense;
    let seg = curve_segments.max(8);

    match ec.curve_id.and_then(|cid| curves.get(&cid)) {
        Some(StepCurve::Circle { placement, radius }) => {
            let rel_s = p_start.sub(placement.origin);
            let rel_e = p_end.sub(placement.origin);
            let a_start = rel_s
                .dot(placement.y_dir)
                .atan2(rel_s.dot(placement.ref_dir));
            let a_end = rel_e
                .dot(placement.y_dir)
                .atan2(rel_e.dot(placement.ref_dir));

            let sweep = if ec.start_vp == ec.end_vp || p_start.dist(p_end) <= 1e-7 * radius.max(1.0)
            {
                if effective_sense {
                    2.0 * PI
                } else {
                    -2.0 * PI
                }
            } else if effective_sense {
                let mut d = (a_end - a_start).rem_euclid(2.0 * PI);
                if d <= 1e-9 {
                    d = 2.0 * PI;
                }
                d
            } else {
                let mut d = (a_start - a_end).rem_euclid(2.0 * PI);
                if d <= 1e-9 {
                    d = 2.0 * PI;
                }
                -d
            };

            let steps = (((sweep.abs() / (2.0 * PI)) * (seg as f64)).round() as usize).max(4);
            let mut pts = Vec::with_capacity(steps + 1);
            pts.push(p_start);
            for i in 1..steps {
                let ang = a_start + sweep * (i as f64) / (steps as f64);
                let p = placement
                    .origin
                    .add(placement.ref_dir.scale(radius * ang.cos()))
                    .add(placement.y_dir.scale(radius * ang.sin()));
                pts.push(p);
            }
            pts.push(p_end);
            Some(pts)
        }
        Some(StepCurve::BSpline(nurbs)) => {
            let mut sampled = nurbs.sample(seg).ok()?;
            if sampled.len() < 2 {
                return Some(vec![p_start, p_end]);
            }
            // Match curve sampling direction to (p_start -> p_end)
            let d_fwd = sampled
                .first()
                .map(|p| p.dist_sq(p_start))
                .unwrap_or(f64::INFINITY)
                + sampled
                    .last()
                    .map(|p| p.dist_sq(p_end))
                    .unwrap_or(f64::INFINITY);
            let d_rev = sampled
                .first()
                .map(|p| p.dist_sq(p_end))
                .unwrap_or(f64::INFINITY)
                + sampled
                    .last()
                    .map(|p| p.dist_sq(p_start))
                    .unwrap_or(f64::INFINITY);
            if d_rev < d_fwd {
                sampled.reverse();
            }
            if let Some(first) = sampled.first_mut() {
                *first = p_start;
            }
            if let Some(last) = sampled.last_mut() {
                *last = p_end;
            }
            Some(sampled)
        }
        _ => Some(vec![p_start, p_end]),
    }
}

/// Merge a 2D inner hole loop (CW) into a 2D outer polygon (CCW) via a valid bridge edge.
fn merge_hole_into_outer_2d(outer: &[Vec2], hole: &[Vec2]) -> Vec<Vec2> {
    if hole.len() < 3 || outer.len() < 3 {
        return outer.to_vec();
    }
    // Ensure outer is CCW and hole is CW
    let outer_ccw: Vec<Vec2> = if polygon_signed_area_2d(outer) >= 0.0 {
        outer.to_vec()
    } else {
        outer.iter().copied().rev().collect()
    };
    let hole_cw: Vec<Vec2> = if polygon_signed_area_2d(hole) <= 0.0 {
        hole.to_vec()
    } else {
        hole.iter().copied().rev().collect()
    };

    // Find rightmost vertex in hole, then closest outer vertex to the right (or overall closest)
    let mut h_idx = 0usize;
    let mut max_x = f64::NEG_INFINITY;
    for (i, p) in hole_cw.iter().enumerate() {
        if p.0 > max_x {
            max_x = p.0;
            h_idx = i;
        }
    }
    let h_pt = hole_cw.get(h_idx).copied().unwrap_or(Vec2::ZERO);

    let mut o_idx = 0usize;
    let mut best_dist = f64::INFINITY;
    for (i, p) in outer_ccw.iter().enumerate() {
        let d = p.sub(h_pt).norm_sq();
        if p.0 >= h_pt.0 - 1e-9 && d < best_dist {
            best_dist = d;
            o_idx = i;
        }
    }
    if !best_dist.is_finite() {
        for (i, p) in outer_ccw.iter().enumerate() {
            let d = p.sub(h_pt).norm_sq();
            if d < best_dist {
                best_dist = d;
                o_idx = i;
            }
        }
    }

    let mut merged = Vec::with_capacity(outer_ccw.len() + hole_cw.len() + 2);
    for p in outer_ccw.iter().take(o_idx + 1) {
        merged.push(*p);
    }
    for k in 0..hole_cw.len() {
        if let Some(&hp) = hole_cw.get((h_idx + k) % hole_cw.len()) {
            merged.push(hp);
        }
    }
    merged.push(h_pt);
    for p in outer_ccw.iter().skip(o_idx) {
        merged.push(*p);
    }
    merged
}

/// Triangulate a planar STEP face (outer loop + optional inner `FACE_BOUND` holes) into `mesh_vertices`/`mesh_triangles`.
fn triangulate_planar_step_face(
    outer_pts: &[Vec3],
    hole_loops: &[Vec<Vec3>],
    plane_opt: Option<Axis2Placement3D>,
    face_same_sense: bool,
    bound_sense: bool,
    mesh_vertices: &mut Vec<Vec3>,
    mesh_triangles: &mut Vec<[usize; 3]>,
) {
    if outer_pts.len() < 3 {
        return;
    }

    // Fast exact path for faceted triangular faces with no inner holes
    if outer_pts.len() == 3 && hole_loops.is_empty() {
        let base = mesh_vertices.len();
        mesh_vertices.extend_from_slice(outer_pts);
        let flip = face_same_sense != bound_sense;
        if flip {
            mesh_triangles.push([base, base + 2, base + 1]);
        } else {
            mesh_triangles.push([base, base + 1, base + 2]);
        }
        return;
    }

    // Compute plane frame (from explicit PLANE or Newell normal)
    let frame = plane_opt.unwrap_or_else(|| {
        let mut n = Vec3::ZERO;
        let m = outer_pts.len();
        for i in 0..m {
            if let (Some(&a), Some(&b)) = (outer_pts.get(i), outer_pts.get((i + 1) % m)) {
                n.0 += (a.1 - b.1) * (a.2 + b.2);
                n.1 += (a.2 - b.2) * (a.0 + b.0);
                n.2 += (a.0 - b.0) * (a.1 + b.1);
            }
        }
        let origin = outer_pts.first().copied().unwrap_or(Vec3::ZERO);
        Axis2Placement3D::from_vectors(origin, n.normalized(), None)
    });

    let desired_normal = if face_same_sense {
        frame.axis
    } else {
        frame.axis.scale(-1.0)
    };

    let to_2d = |p: Vec3| -> Vec2 {
        let d = p.sub(frame.origin);
        Vec2(d.dot(frame.ref_dir), d.dot(frame.y_dir))
    };
    let from_2d = |q: Vec2| -> Vec3 {
        frame
            .origin
            .add(frame.ref_dir.scale(q.0))
            .add(frame.y_dir.scale(q.1))
    };

    let mut poly2d: Vec<Vec2> = outer_pts.iter().copied().map(to_2d).collect();
    for hole in hole_loops {
        let hole2d: Vec<Vec2> = hole.iter().copied().map(to_2d).collect();
        poly2d = merge_hole_into_outer_2d(&poly2d, &hole2d);
    }

    let Ok(tris2d) = triangulate_polygon_2d(&poly2d) else {
        // Fallback fan if polygon had minor numerical collinearity
        let base = mesh_vertices.len();
        mesh_vertices.extend_from_slice(outer_pts);
        for i in 1..(outer_pts.len() - 1) {
            let (Some(&a), Some(&b), Some(&c)) =
                (outer_pts.first(), outer_pts.get(i), outer_pts.get(i + 1))
            else {
                continue;
            };
            let tri_n = b.sub(a).cross(c.sub(a));
            if tri_n.dot(desired_normal) >= 0.0 {
                mesh_triangles.push([base, base + i, base + i + 1]);
            } else {
                mesh_triangles.push([base, base + i + 1, base + i]);
            }
        }
        return;
    };

    let base = mesh_vertices.len();
    for &q in &poly2d {
        mesh_vertices.push(from_2d(q));
    }

    for [i0, i1, i2] in tris2d {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh_vertices.get(base + i0),
            mesh_vertices.get(base + i1),
            mesh_vertices.get(base + i2),
        ) else {
            continue;
        };
        let tri_n = b.sub(a).cross(c.sub(a));
        if tri_n.dot(desired_normal) >= 0.0 {
            mesh_triangles.push([base + i0, base + i1, base + i2]);
        } else {
            mesh_triangles.push([base + i0, base + i2, base + i1]);
        }
    }
}

/// Triangulate a `CYLINDRICAL_SURFACE` `ADVANCED_FACE` matching circular cap discretizations.
fn triangulate_cylindrical_step_face(
    bound_loops: &[Vec<Vec3>],
    placement: Axis2Placement3D,
    radius: f64,
    face_same_sense: bool,
    curve_segments: usize,
    mesh_vertices: &mut Vec<Vec3>,
    mesh_triangles: &mut Vec<[usize; 3]>,
) {
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    let mut angles: Vec<f64> = Vec::new();
    let mut distinct_rings = 0usize;

    for lp in bound_loops {
        if lp.is_empty() {
            continue;
        }
        let mut lp_z_min = f64::INFINITY;
        let mut lp_z_max = f64::NEG_INFINITY;
        for &p in lp {
            let rel = p.sub(placement.origin);
            let z = rel.dot(placement.axis);
            z_min = z_min.min(z);
            z_max = z_max.max(z);
            lp_z_min = lp_z_min.min(z);
            lp_z_max = lp_z_max.max(z);
            let ang = rel.dot(placement.y_dir).atan2(rel.dot(placement.ref_dir));
            angles.push(ang);
        }
        if (lp_z_max - lp_z_min).abs() < 1e-4 {
            distinct_rings += 1;
        }
    }

    if !z_min.is_finite() || !z_max.is_finite() || (z_max - z_min) <= 1e-9 {
        return;
    }

    let seg = curve_segments.max(8);
    // Find starting anchor angle so seam vertices align exactly with circular cap vertices
    let start_angle = angles.first().copied().unwrap_or(0.0);
    let is_full = distinct_rings >= 2 || bound_loops.iter().any(|lp| lp.len() >= seg);

    if is_full {
        let base = mesh_vertices.len();
        for i in 0..seg {
            let ang = start_angle + 2.0 * PI * (i as f64) / (seg as f64);
            let radial = placement
                .ref_dir
                .scale(radius * ang.cos())
                .add(placement.y_dir.scale(radius * ang.sin()));
            let p_bot = placement
                .origin
                .add(placement.axis.scale(z_min))
                .add(radial);
            let p_top = placement
                .origin
                .add(placement.axis.scale(z_max))
                .add(radial);
            mesh_vertices.push(p_bot);
            mesh_vertices.push(p_top);
        }
        for i in 0..seg {
            let next = (i + 1) % seg;
            let b0 = base + 2 * i;
            let t0 = b0 + 1;
            let b1 = base + 2 * next;
            let t1 = b1 + 1;
            if face_same_sense {
                mesh_triangles.push([b0, b1, t1]);
                mesh_triangles.push([b0, t1, t0]);
            } else {
                mesh_triangles.push([b0, t1, b1]);
                mesh_triangles.push([b0, t0, t1]);
            }
        }
    } else if angles.len() >= 2 {
        // Partial cylindrical sector
        let mut sorted: Vec<f64> = angles.iter().map(|a| a.rem_euclid(2.0 * PI)).collect();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let a0 = sorted.first().copied().unwrap_or(0.0);
        let a1 = sorted.last().copied().unwrap_or(PI);
        let sweep = (a1 - a0).max(1e-4);
        let steps = (((sweep / (2.0 * PI)) * (seg as f64)).round() as usize).max(4);
        let base = mesh_vertices.len();
        for i in 0..=steps {
            let ang = a0 + sweep * (i as f64) / (steps as f64);
            let radial = placement
                .ref_dir
                .scale(radius * ang.cos())
                .add(placement.y_dir.scale(radius * ang.sin()));
            mesh_vertices.push(
                placement
                    .origin
                    .add(placement.axis.scale(z_min))
                    .add(radial),
            );
            mesh_vertices.push(
                placement
                    .origin
                    .add(placement.axis.scale(z_max))
                    .add(radial),
            );
        }
        for i in 0..steps {
            let b0 = base + 2 * i;
            let t0 = b0 + 1;
            let b1 = base + 2 * (i + 1);
            let t1 = b1 + 1;
            if face_same_sense {
                mesh_triangles.push([b0, b1, t1]);
                mesh_triangles.push([b0, t1, t0]);
            } else {
                mesh_triangles.push([b0, t1, b1]);
                mesh_triangles.push([b0, t0, t1]);
            }
        }
    }
}

/// Triangulate a `CONICAL_SURFACE` `ADVANCED_FACE` (`r(z) = radius + z * tan(semi_angle)`).
#[allow(clippy::too_many_arguments)]
fn triangulate_conical_step_face(
    bound_loops: &[Vec<Vec3>],
    placement: Axis2Placement3D,
    radius: f64,
    semi_angle: f64,
    face_same_sense: bool,
    curve_segments: usize,
    mesh_vertices: &mut Vec<Vec3>,
    mesh_triangles: &mut Vec<[usize; 3]>,
) {
    let mut z_min = f64::INFINITY;
    let mut z_max = f64::NEG_INFINITY;
    let mut start_angle = 0.0f64;
    let mut found_angle = false;

    for lp in bound_loops {
        for &p in lp {
            let rel = p.sub(placement.origin);
            let z = rel.dot(placement.axis);
            z_min = z_min.min(z);
            z_max = z_max.max(z);
            if !found_angle {
                let rx = rel.dot(placement.ref_dir);
                let ry = rel.dot(placement.y_dir);
                if rx.hypot(ry) > 1e-6 {
                    start_angle = ry.atan2(rx);
                    found_angle = true;
                }
            }
        }
    }

    if !z_min.is_finite() || !z_max.is_finite() || (z_max - z_min) <= 1e-9 {
        return;
    }

    let tan_a = semi_angle.tan();
    let r_bot = (radius + z_min * tan_a).max(0.0);
    let r_top = (radius + z_max * tan_a).max(0.0);
    let seg = curve_segments.max(8);

    if r_top <= 1e-7 && r_bot > 1e-7 {
        let apex_idx = mesh_vertices.len();
        mesh_vertices.push(placement.origin.add(placement.axis.scale(z_max)));
        let base = mesh_vertices.len();
        for i in 0..seg {
            let ang = start_angle + 2.0 * PI * (i as f64) / (seg as f64);
            let radial = placement
                .ref_dir
                .scale(r_bot * ang.cos())
                .add(placement.y_dir.scale(r_bot * ang.sin()));
            mesh_vertices.push(
                placement
                    .origin
                    .add(placement.axis.scale(z_min))
                    .add(radial),
            );
        }
        for i in 0..seg {
            let b0 = base + i;
            let b1 = base + ((i + 1) % seg);
            if face_same_sense {
                mesh_triangles.push([b0, b1, apex_idx]);
            } else {
                mesh_triangles.push([b0, apex_idx, b1]);
            }
        }
    } else if r_bot <= 1e-7 && r_top > 1e-7 {
        let apex_idx = mesh_vertices.len();
        mesh_vertices.push(placement.origin.add(placement.axis.scale(z_min)));
        let base = mesh_vertices.len();
        for i in 0..seg {
            let ang = start_angle + 2.0 * PI * (i as f64) / (seg as f64);
            let radial = placement
                .ref_dir
                .scale(r_top * ang.cos())
                .add(placement.y_dir.scale(r_top * ang.sin()));
            mesh_vertices.push(
                placement
                    .origin
                    .add(placement.axis.scale(z_max))
                    .add(radial),
            );
        }
        for i in 0..seg {
            let t0 = base + i;
            let t1 = base + ((i + 1) % seg);
            if face_same_sense {
                mesh_triangles.push([apex_idx, t1, t0]);
            } else {
                mesh_triangles.push([apex_idx, t0, t1]);
            }
        }
    } else if r_bot > 1e-7 && r_top > 1e-7 {
        let base = mesh_vertices.len();
        for i in 0..seg {
            let ang = start_angle + 2.0 * PI * (i as f64) / (seg as f64);
            let dir_r = placement
                .ref_dir
                .scale(ang.cos())
                .add(placement.y_dir.scale(ang.sin()));
            mesh_vertices.push(
                placement
                    .origin
                    .add(placement.axis.scale(z_min))
                    .add(dir_r.scale(r_bot)),
            );
            mesh_vertices.push(
                placement
                    .origin
                    .add(placement.axis.scale(z_max))
                    .add(dir_r.scale(r_top)),
            );
        }
        for i in 0..seg {
            let next = (i + 1) % seg;
            let b0 = base + 2 * i;
            let t0 = b0 + 1;
            let b1 = base + 2 * next;
            let t1 = b1 + 1;
            if face_same_sense {
                mesh_triangles.push([b0, b1, t1]);
                mesh_triangles.push([b0, t1, t0]);
            } else {
                mesh_triangles.push([b0, t1, b1]);
                mesh_triangles.push([b0, t0, t1]);
            }
        }
    }
}

/// Triangulate a `SPHERICAL_SURFACE` `ADVANCED_FACE` (full sphere or latitude-bounded spherical zone).
fn triangulate_spherical_step_face(
    bound_loops: &[Vec<Vec3>],
    placement: Axis2Placement3D,
    radius: f64,
    face_same_sense: bool,
    curve_segments: usize,
    mesh_vertices: &mut Vec<Vec3>,
    mesh_triangles: &mut Vec<[usize; 3]>,
) {
    let u_seg = curve_segments.max(16);
    let v_seg = (u_seg / 2).max(8);

    // Check if bounded by a non-polar latitude circle (e.g. hemisphere dome)
    let mut phi_min = -PI * 0.5;
    let mut phi_max = PI * 0.5;
    let mut start_angle = 0.0f64;

    let mut ring_phis = Vec::new();
    for lp in bound_loops {
        if lp.len() >= 4 {
            let mut p_min = f64::INFINITY;
            let mut p_max = f64::NEG_INFINITY;
            for &pt in lp {
                let rel = pt.sub(placement.origin);
                let z = (rel.dot(placement.axis) / radius).clamp(-1.0, 1.0);
                let phi = z.asin();
                p_min = p_min.min(phi);
                p_max = p_max.max(phi);
            }
            if (p_max - p_min).abs() < 1e-3 && p_min.abs() < PI * 0.5 - 1e-3 {
                ring_phis.push(0.5 * (p_min + p_max));
                if let Some(&first) = lp.first() {
                    let rel = first.sub(placement.origin);
                    start_angle = rel.dot(placement.y_dir).atan2(rel.dot(placement.ref_dir));
                }
            }
        }
    }
    if ring_phis.len() == 2 {
        ring_phis.sort_by(|a, b| a.total_cmp(b));
        if let (Some(&lo), Some(&hi)) = (ring_phis.first(), ring_phis.get(1)) {
            if hi - lo > 1e-4 {
                phi_min = lo;
                phi_max = hi;
            }
        }
    }

    let has_south_pole = (phi_min + PI * 0.5).abs() < 1e-5;
    let has_north_pole = (phi_max - PI * 0.5).abs() < 1e-5;

    let mut ring_starts: Vec<usize> = Vec::new();
    let south_pole_idx = if has_south_pole {
        let idx = mesh_vertices.len();
        mesh_vertices.push(placement.origin.add(placement.axis.scale(-radius)));
        Some(idx)
    } else {
        None
    };
    let north_pole_idx = if has_north_pole {
        let idx = mesh_vertices.len();
        mesh_vertices.push(placement.origin.add(placement.axis.scale(radius)));
        Some(idx)
    } else {
        None
    };

    let iv_start = if has_south_pole { 1 } else { 0 };
    let iv_end = if has_north_pole { v_seg - 1 } else { v_seg };
    for iv in iv_start..=iv_end {
        let phi = phi_min + (phi_max - phi_min) * (iv as f64) / (v_seg as f64);
        let z = radius * phi.sin();
        let ring_r = radius * phi.cos();
        let r_start = mesh_vertices.len();
        for iu in 0..u_seg {
            let theta = start_angle + 2.0 * PI * (iu as f64) / (u_seg as f64);
            let p = placement
                .origin
                .add(placement.ref_dir.scale(ring_r * theta.cos()))
                .add(placement.y_dir.scale(ring_r * theta.sin()))
                .add(placement.axis.scale(z));
            mesh_vertices.push(p);
        }
        ring_starts.push(r_start);
    }

    let emit_tri = |tris: &mut Vec<[usize; 3]>, a: usize, b: usize, c: usize| {
        if face_same_sense {
            tris.push([a, b, c]);
        } else {
            tris.push([a, c, b]);
        }
    };

    if let (Some(sp), Some(&first_ring)) = (south_pole_idx, ring_starts.first()) {
        for iu in 0..u_seg {
            let a = first_ring + iu;
            let b = first_ring + ((iu + 1) % u_seg);
            emit_tri(mesh_triangles, sp, b, a);
        }
    }
    for r in 0..ring_starts.len().saturating_sub(1) {
        if let (Some(&r0), Some(&r1)) = (ring_starts.get(r), ring_starts.get(r + 1)) {
            for iu in 0..u_seg {
                let next = (iu + 1) % u_seg;
                emit_tri(mesh_triangles, r0 + iu, r0 + next, r1 + next);
                emit_tri(mesh_triangles, r0 + iu, r1 + next, r1 + iu);
            }
        }
    }
    if let (Some(np), Some(&last_ring)) = (north_pole_idx, ring_starts.last()) {
        for iu in 0..u_seg {
            let a = last_ring + iu;
            let b = last_ring + ((iu + 1) % u_seg);
            emit_tri(mesh_triangles, np, a, b);
        }
    }
}

/// Triangulate a `TOROIDAL_SURFACE` `ADVANCED_FACE` (`major_radius`, `minor_radius`).
fn triangulate_toroidal_step_face(
    placement: Axis2Placement3D,
    major_radius: f64,
    minor_radius: f64,
    face_same_sense: bool,
    curve_segments: usize,
    mesh_vertices: &mut Vec<Vec3>,
    mesh_triangles: &mut Vec<[usize; 3]>,
) {
    let u_seg = curve_segments.max(16);
    let v_seg = (u_seg / 2).max(12);
    let base = mesh_vertices.len();

    for iu in 0..u_seg {
        let u = 2.0 * PI * (iu as f64) / (u_seg as f64);
        let radial = placement
            .ref_dir
            .scale(u.cos())
            .add(placement.y_dir.scale(u.sin()));
        for iv in 0..v_seg {
            let v = 2.0 * PI * (iv as f64) / (v_seg as f64);
            let r = major_radius + minor_radius * v.cos();
            let z = minor_radius * v.sin();
            let p = placement
                .origin
                .add(radial.scale(r))
                .add(placement.axis.scale(z));
            mesh_vertices.push(p);
        }
    }

    let vidx = |iu: usize, iv: usize| -> usize { base + (iu % u_seg) * v_seg + (iv % v_seg) };
    for iu in 0..u_seg {
        for iv in 0..v_seg {
            let a = vidx(iu, iv);
            let b = vidx(iu + 1, iv);
            let c = vidx(iu + 1, iv + 1);
            let d = vidx(iu, iv + 1);
            if face_same_sense {
                mesh_triangles.push([a, b, c]);
                mesh_triangles.push([a, c, d]);
            } else {
                mesh_triangles.push([a, c, b]);
                mesh_triangles.push([a, d, c]);
            }
        }
    }
}

/// Tessellate a `B_SPLINE_SURFACE_WITH_KNOTS` `ADVANCED_FACE` using the exact NURBS evaluator.
fn triangulate_bspline_step_face(
    surf: &NurbsSurface,
    face_same_sense: bool,
    curve_segments: usize,
    mesh_vertices: &mut Vec<Vec3>,
    mesh_triangles: &mut Vec<[usize; 3]>,
) {
    let segs = (curve_segments / 2).clamp(6, 32);
    let Ok(tess) = surf.tessellate(segs, segs) else {
        return;
    };
    let base = mesh_vertices.len();
    mesh_vertices.extend_from_slice(&tess.vertices);
    for [a, b, c] in tess.triangles {
        if face_same_sense {
            mesh_triangles.push([base + a, base + b, base + c]);
        } else {
            mesh_triangles.push([base + a, base + c, base + b]);
        }
    }
}

fn import_step_internal(
    text: &str,
    reconstruct_mesh: bool,
    options: StepImportOptions,
) -> CadResult<(Option<TriangleMesh>, StepValidationReport)> {
    let ParsedStepDocument {
        schema,
        product_name,
        entities,
        duplicate_ids,
        mut errors,
    } = parse_step_document(text, options)?;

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

    // 1. Parse CARTESIAN_POINT & DIRECTION
    let mut cp_coords: BTreeMap<usize, Vec3> = BTreeMap::new();
    let mut directions: BTreeMap<usize, Vec3> = BTreeMap::new();
    for ent in entities.values() {
        if ent.entity_type == "CARTESIAN_POINT" {
            if let Some(p) = parse_vec3_arg(&ent.args) {
                cp_coords.insert(ent.id, p);
            } else {
                errors.push(format!(
                    "failed to parse CARTESIAN_POINT coordinates in #{}",
                    ent.id
                ));
            }
        } else if ent.entity_type == "DIRECTION" {
            if let Some(d) = parse_vec3_arg(&ent.args) {
                directions.insert(ent.id, d.normalized().unwrap_or(Vec3(0.0, 0.0, 1.0)));
            } else {
                errors.push(format!(
                    "failed to parse DIRECTION components in #{}",
                    ent.id
                ));
            }
        }
    }

    // 2. Parse AXIS2_PLACEMENT_3D & VECTOR
    let mut placements: BTreeMap<usize, Axis2Placement3D> = BTreeMap::new();
    let mut vectors: BTreeMap<usize, Vec3> = BTreeMap::new();
    for ent in entities.values() {
        if ent.entity_type == "AXIS2_PLACEMENT_3D" {
            let args = split_top_level_args(&ent.args);
            let origin = args
                .get(1)
                .and_then(|t| parse_ref_token(t))
                .and_then(|id| cp_coords.get(&id).copied());
            let axis = args
                .get(2)
                .and_then(|t| parse_ref_token(t))
                .and_then(|id| directions.get(&id).copied());
            let ref_dir = args
                .get(3)
                .and_then(|t| parse_ref_token(t))
                .and_then(|id| directions.get(&id).copied());
            if let Some(orig) = origin {
                placements.insert(ent.id, Axis2Placement3D::from_vectors(orig, axis, ref_dir));
            } else {
                errors.push(format!(
                    "AXIS2_PLACEMENT_3D #{} missing valid CARTESIAN_POINT origin",
                    ent.id
                ));
            }
        } else if ent.entity_type == "VECTOR" {
            let args = split_top_level_args(&ent.args);
            let dir = args
                .get(1)
                .and_then(|t| parse_ref_token(t))
                .and_then(|id| directions.get(&id).copied())
                .unwrap_or(Vec3(1.0, 0.0, 0.0));
            let mag = args.get(2).and_then(|s| parse_step_f64(s)).unwrap_or(1.0);
            vectors.insert(ent.id, dir.scale(mag));
        }
    }

    // 3. Parse Curves: LINE, CIRCLE, B_SPLINE_CURVE_WITH_KNOTS
    let mut curves: BTreeMap<usize, StepCurve> = BTreeMap::new();
    for ent in entities.values() {
        match ent.entity_type.as_str() {
            "LINE" => {
                let args = split_top_level_args(&ent.args);
                let pt = args
                    .get(1)
                    .and_then(|t| parse_ref_token(t))
                    .and_then(|id| cp_coords.get(&id).copied());
                let vec = args
                    .get(2)
                    .and_then(|t| parse_ref_token(t))
                    .and_then(|id| vectors.get(&id).copied());
                if let (Some(point), Some(dir)) = (pt, vec) {
                    curves.insert(ent.id, StepCurve::Line { point, dir });
                }
            }
            "CIRCLE" => {
                let args = split_top_level_args(&ent.args);
                let pl = args
                    .get(1)
                    .and_then(|t| parse_ref_token(t))
                    .and_then(|id| placements.get(&id).copied());
                let rad = args
                    .get(2)
                    .and_then(|s| parse_step_f64(s))
                    .filter(|r| *r > 0.0);
                if let (Some(placement), Some(radius)) = (pl, rad) {
                    curves.insert(ent.id, StepCurve::Circle { placement, radius });
                } else {
                    errors.push(format!(
                        "CIRCLE #{} has invalid placement or radius",
                        ent.id
                    ));
                }
            }
            "B_SPLINE_CURVE_WITH_KNOTS" => {
                if let Some(nurbs) = parse_bspline_curve(&ent.args, &cp_coords) {
                    curves.insert(ent.id, StepCurve::BSpline(nurbs));
                } else {
                    errors.push(format!(
                        "B_SPLINE_CURVE_WITH_KNOTS #{} failed validation",
                        ent.id
                    ));
                }
            }
            _ => {}
        }
    }

    // 4. Parse Surfaces: PLANE, CYLINDRICAL_SURFACE, CONICAL_SURFACE, SPHERICAL_SURFACE,
    //    TOROIDAL_SURFACE, B_SPLINE_SURFACE_WITH_KNOTS
    let mut surfaces: BTreeMap<usize, StepSurface> = BTreeMap::new();
    let mut surface_types: BTreeMap<String, usize> = BTreeMap::new();
    for ent in entities.values() {
        match ent.entity_type.as_str() {
            "PLANE" => {
                let args = split_top_level_args(&ent.args);
                if let Some(pl) = args
                    .get(1)
                    .and_then(|t| parse_ref_token(t))
                    .and_then(|id| placements.get(&id).copied())
                {
                    surfaces.insert(ent.id, StepSurface::Plane(pl));
                    *surface_types.entry("PLANE".to_string()).or_insert(0) += 1;
                } else {
                    errors.push(format!(
                        "PLANE #{} missing valid AXIS2_PLACEMENT_3D",
                        ent.id
                    ));
                }
            }
            "CYLINDRICAL_SURFACE" => {
                let args = split_top_level_args(&ent.args);
                let pl = args
                    .get(1)
                    .and_then(|t| parse_ref_token(t))
                    .and_then(|id| placements.get(&id).copied());
                let rad = args
                    .get(2)
                    .and_then(|s| parse_step_f64(s))
                    .filter(|r| *r > 0.0);
                if let (Some(placement), Some(radius)) = (pl, rad) {
                    surfaces.insert(ent.id, StepSurface::Cylindrical { placement, radius });
                    *surface_types
                        .entry("CYLINDRICAL_SURFACE".to_string())
                        .or_insert(0) += 1;
                } else {
                    errors.push(format!(
                        "CYLINDRICAL_SURFACE #{} has invalid placement or radius",
                        ent.id
                    ));
                }
            }
            "CONICAL_SURFACE" => {
                let args = split_top_level_args(&ent.args);
                let pl = args
                    .get(1)
                    .and_then(|t| parse_ref_token(t))
                    .and_then(|id| placements.get(&id).copied());
                let rad = args
                    .get(2)
                    .and_then(|s| parse_step_f64(s))
                    .filter(|r| *r >= 0.0);
                let semi_angle = args
                    .get(3)
                    .and_then(|s| parse_step_f64(s))
                    .filter(|a| a.abs() < PI * 0.5 - 1e-4);
                if let (Some(placement), Some(radius), Some(semi_angle)) = (pl, rad, semi_angle) {
                    surfaces.insert(
                        ent.id,
                        StepSurface::Conical {
                            placement,
                            radius,
                            semi_angle,
                        },
                    );
                    *surface_types
                        .entry("CONICAL_SURFACE".to_string())
                        .or_insert(0) += 1;
                } else {
                    errors.push(format!(
                        "CONICAL_SURFACE #{} has invalid placement, radius, or semi_angle",
                        ent.id
                    ));
                }
            }
            "SPHERICAL_SURFACE" => {
                let args = split_top_level_args(&ent.args);
                let pl = args
                    .get(1)
                    .and_then(|t| parse_ref_token(t))
                    .and_then(|id| placements.get(&id).copied());
                let rad = args
                    .get(2)
                    .and_then(|s| parse_step_f64(s))
                    .filter(|r| *r > 0.0);
                if let (Some(placement), Some(radius)) = (pl, rad) {
                    surfaces.insert(ent.id, StepSurface::Spherical { placement, radius });
                    *surface_types
                        .entry("SPHERICAL_SURFACE".to_string())
                        .or_insert(0) += 1;
                } else {
                    errors.push(format!(
                        "SPHERICAL_SURFACE #{} has invalid placement or radius",
                        ent.id
                    ));
                }
            }
            "TOROIDAL_SURFACE" => {
                let args = split_top_level_args(&ent.args);
                let pl = args
                    .get(1)
                    .and_then(|t| parse_ref_token(t))
                    .and_then(|id| placements.get(&id).copied());
                let maj = args
                    .get(2)
                    .and_then(|s| parse_step_f64(s))
                    .filter(|r| *r > 0.0);
                let min = args
                    .get(3)
                    .and_then(|s| parse_step_f64(s))
                    .filter(|r| *r > 0.0);
                if let (Some(placement), Some(major_radius), Some(minor_radius)) = (pl, maj, min) {
                    surfaces.insert(
                        ent.id,
                        StepSurface::Toroidal {
                            placement,
                            major_radius,
                            minor_radius,
                        },
                    );
                    *surface_types
                        .entry("TOROIDAL_SURFACE".to_string())
                        .or_insert(0) += 1;
                } else {
                    errors.push(format!(
                        "TOROIDAL_SURFACE #{} has invalid placement or radii",
                        ent.id
                    ));
                }
            }
            "B_SPLINE_SURFACE_WITH_KNOTS" => {
                if let Some(nurbs) = parse_bspline_surface(&ent.args, &cp_coords) {
                    surfaces.insert(ent.id, StepSurface::BSpline(nurbs));
                    *surface_types
                        .entry("B_SPLINE_SURFACE_WITH_KNOTS".to_string())
                        .or_insert(0) += 1;
                } else {
                    errors.push(format!(
                        "B_SPLINE_SURFACE_WITH_KNOTS #{} failed validation",
                        ent.id
                    ));
                }
            }
            _ => {}
        }
    }

    // 5. Parse VERTEX_POINT -> Vec3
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

    // 6. Parse EDGE_CURVE
    let mut edge_curves: BTreeMap<usize, StepEdgeCurve> = BTreeMap::new();
    for ent in entities.values() {
        if ent.entity_type == "EDGE_CURVE" {
            let args = split_top_level_args(&ent.args);
            let v1 = args.get(1).and_then(|t| parse_ref_token(t));
            let v2 = args.get(2).and_then(|t| parse_ref_token(t));
            let curve_id = args.get(3).and_then(|t| parse_ref_token(t));
            let same_sense = args.get(4).map(|s| s.trim() != ".F.").unwrap_or(true);
            match (v1, v2) {
                (Some(a), Some(b)) if vp_coords.contains_key(&a) && vp_coords.contains_key(&b) => {
                    edge_curves.insert(
                        ent.id,
                        StepEdgeCurve {
                            start_vp: a,
                            end_vp: b,
                            curve_id,
                            same_sense,
                        },
                    );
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

    // 7. Parse ORIENTED_EDGE -> (edge_curve_id, same_sense)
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

    // 8. Parse EDGE_LOOP & VERTEX_LOOP -> Vec<oriented_edge_id>
    let mut edge_loops: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let mut vertex_loops: BTreeSet<usize> = BTreeSet::new();
    for ent in entities.values() {
        if ent.entity_type == "EDGE_LOOP" {
            let args = split_top_level_args(&ent.args);
            let oe_refs = args
                .get(1)
                .map(|s| extract_entity_refs(s))
                .unwrap_or_default();
            let has_curved = oe_refs.iter().any(|oe_id| {
                oriented_edges
                    .get(oe_id)
                    .and_then(|(ec_id, _)| edge_curves.get(ec_id))
                    .and_then(|ec| ec.curve_id)
                    .and_then(|cid| curves.get(&cid))
                    .map(|c| matches!(c, StepCurve::Circle { .. } | StepCurve::BSpline(_)))
                    .unwrap_or(false)
            });
            if !oe_refs.is_empty() && !has_curved && oe_refs.len() < 3 {
                errors.push(format!(
                    "EDGE_LOOP #{} has insufficient oriented edges ({})",
                    ent.id,
                    oe_refs.len()
                ));
            }
            edge_loops.insert(ent.id, oe_refs);
        } else if ent.entity_type == "VERTEX_LOOP" {
            vertex_loops.insert(ent.id);
        }
    }

    // 9. Parse FACE_OUTER_BOUND / FACE_BOUND -> (loop_id, same_sense, is_outer)
    let mut face_bounds: BTreeMap<usize, (usize, bool, bool)> = BTreeMap::new();
    for ent in entities.values() {
        if ent.entity_type == "FACE_OUTER_BOUND" || ent.entity_type == "FACE_BOUND" {
            let is_outer = ent.entity_type == "FACE_OUTER_BOUND";
            let args = split_top_level_args(&ent.args);
            let loop_id = args.get(1).and_then(|t| parse_ref_token(t));
            let sense = args.get(2).map(|s| s.trim() != ".F.").unwrap_or(true);
            if let Some(lid) = loop_id {
                face_bounds.insert(ent.id, (lid, sense, is_outer));
            } else {
                errors.push(format!("{} #{} missing loop ref", ent.entity_type, ent.id));
            }
        }
    }

    // 9b. Parse Assembly Occurrence Transforms:
    //     ITEM_DEFINED_TRANSFORMATION, REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION,
    //     ADVANCED_BREP_SHAPE_REPRESENTATION / SHAPE_REPRESENTATION -> shells
    let mut idt_transforms: BTreeMap<usize, (Axis2Placement3D, Axis2Placement3D)> = BTreeMap::new();
    for ent in entities.values() {
        if ent.entity_type == "ITEM_DEFINED_TRANSFORMATION" {
            let args = split_top_level_args(&ent.args);
            let src = args
                .get(2)
                .and_then(|t| parse_ref_token(t))
                .and_then(|id| placements.get(&id).copied());
            let dst = args
                .get(3)
                .and_then(|t| parse_ref_token(t))
                .and_then(|id| placements.get(&id).copied());
            if let (Some(from_pl), Some(to_pl)) = (src, dst) {
                idt_transforms.insert(ent.id, (from_pl, to_pl));
            }
        }
    }

    // Map MANIFOLD_SOLID_BREP -> CLOSED_SHELL and SHAPE_REPRESENTATION -> shell IDs
    let mut solid_to_shell: BTreeMap<usize, usize> = BTreeMap::new();
    let mut rep_to_shells: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for ent in entities.values() {
        if ent.entity_type == "MANIFOLD_SOLID_BREP" || ent.entity_type == "BREP_WITH_VOIDS" {
            let args = split_top_level_args(&ent.args);
            if let Some(sid) = args.get(1).and_then(|t| parse_ref_token(t)) {
                solid_to_shell.insert(ent.id, sid);
            }
        }
    }
    for ent in entities.values() {
        if ent.entity_type == "ADVANCED_BREP_SHAPE_REPRESENTATION"
            || ent.entity_type == "SHAPE_REPRESENTATION"
            || ent.entity_type == "MANIFOLD_SURFACE_SHAPE_REPRESENTATION"
        {
            let args = split_top_level_args(&ent.args);
            let item_refs = args
                .get(1)
                .map(|s| extract_entity_refs(s))
                .unwrap_or_default();
            let mut shs = Vec::new();
            for item_id in item_refs {
                if let Some(&sid) = solid_to_shell.get(&item_id) {
                    shs.push(sid);
                } else if let Some(item_ent) = entities.get(&item_id) {
                    if item_ent.entity_type == "SHELL_BASED_SURFACE_MODEL" {
                        let sargs = split_top_level_args(&item_ent.args);
                        if let Some(slist) = sargs.get(1) {
                            shs.extend(extract_entity_refs(slist));
                        }
                    } else if item_ent.entity_type == "CLOSED_SHELL"
                        || item_ent.entity_type == "OPEN_SHELL"
                    {
                        shs.push(item_id);
                    }
                }
            }
            if !shs.is_empty() {
                rep_to_shells.insert(ent.id, shs);
            }
        }
    }

    // Collect shell placement instances from REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION
    let mut shell_transforms: BTreeMap<usize, Vec<(Axis2Placement3D, Axis2Placement3D)>> =
        BTreeMap::new();
    for ent in entities.values() {
        let is_rrwt = ent.entity_type == "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION"
            || (ent.entity_type == "COMPLEX_ENTITY"
                && ent
                    .args
                    .to_ascii_uppercase()
                    .contains("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION"));
        if !is_rrwt {
            continue;
        }
        let all_refs = extract_entity_refs(&ent.args);
        let transform = all_refs
            .iter()
            .find_map(|rid| idt_transforms.get(rid).copied());
        let Some(xform) = transform else {
            continue;
        };
        for rid in &all_refs {
            if let Some(shells_for_rep) = rep_to_shells.get(rid) {
                for &sid in shells_for_rep {
                    shell_transforms.entry(sid).or_default().push(xform);
                }
            }
        }
    }

    // 10. Validate MANIFOLD_SOLID_BREP -> CLOSED_SHELL (or OPEN_SHELL for NURBS surface models)
    let closed_shells: Vec<&ParsedStepEntity> = entities
        .values()
        .filter(|e| e.entity_type == "CLOSED_SHELL")
        .collect();
    let open_shells: Vec<&ParsedStepEntity> = entities
        .values()
        .filter(|e| e.entity_type == "OPEN_SHELL")
        .collect();
    let manifold_solids: Vec<&ParsedStepEntity> = entities
        .values()
        .filter(|e| e.entity_type == "MANIFOLD_SOLID_BREP" || e.entity_type == "BREP_WITH_VOIDS")
        .collect();

    let has_closed_shell = !closed_shells.is_empty();
    let has_open_shell = !open_shells.is_empty();
    let has_manifold_solid_brep = !manifold_solids.is_empty();

    if !has_closed_shell && !has_open_shell {
        errors.push("missing CLOSED_SHELL entity".to_string());
    }
    if !has_manifold_solid_brep && !has_open_shell {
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

    let all_shells: Vec<&ParsedStepEntity> = closed_shells
        .iter()
        .chain(open_shells.iter())
        .copied()
        .collect();

    // Reconstruct mesh faces from CLOSED_SHELL / OPEN_SHELL -> ADVANCED_FACE
    // applying assembly occurrence transforms if referenced via ITEM_DEFINED_TRANSFORMATION.
    let mut mesh_vertices: Vec<Vec3> = Vec::new();
    let mut mesh_triangles: Vec<[usize; 3]> = Vec::new();

    for shell in &all_shells {
        let args = split_top_level_args(&shell.args);
        let face_refs = args
            .get(1)
            .map(|s| extract_entity_refs(s))
            .unwrap_or_default();
        if face_refs.is_empty() {
            errors.push(format!(
                "{} #{} contains zero faces",
                shell.entity_type, shell.id
            ));
            continue;
        }

        let mut shell_verts: Vec<Vec3> = Vec::new();
        let mut shell_tris: Vec<[usize; 3]> = Vec::new();

        for af_id in face_refs {
            let Some(af_ent) = entities.get(&af_id) else {
                continue;
            };
            if af_ent.entity_type != "ADVANCED_FACE" {
                errors.push(format!(
                    "{} #{} references non-ADVANCED_FACE #{}",
                    shell.entity_type, shell.id, af_id
                ));
                continue;
            }
            let af_args = split_top_level_args(&af_ent.args);
            let bound_refs = af_args
                .get(1)
                .map(|s| extract_entity_refs(s))
                .unwrap_or_default();
            let surf_ref = af_args.get(2).and_then(|t| parse_ref_token(t));
            let face_same_sense = af_args.get(3).map(|s| s.trim() != ".F.").unwrap_or(true);
            let surf = surf_ref.and_then(|sid| surfaces.get(&sid));

            let allows_empty_bounds = matches!(
                surf,
                Some(
                    StepSurface::Spherical { .. }
                        | StepSurface::Toroidal { .. }
                        | StepSurface::BSpline(_)
                )
            );
            if bound_refs.is_empty() && !allows_empty_bounds {
                errors.push(format!("ADVANCED_FACE #{af_id} has no face bounds"));
                continue;
            }

            let mut outer_loop_pts: Option<(Vec<Vec3>, bool)> = None;
            let mut inner_loops_pts: Vec<Vec<Vec3>> = Vec::new();
            let mut all_bound_loops: Vec<Vec<Vec3>> = Vec::new();

            for &bid in &bound_refs {
                let Some(&(loop_id, bound_sense, is_outer)) = face_bounds.get(&bid) else {
                    errors.push(format!(
                        "ADVANCED_FACE #{af_id} references unknown bound #{bid}"
                    ));
                    continue;
                };
                if vertex_loops.contains(&loop_id) {
                    continue;
                }
                let Some(oe_list) = edge_loops.get(&loop_id) else {
                    errors.push(format!(
                        "FACE_BOUND #{bid} references unknown EDGE_LOOP #{loop_id}"
                    ));
                    continue;
                };
                if oe_list.is_empty() {
                    if !allows_empty_bounds {
                        errors.push(format!(
                            "EDGE_LOOP #{loop_id} has insufficient oriented edges (0)"
                        ));
                    }
                    continue;
                }

                let mut prev_end: Option<usize> = None;
                let mut first_vp: Option<usize> = None;
                let mut loop_valid = true;
                let mut poly_pts: Vec<Vec3> = Vec::new();

                for &oe_id in oe_list {
                    let Some(&(ec_id, oe_sense)) = oriented_edges.get(&oe_id) else {
                        loop_valid = false;
                        break;
                    };
                    let Some(&ec) = edge_curves.get(&ec_id) else {
                        loop_valid = false;
                        break;
                    };
                    let (s, e) = if oe_sense {
                        (ec.start_vp, ec.end_vp)
                    } else {
                        (ec.end_vp, ec.start_vp)
                    };
                    if first_vp.is_none() {
                        first_vp = Some(s);
                    }
                    if let Some(pe) = prev_end {
                        if pe != s {
                            errors.push(format!(
                                "discontinuous EDGE_LOOP #{loop_id} in ADVANCED_FACE #{af_id}"
                            ));
                            loop_valid = false;
                            break;
                        }
                    }
                    prev_end = Some(e);

                    if reconstruct_mesh {
                        if let Some(edge_pts) = sample_step_edge(
                            ec,
                            oe_sense,
                            &vp_coords,
                            &curves,
                            options.curve_segments,
                        ) {
                            for p in edge_pts.iter().take(edge_pts.len().saturating_sub(1)) {
                                poly_pts.push(*p);
                            }
                        }
                    }
                }

                if loop_valid {
                    if let (Some(fvp), Some(last_end)) = (first_vp, prev_end) {
                        if fvp != last_end {
                            errors.push(format!(
                                "unclosed EDGE_LOOP #{loop_id} in ADVANCED_FACE #{af_id}"
                            ));
                            loop_valid = false;
                        }
                    }
                }

                if loop_valid && reconstruct_mesh && poly_pts.len() >= 3 {
                    all_bound_loops.push(poly_pts.clone());
                    if is_outer || outer_loop_pts.is_none() {
                        if let Some((prev_outer, _)) = outer_loop_pts.take() {
                            inner_loops_pts.push(prev_outer);
                        }
                        outer_loop_pts = Some((poly_pts, bound_sense));
                    } else {
                        inner_loops_pts.push(poly_pts);
                    }
                }
            }

            if reconstruct_mesh {
                match surf {
                    Some(StepSurface::Cylindrical { placement, radius })
                        if !all_bound_loops.is_empty() =>
                    {
                        triangulate_cylindrical_step_face(
                            &all_bound_loops,
                            *placement,
                            *radius,
                            face_same_sense,
                            options.curve_segments,
                            &mut shell_verts,
                            &mut shell_tris,
                        );
                    }
                    Some(StepSurface::Conical {
                        placement,
                        radius,
                        semi_angle,
                    }) if !all_bound_loops.is_empty() => {
                        triangulate_conical_step_face(
                            &all_bound_loops,
                            *placement,
                            *radius,
                            *semi_angle,
                            face_same_sense,
                            options.curve_segments,
                            &mut shell_verts,
                            &mut shell_tris,
                        );
                    }
                    Some(StepSurface::Spherical { placement, radius }) => {
                        triangulate_spherical_step_face(
                            &all_bound_loops,
                            *placement,
                            *radius,
                            face_same_sense,
                            options.curve_segments,
                            &mut shell_verts,
                            &mut shell_tris,
                        );
                    }
                    Some(StepSurface::Toroidal {
                        placement,
                        major_radius,
                        minor_radius,
                    }) => {
                        triangulate_toroidal_step_face(
                            *placement,
                            *major_radius,
                            *minor_radius,
                            face_same_sense,
                            options.curve_segments,
                            &mut shell_verts,
                            &mut shell_tris,
                        );
                    }
                    Some(StepSurface::BSpline(nurbs)) => {
                        triangulate_bspline_step_face(
                            nurbs,
                            face_same_sense,
                            options.curve_segments,
                            &mut shell_verts,
                            &mut shell_tris,
                        );
                    }
                    Some(StepSurface::Plane(pl)) => {
                        if let Some((outer, b_sense)) = outer_loop_pts {
                            triangulate_planar_step_face(
                                &outer,
                                &inner_loops_pts,
                                Some(*pl),
                                face_same_sense,
                                b_sense,
                                &mut shell_verts,
                                &mut shell_tris,
                            );
                        }
                    }
                    _ => {
                        if let Some((outer, b_sense)) = outer_loop_pts {
                            triangulate_planar_step_face(
                                &outer,
                                &inner_loops_pts,
                                None,
                                face_same_sense,
                                b_sense,
                                &mut shell_verts,
                                &mut shell_tris,
                            );
                        }
                    }
                }
            }
        }

        if reconstruct_mesh && !shell_tris.is_empty() {
            if let Some(xforms) = shell_transforms.get(&shell.id) {
                for &(from_pl, to_pl) in xforms {
                    let base = mesh_vertices.len();
                    for &v in &shell_verts {
                        mesh_vertices.push(from_pl.transform_to(to_pl, v));
                    }
                    for &[a, b, c] in &shell_tris {
                        mesh_triangles.push([base + a, base + b, base + c]);
                    }
                }
            } else {
                let base = mesh_vertices.len();
                mesh_vertices.extend_from_slice(&shell_verts);
                for &[a, b, c] in &shell_tris {
                    mesh_triangles.push([base + a, base + b, base + c]);
                }
            }
        }
    }

    let advanced_face_count = entity_counts.get("ADVANCED_FACE").copied().unwrap_or(0);
    let product_count = entity_counts.get("PRODUCT").copied().unwrap_or(0);
    let assembly_occurrence_count = entity_counts
        .get("NEXT_ASSEMBLY_USAGE_OCCURRENCE")
        .copied()
        .unwrap_or(0);
    let shell_count = all_shells.len();
    let valid = errors.is_empty()
        && duplicate_ids.is_empty()
        && dangling_refs.is_empty()
        && ((has_closed_shell && has_manifold_solid_brep) || has_open_shell)
        && advanced_face_count > 0;

    let mesh_opt = if reconstruct_mesh && valid && !mesh_triangles.is_empty() {
        Some(weld_vertices(
            &TriangleMesh {
                vertices: mesh_vertices,
                triangles: mesh_triangles,
            },
            1e-5,
        ))
    } else {
        None
    };

    // Compute bounding box from reconstructed mesh (captures analytical arcs/cylinders) or VERTEX_POINTs
    let (bbox_min, bbox_max) = if let Some(ref m) = mesh_opt {
        let met = analyze_mesh(m);
        (met.bbox_min, met.bbox_max)
    } else if !vp_coords.is_empty() {
        let mut bmin = [f64::INFINITY; 3];
        let mut bmax = [f64::NEG_INFINITY; 3];
        for p in vp_coords.values() {
            bmin[0] = bmin[0].min(p.0);
            bmin[1] = bmin[1].min(p.1);
            bmin[2] = bmin[2].min(p.2);
            bmax[0] = bmax[0].max(p.0);
            bmax[1] = bmax[1].max(p.1);
            bmax[2] = bmax[2].max(p.2);
        }
        (bmin, bmax)
    } else {
        ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
    };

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
        shell_count,
        product_count,
        assembly_occurrence_count,
        surface_types,
        vertex_count: vp_coords.len(),
        edge_curve_count: edge_curves.len(),
        oriented_edge_count: oriented_edges.len(),
        advanced_face_count,
        bbox_min,
        bbox_max,
        errors,
    };

    Ok((mesh_opt, report))
}

/// Analytical STEP AP242 B-Rep round-trip volume/surface conservation report.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct StepAnalyticalRoundTripReport {
    pub schema: String,
    pub valid: bool,
    pub surface_types: BTreeMap<String, usize>,
    pub expected_volume: f64,
    pub imported_volume: f64,
    pub volume_rel_err: f64,
    pub expected_area: f64,
    pub imported_area: f64,
    pub area_rel_err: f64,
    pub imported_watertight: bool,
    pub imported_euler: i64,
    pub conserved: bool,
}

fn step_ap242_header(product_name: &str, desc: &str) -> String {
    let prod = sanitize_step_string(product_name, "FREECAD_RS_ANALYTICAL");
    let schema_id = StepSchema::Ap242.schema_identifier();
    format!(
        "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('freecad-rs STEP {schema_id} {desc}'),'2;1');\nFILE_NAME('{prod}.step','2026-01-01T00:00:00',('freecad-rs'),('freecad-rs'),'freecad-rs 0.3.0','freecad-rs','');\nFILE_SCHEMA(('{schema_id}'));\nENDSEC;\nDATA;\n"
    )
}

/// Export an analytical cylinder (`CYLINDRICAL_SURFACE` + top/bottom `PLANE`s with `CIRCLE` loops)
/// as a valid ISO-10303-21 STEP AP242 solid (`MANIFOLD_SOLID_BREP`).
pub fn export_step_ap242_analytical_cylinder(
    radius: f64,
    height: f64,
    product_name: &str,
) -> CadResult<String> {
    if !radius.is_finite() || radius <= 0.0 || !height.is_finite() || height <= 0.0 {
        return Err(CadError::StepError(
            "analytical cylinder radius and height must be finite and > 0".to_string(),
        ));
    }
    let prod = sanitize_step_string(product_name, "ANALYTICAL_CYLINDER");
    let r = fmt_f64(radius);
    let h = fmt_f64(height);
    let mut out = step_ap242_header(&prod, "analytical cylinder B-Rep");
    out.push_str(&format!(
        "#1=APPLICATION_CONTEXT('managed model based 3d engineering');\n\
#2=APPLICATION_PROTOCOL_DEFINITION('international standard','ap242_managed_model_based_3d_engineering',2014,#1);\n\
#3=PRODUCT('{prod}','{prod}','',(#4));\n\
#4=PRODUCT_CONTEXT('',#1,'mechanical');\n\
#5=PRODUCT_DEFINITION_FORMATION('','',#3);\n\
#6=PRODUCT_DEFINITION('design','',#5,#7);\n\
#7=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');\n\
#8=CARTESIAN_POINT('origin',(0.0,0.0,0.0));\n\
#9=DIRECTION('z',(0.0,0.0,1.0));\n\
#10=DIRECTION('x',(1.0,0.0,0.0));\n\
#11=AXIS2_PLACEMENT_3D('base_ax',#8,#9,#10);\n\
#12=CARTESIAN_POINT('top_origin',(0.0,0.0,{h}));\n\
#13=AXIS2_PLACEMENT_3D('top_ax',#12,#9,#10);\n\
#14=CARTESIAN_POINT('p_bot',({r},0.0,0.0));\n\
#15=CARTESIAN_POINT('p_top',({r},0.0,{h}));\n\
#16=VERTEX_POINT('v_bot',#14);\n\
#17=VERTEX_POINT('v_top',#15);\n\
#18=CIRCLE('c_bot',#11,{r});\n\
#19=CIRCLE('c_top',#13,{r});\n\
#20=EDGE_CURVE('e_bot',#16,#16,#18,.T.);\n\
#21=EDGE_CURVE('e_top',#17,#17,#19,.T.);\n\
#22=ORIENTED_EDGE('',*,*,#20,.T.);\n\
#23=ORIENTED_EDGE('',*,*,#21,.T.);\n\
#24=ORIENTED_EDGE('',*,*,#20,.F.);\n\
#25=EDGE_LOOP('loop_bot',(#22));\n\
#26=EDGE_LOOP('loop_top',(#23));\n\
#27=EDGE_LOOP('loop_bot_rev',(#24));\n\
#28=FACE_OUTER_BOUND('fb_cyl_bot',#25,.T.);\n\
#29=FACE_OUTER_BOUND('fb_cyl_top',#26,.T.);\n\
#30=FACE_OUTER_BOUND('fb_plane_bot',#27,.T.);\n\
#31=FACE_OUTER_BOUND('fb_plane_top',#26,.T.);\n\
#32=CYLINDRICAL_SURFACE('cyl',#11,{r});\n\
#33=PLANE('pl_bot',#11);\n\
#34=PLANE('pl_top',#13);\n\
#35=ADVANCED_FACE('f_cyl',(#28,#29),#32,.T.);\n\
#36=ADVANCED_FACE('f_bot',(#30),#33,.F.);\n\
#37=ADVANCED_FACE('f_top',(#31),#34,.T.);\n\
#38=CLOSED_SHELL('shell',(#35,#36,#37));\n\
#39=MANIFOLD_SOLID_BREP('{prod}',#38);\n\
ENDSEC;\nEND-ISO-10303-21;\n"
    ));
    Ok(out)
}

/// Export an analytical conical frustum (`CONICAL_SURFACE` + bottom/top `PLANE`s) as STEP AP242.
pub fn export_step_ap242_analytical_cone_frustum(
    r_bottom: f64,
    r_top: f64,
    height: f64,
    product_name: &str,
) -> CadResult<String> {
    if !r_bottom.is_finite()
        || r_bottom <= 0.0
        || !r_top.is_finite()
        || r_top <= 0.0
        || !height.is_finite()
        || height <= 0.0
    {
        return Err(CadError::StepError(
            "analytical cone frustum radii and height must be finite and > 0".to_string(),
        ));
    }
    let semi_angle = ((r_top - r_bottom) / height).atan();
    let prod = sanitize_step_string(product_name, "ANALYTICAL_CONE_FRUSTUM");
    let rb = fmt_f64(r_bottom);
    let rt = fmt_f64(r_top);
    let h = fmt_f64(height);
    let sa = fmt_f64(semi_angle);
    let mut out = step_ap242_header(&prod, "analytical cone frustum B-Rep");
    out.push_str(&format!(
        "#1=APPLICATION_CONTEXT('managed model based 3d engineering');\n\
#2=APPLICATION_PROTOCOL_DEFINITION('international standard','ap242_managed_model_based_3d_engineering',2014,#1);\n\
#3=PRODUCT('{prod}','{prod}','',(#4));\n\
#4=PRODUCT_CONTEXT('',#1,'mechanical');\n\
#5=PRODUCT_DEFINITION_FORMATION('','',#3);\n\
#6=PRODUCT_DEFINITION('design','',#5,#7);\n\
#7=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');\n\
#8=CARTESIAN_POINT('origin',(0.0,0.0,0.0));\n\
#9=DIRECTION('z',(0.0,0.0,1.0));\n\
#10=DIRECTION('x',(1.0,0.0,0.0));\n\
#11=AXIS2_PLACEMENT_3D('base_ax',#8,#9,#10);\n\
#12=CARTESIAN_POINT('top_origin',(0.0,0.0,{h}));\n\
#13=AXIS2_PLACEMENT_3D('top_ax',#12,#9,#10);\n\
#14=CARTESIAN_POINT('p_bot',({rb},0.0,0.0));\n\
#15=CARTESIAN_POINT('p_top',({rt},0.0,{h}));\n\
#16=VERTEX_POINT('v_bot',#14);\n\
#17=VERTEX_POINT('v_top',#15);\n\
#18=CIRCLE('c_bot',#11,{rb});\n\
#19=CIRCLE('c_top',#13,{rt});\n\
#20=EDGE_CURVE('e_bot',#16,#16,#18,.T.);\n\
#21=EDGE_CURVE('e_top',#17,#17,#19,.T.);\n\
#22=ORIENTED_EDGE('',*,*,#20,.T.);\n\
#23=ORIENTED_EDGE('',*,*,#21,.T.);\n\
#24=ORIENTED_EDGE('',*,*,#20,.F.);\n\
#25=EDGE_LOOP('loop_bot',(#22));\n\
#26=EDGE_LOOP('loop_top',(#23));\n\
#27=EDGE_LOOP('loop_bot_rev',(#24));\n\
#28=FACE_OUTER_BOUND('fb_cone_bot',#25,.T.);\n\
#29=FACE_OUTER_BOUND('fb_cone_top',#26,.T.);\n\
#30=FACE_OUTER_BOUND('fb_plane_bot',#27,.T.);\n\
#31=FACE_OUTER_BOUND('fb_plane_top',#26,.T.);\n\
#32=CONICAL_SURFACE('cone',#11,{rb},{sa});\n\
#33=PLANE('pl_bot',#11);\n\
#34=PLANE('pl_top',#13);\n\
#35=ADVANCED_FACE('f_cone',(#28,#29),#32,.T.);\n\
#36=ADVANCED_FACE('f_bot',(#30),#33,.F.);\n\
#37=ADVANCED_FACE('f_top',(#31),#34,.T.);\n\
#38=CLOSED_SHELL('shell',(#35,#36,#37));\n\
#39=MANIFOLD_SOLID_BREP('{prod}',#38);\n\
ENDSEC;\nEND-ISO-10303-21;\n"
    ));
    Ok(out)
}

/// Export an analytical sphere (`SPHERICAL_SURFACE`) as a valid STEP AP242 solid.
pub fn export_step_ap242_analytical_sphere(radius: f64, product_name: &str) -> CadResult<String> {
    if !radius.is_finite() || radius <= 0.0 {
        return Err(CadError::StepError(
            "analytical sphere radius must be finite and > 0".to_string(),
        ));
    }
    let prod = sanitize_step_string(product_name, "ANALYTICAL_SPHERE");
    let r = fmt_f64(radius);
    let mut out = step_ap242_header(&prod, "analytical sphere B-Rep");
    out.push_str(&format!(
        "#1=APPLICATION_CONTEXT('managed model based 3d engineering');\n\
#2=APPLICATION_PROTOCOL_DEFINITION('international standard','ap242_managed_model_based_3d_engineering',2014,#1);\n\
#3=PRODUCT('{prod}','{prod}','',(#4));\n\
#4=PRODUCT_CONTEXT('',#1,'mechanical');\n\
#5=PRODUCT_DEFINITION_FORMATION('','',#3);\n\
#6=PRODUCT_DEFINITION('design','',#5,#7);\n\
#7=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');\n\
#8=CARTESIAN_POINT('origin',(0.0,0.0,0.0));\n\
#9=DIRECTION('z',(0.0,0.0,1.0));\n\
#10=DIRECTION('x',(1.0,0.0,0.0));\n\
#11=AXIS2_PLACEMENT_3D('sph_ax',#8,#9,#10);\n\
#12=SPHERICAL_SURFACE('sph',#11,{r});\n\
#13=ADVANCED_FACE('f_sph',(),#12,.T.);\n\
#14=CLOSED_SHELL('shell',(#13));\n\
#15=MANIFOLD_SOLID_BREP('{prod}',#14);\n\
ENDSEC;\nEND-ISO-10303-21;\n"
    ));
    Ok(out)
}

/// Export an analytical torus (`TOROIDAL_SURFACE`) as a valid STEP AP242 solid.
pub fn export_step_ap242_analytical_torus(
    major_radius: f64,
    minor_radius: f64,
    product_name: &str,
) -> CadResult<String> {
    if !major_radius.is_finite()
        || !minor_radius.is_finite()
        || minor_radius <= 0.0
        || major_radius <= minor_radius
    {
        return Err(CadError::StepError(
            "analytical torus requires major_radius > minor_radius > 0".to_string(),
        ));
    }
    let prod = sanitize_step_string(product_name, "ANALYTICAL_TORUS");
    let rmaj = fmt_f64(major_radius);
    let rmin = fmt_f64(minor_radius);
    let mut out = step_ap242_header(&prod, "analytical torus B-Rep");
    out.push_str(&format!(
        "#1=APPLICATION_CONTEXT('managed model based 3d engineering');\n\
#2=APPLICATION_PROTOCOL_DEFINITION('international standard','ap242_managed_model_based_3d_engineering',2014,#1);\n\
#3=PRODUCT('{prod}','{prod}','',(#4));\n\
#4=PRODUCT_CONTEXT('',#1,'mechanical');\n\
#5=PRODUCT_DEFINITION_FORMATION('','',#3);\n\
#6=PRODUCT_DEFINITION('design','',#5,#7);\n\
#7=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');\n\
#8=CARTESIAN_POINT('origin',(0.0,0.0,0.0));\n\
#9=DIRECTION('z',(0.0,0.0,1.0));\n\
#10=DIRECTION('x',(1.0,0.0,0.0));\n\
#11=AXIS2_PLACEMENT_3D('tor_ax',#8,#9,#10);\n\
#12=TOROIDAL_SURFACE('tor',#11,{rmaj},{rmin});\n\
#13=ADVANCED_FACE('f_tor',(),#12,.T.);\n\
#14=CLOSED_SHELL('shell',(#13));\n\
#15=MANIFOLD_SOLID_BREP('{prod}',#14);\n\
ENDSEC;\nEND-ISO-10303-21;\n"
    ));
    Ok(out)
}

fn compress_knots(knots: &[f64]) -> (Vec<usize>, Vec<f64>) {
    let mut mults: Vec<usize> = Vec::new();
    let mut unique: Vec<f64> = Vec::new();
    for &k in knots {
        if let (Some(&last_k), Some(last_m)) = (unique.last(), mults.last_mut()) {
            if (k - last_k).abs() <= 1e-12 {
                *last_m += 1;
                continue;
            }
        }
        unique.push(k);
        mults.push(1);
    }
    (mults, unique)
}

/// Export a tensor-product `NurbsSurface` as a valid ISO-10303-21 STEP AP242
/// `B_SPLINE_SURFACE_WITH_KNOTS` open-shell surface model.
pub fn export_step_ap242_bspline_surface(
    surface: &NurbsSurface,
    product_name: &str,
) -> CadResult<String> {
    if surface.control_points.len() < 2 {
        return Err(CadError::StepError(
            "B-Spline surface requires at least 2x2 control points".to_string(),
        ));
    }
    let prod = sanitize_step_string(product_name, "BSPLINE_SURFACE");
    let mut out = step_ap242_header(&prod, "B-Spline NURBS surface B-Rep");
    out.push_str(&format!(
        "#1=APPLICATION_CONTEXT('managed model based 3d engineering');\n\
#2=APPLICATION_PROTOCOL_DEFINITION('international standard','ap242_managed_model_based_3d_engineering',2014,#1);\n\
#3=PRODUCT('{prod}','{prod}','',(#4));\n\
#4=PRODUCT_CONTEXT('',#1,'mechanical');\n\
#5=PRODUCT_DEFINITION_FORMATION('','',#3);\n\
#6=PRODUCT_DEFINITION('design','',#5,#7);\n\
#7=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');\n"
    ));

    let mut next_id = 8usize;
    let mut row_ref_strs: Vec<String> = Vec::with_capacity(surface.control_points.len());
    for (r_idx, row) in surface.control_points.iter().enumerate() {
        let mut refs = Vec::with_capacity(row.len());
        for (c_idx, p) in row.iter().enumerate() {
            let id = next_id;
            next_id += 1;
            out.push_str(&format!(
                "#{id}=CARTESIAN_POINT('cp_{r_idx}_{c_idx}',({},{},{}));\n",
                fmt_f64(p.0),
                fmt_f64(p.1),
                fmt_f64(p.2)
            ));
            refs.push(format!("#{id}"));
        }
        row_ref_strs.push(format!("({})", refs.join(",")));
    }

    let (u_mults, u_unique) = compress_knots(&surface.knots_u);
    let (v_mults, v_unique) = compress_knots(&surface.knots_v);
    let u_mults_str = u_mults
        .iter()
        .map(|m| m.to_string())
        .collect::<Vec<_>>()
        .join(",");
    let v_mults_str = v_mults
        .iter()
        .map(|m| m.to_string())
        .collect::<Vec<_>>()
        .join(",");
    let u_knots_str = u_unique
        .iter()
        .map(|&k| fmt_f64(k))
        .collect::<Vec<_>>()
        .join(",");
    let v_knots_str = v_unique
        .iter()
        .map(|&k| fmt_f64(k))
        .collect::<Vec<_>>()
        .join(",");

    let surf_id = next_id;
    let face_id = surf_id + 1;
    let shell_id = surf_id + 2;
    let model_id = surf_id + 3;

    out.push_str(&format!(
        "#{surf_id}=B_SPLINE_SURFACE_WITH_KNOTS('bsurf',{},{},({}),.UNSPECIFIED.,.F.,.F.,.F.,({u_mults_str}),({v_mults_str}),({u_knots_str}),({v_knots_str}),.UNSPECIFIED.);\n",
        surface.degree_u,
        surface.degree_v,
        row_ref_strs.join(",")
    ));
    out.push_str(&format!(
        "#{face_id}=ADVANCED_FACE('f_bsurf',(),#{surf_id},.T.);\n"
    ));
    out.push_str(&format!(
        "#{shell_id}=OPEN_SHELL('bsurf_shell',(#{face_id}));\n"
    ));
    out.push_str(&format!(
        "#{model_id}=SHELL_BASED_SURFACE_MODEL('{prod}',(#{shell_id}));\n"
    ));
    out.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
    Ok(out)
}

/// Parse & import an analytical STEP AP242 solid and verify its reconstructed mesh volume,
/// surface area, watertightness, and Euler characteristic against exact closed-form invariants.
pub fn verify_step_analytical_roundtrip(
    step_text: &str,
    expected_volume: f64,
    expected_area: f64,
    curve_segments: usize,
    rel_tol: f64,
) -> CadResult<StepAnalyticalRoundTripReport> {
    let opts = StepImportOptions {
        max_entities: DEFAULT_MAX_STEP_ENTITIES,
        curve_segments: curve_segments.max(8),
    };
    let (mesh, val) = import_step_mesh_with_options(step_text, opts)?;
    let met = analyze_mesh(&mesh);
    let vol_err = if expected_volume > 1e-12 {
        (met.volume - expected_volume).abs() / expected_volume
    } else {
        met.volume.abs()
    };
    let area_err = if expected_area > 1e-12 {
        (met.surface_area - expected_area).abs() / expected_area
    } else {
        met.surface_area.abs()
    };
    let conserved = val.valid
        && val.dangling_refs.is_empty()
        && vol_err <= rel_tol
        && area_err <= rel_tol
        && (expected_volume <= 1e-12 || met.watertight);

    Ok(StepAnalyticalRoundTripReport {
        schema: val.schema,
        valid: val.valid,
        surface_types: val.surface_types,
        expected_volume,
        imported_volume: met.volume,
        volume_rel_err: vol_err,
        expected_area,
        imported_area: met.surface_area,
        area_rel_err: area_err,
        imported_watertight: met.watertight,
        imported_euler: met.euler_characteristic,
        conserved,
    })
}

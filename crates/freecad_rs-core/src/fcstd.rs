use crate::dag::{Document, ExprValue, FeatureOp, LoftSectionSpec};
use crate::error::{CadError, CadResult};
use crate::features::EdgeSelector;
use crate::io::write_stl_binary;
use crate::mesh::TriangleMesh;
use crate::primitives::RevolveAxis;
use crate::sketch::{Constraint2D, Sketch2D};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::io::{Cursor, Read, Write};
use std::path::{Component, Path};
use zip::write::SimpleFileOptions;
use zip::{CompressionMethod, DateTime, ZipArchive, ZipWriter};

/// Default maximum entry count in a `.FCStd` ZIP archive.
pub const DEFAULT_MAX_FCSTD_ENTRIES: usize = 1024;
/// Default maximum uncompressed size of any single `.FCStd` entry (16 MiB).
pub const DEFAULT_MAX_FCSTD_ENTRY_BYTES: u64 = 16 * 1024 * 1024;
/// Default maximum total uncompressed bytes across all entries in a `.FCStd` archive (64 MiB).
pub const DEFAULT_MAX_FCSTD_TOTAL_BYTES: u64 = 64 * 1024 * 1024;
/// Default maximum deflate expansion ratio allowed for entries > 64 KiB (zip-bomb guard).
pub const DEFAULT_MAX_FCSTD_COMPRESSION_RATIO: f64 = 200.0;

/// Security & resource confinement limits for `.FCStd` ZIP ingestion.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct FcstdSecurityLimits {
    pub max_entries: usize,
    pub max_entry_uncompressed_bytes: u64,
    pub max_total_uncompressed_bytes: u64,
    pub max_compression_ratio: f64,
}

impl Default for FcstdSecurityLimits {
    fn default() -> Self {
        Self {
            max_entries: DEFAULT_MAX_FCSTD_ENTRIES,
            max_entry_uncompressed_bytes: DEFAULT_MAX_FCSTD_ENTRY_BYTES,
            max_total_uncompressed_bytes: DEFAULT_MAX_FCSTD_TOTAL_BYTES,
            max_compression_ratio: DEFAULT_MAX_FCSTD_COMPRESSION_RATIO,
        }
    }
}

/// Strictly confine a ZIP entry path so it cannot escape the archive root via path traversal.
fn validate_fcstd_entry_path(name: &str) -> CadResult<()> {
    if name.is_empty() || name.contains('\0') {
        return Err(CadError::FcstdError(
            "invalid empty or NUL-containing archive entry name".to_string(),
        ));
    }
    if name.starts_with('/') || name.starts_with('\\') || name.contains('\\') {
        return Err(CadError::FcstdError(format!(
            "path traversal / absolute path rejected in .FCStd entry: `{name}`"
        )));
    }
    if name.len() >= 2 && name.as_bytes().get(1) == Some(&b':') {
        return Err(CadError::FcstdError(format!(
            "drive-prefixed path rejected in .FCStd entry: `{name}`"
        )));
    }
    for comp in Path::new(name).components() {
        match comp {
            Component::Normal(_) | Component::CurDir => {}
            Component::ParentDir | Component::RootDir | Component::Prefix(_) => {
                return Err(CadError::FcstdError(format!(
                    "path traversal rejected in .FCStd entry: `{name}`"
                )));
            }
        }
    }
    Ok(())
}

/// Summary metadata extracted from a FreeCAD `.FCStd` ZIP archive.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct FcstdArchiveSummary {
    pub document_name: String,
    pub schema_version: String,
    pub object_count: usize,
    pub object_types: BTreeMap<String, usize>,
    pub entries: Vec<String>,
    pub has_gui_document: bool,
    pub has_embedded_mesh: bool,
}

fn escape_xml_attr(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}

fn unescape_xml(s: &str) -> String {
    s.replace("&apos;", "'")
        .replace("&quot;", "\"")
        .replace("&gt;", ">")
        .replace("&lt;", "<")
        .replace("&amp;", "&")
}

fn expr_to_str(e: &ExprValue) -> String {
    match e {
        ExprValue::Number(v) => format!("{v}"),
        ExprValue::Expr(s) => s.clone(),
    }
}

fn str_to_expr(s: &str) -> ExprValue {
    let trimmed = s.trim();
    if let Ok(v) = trimmed.parse::<f64>() {
        if v.is_finite() {
            return ExprValue::Number(v);
        }
    }
    ExprValue::Expr(trimmed.to_string())
}

fn freecad_type_name(op: &FeatureOp) -> &'static str {
    match op {
        FeatureOp::Sketch { .. } => "Sketcher::SketchObject",
        FeatureOp::Box { .. } => "Part::Box",
        FeatureOp::Cylinder { .. } => "Part::Cylinder",
        FeatureOp::Sphere { .. } => "Part::Sphere",
        FeatureOp::Cone { .. } => "Part::Cone",
        FeatureOp::Torus { .. } => "Part::Torus",
        FeatureOp::Pad { .. } => "PartDesign::Pad",
        FeatureOp::Revolve { .. } => "Part::Revolution",
        FeatureOp::Translate { .. } => "Part::Translate",
        FeatureOp::Rotate { .. } => "Part::Rotate",
        FeatureOp::Scale { .. } => "Part::Scale",
        FeatureOp::Mirror { .. } => "Part::Mirroring",
        FeatureOp::LinearPattern { .. } => "PartDesign::LinearPattern",
        FeatureOp::PolarPattern { .. } => "PartDesign::PolarPattern",
        FeatureOp::BooleanUnion { .. } => "Part::Fuse",
        FeatureOp::BooleanCut { .. } => "Part::Cut",
        FeatureOp::BooleanCommon { .. } => "Part::Common",
        FeatureOp::Chamfer { .. } => "Part::Chamfer",
        FeatureOp::Fillet { .. } => "Part::Fillet",
        FeatureOp::Loft { .. } => "Part::Loft",
        FeatureOp::Shell { .. } => "Part::Thickness",
        FeatureOp::Sweep { .. } => "Part::Sweep",
        FeatureOp::Hole { .. } => "PartDesign::Hole",
        FeatureOp::Helix { .. } => "Part::Helix",
        FeatureOp::Thread { .. } => "PartDesign::Thread",
        FeatureOp::Draft { .. } => "PartDesign::Draft",
        FeatureOp::Pocket { .. } => "PartDesign::Pocket",
        FeatureOp::Groove { .. } => "PartDesign::Groove",
        FeatureOp::Rib { .. } => "PartDesign::Rib",
        FeatureOp::DxfPad { .. } => "Draft::DxfPad",
        FeatureOp::DxfRevolve { .. } => "Draft::DxfRevolve",
        FeatureOp::Compound { .. } => "Part::Compound",
    }
}

fn emit_float_or_expr_prop(
    props: &mut Vec<String>,
    exprs: &mut Vec<(String, String)>,
    name: &str,
    prop_type: &str,
    val: &ExprValue,
) {
    match val {
        ExprValue::Number(v) => {
            props.push(format!(
                "          <Property name=\"{name}\" type=\"{prop_type}\"><Float value=\"{v}\"/></Property>"
            ));
        }
        ExprValue::Expr(s) => {
            props.push(format!(
                "          <Property name=\"{name}\" type=\"{prop_type}\"><Float value=\"0\"/></Property>"
            ));
            exprs.push((name.to_string(), s.clone()));
        }
    }
}

fn emit_string_prop(props: &mut Vec<String>, name: &str, value: &str) {
    props.push(format!(
        "          <Property name=\"{name}\" type=\"App::PropertyString\"><String value=\"{}\"/></Property>",
        escape_xml_attr(value)
    ));
}

fn emit_bool_prop(props: &mut Vec<String>, name: &str, value: bool) {
    props.push(format!(
        "          <Property name=\"{name}\" type=\"App::PropertyBool\"><Bool value=\"{value}\"/></Property>"
    ));
}

fn emit_int_prop(props: &mut Vec<String>, name: &str, value: usize) {
    props.push(format!(
        "          <Property name=\"{name}\" type=\"App::PropertyInteger\"><Integer value=\"{value}\"/></Property>"
    ));
}

fn emit_link_prop(props: &mut Vec<String>, name: &str, target: &str) {
    props.push(format!(
        "          <Property name=\"{name}\" type=\"App::PropertyLink\"><Link value=\"{}\"/></Property>",
        escape_xml_attr(target)
    ));
}

fn edge_selector_str(e: EdgeSelector) -> &'static str {
    match e {
        EdgeSelector::All => "all",
        EdgeSelector::Vertical => "vertical",
        EdgeSelector::Top => "top",
        EdgeSelector::Bottom => "bottom",
    }
}

fn parse_edge_selector(s: &str) -> EdgeSelector {
    match s.trim().to_ascii_lowercase().as_str() {
        "vertical" => EdgeSelector::Vertical,
        "top" => EdgeSelector::Top,
        "bottom" => EdgeSelector::Bottom,
        _ => EdgeSelector::All,
    }
}

fn serialize_document_xml(doc: &Document) -> CadResult<String> {
    let spec = doc.to_spec();
    let mut out = String::with_capacity(4096);
    out.push_str("<?xml version='1.0' encoding='utf-8'?>\n");
    out.push_str("<Document SchemaVersion=\"4\" ProgramVersion=\"0.3.0\" FileVersion=\"1\">\n");

    // Document-level properties: Label, Tip (output), and Parameters
    let mut doc_props: Vec<String> = Vec::new();
    doc_props.push(format!(
        "    <Property name=\"Label\" type=\"App::PropertyString\"><String value=\"{}\"/></Property>",
        escape_xml_attr(&spec.name)
    ));
    if let Some(tip) = &spec.output {
        doc_props.push(format!(
            "    <Property name=\"Tip\" type=\"App::PropertyString\"><String value=\"{}\"/></Property>",
            escape_xml_attr(tip)
        ));
    }
    for (k, v) in &spec.parameters {
        doc_props.push(format!(
            "    <Property name=\"Param_{}\" type=\"App::PropertyString\"><String value=\"{}\"/></Property>",
            escape_xml_attr(k),
            escape_xml_attr(&expr_to_str(v))
        ));
    }
    out.push_str(&format!("  <Properties Count=\"{}\">\n", doc_props.len()));
    for line in &doc_props {
        out.push_str(line);
        out.push('\n');
    }
    out.push_str("  </Properties>\n");

    // Object declarations
    out.push_str(&format!("  <Objects Count=\"{}\">\n", spec.features.len()));
    for feat in &spec.features {
        out.push_str(&format!(
            "    <Object type=\"{}\" name=\"{}\"/>\n",
            freecad_type_name(&feat.op),
            escape_xml_attr(&feat.id)
        ));
    }
    out.push_str("  </Objects>\n");

    // ObjectData
    out.push_str(&format!(
        "  <ObjectData Count=\"{}\">\n",
        spec.features.len()
    ));
    for feat in &spec.features {
        let mut props: Vec<String> = Vec::new();
        let mut exprs: Vec<(String, String)> = Vec::new();

        match &feat.op {
            FeatureOp::Box { sx, sy, sz, center } => {
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Length",
                    "App::PropertyLength",
                    sx,
                );
                emit_float_or_expr_prop(&mut props, &mut exprs, "Width", "App::PropertyLength", sy);
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Height",
                    "App::PropertyLength",
                    sz,
                );
                emit_bool_prop(&mut props, "Centered", *center);
            }
            FeatureOp::Cylinder {
                radius,
                height,
                segments,
            } => {
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Radius",
                    "App::PropertyLength",
                    radius,
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Height",
                    "App::PropertyLength",
                    height,
                );
                emit_int_prop(&mut props, "Segments", *segments);
            }
            FeatureOp::Sphere {
                radius,
                u_segments,
                v_segments,
            } => {
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Radius",
                    "App::PropertyLength",
                    radius,
                );
                emit_int_prop(&mut props, "USegments", *u_segments);
                emit_int_prop(&mut props, "VSegments", *v_segments);
            }
            FeatureOp::Cone {
                r_bottom,
                r_top,
                height,
                segments,
            } => {
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Radius1",
                    "App::PropertyLength",
                    r_bottom,
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Radius2",
                    "App::PropertyLength",
                    r_top,
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Height",
                    "App::PropertyLength",
                    height,
                );
                emit_int_prop(&mut props, "Segments", *segments);
            }
            FeatureOp::Torus {
                major_r,
                minor_r,
                major_segments,
                minor_segments,
            } => {
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Radius1",
                    "App::PropertyLength",
                    major_r,
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Radius2",
                    "App::PropertyLength",
                    minor_r,
                );
                emit_int_prop(&mut props, "MajorSegments", *major_segments);
                emit_int_prop(&mut props, "MinorSegments", *minor_segments);
            }
            FeatureOp::Sketch { sketch } => {
                // Emit both native-style counts/geometry summary and full lossless SketchJson
                let mut geom_xml = format!(
                    "          <Property name=\"Geometry\" type=\"Part::PropertyGeometryList\"><GeometryList count=\"{}\">",
                    sketch.lines.len() + sketch.circles.len()
                );
                let pt_lookup: BTreeMap<&str, (f64, f64)> = sketch
                    .points
                    .iter()
                    .map(|p| (p.id.as_str(), (p.x, p.y)))
                    .collect();
                for l in &sketch.lines {
                    let (x1, y1) = pt_lookup.get(l.p1.as_str()).copied().unwrap_or((0.0, 0.0));
                    let (x2, y2) = pt_lookup.get(l.p2.as_str()).copied().unwrap_or((0.0, 0.0));
                    geom_xml.push_str(&format!(
                        "<Geometry type=\"Part::GeomLineSegment\"><LineSegment StartX=\"{x1}\" StartY=\"{y1}\" StartZ=\"0\" EndX=\"{x2}\" EndY=\"{y2}\" EndZ=\"0\"/></Geometry>"
                    ));
                }
                for c in &sketch.circles {
                    let (cx, cy) = pt_lookup
                        .get(c.center.as_str())
                        .copied()
                        .unwrap_or((0.0, 0.0));
                    geom_xml.push_str(&format!(
                        "<Geometry type=\"Part::GeomCircle\"><Circle CenterX=\"{cx}\" CenterY=\"{cy}\" CenterZ=\"0\" Radius=\"{}\"/></Geometry>",
                        c.radius
                    ));
                }
                geom_xml.push_str("</GeometryList></Property>");
                props.push(geom_xml);

                let json = serde_json::to_string(sketch).map_err(|e| {
                    CadError::FcstdError(format!("failed to serialize sketch JSON: {e}"))
                })?;
                emit_string_prop(&mut props, "SketchJson", &json);
            }
            FeatureOp::Pad {
                sketch,
                profile,
                height,
                symmetric,
                draft_angle_deg,
            } => {
                if let Some(sk) = sketch {
                    emit_link_prop(&mut props, "Profile", sk);
                }
                if let Some(pts) = profile {
                    let json = serde_json::to_string(pts).map_err(|e| {
                        CadError::FcstdError(format!("failed to serialize pad profile: {e}"))
                    })?;
                    emit_string_prop(&mut props, "InlineProfileJson", &json);
                }
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Length",
                    "App::PropertyLength",
                    height,
                );
                emit_bool_prop(&mut props, "Midplane", *symmetric);
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "TaperAngle",
                    "App::PropertyAngle",
                    draft_angle_deg,
                );
            }
            FeatureOp::Revolve {
                sketch,
                profile,
                axis,
                angle_deg,
                segments,
            } => {
                if let Some(sk) = sketch {
                    emit_link_prop(&mut props, "Source", sk);
                }
                if let Some(pts) = profile {
                    let json = serde_json::to_string(pts).map_err(|e| {
                        CadError::FcstdError(format!("failed to serialize revolve profile: {e}"))
                    })?;
                    emit_string_prop(&mut props, "InlineProfileJson", &json);
                }
                let ax_str = match axis {
                    RevolveAxis::X => "x",
                    RevolveAxis::Y => "y",
                    RevolveAxis::Z => "z",
                };
                emit_string_prop(&mut props, "Axis", ax_str);
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Angle",
                    "App::PropertyAngle",
                    angle_deg,
                );
                emit_int_prop(&mut props, "Segments", *segments);
            }
            FeatureOp::BooleanCut { base, tool } => {
                emit_link_prop(&mut props, "Base", base);
                emit_link_prop(&mut props, "Tool", tool);
            }
            FeatureOp::BooleanUnion { left, right } => {
                emit_link_prop(&mut props, "Base", left);
                emit_link_prop(&mut props, "Tool", right);
            }
            FeatureOp::BooleanCommon { left, right } => {
                emit_link_prop(&mut props, "Base", left);
                emit_link_prop(&mut props, "Tool", right);
            }
            FeatureOp::Translate { input, dx, dy, dz } => {
                emit_link_prop(&mut props, "Base", input);
                emit_float_or_expr_prop(&mut props, &mut exprs, "Dx", "App::PropertyFloat", dx);
                emit_float_or_expr_prop(&mut props, &mut exprs, "Dy", "App::PropertyFloat", dy);
                emit_float_or_expr_prop(&mut props, &mut exprs, "Dz", "App::PropertyFloat", dz);
            }
            FeatureOp::Rotate {
                input,
                axis,
                angle_deg,
            } => {
                emit_link_prop(&mut props, "Base", input);
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "AxisX",
                    "App::PropertyFloat",
                    &axis[0],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "AxisY",
                    "App::PropertyFloat",
                    &axis[1],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "AxisZ",
                    "App::PropertyFloat",
                    &axis[2],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Angle",
                    "App::PropertyAngle",
                    angle_deg,
                );
            }
            FeatureOp::Scale { input, sx, sy, sz } => {
                emit_link_prop(&mut props, "Base", input);
                emit_float_or_expr_prop(&mut props, &mut exprs, "Sx", "App::PropertyFloat", sx);
                emit_float_or_expr_prop(&mut props, &mut exprs, "Sy", "App::PropertyFloat", sy);
                emit_float_or_expr_prop(&mut props, &mut exprs, "Sz", "App::PropertyFloat", sz);
            }
            FeatureOp::Mirror {
                input,
                plane_point,
                plane_normal,
            } => {
                emit_link_prop(&mut props, "Source", input);
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "BaseX",
                    "App::PropertyFloat",
                    &plane_point[0],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "BaseY",
                    "App::PropertyFloat",
                    &plane_point[1],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "BaseZ",
                    "App::PropertyFloat",
                    &plane_point[2],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "NormalX",
                    "App::PropertyFloat",
                    &plane_normal[0],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "NormalY",
                    "App::PropertyFloat",
                    &plane_normal[1],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "NormalZ",
                    "App::PropertyFloat",
                    &plane_normal[2],
                );
            }
            FeatureOp::LinearPattern {
                input,
                direction,
                spacing,
                count,
                fuse,
            } => {
                emit_link_prop(&mut props, "Base", input);
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "DirX",
                    "App::PropertyFloat",
                    &direction[0],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "DirY",
                    "App::PropertyFloat",
                    &direction[1],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "DirZ",
                    "App::PropertyFloat",
                    &direction[2],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Spacing",
                    "App::PropertyLength",
                    spacing,
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Occurrences",
                    "App::PropertyFloat",
                    count,
                );
                emit_bool_prop(&mut props, "Fuse", *fuse);
            }
            FeatureOp::PolarPattern {
                input,
                axis_origin,
                axis_dir,
                count,
                total_angle_deg,
                fuse,
            } => {
                emit_link_prop(&mut props, "Base", input);
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "OriginX",
                    "App::PropertyFloat",
                    &axis_origin[0],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "OriginY",
                    "App::PropertyFloat",
                    &axis_origin[1],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "OriginZ",
                    "App::PropertyFloat",
                    &axis_origin[2],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "AxisX",
                    "App::PropertyFloat",
                    &axis_dir[0],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "AxisY",
                    "App::PropertyFloat",
                    &axis_dir[1],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "AxisZ",
                    "App::PropertyFloat",
                    &axis_dir[2],
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Occurrences",
                    "App::PropertyFloat",
                    count,
                );
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Angle",
                    "App::PropertyAngle",
                    total_angle_deg,
                );
                emit_bool_prop(&mut props, "Fuse", *fuse);
            }
            FeatureOp::Chamfer {
                input,
                distance,
                edges,
            } => {
                emit_link_prop(&mut props, "Base", input);
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Distance",
                    "App::PropertyLength",
                    distance,
                );
                emit_string_prop(&mut props, "Edges", edge_selector_str(*edges));
            }
            FeatureOp::Fillet {
                input,
                radius,
                segments,
                edges,
            } => {
                emit_link_prop(&mut props, "Base", input);
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Radius",
                    "App::PropertyLength",
                    radius,
                );
                emit_int_prop(&mut props, "Segments", *segments);
                emit_string_prop(&mut props, "Edges", edge_selector_str(*edges));
            }
            FeatureOp::Loft { sections } => {
                let json = serde_json::to_string(sections).map_err(|e| {
                    CadError::FcstdError(format!("failed to serialize loft sections: {e}"))
                })?;
                emit_string_prop(&mut props, "SectionsJson", &json);
            }
            FeatureOp::Shell {
                input,
                thickness,
                open_top,
            } => {
                emit_link_prop(&mut props, "Base", input);
                emit_float_or_expr_prop(
                    &mut props,
                    &mut exprs,
                    "Value",
                    "App::PropertyLength",
                    thickness,
                );
                emit_bool_prop(&mut props, "OpenTop", *open_top);
            }
            FeatureOp::Sweep { .. }
            | FeatureOp::Hole { .. }
            | FeatureOp::Helix { .. }
            | FeatureOp::Thread { .. }
            | FeatureOp::Draft { .. }
            | FeatureOp::Pocket { .. }
            | FeatureOp::Groove { .. }
            | FeatureOp::Rib { .. }
            | FeatureOp::DxfPad { .. }
            | FeatureOp::DxfRevolve { .. } => {
                let json = serde_json::to_string(&feat.op).map_err(|e| {
                    CadError::FcstdError(format!("failed to serialize feature JSON: {e}"))
                })?;
                emit_string_prop(&mut props, "FeatureJson", &json);
            }
            FeatureOp::Compound { inputs } => {
                let mut links = format!(
                    "          <Property name=\"Links\" type=\"App::PropertyLinkList\"><LinkList count=\"{}\">",
                    inputs.len()
                );
                for inp in inputs {
                    links.push_str(&format!("<Link value=\"{}\"/>", escape_xml_attr(inp)));
                }
                links.push_str("</LinkList></Property>");
                props.push(links);
            }
        }

        if !exprs.is_empty() {
            let mut ex_xml = format!(
                "          <Property name=\"ExpressionEngine\" type=\"App::PropertyExpressionEngine\"><ExpressionEngine count=\"{}\">",
                exprs.len()
            );
            for (path, expression) in &exprs {
                ex_xml.push_str(&format!(
                    "<Expression path=\"{}\" expression=\"{}\"/>",
                    escape_xml_attr(path),
                    escape_xml_attr(expression)
                ));
            }
            ex_xml.push_str("</ExpressionEngine></Property>");
            props.push(ex_xml);
        }

        out.push_str(&format!(
            "    <Object name=\"{}\">\n      <Properties Count=\"{}\">\n",
            escape_xml_attr(&feat.id),
            props.len()
        ));
        for p in &props {
            out.push_str(p);
            out.push('\n');
        }
        out.push_str("      </Properties>\n    </Object>\n");
    }
    out.push_str("  </ObjectData>\n");
    out.push_str("</Document>\n");
    Ok(out)
}

fn serialize_gui_document_xml(doc: &Document) -> String {
    let spec = doc.to_spec();
    let mut out = String::with_capacity(1024);
    out.push_str("<?xml version='1.0' encoding='utf-8'?>\n");
    out.push_str("<Document SchemaVersion=\"1\">\n");
    out.push_str(&format!(
        "  <ViewProviderData Count=\"{}\">\n",
        spec.features.len()
    ));
    for feat in &spec.features {
        let vis = spec.output.as_deref() == Some(feat.id.as_str());
        out.push_str(&format!(
            "    <ViewProvider name=\"{}\" expanded=\"0\">\n      <Properties Count=\"1\">\n        <Property name=\"Visibility\" type=\"App::PropertyBool\"><Bool value=\"{vis}\"/></Property>\n      </Properties>\n    </ViewProvider>\n",
            escape_xml_attr(&feat.id)
        ));
    }
    out.push_str("  </ViewProviderData>\n");
    out.push_str("</Document>\n");
    out
}

/// Write a parametric `Document` (and optional embedded output mesh) to standard FreeCAD
/// `.FCStd` ZIP archive bytes (deterministic timestamps and entry order).
pub fn write_fcstd_bytes(
    doc: &Document,
    embedded_mesh: Option<&TriangleMesh>,
) -> CadResult<Vec<u8>> {
    let doc_xml = serialize_document_xml(doc)?;
    let gui_xml = serialize_gui_document_xml(doc);

    let fixed_time =
        DateTime::from_date_and_time(2026, 1, 1, 0, 0, 0).unwrap_or_else(|_| DateTime::default());
    let opts = SimpleFileOptions::default()
        .compression_method(CompressionMethod::Deflated)
        .last_modified_time(fixed_time);

    let mut cursor = Cursor::new(Vec::new());
    {
        let mut zip = ZipWriter::new(&mut cursor);

        zip.start_file("Document.xml", opts)
            .map_err(|e| CadError::FcstdError(format!("zip write Document.xml failed: {e}")))?;
        zip.write_all(doc_xml.as_bytes()).map_err(|e| {
            CadError::FcstdError(format!("zip write Document.xml bytes failed: {e}"))
        })?;

        zip.start_file("GuiDocument.xml", opts)
            .map_err(|e| CadError::FcstdError(format!("zip write GuiDocument.xml failed: {e}")))?;
        zip.write_all(gui_xml.as_bytes()).map_err(|e| {
            CadError::FcstdError(format!("zip write GuiDocument.xml bytes failed: {e}"))
        })?;

        if let Some(mesh) = embedded_mesh {
            let stl_bytes = write_stl_binary(mesh, &doc.name)?;
            zip.start_file("PartShape.stl", opts).map_err(|e| {
                CadError::FcstdError(format!("zip write PartShape.stl failed: {e}"))
            })?;
            zip.write_all(&stl_bytes).map_err(|e| {
                CadError::FcstdError(format!("zip write PartShape.stl bytes failed: {e}"))
            })?;
        }

        zip.finish()
            .map_err(|e| CadError::FcstdError(format!("zip finalize failed: {e}")))?;
    }

    Ok(cursor.into_inner())
}

/// Package raw FreeCAD `Document.xml` (and optional `GuiDocument.xml`) into a deterministic
/// `.FCStd` ZIP byte buffer.
pub fn pack_fcstd_xml(document_xml: &str, gui_document_xml: Option<&str>) -> CadResult<Vec<u8>> {
    let fixed_time =
        DateTime::from_date_and_time(2026, 1, 1, 0, 0, 0).unwrap_or_else(|_| DateTime::default());
    let opts = SimpleFileOptions::default()
        .compression_method(CompressionMethod::Deflated)
        .last_modified_time(fixed_time);

    let mut cursor = Cursor::new(Vec::new());
    {
        let mut zip = ZipWriter::new(&mut cursor);
        zip.start_file("Document.xml", opts)
            .map_err(|e| CadError::FcstdError(format!("zip write Document.xml failed: {e}")))?;
        zip.write_all(document_xml.as_bytes()).map_err(|e| {
            CadError::FcstdError(format!("zip write Document.xml bytes failed: {e}"))
        })?;

        if let Some(gui) = gui_document_xml {
            zip.start_file("GuiDocument.xml", opts).map_err(|e| {
                CadError::FcstdError(format!("zip write GuiDocument.xml failed: {e}"))
            })?;
            zip.write_all(gui.as_bytes()).map_err(|e| {
                CadError::FcstdError(format!("zip write GuiDocument.xml bytes failed: {e}"))
            })?;
        }
        zip.finish()
            .map_err(|e| CadError::FcstdError(format!("zip finalize failed: {e}")))?;
    }
    Ok(cursor.into_inner())
}

// ---------------------------------------------------------------------------
// Minimal zero-panic, zero-unsafe XML DOM parser for FreeCAD Document.xml
// ---------------------------------------------------------------------------

#[derive(Debug, Clone)]
struct XmlElement {
    tag: String,
    attrs: BTreeMap<String, String>,
    children: Vec<XmlElement>,
}

impl XmlElement {
    fn attr(&self, key: &str) -> Option<&str> {
        self.attrs.get(key).map(|s| s.as_str())
    }

    fn child(&self, tag: &str) -> Option<&XmlElement> {
        self.children.iter().find(|c| c.tag == tag)
    }

    fn children_named<'a>(&'a self, tag: &'a str) -> impl Iterator<Item = &'a XmlElement> {
        self.children.iter().filter(move |c| c.tag == tag)
    }
}

struct XmlParser<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> XmlParser<'a> {
    fn new(input: &'a str) -> Self {
        Self {
            bytes: input.as_bytes(),
            pos: 0,
        }
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn starts_with(&self, s: &str) -> bool {
        self.bytes
            .get(self.pos..)
            .map(|rest| rest.starts_with(s.as_bytes()))
            .unwrap_or(false)
    }

    fn skip_ws(&mut self) {
        while let Some(b) = self.peek() {
            if b.is_ascii_whitespace() {
                self.pos += 1;
            } else {
                break;
            }
        }
    }

    fn skip_misc(&mut self) -> CadResult<()> {
        loop {
            self.skip_ws();
            if self.starts_with("<?") {
                if let Some(end) = self.find_str("?>") {
                    self.pos = end + 2;
                } else {
                    return Err(CadError::FcstdError(
                        "unterminated XML processing instruction".to_string(),
                    ));
                }
            } else if self.starts_with("<!--") {
                if let Some(end) = self.find_str("-->") {
                    self.pos = end + 3;
                } else {
                    return Err(CadError::FcstdError("unterminated XML comment".to_string()));
                }
            } else {
                break;
            }
        }
        Ok(())
    }

    fn find_str(&self, needle: &str) -> Option<usize> {
        let rest = std::str::from_utf8(self.bytes.get(self.pos..)?).ok()?;
        let rel = rest.find(needle)?;
        Some(self.pos + rel)
    }

    fn read_name(&mut self) -> CadResult<String> {
        let start = self.pos;
        while let Some(b) = self.peek() {
            if b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-' | b':' | b'.') {
                self.pos += 1;
            } else {
                break;
            }
        }
        if self.pos == start {
            return Err(CadError::FcstdError(format!(
                "expected XML identifier at byte {}",
                self.pos
            )));
        }
        let s = std::str::from_utf8(self.bytes.get(start..self.pos).unwrap_or(&[]))
            .map_err(|_| CadError::FcstdError("invalid UTF-8 in XML name".to_string()))?;
        Ok(s.to_string())
    }

    fn read_attr_value(&mut self) -> CadResult<String> {
        let quote = self
            .peek()
            .filter(|&b| b == b'"' || b == b'\'')
            .ok_or_else(|| {
                CadError::FcstdError(format!("expected quoted attribute value at {}", self.pos))
            })?;
        self.pos += 1;
        let start = self.pos;
        while let Some(b) = self.peek() {
            if b == quote {
                let raw = std::str::from_utf8(self.bytes.get(start..self.pos).unwrap_or(&[]))
                    .map_err(|_| {
                        CadError::FcstdError("invalid UTF-8 in XML attribute".to_string())
                    })?;
                self.pos += 1;
                return Ok(unescape_xml(raw));
            }
            self.pos += 1;
        }
        Err(CadError::FcstdError(
            "unterminated XML attribute string".to_string(),
        ))
    }

    fn parse_element(&mut self, depth: usize) -> CadResult<XmlElement> {
        if depth > 64 {
            return Err(CadError::FcstdError("XML nesting too deep".to_string()));
        }
        self.skip_misc()?;
        if self.peek() != Some(b'<') {
            return Err(CadError::FcstdError(format!(
                "expected `<` at byte {}",
                self.pos
            )));
        }
        self.pos += 1;
        let tag = self.read_name()?;
        let mut attrs = BTreeMap::new();

        loop {
            self.skip_ws();
            if self.starts_with("/>") {
                self.pos += 2;
                return Ok(XmlElement {
                    tag,
                    attrs,
                    children: Vec::new(),
                });
            }
            if self.peek() == Some(b'>') {
                self.pos += 1;
                break;
            }
            let key = self.read_name()?;
            self.skip_ws();
            if self.peek() != Some(b'=') {
                return Err(CadError::FcstdError(format!(
                    "expected `=` after attribute `{key}`"
                )));
            }
            self.pos += 1;
            self.skip_ws();
            let val = self.read_attr_value()?;
            attrs.insert(key, val);
        }

        let mut children = Vec::new();
        loop {
            // Skip text content between child elements
            while let Some(b) = self.peek() {
                if b == b'<' {
                    break;
                }
                self.pos += 1;
            }
            if self.starts_with("<!--") {
                if let Some(end) = self.find_str("-->") {
                    self.pos = end + 3;
                    continue;
                }
                return Err(CadError::FcstdError("unterminated XML comment".to_string()));
            }
            if self.starts_with("</") {
                self.pos += 2;
                let close_tag = self.read_name()?;
                self.skip_ws();
                if self.peek() != Some(b'>') {
                    return Err(CadError::FcstdError(format!(
                        "expected `>` in closing tag `</{close_tag}>`"
                    )));
                }
                self.pos += 1;
                if close_tag != tag {
                    return Err(CadError::FcstdError(format!(
                        "mismatched closing tag `</{close_tag}>` for `<{tag}>`"
                    )));
                }
                break;
            }
            if self.peek().is_none() {
                return Err(CadError::FcstdError(format!(
                    "unexpected EOF waiting for `</{tag}>`"
                )));
            }
            children.push(self.parse_element(depth + 1)?);
        }

        Ok(XmlElement {
            tag,
            attrs,
            children,
        })
    }
}

fn parse_xml_root(xml: &str) -> CadResult<XmlElement> {
    let mut parser = XmlParser::new(xml);
    parser.parse_element(0)
}

/// Extracted properties for one `<Object>` in `Document.xml`.
struct ParsedObjectProps {
    floats: BTreeMap<String, f64>,
    strings: BTreeMap<String, String>,
    bools: BTreeMap<String, bool>,
    ints: BTreeMap<String, usize>,
    links: BTreeMap<String, String>,
    link_lists: BTreeMap<String, Vec<String>>,
    expressions: BTreeMap<String, String>,
    placement_pos: Option<[f64; 3]>,
    sketch_lines: Vec<((f64, f64), (f64, f64))>,
    sketch_circles: Vec<((f64, f64), f64)>,
}

impl ParsedObjectProps {
    fn expr_val(&self, name: &str, default: f64) -> ExprValue {
        if let Some(ex) = self.expressions.get(name) {
            return ExprValue::Expr(ex.clone());
        }
        ExprValue::Number(self.floats.get(name).copied().unwrap_or(default))
    }

    fn link(&self, name: &str) -> Option<String> {
        self.links.get(name).cloned()
    }
}

fn parse_object_properties(obj_el: &XmlElement) -> ParsedObjectProps {
    let mut out = ParsedObjectProps {
        floats: BTreeMap::new(),
        strings: BTreeMap::new(),
        bools: BTreeMap::new(),
        ints: BTreeMap::new(),
        links: BTreeMap::new(),
        link_lists: BTreeMap::new(),
        expressions: BTreeMap::new(),
        placement_pos: None,
        sketch_lines: Vec::new(),
        sketch_circles: Vec::new(),
    };

    let Some(props_el) = obj_el.child("Properties") else {
        return out;
    };

    for prop in props_el.children_named("Property") {
        let Some(name) = prop.attr("name") else {
            continue;
        };
        if let Some(fl) = prop.child("Float") {
            if let Some(v) = fl.attr("value").and_then(|s| s.parse::<f64>().ok()) {
                out.floats.insert(name.to_string(), v);
            }
        }
        if let Some(st) = prop.child("String") {
            if let Some(v) = st.attr("value") {
                out.strings.insert(name.to_string(), v.to_string());
            }
        }
        if let Some(bl) = prop.child("Bool") {
            if let Some(v) = bl.attr("value") {
                out.bools
                    .insert(name.to_string(), v.eq_ignore_ascii_case("true") || v == "1");
            }
        }
        if let Some(it) = prop.child("Integer") {
            if let Some(v) = it.attr("value").and_then(|s| s.parse::<usize>().ok()) {
                out.ints.insert(name.to_string(), v);
            }
        }
        if let Some(lk) = prop.child("Link") {
            if let Some(v) = lk.attr("value") {
                if !v.is_empty() {
                    out.links.insert(name.to_string(), v.to_string());
                }
            }
        }
        if let Some(ls) = prop.child("LinkSub") {
            if let Some(v) = ls.attr("value") {
                if !v.is_empty() {
                    out.links.insert(name.to_string(), v.to_string());
                }
            }
        }
        if let Some(ll) = prop.child("LinkList") {
            let list: Vec<String> = ll
                .children_named("Link")
                .filter_map(|l| l.attr("value").map(|s| s.to_string()))
                .filter(|s| !s.is_empty())
                .collect();
            out.link_lists.insert(name.to_string(), list);
        }
        if let Some(ee) = prop.child("ExpressionEngine") {
            for ex in ee.children_named("Expression") {
                if let (Some(path), Some(expr)) = (ex.attr("path"), ex.attr("expression")) {
                    out.expressions.insert(path.to_string(), expr.to_string());
                }
            }
        }
        if let Some(pl) = prop.child("PropertyPlacement") {
            let px = pl
                .attr("Px")
                .and_then(|s| s.parse::<f64>().ok())
                .unwrap_or(0.0);
            let py = pl
                .attr("Py")
                .and_then(|s| s.parse::<f64>().ok())
                .unwrap_or(0.0);
            let pz = pl
                .attr("Pz")
                .and_then(|s| s.parse::<f64>().ok())
                .unwrap_or(0.0);
            if px.abs() > 1e-12 || py.abs() > 1e-12 || pz.abs() > 1e-12 {
                out.placement_pos = Some([px, py, pz]);
            }
        }
        if let Some(gl) = prop.child("GeometryList") {
            for geom in gl.children_named("Geometry") {
                if let Some(seg) = geom.child("LineSegment") {
                    let sx = seg
                        .attr("StartX")
                        .and_then(|s| s.parse::<f64>().ok())
                        .unwrap_or(0.0);
                    let sy = seg
                        .attr("StartY")
                        .and_then(|s| s.parse::<f64>().ok())
                        .unwrap_or(0.0);
                    let ex = seg
                        .attr("EndX")
                        .and_then(|s| s.parse::<f64>().ok())
                        .unwrap_or(0.0);
                    let ey = seg
                        .attr("EndY")
                        .and_then(|s| s.parse::<f64>().ok())
                        .unwrap_or(0.0);
                    out.sketch_lines.push(((sx, sy), (ex, ey)));
                } else if let Some(circ) = geom.child("Circle") {
                    let cx = circ
                        .attr("CenterX")
                        .and_then(|s| s.parse::<f64>().ok())
                        .unwrap_or(0.0);
                    let cy = circ
                        .attr("CenterY")
                        .and_then(|s| s.parse::<f64>().ok())
                        .unwrap_or(0.0);
                    let r = circ
                        .attr("Radius")
                        .and_then(|s| s.parse::<f64>().ok())
                        .unwrap_or(1.0);
                    out.sketch_circles.push(((cx, cy), r));
                }
            }
        }
    }

    out
}

/// Convert native FreeCAD `<GeometryList>` line segments/circles into a `Sketch2D`.
fn sketch_from_geometry_list(props: &ParsedObjectProps) -> Sketch2D {
    let mut sk = Sketch2D::new();
    let mut pt_ids: BTreeMap<(i64, i64), String> = BTreeMap::new();
    let mut next_pt = 0usize;

    let mut intern_pt = |sk: &mut Sketch2D, x: f64, y: f64| -> String {
        let key = ((x * 1e6).round() as i64, (y * 1e6).round() as i64);
        if let Some(existing) = pt_ids.get(&key) {
            return existing.clone();
        }
        let id = format!("p{next_pt}");
        next_pt += 1;
        sk.add_point(id.clone(), x, y);
        sk.add_constraint(Constraint2D::Fixed {
            point: id.clone(),
            x,
            y,
        });
        pt_ids.insert(key, id.clone());
        id
    };

    for (idx, &((x1, y1), (x2, y2))) in props.sketch_lines.iter().enumerate() {
        let a = intern_pt(&mut sk, x1, y1);
        let b = intern_pt(&mut sk, x2, y2);
        sk.add_line(format!("l{idx}"), a, b);
    }
    for (idx, &((cx, cy), r)) in props.sketch_circles.iter().enumerate() {
        let c = intern_pt(&mut sk, cx, cy);
        sk.add_circle(format!("c{idx}"), c, r);
    }
    sk
}

/// Inspect a `.FCStd` ZIP archive without evaluating its geometry.
pub fn inspect_fcstd_bytes(bytes: &[u8]) -> CadResult<FcstdArchiveSummary> {
    let (_, summary) = read_fcstd_bytes(bytes)?;
    Ok(summary)
}

/// Inspect a `.FCStd` ZIP archive with custom security/decompression limits.
pub fn inspect_fcstd_bytes_with_limits(
    bytes: &[u8],
    limits: FcstdSecurityLimits,
) -> CadResult<FcstdArchiveSummary> {
    let (_, summary) = read_fcstd_bytes_with_limits(bytes, limits)?;
    Ok(summary)
}

/// Read a real FreeCAD `.FCStd` ZIP archive directly into a recomputable parametric `Document`
/// DAG along with archive summary metadata, enforcing default zip-bomb & path-traversal limits.
pub fn read_fcstd_bytes(bytes: &[u8]) -> CadResult<(Document, FcstdArchiveSummary)> {
    read_fcstd_bytes_with_limits(bytes, FcstdSecurityLimits::default())
}

/// Read a `.FCStd` ZIP archive with explicit zip-bomb decompression & path-traversal confinement limits.
pub fn read_fcstd_bytes_with_limits(
    bytes: &[u8],
    limits: FcstdSecurityLimits,
) -> CadResult<(Document, FcstdArchiveSummary)> {
    let cursor = Cursor::new(bytes);
    let mut archive = ZipArchive::new(cursor)
        .map_err(|e| CadError::FcstdError(format!("invalid .FCStd ZIP archive: {e}")))?;

    if archive.len() > limits.max_entries {
        return Err(CadError::FcstdError(format!(
            ".FCStd archive contains {} entries, exceeding limit {}",
            archive.len(),
            limits.max_entries
        )));
    }

    let mut entries = Vec::with_capacity(archive.len());
    let mut total_declared_bytes = 0u64;
    for i in 0..archive.len() {
        let file = archive.by_index(i).map_err(|e| {
            CadError::FcstdError(format!("failed to inspect .FCStd entry #{i}: {e}"))
        })?;
        let name = file.name().to_string();
        validate_fcstd_entry_path(&name)?;
        if file.enclosed_name().is_none() {
            return Err(CadError::FcstdError(format!(
                "path traversal rejected by enclosed_name check: `{name}`"
            )));
        }
        let uncomp = file.size();
        let comp = file.compressed_size();
        if uncomp > limits.max_entry_uncompressed_bytes {
            return Err(CadError::FcstdError(format!(
                ".FCStd entry `{name}` uncompressed size {uncomp} exceeds limit {} bytes (zip-bomb guard)",
                limits.max_entry_uncompressed_bytes
            )));
        }
        total_declared_bytes = total_declared_bytes.saturating_add(uncomp);
        if total_declared_bytes > limits.max_total_uncompressed_bytes {
            return Err(CadError::FcstdError(format!(
                ".FCStd total uncompressed size {total_declared_bytes} exceeds limit {} bytes (zip-bomb guard)",
                limits.max_total_uncompressed_bytes
            )));
        }
        if uncomp > 64 * 1024 && comp > 0 {
            let ratio = (uncomp as f64) / (comp as f64);
            if ratio > limits.max_compression_ratio {
                return Err(CadError::FcstdError(format!(
                    ".FCStd entry `{name}` compression ratio {ratio:.1}x exceeds limit {:.1}x (zip-bomb guard)",
                    limits.max_compression_ratio
                )));
            }
        }
        entries.push(name);
    }
    entries.sort();

    let has_gui_document = entries.iter().any(|e| e == "GuiDocument.xml");
    let has_embedded_mesh = entries
        .iter()
        .any(|e| e.ends_with(".stl") || e.ends_with(".brp") || e.ends_with(".step"));

    // Bounded decompression of Document.xml (never trusts header size alone)
    let doc_xml = {
        let doc_entry = archive.by_name("Document.xml").map_err(|_| {
            CadError::FcstdError(".FCStd archive is missing required Document.xml".to_string())
        })?;
        let limit = limits.max_entry_uncompressed_bytes;
        let mut buf = Vec::new();
        doc_entry
            .take(limit.saturating_add(1))
            .read_to_end(&mut buf)
            .map_err(|e| CadError::FcstdError(format!("failed to read Document.xml: {e}")))?;
        if (buf.len() as u64) > limit {
            return Err(CadError::FcstdError(format!(
                "decompressed Document.xml exceeds byte limit of {limit} bytes (zip-bomb guard)"
            )));
        }
        String::from_utf8(buf)
            .map_err(|e| CadError::FcstdError(format!("Document.xml is not valid UTF-8: {e}")))?
    };

    let root = parse_xml_root(&doc_xml)?;
    if root.tag != "Document" {
        return Err(CadError::FcstdError(format!(
            "expected root `<Document>`, found `<{}>`",
            root.tag
        )));
    }
    let schema_version = root.attr("SchemaVersion").unwrap_or("4").to_string();

    let mut doc_name = "fcstd_document".to_string();
    let mut explicit_tip: Option<String> = None;
    let mut params: BTreeMap<String, ExprValue> = BTreeMap::new();

    if let Some(props_el) = root.child("Properties") {
        for prop in props_el.children_named("Property") {
            let Some(name) = prop.attr("name") else {
                continue;
            };
            if name == "Label" {
                if let Some(v) = prop.child("String").and_then(|s| s.attr("value")) {
                    if !v.is_empty() {
                        doc_name = v.to_string();
                    }
                }
            } else if name == "Tip" {
                if let Some(v) = prop.child("String").and_then(|s| s.attr("value")) {
                    if !v.is_empty() {
                        explicit_tip = Some(v.to_string());
                    }
                }
            } else if let Some(param_name) = name.strip_prefix("Param_") {
                if let Some(v) = prop.child("String").and_then(|s| s.attr("value")) {
                    params.insert(param_name.to_string(), str_to_expr(v));
                } else if let Some(v) = prop
                    .child("Float")
                    .and_then(|f| f.attr("value"))
                    .and_then(|s| s.parse::<f64>().ok())
                {
                    params.insert(param_name.to_string(), ExprValue::Number(v));
                }
            }
        }
    }

    // Object declarations in order
    let mut obj_decls: Vec<(String, String)> = Vec::new();
    let mut object_types: BTreeMap<String, usize> = BTreeMap::new();
    if let Some(objs_el) = root.child("Objects") {
        for obj in objs_el.children_named("Object") {
            let Some(name) = obj.attr("name") else {
                continue;
            };
            let typ = obj.attr("type").unwrap_or("Unknown").to_string();
            *object_types.entry(typ.clone()).or_insert(0) += 1;
            obj_decls.push((name.to_string(), typ));
        }
    }

    // Map ObjectData by name
    let mut obj_data: BTreeMap<String, ParsedObjectProps> = BTreeMap::new();
    if let Some(data_el) = root.child("ObjectData") {
        for obj in data_el.children_named("Object") {
            if let Some(name) = obj.attr("name") {
                obj_data.insert(name.to_string(), parse_object_properties(obj));
            }
        }
    }

    let mut doc = Document::new(doc_name.clone());
    for (k, v) in params {
        doc.set_parameter(k, v)?;
    }

    let mut last_mesh_node: Option<String> = None;

    for (name, typ) in &obj_decls {
        let empty = ParsedObjectProps {
            floats: BTreeMap::new(),
            strings: BTreeMap::new(),
            bools: BTreeMap::new(),
            ints: BTreeMap::new(),
            links: BTreeMap::new(),
            link_lists: BTreeMap::new(),
            expressions: BTreeMap::new(),
            placement_pos: None,
            sketch_lines: Vec::new(),
            sketch_circles: Vec::new(),
        };
        let props = obj_data.get(name).unwrap_or(&empty);

        let mut is_mesh = true;
        let op = match typ.as_str() {
            "Part::Box" => FeatureOp::Box {
                sx: props.expr_val("Length", 10.0),
                sy: props.expr_val("Width", 10.0),
                sz: props.expr_val("Height", 10.0),
                center: props.bools.get("Centered").copied().unwrap_or(false),
            },
            "Part::Cylinder" => FeatureOp::Cylinder {
                radius: props.expr_val("Radius", 2.0),
                height: props.expr_val("Height", 10.0),
                segments: props.ints.get("Segments").copied().unwrap_or(32),
            },
            "Part::Sphere" => FeatureOp::Sphere {
                radius: props.expr_val("Radius", 5.0),
                u_segments: props.ints.get("USegments").copied().unwrap_or(32),
                v_segments: props.ints.get("VSegments").copied().unwrap_or(16),
            },
            "Part::Cone" => FeatureOp::Cone {
                r_bottom: props.expr_val("Radius1", 2.0),
                r_top: props.expr_val("Radius2", 4.0),
                height: props.expr_val("Height", 10.0),
                segments: props.ints.get("Segments").copied().unwrap_or(32),
            },
            "Part::Torus" => FeatureOp::Torus {
                major_r: props.expr_val("Radius1", 10.0),
                minor_r: props.expr_val("Radius2", 2.0),
                major_segments: props.ints.get("MajorSegments").copied().unwrap_or(32),
                minor_segments: props.ints.get("MinorSegments").copied().unwrap_or(16),
            },
            "Sketcher::SketchObject" => {
                is_mesh = false;
                let sketch = if let Some(json) = props.strings.get("SketchJson") {
                    serde_json::from_str::<Sketch2D>(json).map_err(|e| {
                        CadError::FcstdError(format!("invalid SketchJson in `{name}`: {e}"))
                    })?
                } else {
                    sketch_from_geometry_list(props)
                };
                FeatureOp::Sketch { sketch }
            }
            "PartDesign::Pad" => {
                let sketch = props.link("Profile");
                let profile = if let Some(json) = props.strings.get("InlineProfileJson") {
                    Some(serde_json::from_str(json).map_err(|e| {
                        CadError::FcstdError(format!("invalid InlineProfileJson in `{name}`: {e}"))
                    })?)
                } else {
                    None
                };
                FeatureOp::Pad {
                    sketch,
                    profile,
                    height: props.expr_val("Length", 10.0),
                    symmetric: props.bools.get("Midplane").copied().unwrap_or(false),
                    draft_angle_deg: props.expr_val("TaperAngle", 0.0),
                }
            }
            "Part::Revolution" => {
                let sketch = props.link("Source");
                let profile = if let Some(json) = props.strings.get("InlineProfileJson") {
                    Some(serde_json::from_str(json).map_err(|e| {
                        CadError::FcstdError(format!("invalid InlineProfileJson in `{name}`: {e}"))
                    })?)
                } else {
                    None
                };
                let axis = match props.strings.get("Axis").map(|s| s.as_str()).unwrap_or("z") {
                    "x" => RevolveAxis::X,
                    "y" => RevolveAxis::Y,
                    _ => RevolveAxis::Z,
                };
                FeatureOp::Revolve {
                    sketch,
                    profile,
                    axis,
                    angle_deg: props.expr_val("Angle", 360.0),
                    segments: props.ints.get("Segments").copied().unwrap_or(32),
                }
            }
            "Part::Cut" => FeatureOp::BooleanCut {
                base: props.link("Base").ok_or_else(|| {
                    CadError::FcstdError(format!("Part::Cut `{name}` missing Base"))
                })?,
                tool: props.link("Tool").ok_or_else(|| {
                    CadError::FcstdError(format!("Part::Cut `{name}` missing Tool"))
                })?,
            },
            "Part::Fuse" | "Part::MultiFuse" => {
                let (left, right) =
                    if let (Some(b), Some(t)) = (props.link("Base"), props.link("Tool")) {
                        (b, t)
                    } else if let Some(list) = props.link_lists.get("Shapes") {
                        if let (Some(a), Some(b)) = (list.first(), list.get(1)) {
                            (a.clone(), b.clone())
                        } else {
                            return Err(CadError::FcstdError(format!(
                                "Part::Fuse `{name}` requires at least 2 shapes"
                            )));
                        }
                    } else {
                        return Err(CadError::FcstdError(format!(
                            "Part::Fuse `{name}` missing Base/Tool or Shapes"
                        )));
                    };
                FeatureOp::BooleanUnion { left, right }
            }
            "Part::Common" => FeatureOp::BooleanCommon {
                left: props.link("Base").ok_or_else(|| {
                    CadError::FcstdError(format!("Part::Common `{name}` missing Base"))
                })?,
                right: props.link("Tool").ok_or_else(|| {
                    CadError::FcstdError(format!("Part::Common `{name}` missing Tool"))
                })?,
            },
            "Part::Translate" => FeatureOp::Translate {
                input: props.link("Base").ok_or_else(|| {
                    CadError::FcstdError(format!("Part::Translate `{name}` missing Base"))
                })?,
                dx: props.expr_val("Dx", 0.0),
                dy: props.expr_val("Dy", 0.0),
                dz: props.expr_val("Dz", 0.0),
            },
            "Part::Rotate" => FeatureOp::Rotate {
                input: props.link("Base").ok_or_else(|| {
                    CadError::FcstdError(format!("Part::Rotate `{name}` missing Base"))
                })?,
                axis: [
                    props.expr_val("AxisX", 0.0),
                    props.expr_val("AxisY", 0.0),
                    props.expr_val("AxisZ", 1.0),
                ],
                angle_deg: props.expr_val("Angle", 0.0),
            },
            "Part::Scale" => FeatureOp::Scale {
                input: props.link("Base").ok_or_else(|| {
                    CadError::FcstdError(format!("Part::Scale `{name}` missing Base"))
                })?,
                sx: props.expr_val("Sx", 1.0),
                sy: props.expr_val("Sy", 1.0),
                sz: props.expr_val("Sz", 1.0),
            },
            "Part::Mirroring" => FeatureOp::Mirror {
                input: props.link("Source").ok_or_else(|| {
                    CadError::FcstdError(format!("Part::Mirroring `{name}` missing Source"))
                })?,
                plane_point: [
                    props.expr_val("BaseX", 0.0),
                    props.expr_val("BaseY", 0.0),
                    props.expr_val("BaseZ", 0.0),
                ],
                plane_normal: [
                    props.expr_val("NormalX", 1.0),
                    props.expr_val("NormalY", 0.0),
                    props.expr_val("NormalZ", 0.0),
                ],
            },
            "PartDesign::LinearPattern" => FeatureOp::LinearPattern {
                input: props.link("Base").ok_or_else(|| {
                    CadError::FcstdError(format!("LinearPattern `{name}` missing Base"))
                })?,
                direction: [
                    props.expr_val("DirX", 1.0),
                    props.expr_val("DirY", 0.0),
                    props.expr_val("DirZ", 0.0),
                ],
                spacing: props.expr_val("Spacing", 10.0),
                count: props
                    .ints
                    .get("Occurrences")
                    .copied()
                    .map(ExprValue::from)
                    .unwrap_or_else(|| props.expr_val("Occurrences", 2.0)),
                fuse: props.bools.get("Fuse").copied().unwrap_or(false),
            },
            "PartDesign::PolarPattern" => FeatureOp::PolarPattern {
                input: props.link("Base").ok_or_else(|| {
                    CadError::FcstdError(format!("PolarPattern `{name}` missing Base"))
                })?,
                axis_origin: [
                    props.expr_val("OriginX", 0.0),
                    props.expr_val("OriginY", 0.0),
                    props.expr_val("OriginZ", 0.0),
                ],
                axis_dir: [
                    props.expr_val("AxisX", 0.0),
                    props.expr_val("AxisY", 0.0),
                    props.expr_val("AxisZ", 1.0),
                ],
                count: props
                    .ints
                    .get("Occurrences")
                    .copied()
                    .map(ExprValue::from)
                    .unwrap_or_else(|| props.expr_val("Occurrences", 4.0)),
                total_angle_deg: props.expr_val("Angle", 360.0),
                fuse: props.bools.get("Fuse").copied().unwrap_or(false),
            },
            "Part::Chamfer" => FeatureOp::Chamfer {
                input: props.link("Base").ok_or_else(|| {
                    CadError::FcstdError(format!("Part::Chamfer `{name}` missing Base"))
                })?,
                distance: props.expr_val("Distance", 1.0),
                edges: props
                    .strings
                    .get("Edges")
                    .map(|s| parse_edge_selector(s))
                    .unwrap_or_default(),
            },
            "Part::Fillet" => FeatureOp::Fillet {
                input: props.link("Base").ok_or_else(|| {
                    CadError::FcstdError(format!("Part::Fillet `{name}` missing Base"))
                })?,
                radius: props.expr_val("Radius", 1.0),
                segments: props.ints.get("Segments").copied().unwrap_or(8),
                edges: props
                    .strings
                    .get("Edges")
                    .map(|s| parse_edge_selector(s))
                    .unwrap_or_default(),
            },
            "Part::Loft" => {
                let json = props.strings.get("SectionsJson").ok_or_else(|| {
                    CadError::FcstdError(format!("Part::Loft `{name}` missing SectionsJson"))
                })?;
                let sections: Vec<LoftSectionSpec> = serde_json::from_str(json).map_err(|e| {
                    CadError::FcstdError(format!("invalid SectionsJson in `{name}`: {e}"))
                })?;
                FeatureOp::Loft { sections }
            }
            "Part::Thickness" => FeatureOp::Shell {
                input: props.link("Base").ok_or_else(|| {
                    CadError::FcstdError(format!("Part::Thickness `{name}` missing Base"))
                })?,
                thickness: props.expr_val("Value", 1.0),
                open_top: props.bools.get("OpenTop").copied().unwrap_or(true),
            },
            "Part::Sweep" | "PartDesign::Hole" | "Part::Helix" | "PartDesign::Thread"
            | "PartDesign::Draft" | "PartDesign::Pocket" | "PartDesign::Groove"
            | "PartDesign::Rib" | "Draft::DxfPad" | "Draft::DxfRevolve" => {
                let json = props.strings.get("FeatureJson").ok_or_else(|| {
                    CadError::FcstdError(format!("{typ} `{name}` missing FeatureJson"))
                })?;
                serde_json::from_str::<FeatureOp>(json).map_err(|e| {
                    CadError::FcstdError(format!("invalid FeatureJson in `{name}`: {e}"))
                })?
            }
            "Part::Compound" => FeatureOp::Compound {
                inputs: props.link_lists.get("Links").cloned().unwrap_or_default(),
            },
            other => {
                return Err(CadError::FcstdError(format!(
                    "unsupported FreeCAD object type `{other}` for `{name}`"
                )));
            }
        };

        // Handle non-zero native FreeCAD Placement on primitive nodes seamlessly
        if let Some([px, py, pz]) = props.placement_pos {
            let raw_id = format!("__raw_{name}");
            doc.add_feature(raw_id.clone(), op)?;
            doc.add_feature(
                name.clone(),
                FeatureOp::Translate {
                    input: raw_id,
                    dx: ExprValue::Number(px),
                    dy: ExprValue::Number(py),
                    dz: ExprValue::Number(pz),
                },
            )?;
        } else {
            doc.add_feature(name.clone(), op)?;
        }

        if is_mesh {
            last_mesh_node = Some(name.clone());
        }
    }

    if let Some(tip) = explicit_tip.or(last_mesh_node) {
        doc.set_output(tip);
    }

    let summary = FcstdArchiveSummary {
        document_name: doc_name,
        schema_version,
        object_count: obj_decls.len(),
        object_types,
        entries,
        has_gui_document,
        has_embedded_mesh,
    };

    Ok((doc, summary))
}

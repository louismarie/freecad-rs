use crate::error::{CadError, CadResult};
use crate::math::{Vec2, Vec3};
use crate::mesh::{analyze_mesh, TriangleMesh};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::ops::Sub;

/// Standard orthographic & axonometric engineering drawing projection views.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq, PartialOrd, Ord)]
#[serde(rename_all = "snake_case")]
pub enum ProjectionView {
    Top,
    Front,
    Right,
    Isometric,
}

impl ProjectionView {
    pub fn label(self) -> &'static str {
        match self {
            ProjectionView::Top => "TOP (XY)",
            ProjectionView::Front => "FRONT (XZ)",
            ProjectionView::Right => "RIGHT (YZ)",
            ProjectionView::Isometric => "ISOMETRIC",
        }
    }

    /// Returns `(right_axis, up_axis, view_dir_toward_camera)` orthonormal basis.
    fn basis(self) -> (Vec3, Vec3, Vec3) {
        match self {
            ProjectionView::Top => (
                Vec3(1.0, 0.0, 0.0),
                Vec3(0.0, 1.0, 0.0),
                Vec3(0.0, 0.0, 1.0),
            ),
            ProjectionView::Front => (
                Vec3(1.0, 0.0, 0.0),
                Vec3(0.0, 0.0, 1.0),
                Vec3(0.0, -1.0, 0.0),
            ),
            ProjectionView::Right => (
                Vec3(0.0, 1.0, 0.0),
                Vec3(0.0, 0.0, 1.0),
                Vec3(1.0, 0.0, 0.0),
            ),
            ProjectionView::Isometric => {
                let inv_sqrt3 = 1.0 / 3.0_f64.sqrt();
                let view_dir = Vec3(inv_sqrt3, -inv_sqrt3, inv_sqrt3);
                let inv_sqrt2 = 1.0 / 2.0_f64.sqrt();
                let right = Vec3(inv_sqrt2, inv_sqrt2, 0.0);
                let up = view_dir
                    .cross(right)
                    .normalized()
                    .unwrap_or(Vec3(0.0, 0.0, 1.0));
                (right, up, view_dir)
            }
        }
    }
}

/// A single projected 2D edge segment in view coordinates (mm).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct ProjectedEdge2D {
    pub start: Vec2,
    pub end: Vec2,
    pub visible: bool,
}

/// Complete 2D projection of a 3D mesh for one orthographic/isometric view.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ViewProjection {
    pub view: ProjectionView,
    pub label: String,
    pub edges: Vec<ProjectedEdge2D>,
    pub visible_count: usize,
    pub hidden_count: usize,
    pub bbox_min: Vec2,
    pub bbox_max: Vec2,
    pub width: f64,
    pub height: f64,
}

/// Configuration for SVG and DXF R12 2D technical drawing export.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DrawingOptions {
    pub title: String,
    pub views: Vec<ProjectionView>,
    pub include_hidden_lines: bool,
    pub crease_angle_deg: f64,
    pub include_dimensions: bool,
}

impl Default for DrawingOptions {
    fn default() -> Self {
        Self {
            title: "FREECAD-RS TECHNICAL DRAWING".to_string(),
            views: vec![
                ProjectionView::Top,
                ProjectionView::Front,
                ProjectionView::Right,
                ProjectionView::Isometric,
            ],
            include_hidden_lines: true,
            crease_angle_deg: 20.0,
            include_dimensions: true,
        }
    }
}

/// Validation report for exported SVG technical drawings.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct SvgValidationReport {
    pub valid: bool,
    pub visible_lines: usize,
    pub hidden_lines: usize,
    pub dimension_lines: usize,
    pub text_elements: usize,
    pub views_found: Vec<String>,
}

/// Validation report for exported AutoCAD DXF R12 technical drawings.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct DxfValidationReport {
    pub valid: bool,
    pub acad_version: String,
    pub sections: Vec<String>,
    pub layers: Vec<String>,
    pub line_count: usize,
    pub visible_line_count: usize,
    pub hidden_line_count: usize,
    pub text_count: usize,
    pub bbox_min: [f64; 2],
    pub bbox_max: [f64; 2],
}

#[derive(Clone, Copy)]
struct ProjectedTri {
    a: Vec2,
    b: Vec2,
    c: Vec2,
    za: f64,
    zb: f64,
    zc: f64,
    min_x: f64,
    max_x: f64,
    min_y: f64,
    max_y: f64,
    max_z: f64,
}

/// Check if 2D point `p` lies strictly inside projected triangle and return its interpolated depth.
fn projected_tri_depth_at(tri: &ProjectedTri, p: Vec2) -> Option<f64> {
    if p.0 < tri.min_x - 1e-9
        || p.0 > tri.max_x + 1e-9
        || p.1 < tri.min_y - 1e-9
        || p.1 > tri.max_y + 1e-9
    {
        return None;
    }
    let v0 = tri.b.sub(tri.a);
    let v1 = tri.c.sub(tri.a);
    let v2 = p.sub(tri.a);
    let det = v0.cross(v1);
    if det.abs() < 1e-12 {
        return None;
    }
    let u = v2.cross(v1) / det;
    let v = v0.cross(v2) / det;
    let w = 1.0 - u - v;
    let eps = 1e-6;
    if u > eps && v > eps && w > eps {
        Some(w * tri.za + u * tri.zb + v * tri.zc)
    } else {
        None
    }
}

/// Project a 3D `TriangleMesh` onto a single orthographic or isometric view, extracting
/// visible silhouette/crease edges and optionally hidden lines.
pub fn project_mesh_view(
    mesh: &TriangleMesh,
    view: ProjectionView,
    crease_angle_deg: f64,
    include_hidden: bool,
) -> CadResult<ViewProjection> {
    if mesh.vertices.is_empty() || mesh.triangles.is_empty() {
        return Err(CadError::InvalidGeometry(
            "cannot project empty mesh to 2D drawing".to_string(),
        ));
    }
    let (right, up, view_dir) = view.basis();
    let cos_crease = crease_angle_deg.to_radians().cos();

    let project_pt = |p: Vec3| -> (Vec2, f64) { (Vec2(p.dot(right), p.dot(up)), p.dot(view_dir)) };

    // Map undirected edge -> adjacent triangle normals
    let mut edge_faces: BTreeMap<(usize, usize), Vec<Vec3>> = BTreeMap::new();
    let mut proj_tris: Vec<ProjectedTri> = Vec::with_capacity(mesh.triangles.len());

    let mut min_x = f64::INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut max_y = f64::NEG_INFINITY;

    for v in &mesh.vertices {
        let (p2, _) = project_pt(*v);
        min_x = min_x.min(p2.0);
        min_y = min_y.min(p2.1);
        max_x = max_x.max(p2.0);
        max_y = max_y.max(p2.1);
    }

    for &[i0, i1, i2] in &mesh.triangles {
        let (Some(&a), Some(&b), Some(&c)) = (
            mesh.vertices.get(i0),
            mesh.vertices.get(i1),
            mesh.vertices.get(i2),
        ) else {
            continue;
        };
        let Some(normal) = b.sub(a).cross(c.sub(a)).normalized() else {
            continue;
        };
        for (u, v) in [(i0, i1), (i1, i2), (i2, i0)] {
            if u != v {
                edge_faces
                    .entry((u.min(v), u.max(v)))
                    .or_default()
                    .push(normal);
            }
        }
        let (pa, za) = project_pt(a);
        let (pb, zb) = project_pt(b);
        let (pc, zc) = project_pt(c);
        proj_tris.push(ProjectedTri {
            a: pa,
            b: pb,
            c: pc,
            za,
            zb,
            zc,
            min_x: pa.0.min(pb.0).min(pc.0),
            max_x: pa.0.max(pb.0).max(pc.0),
            min_y: pa.1.min(pb.1).min(pc.1),
            max_y: pa.1.max(pb.1).max(pc.1),
            max_z: za.max(zb).max(zc),
        });
    }

    // Deduplicate 2D projected edges deterministically (key = quantized sorted endpoints)
    type QuantKey = ((i64, i64), (i64, i64));
    let mut dedup: BTreeMap<QuantKey, ProjectedEdge2D> = BTreeMap::new();
    let quant =
        |p: Vec2| -> (i64, i64) { ((p.0 * 1e4).round() as i64, (p.1 * 1e4).round() as i64) };

    for ((u, v), normals) in edge_faces {
        let is_feature = match normals.as_slice() {
            [_] => true, // boundary edge
            [n0, n1] => {
                let d0 = n0.dot(view_dir);
                let d1 = n1.dot(view_dir);
                let is_silhouette = (d0 > 1e-7 && d1 <= 1e-7) || (d1 > 1e-7 && d0 <= 1e-7);
                let is_crease = n0.dot(*n1) < cos_crease;
                is_silhouette || is_crease
            }
            _ => true, // non-manifold edge
        };
        if !is_feature {
            continue;
        }

        let (Some(&p0), Some(&p1)) = (mesh.vertices.get(u), mesh.vertices.get(v)) else {
            continue;
        };
        let (q0, z0) = project_pt(p0);
        let (q1, z1) = project_pt(p1);
        if q1.sub(q0).norm() < 1e-5 {
            continue;
        }

        // Visibility test at 3 sample points along segment
        let mut occluded_samples = 0usize;
        for t in [0.25, 0.5, 0.75] {
            let sp = Vec2(q0.0 + (q1.0 - q0.0) * t, q0.1 + (q1.1 - q0.1) * t);
            let sz = z0 + (z1 - z0) * t;
            let mut occluded = false;
            for tri in &proj_tris {
                if tri.max_z <= sz + 1e-4 {
                    continue;
                }
                if let Some(tz) = projected_tri_depth_at(tri, sp) {
                    if tz > sz + 1e-4 {
                        occluded = true;
                        break;
                    }
                }
            }
            if occluded {
                occluded_samples += 1;
            }
        }
        let visible = occluded_samples < 2;
        if !visible && !include_hidden {
            continue;
        }

        let k0 = quant(q0);
        let k1 = quant(q1);
        let (key, edge) = if k0 <= k1 {
            (
                (k0, k1),
                ProjectedEdge2D {
                    start: q0,
                    end: q1,
                    visible,
                },
            )
        } else {
            (
                (k1, k0),
                ProjectedEdge2D {
                    start: q1,
                    end: q0,
                    visible,
                },
            )
        };

        // Visible edge overrides hidden edge if coincident in 2D projection
        match dedup.get_mut(&key) {
            Some(existing) => {
                if visible {
                    existing.visible = true;
                }
            }
            None => {
                dedup.insert(key, edge);
            }
        }
    }

    let edges: Vec<ProjectedEdge2D> = dedup.into_values().collect();
    let visible_count = edges.iter().filter(|e| e.visible).count();
    let hidden_count = edges.len().saturating_sub(visible_count);

    Ok(ViewProjection {
        view,
        label: view.label().to_string(),
        edges,
        visible_count,
        hidden_count,
        bbox_min: Vec2(min_x, min_y),
        bbox_max: Vec2(max_x, max_y),
        width: (max_x - min_x).max(0.0),
        height: (max_y - min_y).max(0.0),
    })
}

fn escape_xml(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}

/// Export multi-view 2D orthographic/isometric technical drawing as standalone SVG.
pub fn export_drawing_svg(mesh: &TriangleMesh, options: &DrawingOptions) -> CadResult<String> {
    if options.views.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "views".to_string(),
            reason: "at least one projection view is required".to_string(),
        });
    }
    let metrics = analyze_mesh(mesh);
    let mut projections = Vec::with_capacity(options.views.len());
    for &view in &options.views {
        projections.push(project_mesh_view(
            mesh,
            view,
            options.crease_angle_deg,
            options.include_hidden_lines,
        )?);
    }

    let cols = if projections.len() == 1 { 1 } else { 2 };
    let rows = projections.len().div_ceil(cols);
    let cell_w = 360.0;
    let cell_h = 280.0;
    let margin = 24.0;
    let title_h = 56.0;
    let svg_w = (cols as f64) * cell_w + 2.0 * margin;
    let svg_h = (rows as f64) * cell_h + 2.0 * margin + title_h;

    // Unified scale across all views so proportions match across Top/Front/Right/Iso
    let max_span = projections
        .iter()
        .map(|p| p.width.max(p.height))
        .fold(1.0_f64, f64::max);
    let usable_w = cell_w - 84.0;
    let usable_h = cell_h - 84.0;
    let scale = (usable_w.min(usable_h)) / max_span;

    let mut out = String::with_capacity(4096);
    out.push_str(&format!(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{svg_w:.1}\" height=\"{svg_h:.1}\" viewBox=\"0 0 {svg_w:.1} {svg_h:.1}\">\n"
    ));
    out.push_str("  <style>\n");
    out.push_str("    .bg { fill: #ffffff; }\n");
    out.push_str("    .border { fill: none; stroke: #222222; stroke-width: 1.5; }\n");
    out.push_str("    .cell { fill: #fafafa; stroke: #cccccc; stroke-width: 0.8; }\n");
    out.push_str("    .visible { stroke: #111111; stroke-width: 1.4; stroke-linecap: round; }\n");
    out.push_str("    .hidden { stroke: #777777; stroke-width: 0.9; stroke-dasharray: 4 3; stroke-linecap: round; }\n");
    out.push_str("    .dim { stroke: #0055aa; stroke-width: 0.8; }\n");
    out.push_str("    .label { font-family: monospace; font-size: 11px; fill: #111111; }\n");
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

    for (idx, proj) in projections.iter().enumerate() {
        let col = idx % cols;
        let row = idx / cols;
        let cx = margin + (col as f64) * cell_w;
        let cy = margin + (row as f64) * cell_h;

        out.push_str(&format!(
            "  <g data-view=\"{}\">\n",
            escape_xml(&proj.label)
        ));
        out.push_str(&format!(
            "    <rect class=\"cell\" x=\"{cx:.1}\" y=\"{cy:.1}\" width=\"{cell_w:.1}\" height=\"{cell_h:.1}\"/>\n"
        ));
        out.push_str(&format!(
            "    <text class=\"label\" x=\"{:.1}\" y=\"{:.1}\">{}</text>\n",
            cx + 10.0,
            cy + 18.0,
            escape_xml(&proj.label)
        ));

        let mid_x = 0.5 * (proj.bbox_min.0 + proj.bbox_max.0);
        let mid_y = 0.5 * (proj.bbox_min.1 + proj.bbox_max.1);
        let center_sx = cx + cell_w * 0.5;
        let center_sy = cy + cell_h * 0.5 + 4.0;

        let map_pt = |p: Vec2| -> (f64, f64) {
            (
                center_sx + (p.0 - mid_x) * scale,
                center_sy - (p.1 - mid_y) * scale,
            )
        };

        // Emit hidden edges first, then visible edges on top
        for e in proj.edges.iter().filter(|e| !e.visible) {
            let (x1, y1) = map_pt(e.start);
            let (x2, y2) = map_pt(e.end);
            out.push_str(&format!(
                "    <line class=\"hidden\" x1=\"{x1:.2}\" y1=\"{y1:.2}\" x2=\"{x2:.2}\" y2=\"{y2:.2}\"/>\n"
            ));
        }
        for e in proj.edges.iter().filter(|e| e.visible) {
            let (x1, y1) = map_pt(e.start);
            let (x2, y2) = map_pt(e.end);
            out.push_str(&format!(
                "    <line class=\"visible\" x1=\"{x1:.2}\" y1=\"{y1:.2}\" x2=\"{x2:.2}\" y2=\"{y2:.2}\"/>\n"
            ));
        }

        if options.include_dimensions {
            let (lx, by) = map_pt(Vec2(proj.bbox_min.0, proj.bbox_min.1));
            let (rx, ty) = map_pt(Vec2(proj.bbox_max.0, proj.bbox_max.1));
            let dim_y = by + 16.0;
            out.push_str(&format!(
                "    <line class=\"dim\" x1=\"{lx:.2}\" y1=\"{dim_y:.2}\" x2=\"{rx:.2}\" y2=\"{dim_y:.2}\"/>\n"
            ));
            out.push_str(&format!(
                "    <text class=\"dimtext\" x=\"{:.2}\" y=\"{:.2}\" text-anchor=\"middle\">{:.2} mm</text>\n",
                0.5 * (lx + rx),
                dim_y + 12.0,
                proj.width
            ));
            let dim_x = rx + 16.0;
            out.push_str(&format!(
                "    <line class=\"dim\" x1=\"{dim_x:.2}\" y1=\"{ty:.2}\" x2=\"{dim_x:.2}\" y2=\"{by:.2}\"/>\n"
            ));
            out.push_str(&format!(
                "    <text class=\"dimtext\" x=\"{:.2}\" y=\"{:.2}\">{:.2} mm</text>\n",
                dim_x + 4.0,
                0.5 * (ty + by) + 3.0,
                proj.height
            ));
        }

        out.push_str("  </g>\n");
    }

    // Engineering title block
    let tb_y = margin + (rows as f64) * cell_h;
    let dx = metrics.bbox_max[0] - metrics.bbox_min[0];
    let dy = metrics.bbox_max[1] - metrics.bbox_min[1];
    let dz = metrics.bbox_max[2] - metrics.bbox_min[2];
    out.push_str(&format!(
        "  <rect class=\"border\" x=\"{margin:.1}\" y=\"{tb_y:.1}\" width=\"{:.1}\" height=\"{title_h:.1}\"/>\n",
        svg_w - 2.0 * margin
    ));
    out.push_str(&format!(
        "  <text class=\"label\" x=\"{:.1}\" y=\"{:.1}\">TITLE: {} | SCALE: {:.3}:1 | UNITS: mm</text>\n",
        margin + 10.0,
        tb_y + 20.0,
        escape_xml(&options.title),
        scale
    ));
    out.push_str(&format!(
        "  <text class=\"label\" x=\"{:.1}\" y=\"{:.1}\">ENVELOPE: {:.2} x {:.2} x {:.2} mm | VOLUME: {:.2} mm^3 | AREA: {:.2} mm^2</text>\n",
        margin + 10.0,
        tb_y + 40.0,
        dx,
        dy,
        dz,
        metrics.volume,
        metrics.surface_area
    ));
    out.push_str("</svg>\n");
    Ok(out)
}

/// Export multi-view 2D orthographic/isometric technical drawing as AutoCAD DXF R12 (`AC1009`).
pub fn export_drawing_dxf(mesh: &TriangleMesh, options: &DrawingOptions) -> CadResult<String> {
    if options.views.is_empty() {
        return Err(CadError::InvalidParameter {
            name: "views".to_string(),
            reason: "at least one projection view is required".to_string(),
        });
    }
    let mut projections = Vec::with_capacity(options.views.len());
    for &view in &options.views {
        projections.push(project_mesh_view(
            mesh,
            view,
            options.crease_angle_deg,
            options.include_hidden_lines,
        )?);
    }

    let max_w = projections.iter().map(|p| p.width).fold(10.0_f64, f64::max);
    let max_h = projections
        .iter()
        .map(|p| p.height)
        .fold(10.0_f64, f64::max);
    let pad = max_w.max(max_h) * 0.4 + 10.0;
    let step_x = max_w + pad;
    let step_y = max_h + pad;
    let cols = if projections.len() == 1 { 1 } else { 2 };

    // Collect laid-out entities first so we can write accurate $EXTMIN / $EXTMAX in HEADER
    struct DxfLine {
        layer: &'static str,
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
    }
    struct DxfText {
        layer: &'static str,
        x: f64,
        y: f64,
        height: f64,
        text: String,
    }

    let mut lines: Vec<DxfLine> = Vec::new();
    let mut texts: Vec<DxfText> = Vec::new();
    let mut ext_min = [f64::INFINITY; 2];
    let mut ext_max = [f64::NEG_INFINITY; 2];

    let mut update_ext = |x: f64, y: f64| {
        ext_min[0] = ext_min[0].min(x);
        ext_min[1] = ext_min[1].min(y);
        ext_max[0] = ext_max[0].max(x);
        ext_max[1] = ext_max[1].max(y);
    };

    let text_h = (max_w.max(max_h) * 0.06).clamp(1.5, 10.0);

    for (idx, proj) in projections.iter().enumerate() {
        let col = idx % cols;
        let row = idx / cols;
        let ox = (col as f64) * step_x - proj.bbox_min.0;
        let oy = -((row as f64) * step_y) - proj.bbox_min.1;

        for e in &proj.edges {
            let x1 = e.start.0 + ox;
            let y1 = e.start.1 + oy;
            let x2 = e.end.0 + ox;
            let y2 = e.end.1 + oy;
            update_ext(x1, y1);
            update_ext(x2, y2);
            lines.push(DxfLine {
                layer: if e.visible { "VISIBLE" } else { "HIDDEN" },
                x1,
                y1,
                x2,
                y2,
            });
        }

        texts.push(DxfText {
            layer: "TITLE",
            x: (col as f64) * step_x,
            y: -((row as f64) * step_y) + proj.height + text_h * 1.4,
            height: text_h,
            text: proj.label.clone(),
        });

        if options.include_dimensions {
            let dim_y = -((row as f64) * step_y) - text_h * 1.8;
            let x0 = (col as f64) * step_x;
            let x1 = x0 + proj.width;
            update_ext(x0, dim_y);
            update_ext(x1, dim_y);
            lines.push(DxfLine {
                layer: "DIMENSIONS",
                x1: x0,
                y1: dim_y,
                x2: x1,
                y2: dim_y,
            });
            texts.push(DxfText {
                layer: "DIMENSIONS",
                x: x0 + proj.width * 0.35,
                y: dim_y - text_h * 1.2,
                height: text_h * 0.85,
                text: format!("{:.2} mm", proj.width),
            });
        }
    }

    if !ext_min[0].is_finite() {
        ext_min = [0.0, 0.0];
        ext_max = [0.0, 0.0];
    }

    let mut out = String::with_capacity(lines.len() * 96 + 1024);
    // HEADER
    out.push_str("0\nSECTION\n2\nHEADER\n");
    out.push_str("9\n$ACADVER\n1\nAC1009\n");
    out.push_str("9\n$INSUNITS\n70\n4\n");
    out.push_str(&format!(
        "9\n$EXTMIN\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n",
        ext_min[0], ext_min[1]
    ));
    out.push_str(&format!(
        "9\n$EXTMAX\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n",
        ext_max[0], ext_max[1]
    ));
    out.push_str("0\nENDSEC\n");

    // TABLES (LAYER definitions)
    out.push_str("0\nSECTION\n2\nTABLES\n");
    out.push_str("0\nTABLE\n2\nLAYER\n70\n4\n");
    for (name, color, ltype) in [
        ("VISIBLE", 7, "CONTINUOUS"),
        ("HIDDEN", 8, "DASHED"),
        ("DIMENSIONS", 5, "CONTINUOUS"),
        ("TITLE", 7, "CONTINUOUS"),
    ] {
        out.push_str(&format!(
            "0\nLAYER\n2\n{name}\n70\n0\n62\n{color}\n6\n{ltype}\n"
        ));
    }
    out.push_str("0\nENDTAB\n0\nENDSEC\n");

    // ENTITIES
    out.push_str("0\nSECTION\n2\nENTITIES\n");
    for l in &lines {
        out.push_str(&format!(
            "0\nLINE\n8\n{}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0\n",
            l.layer, l.x1, l.y1, l.x2, l.y2
        ));
    }
    for t in &texts {
        out.push_str(&format!(
            "0\nTEXT\n8\n{}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n{:.4}\n1\n{}\n",
            t.layer,
            t.x,
            t.y,
            t.height,
            t.text.replace(['\r', '\n'], " ")
        ));
    }
    out.push_str("0\nENDSEC\n0\nEOF\n");
    Ok(out)
}

/// Structurally validate an exported SVG technical drawing.
pub fn validate_svg_drawing(svg: &str) -> CadResult<SvgValidationReport> {
    let has_open = svg.contains("<svg ") && svg.contains("http://www.w3.org/2000/svg");
    let has_close = svg.contains("</svg>");
    let visible_lines = svg.matches("class=\"visible\"").count();
    let hidden_lines = svg.matches("class=\"hidden\"").count();
    let dimension_lines = svg.matches("class=\"dim\"").count();
    let text_elements = svg.matches("<text ").count();

    let mut views_found = Vec::new();
    let mut rest = svg;
    while let Some(pos) = rest.find("data-view=\"") {
        let after = rest.get(pos + 11..).unwrap_or("");
        if let Some(end) = after.find('"') {
            if let Some(name) = after.get(..end) {
                views_found.push(name.to_string());
            }
            rest = after.get(end + 1..).unwrap_or("");
        } else {
            break;
        }
    }

    let valid = has_open && has_close && visible_lines > 0 && !views_found.is_empty();
    Ok(SvgValidationReport {
        valid,
        visible_lines,
        hidden_lines,
        dimension_lines,
        text_elements,
        views_found,
    })
}

/// Structurally parse and validate an AutoCAD DXF R12 (`AC1009`) file.
pub fn validate_dxf_r12(dxf: &str) -> CadResult<DxfValidationReport> {
    let raw_lines: Vec<&str> = dxf.lines().map(|l| l.trim()).collect();
    if raw_lines.len() < 4 || !raw_lines.len().is_multiple_of(2) {
        return Err(CadError::IoError(
            "DXF file must contain even number of group-code/value line pairs".to_string(),
        ));
    }

    let mut acad_version = String::new();
    let mut sections: Vec<String> = Vec::new();
    let mut layers: Vec<String> = Vec::new();
    let mut line_count = 0usize;
    let mut visible_line_count = 0usize;
    let mut hidden_line_count = 0usize;
    let mut text_count = 0usize;
    let mut bbox_min = [f64::INFINITY; 2];
    let mut bbox_max = [f64::NEG_INFINITY; 2];
    let mut saw_eof = false;
    let mut in_section = false;
    let mut current_section = String::new();
    let mut in_entity = String::new();
    let mut expect_acadver = false;

    let mut idx = 0usize;
    while idx + 1 < raw_lines.len() {
        let code_str = raw_lines.get(idx).copied().unwrap_or("");
        let val = raw_lines.get(idx + 1).copied().unwrap_or("");
        let code: i32 = code_str.parse().map_err(|_| {
            CadError::IoError(format!(
                "invalid DXF group code `{code_str}` at line {}",
                idx + 1
            ))
        })?;
        idx += 2;

        if expect_acadver && code == 1 {
            acad_version = val.to_string();
            expect_acadver = false;
            continue;
        }

        match code {
            0 => {
                in_entity.clear();
                match val {
                    "SECTION" => in_section = true,
                    "ENDSEC" => {
                        in_section = false;
                        current_section.clear();
                    }
                    "EOF" => saw_eof = true,
                    "LAYER" => in_entity = "LAYER".to_string(),
                    "LINE" => {
                        in_entity = "LINE".to_string();
                        line_count += 1;
                    }
                    "TEXT" => {
                        in_entity = "TEXT".to_string();
                        text_count += 1;
                    }
                    _ => {}
                }
            }
            2 => {
                if in_section && current_section.is_empty() {
                    current_section = val.to_string();
                    sections.push(val.to_string());
                } else if in_entity == "LAYER" {
                    layers.push(val.to_string());
                }
            }
            9 if val == "$ACADVER" => {
                expect_acadver = true;
            }
            8 if in_entity == "LINE" => {
                if val == "VISIBLE" {
                    visible_line_count += 1;
                } else if val == "HIDDEN" {
                    hidden_line_count += 1;
                }
            }
            10 | 11 if in_entity == "LINE" => {
                if let Ok(x) = val.parse::<f64>() {
                    if x.is_finite() {
                        bbox_min[0] = bbox_min[0].min(x);
                        bbox_max[0] = bbox_max[0].max(x);
                    }
                }
            }
            20 | 21 if in_entity == "LINE" => {
                if let Ok(y) = val.parse::<f64>() {
                    if y.is_finite() {
                        bbox_min[1] = bbox_min[1].min(y);
                        bbox_max[1] = bbox_max[1].max(y);
                    }
                }
            }
            _ => {}
        }
    }

    if !bbox_min[0].is_finite() {
        bbox_min = [0.0, 0.0];
        bbox_max = [0.0, 0.0];
    }

    let valid = saw_eof
        && !in_section
        && acad_version == "AC1009"
        && sections.iter().any(|s| s == "HEADER")
        && sections.iter().any(|s| s == "TABLES")
        && sections.iter().any(|s| s == "ENTITIES")
        && line_count > 0;

    Ok(DxfValidationReport {
        valid,
        acad_version,
        sections,
        layers,
        line_count,
        visible_line_count,
        hidden_line_count,
        text_count,
        bbox_min,
        bbox_max,
    })
}

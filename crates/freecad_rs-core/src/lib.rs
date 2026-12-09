#![forbid(unsafe_code)]

pub mod csg;
pub mod dag;
pub mod drawing;
pub mod error;
pub mod fcstd;
pub mod features;
pub mod io;
pub mod math;
pub mod mesh;
pub mod primitives;
pub mod sketch;
pub mod step;

// Top-level re-exports for ergonomic API and backwards compatibility
pub use csg::{csg_common, csg_cut, csg_union};
pub use dag::{
    Document, DocumentSpec, ExprValue, FeatureNode, FeatureOp, LoftSectionSpec, NodeOutput,
    RecomputeReport,
};
pub use drawing::{
    export_drawing_dxf, export_drawing_svg, project_mesh_view, validate_dxf_r12,
    validate_svg_drawing, DrawingOptions, DxfValidationReport, ProjectedEdge2D, ProjectionView,
    SvgValidationReport, ViewProjection,
};
pub use error::{CadError, CadResult};
pub use fcstd::{
    inspect_fcstd_bytes, pack_fcstd_xml, read_fcstd_bytes, write_fcstd_bytes, FcstdArchiveSummary,
};
pub use features::{
    chamfer_box, chamfer_box_analytical_volume, chamfer_mesh, chamfer_polygon_2d, fillet_box,
    fillet_box_analytical_volume, fillet_mesh, fillet_polygon_2d, loft_sections, polar_pattern,
    shell_box, shell_mesh, EdgeSelector,
};
pub use io::{
    parse_step_summary, read_obj, read_stl_ascii, read_stl_auto, read_stl_binary, write_obj,
    write_step_summary, write_stl_ascii, write_stl_binary, StepSummary,
};
pub use math::{polygon_signed_area_2d, triangulate_polygon_2d, Vec2, Vec3};
pub use mesh::{
    analyze_mesh, compact_mesh, diff_meshes, hausdorff_distance, resolve_t_junctions,
    weld_vertices, MeshDiffReport, MeshMetrics, TriangleMesh,
};
pub use primitives::{
    linear_pattern, make_box, make_cone, make_cylinder, make_sphere, make_torus, mirror_mesh,
    pad_polygon, revolve_profile, rotate_mesh, scale_mesh, translate_mesh, try_make_box,
    try_make_cylinder, RevolveAxis,
};
pub use sketch::{
    Constraint2D, DofStatus, Sketch2D, SketchArc, SketchCircle, SketchLine, SketchPoint,
    SketchRectangle, SolvedSketch,
};
pub use step::{
    export_step, export_step_ap214, export_step_ap242, import_step_mesh, parse_and_validate_step,
    StepExportOptions, StepSchema, StepValidationReport,
};

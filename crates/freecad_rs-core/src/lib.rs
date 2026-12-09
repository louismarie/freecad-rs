#![forbid(unsafe_code)]

pub mod csg;
pub mod dag;
pub mod error;
pub mod io;
pub mod math;
pub mod mesh;
pub mod primitives;
pub mod sketch;

// Top-level re-exports for ergonomic API and backwards compatibility
pub use csg::{csg_common, csg_cut, csg_union};
pub use dag::{
    Document, DocumentSpec, ExprValue, FeatureNode, FeatureOp, NodeOutput, RecomputeReport,
};
pub use error::{CadError, CadResult};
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

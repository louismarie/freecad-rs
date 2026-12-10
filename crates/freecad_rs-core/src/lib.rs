#![forbid(unsafe_code)]

pub mod arch;
pub mod assembly;
pub mod cam;
pub mod csg;
pub mod dag;
pub mod drawing;
pub mod drives;
pub mod dxf;
pub mod enclosure;
pub mod error;
pub mod fcstd;
pub mod fea;
pub mod features;
pub mod flange;
pub mod frame_fea;
pub mod geartrain;
pub mod gltf;
pub mod iges;
pub mod io;
pub mod kinematics;
pub mod laminate;
pub mod math;
pub mod mesh;
pub mod mesh_repair;
pub mod modal;
pub mod nest;
pub mod nurbs;
pub mod piping;
pub mod plane_fea;
pub mod primitives;
pub mod section;
pub mod sheetmetal;
pub mod sketch;
pub mod slicer;
pub mod spreadsheet;
pub mod spring;
pub mod standards;
pub mod step;
pub mod stress;
pub mod surface_cam;
pub mod thermal;
pub mod tolerance;

// Top-level re-exports for ergonomic API and backwards compatibility
pub use arch::{
    build_arch_building, export_arch_floorplan_dxf, export_arch_floorplan_svg, ArchBomReport,
    ArchBuildResult, ArchBuildingSpec, ArchOpeningKind, ArchOpeningSpec, ArchRoofTrussSpec,
    ArchRoomLabel, ArchSlabSpec, ArchStairsSpec, ArchWallSpec, BuiltStairsMetrics, BuiltWallPlan,
    MAX_ARCH_OPENINGS, MAX_ARCH_TRUSSES, MAX_ARCH_WALLS,
};
pub use assembly::{
    export_bom_csv, export_bom_json, export_bom_markdown, export_exploded_glb, export_exploded_svg,
    Assembly, AssemblyBomReport, AssemblyCheckReport, AssemblyPart, AssemblyPartSpec, AssemblySpec,
    BomLineItem, ExplodedAssembly, InterferencePair, Mate, MateResidualReport, SolvedPartReport,
    Transform3D,
};
pub use cam::{
    cam_job_from_mesh, eval_cam_motion_law, eval_disk_cam_at_angle, export_cam_svg,
    export_disk_cam_dxf, export_disk_cam_svg, generate_cam_toolpaths, min_dist_to_polygon_edges,
    point_in_polygon_2d, synthesize_disk_cam, CamBoundaryContinuity, CamFollowerKind, CamJobSpec,
    CamKinematicSample, CamMotionLaw, CamMotionSegment, CamMoveKind, CamOperation,
    CamOperationSummary, CamResult, CamSegment, CamToolParams, DiskCamReport, DiskCamResult,
    DiskCamSpec, HoldingTabs, ProfileSide, DEFAULT_MAX_PRESSURE_ANGLE_DEG, MAX_CAM_POCKET_RINGS,
    MAX_CAM_SAMPLES, MAX_CAM_SEGMENTS, MAX_CAM_Z_PASSES,
};
pub use csg::{csg_common, csg_cut, csg_union};
pub use dag::{
    Document, DocumentSpec, ExprValue, FeatureNode, FeatureOp, LoftSectionSpec, NodeOutput,
    RecomputeReport,
};
pub use drawing::{
    export_drawing_dxf, export_drawing_svg, project_mesh_view, project_mesh_views,
    validate_dxf_r12, validate_svg_drawing, DrawingOptions, DxfValidationReport, ProjectedEdge2D,
    ProjectionView, SvgValidationReport, ViewProjection,
};
pub use drives::{
    build_internal_ring_gear_mesh, check_planetary_constraints, exact_open_belt_pitch_length,
    solve_open_belt_center_distance, synthesize_belt_drive, synthesize_planetary_drive,
    BeltDriveReport, BeltDriveResult, BeltDriveSpec, BeltKind, BeltLengthSpec,
    PlanetPlacementReport, PlanetaryConstraintCheck, PlanetaryDriveMode, PlanetaryDriveReport,
    PlanetaryDriveResult, PlanetaryDriveSpec, MAX_BELT_COUNT, MAX_PLANET_COUNT,
};
pub use dxf::{
    dxf_to_pad, dxf_to_revolve, dxf_to_sketch, import_dxf_2d, DxfDocument2D, DxfEntity2D,
    DxfImportOptions, DxfLoopProfile,
};
pub use enclosure::{
    build_sheet_metal_enclosure, export_enclosure_flat_dxf, EnclosureBuildResult,
    EnclosureSummaryReport, FlatCircleCutout2D, FlatRectCutout2D, SheetMetalEnclosureSpec,
};
pub use error::{CadError, CadResult};
pub use fcstd::{
    inspect_fcstd_bytes, inspect_fcstd_bytes_with_limits, pack_fcstd_xml, read_fcstd_bytes,
    read_fcstd_bytes_with_limits, write_fcstd_bytes, FcstdArchiveSummary, FcstdSecurityLimits,
};
pub use fea::{
    solve_fea_model, FeaAnalysisType, FeaElement, FeaEquilibriumReport, FeaMemberResult,
    FeaModelSpec, FeaNodalLoad, FeaNode, FeaNodeResult, FeaSolutionReport, FeaSolverMethod,
    FeaSupport, MemberForceState, MAX_FEA_DOFS, MAX_FEA_ELEMENTS, MAX_FEA_NODES,
};
pub use features::{
    chamfer_box, chamfer_box_analytical_volume, chamfer_mesh, chamfer_polygon_2d,
    draft_box_analytical_volume, draft_mesh, fillet_box, fillet_box_analytical_volume, fillet_mesh,
    fillet_polygon_2d, groove_mesh, helix_arc_length, helix_sweep, hole_analytical_volume,
    hole_mesh, iso_metric_thread_analytical_volume, iso_metric_thread_radii, loft_sections,
    make_iso_metric_thread, offset_polygon_2d, pad_polygon_draft, pocket_mesh, polar_pattern,
    rib_mesh, shell_box, shell_mesh, sweep_profile_along_nurbs, sweep_profile_along_points,
    EdgeSelector, HelixSpec, HoleHead, HoleSpec, SweepFrameMode, ThreadSpec,
};
pub use flange::{
    design_bolted_flange, iso_bolt_tensile_stress_area, BoltedFlangeReport, BoltedFlangeResult,
    BoltedFlangeSpec, GasketSpec, MAX_FLANGE_BOLTS,
};
pub use frame_fea::{
    frame_rotation_matrix_12x12, global_frame_stiffness_12x12, local_frame_stiffness_12x12,
    solve_frame_fea, uniform_load_equivalent_nodal_12, FrameBeamElement, FrameDistributedLoad,
    FrameElementResult, FrameElementStation, FrameEquilibriumReport, FrameFeaModelSpec,
    FrameFeaSolutionReport, FrameNodalLoad, FrameNode, FrameNodeResult, FrameSectionProperties,
    FrameSupport, LoadCoordSystem, DEFAULT_FRAME_STATIONS, MAX_FRAME_DOFS, MAX_FRAME_ELEMENTS,
    MAX_FRAME_NODES,
};
pub use geartrain::{
    lewis_form_factor, synthesize_compound_gear_train, CompoundGearStageSpec,
    CompoundGearTrainReport, CompoundGearTrainResult, CompoundGearTrainSpec, CompoundStageReport,
    GearStageKind, MAX_GEAR_TRAIN_STAGES, MIN_CONTACT_RATIO_RECOMMENDED,
};
pub use gltf::{
    read_3mf_bytes, read_glb, read_gltf, write_3mf_bytes, write_glb, write_gltf,
    GltfValidationReport, ThreeMfSummary,
};
pub use iges::{
    export_iges, iges_to_pad, parse_iges, IgesDocument, IgesEntity, IgesExportEntity,
    IgesExportSpec, IgesGlobalHeader, IgesTransformMatrix, MAX_IGES_BYTES, MAX_IGES_ENTITIES,
    MAX_IGES_LINES, MAX_IGES_PARAMS_PER_ENTITY, MAX_IGES_TRANSFORM_DEPTH,
};
pub use io::{
    parse_step_summary, read_obj, read_stl_ascii, read_stl_auto, read_stl_binary, write_obj,
    write_step_summary, write_stl_ascii, write_stl_binary, StepSummary,
};
pub use kinematics::{
    solve_gear_train, solve_planetary_gearbox, ForwardKinematicsResult, FourBarAssemblyMode,
    FourBarClassification, FourBarLinkage, FourBarPose, FourBarSweepReport, GearStageReport,
    GearStageSpec, GearTrainReport, GearTrainSpec, GrashofClass, IkOptions, IkSolution, JointKind,
    KinematicChain, KinematicJoint, PlanetaryGearboxReport, PlanetaryGearboxSpec, PlanetaryMode,
    SliderCrankMechanism, SliderCrankReport, SliderCrankState, WorkspaceReachReport,
};
pub use laminate::{
    build_laminate_plate_mesh, evaluate_ply_failure, orthotropic_reduced_stiffness_q,
    parse_layup_code, rotated_reduced_stiffness_q_bar, solve_laminate, strain_transform_matrix,
    stress_transform_matrix, CompositeMaterialPreset, FailureMode, LaminateLoads, LaminatePlySpec,
    LaminateReport, LaminateSpec, OrthotropicPlyMaterial, PlyFailureEvaluation, PlyStressReport,
    PlySurface, DEFAULT_TSAI_WU_F12_STAR, MAX_LAMINATE_PLIES,
};
pub use math::{polygon_signed_area_2d, triangulate_polygon_2d, Vec2, Vec3};
pub use mesh::{
    analyze_mesh, compact_mesh, compute_mass_properties, decimate_mesh_clustering,
    decimate_mesh_qem, decimate_mesh_qem_target, diagnose_mesh, diff_meshes, hausdorff_distance,
    repair_mesh, resolve_t_junctions, subdivide_loop, weld_vertices, DecimationReport,
    MassProperties, MeshDiagnostics, MeshDiffReport, MeshMetrics, MeshRepairReport,
    SubdivisionReport, TriangleMesh, MAX_SUBDIV_ITERATIONS, MAX_SUBDIV_TRIANGLES,
};
pub use mesh_repair::{
    heal_mesh, heal_mesh_default, DetectedHoleLoop, HoleFillStrategy, MeshHealOptions,
    MeshHealingReport, DEFAULT_MAX_HOLE_EDGES, DEFAULT_MIN_AREA_EPS, DEFAULT_WELD_TOL,
    MAX_REPAIR_HOLE_EDGES,
};
pub use modal::{
    analytical_beam_natural_frequencies, solve_beam_modal, solve_fea_modal, solve_modal_matrices,
    solve_spring_mass_modal, BeamLumpedMass, BeamMassFormulation, BeamModalBoundary, BeamModalSpec,
    FeaModalSpec, FeaNodalMass, ModalMode, ModalSolutionReport, SpringConnection,
    SpringMassModalSpec, MAX_MODAL_BEAM_ELEMENTS, MAX_MODAL_DOFS,
};
pub use nest::{
    export_nest_dxf, export_nest_svg, nest_parts, NestHeuristic, NestJobSpec, NestPartSpec,
    NestReport, NestedSheet, PlacedNestPart, RotationPolicy, StockSheetPreset, StockSheetSpec,
    MAX_NEST_INSTANCES, MAX_NEST_PART_VERTICES, MAX_NEST_SHEETS,
};
pub use nurbs::{
    clamped_uniform_knots, cox_de_boor_basis, cox_de_boor_basis_ders, find_knot_span,
    validate_knot_vector, NurbsCurve, NurbsSurface,
};
pub use piping::{
    colebrook_white_friction_factor, darcy_friction_factor, solve_pipe_network, solve_pipe_run,
    FlowRegime, FluidPreset, FluidProperties, PipeBranchSpec, PipeFittingKind, PipeFittingSpec,
    PipeMaterial, PipeNetworkReport, PipeNetworkResult, PipeNetworkSpec, PipeNetworkTopology,
    PipeRunReport, PipeRunResult, PipeRunSpec, MAX_PIPE_BRANCHES, MAX_PIPE_CIRC_SEGMENTS,
    MAX_PIPE_WAYPOINTS, STANDARD_GRAVITY_M_S2,
};
pub use plane_fea::{
    constitutive_matrix_2d, cst_element_stiffness, cst_strain_displacement_matrix,
    export_plane_fea_svg, generate_notched_plate_mesh, generate_plate_with_hole_mesh,
    generate_quarter_plate_with_hole_mesh, generate_rect_plate_mesh, solve_plane_fea,
    von_mises_color_hex, DiagonalPattern, PlaneAnalysisMode, PlaneCstElement,
    PlaneCstElementResult, PlaneEdgeTraction, PlaneEquilibriumReport, PlaneFeaModelSpec,
    PlaneFeaNode, PlaneFeaNodeResult, PlaneFeaSolutionReport, PlaneMesh2D, PlaneNodalLoad,
    PlaneSupport, PlaneSvgOptions, MAX_PLANE_FEA_DOFS, MAX_PLANE_FEA_ELEMENTS, MAX_PLANE_FEA_NODES,
};
pub use primitives::{
    linear_pattern, make_box, make_cone, make_cylinder, make_sphere, make_torus, mirror_mesh,
    pad_polygon, revolve_profile, rotate_mesh, scale_mesh, translate_mesh, try_make_box,
    try_make_cylinder, RevolveAxis,
};
pub use section::{
    analyze_cross_section_loops, analyze_mesh_section, export_section_svg, CrossSectionProperties,
    SectionPlane,
};
pub use sheetmetal::{
    bend_allowance, bend_deduction, bend_sector_analytical_volume, build_sheet_metal,
    export_flat_pattern_dxf, export_flat_pattern_svg, outside_setback, BaseWall, BendDirection,
    BendLine2D, BendMetrics, FlangeSpec, FlatPattern2D, SheetMetalBuildResult, SheetMetalPart,
    WallEdge,
};
pub use sketch::{
    Constraint2D, DofStatus, Sketch2D, SketchArc, SketchCircle, SketchLine, SketchPoint,
    SketchRectangle, SolvedSketch,
};
pub use slicer::{
    generate_gcode, slice_mesh, slice_mesh_at_z, PrintEstimate, SliceContour, SliceLayer,
    SliceOptions, SliceResult, MAX_SLICE_LAYERS,
};
pub use spreadsheet::{
    collect_expr_identifiers, eval_expression, resolve_parameter_graph, unit_multiplier,
    Spreadsheet, SpreadsheetCell, VarSet, MAX_EXPR_DEPTH, MAX_EXPR_LENGTH,
};
pub use spring::{
    bergstrasser_factor, compression_spring_rate, design_compression_spring, design_torsion_spring,
    spring_index, torsion_inner_factor, wahl_factor, CompressionEndStyle, CompressionSpringReport,
    CompressionSpringResult, CompressionSpringSpec, SpringEndCondition, SpringMaterialPreset,
    SpringMaterialSpec, TorsionSpringReport, TorsionSpringResult, TorsionSpringSpec,
    MAX_SPRING_COILS, MIN_SPRING_INDEX,
};
pub use standards::{
    analyze_gear_mesh_pair, count_mesh_triangle_collisions, din625_bearing_row,
    iso_metric_size_row, make_din625_ball_bearing, make_iso4017_hex_bolt, make_iso4032_hex_nut,
    make_iso7089_washer, Din625BearingMetrics, Din625BearingResult, Din625BearingRow,
    Din625BearingSpec, GearPairMeshReport, InvoluteGearMetrics, InvoluteGearResult,
    InvoluteGearSpec, Iso4017HexBoltMetrics, Iso4017HexBoltSpec, Iso4032HexNutMetrics,
    Iso4032HexNutSpec, Iso7089WasherMetrics, Iso7089WasherSpec, IsoMetricSizeRow,
};
pub use step::{
    export_step, export_step_ap214, export_step_ap242, export_step_ap242_analytical_cone_frustum,
    export_step_ap242_analytical_cylinder, export_step_ap242_analytical_sphere,
    export_step_ap242_analytical_torus, export_step_ap242_bspline_surface,
    export_step_ap242_with_pmi, export_step_with_pmi, extract_step_pmi, import_step_mesh,
    import_step_mesh_with_options, parse_and_validate_step, parse_and_validate_step_with_options,
    verify_step_analytical_roundtrip, verify_step_pmi_roundtrip, verify_step_roundtrip,
    StepAnalyticalRoundTripReport, StepExportOptions, StepImportOptions, StepPmiRoundTripReport,
    StepRoundTripReport, StepSchema, StepValidationReport, MAX_STEP_PAREN_DEPTH,
};
pub use stress::{
    analyze_beam_from_section, analyze_mesh_beam_stress, builtin_materials, material_by_name,
    BeamLoadSpec, BeamStressReport, BeamSupportCase, BendingAxis, MaterialPreset,
    MaterialProperties,
};
pub use surface_cam::{
    ball_end_scallop_height, eval_naca4_profile, export_surface_cam_svg,
    generate_surface_cam_toolpath, parse_naca4_code, stepover_for_scallop, surface_target_to_mesh,
    verify_surface_toolpath_gouges, BallEndToolSpec, GCodeDialect, Naca4Params, Naca4Sample,
    SurfaceCamJobSpec, SurfaceCamReport, SurfaceCamResult, SurfaceCamStrategy, SurfaceCamTarget,
    SurfaceClPoint, SurfaceGougeReport, SurfaceToolpathPass, DEFAULT_CHORD_TOLERANCE_MM,
    DEFAULT_GOUGE_TOLERANCE_MM, MAX_SURFACE_CAM_CL_POINTS, MAX_SURFACE_CAM_PASSES,
};
pub use thermal::{
    laplace_2d_analytical_sinusoidal, solve_composite_wall, solve_cylindrical_pipe,
    solve_fin_heatsink, solve_thermal_2d_grid, solve_thermal_3d_grid, CompositeWallReport,
    CompositeWallSpec, CylindricalPipeReport, CylindricalPipeSpec, FinHeatSinkReport,
    FinHeatSinkSpec, FinTipCondition, PipeLayerSpec, ThermalBoundary2D, ThermalBoundary3D,
    ThermalGrid2DReport, ThermalGrid2DSpec, ThermalGrid3DReport, ThermalGrid3DSpec, WallLayerSpec,
    MAX_THERMAL_2D_GRID_NODES, MAX_THERMAL_3D_GRID_NODES, MAX_THERMAL_LAYERS,
};
pub use tolerance::{
    analyze_tolerance_stack_1d, analyze_tolerance_stack_3d, calculate_iso286_fit, erfc_exact,
    iso286_zone_deviations_um, normal_cdf, normal_dpmo, Contributor3DBreakdown,
    ContributorBreakdown, GdtSymbol, Iso286FitKind, Iso286FitReport, MaterialCondition,
    MonteCarloPrng, PmiAnnotation, SensitivityRankEntry, ToleranceChainSpec, ToleranceContributor,
    ToleranceDistribution, ToleranceStack3DReport, ToleranceStackReport,
    DEFAULT_MODIFIED_RSS_FACTOR, DEFAULT_MONTE_CARLO_SAMPLES, MAX_MONTE_CARLO_SAMPLES,
};

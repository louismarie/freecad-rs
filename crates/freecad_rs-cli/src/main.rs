#![forbid(unsafe_code)]

use clap::{Parser, Subcommand, ValueEnum};
use freecad_rs_core::{
    analyze_gear_mesh_pair, analyze_mesh, analyze_mesh_beam_stress, analyze_mesh_section,
    analyze_tolerance_stack_1d, analyze_tolerance_stack_3d, build_arch_building,
    build_laminate_plate_mesh, build_sheet_metal, build_sheet_metal_enclosure,
    calculate_iso286_fit, cam_job_from_mesh, compute_mass_properties, decimate_mesh_clustering,
    decimate_mesh_qem, design_bolted_flange, design_compression_spring, design_torsion_spring,
    diagnose_mesh, diff_meshes, dxf_to_pad, dxf_to_revolve, export_arch_floorplan_dxf,
    export_arch_floorplan_svg, export_bom_csv, export_bom_json, export_bom_markdown,
    export_cam_svg, export_disk_cam_dxf, export_disk_cam_svg, export_drawing_dxf,
    export_drawing_svg, export_exploded_glb, export_exploded_svg, export_flat_pattern_dxf,
    export_flat_pattern_svg, export_nest_dxf, export_nest_svg, export_plane_fea_svg,
    export_section_svg, export_step, export_step_ap242_with_pmi, export_surface_cam_svg,
    extract_step_pmi, generate_cam_toolpaths, generate_gcode, generate_notched_plate_mesh,
    generate_plate_with_hole_mesh, generate_quarter_plate_with_hole_mesh, generate_rect_plate_mesh,
    generate_surface_cam_toolpath, heal_mesh, iges_to_pad, import_dxf_2d, import_step_mesh,
    import_step_mesh_with_options, make_din625_ball_bearing, make_iso4017_hex_bolt,
    make_iso4032_hex_nut, make_iso7089_washer, material_by_name, nest_parts, parse_iges,
    project_mesh_views, read_3mf_bytes, read_fcstd_bytes, read_glb, read_gltf, read_obj,
    read_stl_auto, repair_mesh, slice_mesh, solve_beam_modal, solve_composite_wall,
    solve_cylindrical_pipe, solve_fea_modal, solve_fea_model, solve_fin_heatsink, solve_frame_fea,
    solve_gear_train, solve_laminate, solve_modal_matrices, solve_pipe_network, solve_pipe_run,
    solve_plane_fea, solve_planetary_gearbox, solve_spring_mass_modal, solve_thermal_2d_grid,
    solve_thermal_3d_grid, subdivide_loop, surface_target_to_mesh, synthesize_belt_drive,
    synthesize_compound_gear_train, synthesize_disk_cam, synthesize_planetary_drive,
    validate_dxf_r12, validate_svg_drawing, write_3mf_bytes, write_fcstd_bytes, write_glb,
    write_gltf, write_obj, write_stl_ascii, write_stl_binary, ArchBuildingSpec, Assembly,
    BeamLoadSpec, BeamModalSpec, BeamSupportCase, BeltDriveSpec, BendingAxis, BoltedFlangeSpec,
    CamJobSpec, CamToolParams, CompositeMaterialPreset, CompositeWallSpec, CompoundGearTrainSpec,
    CompressionSpringSpec, CylindricalPipeSpec, DiagonalPattern, Din625BearingSpec, DiskCamSpec,
    Document, DrawingOptions, DxfImportOptions, FeaModalSpec, FeaModelSpec, FinHeatSinkSpec,
    FourBarLinkage, FrameFeaModelSpec, GCodeDialect, GearTrainSpec, HoldingTabs, HoleFillStrategy,
    IkOptions, InvoluteGearSpec, Iso4017HexBoltSpec, Iso4032HexNutSpec, Iso7089WasherSpec,
    KinematicChain, LaminateLoads, LaminateSpec, MeshHealOptions, MonteCarloPrng, NestJobSpec,
    PipeNetworkSpec, PipeRunSpec, PlaneAnalysisMode, PlaneFeaModelSpec, PlaneMesh2D, PlaneSupport,
    PlaneSvgOptions, PlanetaryDriveSpec, PlanetaryGearboxSpec, PmiAnnotation, ProjectionView,
    RevolveAxis, SectionPlane, SheetMetalEnclosureSpec, SheetMetalPart, SliceOptions,
    SliderCrankMechanism, SpringMassModalSpec, StepExportOptions, StepImportOptions, StepSchema,
    SurfaceCamJobSpec, ThermalGrid2DSpec, ThermalGrid3DSpec, ToleranceChainSpec, TorsionSpringSpec,
    Transform3D, TriangleMesh, Vec3,
};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Instant;

#[derive(Debug, Clone, Copy, ValueEnum)]
enum CliStepSchema {
    Ap214,
    Ap242,
}

impl From<CliStepSchema> for StepSchema {
    fn from(v: CliStepSchema) -> Self {
        match v {
            CliStepSchema::Ap214 => StepSchema::Ap214,
            CliStepSchema::Ap242 => StepSchema::Ap242,
        }
    }
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum CliRevolveAxis {
    X,
    Y,
    Z,
}

impl From<CliRevolveAxis> for RevolveAxis {
    fn from(v: CliRevolveAxis) -> Self {
        match v {
            CliRevolveAxis::X => RevolveAxis::X,
            CliRevolveAxis::Y => RevolveAxis::Y,
            CliRevolveAxis::Z => RevolveAxis::Z,
        }
    }
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum CliBomFormat {
    Markdown,
    Csv,
    Json,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum CliStdPartKind {
    SpurGear,
    HelicalGear,
    GearPair,
    HexBolt,
    HexNut,
    Washer,
    Bearing,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum CliHoleFillStrategy {
    Auto,
    EarClipping,
    CentroidFan,
}

impl From<CliHoleFillStrategy> for HoleFillStrategy {
    fn from(v: CliHoleFillStrategy) -> Self {
        match v {
            CliHoleFillStrategy::Auto => HoleFillStrategy::Auto,
            CliHoleFillStrategy::EarClipping => HoleFillStrategy::EarClipping,
            CliHoleFillStrategy::CentroidFan => HoleFillStrategy::CentroidFan,
        }
    }
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum CliTolerancePrng {
    Xoshiro256ss,
    Pcg64,
    Splitmix64,
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum CliGCodeDialect {
    Grbl,
    Fanuc,
}

impl From<CliGCodeDialect> for GCodeDialect {
    fn from(v: CliGCodeDialect) -> Self {
        match v {
            CliGCodeDialect::Grbl => GCodeDialect::Grbl,
            CliGCodeDialect::Fanuc => GCodeDialect::Fanuc,
        }
    }
}

#[derive(Debug, Clone, Copy, ValueEnum)]
enum CliCompositePreset {
    T300,
    As4,
    Im7,
    Eglass,
    Kevlar,
    Al6061,
}

impl From<CliCompositePreset> for CompositeMaterialPreset {
    fn from(v: CliCompositePreset) -> Self {
        match v {
            CliCompositePreset::T300 => CompositeMaterialPreset::CarbonEpoxyT3005208,
            CliCompositePreset::As4 => CompositeMaterialPreset::CarbonEpoxyAs435016,
            CliCompositePreset::Im7 => CompositeMaterialPreset::CarbonEpoxyIm78552,
            CliCompositePreset::Eglass => CompositeMaterialPreset::EGlassEpoxy,
            CliCompositePreset::Kevlar => CompositeMaterialPreset::Kevlar49Epoxy,
            CliCompositePreset::Al6061 => CompositeMaterialPreset::IsotropicAl6061,
        }
    }
}

impl From<CliTolerancePrng> for MonteCarloPrng {
    fn from(v: CliTolerancePrng) -> Self {
        match v {
            CliTolerancePrng::Xoshiro256ss => MonteCarloPrng::Xoshiro256StarStar,
            CliTolerancePrng::Pcg64 => MonteCarloPrng::Pcg64,
            CliTolerancePrng::Splitmix64 => MonteCarloPrng::SplitMix64,
        }
    }
}

#[derive(Debug, Parser)]
#[command(
    name = "freecad-rs",
    version,
    about = "Parametric Rust CAD/CAE/CAM/BIM kernel: Structural Modal Vibration Eigen-Solver (generalized Cholesky-Jacobi), 3D Fluid Piping Darcy-Weisbach/Colebrook-White Network Solver & Swept Meshes, 2D Sheet-Metal Laser-Cut Nesting Optimizer (SVG/DXF R12), 2D/3D Truss & Frame Matrix FEA + Euler buckling, Steady-State 1D/2D/3D Thermal Conduction & Fin Heat-Sink, Parametric Architectural BIM, ISO IGES 5.3 parser, Spreadsheet/VarSet expressions, 2D sketch solver, 3D feature/CSG/NURBS engine, Kinematics, ISO gears & fasteners/bearings, GD&T & ISO 286 fits, STEP AP242 PMI, Sheet Metal unfolding, HLR drawings, Slicer, CNC 2.5D CAM, Beam stress, Assembly BOM/exploded views, Loop/QEM mesh ops, DXF-to-3D, .FCStd ZIP, GLB/glTF 2.0/3MF."
)]
struct Cli {
    /// Print target upstream compatibility info
    #[arg(long)]
    info: bool,

    #[command(subcommand)]
    command: Option<Command>,
}

#[derive(Debug, Subcommand)]
enum Command {
    /// Build a parametric CAD model (.json or .FCStd) and export to STL, OBJ, glTF/GLB, 3MF, STEP, FCStd, SVG, or DXF
    Build {
        /// Path to the parametric model (.json or .fcstd)
        model: PathBuf,

        /// Output path (.stl, .obj, .glb, .gltf, .3mf, .step/.stp, .fcstd, .svg, or .dxf)
        #[arg(short = 'o', long = "output")]
        output: PathBuf,

        /// Emit ASCII STL instead of binary STL when output ends with .stl
        #[arg(long)]
        ascii: bool,

        /// STEP Application Protocol schema when exporting .step/.stp
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap214)]
        schema: CliStepSchema,

        /// Use multi-threaded parallel DAG recompute across independent levels
        #[arg(long)]
        parallel: bool,

        /// Print geometric invariants and build timing after export
        #[arg(long)]
        stats: bool,
    },

    /// Import and validate an ISO-10303-21 STEP AP214/AP242 file and optionally convert to STL/OBJ/STEP
    ImportStep {
        /// Path to input .step or .stp file
        input: PathBuf,

        /// Optional output mesh path (.stl, .obj, or .step/.stp)
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// STEP schema when re-exporting to .step/.stp
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap242)]
        schema: CliStepSchema,

        /// Discretization segments for analytical CIRCLE / B_SPLINE / CYLINDRICAL_SURFACE entities
        #[arg(long, default_value_t = 32)]
        segments: usize,

        /// Apply outward-normal winding & manifold repair to the imported mesh
        #[arg(long)]
        repair: bool,

        /// Emit machine-readable JSON import + geometry report
        #[arg(long)]
        json: bool,
    },

    /// Import a 2D AutoCAD DXF R12/R2000 profile (LINE, ARC, CIRCLE, LWPOLYLINE) and extrude/revolve to a watertight 3D solid
    ImportDxf {
        /// Path to input .dxf file
        input: PathBuf,

        /// Extrusion (Pad) height in mm (default mode if --revolve is not set)
        #[arg(long, default_value_t = 10.0)]
        height: f64,

        /// Symmetric Pad extrusion centered on Z = 0
        #[arg(long)]
        symmetric: bool,

        /// Revolve around axis (x, y, or z) instead of extruding
        #[arg(long, value_enum)]
        revolve: Option<CliRevolveAxis>,

        /// Revolve angle in degrees (used with --revolve)
        #[arg(long, default_value_t = 360.0)]
        angle: f64,

        /// Discretization segments for ARC / CIRCLE / bulge / revolve curves
        #[arg(long, default_value_t = 48)]
        segments: usize,

        /// Optional output 3D file (.stl, .obj, .glb, .gltf, .3mf, or .step/.stp)
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// STEP schema when exporting to .step/.stp
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap242)]
        schema: CliStepSchema,

        /// Emit machine-readable JSON import + geometry report
        #[arg(long)]
        json: bool,
    },

    /// Inspect a CAD/mesh file (.stl, .obj, .glb, .gltf, .3mf, .step/.stp, or .fcstd) with mass properties & diagnostics
    Inspect {
        /// Path to CAD or mesh file
        mesh: PathBuf,

        /// Material density for mass & inertia tensor computation (default 1.0)
        #[arg(long, default_value_t = 1.0)]
        density: f64,

        /// Emit machine-readable JSON metrics, diagnostics, and mass properties
        #[arg(long)]
        json: bool,
    },

    /// Heal & repair a noisy/corrupted mesh (Union-Find vertex weld, drop degenerates/fins, BFS outward winding, planar/near-planar hole capping)
    Repair {
        /// Input file (.stl, .obj, .glb, .gltf, .3mf, .step/.stp, or .fcstd)
        input: PathBuf,

        /// Output path (.stl, .obj, .glb, .gltf, .3mf, or .step/.stp)
        #[arg(short = 'o', long = "output")]
        output: PathBuf,

        /// Vertex weld tolerance (mm)
        #[arg(long, default_value_t = 1e-6)]
        tol: f64,

        /// Minimum acceptable triangle area (mm^2); triangles at or below are dropped
        #[arg(long, default_value_t = 1e-12)]
        min_area: f64,

        /// Disable automatic open-boundary hole capping
        #[arg(long)]
        no_fill_holes: bool,

        /// Maximum boundary-loop edge count eligible for automatic hole capping
        #[arg(long, default_value_t = 256)]
        max_hole_edges: usize,

        /// Hole triangulation strategy (auto, ear-clipping, centroid-fan)
        #[arg(long, value_enum, default_value_t = CliHoleFillStrategy::Auto)]
        strategy: CliHoleFillStrategy,

        /// STEP schema when exporting .step/.stp (default AP242)
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap242)]
        schema: CliStepSchema,

        /// Emit machine-readable JSON repair report
        #[arg(long)]
        json: bool,
    },

    /// Solve 3D assembly mates (Rigid/Coaxial/Coplanar/Distance) and detect part interference
    CheckAssembly {
        /// Path to declarative assembly JSON specification
        assembly: PathBuf,

        /// Mate constraint residual tolerance (mm)
        #[arg(long, default_value_t = 1e-4)]
        tol: f64,

        /// Emit machine-readable JSON assembly check report
        #[arg(long)]
        json: bool,
    },

    /// Compare two meshes/CAD solids geometrically (volume, area, AABB, Hausdorff distance)
    Diff {
        /// First file (.stl, .obj, .step/.stp, or .fcstd)
        a: PathBuf,

        /// Second file (.stl, .obj, .step/.stp, or .fcstd)
        b: PathBuf,

        /// Geometric distance tolerance (mm)
        #[arg(long, default_value_t = 0.01)]
        tol: f64,

        /// Emit machine-readable JSON diff report
        #[arg(long)]
        json: bool,
    },

    /// Generate true Hidden-Line Removal (HLR) 3-view + isometric technical drawing (SVG or DXF R12) with ISO A4 title block
    Drawing {
        /// Input CAD/mesh/model file (.json, .fcstd, .stl, .obj, .glb, .3mf, or .step/.stp)
        input: PathBuf,

        /// Output drawing path (.svg or .dxf)
        #[arg(short = 'o', long = "output")]
        output: PathBuf,

        /// Title block label (defaults to input filename stem)
        #[arg(long)]
        title: Option<String>,

        /// Comma-separated projection views: top,front,right,isometric (default: all 4)
        #[arg(long, default_value = "top,front,right,isometric")]
        views: String,

        /// Sharp crease angle threshold in degrees
        #[arg(long, default_value_t = 20.0)]
        crease_angle: f64,

        /// Omit occluded hidden dashed lines
        #[arg(long)]
        no_hidden: bool,

        /// Omit automatic overall mm dimension callouts
        #[arg(long)]
        no_dims: bool,

        /// Emit machine-readable JSON HLR projection & validation report
        #[arg(long)]
        json: bool,
    },

    /// Build a sheet-metal part (3D folded solid + exact K-factor bend-allowance 2D flat pattern)
    Sheetmetal {
        /// Path to declarative SheetMetalPart JSON specification
        spec: PathBuf,

        /// Optional 3D folded solid output (.stl, .obj, .glb, .gltf, .3mf, or .step/.stp)
        #[arg(long)]
        folded: Option<PathBuf>,

        /// Optional 2D laser-cut flat pattern output (.dxf or .svg)
        #[arg(long)]
        flat: Option<PathBuf>,

        /// STEP schema when exporting folded solid to .step/.stp
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap242)]
        schema: CliStepSchema,

        /// Emit machine-readable JSON bend-allowance & flat-pattern report
        #[arg(long)]
        json: bool,
    },

    /// Slice a 3D mesh/solid into Z-plane layers with Riemann-sum volume convergence, print estimator, and deterministic G-code
    Slice {
        /// Input CAD/mesh/model file (.json, .fcstd, .stl, .obj, .glb, .3mf, or .step/.stp)
        input: PathBuf,

        /// Layer height in mm
        #[arg(long, default_value_t = 0.2)]
        layer_height: f64,

        /// Extrusion nozzle diameter in mm
        #[arg(long, default_value_t = 0.4)]
        nozzle: f64,

        /// Filament diameter in mm
        #[arg(long, default_value_t = 1.75)]
        filament: f64,

        /// Interior infill fraction in [0.0, 1.0]
        #[arg(long, default_value_t = 0.20)]
        infill: f64,

        /// Number of perimeter walls
        #[arg(long, default_value_t = 2)]
        walls: usize,

        /// Optional G-code output path (.gcode)
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Emit machine-readable JSON slice & print-time report
        #[arg(long)]
        json: bool,
    },

    /// Compute exact 2D cross-section structural properties (Area, centroid, Ix, Iy, Ixy, polar J, section moduli Sx/Sy)
    Section {
        /// Input CAD/mesh/model file (.json, .fcstd, .stl, .obj, .glb, .3mf, or .step/.stp)
        input: PathBuf,

        /// Cut plane (`z=5`, `y=0`, `x=10`, or `ox,oy,oz:nx,ny,nz`)
        #[arg(long, default_value = "z=0")]
        plane: String,

        /// Optional 2D cross-section SVG plot output path
        #[arg(long)]
        svg: Option<PathBuf>,

        /// Emit machine-readable JSON cross-section properties report
        #[arg(long)]
        json: bool,
    },

    /// Parametric Disk Cam & Follower Synthesizer (Cycloidal/SHM/3-4-5/4-5-6-7 SVAJ, pressure angle, undercut, 3D STL/STEP + DXF R12) OR 2.5D CNC Milling CAM
    Cam {
        /// Input DiskCamSpec JSON, CamJobSpec JSON, OR 3D CAD/mesh file (.json, .fcstd, .stl, .obj, .glb, .3mf, .step/.stp)
        input: PathBuf,

        /// End-mill / drill cutter diameter in mm (used when deriving CNC CAM from a 3D mesh)
        #[arg(long, default_value_t = 6.0)]
        tool_diameter: f64,

        /// Axial stepdown per Z pass in mm
        #[arg(long, default_value_t = 1.5)]
        stepdown: f64,

        /// Radial pocket clearing stepover in mm
        #[arg(long, default_value_t = 2.7)]
        stepover: f64,

        /// XY cutting feed rate in mm/min
        #[arg(long, default_value_t = 800.0)]
        feed_rate: f64,

        /// Z plunging feed rate in mm/min
        #[arg(long, default_value_t = 250.0)]
        plunge_rate: f64,

        /// Spindle speed in RPM
        #[arg(long, default_value_t = 12000)]
        spindle_rpm: u32,

        /// Safe rapid Z clearance height in mm
        #[arg(long, default_value_t = 10.0)]
        safe_z: f64,

        /// Optional Z height to slice a 3D mesh for automatic 2.5D contour extraction
        #[arg(long)]
        slice_z: Option<f64>,

        /// Optional cut depth in mm when deriving from a 3D mesh
        #[arg(long)]
        depth: Option<f64>,

        /// Optional holding tab count when deriving outside profile from a 3D mesh
        #[arg(long)]
        tabs: Option<usize>,

        /// Optional 3D extruded disk cam mesh output path (.stl, .obj, .glb, .gltf, .3mf, or .step/.stp)
        #[arg(long)]
        mesh: Option<PathBuf>,

        /// Optional 2D disk cam profile DXF R12 output path (.dxf)
        #[arg(long)]
        dxf: Option<PathBuf>,

        /// STEP schema when exporting 3D disk cam to .step/.stp (default AP242)
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap242)]
        schema: CliStepSchema,

        /// Optional output path (.nc/.gcode for CNC CAM; .stl/.step/.dxf/.svg/.json for Disk Cam)
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Optional 2D SVG preview output path
        #[arg(long)]
        svg: Option<PathBuf>,

        /// Emit machine-readable JSON report
        #[arg(long)]
        json: bool,
    },

    /// Euler-Bernoulli static beam bending & axial stress, deflection, and yield safety-factor calculator
    Stress {
        /// Input CAD/mesh/model file (.json, .fcstd, .stl, .obj, .glb, .3mf, or .step/.stp)
        input: PathBuf,

        /// Cross-section cut plane (`z=50`, `y=0`, `x=10`, or `ox,oy,oz:nx,ny,nz`)
        #[arg(long, default_value = "z=50")]
        plane: String,

        /// Engineering material preset (`Al_6061_T6`, `Steel_1018`, `Steel_4140`, `Ti_6Al_4V`, `PLA`, `PETG`, `ABS`)
        #[arg(long, default_value = "Al_6061_T6")]
        material: String,

        /// Beam support & load case (`cantilever-tip`, `cantilever-udl`, `simply-supported-mid`, `simply-supported-udl`)
        #[arg(long, default_value = "cantilever-tip")]
        support: String,

        /// Applied transverse load (`N` for point tip/midspan loads; `N/mm` for UDL)
        #[arg(long, default_value_t = 1000.0)]
        load: f64,

        /// Optional beam span length in mm (auto-inferred along plane normal if omitted)
        #[arg(long)]
        length: Option<f64>,

        /// Optional axial force in Newtons (positive = tension, negative = compression)
        #[arg(long, default_value_t = 0.0)]
        axial: f64,

        /// Neutral bending axis (`x`, `y`, `major`, `minor`)
        #[arg(long, default_value = "x")]
        axis: String,

        /// Minimum required yield safety factor
        #[arg(long, default_value_t = 1.5)]
        min_sf: f64,

        /// Emit machine-readable JSON stress report
        #[arg(long)]
        json: bool,
    },

    /// Compute multi-part Assembly Bill of Materials (BOM), global mass/COM rollup, and radial exploded views (GLB + SVG)
    Bom {
        /// Path to declarative assembly JSON specification
        assembly: PathBuf,

        /// BOM output table format (markdown, csv, json)
        #[arg(long, value_enum, default_value_t = CliBomFormat::Markdown)]
        format: CliBomFormat,

        /// Mate constraint residual tolerance (mm)
        #[arg(long, default_value_t = 1e-4)]
        tol: f64,

        /// Optional output file for formatted BOM table
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Radial explosion displacement multiplier (e.g. 0.75)
        #[arg(long, default_value_t = 0.75)]
        explode: f64,

        /// Optional exploded-view 3D binary GLB output path
        #[arg(long)]
        exploded_glb: Option<PathBuf>,

        /// Optional exploded-view isometric SVG output path
        #[arg(long)]
        exploded_svg: Option<PathBuf>,

        /// Emit machine-readable JSON BOM report on stdout
        #[arg(long)]
        json: bool,
    },

    /// Subdivide a triangle mesh using topology-preserving Charles Loop subdivision
    Subdivide {
        /// Input CAD/mesh/model file
        input: PathBuf,

        /// Output mesh path (.stl, .obj, .glb, .gltf, .3mf, or .step/.stp)
        #[arg(short = 'o', long = "output")]
        output: PathBuf,

        /// Number of Loop subdivision iterations (1..=6)
        #[arg(long, default_value_t = 1)]
        iterations: usize,

        /// Emit machine-readable JSON subdivision report
        #[arg(long)]
        json: bool,
    },

    /// Decimate a triangle mesh via Garland-Heckbert QEM edge collapse or uniform grid vertex clustering
    Decimate {
        /// Input CAD/mesh/model file
        input: PathBuf,

        /// Output mesh path (.stl, .obj, .glb, .gltf, .3mf, or .step/.stp)
        #[arg(short = 'o', long = "output")]
        output: PathBuf,

        /// QEM target triangle retention ratio in (0.0, 1.0] (ignored when --cell-size is provided)
        #[arg(long, default_value_t = 0.5)]
        ratio: f64,

        /// Optional grid cell size in mm to use vertex-clustering decimation instead of QEM
        #[arg(long)]
        cell_size: Option<f64>,

        /// Emit machine-readable JSON decimation report
        #[arg(long)]
        json: bool,
    },

    /// Solve mechanical linkages (Grashof 4-bar, slider-crank, multi-stage/planetary gear trains) and articulated arm FK/IK
    Kinematics {
        /// Path to kinematics JSON specification (`mode`: fourbar | slider_crank | gear_train | planetary | fk | ik_position | ik_pose)
        spec: PathBuf,

        /// Emit machine-readable JSON kinematics report
        #[arg(long)]
        json: bool,
    },

    /// Generate parametric ISO standard mechanical parts (ISO 21771 spur/helical gears, ISO 4017 hex bolts, ISO 4032 nuts, ISO 7089 washers, DIN 625 ball bearings)
    Stdpart {
        /// Standard part type to generate
        #[arg(long, value_enum)]
        kind: CliStdPartKind,

        /// Gear normal module in mm (ISO 21771)
        #[arg(long, default_value_t = 2.0)]
        module: f64,

        /// Gear tooth count z (ISO 21771)
        #[arg(long, default_value_t = 20)]
        teeth: u32,

        /// Mating gear tooth count z2 for `gear-pair`
        #[arg(long, default_value_t = 32)]
        teeth2: u32,

        /// Gear pressure angle in degrees (default 20.0)
        #[arg(long, default_value_t = 20.0)]
        pressure_angle: f64,

        /// Gear face width in mm
        #[arg(long, default_value_t = 10.0)]
        face_width: f64,

        /// Gear helix angle in degrees (0 for spur, e.g. 20 for helical)
        #[arg(long, default_value_t = 0.0)]
        helix_angle: f64,

        /// Optional gear center bore diameter in mm
        #[arg(long, default_value_t = 0.0)]
        bore: f64,

        /// Gear circumferential backlash allowance in mm
        #[arg(long, default_value_t = 0.0)]
        backlash: f64,

        /// ISO metric fastener size (M3..M24) for hex-bolt, hex-nut, washer
        #[arg(long, default_value = "M8")]
        size: String,

        /// ISO 4017 hex bolt shank length in mm
        #[arg(long, default_value_t = 30.0)]
        length: f64,

        /// DIN 625 ball bearing designation (608, 6000..6206)
        #[arg(long, default_value = "6204")]
        bearing: String,

        /// Optional output mesh/CAD file (.stl, .obj, .glb, .gltf, .3mf, or .step/.stp)
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// STEP schema when exporting .step/.stp (default AP242)
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap242)]
        schema: CliStepSchema,

        /// Emit machine-readable JSON engineering report
        #[arg(long)]
        json: bool,
    },

    /// GD&T 1D/3D tolerance stack-up (WC/RSS/Modified-RSS/Xoshiro256**/PCG64 Monte-Carlo Cpk/DPMO), ISO 286 fits, and STEP AP242 PMI
    Tolerance {
        /// Path to tolerance chain JSON specification for 1D/3D WC/RSS/Modified-RSS/Monte-Carlo analysis
        #[arg(long)]
        chain: Option<PathBuf>,

        /// Run 3D vector tolerance stack-up instead of 1D scalar chain
        #[arg(long)]
        vector_3d: bool,

        /// Override Monte-Carlo sample count (e.g. 100000)
        #[arg(long)]
        samples: Option<usize>,

        /// Override deterministic PRNG seed
        #[arg(long)]
        seed: Option<u64>,

        /// Override deterministic PRNG backend (xoshiro256ss, pcg64, splitmix64)
        #[arg(long, value_enum)]
        prng: Option<CliTolerancePrng>,

        /// Override Bender/Gilson Modified-RSS inflation factor C_f in [1.0, 3.0]
        #[arg(long)]
        modified_rss_factor: Option<f64>,

        /// ISO 286 hole/shaft fit designation (e.g. `H7/g6`, `H7/k6`, `H7/p6`)
        #[arg(long)]
        fit: Option<String>,

        /// Basic nominal diameter in mm for ISO 286 fit calculation
        #[arg(long, default_value_t = 20.0)]
        nominal: f64,

        /// Optional input 3D mesh/CAD file to export as STEP AP242 with PMI metadata
        #[arg(long)]
        mesh: Option<PathBuf>,

        /// Optional JSON file containing an array of PmiAnnotation entries to embed in STEP AP242
        #[arg(long)]
        pmi: Option<PathBuf>,

        /// Optional output path (STEP AP242 when exporting mesh + PMI, or JSON report when using --chain)
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Optional existing STEP AP242 file to inspect and extract embedded PMI annotations
        #[arg(long)]
        extract_pmi: Option<PathBuf>,

        /// Emit machine-readable JSON report
        #[arg(long)]
        json: bool,
    },

    /// Solve 2D/3D Truss or Euler-Bernoulli Frame structural FEA (displacements, reactions, member forces, Euler buckling, safety factors)
    Fea {
        /// Path to FEA model JSON specification (`FeaModelSpec`)
        spec: PathBuf,

        /// Optional output path for JSON solution report
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Emit machine-readable JSON FEA report on stdout
        #[arg(long)]
        json: bool,
    },

    /// Solve steady-state 1D/2D/3D thermal conduction & fin heat-sink networks
    Thermal {
        /// Path to thermal JSON specification (`mode`: composite_wall | cylindrical_pipe | fin_heatsink | grid_2d | grid_3d)
        spec: PathBuf,

        /// Optional output path for JSON thermal report
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Emit machine-readable JSON thermal report on stdout
        #[arg(long)]
        json: bool,
    },

    /// Build parametric Architectural BIM model (mitered walls, doors/windows, slabs, stairs, roof trusses) -> 3D GLB/STL/STEP + 2D floorplan SVG/DXF + BOM
    Arch {
        /// Path to Architectural BIM JSON specification (`ArchBuildingSpec`)
        spec: PathBuf,

        /// Optional 3D building output path (.glb, .stl, .obj, .3mf, or .step/.stp)
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Optional dimensioned 2D floorplan SVG output path
        #[arg(long)]
        svg: Option<PathBuf>,

        /// Optional layered 2D floorplan DXF R12 output path
        #[arg(long)]
        dxf: Option<PathBuf>,

        /// Optional Material Take-Off BOM JSON output path
        #[arg(long)]
        bom: Option<PathBuf>,

        /// STEP schema when exporting .step/.stp (default AP242)
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap242)]
        schema: CliStepSchema,

        /// Emit machine-readable JSON BIM + BOM report on stdout
        #[arg(long)]
        json: bool,
    },

    /// Parse ISO IGES 5.3 files (Lines 110, Arcs 100, Points 116, NURBS 126, Transforms 124) and optionally extrude to 3D solid
    ImportIges {
        /// Input .igs / .iges file path
        input: PathBuf,

        /// Optional extrusion height (mm) to pad closed XY IGES curves into a 3D solid
        #[arg(long)]
        pad: Option<f64>,

        /// Curve tessellation segments per arc/NURBS when extruding
        #[arg(long, default_value_t = 24)]
        segments: usize,

        /// Optional 3D mesh/CAD output path when `--pad` is supplied
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// STEP schema when exporting .step/.stp
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap242)]
        schema: CliStepSchema,

        /// Emit machine-readable JSON IGES inspection report
        #[arg(long)]
        json: bool,
    },

    /// Structural modal / natural frequency eigen-solver (generalized Cholesky-Jacobi K*phi = omega^2*M*phi for spring-mass, Euler-Bernoulli beams, and FEA frames)
    Modal {
        /// Path to modal JSON specification (`mode`: spring_mass | beam | fea | matrices)
        spec: PathBuf,

        /// Optional output path for JSON modal solution report
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Emit machine-readable JSON modal report on stdout
        #[arg(long)]
        json: bool,
    },

    /// 3D fluid piping hydraulic pressure-drop network solver (Darcy-Weisbach / Colebrook-White + minor losses + pump power + watertight 3D pipe mesh)
    Piping {
        /// Path to piping JSON specification (`mode`: run | network, or auto-detected from fields)
        spec: PathBuf,

        /// Optional output 3D swept pipe mesh (.stl, .obj, .glb, .gltf, .3mf, or .step/.stp)
        #[arg(long)]
        mesh: Option<PathBuf>,

        /// STEP schema when exporting .step/.stp (default AP242)
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap242)]
        schema: CliStepSchema,

        /// Optional output path for JSON hydraulic report
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Emit machine-readable JSON piping report on stdout
        #[arg(long)]
        json: bool,
    },

    /// 2D sheet-metal laser-cut nesting & stock optimizer (MaxRects/BLF packing with kerf, 0/90/180/270 deg rotations, zero-overlap verification, SVG & DXF R12 export)
    Nest {
        /// Path to NestJobSpec JSON specification
        spec: PathBuf,

        /// Optional nested sheet SVG drawing output path
        #[arg(long)]
        svg: Option<PathBuf>,

        /// Optional ready-to-cut nested sheet DXF R12 output path
        #[arg(long)]
        dxf: Option<PathBuf>,

        /// Zero-based sheet index to export when writing `--svg` or `--dxf` (default 0)
        #[arg(long, default_value_t = 0)]
        sheet_index: usize,

        /// Optional output path for JSON nesting report
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Emit machine-readable JSON nesting report on stdout
        #[arg(long)]
        json: bool,
    },

    /// 3D 6-DOF Euler-Bernoulli Frame / Beam Matrix FEA Solver (12x12 stiffness, UDL consistent loads, internal envelopes, von Mises stress, static equilibrium)
    FrameFea {
        /// Path to FrameFeaModelSpec JSON specification
        spec: PathBuf,

        /// Optional output path for JSON solution report
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Emit machine-readable JSON solution report on stdout
        #[arg(long)]
        json: bool,
    },

    /// Parametric sheet-metal U-channel enclosure + lid generator (bend reliefs, K-factor flat pattern, mounting holes, vent slots, 3D STL/STEP + DXF R12 + nested layout)
    Enclosure {
        /// Path to SheetMetalEnclosureSpec JSON specification
        spec: PathBuf,

        /// Optional output 3D assembly mesh (.stl, .obj, .glb, .gltf, .3mf, or .step/.stp)
        #[arg(long)]
        mesh: Option<PathBuf>,

        /// Optional output unfolded body DXF R12 path
        #[arg(long)]
        body_dxf: Option<PathBuf>,

        /// Optional output unfolded lid DXF R12 path
        #[arg(long)]
        lid_dxf: Option<PathBuf>,

        /// Optional output nested sheet-metal layout DXF R12 path
        #[arg(long)]
        nested_dxf: Option<PathBuf>,

        /// Optional output nested sheet-metal layout SVG path
        #[arg(long)]
        nested_svg: Option<PathBuf>,

        /// STEP schema when exporting .step/.stp (default AP242)
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap242)]
        schema: CliStepSchema,

        /// Optional output path for JSON summary report
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Emit machine-readable JSON enclosure report on stdout
        #[arg(long)]
        json: bool,
    },

    /// Multi-stage spur/helical/bevel compound gear-train synthesizer (transmission ratio, RPM/torque, contact ratio >= 1.2, Lewis bending stress, watertight 3D assembly)
    Geartrain {
        /// Path to CompoundGearTrainSpec JSON specification
        spec: PathBuf,

        /// Optional output watertight 3D meshing gear-train assembly (.stl, .obj, .glb, .gltf, .3mf, or .step/.stp)
        #[arg(long)]
        mesh: Option<PathBuf>,

        /// STEP schema when exporting .step/.stp (default AP242)
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap242)]
        schema: CliStepSchema,

        /// Optional output path for JSON gear-train report
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Emit machine-readable JSON gear-train report on stdout
        #[arg(long)]
        json: bool,
    },

    /// 2D Continuum Plane-Stress / Plane-Strain CST Finite Element Solver + color-mapped SVG von Mises stress contour plots
    PlaneFea {
        /// Path to PlaneFeaModelSpec JSON (or parametric preset JSON: rect_plate | plate_with_hole | quarter_plate_with_hole | notched_plate)
        spec: PathBuf,

        /// Optional color-mapped SVG von Mises stress contour output path
        #[arg(long)]
        svg: Option<PathBuf>,

        /// Optional displacement amplification multiplier for SVG deformed contour rendering (default 0.0)
        #[arg(long, default_value_t = 0.0)]
        deformation_scale: f64,

        /// Optional output path for JSON continuum FEA solution report
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Emit machine-readable JSON FEA report on stdout
        #[arg(long)]
        json: bool,
    },

    /// Parametric Helical Compression & Torsion Spring design calculator (Wahl Kw, spring rate, buckling, Goodman fatigue) + watertight 3D coil STL/STEP/GLB
    Spring {
        /// Path to CompressionSpringSpec or TorsionSpringSpec JSON specification
        spec: PathBuf,

        /// Optional output watertight 3D swept helical spring mesh (.stl, .obj, .glb, .gltf, .3mf, or .step/.stp)
        #[arg(long)]
        mesh: Option<PathBuf>,

        /// STEP schema when exporting .step/.stp (default AP242)
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap242)]
        schema: CliStepSchema,

        /// Optional output path for JSON spring engineering report
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Emit machine-readable JSON spring report on stdout
        #[arg(long)]
        json: bool,
    },

    /// ASME / VDI 2230 Bolted Flange Joint engineering calculator (preload, gasket seating, separation SF, bolt shear/tensile stress) + watertight 3D assembly
    Flange {
        /// Path to BoltedFlangeSpec JSON specification
        spec: PathBuf,

        /// Optional output watertight 3D bolted flange assembly mesh (.stl, .obj, .glb, .gltf, .3mf, or .step/.stp)
        #[arg(long)]
        mesh: Option<PathBuf>,

        /// STEP schema when exporting .step/.stp (default AP242)
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap242)]
        schema: CliStepSchema,

        /// Optional output path for JSON flange engineering report
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Emit machine-readable JSON flange report on stdout
        #[arg(long)]
        json: bool,
    },

    /// Composite Classical Lamination Theory (CLT) [A][B][D] stiffness + Tsai-Wu / Tsai-Hill / Maximum-Stress First-Ply Failure (FPF) solver
    Laminate {
        /// Optional path to LaminateSpec JSON file (omit when using --layup)
        spec: Option<PathBuf>,

        /// Standard aerospace layup code shorthand (e.g. "[0/45/-45/90]s", "[0/90]2s")
        #[arg(long)]
        layup: Option<String>,

        /// Built-in composite material preset used with --layup (default t300)
        #[arg(long, value_enum, default_value_t = CliCompositePreset::T300)]
        preset: CliCompositePreset,

        /// Uniform ply thickness in mm when using --layup (default 0.125)
        #[arg(long, default_value_t = 0.125)]
        ply_thickness: f64,

        /// Optional in-plane force resultant Nx (N/mm) override
        #[arg(long)]
        nx: Option<f64>,

        /// Optional in-plane force resultant Ny (N/mm) override
        #[arg(long)]
        ny: Option<f64>,

        /// Optional in-plane shear resultant Nxy (N/mm) override
        #[arg(long)]
        nxy: Option<f64>,

        /// Optional bending moment resultant Mx (N*mm/mm) override
        #[arg(long)]
        mx: Option<f64>,

        /// Optional bending moment resultant My (N*mm/mm) override
        #[arg(long)]
        my: Option<f64>,

        /// Optional twisting moment resultant Mxy (N*mm/mm) override
        #[arg(long)]
        mxy: Option<f64>,

        /// Optional uniform cure/operating temperature delta_T (degC) override
        #[arg(long)]
        delta_t: Option<f64>,

        /// Optional output watertight 3D laminate plate coupon mesh (.stl, .obj, .glb, .step/.stp)
        #[arg(long)]
        mesh: Option<PathBuf>,

        /// STEP schema when exporting .step/.stp (default AP242)
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap242)]
        schema: CliStepSchema,

        /// Optional output path for JSON CLT report
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Emit machine-readable JSON CLT report on stdout
        #[arg(long)]
        json: bool,
    },

    /// 3-Axis Ball-End Surface Finishing CAM (Raster Parallel & Constant-Z Waterline) + Scallop/Gouge Verifier & GRBL/Fanuc G-Code
    SurfaceCam {
        /// Path to SurfaceCamJobSpec JSON specification
        spec: PathBuf,

        /// Optional output path for 3-axis GRBL/Fanuc G0/G1 G-code (.nc / .gcode)
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Optional G-code dialect override (grbl or fanuc)
        #[arg(long, value_enum)]
        dialect: Option<CliGCodeDialect>,

        /// Optional top-down XY SVG toolpath preview output path
        #[arg(long)]
        svg: Option<PathBuf>,

        /// Optional watertight 3D machined surface solid export (.stl, .obj, .glb, .step/.stp)
        #[arg(long)]
        surface_mesh: Option<PathBuf>,

        /// Optional JSON report file output path
        #[arg(long)]
        report: Option<PathBuf>,

        /// STEP schema when exporting .step/.stp (default AP242)
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap242)]
        schema: CliStepSchema,

        /// Emit machine-readable JSON CAM & gouge verification report on stdout
        #[arg(long)]
        json: bool,
    },

    /// Epicyclic Planetary Gearbox & V-Belt / Flat-Belt / Timing-Belt Drive Synthesizer + Watertight 3D STL/STEP Assembly
    Drive {
        /// Path to PlanetaryDriveSpec or BeltDriveSpec JSON specification
        spec: PathBuf,

        /// Optional output watertight 3D drive assembly mesh (.stl, .obj, .glb, .gltf, .3mf, or .step/.stp)
        #[arg(long)]
        mesh: Option<PathBuf>,

        /// STEP schema when exporting .step/.stp (default AP242)
        #[arg(long, value_enum, default_value_t = CliStepSchema::Ap242)]
        schema: CliStepSchema,

        /// Optional output path for JSON drive engineering report
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Emit machine-readable JSON drive report on stdout
        #[arg(long)]
        json: bool,
    },
}

fn file_ext_lower(path: &Path) -> String {
    path.extension()
        .and_then(|e| e.to_str())
        .map(|s| s.to_ascii_lowercase())
        .unwrap_or_default()
}

fn load_document(path: &Path) -> Result<Document, String> {
    let ext = file_ext_lower(path);
    if ext == "fcstd" {
        let bytes =
            fs::read(path).map_err(|e| format!("failed to read `{}`: {e}", path.display()))?;
        let (doc, _) = read_fcstd_bytes(&bytes)
            .map_err(|e| format!("failed to parse .FCStd `{}`: {e}", path.display()))?;
        Ok(doc)
    } else {
        let raw = fs::read_to_string(path)
            .map_err(|e| format!("failed to read model `{}`: {e}", path.display()))?;
        Document::from_json(&raw).map_err(|e| format!("invalid model JSON: {e}"))
    }
}

fn load_mesh(path: &Path) -> Result<TriangleMesh, String> {
    let ext = file_ext_lower(path);
    match ext.as_str() {
        "obj" => {
            let text = fs::read_to_string(path)
                .map_err(|e| format!("failed to read `{}`: {e}", path.display()))?;
            read_obj(&text).map_err(|e| format!("failed to parse OBJ `{}`: {e}", path.display()))
        }
        "glb" => {
            let bytes =
                fs::read(path).map_err(|e| format!("failed to read `{}`: {e}", path.display()))?;
            let (mesh, _) = read_glb(&bytes)
                .map_err(|e| format!("failed to parse GLB `{}`: {e}", path.display()))?;
            Ok(mesh)
        }
        "gltf" => {
            let text = fs::read_to_string(path)
                .map_err(|e| format!("failed to read `{}`: {e}", path.display()))?;
            let (mesh, _) = read_gltf(&text)
                .map_err(|e| format!("failed to parse glTF `{}`: {e}", path.display()))?;
            Ok(mesh)
        }
        "3mf" => {
            let bytes =
                fs::read(path).map_err(|e| format!("failed to read `{}`: {e}", path.display()))?;
            let (mesh, _) = read_3mf_bytes(&bytes)
                .map_err(|e| format!("failed to parse 3MF `{}`: {e}", path.display()))?;
            Ok(mesh)
        }
        "step" | "stp" => {
            let text = fs::read_to_string(path)
                .map_err(|e| format!("failed to read `{}`: {e}", path.display()))?;
            let (mesh, _) = import_step_mesh(&text)
                .map_err(|e| format!("failed to parse STEP `{}`: {e}", path.display()))?;
            Ok(mesh)
        }
        "fcstd" | "json" => {
            let mut doc = load_document(path)?;
            doc.recompute()
                .map_err(|e| format!("recompute failed for `{}`: {e}", path.display()))?;
            doc.output_mesh()
                .cloned()
                .map_err(|e| format!("no output mesh in `{}`: {e}", path.display()))
        }
        _ => {
            let bytes =
                fs::read(path).map_err(|e| format!("failed to read `{}`: {e}", path.display()))?;
            read_stl_auto(&bytes)
                .map_err(|e| format!("failed to parse STL `{}`: {e}", path.display()))
        }
    }
}

fn write_mesh_output(
    mesh: &TriangleMesh,
    name: &str,
    output: &Path,
    ascii: bool,
    schema: StepSchema,
) -> Result<(), String> {
    if let Some(parent) = output.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("failed to create output dir `{}`: {e}", parent.display()))?;
        }
    }
    let ext = file_ext_lower(output);
    match ext.as_str() {
        "obj" => {
            let text = write_obj(mesh, name).map_err(|e| e.to_string())?;
            fs::write(output, text)
                .map_err(|e| format!("failed to write `{}`: {e}", output.display()))
        }
        "glb" => {
            let bytes = write_glb(mesh, name).map_err(|e| e.to_string())?;
            fs::write(output, bytes)
                .map_err(|e| format!("failed to write `{}`: {e}", output.display()))
        }
        "gltf" => {
            let text = write_gltf(mesh, name).map_err(|e| e.to_string())?;
            fs::write(output, text)
                .map_err(|e| format!("failed to write `{}`: {e}", output.display()))
        }
        "3mf" => {
            let bytes = write_3mf_bytes(mesh, name).map_err(|e| e.to_string())?;
            fs::write(output, bytes)
                .map_err(|e| format!("failed to write `{}`: {e}", output.display()))
        }
        "step" | "stp" => {
            let opts = StepExportOptions {
                schema,
                product_name: name.to_string(),
                ..StepExportOptions::default()
            };
            let text = export_step(mesh, &opts).map_err(|e| e.to_string())?;
            fs::write(output, text)
                .map_err(|e| format!("failed to write `{}`: {e}", output.display()))
        }
        _ => {
            if ascii {
                let text = write_stl_ascii(mesh, name).map_err(|e| e.to_string())?;
                fs::write(output, text)
                    .map_err(|e| format!("failed to write `{}`: {e}", output.display()))
            } else {
                let bytes = write_stl_binary(mesh, name).map_err(|e| e.to_string())?;
                fs::write(output, bytes)
                    .map_err(|e| format!("failed to write `{}`: {e}", output.display()))
            }
        }
    }
}

fn run_build(
    model: &Path,
    output: &Path,
    ascii: bool,
    schema: CliStepSchema,
    parallel: bool,
    stats: bool,
) -> Result<(), String> {
    let t0 = Instant::now();
    let mut doc = load_document(model)?;
    let report = if parallel {
        doc.recompute_parallel()
    } else {
        doc.recompute()
    }
    .map_err(|e| format!("recompute failed: {e}"))?;
    let mesh = doc
        .output_mesh()
        .map_err(|e| format!("no output mesh produced: {e}"))?;

    if let Some(parent) = output.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("failed to create output dir `{}`: {e}", parent.display()))?;
        }
    }

    let ext = file_ext_lower(output);

    match ext.as_str() {
        "fcstd" => {
            let bytes = write_fcstd_bytes(&doc, Some(mesh)).map_err(|e| e.to_string())?;
            fs::write(output, bytes)
                .map_err(|e| format!("failed to write `{}`: {e}", output.display()))?;
        }
        "svg" => {
            let opts = DrawingOptions {
                title: doc.name.clone(),
                ..DrawingOptions::default()
            };
            let text = export_drawing_svg(mesh, &opts).map_err(|e| e.to_string())?;
            fs::write(output, text)
                .map_err(|e| format!("failed to write `{}`: {e}", output.display()))?;
        }
        "dxf" => {
            let opts = DrawingOptions {
                title: doc.name.clone(),
                ..DrawingOptions::default()
            };
            let text = export_drawing_dxf(mesh, &opts).map_err(|e| e.to_string())?;
            fs::write(output, text)
                .map_err(|e| format!("failed to write `{}`: {e}", output.display()))?;
        }
        _ => write_mesh_output(mesh, &doc.name, output, ascii, schema.into())?,
    }

    let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
    println!(
        "Built `{}` ({} features evaluated{}) -> {} in {:.2} ms",
        doc.name,
        report.evaluated_nodes.len(),
        if parallel { ", parallel" } else { "" },
        output.display(),
        elapsed_ms
    );

    if stats {
        let m = analyze_mesh(mesh);
        println!("  triangles: {}", m.triangle_count);
        println!("  vertices:  {}", m.vertex_count);
        println!(
            "  aabb_min:  [{:.4}, {:.4}, {:.4}]",
            m.bbox_min[0], m.bbox_min[1], m.bbox_min[2]
        );
        println!(
            "  aabb_max:  [{:.4}, {:.4}, {:.4}]",
            m.bbox_max[0], m.bbox_max[1], m.bbox_max[2]
        );
        println!("  volume:    {:.6}", m.volume);
        println!("  area:      {:.6}", m.surface_area);
        println!("  watertight:{}", m.watertight);
        println!("  euler:     {}", m.euler_characteristic);
    }

    Ok(())
}

fn run_import_step(
    input: &Path,
    output: Option<&Path>,
    schema: CliStepSchema,
    segments: usize,
    do_repair: bool,
    json: bool,
) -> Result<(), String> {
    let text = fs::read_to_string(input)
        .map_err(|e| format!("failed to read `{}`: {e}", input.display()))?;
    let opts = StepImportOptions {
        curve_segments: segments.max(8),
        ..StepImportOptions::default()
    };
    let (mut mesh, step_rep) = import_step_mesh_with_options(&text, opts)
        .map_err(|e| format!("STEP import failed for `{}`: {e}", input.display()))?;
    let repair_rep = if do_repair {
        let (fixed, rep) = repair_mesh(&mesh, 1e-6);
        mesh = fixed;
        Some(rep)
    } else {
        None
    };

    if let Some(out_path) = output {
        write_mesh_output(
            &mesh,
            &step_rep.product_name,
            out_path,
            false,
            schema.into(),
        )?;
    }

    let m = analyze_mesh(&mesh);
    let mass = compute_mass_properties(&mesh, 1.0).ok();

    if json {
        let val = serde_json::json!({
            "step": step_rep,
            "mesh": m,
            "mass_properties": mass,
            "repair": repair_rep,
        });
        let out = serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?;
        println!("{out}");
    } else {
        println!("Imported STEP: {}", input.display());
        println!("  schema:        {}", step_rep.schema);
        println!("  product:       {}", step_rep.product_name);
        println!("  valid:         {}", step_rep.valid);
        println!("  entities:      {}", step_rep.total_entities);
        println!("  faces:         {}", step_rep.advanced_face_count);
        println!("  triangles:     {}", m.triangle_count);
        println!("  vertices:      {}", m.vertex_count);
        println!("  volume:        {:.6}", m.volume);
        println!("  area:          {:.6}", m.surface_area);
        println!("  watertight:    {}", m.watertight);
        println!("  euler:         {}", m.euler_characteristic);
        if let Some(out_path) = output {
            println!("  exported:      {}", out_path.display());
        }
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_import_dxf(
    input: &Path,
    height: f64,
    symmetric: bool,
    revolve: Option<CliRevolveAxis>,
    angle: f64,
    segments: usize,
    output: Option<&Path>,
    schema: CliStepSchema,
    json: bool,
) -> Result<(), String> {
    let text = fs::read_to_string(input)
        .map_err(|e| format!("failed to read `{}`: {e}", input.display()))?;
    let opts = DxfImportOptions {
        curve_segments: segments.max(8),
        ..DxfImportOptions::default()
    };

    let (mesh_opt, dxf_doc) = if let Some(ax) = revolve {
        let (m, d) = dxf_to_revolve(&text, ax.into(), angle, segments.max(12), &opts)
            .map_err(|e| format!("DXF revolve failed for `{}`: {e}", input.display()))?;
        (Some(m), d)
    } else if output.is_some() || height > 0.0 {
        match dxf_to_pad(&text, height, symmetric, &opts) {
            Ok((m, d)) => (Some(m), d),
            Err(e) if output.is_none() => {
                let d = import_dxf_2d(&text, &opts)
                    .map_err(|ie| format!("DXF import failed for `{}`: {ie}", input.display()))?;
                let _ = e;
                (None, d)
            }
            Err(e) => return Err(format!("DXF pad failed for `{}`: {e}", input.display())),
        }
    } else {
        let d = import_dxf_2d(&text, &opts)
            .map_err(|e| format!("DXF import failed for `{}`: {e}", input.display()))?;
        (None, d)
    };

    let name = input
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("dxf_part");
    if let (Some(out_path), Some(ref mesh)) = (output, &mesh_opt) {
        write_mesh_output(mesh, name, out_path, false, schema.into())?;
    }

    let metrics = mesh_opt.as_ref().map(analyze_mesh);
    if json {
        let val = serde_json::json!({
            "dxf": {
                "acad_version": dxf_doc.acad_version,
                "entity_count": dxf_doc.entities.len(),
                "closed_loops": dxf_doc.closed_loops.len(),
                "profiles": dxf_doc.profiles.len(),
                "layers": dxf_doc.layers,
            },
            "mesh": metrics,
        });
        let out = serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?;
        println!("{out}");
    } else {
        println!("Imported DXF: {}", input.display());
        println!("  acad_version: {}", dxf_doc.acad_version);
        println!("  entities:     {}", dxf_doc.entities.len());
        println!("  closed_loops: {}", dxf_doc.closed_loops.len());
        println!("  profiles:     {}", dxf_doc.profiles.len());
        if let Some(m) = metrics {
            println!("  triangles:    {}", m.triangle_count);
            println!("  volume:       {:.6}", m.volume);
            println!("  watertight:   {}", m.watertight);
            println!("  euler:        {}", m.euler_characteristic);
        }
        if let Some(out_path) = output {
            println!("  exported:     {}", out_path.display());
        }
    }
    Ok(())
}

fn run_inspect(path: &Path, density: f64, json: bool) -> Result<(), String> {
    let ext = file_ext_lower(path);
    if ext == "step" || ext == "stp" {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("failed to read `{}`: {e}", path.display()))?;
        let (mesh, step_rep) = import_step_mesh(&text)
            .map_err(|e| format!("STEP validation failed for `{}`: {e}", path.display()))?;
        let diag = diagnose_mesh(&mesh);
        let mass = compute_mass_properties(&mesh, density).ok();
        let m = &diag.metrics;
        if json {
            let val = serde_json::json!({
                "step": step_rep,
                "mesh": m,
                "diagnostics": diag,
                "mass_properties": mass,
            });
            let out = serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?;
            println!("{out}");
        } else {
            println!("STEP: {}", path.display());
            println!("  schema:        {}", step_rep.schema);
            println!("  product:       {}", step_rep.product_name);
            println!("  valid:         {}", step_rep.valid);
            println!("  entities:      {}", step_rep.total_entities);
            println!("  dangling_refs: {}", step_rep.dangling_refs.len());
            println!("  faces:         {}", step_rep.advanced_face_count);
            println!("  vertices:      {}", m.vertex_count);
            println!("  volume:        {:.6}", m.volume);
            println!("  watertight:    {}", m.watertight);
            println!("  euler:         {}", m.euler_characteristic);
            if let Some(mp) = mass {
                println!(
                    "  center_of_mass:[{:.6}, {:.6}, {:.6}]",
                    mp.center_of_mass[0], mp.center_of_mass[1], mp.center_of_mass[2]
                );
                println!(
                    "  inertia_com:   Ixx={:.6} Iyy={:.6} Izz={:.6} Ixy={:.6} Ixz={:.6} Iyz={:.6}",
                    mp.ixx, mp.iyy, mp.izz, mp.ixy, mp.ixz, mp.iyz
                );
            }
        }
        return Ok(());
    }

    let mesh = load_mesh(path)?;
    let diag = diagnose_mesh(&mesh);
    let mass = compute_mass_properties(&mesh, density).ok();
    let m = &diag.metrics;

    if json {
        let val = serde_json::json!({
            "mesh": m,
            "diagnostics": diag,
            "mass_properties": mass,
        });
        let out = serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?;
        println!("{out}");
    } else {
        println!("Mesh: {}", path.display());
        println!("  triangles:     {}", m.triangle_count);
        println!("  vertices:      {}", m.vertex_count);
        println!("  edges:         {}", m.edge_count);
        println!(
            "  aabb_min:      [{:.6}, {:.6}, {:.6}]",
            m.bbox_min[0], m.bbox_min[1], m.bbox_min[2]
        );
        println!(
            "  aabb_max:      [{:.6}, {:.6}, {:.6}]",
            m.bbox_max[0], m.bbox_max[1], m.bbox_max[2]
        );
        println!("  volume:        {:.6}", m.volume);
        println!("  signed_volume: {:.6}", m.signed_volume);
        println!("  area:          {:.6}", m.surface_area);
        println!("  watertight:    {}", m.watertight);
        println!("  euler:         {}", m.euler_characteristic);
        println!(
            "  components:    {} (inverted={})",
            diag.connected_components, diag.inverted_components
        );
        if let Some(mp) = mass {
            println!(
                "  mass:          {:.6} (density={:.4})",
                mp.mass, mp.density
            );
            println!(
                "  center_of_mass:[{:.6}, {:.6}, {:.6}]",
                mp.center_of_mass[0], mp.center_of_mass[1], mp.center_of_mass[2]
            );
            println!(
                "  inertia_com:   Ixx={:.6} Iyy={:.6} Izz={:.6} Ixy={:.6} Ixz={:.6} Iyz={:.6}",
                mp.ixx, mp.iyy, mp.izz, mp.ixy, mp.ixz, mp.iyz
            );
        }
    }

    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_repair(
    input: &Path,
    output: &Path,
    tol: f64,
    min_area: f64,
    no_fill_holes: bool,
    max_hole_edges: usize,
    strategy: CliHoleFillStrategy,
    schema: CliStepSchema,
    json: bool,
) -> Result<(), String> {
    let mesh = load_mesh(input)?;
    let opts = MeshHealOptions {
        weld_tol: tol,
        min_triangle_area: min_area,
        fill_holes: !no_fill_holes,
        max_hole_edges,
        hole_fill_strategy: strategy.into(),
        ..MeshHealOptions::default()
    };
    let (repaired, rep) =
        heal_mesh(&mesh, &opts).map_err(|e| format!("mesh repair failed: {e}"))?;
    let name = input
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("repaired");
    write_mesh_output(&repaired, name, output, false, schema.into())?;

    if json {
        let out = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
        println!("{out}");
    } else {
        println!("Repaired: {} -> {}", input.display(), output.display());
        println!("  welded_vertices:    {}", rep.welded_vertices);
        println!(
            "  degenerates_dropped:{} (invalid={}, dup={}, fins={})",
            rep.dropped_degenerate_triangles,
            rep.dropped_invalid_triangles,
            rep.dropped_duplicate_triangles,
            rep.removed_non_manifold_fins
        );
        println!(
            "  holes_filled:       {}/{} (+{} cap tris)",
            rep.holes_filled, rep.holes_detected, rep.hole_cap_triangles_added
        );
        println!(
            "  open_edges:         {} -> {}",
            rep.before_open_edges, rep.after_open_edges
        );
        println!("  flipped_triangles:  {}", rep.flipped_triangles);
        println!("  inverted_fixed:     {}", rep.inverted_components_fixed);
        println!(
            "  watertight:         {} -> {} (proven={})",
            rep.before.metrics.watertight, rep.after.metrics.watertight, rep.watertight_proven
        );
        println!(
            "  signed_volume:      {:.6} -> {:.6}",
            rep.before.metrics.signed_volume, rep.after.metrics.signed_volume
        );
        println!(
            "  euler:              {} -> {}",
            rep.before.metrics.euler_characteristic, rep.after.metrics.euler_characteristic
        );
    }
    Ok(())
}

fn run_check_assembly(path: &Path, tol: f64, json: bool) -> Result<bool, String> {
    let raw = fs::read_to_string(path)
        .map_err(|e| format!("failed to read `{}`: {e}", path.display()))?;
    let asm = Assembly::from_json(&raw)
        .map_err(|e| format!("invalid assembly JSON `{}`: {e}", path.display()))?;
    let (_, rep) = asm
        .solve_and_check(tol)
        .map_err(|e| format!("assembly solve failed: {e}"))?;

    if json {
        let out = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
        println!("{out}");
    } else {
        println!("Assembly: {}", rep.name);
        println!("  parts:              {}", rep.part_count);
        println!(
            "  mates:              {} (satisfied={}, max_res={:.2e}, iters={})",
            rep.mate_count, rep.mates_satisfied, rep.max_mate_residual, rep.iterations
        );
        println!("  broadphase_pairs:   {}", rep.broadphase_pairs);
        println!(
            "  interference:       {} (pairs={}, total_vol={:.6})",
            rep.has_interference,
            rep.collisions.len(),
            rep.total_interference_volume
        );
        for c in &rep.collisions {
            println!(
                "    COLLISION {} <-> {}: vol={:.6} (tri_hits={})",
                c.part_a, c.part_b, c.interference_volume, c.intersecting_triangle_pairs
            );
        }
    }

    Ok(rep.mates_satisfied && !rep.has_interference)
}

fn run_diff(a_path: &Path, b_path: &Path, tol: f64, json: bool) -> Result<bool, String> {
    let mesh_a = load_mesh(a_path)?;
    let mesh_b = load_mesh(b_path)?;
    let report = diff_meshes(&mesh_a, &mesh_b, tol);

    if json {
        let out = serde_json::to_string_pretty(&report).map_err(|e| e.to_string())?;
        println!("{out}");
    } else {
        println!("Diff: {} vs {}", a_path.display(), b_path.display());
        println!(
            "  triangles:          {} vs {}",
            report.metrics_a.triangle_count, report.metrics_b.triangle_count
        );
        println!(
            "  volume:             {:.6} vs {:.6} (diff={:.6}, rel={:.4}%)",
            report.metrics_a.volume,
            report.metrics_b.volume,
            report.volume_diff,
            report.volume_rel_diff * 100.0
        );
        println!(
            "  area:               {:.6} vs {:.6} (diff={:.6})",
            report.metrics_a.surface_area, report.metrics_b.surface_area, report.area_diff
        );
        println!("  bbox_max_diff:      {:.6}", report.bbox_max_diff);
        println!("  hausdorff_distance: {:.6}", report.hausdorff_distance);
        println!(
            "  watertight:         {} vs {}",
            report.metrics_a.watertight, report.metrics_b.watertight
        );
        println!(
            "  euler:              {} vs {}",
            report.metrics_a.euler_characteristic, report.metrics_b.euler_characteristic
        );
        println!(
            "  status:             {} (tol={})",
            if report.within_tolerance {
                "PASS"
            } else {
                "FAIL"
            },
            report.tolerance
        );
    }

    Ok(report.within_tolerance)
}

fn parse_views(spec: &str) -> Result<Vec<ProjectionView>, String> {
    let mut views = Vec::new();
    for tok in spec.split(',') {
        let s = tok.trim().to_ascii_lowercase();
        if s.is_empty() {
            continue;
        }
        let v = match s.as_str() {
            "top" | "xy" => ProjectionView::Top,
            "front" | "xz" => ProjectionView::Front,
            "right" | "yz" => ProjectionView::Right,
            "iso" | "isometric" => ProjectionView::Isometric,
            other => {
                return Err(format!(
                    "unknown projection view `{other}` (expected top, front, right, isometric)"
                ));
            }
        };
        views.push(v);
    }
    if views.is_empty() {
        return Err("at least one projection view is required".to_string());
    }
    Ok(views)
}

#[allow(clippy::too_many_arguments)]
fn run_drawing(
    input: &Path,
    output: &Path,
    title: Option<&str>,
    views_spec: &str,
    crease_angle: f64,
    no_hidden: bool,
    no_dims: bool,
    json: bool,
) -> Result<(), String> {
    let mesh = load_mesh(input)?;
    let views = parse_views(views_spec)?;
    let default_title = input
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("FREECAD-RS DRAWING");
    let opts = DrawingOptions {
        title: title.unwrap_or(default_title).to_string(),
        views,
        include_hidden_lines: !no_hidden,
        crease_angle_deg: crease_angle,
        include_dimensions: !no_dims,
    };

    if let Some(parent) = output.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("failed to create output dir `{}`: {e}", parent.display()))?;
        }
    }

    let projections = project_mesh_views(&mesh, &opts).map_err(|e| e.to_string())?;
    let ext = file_ext_lower(output);
    let (format_name, validation_json) = match ext.as_str() {
        "dxf" => {
            let dxf = export_drawing_dxf(&mesh, &opts).map_err(|e| e.to_string())?;
            let rep = validate_dxf_r12(&dxf).map_err(|e| e.to_string())?;
            fs::write(output, &dxf)
                .map_err(|e| format!("failed to write `{}`: {e}", output.display()))?;
            (
                "dxf_r12",
                serde_json::to_value(rep).map_err(|e| e.to_string())?,
            )
        }
        _ => {
            let svg = export_drawing_svg(&mesh, &opts).map_err(|e| e.to_string())?;
            let rep = validate_svg_drawing(&svg).map_err(|e| e.to_string())?;
            fs::write(output, &svg)
                .map_err(|e| format!("failed to write `{}`: {e}", output.display()))?;
            ("svg", serde_json::to_value(rep).map_err(|e| e.to_string())?)
        }
    };

    let total_visible: usize = projections.iter().map(|p| p.visible_count).sum();
    let total_hidden: usize = projections.iter().map(|p| p.hidden_count).sum();

    if json {
        let view_summaries: Vec<_> = projections
            .iter()
            .map(|p| {
                serde_json::json!({
                    "view": p.view,
                    "label": p.label,
                    "visible_edges": p.visible_count,
                    "hidden_edges": p.hidden_count,
                    "width_mm": p.width,
                    "height_mm": p.height,
                })
            })
            .collect();
        let val = serde_json::json!({
            "format": format_name,
            "output": output.display().to_string(),
            "views": view_summaries,
            "total_visible_edges": total_visible,
            "total_hidden_edges": total_hidden,
            "validation": validation_json,
        });
        let out = serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?;
        println!("{out}");
    } else {
        println!(
            "Drawing ({format_name}): {} -> {}",
            input.display(),
            output.display()
        );
        for p in &projections {
            println!(
                "  {:<12} visible={:<4} hidden={:<4} size={:.2} x {:.2} mm",
                p.label, p.visible_count, p.hidden_count, p.width, p.height
            );
        }
        println!("  total edges: visible={total_visible} hidden={total_hidden}");
    }
    Ok(())
}

fn run_sheetmetal(
    spec_path: &Path,
    folded_out: Option<&Path>,
    flat_out: Option<&Path>,
    schema: CliStepSchema,
    json: bool,
) -> Result<(), String> {
    let raw = fs::read_to_string(spec_path)
        .map_err(|e| format!("failed to read `{}`: {e}", spec_path.display()))?;
    let part: SheetMetalPart = serde_json::from_str(&raw)
        .map_err(|e| format!("invalid sheet-metal JSON `{}`: {e}", spec_path.display()))?;
    let res = build_sheet_metal(&part).map_err(|e| format!("sheet-metal build failed: {e}"))?;

    if let Some(out_path) = folded_out {
        write_mesh_output(&res.folded_mesh, &part.name, out_path, false, schema.into())?;
    }
    if let Some(out_path) = flat_out {
        if let Some(parent) = out_path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent).map_err(|e| {
                    format!("failed to create output dir `{}`: {e}", parent.display())
                })?;
            }
        }
        let ext = file_ext_lower(out_path);
        let content = if ext == "svg" {
            export_flat_pattern_svg(&res.flat_pattern).map_err(|e| e.to_string())?
        } else {
            export_flat_pattern_dxf(&res.flat_pattern).map_err(|e| e.to_string())?
        };
        fs::write(out_path, content)
            .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
    }

    if json {
        let val = serde_json::json!({
            "name": part.name,
            "folded_volume": res.folded_volume,
            "analytical_folded_volume": res.analytical_folded_volume,
            "folded_watertight": res.folded_watertight,
            "folded_euler": res.folded_euler,
            "flat_pattern": res.flat_pattern,
        });
        let out = serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?;
        println!("{out}");
    } else {
        let fp = &res.flat_pattern;
        println!("Sheet Metal Part: {}", fp.name);
        println!(
            "  folded solid:  vol={:.4} mm^3 (analytical={:.4}) wt={} euler={}",
            res.folded_volume,
            res.analytical_folded_volume,
            res.folded_watertight,
            res.folded_euler
        );
        println!(
            "  flat blank:    {:.3} x {:.3} mm (area={:.3} mm^2, cut_perim={:.3} mm)",
            fp.flat_width, fp.flat_length, fp.flat_area, fp.cut_perimeter
        );
        println!(
            "  bends ({}):     total_BA={:.4} mm",
            fp.bends.len(),
            fp.total_bend_allowance
        );
        for b in &fp.bends {
            println!(
                "    - {:<10} angle={:+.1}deg R={:.2} K={:.2} BA={:.4} OSSB={:.4} BD={:.4}",
                b.flange_id,
                b.bend_angle_deg,
                b.inner_radius,
                b.k_factor,
                b.bend_allowance,
                b.outside_setback,
                b.bend_deduction
            );
        }
        if let Some(p) = folded_out {
            println!("  folded output: {}", p.display());
        }
        if let Some(p) = flat_out {
            println!("  flat output:   {}", p.display());
        }
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_slice(
    input: &Path,
    layer_height: f64,
    nozzle: f64,
    filament: f64,
    infill: f64,
    walls: usize,
    output: Option<&Path>,
    json: bool,
) -> Result<(), String> {
    let mesh = load_mesh(input)?;
    let opts = SliceOptions {
        layer_height,
        nozzle_diameter: nozzle,
        filament_diameter: filament,
        infill_density: infill,
        wall_count: walls,
        ..SliceOptions::default()
    };
    let result = slice_mesh(&mesh, &opts).map_err(|e| format!("slice failed: {e}"))?;

    if let Some(out_path) = output {
        if let Some(parent) = out_path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent).map_err(|e| {
                    format!("failed to create output dir `{}`: {e}", parent.display())
                })?;
            }
        }
        let gcode = generate_gcode(&result.layers, &result.estimate, &opts, None);
        fs::write(out_path, gcode)
            .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
    }

    if json {
        let val = serde_json::json!({
            "estimate": result.estimate,
            "layer_count": result.layers.len(),
            "gcode_preview_lines": result.gcode_preview.lines().count(),
        });
        let out = serde_json::to_string_pretty(&val).map_err(|e| e.to_string())?;
        println!("{out}");
    } else {
        let e = &result.estimate;
        println!("Sliced: {}", input.display());
        println!(
            "  layers:        {} (layer_height={:.3} mm)",
            e.layer_count, e.layer_height_mm
        );
        println!(
            "  build size:    {:.2} x {:.2} x {:.2} mm",
            e.build_size_mm[0], e.build_size_mm[1], e.build_size_mm[2]
        );
        println!(
            "  volume:        riemann={:.3} mm^3 vs mesh={:.3} mm^3 (rel_err={:.3}%)",
            e.riemann_volume_mm3,
            e.mesh_volume_mm3,
            e.volume_convergence_rel_err * 100.0
        );
        println!(
            "  contour len:   {:.2} mm (travel={:.2} mm)",
            e.total_contour_length_mm, e.total_travel_length_mm
        );
        println!(
            "  filament:      {:.2} mm ({:.2} g, extruded={:.2} mm^3)",
            e.filament_length_mm, e.filament_mass_g, e.extruded_volume_mm3
        );
        println!("  est. time:     {:.1} s", e.estimated_print_time_s);
        if let Some(p) = output {
            println!("  gcode output:  {}", p.display());
        }
    }
    Ok(())
}

fn run_section(
    input: &Path,
    plane_spec: &str,
    svg_out: Option<&Path>,
    json: bool,
) -> Result<(), String> {
    let mesh = load_mesh(input)?;
    let plane = SectionPlane::parse_str(plane_spec).map_err(|e| e.to_string())?;
    let props = analyze_mesh_section(&mesh, &plane)
        .map_err(|e| format!("cross-section analysis failed: {e}"))?;

    if let Some(out_path) = svg_out {
        if let Some(parent) = out_path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent).map_err(|e| {
                    format!("failed to create output dir `{}`: {e}", parent.display())
                })?;
            }
        }
        let title = input
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("section");
        let svg = export_section_svg(&props, title).map_err(|e| e.to_string())?;
        fs::write(out_path, svg)
            .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
    }

    if json {
        let out = serde_json::to_string_pretty(&props).map_err(|e| e.to_string())?;
        println!("{out}");
    } else {
        println!("Cross-Section ({plane_spec}): {}", input.display());
        println!(
            "  loops:         {} outer, {} hole(s)",
            props.outer_loop_count, props.hole_loop_count
        );
        println!(
            "  area:          {:.6} mm^2 (perimeter={:.4} mm)",
            props.area, props.perimeter
        );
        println!(
            "  centroid UV:   [{:.6}, {:.6}] mm (3D: [{:.4}, {:.4}, {:.4}])",
            props.centroid[0],
            props.centroid[1],
            props.centroid_3d[0],
            props.centroid_3d[1],
            props.centroid_3d[2]
        );
        println!(
            "  moments:       Ix={:.4} Iy={:.4} Ixy={:.4} J={:.4} mm^4",
            props.ix, props.iy, props.ixy, props.polar_j
        );
        println!(
            "  principal:     Imax={:.4} Imin={:.4} mm^4 (angle={:.3} deg)",
            props.i_max, props.i_min, props.principal_angle_deg
        );
        println!(
            "  modulus/gyr:   Sx={:.4} Sy={:.4} mm^3 | rx={:.4} ry={:.4} mm",
            props.section_modulus_x,
            props.section_modulus_y,
            props.radius_of_gyration_x,
            props.radius_of_gyration_y
        );
        if let Some(p) = svg_out {
            println!("  svg output:    {}", p.display());
        }
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_cam(
    input: &Path,
    tool_diameter: f64,
    stepdown: f64,
    stepover: f64,
    feed_rate: f64,
    plunge_rate: f64,
    spindle_rpm: u32,
    safe_z: f64,
    slice_z: Option<f64>,
    depth: Option<f64>,
    tabs: Option<usize>,
    mesh_out: Option<&Path>,
    dxf_out: Option<&Path>,
    schema: CliStepSchema,
    output: Option<&Path>,
    svg_out: Option<&Path>,
    json: bool,
) -> Result<(), String> {
    let t0 = Instant::now();
    let ext = file_ext_lower(input);
    if ext == "json" {
        let raw = fs::read_to_string(input)
            .map_err(|e| format!("failed to read `{}`: {e}", input.display()))?;
        if let Ok(disk_spec) = serde_json::from_str::<DiskCamSpec>(&raw) {
            let res = synthesize_disk_cam(&disk_spec)
                .map_err(|e| format!("disk cam synthesis failed: {e}"))?;
            let step_schema: StepSchema = schema.into();

            let mut target_mesh = mesh_out.map(Path::to_path_buf);
            let mut target_dxf = dxf_out.map(Path::to_path_buf);
            let mut target_svg = svg_out.map(Path::to_path_buf);
            let mut target_json: Option<PathBuf> = None;

            if let Some(out_path) = output {
                match file_ext_lower(out_path).as_str() {
                    "dxf" => {
                        if target_dxf.is_none() {
                            target_dxf = Some(out_path.to_path_buf());
                        }
                    }
                    "svg" => {
                        if target_svg.is_none() {
                            target_svg = Some(out_path.to_path_buf());
                        }
                    }
                    "json" => target_json = Some(out_path.to_path_buf()),
                    "stl" | "obj" | "glb" | "gltf" | "3mf" | "step" | "stp" => {
                        if target_mesh.is_none() {
                            target_mesh = Some(out_path.to_path_buf());
                        }
                    }
                    _ => target_json = Some(out_path.to_path_buf()),
                }
            }

            if let Some(mp) = target_mesh.as_deref() {
                let mesh = res.mesh.as_ref().ok_or_else(|| {
                    "disk cam did not generate a 3D mesh (undercut detected or build_3d=false)"
                        .to_string()
                })?;
                write_mesh_output(mesh, &res.report.name, mp, false, step_schema)?;
            }
            if let Some(dp) = target_dxf.as_deref() {
                let dxf = export_disk_cam_dxf(&res)
                    .map_err(|e| format!("disk cam DXF export failed: {e}"))?;
                if let Some(parent) = dp.parent() {
                    if !parent.as_os_str().is_empty() {
                        fs::create_dir_all(parent).map_err(|e| {
                            format!("failed to create output dir `{}`: {e}", parent.display())
                        })?;
                    }
                }
                fs::write(dp, dxf)
                    .map_err(|e| format!("failed to write `{}`: {e}", dp.display()))?;
            }
            if let Some(sp) = target_svg.as_deref() {
                let svg = export_disk_cam_svg(&res)
                    .map_err(|e| format!("disk cam SVG export failed: {e}"))?;
                if let Some(parent) = sp.parent() {
                    if !parent.as_os_str().is_empty() {
                        fs::create_dir_all(parent).map_err(|e| {
                            format!("failed to create output dir `{}`: {e}", parent.display())
                        })?;
                    }
                }
                fs::write(sp, svg)
                    .map_err(|e| format!("failed to write `{}`: {e}", sp.display()))?;
            }
            if let Some(jp) = target_json.as_deref() {
                let txt = serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?;
                if let Some(parent) = jp.parent() {
                    if !parent.as_os_str().is_empty() {
                        fs::create_dir_all(parent).map_err(|e| {
                            format!("failed to create output dir `{}`: {e}", parent.display())
                        })?;
                    }
                }
                fs::write(jp, txt)
                    .map_err(|e| format!("failed to write `{}`: {e}", jp.display()))?;
            }

            let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
            if json {
                let s = serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?;
                println!("{s}");
            } else {
                let r = &res.report;
                println!(
                    "Disk Cam `{}`: Rb={:.2}mm Rp={:.2}mm lift={:.2}mm t={:.2}mm | elapsed={:.2} ms",
                    r.name,
                    r.base_circle_radius_mm,
                    r.prime_circle_radius_mm,
                    r.max_lift_mm,
                    r.thickness_mm,
                    elapsed_ms
                );
                println!(
                    "  SVAJ:       v_max={:.2} mm/s | a_max={:.2} mm/s^2 | j_max={:.2} mm/s^3 | finite_jerk={} | C3={}",
                    r.peak_velocity_mm_s,
                    r.peak_acceleration_mm_s2,
                    r.peak_interior_jerk_mm_s3,
                    r.finite_jerk,
                    r.jerk_continuous
                );
                println!(
                    "  checks:     alpha_max={:.2}deg (ok={}) | rho_min={:.2}mm vs Rr={:.2}mm (undercut_safe={}) | valid={}",
                    r.max_pressure_angle_deg,
                    r.pressure_angle_ok,
                    r.min_convex_pitch_curvature_radius_mm,
                    r.roller_radius_mm,
                    r.undercut_safe,
                    r.design_valid
                );
                println!(
                    "  3D mesh:    vol={:?} mm^3 (analytical={:.2}) | watertight={} | euler={:?}",
                    r.mesh_volume_mm3,
                    r.analytical_volume_mm3,
                    r.mesh_watertight,
                    r.mesh_euler_characteristic
                );
            }
            return Ok(());
        }
    }
    let spec: CamJobSpec = if ext == "json" {
        let raw = fs::read_to_string(input)
            .map_err(|e| format!("failed to read `{}`: {e}", input.display()))?;
        if let Ok(cam_spec) = serde_json::from_str::<CamJobSpec>(&raw) {
            cam_spec
        } else {
            let mesh = load_mesh(input)?;
            let name = input
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("cnc_part");
            let tool = CamToolParams {
                tool_diameter,
                stepdown,
                stepover,
                feed_rate,
                plunge_rate,
                spindle_rpm,
                safe_z,
                ..CamToolParams::default()
            };
            let tab_spec = tabs.map(|count| HoldingTabs {
                count,
                width: (tool_diameter * 1.2).max(4.0),
                height: (stepdown * 1.2).max(1.5),
            });
            cam_job_from_mesh(&mesh, name, tool, slice_z, depth, tab_spec)
                .map_err(|e| format!("CAM derivation failed: {e}"))?
        }
    } else {
        let mesh = load_mesh(input)?;
        let name = input
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("cnc_part");
        let tool = CamToolParams {
            tool_diameter,
            stepdown,
            stepover,
            feed_rate,
            plunge_rate,
            spindle_rpm,
            safe_z,
            ..CamToolParams::default()
        };
        let tab_spec = tabs.map(|count| HoldingTabs {
            count,
            width: (tool_diameter * 1.2).max(4.0),
            height: (stepdown * 1.2).max(1.5),
        });
        cam_job_from_mesh(&mesh, name, tool, slice_z, depth, tab_spec)
            .map_err(|e| format!("CAM derivation failed: {e}"))?
    };

    let res = generate_cam_toolpaths(&spec).map_err(|e| format!("CAM generation failed: {e}"))?;

    if let Some(out_path) = output {
        if let Some(parent) = out_path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent).map_err(|e| {
                    format!("failed to create output dir `{}`: {e}", parent.display())
                })?;
            }
        }
        fs::write(out_path, &res.gcode)
            .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
    }

    if let Some(svg_path) = svg_out {
        let svg = export_cam_svg(&spec, &res).map_err(|e| format!("CAM SVG export failed: {e}"))?;
        if let Some(parent) = svg_path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent).map_err(|e| {
                    format!("failed to create output dir `{}`: {e}", parent.display())
                })?;
            }
        }
        fs::write(svg_path, svg)
            .map_err(|e| format!("failed to write `{}`: {e}", svg_path.display()))?;
    }

    let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
    if json {
        let out = serde_json::json!({
            "job_name": res.job_name,
            "operations": res.operations,
            "total_rapid_distance_mm": res.total_rapid_distance_mm,
            "total_cutting_distance_mm": res.total_cutting_distance_mm,
            "total_plunge_distance_mm": res.total_plunge_distance_mm,
            "estimated_time_s": res.estimated_time_s,
            "total_pass_count": res.total_pass_count,
            "total_tab_count": res.total_tab_count,
            "total_drill_holes": res.total_drill_holes,
            "max_gouge_mm": res.max_gouge_mm,
            "zero_gouge_verified": res.zero_gouge_verified,
            "gcode_bytes": res.gcode.len(),
            "elapsed_ms": elapsed_ms,
        });
        let s = serde_json::to_string_pretty(&out).map_err(|e| e.to_string())?;
        println!("{s}");
    } else {
        println!(
            "CAM `{}`: {} ops | passes={} | tabs={} | drills={} | elapsed={:.2} ms",
            res.job_name,
            res.operations.len(),
            res.total_pass_count,
            res.total_tab_count,
            res.total_drill_holes,
            elapsed_ms
        );
        println!(
            "  distances: cut={:.2} mm | plunge={:.2} mm | rapid={:.2} mm | est={:.1} s",
            res.total_cutting_distance_mm,
            res.total_plunge_distance_mm,
            res.total_rapid_distance_mm,
            res.estimated_time_s
        );
        println!(
            "  zero-gouge: {} (max_gouge={:.5} mm) | gcode={} B",
            res.zero_gouge_verified,
            res.max_gouge_mm,
            res.gcode.len()
        );
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_stress(
    input: &Path,
    plane_str: &str,
    material_name: &str,
    support_str: &str,
    load: f64,
    length: Option<f64>,
    axial: f64,
    axis_str: &str,
    min_sf: f64,
    json: bool,
) -> Result<(), String> {
    let t0 = Instant::now();
    let mesh = load_mesh(input)?;
    let plane = SectionPlane::parse_str(plane_str).map_err(|e| e.to_string())?;
    let mat = material_by_name(material_name).map_err(|e| e.to_string())?;
    let support = BeamSupportCase::parse_str(support_str).map_err(|e| e.to_string())?;
    let bending_axis = BendingAxis::parse_str(axis_str).map_err(|e| e.to_string())?;
    let spec = BeamLoadSpec {
        support,
        span_length_mm: length,
        load_value: load,
        axial_load_n: axial,
        bending_axis,
        required_safety_factor: min_sf,
    };
    let rep = analyze_mesh_beam_stress(&mesh, &plane, &mat, &spec)
        .map_err(|e| format!("beam stress analysis failed: {e}"))?;
    let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;

    if json {
        let s = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
        println!("{s}");
    } else {
        println!(
            "Beam Stress `{}` ({:?}, material={}, L={:.2} mm, elapsed={:.2} ms):",
            input.display(),
            rep.support,
            rep.material.name,
            rep.span_length_mm,
            elapsed_ms
        );
        println!(
            "  section:    A={:.3} mm^2 | I={:.3} mm^4 | S={:.3} mm^3 | c={:.3} mm",
            rep.cross_section_area_mm2,
            rep.effective_moment_of_inertia_mm4,
            rep.effective_section_modulus_mm3,
            rep.extreme_fiber_distance_mm
        );
        println!(
            "  bending:    M_max={:.2} N*mm | sigma_b={:.3} MPa | sigma_a={:.3} MPa | sigma_max={:.3} MPa",
            rep.max_bending_moment_n_mm,
            rep.max_bending_stress_mpa,
            rep.axial_stress_mpa,
            rep.max_combined_stress_mpa
        );
        println!(
            "  deflection: delta_max={:.4} mm (L/{:.1}) | SF_yield={:.3} (req {:.2}) -> {}",
            rep.max_deflection_mm,
            rep.deflection_span_ratio,
            rep.safety_factor_yield,
            rep.required_safety_factor,
            if rep.passes_yield { "PASS" } else { "FAIL" }
        );
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_bom(
    assembly_path: &Path,
    format: CliBomFormat,
    tol: f64,
    output: Option<&Path>,
    explode: f64,
    exploded_glb: Option<&Path>,
    exploded_svg: Option<&Path>,
    json: bool,
) -> Result<(), String> {
    let raw = fs::read_to_string(assembly_path)
        .map_err(|e| format!("failed to read `{}`: {e}", assembly_path.display()))?;
    let asm = Assembly::from_json(&raw).map_err(|e| format!("invalid assembly JSON: {e}"))?;

    let need_explode = exploded_glb.is_some() || exploded_svg.is_some();
    let (bom, exploded_opt) = if need_explode {
        let (exp, report) = asm
            .explode(tol, explode)
            .map_err(|e| format!("assembly explode/BOM failed: {e}"))?;
        (report, Some(exp))
    } else {
        let (_, report) = asm
            .compute_bom(tol)
            .map_err(|e| format!("assembly BOM failed: {e}"))?;
        (report, None)
    };

    if let Some(exp) = &exploded_opt {
        if let Some(glb_path) = exploded_glb {
            let bytes =
                export_exploded_glb(exp).map_err(|e| format!("exploded GLB export failed: {e}"))?;
            if let Some(parent) = glb_path.parent() {
                if !parent.as_os_str().is_empty() {
                    fs::create_dir_all(parent).map_err(|e| e.to_string())?;
                }
            }
            fs::write(glb_path, bytes)
                .map_err(|e| format!("failed to write `{}`: {e}", glb_path.display()))?;
        }
        if let Some(svg_path) = exploded_svg {
            let svg = export_exploded_svg(exp, &bom)
                .map_err(|e| format!("exploded SVG export failed: {e}"))?;
            if let Some(parent) = svg_path.parent() {
                if !parent.as_os_str().is_empty() {
                    fs::create_dir_all(parent).map_err(|e| e.to_string())?;
                }
            }
            fs::write(svg_path, svg)
                .map_err(|e| format!("failed to write `{}`: {e}", svg_path.display()))?;
        }
    }

    let effective_fmt = if json { CliBomFormat::Json } else { format };
    let rendered = match effective_fmt {
        CliBomFormat::Markdown => export_bom_markdown(&bom),
        CliBomFormat::Csv => export_bom_csv(&bom),
        CliBomFormat::Json => export_bom_json(&bom).map_err(|e| e.to_string())?,
    };

    if let Some(out_path) = output {
        if let Some(parent) = out_path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent).map_err(|e| e.to_string())?;
            }
        }
        fs::write(out_path, &rendered)
            .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
    }
    print!("{rendered}");
    if !rendered.ends_with('\n') {
        println!();
    }
    Ok(())
}

fn run_subdivide(input: &Path, output: &Path, iterations: usize, json: bool) -> Result<(), String> {
    let mesh = load_mesh(input)?;
    let (sub, rep) =
        subdivide_loop(&mesh, iterations).map_err(|e| format!("subdivision failed: {e}"))?;
    let name = output
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("subdivided");
    write_mesh_output(&sub, name, output, false, StepSchema::Ap242)?;
    if json {
        let s = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
        println!("{s}");
    } else {
        println!(
            "Subdivided `{}` -> `{}` (iters={}): {} -> {} tris | watertight={} | euler={}",
            input.display(),
            output.display(),
            rep.iterations,
            rep.before_triangles,
            rep.after_triangles,
            rep.watertight,
            rep.euler_characteristic
        );
    }
    Ok(())
}

fn run_decimate(
    input: &Path,
    output: &Path,
    ratio: f64,
    cell_size: Option<f64>,
    json: bool,
) -> Result<(), String> {
    let mesh = load_mesh(input)?;
    let (dec, rep) = if let Some(cs) = cell_size {
        decimate_mesh_clustering(&mesh, cs).map_err(|e| format!("decimation failed: {e}"))?
    } else {
        decimate_mesh_qem(&mesh, ratio).map_err(|e| format!("decimation failed: {e}"))?
    };
    let name = output
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("decimated");
    write_mesh_output(&dec, name, output, false, StepSchema::Ap242)?;
    if json {
        let s = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
        println!("{s}");
    } else {
        println!(
            "Decimated ({}) `{}` -> `{}`: {} -> {} tris ({:.1}% reduction) | vol_err={:.3}% | bbox_err={:.4}mm | watertight={}",
            rep.method,
            input.display(),
            output.display(),
            rep.before_triangles,
            rep.after_triangles,
            rep.reduction_ratio * 100.0,
            rep.volume_rel_err * 100.0,
            rep.bbox_max_err,
            rep.watertight
        );
    }
    Ok(())
}

fn run_kinematics(spec_path: &Path, json: bool) -> Result<(), String> {
    let raw = fs::read_to_string(spec_path)
        .map_err(|e| format!("failed to read `{}`: {e}", spec_path.display()))?;
    let val: serde_json::Value =
        serde_json::from_str(&raw).map_err(|e| format!("invalid kinematics JSON: {e}"))?;
    let mode = val
        .get("mode")
        .and_then(|v| v.as_str())
        .ok_or_else(|| "kinematics JSON missing `mode` field".to_string())?;

    match mode {
        "fourbar" => {
            let linkage: FourBarLinkage = serde_json::from_value(
                val.get("linkage").cloned().unwrap_or_else(|| val.clone()),
            )
            .map_err(|e| format!("invalid fourbar linkage: {e}"))?;
            let start_deg = val
                .get("start_deg")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let end_deg = val
                .get("end_deg")
                .and_then(|v| v.as_f64())
                .unwrap_or(360.0);
            let steps = val.get("steps").and_then(|v| v.as_u64()).unwrap_or(72) as usize;
            let omega = val
                .get("omega_rad_s")
                .and_then(|v| v.as_f64())
                .unwrap_or(1.0);
            let rep = linkage
                .trace_coupler_curve(start_deg, end_deg, steps, omega)
                .map_err(|e| format!("fourbar solver failed: {e}"))?;
            if json {
                let s = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
                println!("{s}");
            } else {
                println!(
                    "Four-Bar {:?} (grashof={}): poses={}/{} | mu=[{:.2}°, {:.2}°] | rocker_sweep={:.2}° | curve_len={:.2}mm | max_res={:.2e}",
                    rep.classification.grashof_class,
                    rep.classification.is_grashof,
                    rep.valid_poses,
                    rep.sample_count,
                    rep.min_transmission_angle_deg,
                    rep.max_transmission_angle_deg,
                    rep.rocker_sweep_deg,
                    rep.coupler_curve_length,
                    rep.max_loop_residual
                );
            }
            Ok(())
        }
        "slider_crank" => {
            let mech: SliderCrankMechanism = serde_json::from_value(
                val.get("mechanism")
                    .cloned()
                    .unwrap_or_else(|| val.clone()),
            )
            .map_err(|e| format!("invalid slider_crank spec: {e}"))?;
            let steps = val.get("steps").and_then(|v| v.as_u64()).unwrap_or(72) as usize;
            let omega = val
                .get("omega_rad_s")
                .and_then(|v| v.as_f64())
                .unwrap_or(100.0);
            let alpha = val
                .get("alpha_rad_s2")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let rep = mech
                .sweep_cycle(steps, omega, alpha)
                .map_err(|e| format!("slider_crank solver failed: {e}"))?;
            if json {
                let s = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
                println!("{s}");
            } else {
                println!(
                    "Slider-Crank (r={:.2}, l={:.2}, e={:.2}): stroke={:.3}mm | TDC={:.3}mm | BDC={:.3}mm | peak_v={:.2}mm/s | peak_a={:.2}mm/s²",
                    rep.crank_radius,
                    rep.rod_length,
                    rep.offset,
                    rep.stroke,
                    rep.x_tdc,
                    rep.x_bdc,
                    rep.peak_velocity,
                    rep.peak_acceleration
                );
            }
            Ok(())
        }
        "gear_train" => {
            let spec: GearTrainSpec =
                serde_json::from_value(val.get("train").cloned().unwrap_or_else(|| val.clone()))
                    .map_err(|e| format!("invalid gear_train spec: {e}"))?;
            let rep =
                solve_gear_train(&spec).map_err(|e| format!("gear_train solver failed: {e}"))?;
            if json {
                let s = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
                println!("{s}");
            } else {
                println!(
                    "Gear Train ({} stages): ratio={:.4} (rev={}) | eff={:.2}% | rpm: {:.1}->{:.2} | torque: {:.2}->{:.2} N·m",
                    rep.stages.len(),
                    rep.total_ratio,
                    rep.direction_reversed,
                    rep.total_efficiency * 100.0,
                    rep.input_rpm,
                    rep.output_rpm,
                    rep.input_torque_nm,
                    rep.output_torque_nm
                );
            }
            Ok(())
        }
        "planetary" => {
            let spec: PlanetaryGearboxSpec = serde_json::from_value(
                val.get("planetary")
                    .cloned()
                    .unwrap_or_else(|| val.clone()),
            )
            .map_err(|e| format!("invalid planetary spec: {e}"))?;
            let rep = solve_planetary_gearbox(&spec)
                .map_err(|e| format!("planetary solver failed: {e}"))?;
            if json {
                let s = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
                println!("{s}");
            } else {
                println!(
                    "Planetary {:?} (valid={}): ratio={:.4} | eff={:.1}% | rpm: {:.1}->{:.2} | torque: {:.2}->{:.2} N·m",
                    rep.mode,
                    rep.assembly_valid,
                    rep.gear_ratio,
                    rep.efficiency * 100.0,
                    rep.input_rpm,
                    rep.output_rpm,
                    rep.input_torque_nm,
                    rep.output_torque_nm
                );
            }
            Ok(())
        }
        "fk" => {
            let chain: KinematicChain = serde_json::from_value(
                val.get("chain")
                    .cloned()
                    .ok_or_else(|| "fk JSON missing `chain`".to_string())?,
            )
            .map_err(|e| format!("invalid kinematic chain: {e}"))?;
            let q: Vec<f64> = serde_json::from_value(
                val.get("joints")
                    .cloned()
                    .ok_or_else(|| "fk JSON missing `joints` array".to_string())?,
            )
            .map_err(|e| format!("invalid joints array: {e}"))?;
            let rep = chain
                .forward_kinematics(&q)
                .map_err(|e| format!("FK failed: {e}"))?;
            if json {
                let s = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
                println!("{s}");
            } else {
                let p = rep.end_effector_position;
                println!(
                    "FK `{}` ({} DOF): TCP=({:.4}, {:.4}, {:.4}) mm | within_limits={}",
                    chain.name,
                    q.len(),
                    p.0,
                    p.1,
                    p.2,
                    rep.within_limits
                );
            }
            Ok(())
        }
        "ik_position" => {
            let chain: KinematicChain = serde_json::from_value(
                val.get("chain")
                    .cloned()
                    .ok_or_else(|| "ik_position JSON missing `chain`".to_string())?,
            )
            .map_err(|e| format!("invalid kinematic chain: {e}"))?;
            let tgt: [f64; 3] = serde_json::from_value(
                val.get("target")
                    .cloned()
                    .ok_or_else(|| "ik_position JSON missing `target` [x,y,z]".to_string())?,
            )
            .map_err(|e| format!("invalid target: {e}"))?;
            let init_q: Option<Vec<f64>> = val
                .get("initial_joints")
                .map(|v| serde_json::from_value(v.clone()))
                .transpose()
                .map_err(|e| format!("invalid initial_joints: {e}"))?;
            let opts: IkOptions = val
                .get("options")
                .map(|v| serde_json::from_value(v.clone()))
                .transpose()
                .map_err(|e| format!("invalid options: {e}"))?
                .unwrap_or_default();
            let rep = chain
                .solve_ik_position(Vec3(tgt[0], tgt[1], tgt[2]), init_q.as_deref(), &opts)
                .map_err(|e| format!("IK position failed: {e}"))?;
            if json {
                let s = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
                println!("{s}");
            } else {
                println!(
                    "IK Position `{}`: converged={} | reachable={} | err={:.3e} mm | iters={} | limits_ok={}",
                    chain.name,
                    rep.converged,
                    rep.reachable,
                    rep.position_error,
                    rep.iterations,
                    rep.within_limits
                );
            }
            Ok(())
        }
        "ik_pose" => {
            let chain: KinematicChain = serde_json::from_value(
                val.get("chain")
                    .cloned()
                    .ok_or_else(|| "ik_pose JSON missing `chain`".to_string())?,
            )
            .map_err(|e| format!("invalid kinematic chain: {e}"))?;
            let target_pose: Transform3D = serde_json::from_value(
                val.get("target_pose")
                    .cloned()
                    .ok_or_else(|| "ik_pose JSON missing `target_pose`".to_string())?,
            )
            .map_err(|e| format!("invalid target_pose: {e}"))?;
            let init_q: Option<Vec<f64>> = val
                .get("initial_joints")
                .map(|v| serde_json::from_value(v.clone()))
                .transpose()
                .map_err(|e| format!("invalid initial_joints: {e}"))?;
            let opts: IkOptions = val
                .get("options")
                .map(|v| serde_json::from_value(v.clone()))
                .transpose()
                .map_err(|e| format!("invalid options: {e}"))?
                .unwrap_or_default();
            let rep = chain
                .solve_ik_pose(&target_pose, init_q.as_deref(), &opts)
                .map_err(|e| format!("IK pose failed: {e}"))?;
            if json {
                let s = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
                println!("{s}");
            } else {
                println!(
                    "IK Pose `{}`: converged={} | reachable={} | pos_err={:.3e} mm | rot_err={:.3e} rad | iters={}",
                    chain.name,
                    rep.converged,
                    rep.reachable,
                    rep.position_error,
                    rep.orientation_error_rad,
                    rep.iterations
                );
            }
            Ok(())
        }
        other => Err(format!(
            "unknown kinematics mode `{other}` (supported: fourbar, slider_crank, gear_train, planetary, fk, ik_position, ik_pose)"
        )),
    }
}

#[allow(clippy::too_many_arguments)]
fn run_stdpart(
    kind: CliStdPartKind,
    module: f64,
    teeth: u32,
    teeth2: u32,
    pressure_angle: f64,
    face_width: f64,
    helix_angle: f64,
    bore: f64,
    backlash: f64,
    size: &str,
    length: f64,
    bearing: &str,
    output: Option<&Path>,
    schema: CliStepSchema,
    json: bool,
) -> Result<(), String> {
    let step_schema: StepSchema = schema.into();
    match kind {
        CliStdPartKind::SpurGear | CliStdPartKind::HelicalGear => {
            let beta = if matches!(kind, CliStdPartKind::SpurGear) {
                0.0
            } else if helix_angle.abs() < 1e-6 {
                20.0
            } else {
                helix_angle
            };
            let spec = InvoluteGearSpec {
                module_mm: module,
                teeth,
                pressure_angle_deg: pressure_angle,
                face_width_mm: face_width,
                helix_angle_deg: beta,
                profile_shift: 0.0,
                bore_diameter_mm: bore,
                backlash_mm: backlash,
                flank_points: 6,
            };
            let res = spec
                .build()
                .map_err(|e| format!("gear generation failed: {e}"))?;
            let m = analyze_mesh(&res.mesh);
            if let Some(out_path) = output {
                let label = format!("ISO21771_GEAR_M{module}_Z{teeth}");
                write_mesh_output(&res.mesh, &label, out_path, false, step_schema)?;
            }
            if json {
                let payload = serde_json::json!({
                    "metrics": res.metrics,
                    "mesh": m,
                });
                println!(
                    "{}",
                    serde_json::to_string_pretty(&payload).map_err(|e| e.to_string())?
                );
            } else {
                println!(
                    "ISO 21771 Gear (m={:.2}, z={}, beta={:.1}°): d_p={:.3}mm d_a={:.3}mm d_f={:.3}mm | tris={} watertight={} euler={}",
                    res.metrics.module_normal_mm,
                    res.metrics.teeth,
                    res.metrics.helix_angle_deg,
                    res.metrics.pitch_diameter_mm,
                    res.metrics.tip_diameter_mm,
                    res.metrics.root_diameter_mm,
                    m.triangle_count,
                    m.watertight,
                    m.euler_characteristic
                );
            }
            Ok(())
        }
        CliStdPartKind::GearPair => {
            let spec1 = InvoluteGearSpec {
                module_mm: module,
                teeth,
                pressure_angle_deg: pressure_angle,
                face_width_mm: face_width,
                helix_angle_deg: helix_angle,
                profile_shift: 0.0,
                bore_diameter_mm: bore,
                backlash_mm: backlash,
                flank_points: 6,
            };
            let spec2 = InvoluteGearSpec {
                module_mm: module,
                teeth: teeth2,
                pressure_angle_deg: pressure_angle,
                face_width_mm: face_width,
                helix_angle_deg: -helix_angle,
                profile_shift: 0.0,
                bore_diameter_mm: bore,
                backlash_mm: backlash,
                flank_points: 6,
            };
            let (rep, m1, m2) = analyze_gear_mesh_pair(&spec1, &spec2)
                .map_err(|e| format!("gear pair analysis failed: {e}"))?;
            if let Some(out_path) = output {
                let mut combined = m1;
                let base = combined.vertices.len();
                combined.vertices.extend_from_slice(&m2.vertices);
                for &[a, b, c] in &m2.triangles {
                    combined.triangles.push([base + a, base + b, base + c]);
                }
                let label = format!("ISO21771_PAIR_Z{teeth}_Z{teeth2}");
                write_mesh_output(&combined, &label, out_path, false, step_schema)?;
            }
            if json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?
                );
            } else {
                println!(
                    "ISO 21771 Gear Pair (z1={}, z2={}, m={:.2}): center_dist={:.3}mm | eps_alpha={:.3} | clearance={:.3}mm | collision_free={}",
                    teeth,
                    teeth2,
                    module,
                    rep.center_distance_mm,
                    rep.transverse_contact_ratio,
                    rep.radial_clearance_mm,
                    rep.collision_free
                );
            }
            Ok(())
        }
        CliStdPartKind::HexBolt => {
            let spec = Iso4017HexBoltSpec {
                size: size.to_string(),
                length_mm: length,
                tip_chamfer_mm: None,
                segments: 48,
            };
            let (mesh, metrics) =
                make_iso4017_hex_bolt(&spec).map_err(|e| format!("hex bolt failed: {e}"))?;
            let m = analyze_mesh(&mesh);
            if let Some(out_path) = output {
                let label = format!("ISO4017_{}_L{:.0}", metrics.size, metrics.shank_length_mm);
                write_mesh_output(&mesh, &label, out_path, false, step_schema)?;
            }
            if json {
                let payload = serde_json::json!({ "metrics": metrics, "mesh": m });
                println!(
                    "{}",
                    serde_json::to_string_pretty(&payload).map_err(|e| e.to_string())?
                );
            } else {
                println!(
                    "ISO 4017 Hex Bolt {}x{:.1}: s={:.1}mm k={:.1}mm | vol={:.2}mm³ | watertight={} euler={}",
                    metrics.size,
                    metrics.shank_length_mm,
                    metrics.across_flats_mm,
                    metrics.head_height_mm,
                    m.volume,
                    m.watertight,
                    m.euler_characteristic
                );
            }
            Ok(())
        }
        CliStdPartKind::HexNut => {
            let spec = Iso4032HexNutSpec {
                size: size.to_string(),
                clearance_bore: false,
                segments: 48,
            };
            let (mesh, metrics) =
                make_iso4032_hex_nut(&spec).map_err(|e| format!("hex nut failed: {e}"))?;
            let m = analyze_mesh(&mesh);
            if let Some(out_path) = output {
                let label = format!("ISO4032_{}", metrics.size);
                write_mesh_output(&mesh, &label, out_path, false, step_schema)?;
            }
            if json {
                let payload = serde_json::json!({ "metrics": metrics, "mesh": m });
                println!(
                    "{}",
                    serde_json::to_string_pretty(&payload).map_err(|e| e.to_string())?
                );
            } else {
                println!(
                    "ISO 4032 Hex Nut {}: s={:.1}mm m={:.1}mm bore={:.2}mm | vol={:.2}mm³ | watertight={} euler={}",
                    metrics.size,
                    metrics.across_flats_mm,
                    metrics.nut_height_mm,
                    metrics.bore_diameter_mm,
                    m.volume,
                    m.watertight,
                    m.euler_characteristic
                );
            }
            Ok(())
        }
        CliStdPartKind::Washer => {
            let spec = Iso7089WasherSpec {
                size: size.to_string(),
                segments: 48,
            };
            let (mesh, metrics) =
                make_iso7089_washer(&spec).map_err(|e| format!("washer failed: {e}"))?;
            let m = analyze_mesh(&mesh);
            if let Some(out_path) = output {
                let label = format!("ISO7089_{}", metrics.size);
                write_mesh_output(&mesh, &label, out_path, false, step_schema)?;
            }
            if json {
                let payload = serde_json::json!({ "metrics": metrics, "mesh": m });
                println!(
                    "{}",
                    serde_json::to_string_pretty(&payload).map_err(|e| e.to_string())?
                );
            } else {
                println!(
                    "ISO 7089 Washer {}: d1={:.1}mm d2={:.1}mm h={:.1}mm | vol={:.2}mm³ | watertight={} euler={}",
                    metrics.size,
                    metrics.inner_diameter_mm,
                    metrics.outer_diameter_mm,
                    metrics.thickness_mm,
                    m.volume,
                    m.watertight,
                    m.euler_characteristic
                );
            }
            Ok(())
        }
        CliStdPartKind::Bearing => {
            let spec = Din625BearingSpec {
                designation: bearing.to_string(),
                bore_diameter_mm: None,
                outer_diameter_mm: None,
                width_mm: None,
                ball_count: None,
                segments: 36,
            };
            let res =
                make_din625_ball_bearing(&spec).map_err(|e| format!("bearing failed: {e}"))?;
            let m = analyze_mesh(&res.compound_mesh);
            if let Some(out_path) = output {
                let label = format!("DIN625_{}", res.metrics.designation);
                write_mesh_output(&res.compound_mesh, &label, out_path, false, step_schema)?;
            }
            if json {
                let payload = serde_json::json!({ "metrics": res.metrics, "mesh": m });
                println!(
                    "{}",
                    serde_json::to_string_pretty(&payload).map_err(|e| e.to_string())?
                );
            } else {
                println!(
                    "DIN 625 Bearing {} ({:.0}x{:.0}x{:.0}mm, {} balls): collision_free={} | watertight={} euler={}",
                    res.metrics.designation,
                    res.metrics.bore_diameter_mm,
                    res.metrics.outer_diameter_mm,
                    res.metrics.width_mm,
                    res.metrics.ball_count,
                    res.metrics.internal_collision_free,
                    m.watertight,
                    m.euler_characteristic
                );
            }
            Ok(())
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn run_tolerance(
    chain_path: Option<&Path>,
    vector_3d: bool,
    samples_override: Option<usize>,
    seed_override: Option<u64>,
    prng_override: Option<CliTolerancePrng>,
    modified_rss_factor_override: Option<f64>,
    fit: Option<&str>,
    nominal: f64,
    mesh_path: Option<&Path>,
    pmi_path: Option<&Path>,
    output: Option<&Path>,
    extract_pmi_path: Option<&Path>,
    json: bool,
) -> Result<(), String> {
    if let Some(step_in) = extract_pmi_path {
        let text = fs::read_to_string(step_in)
            .map_err(|e| format!("failed to read `{}`: {e}", step_in.display()))?;
        let pmi = extract_step_pmi(&text).map_err(|e| format!("PMI extraction failed: {e}"))?;
        if json {
            println!(
                "{}",
                serde_json::to_string_pretty(&pmi).map_err(|e| e.to_string())?
            );
        } else {
            println!(
                "Extracted {} STEP AP242 PMI annotations from `{}`",
                pmi.len(),
                step_in.display()
            );
        }
        return Ok(());
    }

    let mut iso_report = None;
    if let Some(fit_str) = fit {
        let rep = calculate_iso286_fit(nominal, fit_str)
            .map_err(|e| format!("ISO 286 fit failed: {e}"))?;
        iso_report = Some(rep);
    }

    if let (Some(mp), Some(out_path)) = (mesh_path, output) {
        let mesh = load_mesh(mp)?;
        let mut annotations: Vec<PmiAnnotation> = if let Some(pp) = pmi_path {
            let raw = fs::read_to_string(pp)
                .map_err(|e| format!("failed to read PMI JSON `{}`: {e}", pp.display()))?;
            serde_json::from_str(&raw).map_err(|e| format!("invalid PMI JSON: {e}"))?
        } else {
            Vec::new()
        };
        if let Some(ref fr) = iso_report {
            annotations.push(PmiAnnotation::LinearDimension {
                name: format!("ISO286_{}", fr.fit_designation),
                nominal_mm: fr.nominal_mm,
                upper_tol_mm: fr.hole_es_um * 1e-3,
                lower_tol_mm: fr.hole_ei_um * 1e-3,
                iso_fit: Some(fr.fit_designation.clone()),
            });
        }
        let name = out_path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("PMI_PART");
        let step_text = export_step_ap242_with_pmi(&mesh, name, &annotations)
            .map_err(|e| format!("STEP AP242 PMI export failed: {e}"))?;
        if let Some(parent) = out_path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)
                    .map_err(|e| format!("failed to create `{}`: {e}", parent.display()))?;
            }
        }
        fs::write(out_path, &step_text)
            .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
        if json {
            let payload = serde_json::json!({
                "output": out_path.display().to_string(),
                "pmi_count": annotations.len(),
                "iso286_fit": iso_report,
            });
            println!(
                "{}",
                serde_json::to_string_pretty(&payload).map_err(|e| e.to_string())?
            );
        } else {
            println!(
                "Exported STEP AP242 with {} PMI annotations -> `{}`",
                annotations.len(),
                out_path.display()
            );
        }
        return Ok(());
    }

    if let Some(cp) = chain_path {
        let raw = fs::read_to_string(cp)
            .map_err(|e| format!("failed to read `{}`: {e}", cp.display()))?;
        let mut spec: ToleranceChainSpec =
            serde_json::from_str(&raw).map_err(|e| format!("invalid tolerance chain JSON: {e}"))?;
        if let Some(n) = samples_override {
            spec.monte_carlo_samples = n;
        }
        if let Some(s) = seed_override {
            spec.seed = s;
        }
        if let Some(p) = prng_override {
            spec.prng = p.into();
        }
        if let Some(cf) = modified_rss_factor_override {
            spec.modified_rss_factor = cf;
        }
        if vector_3d {
            let rep = analyze_tolerance_stack_3d(&spec)
                .map_err(|e| format!("3D tolerance analysis failed: {e}"))?;
            let rendered = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
            if let Some(out_path) = output {
                if let Some(parent) = out_path.parent() {
                    if !parent.as_os_str().is_empty() {
                        fs::create_dir_all(parent).map_err(|e| e.to_string())?;
                    }
                }
                fs::write(out_path, &rendered)
                    .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
            }
            if json {
                println!("{rendered}");
            } else {
                println!(
                    "3D Tolerance Stack `{}`: wc_radial={:.4}mm | rss_3s_radial={:.4}mm | mrss_radial={:.4}mm | mc(N={}, {:?}) p99={:.4}mm yield={:.2}% DPMO={:.1}",
                    rep.name,
                    rep.wc_radial_bound,
                    rep.rss_radial_3sigma,
                    rep.modified_rss_radial_3sigma,
                    rep.mc_samples,
                    rep.prng,
                    rep.mc_p99_radial_error,
                    rep.mc_in_spec_pct,
                    rep.mc_dpmo
                );
            }
        } else {
            let rep = analyze_tolerance_stack_1d(&spec)
                .map_err(|e| format!("1D tolerance analysis failed: {e}"))?;
            let rendered = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
            if let Some(out_path) = output {
                if let Some(parent) = out_path.parent() {
                    if !parent.as_os_str().is_empty() {
                        fs::create_dir_all(parent).map_err(|e| e.to_string())?;
                    }
                }
                fs::write(out_path, &rendered)
                    .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
            }
            if json {
                println!("{rendered}");
            } else {
                let top_driver = rep
                    .sensitivity_ranking
                    .first()
                    .map(|r| format!("{} ({:.1}%)", r.name, r.variance_pct))
                    .unwrap_or_else(|| "none".to_string());
                println!(
                    "1D Tolerance Stack `{}`: nom={:.4}mm | WC=[{:.4}, {:.4}] | RSS 3s=±{:.4} | ModRSS(Cf={:.2})=±{:.4} | MC(N={}, {:?}) mean={:.4} sd={:.4} yield={:.3}% | Cpk={:?} Ppk={:?} | DPMO(ana={:.1}, mc={:.1}) | #1 driver={}",
                    rep.name,
                    rep.nominal_sum,
                    rep.wc_min,
                    rep.wc_max,
                    rep.rss_3sigma,
                    rep.modified_rss_factor,
                    rep.modified_rss_half_band,
                    rep.mc_samples,
                    rep.prng,
                    rep.mc_mean,
                    rep.mc_std_dev,
                    rep.mc_yield_pct,
                    rep.cpk,
                    rep.ppk,
                    rep.analytical_dpmo,
                    rep.mc_dpmo,
                    top_driver
                );
            }
        }
        return Ok(());
    }

    if let Some(rep) = iso_report {
        if json {
            println!(
                "{}",
                serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?
            );
        } else {
            println!(
                "ISO 286 Ø{:.2} {} ({:?}): Hole [{:+.1}, {:+.1}] um | Shaft [{:+.1}, {:+.1}] um | Clearance [{:+.1}, {:+.1}] um",
                rep.nominal_mm,
                rep.fit_designation,
                rep.fit_kind,
                rep.hole_ei_um,
                rep.hole_es_um,
                rep.shaft_ei_um,
                rep.shaft_es_um,
                rep.min_clearance_um,
                rep.max_clearance_um
            );
        }
        return Ok(());
    }

    Err("specify --fit, --chain, --extract-pmi, or (--mesh + --pmi + -o)".to_string())
}

fn run_fea(spec_path: &Path, output: Option<&Path>, json: bool) -> Result<(), String> {
    let raw = fs::read_to_string(spec_path)
        .map_err(|e| format!("failed to read `{}`: {e}", spec_path.display()))?;
    let spec: FeaModelSpec =
        serde_json::from_str(&raw).map_err(|e| format!("invalid FEA spec JSON: {e}"))?;
    let report = solve_fea_model(&spec).map_err(|e| format!("FEA solve failed: {e}"))?;

    if let Some(out_path) = output {
        let txt = serde_json::to_string_pretty(&report).map_err(|e| e.to_string())?;
        fs::write(out_path, txt)
            .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
    }
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&report).map_err(|e| e.to_string())?
        );
    } else {
        println!(
            "FEA `{}` ({:?}): DOFs={}/{} free | max_disp={:.6} (at {}) | max_tension={:.2} | max_comp={:.2} | min_SF={:?} ({:?}) | equilibrium={}",
            report.name,
            report.analysis_type,
            report.free_dofs,
            report.total_dofs,
            report.max_displacement,
            report.max_displacement_node,
            report.max_axial_tension,
            report.max_axial_compression,
            report.min_overall_safety_factor,
            report.governing_failure_mode,
            report.equilibrium.satisfied
        );
    }
    Ok(())
}

fn run_thermal(spec_path: &Path, output: Option<&Path>, json: bool) -> Result<(), String> {
    let raw = fs::read_to_string(spec_path)
        .map_err(|e| format!("failed to read `{}`: {e}", spec_path.display()))?;
    let val: serde_json::Value =
        serde_json::from_str(&raw).map_err(|e| format!("invalid thermal JSON: {e}"))?;
    let mode = val
        .get("mode")
        .and_then(serde_json::Value::as_str)
        .ok_or_else(|| {
            "thermal JSON requires `mode` (`composite_wall` | `cylindrical_pipe` | `fin_heatsink` | `grid_2d` | `grid_3d`)".to_string()
        })?;
    let payload = val.get("spec").cloned().unwrap_or(val.clone());

    let out_val = match mode {
        "composite_wall" => {
            let spec: CompositeWallSpec = serde_json::from_value(payload)
                .map_err(|e| format!("invalid composite_wall spec: {e}"))?;
            let rep = solve_composite_wall(&spec).map_err(|e| e.to_string())?;
            if !json {
                println!(
                    "Thermal Wall `{}`: R_total={:.5} K/W | U={:.4} W/m²K | Q={:.3} W | q={:.3} W/m²",
                    rep.name, rep.r_total_kw, rep.u_value_w_m2k, rep.heat_rate_w, rep.heat_flux_w_m2
                );
            }
            serde_json::to_value(&rep).map_err(|e| e.to_string())?
        }
        "cylindrical_pipe" => {
            let spec: CylindricalPipeSpec = serde_json::from_value(payload)
                .map_err(|e| format!("invalid cylindrical_pipe spec: {e}"))?;
            let rep = solve_cylindrical_pipe(&spec).map_err(|e| e.to_string())?;
            if !json {
                println!(
                    "Thermal Pipe `{}`: R_total={:.5} K/W | Q={:.3} W ({:.3} W/m) | r_crit={:?}",
                    rep.name,
                    rep.r_total_kw,
                    rep.heat_rate_w,
                    rep.heat_rate_per_meter_w_m,
                    rep.critical_insulation_radius_m
                );
            }
            serde_json::to_value(&rep).map_err(|e| e.to_string())?
        }
        "fin_heatsink" => {
            let spec: FinHeatSinkSpec = serde_json::from_value(payload)
                .map_err(|e| format!("invalid fin_heatsink spec: {e}"))?;
            let rep = solve_fin_heatsink(&spec).map_err(|e| e.to_string())?;
            if !json {
                println!(
                    "Thermal Fin `{}`: m={:.3} 1/m | eta={:.4} | eps={:.3} | Q_total={:.3} W | R_th={:?} K/W",
                    rep.name,
                    rep.fin_parameter_m,
                    rep.fin_efficiency,
                    rep.fin_effectiveness,
                    rep.total_heat_rate_w,
                    rep.heatsink_r_th_kw
                );
            }
            serde_json::to_value(&rep).map_err(|e| e.to_string())?
        }
        "grid_2d" => {
            let spec: ThermalGrid2DSpec = serde_json::from_value(payload)
                .map_err(|e| format!("invalid grid_2d spec: {e}"))?;
            let rep = solve_thermal_2d_grid(&spec).map_err(|e| e.to_string())?;
            if !json {
                println!(
                    "Thermal 2D `{}` ({}x{}): T=[{:.3}, {:.3}] C | T_center={:.3} C | balance_res={:.3e} W | R_th={:?} K/W",
                    rep.name,
                    rep.nx,
                    rep.ny,
                    rep.t_min_c,
                    rep.t_max_c,
                    rep.t_center_c,
                    rep.energy_balance_residual_w,
                    rep.effective_r_th_kw
                );
            }
            serde_json::to_value(&rep).map_err(|e| e.to_string())?
        }
        "grid_3d" => {
            let spec: ThermalGrid3DSpec = serde_json::from_value(payload)
                .map_err(|e| format!("invalid grid_3d spec: {e}"))?;
            let rep = solve_thermal_3d_grid(&spec).map_err(|e| e.to_string())?;
            if !json {
                println!(
                    "Thermal 3D `{}` ({}x{}x{}): iters={} res={:.3e} | T=[{:.3}, {:.3}] C | T_center={:.3} C",
                    rep.name,
                    rep.nx,
                    rep.ny,
                    rep.nz,
                    rep.iterations,
                    rep.residual_norm,
                    rep.t_min_c,
                    rep.t_max_c,
                    rep.t_center_c
                );
            }
            serde_json::to_value(&rep).map_err(|e| e.to_string())?
        }
        other => return Err(format!("unknown thermal mode `{other}`")),
    };

    if let Some(out_path) = output {
        let txt = serde_json::to_string_pretty(&out_val).map_err(|e| e.to_string())?;
        fs::write(out_path, txt)
            .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
    }
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&out_val).map_err(|e| e.to_string())?
        );
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_arch(
    spec_path: &Path,
    output: Option<&Path>,
    svg_path: Option<&Path>,
    dxf_path: Option<&Path>,
    bom_path: Option<&Path>,
    schema: CliStepSchema,
    json: bool,
) -> Result<(), String> {
    let raw = fs::read_to_string(spec_path)
        .map_err(|e| format!("failed to read `{}`: {e}", spec_path.display()))?;
    let spec: ArchBuildingSpec =
        serde_json::from_str(&raw).map_err(|e| format!("invalid Arch BIM JSON: {e}"))?;
    let built = build_arch_building(&spec).map_err(|e| format!("Arch BIM build failed: {e}"))?;

    if let Some(out_p) = output {
        write_mesh_output(&built.mesh, &spec.name, out_p, false, schema.into())?;
    }
    if let Some(sp) = svg_path {
        let svg = export_arch_floorplan_svg(&built, &spec.name);
        fs::write(sp, svg).map_err(|e| format!("failed to write `{}`: {e}", sp.display()))?;
    }
    if let Some(dp) = dxf_path {
        let dxf = export_arch_floorplan_dxf(&built);
        fs::write(dp, dxf).map_err(|e| format!("failed to write `{}`: {e}", dp.display()))?;
    }
    if let Some(bp) = bom_path {
        let txt = serde_json::to_string_pretty(&built.bom).map_err(|e| e.to_string())?;
        fs::write(bp, txt).map_err(|e| format!("failed to write `{}`: {e}", bp.display()))?;
    }

    if json {
        let payload = serde_json::json!({
            "bom": built.bom,
            "mesh_metrics": built.mesh_metrics,
            "stairs_metrics": built.stairs_metrics,
        });
        println!(
            "{}",
            serde_json::to_string_pretty(&payload).map_err(|e| e.to_string())?
        );
    } else {
        println!(
            "Arch BIM `{}`: walls={} doors={} windows={} | net_wall={:.2} m² | floor={:.2} m² | concrete={:.3} m³ | watertight={} tris={}",
            built.bom.building_name,
            built.bom.wall_count,
            built.bom.door_count,
            built.bom.window_count,
            built.bom.net_wall_area_m2,
            built.bom.floor_area_m2,
            built.bom.total_concrete_volume_m3,
            built.mesh_metrics.watertight,
            built.mesh_metrics.triangle_count
        );
    }
    Ok(())
}

fn run_import_iges(
    input: &Path,
    pad: Option<f64>,
    segments: usize,
    output: Option<&Path>,
    schema: CliStepSchema,
    json: bool,
) -> Result<(), String> {
    let raw = fs::read_to_string(input)
        .map_err(|e| format!("failed to read `{}`: {e}", input.display()))?;
    let doc = parse_iges(&raw).map_err(|e| format!("IGES parse failed: {e}"))?;

    let pad_metrics = if let Some(h) = pad {
        let mesh =
            iges_to_pad(&doc, h, segments).map_err(|e| format!("IGES extrusion failed: {e}"))?;
        if let Some(out_p) = output {
            let name = if doc.global.product_id.is_empty() {
                "IGES_SOLID"
            } else {
                &doc.global.product_id
            };
            write_mesh_output(&mesh, name, out_p, false, schema.into())?;
        }
        Some(analyze_mesh(&mesh))
    } else {
        None
    };

    if json {
        let payload = serde_json::json!({
            "global": doc.global,
            "section_counts": doc.section_counts,
            "entity_count": doc.entities.len(),
            "entity_type_counts": doc.entity_type_counts,
            "total_curve_length": doc.total_curve_length,
            "bbox_min": doc.bbox_min,
            "bbox_max": doc.bbox_max,
            "pad_metrics": pad_metrics,
        });
        println!(
            "{}",
            serde_json::to_string_pretty(&payload).map_err(|e| e.to_string())?
        );
    } else {
        println!(
            "IGES `{}`: entities={} types={:?} | total_length={:.3} | sections(S/G/D/P)={:?}",
            doc.global.product_id,
            doc.entities.len(),
            doc.entity_type_counts,
            doc.total_curve_length,
            doc.section_counts
        );
    }
    Ok(())
}

fn run_modal(spec_path: &Path, output: Option<&Path>, json: bool) -> Result<(), String> {
    let raw = fs::read_to_string(spec_path)
        .map_err(|e| format!("failed to read `{}`: {e}", spec_path.display()))?;
    let val: serde_json::Value =
        serde_json::from_str(&raw).map_err(|e| format!("invalid modal JSON: {e}"))?;

    let mode = val
        .get("mode")
        .and_then(|v| v.as_str())
        .map(str::to_string)
        .unwrap_or_else(|| {
            if val.get("springs").is_some() {
                "spring_mass".to_string()
            } else if val.get("boundary").is_some() {
                "beam".to_string()
            } else if val.get("model").is_some() {
                "fea".to_string()
            } else {
                "matrices".to_string()
            }
        });

    let payload = val.get("spec").cloned().unwrap_or(val.clone());

    let rep = match mode.as_str() {
        "spring_mass" => {
            let spec: SpringMassModalSpec = serde_json::from_value(payload)
                .map_err(|e| format!("invalid spring_mass modal spec: {e}"))?;
            solve_spring_mass_modal(&spec).map_err(|e| e.to_string())?
        }
        "beam" => {
            let spec: BeamModalSpec = serde_json::from_value(payload)
                .map_err(|e| format!("invalid beam modal spec: {e}"))?;
            solve_beam_modal(&spec).map_err(|e| e.to_string())?
        }
        "fea" => {
            let spec: FeaModalSpec = serde_json::from_value(payload)
                .map_err(|e| format!("invalid fea modal spec: {e}"))?;
            solve_fea_modal(&spec).map_err(|e| e.to_string())?
        }
        "matrices" => {
            let name = payload
                .get("name")
                .and_then(|v| v.as_str())
                .unwrap_or("modal_matrices")
                .to_string();
            let k: Vec<Vec<f64>> = serde_json::from_value(
                payload
                    .get("stiffness_matrix")
                    .cloned()
                    .ok_or_else(|| "missing `stiffness_matrix`".to_string())?,
            )
            .map_err(|e| format!("invalid stiffness_matrix: {e}"))?;
            let m: Vec<Vec<f64>> = serde_json::from_value(
                payload
                    .get("mass_matrix")
                    .cloned()
                    .ok_or_else(|| "missing `mass_matrix`".to_string())?,
            )
            .map_err(|e| format!("invalid mass_matrix: {e}"))?;
            let max_modes: Option<usize> = payload
                .get("max_modes")
                .and_then(|v| v.as_u64())
                .map(|v| v as usize);
            solve_modal_matrices(&name, &k, &m, max_modes, None).map_err(|e| e.to_string())?
        }
        other => return Err(format!("unknown modal mode `{other}`")),
    };

    if let Some(out_path) = output {
        let txt = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
        fs::write(out_path, txt)
            .map_err(|e| format!("failed to write `{}`: {e}", out_path.display()))?;
    }
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?
        );
    } else {
        let f1 = rep.modes.first().map(|m| m.frequency_hz).unwrap_or(0.0);
        println!(
            "Modal `{}`: active_dofs={} modes={} | f1={f1:.4} Hz | max_res={:.2e} | M_orth_err={:.2e}",
            rep.name,
            rep.active_dofs,
            rep.modes.len(),
            rep.max_eigen_residual,
            rep.max_mass_orthogonality_error
        );
    }
    Ok(())
}

fn run_piping(
    spec_path: &Path,
    mesh_path: Option<&Path>,
    schema: CliStepSchema,
    output: Option<&Path>,
    json: bool,
) -> Result<(), String> {
    let raw = fs::read_to_string(spec_path)
        .map_err(|e| format!("failed to read `{}`: {e}", spec_path.display()))?;
    let val: serde_json::Value =
        serde_json::from_str(&raw).map_err(|e| format!("invalid piping JSON: {e}"))?;

    let mode = val
        .get("mode")
        .and_then(|v| v.as_str())
        .map(str::to_string)
        .unwrap_or_else(|| {
            if val.get("branches").is_some() {
                "network".to_string()
            } else {
                "run".to_string()
            }
        });
    let payload = val.get("spec").cloned().unwrap_or(val.clone());

    let out_val = match mode.as_str() {
        "run" => {
            let spec: PipeRunSpec =
                serde_json::from_value(payload).map_err(|e| format!("invalid PipeRunSpec: {e}"))?;
            let res = solve_pipe_run(&spec).map_err(|e| e.to_string())?;
            if let Some(mp) = mesh_path {
                write_mesh_output(&res.mesh, &spec.name, mp, false, schema.into())?;
            }
            if !json {
                println!(
                    "Piping `{}`: Re={:.0} ({:?}) | f={:.5} | h_L={:.4} m | dP={:.1} Pa | P_hyd={:.2} W | watertight={} tris={}",
                    res.report.name,
                    res.report.reynolds_number,
                    res.report.flow_regime,
                    res.report.friction_factor,
                    res.report.total_head_loss_m,
                    res.report.pressure_drop_total_pa,
                    res.report.hydraulic_power_w,
                    res.report.mesh_watertight,
                    res.report.mesh_triangles
                );
            }
            serde_json::to_value(&res.report).map_err(|e| e.to_string())?
        }
        "network" => {
            let spec: PipeNetworkSpec = serde_json::from_value(payload)
                .map_err(|e| format!("invalid PipeNetworkSpec: {e}"))?;
            let res = solve_pipe_network(&spec).map_err(|e| e.to_string())?;
            if let Some(mp) = mesh_path {
                write_mesh_output(&res.mesh, &spec.name, mp, false, schema.into())?;
            }
            if !json {
                println!(
                    "Piping Network `{}` ({:?}, {} branches): h_L={:.4} m | dP={:.1} Pa | P_hyd={:.2} W | q_err={:.2e} | watertight={}",
                    res.report.name,
                    res.report.topology,
                    res.report.branches.len(),
                    res.report.network_head_loss_m,
                    res.report.total_pressure_drop_pa,
                    res.report.hydraulic_power_w,
                    res.report.flow_balance_error_m3_s,
                    res.report.combined_mesh_watertight
                );
            }
            serde_json::to_value(&res.report).map_err(|e| e.to_string())?
        }
        other => return Err(format!("unknown piping mode `{other}`")),
    };

    if let Some(out_p) = output {
        let txt = serde_json::to_string_pretty(&out_val).map_err(|e| e.to_string())?;
        fs::write(out_p, txt).map_err(|e| format!("failed to write `{}`: {e}", out_p.display()))?;
    }
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&out_val).map_err(|e| e.to_string())?
        );
    }
    Ok(())
}

fn run_nest(
    spec_path: &Path,
    svg_path: Option<&Path>,
    dxf_path: Option<&Path>,
    sheet_index: usize,
    output: Option<&Path>,
    json: bool,
) -> Result<(), String> {
    let raw = fs::read_to_string(spec_path)
        .map_err(|e| format!("failed to read `{}`: {e}", spec_path.display()))?;
    let spec: NestJobSpec =
        serde_json::from_str(&raw).map_err(|e| format!("invalid NestJobSpec JSON: {e}"))?;
    let rep = nest_parts(&spec).map_err(|e| format!("nesting failed: {e}"))?;

    if let Some(sp) = svg_path {
        let svg = export_nest_svg(&rep, sheet_index).map_err(|e| e.to_string())?;
        fs::write(sp, svg).map_err(|e| format!("failed to write `{}`: {e}", sp.display()))?;
    }
    if let Some(dp) = dxf_path {
        let dxf = export_nest_dxf(&rep, sheet_index).map_err(|e| e.to_string())?;
        fs::write(dp, dxf).map_err(|e| format!("failed to write `{}`: {e}", dp.display()))?;
    }
    if let Some(op) = output {
        let txt = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
        fs::write(op, txt).map_err(|e| format!("failed to write `{}`: {e}", op.display()))?;
    }
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?
        );
    } else {
        println!(
            "Nest `{}`: sheets={} parts={} | util={:.2}% (bbox {:.2}%) | zero_overlaps={} within_bounds={} | heuristic={}",
            rep.name,
            rep.sheets_used,
            rep.total_parts_placed,
            rep.utilization_pct,
            rep.bbox_utilization_pct,
            rep.zero_overlaps,
            rep.all_within_bounds,
            rep.heuristic_used
        );
    }
    Ok(())
}

fn run_frame_fea(spec_path: &Path, output: Option<&Path>, json: bool) -> Result<(), String> {
    let raw = fs::read_to_string(spec_path)
        .map_err(|e| format!("failed to read `{}`: {e}", spec_path.display()))?;
    let spec: FrameFeaModelSpec =
        serde_json::from_str(&raw).map_err(|e| format!("invalid FrameFeaModelSpec JSON: {e}"))?;
    let rep = solve_frame_fea(&spec).map_err(|e| format!("frame FEA failed: {e}"))?;
    if let Some(op) = output {
        let txt = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
        fs::write(op, txt).map_err(|e| format!("failed to write `{}`: {e}", op.display()))?;
    }
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?
        );
    } else {
        println!(
            "Frame FEA `{}`: nodes={} elems={} dofs={}/{} | max_u={:.6e} max_rot={:.6e} | max_vm={:.3} min_sf={:?} | eq_ok={} (res_F={:.2e}, res_M={:.2e})",
            rep.name,
            rep.node_count,
            rep.element_count,
            rep.free_dofs,
            rep.total_dofs,
            rep.max_displacement,
            rep.max_rotation,
            rep.max_von_mises_stress,
            rep.min_safety_factor,
            rep.equilibrium.balanced,
            rep.equilibrium.max_force_residual,
            rep.equilibrium.max_moment_residual
        );
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_enclosure(
    spec_path: &Path,
    mesh_path: Option<&Path>,
    body_dxf_path: Option<&Path>,
    lid_dxf_path: Option<&Path>,
    nested_dxf_path: Option<&Path>,
    nested_svg_path: Option<&Path>,
    schema: CliStepSchema,
    output: Option<&Path>,
    json: bool,
) -> Result<(), String> {
    let raw = fs::read_to_string(spec_path)
        .map_err(|e| format!("failed to read `{}`: {e}", spec_path.display()))?;
    let spec: SheetMetalEnclosureSpec = serde_json::from_str(&raw)
        .map_err(|e| format!("invalid SheetMetalEnclosureSpec JSON: {e}"))?;
    let res =
        build_sheet_metal_enclosure(&spec).map_err(|e| format!("enclosure build failed: {e}"))?;

    if let Some(mp) = mesh_path {
        write_mesh_output(&res.assembly_mesh, &spec.name, mp, false, schema.into())?;
    }
    if let Some(bp) = body_dxf_path {
        fs::write(bp, &res.body_dxf)
            .map_err(|e| format!("failed to write `{}`: {e}", bp.display()))?;
    }
    if let Some(lp) = lid_dxf_path {
        fs::write(lp, &res.lid_dxf)
            .map_err(|e| format!("failed to write `{}`: {e}", lp.display()))?;
    }
    if let Some(np) = nested_dxf_path {
        fs::write(np, &res.nested_dxf)
            .map_err(|e| format!("failed to write `{}`: {e}", np.display()))?;
    }
    if let Some(sp) = nested_svg_path {
        fs::write(sp, &res.nested_svg)
            .map_err(|e| format!("failed to write `{}`: {e}", sp.display()))?;
    }
    if let Some(op) = output {
        let txt = serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?;
        fs::write(op, txt).map_err(|e| format!("failed to write `{}`: {e}", op.display()))?;
    }
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?
        );
    } else {
        println!(
            "Enclosure `{}`: body_flat={:.2}x{:.2}mm lid_flat={:.2}x{:.2}mm | holes={} vents={} reliefs={} | wt=({},{}) | nest_sheets={} util={:.2}%",
            res.report.name,
            res.report.body_flat_width_mm,
            res.report.body_flat_length_mm,
            res.report.lid_flat_width_mm,
            res.report.lid_flat_length_mm,
            res.report.total_mounting_holes,
            res.report.total_vent_slots,
            res.report.bend_relief_count,
            res.report.body_watertight,
            res.report.lid_watertight,
            res.report.nest_sheets_used,
            res.report.nest_utilization_pct
        );
    }
    Ok(())
}

fn run_geartrain(
    spec_path: &Path,
    mesh_path: Option<&Path>,
    schema: CliStepSchema,
    output: Option<&Path>,
    json: bool,
) -> Result<(), String> {
    let raw = fs::read_to_string(spec_path)
        .map_err(|e| format!("failed to read `{}`: {e}", spec_path.display()))?;
    let spec: CompoundGearTrainSpec = serde_json::from_str(&raw)
        .map_err(|e| format!("invalid CompoundGearTrainSpec JSON: {e}"))?;
    let res =
        synthesize_compound_gear_train(&spec).map_err(|e| format!("gear train failed: {e}"))?;

    if let Some(mp) = mesh_path {
        let mesh = res
            .combined_mesh
            .as_ref()
            .ok_or_else(|| "build_3d_assembly was false; no 3D mesh generated".to_string())?;
        write_mesh_output(mesh, &spec.name, mp, false, schema.into())?;
    }
    if let Some(op) = output {
        let txt = serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?;
        fs::write(op, txt).map_err(|e| format!("failed to write `{}`: {e}", op.display()))?;
    }
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?
        );
    } else {
        println!(
            "GearTrain `{}`: stages={} ratio={:.4}:1 | out_rpm={:.2} out_T={:.2}Nm eff={:.2}% | min_cr={:.3} (ok={}) | max_lewis={:.2}MPa min_sf={:.2} | wt={}",
            res.report.name,
            res.report.stage_count,
            res.report.overall_ratio_magnitude,
            res.report.output_rpm,
            res.report.output_torque_nm,
            res.report.overall_efficiency * 100.0,
            res.report.min_transverse_contact_ratio,
            res.report.all_contact_ratios_ok,
            res.report.max_lewis_bending_stress_mpa,
            res.report.min_bending_safety_factor,
            res.report.assembly_watertight
        );
    }
    Ok(())
}

fn parse_plane_fea_spec(raw: &str) -> Result<PlaneFeaModelSpec, String> {
    let val: serde_json::Value =
        serde_json::from_str(raw).map_err(|e| format!("invalid plane-fea JSON: {e}"))?;
    if let Some(preset) = val.get("preset").and_then(serde_json::Value::as_str) {
        let name = val
            .get("name")
            .and_then(serde_json::Value::as_str)
            .unwrap_or(preset)
            .to_string();
        let mode = match val
            .get("mode")
            .and_then(serde_json::Value::as_str)
            .unwrap_or("plane_stress")
        {
            "plane_strain" => PlaneAnalysisMode::PlaneStrain,
            _ => PlaneAnalysisMode::PlaneStress,
        };
        let width = val
            .get("width")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(100.0);
        let height = val
            .get("height")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(60.0);
        let thickness = val
            .get("thickness")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(5.0);
        let e = val
            .get("youngs_modulus")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(200_000.0);
        let nu = val
            .get("poissons_ratio")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(0.30);
        let sy = val
            .get("yield_strength")
            .and_then(serde_json::Value::as_f64);
        let tx = val
            .get("traction_x")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(100.0);
        let ty = val
            .get("traction_y")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(0.0);

        let (mesh, supports, tractions) = match preset {
            "rect_plate" => {
                let nx = val
                    .get("nx")
                    .and_then(serde_json::Value::as_u64)
                    .unwrap_or(12) as usize;
                let ny = val
                    .get("ny")
                    .and_then(serde_json::Value::as_u64)
                    .unwrap_or(6) as usize;
                let m = generate_rect_plate_mesh(
                    width,
                    height,
                    nx,
                    ny,
                    thickness,
                    e,
                    nu,
                    sy,
                    DiagonalPattern::Alternating,
                )
                .map_err(|err| format!("rect_plate mesh failed: {err}"))?;
                let mut sups: Vec<PlaneSupport> = m
                    .left_edge
                    .iter()
                    .enumerate()
                    .map(|(i, id)| {
                        if i == 0 {
                            PlaneSupport::fixed(id)
                        } else {
                            PlaneSupport::roller_y(id)
                        }
                    })
                    .collect();
                if ty.abs() > 1e-12 && tx.abs() <= 1e-12 {
                    sups = m.left_edge.iter().map(PlaneSupport::fixed).collect();
                }
                let trs = PlaneMesh2D::edge_tractions_on(&m.right_edge, tx, ty, thickness);
                (m, sups, trs)
            }
            "plate_with_hole" => {
                let r = val
                    .get("hole_radius")
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(10.0);
                let nr = val
                    .get("n_radial")
                    .and_then(serde_json::Value::as_u64)
                    .unwrap_or(10) as usize;
                let ns = val
                    .get("n_per_side")
                    .and_then(serde_json::Value::as_u64)
                    .unwrap_or(8) as usize;
                let m =
                    generate_plate_with_hole_mesh(width, height, r, nr, ns, thickness, e, nu, sy)
                        .map_err(|err| format!("plate_with_hole mesh failed: {err}"))?;
                let mid = m.left_edge.len() / 2;
                let sups: Vec<PlaneSupport> = m
                    .left_edge
                    .iter()
                    .enumerate()
                    .map(|(i, id)| {
                        if i == mid {
                            PlaneSupport::fixed(id)
                        } else {
                            PlaneSupport::roller_y(id)
                        }
                    })
                    .collect();
                let trs = PlaneMesh2D::edge_tractions_on(&m.right_edge, tx, ty, thickness);
                (m, sups, trs)
            }
            "quarter_plate_with_hole" => {
                let r = val
                    .get("hole_radius")
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(10.0);
                let nr = val
                    .get("n_radial")
                    .and_then(serde_json::Value::as_u64)
                    .unwrap_or(12) as usize;
                let ns = val
                    .get("n_per_side")
                    .and_then(serde_json::Value::as_u64)
                    .unwrap_or(10) as usize;
                let m = generate_quarter_plate_with_hole_mesh(
                    0.5 * width,
                    0.5 * height,
                    r,
                    nr,
                    ns,
                    thickness,
                    e,
                    nu,
                    sy,
                )
                .map_err(|err| format!("quarter_plate_with_hole mesh failed: {err}"))?;
                let mut sups: Vec<PlaneSupport> =
                    m.left_edge.iter().map(PlaneSupport::roller_y).collect();
                sups.extend(m.bottom_edge.iter().map(PlaneSupport::roller_x));
                let trs = PlaneMesh2D::edge_tractions_on(&m.right_edge, tx, ty, thickness);
                (m, sups, trs)
            }
            "notched_plate" => {
                let nd = val
                    .get("notch_depth")
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(10.0);
                let nr = val
                    .get("notch_radius")
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(10.0);
                let nx = val
                    .get("nx_per_side")
                    .and_then(serde_json::Value::as_u64)
                    .unwrap_or(6) as usize;
                let ny = val
                    .get("ny")
                    .and_then(serde_json::Value::as_u64)
                    .unwrap_or(10) as usize;
                let m = generate_notched_plate_mesh(
                    width, height, nd, nr, nx, ny, thickness, e, nu, sy,
                )
                .map_err(|err| format!("notched_plate mesh failed: {err}"))?;
                let mid = m.left_edge.len() / 2;
                let sups: Vec<PlaneSupport> = m
                    .left_edge
                    .iter()
                    .enumerate()
                    .map(|(i, id)| {
                        if i == mid {
                            PlaneSupport::fixed(id)
                        } else {
                            PlaneSupport::roller_y(id)
                        }
                    })
                    .collect();
                let trs = PlaneMesh2D::edge_tractions_on(&m.right_edge, tx, ty, thickness);
                (m, sups, trs)
            }
            other => return Err(format!("unknown plane-fea preset `{other}`")),
        };

        return Ok(mesh.into_model_spec(name, mode, supports, Vec::new(), tractions));
    }

    serde_json::from_value(val).map_err(|e| format!("invalid PlaneFeaModelSpec JSON: {e}"))
}

fn run_plane_fea(
    spec_path: &Path,
    svg_path: Option<&Path>,
    deformation_scale: f64,
    output: Option<&Path>,
    json: bool,
) -> Result<(), String> {
    let raw = fs::read_to_string(spec_path)
        .map_err(|e| format!("failed to read `{}`: {e}", spec_path.display()))?;
    let spec = parse_plane_fea_spec(&raw)?;
    let rep = solve_plane_fea(&spec).map_err(|e| format!("plane FEA failed: {e}"))?;

    if let Some(sp) = svg_path {
        let opts = PlaneSvgOptions {
            title: format!("{} — von Mises Stress Contour", rep.name),
            deformation_scale,
            ..PlaneSvgOptions::default()
        };
        let svg = export_plane_fea_svg(&spec, &rep, &opts)
            .map_err(|e| format!("SVG export failed: {e}"))?;
        fs::write(sp, svg).map_err(|e| format!("failed to write `{}`: {e}", sp.display()))?;
    }
    if let Some(op) = output {
        let txt = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
        fs::write(op, txt).map_err(|e| format!("failed to write `{}`: {e}", op.display()))?;
    }
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?
        );
    } else {
        println!(
            "Plane FEA `{}` ({:?}): nodes={} elems={} dofs={}/{} bw={} | max_u={:.6e} | max_vm={:.3} (peak={}) | eq={} (rel={:.2e})",
            rep.name,
            rep.mode,
            rep.node_count,
            rep.element_count,
            rep.free_dofs,
            rep.total_dofs,
            rep.skyline_bandwidth,
            rep.max_displacement,
            rep.max_von_mises_stress,
            rep.max_element_id,
            rep.equilibrium.balanced,
            rep.equilibrium.relative_residual
        );
    }
    Ok(())
}

fn run_spring(
    spec_path: &Path,
    mesh_path: Option<&Path>,
    schema: CliStepSchema,
    output: Option<&Path>,
    json: bool,
) -> Result<(), String> {
    let raw = fs::read_to_string(spec_path)
        .map_err(|e| format!("failed to read `{}`: {e}", spec_path.display()))?;
    let val: serde_json::Value =
        serde_json::from_str(&raw).map_err(|e| format!("invalid spring JSON: {e}"))?;
    let is_torsion = val
        .get("kind")
        .and_then(serde_json::Value::as_str)
        .is_some_and(|k| k.eq_ignore_ascii_case("torsion"))
        || val.get("body_coils").is_some();

    if is_torsion {
        let spec: TorsionSpringSpec =
            serde_json::from_value(val).map_err(|e| format!("invalid TorsionSpringSpec: {e}"))?;
        let res =
            design_torsion_spring(&spec).map_err(|e| format!("torsion spring failed: {e}"))?;
        if let Some(mp) = mesh_path {
            let mesh = res.mesh.as_ref().ok_or_else(|| {
                "build_3d_mesh was false; no 3D spring mesh generated".to_string()
            })?;
            write_mesh_output(mesh, &spec.name, mp, false, schema.into())?;
        }
        if let Some(op) = output {
            let txt = serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?;
            fs::write(op, txt).map_err(|e| format!("failed to write `{}`: {e}", op.display()))?;
        }
        if json {
            println!(
                "{}",
                serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?
            );
        } else {
            println!(
                "Torsion Spring `{}`: C={:.2} Ki={:.3} k={:.2} N*mm/rad | sig_max={:.2} MPa | goodman_sf={:?} | wt={} euler={:?} safe={}",
                res.report.name,
                res.report.spring_index_c,
                res.report.inner_curvature_factor_ki,
                res.report.angular_rate_n_mm_per_rad,
                res.report.sigma_max_mpa,
                res.report.goodman_fatigue_safety_factor,
                res.report.mesh_watertight,
                res.report.mesh_euler,
                res.report.design_safe
            );
        }
    } else {
        let spec: CompressionSpringSpec = serde_json::from_value(val)
            .map_err(|e| format!("invalid CompressionSpringSpec: {e}"))?;
        let res = design_compression_spring(&spec)
            .map_err(|e| format!("compression spring failed: {e}"))?;
        if let Some(mp) = mesh_path {
            let mesh = res.mesh.as_ref().ok_or_else(|| {
                "build_3d_mesh was false; no 3D spring mesh generated".to_string()
            })?;
            write_mesh_output(mesh, &spec.name, mp, false, schema.into())?;
        }
        if let Some(op) = output {
            let txt = serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?;
            fs::write(op, txt).map_err(|e| format!("failed to write `{}`: {e}", op.display()))?;
        }
        if json {
            println!(
                "{}",
                serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?
            );
        } else {
            println!(
                "Compression Spring `{}`: C={:.2} Kw={:.3} k={:.3} N/mm | tau_max={:.2} MPa | L0/D={:.2} (buck_safe={}) | goodman_sf={:?} | wt={} euler={:?} safe={}",
                res.report.name,
                res.report.spring_index_c,
                res.report.wahl_factor_kw,
                res.report.spring_rate_n_per_mm,
                res.report.tau_max_mpa,
                res.report.slenderness_ratio,
                res.report.buckling_safe,
                res.report.goodman_fatigue_safety_factor,
                res.report.mesh_watertight,
                res.report.mesh_euler,
                res.report.design_safe
            );
        }
    }
    Ok(())
}

fn run_flange(
    spec_path: &Path,
    mesh_path: Option<&Path>,
    schema: CliStepSchema,
    output: Option<&Path>,
    json: bool,
) -> Result<(), String> {
    let raw = fs::read_to_string(spec_path)
        .map_err(|e| format!("failed to read `{}`: {e}", spec_path.display()))?;
    let spec: BoltedFlangeSpec =
        serde_json::from_str(&raw).map_err(|e| format!("invalid BoltedFlangeSpec JSON: {e}"))?;
    let res = design_bolted_flange(&spec).map_err(|e| format!("bolted flange failed: {e}"))?;

    if let Some(mp) = mesh_path {
        let mesh = res
            .combined_mesh
            .as_ref()
            .ok_or_else(|| "build_3d_assembly was false; no 3D mesh generated".to_string())?;
        write_mesh_output(mesh, &spec.name, mp, false, schema.into())?;
    }
    if let Some(op) = output {
        let txt = serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?;
        fs::write(op, txt).map_err(|e| format!("failed to write `{}`: {e}", op.display()))?;
    }
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?
        );
    } else {
        println!(
            "Bolted Flange `{}`: {}x{} on BCD={:.1}mm | preload={:.0}N/bolt T={:.1}Nm | gasket seat={:.1}/oper={:.1}MPa | sep_sf={:?} bolt_sf={:.2} | wt={} euler={:?} safe={}",
            res.report.name,
            res.report.bolt_count,
            res.report.bolt_size,
            res.report.bolt_circle_diameter_mm,
            res.report.bolt_preload_n,
            res.report.tightening_torque_nm,
            res.report.gasket_seating_pressure_mpa,
            res.report.gasket_operating_pressure_mpa,
            res.report.separation_safety_factor,
            res.report.bolt_proof_safety_factor,
            res.report.all_components_watertight,
            res.report.lower_flange_euler,
            res.report.joint_safe
        );
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_laminate(
    spec_path: Option<&Path>,
    layup: Option<&str>,
    preset: CliCompositePreset,
    ply_thickness: f64,
    nx: Option<f64>,
    ny: Option<f64>,
    nxy: Option<f64>,
    mx: Option<f64>,
    my: Option<f64>,
    mxy: Option<f64>,
    delta_t: Option<f64>,
    mesh_path: Option<&Path>,
    schema: CliStepSchema,
    output: Option<&Path>,
    json: bool,
) -> Result<(), String> {
    let mut spec = if let Some(path) = spec_path {
        let raw = fs::read_to_string(path)
            .map_err(|e| format!("failed to read `{}`: {e}", path.display()))?;
        serde_json::from_str::<LaminateSpec>(&raw)
            .map_err(|e| format!("invalid LaminateSpec JSON: {e}"))?
    } else if let Some(code) = layup {
        let mat = CompositeMaterialPreset::from(preset).properties();
        LaminateSpec::from_layup_code(
            format!("cli_{code}"),
            mat,
            code,
            ply_thickness,
            LaminateLoads::default(),
        )
        .map_err(|e| format!("invalid layup `{code}`: {e}"))?
    } else {
        return Err(
            "provide either a LaminateSpec JSON file or --layup \"[0/45/-45/90]s\"".to_string(),
        );
    };

    if let Some(v) = nx {
        spec.loads.n_n_per_mm[0] = v;
    }
    if let Some(v) = ny {
        spec.loads.n_n_per_mm[1] = v;
    }
    if let Some(v) = nxy {
        spec.loads.n_n_per_mm[2] = v;
    }
    if let Some(v) = mx {
        spec.loads.m_n_mm_per_mm[0] = v;
    }
    if let Some(v) = my {
        spec.loads.m_n_mm_per_mm[1] = v;
    }
    if let Some(v) = mxy {
        spec.loads.m_n_mm_per_mm[2] = v;
    }
    if let Some(v) = delta_t {
        spec.loads.delta_t_c = v;
    }

    let report = solve_laminate(&spec).map_err(|e| format!("laminate CLT solve failed: {e}"))?;

    if let Some(mp) = mesh_path {
        let plate = build_laminate_plate_mesh(&spec, 100.0, 50.0)
            .map_err(|e| format!("failed to build laminate 3D plate: {e}"))?;
        write_mesh_output(&plate, &spec.name, mp, false, schema.into())?;
    }
    if let Some(op) = output {
        let txt = serde_json::to_string_pretty(&report).map_err(|e| e.to_string())?;
        fs::write(op, txt).map_err(|e| format!("failed to write `{}`: {e}", op.display()))?;
    }
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&report).map_err(|e| e.to_string())?
        );
    } else {
        println!(
            "Composite CLT `{}`: {} plies (H={:.3}mm) | sym(B==0)={} balanced={} quasi_iso={} | Ex={:.0} Ey={:.0} Gxy={:.0} MPa | FPF RF: Tsai-Wu={:?} (ply {:?}), Tsai-Hill={:?}, MaxStress={:?} ({:?})",
            report.name,
            report.ply_count,
            report.total_thickness_mm,
            report.is_symmetric_matrix,
            report.is_balanced,
            report.is_quasi_isotropic_in_plane,
            report.ex_eff_mpa,
            report.ey_eff_mpa,
            report.gxy_eff_mpa,
            report.fpf_tsai_wu_rf,
            report.fpf_tsai_wu_ply,
            report.fpf_tsai_hill_rf,
            report.fpf_max_stress_rf,
            report.fpf_max_stress_mode
        );
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn run_surface_cam(
    spec_path: &Path,
    output: Option<&Path>,
    dialect_override: Option<CliGCodeDialect>,
    svg_path: Option<&Path>,
    surface_mesh_path: Option<&Path>,
    report_path: Option<&Path>,
    schema: CliStepSchema,
    json: bool,
) -> Result<(), String> {
    let raw = fs::read_to_string(spec_path)
        .map_err(|e| format!("failed to read `{}`: {e}", spec_path.display()))?;
    let mut spec: SurfaceCamJobSpec =
        serde_json::from_str(&raw).map_err(|e| format!("invalid SurfaceCamJobSpec JSON: {e}"))?;
    if let Some(d) = dialect_override {
        spec.dialect = d.into();
    }

    let res = generate_surface_cam_toolpath(&spec)
        .map_err(|e| format!("3-axis surface CAM failed: {e}"))?;

    if let Some(op) = output {
        if let Some(parent) = op.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent)
                    .map_err(|e| format!("failed to create dir `{}`: {e}", parent.display()))?;
            }
        }
        fs::write(op, &res.gcode)
            .map_err(|e| format!("failed to write G-code `{}`: {e}", op.display()))?;
    }
    if let Some(sp) = svg_path {
        let svg = export_surface_cam_svg(&res);
        fs::write(sp, svg).map_err(|e| format!("failed to write SVG `{}`: {e}", sp.display()))?;
    }
    if let Some(mp) = surface_mesh_path {
        let mesh = surface_target_to_mesh(&spec.target, 48, 5.0)
            .map_err(|e| format!("surface mesh tessellation failed: {e}"))?;
        write_mesh_output(&mesh, &spec.name, mp, false, schema.into())?;
    }
    if let Some(rp) = report_path {
        let txt = serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?;
        fs::write(rp, txt)
            .map_err(|e| format!("failed to write report `{}`: {e}", rp.display()))?;
    }
    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?
        );
    } else {
        println!(
            "3-Axis Surface CAM `{}` [{}]: R={:.2}mm step={:.3}mm scallop={:.5}mm | passes={} CL_pts={} | gouges={} (free={}) | cut={:.1}mm time={:.2}min | G-code={} lines",
            res.report.name,
            res.report.strategy_name,
            res.report.ball_radius_mm,
            res.report.effective_step_mm,
            res.report.theoretical_scallop_height_mm,
            res.report.pass_count,
            res.report.cl_point_count,
            res.report.gouge_report.gouge_count,
            res.report.gouge_report.gouge_free,
            res.report.cutting_distance_mm,
            res.report.estimated_cycle_time_min,
            res.report.gcode_line_count
        );
    }
    Ok(())
}

fn run_drive(
    spec_path: &Path,
    mesh_path: Option<&Path>,
    schema: CliStepSchema,
    output: Option<&Path>,
    json: bool,
) -> Result<(), String> {
    let raw = fs::read_to_string(spec_path)
        .map_err(|e| format!("failed to read `{}`: {e}", spec_path.display()))?;
    let val: serde_json::Value =
        serde_json::from_str(&raw).map_err(|e| format!("invalid drive JSON: {e}"))?;

    if val.get("sun_teeth").is_some() {
        let spec: PlanetaryDriveSpec =
            serde_json::from_value(val).map_err(|e| format!("invalid PlanetaryDriveSpec: {e}"))?;
        let res = synthesize_planetary_drive(&spec)
            .map_err(|e| format!("planetary drive synthesis failed: {e}"))?;
        if let Some(mp) = mesh_path {
            let mesh = res
                .combined_mesh
                .as_ref()
                .ok_or_else(|| "build_3d_assembly was false; no 3D mesh generated".to_string())?;
            write_mesh_output(mesh, &spec.name, mp, false, schema.into())?;
        }
        if let Some(op) = output {
            let txt = serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?;
            fs::write(op, txt).map_err(|e| format!("failed to write `{}`: {e}", op.display()))?;
        }
        if json {
            println!(
                "{}",
                serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?
            );
        } else {
            println!(
                "Planetary Gearbox `{}` [{:?}]: Zs/Zp/Zr={}/{}/{} Np={} | i={:.4} out_rpm={:.1} out_T={:.2}Nm | phasing_ok={} clearance={:.2}mm | Lewis_SF={:.2} | wt={} collision_free={}",
                res.report.name,
                res.report.mode,
                res.report.constraints.sun_teeth,
                res.report.constraints.planet_teeth,
                res.report.constraints.ring_teeth,
                res.report.constraints.planet_count,
                res.report.gear_ratio,
                res.report.output_rpm,
                res.report.output_torque_nm,
                res.report.constraints.phasing_ok,
                res.report.planet_tip_clearance_mm,
                res.report.min_bending_safety_factor,
                res.report.assembly_watertight,
                res.report.collision_free
            );
        }
    } else {
        let spec: BeltDriveSpec =
            serde_json::from_value(val).map_err(|e| format!("invalid BeltDriveSpec: {e}"))?;
        let res = synthesize_belt_drive(&spec)
            .map_err(|e| format!("belt drive synthesis failed: {e}"))?;
        if let Some(mp) = mesh_path {
            let mesh = res
                .combined_mesh
                .as_ref()
                .ok_or_else(|| "build_3d_assembly was false; no 3D mesh generated".to_string())?;
            write_mesh_output(mesh, &spec.name, mp, false, schema.into())?;
        }
        if let Some(op) = output {
            let txt = serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?;
            fs::write(op, txt).map_err(|e| format!("failed to write `{}`: {e}", op.display()))?;
        }
        if json {
            println!(
                "{}",
                serde_json::to_string_pretty(&res.report).map_err(|e| e.to_string())?
            );
        } else {
            println!(
                "Belt Drive `{}` [{} x{}]: D1={:.1} D2={:.1} C={:.2} L={:.2}mm | wrap={:.1}/{:.1}deg | T1={:.1}N T2={:.1}N Fc={:.1}N | P_rated={:.0}W (SF={:.2}) | wt={}",
                res.report.name,
                res.report.belt_kind_name,
                res.report.belt_count,
                res.report.driver_pitch_diameter_mm,
                res.report.driven_pitch_diameter_mm,
                res.report.center_distance_mm,
                res.report.pitch_length_mm,
                res.report.driver_wrap_angle_deg,
                res.report.driven_wrap_angle_deg,
                res.report.tight_side_tension_t1_n,
                res.report.slack_side_tension_t2_n,
                res.report.centrifugal_tension_n,
                res.report.total_rated_power_w,
                res.report.power_safety_factor,
                res.report.assembly_watertight
            );
        }
    }
    Ok(())
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    if cli.info {
        println!(
            "freecad-rs {} targeting compatibility with FreeCAD/FreeCAD (C++/OpenCASCADE + Python)",
            env!("CARGO_PKG_VERSION")
        );
        return ExitCode::SUCCESS;
    }

    match cli.command {
        Some(Command::Build {
            model,
            output,
            ascii,
            schema,
            parallel,
            stats,
        }) => match run_build(&model, &output, ascii, schema, parallel, stats) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::ImportStep {
            input,
            output,
            schema,
            segments,
            repair,
            json,
        }) => match run_import_step(&input, output.as_deref(), schema, segments, repair, json) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::ImportDxf {
            input,
            height,
            symmetric,
            revolve,
            angle,
            segments,
            output,
            schema,
            json,
        }) => match run_import_dxf(
            &input,
            height,
            symmetric,
            revolve,
            angle,
            segments,
            output.as_deref(),
            schema,
            json,
        ) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Inspect {
            mesh,
            density,
            json,
        }) => match run_inspect(&mesh, density, json) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Repair {
            input,
            output,
            tol,
            min_area,
            no_fill_holes,
            max_hole_edges,
            strategy,
            schema,
            json,
        }) => match run_repair(
            &input,
            &output,
            tol,
            min_area,
            no_fill_holes,
            max_hole_edges,
            strategy,
            schema,
            json,
        ) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::CheckAssembly {
            assembly,
            tol,
            json,
        }) => match run_check_assembly(&assembly, tol, json) {
            Ok(true) => ExitCode::SUCCESS,
            Ok(false) => ExitCode::FAILURE,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Diff { a, b, tol, json }) => match run_diff(&a, &b, tol, json) {
            Ok(true) => ExitCode::SUCCESS,
            Ok(false) => ExitCode::FAILURE,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Drawing {
            input,
            output,
            title,
            views,
            crease_angle,
            no_hidden,
            no_dims,
            json,
        }) => match run_drawing(
            &input,
            &output,
            title.as_deref(),
            &views,
            crease_angle,
            no_hidden,
            no_dims,
            json,
        ) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Sheetmetal {
            spec,
            folded,
            flat,
            schema,
            json,
        }) => match run_sheetmetal(&spec, folded.as_deref(), flat.as_deref(), schema, json) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Slice {
            input,
            layer_height,
            nozzle,
            filament,
            infill,
            walls,
            output,
            json,
        }) => match run_slice(
            &input,
            layer_height,
            nozzle,
            filament,
            infill,
            walls,
            output.as_deref(),
            json,
        ) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Section {
            input,
            plane,
            svg,
            json,
        }) => match run_section(&input, &plane, svg.as_deref(), json) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Cam {
            input,
            tool_diameter,
            stepdown,
            stepover,
            feed_rate,
            plunge_rate,
            spindle_rpm,
            safe_z,
            slice_z,
            depth,
            tabs,
            mesh,
            dxf,
            schema,
            output,
            svg,
            json,
        }) => match run_cam(
            &input,
            tool_diameter,
            stepdown,
            stepover,
            feed_rate,
            plunge_rate,
            spindle_rpm,
            safe_z,
            slice_z,
            depth,
            tabs,
            mesh.as_deref(),
            dxf.as_deref(),
            schema,
            output.as_deref(),
            svg.as_deref(),
            json,
        ) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Stress {
            input,
            plane,
            material,
            support,
            load,
            length,
            axial,
            axis,
            min_sf,
            json,
        }) => match run_stress(
            &input, &plane, &material, &support, load, length, axial, &axis, min_sf, json,
        ) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Bom {
            assembly,
            format,
            tol,
            output,
            explode,
            exploded_glb,
            exploded_svg,
            json,
        }) => match run_bom(
            &assembly,
            format,
            tol,
            output.as_deref(),
            explode,
            exploded_glb.as_deref(),
            exploded_svg.as_deref(),
            json,
        ) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Subdivide {
            input,
            output,
            iterations,
            json,
        }) => match run_subdivide(&input, &output, iterations, json) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Decimate {
            input,
            output,
            ratio,
            cell_size,
            json,
        }) => match run_decimate(&input, &output, ratio, cell_size, json) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Kinematics { spec, json }) => match run_kinematics(&spec, json) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Stdpart {
            kind,
            module,
            teeth,
            teeth2,
            pressure_angle,
            face_width,
            helix_angle,
            bore,
            backlash,
            size,
            length,
            bearing,
            output,
            schema,
            json,
        }) => match run_stdpart(
            kind,
            module,
            teeth,
            teeth2,
            pressure_angle,
            face_width,
            helix_angle,
            bore,
            backlash,
            &size,
            length,
            &bearing,
            output.as_deref(),
            schema,
            json,
        ) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Tolerance {
            chain,
            vector_3d,
            samples,
            seed,
            prng,
            modified_rss_factor,
            fit,
            nominal,
            mesh,
            pmi,
            output,
            extract_pmi,
            json,
        }) => match run_tolerance(
            chain.as_deref(),
            vector_3d,
            samples,
            seed,
            prng,
            modified_rss_factor,
            fit.as_deref(),
            nominal,
            mesh.as_deref(),
            pmi.as_deref(),
            output.as_deref(),
            extract_pmi.as_deref(),
            json,
        ) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Fea { spec, output, json }) => {
            match run_fea(&spec, output.as_deref(), json) {
                Ok(()) => ExitCode::SUCCESS,
                Err(e) => {
                    eprintln!("error: {e}");
                    ExitCode::FAILURE
                }
            }
        }
        Some(Command::Thermal { spec, output, json }) => {
            match run_thermal(&spec, output.as_deref(), json) {
                Ok(()) => ExitCode::SUCCESS,
                Err(e) => {
                    eprintln!("error: {e}");
                    ExitCode::FAILURE
                }
            }
        }
        Some(Command::Arch {
            spec,
            output,
            svg,
            dxf,
            bom,
            schema,
            json,
        }) => match run_arch(
            &spec,
            output.as_deref(),
            svg.as_deref(),
            dxf.as_deref(),
            bom.as_deref(),
            schema,
            json,
        ) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::ImportIges {
            input,
            pad,
            segments,
            output,
            schema,
            json,
        }) => match run_import_iges(&input, pad, segments, output.as_deref(), schema, json) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Modal { spec, output, json }) => {
            match run_modal(&spec, output.as_deref(), json) {
                Ok(()) => ExitCode::SUCCESS,
                Err(e) => {
                    eprintln!("error: {e}");
                    ExitCode::FAILURE
                }
            }
        }
        Some(Command::Piping {
            spec,
            mesh,
            schema,
            output,
            json,
        }) => match run_piping(&spec, mesh.as_deref(), schema, output.as_deref(), json) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Nest {
            spec,
            svg,
            dxf,
            sheet_index,
            output,
            json,
        }) => match run_nest(
            &spec,
            svg.as_deref(),
            dxf.as_deref(),
            sheet_index,
            output.as_deref(),
            json,
        ) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::FrameFea { spec, output, json }) => {
            match run_frame_fea(&spec, output.as_deref(), json) {
                Ok(()) => ExitCode::SUCCESS,
                Err(e) => {
                    eprintln!("error: {e}");
                    ExitCode::FAILURE
                }
            }
        }
        Some(Command::Enclosure {
            spec,
            mesh,
            body_dxf,
            lid_dxf,
            nested_dxf,
            nested_svg,
            schema,
            output,
            json,
        }) => match run_enclosure(
            &spec,
            mesh.as_deref(),
            body_dxf.as_deref(),
            lid_dxf.as_deref(),
            nested_dxf.as_deref(),
            nested_svg.as_deref(),
            schema,
            output.as_deref(),
            json,
        ) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Geartrain {
            spec,
            mesh,
            schema,
            output,
            json,
        }) => match run_geartrain(&spec, mesh.as_deref(), schema, output.as_deref(), json) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::PlaneFea {
            spec,
            svg,
            deformation_scale,
            output,
            json,
        }) => match run_plane_fea(
            &spec,
            svg.as_deref(),
            deformation_scale,
            output.as_deref(),
            json,
        ) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Spring {
            spec,
            mesh,
            schema,
            output,
            json,
        }) => match run_spring(&spec, mesh.as_deref(), schema, output.as_deref(), json) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Flange {
            spec,
            mesh,
            schema,
            output,
            json,
        }) => match run_flange(&spec, mesh.as_deref(), schema, output.as_deref(), json) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Laminate {
            spec,
            layup,
            preset,
            ply_thickness,
            nx,
            ny,
            nxy,
            mx,
            my,
            mxy,
            delta_t,
            mesh,
            schema,
            output,
            json,
        }) => match run_laminate(
            spec.as_deref(),
            layup.as_deref(),
            preset,
            ply_thickness,
            nx,
            ny,
            nxy,
            mx,
            my,
            mxy,
            delta_t,
            mesh.as_deref(),
            schema,
            output.as_deref(),
            json,
        ) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::SurfaceCam {
            spec,
            output,
            dialect,
            svg,
            surface_mesh,
            report,
            schema,
            json,
        }) => match run_surface_cam(
            &spec,
            output.as_deref(),
            dialect,
            svg.as_deref(),
            surface_mesh.as_deref(),
            report.as_deref(),
            schema,
            json,
        ) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        Some(Command::Drive {
            spec,
            mesh,
            schema,
            output,
            json,
        }) => match run_drive(&spec, mesh.as_deref(), schema, output.as_deref(), json) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("error: {e}");
                ExitCode::FAILURE
            }
        },
        None => {
            println!(
                "freecad-rs v{} — run `freecad-rs --help` for build/laminate/surface-cam/drive/plane-fea/spring/flange/frame-fea/enclosure/geartrain/modal/piping/nest/fea/thermal/arch/import-iges/kinematics/stdpart/tolerance/cam/stress/bom/subdivide/decimate/drawing/sheetmetal/slice/section/import-step/import-dxf/inspect/repair/check-assembly/diff commands.",
                env!("CARGO_PKG_VERSION")
            );
            ExitCode::SUCCESS
        }
    }
}

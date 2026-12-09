#![forbid(unsafe_code)]

use clap::{Parser, Subcommand, ValueEnum};
use freecad_rs_core::{
    analyze_mesh, analyze_mesh_beam_stress, analyze_mesh_section, build_sheet_metal,
    cam_job_from_mesh, compute_mass_properties, decimate_mesh_clustering, decimate_mesh_qem,
    diagnose_mesh, diff_meshes, dxf_to_pad, dxf_to_revolve, export_bom_csv, export_bom_json,
    export_bom_markdown, export_cam_svg, export_drawing_dxf, export_drawing_svg,
    export_exploded_glb, export_exploded_svg, export_flat_pattern_dxf, export_flat_pattern_svg,
    export_section_svg, export_step, generate_cam_toolpaths, generate_gcode, import_dxf_2d,
    import_step_mesh, import_step_mesh_with_options, material_by_name, project_mesh_views,
    read_3mf_bytes, read_fcstd_bytes, read_glb, read_gltf, read_obj, read_stl_auto, repair_mesh,
    slice_mesh, subdivide_loop, validate_dxf_r12, validate_svg_drawing, write_3mf_bytes,
    write_fcstd_bytes, write_glb, write_gltf, write_obj, write_stl_ascii, write_stl_binary,
    Assembly, BeamLoadSpec, BeamSupportCase, BendingAxis, CamJobSpec, CamToolParams, Document,
    DrawingOptions, DxfImportOptions, HoldingTabs, ProjectionView, RevolveAxis, SectionPlane,
    SheetMetalPart, SliceOptions, StepExportOptions, StepImportOptions, StepSchema, TriangleMesh,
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

#[derive(Debug, Parser)]
#[command(
    name = "freecad-rs",
    version,
    about = "Parametric Rust CAD/CAE/CAM kernel: Spreadsheet/VarSet expressions, 2D sketch solver, 3D feature/CSG/NURBS engine, Sheet Metal unfolding, HLR 3-view drawings, 3D print slicer, CNC 2.5D CAM & GRBL G-code, Euler-Bernoulli beam stress & deflection, Assembly BOM & exploded views, Loop subdivision / QEM decimation, STEP AP214/AP242, DXF-to-3D, .FCStd ZIP, GLB/glTF 2.0/3MF."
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

    /// Repair a mesh/CAD solid (weld vertices, drop degenerates, fix winding & outward normals)
    Repair {
        /// Input file (.stl, .obj, .step/.stp, or .fcstd)
        input: PathBuf,

        /// Output path (.stl, .obj, or .step/.stp)
        #[arg(short = 'o', long = "output")]
        output: PathBuf,

        /// Vertex weld tolerance (mm)
        #[arg(long, default_value_t = 1e-6)]
        tol: f64,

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

    /// Generate 2.5D CNC milling toolpaths (Profile + holding tabs, Pocket clearing, G81/G83 Peck Drill) and RS-274 / GRBL G-code
    Cam {
        /// Input CamJobSpec JSON file OR 3D CAD/mesh file (.json, .fcstd, .stl, .obj, .glb, .3mf, .step/.stp)
        input: PathBuf,

        /// End-mill / drill cutter diameter in mm (used when deriving from a 3D mesh)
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

        /// Optional GRBL / RS-274 G-code output path (.nc or .gcode)
        #[arg(short = 'o', long = "output")]
        output: Option<PathBuf>,

        /// Optional 2D SVG toolpath preview output path
        #[arg(long)]
        svg: Option<PathBuf>,

        /// Emit machine-readable JSON CAM report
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

fn run_repair(input: &Path, output: &Path, tol: f64, json: bool) -> Result<(), String> {
    let mesh = load_mesh(input)?;
    let (repaired, rep) = repair_mesh(&mesh, tol);
    let name = input
        .file_stem()
        .and_then(|s| s.to_str())
        .unwrap_or("repaired");
    write_mesh_output(&repaired, name, output, false, StepSchema::Ap242)?;

    if json {
        let out = serde_json::to_string_pretty(&rep).map_err(|e| e.to_string())?;
        println!("{out}");
    } else {
        println!("Repaired: {} -> {}", input.display(), output.display());
        println!("  welded_vertices:    {}", rep.welded_vertices);
        println!("  flipped_triangles:  {}", rep.flipped_triangles);
        println!("  inverted_fixed:     {}", rep.inverted_components_fixed);
        println!(
            "  watertight:         {} -> {}",
            rep.before.metrics.watertight, rep.after.metrics.watertight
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
    output: Option<&Path>,
    svg_out: Option<&Path>,
    json: bool,
) -> Result<(), String> {
    let t0 = Instant::now();
    let ext = file_ext_lower(input);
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
            json,
        }) => match run_repair(&input, &output, tol, json) {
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
        None => {
            println!(
                "freecad-rs v{} — run `freecad-rs --help` for build/cam/stress/bom/subdivide/decimate/drawing/sheetmetal/slice/section/import-step/import-dxf/inspect/repair/check-assembly/diff commands.",
                env!("CARGO_PKG_VERSION")
            );
            ExitCode::SUCCESS
        }
    }
}

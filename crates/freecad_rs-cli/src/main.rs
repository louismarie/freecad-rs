#![forbid(unsafe_code)]

use clap::{Parser, Subcommand, ValueEnum};
use freecad_rs_core::{
    analyze_mesh, diff_meshes, export_drawing_dxf, export_drawing_svg, export_step,
    import_step_mesh, read_fcstd_bytes, read_obj, read_stl_auto, write_fcstd_bytes, write_obj,
    write_stl_ascii, write_stl_binary, Document, DrawingOptions, StepExportOptions, StepSchema,
    TriangleMesh,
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

#[derive(Debug, Parser)]
#[command(
    name = "freecad-rs",
    version,
    about = "Parametric Rust CAD kernel, 2D constraint sketch solver, 3D feature/CSG engine, STEP AP214/AP242, .FCStd ZIP, and SVG/DXF 2D drawing pipeline."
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
    /// Build a parametric CAD model (.json or .FCStd) and export to STL, OBJ, STEP, FCStd, SVG, or DXF
    Build {
        /// Path to the parametric model (.json or .fcstd)
        model: PathBuf,

        /// Output path (.stl, .obj, .step/.stp, .fcstd, .svg, or .dxf)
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

    /// Inspect a CAD/mesh file (.stl, .obj, .step/.stp, or .fcstd) and print invariants
    Inspect {
        /// Path to CAD or mesh file
        mesh: PathBuf,

        /// Emit machine-readable JSON metrics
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
        "step" | "stp" => {
            let text = fs::read_to_string(path)
                .map_err(|e| format!("failed to read `{}`: {e}", path.display()))?;
            let (mesh, _) = import_step_mesh(&text)
                .map_err(|e| format!("failed to parse STEP `{}`: {e}", path.display()))?;
            Ok(mesh)
        }
        "fcstd" => {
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
        "obj" => {
            let text = write_obj(mesh, &doc.name).map_err(|e| e.to_string())?;
            fs::write(output, text)
                .map_err(|e| format!("failed to write `{}`: {e}", output.display()))?;
        }
        "step" | "stp" => {
            let opts = StepExportOptions {
                schema: schema.into(),
                product_name: doc.name.clone(),
                ..StepExportOptions::default()
            };
            let text = export_step(mesh, &opts).map_err(|e| e.to_string())?;
            fs::write(output, text)
                .map_err(|e| format!("failed to write `{}`: {e}", output.display()))?;
        }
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
        _ => {
            if ascii {
                let text = write_stl_ascii(mesh, &doc.name).map_err(|e| e.to_string())?;
                fs::write(output, text)
                    .map_err(|e| format!("failed to write `{}`: {e}", output.display()))?;
            } else {
                let bytes = write_stl_binary(mesh, &doc.name).map_err(|e| e.to_string())?;
                fs::write(output, bytes)
                    .map_err(|e| format!("failed to write `{}`: {e}", output.display()))?;
            }
        }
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

fn run_inspect(path: &Path, json: bool) -> Result<(), String> {
    let ext = file_ext_lower(path);
    if ext == "step" || ext == "stp" {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("failed to read `{}`: {e}", path.display()))?;
        let (mesh, step_rep) = import_step_mesh(&text)
            .map_err(|e| format!("STEP validation failed for `{}`: {e}", path.display()))?;
        let m = analyze_mesh(&mesh);
        if json {
            let val = serde_json::json!({
                "step": step_rep,
                "mesh": m,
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
        }
        return Ok(());
    }

    let mesh = load_mesh(path)?;
    let m = analyze_mesh(&mesh);

    if json {
        let out = serde_json::to_string_pretty(&m).map_err(|e| e.to_string())?;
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
    }

    Ok(())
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
        Some(Command::Inspect { mesh, json }) => match run_inspect(&mesh, json) {
            Ok(()) => ExitCode::SUCCESS,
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
        None => {
            println!(
                "freecad-rs v{} — run `freecad-rs --help` for build/inspect/diff commands or `cargo run -p freecad_rs-parity -- verify` for the parity harness.",
                env!("CARGO_PKG_VERSION")
            );
            ExitCode::SUCCESS
        }
    }
}

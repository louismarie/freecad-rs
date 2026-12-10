#![forbid(unsafe_code)]

mod pass10;
mod pass11;
mod pass12;
mod pass13;
mod pass8;
mod pass9;

use clap::{Parser, Subcommand};
use freecad_rs_core::{
    analyze_gear_mesh_pair, analyze_mesh, analyze_mesh_beam_stress, analyze_mesh_section,
    analyze_tolerance_stack_1d, analyze_tolerance_stack_3d, bend_allowance, build_sheet_metal,
    calculate_iso286_fit, cam_job_from_mesh, compute_mass_properties, decimate_mesh_clustering,
    decimate_mesh_qem, decimate_mesh_qem_target, diff_meshes, dxf_to_pad, dxf_to_revolve,
    dxf_to_sketch, eval_expression, export_bom_csv, export_bom_json, export_bom_markdown,
    export_cam_svg, export_drawing_dxf, export_drawing_svg, export_exploded_glb,
    export_exploded_svg, export_flat_pattern_dxf, export_flat_pattern_svg, export_section_svg,
    export_step, export_step_ap242, generate_cam_toolpaths, generate_gcode, import_dxf_2d,
    import_step_mesh, import_step_mesh_with_options, make_box, make_cylinder,
    make_din625_ball_bearing, make_iso4017_hex_bolt, make_iso4032_hex_nut, make_iso7089_washer,
    make_sphere, material_by_name, pack_fcstd_xml, pad_polygon, parse_and_validate_step,
    parse_and_validate_step_with_options, parse_step_summary, project_mesh_views, read_3mf_bytes,
    read_fcstd_bytes, read_glb, read_gltf, read_obj, read_stl_auto, repair_mesh, slice_mesh,
    slice_mesh_at_z, solve_gear_train, solve_planetary_gearbox, subdivide_loop, validate_dxf_r12,
    validate_svg_drawing, verify_step_pmi_roundtrip, verify_step_roundtrip, write_3mf_bytes,
    write_fcstd_bytes, write_glb, write_gltf, write_obj, write_step_summary, write_stl_ascii,
    write_stl_binary, Assembly, AssemblySpec, BaseWall, BeamLoadSpec, BeamSupportCase,
    BendDirection, BendingAxis, CadError, CamJobSpec, CamOperation, CamToolParams,
    Din625BearingSpec, Document, DocumentSpec, DofStatus, DrawingOptions, DxfImportOptions,
    ExprValue, FeatureOp, FlangeSpec, FourBarAssemblyMode, FourBarLinkage, GdtSymbol,
    GearTrainSpec, GrashofClass, HoldingTabs, HoleHead, IkOptions, InvoluteGearSpec, Iso286FitKind,
    Iso4017HexBoltSpec, Iso4032HexNutSpec, Iso7089WasherSpec, JointKind, KinematicChain,
    KinematicJoint, Mate, MaterialCondition, MeshMetrics, NurbsCurve, NurbsSurface,
    PlanetaryGearboxSpec, PlanetaryMode, PmiAnnotation, ProfileSide, ProjectionView, RevolveAxis,
    SectionPlane, SheetMetalPart, Sketch2D, SliceOptions, SliderCrankMechanism, Spreadsheet,
    StepExportOptions, StepImportOptions, StepSchema, ToleranceChainSpec, ToleranceContributor,
    ToleranceDistribution, Transform3D, TriangleMesh, VarSet, Vec3, WallEdge,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::fs;
use std::path::PathBuf;
use std::time::Instant;

#[derive(Debug, Parser)]
#[command(name = "freecad_rs-parity")]
struct Cli {
    #[command(subcommand)]
    command: Command,
}

#[derive(Debug, Subcommand)]
enum Command {
    Verify {
        #[arg(long)]
        strict: bool,
        #[arg(long)]
        live_oracle: bool,
    },
    Bench,
}

#[derive(Debug, Deserialize)]
struct Manifest {
    repo: String,
    upstream: String,
    cases: Vec<ManifestCase>,
}

#[derive(Debug, Deserialize)]
struct ManifestCase {
    id: String,
    #[serde(default = "default_category")]
    category: String,
    description: String,
    fixture: String,
}

fn default_category() -> String {
    "geometry".to_string()
}

#[derive(Debug, Serialize)]
struct CaseReport {
    id: String,
    category: String,
    description: String,
    passed: bool,
    elapsed_us: u128,
    detail: String,
}

#[derive(Debug, Serialize)]
struct ParityReport {
    repo: String,
    upstream: String,
    passed: usize,
    total: usize,
    pass_rate_pct: f64,
    live_oracle: bool,
    total_elapsed_us: u128,
    cases: Vec<CaseReport>,
}

fn check_mesh_expectations(fixture: &serde_json::Value, m: &MeshMetrics) -> (bool, String) {
    let mut ok = true;
    let mut notes = Vec::new();

    if let Some(ev) = fixture
        .get("expected_volume")
        .and_then(serde_json::Value::as_f64)
    {
        let tol = fixture
            .get("volume_abs_tol")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(1e-2);
        if (m.volume - ev).abs() > tol {
            ok = false;
            notes.push(format!("vol_err={:.4}", (m.volume - ev).abs()));
        }
    } else if let Some(approx) = fixture
        .get("expected_volume_approx")
        .and_then(serde_json::Value::as_f64)
    {
        let tol_pct = fixture
            .get("tolerance_pct")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(1.0);
        let rel_pct = ((m.volume - approx).abs() / approx.max(1e-12)) * 100.0;
        if rel_pct > tol_pct {
            ok = false;
            notes.push(format!("vol_rel={rel_pct:.3}%>{tol_pct}%"));
        }
    }

    if let Some(ea) = fixture
        .get("expected_surface_area")
        .and_then(serde_json::Value::as_f64)
    {
        let tol = fixture
            .get("area_abs_tol")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(1e-2);
        if (m.surface_area - ea).abs() > tol {
            ok = false;
            notes.push(format!("area_err={:.4}", (m.surface_area - ea).abs()));
        }
    } else if let Some(approx_a) = fixture
        .get("expected_surface_area_approx")
        .and_then(serde_json::Value::as_f64)
    {
        let tol_pct = fixture
            .get("tolerance_pct")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(1.0);
        let rel_pct = ((m.surface_area - approx_a).abs() / approx_a.max(1e-12)) * 100.0;
        if rel_pct > tol_pct {
            ok = false;
            notes.push(format!("area_rel={rel_pct:.3}%>{tol_pct}%"));
        }
    }

    if let Some(ee) = fixture
        .get("expected_euler")
        .and_then(serde_json::Value::as_i64)
    {
        if m.euler_characteristic != ee {
            ok = false;
            notes.push(format!("euler={}!=expected({ee})", m.euler_characteristic));
        }
    }

    let expect_wt = fixture
        .get("expect_watertight")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(true);
    if expect_wt && !m.watertight {
        ok = false;
        notes.push(format!(
            "not_watertight(b={},nm={})",
            m.boundary_edges, m.non_manifold_edges
        ));
    }

    if let Some(exp_min) = fixture
        .get("expected_bbox_min")
        .and_then(serde_json::Value::as_array)
    {
        for (i, val) in exp_min.iter().enumerate().take(3) {
            if let Some(ev) = val.as_f64() {
                if (m.bbox_min[i] - ev).abs() > 1e-3 {
                    ok = false;
                    notes.push(format!("bbox_min[{i}]={:.3}!={ev:.3}", m.bbox_min[i]));
                }
            }
        }
    }
    if let Some(exp_max) = fixture
        .get("expected_bbox_max")
        .and_then(serde_json::Value::as_array)
    {
        for (i, val) in exp_max.iter().enumerate().take(3) {
            if let Some(ev) = val.as_f64() {
                if (m.bbox_max[i] - ev).abs() > 1e-3 {
                    ok = false;
                    notes.push(format!("bbox_max[{i}]={:.3}!={ev:.3}", m.bbox_max[i]));
                }
            }
        }
    }

    let base = format!(
        "tris={} vol={:.3} area={:.3} wt={} euler={}",
        m.triangle_count, m.volume, m.surface_area, m.watertight, m.euler_characteristic
    );
    if notes.is_empty() {
        (ok, base)
    } else {
        (ok, format!("{base} [{}]", notes.join(", ")))
    }
}

fn eval_legacy_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let op = fixture["op"].as_str().unwrap_or("box");
    let p = &fixture["params"];
    let mesh = if op == "box" {
        freecad_rs_core::make_box(
            p["x"].as_f64().unwrap_or(1.0),
            p["y"].as_f64().unwrap_or(1.0),
            p["z"].as_f64().unwrap_or(1.0),
            false,
        )
    } else {
        let m = freecad_rs_core::make_cylinder(
            p["r"].as_f64().unwrap_or(1.0),
            p["h"].as_f64().unwrap_or(1.0),
            p["segments"].as_u64().unwrap_or(32) as usize,
        );
        freecad_rs_core::translate_mesh(
            m,
            p["translate"][0].as_f64().unwrap_or(0.0),
            p["translate"][1].as_f64().unwrap_or(0.0),
            p["translate"][2].as_f64().unwrap_or(0.0),
        )
    };
    let m = analyze_mesh(&mesh);
    Ok(check_mesh_expectations(fixture, &m))
}

fn eval_document_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(spec)?;
    doc.recompute()?;
    let mesh = doc.output_mesh()?;
    let m = analyze_mesh(mesh);
    Ok(check_mesh_expectations(fixture, &m))
}

fn eval_sketch_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let sketch: Sketch2D = serde_json::from_value(fixture["sketch"].clone())?;
    let solved = sketch.solve()?;

    let max_res = fixture
        .get("max_residual")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(1e-9);
    let mut ok = solved.converged && solved.residual <= max_res;

    if let Some(exp_dof) = fixture
        .get("expected_dof")
        .and_then(serde_json::Value::as_u64)
    {
        if solved.dof != exp_dof as usize {
            ok = false;
        }
    }

    if let Some(exp_status) = fixture
        .get("expected_status")
        .and_then(serde_json::Value::as_str)
    {
        let status_str = match solved.status {
            DofStatus::FullyConstrained => "fully_constrained",
            DofStatus::UnderConstrained => "under_constrained",
            DofStatus::OverConstrained => "over_constrained",
            DofStatus::Conflicting => "conflicting",
        };
        if status_str != exp_status {
            ok = false;
        }
    }

    if let Some(exp_pts) = fixture
        .get("expected_points")
        .and_then(serde_json::Value::as_object)
    {
        for (pid, coords) in exp_pts {
            let p = solved.point(pid)?;
            let ex = coords[0].as_f64().unwrap_or(0.0);
            let ey = coords[1].as_f64().unwrap_or(0.0);
            if (p.0 - ex).abs() > 1e-6 || (p.1 - ey).abs() > 1e-6 {
                ok = false;
            }
        }
    }

    if let Some(exp_rads) = fixture
        .get("expected_radii")
        .and_then(serde_json::Value::as_object)
    {
        for (eid, val) in exp_rads {
            let r = solved.radius(eid)?;
            let er = val.as_f64().unwrap_or(0.0);
            if (r - er).abs() > 1e-6 {
                ok = false;
            }
        }
    }

    let mut detail = format!(
        "res={:.2e} iters={} dof={} status={:?}",
        solved.residual, solved.iterations, solved.dof, solved.status
    );

    if let Some(pad_h) = fixture
        .get("pad_height")
        .and_then(serde_json::Value::as_f64)
    {
        let poly = solved.to_polygon()?;
        let mesh = pad_polygon(&poly, pad_h, false)?;
        let m = analyze_mesh(&mesh);
        let (mesh_ok, mesh_detail) = check_mesh_expectations(fixture, &m);
        ok = ok && mesh_ok;
        detail.push_str(&format!(" | pad: {mesh_detail}"));
    }

    Ok((ok, detail))
}

fn eval_dag_incremental_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(spec)?;
    let rep1 = doc.recompute()?;
    let m1 = analyze_mesh(doc.output_mesh()?);

    let mut ok = m1.watertight;
    if let Some(ev1) = fixture
        .get("initial_expected_volume")
        .and_then(serde_json::Value::as_f64)
    {
        if (m1.volume - ev1).abs() > 1.0 {
            ok = false;
        }
    }

    let param_name = fixture["mutation"]["param"]
        .as_str()
        .ok_or("missing mutation.param")?;
    let param_val = fixture["mutation"]["value"]
        .as_f64()
        .ok_or("missing mutation.value")?;
    doc.set_parameter(param_name, ExprValue::Number(param_val))?;
    let rep2 = doc.recompute()?;
    let m2 = analyze_mesh(doc.output_mesh()?);

    if !m2.watertight {
        ok = false;
    }
    if let Some(ev2) = fixture
        .get("mutated_expected_volume")
        .and_then(serde_json::Value::as_f64)
    {
        if (m2.volume - ev2).abs() > 1.0 {
            ok = false;
        }
    }
    if let Some(skipped) = fixture
        .get("expected_skipped")
        .and_then(serde_json::Value::as_array)
    {
        for s in skipped {
            if let Some(name) = s.as_str() {
                if !rep2.skipped_nodes.iter().any(|n| n == name) {
                    ok = false;
                }
            }
        }
    }
    if let Some(evaled) = fixture
        .get("expected_evaluated")
        .and_then(serde_json::Value::as_array)
    {
        for e in evaled {
            if let Some(name) = e.as_str() {
                if !rep2.evaluated_nodes.iter().any(|n| n == name) {
                    ok = false;
                }
            }
        }
    }

    let detail = format!(
        "init_eval={} mut_eval={} mut_skip={} vol1={:.2} vol2={:.2} wt={}",
        rep1.evaluated_nodes.len(),
        rep2.evaluated_nodes.len(),
        rep2.skipped_nodes.len(),
        m1.volume,
        m2.volume,
        m2.watertight
    );
    Ok((ok, detail))
}

fn eval_io_roundtrip_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(spec)?;
    doc.recompute()?;
    let orig = doc.output_mesh()?;
    let max_hd = fixture
        .get("max_hausdorff")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(1e-3);

    let bin_bytes = write_stl_binary(orig, &doc.name)?;
    let from_bin = read_stl_auto(&bin_bytes)?;
    let diff_bin = diff_meshes(orig, &from_bin, max_hd);

    let ascii_text = write_stl_ascii(orig, &doc.name)?;
    let from_ascii = read_stl_auto(ascii_text.as_bytes())?;
    let diff_ascii = diff_meshes(orig, &from_ascii, max_hd);

    let obj_text = write_obj(orig, &doc.name)?;
    let from_obj = read_obj(&obj_text)?;
    let diff_obj = diff_meshes(orig, &from_obj, max_hd);

    let step_text = write_step_summary(orig, &doc.name)?;
    let step_sum = parse_step_summary(&step_text)?;

    let m = analyze_mesh(orig);
    let ok = diff_bin.within_tolerance
        && diff_ascii.within_tolerance
        && diff_obj.within_tolerance
        && diff_bin.metrics_b.watertight
        && diff_ascii.metrics_b.watertight
        && diff_obj.metrics_b.watertight
        && diff_bin.metrics_b.euler_characteristic == m.euler_characteristic
        && diff_ascii.metrics_b.euler_characteristic == m.euler_characteristic
        && diff_obj.metrics_b.euler_characteristic == m.euler_characteristic
        && step_sum.watertight == m.watertight
        && step_sum.euler_characteristic == m.euler_characteristic
        && (step_sum.volume - m.volume).abs() < 1e-3;

    let detail = format!(
        "hd_bin={:.2e} hd_ascii={:.2e} hd_obj={:.2e} step_faces={} euler={}",
        diff_bin.hausdorff_distance,
        diff_ascii.hausdorff_distance,
        diff_obj.hausdorff_distance,
        step_sum.face_count,
        m.euler_characteristic
    );
    Ok((ok, detail))
}

fn eval_50_feature_bench_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let feature_count = fixture
        .get("feature_count")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(50) as usize;

    let mut doc = Document::new("parametric_50_feature_assembly");
    doc.set_parameter("base_w", 10.0)?;
    doc.set_parameter("base_d", 8.0)?;
    doc.set_parameter("base_h", 4.0)?;
    doc.set_parameter("pitch", 12.0)?;
    doc.set_parameter("tail_scale", 1.0)?;

    // Feature 0: base block
    doc.add_feature(
        "f00",
        FeatureOp::Box {
            sx: "base_w".into(),
            sy: "base_d".into(),
            sz: "base_h".into(),
            center: false,
        },
    )?;

    // Features 1..(N-2): parametric chain of translated & rotated blocks
    for i in 1..(feature_count.saturating_sub(2)) {
        let prev = format!("f{:02}", i - 1);
        let cur = format!("f{:02}", i);
        if i % 5 == 0 {
            doc.add_feature(
                cur,
                FeatureOp::Rotate {
                    input: prev,
                    axis: [0.0.into(), 0.0.into(), 1.0.into()],
                    angle_deg: 0.0.into(),
                },
            )?;
        } else {
            doc.add_feature(
                cur,
                FeatureOp::Translate {
                    input: prev,
                    dx: "pitch".into(),
                    dy: 0.0.into(),
                    dz: 0.0.into(),
                },
            )?;
        }
    }

    // Feature N-2: parametric tail scale controlled by `tail_scale`
    let penult_prev = format!("f{:02}", feature_count.saturating_sub(3));
    let penult = format!("f{:02}", feature_count.saturating_sub(2));
    doc.add_feature(
        penult.clone(),
        FeatureOp::Scale {
            input: penult_prev,
            sx: "tail_scale".into(),
            sy: 1.0.into(),
            sz: 1.0.into(),
        },
    )?;

    // Feature N-1: final linear pattern of 2 instances
    let last = format!("f{:02}", feature_count.saturating_sub(1));
    doc.add_feature(
        last.clone(),
        FeatureOp::LinearPattern {
            input: penult,
            direction: [0.0.into(), 1.0.into(), 0.0.into()],
            spacing: 20.0.into(),
            count: 2usize.into(),
            fuse: false,
        },
    )?;
    doc.set_output(last);

    let t_full = Instant::now();
    let rep_full = doc.recompute()?;
    let full_us = t_full.elapsed().as_micros();
    let m1 = analyze_mesh(doc.output_mesh()?);

    // Mutate only `tail_scale` -> only the last 2 nodes should recompute, 48 skipped!
    doc.set_parameter("tail_scale", 2.0)?;
    let t_inc = Instant::now();
    let rep_inc = doc.recompute()?;
    let inc_us = t_inc.elapsed().as_micros();
    let m2 = analyze_mesh(doc.output_mesh()?);

    let expected_v1 = 10.0 * 8.0 * 4.0 * 2.0; // 640
    let expected_v2 = expected_v1 * 2.0; // 1280
    let ok = rep_full.evaluated_nodes.len() == feature_count
        && rep_inc.evaluated_nodes.len() == 2
        && rep_inc.skipped_nodes.len() == feature_count - 2
        && (m1.volume - expected_v1).abs() < 1e-6
        && (m2.volume - expected_v2).abs() < 1e-6
        && m1.watertight
        && m2.watertight;

    let detail = format!(
        "nodes={} full={}us inc={}us(eval={},skip={}) vol1={:.1} vol2={:.1}",
        feature_count,
        full_us,
        inc_us,
        rep_inc.evaluated_nodes.len(),
        rep_inc.skipped_nodes.len(),
        m1.volume,
        m2.volume
    );
    Ok((ok, detail))
}

fn eval_step_brep_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(spec)?;
    doc.recompute()?;
    let orig = doc.output_mesh()?;
    let m_orig = analyze_mesh(orig);

    let schema = match fixture
        .get("schema")
        .and_then(serde_json::Value::as_str)
        .unwrap_or("ap214")
    {
        "ap242" => StepSchema::Ap242,
        _ => StepSchema::Ap214,
    };
    let max_hd = fixture
        .get("max_hausdorff")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(1e-4);

    let opts = StepExportOptions {
        schema,
        product_name: doc.name.clone(),
        ..StepExportOptions::default()
    };
    let step_text = export_step(orig, &opts)?;
    let (reconstructed, report) = import_step_mesh(&step_text)?;
    let diff = diff_meshes(orig, &reconstructed, max_hd);

    let mut ok = report.valid
        && report.dangling_refs.is_empty()
        && report.duplicate_ids.is_empty()
        && report.has_closed_shell
        && report.has_manifold_solid_brep
        && report.schema == schema.schema_identifier()
        && report.vertex_count == m_orig.vertex_count
        && report.advanced_face_count == m_orig.triangle_count
        && diff.within_tolerance
        && diff.metrics_b.watertight == m_orig.watertight
        && diff.metrics_b.euler_characteristic == m_orig.euler_characteristic;

    let (mesh_ok, _) = check_mesh_expectations(fixture, &diff.metrics_b);
    ok = ok && mesh_ok;

    let detail = format!(
        "schema={} ents={} dangling=0 faces={} verts={} hd={:.2e} vol={:.2} euler={}",
        report.schema,
        report.total_entities,
        report.advanced_face_count,
        report.vertex_count,
        diff.hausdorff_distance,
        diff.metrics_b.volume,
        diff.metrics_b.euler_characteristic
    );
    Ok((ok, detail))
}

fn eval_fcstd_roundtrip_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(spec)?;
    doc.recompute()?;
    let orig = doc.output_mesh()?.clone();
    let m_orig = analyze_mesh(&orig);

    let zip_bytes = write_fcstd_bytes(&doc, Some(&orig))?;
    let (mut reloaded, summary) = read_fcstd_bytes(&zip_bytes)?;
    reloaded.recompute()?;
    let m_reloaded = analyze_mesh(reloaded.output_mesh()?);
    let diff = diff_meshes(&orig, reloaded.output_mesh()?, 1e-4);

    let mut ok = summary.has_gui_document
        && summary.has_embedded_mesh
        && diff.within_tolerance
        && m_reloaded.watertight == m_orig.watertight
        && m_reloaded.euler_characteristic == m_orig.euler_characteristic;

    let mut mut_detail = String::new();
    if let Some(mut_obj) = fixture.get("mutation") {
        if let (Some(p), Some(v)) = (
            mut_obj.get("param").and_then(serde_json::Value::as_str),
            mut_obj.get("value").and_then(serde_json::Value::as_f64),
        ) {
            reloaded.set_parameter(p, ExprValue::Number(v))?;
            let rep2 = reloaded.recompute()?;
            let m2 = analyze_mesh(reloaded.output_mesh()?);
            if let Some(ev2) = fixture
                .get("mutated_expected_volume")
                .and_then(serde_json::Value::as_f64)
            {
                let tol = fixture
                    .get("volume_abs_tol")
                    .and_then(serde_json::Value::as_f64)
                    .unwrap_or(1.0);
                if (m2.volume - ev2).abs() > tol || !m2.watertight {
                    ok = false;
                }
            }
            mut_detail = format!(
                " mut_vol={:.2} mut_eval={}",
                m2.volume,
                rep2.evaluated_nodes.len()
            );
        }
    }

    let detail = format!(
        "zip={}B objs={} vol={:.2} hd={:.2e} wt={}{}",
        zip_bytes.len(),
        summary.object_count,
        m_reloaded.volume,
        diff.hausdorff_distance,
        m_reloaded.watertight,
        mut_detail
    );
    Ok((ok, detail))
}

fn eval_fcstd_native_xml_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let doc_xml = fixture["document_xml"]
        .as_str()
        .ok_or("missing document_xml in fcstd_native_xml fixture")?;
    let gui_xml = fixture.get("gui_xml").and_then(serde_json::Value::as_str);
    let zip_bytes = pack_fcstd_xml(doc_xml, gui_xml)?;
    let (mut doc, summary) = read_fcstd_bytes(&zip_bytes)?;
    doc.recompute()?;
    let m = analyze_mesh(doc.output_mesh()?);
    let (ok, mesh_detail) = check_mesh_expectations(fixture, &m);
    let detail = format!(
        "fcstd_objs={} schema={} | {mesh_detail}",
        summary.object_count, summary.schema_version
    );
    Ok((ok, detail))
}

fn eval_drawing_svg_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(spec)?;
    doc.recompute()?;
    let mesh = doc.output_mesh()?;

    let opts = DrawingOptions {
        title: doc.name.clone(),
        views: vec![
            ProjectionView::Top,
            ProjectionView::Front,
            ProjectionView::Right,
            ProjectionView::Isometric,
        ],
        include_hidden_lines: true,
        crease_angle_deg: 20.0,
        include_dimensions: true,
    };
    let svg = export_drawing_svg(mesh, &opts)?;
    let rep = validate_svg_drawing(&svg)?;

    let min_visible = fixture
        .get("min_visible_lines")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(12) as usize;
    let expected_views = fixture
        .get("expected_views")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(4) as usize;

    let ok = rep.valid
        && rep.views_found.len() == expected_views
        && rep.visible_lines >= min_visible
        && rep.dimension_lines >= expected_views * 2;

    let detail = format!(
        "views={} visible={} hidden={} dims={} bytes={}",
        rep.views_found.len(),
        rep.visible_lines,
        rep.hidden_lines,
        rep.dimension_lines,
        svg.len()
    );
    Ok((ok, detail))
}

fn eval_drawing_dxf_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(spec)?;
    doc.recompute()?;
    let mesh = doc.output_mesh()?;

    let opts = DrawingOptions {
        title: doc.name.clone(),
        views: vec![
            ProjectionView::Top,
            ProjectionView::Front,
            ProjectionView::Right,
            ProjectionView::Isometric,
        ],
        include_hidden_lines: true,
        crease_angle_deg: 20.0,
        include_dimensions: true,
    };
    let dxf = export_drawing_dxf(mesh, &opts)?;
    let rep = validate_dxf_r12(&dxf)?;

    let min_lines = fixture
        .get("min_lines")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(16) as usize;

    let ok = rep.valid
        && rep.acad_version == "AC1009"
        && rep.line_count >= min_lines
        && rep.visible_line_count > 0
        && rep.text_count >= 4;

    let detail = format!(
        "ver={} layers={} lines={}(vis={}) texts={} bytes={}",
        rep.acad_version,
        rep.layers.len(),
        rep.line_count,
        rep.visible_line_count,
        rep.text_count,
        dxf.len()
    );
    Ok((ok, detail))
}

fn eval_100_feature_parallel_bench_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let branches = fixture
        .get("branches")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(20) as usize;

    // Each branch has 5 features (Box -> Cylinder -> Translate cylinder -> CSG Cut -> Place sub-part)
    // across `branches` independent parallel branches, merged via Compound = 5*branches + 1 nodes.
    let build_doc = || -> Result<Document, Box<dyn std::error::Error>> {
        let mut clean_doc = Document::new("parallel_100_feature_assembly");
        clean_doc.set_parameter("plate_w", 20.0)?;
        clean_doc.set_parameter("plate_d", 16.0)?;
        clean_doc.set_parameter("plate_h", 8.0)?;
        clean_doc.set_parameter("hole_r", 3.0)?;

        let mut leaves = Vec::with_capacity(branches);
        for b in 0..branches {
            let ox = (b % 5) as f64 * 30.0;
            let oy = (b / 5) as f64 * 25.0;
            let b_box = format!("b{b:02}_0_box");
            let b_cyl = format!("b{b:02}_1_cyl");
            let b_cyl_pos = format!("b{b:02}_2_cyl_pos");
            let b_cut = format!("b{b:02}_3_cut");
            let b_trn = format!("b{b:02}_4_move");

            clean_doc.add_feature(
                b_box.clone(),
                FeatureOp::Box {
                    sx: "plate_w".into(),
                    sy: "plate_d".into(),
                    sz: "plate_h".into(),
                    center: false,
                },
            )?;
            clean_doc.add_feature(
                b_cyl.clone(),
                FeatureOp::Cylinder {
                    radius: "hole_r".into(),
                    height: "plate_h + 4".into(),
                    segments: 24,
                },
            )?;
            clean_doc.add_feature(
                b_cyl_pos.clone(),
                FeatureOp::Translate {
                    input: b_cyl,
                    dx: "plate_w / 2".into(),
                    dy: "plate_d / 2".into(),
                    dz: (-2.0).into(),
                },
            )?;
            clean_doc.add_feature(
                b_cut.clone(),
                FeatureOp::BooleanCut {
                    base: b_box,
                    tool: b_cyl_pos,
                },
            )?;
            clean_doc.add_feature(
                b_trn.clone(),
                FeatureOp::Translate {
                    input: b_cut,
                    dx: ExprValue::Number(ox),
                    dy: ExprValue::Number(oy),
                    dz: ExprValue::Number(0.0),
                },
            )?;
            leaves.push(b_trn);
        }
        clean_doc.add_feature("assembly_out", FeatureOp::Compound { inputs: leaves })?;
        clean_doc.set_output("assembly_out");
        Ok(clean_doc)
    };

    let mut doc_seq = build_doc()?;
    let t_seq = Instant::now();
    let rep_seq = doc_seq.recompute()?;
    let seq_us = t_seq.elapsed().as_micros();
    let m_seq = analyze_mesh(doc_seq.output_mesh()?);

    let mut doc_par = build_doc()?;
    let t_par = Instant::now();
    let rep_par = doc_par.recompute_parallel()?;
    let par_us = t_par.elapsed().as_micros();
    let m_par = analyze_mesh(doc_par.output_mesh()?);

    let expected_nodes = branches * 5 + 1;
    let speedup = if par_us > 0 {
        (seq_us as f64) / (par_us as f64)
    } else {
        1.0
    };

    let ok = rep_seq.evaluated_nodes.len() == expected_nodes
        && rep_par.evaluated_nodes.len() == expected_nodes
        && m_seq.watertight
        && m_par.watertight
        && m_seq.triangle_count == m_par.triangle_count
        && m_seq.vertex_count == m_par.vertex_count
        && (m_seq.volume - m_par.volume).abs() < 1e-9;

    let detail = format!(
        "nodes={} seq={}us par={}us speedup={:.2}x tris={} vol={:.2} exact_match={}",
        expected_nodes,
        seq_us,
        par_us,
        speedup,
        m_par.triangle_count,
        m_par.volume,
        (m_seq.volume - m_par.volume).abs() < 1e-9
    );
    Ok((ok, detail))
}

fn eval_step_roundtrip_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let schema = match fixture
        .get("schema")
        .and_then(serde_json::Value::as_str)
        .unwrap_or("ap214")
    {
        "ap242" => StepSchema::Ap242,
        _ => StepSchema::Ap214,
    };
    let max_hd = fixture
        .get("max_hausdorff")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(1e-4);

    if let Some(raw_step) = fixture
        .get("analytical_step")
        .and_then(serde_json::Value::as_str)
    {
        let segs = fixture
            .get("curve_segments")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(48) as usize;
        let imp_opts = StepImportOptions {
            curve_segments: segs,
            ..StepImportOptions::default()
        };
        let (imported, val_rep) = import_step_mesh_with_options(raw_step, imp_opts)?;
        let m_imp = analyze_mesh(&imported);
        let exp_opts = StepExportOptions {
            schema,
            product_name: val_rep.product_name.clone(),
            ..StepExportOptions::default()
        };
        let rt = verify_step_roundtrip(&imported, &exp_opts, max_hd)?;
        let (mesh_ok, mesh_detail) = check_mesh_expectations(fixture, &m_imp);
        let ok = val_rep.valid && rt.conserved && mesh_ok;
        let detail = format!(
            "analytical_ents={} rt_ents={} hd={:.2e} vol_rel={:.2e} | {mesh_detail}",
            val_rep.total_entities, rt.entity_count, rt.hausdorff_distance, rt.volume_rel_diff
        );
        return Ok((ok, detail));
    }

    let spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(spec)?;
    doc.recompute()?;
    let orig = doc.output_mesh()?;
    let exp_opts = StepExportOptions {
        schema,
        product_name: doc.name.clone(),
        ..StepExportOptions::default()
    };
    let rt = verify_step_roundtrip(orig, &exp_opts, max_hd)?;
    let (imported, _) = import_step_mesh(&export_step(orig, &exp_opts)?)?;
    let m_imp = analyze_mesh(&imported);
    let (mesh_ok, _) = check_mesh_expectations(fixture, &m_imp);
    let ok = rt.conserved && mesh_ok;
    let detail = format!(
        "schema={} ents={} vol={:.3} vol_rel={:.2e} area_rel={:.2e} bbox_err={:.2e} hd={:.2e} wt={} euler={}",
        rt.schema,
        rt.entity_count,
        rt.imported_volume,
        rt.volume_rel_diff,
        rt.area_rel_diff,
        rt.bbox_max_diff,
        rt.hausdorff_distance,
        rt.imported_watertight,
        rt.imported_euler
    );
    Ok((ok, detail))
}

fn eval_nurbs_eval_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let radius = fixture
        .get("circle_radius")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(10.0);
    let circle = NurbsCurve::rational_circle_arc(
        Vec3::ZERO,
        Vec3(1.0, 0.0, 0.0),
        Vec3(0.0, 1.0, 0.0),
        radius,
        0.0,
        2.0 * std::f64::consts::PI,
    )?;

    let mut max_rad_err = 0.0f64;
    let mut max_tan_dot = 0.0f64;
    for k in 0..=40 {
        let u = (k as f64) / 40.0;
        let p = circle.evaluate(u)?;
        let t = circle.tangent(u)?;
        max_rad_err = max_rad_err.max((p.norm() - radius).abs());
        max_tan_dot = max_tan_dot.max(p.dot(t).abs());
    }
    let arc_len = circle.arc_length(256)?;
    let expected_len = 2.0 * std::f64::consts::PI * radius;
    let len_rel_err = (arc_len - expected_len).abs() / expected_len;

    // Periodic cubic B-spline C2 seam continuity check
    let periodic = NurbsCurve::periodic_uniform(
        vec![
            Vec3(radius, 0.0, 0.0),
            Vec3(0.0, radius, 0.0),
            Vec3(-radius, 0.0, 0.0),
            Vec3(0.0, -radius, 0.0),
        ],
        3,
    )?;
    let (u0, u1) = periodic.domain()?;
    let seam_pos_err = periodic.evaluate(u0)?.dist(periodic.evaluate(u1)?);
    let seam_tan_err = periodic.tangent(u0)?.dist(periodic.tangent(u1)?);

    // Quadratic tensor-product NURBS dome surface
    let dome_h = fixture
        .get("dome_control_z")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(8.0);
    let grid = vec![
        vec![
            Vec3(0.0, 0.0, 0.0),
            Vec3(0.0, 5.0, 0.0),
            Vec3(0.0, 10.0, 0.0),
        ],
        vec![
            Vec3(5.0, 0.0, 0.0),
            Vec3(5.0, 5.0, dome_h),
            Vec3(5.0, 10.0, 0.0),
        ],
        vec![
            Vec3(10.0, 0.0, 0.0),
            Vec3(10.0, 5.0, 0.0),
            Vec3(10.0, 10.0, 0.0),
        ],
    ];
    let surf = NurbsSurface::clamped_uniform(grid, None, 2, 2)?;
    let center_pt = surf.evaluate(0.5, 0.5)?;
    let center_n = surf.normal(0.5, 0.5)?;
    let expected_center_z = 0.25 * dome_h; // B_{1,2}(0.5)^2 = 0.25
    let surf_z_err = (center_pt.2 - expected_center_z).abs();
    let surf_n_err = center_n.dist(Vec3(0.0, 0.0, 1.0));
    let tess = surf.tessellate(8, 8)?;

    let ok = max_rad_err < 1e-11
        && max_tan_dot < 1e-9
        && len_rel_err < 1e-3
        && seam_pos_err < 1e-12
        && seam_tan_err < 1e-12
        && surf_z_err < 1e-12
        && surf_n_err < 1e-12
        && tess.triangles.len() == 128;

    let detail = format!(
        "circle_rad_err={max_rad_err:.2e} len_rel={len_rel_err:.2e} seam={seam_pos_err:.2e} dome_z={:.3} tris={}",
        center_pt.2,
        tess.triangles.len()
    );
    Ok((ok, detail))
}

fn eval_assembly_check_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: AssemblySpec = serde_json::from_value(fixture["assembly"].clone())?;
    let asm = Assembly::from_spec(spec)?;
    let tol = fixture
        .get("mate_tol")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(1e-5);
    let (_, rep) = asm.solve_and_check(tol)?;

    let exp_sat = fixture
        .get("expected_mates_satisfied")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(true);
    let exp_inter = fixture
        .get("expected_has_interference")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false);

    let mut ok = rep.mates_satisfied == exp_sat && rep.has_interference == exp_inter;
    if let Some(exp_cnt) = fixture
        .get("expected_collision_count")
        .and_then(serde_json::Value::as_u64)
    {
        if rep.collisions.len() != exp_cnt as usize {
            ok = false;
        }
    }
    if let Some(exp_vol) = fixture
        .get("expected_interference_volume")
        .and_then(serde_json::Value::as_f64)
    {
        let vol_tol = fixture
            .get("volume_abs_tol")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(1e-2);
        if (rep.total_interference_volume - exp_vol).abs() > vol_tol {
            ok = false;
        }
    }

    let detail = format!(
        "parts={} mates={} max_res={:.2e} iters={} bp={} inter={} inter_vol={:.3}",
        rep.part_count,
        rep.mate_count,
        rep.max_mate_residual,
        rep.iterations,
        rep.broadphase_pairs,
        rep.has_interference,
        rep.total_interference_volume
    );
    Ok((ok, detail))
}

fn eval_mass_properties_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(spec)?;
    doc.recompute()?;
    let mesh = doc.output_mesh()?;
    let density = fixture
        .get("density")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(1.0);
    let rel_tol = fixture
        .get("rel_tol")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(1e-6);
    let mp = compute_mass_properties(mesh, density)?;

    let mut ok = true;
    let mut check_val = |key: &str, actual: f64| {
        if let Some(exp) = fixture.get(key).and_then(serde_json::Value::as_f64) {
            let denom = exp.abs().max(1.0);
            if (actual - exp).abs() / denom > rel_tol {
                ok = false;
            }
        }
    };
    check_val("expected_volume", mp.volume);
    check_val("expected_mass", mp.mass);
    check_val("expected_ixx", mp.ixx);
    check_val("expected_iyy", mp.iyy);
    check_val("expected_izz", mp.izz);
    check_val("expected_ixy", mp.ixy);
    check_val("expected_ixz", mp.ixz);
    check_val("expected_iyz", mp.iyz);

    if let Some(com) = fixture
        .get("expected_com")
        .and_then(serde_json::Value::as_array)
    {
        for (i, v) in com.iter().enumerate().take(3) {
            if let Some(ev) = v.as_f64() {
                if (mp.center_of_mass[i] - ev).abs() > 1e-4 {
                    ok = false;
                }
            }
        }
    }

    let detail = format!(
        "vol={:.2} mass={:.2} com=[{:.2},{:.2},{:.2}] I=[{:.2},{:.2},{:.2}]",
        mp.volume,
        mp.mass,
        mp.center_of_mass[0],
        mp.center_of_mass[1],
        mp.center_of_mass[2],
        mp.ixx,
        mp.iyy,
        mp.izz
    );
    Ok((ok, detail))
}

fn eval_mesh_repair_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(spec)?;
    doc.recompute()?;
    let orig = doc.output_mesh()?.clone();
    let m_orig = analyze_mesh(&orig);

    let mut corrupt = orig.clone();
    if fixture
        .get("scramble_even_tris")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(true)
    {
        for (idx, tri) in corrupt.triangles.iter_mut().enumerate() {
            if idx % 2 == 0 {
                tri.swap(1, 2);
            }
        }
    }
    if fixture
        .get("invert_all")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false)
    {
        corrupt.flip_winding();
    }
    if fixture
        .get("duplicate_first_tri")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(true)
    {
        if let Some(&first) = corrupt.triangles.first() {
            corrupt.triangles.push(first);
        }
    }

    let (repaired, rep) = repair_mesh(&corrupt, 1e-6);
    let m_after = analyze_mesh(&repaired);
    let ok = !rep.before.metrics.watertight
        && m_after.watertight
        && m_after.signed_volume > 0.0
        && (m_after.volume - m_orig.volume).abs() < 1e-4
        && m_after.euler_characteristic == m_orig.euler_characteristic
        && rep.after.inconsistently_oriented_edges == 0;

    let detail = format!(
        "wt:{}->{} svol:{:.1}->{:.1} flipped={} dup_drop={} euler={}",
        rep.before.metrics.watertight,
        m_after.watertight,
        rep.before.metrics.signed_volume,
        m_after.signed_volume,
        rep.flipped_triangles,
        rep.dropped_duplicate_triangles,
        m_after.euler_characteristic
    );
    Ok((ok, detail))
}

fn eval_security_step_guard_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let cycle_len = fixture
        .get("cycle_len")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(10) as usize;
    let entity_limit = fixture
        .get("entity_limit")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(50) as usize;

    let mut cyc = String::from(
        "ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n",
    );
    for i in 1..=cycle_len {
        let next = if i == cycle_len { 1 } else { i + 1 };
        cyc.push_str(&format!("#{i}=EDGE_LOOP('',(#{next}));\n"));
    }
    cyc.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
    let cyc_rejected = match parse_and_validate_step(&cyc) {
        Err(e) => e.to_string().contains("cyclic"),
        Ok(_) => false,
    };

    let mut big = String::from("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n");
    for i in 1..=(entity_limit + 25) {
        big.push_str(&format!("#{i}=CARTESIAN_POINT('',(0.0,0.0,0.0));\n"));
    }
    big.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
    let lim_rejected = match parse_and_validate_step_with_options(
        &big,
        StepImportOptions {
            max_entities: entity_limit,
            ..StepImportOptions::default()
        },
    ) {
        Err(e) => e.to_string().contains("exceeds limit"),
        Ok(_) => false,
    };

    let ok = cyc_rejected && lim_rejected;
    let detail = format!("cyclic_rejected={cyc_rejected} limit_rejected={lim_rejected}");
    Ok((ok, detail))
}

fn eval_security_fcstd_guard_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    use std::io::{Cursor, Write};
    use zip::write::SimpleFileOptions;
    use zip::{CompressionMethod, ZipWriter};

    let bomb_kb = fixture
        .get("bomb_kb")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(512) as usize;

    // 1. Path traversal archive
    let mut trav_buf = Cursor::new(Vec::new());
    {
        let mut zw = ZipWriter::new(&mut trav_buf);
        let opts = SimpleFileOptions::default().compression_method(CompressionMethod::Deflated);
        zw.start_file("../../escape.txt", opts)?;
        zw.write_all(b"escape")?;
        zw.start_file("Document.xml", opts)?;
        zw.write_all(b"<Document SchemaVersion=\"4\"/>")?;
        zw.finish()?;
    }
    let trav_rejected = match read_fcstd_bytes(&trav_buf.into_inner()) {
        Err(e) => e.to_string().contains("path traversal"),
        Ok(_) => false,
    };

    // 2. Deflate zip-bomb archive
    let mut bomb_buf = Cursor::new(Vec::new());
    {
        let mut zw = ZipWriter::new(&mut bomb_buf);
        let opts = SimpleFileOptions::default().compression_method(CompressionMethod::Deflated);
        zw.start_file("Document.xml", opts)?;
        zw.write_all(&vec![b'0'; bomb_kb * 1024])?;
        zw.finish()?;
    }
    let bomb_rejected = match read_fcstd_bytes(&bomb_buf.into_inner()) {
        Err(e) => e.to_string().contains("zip-bomb guard"),
        Ok(_) => false,
    };

    let ok = trav_rejected && bomb_rejected;
    let detail = format!("traversal_rejected={trav_rejected} zipbomb_rejected={bomb_rejected}");
    Ok((ok, detail))
}

fn eval_spreadsheet_incremental_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(spec)?;
    let rep1 = doc.recompute()?;
    let m1 = analyze_mesh(doc.output_mesh()?);

    let mut ok = m1.watertight;
    if let Some(exp_params) = fixture
        .get("expected_params")
        .and_then(serde_json::Value::as_object)
    {
        for (k, v) in exp_params {
            let Some(ev) = v.as_f64() else {
                continue;
            };
            let actual = rep1.resolved_parameters.get(k).copied().unwrap_or(f64::NAN);
            if (actual - ev).abs() > 1e-4 {
                ok = false;
            }
        }
    }

    if let Some(ev1) = fixture
        .get("initial_expected_volume")
        .and_then(serde_json::Value::as_f64)
    {
        let tol_pct = fixture
            .get("tolerance_pct")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(0.5);
        let rel_pct = ((m1.volume - ev1).abs() / ev1.max(1e-12)) * 100.0;
        if rel_pct > tol_pct {
            ok = false;
        }
    }

    let mut cyc_rejected = true;
    if fixture
        .get("check_cycle")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false)
    {
        let mut cyc = Spreadsheet::new("CycleTest");
        cyc.set_cell("A1", "=B1 + 1", Some("a"))
            .set_cell("B1", "=A1 + 1", Some("b"));
        cyc_rejected = matches!(
            cyc.resolve(&BTreeMap::new()),
            Err(CadError::CycleDetected(_))
        );
        ok = ok && cyc_rejected;
    }

    let mut mut_detail = String::new();
    if let Some(m_obj) = fixture.get("cell_mutation") {
        let sheet = m_obj["sheet"]
            .as_str()
            .ok_or("missing cell_mutation.sheet")?;
        let cell = m_obj["cell"].as_str().ok_or("missing cell_mutation.cell")?;
        let val: ExprValue = serde_json::from_value(m_obj["value"].clone())?;
        doc.set_spreadsheet_cell(sheet, cell, val)?;
        let rep2 = doc.recompute()?;
        let m2 = analyze_mesh(doc.output_mesh()?);
        if !m2.watertight {
            ok = false;
        }
        if let Some(ev2) = fixture
            .get("mutated_expected_volume")
            .and_then(serde_json::Value::as_f64)
        {
            let tol_pct = fixture
                .get("tolerance_pct")
                .and_then(serde_json::Value::as_f64)
                .unwrap_or(0.5);
            let rel_pct = ((m2.volume - ev2).abs() / ev2.max(1e-12)) * 100.0;
            if rel_pct > tol_pct {
                ok = false;
            }
        }
        if let Some(skipped) = fixture
            .get("expected_skipped")
            .and_then(serde_json::Value::as_array)
        {
            for s in skipped {
                if let Some(name) = s.as_str() {
                    if !rep2.skipped_nodes.iter().any(|n| n == name) {
                        ok = false;
                    }
                }
            }
        }
        if let Some(evaled) = fixture
            .get("expected_evaluated")
            .and_then(serde_json::Value::as_array)
        {
            for e in evaled {
                if let Some(name) = e.as_str() {
                    if !rep2.evaluated_nodes.iter().any(|n| n == name) {
                        ok = false;
                    }
                }
            }
        }
        mut_detail = format!(
            " mut_eval={} mut_skip={} vol2={:.2}",
            rep2.evaluated_nodes.len(),
            rep2.skipped_nodes.len(),
            m2.volume
        );
    }

    let detail = format!(
        "params={} init_eval={} vol1={:.2} cyc_err={cyc_rejected}{mut_detail}",
        rep1.resolved_parameters.len(),
        rep1.evaluated_nodes.len(),
        m1.volume
    );
    Ok((ok, detail))
}

fn eval_dxf_import_3d_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let dxf = fixture["dxf"].as_str().ok_or("missing dxf string")?;
    let segs = fixture
        .get("curve_segments")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(48) as usize;
    let opts = DxfImportOptions {
        curve_segments: segs,
        ..DxfImportOptions::default()
    };

    let mode = fixture
        .get("mode")
        .and_then(serde_json::Value::as_str)
        .unwrap_or("pad");

    let (mesh, dxf_doc) = if mode == "revolve" {
        let axis = match fixture
            .get("axis")
            .and_then(serde_json::Value::as_str)
            .unwrap_or("z")
        {
            "x" => RevolveAxis::X,
            "y" => RevolveAxis::Y,
            _ => RevolveAxis::Z,
        };
        let angle = fixture
            .get("angle_deg")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(360.0);
        let rev_segs = fixture
            .get("revolve_segments")
            .and_then(serde_json::Value::as_u64)
            .unwrap_or(48) as usize;
        dxf_to_revolve(dxf, axis, angle, rev_segs, &opts)?
    } else {
        let height = fixture
            .get("height")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(10.0);
        let sym = fixture
            .get("symmetric")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false);
        dxf_to_pad(dxf, height, sym, &opts)?
    };

    let sketch = dxf_to_sketch(&dxf_doc)?;
    let m = analyze_mesh(&mesh);
    let (mut ok, mesh_detail) = check_mesh_expectations(fixture, &m);
    if let Some(exp_ver) = fixture
        .get("expected_acad_version")
        .and_then(serde_json::Value::as_str)
    {
        if dxf_doc.acad_version != exp_ver {
            ok = false;
        }
    }
    if let Some(exp_holes) = fixture
        .get("expected_holes")
        .and_then(serde_json::Value::as_u64)
    {
        let actual_holes = dxf_doc.profiles.first().map(|p| p.holes.len()).unwrap_or(0);
        if actual_holes != exp_holes as usize {
            ok = false;
        }
    }
    if sketch.points.len() < 3 {
        ok = false;
    }

    let detail = format!(
        "ver={} ents={} loops={} sk_pts={} | {mesh_detail}",
        dxf_doc.acad_version,
        dxf_doc.entities.len(),
        dxf_doc.closed_loops.len(),
        sketch.points.len()
    );
    Ok((ok, detail))
}

fn eval_gltf_glb_roundtrip_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(spec)?;
    doc.recompute()?;
    let orig = doc.output_mesh()?;
    let m_orig = analyze_mesh(orig);
    let max_hd = fixture
        .get("max_hausdorff")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(1e-3);

    let glb_bytes = write_glb(orig, &doc.name)?;
    let (from_glb, rep_glb) = read_glb(&glb_bytes)?;
    let diff_glb = diff_meshes(orig, &from_glb, max_hd);

    let gltf_str = write_gltf(orig, &doc.name)?;
    let (from_gltf, rep_gltf) = read_gltf(&gltf_str)?;
    let diff_gltf = diff_meshes(orig, &from_gltf, max_hd);

    let ok = rep_glb.valid
        && rep_gltf.valid
        && rep_glb.version == "2.0"
        && rep_gltf.version == "2.0"
        && rep_glb.normal_count == rep_glb.vertex_count
        && rep_gltf.normal_count == rep_gltf.vertex_count
        && diff_glb.within_tolerance
        && diff_gltf.within_tolerance
        && diff_glb.metrics_b.watertight == m_orig.watertight
        && diff_gltf.metrics_b.watertight == m_orig.watertight
        && diff_glb.metrics_b.euler_characteristic == m_orig.euler_characteristic
        && diff_gltf.metrics_b.euler_characteristic == m_orig.euler_characteristic;

    let detail = format!(
        "glb={}B gltf={}B verts={} norms={} hd_glb={:.2e} hd_gltf={:.2e} euler={}",
        glb_bytes.len(),
        gltf_str.len(),
        rep_glb.vertex_count,
        rep_glb.normal_count,
        diff_glb.hausdorff_distance,
        diff_gltf.hausdorff_distance,
        diff_glb.metrics_b.euler_characteristic
    );
    Ok((ok, detail))
}

fn eval_threemf_roundtrip_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(spec)?;
    doc.recompute()?;
    let orig = doc.output_mesh()?;
    let m_orig = analyze_mesh(orig);
    let max_hd = fixture
        .get("max_hausdorff")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(1e-3);

    let bytes = write_3mf_bytes(orig, &doc.name)?;
    let (reconstructed, sum) = read_3mf_bytes(&bytes)?;
    let diff = diff_meshes(orig, &reconstructed, max_hd);

    let ok = sum.unit == "millimeter"
        && sum.object_count == 1
        && sum.entries.len() == 3
        && diff.within_tolerance
        && diff.metrics_b.watertight == m_orig.watertight
        && diff.metrics_b.euler_characteristic == m_orig.euler_characteristic;

    let detail = format!(
        "3mf={}B unit={} objs={} tris={} hd={:.2e} wt={} euler={}",
        bytes.len(),
        sum.unit,
        sum.object_count,
        sum.triangle_count,
        diff.hausdorff_distance,
        diff.metrics_b.watertight,
        diff.metrics_b.euler_characteristic
    );
    Ok((ok, detail))
}

fn eval_step_multisurface_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let cases = fixture["cases"]
        .as_array()
        .ok_or("missing cases array in step_multisurface")?;
    let segs = fixture
        .get("curve_segments")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(48) as usize;
    let imp_opts = StepImportOptions {
        curve_segments: segs,
        ..StepImportOptions::default()
    };

    let mut all_ok = true;
    let mut parts = Vec::new();
    for c in cases {
        let name = c["name"].as_str().unwrap_or("case");
        let step_text = c["step"].as_str().ok_or("missing step text in case")?;
        let (mesh, rep) = import_step_mesh_with_options(step_text, imp_opts)?;
        let m = analyze_mesh(&mesh);
        let (mut ok, _) = check_mesh_expectations(c, &m);
        if !rep.valid {
            ok = false;
        }
        if let Some(exp_surf) = c
            .get("expected_surface_type")
            .and_then(serde_json::Value::as_str)
        {
            if rep.surface_types.get(exp_surf).copied().unwrap_or(0) == 0 {
                ok = false;
            }
        }
        if let Some(exp_shells) = c.get("min_shells").and_then(serde_json::Value::as_u64) {
            if rep.shell_count < exp_shells as usize {
                ok = false;
            }
        }
        if let Some(exp_occ) = c
            .get("expected_occurrences")
            .and_then(serde_json::Value::as_u64)
        {
            if rep.assembly_occurrence_count != exp_occ as usize {
                ok = false;
            }
        }
        if let Some(min_tris) = c.get("min_triangles").and_then(serde_json::Value::as_u64) {
            if m.triangle_count < min_tris as usize {
                ok = false;
            }
        }
        if c.get("roundtrip")
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false)
        {
            let rt = verify_step_roundtrip(
                &mesh,
                &StepExportOptions {
                    schema: StepSchema::Ap242,
                    product_name: name.to_string(),
                    ..StepExportOptions::default()
                },
                1e-3,
            )?;
            if !rt.conserved {
                ok = false;
            }
        }
        all_ok = all_ok && ok;
        parts.push(format!(
            "{name}(tris={},vol={:.1},ok={ok})",
            m.triangle_count, m.volume
        ));
    }

    Ok((all_ok, parts.join(" | ")))
}

fn eval_security_pass4_guards_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let depth = fixture
        .get("paren_depth")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(80) as usize;

    // 1. Deeply nested STEP parens
    let mut deep_step = String::from("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1=FOO(");
    for _ in 0..depth {
        deep_step.push('(');
    }
    deep_step.push('1');
    for _ in 0..depth {
        deep_step.push(')');
    }
    deep_step.push_str(");\nENDSEC;\nEND-ISO-10303-21;\n");
    let step_depth_ok = match parse_and_validate_step(&deep_step) {
        Err(e) => e.to_string().contains("nesting depth"),
        Ok(_) => false,
    };

    // 2. Unterminated STEP comment & string
    let unterm_comment = parse_and_validate_step("ISO-10303-21;\nHEADER;\n/* oops").is_err();
    let unterm_string = parse_and_validate_step("ISO-10303-21;\nHEADER;\n'oops").is_err();

    // 3. Deeply nested expression
    let mut deep_expr = String::new();
    for _ in 0..depth {
        deep_expr.push('(');
    }
    deep_expr.push('1');
    for _ in 0..depth {
        deep_expr.push(')');
    }
    let expr_depth_ok = match eval_expression(&deep_expr, &BTreeMap::new()) {
        Err(e) => e.to_string().contains("nesting depth"),
        Ok(_) => false,
    };

    // 4. Malformed GLB & DXF
    let bad_glb = read_glb(b"NOT_GLTF_HEADER_1234567890").is_err();
    let bad_dxf = import_dxf_2d(
        "0\nSECTION\n2\nHEADER\n0\nENDSEC\n0\nEOF\n",
        &DxfImportOptions::default(),
    )
    .is_err();

    let ok =
        step_depth_ok && unterm_comment && unterm_string && expr_depth_ok && bad_glb && bad_dxf;
    let detail = format!(
        "step_depth={step_depth_ok} comment={unterm_comment} str={unterm_string} expr_depth={expr_depth_ok} glb={bad_glb} dxf={bad_dxf}"
    );
    Ok((ok, detail))
}

fn eval_bench_50_mechanical_assembly_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let stations = fixture
        .get("stations")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(10) as usize;

    // Build a 50+ feature Spreadsheet/VarSet-driven mechanical assembly:
    // Each station (0..stations) has 5 features:
    //   1) Base plate (Box driven by Spreadsheet `base_w`, `base_d`, `plate_h`)
    //   2) Blind Pocket cavity
    //   3) Mounting Hole (diameter driven by VarSet `bolt_dia`)
    //   4) Reinforcing Rib gusset
    //   5) Translated station placement
    // Plus 1 tail station driven by dedicated `tail_depth` cell + final Compound = 5*stations + 3 nodes!
    let build_doc = || -> Result<Document, Box<dyn std::error::Error>> {
        let mut sheet = Spreadsheet::new("MechParams");
        sheet
            .set_cell("B1", "30 mm", Some("base_w"))
            .set_cell("B2", "2 cm", Some("base_d"))
            .set_cell("B3", "10 mm", Some("plate_h"))
            .set_cell("B4", "4 mm", Some("pocket_depth"))
            .set_cell("B5", "10 mm", Some("tail_h"));

        let mut vs = VarSet::new("Hardware");
        vs.set("bolt_dia", "5 mm").set("rib_t", "3 mm");

        let mut doc = Document::new("mechanical_50_feature_assembly");
        doc.add_spreadsheet(sheet)?;
        doc.add_varset(vs)?;

        let mut leaves = Vec::with_capacity(stations + 1);
        for s in 0..stations {
            let ox = (s % 5) as f64 * 45.0;
            let oy = (s / 5) as f64 * 35.0;
            let n_box = format!("s{s:02}_0_plate");
            let n_pkt = format!("s{s:02}_1_pocket");
            let n_hol = format!("s{s:02}_2_hole");
            let n_rib = format!("s{s:02}_3_rib");
            let n_mov = format!("s{s:02}_4_place");

            doc.add_feature(
                n_box.clone(),
                FeatureOp::Box {
                    sx: "MechParams.base_w".into(),
                    sy: "MechParams.base_d".into(),
                    sz: "MechParams.plate_h".into(),
                    center: false,
                },
            )?;
            doc.add_feature(
                n_pkt.clone(),
                FeatureOp::Pocket {
                    input: n_box,
                    sketch: None,
                    profile: Some(vec![
                        [5.0.into(), 5.0.into()],
                        [15.0.into(), 5.0.into()],
                        [15.0.into(), 15.0.into()],
                        [5.0.into(), 15.0.into()],
                    ]),
                    depth: Some("pocket_depth".into()),
                    z_top: None,
                    draft_angle_deg: 0.0.into(),
                },
            )?;
            doc.add_feature(
                n_hol.clone(),
                FeatureOp::Hole {
                    input: n_pkt,
                    origin: [23.0.into(), 10.0.into(), "plate_h".into()],
                    direction: [0.0.into(), 0.0.into(), (-1.0).into()],
                    radius: 0.0.into(),
                    diameter: Some("Hardware.bolt_dia".into()),
                    depth: None,
                    head: HoleHead::Simple,
                    segments: 16,
                },
            )?;
            doc.add_feature(
                n_rib.clone(),
                FeatureOp::Rib {
                    input: n_hol,
                    sketch: None,
                    profile: Some(vec![
                        [0.0.into(), 9.0.into()],
                        [4.0.into(), 9.0.into()],
                        [0.0.into(), 14.0.into()],
                    ]),
                    thickness: "Hardware.rib_t".into(),
                    origin: [0.0.into(), 10.0.into(), 0.0.into()],
                    u_axis: [1.0.into(), 0.0.into(), 0.0.into()],
                    v_axis: [0.0.into(), 0.0.into(), 1.0.into()],
                },
            )?;
            doc.add_feature(
                n_mov.clone(),
                FeatureOp::Translate {
                    input: n_rib,
                    dx: ox.into(),
                    dy: oy.into(),
                    dz: 0.0.into(),
                },
            )?;
            leaves.push(n_mov);
        }

        // Tail tapered boss driven exclusively by cell B5 (`tail_h`)
        doc.add_feature(
            "tail_boss",
            FeatureOp::Pad {
                sketch: None,
                profile: Some(vec![
                    [0.0.into(), 0.0.into()],
                    [20.0.into(), 0.0.into()],
                    [20.0.into(), 20.0.into()],
                    [0.0.into(), 20.0.into()],
                ]),
                height: "MechParams.tail_h".into(),
                symmetric: false,
                draft_angle_deg: 3.0.into(),
            },
        )?;
        doc.add_feature(
            "tail_placed",
            FeatureOp::Translate {
                input: "tail_boss".into(),
                dx: 0.0.into(),
                dy: (-40.0).into(),
                dz: 0.0.into(),
            },
        )?;
        leaves.push("tail_placed".to_string());
        doc.add_feature("assembly_out", FeatureOp::Compound { inputs: leaves })?;
        doc.set_output("assembly_out");
        Ok(doc)
    };

    let mut doc_seq = build_doc()?;
    let t_seq = Instant::now();
    let rep_seq = doc_seq.recompute()?;
    let full_seq_us = t_seq.elapsed().as_micros();
    let m_seq = analyze_mesh(doc_seq.output_mesh()?);

    let mut doc_par = build_doc()?;
    let t_par = Instant::now();
    let rep_par = doc_par.recompute_parallel()?;
    let full_par_us = t_par.elapsed().as_micros();
    let m_par = analyze_mesh(doc_par.output_mesh()?);

    // Mutate only cell B5 (`tail_h` = 20 mm) -> ONLY 3 nodes (`tail_boss`, `tail_placed`, `assembly_out`)
    // should recompute while all 5*stations (=50) nodes are skipped!
    doc_par.set_spreadsheet_cell("MechParams", "B5", "20 mm")?;
    let t_inc = Instant::now();
    let rep_inc = doc_par.recompute_parallel()?;
    let inc_us = t_inc.elapsed().as_micros();
    let m_inc = analyze_mesh(doc_par.output_mesh()?);

    let total_nodes = stations * 5 + 3;
    let inc_speedup = if inc_us > 0 {
        (full_seq_us as f64) / (inc_us as f64)
    } else {
        1.0
    };

    let ok = rep_seq.evaluated_nodes.len() == total_nodes
        && rep_par.evaluated_nodes.len() == total_nodes
        && rep_inc.evaluated_nodes.len() == 3
        && rep_inc.skipped_nodes.len() == stations * 5
        && m_seq.watertight
        && m_par.watertight
        && m_inc.watertight
        && m_seq.triangle_count == m_par.triangle_count
        && (m_seq.volume - m_par.volume).abs() < 1e-6
        && m_inc.volume > m_par.volume + 2500.0;

    let detail = format!(
        "nodes={} seq={}us par={}us inc={}us(eval={},skip={},speedup={:.1}x) vol1={:.1} vol2={:.1}",
        total_nodes,
        full_seq_us,
        full_par_us,
        inc_us,
        rep_inc.evaluated_nodes.len(),
        rep_inc.skipped_nodes.len(),
        inc_speedup,
        m_par.volume,
        m_inc.volume
    );
    Ok((ok, detail))
}

fn eval_hlr_drawing_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(spec)?;
    doc.recompute()?;
    let mesh = doc.output_mesh()?;

    let title = fixture
        .get("title")
        .and_then(serde_json::Value::as_str)
        .unwrap_or(&doc.name)
        .to_string();

    let opts = DrawingOptions {
        title: title.clone(),
        views: vec![
            ProjectionView::Top,
            ProjectionView::Front,
            ProjectionView::Right,
            ProjectionView::Isometric,
        ],
        include_hidden_lines: true,
        crease_angle_deg: 20.0,
        include_dimensions: true,
    };

    let projections = project_mesh_views(mesh, &opts)?;
    let svg = export_drawing_svg(mesh, &opts)?;
    let svg_rep = validate_svg_drawing(&svg)?;

    let mut ok = svg_rep.valid && svg_rep.views_found.len() == 4;
    let total_vis: usize = projections.iter().map(|p| p.visible_count).sum();
    let total_hid: usize = projections.iter().map(|p| p.hidden_count).sum();

    let min_vis = fixture
        .get("min_visible_total")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(12) as usize;
    let min_hid = fixture
        .get("min_hidden_total")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(1) as usize;
    ok &= total_vis >= min_vis && total_hid >= min_hid;
    ok &= svg_rep.visible_lines == total_vis && svg_rep.hidden_lines == total_hid;
    ok &= svg_rep.dimension_lines >= 8;

    if fixture
        .get("require_iso_a4")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false)
    {
        ok &= svg_rep.has_iso_a4_title_block;
    }

    if let Some(arr) = fixture
        .get("expect_hidden_views")
        .and_then(serde_json::Value::as_array)
    {
        for v in arr {
            if let Some(vs) = v.as_str() {
                let target = match vs {
                    "top" => ProjectionView::Top,
                    "front" => ProjectionView::Front,
                    "right" => ProjectionView::Right,
                    _ => ProjectionView::Isometric,
                };
                let found = projections
                    .iter()
                    .find(|p| p.view == target)
                    .map(|p| p.hidden_count > 0)
                    .unwrap_or(false);
                ok &= found;
            }
        }
    }

    let mut dxf_note = String::new();
    if fixture
        .get("check_dxf")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false)
    {
        let dxf = export_drawing_dxf(mesh, &opts)?;
        let dxf_rep = validate_dxf_r12(&dxf)?;
        ok &= dxf_rep.valid
            && dxf_rep.visible_line_count == total_vis
            && dxf_rep.hidden_line_count == total_hid
            && dxf_rep.dimension_line_count >= 8
            && dxf_rep.has_iso_a4_title_block;
        dxf_note = format!(
            " dxf(vis={},hid={},dim={},a4={})",
            dxf_rep.visible_line_count,
            dxf_rep.hidden_line_count,
            dxf_rep.dimension_line_count,
            dxf_rep.has_iso_a4_title_block
        );
    }

    if fixture
        .get("check_hidden_toggle")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false)
    {
        let opts_no_hid = DrawingOptions {
            include_hidden_lines: false,
            ..opts.clone()
        };
        let svg_no_hid = export_drawing_svg(mesh, &opts_no_hid)?;
        let rep_no_hid = validate_svg_drawing(&svg_no_hid)?;
        ok &= rep_no_hid.valid
            && rep_no_hid.hidden_lines == 0
            && rep_no_hid.visible_lines == total_vis;
    }

    if fixture
        .get("check_determinism")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false)
    {
        let svg2 = export_drawing_svg(mesh, &opts)?;
        ok &= svg == svg2;
    }

    let view_breakdown: Vec<String> = projections
        .iter()
        .map(|p| format!("{:?}:{}/{}", p.view, p.visible_count, p.hidden_count))
        .collect();
    let detail = format!(
        "vis={} hid={} a4={} [{}]{}",
        total_vis,
        total_hid,
        svg_rep.has_iso_a4_title_block,
        view_breakdown.join(","),
        dxf_note
    );
    Ok((ok, detail))
}

fn eval_sheetmetal_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let part: SheetMetalPart = serde_json::from_value(fixture["part"].clone())?;
    let res = build_sheet_metal(&part)?;
    let fp = &res.flat_pattern;
    let dxf = export_flat_pattern_dxf(fp)?;
    let svg = export_flat_pattern_svg(fp)?;
    let dxf_rep = validate_dxf_r12(&dxf)?;

    let vol_rel_pct = ((res.folded_volume - res.analytical_folded_volume).abs()
        / res.analytical_folded_volume.max(1e-12))
        * 100.0;
    let vol_tol_pct = fixture
        .get("volume_tol_pct")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.5);

    let mut ok = res.folded_watertight
        && res.folded_euler == 2
        && vol_rel_pct <= vol_tol_pct
        && dxf_rep.valid
        && dxf.contains("OUTER_CONTOUR")
        && dxf.contains("DASHED")
        && svg.contains("<polygon class=\"cut\"")
        && svg.contains("stroke-dasharray:");

    if let Some(exp_bends) = fixture
        .get("expected_bend_count")
        .and_then(serde_json::Value::as_u64)
    {
        ok &= fp.bend_lines.len() == exp_bends as usize;
    }
    if let Some(exp_ba) = fixture
        .get("expected_total_ba")
        .and_then(serde_json::Value::as_f64)
    {
        ok &= (fp.total_bend_allowance - exp_ba).abs() < 1e-6;
    }
    if let Some(exp_fw) = fixture
        .get("expected_flat_width")
        .and_then(serde_json::Value::as_f64)
    {
        ok &= (fp.flat_width - exp_fw).abs() < 1e-6;
    }
    if let Some(exp_fl) = fixture
        .get("expected_flat_length")
        .and_then(serde_json::Value::as_f64)
    {
        ok &= (fp.flat_length - exp_fl).abs() < 1e-6;
    }
    if let Some(exp_fa) = fixture
        .get("expected_flat_area")
        .and_then(serde_json::Value::as_f64)
    {
        ok &= (fp.flat_area - exp_fa).abs() < 1e-4;
    }
    if fixture
        .get("expect_both_directions")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false)
    {
        let has_up = fp
            .bend_lines
            .iter()
            .any(|b| b.direction == BendDirection::Up);
        let has_down = fp
            .bend_lines
            .iter()
            .any(|b| b.direction == BendDirection::Down);
        ok &= has_up && has_down && dxf.contains("BEND_UP") && dxf.contains("BEND_DOWN");
    }
    if fixture
        .get("check_k05_volume_identity")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false)
    {
        // At K = 0.50, neutral radius = R + t/2, so flat_area * t == exact analytical 3D volume!
        let flat_vol = fp.flat_area * fp.thickness;
        ok &= (flat_vol - res.analytical_folded_volume).abs() < 1e-4;
    }

    let detail = format!(
        "bends={} BA={:.3} blank={:.2}x{:.2} area={:.1} vol={:.2}(an={:.2},err={:.3}%) wt={} euler={}",
        fp.bend_lines.len(),
        fp.total_bend_allowance,
        fp.flat_width,
        fp.flat_length,
        fp.flat_area,
        res.folded_volume,
        res.analytical_folded_volume,
        vol_rel_pct,
        res.folded_watertight,
        res.folded_euler
    );
    Ok((ok, detail))
}

fn eval_slicer_gcode_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(spec)?;
    doc.recompute()?;
    let mesh = doc.output_mesh()?;

    let layer_height = fixture
        .get("layer_height")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.2);
    let opts = SliceOptions {
        layer_height,
        ..SliceOptions::default()
    };
    let res = slice_mesh(mesh, &opts)?;
    let e = &res.estimate;

    let vol_tol_pct = fixture
        .get("volume_rel_tol_pct")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.5);
    let mut ok = !res.layers.is_empty()
        && e.volume_convergence_rel_err * 100.0 <= vol_tol_pct
        && e.total_contour_length_mm > 0.0
        && e.estimated_print_time_s > 0.0
        && res.gcode_preview.contains("G21")
        && res.gcode_preview.contains("G1 F")
        && res.gcode_preview.contains(";LAYER:0");

    if let Some(exp_l) = fixture
        .get("expected_layers")
        .and_then(serde_json::Value::as_u64)
    {
        ok &= res.layers.len() == exp_l as usize;
    }
    if let Some(exp_v) = fixture
        .get("expected_riemann_volume")
        .and_then(serde_json::Value::as_f64)
    {
        let rel = ((e.riemann_volume_mm3 - exp_v).abs() / exp_v.max(1e-12)) * 100.0;
        ok &= rel <= vol_tol_pct;
    }
    if let Some(exp_a) = fixture
        .get("expected_layer_area")
        .and_then(serde_json::Value::as_f64)
    {
        let tol_pct = fixture
            .get("area_rel_tol_pct")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(0.1);
        for l in &res.layers {
            let rel = ((l.area - exp_a).abs() / exp_a.max(1e-12)) * 100.0;
            ok &= rel <= tol_pct;
        }
    }
    if let Some(exp_p) = fixture
        .get("expected_layer_perimeter")
        .and_then(serde_json::Value::as_f64)
    {
        for l in &res.layers {
            ok &= (l.contour_length - exp_p).abs() < 1e-3;
        }
    }
    if let Some(exp_outer) = fixture
        .get("expected_outer_loops_per_layer")
        .and_then(serde_json::Value::as_u64)
    {
        ok &= res
            .layers
            .iter()
            .all(|l| l.outer_loop_count == exp_outer as usize);
    }
    if let Some(exp_hole) = fixture
        .get("expected_hole_loops_per_layer")
        .and_then(serde_json::Value::as_u64)
    {
        ok &= res
            .layers
            .iter()
            .all(|l| l.hole_loop_count == exp_hole as usize);
    }
    if fixture
        .get("expect_monotonic_decreasing_area")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false)
    {
        for w in res.layers.windows(2) {
            ok &= w[0].area >= w[1].area - 1e-6;
        }
    }
    if let Some(zs) = fixture
        .get("check_coplanar_z_slices")
        .and_then(serde_json::Value::as_array)
    {
        for zv in zs {
            if let Some(z) = zv.as_f64() {
                let layer = slice_mesh_at_z(mesh, z)?;
                ok &= layer.area.is_finite() && layer.contour_length.is_finite();
            }
        }
    }
    if fixture
        .get("check_gcode_determinism")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false)
    {
        let g1 = generate_gcode(&res.layers, &res.estimate, &opts, None);
        let g2 = generate_gcode(&res.layers, &res.estimate, &opts, None);
        ok &= g1 == g2 && g1.contains(";LAYER:9");
    }

    let detail = format!(
        "layers={} riemann_vol={:.2} mesh_vol={:.2} err={:.3}% perim={:.1}mm fil={:.1}mm time={:.1}s",
        e.layer_count,
        e.riemann_volume_mm3,
        e.mesh_volume_mm3,
        e.volume_convergence_rel_err * 100.0,
        e.total_contour_length_mm,
        e.filament_length_mm,
        e.estimated_print_time_s
    );
    Ok((ok, detail))
}

fn eval_structural_section_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(spec)?;
    doc.recompute()?;
    let mesh = doc.output_mesh()?;

    let plane: SectionPlane = serde_json::from_value(fixture["plane"].clone())?;
    let props = analyze_mesh_section(mesh, &plane)?;
    let svg = export_section_svg(&props, &doc.name)?;

    let rel_tol_pct = fixture
        .get("rel_tol_pct")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.5);
    let check_rel = |actual: f64, expected: f64| -> bool {
        if expected.abs() < 1e-6 {
            actual.abs() < 1e-2
        } else {
            ((actual - expected).abs() / expected.abs()) * 100.0 <= rel_tol_pct
        }
    };

    let mut ok = props.area > 0.0
        && (props.polar_j - (props.ix + props.iy)).abs() < 1e-6
        && svg.contains("<path class=\"section\"");

    if let Some(ea) = fixture
        .get("expected_area")
        .and_then(serde_json::Value::as_f64)
    {
        ok &= check_rel(props.area, ea);
    }
    if let Some(ec) = fixture
        .get("expected_centroid")
        .and_then(serde_json::Value::as_array)
    {
        if let (Some(cx), Some(cy)) = (
            ec.first().and_then(serde_json::Value::as_f64),
            ec.get(1).and_then(serde_json::Value::as_f64),
        ) {
            ok &= (props.centroid[0] - cx).abs() < 1e-2 && (props.centroid[1] - cy).abs() < 1e-2;
        }
    }
    if let Some(v) = fixture
        .get("expected_ix")
        .and_then(serde_json::Value::as_f64)
    {
        ok &= check_rel(props.ix, v);
    }
    if let Some(v) = fixture
        .get("expected_iy")
        .and_then(serde_json::Value::as_f64)
    {
        ok &= check_rel(props.iy, v);
    }
    if let Some(v) = fixture
        .get("expected_ixy")
        .and_then(serde_json::Value::as_f64)
    {
        ok &= check_rel(props.ixy, v);
    }
    if let Some(v) = fixture
        .get("expected_polar_j")
        .and_then(serde_json::Value::as_f64)
    {
        ok &= check_rel(props.polar_j, v);
    }
    if let Some(v) = fixture
        .get("expected_sx")
        .and_then(serde_json::Value::as_f64)
    {
        ok &= check_rel(props.section_modulus_x, v);
    }
    if let Some(v) = fixture
        .get("expected_sy")
        .and_then(serde_json::Value::as_f64)
    {
        ok &= check_rel(props.section_modulus_y, v);
    }
    if let Some(n) = fixture
        .get("expected_outer_loops")
        .and_then(serde_json::Value::as_u64)
    {
        ok &= props.outer_loop_count == n as usize;
    }
    if let Some(n) = fixture
        .get("expected_hole_loops")
        .and_then(serde_json::Value::as_u64)
    {
        ok &= props.hole_loop_count == n as usize;
    }

    if fixture
        .get("check_mohr_invariants")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false)
    {
        let trace_err = ((props.i_max + props.i_min) - (props.ix + props.iy)).abs();
        let det_orig = props.ix * props.iy - props.ixy * props.ixy;
        let det_prin = props.i_max * props.i_min;
        let det_rel = (det_orig - det_prin).abs() / det_orig.abs().max(1.0);
        ok &= trace_err < 1e-4 && det_rel < 1e-6 && props.ixy.abs() > 100.0;
    }

    let mut oblique_note = String::new();
    if fixture
        .get("check_oblique_45_box")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(false)
    {
        let bar = make_box(20.0, 20.0, 100.0, false);
        let plane45 = SectionPlane::Custom {
            origin: [10.0, 10.0, 50.0],
            normal: [0.0, 1.0, 1.0],
            u_axis: None,
        };
        let p45 = analyze_mesh_section(&bar, &plane45)?;
        let expected_area = 400.0 * 2.0_f64.sqrt();
        let rel = ((p45.area - expected_area).abs() / expected_area) * 100.0;
        ok &= rel < 0.05;
        oblique_note = format!(" oblique45_A={:.2}(exp={:.2})", p45.area, expected_area);
    }

    let detail = format!(
        "A={:.2} c=[{:.2},{:.2}] Ix={:.1} Iy={:.1} Ixy={:.1} J={:.1} Sx={:.1}{}",
        props.area,
        props.centroid[0],
        props.centroid[1],
        props.ix,
        props.iy,
        props.ixy,
        props.polar_j,
        props.section_modulus_x,
        oblique_note
    );
    Ok((ok, detail))
}

fn eval_security_pass5_edges_fixture() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let empty = TriangleMesh::empty();
    let flat_zero = TriangleMesh {
        vertices: vec![
            Vec3(0.0, 0.0, 5.0),
            Vec3(10.0, 0.0, 5.0),
            Vec3(0.0, 10.0, 5.0),
        ],
        triangles: vec![[0, 1, 2]],
    };
    let box_mesh = make_box(10.0, 10.0, 10.0, false);

    let e1 = slice_mesh(&empty, &SliceOptions::default()).is_err();
    let e2 = slice_mesh(&flat_zero, &SliceOptions::default()).is_err();
    let e3 = slice_mesh(
        &box_mesh,
        &SliceOptions {
            layer_height: 0.0,
            ..SliceOptions::default()
        },
    )
    .is_err();
    let e4 = slice_mesh(
        &box_mesh,
        &SliceOptions {
            layer_height: -1.0,
            ..SliceOptions::default()
        },
    )
    .is_err();
    let e5 = analyze_mesh_section(&empty, &SectionPlane::Xy { z: 5.0 }).is_err();
    let e6 = analyze_mesh_section(&box_mesh, &SectionPlane::Xy { z: 50.0 }).is_err();
    let e7 = bend_allowance(0.0, 2.0, 1.0, 0.4).is_err();
    let e8 = bend_allowance(180.0, 2.0, 1.0, 0.4).is_err();
    let e9 = bend_allowance(90.0, 2.0, 1.0, 1.5).is_err();
    let e10 = build_sheet_metal(&SheetMetalPart {
        name: "bad_zero_thick".into(),
        base: BaseWall {
            width: 20.0,
            length: 20.0,
            thickness: 0.0,
            default_bend_radius: Some(2.0),
            default_k_factor: 0.4,
        },
        flanges: vec![],
    })
    .is_err();
    let e11 = build_sheet_metal(&SheetMetalPart {
        name: "cyclic_flanges".into(),
        base: BaseWall {
            width: 20.0,
            length: 20.0,
            thickness: 2.0,
            default_bend_radius: Some(2.0),
            default_k_factor: 0.4,
        },
        flanges: vec![
            FlangeSpec {
                id: "a".into(),
                parent: Some("b".into()),
                edge: WallEdge::Tip,
                length: 10.0,
                bend_angle_deg: 90.0,
                bend_radius: None,
                k_factor: None,
                relief_margin: 0.0,
                bend_segments: 8,
            },
            FlangeSpec {
                id: "b".into(),
                parent: Some("a".into()),
                edge: WallEdge::Tip,
                length: 10.0,
                bend_angle_deg: 90.0,
                bend_radius: None,
                k_factor: None,
                relief_margin: 0.0,
                bend_segments: 8,
            },
        ],
    })
    .is_err();

    let ok = e1 && e2 && e3 && e4 && e5 && e6 && e7 && e8 && e9 && e10 && e11;
    let detail = format!(
        "empty_slice={e1} zero_h={e2} bad_lh={e3}/{e4} miss_sec={e5}/{e6} bad_sm={e7}/{e8}/{e9}/{e10} cyc_flange={e11}"
    );
    Ok((ok, detail))
}

fn eval_e2e_manufacturing_pipeline_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let part: SheetMetalPart = serde_json::from_value(fixture["part"].clone())?;
    let layer_height = fixture
        .get("layer_height")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.5);

    // 1. Sheet metal 3D fold + 2D flat pattern
    let sm = build_sheet_metal(&part)?;
    let fp_dxf = export_flat_pattern_dxf(&sm.flat_pattern)?;
    let fp_svg = export_flat_pattern_svg(&sm.flat_pattern)?;
    let fp_dxf_rep = validate_dxf_r12(&fp_dxf)?;

    // 2. HLR 4-view technical drawing of folded 3D solid
    let draw_opts = DrawingOptions {
        title: part.name.clone(),
        ..DrawingOptions::default()
    };
    let draw_svg = export_drawing_svg(&sm.folded_mesh, &draw_opts)?;
    let draw_dxf = export_drawing_dxf(&sm.folded_mesh, &draw_opts)?;
    let svg_rep = validate_svg_drawing(&draw_svg)?;
    let dxf_rep = validate_dxf_r12(&draw_dxf)?;

    // 3. 3D print slicing + G-code estimation
    let slice_opts = SliceOptions {
        layer_height,
        ..SliceOptions::default()
    };
    let slice = slice_mesh(&sm.folded_mesh, &slice_opts)?;

    // 4. Cross-section structural analysis through mid-span Y = length/2 (XZ plane!)
    let sec = analyze_mesh_section(
        &sm.folded_mesh,
        &SectionPlane::Xz {
            y: 0.5 * part.base.length,
        },
    )?;

    let ok = sm.folded_watertight
        && sm.folded_euler == 2
        && fp_dxf_rep.valid
        && fp_svg.contains("bend-up")
        && svg_rep.valid
        && svg_rep.has_iso_a4_title_block
        && dxf_rep.valid
        && dxf_rep.has_iso_a4_title_block
        && slice.estimate.volume_convergence_rel_err < 0.02
        && sec.area > 100.0
        && sec.ix > 0.0
        && sec.iy > 0.0;

    let detail = format!(
        "sm_vol={:.1} flat={:.1}x{:.1} hlr_vis/hid={}/{} slices={} err={:.2}% sec_A={:.1} Ix={:.1}",
        sm.folded_volume,
        sm.flat_pattern.flat_width,
        sm.flat_pattern.flat_length,
        svg_rep.visible_lines,
        svg_rep.hidden_lines,
        slice.estimate.layer_count,
        slice.estimate.volume_convergence_rel_err * 100.0,
        sec.area,
        sec.ix
    );
    Ok((ok, detail))
}

fn eval_bench_manufacturing_pipeline_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let layer_height = fixture
        .get("layer_height")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.2);

    let part = SheetMetalPart {
        name: "bench_u_chassis".to_string(),
        base: BaseWall {
            width: 60.0,
            length: 40.0,
            thickness: 2.0,
            default_bend_radius: Some(3.0),
            default_k_factor: 0.40,
        },
        flanges: vec![
            FlangeSpec {
                id: "left".into(),
                parent: None,
                edge: WallEdge::NegX,
                length: 15.0,
                bend_angle_deg: 90.0,
                bend_radius: None,
                k_factor: None,
                relief_margin: 0.0,
                bend_segments: 16,
            },
            FlangeSpec {
                id: "right".into(),
                parent: None,
                edge: WallEdge::PosX,
                length: 15.0,
                bend_angle_deg: 90.0,
                bend_radius: None,
                k_factor: None,
                relief_margin: 0.0,
                bend_segments: 16,
            },
        ],
    };

    let t0 = Instant::now();
    let sm = build_sheet_metal(&part)?;
    let _fp_dxf = export_flat_pattern_dxf(&sm.flat_pattern)?;
    let sm_us = t0.elapsed().as_micros();

    let t1 = Instant::now();
    let draw_opts = DrawingOptions {
        title: part.name.clone(),
        ..DrawingOptions::default()
    };
    let svg = export_drawing_svg(&sm.folded_mesh, &draw_opts)?;
    let dxf = export_drawing_dxf(&sm.folded_mesh, &draw_opts)?;
    let hlr_us = t1.elapsed().as_micros();

    let t2 = Instant::now();
    let slice_opts = SliceOptions {
        layer_height,
        ..SliceOptions::default()
    };
    let slice = slice_mesh(&sm.folded_mesh, &slice_opts)?;
    let gcode = generate_gcode(&slice.layers, &slice.estimate, &slice_opts, None);
    let slice_us = t2.elapsed().as_micros();

    let t3 = Instant::now();
    let sec = analyze_mesh_section(&sm.folded_mesh, &SectionPlane::Xz { y: 20.0 })?;
    let sec_us = t3.elapsed().as_micros();

    let ok = sm.folded_watertight
        && validate_svg_drawing(&svg)?.valid
        && validate_dxf_r12(&dxf)?.valid
        && slice.layers.len() >= 50
        && gcode.len() > 1000
        && sec.area > 100.0;

    let detail = format!(
        "sm={}us hlr={}us slice({}L+gcode)={}us sec={}us gcode={}B",
        sm_us,
        hlr_us,
        slice.layers.len(),
        slice_us,
        sec_us,
        gcode.len()
    );
    Ok((ok, detail))
}

fn eval_cam_cnc_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: CamJobSpec = serde_json::from_value(fixture["job"].clone())?;
    let res1 = generate_cam_toolpaths(&spec)?;
    let res2 = generate_cam_toolpaths(&spec)?;
    let svg = export_cam_svg(&spec, &res1)?;

    let deterministic = res1.gcode == res2.gcode && res1.segments == res2.segments;
    let mut ok = deterministic
        && res1.zero_gouge_verified
        && res1.max_gouge_mm <= 1e-3
        && res1.estimated_time_s > 0.0
        && res1.gcode.contains("G90 G21 G17 G54")
        && res1.gcode.contains("M3 S")
        && res1.gcode.contains("M5")
        && svg.contains("<svg")
        && svg.contains("</svg>");

    if let Some(exp_cut) = fixture
        .get("expected_cutting_distance_mm")
        .and_then(serde_json::Value::as_f64)
    {
        let tol = fixture
            .get("rel_tol_pct")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(0.5);
        let err = ((res1.total_cutting_distance_mm - exp_cut).abs() / exp_cut.max(1e-9)) * 100.0;
        ok = ok && err <= tol;
    }
    if let Some(min_passes) = fixture
        .get("min_total_passes")
        .and_then(serde_json::Value::as_u64)
    {
        ok = ok && res1.total_pass_count >= min_passes as usize;
    }
    if let Some(exp_tabs) = fixture
        .get("expected_tabs")
        .and_then(serde_json::Value::as_u64)
    {
        ok = ok && res1.total_tab_count == exp_tabs as usize;
    }
    if let Some(exp_holes) = fixture
        .get("expected_drill_holes")
        .and_then(serde_json::Value::as_u64)
    {
        ok = ok && res1.total_drill_holes == exp_holes as usize;
    }
    if let Some(tokens) = fixture
        .get("required_gcode_tokens")
        .and_then(serde_json::Value::as_array)
    {
        for tok in tokens {
            if let Some(s) = tok.as_str() {
                ok = ok && res1.gcode.contains(s);
            }
        }
    }
    if let Some(min_rings) = fixture
        .get("min_pocket_rings")
        .and_then(serde_json::Value::as_u64)
    {
        let max_rings = res1
            .operations
            .iter()
            .filter(|o| o.op_type == "pocket")
            .map(|o| o.xy_passes_per_z)
            .max()
            .unwrap_or(0);
        ok = ok && max_rings >= min_rings as usize;
    }

    let detail = format!(
        "ops={} passes={} tabs={} drills={} cut={:.2}mm rapid={:.2}mm est={:.1}s gouge={:.5}mm det={deterministic}",
        res1.operations.len(),
        res1.total_pass_count,
        res1.total_tab_count,
        res1.total_drill_holes,
        res1.total_cutting_distance_mm,
        res1.total_rapid_distance_mm,
        res1.estimated_time_s,
        res1.max_gouge_mm
    );
    Ok((ok, detail))
}

fn eval_cam_mesh_auto_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let doc_spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(doc_spec)?;
    doc.recompute()?;
    let mesh = doc.output_mesh()?;
    let tool: CamToolParams = serde_json::from_value(fixture["tool"].clone())?;
    let tabs: Option<HoldingTabs> = fixture
        .get("tabs")
        .and_then(|v| serde_json::from_value(v.clone()).ok());
    let job = cam_job_from_mesh(mesh, "auto_plate", tool, None, None, tabs)?;
    let res = generate_cam_toolpaths(&job)?;
    let svg = export_cam_svg(&job, &res)?;

    let min_ops = fixture
        .get("min_ops")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(2) as usize;
    let exp_holes = fixture
        .get("expected_drill_holes")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(0) as usize;

    let ok = res.zero_gouge_verified
        && res.operations.len() >= min_ops
        && res.total_drill_holes >= exp_holes
        && res.total_cutting_distance_mm > 50.0
        && svg.contains("<svg")
        && res.gcode.contains("G90 G21 G17 G54");

    let detail = format!(
        "auto_ops={} drills={} tabs={} cut={:.1}mm est={:.1}s gouge={:.5}mm",
        res.operations.len(),
        res.total_drill_holes,
        res.total_tab_count,
        res.total_cutting_distance_mm,
        res.estimated_time_s,
        res.max_gouge_mm
    );
    Ok((ok, detail))
}

fn eval_beam_stress_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let doc_spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(doc_spec)?;
    doc.recompute()?;
    let mesh = doc.output_mesh()?;

    let plane: SectionPlane = serde_json::from_value(fixture["plane"].clone())?;
    let mat_name = fixture["material"].as_str().unwrap_or("Al_6061_T6");
    let mat = material_by_name(mat_name)?;
    let load_spec: BeamLoadSpec = serde_json::from_value(fixture["load_spec"].clone())?;
    let rep = analyze_mesh_beam_stress(mesh, &plane, &mat, &load_spec)?;

    let rel_tol = fixture
        .get("rel_tol_pct")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.5);
    let rel_err = |got: f64, exp: f64| -> f64 {
        if exp.abs() < 1e-12 {
            got.abs() * 100.0
        } else {
            ((got - exp).abs() / exp.abs()) * 100.0
        }
    };

    let mut ok = true;
    let mut max_err = 0.0_f64;
    for (field, got) in [
        ("expected_m_max", rep.max_bending_moment_n_mm),
        ("expected_sigma_bending", rep.max_bending_stress_mpa),
        ("expected_sigma_axial", rep.axial_stress_mpa),
        ("expected_sigma_max", rep.max_combined_stress_mpa),
        ("expected_delta_max", rep.max_deflection_mm),
        ("expected_sf_yield", rep.safety_factor_yield),
    ] {
        if let Some(exp) = fixture.get(field).and_then(serde_json::Value::as_f64) {
            let e = rel_err(got, exp);
            max_err = max_err.max(e);
            ok = ok && e <= rel_tol;
        }
    }
    if let Some(exp_pass) = fixture
        .get("expected_passes_yield")
        .and_then(serde_json::Value::as_bool)
    {
        ok = ok && rep.passes_yield == exp_pass;
    }

    let detail = format!(
        "mat={} L={:.1} I={:.1} M={:.1} sigma={:.3}MPa delta={:.4}mm SF={:.3} max_err={:.4}%",
        rep.material.name,
        rep.span_length_mm,
        rep.effective_moment_of_inertia_mm4,
        rep.max_bending_moment_n_mm,
        rep.max_combined_stress_mpa,
        rep.max_deflection_mm,
        rep.safety_factor_yield,
        max_err
    );
    Ok((ok, detail))
}

fn eval_beam_stress_materials_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let doc_spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(doc_spec)?;
    doc.recompute()?;
    let mesh = doc.output_mesh()?;
    let plane: SectionPlane = serde_json::from_value(fixture["plane"].clone())?;
    let load_spec: BeamLoadSpec = serde_json::from_value(fixture["load_spec"].clone())?;

    let pla = analyze_mesh_beam_stress(mesh, &plane, &material_by_name("PLA")?, &load_spec)?;
    let petg = analyze_mesh_beam_stress(mesh, &plane, &material_by_name("PETG")?, &load_spec)?;
    let abs = analyze_mesh_beam_stress(mesh, &plane, &material_by_name("ABS")?, &load_spec)?;

    // Identical geometry + load => identical stress; deflection scales inversely with E;
    // safety factor scales directly with sigma_yield.
    let stress_same = (pla.max_bending_stress_mpa - petg.max_bending_stress_mpa).abs() < 1e-9
        && (pla.max_bending_stress_mpa - abs.max_bending_stress_mpa).abs() < 1e-9;
    let stiffness_order = pla.max_deflection_mm < abs.max_deflection_mm
        && abs.max_deflection_mm < petg.max_deflection_mm;
    let sf_order = pla.safety_factor_yield > petg.safety_factor_yield
        && petg.safety_factor_yield > abs.safety_factor_yield;
    let yield_split = pla.passes_yield && !abs.passes_yield;

    let ok = stress_same && stiffness_order && sf_order && yield_split;
    let detail = format!(
        "sigma={:.2}MPa | PLA(d={:.3} SF={:.2} pass={}) PETG(d={:.3} SF={:.2}) ABS(d={:.3} SF={:.2} pass={})",
        pla.max_bending_stress_mpa,
        pla.max_deflection_mm,
        pla.safety_factor_yield,
        pla.passes_yield,
        petg.max_deflection_mm,
        petg.safety_factor_yield,
        abs.max_deflection_mm,
        abs.safety_factor_yield,
        abs.passes_yield
    );
    Ok((ok, detail))
}

fn eval_assembly_bom_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: AssemblySpec = serde_json::from_value(fixture["assembly"].clone())?;
    let asm = Assembly::from_spec(spec)?;
    let tol = fixture
        .get("tol")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(1e-4);
    let (_, bom) = asm.compute_bom(tol)?;
    let csv = export_bom_csv(&bom);
    let md = export_bom_markdown(&bom);
    let json = export_bom_json(&bom)?;

    let rel_tol = fixture
        .get("rel_tol_pct")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.05);

    let mut ok = bom.mates_satisfied
        && csv.contains("item_no,part_name")
        && md.contains("# Bill of Materials")
        && json.contains("global_center_of_mass");

    if let Some(exp_unique) = fixture
        .get("expected_unique_parts")
        .and_then(serde_json::Value::as_u64)
    {
        ok = ok && bom.unique_part_count == exp_unique as usize;
    }
    if let Some(exp_inst) = fixture
        .get("expected_total_instances")
        .and_then(serde_json::Value::as_u64)
    {
        ok = ok && bom.total_part_instances == exp_inst as usize;
    }
    if let Some(exp_mass) = fixture
        .get("expected_total_mass_g")
        .and_then(serde_json::Value::as_f64)
    {
        let err = ((bom.total_mass_g - exp_mass).abs() / exp_mass.max(1e-9)) * 100.0;
        ok = ok && err <= rel_tol;
    }
    if let Some(exp_com) = fixture
        .get("expected_global_com")
        .and_then(serde_json::Value::as_array)
    {
        if exp_com.len() == 3 {
            let ex = exp_com[0].as_f64().unwrap_or(0.0);
            let ey = exp_com[1].as_f64().unwrap_or(0.0);
            let ez = exp_com[2].as_f64().unwrap_or(0.0);
            let d = ((bom.global_center_of_mass[0] - ex).powi(2)
                + (bom.global_center_of_mass[1] - ey).powi(2)
                + (bom.global_center_of_mass[2] - ez).powi(2))
            .sqrt();
            ok = ok && d <= 0.05;
        }
    }
    if let Some(exp_int) = fixture
        .get("expected_interference")
        .and_then(serde_json::Value::as_bool)
    {
        ok = ok && bom.has_interference == exp_int;
    }

    let detail = format!(
        "unique={} inst={} mass={:.3}g COM=({:.2},{:.2},{:.2}) int={} csv={}B md={}B",
        bom.unique_part_count,
        bom.total_part_instances,
        bom.total_mass_g,
        bom.global_center_of_mass[0],
        bom.global_center_of_mass[1],
        bom.global_center_of_mass[2],
        bom.has_interference,
        csv.len(),
        md.len()
    );
    Ok((ok, detail))
}

fn eval_assembly_explode_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: AssemblySpec = serde_json::from_value(fixture["assembly"].clone())?;
    let asm = Assembly::from_spec(spec)?;
    let factor = fixture
        .get("explode_factor")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.8);

    let (exploded, bom) = asm.explode(1e-4, factor)?;
    let glb = export_exploded_glb(&exploded)?;
    let (glb_mesh, glb_rep) = read_glb(&glb)?;
    let svg = export_exploded_svg(&exploded, &bom)?;

    let exp_metrics = analyze_mesh(&exploded.combined_mesh);
    let orig_diag = ((bom.assembly_bbox_max[0] - bom.assembly_bbox_min[0]).powi(2)
        + (bom.assembly_bbox_max[1] - bom.assembly_bbox_min[1]).powi(2)
        + (bom.assembly_bbox_max[2] - bom.assembly_bbox_min[2]).powi(2))
    .sqrt();
    let exp_diag = ((exp_metrics.bbox_max[0] - exp_metrics.bbox_min[0]).powi(2)
        + (exp_metrics.bbox_max[1] - exp_metrics.bbox_min[1]).powi(2)
        + (exp_metrics.bbox_max[2] - exp_metrics.bbox_min[2]).powi(2))
    .sqrt();

    let moved_parts = exploded
        .offsets
        .values()
        .filter(|o| (o[0] * o[0] + o[1] * o[1] + o[2] * o[2]).sqrt() > 1e-3)
        .count();

    let ok = glb_rep.valid
        && glb_mesh.triangles.len() == exploded.combined_mesh.triangles.len()
        && exp_diag > orig_diag * 1.15
        && moved_parts >= 2
        && svg.contains("<svg")
        && svg.contains("explosion-leaders")
        && svg.contains("callouts");

    let detail = format!(
        "parts={} moved={} diag={:.1}->{:.1}mm glb={}B(tris={}) svg={}B",
        exploded.exploded_meshes.len(),
        moved_parts,
        orig_diag,
        exp_diag,
        glb.len(),
        glb_mesh.triangles.len(),
        svg.len()
    );
    Ok((ok, detail))
}

fn eval_mesh_subdivide_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let doc_spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(doc_spec)?;
    doc.recompute()?;
    let mesh = doc.output_mesh()?;
    let iters = fixture
        .get("iterations")
        .and_then(serde_json::Value::as_u64)
        .unwrap_or(2) as usize;

    let (s1, r1) = subdivide_loop(mesh, 1)?;
    let (s2, r2) = subdivide_loop(mesh, iters)?;
    let (s2_again, _) = subdivide_loop(mesh, iters)?;

    let factor = 4usize.pow(iters as u32);
    let deterministic = s2.vertices == s2_again.vertices && s2.triangles == s2_again.triangles;
    let ok = r1.watertight
        && r1.euler_characteristic == 2
        && r1.after_triangles == r1.before_triangles * 4
        && r2.watertight
        && r2.euler_characteristic == 2
        && r2.after_triangles == r2.before_triangles * factor
        && s1.triangles.len() == r1.after_triangles
        && deterministic;

    let detail = format!(
        "tris={}->{}->{} verts={}->{} watertight={} euler={} vol_chg={:.2}% det={deterministic}",
        r1.before_triangles,
        r1.after_triangles,
        r2.after_triangles,
        r2.before_vertices,
        r2.after_vertices,
        r2.watertight,
        r2.euler_characteristic,
        r2.volume_rel_change * 100.0
    );
    Ok((ok, detail))
}

fn eval_mesh_decimate_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let doc_spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(doc_spec)?;
    doc.recompute()?;
    let mesh = doc.output_mesh()?;
    let method = fixture["method"].as_str().unwrap_or("qem");

    let (dec, rep) = if method == "clustering" {
        let cell = fixture
            .get("cell_size")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(2.0);
        decimate_mesh_clustering(mesh, cell)?
    } else {
        let ratio = fixture
            .get("target_ratio")
            .and_then(serde_json::Value::as_f64)
            .unwrap_or(0.5);
        decimate_mesh_qem(mesh, ratio)?
    };

    let min_red = fixture
        .get("min_reduction_ratio")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.25);
    let max_vol_err = fixture
        .get("max_vol_rel_err")
        .and_then(serde_json::Value::as_f64)
        .unwrap_or(0.05);
    let require_watertight = fixture
        .get("require_watertight")
        .and_then(serde_json::Value::as_bool)
        .unwrap_or(true);

    let mut ok = !dec.triangles.is_empty()
        && rep.reduction_ratio >= min_red
        && rep.volume_rel_err <= max_vol_err
        && rep.bbox_max_err.is_finite();
    if require_watertight {
        ok = ok && rep.watertight && rep.euler_characteristic == 2;
    }
    if let Some(max_bbox_err) = fixture
        .get("max_bbox_err")
        .and_then(serde_json::Value::as_f64)
    {
        ok = ok && rep.bbox_max_err <= max_bbox_err;
    }

    let detail = format!(
        "method={} tris={}->{} ({:.1}% red) vol_err={:.3}% bbox_err={:.4}mm wt={} euler={}",
        rep.method,
        rep.before_triangles,
        rep.after_triangles,
        rep.reduction_ratio * 100.0,
        rep.volume_rel_err * 100.0,
        rep.bbox_max_err,
        rep.watertight,
        rep.euler_characteristic
    );
    Ok((ok, detail))
}

fn eval_security_pass6_edges_fixture() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let empty = TriangleMesh::empty();
    let box_mesh = make_box(20.0, 20.0, 20.0, false);

    // CAM guards
    let c1 = generate_cam_toolpaths(&CamJobSpec {
        name: "empty_ops".into(),
        tool: CamToolParams::default(),
        operations: vec![],
    })
    .is_err();
    let c2 = generate_cam_toolpaths(&CamJobSpec {
        name: "bad_tool".into(),
        tool: CamToolParams {
            tool_diameter: -2.0,
            ..CamToolParams::default()
        },
        operations: vec![CamOperation::Drill {
            name: "d".into(),
            holes: vec![[0.0, 0.0]],
            depth: 5.0,
            peck_depth: None,
            retract_z: None,
        }],
    })
    .is_err();
    let c3 = generate_cam_toolpaths(&CamJobSpec {
        name: "oversized_tool_pocket".into(),
        tool: CamToolParams {
            tool_diameter: 20.0,
            stepover: 5.0,
            ..CamToolParams::default()
        },
        operations: vec![CamOperation::Pocket {
            name: "tiny".into(),
            boundary: vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]],
            depth: 3.0,
            stepover: None,
            finish_allowance: 0.0,
        }],
    })
    .is_err();
    let c4 = generate_cam_toolpaths(&CamJobSpec {
        name: "excess_tabs".into(),
        tool: CamToolParams::default(),
        operations: vec![CamOperation::Profile {
            name: "p".into(),
            contour: vec![[0.0, 0.0], [10.0, 0.0], [10.0, 10.0], [0.0, 10.0]],
            depth: 4.0,
            side: ProfileSide::Outside,
            tabs: Some(HoldingTabs {
                count: 20,
                width: 10.0,
                height: 2.0,
            }),
            climb_milling: true,
        }],
    })
    .is_err();

    // Stress & material guards
    let s1 = material_by_name("Unobtanium_9000").is_err();
    let s2 = analyze_mesh_beam_stress(
        &box_mesh,
        &SectionPlane::Xy { z: 10.0 },
        &material_by_name("Al_6061_T6")?,
        &BeamLoadSpec {
            support: BeamSupportCase::CantileverTipLoad,
            span_length_mm: Some(0.0),
            load_value: 100.0,
            axial_load_n: 0.0,
            bending_axis: BendingAxis::X,
            required_safety_factor: 1.5,
        },
    )
    .is_err();
    let s3 = analyze_mesh_beam_stress(
        &box_mesh,
        &SectionPlane::Xy { z: 10.0 },
        &material_by_name("Al_6061_T6")?,
        &BeamLoadSpec {
            support: BeamSupportCase::CantileverTipLoad,
            span_length_mm: Some(100.0),
            load_value: 0.0,
            axial_load_n: 0.0,
            bending_axis: BendingAxis::X,
            required_safety_factor: 1.5,
        },
    )
    .is_err();

    // Assembly BOM / explode guards
    let a1 = Assembly::new("empty_asm").compute_bom(1e-4).is_err();
    let mut a_bad = Assembly::new("neg_explode");
    a_bad.add_part("p1", box_mesh.clone(), true, Default::default())?;
    let a2 = a_bad.explode(1e-4, -0.5).is_err();

    // Mesh subdivision / decimation guards
    let m1 = subdivide_loop(&empty, 1).is_err();
    let m2 = subdivide_loop(&box_mesh, 10).is_err();
    let m3 = decimate_mesh_qem(&box_mesh, 0.0).is_err();
    let m4 = decimate_mesh_qem_target(&box_mesh, 2).is_err();
    let m5 = decimate_mesh_clustering(&box_mesh, 1000.0).is_err();

    let ok = c1 && c2 && c3 && c4 && s1 && s2 && s3 && a1 && a2 && m1 && m2 && m3 && m4 && m5;
    let detail = format!(
        "cam={c1}/{c2}/{c3}/{c4} stress={s1}/{s2}/{s3} bom={a1}/{a2} mesh={m1}/{m2}/{m3}/{m4}/{m5}"
    );
    Ok((ok, detail))
}

fn eval_e2e_bracket_cad_cae_cam_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    // 1. Parametric bracket from DocumentSpec with VarSet/Spreadsheet
    let doc_spec: DocumentSpec = serde_json::from_value(fixture["document"].clone())?;
    let mut doc = Document::from_spec(doc_spec)?;
    doc.recompute()?;
    let bracket_mesh = doc.output_mesh()?.clone();
    let metrics = analyze_mesh(&bracket_mesh);

    // 2. STEP AP242 roundtrip verification
    let step_opts = StepExportOptions {
        schema: StepSchema::Ap242,
        product_name: "parametric_bracket".to_string(),
        ..StepExportOptions::default()
    };
    let step_rt = verify_step_roundtrip(&bracket_mesh, &step_opts, 0.05)?;

    // 3. Structural cantilever beam stress analysis (Al_6061_T6) on YZ cross-section (span along X)
    let mat = material_by_name("Al_6061_T6")?;
    let stress_rep = analyze_mesh_beam_stress(
        &bracket_mesh,
        &SectionPlane::Yz { x: 15.0 },
        &mat,
        &BeamLoadSpec {
            support: BeamSupportCase::CantileverTipLoad,
            span_length_mm: None, // auto-inferred along X
            load_value: 250.0,
            axial_load_n: 0.0,
            bending_axis: BendingAxis::X,
            required_safety_factor: 1.5,
        },
    )?;

    // 4. Automatic 2.5D CNC CAM (drill holes + pocket + outside profile w/ tabs) -> GRBL G-code + SVG
    let cam_tool = CamToolParams {
        tool_diameter: 5.0,
        stepdown: 2.0,
        stepover: 2.0,
        feed_rate: 900.0,
        plunge_rate: 300.0,
        spindle_rpm: 14_000,
        safe_z: 10.0,
        ..CamToolParams::default()
    };
    let cam_job = cam_job_from_mesh(
        &bracket_mesh,
        "parametric_bracket_cnc",
        cam_tool,
        None,
        None,
        Some(HoldingTabs {
            count: 4,
            width: 6.0,
            height: 2.0,
        }),
    )?;
    let cam_res = generate_cam_toolpaths(&cam_job)?;
    let cam_svg = export_cam_svg(&cam_job, &cam_res)?;

    // 5. True HLR 4-view technical drawing (SVG + DXF R12)
    let draw_opts = DrawingOptions {
        title: "PARAMETRIC BRACKET".to_string(),
        ..DrawingOptions::default()
    };
    let hlr_svg = export_drawing_svg(&bracket_mesh, &draw_opts)?;
    let hlr_dxf = export_drawing_dxf(&bracket_mesh, &draw_opts)?;
    let svg_rep = validate_svg_drawing(&hlr_svg)?;
    let dxf_rep = validate_dxf_r12(&hlr_dxf)?;

    let ok = metrics.watertight
        && step_rt.valid
        && stress_rep.passes_yield
        && stress_rep.max_deflection_mm > 0.0
        && cam_res.zero_gouge_verified
        && cam_res.total_tab_count == 4
        && cam_res.gcode.contains("G90 G21 G17 G54")
        && cam_svg.contains("<svg")
        && svg_rep.valid
        && dxf_rep.valid;

    let detail = format!(
        "vol={:.0} step_ok={} SF={:.2}(d={:.4}mm) cam(ops={} drills={} cut={:.0}mm gouge={:.4}) hlr({}/{})",
        metrics.volume,
        step_rt.valid,
        stress_rep.safety_factor_yield,
        stress_rep.max_deflection_mm,
        cam_res.operations.len(),
        cam_res.total_drill_holes,
        cam_res.total_cutting_distance_mm,
        cam_res.max_gouge_mm,
        svg_rep.visible_lines,
        svg_rep.hidden_lines
    );
    Ok((ok, detail))
}

fn eval_e2e_assembly_bom_stress_mesh_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: AssemblySpec = serde_json::from_value(fixture["assembly"].clone())?;
    let asm = Assembly::from_spec(spec)?;
    let (exploded, bom) = asm.explode(1e-4, 0.75)?;
    let glb = export_exploded_glb(&exploded)?;
    let (_, glb_rep) = read_glb(&glb)?;
    let svg = export_exploded_svg(&exploded, &bom)?;

    // Stress check on the load-bearing beam part from the exploded assembly
    let arm_mesh = exploded
        .exploded_meshes
        .get("beam_arm")
        .ok_or("missing beam_arm in assembly")?;
    let arm_m = analyze_mesh(arm_mesh);
    let mid_x = 0.5 * (arm_m.bbox_min[0] + arm_m.bbox_max[0]);
    let stress = analyze_mesh_beam_stress(
        arm_mesh,
        &SectionPlane::Yz { x: mid_x },
        &material_by_name("Steel_4140")?,
        &BeamLoadSpec {
            support: BeamSupportCase::CantileverTipLoad,
            span_length_mm: None,
            load_value: 1200.0,
            axial_load_n: 0.0,
            bending_axis: BendingAxis::X,
            required_safety_factor: 2.0,
        },
    )?;

    // Subdivide then QEM decimate back down to verify mesh ops roundtrip
    let (sub, sub_rep) = subdivide_loop(arm_mesh, 2)?;
    let (_, dec_rep) = decimate_mesh_qem(&sub, 0.35)?;

    let ok = bom.mates_satisfied
        && !bom.has_interference
        && bom.total_mass_g > 0.0
        && glb_rep.valid
        && svg.contains("<svg")
        && stress.passes_yield
        && sub_rep.watertight
        && dec_rep.watertight
        && dec_rep.reduction_ratio > 0.5;

    let detail = format!(
        "bom_mass={:.1}g glb={}B SF={:.2} sub_tris={} dec_tris={} wt={}",
        bom.total_mass_g,
        glb.len(),
        stress.safety_factor_yield,
        sub_rep.after_triangles,
        dec_rep.after_triangles,
        dec_rep.watertight
    );
    Ok((ok, detail))
}

fn eval_bench_cad_cae_cam_pipeline_fixture() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // 1. CNC 2.5D CAM benchmark: profile + tabs + pocket + peck drill + SVG
    let cam_spec = CamJobSpec {
        name: "bench_plate".to_string(),
        tool: CamToolParams {
            tool_diameter: 6.0,
            stepdown: 2.0,
            stepover: 2.5,
            feed_rate: 1000.0,
            plunge_rate: 300.0,
            spindle_rpm: 15_000,
            safe_z: 10.0,
            ..CamToolParams::default()
        },
        operations: vec![
            CamOperation::Drill {
                name: "mounting_holes".into(),
                holes: vec![[12.0, 12.0], [88.0, 12.0], [88.0, 58.0], [12.0, 58.0]],
                depth: 8.0,
                peck_depth: Some(2.0),
                retract_z: None,
            },
            CamOperation::Pocket {
                name: "center_pocket".into(),
                boundary: vec![[25.0, 18.0], [75.0, 18.0], [75.0, 52.0], [25.0, 52.0]],
                depth: 6.0,
                stepover: None,
                finish_allowance: 0.0,
            },
            CamOperation::Profile {
                name: "outer_cutout".into(),
                contour: vec![[0.0, 0.0], [100.0, 0.0], [100.0, 70.0], [0.0, 70.0]],
                depth: 8.0,
                side: ProfileSide::Outside,
                tabs: Some(HoldingTabs {
                    count: 4,
                    width: 8.0,
                    height: 2.0,
                }),
                climb_milling: true,
            },
        ],
    };
    let t0 = Instant::now();
    let cam_res = generate_cam_toolpaths(&cam_spec)?;
    let _cam_svg = export_cam_svg(&cam_spec, &cam_res)?;
    let cam_us = t0.elapsed().as_micros();

    // 2. Beam stress benchmark (3D cross-section + Euler-Bernoulli solver)
    let beam = make_box(20.0, 40.0, 250.0, false);
    let mat = material_by_name("Al_6061_T6")?;
    let t1 = Instant::now();
    let stress_rep = analyze_mesh_beam_stress(
        &beam,
        &SectionPlane::Xy { z: 125.0 },
        &mat,
        &BeamLoadSpec {
            support: BeamSupportCase::CantileverTipLoad,
            span_length_mm: None,
            load_value: 800.0,
            axial_load_n: 0.0,
            bending_axis: BendingAxis::X,
            required_safety_factor: 1.5,
        },
    )?;
    let stress_us = t1.elapsed().as_micros();

    // 3. Assembly BOM + Exploded GLB/SVG benchmark
    let mut asm = Assembly::new("bench_bom_asm");
    asm.add_part_with_meta(
        "base",
        make_box(60.0, 40.0, 10.0, false),
        true,
        Default::default(),
        "Al_6061_T6".into(),
        2.70,
        1,
        None,
    )?;
    asm.add_part_with_meta(
        "shaft",
        make_cylinder(8.0, 50.0, 24),
        false,
        freecad_rs_core::Transform3D::from_translation(Vec3(30.0, 20.0, 10.0)),
        "Steel_4140".into(),
        7.85,
        1,
        None,
    )?;
    let t2 = Instant::now();
    let (exp, bom) = asm.explode(1e-4, 0.8)?;
    let _glb = export_exploded_glb(&exp)?;
    let _exp_svg = export_exploded_svg(&exp, &bom)?;
    let bom_us = t2.elapsed().as_micros();

    // 4. Loop subdivision (2 iters) + QEM decimation benchmark
    let sphere = make_sphere(15.0, 16, 12)?;
    let t3 = Instant::now();
    let (sub, sub_rep) = subdivide_loop(&make_box(20.0, 20.0, 20.0, false), 2)?;
    let sub_us = t3.elapsed().as_micros();

    let t4 = Instant::now();
    let (_, dec_rep) = decimate_mesh_qem(&sphere, 0.5)?;
    let dec_us = t4.elapsed().as_micros();

    let ok = cam_res.zero_gouge_verified
        && stress_rep.passes_yield
        && bom.total_mass_g > 0.0
        && sub_rep.watertight
        && sub.triangles.len() == 192
        && dec_rep.watertight
        && dec_rep.reduction_ratio > 0.3;

    let detail = format!(
        "cam={}us({}B) stress={}us bom+exp={}us subdiv2={}us qem={}us",
        cam_us,
        cam_res.gcode.len(),
        stress_us,
        bom_us,
        sub_us,
        dec_us
    );
    Ok((ok, detail))
}

fn eval_kin_fourbar_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let linkage: FourBarLinkage = serde_json::from_value(fixture["linkage"].clone())?;
    let start_deg = fixture["start_deg"].as_f64().unwrap_or(0.0);
    let end_deg = fixture["end_deg"].as_f64().unwrap_or(360.0);
    let steps = fixture["steps"].as_u64().unwrap_or(181) as usize;
    let omega = fixture["omega_rad_s"].as_f64().unwrap_or(10.0);
    let max_res_tol = fixture["max_loop_residual"].as_f64().unwrap_or(1e-9);
    let min_mu_tol = fixture["min_transmission_tol_deg"].as_f64().unwrap_or(0.25);

    let sweep = linkage.trace_coupler_curve(start_deg, end_deg, steps, omega)?;
    let expected_class: GrashofClass = serde_json::from_value(fixture["expected_class"].clone())?;
    let expected_grashof = fixture["expected_grashof"].as_bool().unwrap_or(true);
    let expected_full = fixture["expected_full_rotation"].as_bool().unwrap_or(true);

    let ana_min = sweep
        .classification
        .analytical_min_transmission_deg
        .unwrap_or(0.0);
    let mu_err = (sweep.min_transmission_angle_deg - ana_min).abs();
    let ok = sweep.classification.grashof_class == expected_class
        && sweep.classification.is_grashof == expected_grashof
        && sweep.classification.crank_fully_rotatable == expected_full
        && sweep.valid_poses == steps
        && sweep.max_loop_residual <= max_res_tol
        && mu_err <= min_mu_tol
        && sweep.coupler_curve_length > 10.0;

    Ok((
        ok,
        format!(
            "class={:?} poses={}/{} mu=[{:.2},{:.2}]deg ana_min={:.2}deg curve={:.1}mm res={:.2e}",
            sweep.classification.grashof_class,
            sweep.valid_poses,
            steps,
            sweep.min_transmission_angle_deg,
            sweep.max_transmission_angle_deg,
            ana_min,
            sweep.coupler_curve_length,
            sweep.max_loop_residual
        ),
    ))
}

fn eval_kin_fourbar_classes_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let cases = fixture["cases"].as_array().ok_or("missing cases")?;
    let mut ok = true;
    let mut parts = Vec::new();
    for c in cases {
        let name = c["name"].as_str().unwrap_or("case");
        let linkage: FourBarLinkage = serde_json::from_value(c["linkage"].clone())?;
        let exp_cls: GrashofClass = serde_json::from_value(c["expected_class"].clone())?;
        let exp_g = c["expected_grashof"].as_bool().unwrap_or(true);
        let ang = c["test_angle_deg"].as_f64().unwrap_or(30.0);

        let cls = linkage.classify()?;
        let pose = linkage.solve_pose(ang, 10.0)?;
        // Finite-difference check on angular velocity omega4 = d(theta4)/d(theta2) * omega2
        let eps = 1e-4;
        let pp = linkage.solve_pose(ang + eps, 10.0)?;
        let pm = linkage.solve_pose(ang - eps, 10.0)?;
        let mut d_t4 = pp.rocker_angle_deg - pm.rocker_angle_deg;
        if d_t4 > 180.0 {
            d_t4 -= 360.0;
        } else if d_t4 < -180.0 {
            d_t4 += 360.0;
        }
        let fd_w4 = (d_t4 / (2.0 * eps)) * 10.0;
        let w4_err = (pose.rocker_omega_rad_s - fd_w4).abs();
        let case_ok = cls.grashof_class == exp_cls
            && cls.is_grashof == exp_g
            && pose.loop_residual < 1e-9
            && w4_err < 1e-3;
        if !case_ok {
            ok = false;
        }
        parts.push(format!(
            "{name}={:?}(w4_err={w4_err:.2e})",
            cls.grashof_class
        ));
    }
    Ok((ok, parts.join(", ")))
}

fn eval_kin_slider_crank_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let inline: SliderCrankMechanism = serde_json::from_value(fixture["inline"].clone())?;
    let offset_m: SliderCrankMechanism = serde_json::from_value(fixture["offset_mech"].clone())?;
    let omega = fixture["omega_rad_s"].as_f64().unwrap_or(150.0);
    let alpha = fixture["alpha_rad_s2"].as_f64().unwrap_or(20.0);
    let steps = fixture["steps"].as_u64().unwrap_or(72) as usize;

    let rep_in = inline.sweep_cycle(steps, omega, alpha)?;
    let rep_off = offset_m.sweep_cycle(steps, omega, alpha)?;
    let stroke_err = (rep_in.stroke - 2.0 * inline.crank_radius).abs();

    let mut max_v_err = 0.0f64;
    let mut max_a_err = 0.0f64;
    let eps = 1e-5_f64;
    let d_rad = (2.0_f64 * eps).to_radians();
    for ang_val in fixture["verify_angles_deg"]
        .as_array()
        .ok_or("missing angles")?
    {
        let deg = ang_val.as_f64().unwrap_or(0.0);
        for mech in [&inline, &offset_m] {
            let st = mech.solve_state(deg, omega, 0.0)?;
            let sp = mech.solve_state(deg + eps, omega, 0.0)?;
            let sm = mech.solve_state(deg - eps, omega, 0.0)?;
            let fd_dx = (sp.piston_position - sm.piston_position) / d_rad;
            let fd_d2x = (sp.dx_dtheta - sm.dx_dtheta) / d_rad;
            max_v_err = max_v_err.max((st.dx_dtheta - fd_dx).abs());
            max_a_err = max_a_err.max((st.d2x_dtheta2 - fd_d2x).abs());
        }
    }

    let ok = stroke_err < 1e-9
        && rep_off.stroke > 2.0 * offset_m.crank_radius
        && max_v_err < 1e-5
        && max_a_err < 1e-4;
    Ok((
        ok,
        format!(
            "inline_stroke={:.3}mm offset_stroke={:.3}mm peak_v={:.1}mm/s v_err={max_v_err:.2e} a_err={max_a_err:.2e}",
            rep_in.stroke, rep_off.stroke, rep_in.peak_velocity
        ),
    ))
}

fn eval_kin_gear_train_planetary_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let train: GearTrainSpec = serde_json::from_value(fixture["train"].clone())?;
    let planetary: PlanetaryGearboxSpec = serde_json::from_value(fixture["planetary"].clone())?;
    let trep = solve_gear_train(&train)?;
    let prep = solve_planetary_gearbox(&planetary)?;

    let exp_tr = fixture["expected_train_ratio"].as_f64().unwrap_or(-6.0);
    let exp_tr_rpm = fixture["expected_train_output_rpm"]
        .as_f64()
        .unwrap_or(-300.0);
    let exp_pr = fixture["expected_planetary_ratio"].as_f64().unwrap_or(4.0);
    let exp_pt = fixture["expected_planetary_output_torque"]
        .as_f64()
        .unwrap_or(38.8);

    // Also verify carrier-fixed reversing planetary mode
    let mut rev_plan = planetary.clone();
    rev_plan.mode = PlanetaryMode::CarrierFixedSunInput;
    let rev_rep = solve_planetary_gearbox(&rev_plan)?;

    let ok = (trep.total_ratio - exp_tr).abs() < 1e-9
        && (trep.output_rpm - exp_tr_rpm).abs() < 1e-6
        && (trep.output_power_w - trep.input_power_w * trep.total_efficiency).abs() < 1e-6
        && prep.assembly_valid
        && (prep.gear_ratio - exp_pr).abs() < 1e-9
        && (prep.output_torque_nm - exp_pt).abs() < 1e-6
        && rev_rep.direction_reversed
        && (rev_rep.gear_ratio - (-3.0)).abs() < 1e-9;

    Ok((
        ok,
        format!(
            "train_i={:.2} out_rpm={:.1} eff={:.3} | planetary_i={:.2} out_T={:.2}Nm valid={}",
            trep.total_ratio,
            trep.output_rpm,
            trep.total_efficiency,
            prep.gear_ratio,
            prep.output_torque_nm,
            prep.assembly_valid
        ),
    ))
}

fn eval_kin_arm_fk_ik_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mode = fixture["mode"].as_str().unwrap_or("position");
    let chain: KinematicChain = serde_json::from_value(fixture["chain"].clone())?;
    let targets = fixture["test_joint_targets"]
        .as_array()
        .ok_or("missing test_joint_targets")?;
    let pos_tol = fixture["pos_tol"].as_f64().unwrap_or(1e-4);
    let rot_tol = fixture["rot_tol"].as_f64().unwrap_or(1e-4);
    let opts = IkOptions {
        pos_tolerance: pos_tol,
        rot_tolerance_rad: rot_tol,
        ..IkOptions::default()
    };

    let mut max_pos_err = 0.0f64;
    let mut max_rot_err = 0.0f64;
    let mut max_jac_err = 0.0f64;
    let mut all_ok = true;

    for t in targets {
        let q: Vec<f64> = serde_json::from_value(t.clone())?;
        let fk = chain.forward_kinematics(&q)?;

        // Verify analytical geometric Jacobian vs finite differences
        let jac = chain.geometric_jacobian(&q)?;
        let dq = 1e-6;
        for i in 0..q.len() {
            let mut qp = q.clone();
            let mut qm = q.clone();
            qp[i] += dq;
            qm[i] -= dq;
            let fp = chain.forward_kinematics(&qp)?.end_effector_position;
            let fm = chain.forward_kinematics(&qm)?.end_effector_position;
            let fd = (fp - fm).scale(0.5 / dq);
            let e = ((jac[i][0] - fd.0).abs())
                .max((jac[i][1] - fd.1).abs())
                .max((jac[i][2] - fd.2).abs());
            max_jac_err = max_jac_err.max(e);
        }

        let sol = if mode == "pose_6dof" {
            chain.solve_ik_pose(&fk.end_effector_pose, None, &opts)?
        } else {
            chain.solve_ik_position(fk.end_effector_position, None, &opts)?
        };
        max_pos_err = max_pos_err.max(sol.position_error);
        max_rot_err = max_rot_err.max(sol.orientation_error_rad);
        if !(sol.converged && sol.reachable && sol.within_limits) {
            all_ok = false;
        }
    }

    let unreach: [f64; 3] = serde_json::from_value(fixture["unreachable_target"].clone())?;
    let far = chain.solve_ik_position(Vec3(unreach[0], unreach[1], unreach[2]), None, &opts)?;
    let reach_guard_ok = !far.reachable && !far.workspace.within_max_reach;

    let ok = all_ok && reach_guard_ok && max_jac_err < 1e-3;
    Ok((
        ok,
        format!(
            "mode={mode} dof={} targets={} max_pos_err={max_pos_err:.2e}mm max_rot_err={max_rot_err:.2e}rad jac_err={max_jac_err:.2e} unreach_guard={reach_guard_ok}",
            chain.joints.len(),
            targets.len()
        ),
    ))
}

fn eval_std_gear_single_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: InvoluteGearSpec = serde_json::from_value(fixture["spec"].clone())?;
    let res = spec.build()?;
    let m = analyze_mesh(&res.mesh);
    let exp_p = fixture["expected_pitch_d"].as_f64().unwrap_or(0.0);
    let exp_a = fixture["expected_tip_d"].as_f64().unwrap_or(0.0);
    let exp_f = fixture["expected_root_d"].as_f64().unwrap_or(0.0);
    let exp_e = fixture["expected_euler"].as_i64().unwrap_or(2);
    let check_step = fixture["check_step_ap242"].as_bool().unwrap_or(false);

    let mut step_ok = true;
    if check_step {
        let step_text = export_step_ap242(&res.mesh, "ISO21771_SPUR_GEAR")?;
        let val = parse_and_validate_step(&step_text)?;
        step_ok = val.valid && val.schema.contains("AP242") && val.dangling_refs.is_empty();
    }

    let ok = m.watertight
        && m.euler_characteristic == exp_e
        && m.volume > 0.0
        && (res.metrics.pitch_diameter_mm - exp_p).abs() < 1e-4
        && (res.metrics.tip_diameter_mm - exp_a).abs() < 1e-4
        && (res.metrics.root_diameter_mm - exp_f).abs() < 1e-4
        && step_ok;

    Ok((
        ok,
        format!(
            "z={} m={:.1} beta={:.0}deg d_p={:.3}mm d_a={:.3}mm tris={} wt={} euler={} step_ok={step_ok}",
            res.metrics.teeth,
            res.metrics.module_normal_mm,
            res.metrics.helix_angle_deg,
            res.metrics.pitch_diameter_mm,
            res.metrics.tip_diameter_mm,
            m.triangle_count,
            m.watertight,
            m.euler_characteristic
        ),
    ))
}

fn eval_std_gear_pair_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let g1: InvoluteGearSpec = serde_json::from_value(fixture["gear1"].clone())?;
    let g2: InvoluteGearSpec = serde_json::from_value(fixture["gear2"].clone())?;
    let exp_cd = fixture["expected_center_distance"].as_f64().unwrap_or(48.0);
    let min_cr = fixture["min_contact_ratio"].as_f64().unwrap_or(1.2);

    let (rep, m1, m2) = analyze_gear_mesh_pair(&g1, &g2)?;
    let met1 = analyze_mesh(&m1);
    let met2 = analyze_mesh(&m2);

    let ok = rep.mesh_valid
        && rep.collision_free
        && rep.intersecting_triangle_pairs == 0
        && (rep.center_distance_mm - exp_cd).abs() < 1e-6
        && rep.transverse_contact_ratio >= min_cr
        && rep.radial_clearance_mm > 0.0
        && met1.watertight
        && met2.watertight;

    Ok((
        ok,
        format!(
            "cd={:.3}mm ratio={:.2} eps_a={:.3} clr={:.3}mm collisions={} valid={}",
            rep.center_distance_mm,
            rep.gear_ratio,
            rep.transverse_contact_ratio,
            rep.radial_clearance_mm,
            rep.intersecting_triangle_pairs,
            rep.mesh_valid
        ),
    ))
}

fn eval_std_iso_bolt_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: Iso4017HexBoltSpec = serde_json::from_value(fixture["spec"].clone())?;
    let (mesh, metrics) = make_iso4017_hex_bolt(&spec)?;
    let m = analyze_mesh(&mesh);
    let exp_s = fixture["expected_across_flats"].as_f64().unwrap_or(13.0);
    let exp_k = fixture["expected_head_height"].as_f64().unwrap_or(5.3);
    let exp_e = fixture["expected_euler"].as_i64().unwrap_or(2);
    let vol_rel =
        ((m.volume - metrics.analytical_volume_mm3) / metrics.analytical_volume_mm3).abs();

    let step_text = export_step_ap242(&mesh, "ISO4017_HEX_BOLT")?;
    let val = parse_and_validate_step(&step_text)?;

    let ok = m.watertight
        && m.euler_characteristic == exp_e
        && (metrics.across_flats_mm - exp_s).abs() < 1e-6
        && (metrics.head_height_mm - exp_k).abs() < 1e-6
        && vol_rel < 0.01
        && val.valid
        && val.schema.contains("AP242");

    Ok((
        ok,
        format!(
            "{} {}x{:.0} s={:.1} k={:.1} vol={:.1}mm3 err={:.3}% wt={} euler={} step_ents={}",
            metrics.standard,
            metrics.size,
            metrics.shank_length_mm,
            metrics.across_flats_mm,
            metrics.head_height_mm,
            m.volume,
            vol_rel * 100.0,
            m.watertight,
            m.euler_characteristic,
            val.total_entities
        ),
    ))
}

fn eval_std_iso_nut_washer_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let size = fixture["size"].as_str().unwrap_or("M8");
    let (nut, nmet) = make_iso4032_hex_nut(&Iso4032HexNutSpec {
        size: size.to_string(),
        clearance_bore: false,
        segments: 48,
    })?;
    let (washer, wmet) = make_iso7089_washer(&Iso7089WasherSpec {
        size: size.to_string(),
        segments: 48,
    })?;
    let nm = analyze_mesh(&nut);
    let wm = analyze_mesh(&washer);
    let n_err = ((nm.volume - nmet.analytical_volume_mm3) / nmet.analytical_volume_mm3).abs();
    let w_err = ((wm.volume - wmet.analytical_volume_mm3) / wmet.analytical_volume_mm3).abs();

    let step_n = parse_and_validate_step(&export_step_ap242(&nut, "ISO4032_NUT")?)?;
    let step_w = parse_and_validate_step(&export_step_ap242(&washer, "ISO7089_WASHER")?)?;

    let ok = nm.watertight
        && nm.euler_characteristic == 0
        && wm.watertight
        && wm.euler_characteristic == 0
        && n_err < 0.01
        && w_err < 0.01
        && (nmet.nut_height_mm - fixture["expected_nut_height"].as_f64().unwrap_or(6.8)).abs()
            < 1e-6
        && (wmet.outer_diameter_mm - fixture["expected_washer_od"].as_f64().unwrap_or(16.0)).abs()
            < 1e-6
        && step_n.valid
        && step_w.valid;

    Ok((
        ok,
        format!(
            "nut_{size}(wt={} e={} err={:.3}%) washer_{size}(wt={} e={} err={:.3}%) step=ok",
            nm.watertight,
            nm.euler_characteristic,
            n_err * 100.0,
            wm.watertight,
            wm.euler_characteristic,
            w_err * 100.0
        ),
    ))
}

fn eval_std_din625_bearing_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: Din625BearingSpec = serde_json::from_value(fixture["spec"].clone())?;
    let res = make_din625_ball_bearing(&spec)?;
    let cm = analyze_mesh(&res.compound_mesh);
    let im = analyze_mesh(&res.inner_ring);
    let om = analyze_mesh(&res.outer_ring);
    let step_val = parse_and_validate_step(&export_step_ap242(&res.outer_ring, "DIN625_OUTER")?)?;

    let ok = res.metrics.internal_collision_free
        && cm.watertight
        && cm.euler_characteristic == res.metrics.expected_compound_euler
        && im.watertight
        && im.euler_characteristic == 0
        && om.watertight
        && om.euler_characteristic == 0
        && (res.metrics.bore_diameter_mm - fixture["expected_bore_d"].as_f64().unwrap_or(20.0))
            .abs()
            < 1e-6
        && (res.metrics.outer_diameter_mm - fixture["expected_outer_d"].as_f64().unwrap_or(47.0))
            .abs()
            < 1e-6
        && res.metrics.ball_count == fixture["expected_ball_count"].as_u64().unwrap_or(8) as usize
        && step_val.valid;

    Ok((
        ok,
        format!(
            "DIN625 {} ({:.0}x{:.0}x{:.0}mm, {} balls) collision_free={} wt={} euler={}",
            res.metrics.designation,
            res.metrics.bore_diameter_mm,
            res.metrics.outer_diameter_mm,
            res.metrics.width_mm,
            res.metrics.ball_count,
            res.metrics.internal_collision_free,
            cm.watertight,
            cm.euler_characteristic
        ),
    ))
}

fn eval_std_fastener_bearing_assembly_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let size = fixture["bolt_size"].as_str().unwrap_or("M8");
    let bolt_len = fixture["bolt_length_mm"].as_f64().unwrap_or(25.0);
    let brg_des = fixture["bearing"].as_str().unwrap_or("608");

    let (bolt, _) = make_iso4017_hex_bolt(&Iso4017HexBoltSpec {
        size: size.to_string(),
        length_mm: bolt_len,
        tip_chamfer_mm: None,
        segments: 36,
    })?;
    let (washer, wmet) = make_iso7089_washer(&Iso7089WasherSpec {
        size: size.to_string(),
        segments: 36,
    })?;
    let (nut, _) = make_iso4032_hex_nut(&Iso4032HexNutSpec {
        size: size.to_string(),
        clearance_bore: true,
        segments: 36,
    })?;
    let brg = make_din625_ball_bearing(&Din625BearingSpec {
        designation: brg_des.to_string(),
        bore_diameter_mm: None,
        outer_diameter_mm: None,
        width_mm: None,
        ball_count: None,
        segments: 24,
    })?;

    // Stack along Z with tiny 0.05 mm axial clearances so every part is cleanly non-interfering
    let z_w1 = 0.05;
    let z_brg = z_w1 + wmet.thickness_mm + 0.05;
    let z_w2 = z_brg + brg.metrics.width_mm + 0.05;
    let z_nut = z_w2 + wmet.thickness_mm + 0.05;

    let mut asm = Assembly::new("fastener_bearing_stack");
    asm.add_part_with_meta(
        "bolt",
        bolt,
        true,
        Transform3D::identity(),
        "Steel_4140".into(),
        7.85,
        1,
        Some(format!("ISO4017-{size}x{bolt_len:.0}")),
    )?;
    asm.add_part_with_meta(
        "washer_1",
        washer.clone(),
        false,
        Transform3D::identity(),
        "Steel_1018".into(),
        7.87,
        1,
        Some(format!("ISO7089-{size}")),
    )?;
    asm.add_part_with_meta(
        "bearing",
        brg.inner_ring,
        false,
        Transform3D::identity(),
        "Steel_4140".into(),
        7.85,
        1,
        Some(format!("DIN625-{brg_des}")),
    )?;
    asm.add_part_with_meta(
        "washer_2",
        washer,
        false,
        Transform3D::identity(),
        "Steel_1018".into(),
        7.87,
        1,
        Some(format!("ISO7089-{size}")),
    )?;
    asm.add_part_with_meta(
        "nut",
        nut,
        false,
        Transform3D::identity(),
        "Steel_4140".into(),
        7.85,
        1,
        Some(format!("ISO4032-{size}")),
    )?;

    for (name, z) in [
        ("washer_1", z_w1),
        ("bearing", z_brg),
        ("washer_2", z_w2),
        ("nut", z_nut),
    ] {
        asm.add_mate(Mate::Rigid {
            part_a: "bolt".into(),
            part_b: name.into(),
            offset: [0.0, 0.0, z],
            rotation_deg: [0.0, 0.0, 0.0],
        })?;
    }

    let (_, bom) = asm.compute_bom(1e-4)?;
    let ok = !bom.has_interference && bom.unique_part_count == 4 && bom.total_part_instances == 5;
    Ok((
        ok,
        format!(
            "parts={} unique={} mass={:.2}g interference={}",
            bom.total_part_instances, bom.unique_part_count, bom.total_mass_g, bom.has_interference
        ),
    ))
}

fn eval_tol_stackup_1d_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: ToleranceChainSpec = serde_json::from_value(fixture["chain"].clone())?;
    let exp_nom = fixture["expected_nominal"].as_f64().unwrap_or(1.0);
    let min_cpk = fixture["min_cpk"].as_f64().unwrap_or(1.0);

    let r1 = analyze_tolerance_stack_1d(&spec)?;
    let r2 = analyze_tolerance_stack_1d(&spec)?;
    let pct_sum: f64 = r1.breakdown.iter().map(|b| b.variance_pct).sum();
    let cpk = r1.cpk.unwrap_or(0.0);
    let ppk = r1.ppk.unwrap_or(0.0);

    let ok = r1 == r2
        && (r1.nominal_sum - exp_nom).abs() < 1e-9
        && r1.wc_min <= r1.rss_min_3sigma + 1e-12
        && r1.rss_max_3sigma <= r1.wc_max + 1e-12
        && (r1.mc_mean - r1.mean_sum).abs() < 0.01
        && (r1.mc_std_dev - r1.rss_sigma).abs() < 0.01
        && (pct_sum - 100.0).abs() < 1e-6
        && cpk >= min_cpk
        && ppk >= min_cpk * 0.9;

    Ok((
        ok,
        format!(
            "nom={:.3} WC=[{:.3},{:.3}] RSS_3s=±{:.4} MC(N={}) mean={:.4} sd={:.4} Cpk={cpk:.2} Ppk={ppk:.2} yield={:.2}%",
            r1.nominal_sum,
            r1.wc_min,
            r1.wc_max,
            r1.rss_3sigma,
            r1.mc_samples,
            r1.mc_mean,
            r1.mc_std_dev,
            r1.mc_yield_pct
        ),
    ))
}

fn eval_tol_stackup_3d_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec: ToleranceChainSpec = serde_json::from_value(fixture["chain"].clone())?;
    let r1 = analyze_tolerance_stack_3d(&spec)?;
    let r2 = analyze_tolerance_stack_3d(&spec)?;
    let ok = r1 == r2
        && r1.rss_radial_3sigma <= r1.wc_radial_bound + 1e-12
        && r1.mc_p99_radial_error <= r1.rss_radial_3sigma * 1.15
        && r1.mc_in_spec_pct > 95.0;
    Ok((
        ok,
        format!(
            "wc_rad={:.4}mm rss3s_rad={:.4}mm mc_p99={:.4}mm yield={:.2}%",
            r1.wc_radial_bound, r1.rss_radial_3sigma, r1.mc_p99_radial_error, r1.mc_in_spec_pct
        ),
    ))
}

fn eval_tol_iso286_fits_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let cases = fixture["cases"].as_array().ok_or("missing cases")?;
    let mut ok = true;
    let mut tags = Vec::new();
    for c in cases {
        let nom = c["nominal_mm"].as_f64().unwrap_or(20.0);
        let fit = c["fit"].as_str().unwrap_or("H7/g6");
        let exp_kind: Iso286FitKind = serde_json::from_value(c["expected_kind"].clone())?;
        let exp_min = c["expected_min_um"].as_f64().unwrap_or(0.0);
        let exp_max = c["expected_max_um"].as_f64().unwrap_or(0.0);
        let rep = calculate_iso286_fit(nom, fit)?;
        let c_ok = rep.fit_kind == exp_kind
            && (rep.min_clearance_um - exp_min).abs() < 1e-9
            && (rep.max_clearance_um - exp_max).abs() < 1e-9;
        if !c_ok {
            ok = false;
        }
        tags.push(format!(
            "Ø{nom:.0} {fit}=[{:+.0},{:+.0}]um",
            rep.min_clearance_um, rep.max_clearance_um
        ));
    }
    Ok((ok, tags.join(" | ")))
}

fn eval_step_ap242_pmi_roundtrip_fixture(
    fixture: &serde_json::Value,
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let name = fixture["product_name"].as_str().unwrap_or("PMI_PART");
    let pmi: Vec<PmiAnnotation> = serde_json::from_value(fixture["pmi"].clone())?;
    let solid = make_box(60.0, 50.0, 20.0, false);
    let rt = verify_step_pmi_roundtrip(&solid, name, &pmi, 1e-4)?;
    let ok = rt.geometry.conserved
        && rt.geometry.schema.contains("AP242")
        && rt.pmi_exact_match
        && rt.pmi_extracted_count == pmi.len();
    Ok((
        ok,
        format!(
            "schema={} ents={} geom_conserved={} pmi={}/{} exact={}",
            rt.geometry.schema,
            rt.geometry.entity_count,
            rt.geometry.conserved,
            rt.pmi_extracted_count,
            rt.pmi_exported_count,
            rt.pmi_exact_match
        ),
    ))
}

fn eval_security_pass7_edges_fixture() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mut rejected = 0usize;
    let total = 10usize;

    // 1. Impossible 4-bar linkage (longest >= sum of others)
    let bad_fb = FourBarLinkage {
        ground: 200.0,
        crank: 20.0,
        coupler: 30.0,
        rocker: 40.0,
        coupler_point: None,
        assembly_mode: FourBarAssemblyMode::Open,
    };
    if bad_fb.classify().is_err() {
        rejected += 1;
    }
    // 2. Slider-crank with rod_length <= crank_radius + |offset|
    let bad_sc = SliderCrankMechanism {
        crank_radius: 50.0,
        rod_length: 50.0,
        offset: 5.0,
    };
    if bad_sc.validate().is_err() {
        rejected += 1;
    }
    // 3. Empty kinematic chain
    let bad_chain = KinematicChain {
        name: "empty".into(),
        base_transform: Transform3D::identity(),
        joints: vec![],
        tool_offset: Vec3::ZERO,
    };
    if bad_chain.forward_kinematics(&[]).is_err() {
        rejected += 1;
    }
    // 4. Invalid joint limits (min > max)
    let bad_lim = KinematicChain {
        name: "bad_lim".into(),
        base_transform: Transform3D::identity(),
        joints: vec![KinematicJoint {
            name: "j1".into(),
            kind: JointKind::Revolute,
            a: 100.0,
            alpha_rad: 0.0,
            d: 0.0,
            theta_offset_rad: 0.0,
            min_limit: 2.0,
            max_limit: -2.0,
        }],
        tool_offset: Vec3::ZERO,
    };
    if bad_lim.validate().is_err() {
        rejected += 1;
    }
    // 5. Invalid ISO gear (teeth < 6)
    let bad_gear = InvoluteGearSpec {
        module_mm: 2.0,
        teeth: 3,
        pressure_angle_deg: 20.0,
        face_width_mm: 10.0,
        helix_angle_deg: 0.0,
        profile_shift: 0.0,
        bore_diameter_mm: 0.0,
        backlash_mm: 0.0,
        flank_points: 5,
    };
    if bad_gear.build().is_err() {
        rejected += 1;
    }
    // 6. Unknown ISO metric bolt size
    if make_iso4017_hex_bolt(&Iso4017HexBoltSpec {
        size: "M99".into(),
        length_mm: 20.0,
        tip_chamfer_mm: None,
        segments: 24,
    })
    .is_err()
    {
        rejected += 1;
    }
    // 7. Unknown DIN 625 bearing
    if make_din625_ball_bearing(&Din625BearingSpec {
        designation: "9999".into(),
        bore_diameter_mm: None,
        outer_diameter_mm: None,
        width_mm: None,
        ball_count: None,
        segments: 24,
    })
    .is_err()
    {
        rejected += 1;
    }
    // 8. Invalid tolerance contributor (lower_dev > upper_dev)
    let bad_chain_tol = ToleranceChainSpec {
        name: "bad".into(),
        contributors: vec![ToleranceContributor {
            name: "x".into(),
            nominal: 10.0,
            upper_dev: -0.1,
            lower_dev: 0.2,
            sensitivity: 1.0,
            direction_3d: None,
            distribution: ToleranceDistribution::Uniform,
        }],
        spec_min: None,
        spec_max: None,
        monte_carlo_samples: 100,
        seed: 1,
        ..ToleranceChainSpec::default()
    };
    if analyze_tolerance_stack_1d(&bad_chain_tol).is_err() {
        rejected += 1;
    }
    // 9. Out-of-range ISO 286 diameter (0 mm / > 500 mm)
    if calculate_iso286_fit(0.0, "H7/g6").is_err() && calculate_iso286_fit(999.0, "H7/g6").is_err()
    {
        rejected += 1;
    }
    // 10. Inverted case / malformed ISO 286 fit string
    if calculate_iso286_fit(20.0, "h7/G6").is_err()
        && calculate_iso286_fit(f64::NAN, "H7/g6").is_err()
    {
        rejected += 1;
    }

    Ok((
        rejected == total,
        format!("pass7_adversarial_rejected={rejected}/{total}"),
    ))
}

fn eval_e2e_gearbox_standards_kinematics_pmi_fixture(
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    // 1. Planetary drivetrain kinematics
    let plan = solve_planetary_gearbox(&PlanetaryGearboxSpec {
        sun_teeth: 18,
        planet_teeth: 18,
        ring_teeth: 54,
        planet_count: 3,
        mode: PlanetaryMode::RingFixedSunInput,
        efficiency: 0.97,
        input_rpm: 1500.0,
        input_torque_nm: 8.0,
    })?;
    // 2. Meshing ISO 21771 involute gear pair (sun + planet)
    let sun_spec = InvoluteGearSpec {
        module_mm: 2.0,
        teeth: 18,
        pressure_angle_deg: 20.0,
        face_width_mm: 12.0,
        helix_angle_deg: 0.0,
        profile_shift: 0.0,
        bore_diameter_mm: 20.0,
        backlash_mm: 0.05,
        flank_points: 5,
    };
    let planet_spec = InvoluteGearSpec {
        module_mm: 2.0,
        teeth: 18,
        pressure_angle_deg: 20.0,
        face_width_mm: 12.0,
        helix_angle_deg: 0.0,
        profile_shift: 0.0,
        bore_diameter_mm: 12.0,
        backlash_mm: 0.05,
        flank_points: 5,
    };
    let (pair_rep, sun_mesh, _) = analyze_gear_mesh_pair(&sun_spec, &planet_spec)?;
    // 3. DIN 625 6204 bearing + ISO 4017 M8 bolt
    let brg = make_din625_ball_bearing(&Din625BearingSpec {
        designation: "6204".into(),
        bore_diameter_mm: None,
        outer_diameter_mm: None,
        width_mm: None,
        ball_count: None,
        segments: 24,
    })?;
    let (bolt, _) = make_iso4017_hex_bolt(&Iso4017HexBoltSpec {
        size: "M8".into(),
        length_mm: 25.0,
        tip_chamfer_mm: None,
        segments: 24,
    })?;
    // 4. ISO 286 press fit for bearing seat (Ø20 H7/p6) & axial stack-up Cpk
    let fit_press = calculate_iso286_fit(20.0, "H7/p6")?;
    let stack = analyze_tolerance_stack_1d(&ToleranceChainSpec {
        name: "gearbox_axial".into(),
        contributors: vec![
            ToleranceContributor {
                name: "casing".into(),
                nominal: 40.0,
                upper_dev: 0.06,
                lower_dev: -0.06,
                sensitivity: 1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "bearing_6204".into(),
                nominal: 14.0,
                upper_dev: 0.0,
                lower_dev: -0.12,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Uniform,
            },
            ToleranceContributor {
                name: "sun_gear_hub".into(),
                nominal: 25.0,
                upper_dev: 0.05,
                lower_dev: -0.05,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
        ],
        spec_min: Some(0.5),
        spec_max: Some(1.6),
        monte_carlo_samples: 10_000,
        seed: 77,
        ..ToleranceChainSpec::default()
    })?;
    // 5. STEP AP242 PMI round-trip on the sun gear bore
    let pmi = vec![
        PmiAnnotation::Datum {
            label: "A".into(),
            description: "Gear pitch axis".into(),
        },
        PmiAnnotation::LinearDimension {
            name: "SUN_BORE".into(),
            nominal_mm: 20.0,
            upper_tol_mm: fit_press.hole_es_um * 1e-3,
            lower_tol_mm: fit_press.hole_ei_um * 1e-3,
            iso_fit: Some("H7/p6".into()),
        },
        PmiAnnotation::GeometricTolerance {
            name: "PITCH_RUNOUT".into(),
            symbol: GdtSymbol::CircularRunout,
            tolerance_mm: 0.025,
            datums: vec!["A".into()],
            material_condition: MaterialCondition::Rfs,
        },
    ];
    let pmi_rt = verify_step_pmi_roundtrip(&bolt, "GEARBOX_BOLT_PMI", &pmi, 1e-4)?;

    let ok = plan.assembly_valid
        && (plan.gear_ratio - 4.0).abs() < 1e-9
        && pair_rep.mesh_valid
        && analyze_mesh(&sun_mesh).watertight
        && brg.metrics.internal_collision_free
        && fit_press.fit_kind == Iso286FitKind::Interference
        && stack.cpk.unwrap_or(0.0) > 1.2
        && pmi_rt.geometry.conserved
        && pmi_rt.pmi_exact_match;

    Ok((
        ok,
        format!(
            "plan_i={:.1} pair_cd={:.1}mm eps={:.2} brg_ok={} fit={:?} Cpk={:.2} pmi_rt={}",
            plan.gear_ratio,
            pair_rep.center_distance_mm,
            pair_rep.transverse_contact_ratio,
            brg.metrics.internal_collision_free,
            fit_press.fit_kind,
            stack.cpk.unwrap_or(0.0),
            pmi_rt.pmi_exact_match
        ),
    ))
}

fn eval_e2e_robot_arm_ik_stress_cam_fixture() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    // 1. 3-DOF robotic arm IK -> FK verification
    let arm = KinematicChain {
        name: "cnc_robot_arm".into(),
        base_transform: Transform3D::identity(),
        joints: vec![
            KinematicJoint {
                name: "shoulder".into(),
                kind: JointKind::Revolute,
                a: 150.0,
                alpha_rad: 0.0,
                d: 0.0,
                theta_offset_rad: 0.0,
                min_limit: -2.8,
                max_limit: 2.8,
            },
            KinematicJoint {
                name: "elbow".into(),
                kind: JointKind::Revolute,
                a: 120.0,
                alpha_rad: 0.0,
                d: 0.0,
                theta_offset_rad: 0.0,
                min_limit: -2.6,
                max_limit: 2.6,
            },
            KinematicJoint {
                name: "wrist".into(),
                kind: JointKind::Revolute,
                a: 60.0,
                alpha_rad: 0.0,
                d: 0.0,
                theta_offset_rad: 0.0,
                min_limit: -2.6,
                max_limit: 2.6,
            },
        ],
        tool_offset: Vec3::ZERO,
    };
    let target = arm
        .forward_kinematics(&[0.45, -0.75, 0.55])?
        .end_effector_position;
    let ik = arm.solve_ik_position(target, None, &IkOptions::default())?;

    // 2. Structural Euler-Bernoulli stress check on the 150 mm Al_6061_T6 upper arm link
    let link_mesh = make_box(20.0, 30.0, 150.0, false);
    let al = material_by_name("Al_6061_T6")?;
    let stress = analyze_mesh_beam_stress(
        &link_mesh,
        &SectionPlane::Xy { z: 75.0 },
        &al,
        &BeamLoadSpec {
            support: BeamSupportCase::CantileverTipLoad,
            span_length_mm: None,
            load_value: 250.0,
            axial_load_n: 0.0,
            bending_axis: BendingAxis::X,
            required_safety_factor: 2.0,
        },
    )?;

    // 3. 2.5D CNC CAM milling G-code for the robotic link blank
    let cam_spec = CamJobSpec {
        name: "robot_link_cnc".into(),
        tool: CamToolParams {
            tool_diameter: 6.0,
            stepdown: 5.0,
            stepover: 2.5,
            feed_rate: 900.0,
            plunge_rate: 250.0,
            rapid_rate: 3000.0,
            spindle_rpm: 14_000,
            safe_z: 10.0,
            retract_z: 2.0,
            top_z: 0.0,
        },
        operations: vec![
            CamOperation::Drill {
                name: "joint_bores".into(),
                holes: vec![[15.0, 15.0], [135.0, 15.0]],
                depth: 10.0,
                peck_depth: Some(3.0),
                retract_z: Some(2.0),
            },
            CamOperation::Profile {
                name: "link_outline".into(),
                contour: vec![[0.0, 0.0], [150.0, 0.0], [150.0, 30.0], [0.0, 30.0]],
                depth: 10.0,
                side: ProfileSide::Outside,
                tabs: Some(HoldingTabs {
                    count: 4,
                    width: 6.0,
                    height: 2.0,
                }),
                climb_milling: true,
            },
        ],
    };
    let cam = generate_cam_toolpaths(&cam_spec)?;

    // 4. STEP AP242 PMI export & round-trip for the link bearing bores (H7/g6)
    let pmi = vec![
        PmiAnnotation::Datum {
            label: "A".into(),
            description: "Link bottom face".into(),
        },
        PmiAnnotation::LinearDimension {
            name: "JOINT_CENTER_DIST".into(),
            nominal_mm: 150.0,
            upper_tol_mm: 0.025,
            lower_tol_mm: -0.025,
            iso_fit: None,
        },
        PmiAnnotation::LinearDimension {
            name: "BEARING_BORE".into(),
            nominal_mm: 12.0,
            upper_tol_mm: 0.018,
            lower_tol_mm: 0.0,
            iso_fit: Some("H7/g6".into()),
        },
    ];
    let pmi_rt = verify_step_pmi_roundtrip(&link_mesh, "ROBOT_LINK_150", &pmi, 1e-4)?;

    let ok = ik.converged
        && ik.position_error < 1e-5
        && stress.passes_yield
        && cam.zero_gouge_verified
        && pmi_rt.geometry.conserved
        && pmi_rt.pmi_exact_match;

    Ok((
        ok,
        format!(
            "ik_err={:.2e}mm SF={:.2} cam_gouge={:.4}mm pmi_exact={}",
            ik.position_error, stress.safety_factor_yield, cam.max_gouge_mm, pmi_rt.pmi_exact_match
        ),
    ))
}

fn eval_bench_pass7_mechanical_pipeline_fixture(
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let t0 = Instant::now();
    let fb = FourBarLinkage {
        ground: 100.0,
        crank: 30.0,
        coupler: 80.0,
        rocker: 70.0,
        coupler_point: Some([40.0, 20.0]),
        assembly_mode: FourBarAssemblyMode::Open,
    };
    let fb_rep = fb.trace_coupler_curve(0.0, 360.0, 181, 10.0)?;
    let t_fb = t0.elapsed().as_micros();

    let t1 = Instant::now();
    let g1 = InvoluteGearSpec {
        module_mm: 2.0,
        teeth: 16,
        pressure_angle_deg: 20.0,
        face_width_mm: 10.0,
        helix_angle_deg: 0.0,
        profile_shift: 0.0,
        bore_diameter_mm: 10.0,
        backlash_mm: 0.05,
        flank_points: 5,
    };
    let g2 = InvoluteGearSpec {
        module_mm: 2.0,
        teeth: 32,
        pressure_angle_deg: 20.0,
        face_width_mm: 10.0,
        helix_angle_deg: 0.0,
        profile_shift: 0.0,
        bore_diameter_mm: 14.0,
        backlash_mm: 0.05,
        flank_points: 5,
    };
    let (pair_rep, _, _) = analyze_gear_mesh_pair(&g1, &g2)?;
    let brg = make_din625_ball_bearing(&Din625BearingSpec {
        designation: "6204".into(),
        bore_diameter_mm: None,
        outer_diameter_mm: None,
        width_mm: None,
        ball_count: None,
        segments: 24,
    })?;
    let t_std = t1.elapsed().as_micros();

    let t2 = Instant::now();
    let mc_rep = analyze_tolerance_stack_1d(&ToleranceChainSpec {
        name: "bench_stack".into(),
        contributors: vec![
            ToleranceContributor {
                name: "housing".into(),
                nominal: 60.0,
                upper_dev: 0.08,
                lower_dev: -0.08,
                sensitivity: 1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "shaft".into(),
                nominal: 59.0,
                upper_dev: 0.05,
                lower_dev: -0.05,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Uniform,
            },
        ],
        spec_min: Some(0.5),
        spec_max: Some(1.5),
        monte_carlo_samples: 10_000,
        seed: 42,
        ..ToleranceChainSpec::default()
    })?;
    let fit = calculate_iso286_fit(20.0, "H7/g6")?;
    let t_tol = t2.elapsed().as_micros();

    let t3 = Instant::now();
    let solid = make_box(30.0, 20.0, 15.0, false);
    let pmi = vec![
        PmiAnnotation::Datum {
            label: "A".into(),
            description: "Primary face".into(),
        },
        PmiAnnotation::LinearDimension {
            name: "DIA_20".into(),
            nominal_mm: 20.0,
            upper_tol_mm: fit.hole_es_um * 1e-3,
            lower_tol_mm: fit.hole_ei_um * 1e-3,
            iso_fit: Some("H7/g6".into()),
        },
    ];
    let pmi_rt = verify_step_pmi_roundtrip(&solid, "BENCH_PMI", &pmi, 1e-4)?;
    let t_pmi = t3.elapsed().as_micros();

    let ok = fb_rep.valid_poses == 181
        && pair_rep.mesh_valid
        && brg.metrics.internal_collision_free
        && mc_rep.mc_samples == 10_000
        && pmi_rt.pmi_exact_match;

    Ok((
        ok,
        format!(
            "fourbar181={t_fb}us gearpair+6204={t_std}us mc10k+iso286={t_tol}us step_pmi_rt={t_pmi}us"
        ),
    ))
}

fn eval_fixture(fixture: serde_json::Value) -> Result<(bool, String), Box<dyn std::error::Error>> {
    match fixture.get("kind").and_then(serde_json::Value::as_str) {
        Some("document") => eval_document_fixture(&fixture),
        Some("sketch") => eval_sketch_fixture(&fixture),
        Some("dag_incremental") => eval_dag_incremental_fixture(&fixture),
        Some("io_roundtrip") => eval_io_roundtrip_fixture(&fixture),
        Some("dag_50_feature_bench") => eval_50_feature_bench_fixture(&fixture),
        Some("step_brep") => eval_step_brep_fixture(&fixture),
        Some("step_roundtrip") => eval_step_roundtrip_fixture(&fixture),
        Some("fcstd_roundtrip") => eval_fcstd_roundtrip_fixture(&fixture),
        Some("fcstd_native_xml") => eval_fcstd_native_xml_fixture(&fixture),
        Some("drawing_svg") => eval_drawing_svg_fixture(&fixture),
        Some("drawing_dxf") => eval_drawing_dxf_fixture(&fixture),
        Some("dag_100_feature_parallel_bench") => eval_100_feature_parallel_bench_fixture(&fixture),
        Some("nurbs_eval") => eval_nurbs_eval_fixture(&fixture),
        Some("assembly_check") => eval_assembly_check_fixture(&fixture),
        Some("mass_properties") => eval_mass_properties_fixture(&fixture),
        Some("mesh_repair") => eval_mesh_repair_fixture(&fixture),
        Some("security_step_guard") => eval_security_step_guard_fixture(&fixture),
        Some("security_fcstd_guard") => eval_security_fcstd_guard_fixture(&fixture),
        Some("spreadsheet_incremental") => eval_spreadsheet_incremental_fixture(&fixture),
        Some("dxf_import_3d") => eval_dxf_import_3d_fixture(&fixture),
        Some("gltf_glb_roundtrip") => eval_gltf_glb_roundtrip_fixture(&fixture),
        Some("threemf_roundtrip") => eval_threemf_roundtrip_fixture(&fixture),
        Some("step_multisurface") => eval_step_multisurface_fixture(&fixture),
        Some("security_pass4_guards") => eval_security_pass4_guards_fixture(&fixture),
        Some("bench_50_mechanical_assembly") => eval_bench_50_mechanical_assembly_fixture(&fixture),
        Some("hlr_drawing") => eval_hlr_drawing_fixture(&fixture),
        Some("sheetmetal") => eval_sheetmetal_fixture(&fixture),
        Some("slicer_gcode") => eval_slicer_gcode_fixture(&fixture),
        Some("structural_section") => eval_structural_section_fixture(&fixture),
        Some("security_pass5_edges") => eval_security_pass5_edges_fixture(),
        Some("e2e_manufacturing_pipeline") => eval_e2e_manufacturing_pipeline_fixture(&fixture),
        Some("bench_manufacturing_pipeline") => eval_bench_manufacturing_pipeline_fixture(&fixture),
        Some("cam_cnc") => eval_cam_cnc_fixture(&fixture),
        Some("cam_mesh_auto") => eval_cam_mesh_auto_fixture(&fixture),
        Some("beam_stress") => eval_beam_stress_fixture(&fixture),
        Some("beam_stress_materials") => eval_beam_stress_materials_fixture(&fixture),
        Some("assembly_bom") => eval_assembly_bom_fixture(&fixture),
        Some("assembly_explode") => eval_assembly_explode_fixture(&fixture),
        Some("mesh_subdivide") => eval_mesh_subdivide_fixture(&fixture),
        Some("mesh_decimate") => eval_mesh_decimate_fixture(&fixture),
        Some("security_pass6_edges") => eval_security_pass6_edges_fixture(),
        Some("e2e_bracket_cad_cae_cam") => eval_e2e_bracket_cad_cae_cam_fixture(&fixture),
        Some("e2e_assembly_bom_stress_mesh") => eval_e2e_assembly_bom_stress_mesh_fixture(&fixture),
        Some("bench_cad_cae_cam_pipeline") => eval_bench_cad_cae_cam_pipeline_fixture(),
        Some("kin_fourbar") => eval_kin_fourbar_fixture(&fixture),
        Some("kin_fourbar_classes") => eval_kin_fourbar_classes_fixture(&fixture),
        Some("kin_slider_crank") => eval_kin_slider_crank_fixture(&fixture),
        Some("kin_gear_train_planetary") => eval_kin_gear_train_planetary_fixture(&fixture),
        Some("kin_arm_fk_ik") => eval_kin_arm_fk_ik_fixture(&fixture),
        Some("std_gear_single") => eval_std_gear_single_fixture(&fixture),
        Some("std_gear_pair") => eval_std_gear_pair_fixture(&fixture),
        Some("std_iso_bolt") => eval_std_iso_bolt_fixture(&fixture),
        Some("std_iso_nut_washer") => eval_std_iso_nut_washer_fixture(&fixture),
        Some("std_din625_bearing") => eval_std_din625_bearing_fixture(&fixture),
        Some("std_fastener_bearing_assembly") => {
            eval_std_fastener_bearing_assembly_fixture(&fixture)
        }
        Some("tol_stackup_1d") => eval_tol_stackup_1d_fixture(&fixture),
        Some("tol_stackup_3d") => eval_tol_stackup_3d_fixture(&fixture),
        Some("tol_iso286_fits") => eval_tol_iso286_fits_fixture(&fixture),
        Some("step_ap242_pmi_roundtrip") => eval_step_ap242_pmi_roundtrip_fixture(&fixture),
        Some("security_pass7_edges") => eval_security_pass7_edges_fixture(),
        Some("e2e_gearbox_standards_kinematics_pmi") => {
            eval_e2e_gearbox_standards_kinematics_pmi_fixture()
        }
        Some("e2e_robot_arm_ik_stress_cam") => eval_e2e_robot_arm_ik_stress_cam_fixture(),
        Some("bench_pass7_mechanical_pipeline") => eval_bench_pass7_mechanical_pipeline_fixture(),
        Some("fea_truss_exact") => pass8::eval_fea_truss_exact(),
        Some("fea_pratt_bridge") => pass8::eval_fea_pratt_bridge(),
        Some("fea_warren_truss") => pass8::eval_fea_warren_truss(),
        Some("fea_indeterminate_3bar") => pass8::eval_fea_indeterminate_3bar(),
        Some("fea_3d_tripod") => pass8::eval_fea_3d_tripod(),
        Some("fea_2d_portal_frame") => pass8::eval_fea_2d_portal_frame(),
        Some("fea_3d_cantilever_frame") => pass8::eval_fea_3d_cantilever_frame(),
        Some("fea_security_edges") => pass8::eval_fea_security_edges(),
        Some("thermal_composite_wall") => pass8::eval_thermal_composite_wall(),
        Some("thermal_cylindrical_pipe") => pass8::eval_thermal_cylindrical_pipe(),
        Some("thermal_fin_heatsink") => pass8::eval_thermal_fin_heatsink(),
        Some("thermal_2d_laplace") => pass8::eval_thermal_2d_laplace(),
        Some("thermal_2d_convective_neumann") => pass8::eval_thermal_2d_convective_neumann(),
        Some("thermal_3d_block") => pass8::eval_thermal_3d_block(),
        Some("thermal_security_edges") => pass8::eval_thermal_security_edges(),
        Some("arch_mitered_room") => pass8::eval_arch_mitered_room(),
        Some("arch_lshape_floorplan") => pass8::eval_arch_lshape_floorplan(),
        Some("arch_stairs_slab") => pass8::eval_arch_stairs_slab(),
        Some("arch_roof_truss") => pass8::eval_arch_roof_truss(),
        Some("arch_full_house_export") => pass8::eval_arch_full_house_export(),
        Some("arch_security_edges") => pass8::eval_arch_security_edges(),
        Some("iges_basic_entities") => pass8::eval_iges_basic_entities(),
        Some("iges_nurbs_126") => pass8::eval_iges_nurbs_126(),
        Some("iges_transform_124") => pass8::eval_iges_transform_124(),
        Some("iges_roundtrip") => pass8::eval_iges_roundtrip(),
        Some("iges_security_edges") => pass8::eval_iges_security_edges(),
        Some("e2e_arch_truss_to_fea") => pass8::eval_e2e_arch_truss_to_fea(),
        Some("e2e_arch_thermal_iges") => pass8::eval_e2e_arch_thermal_iges(),
        Some("bench_pass8_pipeline") => pass8::eval_bench_pass8_pipeline(),
        Some("modal_sdof_2dof_exact") => pass9::eval_modal_sdof_2dof_exact(),
        Some("modal_5dof_chain_orthogonality") => pass9::eval_modal_5dof_chain_orthogonality(),
        Some("modal_cantilever_analytical") => pass9::eval_modal_cantilever_analytical(),
        Some("modal_simply_supported_harmonics") => pass9::eval_modal_simply_supported_harmonics(),
        Some("modal_fixed_fixed_pinned") => pass9::eval_modal_fixed_fixed_pinned(),
        Some("modal_free_free_rigid_modes") => pass9::eval_modal_free_free_rigid_modes(),
        Some("modal_cantilever_tip_mass") => pass9::eval_modal_cantilever_tip_mass(),
        Some("modal_fea_frame_and_truss") => pass9::eval_modal_fea_frame_and_truss(),
        Some("piping_laminar_poiseuille") => pass9::eval_piping_laminar_poiseuille(),
        Some("piping_turbulent_colebrook") => pass9::eval_piping_turbulent_colebrook(),
        Some("piping_roughness_sweep") => pass9::eval_piping_roughness_sweep(),
        Some("piping_3d_elbows_valves_minor") => pass9::eval_piping_3d_elbows_valves_minor(),
        Some("piping_elevation_pump_power") => pass9::eval_piping_elevation_pump_power(),
        Some("piping_parallel_two_branch") => pass9::eval_piping_parallel_two_branch(),
        Some("piping_series_reducer") => pass9::eval_piping_series_reducer(),
        Some("piping_mesh_volume_glb_step") => pass9::eval_piping_mesh_volume_glb_step(),
        Some("nest_exact_tiling_100pct") => pass9::eval_nest_exact_tiling_100pct(),
        Some("nest_kerf_and_margin") => pass9::eval_nest_kerf_and_margin(),
        Some("nest_rotation_unlocks_fit") => pass9::eval_nest_rotation_unlocks_fit(),
        Some("nest_multi_sheet_batch") => pass9::eval_nest_multi_sheet_batch(),
        Some("nest_non_rectangular_polygons") => pass9::eval_nest_non_rectangular_polygons(),
        Some("nest_svg_dxf_roundtrip") => pass9::eval_nest_svg_dxf_roundtrip(),
        Some("nest_from_dxf_and_heuristics") => pass9::eval_nest_from_dxf_and_heuristics(),
        Some("modal_security_edges") => pass9::eval_modal_security_edges(),
        Some("piping_security_edges") => pass9::eval_piping_security_edges(),
        Some("nest_security_edges") => pass9::eval_nest_security_edges(),
        Some("e2e_sheetmetal_unfold_nest_dxf") => pass9::eval_e2e_sheetmetal_unfold_nest_dxf(),
        Some("e2e_frame_fea_modal_step_bom") => pass9::eval_e2e_frame_fea_modal_step_bom(),
        Some("e2e_piping_thermal_glb") => pass9::eval_e2e_piping_thermal_glb(),
        Some("bench_pass9_pipeline") => pass9::eval_bench_pass9_pipeline(),
        Some("frame3d_stiffness_symmetry") => pass10::eval_frame3d_stiffness_symmetry(),
        Some("frame3d_cantilever_exact") => pass10::eval_frame3d_cantilever_exact(),
        Some("frame3d_simply_supported_udl") => pass10::eval_frame3d_simply_supported_udl(),
        Some("frame3d_fixed_fixed_udl_point") => pass10::eval_frame3d_fixed_fixed_udl_point(),
        Some("frame3d_torsion_axial_shaft") => pass10::eval_frame3d_torsion_axial_shaft(),
        Some("frame3d_oblique_invariance") => pass10::eval_frame3d_oblique_invariance(),
        Some("frame3d_portal_frame") => pass10::eval_frame3d_portal_frame(),
        Some("frame3d_space_table") => pass10::eval_frame3d_space_table(),
        Some("frame3d_two_span_continuous") => pass10::eval_frame3d_two_span_continuous(),
        Some("frame3d_settlement_and_moment") => pass10::eval_frame3d_settlement_and_moment(),
        Some("enclosure_basic_watertight") => pass10::eval_enclosure_basic_watertight(),
        Some("enclosure_flanges_holes_vents") => pass10::eval_enclosure_flanges_holes_vents(),
        Some("enclosure_batch_nesting") => pass10::eval_enclosure_batch_nesting(),
        Some("enclosure_kfactor_step_roundtrip") => pass10::eval_enclosure_kfactor_step_roundtrip(),
        Some("enclosure_compact_vents_only") => pass10::eval_enclosure_compact_vents_only(),
        Some("geartrain_two_stage_spur") => pass10::eval_geartrain_two_stage_spur(),
        Some("geartrain_helical_overlap") => pass10::eval_geartrain_helical_overlap(),
        Some("geartrain_bevel_90deg") => pass10::eval_geartrain_bevel_90deg(),
        Some("geartrain_three_stage_hybrid") => pass10::eval_geartrain_three_stage_hybrid(),
        Some("geartrain_lewis_and_contact_check") => {
            pass10::eval_geartrain_lewis_and_contact_check()
        }
        Some("geartrain_step_ap242_power") => pass10::eval_geartrain_step_ap242_power(),
        Some("step_ap242_cylinder_cone_stress") => pass10::eval_step_ap242_cylinder_cone_stress(),
        Some("step_ap242_sphere_torus_stress") => pass10::eval_step_ap242_sphere_torus_stress(),
        Some("step_ap242_bspline_surface_stress") => {
            pass10::eval_step_ap242_bspline_surface_stress()
        }
        Some("step_ap242_mixed_pmi_stress") => pass10::eval_step_ap242_mixed_pmi_stress(),
        Some("frame3d_security_edges") => pass10::eval_frame3d_security_edges(),
        Some("enclosure_security_edges") => pass10::eval_enclosure_security_edges(),
        Some("geartrain_security_edges") => pass10::eval_geartrain_security_edges(),
        Some("e2e_skid_enclosure_geartrain") => pass10::eval_e2e_skid_enclosure_geartrain(),
        Some("bench_pass10_pipeline") => pass10::eval_bench_pass10_pipeline(),
        Some("plane_fea_cst_stiffness_symmetry") => pass11::eval_plane_fea_cst_stiffness_symmetry(),
        Some("plane_fea_uniaxial_tension_patch") => pass11::eval_plane_fea_uniaxial_tension_patch(),
        Some("plane_fea_plane_strain_vs_stress") => pass11::eval_plane_fea_plane_strain_vs_stress(),
        Some("plane_fea_pure_shear_patch") => pass11::eval_plane_fea_pure_shear_patch(),
        Some("plane_fea_cantilever_convergence") => pass11::eval_plane_fea_cantilever_convergence(),
        Some("plane_fea_plate_with_hole_kt") => pass11::eval_plane_fea_plate_with_hole_kt(),
        Some("plane_fea_quarter_hole_kirsch") => pass11::eval_plane_fea_quarter_hole_kirsch(),
        Some("plane_fea_notched_plate_kt") => pass11::eval_plane_fea_notched_plate_kt(),
        Some("plane_fea_biaxial_prescribed_clapeyron") => {
            pass11::eval_plane_fea_biaxial_prescribed_clapeyron()
        }
        Some("plane_fea_svg_contour_export") => pass11::eval_plane_fea_svg_contour_export(),
        Some("plane_fea_custom_unstructured_yield") => {
            pass11::eval_plane_fea_custom_unstructured_yield()
        }
        Some("spring_compression_wahl_rate_exact") => {
            pass11::eval_spring_compression_wahl_rate_exact()
        }
        Some("spring_buckling_slenderness") => pass11::eval_spring_buckling_slenderness(),
        Some("spring_fatigue_goodman") => pass11::eval_spring_fatigue_goodman(),
        Some("spring_compression_3d_stl_step") => pass11::eval_spring_compression_3d_stl_step(),
        Some("spring_torsion_exact") => pass11::eval_spring_torsion_exact(),
        Some("spring_torsion_3d_legs_glb") => pass11::eval_spring_torsion_3d_legs_glb(),
        Some("spring_scaling_laws") => pass11::eval_spring_scaling_laws(),
        Some("spring_clash_and_yield_flags") => pass11::eval_spring_clash_and_yield_flags(),
        Some("flange_asme_preload_separation_exact") => {
            pass11::eval_flange_asme_preload_separation_exact()
        }
        Some("flange_pressure_sweep_separation") => pass11::eval_flange_pressure_sweep_separation(),
        Some("flange_shear_torque_bending_vm") => pass11::eval_flange_shear_torque_bending_vm(),
        Some("flange_gasket_seating_and_crush") => pass11::eval_flange_gasket_seating_and_crush(),
        Some("flange_3d_watertight_euler_volume") => {
            pass11::eval_flange_3d_watertight_euler_volume()
        }
        Some("flange_3d_raised_hub_step_glb") => pass11::eval_flange_3d_raised_hub_step_glb(),
        Some("flange_bolt_count_scaling") => pass11::eval_flange_bolt_count_scaling(),
        Some("plane_fea_security_edges") => pass11::eval_plane_fea_security_edges(),
        Some("spring_security_edges") => pass11::eval_spring_security_edges(),
        Some("flange_security_edges") => pass11::eval_flange_security_edges(),
        Some("e2e_valve_flange_spring_plate_fea") => {
            pass11::eval_e2e_valve_flange_spring_plate_fea()
        }
        Some("e2e_torsion_spring_flange_notched_fea") => {
            pass11::eval_e2e_torsion_spring_flange_notched_fea()
        }
        Some("bench_pass11_pipeline") => pass11::eval_bench_pass11_pipeline(),
        Some("cam_cycloidal_svaj_exact") => pass12::eval_cam_cycloidal_svaj_exact(),
        Some("cam_shm_vs_cycloidal") => pass12::eval_cam_shm_vs_cycloidal(),
        Some("cam_poly345_exact") => pass12::eval_cam_poly345_exact(),
        Some("cam_poly4567_exact_c3") => pass12::eval_cam_poly4567_exact_c3(),
        Some("cam_pressure_angle_and_offset") => pass12::eval_cam_pressure_angle_and_offset(),
        Some("cam_curvature_undercut_check") => pass12::eval_cam_curvature_undercut_check(),
        Some("cam_flat_faced_follower") => pass12::eval_cam_flat_faced_follower(),
        Some("cam_3d_stl_step_roundtrip") => pass12::eval_cam_3d_stl_step_roundtrip(),
        Some("cam_dxf_svg_roundtrip") => pass12::eval_cam_dxf_svg_roundtrip(),
        Some("cam_multi_segment_double_lift") => pass12::eval_cam_multi_segment_double_lift(),
        Some("cam_knife_vs_roller_offset_invariance") => {
            pass12::eval_cam_knife_vs_roller_offset_invariance()
        }
        Some("cam_rpm_dynamic_scaling") => pass12::eval_cam_rpm_dynamic_scaling(),
        Some("tol_1d_100k_xoshiro_normal") => pass12::eval_tol_1d_100k_xoshiro_normal(),
        Some("tol_1d_100k_pcg64_mixed") => pass12::eval_tol_1d_100k_pcg64_mixed(),
        Some("tol_modified_rss_sweep") => pass12::eval_tol_modified_rss_sweep(),
        Some("tol_erfc_six_sigma_dpmo") => pass12::eval_tol_erfc_six_sigma_dpmo(),
        Some("tol_sensitivity_pareto_ranking") => pass12::eval_tol_sensitivity_pareto_ranking(),
        Some("tol_3d_100k_radial_ranking") => pass12::eval_tol_3d_100k_radial_ranking(),
        Some("tol_asymmetric_mean_shift") => pass12::eval_tol_asymmetric_mean_shift(),
        Some("tol_one_sided_spec_limits") => pass12::eval_tol_one_sided_spec_limits(),
        Some("tol_zero_tolerance_datum_edge") => pass12::eval_tol_zero_tolerance_datum_edge(),
        Some("repair_noisy_soup_order_invariance") => {
            pass12::eval_repair_noisy_soup_order_invariance()
        }
        Some("repair_degenerates_duplicates_fins") => {
            pass12::eval_repair_degenerates_duplicates_fins()
        }
        Some("repair_bfs_scrambled_and_translated") => {
            pass12::eval_repair_bfs_scrambled_and_translated()
        }
        Some("repair_tri_and_quad_holes") => pass12::eval_repair_tri_and_quad_holes(),
        Some("repair_multi_hole_and_folded_corner") => {
            pass12::eval_repair_multi_hole_and_folded_corner()
        }
        Some("repair_cylinder_missing_endcap") => pass12::eval_repair_cylinder_missing_endcap(),
        Some("repair_concave_l_shape_hole") => pass12::eval_repair_concave_l_shape_hole(),
        Some("repair_genus1_and_multi_shell") => pass12::eval_repair_genus1_and_multi_shell(),
        Some("repair_full_chaos_stl_step_roundtrip") => {
            pass12::eval_repair_full_chaos_stl_step_roundtrip()
        }
        Some("cam_security_edges") => pass12::eval_cam_security_edges(),
        Some("tol_security_edges") => pass12::eval_tol_security_edges(),
        Some("repair_security_edges") => pass12::eval_repair_security_edges(),
        Some("e2e_cam_to_tolerance_stack") => pass12::eval_e2e_cam_to_tolerance_stack(),
        Some("e2e_cam_repair_to_cnc_gcode") => pass12::eval_e2e_cam_repair_to_cnc_gcode(),
        Some("bench_pass12_pipeline") => pass12::eval_bench_pass12_pipeline(),
        Some("clt_orthotropic_q_qbar_invariants") => {
            pass13::eval_clt_orthotropic_q_qbar_invariants()
        }
        Some("clt_quasi_iso_symmetric_b_zero") => pass13::eval_clt_quasi_iso_symmetric_b_zero(),
        Some("clt_unsymmetric_crossply_b_coupling") => {
            pass13::eval_clt_unsymmetric_crossply_b_coupling()
        }
        Some("clt_angle_ply_balanced_vs_unbalanced") => {
            pass13::eval_clt_angle_ply_balanced_vs_unbalanced()
        }
        Some("clt_pure_bending_clapeyron") => pass13::eval_clt_pure_bending_clapeyron(),
        Some("clt_uniaxial_fpf_exact") => pass13::eval_clt_uniaxial_fpf_exact(),
        Some("clt_off_axis_combined_fpf") => pass13::eval_clt_off_axis_combined_fpf(),
        Some("clt_isotropic_von_mises") => pass13::eval_clt_isotropic_von_mises(),
        Some("clt_layup_parser_presets") => pass13::eval_clt_layup_parser_presets(),
        Some("clt_thermal_residual_warping") => pass13::eval_clt_thermal_residual_warping(),
        Some("scam_scallop_exact_inverse") => pass13::eval_scam_scallop_exact_inverse(),
        Some("scam_dome_raster_gcode") => pass13::eval_scam_dome_raster_gcode(),
        Some("scam_dome_waterline_const_z") => pass13::eval_scam_dome_waterline_const_z(),
        Some("scam_concave_fillet_zero_gouge") => pass13::eval_scam_concave_fillet_zero_gouge(),
        Some("scam_saddle_raster_waterline") => pass13::eval_scam_saddle_raster_waterline(),
        Some("scam_naca2412_wing_finishing") => pass13::eval_scam_naca2412_wing_finishing(),
        Some("scam_bspline_nurbs_finishing") => pass13::eval_scam_bspline_nurbs_finishing(),
        Some("scam_gouge_verifier_detection") => pass13::eval_scam_gouge_verifier_detection(),
        Some("scam_zigzag_vs_oneway_fanuc") => pass13::eval_scam_zigzag_vs_oneway_fanuc(),
        Some("scam_stepover_convergence") => pass13::eval_scam_stepover_convergence(),
        Some("drive_planetary_fixed_ring_3d") => pass13::eval_drive_planetary_fixed_ring_3d(),
        Some("drive_planetary_all_six_modes") => pass13::eval_drive_planetary_all_six_modes(),
        Some("drive_planetary_phasing_clearance") => {
            pass13::eval_drive_planetary_phasing_clearance()
        }
        Some("drive_planetary_4_5_planets") => pass13::eval_drive_planetary_4_5_planets(),
        Some("drive_vbelt_exact_tensions") => pass13::eval_drive_vbelt_exact_tensions(),
        Some("drive_vbelt_pitch_length_inverse") => pass13::eval_drive_vbelt_pitch_length_inverse(),
        Some("drive_timing_belt_htd5m") => pass13::eval_drive_timing_belt_htd5m(),
        Some("drive_vbelt_vs_flat_wedge") => pass13::eval_drive_vbelt_vs_flat_wedge(),
        Some("drive_vbelt_centrifugal_optimum") => pass13::eval_drive_vbelt_centrifugal_optimum(),
        Some("drive_3d_stl_step_roundtrip") => pass13::eval_drive_3d_stl_step_roundtrip(),
        Some("laminate_security_edges") => pass13::eval_laminate_security_edges(),
        Some("surface_cam_security_edges") => pass13::eval_surface_cam_security_edges(),
        Some("drives_security_edges") => pass13::eval_drives_security_edges(),
        Some("e2e_aerospace_wing_clt_cam_drive") => pass13::eval_e2e_aerospace_wing_clt_cam_drive(),
        Some("bench_pass13_pipeline") => pass13::eval_bench_pass13_pipeline(),
        _ => eval_legacy_fixture(&fixture),
    }
}

fn run_verify(
    strict: bool,
    live_oracle: bool,
    write_artifacts: bool,
) -> Result<ParityReport, Box<dyn std::error::Error>> {
    let manifest_path = PathBuf::from("parity/manifest.json");
    let manifest: Manifest = serde_json::from_str(&fs::read_to_string(&manifest_path)?)?;
    let mut results = Vec::new();
    let mut passed = 0usize;
    let mut total_elapsed_us = 0u128;

    for c in &manifest.cases {
        let fixture_str = fs::read_to_string(PathBuf::from("parity").join(&c.fixture))?;
        let fixture: serde_json::Value = serde_json::from_str(&fixture_str)?;
        let t0 = Instant::now();
        let (ok, detail) = eval_fixture(fixture)?;
        let elapsed_us = t0.elapsed().as_micros();
        total_elapsed_us += elapsed_us;
        if ok {
            passed += 1;
        }
        results.push(CaseReport {
            id: c.id.clone(),
            category: c.category.clone(),
            description: c.description.clone(),
            passed: ok,
            elapsed_us,
            detail,
        });
    }

    let total = results.len();
    let pass_rate_pct = if total == 0 {
        100.0
    } else {
        (passed as f64) * 100.0 / (total as f64)
    };
    let report = ParityReport {
        repo: manifest.repo.clone(),
        upstream: manifest.upstream.clone(),
        passed,
        total,
        pass_rate_pct,
        live_oracle,
        total_elapsed_us,
        cases: results,
    };

    if write_artifacts {
        fs::write(
            "parity/parity-report.json",
            serde_json::to_string_pretty(&report)?,
        )?;

        // Category breakdown (deterministic order via BTreeMap)
        let mut by_cat: BTreeMap<&str, (usize, usize)> = BTreeMap::new();
        for c in &report.cases {
            let entry = by_cat.entry(&c.category).or_insert((0, 0));
            if c.passed {
                entry.0 += 1;
            }
            entry.1 += 1;
        }

        let mut md = format!(
            "# Parity Scoreboard — {}\n\nUpstream target: `{}`\n\n**Recorded Corpus Score:** `{}/{}` ({:.1}%) — Total eval time: `{:.2} ms`\n\n### Category Summary\n\n| Category | Passed | Total |\n|---|---:|---:|\n",
            report.repo,
            report.upstream,
            report.passed,
            report.total,
            report.pass_rate_pct,
            (report.total_elapsed_us as f64) / 1000.0
        );
        for (cat, (p, t)) in &by_cat {
            md.push_str(&format!("| `{cat}` | {p} | {t} |\n"));
        }

        md.push_str(
            "\n### Fixture Results\n\n| Case | Category | Status | Time (us) | Detail |\n|---|---|---|---:|---|\n",
        );
        for c in &report.cases {
            let icon = if c.passed { "PASS" } else { "FAIL" };
            md.push_str(&format!(
                "| `{}` | `{}` | {icon} | {} | {} |\n",
                c.id,
                c.category,
                c.elapsed_us,
                c.detail.replace('|', "\\|")
            ));
        }
        fs::write("PARITY.md", md)?;
        println!(
            "Parity: {}/{} ({:.1}%) in {:.2} ms",
            report.passed,
            report.total,
            report.pass_rate_pct,
            (report.total_elapsed_us as f64) / 1000.0
        );
    }

    if strict && passed != total {
        for c in &report.cases {
            if !c.passed {
                eprintln!("FAIL `{}`: {}", c.id, c.detail);
            }
        }
        return Err(format!("parity gate failed: {}/{}", passed, total).into());
    }
    Ok(report)
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let cli = Cli::parse();
    match cli.command {
        Command::Verify {
            strict,
            live_oracle,
        } => {
            run_verify(strict, live_oracle, true)?;
            Ok(())
        }
        Command::Bench => {
            let iters = 20;
            let t0 = Instant::now();
            let mut last_total = 0usize;
            for _ in 0..iters {
                let rep = run_verify(true, false, false)?;
                last_total = rep.total;
            }
            let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
            println!(
                "{iters} full parity iterations ({last_total} fixtures each = {} total evals) completed in {:.2} ms ({:.2} ms/iter)",
                iters * last_total,
                elapsed_ms,
                elapsed_ms / (iters as f64)
            );
            Ok(())
        }
    }
}

#![forbid(unsafe_code)]

use clap::{Parser, Subcommand};
use freecad_rs_core::{
    analyze_mesh, diff_meshes, pad_polygon, parse_step_summary, read_obj, read_stl_auto, write_obj,
    write_step_summary, write_stl_ascii, write_stl_binary, Document, DocumentSpec, DofStatus,
    ExprValue, FeatureOp, MeshMetrics, Sketch2D,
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
            count: 2,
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

fn eval_fixture(fixture: serde_json::Value) -> Result<(bool, String), Box<dyn std::error::Error>> {
    match fixture.get("kind").and_then(serde_json::Value::as_str) {
        Some("document") => eval_document_fixture(&fixture),
        Some("sketch") => eval_sketch_fixture(&fixture),
        Some("dag_incremental") => eval_dag_incremental_fixture(&fixture),
        Some("io_roundtrip") => eval_io_roundtrip_fixture(&fixture),
        Some("dag_50_feature_bench") => eval_50_feature_bench_fixture(&fixture),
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

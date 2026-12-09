#![forbid(unsafe_code)]

use clap::{Parser, Subcommand};
use serde::{Deserialize, Serialize};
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
    description: String,
    fixture: String,
}

#[derive(Debug, Serialize)]
struct CaseReport {
    id: String,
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
    cases: Vec<CaseReport>,
}

fn eval_fixture(fixture: serde_json::Value) -> Result<(bool, String), Box<dyn std::error::Error>> {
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
    let m = freecad_rs_core::analyze_mesh(&mesh);
    let ok = if let Some(ev) = fixture
        .get("expected_volume")
        .and_then(serde_json::Value::as_f64)
    {
        (m.volume - ev).abs() < 1e-6 && m.euler_characteristic == 2
    } else {
        let approx = fixture["expected_volume_approx"].as_f64().unwrap_or(0.0);
        ((m.volume - approx).abs() / approx) < 0.01 && m.euler_characteristic == 2
    };
    Ok((
        ok,
        format!(
            "vol={:.3} area={:.3} euler={}",
            m.volume, m.surface_area, m.euler_characteristic
        ),
    ))
}

fn run_verify(strict: bool, live_oracle: bool) -> Result<(), Box<dyn std::error::Error>> {
    let manifest_path = PathBuf::from("parity/manifest.json");
    let manifest: Manifest = serde_json::from_str(&fs::read_to_string(&manifest_path)?)?;
    let mut results = Vec::new();
    let mut passed = 0usize;

    for c in &manifest.cases {
        let fixture_str = fs::read_to_string(PathBuf::from("parity").join(&c.fixture))?;
        let fixture: serde_json::Value = serde_json::from_str(&fixture_str)?;
        let t0 = Instant::now();
        let (ok, detail) = eval_fixture(fixture)?;
        let elapsed_us = t0.elapsed().as_micros();
        if ok {
            passed += 1;
        }
        results.push(CaseReport {
            id: c.id.clone(),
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
        cases: results,
    };

    fs::write(
        "parity/parity-report.json",
        serde_json::to_string_pretty(&report)?,
    )?;

    let mut md = format!(
        "# Parity Scoreboard — {}\n\nUpstream target: `{}`\n\n**Recorded Corpus Score:** `{}/{}` ({:.1}%)\n\n| Case | Status | Time (us) | Detail |\n|---|---|---:|---|\n",
        report.repo, report.upstream, report.passed, report.total, report.pass_rate_pct
    );
    for c in &report.cases {
        let icon = if c.passed { "PASS" } else { "FAIL" };
        md.push_str(&format!(
            "| `{}` | {icon} | {} | {} |\n",
            c.id,
            c.elapsed_us,
            c.detail.replace('|', "\\|")
        ));
    }
    fs::write("PARITY.md", md)?;
    println!(
        "Parity: {}/{} ({:.1}%)",
        report.passed, report.total, report.pass_rate_pct
    );

    if strict && passed != total {
        return Err(format!("parity gate failed: {}/{}", passed, total).into());
    }
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let cli = Cli::parse();
    match cli.command {
        Command::Verify {
            strict,
            live_oracle,
        } => run_verify(strict, live_oracle),
        Command::Bench => {
            let t0 = Instant::now();
            for _ in 0..100 {
                run_verify(true, false)?;
            }
            println!(
                "100 full parity iterations completed in {:.2} ms",
                t0.elapsed().as_secs_f64() * 1000.0
            );
            Ok(())
        }
    }
}

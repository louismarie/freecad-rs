#![forbid(unsafe_code)]

use clap::Parser;

#[derive(Debug, Parser)]
#[command(
    name = "freecad-rs",
    version,
    about = "Multi-threaded Rust parametric CAD kernel and STEP/STL geometry pipeline with FreeCAD parity verification."
)]
struct Cli {
    /// Print target upstream compatibility info
    #[arg(long)]
    info: bool,
}

fn main() {
    let cli = Cli::parse();
    if cli.info {
        println!(
            "freecad-rs targeting compatibility with FreeCAD/FreeCAD (C++/OpenCASCADE + Python)"
        );
    } else {
        println!("freecad-rs v0.1.0 — run `cargo run -p freecad_rs-parity -- verify` for the differential parity harness.");
    }
}

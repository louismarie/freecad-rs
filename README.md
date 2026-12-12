# freecad-rs — Parametric CAD and STEP/STL export in Rust

[![CI and parity checks](https://github.com/louismarie/freecad-rs/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/louismarie/freecad-rs/actions/workflows/ci.yml) · [CLI reference](REFERENCE.md) · [Compatibility report](PARITY.md) · [MIT license](LICENSE)

Turn a parametric model into a 3D part without opening a desktop CAD application. Build geometry from JSON or supported FreeCAD documents, inspect the mesh and export STL, STEP or GLB.

**Export a 261,120-triangle sphere in 23.81 ms** on a GitHub Actions runner. Median of nine runs with the release binary.

[![Parametric sphere to STL benchmark. 32 segments in 1.48 ms, 128 segments in 2.99 ms, 512 segments in 23.81 ms.](benchmarks/latency.svg)](benchmarks/samples.json)

## Build a mounting plate

With stable Rust and Cargo installed, run these commands in a POSIX shell.

```sh
git clone https://github.com/louismarie/freecad-rs.git
cd freecad-rs
cargo build --locked --release --bin freecad-rs
./target/release/freecad-rs build examples/plate.json -o target/plate.stl
```

The result is a 60 × 40 × 3 plate with 12 triangles. Change `thickness` in the input to regenerate it.

[Example inputs](examples/) · [More commands and examples](REFERENCE.md)

## Performance benchmark

The sphere has 512 longitudinal and 256 latitudinal segments at the largest size. The test checks the binary STL triangle count and file length after every export.

| Input | Median | Min–max |
|:---|---:|---:|
| 32 segments | 1.48 ms | 1.41–1.67 ms |
| 128 segments | 2.99 ms | 2.86–3.14 ms |
| 512 segments | 23.81 ms | 23.25–25.22 ms |

[GitHub Actions run](https://github.com/louismarie/freecad-rs/actions/runs/49000229897) · [Raw timings](benchmarks/samples.json) · [Benchmark script](scripts/benchmark.py) · [Source at measurement](https://github.com/louismarie/freecad-rs/tree/7b742c1572749432045240b69b75f078e216352b)

Measured on 2026-12-12 with Intel(R) Xeon(R) Platinum 8370C CPU @ 2.80GHz, Linux x86_64 and Rust 1.100.1. Each size gets one warm-up and nine timed processes. Elapsed time includes CLI startup, file I/O and output. Compilation, input generation and result checks happen outside the timer. Runner load and filesystem caching can affect results.

To repeat after building, use Python 3.9+ or [run the workflow](https://github.com/louismarie/freecad-rs/actions/workflows/benchmark.yml).

```sh
python3 scripts/benchmark.py
```

The script saves `samples.json` and `latency.svg` under `target/benchmark/`.

## Compatibility and limits

315 recorded cases exercise solids, geometry, file formats and engineering calculations. FreeCAD workbenches, Python macros and arbitrary FCStd feature histories fall outside this evidence.

[Browse test cases](parity/manifest.json) · [Read the results](PARITY.md) · [Verification script](scripts/verify-parity.sh)

This independent project has no affiliation with the upstream developers or trademark owners.

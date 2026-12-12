#!/usr/bin/env bash
set -euo pipefail

cargo build --locked --release -p freecad_rs-cli -p freecad_rs-parity
BIN="${CARGO_TARGET_DIR:-target}/release/freecad-rs"

echo "==> Benchmarking $BIN on parity fixtures"
"$BIN" --version
"${CARGO_TARGET_DIR:-target}/release/freecad_rs-parity" bench

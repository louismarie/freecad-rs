    # freecad-rs

    > **Independent clean-room Rust reimplementation targeting compatibility with FreeCAD/FreeCAD (C++/OpenCASCADE + Python).**
    > Not affiliated with or endorsed by the upstream project or trademark holders.

    Multi-threaded Rust parametric CAD kernel and STEP/STL geometry pipeline with FreeCAD parity verification.
    **Why:** FreeCAD's single-threaded recompute pipeline and legacy OpenCASCADE/Qt stack stall on large parametric assemblies.

    ---

    ## Copy-Paste Prompt to Accelerate Development (Claude Code / Codex / Gemini CLI / Antigravity / Cursor)

    Paste this prompt directly into your coding agent after cloning the repo to implement the next highest-impact feature and prove 100% parity automatically:

    ```text
    Clone and work on https://github.com/louismarie/freecad-rs.

    1. Read AGENTS.md, PARITY.md, and parity/manifest.json first.
    2. Run `./scripts/verify-parity.sh` to see the current parity score, failing/unimplemented cases, and stability checks.
    3. Pick the highest-priority unimplemented parity category from PARITY.md (or add real edge-case fixtures recorded from the upstream oracle: `freecadcmd script.py`).
    4. Implement the missing behavior in pure, idiomatic Rust inside `crates/freecad_rs-core` and wire it into `crates/freecad_rs-cli`:
       - Zero `unsafe` code, zero `.unwrap()`/`.expect()` in library code, deterministic outputs.
       - Add unit tests, proptest fuzz/property tests, and differential parity cases proving exact behavioral equivalence.
    5. Run `./scripts/verify-parity.sh` (which runs `cargo fmt --check`, `cargo clippy --workspace --all-targets -- -D warnings`, `cargo test --workspace`, the differential parity harness, and updates `PARITY.md`).
    6. Do not mark the task done until every gate passes with zero regressions. Open a PR with the before/after PARITY.md diff and benchmark numbers (`./scripts/bench.sh`).
    ```

    ---

    ## Parity & Stability Verification Harness

    Every feature in this repository is gated by a **differential parity harness** (`crates/freecad_rs-parity`) and **property-based stability tests** (`proptest`):

    - **Oracle:** Geometric parity oracle comparing exported meshes/solids (bounding box, signed volume, surface area, watertightness, Euler characteristic V-E+F=2, Hausdorff distance) against FreeCAD headless CLI
    - **Modes:**
      - `cargo run -p freecad_rs-parity -- verify` — runs the Rust engine against all recorded fixtures & invariants, regenerates `PARITY.md` and `parity/parity-report.json`.
      - `cargo run -p freecad_rs-parity -- verify --live-oracle` — runs both the upstream oracle and the Rust binary side-by-side and diffs outputs/side-effects directly.
      - `./scripts/verify-parity.sh` — full local & CI quality gate (`fmt`, `clippy -D warnings`, unit tests, `proptest` fuzzing, parity harness).
      - `./scripts/bench.sh` — reproducible latency and peak-RSS comparison against upstream.

    ### Parity Matrix Targets

    - [ ] 2D constraint-based sketch solver (coincident, horizontal, vertical, distance, radius, tangent, parallel, perpendicular)
- [ ] 3D feature operations: Extrude/Pad, Pocket, Revolve, Fillet, Chamfer, Boolean Union/Difference/Intersection
- [ ] Parametric DAG dependency graph with parallel topological recomputation
- [ ] File interchange parity: STL (ASCII + binary), OBJ, 3MF, STEP (AP214/AP242), `.FCStd` archive reader
- [ ] Geometric invariants: watertight manifold verification, positive signed volume, exact AABB, Euler characteristic
- [ ] Differential geometry gate against FreeCAD headless (`freecadcmd`) within tight epsilon tolerances

    See [PARITY.md](./PARITY.md) for the live auto-generated scoreboard.

    ## Workspace Layout

    ```text
    freecad-rs/
    ├── crates/
    │   ├── freecad_rs-core/     # Pure Rust engine + unit tests + proptest fuzzing
    │   ├── freecad_rs-cli/      # Drop-in CLI binary (`freecad-rs`)
    │   └── freecad_rs-parity/   # Differential oracle runner, normalizers, PARITY.md generator
    ├── parity/
    │   ├── manifest.json          # Fixture registry, categories, tolerances
    │   └── fixtures/              # Real inputs & golden oracle outputs
    ├── scripts/
    │   ├── verify-parity.sh       # Complete verification gate (used by CI & agents)
    │   └── bench.sh               # Upstream vs Rust performance & RSS benchmark
    ├── AGENTS.md                  # Rules & workflow for AI coding agents
    ├── PARITY.md                  # Auto-generated parity scoreboard
    └── .github/workflows/ci.yml   # Automated CI gate
    ```

    ## Quickstart

    ```bash
    cargo test --workspace
    ./scripts/verify-parity.sh
    ```

    ## License

    [MIT](./LICENSE)

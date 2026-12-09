# freecad-rs

> **Independent clean-room Rust reimplementation targeting compatibility with FreeCAD/FreeCAD (C++/OpenCASCADE + Python).**
> Not affiliated with or endorsed by the upstream project or trademark holders.

Pure-Rust parametric CAD DAG engine (with `std::thread::scope` parallel level execution), 2D constraint sketch solver, 3D feature/CSG kernel (Chamfer, Fillet, Loft, PolarPattern, Shell), ISO-10303-21 STEP AP214/AP242 B-Rep exporter/validator, `.FCStd` ZIP archive reader/writer, and 2D SVG/DXF R12 technical drawing projections with geometric parity verification.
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

## Capabilities (`v0.3.0`)

- **ISO-10303-21 STEP AP214 / AP242 B-Rep Exporter & Structural Validator** (`freecad_rs_core::step`):
  - Full topological B-Rep export (`MANIFOLD_SOLID_BREP` -> `CLOSED_SHELL` -> `ADVANCED_FACE` -> `FACE_OUTER_BOUND` -> `EDGE_LOOP` -> `ORIENTED_EDGE` -> `EDGE_CURVE` -> `VERTEX_POINT` -> `CARTESIAN_POINT`) supporting both AP214 (`AUTOMOTIVE_DESIGN`) and AP242 (`AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF`).
  - Structural parser & validator verifying zero dangling `#id` references, zero duplicate IDs, loop continuity, `CLOSED_SHELL` / `MANIFOLD_SOLID_BREP` integrity, and full round-trip mesh reconstruction & bounding-box/volume parity.
- **Native FreeCAD `.FCStd` ZIP Archive Reader & Writer** (`freecad_rs_core::fcstd`):
  - Pure-Rust deterministic ZIP read/write (`Document.xml`, `GuiDocument.xml`, optional embedded `PartShape.stl`) supporting `Part::Box`, `Part::Cylinder`, `Part::Sphere`, `Part::Cone`, `Part::Torus`, `Part::Cut`, `Part::Fuse`, `Part::Common`, `PartDesign::Pad`, `Sketcher::SketchObject`, `Part::Chamfer`, `Part::Fillet`, `Part::Loft`, `PartDesign::PolarPattern`, `Part::Thickness` (`Shell`), `Placement`, and `ExpressionEngine` links — loading directly into the parametric DAG for recomputation.
- **2D Parametric Sketch & Iterative Constraint Solver** (`freecad_rs_core::sketch`):
  - Entities: `Point`, `Line`, `Circle`, `Arc`, `Rectangle`.
  - Constraints: `Fixed`, `Coincident`, `Horizontal`, `Vertical`, `Distance`, `HorizontalDistance`, `VerticalDistance`, `Radius`, `EqualLength`, `Perpendicular`, `Parallel`, `Angle`, `Symmetric`, `Tangent` (line-circle/arc).
  - Damped Newton-Raphson / Levenberg-Marquardt solver with Gauss-Seidel saddle-escape fallback; reports convergence residual (`< 1e-9`), Jacobian rank, and degrees-of-freedom status (`FullyConstrained`, `UnderConstrained`, `OverConstrained`, `Conflicting`).
- **3D Feature, Engineering Modifiers & Exact BSP CSG Kernel** (`freecad_rs_core::primitives`, `freecad_rs_core::features`, `freecad_rs_core::csg`):
  - Primitives: `Box`, `Cylinder`, `Sphere`, `Cone`/Frustum, `Torus`.
  - Feature operations: `Pad` (concave/convex 2D polygon extrusion via ear-clipping), `Revolve` (full/partial axis-touching & off-axis profiles), `Chamfer` (vertical, top, bottom, and all-12-edge bevels with exact analytical volume), `Fillet` (smooth multi-segment vertical, cap, and all-12-edge Steiner Minkowski-sum blends), `Loft` (multi-section with phase alignment & vertex resampling), `Shell` / Hollow (open-top & closed wall-offset enclosures), `PolarPattern`, `LinearPattern`, `Mirror`, `Translate`, `Rotate`, `Scale`, `Compound`.
  - Mesh Boolean CSG (`Union`, `Cut`/Difference, `Common`/Intersection) using exact BSP plane-splitting with deterministic vertex welding and T-junction resolution so cuts and pockets remain watertight with accurate volumes and Euler characteristics.
- **2D Technical Drawing Projections (`SVG` + `DXF` R12)** (`freecad_rs_core::drawing`):
  - Orthographic `Top (XY)`, `Front (XZ)`, `Right (YZ)`, and `Isometric` projections with silhouette/crease edge extraction, depth-occluded hidden-line classification, dimension annotations, and structural SVG + AutoCAD DXF R12 (`AC1009`) validators.
- **Parallel Parametric Document DAG Engine** (`freecad_rs_core::dag`):
  - Deterministic topological wave scheduling (`topological_levels`), arithmetic parameter expressions (`+`, `-`, `*`, `/`, `^`, `sin`, `cos`, `tan`, `sqrt`, `abs`, `min`, `max`, `pi`, `e`, `tau`), node & parameter cycle detection, dirty-node incremental recomputation, and multi-threaded `std::thread::scope` parallel recompute (`recompute_parallel`).
- **Mesh I/O & Geometric Invariants** (`freecad_rs_core::io`, `freecad_rs_core::mesh`):
  - Binary STL, ASCII STL, Wavefront OBJ, and STEP summary writers & readers.
  - Exact geometric invariants checker: AABB min/max, signed & unsigned volume, surface area, watertightness, Euler characteristic `V - E + F`, and symmetric approximate Hausdorff distance.

## CLI Usage

```bash
# Build a parametric JSON or .FCStd model and export to STL, OBJ, STEP AP214/AP242, .FCStd, SVG, or DXF R12
freecad-rs build model.json -o out.stl --stats
freecad-rs build model.json -o out.step --schema ap242
freecad-rs build model.json -o part.fcstd
freecad-rs build part.fcstd -o drawing.svg --parallel
freecad-rs build part.fcstd -o drawing.dxf

# Inspect a mesh, STEP B-Rep, or .FCStd archive (structural validation + geometric invariants)
freecad-rs inspect out.step
freecad-rs inspect part.fcstd --json

# Geometric parity diff between any two STL / OBJ / STEP / .FCStd files
freecad-rs diff a.stl b.step --tol 0.01
```

## Parity & Stability Verification Harness

Every feature in this repository is gated by a **differential parity harness** (`crates/freecad_rs-parity`) and **property-based stability tests** (`proptest`, `#![forbid(unsafe_code)]`, zero `.unwrap()`/`.expect()` in `freecad_rs-core`):

- **Current Scoreboard:** `33/33` (`100.0%`) passing across 12 categories (`primitives`, `sketch_solver`, `features_pad`, `features_revolve`, `features_engineering`, `boolean_csg`, `parametric_dag`, `file_io`, `step_interchange`, `fcstd_archive`, `drawings_2d`, `benchmark`).
- **Measured Performance (`--release` via `./scripts/bench.sh`):**
  - Full 33-fixture geometric parity corpus: **155.83 ms/iter** (`3116.52 ms` for 20 iterations / 660 evaluations; single release verify: `141.74 ms`).
  - ISO-10303-21 STEP AP214 B-Rep round-trip (773 entities, 0 dangling refs): **2.70 ms**, Hausdorff distance **4.49e-15 mm**.
  - ISO-10303-21 STEP AP242 B-Rep round-trip on genus-1 CSG solid (6,141 entities, 0 dangling refs): **25.51 ms**, Hausdorff **5.75e-9 mm**.
  - Native `.FCStd` ZIP load (`Sketcher::SketchObject` + `PartDesign::Pad` + `Part::Box` + `Part::Fuse`) & recompute: **449 µs**.
  - 2D constraint sketch solver (`Angle` + `Symmetric` + `Tangent`, `dof=0`): **52 µs**, residual **6.41e-11**.
  - 4-view orthographic/isometric 2D technical drawing export: **178 µs** (SVG) / **151 µs** (AutoCAD DXF R12).
  - 50-feature parametric DAG benchmark: **106 µs** full recompute, **45 µs** incremental single-parameter recompute (2 dirty nodes evaluated, 48 clean nodes skipped).
  - 101-node multi-branch assembly parallel DAG benchmark (`std::thread::scope`): **39.15 ms** sequential -> **10.13 ms** parallel (**3.87x speedup**, bit-for-bit identical volume & topology).
- **Modes:**
  - `cargo run -p freecad_rs-parity -- verify` — runs the Rust engine against all recorded fixtures & invariants, regenerates `PARITY.md` and `parity/parity-report.json`.
  - `cargo run -p freecad_rs-parity -- verify --live-oracle` — runs both the upstream oracle and the Rust binary side-by-side and diffs outputs/side-effects directly.
  - `./scripts/verify-parity.sh` — full local & CI quality gate (`fmt`, `clippy -D warnings`, 44 unit + `proptest` tests, 33-fixture parity harness, release binary build).
  - `./scripts/bench.sh` — reproducible release throughput benchmark across the full parity corpus.

### Parity Matrix Targets

- [x] 2D constraint-based sketch solver (`Fixed`, `Coincident`, `Horizontal`, `Vertical`, `Distance`, `HorizontalDistance`, `VerticalDistance`, `Radius`, `EqualLength`, `Perpendicular`, `Parallel`, `Angle`, `Symmetric`, `Tangent`, DOF + residual reporting)
- [x] 3D primitives & engineering features: `Box`, `Cylinder`, `Sphere`, `Cone`, `Torus`, `Pad`, `Revolve`, `Chamfer`, `Fillet`, `Loft`, `Shell`, `PolarPattern`, `LinearPattern`, `Mirror`, `Translate`, `Rotate`, `Scale`, `Compound`, Boolean `Union`/`Cut`/`Common` (exact BSP CSG)
- [x] Parallel parametric DAG engine (`std::thread::scope` wave scheduler), expression parameters, cycle detection, and incremental dirty-node recomputation
- [x] CAD file interchange: ISO-10303-21 STEP AP214/AP242 B-Rep exporter & structural validator, `.FCStd` ZIP archive reader/writer, 2D SVG & AutoCAD DXF R12 orthographic drawing projections, Binary/ASCII STL, Wavefront OBJ
- [x] Geometric invariants: watertight manifold verification, signed volume, exact AABB, Euler characteristic `V - E + F`, Hausdorff distance
- [ ] Analytical NURBS B-Rep trim curves/surfaces, 3MF assembly export, interactive GPU viewport

See [PARITY.md](./PARITY.md) for the live auto-generated scoreboard.

## Workspace Layout

```text
freecad-rs/
├── crates/
│   ├── freecad_rs-core/     # Pure Rust CAD kernel (STEP, .FCStd, CSG, Sketch, Drawings, Parallel DAG) + 43 unit & proptest tests
│   ├── freecad_rs-cli/      # CLI binary (`freecad-rs build|inspect|diff`) + integration tests
│   └── freecad_rs-parity/   # Differential parity harness, benchmark runner, PARITY.md generator
├── parity/
│   ├── manifest.json          # 33-fixture registry across 12 CAD categories
│   ├── parity-report.json     # Auto-generated JSON parity metrics
│   └── fixtures/              # Realistic parametric CAD fixtures
├── scripts/
│   ├── verify-parity.sh       # Complete verification gate (used by CI & agents)
│   └── bench.sh               # Release performance benchmark
├── AGENTS.md                  # Rules & workflow for AI coding agents
├── PARITY.md                  # Auto-generated parity scoreboard
└── .github/workflows/
    ├── ci.yml                 # Automated CI & parity gate
    └── release.yml            # Multi-platform release builds (Linux, macOS, Windows)
```

## Quickstart

```bash
cargo test --workspace
./scripts/verify-parity.sh
./scripts/bench.sh
```

## License

[MIT](./LICENSE)

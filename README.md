# freecad-rs

> **Independent clean-room Rust reimplementation targeting compatibility with FreeCAD/FreeCAD (C++/OpenCASCADE + Python).**
> Not affiliated with or endorsed by the upstream project or trademark holders.

Pure-Rust parametric CAD DAG engine (with `std::thread::scope` parallel level execution), 2D constraint sketch solver, exact Cox–de Boor NURBS curve & surface evaluator, 3D feature/CSG kernel (`Pad`, `Revolve`, `Sweep`/`Pipe` with Bishop parallel-transport frame, `Hole` with countersink/counterbore, `Chamfer`, `Fillet`, `Loft`, `Shell`, `Mirror`, `LinearPattern`, `PolarPattern`), bidirectional ISO-10303-21 STEP AP214/AP242 B-Rep importer/exporter, hardened `.FCStd` ZIP archive reader/writer, 3D Assembly mate solver & collision/interference checker, exact mass/inertia tensor & winding repair diagnostics, and 2D SVG/DXF R12 technical drawing projections with geometric parity verification.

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

- **Bidirectional ISO-10303-21 STEP AP214 / AP242 B-Rep Importer & Exporter** (`freecad_rs_core::step`):
  - Full topological B-Rep export and import supporting `CARTESIAN_POINT`, `DIRECTION`, `AXIS2_PLACEMENT_3D`, `VERTEX_POINT`, `VECTOR`, `LINE`, `CIRCLE`, `B_SPLINE_CURVE_WITH_KNOTS`, `EDGE_CURVE`, `ORIENTED_EDGE`, `EDGE_LOOP`, `FACE_OUTER_BOUND`, `FACE_BOUND`, `PLANE`, `CYLINDRICAL_SURFACE`, `ADVANCED_FACE`, `CLOSED_SHELL`, and `MANIFOLD_SOLID_BREP` across both AP214 (`AUTOMOTIVE_DESIGN`) and AP242 (`AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF`).
  - Proven bidirectional round-trip conservation (`verify_step_roundtrip`: volume, area, AABB, watertightness, Euler characteristic, Hausdorff distance).
  - Hardened parser with iterative DFS cycle detection on `#id` entity references (zero recursion / zero stack overflow), strict entity-count limits, and balanced syntax validation.
- **Exact Cox–de Boor NURBS Curves & Surfaces** (`freecad_rs_core::nurbs`):
  - Clamped and periodic uniform rational B-Spline curves (`NurbsCurve`) with exact rational circular arc construction, analytical first/second derivatives, unit tangents, and arc-length integration.
  - Tensor-product NURBS surfaces (`NurbsSurface`) with exact rational partial derivatives, unit surface normals, and deterministic triangulation.
- **3D Feature, Engineering Modifiers & Exact BSP CSG Kernel** (`freecad_rs_core::primitives`, `freecad_rs_core::features`, `freecad_rs_core::csg`):
  - Primitives: `Box`, `Cylinder`, `Sphere`, `Cone`/Frustum, `Torus`.
  - Feature operations: `Pad`, `Revolve`, `Sweep` / `Pipe` (2D profile along 3D polyline or NURBS spine with Bishop parallel-transport / Frenet frame to eliminate inflection-point twisting), `Hole` (through & blind with `Simple`, `Counterbore`, and `Countersink` heads + analytical volume check), `Chamfer`, `Fillet`, `Loft`, `Shell` / Hollow, `Mirror`, `LinearPattern`, `PolarPattern`, `Translate`, `Rotate`, `Scale`, `Compound`.
  - Mesh Boolean CSG (`Union`, `Cut`/Difference, `Common`/Intersection) using exact BSP plane-splitting with deterministic vertex welding and T-junction resolution.
- **3D Assembly Mates & Interference Detection** (`freecad_rs_core::assembly`):
  - Kinematic mate solver supporting `Rigid`, `Coaxial`, `Coplanar`, and `Distance` mates between named parts with per-mate residual reporting.
  - Broadphase AABB culling + narrowphase triangle-triangle piercing & point-in-solid containment + exact volumetric CSG interference calculation (`freecad-rs check-assembly`).
- **Engineering Mass Properties, Diagnostics & Winding Repair** (`freecad_rs_core::mesh`):
  - Shift-stabilized analytical divergence-theorem mass properties (`compute_mass_properties`): exact volume, mass, surface area, center of mass, and 3x3 inertia tensor about COM (`Ixx, Iyy, Izz, Ixy, Ixz, Iyz`).
  - Mesh diagnostics & automatic repair (`diagnose_mesh`, `repair_mesh`): vertex welding, degenerate/duplicate removal, T-junction splitting, BFS manifold winding propagation, and outward-normal orientation repair (`freecad-rs repair`).
- **Hardened Native FreeCAD `.FCStd` ZIP Archive Reader & Writer** (`freecad_rs_core::fcstd`):
  - Deterministic ZIP read/write (`Document.xml`, `GuiDocument.xml`, optional embedded `PartShape.stl`) with bounded decompression byte/ratio limits (zip-bomb guard) and strict path-traversal confinement.
- **2D Parametric Sketch & Iterative Constraint Solver** (`freecad_rs_core::sketch`):
  - Entities: `Point`, `Line`, `Circle`, `Arc`, `Rectangle`; Constraints: `Fixed`, `Coincident`, `Horizontal`, `Vertical`, `Distance`, `HorizontalDistance`, `VerticalDistance`, `Radius`, `EqualLength`, `Perpendicular`, `Parallel`, `Angle`, `Symmetric`, `Tangent`, with DOF + Jacobian rank + residual reporting.
- **2D Technical Drawing Projections (`SVG` + `DXF` R12)** (`freecad_rs_core::drawing`) & **Parallel Parametric Document DAG Engine** (`freecad_rs_core::dag`).

## CLI Usage

```bash
# Build a parametric JSON or .FCStd model and export to STL, OBJ, STEP AP214/AP242, .FCStd, SVG, or DXF R12
freecad-rs build model.json -o out.stl --stats
freecad-rs build model.json -o out.step --schema ap242
freecad-rs build part.fcstd -o drawing.svg --parallel

# Import & validate an ISO-10303-21 STEP AP214/AP242 file and convert to STL/OBJ/STEP
freecad-rs import-step part.step -o part.stl --repair --json

# Inspect a mesh, STEP B-Rep, or .FCStd archive (diagnostics + mass properties & inertia tensor)
freecad-rs inspect out.step --density 2.7
freecad-rs inspect part.fcstd --json

# Repair winding, outward normals, duplicate faces, and unwelded seams
freecad-rs repair broken.obj -o clean.stl --tol 1e-6

# Solve 3D assembly mates and detect part-to-part interference volume
freecad-rs check-assembly assembly.json --tol 1e-4

# Geometric parity diff between any two STL / OBJ / STEP / .FCStd files
freecad-rs diff a.stl b.step --tol 0.01
```

## Parity & Stability Verification Harness

Every feature in this repository is gated by a **differential parity harness** (`crates/freecad_rs-parity`) and **property-based stability tests** (`proptest`, `#![forbid(unsafe_code)]`, zero `.unwrap()`/`.expect()` in `freecad_rs-core`):

- **Current Scoreboard:** `47/47` (`100.0%`) passing across 16 categories (`primitives`, `sketch_solver`, `features_pad`, `features_revolve`, `features_engineering`, `boolean_csg`, `parametric_dag`, `file_io`, `step_interchange`, `fcstd_archive`, `drawings_2d`, `nurbs_geometry`, `assembly_mates`, `mass_diagnostics`, `security_hardening`, `benchmark`).
- **Measured Performance (`--release` via `./scripts/bench.sh`):**
  - Full 47-fixture geometric parity corpus: **480.42 ms/iter** (`9608.48 ms` for 20 iterations / 940 evaluations; single release verify: `596.67 ms`).
  - Bidirectional STEP AP214 round-trip conservation on box (229 entities): **2.73 ms**, `vol_rel=0.00e0`, `area_rel=0.00e0`, `bbox_err=0.00e0`, Hausdorff **4.44e-15 mm**.
  - Analytical STEP AP242 `CYLINDRICAL_SURFACE` + `CIRCLE` import & round-trip (35 -> 3,221 entities): **26.42 ms**, Hausdorff **4.07e-9 mm**, watertight Euler=2.
  - Bidirectional STEP AP242 round-trip on CSG boolean solid (7,943 entities) & L-bracket (7,637 entities): **101.40 ms / 100.85 ms**, Hausdorff **6.71e-9 / 6.95e-9 mm**, watertight Euler=0.
  - Exact Cox–de Boor NURBS circle (`rad_err=1.78e-15`), periodic cubic B-spline (`seam=0.00e0`), & NURBS surface tessellation: **282 µs**.
  - 3D cubic NURBS `Sweep`/`Pipe` with Bishop parallel-transport frame: **793 µs** (watertight, Euler=2).
  - 3D `Assembly` solver (4 parts, `Rigid`+`Coaxial`+`Coplanar`+`Distance` mates, `max_res=7.85e-17`): **184 µs**; broadphase+narrowphase CSG interference detection (exact `600.000 mm³`): **181 µs**.
  - Analytical mass properties & inertia tensor (`Ixx..Iyz`, shift-stabilized): **29 µs**; scrambled/inverted mesh winding repair: **317 µs**.
  - Security guards: cyclic STEP & entity-limit rejection (**76 µs**); `.FCStd` zip-bomb & `../` path-traversal rejection (**1.56 ms**).
- **Modes:**
  - `cargo run -p freecad_rs-parity -- verify` — runs the Rust engine against all 47 recorded fixtures & invariants, regenerates `PARITY.md` and `parity/parity-report.json`.
  - `cargo run -p freecad_rs-parity -- verify --live-oracle` — runs both the upstream oracle and the Rust binary side-by-side and diffs outputs/side-effects directly.
  - `./scripts/verify-parity.sh` — full local & CI quality gate (`fmt`, `clippy -D warnings`, 56 unit + `proptest` + CLI integration tests, 47-fixture parity harness, release binary build).
  - `./scripts/bench.sh` — reproducible release throughput benchmark across the full parity corpus.

### Parity Matrix Targets

- [x] Bidirectional ISO-10303-21 STEP AP214/AP242 B-Rep exporter & importer (`PLANE`, `CYLINDRICAL_SURFACE`, `CIRCLE`, `B_SPLINE_CURVE_WITH_KNOTS`, `FACE_BOUND`, cyclic-ref & entity-limit guards, exact round-trip conservation)
- [x] Exact Cox–de Boor NURBS curves & surfaces (clamped/periodic knots, weights, derivatives/tangents, normals, tessellation)
- [x] 3D primitives & engineering features: `Box`, `Cylinder`, `Sphere`, `Cone`, `Torus`, `Pad`, `Revolve`, `Sweep`/`Pipe` (Bishop/Frenet), `Hole` (through/blind + counterbore/countersink), `Chamfer`, `Fillet`, `Loft`, `Shell`, `PolarPattern`, `LinearPattern`, `Mirror`, `Translate`, `Rotate`, `Scale`, `Compound`, Boolean `Union`/`Cut`/`Common`
- [x] 3D Assembly mate solver (`Rigid`, `Coaxial`, `Coplanar`, `Distance`) + broadphase AABB & narrowphase triangle-mesh collision / CSG interference volume check
- [x] Engineering mass properties (`COM`, `Ixx..Iyz` inertia tensor), mesh diagnostics, and outward-normal winding repair
- [x] Hardened `.FCStd` ZIP archive reader/writer (zip-bomb byte/ratio guard + path-traversal confinement)
- [x] 2D constraint-based sketch solver, parallel parametric DAG engine, and 2D SVG / AutoCAD DXF R12 orthographic drawings
- [ ] STEP trimmed NURBS surface tessellation (`B_SPLINE_SURFACE_WITH_KNOTS`), 3MF assembly export, interactive GPU viewport

See [PARITY.md](./PARITY.md) for the live auto-generated scoreboard.

## Workspace Layout

```text
freecad-rs/
├── crates/
│   ├── freecad_rs-core/     # Pure Rust CAD kernel (STEP, NURBS, Assembly, .FCStd, CSG, Sketch, Drawings, Mass/Repair, Parallel DAG) + 55 unit & proptest tests
│   ├── freecad_rs-cli/      # CLI binary (`freecad-rs build|import-step|inspect|repair|check-assembly|diff`) + integration tests
│   └── freecad_rs-parity/   # Differential parity harness, benchmark runner, PARITY.md generator
├── parity/
│   ├── manifest.json          # 47-fixture registry across 16 CAD categories
│   ├── parity-report.json     # Auto-generated JSON parity metrics
│   └── fixtures/              # Realistic parametric CAD & security fixtures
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

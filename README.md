# freecad-rs

> **Independent clean-room Rust reimplementation targeting compatibility with FreeCAD/FreeCAD (C++/OpenCASCADE + Python).**
> Not affiliated with or endorsed by the upstream project or trademark holders.

Pure-Rust parametric CAD DAG engine (with `Spreadsheet` / `VarSet` expression formulas, unit conversions, cycle detection, incremental partial recompute, and `std::thread::scope` parallel level execution), 2D constraint sketch solver, exact Cox–de Boor NURBS curve & surface evaluator, 3D mechanical feature & CSG kernel (`Pad`, `Draft`/tapered pad, `Pocket`, `Revolve`, `Groove`, `Rib`, `Sweep`/`Pipe` with Bishop parallel-transport frame, `Helix` sweep, ISO 68-1 metric `Thread`, `Hole` with countersink/counterbore, `Chamfer`, `Fillet`, `Loft`, `Shell`, `Mirror`, `LinearPattern`, `PolarPattern`), 2D AutoCAD DXF R12/R2000 importer (`LINE`, `ARC`, `CIRCLE`, `LWPOLYLINE` with bulge) -> 3D solid, bidirectional ISO-10303-21 STEP AP214/AP242 multi-surface & multi-shell B-Rep importer/exporter, binary GLB / ASCII glTF 2.0 & 3MF export, hardened `.FCStd` ZIP archive reader/writer, 3D Assembly mate solver & collision/interference checker, exact mass/inertia tensor & winding repair diagnostics, and 2D SVG/DXF R12 technical drawing projections with geometric parity verification.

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

- **Parametric Expression Engine, `Spreadsheet` & `VarSet`** (`freecad_rs_core::spreadsheet`, `freecad_rs_core::dag`):
  - FreeCAD-style expressions (`=length * 2 + wall_thickness`, `<<Params>>.length`, `VarSet.wall`, `sin`, `cos`, `tan`, `sqrt`, `min`, `max`, `floor`, `ceil`, `round`, `clamp`, `pi`, `tau`, `e`) with automatic unit conversions (`mm`, `cm`, `m`, `in`, `ft`, `deg`, `rad`).
  - Drives sketch constraint dimensions, pad/draft depths, hole diameters, and pattern counts through a unified topological dependency graph with exact cycle detection (`A -> B -> A` returns `CadError::CycleDetected`) and dirty-node incremental partial recompute.
- **2D DXF R12 / R2000 Importer -> Sketch / 3D Solid** (`freecad_rs_core::dxf`):
  - Parses external AutoCAD DXF `LINE`, `ARC`, `CIRCLE`, `LWPOLYLINE` (including arc bulge factors), and `POLYLINE`/`VERTEX` entities, chains segments into closed outer & inner-hole loops, converts to `Sketch2D`, and extrudes (`dxf_to_pad` with automatic hole subtraction) or revolves (`dxf_to_revolve`) into watertight 3D solids (`freecad-rs import-dxf`).
- **Bidirectional ISO-10303-21 STEP AP214 / AP242 B-Rep Importer & Exporter** (`freecad_rs_core::step`):
  - Full topological B-Rep export and import supporting `CARTESIAN_POINT`, `DIRECTION`, `AXIS2_PLACEMENT_3D`, `VERTEX_POINT`, `VECTOR`, `LINE`, `CIRCLE`, `B_SPLINE_CURVE_WITH_KNOTS`, `EDGE_CURVE`, `ORIENTED_EDGE`, `EDGE_LOOP`, `FACE_OUTER_BOUND`, `FACE_BOUND`, `PLANE`, `CYLINDRICAL_SURFACE`, `CONICAL_SURFACE`, `SPHERICAL_SURFACE`, `TOROIDAL_SURFACE`, `B_SPLINE_SURFACE_WITH_KNOTS`, `ADVANCED_FACE`, `CLOSED_SHELL`, `OPEN_SHELL`, `MANIFOLD_SOLID_BREP`, and multi-shell assemblies (`PRODUCT`, `NEXT_ASSEMBLY_USAGE_OCCURRENCE`, `ITEM_DEFINED_TRANSFORMATION`) across both AP214 (`AUTOMOTIVE_DESIGN`) and AP242 (`AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF`).
  - Proven bidirectional round-trip conservation (`verify_step_roundtrip`: volume, area, AABB, watertightness, Euler characteristic, Hausdorff distance).
  - Hardened parser with iterative DFS cycle detection on `#id` entity references (zero recursion / zero stack overflow), strict entity-count and parenthesis nesting-depth limits (`MAX_STEP_PAREN_DEPTH = 64`), block comment `/* ... */` stripping, scientific notation (`1.5E-03`), and balanced syntax validation.
- **Exact Cox–de Boor NURBS Curves & Surfaces** (`freecad_rs_core::nurbs`):
  - Clamped and periodic uniform rational B-Spline curves (`NurbsCurve`) with exact rational circular arc construction, analytical first/second derivatives, unit tangents, and arc-length integration.
  - Tensor-product NURBS surfaces (`NurbsSurface`) with exact rational partial derivatives, unit surface normals, and deterministic triangulation.
- **3D Mechanical Features, Modifiers & Exact BSP CSG Kernel** (`freecad_rs_core::primitives`, `freecad_rs_core::features`, `freecad_rs_core::csg`):
  - Primitives: `Box`, `Cylinder`, `Sphere`, `Cone`/Frustum, `Torus`.
  - Feature operations: `Pad`, `Draft`/tapered pad, `Pocket` (blind/through subtractive pad with optional wall draft), `Revolve`, `Groove` (subtractive revolve), `Rib` (structural reinforcing gusset), `Sweep`/`Pipe` (2D profile along 3D polyline or NURBS spine with Bishop parallel-transport / Frenet frame), `Helix` (3D helical sweep / coil spring), ISO 68-1 metric `Thread` (60° V-thread with exact Cavalieri volume), `Hole` (through & blind with `Simple`, `Counterbore`, and `Countersink` heads), `Chamfer`, `Fillet`, `Loft`, `Shell`/Hollow, `Mirror`, `LinearPattern`, `PolarPattern`, `Translate`, `Rotate`, `Scale`, `Compound`.
  - Mesh Boolean CSG (`Union`, `Cut`/Difference, `Common`/Intersection) using exact BSP plane-splitting with deterministic vertex welding and T-junction resolution.
- **Multi-Format Export & Round-Trip I/O** (`freecad_rs_core::gltf`, `freecad_rs_core::io`):
  - Binary **GLB** & ASCII **glTF 2.0** (valid schema, 4-byte aligned chunks, `POSITION` + `NORMAL` + `INDICES` accessors, exact bounding `min`/`max`) and **3MF** OPC ZIP packages (`[Content_Types].xml`, `_rels/.rels`, `3D/3dmodel.model`) alongside binary/ASCII STL, Wavefront OBJ, STEP AP214/AP242, `.FCStd`, SVG, and DXF R12.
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
# Build a parametric JSON or .FCStd model and export to STL, OBJ, GLB/glTF 2.0, 3MF, STEP AP214/AP242, .FCStd, SVG, or DXF R12
freecad-rs build model.json -o out.glb --stats
freecad-rs build model.json -o out.3mf
freecad-rs build model.json -o out.step --schema ap242
freecad-rs build part.fcstd -o drawing.svg --parallel

# Import a 2D AutoCAD DXF R12/R2000 profile and extrude or revolve to a watertight 3D solid
freecad-rs import-dxf flange.dxf --height 8 -o flange.glb
freecad-rs import-dxf pulley.dxf --revolve z --angle 360 -o pulley.stl

# Import & validate an ISO-10303-21 STEP AP214/AP242 file and convert to STL/OBJ/GLB/3MF/STEP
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

- **Current Scoreboard:** `62/62` (`100.0%`) passing across 20 categories (`primitives`, `sketch_solver`, `features_pad`, `features_revolve`, `features_engineering`, `features_mechanical`, `boolean_csg`, `parametric_dag`, `parametric_expressions`, `dxf_import`, `file_io`, `export_gltf_3mf`, `step_interchange`, `fcstd_archive`, `drawings_2d`, `nurbs_geometry`, `assembly_mates`, `mass_diagnostics`, `security_hardening`, `benchmark`).
- **Measured Performance (`--release` via `./scripts/bench.sh`):**
  - Full 62-fixture geometric parity corpus: **1801.02 ms/iter** (`36020.46 ms` for 20 iterations / 1,240 evaluations; single release verify: `1921.84 ms`).
  - 53-feature Spreadsheet/VarSet mechanical assembly (`62_bench_50_feature_mechanical_assembly`): full sequential `147.73 ms`, parallel `80.27 ms` (**1.84x**), single-cell Spreadsheet incremental partial recompute `488 µs` (**302.7x speedup**, 50/53 untouched nodes skipped, bit-for-bit volume match).
  - 2D DXF R12 (`LINE`+`ARC`+`CIRCLE`) -> 3D genus-1 Pad (`Euler=0`): **35.81 ms**; DXF R2000 `LWPOLYLINE` with bulge -> 360° Revolve (`Euler=0`): **8.56 ms**.
  - Mechanical features: `Helix` coil spring (6,956 tris): **16.32 ms**; ISO 68-1 M10x1.5 `Thread` (11,616 tris): **16.04 ms**; `Draft` tapered pad: **86 µs**; `Pocket` + `Rib`: **2.19 ms**; `Groove` O-ring cut: **15.80 ms**.
  - Multi-format round-trip: binary GLB (`55 KB`) + ASCII glTF 2.0 (`74 KB`): **41.39 ms** (`hd=1.07e-6 mm`, `Euler=0`); 3MF OPC ZIP (`5.8 KB`): **20.11 ms** (`hd=5.15e-9 mm`, `Euler=2`).
  - Bidirectional STEP AP214/AP242 round-trip: box (`229` ents, **2.95 ms**, `hd=4.44e-15 mm`); analytical `CYLINDRICAL_SURFACE` (**25.21 ms**, `hd=4.07e-9 mm`); analytical `CONICAL_SURFACE` + `SPHERICAL_SURFACE` + `TOROIDAL_SURFACE` + round-trip (**971.0 ms**); `B_SPLINE_SURFACE_WITH_KNOTS` + multi-shell assembly occurrences (**10.07 ms**).
  - Exact Cox–de Boor NURBS circle (`rad_err=1.78e-15`), periodic cubic B-spline (`seam=0.00e0`), & NURBS surface tessellation: **181 µs**; 3D cubic NURBS `Sweep`/`Pipe`: **575 µs**.
  - 3D `Assembly` solver (`max_res=7.85e-17`): **220 µs**; broadphase+narrowphase CSG interference (`600.000 mm³`): **339 µs**.
  - Analytical mass properties & inertia tensor (`Ixx..Iyz`): **51 µs**; scrambled/inverted mesh winding repair: **383 µs**.
  - Security guards: cyclic STEP & entity-limit rejection (**84 µs**); deeply nested STEP/expression parens & malformed GLB/DXF rejection (**38 µs**); `.FCStd` zip-bomb & `../` path-traversal rejection (**1.78 ms**).
- **Modes:**
  - `cargo run -p freecad_rs-parity -- verify` — runs the Rust engine against all 62 recorded fixtures & invariants, regenerates `PARITY.md` and `parity/parity-report.json`.
  - `cargo run -p freecad_rs-parity -- verify --live-oracle` — runs both the upstream oracle and the Rust binary side-by-side and diffs outputs/side-effects directly.
  - `./scripts/verify-parity.sh` — full local & CI quality gate (`fmt`, `clippy -D warnings`, 66 unit + `proptest` + CLI integration tests, 62-fixture parity harness, release binary build).
  - `./scripts/bench.sh` — reproducible release throughput benchmark across the full parity corpus.

### Parity Matrix Targets

- [x] Parametric `Spreadsheet` / `VarSet` expression engine with unit conversions (`mm`/`cm`/`m`/`in`/`ft`/`deg`/`rad`), cycle detection, and incremental partial DAG recomputation driving sketch dimensions, pad depths, hole diameters, and pattern counts
- [x] 2D AutoCAD DXF R12/R2000 importer (`LINE`, `ARC`, `CIRCLE`, `LWPOLYLINE` with bulge) -> `Sketch2D` -> 3D `Pad`/`Revolve` watertight solids
- [x] Bidirectional ISO-10303-21 STEP AP214/AP242 B-Rep exporter & importer (`PLANE`, `CYLINDRICAL_SURFACE`, `CONICAL_SURFACE`, `SPHERICAL_SURFACE`, `TOROIDAL_SURFACE`, `B_SPLINE_SURFACE_WITH_KNOTS`, `CIRCLE`, `B_SPLINE_CURVE_WITH_KNOTS`, `FACE_BOUND`, multi-shell `PRODUCT`/`NEXT_ASSEMBLY_USAGE_OCCURRENCE`/`ITEM_DEFINED_TRANSFORMATION`, cyclic-ref, nesting-depth & entity-limit guards)
- [x] Binary GLB & ASCII glTF 2.0 + 3MF OPC ZIP export & validation alongside STL, OBJ, STEP AP242, `.FCStd`, SVG, and DXF R12
- [x] Exact Cox–de Boor NURBS curves & surfaces (clamped/periodic knots, weights, derivatives/tangents, normals, tessellation)
- [x] 3D primitives & mechanical features: `Box`, `Cylinder`, `Sphere`, `Cone`, `Torus`, `Pad`, `Draft`, `Pocket`, `Revolve`, `Groove`, `Rib`, `Sweep`/`Pipe` (Bishop/Frenet), `Helix`, ISO 68-1 metric `Thread`, `Hole` (through/blind + counterbore/countersink), `Chamfer`, `Fillet`, `Loft`, `Shell`, `PolarPattern`, `LinearPattern`, `Mirror`, `Translate`, `Rotate`, `Scale`, `Compound`, Boolean `Union`/`Cut`/`Common`
- [x] 3D Assembly mate solver (`Rigid`, `Coaxial`, `Coplanar`, `Distance`) + broadphase AABB & narrowphase triangle-mesh collision / CSG interference volume check
- [x] Engineering mass properties (`COM`, `Ixx..Iyz` inertia tensor), mesh diagnostics, and outward-normal winding repair
- [x] Hardened `.FCStd` ZIP archive reader/writer (zip-bomb byte/ratio guard + path-traversal confinement)
- [x] 2D constraint-based sketch solver, parallel parametric DAG engine, and 2D SVG / AutoCAD DXF R12 orthographic drawings
- [ ] STEP trimmed NURBS surface face trimming (`PCURVE` UV-domain trimming), interactive GPU viewport

See [PARITY.md](./PARITY.md) for the live auto-generated scoreboard.

## Workspace Layout

```text
freecad-rs/
├── crates/
│   ├── freecad_rs-core/     # Pure Rust CAD kernel (Spreadsheet/VarSet, DXF, STEP, glTF/GLB/3MF, NURBS, Assembly, .FCStd, CSG, Sketch, Drawings, Mass/Repair, Parallel DAG) + 65 unit & proptest tests
│   ├── freecad_rs-cli/      # CLI binary (`freecad-rs build|import-step|import-dxf|inspect|repair|check-assembly|diff`) + integration tests
│   └── freecad_rs-parity/   # Differential parity harness, benchmark runner, PARITY.md generator
├── parity/
│   ├── manifest.json          # 62-fixture registry across 20 CAD categories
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

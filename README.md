# freecad-rs

> **Independent clean-room Rust reimplementation targeting compatibility with FreeCAD/FreeCAD (C++/OpenCASCADE + Python).**
> Not affiliated with or endorsed by the upstream project or trademark holders.

Pure-Rust end-to-end CAD -> CAE -> CAM kernel: parametric DAG engine (with `Spreadsheet` / `VarSet` expression formulas, unit conversions, cycle detection, incremental partial recompute, and `std::thread::scope` parallel level execution), 2D constraint sketch solver, exact Cox–de Boor NURBS curve & surface evaluator, 3D mechanical feature & CSG kernel (`Pad`, `Draft`/tapered pad, `Pocket`, `Revolve`, `Groove`, `Rib`, `Sweep`/`Pipe` with Bishop parallel-transport frame, `Helix` sweep, ISO 68-1 metric `Thread`, `Hole` with countersink/counterbore, `Chamfer`, `Fillet`, `Loft`, `Shell`, `Mirror`, `LinearPattern`, `PolarPattern`), **Mechanical Kinematics Solver** (exact Grashof 4-bar linkages with coupler curve tracing & transmission angle min/max, inline/offset slider-crank piston kinematics, multi-stage & planetary epicyclic gear-train torque/Willis solver, and multi-DOF Denavit-Hartenberg FK + Levenberg-Marquardt DLS numerical IK with joint limits & reachability checks), **ISO Standard Mechanical Parts Library** (parametric ISO 21771 involute spur & helical gears with meshing pair contact-ratio & 3D collision-free verification, ISO 4017 hex bolts, ISO 4032 hex nuts, ISO 7089 plain washers, and DIN 625 deep-groove ball bearings with watertight meshes + STEP AP242), **GD&T Tolerance Stack-Up & ISO 286 Fits** (1D/3D Worst-Case, RSS, deterministic `N=10,000` Monte-Carlo with `Cp`/`Cpk`/`Pp`/`Ppk`, exact micrometer ISO 286 `H7/g6`/`H7/k6`/`H7/p6` fits, and bidirectional STEP AP242 semantic PMI export/extraction), **CNC 2.5D CAM Toolpaths & GRBL G-Code**, **Euler-Bernoulli Structural Beam Stress & Deflection Calculator**, **Multi-Part Assembly BOM & Radial Exploded Views**, **Loop Triangle Mesh Subdivision & QEM / Vertex-Clustering Decimation**, **Sheet Metal Workbench**, **True Hidden-Line Removal (HLR)** 3-view + isometric technical drawings, **3D Print Plane-Mesh Slicer**, **Cross-Section Structural Engineering Analyzer**, 2D AutoCAD DXF R12/R2000 importer -> 3D solid, bidirectional ISO-10303-21 STEP AP214/AP242 B-Rep importer/exporter, binary GLB / ASCII glTF 2.0 & 3MF export, hardened `.FCStd` ZIP archive reader/writer, 3D Assembly mate solver & collision/interference checker, and exact mass/inertia tensor & winding repair diagnostics with geometric parity verification.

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
- **True Hidden-Line Removal (HLR) 3-View + Isometric Technical Drawings (`SVG` + `DXF` R12)** (`freecad_rs_core::drawing`):
  - Exact segment-splitting ray/triangle depth occlusion testing with a 2D spatial grid accelerator classifying visible silhouette/crease edges (solid black / `VISIBLE` CONTINUOUS) vs occluded hidden edges (dashed / `HIDDEN` DASHED) across Front, Top, Right, and Isometric views, plus automatic overall `mm` dimension callouts and an ISO A4 (`297 x 210 mm`) engineering title block (`freecad-rs drawing`).
- **Sheet Metal Workbench & Laser-Cut Flat-Pattern Unfolding** (`freecad_rs_core::sheetmetal`):
  - Declarative `BaseWall` + `Flange` workbench supporting L-brackets, U-channels, chained reverse-bend Z-brackets, acute/obtuse bends, custom neutral-axis K-factors, and 4-wall trays with corner relief margins.
  - Exact closed-form bend allowance (`BA = angle_rad * (R + K * t)`), outside setback (`OSSB`), and bend deduction (`BD`), generating BOTH a watertight Euler=2 folded 3D solid AND a laser-cut 2D unfolded flat pattern (solid cut outline + dashed UP/DOWN bend centerlines) exported to DXF R12 and SVG (`freecad-rs sheetmetal`).
- **3D Printing Plane-Mesh Slicer & Deterministic G-Code Estimator** (`freecad_rs_core::slicer`):
  - Exact symbolic-perturbation Z-plane mesh slicing (`slice_mesh`, `slice_mesh_at_z`) producing clean closed CCW outer + CW inner-hole contours per layer, Riemann-sum volume convergence verification, build-volume / filament length & mass / print-time estimation, and deterministic FDM perimeter G-code generation (`freecad-rs slice`).
- **CNC 2.5D CAM Toolpath Generator & RS-274 / GRBL G-Code** (`freecad_rs_core::cam`):
  - Cutter-radius compensated **Profile Contouring** (`Outside`/`Inside`/`OnLine`) with optional bottom **holding tabs**, concentric inward-offset **Pocket Clearing** with explicit zero-gouging boundary verification, and canned **`G81`/`G83` Peck Drilling** cycles (`freecad-rs cam`).
  - Automatic 3D-mesh-to-2.5D-CAM derivation (`cam_job_from_mesh`), exact rapid/cutting/plunge distance & cycle-time estimation, deterministic RS-274/GRBL G-code emission, and 2D SVG toolpath preview (`export_cam_svg`).
- **Euler-Bernoulli Structural Beam Stress & Deflection Analysis** (`freecad_rs_core::stress`):
  - Built-in engineering material library (`Al_6061_T6`, `Steel_1018`, `Steel_4140`, `Ti_6Al_4V`, `PLA`, `PETG`, `ABS`) paired directly with exact 3D mesh cross-section properties (`section.rs`: `A`, `Ix`, `Iy`, `Sx`, `Sy`).
  - Closed-form Roark/Timoshenko static bending for **Cantilever** (tip point load & UDL) and **Simply Supported** (midspan point load & UDL) beams + combined axial load: `M_max`, `V_max`, `sigma_max`, `delta_max`, `L/delta` ratio, and **yield / ultimate safety factors** (`freecad-rs stress`).
- **Multi-Part Assembly Bill of Materials (BOM) & Exploded Views** (`freecad_rs_core::assembly`):
  - Full BOM mass rollup (`csv` / `markdown` / `json`) with hardware part-number grouping, per-part & total mass (`volume * density`), exact assembly global Center of Mass, combined bounding box, and interference status (`freecad-rs bom`).
  - Deterministic radial **Exploded Views** exported to 3D binary **GLB** (`export_exploded_glb`) and isometric **SVG** with dashed explosion leader lines and numbered BOM callout bubbles (`export_exploded_svg`).
- **Mesh Subdivision & Decimation** (`freecad_rs_core::mesh`):
  - Topology-preserving **Charles Loop C^2 Triangle Mesh Subdivision** (`subdivide_loop`, strict watertight `Euler = 2` manifold preservation, `F' = 4*F`) and **Garland-Heckbert QEM Edge Collapse** (`decimate_mesh_qem`, link-condition & normal-flip guarded) + **Uniform-Grid Vertex Clustering** (`decimate_mesh_clustering`) with explicit volume & bounding-box error reporting (`freecad-rs subdivide`, `freecad-rs decimate`).
- **Cross-Section Structural Engineering Analyzer** (`freecad_rs_core::section`):
  - Arbitrary axis-aligned or oblique 3D cut-plane extraction (`analyze_mesh_section`) and Green's-theorem structural section properties: area `A`, centroid `(cx, cy)`, second moments of area (`Ix`, `Iy`, `Ixy`), polar moment `J = Ix + Iy`, Mohr principal moments (`I_max`, `I_min`, angle), elastic section moduli (`Sx`, `Sy`), radii of gyration (`rx`, `ry`), and 2D SVG section plots (`freecad-rs section`).
- **Mechanical Kinematics Solver (`FK`/`IK` & Linkages)** (`freecad_rs_core::kinematics`):
  - Exact Grashof 4-bar linkage classifier (`CrankRocker`, `DoubleCrank`, `DoubleRocker`, `RockerCrank`, `ChangePoint`, `NonGrashof`), full coupler curve tracing, velocity loop ratios, and analytical vs swept transmission angle min/max (`freecad-rs kinematics`).
  - Inline & offset slider-crank piston displacement/velocity/acceleration solver + multi-stage compound (with optional idler) & planetary epicyclic gearbox Willis ratio, assembly validity, efficiency, and torque transmission solver.
  - Multi-DOF articulated arm Standard Denavit-Hartenberg (DH) Forward Kinematics (revolute & prismatic joints), exact `6xN` geometric Jacobian, workspace reachability verification, and Levenberg-Marquardt Damped-Least-Squares (DLS) 3-DOF position & 6-DOF pose Inverse Kinematics with joint-limit clamping.
- **ISO Standard Mechanical Parts Library** (`freecad_rs_core::standards`):
  - Parametric **ISO 21771 Involute Spur & Helical Gears** (exact involute flank curve, transverse module/pressure angle, root/tip/base/pitch diameters, watertight `Euler=2` solid or `Euler=0` bored meshes, center distance `(z1 + z2) * m_t / 2`, ISO transverse/overlap contact ratio, and 3D collision-free meshing pair verification).
  - Parametric **ISO 4017 Hex Bolts** (`M3`..`M24`, `Euler=2`), **ISO 4032 Hex Nuts** (`Euler=0`), **ISO 7089 Plain Washers** (`Euler=0`), and **DIN 625 Deep-Groove Ball Bearings** (`608`, `6000`..`6206`, collision-free watertight inner/outer raceways + precision balls) with STEP AP242 export (`freecad-rs stdpart`).
- **GD&T Tolerance Stack-Up, ISO 286 Fits & STEP AP242 PMI** (`freecad_rs_core::tolerance`, `freecad_rs_core::step`):
  - 1D & 3D tolerance chain analyzer computing exact Worst-Case (`WC`), Root-Sum-Square (`RSS`), per-contributor variance breakdown, and deterministic seeded Monte-Carlo (`N = 10,000`) with `Cp`/`Cpk`/`Pp`/`Ppk` process capability & yield (`freecad-rs tolerance`).
  - Built-in **ISO 286-1 / ISO 286-2 Hole/Shaft Fit Calculator** (`IT5`..`IT11`, holes `C..S`, shafts `c..s`: `H7/g6` clearance, `H7/k6` transition, `H7/p6` & `P7/h6` interference fits in exact micrometers).
  - Semantic **STEP AP242 PMI** entity export (`DATUM_FEATURE`, `DIMENSIONAL_SIZE`, `PLUS_MINUS_TOLERANCE`, `TOLERANCE_VALUE`, `FLATNESS_TOLERANCE`..`POSITION_TOLERANCE`..`CIRCULAR_RUNOUT_TOLERANCE`) and exact entity-graph PMI extraction (`extract_step_pmi`, `verify_step_pmi_roundtrip`).
- **Parallel Parametric Document DAG Engine** (`freecad_rs_core::dag`).

## CLI Usage

```bash
# Build a parametric JSON or .FCStd model and export to STL, OBJ, GLB/glTF 2.0, 3MF, STEP AP214/AP242, .FCStd, SVG, or DXF R12
freecad-rs build model.json -o out.glb --stats
freecad-rs build model.json -o out.3mf
freecad-rs build model.json -o out.step --schema ap242
freecad-rs build part.fcstd -o drawing.svg --parallel

# Solve 4-bar linkages, slider-crank pistons, multi-stage/planetary gear trains, and articulated arm FK/IK
freecad-rs kinematics linkage_or_arm.json --json

# Generate watertight ISO 21771 spur/helical gears, meshing gear pairs, ISO 4017 bolts, ISO 4032 nuts, ISO 7089 washers & DIN 625 bearings
freecad-rs stdpart --kind spur-gear --module 2.0 --teeth 20 --bore 10 -o gear_z20.step --json
freecad-rs stdpart --kind gear-pair --module 2.0 --teeth 16 --teeth2 32 --backlash 0.05 --json
freecad-rs stdpart --kind hex-bolt --size M8 --length 30 -o m8x30.step --json
freecad-rs stdpart --kind bearing --bearing 6204 -o bearing_6204.glb --json

# GD&T 1D/3D tolerance stack-up (WC/RSS/Monte-Carlo Cpk), ISO 286 fits, and STEP AP242 PMI export/extraction
freecad-rs tolerance --fit H7/g6 --nominal 20 --json
freecad-rs tolerance --chain stack.json --json
freecad-rs tolerance --mesh housing.stl --pmi pmi.json --fit H7/p6 --nominal 20 -o housing_pmi.step --json
freecad-rs tolerance --extract-pmi housing_pmi.step --json

# Generate 2.5D CNC milling toolpaths (Profile + holding tabs, Pocket clearing, G81/G83 Peck Drill) -> GRBL G-code & SVG
freecad-rs cam job.json -o part.nc --svg toolpath.svg --json
freecad-rs cam bracket.stl --tool-diameter 6 --stepdown 2 --tabs 4 -o bracket.nc --svg bracket_cam.svg

# Euler-Bernoulli structural beam stress, deflection & yield safety factor from any 3D solid
freecad-rs stress beam.stl --plane z=100 --material Al_6061_T6 --support cantilever-tip --load 1000 --json

# Multi-part Assembly BOM (Markdown/CSV/JSON) + radial exploded 3D GLB & isometric SVG
freecad-rs bom assembly.json --format csv -o bom.csv --explode 0.8 --exploded-glb exploded.glb --exploded-svg exploded.svg

# Loop C^2 triangle mesh subdivision & QEM / vertex-clustering decimation
freecad-rs subdivide part.stl -o smooth.stl --iterations 2 --json
freecad-rs decimate highres.stl -o lod.stl --ratio 0.5 --json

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

# Generate true HLR 3-view + isometric technical drawings with ISO A4 title block (SVG or DXF R12)
freecad-rs drawing model.json -o drawing.svg --title "BRACKET REV A"
freecad-rs drawing part.stl -o drawing.dxf --json

# Build a sheet-metal part: folded 3D solid + laser-cut 2D unfolded flat pattern with dashed bend lines
freecad-rs sheetmetal bracket_sm.json --folded bracket.stl --flat bracket_flat.dxf

# Slice a 3D solid at 0.2 mm layers with Riemann-sum volume convergence, print estimator, and G-code
freecad-rs slice part.stl --layer-height 0.2 -o part.gcode --json

# Compute exact cross-section structural properties (A, centroid, Ix, Iy, Ixy, polar J, Sx/Sy)
freecad-rs section beam.stl --plane z=50 --svg section.svg --json
```

## Parity & Stability Verification Harness

Every feature in this repository is gated by a **differential parity harness** (`crates/freecad_rs-parity`) and **property-based stability tests** (`proptest` verified at `PROPTEST_CASES=1000`, `#![forbid(unsafe_code)]`, zero `.unwrap()`/`.expect()` in `freecad_rs-core`):

- **Current Scoreboard:** `123/123` (`100.0%`) passing across 35 categories (`primitives`, `sketch_solver`, `features_pad`, `features_revolve`, `features_engineering`, `features_mechanical`, `boolean_csg`, `parametric_dag`, `parametric_expressions`, `dxf_import`, `file_io`, `export_gltf_3mf`, `step_interchange`, `step_pmi`, `fcstd_archive`, `drawings_2d`, `drawings_hlr`, `sheet_metal`, `slicer_gcode`, `structural_section`, `cam_cnc`, `beam_stress`, `assembly_bom`, `mesh_ops`, `kinematics_linkages`, `kinematics_arm`, `iso_standards`, `gdt_tolerance`, `manufacturing_e2e`, `mechanical_e2e`, `nurbs_geometry`, `assembly_mates`, `mass_diagnostics`, `security_hardening`, `benchmark`).
- **Measured Performance (`--release` via `./scripts/bench.sh`):**
  - Full 123-fixture geometric & engineering parity corpus: **2,340.83 ms/iter** (`46,816.63 ms` for 20 iterations / 2,460 evaluations; single release verify: **2,357.64 ms**).
  - **Mechanical Kinematics (`kinematics.rs`)**: Grashof 4-bar 181-pose crank-rocker sweep **72–87 µs** (`res=4.26e-14`, `mu_min=55.15°` exact); inline/offset slider-crank cycle **29 µs** (`v_err=9.36e-8`); compound gear-train + planetary gearbox Willis solver **12 µs**; 3-DOF planar FK/IK round-trip **2.19 ms** (`max_err=5.28e-6 mm`); 6-DOF spatial pose FK/IK round-trip **6.54 ms** (`pos_err=3.81e-5 mm`, `rot_err=1.99e-10 rad`).
  - **ISO Standard Mechanical Parts (`standards.rs`)**: ISO 21771 helical gear (`z=18, m=2, beta=20°`, 5,184 tris, watertight `Euler=2`) **3.99 ms**; meshing spur gear pair (`z1=16, z2=32`, `cd=48.000 mm`, `eps_a=1.583`, `collisions=0`) **16.45 ms**; DIN 625 `6204` ball bearing (`20x47x14 mm`, 8 balls, `collision_free=true`, `Euler=16`) **17.68 ms**; ISO 4017 `M8x30` bolt + STEP AP242 **22.08 ms**.
  - **GD&T Tolerance Stack-Up, ISO 286 Fits & STEP AP242 PMI (`tolerance.rs`, `step.rs`)**: 1D 5-contributor stack-up (`WC` + `RSS` + `N=10,000` deterministic Monte-Carlo, `Cpk=3.56`, `Ppk=3.57`) **2.51 ms** (2-part benchmark `N=10,000` + ISO 286: **839 µs**); 3D vector stack-up (`N=10,000`) **3.25 ms**; 7-case ISO 286 fit suite (`H7/g6`, `H7/k6`, `H7/p6`, `P7/h6`, `H7/h6`) **15 µs**; STEP AP242 semantic PMI 8-annotation round-trip **1.22 ms**.
  - **End-to-End Mechanical & Manufacturing Pipelines**: robotic arm 3-DOF IK (`err=1.78e-9 mm`) -> `Al_6061_T6` beam stress (`SF=22.08`) -> CNC G-code (`gouge=0.0000 mm`) -> STEP AP242 PMI (`122_e2e_robot_arm_ik_links_stress_cam`) **1.86 ms**; planetary gearbox -> meshing gears + `6204` bearing -> `H7/p6` fit + stack-up `Cpk=4.15` -> STEP AP242 PMI (`121_e2e_gearbox_standards_kinematics_tolerance_pmi`) **37.20 ms**; parametric bracket -> STEP AP242 -> Stress -> CNC G-Code -> HLR 4-view drawing (`100_e2e_parametric_bracket_step_stress_cam_hlr`) **296.70 ms**.
  - **CNC 2.5D CAM, Beam Stress, Assembly BOM & Mesh Ops**: outside profile + 4 tabs **190 µs** (`gouge=0.00000 mm`), 21-pass pocket **419 µs**, `G81`/`G83` peck drilling **70 µs**; `Al_6061_T6` cantilever stress **39 µs** (`max_err=0.0000%`); Assembly BOM + exploded GLB/SVG **1.40 ms**; 2-iteration Loop subdivision **555 µs**; QEM edge-collapse decimation (`960 -> 432` tris, `Euler=2`) **4.97 ms**.
  - **HLR Drawings, Sheet Metal, Slicer & Cross-Sections**: stepped-block HLR 4-view **3.96 ms**; Sheet Metal L-bracket fold + flat-pattern DXF/SVG **361 µs**; 50-layer slicer **154 µs** (`err=0.000%`); I-beam cross-section (`Ix/Iy/J/Sx`) **59 µs**; 53-feature Spreadsheet mechanical assembly incremental recompute **518 µs** (**248.4x speedup**, 50/53 untouched nodes skipped).
- **Modes:**
  - `cargo run -p freecad_rs-parity -- verify` — runs the Rust engine against all 123 recorded fixtures & invariants, regenerates `PARITY.md` and `parity/parity-report.json`.
  - `cargo run -p freecad_rs-parity -- verify --live-oracle` — runs both the upstream oracle and the Rust binary side-by-side and diffs outputs/side-effects directly.
  - `./scripts/verify-parity.sh` — full local & CI quality gate (`fmt`, `clippy -D warnings`, 90 unit + `proptest` + CLI integration tests, 123-fixture parity harness, release binary build).
  - `./scripts/bench.sh` — reproducible release throughput benchmark across the full parity corpus.

### Parity Matrix Targets

- [x] Parametric `Spreadsheet` / `VarSet` expression engine with unit conversions (`mm`/`cm`/`m`/`in`/`ft`/`deg`/`rad`), cycle detection, and incremental partial DAG recomputation driving sketch dimensions, pad depths, hole diameters, and pattern counts
- [x] 2D AutoCAD DXF R12/R2000 importer (`LINE`, `ARC`, `CIRCLE`, `LWPOLYLINE` with bulge) -> `Sketch2D` -> 3D `Pad`/`Revolve` watertight solids
- [x] Bidirectional ISO-10303-21 STEP AP214/AP242 B-Rep exporter & importer (`PLANE`, `CYLINDRICAL_SURFACE`, `CONICAL_SURFACE`, `SPHERICAL_SURFACE`, `TOROIDAL_SURFACE`, `B_SPLINE_SURFACE_WITH_KNOTS`, `CIRCLE`, `B_SPLINE_CURVE_WITH_KNOTS`, `FACE_BOUND`, multi-shell `PRODUCT`/`NEXT_ASSEMBLY_USAGE_OCCURRENCE`/`ITEM_DEFINED_TRANSFORMATION`, cyclic-ref, nesting-depth & entity-limit guards)
- [x] Binary GLB & ASCII glTF 2.0 + 3MF OPC ZIP export & validation alongside STL, OBJ, STEP AP242, `.FCStd`, SVG, and DXF R12
- [x] Exact Cox–de Boor NURBS curves & surfaces (clamped/periodic knots, weights, derivatives/tangents, normals, tessellation)
- [x] 3D primitives & mechanical features: `Box`, `Cylinder`, `Sphere`, `Cone`, `Torus`, `Pad`, `Draft`, `Pocket`, `Revolve`, `Groove`, `Rib`, `Sweep`/`Pipe` (Bishop/Frenet), `Helix`, ISO 68-1 metric `Thread`, `Hole` (through/blind + counterbore/countersink), `Chamfer`, `Fillet`, `Loft`, `Shell`, `PolarPattern`, `LinearPattern`, `Mirror`, `Translate`, `Rotate`, `Scale`, `Compound`, Boolean `Union`/`Cut`/`Common`
- [x] 3D Assembly mate solver (`Rigid`, `Coaxial`, `Coplanar`, `Distance`), broadphase/narrowphase interference detection, Bill of Materials (`CSV`/`Markdown`/`JSON`) with mass/COM rollup, and radial exploded views (3D GLB + isometric SVG)
- [x] CNC 2.5D CAM toolpaths (`Profile` + holding tabs, concentric `Pocket` clearing with zero-gouge proof, `G81`/`G83` peck drilling), deterministic RS-274/GRBL G-code, machining-time estimator, and 2D SVG toolpath preview
- [x] Euler-Bernoulli structural beam stress & deflection calculator (`Al_6061_T6`, `Steel_1018`, `Steel_4140`, `Ti_6Al_4V`, `PLA`, `PETG`, `ABS`; cantilever & simply-supported point/UDL + axial stress & yield SF)
- [x] Loop C^2 triangle mesh subdivision (watertight `Euler = 2`) & Garland-Heckbert QEM / uniform-grid vertex-clustering decimation with volume & bbox error reporting
- [x] Engineering mass properties (`COM`, `Ixx..Iyz` inertia tensor), mesh diagnostics, and outward-normal winding repair
- [x] Hardened `.FCStd` ZIP archive reader/writer (zip-bomb byte/ratio guard + path-traversal confinement)
- [x] 2D constraint-based sketch solver, parallel parametric DAG engine, and true HLR 3-view + isometric SVG / AutoCAD DXF R12 technical drawings with ISO A4 title block
- [x] Sheet Metal Workbench (`BaseWall`, `Flange`, exact K-factor bend-allowance unfolding to laser-cut DXF/SVG + watertight 3D folded solid)
- [x] 3D Print exact plane-mesh slicer (multi-loop CCW outer + CW holes, Riemann-sum volume convergence, filament & print-time estimator, deterministic G-code)
- [x] Cross-Section structural engineering analyzer (`A`, centroid, `Ix`, `Iy`, `Ixy`, polar `J`, Mohr principal moments, section moduli `Sx`/`Sy`, oblique planes, SVG plots)
- [x] Mechanical Kinematics Solver: Grashof 4-bar linkages (coupler curve tracing & transmission angle min/max), inline/offset slider-crank piston kinematics, multi-stage & planetary epicyclic gear trains, and multi-DOF Denavit-Hartenberg FK + Levenberg-Marquardt DLS numerical IK with joint limits & reachability checks
- [x] ISO Standard Mechanical Parts Library: parametric ISO 21771 involute spur & helical gears (meshing pair center distance, contact ratio & 3D collision-free check), ISO 4017 hex bolts, ISO 4032 hex nuts, ISO 7089 plain washers, and DIN 625 deep-groove ball bearings (watertight 3D meshes + STEP AP242)
- [x] GD&T 1D/3D Tolerance Stack-Up (`WC`, `RSS`, deterministic `N=10,000` Monte-Carlo with `Cp`/`Cpk`/`Pp`/`Ppk`), ISO 286 Hole/Shaft Fit Calculator (`H7/g6`, `H7/k6`, `H7/p6`, `P7/h6` exact µm), and semantic STEP AP242 PMI export & round-trip extraction
- [ ] STEP trimmed NURBS surface face trimming (`PCURVE` UV-domain trimming), interactive GPU viewport

See [PARITY.md](./PARITY.md) for the live auto-generated scoreboard.

## Workspace Layout

```text
freecad-rs/
├── crates/
│   ├── freecad_rs-core/     # Pure Rust CAD/CAE/CAM kernel (Kinematics FK/IK & Linkages, ISO 21771 Gears & Fasteners/Bearings, GD&T Tolerance & ISO 286 Fits, STEP AP242 PMI, CAM 2.5D/GRBL, Beam Stress/Materials, Assembly BOM/Explode, Loop Subdiv/QEM, Spreadsheet/VarSet, Sheet Metal, HLR Drawings, Slicer/G-code, Cross-Section Ix/Iy, DXF, STEP, glTF/GLB/3MF, NURBS, .FCStd, CSG, Sketch, Mass/Repair, Parallel DAG) + 89 unit & proptest tests
│   ├── freecad_rs-cli/      # CLI binary (`freecad-rs build|kinematics|stdpart|tolerance|cam|stress|bom|subdivide|decimate|drawing|sheetmetal|slice|section|import-step|import-dxf|inspect|repair|check-assembly|diff`) + end-to-end integration tests
│   └── freecad_rs-parity/   # Differential parity harness, benchmark runner, PARITY.md generator
├── parity/
│   ├── manifest.json          # 123-fixture registry across 35 CAD/CAE/CAM/Kinematics/Standards/GD&T categories
│   ├── parity-report.json     # Auto-generated JSON parity metrics
│   └── fixtures/              # Realistic parametric CAD, CAE, CAM, Kinematics, Standards & GD&T fixtures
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

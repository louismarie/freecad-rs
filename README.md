# freecad-rs

> **Independent clean-room Rust reimplementation targeting compatibility with FreeCAD/FreeCAD (C++/OpenCASCADE + Python).**
> Not affiliated with or endorsed by the upstream project or trademark holders.

Pure-Rust end-to-end CAD -> CAE -> CAM -> BIM kernel: **Composite Classical Lamination Theory (CLT) `[A][B][D]` & First-Ply Failure Solver** (orthotropic ply `[Q]`/`[Q_bar]`, symmetric/unsymmetric 6x6 `[A][B][D]` stiffness & compliance, thermal cure residual warping, Tsai-Wu / Tsai-Hill / Maximum-Stress FPF Reserve Factors, isotropic von Mises equivalence, layup shorthand `[0/45/-45/90]s`, 6 aerospace presets, and watertight 3D laminate plates), **3-Axis Ball-End Surface Finishing CAM & Zero-Gouge Verifier** (exact scallop height & inverse stepover, Raster Parallel ZigZag/OneWay & Constant-Z Waterline finishing over Spherical Domes, Cylindrical Fillets, Hyperbolic Paraboloid Saddles, NACA 4-digit Airfoil Wings, and Freeform B-Spline/NURBS surfaces, zero-gouge verifier, SVG preview, and GRBL/Fanuc G-code), **Epicyclic Planetary Gearbox & Belt/Pulley Drive Synthesizer** (all 6 Willis epicyclic modes, phasing `(Zs+Zr)%Np==0`, adjacent planet tip-clearance enforcement, multi-planet load sharing & Lewis bending SF, V-Belt/Flat-Belt/Timing-Belt pitch length & Newton-Raphson center distance, wrap angles, centrifugal tension `Fc`, Euler-Eytelwein wedge capacity, timing-belt teeth-in-mesh, and watertight collision-free 3D STL/STEP assemblies), **Parametric Disk Cam & Follower Motion-Law Synthesizer** (Cycloidal, Simple Harmonic, 3-4-5 `C^2` & 4-5-6-7 `C^3` Polynomial SVAJ kinematics, continuous acceleration & finite/zero-jump jerk verification, pressure angle `alpha_max <= 30°` & eccentric follower offset check, analytical pitch-curve curvature & roller/flat-faced undercut check `rho_min > R_roller`, watertight 3D extruded STL/STEP `Euler = 2/0` solids & layered AutoCAD DXF R12 / SVG profiles), **1D & 3D Assembly Tolerance Stack-Up + Seeded 100k Monte Carlo Cpk/DPMO Analyzer** (Worst-Case, RSS, Bender/Gilson Modified RSS, deterministic pure-Rust `Xoshiro256**` & `PCG64` 100,000-sample Monte Carlo across Normal/Uniform/Triangular distributions, high-precision `erfc` Six-Sigma DPMO, `Cp`/`Cpk`/`Pp`/`Ppk`, and ranked per-feature `%` variance sensitivity Pareto), **Watertight Mesh Healing & Hole-Filling Engine** (order-invariant Union-Find vertex welding, pre/post degenerate sliver & dangling non-manifold fin removal, BFS outward winding propagation, dihedral-aware edge-safe ear-clipping & centroid-fan boundary-loop hole capping, and proven `open_edges == 0` / positive signed volume / exact Euler characteristic), **2D Continuum Plane-Stress / Plane-Strain CST Finite Element Solver & SVG Stress Contours** (exact Constant-Strain-Triangle stiffness `k_e = t * A * B^T * D * B` for isotropic Hooke's law `(E, nu)`, RCM-reordered Skyline Cholesky solver, built-in structured rectangular, conformal O-grid plate-with-hole, quarter-symmetry Kirsch, and boundary-fitted double-notched 2D mesh generators, principal & von Mises stresses, Clapeyron energy & equilibrium verification, and thermal-colormap SVG von Mises contour plots), **Parametric Helical Compression & Torsion Spring Engineering + Watertight 3D Coil Generator** (spring index `C = D/d`, Wahl `K_w` & Bergsträsser `K_B` factors, torsion inner-fiber `K_i`, exact stiffness `k = G d^4 / (8 D^3 N_a)`, solid height & clash detection, 4-condition buckling slenderness `L_0 / D`, Modified Goodman fatigue SF, surge frequency, and Bishop-frame watertight `Euler = 2` 3D STL/STEP/GLB meshes), **ASME / VDI 2230 Bolted Flange Joint Engineering + Watertight 3D Assembly Generator** (ISO 898-1 tensile area `A_t`, preload & tightening torque, joint stiffness factor `C_j`, gasket seating/crush/ASME `m*P` sealing, joint separation SF, combined shear/torque/bending bolt von Mises & slip SF, and polar O-grid watertight `Euler = -2*N_b` flat & raised-hub 3D assemblies with gasket and ISO 4017/4032/7089 fasteners), **3D 6-DOF Euler-Bernoulli Frame / Beam Matrix FEA Solver** (exact `12x12` local stiffness `k_local` with axial `EA/L`, torsion `GJ/L`, strong/weak-axis bending, 3D direction-cosine rotation `T`, consistent uniform distributed beam load vectors `wL/2` / `wL^2/12`, fixed/pinned/roller/prescribed BCs, internal axial/shear/bending/torsion envelopes, combined von Mises stress, safety factor, and 6-component static equilibrium `< 1e-6`), **Parametric Sheet-Metal Enclosure Generator** (bent U-channel chassis + wrap-around top lid with corner bend reliefs, K-factor flat pattern unfolding, circular mounting flange holes, sidewall vent slots, watertight `Euler = 2 - 2g` 3D STL/STEP + layered AutoCAD DXF R12 + nested sheet-metal layout), **Multi-Stage Spur/Helical/Bevel Compound Gear-Train Synthesizer** (overall transmission ratio, output RPM/torque/power, exact center & bevel cone distances, transverse & axial contact ratio `>= 1.2` check, Shigley/AGMA Lewis tooth bending stress & safety factor, and watertight 3D meshing gear-train assembly export), **STEP AP242 Analytical + B-Spline B-Rep Export & Round-Trip Stress Verification** (`CYLINDRICAL_SURFACE`, `CONICAL_SURFACE`, `SPHERICAL_SURFACE`, `TOROIDAL_SURFACE`, `B_SPLINE_SURFACE_WITH_KNOTS`, semantic PMI), **Structural Modal / Natural Frequency Eigen-Solver** (generalized Cholesky-Jacobi `K * phi = omega^2 * M * phi` with Demmel-Veselić relative accuracy for multi-DOF spring-mass chains, consistent/lumped Euler-Bernoulli beams verified against closed-form analytical harmonics to `< 1e-6`, and 2D/3D FEA frames & trusses), **3D Fluid Piping & Hydraulic Pressure-Drop Network Solver** (watertight swept hollow `Euler=0` / solid `Euler=2` 3D pipes with circular fillet elbows, exact Reynolds number `Re`, laminar Hagen-Poiseuille `64/Re`, implicit Colebrook-White / Darcy-Weisbach turbulent friction `< 1e-13` residual, elbow/tee/valve minor losses, elevation lift, pump hydraulic & shaft power, and series/parallel flow-balanced networks), **2D Sheet-Metal Laser-Cut Nesting & Stock Optimizer** (deterministic MaxRects BSSF/BLSF/BAF/BL + grain-aligned multi-sheet packing on `1000x2000` / `1220x2440` mm stock with laser kerf clearance, `0°/90°/180°/270°` rotations, self-verified zero-overlap & 100% bounds invariants, preserved bend lines, and ready-to-cut SVG & AutoCAD DXF R12 export), **2D/3D Truss & Frame Direct-Stiffness Structural FEA Solver**, **Steady-State 1D/2D/3D Thermal Conduction & Fin Heat-Sink Analyzer**, **Parametric Architectural BIM Workbench**, **ISO IGES 5.3 Fixed-80-Column Parser & Exporter**, parametric DAG engine (with `Spreadsheet` / `VarSet` expression formulas, unit conversions, cycle detection, incremental partial recompute, and `std::thread::scope` parallel level execution), 2D constraint sketch solver, exact Cox–de Boor NURBS curve & surface evaluator, 3D mechanical feature & CSG kernel (`Pad`, `Draft`/tapered pad, `Pocket`, `Revolve`, `Groove`, `Rib`, `Sweep`/`Pipe` with Bishop parallel-transport frame, `Helix` sweep, ISO 68-1 metric `Thread`, `Hole` with countersink/counterbore, `Chamfer`, `Fillet`, `Loft`, `Shell`, `Mirror`, `LinearPattern`, `PolarPattern`), **Mechanical Kinematics Solver**, **ISO Standard Mechanical Parts Library**, **GD&T Tolerance Stack-Up & ISO 286 Fits**, **CNC 2.5D CAM & GRBL G-Code**, **Euler-Bernoulli Beam Stress**, **Assembly BOM & Exploded Views**, **Loop Subdivision & QEM Decimation**, **Sheet Metal Workbench**, **True HLR Technical Drawings**, **3D Print Slicer**, **Cross-Section Structural Analyzer**, 2D DXF importer, bidirectional STEP AP214/AP242 B-Rep, GLB/glTF 2.0/3MF export, hardened `.FCStd` ZIP archive reader/writer, 3D Assembly mates & interference detection, and exact mass/inertia tensor & watertight mesh healing diagnostics.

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
- **2D/3D Truss & Frame Direct-Stiffness Structural FEA Solver** (`freecad_rs_core::fea`):
  - Pure-Rust `#![forbid(unsafe_code)]` direct-stiffness finite element solver supporting `Truss2D` (2 DOF/node), `Truss3D` (3 DOF/node), `Frame2D` (3 DOF/node), and `Frame3D` (6 DOF/node) with global stiffness matrix assembly `K`, exact fixed/prescribed DOF partitioning, diagonally equilibrated Cholesky factorization (`L L^T`), and automatic rejection of singular/unconstrained mechanisms.
  - Computes nodal displacements `u`, exact support reactions `R = K*u - F`, internal axial/shear/bending/torsion forces, combined stress, Euler buckling critical loads (`P_cr = pi^2 E I / (K L)^2`), minimum yield/buckling safety factors, strain energy, and full 6-component global static equilibrium (`sum Fx = sum Fy = sum Fz = 0`, `sum Mx = sum My = sum Mz = 0`) (`freecad-rs fea`).
- **Steady-State 1D/2D/3D Thermal Conduction & Fin Heat-Sink Analyzer** (`freecad_rs_core::thermal`):
  - Multi-layer 1D composite walls (including parallel stud thermal bridges and inner/outer convection), concentric cylindrical pipe radial conduction (with critical insulation radius), and extended-surface fin / multi-fin heat-sink arrays (`Adiabatic`, `Convective`, `FixedTemp`, `Infinite` tips, efficiency `eta_f`, effectiveness `epsilon_f`, `R_th`).
  - Finite-volume 2D steady-state conduction grids (Dirichlet, sinusoidal Fourier Dirichlet, Neumann heat flux / adiabatic, and convective Robin BCs solved via banded Gaussian elimination with exact discrete energy conservation) and 3D steady-state conduction blocks (Jacobi-preconditioned Conjugate Gradient) (`freecad-rs thermal`).
- **Parametric Architectural BIM Workbench** (`freecad_rs_core::arch`):
  - Parametric mitered walls, exact watertight Boolean-cut doors & windows, floor slabs, concrete stairs (with Blondel `2R + T` ergonomic check), and gabled king-post/web roof trusses (directly convertible into 2D structural FEA models via `to_fea_model`).
  - Exports watertight 3D GLB/STL/STEP AP242 buildings, ISO A4 dimensioned 2D floorplan SVG & layered AutoCAD DXF R12 (`WALLS`, `DOORS`, `WINDOWS`, `STAIRS`, `DIMENSIONS`), and Material Take-Off BOM (`m^2` gross/net wall area, `m^3` concrete & timber volumes) (`freecad-rs arch`).
- **ISO IGES 5.3 Fixed-80-Column Parser & Exporter** (`freecad_rs_core::iges`):
  - Parses strict 80-column `S/G/D/P/T` IGES 5.3 files with Hollerith strings, Fortran `D` exponents, Terminate count validation, Points (`116`), Lines (`110`), Circular Arcs (`100`), Rational B-Splines (`126` -> `NurbsCurve`), and chained Transformation Matrices (`124`) with strict cycle detection, singular matrix checks, and bounds guards, plus `iges_to_pad` extrusion & lossless `export_iges` (`freecad-rs import-iges`).
- **Structural Modal / Natural Frequency Eigen-Solver** (`freecad_rs_core::modal`):
  - Pure-Rust `#![forbid(unsafe_code)]` generalized Cholesky-Jacobi eigensolver (`K * phi = omega^2 * M * phi`) with Demmel-Veselić relative convergence and exact mass/stiffness orthogonality (`Phi^T M Phi = I` to `< 1e-12`).
  - Supports arbitrary symmetric `(K, M)` pairs, multi-DOF spring-mass chains (with effective modal mass conservation), discrete Euler-Bernoulli beams (`Cantilever`, `SimplySupported`, `FixedFixed`, `FixedPinned`, `FreeFree`, consistent/lumped mass + point tip masses, matched to closed-form analytical harmonics `f_n = (beta_n^2 / 2pi L^2) * sqrt(EI / rho A)`), and direct structural modal analysis of 2D/3D `FeaModelSpec` frames & trusses (`freecad-rs modal`).
- **3D Fluid Piping & Hydraulic Pressure-Drop Network Solver** (`freecad_rs_core::piping`):
  - Models 3D multi-bend pipe runs and series/parallel flow-balanced piping networks with built-in fluid presets (`Water20C`, `Water60C`, `OilSae30`, `Glycol50`, `Air20C`) and pipe roughness presets (`DrawnTubing`, `CommercialSteel`, `GalvanizedIron`, `CastIron`, `PvcSmooth`, `Concrete`).
  - Computes exact Reynolds number `Re`, laminar Hagen-Poiseuille (`f = 64/Re`) vs Haaland-seeded Newton-Raphson implicit **Colebrook-White / Darcy-Weisbach** turbulent friction (`< 1e-13` residual), major + minor elbow/tee/valve head losses (`h_L`), elevation pressure drop (`rho * g * dZ`), pump hydraulic & shaft power (`W`), AND generates watertight swept hollow (`Euler = 0`) or solid (`Euler = 2`) 3D pipe meshes with circular fillet elbows (`freecad-rs piping`).
- **2D Sheet-Metal Laser-Cut Nesting & Stock Optimizer** (`freecad_rs_core::nest`):
  - Packs unfolded `FlatPattern2D` sheet-metal parts, imported 2D DXF profiles, and arbitrary 2D polygons onto standard sheet stock (`1000x2000 mm`, `1220x2440 mm`, `1250x2500 mm`, `1500x3000 mm`, or custom) with laser kerf clearance, edge trim margins, and `0°/90°/180°/270°` rotation policies via deterministic MaxRects (`BSSF`/`BLSF`/`BAF`/`BL` + grain-aligned) multi-sheet bin packing.
  - Self-verifies **zero bounding-box & polygon overlaps**, **100% sheet-bounds containment**, minimum kerf clearance, and exact true-polygon material utilization %, while carrying transformed bend lines into ready-to-cut SVG and AutoCAD DXF R12 sheets (`freecad-rs nest`).
- **3D 6-DOF Euler-Bernoulli Frame / Beam Matrix FEA Solver** (`freecad_rs_core::frame_fea`):
  - Exact `12x12` local stiffness matrix (`local_frame_stiffness_12x12`: axial `EA/L`, torsion `GJ/L`, strong-axis & weak-axis bending `12EI/L^3`, `6EI/L^2`, `4EI/L`, `2EI/L`), orthogonal 3D direction-cosine rotation matrix `T` with optional `ref_up` & roll angle (`frame_rotation_matrix_12x12`, `k_global = T^T k_local T`), arbitrary nodal point forces/moments, and consistent uniform distributed beam loads (`wL/2`, `wL^2/12` in Global or Local coords).
  - Supports `Fixed`, `Pinned`, `Roller`, and prescribed-settlement boundary conditions, built-in cross-section generators (`rectangular`, `circular`, `hollow_circular`, `i_beam`), exact continuous Hermite + UDL internal envelopes (`N`, `Vy`, `Vz`, `Tx`, `My`, `Mz`, deflection), combined max von Mises stress, safety factor, and 6-component global static equilibrium verification (`freecad-rs frame-fea`).
- **Parametric Sheet-Metal Enclosure Generator** (`freecad_rs_core::enclosure`):
  - Generates complete bent U-channel enclosures + matching wrap-around top lids with corner bend reliefs, exact K-factor flat pattern unfolding (`BA`, `OSSB`, `BD`), outward mounting flanges with circular mounting holes, and sidewall cooling vent slots.
  - Outputs guaranteed-watertight 3D meshes (`Euler = 2 - 2g` with exact material removal) exportable to STL/STEP AP242, layered AutoCAD DXF R12 (`CUT`, `BEND_UP`, `BEND_DOWN`, `HOLES`, `VENTS`), and batch-nested sheet-metal DXF/SVG layouts (`freecad-rs enclosure`).
- **Multi-Stage Spur/Helical/Bevel Compound Gear-Train Synthesizer** (`freecad_rs_core::geartrain`):
  - Synthesizes multi-stage compound reducers/gearboxes mixing `Spur`, `Helical` (opposite helix hands, axial overlap `eps_beta`, thrust `W_a`), and intersecting-shaft `Bevel` (pitch cone angles `delta_1 + delta_2 = Sigma`, outer cone distance `R_e`, Tredgold virtual teeth) stages.
  - Computes exact overall transmission ratio, output RPM/torque/power, center/cone distances, transverse contact ratio (`>= 1.2` check), Shigley/AGMA Lewis form factor `Y` & tooth root bending stress (with optional Barth velocity factor `K_v`), bending safety factor, and watertight 3D meshing gear-train assemblies (`freecad-rs geartrain`).
- **2D Continuum Plane-Stress / Plane-Strain CST FEA Solver & SVG Stress Contours** (`freecad_rs_core::plane_fea`):
  - Exact Constant-Strain-Triangle (CST) element stiffness matrix `k_e = t * A * B^T * D * B` for isotropic Hooke's law `(E, nu)` across both `PlaneStress` and `PlaneStrain`, solved via Reverse Cuthill-McKee (RCM) reordered, diagonally equilibrated Skyline Cholesky `L L^T`.
  - Built-in conformal 2D mesh generators: structured rectangular plates (`Alternating`/`RightUp`/`LeftUp`), uniform-angular O-grid plates with central circular holes, quarter-symmetry Kirsch plates, and boundary-fitted double-edge semicircular notched plates; computes nodal displacements, strains `(ex, ey, gxy, ez)`, stresses `(sx, sy, txy, sz)`, principal stresses `(s1, s2, angle)`, 3D von Mises stress, Clapeyron energy balance, static equilibrium, and deterministic color-mapped SVG von Mises stress contour plots (`freecad-rs plane-fea`).
- **Parametric Helical Compression & Torsion Spring Engineering + 3D Mesh Generator** (`freecad_rs_core::spring`):
  - Exact Shigley Ch. 10 design calculator for compression (`Plain`, `PlainGround`, `Squared`, `SquaredGround`) and torsion springs across built-in ASTM wire presets (`MusicWireA228`, `OilTemperedA229`, `ChromeVanadiumA231`, `Stainless302A313`, `PhosphorBronzeB159`): spring index `C = D/d`, Wahl curvature-shear factor `K_w = (4C-1)/(4C-4) + 0.615/C`, Bergsträsser `K_B`, torsion inner-fiber `K_i`, spring rate `k = G d^4 / (8 D^3 N_a)`, solid height & clash check, 4-condition elastic buckling slenderness `L_0 / D`, Modified Goodman fatigue SF, surge frequency, and Bishop-frame watertight `Euler = 2` 3D swept coil & leg meshes exportable to STL/STEP/GLB (`freecad-rs spring`).
- **ASME / VDI 2230 Bolted Flange Joint Engineering + 3D Assembly Generator** (`freecad_rs_core::flange`):
  - Computes ISO 898-1 bolt tensile area `A_t`, proof load, preload `F_i`, tightening torque `T = K F_i d`, bolt & clamped member stiffnesses (`C_j = k_b / (k_b + k_m)`), hydrostatic end pressure force, gasket seating/crush/ASME `m*P` operating seal checks, joint separation SF `n_sep`, combined bolt tensile + shear + torque + bending von Mises stress & slip SF.
  - Builds guaranteed-watertight polar `(r, theta)` O-grid perforated flat-plate and raised-hub 3D flange assemblies (`Euler = -2 * N_b`) with gasket and ISO 4017 hex bolts, ISO 4032 hex nuts, and ISO 7089 washers exportable to STL/STEP/GLB (`freecad-rs flange`).
- **Parametric Disk Cam & Follower Motion-Law Synthesizer** (`freecad_rs_core::cam`):
  - Synthesizes closed 360° multi-segment rise-dwell-return-dwell disk cams with exact **Cycloidal**, **Simple Harmonic**, **3-4-5 Polynomial** (`C^2`), and **4-5-6-7 Polynomial** (`C^3`) motion laws: computes exact displacement `s(theta)`, velocity `v`, acceleration `a`, and jerk `j`, verifies transition continuity (proving continuous acceleration & finite jerk for Cycloidal/3-4-5 and zero boundary jerk jump for 4-5-6-7 vs impulse jerk for SHM).
  - Evaluates exact pressure angle `tan(alpha) = (s' - e) / (sqrt(R_p^2 - e^2) + s)` (flagging `alpha_max > 30°`) and analytical pitch-curve curvature / undercut check (`rho_min > R_roller` for translating roller/knife-edge followers, `R_b + s + s'' > 0` for flat-faced followers), emitting watertight 3D extruded solid (`Euler = 2`) or bored (`Euler = 0`) STL/STEP solids plus layered AutoCAD DXF R12 and SVG profiles (`freecad-rs cam`).
- **Assembly Tolerance Stack-Up & Seeded 100k Monte Carlo Cpk/DPMO Analyzer** (`freecad_rs_core::tolerance`):
  - Analyzes 1D & 3D linear/radial tolerance chains via **Worst-Case**, **RSS**, **Modified RSS** (Bender/Gilson `C_f`), and deterministic pure-Rust **`Xoshiro256**`** / **`PCG64`** `100,000`-sample Monte Carlo (Normal, Uniform, Triangular distributions): reports nominal gap, min/max worst-case, mean, sigma, `Cp`, `Cpk`, `Pp`, `Ppk`, exact `erfc`-computed analytical & empirical **DPMO** defect rates, and sorted per-feature `%` variance & worst-case sensitivity rankings (`freecad-rs tolerance`).
- **Watertight Mesh Healing & Hole-Filling Engine** (`freecad_rs_core::mesh_repair`):
  - Deterministically repairs noisy/corrupted triangle meshes: pre/post zero-area degenerate sliver & invalid/NaN screening, order-invariant spatial-hash Union-Find vertex welding, duplicate & dangling non-manifold fin stripping, BFS manifold edge-adjacency winding propagation, T-junction crack stitching, dihedral-aware edge-safe ear-clipping & centroid-fan open boundary-loop capping (planar, concave, folded 90° corners, circular end-caps, genus-1 tori, and multi-shell assemblies), shift-stabilized outward orientation, and post-repair watertightness proof (`open_edges == 0`, positive signed volume, exact Euler characteristic; `freecad-rs repair`).
- **Composite Classical Lamination Theory (CLT) `[A][B][D]` & First-Ply Failure Solver** (`freecad_rs_core::laminate`):
  - Computes orthotropic reduced stiffness `[Q]` and rotated off-axis `[Q_bar]` matrices, assembles exact 6x6 `[A][B][D]` extensional, bending-extension coupling, and flexural stiffness matrices, solves midplane strains `(eps_0, kappa)` under mechanical `(N, M)` and thermal cure `Delta T` loads, and evaluates per-ply top/bottom stresses in material axes `(sigma_1, sigma_2, tau_12)` with Clapeyron strain-energy conservation.
  - Evaluates First-Ply Failure (FPF) Reserve Factors under **Tsai-Wu**, **Tsai-Hill**, and **Maximum-Stress** criteria (verified to match isotropic von Mises to `< 1e-15`), parses standard aerospace layup shorthand (`[0/45/-45/90]s`, `[0/90]2s`), ships 6 built-in material presets (`T300/5208`, `AS4/3501-6`, `IM7/8552`, `E-Glass/Epoxy`, `Kevlar-49/Epoxy`, `Isotropic Al 6061-T6`), and generates watertight 3D laminate plate coupons (`freecad-rs laminate`).
- **3-Axis Ball-End Surface Finishing CAM & Zero-Gouge Verifier** (`freecad_rs_core::surface_cam`):
  - Computes exact ball-end cusp/scallop height `h = R - sqrt(R^2 - (s/2)^2)` and analytical inverse stepover, generating **Raster Parallel** (`ZigZag` / `OneWay` at arbitrary scan angles) and **Constant-Z Waterline** cutter-location (CL) finishing toolpaths across `SphericalDome`, `CylindricalFillet` (concave & convex), `SaddleParaboloid`, `NacaAirfoilWing`, and freeform `B-Spline/NURBS` surfaces.
  - Verifies every CL sample for zero surface gouging (`gouge_count == 0`, catching intentional `-0.05 mm` / `-0.50 mm` gouges), estimates rapid/cutting cycle time, and emits deterministic **GRBL** & **Fanuc** `G0/G1` G-code, XY SVG toolpath previews, and watertight 3D machined surface solids (`freecad-rs surface-cam`).
- **Epicyclic Planetary Gearbox & V-Belt / Flat-Belt / Timing-Belt Drive Synthesizer** (`freecad_rs_core::drives`):
  - Synthesizes epicyclic planetary gearboxes across all 6 Willis kinematic modes (fixed ring/carrier/sun input-output permutations), enforces equal-spacing assembly phasing `(Zs + Zr) % N_p == 0` and adjacent planet tip clearance, computes multi-planet tangential load sharing & Lewis tooth root bending SF, and builds watertight collision-free 3D sun + planets + internal ring assemblies (`Euler = 2*(N_p + 1)`).
  - Designs **V-Belt**, **Flat-Belt**, and synchronous **Timing-Belt** drives: exact pitch length `L(C)` & Newton-Raphson inverse center distance `C(L)` (`< 1e-12 mm`), wrap angles, centrifugal tension `F_c = m v^2` (high-speed optimum `F_c = T_max / 3`), Euler-Eytelwein wedge capacity, shaft bearing loads, timing-belt teeth-in-mesh count, and watertight 3D pulley + belt assemblies exportable to STL/STEP (`freecad-rs drive`).
- **Parallel Parametric Document DAG Engine** (`freecad_rs_core::dag`).

## CLI Usage

```bash
# Build a parametric JSON or .FCStd model and export to STL, OBJ, GLB/glTF 2.0, 3MF, STEP AP214/AP242, .FCStd, SVG, or DXF R12
freecad-rs build model.json -o out.glb --stats
freecad-rs build model.json -o out.3mf
freecad-rs build model.json -o out.step --schema ap242
freecad-rs build part.fcstd -o drawing.svg --parallel

# Composite CLT [A][B][D] stiffness + Tsai-Wu / Tsai-Hill / Maximum-Stress First-Ply Failure + 3D laminate plate
freecad-rs laminate --layup "[0/45/-45/90]s" --preset t300 --nx 400 --mx 50 --mesh plate.step --json
freecad-rs laminate wing_skin.json -o clt_report.json --json

# 3-Axis Ball-End Surface Finishing CAM (Raster Parallel & Constant-Z Waterline) + Zero-Gouge Verifier + GRBL/Fanuc G-code
freecad-rs surface-cam wing_mold.json -o wing_mold.nc --dialect fanuc --svg mold_toolpath.svg --surface-mesh mold.step --json

# Epicyclic Planetary Gearbox & V-Belt / Flat-Belt / Timing-Belt Drive Synthesizer + Watertight 3D STL/STEP Assembly
freecad-rs drive planetary_4to1.json --mesh planetary.step -o planetary_report.json --json
freecad-rs drive vbelt_drive.json --mesh vbelt.stl -o vbelt_report.json --json

# 2D Continuum Plane-Stress/Plane-Strain CST FEA Solver -> JSON stress/strain report + color-mapped SVG von Mises contour plot
freecad-rs plane-fea plate_with_hole.json --svg contour_vm.svg --deformation-scale 120 -o fea_2d.json --json

# Parametric Helical Compression & Torsion Spring calculator -> Wahl Kw, buckling, Goodman SF + watertight 3D STL/STEP/GLB
freecad-rs spring compression_spring.json --mesh coil.step -o spring_report.json --json

# ASME / VDI 2230 Bolted Flange Joint calculator -> preload, gasket seating, separation SF + watertight 3D assembly
freecad-rs flange dn100_flange.json --mesh flange_asm.step -o flange_report.json --json

# 3D 6-DOF Euler-Bernoulli Frame / Beam Matrix FEA Solver (point loads, UDLs, envelopes, von Mises, equilibrium)
freecad-rs frame-fea portal_frame_3d.json -o frame_report.json --json

# Parametric sheet-metal U-channel enclosure + lid -> watertight 3D STL/STEP + unfolded DXF R12 + nested layout
freecad-rs enclosure control_box.json --mesh box.step --body-dxf body.dxf --nested-dxf nest.dxf --nested-svg nest.svg --json

# Multi-stage spur/helical/bevel compound gear-train synthesizer -> Lewis stress, contact ratio >= 1.2, watertight 3D assembly
freecad-rs geartrain gearbox.json --mesh gearbox.glb -o gearbox_report.json --json

# Structural modal vibration & natural frequency eigen-solver (spring-mass, Euler-Bernoulli beams, FEA frames)
freecad-rs modal cantilever_beam.json -o modal_report.json --json

# 3D fluid piping hydraulic pressure-drop solver (Darcy-Weisbach / Colebrook-White + pump power + watertight 3D mesh)
freecad-rs piping manifold.json --mesh manifold.glb -o hydraulics.json --json

# 2D sheet-metal laser-cut nesting & stock optimizer -> ready-to-cut SVG & layered DXF R12 sheets
freecad-rs nest production_batch.json --svg sheet0.svg --dxf sheet0.dxf --json

# Solve 2D/3D Truss or Euler-Bernoulli Frame Matrix FEA (displacements, reactions, buckling SF, equilibrium)
freecad-rs fea pratt_truss.json --json

# Solve steady-state 1D/2D/3D thermal conduction (composite walls, pipes, fin heat-sinks, 2D/3D grids)
freecad-rs thermal heat_model.json --json

# Build parametric Architectural BIM building -> watertight 3D GLB/STL/STEP + 2D floorplan SVG/DXF + BOM
freecad-rs arch house.json -o house.glb --svg floorplan.svg --dxf floorplan.dxf --bom bom.json --json

# Parse ISO IGES 5.3 entities (100/110/116/124/126) and optionally extrude closed XY profile to 3D solid
freecad-rs import-iges profile.igs --pad 10 -o profile.step --json

# Solve 4-bar linkages, slider-crank pistons, multi-stage/planetary gear trains, and articulated arm FK/IK
freecad-rs kinematics linkage_or_arm.json --json

# Generate watertight ISO 21771 spur/helical gears, meshing gear pairs, ISO 4017 bolts, ISO 4032 nuts, ISO 7089 washers & DIN 625 bearings
freecad-rs stdpart --kind spur-gear --module 2.0 --teeth 20 --bore 10 -o gear_z20.step --json
freecad-rs stdpart --kind gear-pair --module 2.0 --teeth 16 --teeth2 32 --backlash 0.05 --json
freecad-rs stdpart --kind hex-bolt --size M8 --length 30 -o m8x30.step --json
freecad-rs stdpart --kind bearing --bearing 6204 -o bearing_6204.glb --json

# GD&T 1D/3D tolerance stack-up (WC/RSS/Modified-RSS/100k Xoshiro256**/PCG64 Monte-Carlo Cpk/DPMO), ISO 286 fits & STEP AP242 PMI
freecad-rs tolerance --fit H7/g6 --nominal 20 --json
freecad-rs tolerance --chain stack.json --samples 100000 --prng xoshiro256ss --modified-rss-factor 1.5 --json
freecad-rs tolerance --chain stack_3d.json --vector-3d --prng pcg64 -o stack3d_report.json --json
freecad-rs tolerance --mesh housing.stl --pmi pmi.json --fit H7/p6 --nominal 20 -o housing_pmi.step --json
freecad-rs tolerance --extract-pmi housing_pmi.step --json

# Parametric Disk Cam & Follower synthesizer (Cycloidal/SHM/3-4-5/4-5-6-7 SVAJ, pressure angle, undercut -> 3D STL/STEP + DXF R12 + SVG)
freecad-rs cam cycloidal_cam.json --mesh cam.step --dxf cam_profile.dxf --svg cam.svg --json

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

# Heal & repair noisy/corrupted meshes (Union-Find weld, degenerates/fins, BFS outward winding, hole capping -> watertight proof)
freecad-rs repair broken.obj -o clean.stl --tol 1e-5 --json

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

- **Current Scoreboard:** `315/315` (`100.0%`) passing across 57 categories (`primitives`, `sketch_solver`, `features_pad`, `features_revolve`, `features_engineering`, `features_mechanical`, `boolean_csg`, `parametric_dag`, `parametric_expressions`, `dxf_import`, `file_io`, `export_gltf_3mf`, `step_interchange`, `step_pmi`, `step_ap242_stress`, `iges_exchange`, `fcstd_archive`, `drawings_2d`, `drawings_hlr`, `sheet_metal`, `sheet_enclosure`, `sheet_nesting`, `slicer_gcode`, `structural_section`, `structural_fea`, `frame_fea_3d`, `plane_fea_2d`, `composite_laminate`, `helical_spring`, `bolted_flange`, `cam_synthesis`, `tolerance_stackup`, `mesh_repair`, `modal_vibration`, `fluid_piping`, `thermal_analysis`, `arch_bim`, `cam_cnc`, `surface_cam_3axis`, `beam_stress`, `assembly_bom`, `mesh_ops`, `kinematics_linkages`, `kinematics_arm`, `iso_standards`, `gear_train`, `power_drives`, `gdt_tolerance`, `manufacturing_e2e`, `mechanical_e2e`, `structural_bim_e2e`, `multidiscipline_e2e`, `nurbs_geometry`, `assembly_mates`, `mass_diagnostics`, `security_hardening`, `benchmark`).
- **Measured Performance (`--release` via `./scripts/bench.sh`):**
  - Full 315-fixture geometric, engineering, composite CLT, 3-axis surface CAM, planetary/belt power drives, continuum FEA, cam synthesis, 100k statistical tolerance, mesh healing, multi-physics & BIM parity corpus: **16,414.38 ms/iter** (`328,287.70 ms` for 20 iterations / 6,300 evaluations; single release verify: **14,599.08 ms**).
  - **Composite CLT `[A][B][D]` & FPF Solver (`laminate.rs`)**: Orthotropic `[Q]`/`[Q_bar]` invariants (`Q11=181811.1 MPa`, `inv_err=2.13e-15`) **46 µs**; quasi-isotropic symmetric `[0/45/-45/90]s` (`B_max=6.82e-13`, `Ex=69675.7 MPa`, `Gxy=26880.4 MPa`, `inv_err=2.22e-16`) **56 µs**; unsymmetric cross-ply `[B]` coupling warping (`B11=-5358.28 N` exact) **15 µs**; pure bending & Clapeyron energy (`err=1.48e-16`) **15 µs**; 5 elementary uniaxial FPF modes Tsai-Wu/Tsai-Hill/Max-Stress (`max_RF_rel_err=1.95e-16`) **52 µs**; off-axis combined biaxial+shear FPF (`RF_tw=1.951`, `RF_th=2.154`, `RF_ms=2.188`) **101 µs**; isotropic von Mises equivalence (`err=2.15e-16`) **20 µs**; thermal residual cure warping **31 µs**; 6 presets + watertight 3D laminate plate (`Euler=2`) **171 µs**.
  - **3-Axis Ball-End Surface Finishing CAM (`surface_cam.rs`)**: Exact scallop height & inverse stepover (`max_abs_err=8.60e-16 mm`) **5 µs**; spherical dome 29-pass raster (`6,659` CL pts, `gouges=0`, `rad_err=7.11e-15`, `h=0.12702 mm`) **25.36 ms**; spherical dome 9 closed constant-Z waterlines (`z_dev=0.0`, `gouges=0`) **15.81 ms**; cylindrical concave fillet over-sized cutter clearance (`gouges=0`) **63.69 ms**; hyperbolic paraboloid saddle 45° raster + waterline (`gouges=0`) **188.71 ms**; NACA 2412 airfoil wing finishing (`wing_wt=true`, `gouges=0`) **959.34 ms**; freeform B-Spline/NURBS raster + waterline + SVG (`gouges=0`) **2,111.71 ms**; intentional `-0.50/-0.05 mm` gouge verifier **21.65 ms**; ZigZag vs OneWay Fanuc G-code **20.82 ms**; quadratic scallop convergence (`4.132x / 4.031x`) **51.54 ms**.
  - **Planetary Gearbox & Belt/Pulley Drives (`drives.rs`)**: Fixed-ring `4:1` planetary (`clr=22.4 mm`, `SF=5.84`, watertight & collision-free `11,232` tris) **81.68 ms**; all 6 Willis modes exact **35 µs**; phasing & tip-clearance guards **9 µs**; 3- vs 5-planet load sharing (`Wt=667/400 N`, `5p_wt=true`, `coll_free=true`) **282.97 ms**; V-belt pitch length / wrap / tensions (`L=1363.88 mm`, `T1=321.0 N`, `P_rated=3802 W`) **12 µs**; Newton-Raphson inverse center distance (`err=2.27e-13 mm`) **9 µs**; synchronous timing belt (`180T`, `z_mesh=11`, `wt=true`) **28.42 ms**; V-belt vs flat-belt wedge capacity **22 µs**; high-speed centrifugal optimum (`Fc=Tmax/3`) **5 µs**; belt + planetary 3D STL/STEP round-trip **2,151.87 ms**; E2E aerospace wing CLT + mold 3-axis CAM + `8:1` actuator drive **1,660.08 ms**; Pass-13 combined benchmark **104.30 ms**.
  - **Parametric Disk Cam & Follower Synthesizer (`cam.rs`)**: Cycloidal exact SVAJ (`v=192.0 mm/s`, `a=3619.1 mm/s²`, `cont_a=true`, `fin_j=true`, `alpha=14.16°`) **2.79 ms**; SHM impulse-jerk vs Cycloidal comparison (`a_jump=24.30` vs `7.6e-15`) **2.61 ms**; 3-4-5 `C^2` & 4-5-6-7 `C^3` (`j_jump=0.0`, `cont_j=true`) **1.19–1.31 ms**; curvature/undercut check (`kappa_err=1.04e-9`, `rho_min=16.49<=22` flagged) **1.72 ms**; watertight solid (`Euler=2`) + bored (`Euler=0`) STL & STEP AP242 round-trip **74.09 ms**; DXF R12 profile + DXF-to-Pad volume round-trip **3.96 ms**.
  - **Assembly Tolerance Stack-Up & 100k Monte Carlo (`tolerance.rs`)**: 100,000-sample `Xoshiro256**` pure-Normal convergence (`rss_sd=0.06557`, `mc_sd=0.06550`, `Cpk=1.000`, `Ppk=1.001`, `DPMO=2699.8`) **58.76 ms** (2x runs for determinism check); 100k `PCG64` mixed Normal/Uniform/Triangular **26.49 ms**; Six-Sigma `erfc` DPMO reference (`2s..6s`, `max_rel_err=2.51e-7`) **17 µs**; 3D radial 100k `Xoshiro256**` + sensitivity ranking **33.05 ms**; Modified-RSS Bender sweep **450 µs**.
  - **Watertight Mesh Healing & Hole-Filling Engine (`mesh_repair.rs`)**: Exploded noisy cylinder soup Union-Find weld (`318` welded, `open:384->0`, `Euler=2`, order-invariant) **4.23 ms**; degenerates/duplicates/non-manifold fins cleanup **143 µs**; dual opposite + folded 90° corner dihedral-aware hole recovery (exact `8000.0 mm³`) **269 µs**; 32-edge missing cylinder end-cap centroid-fan (`open:32->0`, `Euler=2`) **1.85 ms**; 6-edge concave L-shape ear-clipping (`7560.0 mm³` exact) **263 µs**; genus-1 torus (`Euler=0`) + dual disconnected shells (`Euler=4`) **13.77 ms**; full Pass-12 benchmark (C3 cam + 100k MC + 32-edge cap healing) **16.00 ms**.
  - **2D Continuum Plane-Stress/Strain CST FEA (`plane_fea.rs`)**: `6x6` CST stiffness symmetry & 3 rigid-body nullspace (`sym=0.00e0`, `null=1.42e-15`, `cw_inv=8.90e-17`) **14 µs**; uniaxial tension structured + distorted patch test (`stress_err=7.39e-13`, `ux_err=6.25e-17`) **372 µs**; Plane-Strain vs Plane-Stress (`ex_ratio=0.910000` exact, `sz=30.00 MPa`, `vm=88.882 MPa`) **333 µs**; pure shear patch test (`tau=50.0`, `s1=+50`, `s2=-50`, `45.0°`, `max_err=1.83e-12`) **211 µs**; plate with central circular hole (`Kt_vm=2.953`, `Kt_s1=2.980`, `min_sy=-96.3 MPa`, RCM skyline bw=87) **3.87 ms**; quarter-symmetry Kirsch convergence (`Kt=2.848 -> 3.040`, `clapeyron=2.05e-15`) **2.09 ms**; double-edge notched plate (`Kt=2.720 -> 4.583`) **5.34 ms**; color-mapped SVG von Mises stress contour plot (`59 KB`, 288 tris, deterministic) **3.24 ms**.
  - **Parametric Helical Springs (`spring.rs`)**: Compression Wahl `Kw=1.18402`, rate `k=7.2601 N/mm`, `tau=482.41 MPa`, `f_surge=232.3 Hz` (all 4 end styles) **8 µs**; buckling slenderness (`FF=5.25`, `FH=3.71`, `HH=2.63`, `Free=1.31`) **6 µs**; Modified Goodman fatigue SF **5 µs**; watertight 3D compression coil (`Euler=2`, 4,640 tris, STL + STEP AP242 round-trip) **173.66 ms**; torsion spring (`Ki=1.10268`, `k=1199.78 N·mm/rad`) **9 µs** + watertight 3D tangential legs & coil (`Euler=2`, GLB) **29.80 ms**.
  - **ASME / VDI 2230 Bolted Flange Joints (`flange.rs`)**: DN100 `8x M16` preload/gasket/separation (`At=156.67 mm²`, `Fi=65,801 N`, `T=210.6 Nm`, `Cj=0.570`, `sep_sf=36.89`) **6 µs**; pressure sweep leakage + exact separation (`P_sep=92.22 MPa`, `n_sep=1.000000`) **17 µs**; combined tension/shear/torque/bending (`vm=610.2 MPa`, `slip_sf=1.89`) **5 µs**; watertight 3D flat-plate assembly (`6x M12`, `Euler=-12`, vol err `0.47%`, 8,352 tris) **17.40 ms**; watertight 3D raised-hub assembly (`8x M16`, `Euler=-16`, vol err `0.53%`, STL + GLB + STEP AP242) **312.87 ms**.
  - **3D 6-DOF Euler-Bernoulli Frame FEA (`frame_fea.rs`)**: `12x12` stiffness symmetry & 6 rigid-body nullspace (`9.90e-19`, `detR=1.000000`) **16 µs**; 3D cantilever tip loads (`PL^3/3EI`, `PL^2/2EI` exact) **29 µs**; simply-supported UDL (`5wL^4/384EI` on 1-el & 4-el) **63 µs**; 3D steel portal frame (`SF=1.63`) **28 µs**; 48-DOF 4-leg industrial space-frame table (`eq_res=1.20e-10`) **65 µs**; Clapeyron 2-span continuous beam **22 µs**.
  - **Parametric Sheet-Metal Enclosure (`enclosure.rs`)**: U-channel + lid watertight `Euler=(2,2)` + STL/STEP/DXF **2.77 ms**; flanged enclosure with 6 circular holes + 10 vent slots (`Euler=-30`, exact `2749.6/2749.6 mm³` removed volume) **5.05 ms**; 4-set (8-blank) laser-cut nested layout DXF R12 + SVG **2.49 ms**; K-factor sweep + STEP AP242 round-trip (`vol_err=3.70e-11`) **13.23 ms**.
  - **Compound Gear-Train Synthesizer (`geartrain.rs`)**: 2-stage `9:1` spur reducer (`min_cr=1.623`, `Lewis=92.3 MPa`, watertight 3D) **22.23 ms**; 90° straight bevel pair (`cones=26.57°/63.43°`, `cr=1.692`, watertight 3D frustums) **12.76 ms**; 3-stage hybrid Helical->Spur->Bevel (`12.5:1`, 6 watertight gears + GLB round-trip) **222.50 ms**; E2E skid frame FEA + cabinet enclosure + 2-stage gearbox **60.68 ms**.
  - **STEP AP242 Analytical + B-Spline Stress (`step.rs`)**: Analytical cylinder & cone frustum convergence (`seg=24->64`, `Euler=2`) **2.31 ms**; analytical sphere (`Euler=2`) & torus (`Euler=0`) **21.66 ms**; bicubic `B_SPLINE_SURFACE_WITH_KNOTS` round-trip (`bbox_diff=1.77e-9`) **2.23 ms**; mixed PMI + analytical sweep (`vol_diff=4.13e-11`) **18.28 ms**.
  - **Structural Modal Vibration Eigen-Solver (`modal.rs`)**: 1-DOF/2-DOF exact spring-mass (`M_orth=0.00e0`) **22 µs**; 5-DOF chain orthogonality & modal mass conservation (`M_orth=4.44e-16`) **33 µs**; 16-element steel cantilever vs analytical (`f_1=16.710 Hz` err `1.31e-7`, `f_2` err `5.11e-6`, `f_3` err `3.98e-5`) **1.44 ms**; 20-element simply-supported beam `1 : 4.0000 : 9.0003` harmonics **2.58 ms**; direct 2D portal frame + 3D tripod FEA modal (`orth=4.44e-16`) **86 µs**.
  - **3D Fluid Piping & Hydraulic Network Solver (`piping.rs`)**: Laminar SAE 30 oil Hagen-Poiseuille (`dP=75,620.2 Pa` exact, `watertight=true`, `Euler=0`) **612 µs**; turbulent Water 20°C Colebrook-White (`Re=190,262`, `f=0.01865`, `cb_res=7.99e-15`) **213 µs**; 3D 4-elbow manifold with tees & valves (`K=16.80`, `watertight=true`) **4.14 ms**; parallel 2-branch flow-balanced network (`q_err=1.91e-16`, `dh_err=5.77e-15 m`) **3.45 ms**; coupled thermo-fluid 3D piping + insulated radial heat loss + GLB **8.06 ms**.
  - **2D Sheet-Metal Laser-Cut Nesting (`nest.rs`)**: Exact 20-tile `1000x2000 mm` stock packing (**100.00% utilization**, zero overlaps) **84 µs**; `3.0 mm` kerf + `10.0 mm` margin on `1220x2440 mm` stock **20 µs**; 45-part multi-sheet batch **152 µs**; E2E 3-part sheet-metal unfold -> 24-part nested layout (40 preserved bend lines) -> DXF R12 + SVG **977 µs**; E2E steel frame -> static FEA -> modal vibration -> 3D Assembly BOM + STEP AP242 **250 µs**.
  - **2D/3D Truss & Frame Direct-Stiffness FEA (`fea.rs`)**: 4-bay Pratt bridge truss + Euler buckling (`TC12=-160,000 N`, `V2=0.00 N`, `min_buck_SF=1.619`) **108 µs**; 3-bay Warren truss **89 µs**; indeterminate 3-bar truss (`< 1e-9` rel err) **33 µs**; 3D space-frame tripod truss (`eq_M=3.73e-9`) **40 µs**; 2D portal frame **47 µs**; 3D 6-DOF cantilever frame **34 µs**.
  - **Steady-State 1D/2D/3D Thermal Conduction (`thermal.rs`)**: 1D composite wall / insulated pipe / 10-fin aluminum heat-sink (`R_th=0.494 K/W`, `eta=0.9206`) **5–6 µs**; 2D `31x25` Laplace Fourier conduction grid (`max_abs_err=0.02138°C`, `balance_res=5.64e-11 W`) **2.26 ms**; 2D Dirichlet/Neumann/Convective plate (`Q=800.000 W` exact, `res=1.19e-10 W`) **152 µs**; 3D `11x9x9` PCG thermal block (15 iters, `res=1.13e-9`) **447 µs**.
  - **Parametric Architectural BIM & ISO IGES (`arch.rs`, `iges.rs`)**: 4-wall mitered room + door + 2 windows + slab (`watertight=true`, `net_wall=44.55 m²`, `concrete=13.278 m³`) **527 µs**; L-shaped house + ISO A4 SVG & DXF R12 floorplan **853 µs**; complete house BIM -> GLB + STL + STEP AP242 + SVG + DXF + BOM **20.24 ms**; IGES 5.3 parser (Types 100/110/116/124/126, NURBS `r_err=2.74e-12`) **71–262 µs**; E2E Arch roof truss -> 2D FEA buckling **1.56 ms**; E2E Arch walls -> thermal heat-loss + IGES floorplan round-trip **749 µs**.
  - **Mechanical Kinematics, ISO Standards & GD&T (`kinematics.rs`, `standards.rs`, `tolerance.rs`)**: Grashof 4-bar 181-pose sweep **89 µs**; ISO 21771 meshing gear pair + DIN 625 `6204` bearing **20.44 ms**; 1D `N=10,000` Monte-Carlo stack-up + ISO 286 fits **1.29 ms**; STEP AP242 semantic PMI round-trip **3.82 ms**; robotic arm IK -> beam stress -> CNC G-code -> STEP PMI **2.80 ms**.
- **Modes:**
  - `cargo run -p freecad_rs-parity -- verify` — runs the Rust engine against all 315 recorded fixtures & invariants, regenerates `PARITY.md` and `parity/parity-report.json`.
  - `cargo run -p freecad_rs-parity -- verify --live-oracle` — runs both the upstream oracle and the Rust binary side-by-side and diffs outputs/side-effects directly.
  - `./scripts/verify-parity.sh` — full local & CI quality gate (`fmt`, `clippy -D warnings`, 130 unit + `proptest` + CLI integration tests, 315-fixture parity harness, release binary build).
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
- [x] 2D/3D Truss & Euler-Bernoulli Frame Direct-Stiffness Structural FEA Solver (global stiffness matrix `K`, equilibrated Cholesky factorization, nodal displacements `u`, reactions `R = K*u - F`, Euler buckling `P_cr`, yield/buckling safety factors, 6-component global equilibrium, mechanism rejection)
- [x] Steady-State 1D/2D/3D Thermal Conduction & Fin Heat-Sink Analyzer (composite walls with parallel thermal bridges, radial cylindrical pipes, fin heat-sink arrays, banded-LU 2D Dirichlet/Neumann/Convective grids, and Jacobi-PCG 3D thermal conduction blocks)
- [x] Parametric Architectural BIM Workbench (mitered walls, watertight Boolean-cut doors & windows, floor slabs, concrete stairs with Blondel check, gabled roof trusses with direct FEA export, GLB/STL/STEP AP242, ISO A4 dimensioned 2D floorplan SVG & DXF R12, and `m^2`/`m^3` Material Take-Off BOM)
- [x] ISO IGES 5.3 Fixed-80-Column Parser & Exporter (`S/G/D/P/T` sections, Points `116`, Lines `110`, Circular Arcs `100`, Rational B-Splines `126` -> `NurbsCurve`, chained Transformation Matrices `124` with cycle & bounds guards, plus `iges_to_pad` 3D extrusion)
- [x] Structural Modal / Natural Frequency Eigen-Solver (generalized Cholesky-Jacobi `K*phi = omega^2*M*phi` with Demmel-Veselić relative accuracy for multi-DOF spring-mass chains, consistent/lumped Euler-Bernoulli beams verified against closed-form analytical harmonics, and direct 2D/3D FEA frame & truss modal analysis)
- [x] 3D Fluid Piping & Hydraulic Pressure-Drop Network Solver (watertight swept hollow `Euler=0` / solid `Euler=2` 3D pipe meshes with circular fillet elbows, exact `Re`, laminar `64/Re` vs implicit Colebrook-White / Darcy-Weisbach friction, major + minor elbow/tee/valve losses, elevation head, pump power, and series/parallel flow-balanced networks)
- [x] 2D Sheet-Metal Laser-Cut Nesting & Stock Optimizer (deterministic MaxRects/BLF multi-sheet packing on standard stock with laser kerf clearance, `0°/90°/180°/270°` rotations, self-verified zero overlaps & 100% bounds containment, preserved bend lines, and ready-to-cut SVG & AutoCAD DXF R12 export)
- [x] 3D 6-DOF Euler-Bernoulli Frame / Beam Matrix FEA Solver (`12x12` local stiffness, 3D direction-cosine rotation `T`, consistent UDL equivalent nodal load vectors, fixed/pinned/roller/prescribed BCs, internal envelopes, von Mises stress, safety factor, and `< 1e-6` static equilibrium)
- [x] Parametric Sheet-Metal Enclosure Generator (U-channel chassis + wrap-around lid, bend reliefs, K-factor unfolding, circular mounting flange holes, sidewall vent slots, watertight 3D STL/STEP + DXF R12 + nested sheet-metal layout)
- [x] Multi-Stage Spur/Helical/Bevel Compound Gear-Train Synthesizer (overall ratio, RPM/torque/power, center & bevel cone distances, transverse contact ratio `>= 1.2` check, Lewis tooth bending stress & safety factor, and watertight 3D meshing assembly export)
- [x] STEP AP242 Analytical (`CYLINDRICAL_SURFACE`, `CONICAL_SURFACE`, `SPHERICAL_SURFACE`, `TOROIDAL_SURFACE`) & `B_SPLINE_SURFACE_WITH_KNOTS` B-Rep Export and Round-Trip Conservation Stress Suite
- [x] 2D Continuum Plane-Stress / Plane-Strain CST Finite Element Solver (`k_e = t*A*B^T*D*B`, RCM Skyline Cholesky, structured/hole/Kirsch/notched 2D mesh generators, principal & von Mises stresses, static equilibrium, and color-mapped SVG stress contour plots)
- [x] Parametric Helical Compression & Torsion Spring Engineering (`C`, Wahl `K_w`, rate `k`, solid height, buckling slenderness `L_0/D`, Modified Goodman fatigue SF, surge frequency) & Watertight 3D Swept Coil/Leg STL/STEP/GLB Generator
- [x] ASME / VDI 2230 Bolted Flange Joint Engineering (preload, tightening torque, stiffness factor `C_j`, gasket seating/crush/operating seal, separation SF, bolt shear/tensile/von Mises & slip SF) & Watertight 3D Perforated Flat/Raised-Hub Flange Assembly Generator (`Euler = -2*N_b`)
- [x] Parametric Disk Cam & Follower Motion-Law Synthesizer (Cycloidal, Simple Harmonic, 3-4-5 `C^2` & 4-5-6-7 `C^3` Polynomial SVAJ kinematics, transition continuity & finite/zero-jump jerk proof, pressure angle `alpha_max <= 30°` & eccentric offset, curvature/undercut `rho_min > R_roller`, watertight 3D STL/STEP + DXF R12/SVG profiles)
- [x] Assembly 1D/3D Tolerance Stack-Up & Seeded 100k Monte Carlo Analyzer (Worst-Case, RSS, Bender/Gilson Modified RSS, deterministic `Xoshiro256**` & `PCG64` 100,000-sample Normal/Uniform/Triangular Monte Carlo, `Cp`/`Cpk`/`Pp`/`Ppk`, high-precision `erfc` Six-Sigma DPMO, and ranked per-feature `%` variance sensitivity Pareto)
- [x] Watertight Mesh Healing & Hole-Filling Engine (order-invariant Union-Find vertex welding, pre/post degenerate sliver & non-manifold fin cleanup, BFS outward winding propagation, dihedral-aware ear-clipping & centroid-fan boundary-loop hole capping, proven `open_edges == 0` / positive signed volume / exact Euler characteristic)
- [x] Composite Classical Lamination Theory (CLT) `[A][B][D]` Stiffness & First-Ply Failure Solver (orthotropic `[Q]`/`[Q_bar]`, symmetric/unsymmetric 6x6 `[A][B][D]`, thermal cure residual warping, Tsai-Wu / Tsai-Hill / Maximum-Stress FPF Reserve Factors, isotropic von Mises equivalence, layup shorthand parser, 6 aerospace presets, and watertight 3D laminate plate coupons)
- [x] 3-Axis Ball-End Surface Finishing CAM & Zero-Gouge Verifier (exact scallop height & inverse stepover, Raster Parallel ZigZag/OneWay & Constant-Z Waterline finishing over Spherical Domes, Cylindrical Fillets, Saddles, NACA Airfoil Wings, and Freeform B-Spline/NURBS surfaces, zero-gouge verifier, SVG preview, and GRBL/Fanuc G-code)
- [x] Epicyclic Planetary Gearbox & Belt/Pulley Drive Synthesizer (all 6 Willis epicyclic modes, phasing & adjacent planet clearance enforcement, multi-planet load sharing & Lewis bending SF, V-Belt / Flat-Belt / Timing-Belt pitch length & Newton-Raphson center distance, wrap angles, centrifugal tension `F_c`, Euler-Eytelwein wedge capacity, timing-belt teeth-in-mesh, and watertight collision-free 3D STL/STEP assemblies)
- [ ] STEP trimmed NURBS surface face trimming (`PCURVE` UV-domain trimming), interactive GPU viewport

See [PARITY.md](./PARITY.md) for the live auto-generated scoreboard.

## Workspace Layout

```text
freecad-rs/
├── crates/
│   ├── freecad_rs-core/     # Pure Rust CAD/CAE/CAM/BIM kernel (Composite CLT [A][B][D] + Tsai-Wu/Tsai-Hill/Max-Stress FPF, 3-Axis Ball-End Surface Finishing CAM + Zero-Gouge Verifier, Epicyclic Planetary Gearbox & V-Belt/Flat-Belt/Timing-Belt Drives, Disk Cam & Follower Synthesizer, 1D/3D Modified-RSS & 100k Xoshiro/PCG Monte Carlo Tolerance Stack-Up, Watertight Mesh Healing & Hole-Filling, 2D CST Plane-Stress/Strain FEA + SVG Contours, Helical Compression/Torsion Springs, ASME/VDI Bolted Flanges, 3D 6-DOF Frame FEA, Parametric Sheet-Metal Enclosures, Multi-Stage Spur/Helical/Bevel Gear Trains, Analytical+BSpline STEP AP242, Modal Vibration Eigen-Solver, 3D Fluid Piping Darcy-Weisbach/Colebrook-White, 2D Laser-Cut Sheet Nesting, 2D/3D FEA & Buckling, 1D/2D/3D Thermal Conduction & Fin Heat-Sink, Architectural BIM & Floorplans, ISO IGES 5.3, Kinematics FK/IK & Linkages, ISO 21771 Gears & Fasteners/Bearings, GD&T Tolerance & ISO 286 Fits, STEP AP242 PMI, CAM 2.5D/GRBL, Beam Stress/Materials, Assembly BOM/Explode, Loop Subdiv/QEM, Spreadsheet/VarSet, Sheet Metal, HLR Drawings, Slicer/G-code, Cross-Section Ix/Iy, DXF, STEP, glTF/GLB/3MF, NURBS, .FCStd, CSG, Sketch, Mass/Repair, Parallel DAG) + 124 unit & proptest tests
│   ├── freecad_rs-cli/      # CLI binary (`freecad-rs build|laminate|surface-cam|drive|plane-fea|spring|flange|frame-fea|enclosure|geartrain|modal|piping|nest|fea|thermal|arch|import-iges|kinematics|stdpart|tolerance|cam|stress|bom|subdivide|decimate|drawing|sheetmetal|slice|section|import-step|import-dxf|inspect|repair|check-assembly|diff`) + 6 end-to-end integration tests
│   └── freecad_rs-parity/   # Differential parity harness, benchmark runner, PARITY.md generator
├── parity/
│   ├── manifest.json          # 315-fixture registry across 57 CAD/CAE/CAM/BIM/Multi-Physics categories
│   ├── parity-report.json     # Auto-generated JSON parity metrics
│   └── fixtures/              # Realistic parametric CAD, Modal, Piping, Nesting, FEA, Thermal, Arch BIM, IGES, Kinematics, Standards & GD&T fixtures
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

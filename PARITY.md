# Parity Scoreboard — freecad-rs

Upstream target: `FreeCAD/FreeCAD (C++/OpenCASCADE + Python)`

**Recorded Corpus Score:** `62/62` (100.0%) — Total eval time: `1921.84 ms`

### Category Summary

| Category | Passed | Total |
|---|---:|---:|
| `assembly_mates` | 2 | 2 |
| `benchmark` | 3 | 3 |
| `boolean_csg` | 3 | 3 |
| `drawings_2d` | 2 | 2 |
| `dxf_import` | 2 | 2 |
| `export_gltf_3mf` | 2 | 2 |
| `fcstd_archive` | 2 | 2 |
| `features_engineering` | 9 | 9 |
| `features_mechanical` | 5 | 5 |
| `features_pad` | 2 | 2 |
| `features_revolve` | 3 | 3 |
| `file_io` | 1 | 1 |
| `mass_diagnostics` | 2 | 2 |
| `nurbs_geometry` | 1 | 1 |
| `parametric_dag` | 1 | 1 |
| `parametric_expressions` | 2 | 2 |
| `primitives` | 5 | 5 |
| `security_hardening` | 3 | 3 |
| `sketch_solver` | 4 | 4 |
| `step_interchange` | 8 | 8 |

### Fixture Results

| Case | Category | Status | Time (us) | Detail |
|---|---|---|---:|---|
| `01_extruded_box` | `primitives` | PASS | 61 | tris=12 vol=6000.000 area=2200.000 wt=true euler=2 |
| `02_cylinder_and_translate` | `primitives` | PASS | 357 | tris=256 vol=784.137 area=470.861 wt=true euler=2 |
| `03_sphere_primitive` | `primitives` | PASS | 6548 | tris=3968 vol=4171.996 area=1254.115 wt=true euler=2 |
| `04_cone_frustum_primitive` | `primitives` | PASS | 347 | tris=256 vol=1216.981 area=677.955 wt=true euler=2 |
| `05_torus_primitive` | `primitives` | PASS | 5461 | tris=4096 vol=5012.769 area=2520.031 wt=true euler=0 |
| `06_sketch_right_triangle` | `sketch_solver` | PASS | 110 | res=1.04e-12 iters=5 dof=0 status=FullyConstrained |
| `07_sketch_constrained_bracket` | `sketch_solver` | PASS | 127 | res=6.73e-10 iters=3 dof=0 status=FullyConstrained \| pad: tris=20 vol=3200.000 area=1600.000 wt=true euler=2 |
| `08_sketch_concentric_circles` | `sketch_solver` | PASS | 78 | res=8.02e-10 iters=3 dof=0 status=FullyConstrained |
| `09_pad_l_shape` | `features_pad` | PASS | 99 | tris=20 vol=3840.000 area=1712.000 wt=true euler=2 |
| `10_pad_polygon_symmetric` | `features_pad` | PASS | 39 | tris=20 vol=3117.691 area=1239.615 wt=true euler=2 |
| `11_revolve_cylinder` | `features_revolve` | PASS | 497 | tris=256 vol=1693.736 area=791.091 wt=true euler=2 |
| `12_revolve_vase` | `features_revolve` | PASS | 922 | tris=384 vol=1356.034 area=626.617 wt=true euler=2 |
| `13_revolve_torus` | `features_revolve` | PASS | 1232 | tris=512 vol=1003.696 area=1004.301 wt=true euler=0 |
| `14_csg_cut_plate_hole` | `boolean_csg` | PASS | 5178 | tris=476 vol=14876.280 area=4951.642 wt=true euler=0 |
| `15_csg_union_overlap` | `boolean_csg` | PASS | 334 | tris=28 vol=1500.000 area=800.000 wt=true euler=2 |
| `16_csg_common_intersection` | `boolean_csg` | PASS | 287 | tris=26 vol=336.000 area=292.000 wt=true euler=2 |
| `17_dag_parametric_recompute` | `parametric_dag` | PASS | 1405 | init_eval=4 mut_eval=3 mut_skip=1 vol1=5680.00 vol2=5520.00 wt=true |
| `18_stl_obj_step_roundtrip` | `file_io` | PASS | 3836 | hd_bin=3.32e-14 hd_ascii=5.30e-14 hd_obj=4.78e-14 step_faces=68 euler=2 |
| `19_bench_50_feature_dag` | `benchmark` | PASS | 996 | nodes=50 full=285us inc=144us(eval=2,skip=48) vol1=640.0 vol2=1280.0 |
| `20_step_ap214_brep_roundtrip` | `step_interchange` | PASS | 4851 | schema=AUTOMOTIVE_DESIGN ents=773 dangling=0 faces=44 verts=24 hd=4.49e-15 vol=2874.67 euler=2 |
| `21_step_ap242_csg_solid` | `step_interchange` | PASS | 55925 | schema=AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF ents=6141 dangling=0 faces=360 verts=180 hd=5.75e-9 vol=8223.54 euler=0 |
| `22_fcstd_zip_roundtrip` | `fcstd_archive` | PASS | 46242 | zip=7813B objs=4 vol=11216.84 hd=2.12e-9 wt=true mut_vol=14216.84 mut_eval=3 |
| `23_fcstd_native_xml_sketch_pad` | `fcstd_archive` | PASS | 737 | fcstd_objs=4 schema=4 \| tris=40 vol=2000.000 area=1040.000 wt=true euler=2 |
| `24_feature_chamfer_box` | `features_engineering` | PASS | 109 | tris=44 vol=2874.667 area=1132.379 wt=true euler=2 |
| `25_feature_chamfer_vertical` | `features_engineering` | PASS | 74 | tris=28 vol=6984.000 area=2279.647 wt=true euler=2 |
| `26_feature_fillet_box_smooth` | `features_engineering` | PASS | 5551 | tris=3468 vol=5766.915 area=1792.147 wt=true euler=2 |
| `27_feature_loft_sections` | `features_engineering` | PASS | 131 | tris=12 vol=3500.000 area=1448.683 wt=true euler=2 |
| `28_feature_polar_pattern_and_mirror` | `features_engineering` | PASS | 172 | tris=72 vol=576.000 area=768.000 wt=true euler=12 |
| `29_feature_shell_hollow_enclosure` | `features_engineering` | PASS | 86 | tris=28 vol=3592.000 area=3792.000 wt=true euler=2 |
| `30_drawing_svg_orthographic` | `drawings_2d` | PASS | 366 | views=4 visible=42 hidden=3 dims=8 bytes=6392 |
| `31_drawing_dxf_r12_projection` | `drawings_2d` | PASS | 343 | ver=AC1009 layers=4 lines=46(vis=35) texts=8 bytes=4825 |
| `32_sketch_tangent_symmetric_angle` | `sketch_solver` | PASS | 117 | res=6.41e-11 iters=4 dof=0 status=FullyConstrained |
| `33_bench_100_feature_parallel_dag` | `benchmark` | PASS | 95662 | nodes=101 seq=53442us par=23021us speedup=2.32x tris=7440 vol=46727.61 exact_match=true |
| `34_step_roundtrip_box` | `step_interchange` | PASS | 2945 | schema=AUTOMOTIVE_DESIGN ents=229 vol=3750.000 vol_rel=0.00e0 area_rel=0.00e0 bbox_err=0.00e0 hd=4.44e-15 wt=true euler=2 |
| `35_step_roundtrip_cylinder` | `step_interchange` | PASS | 25205 | analytical_ents=35 rt_ents=3221 hd=4.07e-9 vol_rel=1.18e-10 \| tris=188 vol=2255.493 area=978.993 wt=true euler=2 |
| `36_step_roundtrip_csg_boolean` | `step_interchange` | PASS | 106495 | schema=AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF ents=7943 vol=5503.067 vol_rel=2.20e-11 area_rel=4.70e-11 bbox_err=0.00e0 hd=6.71e-9 wt=true euler=0 |
| `37_step_roundtrip_bracket` | `step_interchange` | PASS | 82550 | schema=AUTOMOTIVE_DESIGN ents=7637 vol=3844.709 vol_rel=2.81e-11 area_rel=4.04e-13 bbox_err=0.00e0 hd=6.95e-9 wt=true euler=0 |
| `38_nurbs_curve_and_surface` | `nurbs_geometry` | PASS | 181 | circle_rad_err=1.78e-15 len_rel=2.53e-5 seam=0.00e0 dome_z=2.000 tris=128 |
| `39_feature_sweep_3d_spline` | `features_engineering` | PASS | 575 | tris=324 vol=305.861 area=425.897 wt=true euler=2 |
| `40_feature_mirror_and_linear_pattern` | `features_engineering` | PASS | 138 | tris=96 vol=960.000 area=1184.000 wt=true euler=16 |
| `41_feature_hole_countersink_counterbore` | `features_engineering` | PASS | 32718 | tris=2620 vol=18297.464 area=5484.849 wt=true euler=0 |
| `42_assembly_mates_clearance` | `assembly_mates` | PASS | 220 | parts=4 mates=4 max_res=7.85e-17 iters=1 bp=0 inter=false inter_vol=0.000 |
| `43_assembly_interference_detection` | `assembly_mates` | PASS | 339 | parts=2 mates=1 max_res=0.00e0 iters=1 bp=1 inter=true inter_vol=600.000 |
| `44_mass_properties_inertia_tensor` | `mass_diagnostics` | PASS | 51 | vol=6000.00 mass=16200.00 com=[105.00,-40.00,35.00] I=[1755000.00,1350000.00,675000.00] |
| `45_mesh_diagnostics_and_winding_repair` | `mass_diagnostics` | PASS | 383 | wt:false->true svol:0.0->3498.7 flipped=22 dup_drop=0 euler=2 |
| `46_security_cyclic_step_rejection` | `security_hardening` | PASS | 84 | cyclic_rejected=true limit_rejected=true |
| `47_security_fcstd_zipbomb_traversal` | `security_hardening` | PASS | 1779 | traversal_rejected=true zipbomb_rejected=true |
| `48_spreadsheet_expressions_units` | `parametric_expressions` | PASS | 7227 | params=22 init_eval=6 vol1=14831.84 cyc_err=true mut_eval=2 mut_skip=4 vol2=14956.84 |
| `49_spreadsheet_cycle_and_incremental_dag` | `parametric_expressions` | PASS | 312 | params=12 init_eval=5 vol1=3000.00 cyc_err=true mut_eval=3 mut_skip=2 vol2=5000.00 |
| `50_dxf_r12_import_extrude` | `dxf_import` | PASS | 35809 | ver=AC1009 ents=5 loops=2 sk_pts=67 \| tris=4746 vol=5307.761 area=2350.374 wt=true euler=0 |
| `51_dxf_r2000_lwpolyline_revolve` | `dxf_import` | PASS | 8563 | ver=AC1015 ents=1 loops=1 sk_pts=29 \| tris=3712 vol=6420.341 area=3067.252 wt=true euler=0 |
| `52_feature_helix_coil_spring` | `features_mechanical` | PASS | 16318 | tris=6956 vol=1584.050 area=2147.894 wt=true euler=2 |
| `53_feature_iso_metric_thread` | `features_mechanical` | PASS | 16038 | tris=11616 vol=970.365 area=791.365 wt=true euler=2 |
| `54_feature_draft_tapered_pad` | `features_mechanical` | PASS | 86 | tris=12 vol=16656.498 area=4252.144 wt=true euler=2 |
| `55_feature_pocket_and_rib` | `features_mechanical` | PASS | 2187 | tris=186 vol=15938.000 area=5583.225 wt=true euler=2 |
| `56_feature_groove_revolve_cut` | `features_mechanical` | PASS | 15802 | tris=960 vol=10152.849 area=2984.433 wt=true euler=2 |
| `57_export_gltf_glb_roundtrip` | `export_gltf_3mf` | PASS | 41389 | glb=55196B gltf=74080B verts=1938 norms=1938 hd_glb=1.07e-6 hd_gltf=1.07e-6 euler=0 |
| `58_export_3mf_roundtrip` | `export_gltf_3mf` | PASS | 20108 | 3mf=5869B unit=millimeter objs=1 tris=588 hd=5.15e-9 wt=true euler=2 |
| `59_step_conical_spherical_toroidal` | `step_interchange` | PASS | 970994 | conical_frustum(tris=188,vol=1215.5,ok=true) \| spherical_solid(tris=2208,vol=4159.0,ok=true) \| toroidal_ring(tris=2304,vol=4670.1,ok=true) |
| `60_step_bspline_surface_and_multishell` | `step_interchange` | PASS | 10070 | bspline_dome_surface(tris=512,vol=88.2,ok=true) \| multishell_assembly_occurrences(tris=1920,vol=1030.5,ok=true) |
| `61_security_step_deep_parens_and_malformed` | `security_hardening` | PASS | 38 | step_depth=true comment=true str=true expr_depth=true glb=true dxf=true |
| `62_bench_50_feature_mechanical_assembly` | `benchmark` | PASS | 284958 | nodes=53 seq=147734us par=80265us inc=488us(eval=3,skip=50,speedup=302.7x) vol1=58072.6 vol2=61469.4 |

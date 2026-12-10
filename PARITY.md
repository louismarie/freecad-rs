# Parity Scoreboard — freecad-rs

Upstream target: `FreeCAD/FreeCAD (C++/OpenCASCADE + Python)`

**Recorded Corpus Score:** `280/280` (100.0%) — Total eval time: `7012.56 ms`

### Category Summary

| Category | Passed | Total |
|---|---:|---:|
| `arch_bim` | 5 | 5 |
| `assembly_bom` | 3 | 3 |
| `assembly_mates` | 2 | 2 |
| `beam_stress` | 5 | 5 |
| `benchmark` | 11 | 11 |
| `bolted_flange` | 7 | 7 |
| `boolean_csg` | 3 | 3 |
| `cam_cnc` | 5 | 5 |
| `cam_synthesis` | 12 | 12 |
| `drawings_2d` | 2 | 2 |
| `drawings_hlr` | 4 | 4 |
| `dxf_import` | 2 | 2 |
| `export_gltf_3mf` | 2 | 2 |
| `fcstd_archive` | 2 | 2 |
| `features_engineering` | 9 | 9 |
| `features_mechanical` | 5 | 5 |
| `features_pad` | 2 | 2 |
| `features_revolve` | 3 | 3 |
| `file_io` | 1 | 1 |
| `fluid_piping` | 8 | 8 |
| `frame_fea_3d` | 10 | 10 |
| `gdt_tolerance` | 3 | 3 |
| `gear_train` | 6 | 6 |
| `helical_spring` | 8 | 8 |
| `iges_exchange` | 4 | 4 |
| `iso_standards` | 7 | 7 |
| `kinematics_arm` | 2 | 2 |
| `kinematics_linkages` | 4 | 4 |
| `manufacturing_e2e` | 3 | 3 |
| `mass_diagnostics` | 2 | 2 |
| `mechanical_e2e` | 2 | 2 |
| `mesh_ops` | 3 | 3 |
| `mesh_repair` | 9 | 9 |
| `modal_vibration` | 8 | 8 |
| `multidiscipline_e2e` | 8 | 8 |
| `nurbs_geometry` | 1 | 1 |
| `parametric_dag` | 1 | 1 |
| `parametric_expressions` | 2 | 2 |
| `plane_fea_2d` | 11 | 11 |
| `primitives` | 5 | 5 |
| `security_hardening` | 22 | 22 |
| `sheet_enclosure` | 5 | 5 |
| `sheet_metal` | 5 | 5 |
| `sheet_nesting` | 7 | 7 |
| `sketch_solver` | 4 | 4 |
| `slicer_gcode` | 4 | 4 |
| `step_ap242_stress` | 4 | 4 |
| `step_interchange` | 8 | 8 |
| `step_pmi` | 1 | 1 |
| `structural_bim_e2e` | 2 | 2 |
| `structural_fea` | 7 | 7 |
| `structural_section` | 4 | 4 |
| `thermal_analysis` | 6 | 6 |
| `tolerance_stackup` | 9 | 9 |

### Fixture Results

| Case | Category | Status | Time (us) | Detail |
|---|---|---|---:|---|
| `01_extruded_box` | `primitives` | PASS | 48 | tris=12 vol=6000.000 area=2200.000 wt=true euler=2 |
| `02_cylinder_and_translate` | `primitives` | PASS | 194 | tris=256 vol=784.137 area=470.861 wt=true euler=2 |
| `03_sphere_primitive` | `primitives` | PASS | 3716 | tris=3968 vol=4171.996 area=1254.115 wt=true euler=2 |
| `04_cone_frustum_primitive` | `primitives` | PASS | 227 | tris=256 vol=1216.981 area=677.955 wt=true euler=2 |
| `05_torus_primitive` | `primitives` | PASS | 3380 | tris=4096 vol=5012.769 area=2520.031 wt=true euler=0 |
| `06_sketch_right_triangle` | `sketch_solver` | PASS | 84 | res=1.04e-12 iters=5 dof=0 status=FullyConstrained |
| `07_sketch_constrained_bracket` | `sketch_solver` | PASS | 63 | res=6.73e-10 iters=3 dof=0 status=FullyConstrained \| pad: tris=20 vol=3200.000 area=1600.000 wt=true euler=2 |
| `08_sketch_concentric_circles` | `sketch_solver` | PASS | 36 | res=8.02e-10 iters=3 dof=0 status=FullyConstrained |
| `09_pad_l_shape` | `features_pad` | PASS | 54 | tris=20 vol=3840.000 area=1712.000 wt=true euler=2 |
| `10_pad_polygon_symmetric` | `features_pad` | PASS | 27 | tris=20 vol=3117.691 area=1239.615 wt=true euler=2 |
| `11_revolve_cylinder` | `features_revolve` | PASS | 370 | tris=256 vol=1693.736 area=791.091 wt=true euler=2 |
| `12_revolve_vase` | `features_revolve` | PASS | 551 | tris=384 vol=1356.034 area=626.617 wt=true euler=2 |
| `13_revolve_torus` | `features_revolve` | PASS | 779 | tris=512 vol=1003.696 area=1004.301 wt=true euler=0 |
| `14_csg_cut_plate_hole` | `boolean_csg` | PASS | 3283 | tris=476 vol=14876.280 area=4951.642 wt=true euler=0 |
| `15_csg_union_overlap` | `boolean_csg` | PASS | 238 | tris=28 vol=1500.000 area=800.000 wt=true euler=2 |
| `16_csg_common_intersection` | `boolean_csg` | PASS | 222 | tris=26 vol=336.000 area=292.000 wt=true euler=2 |
| `17_dag_parametric_recompute` | `parametric_dag` | PASS | 1024 | init_eval=4 mut_eval=3 mut_skip=1 vol1=5680.00 vol2=5520.00 wt=true |
| `18_stl_obj_step_roundtrip` | `file_io` | PASS | 2241 | hd_bin=3.32e-14 hd_ascii=5.30e-14 hd_obj=4.78e-14 step_faces=68 euler=2 |
| `19_bench_50_feature_dag` | `benchmark` | PASS | 349 | nodes=50 full=103us inc=46us(eval=2,skip=48) vol1=640.0 vol2=1280.0 |
| `20_step_ap214_brep_roundtrip` | `step_interchange` | PASS | 2413 | schema=AUTOMOTIVE_DESIGN ents=773 dangling=0 faces=44 verts=24 hd=4.49e-15 vol=2874.67 euler=2 |
| `21_step_ap242_csg_solid` | `step_interchange` | PASS | 30963 | schema=AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF ents=6141 dangling=0 faces=360 verts=180 hd=5.75e-9 vol=8223.54 euler=0 |
| `22_fcstd_zip_roundtrip` | `fcstd_archive` | PASS | 35544 | zip=7813B objs=4 vol=11216.84 hd=2.12e-9 wt=true mut_vol=14216.84 mut_eval=3 |
| `23_fcstd_native_xml_sketch_pad` | `fcstd_archive` | PASS | 701 | fcstd_objs=4 schema=4 \| tris=40 vol=2000.000 area=1040.000 wt=true euler=2 |
| `24_feature_chamfer_box` | `features_engineering` | PASS | 107 | tris=44 vol=2874.667 area=1132.379 wt=true euler=2 |
| `25_feature_chamfer_vertical` | `features_engineering` | PASS | 82 | tris=28 vol=6984.000 area=2279.647 wt=true euler=2 |
| `26_feature_fillet_box_smooth` | `features_engineering` | PASS | 4558 | tris=3468 vol=5766.915 area=1792.147 wt=true euler=2 |
| `27_feature_loft_sections` | `features_engineering` | PASS | 51 | tris=12 vol=3500.000 area=1448.683 wt=true euler=2 |
| `28_feature_polar_pattern_and_mirror` | `features_engineering` | PASS | 111 | tris=72 vol=576.000 area=768.000 wt=true euler=12 |
| `29_feature_shell_hollow_enclosure` | `features_engineering` | PASS | 71 | tris=28 vol=3592.000 area=3792.000 wt=true euler=2 |
| `30_drawing_svg_orthographic` | `drawings_2d` | PASS | 387 | views=4 visible=42 hidden=3 dims=8 bytes=8227 |
| `31_drawing_dxf_r12_projection` | `drawings_2d` | PASS | 382 | ver=AC1009 layers=5 lines=72(vis=36) texts=14 bytes=7829 |
| `32_sketch_tangent_symmetric_angle` | `sketch_solver` | PASS | 79 | res=6.41e-11 iters=4 dof=0 status=FullyConstrained |
| `33_bench_100_feature_parallel_dag` | `benchmark` | PASS | 69392 | nodes=101 seq=40319us par=13998us speedup=2.88x tris=7440 vol=46727.61 exact_match=true |
| `34_step_roundtrip_box` | `step_interchange` | PASS | 1321 | schema=AUTOMOTIVE_DESIGN ents=229 vol=3750.000 vol_rel=0.00e0 area_rel=0.00e0 bbox_err=0.00e0 hd=4.44e-15 wt=true euler=2 |
| `35_step_roundtrip_cylinder` | `step_interchange` | PASS | 15732 | analytical_ents=35 rt_ents=3221 hd=4.07e-9 vol_rel=1.18e-10 \| tris=188 vol=2255.493 area=978.993 wt=true euler=2 |
| `36_step_roundtrip_csg_boolean` | `step_interchange` | PASS | 71586 | schema=AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF ents=7943 vol=5503.067 vol_rel=2.20e-11 area_rel=4.70e-11 bbox_err=0.00e0 hd=6.71e-9 wt=true euler=0 |
| `37_step_roundtrip_bracket` | `step_interchange` | PASS | 59352 | schema=AUTOMOTIVE_DESIGN ents=7637 vol=3844.709 vol_rel=2.81e-11 area_rel=4.04e-13 bbox_err=0.00e0 hd=6.95e-9 wt=true euler=0 |
| `38_nurbs_curve_and_surface` | `nurbs_geometry` | PASS | 169 | circle_rad_err=1.78e-15 len_rel=2.53e-5 seam=0.00e0 dome_z=2.000 tris=128 |
| `39_feature_sweep_3d_spline` | `features_engineering` | PASS | 535 | tris=324 vol=305.861 area=425.897 wt=true euler=2 |
| `40_feature_mirror_and_linear_pattern` | `features_engineering` | PASS | 125 | tris=96 vol=960.000 area=1184.000 wt=true euler=16 |
| `41_feature_hole_countersink_counterbore` | `features_engineering` | PASS | 28328 | tris=2620 vol=18297.464 area=5484.849 wt=true euler=0 |
| `42_assembly_mates_clearance` | `assembly_mates` | PASS | 174 | parts=4 mates=4 max_res=7.85e-17 iters=1 bp=0 inter=false inter_vol=0.000 |
| `43_assembly_interference_detection` | `assembly_mates` | PASS | 177 | parts=2 mates=1 max_res=0.00e0 iters=1 bp=1 inter=true inter_vol=600.000 |
| `44_mass_properties_inertia_tensor` | `mass_diagnostics` | PASS | 26 | vol=6000.00 mass=16200.00 com=[105.00,-40.00,35.00] I=[1755000.00,1350000.00,675000.00] |
| `45_mesh_diagnostics_and_winding_repair` | `mass_diagnostics` | PASS | 305 | wt:false->true svol:0.0->3498.7 flipped=22 dup_drop=0 euler=2 |
| `46_security_cyclic_step_rejection` | `security_hardening` | PASS | 77 | cyclic_rejected=true limit_rejected=true |
| `47_security_fcstd_zipbomb_traversal` | `security_hardening` | PASS | 1120 | traversal_rejected=true zipbomb_rejected=true |
| `48_spreadsheet_expressions_units` | `parametric_expressions` | PASS | 5974 | params=22 init_eval=6 vol1=14831.84 cyc_err=true mut_eval=2 mut_skip=4 vol2=14956.84 |
| `49_spreadsheet_cycle_and_incremental_dag` | `parametric_expressions` | PASS | 200 | params=12 init_eval=5 vol1=3000.00 cyc_err=true mut_eval=3 mut_skip=2 vol2=5000.00 |
| `50_dxf_r12_import_extrude` | `dxf_import` | PASS | 31367 | ver=AC1009 ents=5 loops=2 sk_pts=67 \| tris=4746 vol=5307.761 area=2350.374 wt=true euler=0 |
| `51_dxf_r2000_lwpolyline_revolve` | `dxf_import` | PASS | 6414 | ver=AC1015 ents=1 loops=1 sk_pts=29 \| tris=3712 vol=6420.341 area=3067.252 wt=true euler=0 |
| `52_feature_helix_coil_spring` | `features_mechanical` | PASS | 12362 | tris=6956 vol=1584.050 area=2147.894 wt=true euler=2 |
| `53_feature_iso_metric_thread` | `features_mechanical` | PASS | 10989 | tris=11616 vol=970.365 area=791.365 wt=true euler=2 |
| `54_feature_draft_tapered_pad` | `features_mechanical` | PASS | 58 | tris=12 vol=16656.498 area=4252.144 wt=true euler=2 |
| `55_feature_pocket_and_rib` | `features_mechanical` | PASS | 1379 | tris=186 vol=15938.000 area=5583.225 wt=true euler=2 |
| `56_feature_groove_revolve_cut` | `features_mechanical` | PASS | 9380 | tris=960 vol=10152.849 area=2984.433 wt=true euler=2 |
| `57_export_gltf_glb_roundtrip` | `export_gltf_3mf` | PASS | 31338 | glb=55196B gltf=74080B verts=1938 norms=1938 hd_glb=1.07e-6 hd_gltf=1.07e-6 euler=0 |
| `58_export_3mf_roundtrip` | `export_gltf_3mf` | PASS | 17057 | 3mf=5869B unit=millimeter objs=1 tris=588 hd=5.15e-9 wt=true euler=2 |
| `59_step_conical_spherical_toroidal` | `step_interchange` | PASS | 808774 | conical_frustum(tris=188,vol=1215.5,ok=true) \| spherical_solid(tris=2208,vol=4159.0,ok=true) \| toroidal_ring(tris=2304,vol=4670.1,ok=true) |
| `60_step_bspline_surface_and_multishell` | `step_interchange` | PASS | 9885 | bspline_dome_surface(tris=512,vol=88.2,ok=true) \| multishell_assembly_occurrences(tris=1920,vol=1030.5,ok=true) |
| `61_security_step_deep_parens_and_malformed` | `security_hardening` | PASS | 44 | step_depth=true comment=true str=true expr_depth=true glb=true dxf=true |
| `62_bench_50_feature_mechanical_assembly` | `benchmark` | PASS | 237986 | nodes=53 seq=131132us par=53397us inc=966us(eval=3,skip=50,speedup=135.7x) vol1=58072.6 vol2=61469.4 |
| `63_hlr_stepped_block_visibility` | `drawings_hlr` | PASS | 3946 | vis=56 hid=19 a4=true [Top:11/0,Front:14/6,Right:11/0,Isometric:20/13] dxf(vis=56,hid=19,dim=24,a4=true) |
| `64_hlr_through_hole_plate` | `drawings_hlr` | PASS | 13957 | vis=446 hid=68 a4=true [Top:120/0,Front:128/2,Right:116/2,Isometric:82/64] dxf(vis=446,hid=68,dim=24,a4=true) |
| `65_hlr_slotted_bracket_iso` | `drawings_hlr` | PASS | 4114 | vis=81 hid=17 a4=true [Top:25/0,Front:14/3,Right:13/3,Isometric:29/11] dxf(vis=81,hid=17,dim=24,a4=true) |
| `66_hlr_hidden_toggle_and_titleblock` | `drawings_hlr` | PASS | 3050 | vis=42 hid=3 a4=true [Top:12/0,Front:7/0,Right:7/0,Isometric:16/3] dxf(vis=42,hid=3,dim=24,a4=true) |
| `67_sheetmetal_l_bracket_90deg` | `sheet_metal` | PASS | 352 | bends=1 BA=5.969 blank=80.97x40.00 area=3238.8 vol=6502.30(an=6502.65,err=0.006%) wt=true euler=2 |
| `68_sheetmetal_u_channel_dual_flange` | `sheet_metal` | PASS | 533 | bends=2 BA=10.493 blank=110.49x35.00 area=3867.3 vol=7769.14(an=7769.69,err=0.007%) wt=true euler=2 |
| `69_sheetmetal_z_bracket_reverse_bend` | `sheet_metal` | PASS | 607 | bends=2 BA=8.168 blank=88.17x30.00 area=2645.0 vol=3988.49(an=3988.77,err=0.007%) wt=true euler=2 |
| `70_sheetmetal_acute_obtuse_bends` | `sheet_metal` | PASS | 648 | bends=2 BA=15.708 blank=90.71x25.00 area=2267.7 vol=4534.83(an=4535.40,err=0.013%) wt=true euler=2 |
| `71_sheetmetal_four_wall_tray` | `sheet_metal` | PASS | 834 | bends=4 BA=16.336 blank=116.17x96.17 area=9284.8 vol=14012.34(an=14014.92,err=0.018%) wt=true euler=2 |
| `72_slicer_box_exact_volume` | `slicer_gcode` | PASS | 254 | layers=50 riemann_vol=6000.00 mesh_vol=6000.00 err=0.000% perim=5000.0mm fil=765.0mm time=460.0s |
| `73_slicer_cone_frustum_convergence` | `slicer_gcode` | PASS | 4117 | layers=60 riemann_vol=1216.96 mesh_vol=1216.98 err=0.002% perim=2072.6mm fil=211.5mm time=127.3s |
| `74_slicer_holed_plate_multi_loop` | `slicer_gcode` | PASS | 10361 | layers=20 riemann_vol=10872.25 mesh_vol=10872.25 err=0.000% perim=3553.4mm fil=1376.8mm time=336.5s |
| `75_slicer_coplanar_and_gcode_determinism` | `slicer_gcode` | PASS | 645 | layers=10 riemann_vol=3168.00 mesh_vol=3168.00 err=0.000% perim=672.0mm fil=442.2mm time=53.2s |
| `76_section_rectangular_beam_ix_iy` | `structural_section` | PASS | 68 | A=800.00 c=[10.00,20.00] Ix=106666.7 Iy=26666.7 Ixy=0.0 J=133333.3 Sx=5333.3 |
| `77_section_hollow_pipe_polar_j` | `structural_section` | PASS | 24878 | A=802.96 c=[-0.00,0.00] Ix=109026.8 Iy=109026.8 Ixy=-0.0 J=218053.6 Sx=5451.3 |
| `78_section_i_beam_structural` | `structural_section` | PASS | 105 | A=672.00 c=[0.00,0.00] Ix=388224.0 Iy=64256.0 Ixy=0.0 J=452480.0 Sx=12940.8 |
| `79_section_oblique_and_asymmetric_l_beam` | `structural_section` | PASS | 58 | A=384.00 c=[8.62,13.62] Ix=58442.0 Iy=27882.0 Ixy=-22950.0 J=86324.0 Sx=2215.8 oblique45_A=565.69(exp=565.69) |
| `80_edge_degenerate_slicer_section_sheetmetal` | `security_hardening` | PASS | 14 | empty_slice=true zero_h=true bad_lh=true/true miss_sec=true/true bad_sm=true/true/true/true cyc_flange=true |
| `81_e2e_sheetmetal_hlr_slice_section` | `manufacturing_e2e` | PASS | 7984 | sm_vol=5912.8 flat=97.9x30.0 hlr_vis/hid=384/46 slices=46 err=0.01% sec_A=197.1 Ix=9452.7 |
| `82_bench_manufacturing_pipeline` | `benchmark` | PASS | 8996 | sm=363us hlr=5577us slice(100L+gcode)=2459us sec=83us gcode=37712B |
| `83_cam_profile_outside_and_holding_tabs` | `cam_cnc` | PASS | 175 | ops=1 passes=3 tabs=4 drills=0 cut=672.00mm rapid=110.21mm est=58.4s gouge=0.00000mm det=true |
| `84_cam_profile_inside_slot_compensation` | `cam_cnc` | PASS | 97 | ops=1 passes=2 tabs=0 drills=0 cut=472.00mm rapid=31.49mm est=40.5s gouge=0.00000mm det=true |
| `85_cam_pocket_clearing_concentric_zero_gouge` | `cam_cnc` | PASS | 485 | ops=1 passes=21 tabs=0 drills=0 cut=2466.04mm rapid=138.69mm est=171.5s gouge=0.00000mm det=true |
| `86_cam_peck_drilling_g81_g83_cycles` | `cam_cnc` | PASS | 91 | ops=2 passes=22 tabs=0 drills=6 cut=0.00mm rapid=653.80mm est=43.1s gouge=0.00000mm det=true |
| `87_cam_mesh_auto_plate_gcode_svg` | `cam_cnc` | PASS | 40530 | auto_ops=3 drills=2 tabs=4 cut=2525.3mm est=210.5s gouge=0.00000mm |
| `88_stress_cantilever_tip_rect_al6061` | `beam_stress` | PASS | 56 | mat=Al_6061_T6 L=200.0 I=106666.7 M=200000.0 sigma=37.500MPa delta=0.3628mm SF=7.360 max_err=0.0000% |
| `89_stress_cantilever_udl_hollow_pipe_steel4140` | `beam_stress` | PASS | 24592 | mat=Steel_4140 L=500.0 I=109026.8 M=250000.0 sigma=45.860MPa delta=0.6991mm SF=14.283 max_err=0.3218% |
| `90_stress_simply_supported_mid_ibeam_steel1018` | `beam_stress` | PASS | 64 | mat=Steel_1018 L=1000.0 I=388224.0 M=1250000.0 sigma=96.594MPa delta=1.3089mm SF=3.830 max_err=0.0000% |
| `91_stress_simply_supported_udl_ti6al4v_axial` | `beam_stress` | PASS | 27 | mat=Ti_6Al_4V L=800.0 I=312500.0 M=800000.0 sigma=74.000MPa delta=1.4997mm SF=11.892 max_err=0.0000% |
| `92_stress_polymer_pla_petg_abs_yield_check` | `beam_stress` | PASS | 28 | sigma=30.00MPa \| PLA(d=4.114 SF=2.00 pass=true) PETG(d=6.857 SF=1.67) ABS(d=6.261 SF=1.33 pass=false) |
| `93_bom_multimaterial_mass_com_rollup` | `assembly_bom` | PASS | 152 | unique=3 inst=3 mass=83.540g COM=(20.00,20.00,19.46) int=false csv=325B md=602B |
| `94_bom_hardware_grouping_and_interference` | `assembly_bom` | PASS | 1133 | unique=2 inst=5 mass=77.999g COM=(30.00,20.00,7.12) int=false csv=280B md=535B |
| `95_bom_exploded_view_glb_and_svg` | `assembly_bom` | PASS | 1790 | parts=4 moved=4 diag=86.9->131.8mm glb=12076B(tris=132) svg=6498B |
| `96_mesh_loop_subdivision_watertight_cube` | `mesh_ops` | PASS | 710 | tris=12->48->192 verts=8->98 watertight=true euler=2 vol_chg=60.62% det=true |
| `97_mesh_qem_decimation_sphere_and_cylinder` | `mesh_ops` | PASS | 6142 | method=qem tris=960->432 (55.0% red) vol_err=0.622% bbox_err=0.0019mm wt=true euler=2 |
| `98_mesh_vertex_clustering_decimation_bounds` | `mesh_ops` | PASS | 827 | method=vertex_clustering tris=256->152 (40.6% red) vol_err=0.526% bbox_err=0.0433mm wt=true euler=2 |
| `99_edge_degenerate_cam_stress_bom_meshops` | `security_hardening` | PASS | 72 | cam=true/true/true/true stress=true/true/true bom=true/true mesh=true/true/true/true/true |
| `100_e2e_parametric_bracket_step_stress_cam_hlr` | `manufacturing_e2e` | PASS | 508448 | vol=51612 step_ok=true SF=6.90(d=0.5573mm) cam(ops=3 drills=2 cut=3362mm gouge=0.0000) hlr(1171/174) |
| `101_e2e_assembly_bom_explode_stress_subdiv` | `manufacturing_e2e` | PASS | 3696 | bom_mass=1436.7g glb=11044B SF=15.48 sub_tris=192 dec_tris=66 wt=true |
| `102_bench_cad_cae_cam_pipeline` | `benchmark` | PASS | 4393 | cam=513us(3912B) stress=12us bom+exp=1109us subdiv2=341us qem=2379us |
| `103_kin_fourbar_grashof_crank_rocker` | `kinematics_linkages` | PASS | 127 | class=CrankRocker poses=181/181 mu=[55.15,89.91]deg ana_min=55.15deg curve=153.6mm res=4.26e-14 |
| `104_kin_fourbar_double_crank_and_non_grashof` | `kinematics_linkages` | PASS | 23 | double_crank_drag_link=DoubleCrank(w4_err=5.85e-10), change_point_parallelogram=ChangePoint(w4_err=6.87e-10), non_grashof_triple_rocker=NonGrashof(w4_err=3.72e-10) |
| `105_kin_slider_crank_piston_kinematics` | `kinematics_linkages` | PASS | 39 | inline_stroke=90.000mm offset_stroke=80.322mm peak_v=7048.9mm/s v_err=9.36e-8 a_err=4.92e-8 |
| `106_kin_gear_train_and_planetary_torque` | `kinematics_linkages` | PASS | 16 | train_i=-6.00 out_rpm=-300.0 eff=0.941 \| planetary_i=4.00 out_T=38.80Nm valid=true |
| `107_kin_arm_3dof_planar_fk_ik_roundtrip` | `kinematics_arm` | PASS | 4734 | mode=position dof=3 targets=3 max_pos_err=5.28e-6mm max_rot_err=0.00e0rad jac_err=1.84e-8 unreach_guard=true |
| `108_kin_arm_6dof_spatial_fk_ik_pose` | `kinematics_arm` | PASS | 19052 | mode=pose_6dof dof=6 targets=2 max_pos_err=3.81e-5mm max_rot_err=1.99e-10rad jac_err=3.04e-8 unreach_guard=true |
| `109_std_iso21771_spur_gear_watertight_step` | `iso_standards` | PASS | 302051 | z=20 m=2.0 beta=0deg d_p=40.000mm d_a=44.000mm tris=2880 wt=true euler=0 step_ok=true |
| `110_std_iso21771_helical_gear_watertight` | `iso_standards` | PASS | 7929 | z=18 m=2.0 beta=20deg d_p=38.310mm d_a=42.310mm tris=5184 wt=true euler=2 step_ok=true |
| `111_std_iso21771_meshing_gear_pair_collision_free` | `iso_standards` | PASS | 33015 | cd=48.000mm ratio=2.00 eps_a=1.583 clr=0.500mm collisions=0 valid=true |
| `112_std_iso4017_hex_bolt_watertight_step` | `iso_standards` | PASS | 45377 | ISO 4017 M8x30 s=13.0 k=5.3 vol=2274.7mm3 err=0.188% wt=true euler=2 step_ents=8185 |
| `113_std_iso4032_hex_nut_and_iso7089_washer` | `iso_standards` | PASS | 73152 | nut_M8(wt=true e=0 err=0.089%) washer_M8(wt=true e=0 err=0.285%) step=ok |
| `114_std_din625_ball_bearing_6204_assembly` | `iso_standards` | PASS | 36064 | DIN625 6204 (20x47x14mm, 8 balls) collision_free=true wt=true euler=16 |
| `115_std_fastener_bolt_nut_washer_bearing_stack` | `iso_standards` | PASS | 20528 | parts=5 unique=4 mass=14.78g interference=false |
| `116_tol_stackup_1d_wc_rss_montecarlo_cpk` | `gdt_tolerance` | PASS | 3154 | nom=1.000 WC=[0.810,1.430] RSS_3s=±0.1910 MC(N=10000) mean=1.1204 sd=0.0640 Cpk=3.56 Ppk=3.54 yield=100.00% |
| `117_tol_stackup_3d_vector_chain` | `gdt_tolerance` | PASS | 4115 | wc_rad=0.1152mm rss3s_rad=0.1086mm mc_p99=0.0655mm yield=100.00% |
| `118_tol_iso286_clearance_transition_interference_fits` | `gdt_tolerance` | PASS | 26 | Ø20 H7/g6=[+7,+41]um \| Ø20 H7/k6=[-15,+19]um \| Ø20 H7/p6=[-35,-1]um \| Ø20 P7/h6=[-35,-1]um \| Ø50 H7/g6=[+9,+50]um \| Ø50 H7/p6=[-42,-1]um \| Ø10 H7/h6=[+0,+24]um |
| `119_pmi_step_ap242_dimension_gdt_roundtrip` | `step_pmi` | PASS | 2088 | schema=AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF ents=261 geom_conserved=true pmi=8/8 exact=true |
| `120_edge_degenerate_kinematics_standards_tolerance` | `security_hardening` | PASS | 17 | pass7_adversarial_rejected=10/10 |
| `121_e2e_gearbox_standards_kinematics_tolerance_pmi` | `mechanical_e2e` | PASS | 70286 | plan_i=4.0 pair_cd=36.0mm eps=1.53 brg_ok=true fit=Interference Cpk=4.15 pmi_rt=true |
| `122_e2e_robot_arm_ik_links_stress_cam` | `mechanical_e2e` | PASS | 2508 | ik_err=1.78e-9mm SF=22.08 cam_gouge=0.0000mm pmi_exact=true |
| `123_bench_kinematics_standards_tolerance_pipeline` | `benchmark` | PASS | 25651 | fourbar181=111us gearpair+6204=22323us mc10k+iso286=1119us step_pmi_rt=2079us |
| `124_fea_2d_truss_three_bar_textbook` | `structural_fea` | PASS | 62 | N_AB=25000.0 N_AC=-21213.2 N_BC=-35355.3 eq_res=3.64e-12 |
| `125_fea_2d_pratt_bridge_truss_buckling` | `structural_fea` | PASS | 103 | TC12=-160000N EP=-150000N D_L=50000N V2=0.00e0N min_buck_SF=1.619 |
| `126_fea_2d_warren_truss_equilibrium` | `structural_fea` | PASS | 92 | D1=-34641.0N D3=0.00e0N B12=34641.0N T12=-34641.0N |
| `127_fea_2d_indeterminate_three_bar_truss` | `structural_fea` | PASS | 30 | uy=-0.836838mm F_vert=70294.37N F_diag=35147.19N |
| `128_fea_3d_space_frame_tripod_truss` | `structural_fea` | PASS | 47 | Na=-42064.8N Nb=-6696.5N Nc=-23349.8N eq_M=3.73e-9 |
| `129_fea_2d_portal_frame_bending_axial` | `structural_fea` | PASS | 37 | sway=17.1183mm sumRx=-20000.0N sumRy=30000.0N M_col=2.41e7Nmm |
| `130_fea_3d_cantilever_space_frame` | `structural_fea` | PASS | 36 | ux=0.09756 uy=38.1098 uz=-50.8130 rx=0.00527 ry=0.03049 rz=0.02287 |
| `131_fea_singular_unconstrained_mechanism_rejection` | `security_hardening` | PASS | 66 | fea_adversarial_rejected=8/8 |
| `132_thermal_1d_composite_wall_convection` | `thermal_analysis` | PASS | 7 | R_tot=0.25555K/W U=0.3261W/m2K Q=117.39W |
| `133_thermal_1d_cylindrical_pipe_insulation` | `thermal_analysis` | PASS | 17 | R_tot=0.13979K/W Q=1144.60W q'=76.31W/m r_cr=0.0050m |
| `134_thermal_fin_heatsink_efficiency_array` | `thermal_analysis` | PASS | 5 | m=14.66/m eta=0.9206 eps=33.03 Q_ad=121.47W Q_cv=124.07W R_th=0.494K/W |
| `135_thermal_2d_laplace_fourier_analytical` | `thermal_analysis` | PASS | 2463 | max_abs_err=0.02138C T_center=51.264C balance_res=5.64e-11W |
| `136_thermal_2d_dirichlet_neumann_convective_grid` | `thermal_analysis` | PASS | 254 | Q_in=800.000W (exact=800.000W) T_right=53.333C res=1.19e-10W |
| `137_thermal_3d_steady_state_block_conduction` | `thermal_analysis` | PASS | 517 | iters=15 Q=187.500W T_mid=118.750C res=1.13e-9 |
| `138_thermal_edge_degenerate_and_bounds` | `security_hardening` | PASS | 12 | thermal_adversarial_rejected=6/6 |
| `139_arch_bim_mitered_room_doors_windows` | `arch_bim` | PASS | 630 | watertight=true net_wall=44.55m2 concrete=13.278m3 tris=196 |
| `140_arch_bim_lshape_house_floorplan_svg_dxf` | `arch_bim` | PASS | 1100 | floor=44.0m2 svg_vis=7 dxf_lines=40 dxf_layers=5 |
| `141_arch_bim_concrete_stairs_and_slab` | `arch_bim` | PASS | 537 | riser=175.0mm blondel=630.0mm stairs_vol=1.451m3 total_conc=2.027m3 |
| `142_arch_bim_gabled_roof_truss_array` | `arch_bim` | PASS | 1334 | trusses=6 linear=146.37m timber_vol=1.317m3 watertight=true |
| `143_arch_bim_full_house_glb_step_bom` | `arch_bim` | PASS | 24129 | glb=58376B stl=34284B step=495281B conc=14.225m3 timber=0.457m3 |
| `144_arch_bim_edge_degenerate_validation` | `security_hardening` | PASS | 32 | arch_adversarial_rejected=6/6 |
| `145_iges_parse_lines_arcs_points_110_100_116` | `iges_exchange` | PASS | 358 | entities=5 perim=182.832mm pad_vol=22273.1mm3 (exp=22283.2) watertight=true |
| `146_iges_parse_nurbs_126_curve_evaluation` | `iges_exchange` | PASS | 155 | nurbs_r_err=2.74e-12 arc_len=39.2689 (exact=39.2699) |
| `147_iges_parse_transform_124_chained_matrices` | `iges_exchange` | PASS | 111 | world_pt=Some(Vec3(-2.0, 65.0, 5.0)) |
| `148_iges_roundtrip_export_parse_conservation` | `iges_exchange` | PASS | 379 | deterministic=true types=5 total_len=124.7697mm sections=[1, 3, 10, 15] |
| `149_iges_security_malformed_cycles_bounds` | `security_hardening` | PASS | 192 | iges_adversarial_rejected=6/6 |
| `150_e2e_arch_roof_truss_to_fea_buckling` | `structural_bim_e2e` | PASS | 2100 | truss_disp=2.757mm yield_SF=10.79 buck_SF=3.21 eq=true |
| `151_e2e_arch_wall_to_thermal_heatloss_and_iges` | `structural_bim_e2e` | PASS | 960 | wall_Q=305.9W U=0.275W/m2K 2d_res=8.97e-14W iges_perim=18000mm |
| `152_bench_pass8_fea_thermal_arch_iges_pipeline` | `benchmark` | PASS | 22346 | pratt=true tripod3d=true laplace2d=true bim_house=true iges_rt=true |
| `153_modal_sdof_and_2dof_spring_mass_exact` | `modal_vibration` | PASS | 32 | sdof_f=3.1831Hz 2dof_w=[15.8114,27.3861] M_orth=0.00e0 |
| `154_modal_5dof_spring_mass_chain_orthogonality` | `modal_vibration` | PASS | 28 | f=[2.49..12.36]Hz eff_m=10.5000/10.5000kg M_orth=4.44e-16 |
| `155_modal_cantilever_beam_analytical_match` | `modal_vibration` | PASS | 1804 | f1=16.710Hz(ref 16.710, err=1.31e-7) f2=104.72Hz(err=5.11e-6) f3=293.24Hz(err=3.98e-5) |
| `156_modal_simply_supported_beam_harmonics` | `modal_vibration` | PASS | 3495 | f1=18.109Hz ratio=[1 : 4.0000 : 9.0003] max_anal_err=3.40e-5 |
| `157_modal_fixed_fixed_and_fixed_pinned_beams` | `modal_vibration` | PASS | 6106 | f1: cant=11.46 < ss=32.17 < fp=50.25 < ff=72.92 Hz (err_ff=1.53e-4) |
| `158_modal_free_free_beam_rigid_body_modes` | `modal_vibration` | PASS | 2057 | rigid=2 flex_f1=104.43Hz flex_f2=287.87Hz anal_err=1.49e-4 |
| `159_modal_cantilever_tip_mass_rayleigh_shift` | `modal_vibration` | PASS | 3334 | bare_f1=22.33Hz loaded_f1=5.357Hz rayleigh=5.357Hz |
| `160_modal_2d_frame_and_3d_truss_fea_eigen` | `modal_vibration` | PASS | 111 | frame_f1=7.04Hz tripod_f1=83.44Hz orth=4.44e-16 |
| `161_piping_laminar_hagen_poiseuille_exact` | `fluid_piping` | PASS | 284 | Re=153.7 f=0.4165 dP=75620.2Pa(HP=75620.2) watertight=true euler=0 |
| `162_piping_turbulent_colebrook_white_moody` | `fluid_piping` | PASS | 276 | Re=190262 f=0.01865 cb_res=7.99e-15 h_L=3.469m dP=33955.1Pa moody_1e5=0.02217 |
| `163_piping_roughness_sweep_smooth_to_concrete` | `fluid_piping` | PASS | 657 | f=[0.01507, 0.01816, 0.02574, 0.03814] |
| `164_piping_3d_elbows_valves_minor_losses` | `fluid_piping` | PASS | 4844 | elbows=4 K=16.80 h_min=4.882m h_maj=1.404m dZ=6.0m watertight=true |
| `165_piping_elevation_lift_and_pump_power` | `fluid_piping` | PASS | 539 | up_dP=248672Pa P_hyd=2486.7W P_shaft=3453.8W down_P_hyd=0.0W |
| `166_piping_parallel_two_branch_flow_split` | `fluid_piping` | PASS | 4568 | Q1=0.02292 Q2=0.00708 q_err=1.91e-16 dh_err=5.77e-15m H=3.184m |
| `167_piping_series_reducer_multi_diameter` | `fluid_piping` | PASS | 1079 | v_ratio=4.0000 H_total=4.6668m dP=44997.1Pa watertight=true |
| `168_piping_3d_mesh_volume_and_glb_step_export` | `fluid_piping` | PASS | 84476 | hollow_err=0.0032(E=0) solid_err=0.0032(E=2) glb=452612B |
| `169_nest_exact_tiling_100pct_utilization` | `sheet_nesting` | PASS | 149 | sheets=1 parts=20 util=100.00% overlaps_zero=true bounds=true |
| `170_nest_kerf_clearance_and_sheet_margin` | `sheet_nesting` | PASS | 37 | parts=16 util=60.76% min_gap=3.000mm bounds=true |
| `171_nest_rotation_unlocks_tight_fit` | `sheet_nesting` | PASS | 24 | fixed_err=true rot90_all=true util=72.00% |
| `172_nest_multi_sheet_batch_production` | `sheet_nesting` | PASS | 291 | sheets=3 parts=45 util=61.06% waste=2336400mm2 |
| `173_nest_non_rectangular_l_and_u_polygons` | `sheet_nesting` | PASS | 87 | parts=18 poly_util=23.04% bbox_util=39.20% zero_overlaps=true |
| `174_nest_svg_and_dxf_r12_roundtrip_export` | `sheet_nesting` | PASS | 583 | dxf_lines=46 dxf_loops=11 svg=3651B |
| `175_nest_from_dxf_import_and_heuristics` | `sheet_nesting` | PASS | 483 | auto_sheets=1 util=26.55% heuristic=maxrects_bssf_area deterministic=true |
| `176_modal_security_indefinite_nonspd_and_bounds` | `security_hardening` | PASS | 18 | rejected=[true,true,true,true,true,true] |
| `177_piping_security_zero_diam_reversal_nan` | `security_hardening` | PASS | 11 | rejected=[true,true,true,true,true,true] |
| `178_nest_security_oversized_zero_area_overflow` | `security_hardening` | PASS | 31 | rejected=[true,true,true,true,true,true] |
| `179_e2e_sheetmetal_unfold_to_nest_dxf_svg` | `multidiscipline_e2e` | PASS | 1464 | sheets=1 parts=24 bends=40 util=30.29% dxf_lines=142 |
| `180_e2e_frame_fea_modal_vibration_step_bom` | `multidiscipline_e2e` | PASS | 620 | SF=1.36 f1=13.89Hz bom_mass=78.70kg bom_lines=2 |
| `181_e2e_piping_hydraulics_thermal_and_3d_glb` | `multidiscipline_e2e` | PASS | 13500 | L=42.85m dP=96548Pa P_pump=1857W Q_loss=1044.4W glb=162308B |
| `182_bench_pass9_modal_piping_nest_pipeline` | `benchmark` | PASS | 8057 | modal(f1=16.710Hz(ref 16.710, err=1.31e-7) f2=104.72Hz(err=5.11e-6) f3=293.24Hz(err=3.98e-5)) \| piping(Q1=0.02292 Q2=0.00708 q_err=1.91e-16 dh_err=5.77e-15m H=3.184m) \| nest(sheets=1 parts=24 bends=40 util=30.29% dxf_lines=142) |
| `183_frame3d_stiffness_matrix_symmetry_and_orthogonality` | `frame_fea_3d` | PASS | 27 | null_err=9.90e-19 orth_err=2.22e-16 detR=1.000000 kg_sym=2.47e-19 |
| `184_frame3d_cantilever_tip_point_load_exact` | `frame_fea_3d` | PASS | 50 | uy=-2.343750e-2 (exp=-2.343750e-2) uz=4.583333e-2 vm=185.43MPa sf=1.35 |
| `185_frame3d_simply_supported_udl_exact` | `frame_fea_3d` | PASS | 121 | mid_def_1el=1.070528e-2 mid_def_4el=1.070528e-2 exp=1.070528e-2 Mmax=36000.0Nm |
| `186_frame3d_fixed_fixed_udl_and_point_load` | `frame_fea_3d` | PASS | 50 | mid_w=-4.250000e-3 (exp=-4.250000e-3) Mend=21000.0Nm Rz=29000.0N |
| `187_frame3d_torsion_shaft_and_axial_bar` | `frame_fea_3d` | PASS | 30 | ux=4.705450e-4m twist=0.03557rad vm=97.77MPa sf=3.58 |
| `188_frame3d_biaxial_oblique_beam_invariance` | `frame_fea_3d` | PASS | 62 | u_ref=5.396016e-2 u_3d=5.396016e-2 vm_diff=1.82e-5 U_diff=1.03e-11 |
| `189_frame3d_portal_frame_lateral_and_udl` | `frame_fea_3d` | PASS | 68 | sway=(10.79mm,7.11mm) sumRz=48000N vm=218.5MPa sf=1.63 |
| `190_frame3d_space_frame_two_bay_table` | `frame_fea_3d` | PASS | 168 | dofs=24/48 max_u=1.411mm vm=84.2MPa sf=2.97 eq_res=1.20e-10 |
| `191_frame3d_continuous_two_span_roller_beam` | `frame_fea_3d` | PASS | 51 | Ra=18750.0N Rb=62500.0N Rc=18750.0N Mb=31250.0Nm |
| `192_frame3d_prescribed_settlement_and_moments` | `frame_fea_3d` | PASS | 49 | settle_R=-1280.0N (exp=-1280.0N) moment_Mfix=2500.0Nm (exp=2500.0Nm) |
| `193_enclosure_u_channel_and_lid_watertight_kfactor` | `sheet_enclosure` | PASS | 6138 | body_flat=264.60mm vol=43733mm3 euler=(2,2) dxf_ok=true stl=22084B |
| `194_enclosure_flange_mounting_holes_and_vents` | `sheet_enclosure` | PASS | 6704 | euler=-30 holes=6 vents=10 removed_vol=2749.6/2749.6mm3 |
| `195_enclosure_batch_nesting_dxf_svg` | `sheet_enclosure` | PASS | 4169 | placed=8 sheets=1 util=14.92% dxf_ok=true |
| `196_enclosure_kfactor_sensitivity_and_step_roundtrip` | `sheet_enclosure` | PASS | 23954 | delta_flat=2.1363/2.1363mm step_rt_vol_err=3.70e-11 |
| `197_enclosure_compact_flangeless_vents_only` | `sheet_enclosure` | PASS | 2664 | body_w=120.00 lid_w=123.00 euler=-22 vents=12 |
| `198_geartrain_two_stage_spur_kinematics_lewis` | `gear_train` | PASS | 37069 | ratio=9.00:1 out_rpm=200.0 out_T=103.72Nm min_cr=1.623 max_lewis=92.3MPa wt=true |
| `199_geartrain_helical_overlap_and_axial_thrust` | `gear_train` | PASS | 169323 | ratio=6.25:1 eps_g1=2.726 Wa1=386.3N Kv1=1.542 wt=true |
| `200_geartrain_bevel_right_angle_90deg` | `gear_train` | PASS | 19970 | cones=(26.57deg,63.43deg) Re=60.37mm cr=1.692 sig=90.9MPa wt=true |
| `201_geartrain_three_stage_hybrid_spur_helical_bevel` | `gear_train` | PASS | 305578 | ratio=12.50:1 gears=6 out_T=92.2Nm glb=2746832B wt=true |
| `202_geartrain_contact_ratio_check_and_lewis_monotonicity` | `gear_train` | PASS | 14 | Y20=[0.283,0.322,0.368] low_cr=0.995 flagged=true |
| `203_geartrain_bored_hubs_step_ap242_assembly` | `gear_train` | PASS | 386490 | P_in=1413.7W P_out=1371.3W step_entities=68565 valid=true |
| `204_step_ap242_analytical_cylinder_cone_roundtrip` | `step_ap242_stress` | PASS | 3788 | cyl_v_err=1.14e-2->1.61e-3 cone_v_err=1.14e-2->1.61e-3 |
| `205_step_ap242_analytical_sphere_torus_roundtrip` | `step_ap242_stress` | PASS | 36509 | sph(v_err=4.01e-3,a_err=2.01e-3,E=2) tor(v_err=8.01e-3,a_err=2.61e-3,E=0) |
| `206_step_ap242_bspline_surface_bicubic_roundtrip` | `step_ap242_stress` | PASS | 3582 | area_imp=3769.681 area_dir=3769.681 bbox_diff=1.77e-9 tris=512 |
| `207_step_ap242_mixed_analytical_bspline_pmi_stress` | `step_ap242_stress` | PASS | 36803 | pmi=3/3 exact=true vol_diff=4.13e-11 analytical_sweep_ok=true |
| `208_frame3d_security_singular_unconstrained_nan` | `security_hardening` | PASS | 75 | rejected=6/6 adversarial frame cases |
| `209_enclosure_security_invalid_dims_holes_overflow` | `security_hardening` | PASS | 14 | rejected=6/6 adversarial enclosure cases |
| `210_geartrain_security_invalid_teeth_angles_overflow` | `security_hardening` | PASS | 16 | rejected=6/6 adversarial gear-train cases |
| `211_e2e_skid_enclosure_geartrain_frame_step_dxf` | `multidiscipline_e2e` | PASS | 135926 | gt_T=120.0Nm enc_wt=true nest_util=10.5% skid_sf=6.4 |
| `212_bench_pass10_frame_enclosure_geartrain_step` | `benchmark` | PASS | 289230 | frame+enclosure+geartrain+step_ap242_bspline elapsed=289.22ms |
| `213_plane_fea_cst_stiffness_symmetry_rigid_modes` | `plane_fea_2d` | PASS | 25 | sym=0.00e0 null=1.42e-15 cw_inv=8.90e-17 U_ps=17134615.38 U_pe=20989903.85 |
| `214_plane_fea_uniaxial_tension_patch_test_exact` | `plane_fea_2d` | PASS | 325 | sx=120.0 ex=6.000e-4 ey=-1.800e-4 stress_err=7.39e-13 ux_err=6.25e-17 uy_err=1.35e-16 |
| `215_plane_fea_plane_strain_vs_plane_stress_exact` | `plane_fea_2d` | PASS | 334 | ex_ratio=0.910000(exp=0.910000) sz_pe=30.00 vm_pe=88.882(exp=88.882) |
| `216_plane_fea_pure_shear_patch_test_exact` | `plane_fea_2d` | PASS | 339 | tau=50.0 gxy=6.2500e-4 s1=+50 s2=-50 angle=45.0 vm=86.603 max_err=1.83e-12 |
| `217_plane_fea_cantilever_plate_mesh_convergence` | `plane_fea_2d` | PASS | 4982 | d=[0.6789, 0.9078, 0.9821]mm vs Timoshenko=1.0312mm (err=4.76%) |
| `218_plane_fea_plate_with_hole_stress_concentration` | `plane_fea_2d` | PASS | 5647 | Kt_vm=2.953 Kt_s1=2.980 min_sy=-96.3MPa peak=(1.6,10.1) bw=87 |
| `219_plane_fea_quarter_plate_hole_kirsch_convergence` | `plane_fea_2d` | PASS | 2826 | Kt_coarse=2.848 -> Kt_fine=3.040 (Kirsch~3.05) clapeyron=2.05e-15 |
| `220_plane_fea_notched_plate_stress_concentration` | `plane_fea_2d` | PASS | 6333 | Kt(r=14mm)=2.720 < Kt(r=5mm)=4.583 |
| `221_plane_fea_biaxial_and_prescribed_displacement` | `plane_fea_2d` | PASS | 272 | biax_vm=103.923(exp=103.923) Rx=100000.0N(exp=100000.0) U=10000.00 clap_err=3.64e-16 |
| `222_plane_fea_svg_stress_contour_export` | `plane_fea_2d` | PASS | 3443 | svg_bytes=59228 tris=288/288 deterministic=true colormap=true |
| `223_plane_fea_custom_unstructured_and_yield_sf` | `plane_fea_2d` | PASS | 69 | max_vm=35.10MPa min_sf=4.29 Rx=-3000.0N Ry=1600.0N clap=8.68e-16 |
| `224_spring_compression_wahl_rate_stress_exact` | `helical_spring` | PASS | 8 | C=8.0 Kw=1.18402 k=7.2601N/mm tau=482.41MPa f_surge=232.3Hz (4/4 end styles exact) |
| `225_spring_buckling_slenderness_boundaries` | `helical_spring` | PASS | 6 | crit_L0/D: FF=5.25 FH=3.71 HH=2.63 FFree=1.31 (boundary 83mm=safe, 86mm=unsafe) |
| `226_spring_fatigue_goodman_safety_factor` | `helical_spring` | PASS | 5 | Goodman_SF: [0..150N]=1.234 < [75..150N]=1.762 < [150N static]=3.083 \| CV=1.264 SS302=0.951 |
| `227_spring_compression_3d_watertight_stl_step` | `helical_spring` | PASS | 193407 | tris=4640 wt=true euler=2 vol=2846.8mm3(err=3.36%) Z=54.98/55.0 STEP_ok=true |
| `228_spring_torsion_stiffness_ki_stress_exact` | `helical_spring` | PASS | 9 | Ki=1.10268 Ne=5.2653 k=1199.78Nmm/rad theta=42.98deg sig=647.0MPa D'=19.53mm |
| `229_spring_torsion_3d_legs_watertight_glb` | `helical_spring` | PASS | 28386 | tris=3388 wt=true euler=2 vol=1404.2mm3(err=4.02%) max_leg_xy=22.0mm glb=285616B |
| `230_spring_parametric_sweep_monotonicity` | `helical_spring` | PASS | 6 | ratios: (2d)^4=16.000000 (2D)^3=8.000000 (2Na)=2.000000 Kw_monotone=true |
| `231_spring_clash_and_yield_design_check` | `helical_spring` | PASS | 13 | clash_case(y=82.6>ys=15.0, clash=true) \| yield_case(tau=473.7>Ssy=315, sf=0.66) |
| `232_flange_asme_preload_gasket_separation_exact` | `bolted_flange` | PASS | 7 | 8xM16 At=156.67mm2 Fi=65801N T=210.6Nm Cj=0.570 seat=58.6MPa sep_sf=36.89 |
| `233_flange_pressure_sweep_separation_and_leakage` | `bolted_flange` | PASS | 8 | p_oper=[58.6,57.0,54.8,45.9]MPa(20MPa leaks) P_sep=92.22MPa(n_sep=1.000000) over_n_sep=0.833 |
| `234_flange_shear_torque_combined_von_mises` | `bolted_flange` | PASS | 4 | Vb=4500N tau=53.4MPa vm=610.2MPa shear_sf=10.16 slip_sf=1.89 |
| `235_flange_gasket_seating_and_crush_limits` | `bolted_flange` | PASS | 4 | p_seat: low=4.2MPa(seated=false) ok=58.6MPa(safe=true) crush=285.0MPa(not_crushed=false) |
| `236_flange_3d_watertight_euler_and_volume` | `bolted_flange` | PASS | 17019 | 6xM12 wt=true euler=(Some(-12),Some(-12),g=Some(0)) vol=261473.8mm3(err=0.47%) tris=8352 |
| `237_flange_3d_raised_hub_step_ap242_glb_roundtrip` | `bolted_flange` | PASS | 307461 | 8xM16+hub euler=Some(-16) vol_err=0.53% stl_wt=true glb=581552B STEP_ok=true |
| `238_flange_bolt_count_and_size_scaling` | `bolted_flange` | PASS | 41119 | 4xM10:euler=-8 \| 8xM12:euler=-16 \| 12xM16:euler=-24 |
| `239_plane_fea_security_singular_degenerate_nan` | `security_hardening` | PASS | 133 | rejected=10/10 |
| `240_spring_security_invalid_index_solid_nan` | `security_hardening` | PASS | 11 | rejected=8/8 |
| `241_flange_security_invalid_geometry_bolts_nan` | `security_hardening` | PASS | 11 | rejected=8/8 |
| `242_e2e_valve_flange_spring_plate_fea_svg_step` | `multidiscipline_e2e` | PASS | 1398906 | flange(safe=true,sep_sf=44.04) spring(safe=true,goodman=1.31,STEP=true) bracket(Kt=2.97,SF=2.22,svg=53218B) |
| `243_e2e_torsion_spring_flange_notched_fea_glb` | `multidiscipline_e2e` | PASS | 29421 | coupling(slip_sf=3.76,euler=Some(-12)) torsion(goodman=1.94,glb=228824B) notched_link(Kt=3.61) |
| `244_bench_pass11_plane_fea_spring_flange` | `benchmark` | PASS | 38829 | fea(dofs=432,Kt=2.97) springs(comp=3384t,tors=2472t) flange(tris=9984,stl=487KB) |
| `245_cam_cycloidal_svaj_exact_continuous_accel` | `cam_synthesis` | PASS | 2792 | v_max=192.00mm/s a_max=3619.11mm/s2 j_max=136437.4mm/s3 cont_a=true fin_j=true alpha=14.16deg |
| `246_cam_shm_impulse_jerk_vs_cycloidal_comparison` | `cam_synthesis` | PASS | 2612 | SHM: a_jump=24.300 cont_a=false fin_j=false \| Cyc: a_jump=7.6e-15 cont_a=true fin_j=true |
| `247_cam_polynomial_345_svaj_exact_c2` | `cam_synthesis` | PASS | 1193 | 3-4-5: v'=16.1144 a'=23.6916 j'=117.557 cont_a=true fin_j=true alpha=13.63deg |
| `248_cam_polynomial_4567_svaj_exact_c3_zero_jerk` | `cam_synthesis` | PASS | 1311 | 4-5-6-7 C3: v'=14.6224 a'=23.9792 j'=80.004 j_jump=0.0e0 cont_j=true |
| `249_cam_pressure_angle_limit_and_eccentric_offset` | `cam_synthesis` | PASS | 5017 | steep=48.62deg(ok=false) safe=28.07deg(ok=true) inline=26.13deg -> offset(e=8)=22.71deg |
| `250_cam_curvature_undercut_detection_and_fix` | `cam_synthesis` | PASS | 1722 | bad: rho_min=16.49<=Rr=22 (undercut=true) \| good: rho_min=50.44>Rr=8 \| kappa_err=1.04e-9 |
| `251_cam_flat_faced_follower_convexity_and_width` | `cam_synthesis` | PASS | 2460 | bad_rho=-56.07(undercut=true) \| good_rho=59.52 face_w=25.07mm alpha=0 wt=true |
| `252_cam_3d_watertight_solid_and_bored_stl_step` | `cam_synthesis` | PASS | 74092 | solid(E=2, V=109595.6) bored(E=0, V=105765.7) STL_ok=true STEP_AP242_ok=true |
| `253_cam_dxf_r12_and_svg_profile_roundtrip` | `cam_synthesis` | PASS | 3958 | dxf_valid=true entities=244 dxf_pad_vol=67172.3 vs 67172.3 svg=4772B |
| `254_cam_asymmetric_multi_segment_dwell_program` | `cam_synthesis` | PASS | 3193 | 6-seg double-lift: max=22.0mm cont_a=true fin_j=true alpha=19.36deg wt=true |
| `255_cam_knife_edge_vs_roller_offset_invariance` | `cam_synthesis` | PASS | 2513 | pitch_diff=0.00e0 offset_err=8.88e-15 alpha=15.58deg |
| `256_cam_rpm_dynamic_scaling_laws` | `cam_synthesis` | PASS | 2590 | v20/v1=20.00 a20/a1=400.00 j20/j1=8000.00 |
| `257_tol_1d_100k_xoshiro_normal_exact_convergence` | `tolerance_stackup` | PASS | 58760 | Xoshiro 100k: rss_sd=0.06557 mc_sd=0.06550 Cpk=1.000 Ppk=1.001 DPMO(ana=2699.8, mc=2900.0) |
| `258_tol_1d_100k_pcg64_mixed_distributions` | `tolerance_stackup` | PASS | 26485 | PCG64 100k mixed: rss_sd=0.09000 mc_sd=0.08995 shares=(59.3%, 29.6%, 11.1%) |
| `259_tol_modified_rss_bender_bounds_and_sweep` | `tolerance_stackup` | PASS | 450 | T_mrss sweep (RSS=0.20, WC=0.40): 1.00->0.200, 1.25->0.250, 1.50->0.300, 1.80->0.360, 2.50->0.400 |
| `260_tol_erfc_dpmo_six_sigma_benchmark_exact` | `tolerance_stackup` | PASS | 17 | max_rel_err=2.51e-7 \| 3s=2699.80 4s=63.342 6s=0.001973 DPMO \| shifted=6209.7 |
| `261_tol_sensitivity_ranking_pareto_and_amplified` | `tolerance_stackup` | PASS | 1141 | #1=lever_arm(68.5%) #2=pivot_pin(24.7%) \| sd: base=0.0806 tight#1=0.0562 tight#2=0.0727 |
| `262_tol_3d_linear_radial_100k_mc_and_ranking` | `tolerance_stackup` | PASS | 33051 | 3D 100k: rss_r=0.1598 mrss_r=0.1719 wc_r=0.1719 p99=0.1071 DPMO=30.0 #1=oblique_pin(42.3%) |
| `263_tol_asymmetric_bilateral_mean_shift_cp_vs_cpk` | `tolerance_stackup` | PASS | 12158 | nom=1.00 mean=1.17 Cp=2.38 Cpk=0.85 DPMO(ana=5480, mc=5320, hi=5320, lo=0) |
| `264_tol_one_sided_spec_limit_clearance_chain` | `tolerance_stackup` | PASS | 11986 | LSL-only: Cpk=1.00 DPMO=1349.9(mc=1380) \| USL-only: Cpk=1.00 DPMO=1349.9(mc=1520) |
| `265_tol_zero_tolerance_rigid_datum_edge` | `tolerance_stackup` | PASS | 97 | datum_pct=0.0% active_pct=100.0% all_zero_sd=0.0 dpmo=0.0 |
| `266_repair_noisy_soup_weld_and_order_invariance` | `mesh_repair` | PASS | 4228 | welded=318 open:384->0 V1=11237.20 V2=11237.20 orig=11237.20 E=2 |
| `267_repair_degenerate_slivers_duplicates_and_fins` | `mesh_repair` | PASS | 143 | drop(inv=2, deg=2, dup=2, fins=1) -> tris=12 wt=true V=1920.0 E=2 |
| `268_repair_bfs_scrambled_winding_and_inverted_shell` | `mesh_repair` | PASS | 4732 | inconsist:250->0 flipped=234 inv_fixed=0 V=13541.89 (orig=13541.89) E=2 |
| `269_repair_single_triangle_and_planar_quad_hole` | `mesh_repair` | PASS | 283 | 3-hole: +1tri V=3840.0 \| 4-hole(inv): +2tri inv_fix=1 V=3840.0 E=2 |
| `270_repair_multi_hole_and_folded_corner_dihedral` | `mesh_repair` | PASS | 269 | 2-holes: filled=2 V=8000.0 \| folded-90deg-hole: V=8000.0 (exact=8000.0) wt=true |
| `271_repair_cylinder_missing_endcap_centroid_fan` | `mesh_repair` | PASS | 1851 | 32-edge cap hole: open:32->0 +32tris V=21069.75 (orig=21069.75) E=2 |
| `272_repair_concave_l_shape_planar_hole_earclip` | `mesh_repair` | PASS | 263 | concave 6-edge L-hole: +4tris V=7560.0 (exact=7560.0) wt=true E=2 |
| `273_repair_genus1_torus_and_multi_component_shells` | `mesh_repair` | PASS | 13765 | torus(E=0, V=13692.1) \| 2-shells(comps=2, E=4, V=1480.0) |
| `274_repair_full_chaos_stl_step_roundtrip` | `mesh_repair` | PASS | 1363 | chaos healed: open->0 holes=1 fins=1 deg=1 STL_V=7200.0 STEP_ok=true |
| `275_cam_security_invalid_segments_offset_bore_nan` | `security_hardening` | PASS | 22 | cam_adversarial_rejected=10/10 |
| `276_tol_security_invalid_bounds_prng_cf_nan` | `security_hardening` | PASS | 9 | tol_adversarial_rejected=8/8 |
| `277_repair_security_empty_all_nan_bad_tol_bounds` | `security_hardening` | PASS | 130 | repair_adversarial_guards=7/7 |
| `278_e2e_cam_mechanism_to_tolerance_stack_and_dxf_step` | `multidiscipline_e2e` | PASS | 114790 | cam(C3, wt, DXF, STEP) + H7/g6=[+7,+41]um + stack(100k Cpk=1.89, DPMO=0.0) |
| `279_e2e_cam_corrupt_stl_heal_repair_and_cnc_cam` | `multidiscipline_e2e` | PASS | 8935 | cam corrupted -> healed(wt=true, E=2, V=61436.9) -> CNC(zero_gouge=true, cut=1189.1mm, 11004B) |
| `280_bench_pass12_cam_tolerance_100k_mesh_repair` | `benchmark` | PASS | 16023 | cam=2758us \| tol_100k=11226us \| repair_32cap=2018us \| total=16.00ms |

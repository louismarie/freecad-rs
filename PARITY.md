# Parity Scoreboard — freecad-rs

Upstream target: `FreeCAD/FreeCAD (C++/OpenCASCADE + Python)`

**Recorded Corpus Score:** `182/182` (100.0%) — Total eval time: `3200.64 ms`

### Category Summary

| Category | Passed | Total |
|---|---:|---:|
| `arch_bim` | 5 | 5 |
| `assembly_bom` | 3 | 3 |
| `assembly_mates` | 2 | 2 |
| `beam_stress` | 5 | 5 |
| `benchmark` | 8 | 8 |
| `boolean_csg` | 3 | 3 |
| `cam_cnc` | 5 | 5 |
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
| `gdt_tolerance` | 3 | 3 |
| `iges_exchange` | 4 | 4 |
| `iso_standards` | 7 | 7 |
| `kinematics_arm` | 2 | 2 |
| `kinematics_linkages` | 4 | 4 |
| `manufacturing_e2e` | 3 | 3 |
| `mass_diagnostics` | 2 | 2 |
| `mechanical_e2e` | 2 | 2 |
| `mesh_ops` | 3 | 3 |
| `modal_vibration` | 8 | 8 |
| `multidiscipline_e2e` | 3 | 3 |
| `nurbs_geometry` | 1 | 1 |
| `parametric_dag` | 1 | 1 |
| `parametric_expressions` | 2 | 2 |
| `primitives` | 5 | 5 |
| `security_hardening` | 13 | 13 |
| `sheet_metal` | 5 | 5 |
| `sheet_nesting` | 7 | 7 |
| `sketch_solver` | 4 | 4 |
| `slicer_gcode` | 4 | 4 |
| `step_interchange` | 8 | 8 |
| `step_pmi` | 1 | 1 |
| `structural_bim_e2e` | 2 | 2 |
| `structural_fea` | 7 | 7 |
| `structural_section` | 4 | 4 |
| `thermal_analysis` | 6 | 6 |

### Fixture Results

| Case | Category | Status | Time (us) | Detail |
|---|---|---|---:|---|
| `01_extruded_box` | `primitives` | PASS | 54 | tris=12 vol=6000.000 area=2200.000 wt=true euler=2 |
| `02_cylinder_and_translate` | `primitives` | PASS | 311 | tris=256 vol=784.137 area=470.861 wt=true euler=2 |
| `03_sphere_primitive` | `primitives` | PASS | 6818 | tris=3968 vol=4171.996 area=1254.115 wt=true euler=2 |
| `04_cone_frustum_primitive` | `primitives` | PASS | 291 | tris=256 vol=1216.981 area=677.955 wt=true euler=2 |
| `05_torus_primitive` | `primitives` | PASS | 5466 | tris=4096 vol=5012.769 area=2520.031 wt=true euler=0 |
| `06_sketch_right_triangle` | `sketch_solver` | PASS | 114 | res=1.04e-12 iters=5 dof=0 status=FullyConstrained |
| `07_sketch_constrained_bracket` | `sketch_solver` | PASS | 123 | res=6.73e-10 iters=3 dof=0 status=FullyConstrained \| pad: tris=20 vol=3200.000 area=1600.000 wt=true euler=2 |
| `08_sketch_concentric_circles` | `sketch_solver` | PASS | 59 | res=8.02e-10 iters=3 dof=0 status=FullyConstrained |
| `09_pad_l_shape` | `features_pad` | PASS | 116 | tris=20 vol=3840.000 area=1712.000 wt=true euler=2 |
| `10_pad_polygon_symmetric` | `features_pad` | PASS | 46 | tris=20 vol=3117.691 area=1239.615 wt=true euler=2 |
| `11_revolve_cylinder` | `features_revolve` | PASS | 558 | tris=256 vol=1693.736 area=791.091 wt=true euler=2 |
| `12_revolve_vase` | `features_revolve` | PASS | 854 | tris=384 vol=1356.034 area=626.617 wt=true euler=2 |
| `13_revolve_torus` | `features_revolve` | PASS | 1146 | tris=512 vol=1003.696 area=1004.301 wt=true euler=0 |
| `14_csg_cut_plate_hole` | `boolean_csg` | PASS | 4430 | tris=476 vol=14876.280 area=4951.642 wt=true euler=0 |
| `15_csg_union_overlap` | `boolean_csg` | PASS | 280 | tris=28 vol=1500.000 area=800.000 wt=true euler=2 |
| `16_csg_common_intersection` | `boolean_csg` | PASS | 247 | tris=26 vol=336.000 area=292.000 wt=true euler=2 |
| `17_dag_parametric_recompute` | `parametric_dag` | PASS | 1172 | init_eval=4 mut_eval=3 mut_skip=1 vol1=5680.00 vol2=5520.00 wt=true |
| `18_stl_obj_step_roundtrip` | `file_io` | PASS | 3348 | hd_bin=3.32e-14 hd_ascii=5.30e-14 hd_obj=4.78e-14 step_faces=68 euler=2 |
| `19_bench_50_feature_dag` | `benchmark` | PASS | 596 | nodes=50 full=212us inc=81us(eval=2,skip=48) vol1=640.0 vol2=1280.0 |
| `20_step_ap214_brep_roundtrip` | `step_interchange` | PASS | 3602 | schema=AUTOMOTIVE_DESIGN ents=773 dangling=0 faces=44 verts=24 hd=4.49e-15 vol=2874.67 euler=2 |
| `21_step_ap242_csg_solid` | `step_interchange` | PASS | 45621 | schema=AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF ents=6141 dangling=0 faces=360 verts=180 hd=5.75e-9 vol=8223.54 euler=0 |
| `22_fcstd_zip_roundtrip` | `fcstd_archive` | PASS | 41349 | zip=7813B objs=4 vol=11216.84 hd=2.12e-9 wt=true mut_vol=14216.84 mut_eval=3 |
| `23_fcstd_native_xml_sketch_pad` | `fcstd_archive` | PASS | 668 | fcstd_objs=4 schema=4 \| tris=40 vol=2000.000 area=1040.000 wt=true euler=2 |
| `24_feature_chamfer_box` | `features_engineering` | PASS | 102 | tris=44 vol=2874.667 area=1132.379 wt=true euler=2 |
| `25_feature_chamfer_vertical` | `features_engineering` | PASS | 71 | tris=28 vol=6984.000 area=2279.647 wt=true euler=2 |
| `26_feature_fillet_box_smooth` | `features_engineering` | PASS | 5084 | tris=3468 vol=5766.915 area=1792.147 wt=true euler=2 |
| `27_feature_loft_sections` | `features_engineering` | PASS | 86 | tris=12 vol=3500.000 area=1448.683 wt=true euler=2 |
| `28_feature_polar_pattern_and_mirror` | `features_engineering` | PASS | 139 | tris=72 vol=576.000 area=768.000 wt=true euler=12 |
| `29_feature_shell_hollow_enclosure` | `features_engineering` | PASS | 70 | tris=28 vol=3592.000 area=3792.000 wt=true euler=2 |
| `30_drawing_svg_orthographic` | `drawings_2d` | PASS | 642 | views=4 visible=42 hidden=3 dims=8 bytes=8227 |
| `31_drawing_dxf_r12_projection` | `drawings_2d` | PASS | 630 | ver=AC1009 layers=5 lines=72(vis=36) texts=14 bytes=7829 |
| `32_sketch_tangent_symmetric_angle` | `sketch_solver` | PASS | 91 | res=6.41e-11 iters=4 dof=0 status=FullyConstrained |
| `33_bench_100_feature_parallel_dag` | `benchmark` | PASS | 89500 | nodes=101 seq=52592us par=20201us speedup=2.60x tris=7440 vol=46727.61 exact_match=true |
| `34_step_roundtrip_box` | `step_interchange` | PASS | 1634 | schema=AUTOMOTIVE_DESIGN ents=229 vol=3750.000 vol_rel=0.00e0 area_rel=0.00e0 bbox_err=0.00e0 hd=4.44e-15 wt=true euler=2 |
| `35_step_roundtrip_cylinder` | `step_interchange` | PASS | 22773 | analytical_ents=35 rt_ents=3221 hd=4.07e-9 vol_rel=1.18e-10 \| tris=188 vol=2255.493 area=978.993 wt=true euler=2 |
| `36_step_roundtrip_csg_boolean` | `step_interchange` | PASS | 107547 | schema=AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF ents=7943 vol=5503.067 vol_rel=2.20e-11 area_rel=4.70e-11 bbox_err=0.00e0 hd=6.71e-9 wt=true euler=0 |
| `37_step_roundtrip_bracket` | `step_interchange` | PASS | 100304 | schema=AUTOMOTIVE_DESIGN ents=7637 vol=3844.709 vol_rel=2.81e-11 area_rel=4.04e-13 bbox_err=0.00e0 hd=6.95e-9 wt=true euler=0 |
| `38_nurbs_curve_and_surface` | `nurbs_geometry` | PASS | 334 | circle_rad_err=1.78e-15 len_rel=2.53e-5 seam=0.00e0 dome_z=2.000 tris=128 |
| `39_feature_sweep_3d_spline` | `features_engineering` | PASS | 784 | tris=324 vol=305.861 area=425.897 wt=true euler=2 |
| `40_feature_mirror_and_linear_pattern` | `features_engineering` | PASS | 192 | tris=96 vol=960.000 area=1184.000 wt=true euler=16 |
| `41_feature_hole_countersink_counterbore` | `features_engineering` | PASS | 44061 | tris=2620 vol=18297.464 area=5484.849 wt=true euler=0 |
| `42_assembly_mates_clearance` | `assembly_mates` | PASS | 260 | parts=4 mates=4 max_res=7.85e-17 iters=1 bp=0 inter=false inter_vol=0.000 |
| `43_assembly_interference_detection` | `assembly_mates` | PASS | 272 | parts=2 mates=1 max_res=0.00e0 iters=1 bp=1 inter=true inter_vol=600.000 |
| `44_mass_properties_inertia_tensor` | `mass_diagnostics` | PASS | 40 | vol=6000.00 mass=16200.00 com=[105.00,-40.00,35.00] I=[1755000.00,1350000.00,675000.00] |
| `45_mesh_diagnostics_and_winding_repair` | `mass_diagnostics` | PASS | 459 | wt:false->true svol:0.0->3498.7 flipped=22 dup_drop=0 euler=2 |
| `46_security_cyclic_step_rejection` | `security_hardening` | PASS | 138 | cyclic_rejected=true limit_rejected=true |
| `47_security_fcstd_zipbomb_traversal` | `security_hardening` | PASS | 2078 | traversal_rejected=true zipbomb_rejected=true |
| `48_spreadsheet_expressions_units` | `parametric_expressions` | PASS | 9008 | params=22 init_eval=6 vol1=14831.84 cyc_err=true mut_eval=2 mut_skip=4 vol2=14956.84 |
| `49_spreadsheet_cycle_and_incremental_dag` | `parametric_expressions` | PASS | 300 | params=12 init_eval=5 vol1=3000.00 cyc_err=true mut_eval=3 mut_skip=2 vol2=5000.00 |
| `50_dxf_r12_import_extrude` | `dxf_import` | PASS | 41375 | ver=AC1009 ents=5 loops=2 sk_pts=67 \| tris=4746 vol=5307.761 area=2350.374 wt=true euler=0 |
| `51_dxf_r2000_lwpolyline_revolve` | `dxf_import` | PASS | 8035 | ver=AC1015 ents=1 loops=1 sk_pts=29 \| tris=3712 vol=6420.341 area=3067.252 wt=true euler=0 |
| `52_feature_helix_coil_spring` | `features_mechanical` | PASS | 15216 | tris=6956 vol=1584.050 area=2147.894 wt=true euler=2 |
| `53_feature_iso_metric_thread` | `features_mechanical` | PASS | 11647 | tris=11616 vol=970.365 area=791.365 wt=true euler=2 |
| `54_feature_draft_tapered_pad` | `features_mechanical` | PASS | 81 | tris=12 vol=16656.498 area=4252.144 wt=true euler=2 |
| `55_feature_pocket_and_rib` | `features_mechanical` | PASS | 1778 | tris=186 vol=15938.000 area=5583.225 wt=true euler=2 |
| `56_feature_groove_revolve_cut` | `features_mechanical` | PASS | 11033 | tris=960 vol=10152.849 area=2984.433 wt=true euler=2 |
| `57_export_gltf_glb_roundtrip` | `export_gltf_3mf` | PASS | 37528 | glb=55196B gltf=74080B verts=1938 norms=1938 hd_glb=1.07e-6 hd_gltf=1.07e-6 euler=0 |
| `58_export_3mf_roundtrip` | `export_gltf_3mf` | PASS | 26705 | 3mf=5869B unit=millimeter objs=1 tris=588 hd=5.15e-9 wt=true euler=2 |
| `59_step_conical_spherical_toroidal` | `step_interchange` | PASS | 860796 | conical_frustum(tris=188,vol=1215.5,ok=true) \| spherical_solid(tris=2208,vol=4159.0,ok=true) \| toroidal_ring(tris=2304,vol=4670.1,ok=true) |
| `60_step_bspline_surface_and_multishell` | `step_interchange` | PASS | 6683 | bspline_dome_surface(tris=512,vol=88.2,ok=true) \| multishell_assembly_occurrences(tris=1920,vol=1030.5,ok=true) |
| `61_security_step_deep_parens_and_malformed` | `security_hardening` | PASS | 31 | step_depth=true comment=true str=true expr_depth=true glb=true dxf=true |
| `62_bench_50_feature_mechanical_assembly` | `benchmark` | PASS | 193296 | nodes=53 seq=99261us par=48778us inc=388us(eval=3,skip=50,speedup=255.8x) vol1=58072.6 vol2=61469.4 |
| `63_hlr_stepped_block_visibility` | `drawings_hlr` | PASS | 2880 | vis=56 hid=19 a4=true [Top:11/0,Front:14/6,Right:11/0,Isometric:20/13] dxf(vis=56,hid=19,dim=24,a4=true) |
| `64_hlr_through_hole_plate` | `drawings_hlr` | PASS | 14072 | vis=446 hid=68 a4=true [Top:120/0,Front:128/2,Right:116/2,Isometric:82/64] dxf(vis=446,hid=68,dim=24,a4=true) |
| `65_hlr_slotted_bracket_iso` | `drawings_hlr` | PASS | 4217 | vis=81 hid=17 a4=true [Top:25/0,Front:14/3,Right:13/3,Isometric:29/11] dxf(vis=81,hid=17,dim=24,a4=true) |
| `66_hlr_hidden_toggle_and_titleblock` | `drawings_hlr` | PASS | 2933 | vis=42 hid=3 a4=true [Top:12/0,Front:7/0,Right:7/0,Isometric:16/3] dxf(vis=42,hid=3,dim=24,a4=true) |
| `67_sheetmetal_l_bracket_90deg` | `sheet_metal` | PASS | 316 | bends=1 BA=5.969 blank=80.97x40.00 area=3238.8 vol=6502.30(an=6502.65,err=0.006%) wt=true euler=2 |
| `68_sheetmetal_u_channel_dual_flange` | `sheet_metal` | PASS | 559 | bends=2 BA=10.493 blank=110.49x35.00 area=3867.3 vol=7769.14(an=7769.69,err=0.007%) wt=true euler=2 |
| `69_sheetmetal_z_bracket_reverse_bend` | `sheet_metal` | PASS | 528 | bends=2 BA=8.168 blank=88.17x30.00 area=2645.0 vol=3988.49(an=3988.77,err=0.007%) wt=true euler=2 |
| `70_sheetmetal_acute_obtuse_bends` | `sheet_metal` | PASS | 681 | bends=2 BA=15.708 blank=90.71x25.00 area=2267.7 vol=4534.83(an=4535.40,err=0.013%) wt=true euler=2 |
| `71_sheetmetal_four_wall_tray` | `sheet_metal` | PASS | 836 | bends=4 BA=16.336 blank=116.17x96.17 area=9284.8 vol=14012.34(an=14014.92,err=0.018%) wt=true euler=2 |
| `72_slicer_box_exact_volume` | `slicer_gcode` | PASS | 250 | layers=50 riemann_vol=6000.00 mesh_vol=6000.00 err=0.000% perim=5000.0mm fil=765.0mm time=460.0s |
| `73_slicer_cone_frustum_convergence` | `slicer_gcode` | PASS | 4176 | layers=60 riemann_vol=1216.96 mesh_vol=1216.98 err=0.002% perim=2072.6mm fil=211.5mm time=127.3s |
| `74_slicer_holed_plate_multi_loop` | `slicer_gcode` | PASS | 10338 | layers=20 riemann_vol=10872.25 mesh_vol=10872.25 err=0.000% perim=3553.4mm fil=1376.8mm time=336.5s |
| `75_slicer_coplanar_and_gcode_determinism` | `slicer_gcode` | PASS | 621 | layers=10 riemann_vol=3168.00 mesh_vol=3168.00 err=0.000% perim=672.0mm fil=442.2mm time=53.2s |
| `76_section_rectangular_beam_ix_iy` | `structural_section` | PASS | 54 | A=800.00 c=[10.00,20.00] Ix=106666.7 Iy=26666.7 Ixy=0.0 J=133333.3 Sx=5333.3 |
| `77_section_hollow_pipe_polar_j` | `structural_section` | PASS | 25031 | A=802.96 c=[-0.00,0.00] Ix=109026.8 Iy=109026.8 Ixy=-0.0 J=218053.6 Sx=5451.3 |
| `78_section_i_beam_structural` | `structural_section` | PASS | 102 | A=672.00 c=[0.00,0.00] Ix=388224.0 Iy=64256.0 Ixy=0.0 J=452480.0 Sx=12940.8 |
| `79_section_oblique_and_asymmetric_l_beam` | `structural_section` | PASS | 59 | A=384.00 c=[8.62,13.62] Ix=58442.0 Iy=27882.0 Ixy=-22950.0 J=86324.0 Sx=2215.8 oblique45_A=565.69(exp=565.69) |
| `80_edge_degenerate_slicer_section_sheetmetal` | `security_hardening` | PASS | 16 | empty_slice=true zero_h=true bad_lh=true/true miss_sec=true/true bad_sm=true/true/true/true cyc_flange=true |
| `81_e2e_sheetmetal_hlr_slice_section` | `manufacturing_e2e` | PASS | 7792 | sm_vol=5912.8 flat=97.9x30.0 hlr_vis/hid=384/46 slices=46 err=0.01% sec_A=197.1 Ix=9452.7 |
| `82_bench_manufacturing_pipeline` | `benchmark` | PASS | 9357 | sm=344us hlr=5906us slice(100L+gcode)=2460us sec=80us gcode=37712B |
| `83_cam_profile_outside_and_holding_tabs` | `cam_cnc` | PASS | 169 | ops=1 passes=3 tabs=4 drills=0 cut=672.00mm rapid=110.21mm est=58.4s gouge=0.00000mm det=true |
| `84_cam_profile_inside_slot_compensation` | `cam_cnc` | PASS | 88 | ops=1 passes=2 tabs=0 drills=0 cut=472.00mm rapid=31.49mm est=40.5s gouge=0.00000mm det=true |
| `85_cam_pocket_clearing_concentric_zero_gouge` | `cam_cnc` | PASS | 500 | ops=1 passes=21 tabs=0 drills=0 cut=2466.04mm rapid=138.69mm est=171.5s gouge=0.00000mm det=true |
| `86_cam_peck_drilling_g81_g83_cycles` | `cam_cnc` | PASS | 85 | ops=2 passes=22 tabs=0 drills=6 cut=0.00mm rapid=653.80mm est=43.1s gouge=0.00000mm det=true |
| `87_cam_mesh_auto_plate_gcode_svg` | `cam_cnc` | PASS | 33768 | auto_ops=3 drills=2 tabs=4 cut=2525.3mm est=210.5s gouge=0.00000mm |
| `88_stress_cantilever_tip_rect_al6061` | `beam_stress` | PASS | 49 | mat=Al_6061_T6 L=200.0 I=106666.7 M=200000.0 sigma=37.500MPa delta=0.3628mm SF=7.360 max_err=0.0000% |
| `89_stress_cantilever_udl_hollow_pipe_steel4140` | `beam_stress` | PASS | 21588 | mat=Steel_4140 L=500.0 I=109026.8 M=250000.0 sigma=45.860MPa delta=0.6991mm SF=14.283 max_err=0.3218% |
| `90_stress_simply_supported_mid_ibeam_steel1018` | `beam_stress` | PASS | 46 | mat=Steel_1018 L=1000.0 I=388224.0 M=1250000.0 sigma=96.594MPa delta=1.3089mm SF=3.830 max_err=0.0000% |
| `91_stress_simply_supported_udl_ti6al4v_axial` | `beam_stress` | PASS | 18 | mat=Ti_6Al_4V L=800.0 I=312500.0 M=800000.0 sigma=74.000MPa delta=1.4997mm SF=11.892 max_err=0.0000% |
| `92_stress_polymer_pla_petg_abs_yield_check` | `beam_stress` | PASS | 19 | sigma=30.00MPa \| PLA(d=4.114 SF=2.00 pass=true) PETG(d=6.857 SF=1.67) ABS(d=6.261 SF=1.33 pass=false) |
| `93_bom_multimaterial_mass_com_rollup` | `assembly_bom` | PASS | 623 | unique=3 inst=3 mass=83.540g COM=(20.00,20.00,19.46) int=false csv=325B md=602B |
| `94_bom_hardware_grouping_and_interference` | `assembly_bom` | PASS | 979 | unique=2 inst=5 mass=77.999g COM=(30.00,20.00,7.12) int=false csv=280B md=535B |
| `95_bom_exploded_view_glb_and_svg` | `assembly_bom` | PASS | 1459 | parts=4 moved=4 diag=86.9->131.8mm glb=12076B(tris=132) svg=6498B |
| `96_mesh_loop_subdivision_watertight_cube` | `mesh_ops` | PASS | 575 | tris=12->48->192 verts=8->98 watertight=true euler=2 vol_chg=60.62% det=true |
| `97_mesh_qem_decimation_sphere_and_cylinder` | `mesh_ops` | PASS | 5288 | method=qem tris=960->432 (55.0% red) vol_err=0.622% bbox_err=0.0019mm wt=true euler=2 |
| `98_mesh_vertex_clustering_decimation_bounds` | `mesh_ops` | PASS | 720 | method=vertex_clustering tris=256->152 (40.6% red) vol_err=0.526% bbox_err=0.0433mm wt=true euler=2 |
| `99_edge_degenerate_cam_stress_bom_meshops` | `security_hardening` | PASS | 59 | cam=true/true/true/true stress=true/true/true bom=true/true mesh=true/true/true/true/true |
| `100_e2e_parametric_bracket_step_stress_cam_hlr` | `manufacturing_e2e` | PASS | 466298 | vol=51612 step_ok=true SF=6.90(d=0.5573mm) cam(ops=3 drills=2 cut=3362mm gouge=0.0000) hlr(1171/174) |
| `101_e2e_assembly_bom_explode_stress_subdiv` | `manufacturing_e2e` | PASS | 3357 | bom_mass=1436.7g glb=11044B SF=15.48 sub_tris=192 dec_tris=66 wt=true |
| `102_bench_cad_cae_cam_pipeline` | `benchmark` | PASS | 3634 | cam=343us(3912B) stress=11us bom+exp=897us subdiv2=333us qem=2013us |
| `103_kin_fourbar_grashof_crank_rocker` | `kinematics_linkages` | PASS | 101 | class=CrankRocker poses=181/181 mu=[55.15,89.91]deg ana_min=55.15deg curve=153.6mm res=4.26e-14 |
| `104_kin_fourbar_double_crank_and_non_grashof` | `kinematics_linkages` | PASS | 17 | double_crank_drag_link=DoubleCrank(w4_err=5.85e-10), change_point_parallelogram=ChangePoint(w4_err=6.87e-10), non_grashof_triple_rocker=NonGrashof(w4_err=3.72e-10) |
| `105_kin_slider_crank_piston_kinematics` | `kinematics_linkages` | PASS | 28 | inline_stroke=90.000mm offset_stroke=80.322mm peak_v=7048.9mm/s v_err=9.36e-8 a_err=4.92e-8 |
| `106_kin_gear_train_and_planetary_torque` | `kinematics_linkages` | PASS | 14 | train_i=-6.00 out_rpm=-300.0 eff=0.941 \| planetary_i=4.00 out_T=38.80Nm valid=true |
| `107_kin_arm_3dof_planar_fk_ik_roundtrip` | `kinematics_arm` | PASS | 2946 | mode=position dof=3 targets=3 max_pos_err=5.28e-6mm max_rot_err=0.00e0rad jac_err=1.84e-8 unreach_guard=true |
| `108_kin_arm_6dof_spatial_fk_ik_pose` | `kinematics_arm` | PASS | 13240 | mode=pose_6dof dof=6 targets=2 max_pos_err=3.81e-5mm max_rot_err=1.99e-10rad jac_err=3.04e-8 unreach_guard=true |
| `109_std_iso21771_spur_gear_watertight_step` | `iso_standards` | PASS | 271800 | z=20 m=2.0 beta=0deg d_p=40.000mm d_a=44.000mm tris=2880 wt=true euler=0 step_ok=true |
| `110_std_iso21771_helical_gear_watertight` | `iso_standards` | PASS | 7731 | z=18 m=2.0 beta=20deg d_p=38.310mm d_a=42.310mm tris=5184 wt=true euler=2 step_ok=true |
| `111_std_iso21771_meshing_gear_pair_collision_free` | `iso_standards` | PASS | 53699 | cd=48.000mm ratio=2.00 eps_a=1.583 clr=0.500mm collisions=0 valid=true |
| `112_std_iso4017_hex_bolt_watertight_step` | `iso_standards` | PASS | 104370 | ISO 4017 M8x30 s=13.0 k=5.3 vol=2274.7mm3 err=0.188% wt=true euler=2 step_ents=8185 |
| `113_std_iso4032_hex_nut_and_iso7089_washer` | `iso_standards` | PASS | 79627 | nut_M8(wt=true e=0 err=0.089%) washer_M8(wt=true e=0 err=0.285%) step=ok |
| `114_std_din625_ball_bearing_6204_assembly` | `iso_standards` | PASS | 35972 | DIN625 6204 (20x47x14mm, 8 balls) collision_free=true wt=true euler=16 |
| `115_std_fastener_bolt_nut_washer_bearing_stack` | `iso_standards` | PASS | 21756 | parts=5 unique=4 mass=14.78g interference=false |
| `116_tol_stackup_1d_wc_rss_montecarlo_cpk` | `gdt_tolerance` | PASS | 5253 | nom=1.000 WC=[0.810,1.430] RSS_3s=±0.1910 MC(N=10000) mean=1.1196 sd=0.0636 Cpk=3.56 Ppk=3.57 yield=100.00% |
| `117_tol_stackup_3d_vector_chain` | `gdt_tolerance` | PASS | 5629 | wc_rad=0.1152mm rss3s_rad=0.1086mm mc_p99=0.0664mm yield=100.00% |
| `118_tol_iso286_clearance_transition_interference_fits` | `gdt_tolerance` | PASS | 33 | Ø20 H7/g6=[+7,+41]um \| Ø20 H7/k6=[-15,+19]um \| Ø20 H7/p6=[-35,-1]um \| Ø20 P7/h6=[-35,-1]um \| Ø50 H7/g6=[+9,+50]um \| Ø50 H7/p6=[-42,-1]um \| Ø10 H7/h6=[+0,+24]um |
| `119_pmi_step_ap242_dimension_gdt_roundtrip` | `step_pmi` | PASS | 2153 | schema=AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF ents=261 geom_conserved=true pmi=8/8 exact=true |
| `120_edge_degenerate_kinematics_standards_tolerance` | `security_hardening` | PASS | 22 | pass7_adversarial_rejected=10/10 |
| `121_e2e_gearbox_standards_kinematics_tolerance_pmi` | `mechanical_e2e` | PASS | 79081 | plan_i=4.0 pair_cd=36.0mm eps=1.53 brg_ok=true fit=Interference Cpk=4.15 pmi_rt=true |
| `122_e2e_robot_arm_ik_links_stress_cam` | `mechanical_e2e` | PASS | 2272 | ik_err=1.78e-9mm SF=22.08 cam_gouge=0.0000mm pmi_exact=true |
| `123_bench_kinematics_standards_tolerance_pipeline` | `benchmark` | PASS | 16672 | fourbar181=101us gearpair+6204=13877us mc10k+iso286=800us step_pmi_rt=1878us |
| `124_fea_2d_truss_three_bar_textbook` | `structural_fea` | PASS | 57 | N_AB=25000.0 N_AC=-21213.2 N_BC=-35355.3 eq_res=3.64e-12 |
| `125_fea_2d_pratt_bridge_truss_buckling` | `structural_fea` | PASS | 104 | TC12=-160000N EP=-150000N D_L=50000N V2=0.00e0N min_buck_SF=1.619 |
| `126_fea_2d_warren_truss_equilibrium` | `structural_fea` | PASS | 87 | D1=-34641.0N D3=0.00e0N B12=34641.0N T12=-34641.0N |
| `127_fea_2d_indeterminate_three_bar_truss` | `structural_fea` | PASS | 18 | uy=-0.836838mm F_vert=70294.37N F_diag=35147.19N |
| `128_fea_3d_space_frame_tripod_truss` | `structural_fea` | PASS | 26 | Na=-42064.8N Nb=-6696.5N Nc=-23349.8N eq_M=3.73e-9 |
| `129_fea_2d_portal_frame_bending_axial` | `structural_fea` | PASS | 42 | sway=17.1183mm sumRx=-20000.0N sumRy=30000.0N M_col=2.41e7Nmm |
| `130_fea_3d_cantilever_space_frame` | `structural_fea` | PASS | 34 | ux=0.09756 uy=38.1098 uz=-50.8130 rx=0.00527 ry=0.03049 rz=0.02287 |
| `131_fea_singular_unconstrained_mechanism_rejection` | `security_hardening` | PASS | 81 | fea_adversarial_rejected=8/8 |
| `132_thermal_1d_composite_wall_convection` | `thermal_analysis` | PASS | 6 | R_tot=0.25555K/W U=0.3261W/m2K Q=117.39W |
| `133_thermal_1d_cylindrical_pipe_insulation` | `thermal_analysis` | PASS | 6 | R_tot=0.13979K/W Q=1144.60W q'=76.31W/m r_cr=0.0050m |
| `134_thermal_fin_heatsink_efficiency_array` | `thermal_analysis` | PASS | 5 | m=14.66/m eta=0.9206 eps=33.03 Q_ad=121.47W Q_cv=124.07W R_th=0.494K/W |
| `135_thermal_2d_laplace_fourier_analytical` | `thermal_analysis` | PASS | 2224 | max_abs_err=0.02138C T_center=51.264C balance_res=5.64e-11W |
| `136_thermal_2d_dirichlet_neumann_convective_grid` | `thermal_analysis` | PASS | 239 | Q_in=800.000W (exact=800.000W) T_right=53.333C res=1.19e-10W |
| `137_thermal_3d_steady_state_block_conduction` | `thermal_analysis` | PASS | 505 | iters=15 Q=187.500W T_mid=118.750C res=1.13e-9 |
| `138_thermal_edge_degenerate_and_bounds` | `security_hardening` | PASS | 15 | thermal_adversarial_rejected=6/6 |
| `139_arch_bim_mitered_room_doors_windows` | `arch_bim` | PASS | 577 | watertight=true net_wall=44.55m2 concrete=13.278m3 tris=196 |
| `140_arch_bim_lshape_house_floorplan_svg_dxf` | `arch_bim` | PASS | 921 | floor=44.0m2 svg_vis=7 dxf_lines=40 dxf_layers=5 |
| `141_arch_bim_concrete_stairs_and_slab` | `arch_bim` | PASS | 457 | riser=175.0mm blondel=630.0mm stairs_vol=1.451m3 total_conc=2.027m3 |
| `142_arch_bim_gabled_roof_truss_array` | `arch_bim` | PASS | 1091 | trusses=6 linear=146.37m timber_vol=1.317m3 watertight=true |
| `143_arch_bim_full_house_glb_step_bom` | `arch_bim` | PASS | 18301 | glb=58376B stl=34284B step=495281B conc=14.225m3 timber=0.457m3 |
| `144_arch_bim_edge_degenerate_validation` | `security_hardening` | PASS | 25 | arch_adversarial_rejected=6/6 |
| `145_iges_parse_lines_arcs_points_110_100_116` | `iges_exchange` | PASS | 257 | entities=5 perim=182.832mm pad_vol=22273.1mm3 (exp=22283.2) watertight=true |
| `146_iges_parse_nurbs_126_curve_evaluation` | `iges_exchange` | PASS | 102 | nurbs_r_err=2.74e-12 arc_len=39.2689 (exact=39.2699) |
| `147_iges_parse_transform_124_chained_matrices` | `iges_exchange` | PASS | 71 | world_pt=Some(Vec3(-2.0, 65.0, 5.0)) |
| `148_iges_roundtrip_export_parse_conservation` | `iges_exchange` | PASS | 262 | deterministic=true types=5 total_len=124.7697mm sections=[1, 3, 10, 15] |
| `149_iges_security_malformed_cycles_bounds` | `security_hardening` | PASS | 139 | iges_adversarial_rejected=6/6 |
| `150_e2e_arch_roof_truss_to_fea_buckling` | `structural_bim_e2e` | PASS | 1560 | truss_disp=2.757mm yield_SF=10.79 buck_SF=3.21 eq=true |
| `151_e2e_arch_wall_to_thermal_heatloss_and_iges` | `structural_bim_e2e` | PASS | 749 | wall_Q=305.9W U=0.275W/m2K 2d_res=8.97e-14W iges_perim=18000mm |
| `152_bench_pass8_fea_thermal_arch_iges_pipeline` | `benchmark` | PASS | 21416 | pratt=true tripod3d=true laplace2d=true bim_house=true iges_rt=true |
| `153_modal_sdof_and_2dof_spring_mass_exact` | `modal_vibration` | PASS | 22 | sdof_f=3.1831Hz 2dof_w=[15.8114,27.3861] M_orth=0.00e0 |
| `154_modal_5dof_spring_mass_chain_orthogonality` | `modal_vibration` | PASS | 33 | f=[2.49..12.36]Hz eff_m=10.5000/10.5000kg M_orth=4.44e-16 |
| `155_modal_cantilever_beam_analytical_match` | `modal_vibration` | PASS | 1438 | f1=16.710Hz(ref 16.710, err=1.31e-7) f2=104.72Hz(err=5.11e-6) f3=293.24Hz(err=3.98e-5) |
| `156_modal_simply_supported_beam_harmonics` | `modal_vibration` | PASS | 2576 | f1=18.109Hz ratio=[1 : 4.0000 : 9.0003] max_anal_err=3.40e-5 |
| `157_modal_fixed_fixed_and_fixed_pinned_beams` | `modal_vibration` | PASS | 4845 | f1: cant=11.46 < ss=32.17 < fp=50.25 < ff=72.92 Hz (err_ff=1.53e-4) |
| `158_modal_free_free_beam_rigid_body_modes` | `modal_vibration` | PASS | 1717 | rigid=2 flex_f1=104.43Hz flex_f2=287.87Hz anal_err=1.49e-4 |
| `159_modal_cantilever_tip_mass_rayleigh_shift` | `modal_vibration` | PASS | 2583 | bare_f1=22.33Hz loaded_f1=5.357Hz rayleigh=5.357Hz |
| `160_modal_2d_frame_and_3d_truss_fea_eigen` | `modal_vibration` | PASS | 86 | frame_f1=7.04Hz tripod_f1=83.44Hz orth=4.44e-16 |
| `161_piping_laminar_hagen_poiseuille_exact` | `fluid_piping` | PASS | 612 | Re=153.7 f=0.4165 dP=75620.2Pa(HP=75620.2) watertight=true euler=0 |
| `162_piping_turbulent_colebrook_white_moody` | `fluid_piping` | PASS | 213 | Re=190262 f=0.01865 cb_res=7.99e-15 h_L=3.469m dP=33955.1Pa moody_1e5=0.02217 |
| `163_piping_roughness_sweep_smooth_to_concrete` | `fluid_piping` | PASS | 527 | f=[0.01507, 0.01816, 0.02574, 0.03814] |
| `164_piping_3d_elbows_valves_minor_losses` | `fluid_piping` | PASS | 4141 | elbows=4 K=16.80 h_min=4.882m h_maj=1.404m dZ=6.0m watertight=true |
| `165_piping_elevation_lift_and_pump_power` | `fluid_piping` | PASS | 312 | up_dP=248672Pa P_hyd=2486.7W P_shaft=3453.8W down_P_hyd=0.0W |
| `166_piping_parallel_two_branch_flow_split` | `fluid_piping` | PASS | 3452 | Q1=0.02292 Q2=0.00708 q_err=1.91e-16 dh_err=5.77e-15m H=3.184m |
| `167_piping_series_reducer_multi_diameter` | `fluid_piping` | PASS | 641 | v_ratio=4.0000 H_total=4.6668m dP=44997.1Pa watertight=true |
| `168_piping_3d_mesh_volume_and_glb_step_export` | `fluid_piping` | PASS | 67472 | hollow_err=0.0032(E=0) solid_err=0.0032(E=2) glb=452612B |
| `169_nest_exact_tiling_100pct_utilization` | `sheet_nesting` | PASS | 84 | sheets=1 parts=20 util=100.00% overlaps_zero=true bounds=true |
| `170_nest_kerf_clearance_and_sheet_margin` | `sheet_nesting` | PASS | 20 | parts=16 util=60.76% min_gap=3.000mm bounds=true |
| `171_nest_rotation_unlocks_tight_fit` | `sheet_nesting` | PASS | 11 | fixed_err=true rot90_all=true util=72.00% |
| `172_nest_multi_sheet_batch_production` | `sheet_nesting` | PASS | 152 | sheets=3 parts=45 util=61.06% waste=2336400mm2 |
| `173_nest_non_rectangular_l_and_u_polygons` | `sheet_nesting` | PASS | 51 | parts=18 poly_util=23.04% bbox_util=39.20% zero_overlaps=true |
| `174_nest_svg_and_dxf_r12_roundtrip_export` | `sheet_nesting` | PASS | 230 | dxf_lines=46 dxf_loops=11 svg=3651B |
| `175_nest_from_dxf_import_and_heuristics` | `sheet_nesting` | PASS | 230 | auto_sheets=1 util=26.55% heuristic=maxrects_bssf_area deterministic=true |
| `176_modal_security_indefinite_nonspd_and_bounds` | `security_hardening` | PASS | 11 | rejected=[true,true,true,true,true,true] |
| `177_piping_security_zero_diam_reversal_nan` | `security_hardening` | PASS | 6 | rejected=[true,true,true,true,true,true] |
| `178_nest_security_oversized_zero_area_overflow` | `security_hardening` | PASS | 16 | rejected=[true,true,true,true,true,true] |
| `179_e2e_sheetmetal_unfold_to_nest_dxf_svg` | `multidiscipline_e2e` | PASS | 977 | sheets=1 parts=24 bends=40 util=30.29% dxf_lines=142 |
| `180_e2e_frame_fea_modal_vibration_step_bom` | `multidiscipline_e2e` | PASS | 250 | SF=1.36 f1=13.89Hz bom_mass=78.70kg bom_lines=2 |
| `181_e2e_piping_hydraulics_thermal_and_3d_glb` | `multidiscipline_e2e` | PASS | 8062 | L=42.85m dP=96548Pa P_pump=1857W Q_loss=1044.4W glb=162308B |
| `182_bench_pass9_modal_piping_nest_pipeline` | `benchmark` | PASS | 5866 | modal(f1=16.710Hz(ref 16.710, err=1.31e-7) f2=104.72Hz(err=5.11e-6) f3=293.24Hz(err=3.98e-5)) \| piping(Q1=0.02292 Q2=0.00708 q_err=1.91e-16 dh_err=5.77e-15m H=3.184m) \| nest(sheets=1 parts=24 bends=40 util=30.29% dxf_lines=142) |

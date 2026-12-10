use std::fs;
use std::process::Command;

#[test]
fn cli_build_inspect_and_diff_pipeline() {
    let bin = env!("CARGO_BIN_EXE_freecad-rs");
    let dir = std::env::temp_dir().join(format!("freecad_rs_cli_test_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();

    let model_path = dir.join("bracket.json");
    let stl_path = dir.join("bracket.stl");
    let obj_path = dir.join("bracket.obj");

    let model_json = r#"{
      "name": "cli_bracket",
      "parameters": { "w": 20.0, "d": 10.0, "h": 5.0 },
      "features": [
        { "id": "plate", "op": "box", "sx": "w", "sy": "d", "sz": "h" }
      ],
      "output": "plate"
    }"#;
    fs::write(&model_path, model_json).unwrap();

    // 1. Build STL with --stats
    let out_stl = Command::new(bin)
        .args([
            "build",
            model_path.to_str().unwrap(),
            "-o",
            stl_path.to_str().unwrap(),
            "--stats",
        ])
        .output()
        .unwrap();
    assert!(
        out_stl.status.success(),
        "build stl failed: {}",
        String::from_utf8_lossy(&out_stl.stderr)
    );
    let stdout = String::from_utf8_lossy(&out_stl.stdout);
    assert!(stdout.contains("volume:    1000.000000"));
    assert!(stdout.contains("watertight:true"));

    // 2. Build OBJ
    let out_obj = Command::new(bin)
        .args([
            "build",
            model_path.to_str().unwrap(),
            "-o",
            obj_path.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(out_obj.status.success());

    // 3. Inspect STL
    let out_inspect = Command::new(bin)
        .args(["inspect", stl_path.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(out_inspect.status.success());
    let ins_stdout = String::from_utf8_lossy(&out_inspect.stdout);
    assert!(ins_stdout.contains("triangles:     12"));
    assert!(ins_stdout.contains("euler:         2"));

    // 4. Diff STL vs OBJ within tolerance
    let out_diff = Command::new(bin)
        .args([
            "diff",
            stl_path.to_str().unwrap(),
            obj_path.to_str().unwrap(),
            "--tol",
            "0.01",
        ])
        .output()
        .unwrap();
    assert!(
        out_diff.status.success(),
        "diff failed: {}",
        String::from_utf8_lossy(&out_diff.stdout)
    );
    let diff_stdout = String::from_utf8_lossy(&out_diff.stdout);
    assert!(diff_stdout.contains("PASS"));

    // 5. Build STEP AP214 & inspect STEP
    let step_path = dir.join("bracket.step");
    let out_step = Command::new(bin)
        .args([
            "build",
            model_path.to_str().unwrap(),
            "-o",
            step_path.to_str().unwrap(),
            "--schema",
            "ap214",
        ])
        .output()
        .unwrap();
    assert!(out_step.status.success());

    let out_step_ins = Command::new(bin)
        .args(["inspect", step_path.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(out_step_ins.status.success());
    let step_ins_stdout = String::from_utf8_lossy(&out_step_ins.stdout);
    assert!(step_ins_stdout.contains("schema:        AUTOMOTIVE_DESIGN"));
    assert!(step_ins_stdout.contains("valid:         true"));
    assert!(step_ins_stdout.contains("dangling_refs: 0"));

    // 6. Build .FCStd archive, re-build STL from .FCStd using --parallel, and diff against original STL
    let fcstd_path = dir.join("bracket.fcstd");
    let stl_from_fcstd = dir.join("from_fcstd.stl");
    let out_fcstd = Command::new(bin)
        .args([
            "build",
            model_path.to_str().unwrap(),
            "-o",
            fcstd_path.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(out_fcstd.status.success());

    let out_rebuild = Command::new(bin)
        .args([
            "build",
            fcstd_path.to_str().unwrap(),
            "-o",
            stl_from_fcstd.to_str().unwrap(),
            "--parallel",
        ])
        .output()
        .unwrap();
    assert!(out_rebuild.status.success());

    let out_diff_fcstd = Command::new(bin)
        .args([
            "diff",
            stl_path.to_str().unwrap(),
            stl_from_fcstd.to_str().unwrap(),
            "--tol",
            "0.001",
        ])
        .output()
        .unwrap();
    assert!(out_diff_fcstd.status.success());

    // 7. Build 2D SVG and DXF R12 technical drawings
    let svg_path = dir.join("bracket.svg");
    let dxf_path = dir.join("bracket.dxf");
    let out_svg = Command::new(bin)
        .args([
            "build",
            model_path.to_str().unwrap(),
            "-o",
            svg_path.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(out_svg.status.success());
    let svg_content = fs::read_to_string(&svg_path).unwrap();
    assert!(svg_content.contains("<svg "));
    assert!(svg_content.contains("TOP (XY)"));

    let out_dxf = Command::new(bin)
        .args([
            "build",
            model_path.to_str().unwrap(),
            "-o",
            dxf_path.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(out_dxf.status.success());
    let dxf_content = fs::read_to_string(&dxf_path).unwrap();
    assert!(dxf_content.contains("AC1009"));
    assert!(dxf_content.contains("ENTITIES"));

    // 8. Bidirectional import-step -> STL and diff against original STL
    let imported_stl = dir.join("imported_from_step.stl");
    let out_imp = Command::new(bin)
        .args([
            "import-step",
            step_path.to_str().unwrap(),
            "-o",
            imported_stl.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(
        out_imp.status.success(),
        "import-step failed: {}",
        String::from_utf8_lossy(&out_imp.stderr)
    );
    let imp_stdout = String::from_utf8_lossy(&out_imp.stdout);
    assert!(imp_stdout.contains("valid:         true"));
    assert!(imp_stdout.contains("volume:        1000.000000"));
    assert!(imp_stdout.contains("watertight:    true"));

    let out_diff_step = Command::new(bin)
        .args([
            "diff",
            stl_path.to_str().unwrap(),
            imported_stl.to_str().unwrap(),
            "--tol",
            "0.001",
        ])
        .output()
        .unwrap();
    assert!(out_diff_step.status.success());

    // 9. Inspect with mass properties & inertia tensor
    let out_ins_mass = Command::new(bin)
        .args(["inspect", stl_path.to_str().unwrap(), "--density", "2.0"])
        .output()
        .unwrap();
    assert!(out_ins_mass.status.success());
    let mass_stdout = String::from_utf8_lossy(&out_ins_mass.stdout);
    assert!(mass_stdout.contains("center_of_mass:[10.000000, 5.000000, 2.500000]"));
    assert!(mass_stdout.contains("mass:          2000.000000"));

    // 10. Repair an inverted OBJ mesh and verify outward winding restoration
    let inverted_obj = dir.join("inverted.obj");
    let repaired_stl = dir.join("repaired.stl");
    let mut inverted = freecad_rs_core::make_box(10.0, 10.0, 10.0, false);
    inverted.flip_winding();
    let inv_obj_txt = freecad_rs_core::write_obj(&inverted, "inv").unwrap();
    fs::write(&inverted_obj, inv_obj_txt).unwrap();

    let out_repair = Command::new(bin)
        .args([
            "repair",
            inverted_obj.to_str().unwrap(),
            "-o",
            repaired_stl.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(out_repair.status.success());
    let rep_stdout = String::from_utf8_lossy(&out_repair.stdout);
    assert!(rep_stdout.contains("inverted_fixed:     1"));
    assert!(rep_stdout.contains("signed_volume:      -1000.000000 -> 1000.000000"));

    // 11. check-assembly: passing clearance assembly vs failing colliding assembly
    let asm_ok_path = dir.join("asm_ok.json");
    let asm_ok_json = r#"{
      "name": "clearance_stack",
      "parts": [
        {
          "name": "base",
          "fixed": true,
          "document": {
            "name": "base",
            "features": [{ "id": "b", "op": "box", "sx": 20.0, "sy": 20.0, "sz": 10.0 }],
            "output": "b"
          }
        },
        {
          "name": "cap",
          "document": {
            "name": "cap",
            "features": [{ "id": "c", "op": "box", "sx": 20.0, "sy": 20.0, "sz": 5.0 }],
            "output": "c"
          }
        }
      ],
      "mates": [
        {
          "type": "coplanar",
          "part_a": "base",
          "plane_a_point": [0.0, 0.0, 10.0],
          "plane_a_normal": [0.0, 0.0, 1.0],
          "part_b": "cap",
          "plane_b_point": [0.0, 0.0, 0.0],
          "plane_b_normal": [0.0, 0.0, -1.0],
          "anti_aligned": true,
          "offset": 0.0
        }
      ]
    }"#;
    fs::write(&asm_ok_path, asm_ok_json).unwrap();
    let out_asm_ok = Command::new(bin)
        .args(["check-assembly", asm_ok_path.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(
        out_asm_ok.status.success(),
        "check-assembly ok failed: {}",
        String::from_utf8_lossy(&out_asm_ok.stdout)
    );
    let asm_ok_stdout = String::from_utf8_lossy(&out_asm_ok.stdout);
    assert!(asm_ok_stdout.contains("interference:       false"));

    let asm_bad_path = dir.join("asm_bad.json");
    let asm_bad_json = r#"{
      "name": "colliding_blocks",
      "parts": [
        {
          "name": "a",
          "fixed": true,
          "document": {
            "name": "a",
            "features": [{ "id": "b", "op": "box", "sx": 10.0, "sy": 10.0, "sz": 10.0 }],
            "output": "b"
          }
        },
        {
          "name": "b",
          "document": {
            "name": "b",
            "features": [{ "id": "b", "op": "box", "sx": 10.0, "sy": 10.0, "sz": 10.0 }],
            "output": "b"
          }
        }
      ],
      "mates": [
        {
          "type": "rigid",
          "part_a": "a",
          "part_b": "b",
          "offset": [5.0, 0.0, 0.0],
          "rotation_deg": [0.0, 0.0, 0.0]
        }
      ]
    }"#;
    fs::write(&asm_bad_path, asm_bad_json).unwrap();
    let out_asm_bad = Command::new(bin)
        .args(["check-assembly", asm_bad_path.to_str().unwrap()])
        .output()
        .unwrap();
    assert!(!out_asm_bad.status.success());
    let asm_bad_stdout = String::from_utf8_lossy(&out_asm_bad.stdout);
    assert!(asm_bad_stdout.contains("interference:       true"));

    // 12. Export glTF 2.0 (.gltf), binary GLB (.glb), and 3MF (.3mf), then diff against STL
    let glb_path = dir.join("bracket.glb");
    let gltf_path = dir.join("bracket.gltf");
    let tmf_path = dir.join("bracket.3mf");
    for p in [&glb_path, &gltf_path, &tmf_path] {
        let out = Command::new(bin)
            .args([
                "build",
                model_path.to_str().unwrap(),
                "-o",
                p.to_str().unwrap(),
            ])
            .output()
            .unwrap();
        assert!(
            out.status.success(),
            "build {} failed: {}",
            p.display(),
            String::from_utf8_lossy(&out.stderr)
        );
        let d = Command::new(bin)
            .args([
                "diff",
                stl_path.to_str().unwrap(),
                p.to_str().unwrap(),
                "--tol",
                "0.01",
            ])
            .output()
            .unwrap();
        assert!(
            d.status.success(),
            "diff stl vs {} failed: {}",
            p.display(),
            String::from_utf8_lossy(&d.stdout)
        );
    }

    // 13. import-dxf -> 3D Pad exported directly to .glb
    let sample_dxf_path = dir.join("flange.dxf");
    let dxf_glb_path = dir.join("flange.glb");
    let dxf_src = "\
0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1015\n0\nENDSEC\n\
0\nSECTION\n2\nENTITIES\n\
0\nLWPOLYLINE\n8\nOUTER\n90\n4\n70\n1\n\
10\n0\n20\n0\n10\n30\n20\n0\n10\n30\n20\n20\n10\n0\n20\n20\n\
0\nENDSEC\n0\nEOF\n";
    fs::write(&sample_dxf_path, dxf_src).unwrap();
    let out_idxf = Command::new(bin)
        .args([
            "import-dxf",
            sample_dxf_path.to_str().unwrap(),
            "--height",
            "8",
            "-o",
            dxf_glb_path.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(
        out_idxf.status.success(),
        "import-dxf failed: {}",
        String::from_utf8_lossy(&out_idxf.stderr)
    );
    let idxf_stdout = String::from_utf8_lossy(&out_idxf.stdout);
    assert!(idxf_stdout.contains("volume:       4800.000000"));
    assert!(idxf_stdout.contains("watertight:   true"));

    // 14. HLR 3-view + isometric drawing CLI (SVG + DXF R12)
    let hlr_svg = dir.join("hlr.svg");
    let hlr_dxf = dir.join("hlr.dxf");
    let out_hlr_svg = Command::new(bin)
        .args([
            "drawing",
            model_path.to_str().unwrap(),
            "-o",
            hlr_svg.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_hlr_svg.status.success(),
        "drawing svg failed: {}",
        String::from_utf8_lossy(&out_hlr_svg.stderr)
    );
    let hlr_svg_text = fs::read_to_string(&hlr_svg).unwrap();
    assert!(hlr_svg_text.contains("ISO A4"));
    let out_hlr_dxf = Command::new(bin)
        .args([
            "drawing",
            stl_path.to_str().unwrap(),
            "-o",
            hlr_dxf.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(
        out_hlr_dxf.status.success(),
        "drawing dxf failed: {}",
        String::from_utf8_lossy(&out_hlr_dxf.stderr)
    );
    assert!(fs::read_to_string(&hlr_dxf).unwrap().contains("AC1009"));

    // 15. Sheet Metal CLI (folded 3D STL + unfolded 2D flat-pattern DXF)
    let sm_spec = dir.join("l_bracket_sm.json");
    let sm_stl = dir.join("l_bracket_folded.stl");
    let sm_dxf = dir.join("l_bracket_flat.dxf");
    let sm_json = r#"{
      "name": "cli_l_bracket",
      "base": {
        "width": 50.0,
        "length": 40.0,
        "thickness": 2.0,
        "default_bend_radius": 3.0,
        "default_k_factor": 0.40
      },
      "flanges": [
        { "id": "flange_1", "edge": "pos_x", "length": 25.0, "bend_angle_deg": 90.0 }
      ]
    }"#;
    fs::write(&sm_spec, sm_json).unwrap();
    let out_sm = Command::new(bin)
        .args([
            "sheetmetal",
            sm_spec.to_str().unwrap(),
            "--folded",
            sm_stl.to_str().unwrap(),
            "--flat",
            sm_dxf.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(
        out_sm.status.success(),
        "sheetmetal failed: {}",
        String::from_utf8_lossy(&out_sm.stderr)
    );
    let sm_stdout = String::from_utf8_lossy(&out_sm.stdout);
    assert!(sm_stdout.contains("wt=true euler=2"));
    assert!(fs::read_to_string(&sm_dxf).unwrap().contains("BEND_UP"));

    // 16. 3D Print Mesh Slicer + G-code CLI
    let gcode_path = dir.join("bracket.gcode");
    let out_slice = Command::new(bin)
        .args([
            "slice",
            stl_path.to_str().unwrap(),
            "--layer-height",
            "0.5",
            "-o",
            gcode_path.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(
        out_slice.status.success(),
        "slice failed: {}",
        String::from_utf8_lossy(&out_slice.stderr)
    );
    let gcode_text = fs::read_to_string(&gcode_path).unwrap();
    assert!(gcode_text.contains("G21") && gcode_text.contains(";LAYER:0"));

    // 17. Cross-Section Structural Properties CLI
    let sec_svg = dir.join("section.svg");
    let out_sec = Command::new(bin)
        .args([
            "section",
            stl_path.to_str().unwrap(),
            "--plane",
            "z=2.5",
            "--svg",
            sec_svg.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_sec.status.success(),
        "section failed: {}",
        String::from_utf8_lossy(&out_sec.stderr)
    );
    let sec_stdout = String::from_utf8_lossy(&out_sec.stdout);
    assert!(sec_stdout.contains("\"polar_j\""));
    assert!(fs::read_to_string(&sec_svg)
        .unwrap()
        .contains("<path class=\"section\""));

    // 18. CNC 2.5D CAM CLI (auto-derived from STL -> GRBL G-code + SVG preview)
    let cam_gcode = dir.join("bracket_cnc.nc");
    let cam_svg = dir.join("bracket_cnc.svg");
    let out_cam = Command::new(bin)
        .args([
            "cam",
            stl_path.to_str().unwrap(),
            "--tool-diameter",
            "4.0",
            "--stepdown",
            "2.0",
            "--stepover",
            "1.8",
            "--tabs",
            "4",
            "-o",
            cam_gcode.to_str().unwrap(),
            "--svg",
            cam_svg.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_cam.status.success(),
        "cam failed: {}",
        String::from_utf8_lossy(&out_cam.stderr)
    );
    let cam_stdout = String::from_utf8_lossy(&out_cam.stdout);
    assert!(cam_stdout.contains("\"zero_gouge_verified\": true"));
    assert!(fs::read_to_string(&cam_gcode)
        .unwrap()
        .contains("G90 G21 G17 G54"));
    assert!(fs::read_to_string(&cam_svg).unwrap().contains("<svg"));

    // 19. Euler-Bernoulli Beam Stress CLI
    let out_stress = Command::new(bin)
        .args([
            "stress",
            stl_path.to_str().unwrap(),
            "--plane",
            "z=2.5",
            "--material",
            "Al_6061_T6",
            "--support",
            "cantilever-tip",
            "--load",
            "100",
            "--length",
            "100",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_stress.status.success(),
        "stress failed: {}",
        String::from_utf8_lossy(&out_stress.stderr)
    );
    let stress_stdout = String::from_utf8_lossy(&out_stress.stdout);
    assert!(stress_stdout.contains("\"safety_factor_yield\""));
    assert!(stress_stdout.contains("\"max_deflection_mm\""));

    // 20. Assembly BOM + Exploded GLB/SVG CLI
    let bom_csv = dir.join("bom.csv");
    let exp_glb = dir.join("exploded.glb");
    let exp_svg = dir.join("exploded.svg");
    let out_bom = Command::new(bin)
        .args([
            "bom",
            asm_ok_path.to_str().unwrap(),
            "--format",
            "csv",
            "-o",
            bom_csv.to_str().unwrap(),
            "--explode",
            "0.8",
            "--exploded-glb",
            exp_glb.to_str().unwrap(),
            "--exploded-svg",
            exp_svg.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(
        out_bom.status.success(),
        "bom failed: {}",
        String::from_utf8_lossy(&out_bom.stderr)
    );
    assert!(fs::read_to_string(&bom_csv)
        .unwrap()
        .contains("item_no,part_name"));
    assert!(fs::read(&exp_glb).unwrap().starts_with(b"glTF"));
    assert!(fs::read_to_string(&exp_svg)
        .unwrap()
        .contains("explosion-leaders"));

    // 21. Loop Subdivision & QEM Decimation CLI
    let sub_stl = dir.join("subdivided.stl");
    let dec_stl = dir.join("decimated.stl");
    let out_sub = Command::new(bin)
        .args([
            "subdivide",
            stl_path.to_str().unwrap(),
            "-o",
            sub_stl.to_str().unwrap(),
            "--iterations",
            "1",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_sub.status.success(),
        "subdivide failed: {}",
        String::from_utf8_lossy(&out_sub.stderr)
    );
    assert!(String::from_utf8_lossy(&out_sub.stdout).contains("\"watertight\": true"));

    let out_dec = Command::new(bin)
        .args([
            "decimate",
            sub_stl.to_str().unwrap(),
            "-o",
            dec_stl.to_str().unwrap(),
            "--ratio",
            "0.5",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_dec.status.success(),
        "decimate failed: {}",
        String::from_utf8_lossy(&out_dec.stderr)
    );
    assert!(String::from_utf8_lossy(&out_dec.stdout).contains("\"method\": \"qem\""));

    // 22. Mechanical Kinematics CLI (Grashof 4-bar + planetary)
    let kin_path = dir.join("fourbar.json");
    fs::write(
        &kin_path,
        r#"{"mode":"fourbar","ground":100.0,"crank":30.0,"coupler":80.0,"rocker":70.0,"steps":37,"omega_rad_s":10.0}"#,
    )
    .unwrap();
    let out_kin = Command::new(bin)
        .args(["kinematics", kin_path.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(
        out_kin.status.success(),
        "kinematics failed: {}",
        String::from_utf8_lossy(&out_kin.stderr)
    );
    let kin_stdout = String::from_utf8_lossy(&out_kin.stdout);
    assert!(kin_stdout.contains("\"grashof_class\": \"crank_rocker\""));

    // 23. ISO Standard Parts CLI (ISO 21771 gear pair + ISO 4017 bolt + DIN 625 bearing -> STEP AP242)
    let gear_step = dir.join("gear_z20.step");
    let out_gear = Command::new(bin)
        .args([
            "stdpart",
            "--kind",
            "spur-gear",
            "--module",
            "2.0",
            "--teeth",
            "20",
            "--face-width",
            "10.0",
            "--bore",
            "10.0",
            "-o",
            gear_step.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_gear.status.success(),
        "stdpart spur-gear failed: {}",
        String::from_utf8_lossy(&out_gear.stderr)
    );
    assert!(String::from_utf8_lossy(&out_gear.stdout).contains("\"watertight\": true"));
    assert!(fs::read_to_string(&gear_step)
        .unwrap()
        .contains("AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF"));

    let out_pair = Command::new(bin)
        .args([
            "stdpart",
            "--kind",
            "gear-pair",
            "--module",
            "2.0",
            "--teeth",
            "16",
            "--teeth2",
            "32",
            "--backlash",
            "0.05",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_pair.status.success(),
        "stdpart gear-pair failed: {}",
        String::from_utf8_lossy(&out_pair.stderr)
    );
    assert!(String::from_utf8_lossy(&out_pair.stdout).contains("\"collision_free\": true"));

    let bolt_stl = dir.join("m8_bolt.stl");
    let out_bolt = Command::new(bin)
        .args([
            "stdpart",
            "--kind",
            "hex-bolt",
            "--size",
            "M8",
            "--length",
            "25",
            "-o",
            bolt_stl.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_bolt.status.success(),
        "stdpart hex-bolt failed: {}",
        String::from_utf8_lossy(&out_bolt.stderr)
    );
    assert!(String::from_utf8_lossy(&out_bolt.stdout).contains("\"euler_characteristic\": 2"));

    let brg_stl = dir.join("brg_6204.stl");
    let out_brg = Command::new(bin)
        .args([
            "stdpart",
            "--kind",
            "bearing",
            "--bearing",
            "6204",
            "-o",
            brg_stl.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_brg.status.success(),
        "stdpart bearing failed: {}",
        String::from_utf8_lossy(&out_brg.stderr)
    );
    assert!(String::from_utf8_lossy(&out_brg.stdout).contains("\"internal_collision_free\": true"));

    // 24. GD&T Tolerance Stack-Up, ISO 286 Fit, and STEP AP242 PMI Export & Extraction CLI
    let out_fit = Command::new(bin)
        .args(["tolerance", "--fit", "H7/g6", "--nominal", "20", "--json"])
        .output()
        .unwrap();
    assert!(
        out_fit.status.success(),
        "tolerance --fit failed: {}",
        String::from_utf8_lossy(&out_fit.stderr)
    );
    let fit_stdout = String::from_utf8_lossy(&out_fit.stdout);
    assert!(fit_stdout.contains("\"fit_kind\": \"clearance\""));
    assert!(fit_stdout.contains("\"min_clearance_um\": 7.0"));

    let pmi_step = dir.join("bolt_pmi.step");
    let out_pmi_exp = Command::new(bin)
        .args([
            "tolerance",
            "--fit",
            "H7/p6",
            "--nominal",
            "20",
            "--mesh",
            bolt_stl.to_str().unwrap(),
            "-o",
            pmi_step.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_pmi_exp.status.success(),
        "tolerance PMI export failed: {}",
        String::from_utf8_lossy(&out_pmi_exp.stderr)
    );
    let out_pmi_ext = Command::new(bin)
        .args([
            "tolerance",
            "--extract-pmi",
            pmi_step.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_pmi_ext.status.success(),
        "tolerance --extract-pmi failed: {}",
        String::from_utf8_lossy(&out_pmi_ext.stderr)
    );
    assert!(String::from_utf8_lossy(&out_pmi_ext.stdout).contains("\"iso_fit\": \"H7/p6\""));

    let _ = fs::remove_dir_all(&dir);
}

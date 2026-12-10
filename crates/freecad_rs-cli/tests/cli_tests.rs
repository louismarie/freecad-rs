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

    // 25. Pass 8 CLI: FEA, Thermal, Arch BIM, and ISO IGES Import
    let fea_spec = dir.join("tri_truss.json");
    fs::write(
        &fea_spec,
        r#"{
          "name": "cli_truss",
          "analysis_type": "truss_2d",
          "nodes": [
            {"id":"A","position":[0.0,0.0,0.0]},
            {"id":"B","position":[2000.0,0.0,0.0]},
            {"id":"C","position":[1000.0,1000.0,0.0]}
          ],
          "elements": [
            {"id":"E1","start_node":"A","end_node":"B","youngs_modulus":200000.0,"area":400.0,"moment_of_inertia_z":20000.0,"yield_strength":250.0},
            {"id":"E2","start_node":"A","end_node":"C","youngs_modulus":200000.0,"area":400.0,"moment_of_inertia_z":20000.0,"yield_strength":250.0},
            {"id":"E3","start_node":"B","end_node":"C","youngs_modulus":200000.0,"area":400.0,"moment_of_inertia_z":20000.0,"yield_strength":250.0}
          ],
          "supports": [
            {"node_id":"A","fix_ux":true,"fix_uy":true},
            {"node_id":"B","fix_uy":true}
          ],
          "loads": [
            {"node_id":"C","fy":-20000.0}
          ]
        }"#,
    )
    .unwrap();
    let out_fea = Command::new(bin)
        .args(["fea", fea_spec.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(
        out_fea.status.success(),
        "fea CLI failed: {}",
        String::from_utf8_lossy(&out_fea.stderr)
    );
    assert!(String::from_utf8_lossy(&out_fea.stdout).contains("\"satisfied\": true"));

    let th_spec = dir.join("wall_thermal.json");
    fs::write(
        &th_spec,
        r#"{
          "mode": "composite_wall",
          "spec": {
            "name": "cli_wall",
            "area_m2": 5.0,
            "t_hot_c": 20.0,
            "t_cold_c": 0.0,
            "h_hot_w_m2k": 10.0,
            "h_cold_w_m2k": 25.0,
            "layers": [
              {"name":"brick","thickness_m":0.2,"conductivity_w_mk":0.8}
            ]
          }
        }"#,
    )
    .unwrap();
    let out_th = Command::new(bin)
        .args(["thermal", th_spec.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(
        out_th.status.success(),
        "thermal CLI failed: {}",
        String::from_utf8_lossy(&out_th.stderr)
    );
    assert!(String::from_utf8_lossy(&out_th.stdout).contains("\"heat_rate_w\""));

    let arch_spec = dir.join("room.json");
    let arch_glb = dir.join("room.glb");
    let arch_svg = dir.join("room.svg");
    let arch_dxf = dir.join("room.dxf");
    fs::write(
        &arch_spec,
        r#"{
          "name": "cli_room",
          "walls": [
            {"id":"W1","start":[0.0,0.0],"end":[4000.0,0.0],"thickness_mm":200.0,"height_mm":2800.0},
            {"id":"W2","start":[4000.0,0.0],"end":[4000.0,3000.0],"thickness_mm":200.0,"height_mm":2800.0},
            {"id":"W3","start":[4000.0,3000.0],"end":[0.0,3000.0],"thickness_mm":200.0,"height_mm":2800.0},
            {"id":"W4","start":[0.0,3000.0],"end":[0.0,0.0],"thickness_mm":200.0,"height_mm":2800.0}
          ],
          "openings": [
            {"id":"D1","wall_id":"W1","kind":"door","offset_mm":1500.0,"width_mm":900.0,"height_mm":2100.0,"sill_height_mm":0.0}
          ],
          "slabs": [
            {"id":"S1","footprint":[[-100.0,-100.0],[4100.0,-100.0],[4100.0,3100.0],[-100.0,3100.0]],"thickness_mm":200.0,"base_z_mm":-200.0}
          ]
        }"#,
    )
    .unwrap();
    let out_arch = Command::new(bin)
        .args([
            "arch",
            arch_spec.to_str().unwrap(),
            "-o",
            arch_glb.to_str().unwrap(),
            "--svg",
            arch_svg.to_str().unwrap(),
            "--dxf",
            arch_dxf.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_arch.status.success(),
        "arch CLI failed: {}",
        String::from_utf8_lossy(&out_arch.stderr)
    );
    assert!(String::from_utf8_lossy(&out_arch.stdout).contains("\"watertight\": true"));
    assert!(arch_glb.exists() && arch_svg.exists() && arch_dxf.exists());

    // IGES import CLI with extrusion to STL
    let igs_path = dir.join("rect.igs");
    let igs_stl = dir.join("rect_iges.stl");
    let igs_content = freecad_rs_core::export_iges(&freecad_rs_core::IgesExportSpec {
        product_id: "CLI_RECT".into(),
        author: "freecad-rs".into(),
        entities: vec![
            freecad_rs_core::IgesExportEntity::Line {
                label: "L1".into(),
                start: freecad_rs_core::Vec3(0.0, 0.0, 0.0),
                end: freecad_rs_core::Vec3(50.0, 0.0, 0.0),
                transform_index: None,
            },
            freecad_rs_core::IgesExportEntity::Line {
                label: "L2".into(),
                start: freecad_rs_core::Vec3(50.0, 0.0, 0.0),
                end: freecad_rs_core::Vec3(50.0, 30.0, 0.0),
                transform_index: None,
            },
            freecad_rs_core::IgesExportEntity::Line {
                label: "L3".into(),
                start: freecad_rs_core::Vec3(50.0, 30.0, 0.0),
                end: freecad_rs_core::Vec3(0.0, 30.0, 0.0),
                transform_index: None,
            },
            freecad_rs_core::IgesExportEntity::Line {
                label: "L4".into(),
                start: freecad_rs_core::Vec3(0.0, 30.0, 0.0),
                end: freecad_rs_core::Vec3(0.0, 0.0, 0.0),
                transform_index: None,
            },
        ],
    })
    .unwrap();
    fs::write(&igs_path, igs_content).unwrap();
    let out_igs = Command::new(bin)
        .args([
            "import-iges",
            igs_path.to_str().unwrap(),
            "--pad",
            "10",
            "-o",
            igs_stl.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_igs.status.success(),
        "import-iges CLI failed: {}",
        String::from_utf8_lossy(&out_igs.stderr)
    );
    assert!(String::from_utf8_lossy(&out_igs.stdout).contains("\"watertight\": true"));
    assert!(igs_stl.exists());

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn cli_modal_piping_nest_end_to_end() {
    let bin = env!("CARGO_BIN_EXE_freecad-rs");
    let dir = std::env::temp_dir().join(format!("freecad_rs_cli_pass9_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();

    // 1. Modal CLI (cantilever beam)
    let modal_spec = dir.join("modal_cantilever.json");
    let modal_out = dir.join("modal_report.json");
    fs::write(
        &modal_spec,
        r#"{
          "mode": "beam",
          "spec": {
            "name": "cli_cantilever",
            "boundary": "cantilever",
            "length_m": 1.0,
            "youngs_modulus_pa": 210e9,
            "moment_of_inertia_m4": 2.6666666667e-8,
            "density_kg_m3": 7850.0,
            "area_m2": 8.0e-4,
            "num_elements": 12,
            "max_modes": 3
          }
        }"#,
    )
    .unwrap();
    let out_m = Command::new(bin)
        .args([
            "modal",
            modal_spec.to_str().unwrap(),
            "-o",
            modal_out.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_m.status.success(),
        "modal CLI failed: {}",
        String::from_utf8_lossy(&out_m.stderr)
    );
    let m_stdout = String::from_utf8_lossy(&out_m.stdout);
    assert!(m_stdout.contains("\"frequency_hz\""));
    assert!(modal_out.exists());

    // 2. Piping CLI (3D run + GLB mesh export)
    let pipe_spec = dir.join("pipe_run.json");
    let pipe_glb = dir.join("pipe.glb");
    fs::write(
        &pipe_spec,
        r#"{
          "name": "cli_water_pipe",
          "fluid": {
            "name": "Water_20C",
            "density_kg_m3": 998.2,
            "dynamic_viscosity_pa_s": 0.001002
          },
          "flow_rate_m3_s": 0.012,
          "inner_diameter_m": 0.08,
          "wall_thickness_m": 0.005,
          "roughness_m": 0.000045,
          "waypoints": [[0.0, 0.0, 0.0], [4.0, 0.0, 0.0], [4.0, 3.0, 2.0]]
        }"#,
    )
    .unwrap();
    let out_p = Command::new(bin)
        .args([
            "piping",
            pipe_spec.to_str().unwrap(),
            "--mesh",
            pipe_glb.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_p.status.success(),
        "piping CLI failed: {}",
        String::from_utf8_lossy(&out_p.stderr)
    );
    let p_stdout = String::from_utf8_lossy(&out_p.stdout);
    assert!(p_stdout.contains("\"mesh_watertight\": true"));
    assert!(pipe_glb.exists());

    // 3. Nest CLI (SVG + DXF R12 export)
    let nest_spec = dir.join("nest_job.json");
    let nest_svg = dir.join("nested.svg");
    let nest_dxf = dir.join("nested.dxf");
    fs::write(
        &nest_spec,
        r#"{
          "name": "cli_laser_nest",
          "sheet": {"width_mm": 1000.0, "height_mm": 2000.0, "margin_mm": 10.0},
          "kerf_mm": 2.0,
          "parts": [
            {
              "id": "BRACKET_A",
              "polygon": [[0.0,0.0],[250.0,0.0],[250.0,150.0],[0.0,150.0]],
              "quantity": 6
            },
            {
              "id": "PLATE_B",
              "polygon": [[0.0,0.0],[300.0,0.0],[300.0,200.0],[0.0,200.0]],
              "quantity": 4
            }
          ]
        }"#,
    )
    .unwrap();
    let out_n = Command::new(bin)
        .args([
            "nest",
            nest_spec.to_str().unwrap(),
            "--svg",
            nest_svg.to_str().unwrap(),
            "--dxf",
            nest_dxf.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_n.status.success(),
        "nest CLI failed: {}",
        String::from_utf8_lossy(&out_n.stderr)
    );
    let n_stdout = String::from_utf8_lossy(&out_n.stdout);
    assert!(n_stdout.contains("\"zero_overlaps\": true"));
    assert!(n_stdout.contains("\"all_within_bounds\": true"));
    assert!(nest_svg.exists() && nest_dxf.exists());
    let dxf_text = fs::read_to_string(&nest_dxf).unwrap();
    assert!(freecad_rs_core::validate_dxf_r12(&dxf_text).unwrap().valid);

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn cli_frame_fea_enclosure_geartrain_end_to_end() {
    let bin = env!("CARGO_BIN_EXE_freecad-rs");
    let dir = std::env::temp_dir().join(format!("freecad_rs_cli_pass10_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();

    // 1. 3D 6-DOF Frame FEA CLI (cantilever under tip load + UDL)
    let frame_spec = dir.join("frame3d.json");
    fs::write(
        &frame_spec,
        r#"{
          "name": "cli_cantilever_3d",
          "nodes": [
            {"id": "n0", "position": [0.0, 0.0, 0.0]},
            {"id": "n1", "position": [2.0, 0.0, 0.0]}
          ],
          "elements": [
            {
              "id": "b1",
              "start_node": "n0",
              "end_node": "n1",
              "youngs_modulus": 200000000000.0,
              "section": {
                "area": 0.004,
                "inertia_z": 0.0000033333333333333333,
                "inertia_y": 0.0000008333333333333333,
                "torsional_constant_j": 0.0000018,
                "section_modulus_z": 0.00006666666666666667,
                "section_modulus_y": 0.00003333333333333333,
                "torsional_modulus": 0.000045
              },
              "yield_strength": 250000000.0
            }
          ],
          "supports": [
            {"node_id": "n0", "fixed_dofs": [true, true, true, true, true, true]}
          ],
          "nodal_loads": [
            {"node_id": "n1", "force": [0.0, -1000.0, 0.0], "moment": [200.0, 0.0, 0.0]}
          ],
          "distributed_loads": [
            {"element_id": "b1", "load_per_length": [0.0, -500.0, 0.0]}
          ]
        }"#,
    )
    .unwrap();
    let out_f = Command::new(bin)
        .args(["frame-fea", frame_spec.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert!(
        out_f.status.success(),
        "frame-fea CLI failed: {}",
        String::from_utf8_lossy(&out_f.stderr)
    );
    let f_stdout = String::from_utf8_lossy(&out_f.stdout);
    assert!(f_stdout.contains("\"balanced\": true"));

    // 2. Sheet-Metal Enclosure CLI (3D STL + unfolded DXF R12 + nested DXF/SVG)
    let enc_spec = dir.join("enclosure.json");
    let enc_stl = dir.join("enclosure.stl");
    let enc_body_dxf = dir.join("body_flat.dxf");
    let enc_nest_dxf = dir.join("nested.dxf");
    let enc_nest_svg = dir.join("nested.svg");
    fs::write(
        &enc_spec,
        r#"{
          "name": "cli_ctrl_box",
          "outer_width_mm": 160.0,
          "outer_length_mm": 120.0,
          "outer_height_mm": 55.0,
          "thickness_mm": 1.5,
          "bend_radius_mm": 1.5,
          "k_factor": 0.4,
          "bend_relief_width_mm": 3.0,
          "bend_relief_depth_mm": 3.0,
          "mounting_flange_width_mm": 18.0,
          "mounting_hole_diameter_mm": 4.5,
          "mounting_holes_per_flange": 2,
          "vent_slot_count": 4,
          "vent_slot_width_mm": 4.0,
          "vent_slot_height_mm": 20.0,
          "lid_lip_height_mm": 14.0
        }"#,
    )
    .unwrap();
    let out_e = Command::new(bin)
        .args([
            "enclosure",
            enc_spec.to_str().unwrap(),
            "--mesh",
            enc_stl.to_str().unwrap(),
            "--body-dxf",
            enc_body_dxf.to_str().unwrap(),
            "--nested-dxf",
            enc_nest_dxf.to_str().unwrap(),
            "--nested-svg",
            enc_nest_svg.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_e.status.success(),
        "enclosure CLI failed: {}",
        String::from_utf8_lossy(&out_e.stderr)
    );
    let e_stdout = String::from_utf8_lossy(&out_e.stdout);
    assert!(e_stdout.contains("\"body_watertight\": true"));
    assert!(e_stdout.contains("\"lid_watertight\": true"));
    assert!(e_stdout.contains("\"nest_zero_overlaps\": true"));
    assert!(
        enc_stl.exists() && enc_body_dxf.exists() && enc_nest_dxf.exists() && enc_nest_svg.exists()
    );

    // 3. Multi-Stage Compound Gear-Train CLI (watertight 3D STL export + Lewis stress)
    let gt_spec = dir.join("geartrain.json");
    let gt_stl = dir.join("geartrain.stl");
    fs::write(
        &gt_spec,
        r#"{
          "name": "cli_reducer",
          "stages": [
            {
              "name": "s1",
              "kind": {"type": "spur"},
              "module_mm": 2.0,
              "driver_teeth": 16,
              "driven_teeth": 32,
              "face_width_mm": 14.0,
              "bore_diameter_mm": 8.0
            },
            {
              "name": "s2",
              "kind": {"type": "bevel", "shaft_angle_deg": 90.0},
              "module_mm": 2.5,
              "driver_teeth": 16,
              "driven_teeth": 32,
              "face_width_mm": 14.0,
              "bore_diameter_mm": 8.0
            }
          ],
          "input_rpm": 1200.0,
          "input_torque_nm": 12.0
        }"#,
    )
    .unwrap();
    let out_g = Command::new(bin)
        .args([
            "geartrain",
            gt_spec.to_str().unwrap(),
            "--mesh",
            gt_stl.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_g.status.success(),
        "geartrain CLI failed: {}",
        String::from_utf8_lossy(&out_g.stderr)
    );
    let g_stdout = String::from_utf8_lossy(&out_g.stdout);
    assert!(g_stdout.contains("\"all_contact_ratios_ok\": true"));
    assert!(g_stdout.contains("\"assembly_watertight\": true"));
    assert!(gt_stl.exists());

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn cli_plane_fea_spring_flange_end_to_end() {
    let bin = env!("CARGO_BIN_EXE_freecad-rs");
    let dir = std::env::temp_dir().join(format!("freecad_rs_cli_pass11_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();

    // 1. 2D CST Continuum FEA CLI (plate with central circular hole -> SVG contour + JSON report)
    let pfea_spec = dir.join("plate_hole.json");
    let pfea_svg = dir.join("plate_hole_vm.svg");
    fs::write(
        &pfea_spec,
        r#"{
          "preset": "plate_with_hole",
          "name": "cli_hole_plate",
          "mode": "plane_stress",
          "width": 120.0,
          "height": 80.0,
          "hole_radius": 10.0,
          "n_radial": 8,
          "n_per_side": 6,
          "thickness": 5.0,
          "youngs_modulus": 200000.0,
          "poissons_ratio": 0.30,
          "yield_strength": 350.0,
          "traction_x": 100.0
        }"#,
    )
    .unwrap();
    let out_p = Command::new(bin)
        .args([
            "plane-fea",
            pfea_spec.to_str().unwrap(),
            "--svg",
            pfea_svg.to_str().unwrap(),
            "--deformation-scale",
            "120.0",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_p.status.success(),
        "plane-fea CLI failed: {}",
        String::from_utf8_lossy(&out_p.stderr)
    );
    let p_stdout = String::from_utf8_lossy(&out_p.stdout);
    assert!(p_stdout.contains("\"balanced\": true"));
    assert!(pfea_svg.exists());
    let svg_text = fs::read_to_string(&pfea_svg).unwrap();
    assert!(svg_text.contains("id=\"contour-mesh\"") && svg_text.contains("id=\"colorbar\""));

    // 2. Helical Compression & Torsion Spring CLI -> watertight 3D STL & GLB
    let sp_comp_spec = dir.join("spring_comp.json");
    let sp_comp_stl = dir.join("spring_comp.stl");
    fs::write(
        &sp_comp_spec,
        r#"{
          "name": "cli_comp_spring",
          "wire_diameter_mm": 3.0,
          "mean_diameter_mm": 24.0,
          "active_coils": 6.0,
          "free_length_mm": 58.0,
          "min_load_n": 20.0,
          "max_load_n": 140.0
        }"#,
    )
    .unwrap();
    let out_sc = Command::new(bin)
        .args([
            "spring",
            sp_comp_spec.to_str().unwrap(),
            "--mesh",
            sp_comp_stl.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_sc.status.success(),
        "spring compression CLI failed: {}",
        String::from_utf8_lossy(&out_sc.stderr)
    );
    let sc_stdout = String::from_utf8_lossy(&out_sc.stdout);
    assert!(sc_stdout.contains("\"mesh_watertight\": true"));
    assert!(sc_stdout.contains("\"design_safe\": true"));
    assert!(sp_comp_stl.exists());

    let sp_tors_spec = dir.join("spring_tors.json");
    let sp_tors_glb = dir.join("spring_tors.glb");
    fs::write(
        &sp_tors_spec,
        r#"{
          "name": "cli_tors_spring",
          "wire_diameter_mm": 2.5,
          "mean_diameter_mm": 20.0,
          "body_coils": 4.5,
          "leg1_length_mm": 20.0,
          "leg2_length_mm": 20.0,
          "min_torque_n_mm": 100.0,
          "max_torque_n_mm": 650.0
        }"#,
    )
    .unwrap();
    let out_st = Command::new(bin)
        .args([
            "spring",
            sp_tors_spec.to_str().unwrap(),
            "--mesh",
            sp_tors_glb.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_st.status.success(),
        "spring torsion CLI failed: {}",
        String::from_utf8_lossy(&out_st.stderr)
    );
    let st_stdout = String::from_utf8_lossy(&out_st.stdout);
    assert!(st_stdout.contains("\"mesh_watertight\": true"));
    assert!(st_stdout.contains("\"design_safe\": true"));
    assert!(sp_tors_glb.exists());

    // 3. Bolted Flange Joint CLI -> watertight 3D STEP AP242 assembly
    let fl_spec = dir.join("flange.json");
    let fl_stl = dir.join("flange.stl");
    fs::write(
        &fl_spec,
        r#"{
          "name": "cli_bolted_flange",
          "bore_diameter_mm": 60.0,
          "outer_diameter_mm": 165.0,
          "flange_thickness_mm": 16.0,
          "hub_outer_diameter_mm": 82.0,
          "hub_height_mm": 14.0,
          "bolt_circle_diameter_mm": 132.0,
          "bolt_count": 6,
          "bolt_size": "M12",
          "gasket": {
            "inner_diameter_mm": 66.0,
            "outer_diameter_mm": 106.0,
            "thickness_mm": 3.0
          },
          "internal_pressure_mpa": 2.0,
          "sector_subdivisions": 4
        }"#,
    )
    .unwrap();
    let out_fl = Command::new(bin)
        .args([
            "flange",
            fl_spec.to_str().unwrap(),
            "--mesh",
            fl_stl.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_fl.status.success(),
        "flange CLI failed: {}",
        String::from_utf8_lossy(&out_fl.stderr)
    );
    let fl_stdout = String::from_utf8_lossy(&out_fl.stdout);
    assert!(fl_stdout.contains("\"all_components_watertight\": true"));
    assert!(fl_stdout.contains("\"joint_safe\": true"));
    assert!(fl_stdout.contains("\"lower_flange_euler\": -12"));
    assert!(fl_stl.exists());

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn cli_pass12_disk_cam_tolerance_mc_and_mesh_repair_end_to_end() {
    let bin = env!("CARGO_BIN_EXE_freecad-rs");
    let dir = std::env::temp_dir().join(format!("freecad_rs_cli_pass12_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();

    // 1. Parametric Disk Cam CLI -> watertight 3D STL + STEP AP242 + DXF R12 + SVG
    let cam_spec = dir.join("cycloidal_cam.json");
    let cam_stl = dir.join("cycloidal_cam.stl");
    let cam_step = dir.join("cycloidal_cam.step");
    let cam_dxf = dir.join("cycloidal_cam.dxf");
    let cam_svg = dir.join("cycloidal_cam.svg");
    fs::write(
        &cam_spec,
        r#"{
          "name": "cli_cycloidal_cam",
          "base_circle_radius_mm": 50.0,
          "thickness_mm": 12.0,
          "bore_diameter_mm": 18.0,
          "rpm": 120.0,
          "follower": { "type": "roller", "roller_radius_mm": 8.0, "offset_mm": 0.0 },
          "segments": [
            { "law": "cycloidal", "span_deg": 120.0, "start_lift_mm": 0.0, "end_lift_mm": 16.0 },
            { "law": "dwell", "span_deg": 60.0, "start_lift_mm": 16.0, "end_lift_mm": 16.0 },
            { "law": "polynomial345", "span_deg": 120.0, "start_lift_mm": 16.0, "end_lift_mm": 0.0 },
            { "law": "dwell", "span_deg": 60.0, "start_lift_mm": 0.0, "end_lift_mm": 0.0 }
          ],
          "samples": 180
        }"#,
    )
    .unwrap();
    let out_cam = Command::new(bin)
        .args([
            "cam",
            cam_spec.to_str().unwrap(),
            "--mesh",
            cam_stl.to_str().unwrap(),
            "--dxf",
            cam_dxf.to_str().unwrap(),
            "--svg",
            cam_svg.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_cam.status.success(),
        "disk cam CLI failed: {}",
        String::from_utf8_lossy(&out_cam.stderr)
    );
    let cam_stdout = String::from_utf8_lossy(&out_cam.stdout);
    assert!(cam_stdout.contains("\"acceleration_continuous\": true"));
    assert!(cam_stdout.contains("\"finite_jerk\": true"));
    assert!(cam_stdout.contains("\"pressure_angle_ok\": true"));
    assert!(cam_stdout.contains("\"undercut_safe\": true"));
    assert!(cam_stdout.contains("\"mesh_watertight\": true"));
    assert!(cam_stl.exists() && cam_dxf.exists() && cam_svg.exists());
    assert!(
        freecad_rs_core::validate_dxf_r12(&fs::read_to_string(&cam_dxf).unwrap())
            .unwrap()
            .valid
    );

    // Also export 3D cam directly to STEP AP242 via -o
    let out_cam_step = Command::new(bin)
        .args([
            "cam",
            cam_spec.to_str().unwrap(),
            "-o",
            cam_step.to_str().unwrap(),
        ])
        .output()
        .unwrap();
    assert!(
        out_cam_step.status.success(),
        "disk cam STEP export failed: {}",
        String::from_utf8_lossy(&out_cam_step.stderr)
    );
    assert!(
        freecad_rs_core::parse_and_validate_step(&fs::read_to_string(&cam_step).unwrap())
            .unwrap()
            .valid
    );

    // 2. Tolerance Stack-Up 100k Xoshiro256** & PCG64 + Modified RSS + DPMO + Sensitivity Ranking CLI
    let tol_spec = dir.join("stack_100k.json");
    let tol_out = dir.join("stack_report.json");
    fs::write(
        &tol_spec,
        r#"{
          "name": "cli_gearbox_gap",
          "contributors": [
            { "name": "housing", "nominal": 80.0, "upper_dev": 0.10, "lower_dev": -0.10, "sensitivity": 1.0, "distribution": { "normal": { "sigma_level": 3.0 } } },
            { "name": "spacer", "nominal": 45.0, "upper_dev": 0.06, "lower_dev": -0.06, "sensitivity": -1.0, "distribution": "triangular" },
            { "name": "bearing", "nominal": 34.0, "upper_dev": 0.04, "lower_dev": -0.04, "sensitivity": -1.0, "distribution": "uniform" }
          ],
          "spec_min": 0.78,
          "spec_max": 1.22,
          "monte_carlo_samples": 100000,
          "seed": 4242,
          "modified_rss_factor": 1.5,
          "prng": "xoshiro256_star_star"
        }"#,
    )
    .unwrap();
    let out_tol = Command::new(bin)
        .args([
            "tolerance",
            "--chain",
            tol_spec.to_str().unwrap(),
            "--prng",
            "pcg64",
            "-o",
            tol_out.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_tol.status.success(),
        "tolerance 100k CLI failed: {}",
        String::from_utf8_lossy(&out_tol.stderr)
    );
    let tol_stdout = String::from_utf8_lossy(&out_tol.stdout);
    assert!(tol_stdout.contains("\"mc_samples\": 100000"));
    assert!(tol_stdout.contains("\"prng\": \"pcg64\""));
    assert!(tol_stdout.contains("\"analytical_dpmo\""));
    assert!(tol_stdout.contains("\"sensitivity_ranking\""));
    assert!(tol_out.exists());

    // 3. Watertight Mesh Repair CLI on corrupted STL with open hole, flipped faces & degenerates
    let corrupt_obj = dir.join("corrupted_hole.obj");
    let healed_stl = dir.join("healed_solid.stl");
    let mut b = freecad_rs_core::make_box(30.0, 20.0, 10.0, false);
    b.triangles.pop();
    b.triangles.pop(); // 4-edge open hole
    b.triangles[0].swap(1, 2); // flipped winding
    b.triangles[1].swap(1, 2);
    let obj_txt = freecad_rs_core::write_obj(&b, "corrupt").unwrap();
    fs::write(&corrupt_obj, obj_txt).unwrap();

    let out_rep = Command::new(bin)
        .args([
            "repair",
            corrupt_obj.to_str().unwrap(),
            "-o",
            healed_stl.to_str().unwrap(),
            "--tol",
            "1e-5",
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_rep.status.success(),
        "repair CLI failed: {}",
        String::from_utf8_lossy(&out_rep.stderr)
    );
    let rep_stdout = String::from_utf8_lossy(&out_rep.stdout);
    assert!(rep_stdout.contains("\"watertight_proven\": true"));
    assert!(rep_stdout.contains("\"holes_filled\": 1"));
    assert!(rep_stdout.contains("\"after_open_edges\": 0"));
    assert!(healed_stl.exists());
    let healed_mesh = freecad_rs_core::read_stl_auto(&fs::read(&healed_stl).unwrap()).unwrap();
    let hm = freecad_rs_core::analyze_mesh(&healed_mesh);
    assert!(hm.watertight && hm.signed_volume > 0.0 && (hm.signed_volume - 6000.0).abs() < 1e-2);
    assert_eq!(hm.euler_characteristic, 2);

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn cli_laminate_surface_cam_and_drives_end_to_end() {
    let bin = env!("CARGO_BIN_EXE_freecad-rs");
    let dir = std::env::temp_dir().join(format!("freecad_rs_cli_pass13_{}", std::process::id()));
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();

    // 1. Composite CLT `laminate --layup "[0/45/-45/90]s"` + 3D plate STEP export
    let lam_out = dir.join("laminate_report.json");
    let lam_step = dir.join("laminate_plate.step");
    let out_lam = Command::new(bin)
        .args([
            "laminate",
            "--layup",
            "[0/45/-45/90]s",
            "--preset",
            "t300",
            "--ply-thickness",
            "0.125",
            "--nx",
            "150.0",
            "--mesh",
            lam_step.to_str().unwrap(),
            "-o",
            lam_out.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_lam.status.success(),
        "laminate CLI failed: {}",
        String::from_utf8_lossy(&out_lam.stderr)
    );
    let lam_stdout = String::from_utf8_lossy(&out_lam.stdout);
    assert!(lam_stdout.contains("\"is_symmetric_matrix\": true"));
    assert!(lam_stdout.contains("\"is_quasi_isotropic_in_plane\": true"));
    assert!(lam_stdout.contains("\"fpf_tsai_wu_rf\""));
    assert!(lam_out.exists() && lam_step.exists());
    assert!(
        freecad_rs_core::parse_and_validate_step(&fs::read_to_string(&lam_step).unwrap())
            .unwrap()
            .valid
    );

    // 2. 3-Axis Ball-End Surface Finishing CAM (`surface-cam`) -> GRBL G-code + SVG + surface STL
    let scam_spec = dir.join("dome_cam.json");
    let scam_nc = dir.join("dome_finish.nc");
    let scam_svg = dir.join("dome_finish.svg");
    let scam_stl = dir.join("dome_surface.stl");
    fs::write(
        &scam_spec,
        r#"{
          "name": "cli_dome_finish",
          "target": {
            "type": "spherical_dome",
            "sphere_radius_mm": 25.0,
            "dome_height_mm": 10.0,
            "base_z_mm": 0.0,
            "margin_mm": 2.0
          },
          "tool": {
            "ball_radius_mm": 4.0,
            "feed_rate_mm_min": 1200.0,
            "plunge_rate_mm_min": 300.0,
            "spindle_rpm": 12000.0
          },
          "strategy": {
            "type": "raster_parallel",
            "stepover_mm": 2.5,
            "zigzag": true,
            "sample_step_mm": 2.0
          },
          "dialect": "grbl"
        }"#,
    )
    .unwrap();
    let out_scam = Command::new(bin)
        .args([
            "surface-cam",
            scam_spec.to_str().unwrap(),
            "-o",
            scam_nc.to_str().unwrap(),
            "--svg",
            scam_svg.to_str().unwrap(),
            "--surface-mesh",
            scam_stl.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_scam.status.success(),
        "surface-cam CLI failed: {}",
        String::from_utf8_lossy(&out_scam.stderr)
    );
    let scam_stdout = String::from_utf8_lossy(&out_scam.stdout);
    assert!(scam_stdout.contains("\"gouge_free\": true"));
    assert!(scam_stdout.contains("\"gouge_count\": 0"));
    assert!(scam_nc.exists() && scam_svg.exists() && scam_stl.exists());
    let gcode = fs::read_to_string(&scam_nc).unwrap();
    assert!(gcode.contains("G0 ") && gcode.contains("G1 ") && gcode.contains("M30"));

    // 3. Planetary Gearbox & Belt Drive (`drive`) -> watertight STL & STEP AP242 assemblies
    let planet_spec = dir.join("planetary.json");
    let planet_step = dir.join("planetary.step");
    fs::write(
        &planet_spec,
        r#"{
          "name": "cli_planetary_4to1",
          "module_mm": 2.0,
          "sun_teeth": 18,
          "planet_teeth": 18,
          "ring_teeth": 54,
          "planet_count": 3,
          "face_width_mm": 12.0,
          "mode": "ring_fixed_sun_input",
          "input_rpm": 1200.0,
          "input_torque_nm": 15.0
        }"#,
    )
    .unwrap();
    let out_pl = Command::new(bin)
        .args([
            "drive",
            planet_spec.to_str().unwrap(),
            "--mesh",
            planet_step.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_pl.status.success(),
        "planetary drive CLI failed: {}",
        String::from_utf8_lossy(&out_pl.stderr)
    );
    let pl_stdout = String::from_utf8_lossy(&out_pl.stdout);
    assert!(pl_stdout.contains("\"all_valid\": true"));
    assert!(pl_stdout.contains("\"assembly_watertight\": true"));
    assert!(pl_stdout.contains("\"collision_free\": true"));
    assert!(planet_step.exists());
    assert!(
        freecad_rs_core::parse_and_validate_step(&fs::read_to_string(&planet_step).unwrap())
            .unwrap()
            .valid
    );

    let belt_spec = dir.join("vbelt.json");
    let belt_stl = dir.join("vbelt.stl");
    fs::write(
        &belt_spec,
        r#"{
          "name": "cli_vbelt_drive",
          "belt": {
            "type": "v_belt",
            "groove_angle_deg": 38.0,
            "friction_coeff": 0.30,
            "belt_mass_per_m_kg": 0.115,
            "max_tension_n": 550.0,
            "belt_width_mm": 13.0,
            "belt_height_mm": 8.0
          },
          "driver_pitch_diameter_mm": 100.0,
          "driven_pitch_diameter_mm": 220.0,
          "geometry": { "mode": "center_distance", "center_distance_mm": 380.0 },
          "belt_count": 1,
          "driver_rpm": 1450.0,
          "transmitted_power_w": 1800.0,
          "driver_bore_diameter_mm": 24.0,
          "driven_bore_diameter_mm": 32.0
        }"#,
    )
    .unwrap();
    let out_belt = Command::new(bin)
        .args([
            "drive",
            belt_spec.to_str().unwrap(),
            "--mesh",
            belt_stl.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert!(
        out_belt.status.success(),
        "belt drive CLI failed: {}",
        String::from_utf8_lossy(&out_belt.stderr)
    );
    let belt_stdout = String::from_utf8_lossy(&out_belt.stdout);
    assert!(belt_stdout.contains("\"assembly_watertight\": true"));
    assert!(belt_stl.exists());
    let belt_mesh = freecad_rs_core::read_stl_auto(&fs::read(&belt_stl).unwrap()).unwrap();
    assert!(freecad_rs_core::analyze_mesh(&belt_mesh).watertight);

    let _ = fs::remove_dir_all(&dir);
}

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

    let _ = fs::remove_dir_all(&dir);
}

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

    let _ = fs::remove_dir_all(&dir);
}

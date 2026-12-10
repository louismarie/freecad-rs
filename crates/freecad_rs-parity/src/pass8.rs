use freecad_rs_core::{
    analyze_mesh, build_arch_building, export_arch_floorplan_dxf, export_arch_floorplan_svg,
    export_iges, export_step_ap242, iges_to_pad, laplace_2d_analytical_sinusoidal, parse_iges,
    read_glb, read_stl_auto, solve_composite_wall, solve_cylindrical_pipe, solve_fea_model,
    solve_fin_heatsink, solve_thermal_2d_grid, solve_thermal_3d_grid, validate_dxf_r12,
    validate_svg_drawing, write_glb, write_stl_binary, ArchBuildingSpec, ArchOpeningKind,
    ArchOpeningSpec, ArchRoofTrussSpec, ArchRoomLabel, ArchSlabSpec, ArchStairsSpec, ArchWallSpec,
    CadError, CompositeWallSpec, CylindricalPipeSpec, FeaAnalysisType, FeaElement, FeaModelSpec,
    FeaNodalLoad, FeaNode, FeaSupport, FinHeatSinkSpec, FinTipCondition, IgesEntity,
    IgesExportEntity, IgesExportSpec, IgesTransformMatrix, MemberForceState, PipeLayerSpec,
    ThermalBoundary2D, ThermalBoundary3D, ThermalGrid2DSpec, ThermalGrid3DSpec, Vec2, Vec3,
    WallLayerSpec,
};
use std::f64::consts::PI;

fn truss_el(id: &str, a: &str, b: &str, e: f64, area: f64, iz: f64, sy: f64) -> FeaElement {
    FeaElement {
        id: id.into(),
        start_node: a.into(),
        end_node: b.into(),
        youngs_modulus: e,
        area,
        shear_modulus: None,
        moment_of_inertia_z: Some(iz),
        moment_of_inertia_y: None,
        torsional_constant_j: None,
        section_modulus_z: None,
        section_modulus_y: None,
        yield_strength: Some(sy),
        buckling_k_factor: 1.0,
    }
}

fn rel_close(actual: f64, expected: f64, rel_tol: f64) -> bool {
    let denom = expected.abs().max(1.0);
    (actual - expected).abs() <= rel_tol * denom
}

/// 124: Classic 2D 3-bar statically determinate truss
pub fn eval_fea_truss_exact() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let e = 200_000.0;
    let a = 500.0;
    let iz = 25_000.0;
    let spec = FeaModelSpec {
        name: "three_bar_2d".into(),
        analysis_type: FeaAnalysisType::Truss2D,
        nodes: vec![
            FeaNode {
                id: "A".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FeaNode {
                id: "B".into(),
                position: Vec3(4000.0, 0.0, 0.0),
            },
            FeaNode {
                id: "C".into(),
                position: Vec3(2000.0, 2000.0, 0.0),
            },
        ],
        elements: vec![
            truss_el("AB", "A", "B", e, a, iz, 250.0),
            truss_el("AC", "A", "C", e, a, iz, 250.0),
            truss_el("BC", "B", "C", e, a, iz, 250.0),
        ],
        supports: vec![FeaSupport::pin_2d("A"), FeaSupport::roller_y_2d("B")],
        loads: vec![FeaNodalLoad {
            node_id: "C".into(),
            fx: 10_000.0,
            fy: -40_000.0,
            ..FeaNodalLoad::default()
        }],
    };
    let sol = solve_fea_model(&spec)?;
    let f_ab = sol
        .members
        .iter()
        .find(|m| m.element_id == "AB")
        .map(|m| m.axial_force)
        .unwrap_or(0.0);
    let f_ac = sol
        .members
        .iter()
        .find(|m| m.element_id == "AC")
        .map(|m| m.axial_force)
        .unwrap_or(0.0);
    let f_bc = sol
        .members
        .iter()
        .find(|m| m.element_id == "BC")
        .map(|m| m.axial_force)
        .unwrap_or(0.0);
    let ra = sol
        .nodes
        .iter()
        .find(|n| n.node_id == "A")
        .map(|n| n.reaction)
        .unwrap_or([0.0; 6]);
    let rb = sol
        .nodes
        .iter()
        .find(|n| n.node_id == "B")
        .map(|n| n.reaction)
        .unwrap_or([0.0; 6]);

    let exp_ab = 25_000.0;
    let exp_ac = -15_000.0 * 2.0_f64.sqrt();
    let exp_bc = -25_000.0 * 2.0_f64.sqrt();
    let ok = sol.equilibrium.satisfied
        && rel_close(f_ab, exp_ab, 1e-8)
        && rel_close(f_ac, exp_ac, 1e-8)
        && rel_close(f_bc, exp_bc, 1e-8)
        && rel_close(ra[0], -10_000.0, 1e-8)
        && rel_close(ra[1], 15_000.0, 1e-8)
        && rel_close(rb[1], 25_000.0, 1e-8);
    Ok((
        ok,
        format!(
            "N_AB={f_ab:.1} N_AC={f_ac:.1} N_BC={f_bc:.1} eq_res={:.2e}",
            sol.equilibrium.max_force_residual
        ),
    ))
}

/// 125: 4-bay Pratt bridge truss with Euler buckling & zero-force post
pub fn eval_fea_pratt_bridge() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let e = 205_000.0;
    let a = 2_000.0;
    let iz = 3.0e6;
    let sy = 355.0;
    let spec = FeaModelSpec {
        name: "pratt_bridge_4bay".into(),
        analysis_type: FeaAnalysisType::Truss2D,
        nodes: vec![
            FeaNode {
                id: "B0".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FeaNode {
                id: "B1".into(),
                position: Vec3(4000.0, 0.0, 0.0),
            },
            FeaNode {
                id: "B2".into(),
                position: Vec3(8000.0, 0.0, 0.0),
            },
            FeaNode {
                id: "B3".into(),
                position: Vec3(12000.0, 0.0, 0.0),
            },
            FeaNode {
                id: "B4".into(),
                position: Vec3(16000.0, 0.0, 0.0),
            },
            FeaNode {
                id: "T1".into(),
                position: Vec3(4000.0, 3000.0, 0.0),
            },
            FeaNode {
                id: "T2".into(),
                position: Vec3(8000.0, 3000.0, 0.0),
            },
            FeaNode {
                id: "T3".into(),
                position: Vec3(12000.0, 3000.0, 0.0),
            },
        ],
        elements: vec![
            // Bottom chords
            truss_el("BC01", "B0", "B1", e, a, iz, sy),
            truss_el("BC12", "B1", "B2", e, a, iz, sy),
            truss_el("BC23", "B2", "B3", e, a, iz, sy),
            truss_el("BC34", "B3", "B4", e, a, iz, sy),
            // Top chords
            truss_el("TC12", "T1", "T2", e, a, iz, sy),
            truss_el("TC23", "T2", "T3", e, a, iz, sy),
            // End posts
            truss_el("EP_L", "B0", "T1", e, a, iz, sy),
            truss_el("EP_R", "B4", "T3", e, a, iz, sy),
            // Verticals
            truss_el("V1", "B1", "T1", e, a, iz, sy),
            truss_el("V2", "B2", "T2", e, a, iz, sy),
            truss_el("V3", "B3", "T3", e, a, iz, sy),
            // Pratt tension diagonals sloping down to center
            truss_el("D_L", "T1", "B2", e, a, iz, sy),
            truss_el("D_R", "T3", "B2", e, a, iz, sy),
        ],
        supports: vec![FeaSupport::pin_2d("B0"), FeaSupport::roller_y_2d("B4")],
        loads: vec![
            FeaNodalLoad {
                node_id: "B1".into(),
                fy: -60_000.0,
                ..FeaNodalLoad::default()
            },
            FeaNodalLoad {
                node_id: "B2".into(),
                fy: -60_000.0,
                ..FeaNodalLoad::default()
            },
            FeaNodalLoad {
                node_id: "B3".into(),
                fy: -60_000.0,
                ..FeaNodalLoad::default()
            },
        ],
    };
    let sol = solve_fea_model(&spec)?;
    let get_m = |id: &str| sol.members.iter().find(|m| m.element_id == id);
    let tc12 = get_m("TC12");
    let ep_l = get_m("EP_L");
    let d_l = get_m("D_L");
    let v2 = get_m("V2");
    let bc01 = get_m("BC01");

    let exp_pcr_ep = PI * PI * e * iz / (5000.0 * 5000.0);
    let exp_pcr_tc = PI * PI * e * iz / (4000.0 * 4000.0);
    // End post L=5000 has P_cr ~ 242.79 kN vs |N|=150 kN -> buckling SF = 1.6186 (governs!)
    let ok = sol.equilibrium.satisfied
        && tc12
            .map(|m| {
                rel_close(m.axial_force, -160_000.0, 1e-8)
                    && rel_close(m.euler_buckling_load.unwrap_or(0.0), exp_pcr_tc, 1e-8)
            })
            .unwrap_or(false)
        && ep_l
            .map(|m| {
                rel_close(m.axial_force, -150_000.0, 1e-8)
                    && rel_close(m.euler_buckling_load.unwrap_or(0.0), exp_pcr_ep, 1e-8)
            })
            .unwrap_or(false)
        && d_l
            .map(|m| {
                rel_close(m.axial_force, 50_000.0, 1e-8)
                    && m.force_state == MemberForceState::Tension
            })
            .unwrap_or(false)
        && bc01
            .map(|m| rel_close(m.axial_force, 120_000.0, 1e-8))
            .unwrap_or(false)
        && v2
            .map(|m| m.axial_force.abs() < 1e-6 && m.force_state == MemberForceState::ZeroForce)
            .unwrap_or(false)
        && sol
            .min_buckling_safety_factor
            .map(|sf| rel_close(sf, exp_pcr_ep / 150_000.0, 1e-6))
            .unwrap_or(false)
        && sol.governing_failure_mode.as_deref() == Some("euler_buckling");

    Ok((
        ok,
        format!(
            "TC12={:.0}N EP={:.0}N D_L={:.0}N V2={:.2e}N min_buck_SF={:.3}",
            tc12.map(|m| m.axial_force).unwrap_or(0.0),
            ep_l.map(|m| m.axial_force).unwrap_or(0.0),
            d_l.map(|m| m.axial_force).unwrap_or(0.0),
            v2.map(|m| m.axial_force).unwrap_or(0.0),
            sol.min_buckling_safety_factor.unwrap_or(0.0)
        ),
    ))
}

/// 126: 3-bay equilateral Warren truss
pub fn eval_fea_warren_truss() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let e = 200_000.0;
    let a = 1_200.0;
    let iz = 8.0e5;
    let sy = 250.0;
    let h = 2000.0 * (3.0_f64.sqrt() * 0.5);
    let spec = FeaModelSpec {
        name: "warren_3bay".into(),
        analysis_type: FeaAnalysisType::Truss2D,
        nodes: vec![
            FeaNode {
                id: "B0".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FeaNode {
                id: "B1".into(),
                position: Vec3(2000.0, 0.0, 0.0),
            },
            FeaNode {
                id: "B2".into(),
                position: Vec3(4000.0, 0.0, 0.0),
            },
            FeaNode {
                id: "B3".into(),
                position: Vec3(6000.0, 0.0, 0.0),
            },
            FeaNode {
                id: "T1".into(),
                position: Vec3(1000.0, h, 0.0),
            },
            FeaNode {
                id: "T2".into(),
                position: Vec3(3000.0, h, 0.0),
            },
            FeaNode {
                id: "T3".into(),
                position: Vec3(5000.0, h, 0.0),
            },
        ],
        elements: vec![
            truss_el("B01", "B0", "B1", e, a, iz, sy),
            truss_el("B12", "B1", "B2", e, a, iz, sy),
            truss_el("B23", "B2", "B3", e, a, iz, sy),
            truss_el("T12", "T1", "T2", e, a, iz, sy),
            truss_el("T23", "T2", "T3", e, a, iz, sy),
            truss_el("D1", "B0", "T1", e, a, iz, sy),
            truss_el("D2", "T1", "B1", e, a, iz, sy),
            truss_el("D3", "B1", "T2", e, a, iz, sy),
            truss_el("D4", "T2", "B2", e, a, iz, sy),
            truss_el("D5", "B2", "T3", e, a, iz, sy),
            truss_el("D6", "T3", "B3", e, a, iz, sy),
        ],
        supports: vec![FeaSupport::pin_2d("B0"), FeaSupport::roller_y_2d("B3")],
        loads: vec![
            FeaNodalLoad {
                node_id: "B1".into(),
                fy: -30_000.0,
                ..FeaNodalLoad::default()
            },
            FeaNodalLoad {
                node_id: "B2".into(),
                fy: -30_000.0,
                ..FeaNodalLoad::default()
            },
        ],
    };
    let sol = solve_fea_model(&spec)?;
    let nf = |id: &str| {
        sol.members
            .iter()
            .find(|m| m.element_id == id)
            .map(|m| m.axial_force)
            .unwrap_or(999.0)
    };
    let exp_diag = 30_000.0 / (3.0_f64.sqrt() * 0.5); // 34641.016 N
    let exp_b01 = 30_000.0 / 3.0_f64.sqrt(); // 17320.508 N
    let exp_b12 = 60_000.0 / 3.0_f64.sqrt(); // 34641.016 N
    let exp_t12 = -60_000.0 / 3.0_f64.sqrt(); // -34641.016 N
    let ok = sol.equilibrium.satisfied
        && rel_close(nf("D1"), -exp_diag, 1e-8)
        && rel_close(nf("D2"), exp_diag, 1e-8)
        && nf("D3").abs() < 1e-6
        && nf("D4").abs() < 1e-6
        && rel_close(nf("B01"), exp_b01, 1e-8)
        && rel_close(nf("B12"), exp_b12, 1e-8)
        && rel_close(nf("T12"), exp_t12, 1e-8);
    Ok((
        ok,
        format!(
            "D1={:.1}N D3={:.2e}N B12={:.1}N T12={:.1}N",
            nf("D1"),
            nf("D3"),
            nf("B12"),
            nf("T12")
        ),
    ))
}

/// 127: Statically indeterminate 3-bar truss
pub fn eval_fea_indeterminate_3bar() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let l = 1500.0;
    let e = 210_000.0;
    let a = 600.0;
    let p = 120_000.0;
    let spec = FeaModelSpec {
        name: "indeterminate_3bar_sym".into(),
        analysis_type: FeaAnalysisType::Truss2D,
        nodes: vec![
            FeaNode {
                id: "O".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FeaNode {
                id: "A".into(),
                position: Vec3(-l, l, 0.0),
            },
            FeaNode {
                id: "B".into(),
                position: Vec3(0.0, l, 0.0),
            },
            FeaNode {
                id: "C".into(),
                position: Vec3(l, l, 0.0),
            },
        ],
        elements: vec![
            truss_el("M1", "A", "O", e, a, 30_000.0, 250.0),
            truss_el("M2", "B", "O", e, a, 30_000.0, 250.0),
            truss_el("M3", "C", "O", e, a, 30_000.0, 250.0),
        ],
        supports: vec![
            FeaSupport::pin_2d("A"),
            FeaSupport::pin_2d("B"),
            FeaSupport::pin_2d("C"),
        ],
        loads: vec![FeaNodalLoad {
            node_id: "O".into(),
            fy: -p,
            ..FeaNodalLoad::default()
        }],
    };
    let sol = solve_fea_model(&spec)?;
    let exp_uy = -p / ((e * a / l) * (1.0 + 1.0 / 2.0_f64.sqrt()));
    let exp_m2 = p / (1.0 + 1.0 / 2.0_f64.sqrt());
    let exp_m1 = p / (2.0 + 2.0_f64.sqrt());
    let uy = sol
        .nodes
        .iter()
        .find(|n| n.node_id == "O")
        .map(|n| n.displacement[1])
        .unwrap_or(0.0);
    let f1 = sol
        .members
        .iter()
        .find(|m| m.element_id == "M1")
        .map(|m| m.axial_force)
        .unwrap_or(0.0);
    let f2 = sol
        .members
        .iter()
        .find(|m| m.element_id == "M2")
        .map(|m| m.axial_force)
        .unwrap_or(0.0);
    let f3 = sol
        .members
        .iter()
        .find(|m| m.element_id == "M3")
        .map(|m| m.axial_force)
        .unwrap_or(0.0);
    let ok = sol.equilibrium.satisfied
        && rel_close(uy, exp_uy, 1e-9)
        && rel_close(f2, exp_m2, 1e-9)
        && rel_close(f1, exp_m1, 1e-9)
        && rel_close(f3, exp_m1, 1e-9);
    Ok((ok, format!("uy={uy:.6}mm F_vert={f2:.2}N F_diag={f1:.2}N")))
}

/// 128: 3D Space-Frame Tripod Truss under eccentric 3D load
pub fn eval_fea_3d_tripod() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let r = 2000.0f64;
    let h = 3000.0f64;
    let l = (r * r + h * h).sqrt();
    let e = 200_000.0;
    let a = 1_000.0;
    let iz = 1.2e6;
    let fx = 15_000.0;
    let fy = -8_000.0;
    let fz = -60_000.0;
    let s3 = 3.0_f64.sqrt();

    let spec = FeaModelSpec {
        name: "tripod_3d".into(),
        analysis_type: FeaAnalysisType::Truss3D,
        nodes: vec![
            FeaNode {
                id: "A".into(),
                position: Vec3(r, 0.0, 0.0),
            },
            FeaNode {
                id: "B".into(),
                position: Vec3(-0.5 * r, 0.5 * s3 * r, 0.0),
            },
            FeaNode {
                id: "C".into(),
                position: Vec3(-0.5 * r, -0.5 * s3 * r, 0.0),
            },
            FeaNode {
                id: "APEX".into(),
                position: Vec3(0.0, 0.0, h),
            },
        ],
        elements: vec![
            truss_el("LEG_A", "A", "APEX", e, a, iz, 355.0),
            truss_el("LEG_B", "B", "APEX", e, a, iz, 355.0),
            truss_el("LEG_C", "C", "APEX", e, a, iz, 355.0),
        ],
        supports: vec![
            FeaSupport::pin_3d("A"),
            FeaSupport::pin_3d("B"),
            FeaSupport::pin_3d("C"),
        ],
        loads: vec![FeaNodalLoad {
            node_id: "APEX".into(),
            fx,
            fy,
            fz,
            ..FeaNodalLoad::default()
        }],
    };
    let sol = solve_fea_model(&spec)?;
    // Closed-form 3-concurrent-member 3D equilibrium:
    // (Na+Nb+Nc)*(-h/l) + fz = 0 => S = Na+Nb+Nc = fz*l/h
    // (Na - 0.5*(Nb+Nc))*(r/l) + fx = 0 => 1.5*Na - 0.5*S = -fx*l/r => Na = (S/3) - (2/3)*fx*l/r
    // (s3/2)*(Nb - Nc)*(r/l) + fy = 0 => Nb - Nc = -2*fy*l/(s3*r)
    let sum_n = fz * l / h;
    let exp_na = sum_n / 3.0 - (2.0 / 3.0) * fx * l / r;
    let diff_bc = -2.0 * fy * l / (s3 * r);
    let exp_nb = 0.5 * ((sum_n - exp_na) + diff_bc);
    let exp_nc = 0.5 * ((sum_n - exp_na) - diff_bc);

    let na = sol
        .members
        .iter()
        .find(|m| m.element_id == "LEG_A")
        .map(|m| m.axial_force)
        .unwrap_or(0.0);
    let nb = sol
        .members
        .iter()
        .find(|m| m.element_id == "LEG_B")
        .map(|m| m.axial_force)
        .unwrap_or(0.0);
    let nc = sol
        .members
        .iter()
        .find(|m| m.element_id == "LEG_C")
        .map(|m| m.axial_force)
        .unwrap_or(0.0);
    let ok = sol.equilibrium.satisfied
        && rel_close(na, exp_na, 1e-8)
        && rel_close(nb, exp_nb, 1e-8)
        && rel_close(nc, exp_nc, 1e-8)
        && sol.equilibrium.max_moment_residual < 1e-4
        && sol.min_buckling_safety_factor.is_some();
    Ok((
        ok,
        format!(
            "Na={na:.1}N Nb={nb:.1}N Nc={nc:.1}N eq_M={:.2e}",
            sol.equilibrium.max_moment_residual
        ),
    ))
}

/// 129: 2D Rigid Portal Frame under lateral + gravity load
pub fn eval_fea_2d_portal_frame() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let e = 200_000.0;
    let a = 4_000.0;
    let iz = 2.5e7;
    let sz = 2.5e5;
    let mk_frame = |id: &str, n1: &str, n2: &str| FeaElement {
        id: id.into(),
        start_node: n1.into(),
        end_node: n2.into(),
        youngs_modulus: e,
        area: a,
        shear_modulus: None,
        moment_of_inertia_z: Some(iz),
        moment_of_inertia_y: None,
        torsional_constant_j: None,
        section_modulus_z: Some(sz),
        section_modulus_y: None,
        yield_strength: Some(250.0),
        buckling_k_factor: 1.0,
    };
    let spec = FeaModelSpec {
        name: "portal_frame_2d".into(),
        analysis_type: FeaAnalysisType::Frame2D,
        nodes: vec![
            FeaNode {
                id: "BL".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FeaNode {
                id: "TL".into(),
                position: Vec3(0.0, 4000.0, 0.0),
            },
            FeaNode {
                id: "TR".into(),
                position: Vec3(6000.0, 4000.0, 0.0),
            },
            FeaNode {
                id: "BR".into(),
                position: Vec3(6000.0, 0.0, 0.0),
            },
        ],
        elements: vec![
            mk_frame("COL_L", "BL", "TL"),
            mk_frame("BEAM", "TL", "TR"),
            mk_frame("COL_R", "BR", "TR"),
        ],
        supports: vec![FeaSupport::fixed_all("BL"), FeaSupport::fixed_all("BR")],
        loads: vec![
            FeaNodalLoad {
                node_id: "TL".into(),
                fx: 20_000.0,
                fy: -15_000.0,
                ..FeaNodalLoad::default()
            },
            FeaNodalLoad {
                node_id: "TR".into(),
                fy: -15_000.0,
                ..FeaNodalLoad::default()
            },
        ],
    };
    let sol = solve_fea_model(&spec)?;
    let bl = sol
        .nodes
        .iter()
        .find(|n| n.node_id == "BL")
        .map(|n| n.reaction)
        .unwrap_or([0.0; 6]);
    let br = sol
        .nodes
        .iter()
        .find(|n| n.node_id == "BR")
        .map(|n| n.reaction)
        .unwrap_or([0.0; 6]);
    let tl_ux = sol
        .nodes
        .iter()
        .find(|n| n.node_id == "TL")
        .map(|n| n.displacement[0])
        .unwrap_or(0.0);
    let col_l_m = sol
        .members
        .iter()
        .find(|m| m.element_id == "COL_L")
        .map(|m| m.max_bending_moment)
        .unwrap_or(0.0);
    // Horizontal reaction sum = -20_000 N; vertical reaction sum = +30_000 N; fixed base carries bending moment
    let ok = sol.equilibrium.satisfied
        && rel_close(bl[0] + br[0], -20_000.0, 1e-8)
        && rel_close(bl[1] + br[1], 30_000.0, 1e-8)
        && tl_ux > 0.0
        && col_l_m > 1.0e7
        && sol
            .min_yield_safety_factor
            .map(|sf| sf > 1.0)
            .unwrap_or(false);
    Ok((
        ok,
        format!(
            "sway={tl_ux:.4}mm sumRx={:.1}N sumRy={:.1}N M_col={:.2e}Nmm",
            bl[0] + br[0],
            bl[1] + br[1],
            col_l_m
        ),
    ))
}

/// 130: 3D Cantilever Space Frame (6 DOF/node) exact analytical check
pub fn eval_fea_3d_cantilever_frame() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let l = 2500.0;
    let e = 205_000.0;
    let g = 79_000.0;
    let a = 1_500.0;
    let iz = 2.0e6;
    let iy = 1.0e6;
    let j = 2.4e6;
    let fx = 12_000.0;
    let fy = 3_000.0;
    let fz = -2_000.0;
    let mx = 400_000.0;

    let spec = FeaModelSpec {
        name: "cantilever_3d_frame".into(),
        analysis_type: FeaAnalysisType::Frame3D,
        nodes: vec![
            FeaNode {
                id: "N0".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FeaNode {
                id: "N1".into(),
                position: Vec3(l, 0.0, 0.0),
            },
        ],
        elements: vec![FeaElement {
            id: "B1".into(),
            start_node: "N0".into(),
            end_node: "N1".into(),
            youngs_modulus: e,
            area: a,
            shear_modulus: Some(g),
            moment_of_inertia_z: Some(iz),
            moment_of_inertia_y: Some(iy),
            torsional_constant_j: Some(j),
            section_modulus_z: Some(40_000.0),
            section_modulus_y: Some(25_000.0),
            yield_strength: Some(370.0),
            buckling_k_factor: 2.0,
        }],
        supports: vec![FeaSupport::fixed_all("N0")],
        loads: vec![FeaNodalLoad {
            node_id: "N1".into(),
            fx,
            fy,
            fz,
            mx,
            my: 0.0,
            mz: 0.0,
        }],
    };
    let sol = solve_fea_model(&spec)?;
    let d = sol
        .nodes
        .iter()
        .find(|n| n.node_id == "N1")
        .map(|n| n.displacement)
        .unwrap_or([0.0; 6]);
    let ok = sol.equilibrium.satisfied
        && rel_close(d[0], fx * l / (e * a), 1e-9)
        && rel_close(d[1], fy * l.powi(3) / (3.0 * e * iz), 1e-9)
        && rel_close(d[2], fz * l.powi(3) / (3.0 * e * iy), 1e-9)
        && rel_close(d[3], mx * l / (g * j), 1e-9)
        && rel_close(d[4], -fz * l.powi(2) / (2.0 * e * iy), 1e-9)
        && rel_close(d[5], fy * l.powi(2) / (2.0 * e * iz), 1e-9);
    Ok((
        ok,
        format!(
            "ux={:.5} uy={:.4} uz={:.4} rx={:.5} ry={:.5} rz={:.5}",
            d[0], d[1], d[2], d[3], d[4], d[5]
        ),
    ))
}

/// 131: Adversarial FEA mechanism & invalid model rejection
pub fn eval_fea_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mut rejected = 0usize;
    let total = 8usize;

    let base_nodes = vec![
        FeaNode {
            id: "A".into(),
            position: Vec3(0.0, 0.0, 0.0),
        },
        FeaNode {
            id: "B".into(),
            position: Vec3(1000.0, 0.0, 0.0),
        },
        FeaNode {
            id: "C".into(),
            position: Vec3(500.0, 500.0, 0.0),
        },
    ];
    let base_els = vec![
        truss_el("E1", "A", "B", 200_000.0, 400.0, 10_000.0, 250.0),
        truss_el("E2", "A", "C", 200_000.0, 400.0, 10_000.0, 250.0),
        truss_el("E3", "B", "C", 200_000.0, 400.0, 10_000.0, 250.0),
    ];

    // 1. No supports
    if solve_fea_model(&FeaModelSpec {
        name: "no_sup".into(),
        analysis_type: FeaAnalysisType::Truss2D,
        nodes: base_nodes.clone(),
        elements: base_els.clone(),
        supports: vec![],
        loads: vec![],
    })
    .is_err()
    {
        rejected += 1;
    }

    // 2. Two Y-rollers only -> free horizontal rigid-body translation
    if solve_fea_model(&FeaModelSpec {
        name: "rollers_only".into(),
        analysis_type: FeaAnalysisType::Truss2D,
        nodes: base_nodes.clone(),
        elements: base_els.clone(),
        supports: vec![FeaSupport::roller_y_2d("A"), FeaSupport::roller_y_2d("B")],
        loads: vec![FeaNodalLoad {
            node_id: "C".into(),
            fx: 100.0,
            ..FeaNodalLoad::default()
        }],
    })
    .is_err()
    {
        rejected += 1;
    }

    // 3. Collinear 2-bar hinged mechanism (middle hinge has zero Y stiffness!)
    if solve_fea_model(&FeaModelSpec {
        name: "collinear_hinge".into(),
        analysis_type: FeaAnalysisType::Truss2D,
        nodes: vec![
            FeaNode {
                id: "A".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FeaNode {
                id: "M".into(),
                position: Vec3(500.0, 0.0, 0.0),
            },
            FeaNode {
                id: "B".into(),
                position: Vec3(1000.0, 0.0, 0.0),
            },
        ],
        elements: vec![
            truss_el("E1", "A", "M", 200_000.0, 400.0, 10_000.0, 250.0),
            truss_el("E2", "M", "B", 200_000.0, 400.0, 10_000.0, 250.0),
        ],
        supports: vec![FeaSupport::pin_2d("A"), FeaSupport::pin_2d("B")],
        loads: vec![FeaNodalLoad {
            node_id: "M".into(),
            fy: -1000.0,
            ..FeaNodalLoad::default()
        }],
    })
    .is_err()
    {
        rejected += 1;
    }

    // 4. Zero-length element
    if solve_fea_model(&FeaModelSpec {
        name: "zero_len".into(),
        analysis_type: FeaAnalysisType::Truss2D,
        nodes: vec![
            FeaNode {
                id: "A".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FeaNode {
                id: "B".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
        ],
        elements: vec![truss_el("E1", "A", "B", 200_000.0, 400.0, 10_000.0, 250.0)],
        supports: vec![FeaSupport::pin_2d("A")],
        loads: vec![],
    })
    .is_err()
    {
        rejected += 1;
    }

    // 5. Self-loop element
    if solve_fea_model(&FeaModelSpec {
        name: "self_loop".into(),
        analysis_type: FeaAnalysisType::Truss2D,
        nodes: base_nodes.clone(),
        elements: vec![truss_el("E1", "A", "A", 200_000.0, 400.0, 10_000.0, 250.0)],
        supports: vec![FeaSupport::pin_2d("A")],
        loads: vec![],
    })
    .is_err()
    {
        rejected += 1;
    }

    // 6. Unknown node reference
    if solve_fea_model(&FeaModelSpec {
        name: "unknown_node".into(),
        analysis_type: FeaAnalysisType::Truss2D,
        nodes: base_nodes.clone(),
        elements: vec![truss_el(
            "E1", "A", "MISSING", 200_000.0, 400.0, 10_000.0, 250.0,
        )],
        supports: vec![FeaSupport::pin_2d("A")],
        loads: vec![],
    })
    .is_err()
    {
        rejected += 1;
    }

    // 7. Negative / NaN modulus
    if solve_fea_model(&FeaModelSpec {
        name: "bad_e".into(),
        analysis_type: FeaAnalysisType::Truss2D,
        nodes: base_nodes.clone(),
        elements: vec![truss_el("E1", "A", "B", -10.0, 400.0, 10_000.0, 250.0)],
        supports: vec![FeaSupport::pin_2d("A")],
        loads: vec![],
    })
    .is_err()
        && solve_fea_model(&FeaModelSpec {
            name: "nan_e".into(),
            analysis_type: FeaAnalysisType::Truss2D,
            nodes: base_nodes.clone(),
            elements: vec![truss_el("E1", "A", "B", f64::NAN, 400.0, 10_000.0, 250.0)],
            supports: vec![FeaSupport::pin_2d("A")],
            loads: vec![],
        })
        .is_err()
    {
        rejected += 1;
    }

    // 8. Frame2D missing required moment_of_inertia_z
    let mut bad_frame_el = truss_el("F1", "A", "B", 200_000.0, 400.0, 10_000.0, 250.0);
    bad_frame_el.moment_of_inertia_z = None;
    if solve_fea_model(&FeaModelSpec {
        name: "frame_no_iz".into(),
        analysis_type: FeaAnalysisType::Frame2D,
        nodes: base_nodes,
        elements: vec![bad_frame_el],
        supports: vec![FeaSupport::fixed_all("A")],
        loads: vec![],
    })
    .is_err()
    {
        rejected += 1;
    }

    Ok((
        rejected == total,
        format!("fea_adversarial_rejected={rejected}/{total}"),
    ))
}

/// 132: 1D Composite wall with parallel thermal bridge + inner/outer convection
pub fn eval_thermal_composite_wall() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let rep = solve_composite_wall(&CompositeWallSpec {
        name: "studded_exterior_wall".into(),
        area_m2: 12.0,
        t_hot_c: 21.0,
        t_cold_c: -9.0,
        h_hot_w_m2k: Some(8.0),
        h_cold_w_m2k: Some(25.0),
        layers: vec![
            WallLayerSpec {
                name: "gypsum".into(),
                thickness_m: 0.015,
                conductivity_w_mk: 0.25,
                parallel_conductivity_w_mk: None,
                parallel_area_fraction: None,
            },
            WallLayerSpec {
                name: "insulation_with_wood_studs".into(),
                thickness_m: 0.14,
                conductivity_w_mk: 0.038,
                parallel_conductivity_w_mk: Some(0.13),
                parallel_area_fraction: Some(0.15),
            },
            WallLayerSpec {
                name: "brick_veneer".into(),
                thickness_m: 0.10,
                conductivity_w_mk: 0.72,
                parallel_conductivity_w_mk: None,
                parallel_area_fraction: None,
            },
        ],
    })?;
    let k_mid = 0.85 * 0.038 + 0.15 * 0.13;
    let r_unit = 1.0 / 8.0 + 0.015 / 0.25 + 0.14 / k_mid + 0.10 / 0.72 + 1.0 / 25.0;
    let exp_r = r_unit / 12.0;
    let exp_q = 30.0 / exp_r;
    let ok = rel_close(rep.r_total_kw, exp_r, 1e-11)
        && rel_close(rep.heat_rate_w, exp_q, 1e-11)
        && rel_close(rep.u_value_w_m2k, 1.0 / r_unit, 1e-11)
        && rep.interface_temperatures_c.len() == 4
        && rep.interface_temperatures_c[0] > rep.interface_temperatures_c[3];
    Ok((
        ok,
        format!(
            "R_tot={:.5}K/W U={:.4}W/m2K Q={:.2}W",
            rep.r_total_kw, rep.u_value_w_m2k, rep.heat_rate_w
        ),
    ))
}

/// 133: 1D Cylindrical insulated pipe radial conduction
pub fn eval_thermal_cylindrical_pipe() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let rep = solve_cylindrical_pipe(&CylindricalPipeSpec {
        name: "insulated_steam_line".into(),
        inner_radius_m: 0.04,
        length_m: 15.0,
        t_inner_c: 180.0,
        t_outer_c: 20.0,
        h_inner_w_m2k: Some(600.0),
        h_outer_w_m2k: Some(12.0),
        layers: vec![
            PipeLayerSpec {
                name: "steel".into(),
                outer_radius_m: 0.046,
                conductivity_w_mk: 45.0,
            },
            PipeLayerSpec {
                name: "calcium_silicate".into(),
                outer_radius_m: 0.096,
                conductivity_w_mk: 0.06,
            },
        ],
    })?;
    let exp_r = 1.0 / (2.0 * PI * 0.04 * 15.0 * 600.0)
        + (0.046 / 0.04_f64).ln() / (2.0 * PI * 45.0 * 15.0)
        + (0.096 / 0.046_f64).ln() / (2.0 * PI * 0.06 * 15.0)
        + 1.0 / (2.0 * PI * 0.096 * 15.0 * 12.0);
    let exp_q = 160.0 / exp_r;
    let exp_rcr = 0.06 / 12.0;
    let ok = rel_close(rep.r_total_kw, exp_r, 1e-11)
        && rel_close(rep.heat_rate_w, exp_q, 1e-11)
        && rep
            .critical_insulation_radius_m
            .map(|r| rel_close(r, exp_rcr, 1e-11))
            .unwrap_or(false)
        && rep.interface_temperatures_c.len() == 3;
    Ok((
        ok,
        format!(
            "R_tot={:.5}K/W Q={:.2}W q'={:.2}W/m r_cr={:.4}m",
            rep.r_total_kw,
            rep.heat_rate_w,
            rep.heat_rate_per_meter_w_m,
            rep.critical_insulation_radius_m.unwrap_or(0.0)
        ),
    ))
}

/// 134: 1D Extruded Aluminum Fin Heat-Sink Array
pub fn eval_thermal_fin_heatsink() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // 10 straight rectangular Al fins: thickness 2mm, width 80mm, length 35mm
    let t = 0.002;
    let w = 0.080;
    let ac = t * w;
    let p = 2.0 * (w + t);
    let rep_ad = solve_fin_heatsink(&FinHeatSinkSpec {
        name: "al_heatsink_adiabatic".into(),
        t_base_c: 85.0,
        t_ambient_c: 25.0,
        conductivity_w_mk: 167.0,
        h_conv_w_m2k: 35.0,
        fin_length_m: 0.035,
        fin_cross_section_m2: ac,
        fin_perimeter_m: p,
        tip_condition: FinTipCondition::Adiabatic,
        fin_count: 10,
        exposed_base_area_m2: 0.005,
    })?;
    let rep_cv = solve_fin_heatsink(&FinHeatSinkSpec {
        name: "al_heatsink_convective".into(),
        t_base_c: 85.0,
        t_ambient_c: 25.0,
        conductivity_w_mk: 167.0,
        h_conv_w_m2k: 35.0,
        fin_length_m: 0.035,
        fin_cross_section_m2: ac,
        fin_perimeter_m: p,
        tip_condition: FinTipCondition::Convective,
        fin_count: 10,
        exposed_base_area_m2: 0.005,
    })?;
    let m_exp = (35.0 * p / (167.0 * ac)).sqrt();
    let ml = m_exp * 0.035;
    let eta_exp = ml.tanh() / ml;
    let ok = rel_close(rep_ad.fin_parameter_m, m_exp, 1e-11)
        && rel_close(rep_ad.fin_efficiency, eta_exp, 1e-11)
        && rep_ad.fin_effectiveness > 10.0
        && rep_cv.total_heat_rate_w > rep_ad.total_heat_rate_w
        && rep_ad
            .heatsink_r_th_kw
            .map(|r| r > 0.0 && r < 1.0)
            .unwrap_or(false);
    Ok((
        ok,
        format!(
            "m={:.2}/m eta={:.4} eps={:.2} Q_ad={:.2}W Q_cv={:.2}W R_th={:.3}K/W",
            rep_ad.fin_parameter_m,
            rep_ad.fin_efficiency,
            rep_ad.fin_effectiveness,
            rep_ad.total_heat_rate_w,
            rep_cv.total_heat_rate_w,
            rep_ad.heatsink_r_th_kw.unwrap_or(0.0)
        ),
    ))
}

/// 135: 2D Steady-State Laplace Sinusoidal Analytical Verification
pub fn eval_thermal_2d_laplace() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let w = 1.2;
    let h = 0.8;
    let nx = 31;
    let ny = 25;
    let rep = solve_thermal_2d_grid(&ThermalGrid2DSpec {
        name: "laplace_fourier_2d".into(),
        width_m: w,
        height_m: h,
        thickness_m: 1.0,
        nx,
        ny,
        conductivity_w_mk: 40.0,
        heat_generation_w_m3: 0.0,
        left: ThermalBoundary2D::Dirichlet {
            temperature_c: 20.0,
        },
        right: ThermalBoundary2D::Dirichlet {
            temperature_c: 20.0,
        },
        bottom: ThermalBoundary2D::Dirichlet {
            temperature_c: 20.0,
        },
        top: ThermalBoundary2D::DirichletSinusoidal {
            base_c: 20.0,
            amplitude_c: 100.0,
        },
    })?;
    let mut max_err = 0.0f64;
    for j in 0..ny {
        let y = (j as f64) * rep.dy_m;
        for i in 0..nx {
            let x = (i as f64) * rep.dx_m;
            let exact = laplace_2d_analytical_sinusoidal(x, y, w, h, 20.0, 100.0);
            let num = rep.temperatures_c.get(j * nx + i).copied().unwrap_or(0.0);
            max_err = max_err.max((num - exact).abs());
        }
    }
    let ok = max_err < 0.08 && rep.energy_balance_residual_w < 1e-8;
    Ok((
        ok,
        format!(
            "max_abs_err={max_err:.5}C T_center={:.3}C balance_res={:.2e}W",
            rep.t_center_c, rep.energy_balance_residual_w
        ),
    ))
}

/// 136: 2D Dirichlet + Adiabatic Neumann + Convective Robin Grid
pub fn eval_thermal_2d_convective_neumann() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let w = 0.5;
    let h = 0.4;
    let k = 15.0;
    let h_conv = 60.0;
    let t_hot = 120.0;
    let t_amb = 20.0;
    let rep = solve_thermal_2d_grid(&ThermalGrid2DSpec {
        name: "plate_dirichlet_convective".into(),
        width_m: w,
        height_m: h,
        thickness_m: 1.0,
        nx: 21,
        ny: 11,
        conductivity_w_mk: k,
        heat_generation_w_m3: 0.0,
        left: ThermalBoundary2D::Dirichlet {
            temperature_c: t_hot,
        },
        right: ThermalBoundary2D::Convective {
            h_w_m2k: h_conv,
            t_ambient_c: t_amb,
        },
        bottom: ThermalBoundary2D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
        top: ThermalBoundary2D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
    })?;
    let r_exact = w / (k * h) + 1.0 / (h_conv * h);
    let q_exact = (t_hot - t_amb) / r_exact;
    let t_right_exact = t_hot - q_exact * (w / (k * h));
    let t_right_num = rep.temperatures_c.get(5 * 21 + 20).copied().unwrap_or(0.0);
    let ok = rel_close(rep.q_left_w, q_exact, 1e-9)
        && rel_close(rep.q_right_w, -q_exact, 1e-9)
        && rel_close(t_right_num, t_right_exact, 1e-9)
        && rep.energy_balance_residual_w < 1e-9;
    Ok((
        ok,
        format!(
            "Q_in={:.3}W (exact={:.3}W) T_right={:.3}C res={:.2e}W",
            rep.q_left_w, q_exact, t_right_num, rep.energy_balance_residual_w
        ),
    ))
}

/// 137: 3D Steady-State Block Thermal Conduction (PCG)
pub fn eval_thermal_3d_block() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let lx = 0.4;
    let ly = 0.3;
    let lz = 0.2;
    let k = 20.0;
    let h_c = 50.0;
    let rep = solve_thermal_3d_grid(&ThermalGrid3DSpec {
        name: "block_3d_conv".into(),
        length_x_m: lx,
        length_y_m: ly,
        length_z_m: lz,
        nx: 11,
        ny: 9,
        nz: 9,
        conductivity_w_mk: k,
        heat_generation_w_m3: 0.0,
        x_min: ThermalBoundary3D::Dirichlet {
            temperature_c: 150.0,
        },
        x_max: ThermalBoundary3D::Convective {
            h_w_m2k: h_c,
            t_ambient_c: 25.0,
        },
        y_min: ThermalBoundary3D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
        y_max: ThermalBoundary3D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
        z_min: ThermalBoundary3D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
        z_max: ThermalBoundary3D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
    })?;
    let area = ly * lz;
    let r_exact = lx / (k * area) + 1.0 / (h_c * area);
    let q_exact = (150.0 - 25.0) / r_exact;
    let t_mid_exact = 150.0 - q_exact * (0.5 * lx / (k * area));
    let ok = rel_close(rep.q_x_min_w, q_exact, 1e-7)
        && rel_close(rep.q_x_max_w, -q_exact, 1e-7)
        && rel_close(rep.t_center_c, t_mid_exact, 1e-7)
        && rep.residual_norm < 1e-8;
    Ok((
        ok,
        format!(
            "iters={} Q={:.3}W T_mid={:.3}C res={:.2e}",
            rep.iterations, rep.q_x_min_w, rep.t_center_c, rep.residual_norm
        ),
    ))
}

/// 138: Adversarial Thermal inputs & singular pure-Neumann rejection
pub fn eval_thermal_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mut rejected = 0usize;
    let total = 6usize;

    // 1. Negative conductivity wall
    if solve_composite_wall(&CompositeWallSpec {
        name: "bad_k".into(),
        area_m2: 1.0,
        t_hot_c: 20.0,
        t_cold_c: 0.0,
        h_hot_w_m2k: None,
        h_cold_w_m2k: None,
        layers: vec![WallLayerSpec {
            name: "x".into(),
            thickness_m: 0.1,
            conductivity_w_mk: -1.0,
            parallel_conductivity_w_mk: None,
            parallel_area_fraction: None,
        }],
    })
    .is_err()
    {
        rejected += 1;
    }

    // 2. Inverted pipe radii
    if solve_cylindrical_pipe(&CylindricalPipeSpec {
        name: "bad_r".into(),
        inner_radius_m: 0.1,
        length_m: 1.0,
        t_inner_c: 100.0,
        t_outer_c: 20.0,
        h_inner_w_m2k: None,
        h_outer_w_m2k: None,
        layers: vec![PipeLayerSpec {
            name: "x".into(),
            outer_radius_m: 0.08,
            conductivity_w_mk: 10.0,
        }],
    })
    .is_err()
    {
        rejected += 1;
    }

    // 3. Singular all-Neumann 2D grid
    if solve_thermal_2d_grid(&ThermalGrid2DSpec {
        name: "sing2d".into(),
        width_m: 1.0,
        height_m: 1.0,
        thickness_m: 1.0,
        nx: 5,
        ny: 5,
        conductivity_w_mk: 10.0,
        heat_generation_w_m3: 0.0,
        left: ThermalBoundary2D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
        right: ThermalBoundary2D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
        bottom: ThermalBoundary2D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
        top: ThermalBoundary2D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
    })
    .is_err()
    {
        rejected += 1;
    }

    // 4. Excessive 2D grid DoS guard
    if solve_thermal_2d_grid(&ThermalGrid2DSpec {
        name: "huge2d".into(),
        width_m: 1.0,
        height_m: 1.0,
        thickness_m: 1.0,
        nx: 200,
        ny: 200,
        conductivity_w_mk: 10.0,
        heat_generation_w_m3: 0.0,
        left: ThermalBoundary2D::Dirichlet {
            temperature_c: 100.0,
        },
        right: ThermalBoundary2D::Dirichlet { temperature_c: 0.0 },
        bottom: ThermalBoundary2D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
        top: ThermalBoundary2D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
    })
    .is_err()
    {
        rejected += 1;
    }

    // 5. Singular all-Neumann 3D grid
    if solve_thermal_3d_grid(&ThermalGrid3DSpec {
        name: "sing3d".into(),
        length_x_m: 1.0,
        length_y_m: 1.0,
        length_z_m: 1.0,
        nx: 4,
        ny: 4,
        nz: 4,
        conductivity_w_mk: 10.0,
        heat_generation_w_m3: 0.0,
        x_min: ThermalBoundary3D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
        x_max: ThermalBoundary3D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
        y_min: ThermalBoundary3D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
        y_max: ThermalBoundary3D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
        z_min: ThermalBoundary3D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
        z_max: ThermalBoundary3D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
    })
    .is_err()
    {
        rejected += 1;
    }

    // 6. Fin zero count / NaN temperature
    if solve_fin_heatsink(&FinHeatSinkSpec {
        name: "bad_fin".into(),
        t_base_c: f64::NAN,
        t_ambient_c: 20.0,
        conductivity_w_mk: 100.0,
        h_conv_w_m2k: 10.0,
        fin_length_m: 0.05,
        fin_cross_section_m2: 1e-4,
        fin_perimeter_m: 0.04,
        tip_condition: FinTipCondition::Adiabatic,
        fin_count: 1,
        exposed_base_area_m2: 0.0,
    })
    .is_err()
    {
        rejected += 1;
    }

    Ok((
        rejected == total,
        format!("thermal_adversarial_rejected={rejected}/{total}"),
    ))
}

fn sample_room_spec() -> ArchBuildingSpec {
    ArchBuildingSpec {
        name: "studio_room".into(),
        walls: vec![
            ArchWallSpec {
                id: "S".into(),
                start: Vec2(0.0, 0.0),
                end: Vec2(5000.0, 0.0),
                thickness_mm: 200.0,
                height_mm: 2800.0,
                base_z_mm: 0.0,
                material: "concrete".into(),
            },
            ArchWallSpec {
                id: "E".into(),
                start: Vec2(5000.0, 0.0),
                end: Vec2(5000.0, 4000.0),
                thickness_mm: 200.0,
                height_mm: 2800.0,
                base_z_mm: 0.0,
                material: "concrete".into(),
            },
            ArchWallSpec {
                id: "N".into(),
                start: Vec2(5000.0, 4000.0),
                end: Vec2(0.0, 4000.0),
                thickness_mm: 200.0,
                height_mm: 2800.0,
                base_z_mm: 0.0,
                material: "concrete".into(),
            },
            ArchWallSpec {
                id: "W".into(),
                start: Vec2(0.0, 4000.0),
                end: Vec2(0.0, 0.0),
                thickness_mm: 200.0,
                height_mm: 2800.0,
                base_z_mm: 0.0,
                material: "concrete".into(),
            },
        ],
        openings: vec![
            ArchOpeningSpec {
                id: "DOOR1".into(),
                wall_id: "S".into(),
                kind: ArchOpeningKind::Door,
                offset_mm: 1000.0,
                width_mm: 900.0,
                height_mm: 2100.0,
                sill_height_mm: 0.0,
            },
            ArchOpeningSpec {
                id: "WIN1".into(),
                wall_id: "E".into(),
                kind: ArchOpeningKind::Window,
                offset_mm: 1200.0,
                width_mm: 1500.0,
                height_mm: 1200.0,
                sill_height_mm: 900.0,
            },
            ArchOpeningSpec {
                id: "WIN2".into(),
                wall_id: "N".into(),
                kind: ArchOpeningKind::Window,
                offset_mm: 1500.0,
                width_mm: 1800.0,
                height_mm: 1200.0,
                sill_height_mm: 900.0,
            },
        ],
        slabs: vec![ArchSlabSpec {
            id: "FLOOR".into(),
            footprint: vec![
                Vec2(-100.0, -100.0),
                Vec2(5100.0, -100.0),
                Vec2(5100.0, 4100.0),
                Vec2(-100.0, 4100.0),
            ],
            thickness_mm: 200.0,
            base_z_mm: -200.0,
            material: "concrete".into(),
        }],
        stairs: vec![],
        roof_trusses: vec![],
        room_labels: vec![ArchRoomLabel {
            name: "STUDIO".into(),
            position: Vec2(2500.0, 2000.0),
            area_m2: Some(20.0),
        }],
    }
}

/// 139: Mitered 4-wall room with door, 2 windows, floor slab, and exact BOM
pub fn eval_arch_mitered_room() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let built = build_arch_building(&sample_room_spec())?;
    let gross_exp = 2.0 * (5.0 + 4.0) * 2.8; // 50.4 m^2
    let ops_exp = 0.9 * 2.1 + 1.5 * 1.2 + 1.8 * 1.2; // 1.89 + 1.80 + 2.16 = 5.85 m^2
    let net_exp = gross_exp - ops_exp; // 44.55 m^2
    let wall_vol_exp = net_exp * 0.2; // 8.91 m^3
    let slab_vol_exp = 5.2 * 4.2 * 0.2; // 4.368 m^3
    let ok = built.mesh_metrics.watertight
        && built.mesh_metrics.boundary_edges == 0
        && built.mesh_metrics.non_manifold_edges == 0
        && rel_close(built.bom.net_wall_area_m2, net_exp, 1e-6)
        && rel_close(built.bom.wall_volume_m3, wall_vol_exp, 1e-5)
        && rel_close(built.bom.slab_volume_m3, slab_vol_exp, 1e-5)
        && rel_close(
            built.bom.total_concrete_volume_m3,
            wall_vol_exp + slab_vol_exp,
            1e-5,
        );
    Ok((
        ok,
        format!(
            "watertight={} net_wall={:.2}m2 concrete={:.3}m3 tris={}",
            built.mesh_metrics.watertight,
            built.bom.net_wall_area_m2,
            built.bom.total_concrete_volume_m3,
            built.mesh_metrics.triangle_count
        ),
    ))
}

/// 140: Multi-room L-shaped house with partition wall -> dimensioned SVG & DXF floorplan
pub fn eval_arch_lshape_floorplan() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = ArchBuildingSpec {
        name: "lshape_house".into(),
        walls: vec![
            ArchWallSpec {
                id: "W1".into(),
                start: Vec2(0.0, 0.0),
                end: Vec2(8000.0, 0.0),
                thickness_mm: 200.0,
                height_mm: 2800.0,
                base_z_mm: 0.0,
                material: "concrete".into(),
            },
            ArchWallSpec {
                id: "W2".into(),
                start: Vec2(8000.0, 0.0),
                end: Vec2(8000.0, 4000.0),
                thickness_mm: 200.0,
                height_mm: 2800.0,
                base_z_mm: 0.0,
                material: "concrete".into(),
            },
            ArchWallSpec {
                id: "W3".into(),
                start: Vec2(8000.0, 4000.0),
                end: Vec2(4000.0, 4000.0),
                thickness_mm: 200.0,
                height_mm: 2800.0,
                base_z_mm: 0.0,
                material: "concrete".into(),
            },
            ArchWallSpec {
                id: "W4".into(),
                start: Vec2(4000.0, 4000.0),
                end: Vec2(4000.0, 7000.0),
                thickness_mm: 200.0,
                height_mm: 2800.0,
                base_z_mm: 0.0,
                material: "concrete".into(),
            },
            ArchWallSpec {
                id: "W5".into(),
                start: Vec2(4000.0, 7000.0),
                end: Vec2(0.0, 7000.0),
                thickness_mm: 200.0,
                height_mm: 2800.0,
                base_z_mm: 0.0,
                material: "concrete".into(),
            },
            ArchWallSpec {
                id: "W6".into(),
                start: Vec2(0.0, 7000.0),
                end: Vec2(0.0, 0.0),
                thickness_mm: 200.0,
                height_mm: 2800.0,
                base_z_mm: 0.0,
                material: "concrete".into(),
            },
            // Interior partition wall (butted cleanly inside room)
            ArchWallSpec {
                id: "PART1".into(),
                start: Vec2(4000.0, 100.0),
                end: Vec2(4000.0, 3900.0),
                thickness_mm: 120.0,
                height_mm: 2800.0,
                base_z_mm: 0.0,
                material: "drywall".into(),
            },
        ],
        openings: vec![
            ArchOpeningSpec {
                id: "ENTRY".into(),
                wall_id: "W1".into(),
                kind: ArchOpeningKind::Door,
                offset_mm: 1200.0,
                width_mm: 1000.0,
                height_mm: 2100.0,
                sill_height_mm: 0.0,
            },
            ArchOpeningSpec {
                id: "INT_D".into(),
                wall_id: "PART1".into(),
                kind: ArchOpeningKind::Door,
                offset_mm: 1000.0,
                width_mm: 850.0,
                height_mm: 2050.0,
                sill_height_mm: 0.0,
            },
            ArchOpeningSpec {
                id: "WIN_S".into(),
                wall_id: "W1".into(),
                kind: ArchOpeningKind::Window,
                offset_mm: 5200.0,
                width_mm: 1600.0,
                height_mm: 1200.0,
                sill_height_mm: 900.0,
            },
        ],
        slabs: vec![ArchSlabSpec {
            id: "SLAB_L".into(),
            footprint: vec![
                Vec2(0.0, 0.0),
                Vec2(8000.0, 0.0),
                Vec2(8000.0, 4000.0),
                Vec2(4000.0, 4000.0),
                Vec2(4000.0, 7000.0),
                Vec2(0.0, 7000.0),
            ],
            thickness_mm: 180.0,
            base_z_mm: -180.0,
            material: "concrete".into(),
        }],
        stairs: vec![],
        roof_trusses: vec![],
        room_labels: vec![
            ArchRoomLabel {
                name: "LIVING".into(),
                position: Vec2(2000.0, 2000.0),
                area_m2: Some(16.0),
            },
            ArchRoomLabel {
                name: "KITCHEN".into(),
                position: Vec2(6000.0, 2000.0),
                area_m2: Some(16.0),
            },
            ArchRoomLabel {
                name: "BEDROOM".into(),
                position: Vec2(2000.0, 5500.0),
                area_m2: Some(12.0),
            },
        ],
    };
    let built = build_arch_building(&spec)?;
    let svg = export_arch_floorplan_svg(&built, "L-SHAPE HOUSE");
    let dxf = export_arch_floorplan_dxf(&built);
    let svg_rep = validate_svg_drawing(&svg)?;
    let dxf_rep = validate_dxf_r12(&dxf)?;
    let ok = built.mesh_metrics.watertight
        && rel_close(built.bom.floor_area_m2, 44.0, 1e-6)
        && svg_rep.valid
        && svg_rep.has_iso_a4_title_block
        && svg_rep.dimension_lines >= 2
        && dxf_rep.valid
        && dxf_rep.line_count >= 28;
    Ok((
        ok,
        format!(
            "floor={:.1}m2 svg_vis={} dxf_lines={} dxf_layers={}",
            built.bom.floor_area_m2,
            svg_rep.visible_lines,
            dxf_rep.line_count,
            dxf_rep.layers.len()
        ),
    ))
}

/// 141: Parametric concrete staircase + landing slabs
pub fn eval_arch_stairs_slab() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = ArchBuildingSpec {
        name: "stairwell".into(),
        walls: vec![],
        openings: vec![],
        slabs: vec![
            ArchSlabSpec {
                id: "LOW".into(),
                footprint: vec![
                    Vec2(-1200.0, 0.0),
                    Vec2(0.0, 0.0),
                    Vec2(0.0, 1200.0),
                    Vec2(-1200.0, 1200.0),
                ],
                thickness_mm: 200.0,
                base_z_mm: -200.0,
                material: "concrete".into(),
            },
            ArchSlabSpec {
                id: "HIGH".into(),
                footprint: vec![
                    Vec2(4480.0, 0.0),
                    Vec2(5680.0, 0.0),
                    Vec2(5680.0, 1200.0),
                    Vec2(4480.0, 1200.0),
                ],
                thickness_mm: 200.0,
                base_z_mm: 2600.0,
                material: "concrete".into(),
            },
        ],
        stairs: vec![ArchStairsSpec {
            id: "FLIGHT1".into(),
            origin: Vec3(0.0, 0.0, 0.0),
            direction_deg: 0.0,
            width_mm: 1200.0,
            total_rise_mm: 2800.0,
            tread_depth_mm: 280.0,
            num_risers: 16,
            waist_thickness_mm: 160.0,
            material: "concrete".into(),
        }],
        roof_trusses: vec![],
        room_labels: vec![],
    };
    let built = build_arch_building(&spec)?;
    let sm = built.stairs_metrics.first();
    // 2*175 + 280 = 630 mm (textbook Blondel ideal!)
    let ok = built.mesh_metrics.watertight
        && sm
            .map(|m| {
                rel_close(m.riser_height_mm, 175.0, 1e-9)
                    && rel_close(m.blondel_mm, 630.0, 1e-9)
                    && m.volume_m3 > 1.0
            })
            .unwrap_or(false)
        && built.bom.total_concrete_volume_m3 > 1.5;
    Ok((
        ok,
        format!(
            "riser={:.1}mm blondel={:.1}mm stairs_vol={:.3}m3 total_conc={:.3}m3",
            sm.map(|m| m.riser_height_mm).unwrap_or(0.0),
            sm.map(|m| m.blondel_mm).unwrap_or(0.0),
            built.bom.stairs_volume_m3,
            built.bom.total_concrete_volume_m3
        ),
    ))
}

/// 142: Gabled king-post & web roof truss array
pub fn eval_arch_roof_truss() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = ArchBuildingSpec {
        name: "gable_roof".into(),
        walls: vec![],
        openings: vec![],
        slabs: vec![],
        stairs: vec![],
        roof_trusses: vec![ArchRoofTrussSpec {
            id: "GABLE_ARRAY".into(),
            origin: Vec3(0.0, 0.0, 3000.0),
            direction_deg: 0.0,
            span_mm: 8000.0,
            ridge_height_mm: 2400.0,
            building_length_mm: 10000.0,
            truss_count: 6,
            chord_width_mm: 60.0,
            chord_depth_mm: 150.0,
            include_webs: true,
            material: "timber".into(),
        }],
        room_labels: vec![],
    };
    let built = build_arch_building(&spec)?;
    // Single truss linear length: bottom 8m + 2 rafters sqrt(4^2+2.4^2)*2 + kingpost 2.4m + 2 webs sqrt(2^2+1.2^2)*2
    let rafter = (4.0_f64.powi(2) + 2.4_f64.powi(2)).sqrt();
    let web = (2.0_f64.powi(2) + 1.2_f64.powi(2)).sqrt();
    let exp_lin_m = 6.0 * (8.0 + 2.0 * rafter + 2.4 + 2.0 * web);
    let exp_vol_m3 = exp_lin_m * 0.06 * 0.15;
    let ok = built.mesh_metrics.watertight
        && built.bom.roof_truss_count == 6
        && rel_close(built.bom.roof_truss_linear_m, exp_lin_m, 1e-6)
        && rel_close(built.bom.roof_truss_volume_m3, exp_vol_m3, 1e-4);
    Ok((
        ok,
        format!(
            "trusses={} linear={:.2}m timber_vol={:.3}m3 watertight={}",
            built.bom.roof_truss_count,
            built.bom.roof_truss_linear_m,
            built.bom.roof_truss_volume_m3,
            built.mesh_metrics.watertight
        ),
    ))
}

/// 143: Complete house BIM exported to GLB, STL, STEP AP242, SVG, DXF, and BOM
pub fn eval_arch_full_house_export() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mut spec = sample_room_spec();
    spec.name = "full_house_bim".into();
    spec.stairs.push(ArchStairsSpec {
        id: "MAIN_STAIR".into(),
        origin: Vec3(600.0, 2600.0, 0.0),
        direction_deg: 0.0,
        width_mm: 950.0,
        total_rise_mm: 2800.0,
        tread_depth_mm: 240.0,
        num_risers: 15,
        waist_thickness_mm: 150.0,
        material: "concrete".into(),
    });
    spec.roof_trusses.push(ArchRoofTrussSpec {
        id: "ROOF".into(),
        origin: Vec3(0.0, 0.0, 2800.0),
        direction_deg: 0.0,
        span_mm: 5000.0,
        ridge_height_mm: 1500.0,
        building_length_mm: 4000.0,
        truss_count: 5,
        chord_width_mm: 50.0,
        chord_depth_mm: 120.0,
        include_webs: true,
        material: "timber".into(),
    });

    let built = build_arch_building(&spec)?;
    let glb = write_glb(&built.mesh, "FULL_HOUSE")?;
    let (_, glb_rep) = read_glb(&glb)?;
    let stl = write_stl_binary(&built.mesh, "FULL_HOUSE")?;
    let stl_mesh = read_stl_auto(&stl)?;
    let step = export_step_ap242(&built.mesh, "FULL_HOUSE")?;
    let svg = export_arch_floorplan_svg(&built, "FULL HOUSE");
    let dxf = export_arch_floorplan_dxf(&built);

    let ok = built.mesh_metrics.watertight
        && glb_rep.valid
        && stl_mesh.triangles.len() == built.mesh.triangles.len()
        && step.contains("AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF")
        && validate_svg_drawing(&svg)?.valid
        && validate_dxf_r12(&dxf)?.valid
        && built.bom.volume_by_material_m3.contains_key("concrete")
        && built.bom.volume_by_material_m3.contains_key("timber");
    Ok((
        ok,
        format!(
            "glb={}B stl={}B step={}B conc={:.3}m3 timber={:.3}m3",
            glb.len(),
            stl.len(),
            step.len(),
            built.bom.total_concrete_volume_m3,
            built.bom.roof_truss_volume_m3
        ),
    ))
}

/// 144: Adversarial Arch BIM validation
pub fn eval_arch_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mut rejected = 0usize;
    let total = 6usize;

    // 1. Empty building
    if build_arch_building(&ArchBuildingSpec {
        name: "empty".into(),
        walls: vec![],
        openings: vec![],
        slabs: vec![],
        stairs: vec![],
        roof_trusses: vec![],
        room_labels: vec![],
    })
    .is_err()
    {
        rejected += 1;
    }

    // 2. Zero-length wall
    if build_arch_building(&ArchBuildingSpec {
        name: "zwall".into(),
        walls: vec![ArchWallSpec {
            id: "W".into(),
            start: Vec2(10.0, 10.0),
            end: Vec2(10.0, 10.0),
            thickness_mm: 200.0,
            height_mm: 2800.0,
            base_z_mm: 0.0,
            material: "concrete".into(),
        }],
        openings: vec![],
        slabs: vec![],
        stairs: vec![],
        roof_trusses: vec![],
        room_labels: vec![],
    })
    .is_err()
    {
        rejected += 1;
    }

    // 3. Opening wider than wall
    if build_arch_building(&ArchBuildingSpec {
        name: "wide_op".into(),
        walls: vec![ArchWallSpec {
            id: "W".into(),
            start: Vec2(0.0, 0.0),
            end: Vec2(1000.0, 0.0),
            thickness_mm: 200.0,
            height_mm: 2800.0,
            base_z_mm: 0.0,
            material: "concrete".into(),
        }],
        openings: vec![ArchOpeningSpec {
            id: "O".into(),
            wall_id: "W".into(),
            kind: ArchOpeningKind::Door,
            offset_mm: 100.0,
            width_mm: 950.0,
            height_mm: 2000.0,
            sill_height_mm: 0.0,
        }],
        slabs: vec![],
        stairs: vec![],
        roof_trusses: vec![],
        room_labels: vec![],
    })
    .is_err()
    {
        rejected += 1;
    }

    // 4. Overlapping openings
    if build_arch_building(&ArchBuildingSpec {
        name: "overlap_op".into(),
        walls: vec![ArchWallSpec {
            id: "W".into(),
            start: Vec2(0.0, 0.0),
            end: Vec2(4000.0, 0.0),
            thickness_mm: 200.0,
            height_mm: 2800.0,
            base_z_mm: 0.0,
            material: "concrete".into(),
        }],
        openings: vec![
            ArchOpeningSpec {
                id: "O1".into(),
                wall_id: "W".into(),
                kind: ArchOpeningKind::Window,
                offset_mm: 500.0,
                width_mm: 1000.0,
                height_mm: 1000.0,
                sill_height_mm: 900.0,
            },
            ArchOpeningSpec {
                id: "O2".into(),
                wall_id: "W".into(),
                kind: ArchOpeningKind::Window,
                offset_mm: 1200.0,
                width_mm: 1000.0,
                height_mm: 1000.0,
                sill_height_mm: 900.0,
            },
        ],
        slabs: vec![],
        stairs: vec![],
        roof_trusses: vec![],
        room_labels: vec![],
    })
    .is_err()
    {
        rejected += 1;
    }

    // 5. Opening taller than wall
    if build_arch_building(&ArchBuildingSpec {
        name: "tall_op".into(),
        walls: vec![ArchWallSpec {
            id: "W".into(),
            start: Vec2(0.0, 0.0),
            end: Vec2(3000.0, 0.0),
            thickness_mm: 200.0,
            height_mm: 2400.0,
            base_z_mm: 0.0,
            material: "concrete".into(),
        }],
        openings: vec![ArchOpeningSpec {
            id: "O".into(),
            wall_id: "W".into(),
            kind: ArchOpeningKind::Window,
            offset_mm: 500.0,
            width_mm: 1000.0,
            height_mm: 1800.0,
            sill_height_mm: 900.0,
        }],
        slabs: vec![],
        stairs: vec![],
        roof_trusses: vec![],
        room_labels: vec![],
    })
    .is_err()
    {
        rejected += 1;
    }

    // 6. Negative stair rise / NaN wall
    if build_arch_building(&ArchBuildingSpec {
        name: "bad_stair".into(),
        walls: vec![],
        openings: vec![],
        slabs: vec![],
        stairs: vec![ArchStairsSpec {
            id: "S".into(),
            origin: Vec3::ZERO,
            direction_deg: 0.0,
            width_mm: 1000.0,
            total_rise_mm: -2000.0,
            tread_depth_mm: 280.0,
            num_risers: 10,
            waist_thickness_mm: 150.0,
            material: "concrete".into(),
        }],
        roof_trusses: vec![],
        room_labels: vec![],
    })
    .is_err()
    {
        rejected += 1;
    }

    Ok((
        rejected == total,
        format!("arch_adversarial_rejected={rejected}/{total}"),
    ))
}

/// 145: ISO IGES 5.3 Lines (110), Circular Arcs (100), Points (116) & iges_to_pad extrusion
pub fn eval_iges_basic_entities() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // Closed D-shaped profile: 3 lines + 1 semicircular arc (R=20)
    let iges = export_iges(&IgesExportSpec {
        product_id: "D_PROFILE".into(),
        author: "freecad-rs".into(),
        entities: vec![
            IgesExportEntity::Point {
                label: "CENTER".into(),
                point: Vec3(40.0, 20.0, 0.0),
                transform_index: None,
            },
            IgesExportEntity::Line {
                label: "BOT".into(),
                start: Vec3(0.0, 0.0, 0.0),
                end: Vec3(40.0, 0.0, 0.0),
                transform_index: None,
            },
            IgesExportEntity::CircularArc {
                label: "ARC".into(),
                zt: 0.0,
                center: Vec2(40.0, 20.0),
                start: Vec2(40.0, 0.0),
                end: Vec2(40.0, 40.0),
                transform_index: None,
            },
            IgesExportEntity::Line {
                label: "TOP".into(),
                start: Vec3(40.0, 40.0, 0.0),
                end: Vec3(0.0, 40.0, 0.0),
                transform_index: None,
            },
            IgesExportEntity::Line {
                label: "LEFT".into(),
                start: Vec3(0.0, 40.0, 0.0),
                end: Vec3(0.0, 0.0, 0.0),
                transform_index: None,
            },
        ],
    })?;
    let doc = parse_iges(&iges)?;
    let exp_perim = 40.0 + 40.0 + 40.0 + PI * 20.0;
    let solid = iges_to_pad(&doc, 10.0, 32)?;
    let m = analyze_mesh(&solid);
    let exp_vol = (40.0 * 40.0 + 0.5 * PI * 20.0 * 20.0) * 10.0;
    let ok = doc.entities.len() == 5
        && rel_close(doc.total_curve_length, exp_perim, 1e-6)
        && m.watertight
        && m.euler_characteristic == 2
        && rel_close(m.volume, exp_vol, 5e-3);
    Ok((
        ok,
        format!(
            "entities={} perim={:.3}mm pad_vol={:.1}mm3 (exp={:.1}) watertight={}",
            doc.entities.len(),
            doc.total_curve_length,
            m.volume,
            exp_vol,
            m.watertight
        ),
    ))
}

/// 146: ISO IGES Type 126 Rational B-Spline Curve evaluation
pub fn eval_iges_nurbs_126() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let r = 25.0;
    let w1 = 2.0_f64.sqrt() * 0.5;
    let iges = export_iges(&IgesExportSpec {
        product_id: "NURBS_QUARTER_ARC".into(),
        author: "freecad-rs".into(),
        entities: vec![IgesExportEntity::NurbsCurve {
            label: "Q_CIRCLE".into(),
            degree: 2,
            knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            weights: vec![1.0, w1, 1.0],
            control_points: vec![Vec3(r, 0.0, 0.0), Vec3(r, r, 0.0), Vec3(0.0, r, 0.0)],
            param_start: 0.0,
            param_end: 1.0,
            transform_index: None,
        }],
    })?;
    let doc = parse_iges(&iges)?;
    let curves = doc.nurbs_curves()?;
    let c = curves.first().ok_or("missing parsed NURBS curve")?;
    let mut max_r_err = 0.0f64;
    for k in 0..=20 {
        let u = (k as f64) / 20.0;
        let pt = c.evaluate(u)?;
        max_r_err = max_r_err.max((pt.norm() - r).abs());
    }
    let exp_len = 0.5 * PI * r;
    let ok =
        curves.len() == 1 && max_r_err < 1e-10 && rel_close(doc.total_curve_length, exp_len, 1e-3);
    Ok((
        ok,
        format!(
            "nurbs_r_err={max_r_err:.2e} arc_len={:.4} (exact={:.4})",
            doc.total_curve_length, exp_len
        ),
    ))
}

/// 147: ISO IGES Type 124 Chained Affine Transformation Matrices
pub fn eval_iges_transform_124() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // Inner transform M1: translate (+10, 0, 0)
    let m1 = IgesTransformMatrix {
        r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        t: [10.0, 0.0, 0.0],
    };
    // Outer transform M2: rotate +90 deg around Z and translate (0, 50, 5)
    let m2 = IgesTransformMatrix {
        r: [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
        t: [0.0, 50.0, 5.0],
    };
    // Local point (5, 2, 0) -> M1 -> (15, 2, 0) -> M2 -> (-2, 65, 5)
    let iges = export_iges(&IgesExportSpec {
        product_id: "CHAINED_124".into(),
        author: "freecad-rs".into(),
        entities: vec![
            IgesExportEntity::Transform {
                label: "M2_OUTER".into(),
                matrix: m2,
                parent_transform_index: None,
            },
            IgesExportEntity::Transform {
                label: "M1_INNER".into(),
                matrix: m1,
                parent_transform_index: Some(0),
            },
            IgesExportEntity::Point {
                label: "PT".into(),
                point: Vec3(5.0, 2.0, 0.0),
                transform_index: Some(1),
            },
            IgesExportEntity::Line {
                label: "LN".into(),
                start: Vec3(0.0, 0.0, 0.0),
                end: Vec3(10.0, 0.0, 0.0),
                transform_index: Some(1),
            },
        ],
    })?;
    let doc = parse_iges(&iges)?;
    let pt_world = doc.entities.iter().find_map(|e| match e {
        IgesEntity::Point { world, .. } => Some(*world),
        _ => None,
    });
    let ln_world = doc.entities.iter().find_map(|e| match e {
        IgesEntity::Line {
            world_start,
            world_end,
            ..
        } => Some((*world_start, *world_end)),
        _ => None,
    });
    // Line (0,0,0)->(10,0,0) -> M1 -> (10,0,0)->(20,0,0) -> M2 -> (0,60,5)->(0,70,5)
    let ok = pt_world
        .map(|p| {
            (p.0 - (-2.0)).abs() < 1e-9 && (p.1 - 65.0).abs() < 1e-9 && (p.2 - 5.0).abs() < 1e-9
        })
        .unwrap_or(false)
        && ln_world
            .map(|(s, e)| {
                s.dist(Vec3(0.0, 60.0, 5.0)) < 1e-9 && e.dist(Vec3(0.0, 70.0, 5.0)) < 1e-9
            })
            .unwrap_or(false);
    Ok((ok, format!("world_pt={pt_world:?}")))
}

/// 148: IGES 5-Entity Round-Trip Conservation
pub fn eval_iges_roundtrip() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let rot45 = (PI / 4.0).cos();
    let xform = IgesTransformMatrix {
        r: [[rot45, -rot45, 0.0], [rot45, rot45, 0.0], [0.0, 0.0, 1.0]],
        t: [100.0, -50.0, 25.0],
    };
    let spec = IgesExportSpec {
        product_id: "ALL_5_TYPES".into(),
        author: "freecad-rs".into(),
        entities: vec![
            IgesExportEntity::Transform {
                label: "T1".into(),
                matrix: xform,
                parent_transform_index: None,
            },
            IgesExportEntity::Point {
                label: "P1".into(),
                point: Vec3(10.0, 0.0, 0.0),
                transform_index: Some(0),
            },
            IgesExportEntity::Line {
                label: "L1".into(),
                start: Vec3(0.0, 0.0, 0.0),
                end: Vec3(30.0, 40.0, 0.0),
                transform_index: Some(0),
            },
            IgesExportEntity::CircularArc {
                label: "A1".into(),
                zt: 0.0,
                center: Vec2(0.0, 0.0),
                start: Vec2(10.0, 0.0),
                end: Vec2(-10.0, 0.0),
                transform_index: Some(0),
            },
            IgesExportEntity::NurbsCurve {
                label: "N1".into(),
                degree: 3,
                knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                weights: vec![1.0, 1.0, 1.0, 1.0],
                control_points: vec![
                    Vec3(0.0, 0.0, 0.0),
                    Vec3(10.0, 15.0, 0.0),
                    Vec3(25.0, 15.0, 0.0),
                    Vec3(35.0, 0.0, 0.0),
                ],
                param_start: 0.0,
                param_end: 1.0,
                transform_index: Some(0),
            },
        ],
    };
    let text1 = export_iges(&spec)?;
    let doc1 = parse_iges(&text1)?;
    // Verify exact preservation of entity counts and curve lengths across second export
    let text2 = export_iges(&spec)?;
    let doc2 = parse_iges(&text2)?;
    let ok = text1 == text2
        && doc1 == doc2
        && doc1.entities.len() == 5
        && doc1.entity_type_counts.get(&100) == Some(&1)
        && doc1.entity_type_counts.get(&110) == Some(&1)
        && doc1.entity_type_counts.get(&116) == Some(&1)
        && doc1.entity_type_counts.get(&124) == Some(&1)
        && doc1.entity_type_counts.get(&126) == Some(&1);
    Ok((
        ok,
        format!(
            "deterministic={} types=5 total_len={:.4}mm sections={:?}",
            text1 == text2,
            doc1.total_curve_length,
            doc1.section_counts
        ),
    ))
}

/// 149: Adversarial IGES security: Type 124 cycles, dangling pointers, mismatched T counts, truncated lines
pub fn eval_iges_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mut rejected = 0usize;
    let total = 6usize;

    // 1. Type 124 transformation reference cycle (DE 1 -> DE 3 -> DE 1)
    let cyclic = export_iges(&IgesExportSpec {
        product_id: "CYCLE".into(),
        author: "sec".into(),
        entities: vec![
            IgesExportEntity::Transform {
                label: "M1".into(),
                matrix: IgesTransformMatrix::identity(),
                parent_transform_index: Some(1),
            },
            IgesExportEntity::Transform {
                label: "M2".into(),
                matrix: IgesTransformMatrix::identity(),
                parent_transform_index: Some(0),
            },
        ],
    })?;
    if matches!(parse_iges(&cyclic), Err(CadError::CycleDetected(_))) {
        rejected += 1;
    }

    // 2. Dangling Type 124 transform pointer
    let dangling = export_iges(&IgesExportSpec {
        product_id: "DANGLE".into(),
        author: "sec".into(),
        entities: vec![IgesExportEntity::Point {
            label: "P".into(),
            point: Vec3::ZERO,
            transform_index: Some(99),
        }],
    })?;
    if parse_iges(&dangling).is_err() {
        rejected += 1;
    }

    // 3. Mismatched Terminate section count
    let valid_iges = export_iges(&IgesExportSpec {
        product_id: "OK".into(),
        author: "sec".into(),
        entities: vec![IgesExportEntity::Point {
            label: "P".into(),
            point: Vec3(1.0, 2.0, 3.0),
            transform_index: None,
        }],
    })?;
    let bad_t = valid_iges.replace("P      1", "P      9");
    if parse_iges(&bad_t).is_err() {
        rejected += 1;
    }

    // 4. Truncated line (< 80 cols)
    if parse_iges("SHORT LINE S1\n").is_err() {
        rejected += 1;
    }

    // 5. Singular Type 124 matrix (det = 0)
    let singular_124 = export_iges(&IgesExportSpec {
        product_id: "SING".into(),
        author: "sec".into(),
        entities: vec![IgesExportEntity::Transform {
            label: "ZERO".into(),
            matrix: IgesTransformMatrix {
                r: [[0.0; 3]; 3],
                t: [0.0; 3],
            },
            parent_transform_index: None,
        }],
    })?;
    if parse_iges(&singular_124).is_err() {
        rejected += 1;
    }

    // 6. NaN float inside IGES Parameter Data
    let nan_iges = valid_iges.replace("1.000000000000", "NaN           ");
    if parse_iges(&nan_iges).is_err() {
        rejected += 1;
    }

    Ok((
        rejected == total,
        format!("iges_adversarial_rejected={rejected}/{total}"),
    ))
}

/// 150: E2E Arch BIM House Roof Truss -> Direct 2D FEA Equilibrium & Euler Buckling Verification
pub fn eval_e2e_arch_truss_to_fea() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let roof = ArchRoofTrussSpec {
        id: "TIMBER_TRUSS_8M".into(),
        origin: Vec3(0.0, 0.0, 2800.0),
        direction_deg: 0.0,
        span_mm: 8000.0,
        ridge_height_mm: 2200.0,
        building_length_mm: 10000.0,
        truss_count: 6,
        chord_width_mm: 60.0,
        chord_depth_mm: 160.0,
        include_webs: true,
        material: "timber".into(),
    };
    let mut bspec = sample_room_spec();
    bspec.roof_trusses.push(roof.clone());
    let built = build_arch_building(&bspec)?;

    // Convert parametric Arch roof truss directly into FEA model (C24 spruce timber: E=11,000 MPa, f_c=21 MPa, 18 kN snow+dead load)
    let fea_spec = roof.to_fea_model(11_000.0, 21.0, 18_000.0)?;
    let fea_sol = solve_fea_model(&fea_spec)?;

    let ok = built.mesh_metrics.watertight
        && fea_sol.equilibrium.satisfied
        && fea_sol
            .min_yield_safety_factor
            .map(|sf| sf > 2.0)
            .unwrap_or(false)
        && fea_sol
            .min_buckling_safety_factor
            .map(|sf| sf > 1.5)
            .unwrap_or(false)
        && fea_sol.max_displacement > 0.0
        && fea_sol.max_displacement < 25.0;
    Ok((
        ok,
        format!(
            "truss_disp={:.3}mm yield_SF={:.2} buck_SF={:.2} eq={}",
            fea_sol.max_displacement,
            fea_sol.min_yield_safety_factor.unwrap_or(0.0),
            fea_sol.min_buckling_safety_factor.unwrap_or(0.0),
            fea_sol.equilibrium.satisfied
        ),
    ))
}

/// 151: E2E Arch BIM House -> 1D Composite Wall Heat Loss + 2D Thermal Bridge + IGES Floorplan Round-Trip
pub fn eval_e2e_arch_thermal_iges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let built = build_arch_building(&sample_room_spec())?;

    // 1. Feed exact BIM net_wall_area_m2 into 1D composite wall thermal heat-loss model
    let heat = solve_composite_wall(&CompositeWallSpec {
        name: "house_envelope".into(),
        area_m2: built.bom.net_wall_area_m2,
        t_hot_c: 20.0,
        t_cold_c: -5.0,
        h_hot_w_m2k: Some(8.0),
        h_cold_w_m2k: Some(25.0),
        layers: vec![
            WallLayerSpec {
                name: "concrete_core".into(),
                thickness_m: 0.20,
                conductivity_w_mk: 1.4,
                parallel_conductivity_w_mk: None,
                parallel_area_fraction: None,
            },
            WallLayerSpec {
                name: "eps_insulation".into(),
                thickness_m: 0.12,
                conductivity_w_mk: 0.036,
                parallel_conductivity_w_mk: None,
                parallel_area_fraction: None,
            },
        ],
    })?;

    // 2. 2D thermal cross-section verification on wall corner
    let grid = solve_thermal_2d_grid(&ThermalGrid2DSpec {
        name: "wall_section_2d".into(),
        width_m: 0.32,
        height_m: 0.50,
        thickness_m: 1.0,
        nx: 17,
        ny: 11,
        conductivity_w_mk: 0.15,
        heat_generation_w_m3: 0.0,
        left: ThermalBoundary2D::Convective {
            h_w_m2k: 8.0,
            t_ambient_c: 20.0,
        },
        right: ThermalBoundary2D::Convective {
            h_w_m2k: 25.0,
            t_ambient_c: -5.0,
        },
        bottom: ThermalBoundary2D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
        top: ThermalBoundary2D::NeumannFlux {
            heat_flux_w_m2: 0.0,
        },
    })?;

    // 3. Export Arch wall centerlines to ISO IGES 5.3 & re-import verifying exact perimeter conservation
    let iges_entities: Vec<IgesExportEntity> = built
        .wall_plans
        .iter()
        .map(|wp| IgesExportEntity::Line {
            label: wp.id.clone(),
            start: Vec3(wp.start.0, wp.start.1, 0.0),
            end: Vec3(wp.end.0, wp.end.1, 0.0),
            transform_index: None,
        })
        .collect();
    let iges_txt = export_iges(&IgesExportSpec {
        product_id: "HOUSE_PLAN".into(),
        author: "freecad-rs".into(),
        entities: iges_entities,
    })?;
    let iges_doc = parse_iges(&iges_txt)?;
    let exp_perim_mm: f64 = built.wall_plans.iter().map(|w| w.length_mm).sum();

    let ok = built.mesh_metrics.watertight
        && heat.heat_rate_w > 100.0
        && heat.u_value_w_m2k < 0.35
        && grid.energy_balance_residual_w < 1e-8
        && rel_close(iges_doc.total_curve_length, exp_perim_mm, 1e-8);
    Ok((
        ok,
        format!(
            "wall_Q={:.1}W U={:.3}W/m2K 2d_res={:.2e}W iges_perim={:.0}mm",
            heat.heat_rate_w,
            heat.u_value_w_m2k,
            grid.energy_balance_residual_w,
            iges_doc.total_curve_length
        ),
    ))
}

/// 152: Pass-8 Full Engineering Benchmark
pub fn eval_bench_pass8_pipeline() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let (ok1, _) = eval_fea_pratt_bridge()?;
    let (ok2, _) = eval_fea_3d_tripod()?;
    let (ok3, _) = eval_thermal_2d_laplace()?;
    let (ok4, _) = eval_arch_full_house_export()?;
    let (ok5, _) = eval_iges_roundtrip()?;
    let ok = ok1 && ok2 && ok3 && ok4 && ok5;
    Ok((
        ok,
        format!("pratt={ok1} tripod3d={ok2} laplace2d={ok3} bim_house={ok4} iges_rt={ok5}"),
    ))
}

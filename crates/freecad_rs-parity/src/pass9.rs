use freecad_rs_core::{
    analytical_beam_natural_frequencies, analyze_mesh, build_sheet_metal,
    colebrook_white_friction_factor, export_bom_json, export_flat_pattern_dxf, export_nest_dxf,
    export_nest_svg, export_step_ap242, import_dxf_2d, make_box, nest_parts, read_glb,
    solve_beam_modal, solve_cylindrical_pipe, solve_fea_modal, solve_fea_model,
    solve_modal_matrices, solve_pipe_network, solve_pipe_run, solve_spring_mass_modal,
    translate_mesh, validate_dxf_r12, write_glb, Assembly, BaseWall, BeamLumpedMass,
    BeamMassFormulation, BeamModalBoundary, BeamModalSpec, CadError, CylindricalPipeSpec,
    DxfImportOptions, FeaAnalysisType, FeaElement, FeaModalSpec, FeaModelSpec, FeaNodalLoad,
    FeaNodalMass, FeaNode, FeaSupport, FlangeSpec, FlowRegime, FluidPreset, FluidProperties,
    NestHeuristic, NestJobSpec, NestPartSpec, PipeBranchSpec, PipeFittingKind, PipeFittingSpec,
    PipeLayerSpec, PipeMaterial, PipeNetworkSpec, PipeNetworkTopology, PipeRunSpec, RotationPolicy,
    SheetMetalPart, SpringConnection, SpringMassModalSpec, StockSheetPreset, StockSheetSpec,
    Transform3D, Vec2, Vec3, WallEdge,
};
use std::collections::BTreeMap;
use std::f64::consts::PI;

fn rel_close(actual: f64, expected: f64, rel_tol: f64) -> bool {
    let denom = expected.abs().max(1e-12);
    (actual - expected).abs() <= rel_tol * denom
}

/// 153: 1-DOF and 2-DOF symmetric spring-mass chain exact frequencies & mode shapes
pub fn eval_modal_sdof_2dof_exact() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // 1-DOF: m = 2 kg, k = 800 N/m -> omega = 20 rad/s, f = 10/pi Hz
    let sdof = SpringMassModalSpec {
        name: "sdof_exact".into(),
        masses: vec![2.0],
        springs: vec![SpringConnection {
            dof_a: 0,
            dof_b: None,
            stiffness: 800.0,
        }],
        max_modes: None,
    };
    let r1 = solve_spring_mass_modal(&sdof)?;
    let exp_f1 = 20.0 / (2.0 * PI);
    let ok1 = r1.modes.len() == 1
        && rel_close(r1.modes[0].frequency_hz, exp_f1, 1e-12)
        && r1.max_mass_orthogonality_error < 1e-12;

    // 2-DOF symmetric k-m-k-m-k: k = 1000, m = 4 -> omega_1^2 = k/m = 250, omega_2^2 = 3k/m = 750
    let dof2 = SpringMassModalSpec {
        name: "two_dof_sym".into(),
        masses: vec![4.0, 4.0],
        springs: vec![
            SpringConnection {
                dof_a: 0,
                dof_b: None,
                stiffness: 1000.0,
            },
            SpringConnection {
                dof_a: 0,
                dof_b: Some(1),
                stiffness: 1000.0,
            },
            SpringConnection {
                dof_a: 1,
                dof_b: None,
                stiffness: 1000.0,
            },
        ],
        max_modes: None,
    };
    let r2 = solve_spring_mass_modal(&dof2)?;
    let exp_w1 = (250.0_f64).sqrt();
    let exp_w2 = (750.0_f64).sqrt();
    let shape1_sym =
        (r2.modes[0].unit_peak_shape[0] - r2.modes[0].unit_peak_shape[1]).abs() < 1e-11;
    let shape2_anti =
        (r2.modes[1].unit_peak_shape[0] + r2.modes[1].unit_peak_shape[1]).abs() < 1e-11;
    let ok2 = r2.modes.len() == 2
        && rel_close(r2.modes[0].omega_rad_s, exp_w1, 1e-12)
        && rel_close(r2.modes[1].omega_rad_s, exp_w2, 1e-12)
        && shape1_sym
        && shape2_anti
        && r2.max_mass_orthogonality_error < 1e-12
        && r2.max_eigen_residual < 1e-12;

    Ok((
        ok1 && ok2,
        format!(
            "sdof_f={:.4}Hz 2dof_w=[{:.4},{:.4}] M_orth={:.2e}",
            r1.modes[0].frequency_hz,
            r2.modes[0].omega_rad_s,
            r2.modes[1].omega_rad_s,
            r2.max_mass_orthogonality_error
        ),
    ))
}

/// 154: 5-DOF non-uniform spring-mass chain orthogonality & effective modal mass conservation
pub fn eval_modal_5dof_chain_orthogonality() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let masses = vec![1.5, 2.0, 3.5, 2.5, 1.0];
    let total_mass: f64 = masses.iter().sum();
    let spec = SpringMassModalSpec {
        name: "five_dof_chain".into(),
        masses,
        springs: vec![
            SpringConnection {
                dof_a: 0,
                dof_b: None,
                stiffness: 4000.0,
            },
            SpringConnection {
                dof_a: 0,
                dof_b: Some(1),
                stiffness: 3200.0,
            },
            SpringConnection {
                dof_a: 1,
                dof_b: Some(2),
                stiffness: 2800.0,
            },
            SpringConnection {
                dof_a: 2,
                dof_b: Some(3),
                stiffness: 2500.0,
            },
            SpringConnection {
                dof_a: 3,
                dof_b: Some(4),
                stiffness: 1800.0,
            },
            SpringConnection {
                dof_a: 4,
                dof_b: None,
                stiffness: 1200.0,
            },
        ],
        max_modes: None,
    };
    let rep = solve_spring_mass_modal(&spec)?;
    let eff_sum: f64 = rep
        .modes
        .iter()
        .filter_map(|m| m.effective_modal_mass)
        .sum();
    let monotonic = rep
        .modes
        .windows(2)
        .all(|w| w[0].frequency_hz < w[1].frequency_hz);
    let ok = rep.modes.len() == 5
        && monotonic
        && rep.max_eigen_residual < 1e-12
        && rep.max_mass_orthogonality_error < 1e-12
        && rep.max_stiffness_orthogonality_error < 1e-11
        && rel_close(eff_sum, total_mass, 1e-11);
    Ok((
        ok,
        format!(
            "f=[{:.2}..{:.2}]Hz eff_m={eff_sum:.4}/{total_mass:.4}kg M_orth={:.2e}",
            rep.modes[0].frequency_hz, rep.modes[4].frequency_hz, rep.max_mass_orthogonality_error
        ),
    ))
}

/// 155: Steel Euler-Bernoulli cantilever beam matched to closed-form analytical natural frequencies
pub fn eval_modal_cantilever_analytical() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // 1.0 m steel bar: b = 40 mm, h = 20 mm -> A = 8e-4 m^2, I = b*h^3/12 = 2.6667e-8 m^4
    let b = 0.04_f64;
    let h = 0.02_f64;
    let spec = BeamModalSpec {
        name: "steel_cantilever".into(),
        boundary: BeamModalBoundary::Cantilever,
        length_m: 1.0,
        youngs_modulus_pa: 210e9,
        moment_of_inertia_m4: b * h.powi(3) / 12.0,
        density_kg_m3: 7850.0,
        area_m2: b * h,
        num_elements: 16,
        mass_formulation: BeamMassFormulation::Consistent,
        lumped_masses: vec![],
        max_modes: Some(5),
    };
    let rep = solve_beam_modal(&spec)?;
    let anal = analytical_beam_natural_frequencies(
        BeamModalBoundary::Cantilever,
        spec.length_m,
        spec.youngs_modulus_pa,
        spec.moment_of_inertia_m4,
        spec.density_kg_m3,
        spec.area_m2,
        3,
    )?;
    let e1 = (rep.modes[0].frequency_hz - anal[0]).abs() / anal[0];
    let e2 = (rep.modes[1].frequency_hz - anal[1]).abs() / anal[1];
    let e3 = (rep.modes[2].frequency_hz - anal[2]).abs() / anal[2];
    let ok = e1 < 1e-4
        && e2 < 5e-4
        && e3 < 2e-3
        && rep.max_eigen_residual < 1e-10
        && rep.max_mass_orthogonality_error < 1e-10;
    Ok((
        ok,
        format!(
            "f1={:.3}Hz(ref {:.3}, err={:.2e}) f2={:.2}Hz(err={:.2e}) f3={:.2}Hz(err={:.2e})",
            rep.modes[0].frequency_hz,
            anal[0],
            e1,
            rep.modes[1].frequency_hz,
            e2,
            rep.modes[2].frequency_hz,
            e3
        ),
    ))
}

/// 156: Aluminum simply-supported beam exact 1 : 4 : 9 harmonic series
pub fn eval_modal_simply_supported_harmonics() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    let spec = BeamModalSpec {
        name: "al_simply_supported".into(),
        boundary: BeamModalBoundary::SimplySupported,
        length_m: 2.0,
        youngs_modulus_pa: 68.9e9,
        moment_of_inertia_m4: 1.25e-7,
        density_kg_m3: 2700.0,
        area_m2: 1.5e-3,
        num_elements: 20,
        mass_formulation: BeamMassFormulation::Consistent,
        lumped_masses: vec![],
        max_modes: Some(4),
    };
    let rep = solve_beam_modal(&spec)?;
    let r21 = rep.modes[1].frequency_hz / rep.modes[0].frequency_hz;
    let r31 = rep.modes[2].frequency_hz / rep.modes[0].frequency_hz;
    let max_err = rep.max_analytical_rel_error.unwrap_or(1.0);
    let ok = rel_close(r21, 4.0, 1e-3)
        && rel_close(r31, 9.0, 2e-3)
        && max_err < 1.5e-3
        && rep.max_mass_orthogonality_error < 1e-11;
    Ok((
        ok,
        format!(
            "f1={:.3}Hz ratio=[1 : {r21:.4} : {r31:.4}] max_anal_err={max_err:.2e}",
            rep.modes[0].frequency_hz
        ),
    ))
}

/// 157: Clamped-clamped & fixed-pinned beams + support stiffness ordering
pub fn eval_modal_fixed_fixed_pinned() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let make = |name: &str, bc: BeamModalBoundary| BeamModalSpec {
        name: name.into(),
        boundary: bc,
        length_m: 1.5,
        youngs_modulus_pa: 200e9,
        moment_of_inertia_m4: 8.333_333_333e-8,
        density_kg_m3: 7850.0,
        area_m2: 1.0e-3,
        num_elements: 16,
        mass_formulation: BeamMassFormulation::Consistent,
        lumped_masses: vec![],
        max_modes: Some(3),
    };
    let r_cant = solve_beam_modal(&make("cant", BeamModalBoundary::Cantilever))?;
    let r_ss = solve_beam_modal(&make("ss", BeamModalBoundary::SimplySupported))?;
    let r_fp = solve_beam_modal(&make("fp", BeamModalBoundary::FixedPinned))?;
    let r_ff = solve_beam_modal(&make("ff", BeamModalBoundary::FixedFixed))?;

    let ordering = r_cant.modes[0].frequency_hz < r_ss.modes[0].frequency_hz
        && r_ss.modes[0].frequency_hz < r_fp.modes[0].frequency_hz
        && r_fp.modes[0].frequency_hz < r_ff.modes[0].frequency_hz;
    let err_fp = r_fp.max_analytical_rel_error.unwrap_or(1.0);
    let err_ff = r_ff.max_analytical_rel_error.unwrap_or(1.0);
    let ok = ordering && err_fp < 2e-3 && err_ff < 2.5e-3;
    Ok((
        ok,
        format!(
            "f1: cant={:.2} < ss={:.2} < fp={:.2} < ff={:.2} Hz (err_ff={err_ff:.2e})",
            r_cant.modes[0].frequency_hz,
            r_ss.modes[0].frequency_hz,
            r_fp.modes[0].frequency_hz,
            r_ff.modes[0].frequency_hz
        ),
    ))
}

/// 158: Free-free beam 2 zero-frequency rigid-body modes + flexible bending modes
pub fn eval_modal_free_free_rigid_modes() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = BeamModalSpec {
        name: "free_free_beam".into(),
        boundary: BeamModalBoundary::FreeFree,
        length_m: 1.2,
        youngs_modulus_pa: 210e9,
        moment_of_inertia_m4: 4.0e-8,
        density_kg_m3: 7850.0,
        area_m2: 6.0e-4,
        num_elements: 16,
        mass_formulation: BeamMassFormulation::Consistent,
        lumped_masses: vec![],
        max_modes: Some(5),
    };
    let rep = solve_beam_modal(&spec)?;
    let rigid_count = rep.modes.iter().filter(|m| m.is_rigid_body).count();
    let err = rep.max_analytical_rel_error.unwrap_or(1.0);
    let ok = rigid_count == 2
        && rep.modes[0].frequency_hz == 0.0
        && rep.modes[1].frequency_hz == 0.0
        && rep.modes[2].frequency_hz > 10.0
        && err < 2e-3
        && rep.max_mass_orthogonality_error < 1e-11;
    Ok((
        ok,
        format!(
            "rigid={rigid_count} flex_f1={:.2}Hz flex_f2={:.2}Hz anal_err={err:.2e}",
            rep.modes[2].frequency_hz, rep.modes[3].frequency_hz
        ),
    ))
}

/// 159: Cantilever beam with tip lumped mass vs Rayleigh-Dunkerley formula
pub fn eval_modal_cantilever_tip_mass() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let e = 200e9;
    let i_m4 = 5.0e-8;
    let rho = 7850.0;
    let a = 8.0e-4;
    let l = 1.0;
    let m_beam = rho * a * l;
    let m_tip = 25.0; // heavy tip mass

    let bare = solve_beam_modal(&BeamModalSpec {
        name: "bare".into(),
        boundary: BeamModalBoundary::Cantilever,
        length_m: l,
        youngs_modulus_pa: e,
        moment_of_inertia_m4: i_m4,
        density_kg_m3: rho,
        area_m2: a,
        num_elements: 16,
        mass_formulation: BeamMassFormulation::Consistent,
        lumped_masses: vec![],
        max_modes: Some(3),
    })?;

    let loaded = solve_beam_modal(&BeamModalSpec {
        name: "tip_loaded".into(),
        boundary: BeamModalBoundary::Cantilever,
        length_m: l,
        youngs_modulus_pa: e,
        moment_of_inertia_m4: i_m4,
        density_kg_m3: rho,
        area_m2: a,
        num_elements: 16,
        mass_formulation: BeamMassFormulation::Consistent,
        lumped_masses: vec![BeamLumpedMass {
            position_m: l,
            mass_kg: m_tip,
            rotary_inertia_kg_m2: 0.0,
        }],
        max_modes: Some(3),
    })?;

    // Rayleigh-Dunkerley approximation for cantilever with tip mass:
    // f1 ≈ (1 / 2pi) * sqrt(3 E I / ((M_tip + 0.2357 * m_beam) * L^3))
    let f1_rayleigh =
        (3.0 * e * i_m4 / ((m_tip + 0.2357 * m_beam) * l.powi(3))).sqrt() / (2.0 * PI);
    let f1_num = loaded.modes[0].frequency_hz;
    let ok = f1_num < bare.modes[0].frequency_hz
        && rel_close(f1_num, f1_rayleigh, 1e-2)
        && loaded.max_mass_orthogonality_error < 1e-11;
    Ok((
        ok,
        format!(
            "bare_f1={:.2}Hz loaded_f1={f1_num:.3}Hz rayleigh={f1_rayleigh:.3}Hz",
            bare.modes[0].frequency_hz
        ),
    ))
}

/// 160: Direct FEA modal analysis on 2D portal frame (mm/MPa scaled to SI) and 3D tripod truss
pub fn eval_modal_fea_frame_and_truss() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // 2D portal frame in mm & MPa
    let frame_model = FeaModelSpec {
        name: "portal_frame_2d".into(),
        analysis_type: FeaAnalysisType::Frame2D,
        nodes: vec![
            FeaNode {
                id: "N0".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FeaNode {
                id: "N1".into(),
                position: Vec3(0.0, 2000.0, 0.0),
            },
            FeaNode {
                id: "N2".into(),
                position: Vec3(3000.0, 2000.0, 0.0),
            },
            FeaNode {
                id: "N3".into(),
                position: Vec3(3000.0, 0.0, 0.0),
            },
        ],
        elements: vec![
            FeaElement {
                id: "COL_L".into(),
                start_node: "N0".into(),
                end_node: "N1".into(),
                youngs_modulus: 200_000.0,
                area: 2500.0,
                shear_modulus: None,
                moment_of_inertia_z: Some(2.0e6),
                moment_of_inertia_y: None,
                torsional_constant_j: None,
                section_modulus_z: Some(4.0e4),
                section_modulus_y: None,
                yield_strength: Some(250.0),
                buckling_k_factor: 1.0,
            },
            FeaElement {
                id: "BEAM_T".into(),
                start_node: "N1".into(),
                end_node: "N2".into(),
                youngs_modulus: 200_000.0,
                area: 2500.0,
                shear_modulus: None,
                moment_of_inertia_z: Some(2.0e6),
                moment_of_inertia_y: None,
                torsional_constant_j: None,
                section_modulus_z: Some(4.0e4),
                section_modulus_y: None,
                yield_strength: Some(250.0),
                buckling_k_factor: 1.0,
            },
            FeaElement {
                id: "COL_R".into(),
                start_node: "N2".into(),
                end_node: "N3".into(),
                youngs_modulus: 200_000.0,
                area: 2500.0,
                shear_modulus: None,
                moment_of_inertia_z: Some(2.0e6),
                moment_of_inertia_y: None,
                torsional_constant_j: None,
                section_modulus_z: Some(4.0e4),
                section_modulus_y: None,
                yield_strength: Some(250.0),
                buckling_k_factor: 1.0,
            },
        ],
        supports: vec![FeaSupport::fixed_all("N0"), FeaSupport::fixed_all("N3")],
        loads: vec![],
    };
    let fm = solve_fea_modal(&FeaModalSpec {
        model: frame_model,
        default_density_kg_m3: 7850.0,
        element_densities_kg_m3: BTreeMap::new(),
        length_to_meters: 1e-3,
        stress_to_pascals: 1e6,
        nodal_masses: vec![
            FeaNodalMass {
                node_id: "N1".into(),
                mass_kg: 150.0,
                rotary_inertia_kg_m2: 0.0,
            },
            FeaNodalMass {
                node_id: "N2".into(),
                mass_kg: 150.0,
                rotary_inertia_kg_m2: 0.0,
            },
        ],
        max_modes: Some(4),
    })?;

    // 3D space tripod truss
    let truss_model = FeaModelSpec {
        name: "tripod_3d".into(),
        analysis_type: FeaAnalysisType::Truss3D,
        nodes: vec![
            FeaNode {
                id: "A".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FeaNode {
                id: "B".into(),
                position: Vec3(2.0, 0.0, 0.0),
            },
            FeaNode {
                id: "C".into(),
                position: Vec3(1.0, 1.732, 0.0),
            },
            FeaNode {
                id: "APEX".into(),
                position: Vec3(1.0, 0.577, 2.0),
            },
        ],
        elements: vec![
            FeaElement {
                id: "L1".into(),
                start_node: "A".into(),
                end_node: "APEX".into(),
                youngs_modulus: 200e9,
                area: 1.0e-3,
                shear_modulus: None,
                moment_of_inertia_z: None,
                moment_of_inertia_y: None,
                torsional_constant_j: None,
                section_modulus_z: None,
                section_modulus_y: None,
                yield_strength: None,
                buckling_k_factor: 1.0,
            },
            FeaElement {
                id: "L2".into(),
                start_node: "B".into(),
                end_node: "APEX".into(),
                youngs_modulus: 200e9,
                area: 1.0e-3,
                shear_modulus: None,
                moment_of_inertia_z: None,
                moment_of_inertia_y: None,
                torsional_constant_j: None,
                section_modulus_z: None,
                section_modulus_y: None,
                yield_strength: None,
                buckling_k_factor: 1.0,
            },
            FeaElement {
                id: "L3".into(),
                start_node: "C".into(),
                end_node: "APEX".into(),
                youngs_modulus: 200e9,
                area: 1.0e-3,
                shear_modulus: None,
                moment_of_inertia_z: None,
                moment_of_inertia_y: None,
                torsional_constant_j: None,
                section_modulus_z: None,
                section_modulus_y: None,
                yield_strength: None,
                buckling_k_factor: 1.0,
            },
        ],
        supports: vec![
            FeaSupport::pin_3d("A"),
            FeaSupport::pin_3d("B"),
            FeaSupport::pin_3d("C"),
        ],
        loads: vec![],
    };
    let tm = solve_fea_modal(&FeaModalSpec {
        model: truss_model,
        default_density_kg_m3: 7850.0,
        element_densities_kg_m3: BTreeMap::new(),
        length_to_meters: 1.0,
        stress_to_pascals: 1.0,
        nodal_masses: vec![FeaNodalMass {
            node_id: "APEX".into(),
            mass_kg: 100.0,
            rotary_inertia_kg_m2: 0.0,
        }],
        max_modes: Some(3),
    })?;

    let ok = fm.active_dofs == 6
        && fm.modes[0].frequency_hz > 1.0
        && fm.max_mass_orthogonality_error < 1e-11
        && fm.max_eigen_residual < 1e-11
        && tm.active_dofs == 3
        && tm.modes[0].frequency_hz > 10.0
        && tm.max_mass_orthogonality_error < 1e-11;
    Ok((
        ok,
        format!(
            "frame_f1={:.2}Hz tripod_f1={:.2}Hz orth={:.2e}",
            fm.modes[0].frequency_hz, tm.modes[0].frequency_hz, fm.max_mass_orthogonality_error
        ),
    ))
}

/// 161: Laminar Hagen-Poiseuille SAE 30 oil flow exact f = 64/Re & watertight hollow pipe
pub fn eval_piping_laminar_poiseuille() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let fluid = FluidProperties::from_preset(FluidPreset::OilSae30);
    let d = 0.05;
    let l = 20.0;
    let q = 0.002;
    let spec = PipeRunSpec {
        name: "oil_laminar_line".into(),
        fluid: fluid.clone(),
        flow_rate_m3_s: q,
        inner_diameter_m: d,
        wall_thickness_m: 0.004,
        roughness_m: PipeMaterial::CommercialSteel.roughness_m(),
        waypoints: vec![Vec3(0.0, 0.0, 0.0), Vec3(l, 0.0, 0.0)],
        fittings: vec![],
        auto_detect_elbows: false,
        bend_radius_ratio: 1.5,
        pump_efficiency: 0.80,
        gravity_m_s2: 9.80665,
        circular_segments: 24,
        elbow_arc_segments: 8,
        hollow_mesh: true,
    };
    let res = solve_pipe_run(&spec)?;
    let rep = &res.report;
    // Exact Hagen-Poiseuille pressure drop: dP = 128 * mu * L * Q / (pi * D^4)
    let dp_hp = 128.0 * fluid.dynamic_viscosity_pa_s * l * q / (PI * d.powi(4));
    let exp_f = 64.0 / rep.reynolds_number;
    let ok = rep.flow_regime == FlowRegime::Laminar
        && rep.reynolds_number < 2300.0
        && rel_close(rep.friction_factor, exp_f, 1e-12)
        && rel_close(rep.pressure_drop_major_pa, dp_hp, 1e-11)
        && rel_close(rep.hydraulic_power_w, q * dp_hp, 1e-11)
        && rep.mesh_watertight
        && rep.mesh_euler == 0;
    Ok((
        ok,
        format!(
            "Re={:.1} f={:.4} dP={:.1}Pa(HP={dp_hp:.1}) watertight={} euler={}",
            rep.reynolds_number,
            rep.friction_factor,
            rep.pressure_drop_major_pa,
            rep.mesh_watertight,
            rep.mesh_euler
        ),
    ))
}

/// 162: Turbulent Colebrook-White Darcy-Weisbach water main + Moody verification
pub fn eval_piping_turbulent_colebrook() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = PipeRunSpec {
        name: "water_main_turbulent".into(),
        fluid: FluidProperties::from_preset(FluidPreset::Water20C),
        flow_rate_m3_s: 0.015,
        inner_diameter_m: 0.10,
        wall_thickness_m: 0.006,
        roughness_m: PipeMaterial::CommercialSteel.roughness_m(),
        waypoints: vec![Vec3(0.0, 0.0, 0.0), Vec3(100.0, 0.0, 0.0)],
        fittings: vec![],
        auto_detect_elbows: false,
        bend_radius_ratio: 1.5,
        pump_efficiency: 0.78,
        gravity_m_s2: 9.80665,
        circular_segments: 24,
        elbow_arc_segments: 8,
        hollow_mesh: true,
    };
    let res = solve_pipe_run(&spec)?;
    let rep = &res.report;
    // Direct Colebrook check at Re = 1e5, eps/D = 0.001 -> textbook Moody f ≈ 0.02217
    let f_moody = colebrook_white_friction_factor(1e5, 0.001)?;
    let ok = rep.flow_regime == FlowRegime::Turbulent
        && rep.reynolds_number > 1.5e5
        && rep.colebrook_residual < 1e-13
        && rel_close(f_moody, 0.022173, 5e-4)
        && rep.friction_factor > 0.016
        && rep.friction_factor < 0.022
        && rep.mesh_watertight;
    Ok((
        ok,
        format!(
            "Re={:.0} f={:.5} cb_res={:.2e} h_L={:.3}m dP={:.1}Pa moody_1e5={f_moody:.5}",
            rep.reynolds_number,
            rep.friction_factor,
            rep.colebrook_residual,
            rep.major_head_loss_m,
            rep.pressure_drop_total_pa
        ),
    ))
}

/// 163: Monotonic roughness sweep (DrawnTubing < CommercialSteel < CastIron < Concrete)
pub fn eval_piping_roughness_sweep() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mats = [
        PipeMaterial::DrawnTubing,
        PipeMaterial::CommercialSteel,
        PipeMaterial::CastIron,
        PipeMaterial::Concrete,
    ];
    let mut fs = Vec::new();
    let mut dps = Vec::new();
    for m in mats {
        let res = solve_pipe_run(&PipeRunSpec {
            name: format!("{m:?}"),
            fluid: FluidProperties::from_preset(FluidPreset::Water20C),
            flow_rate_m3_s: 0.02,
            inner_diameter_m: 0.10,
            wall_thickness_m: 0.005,
            roughness_m: m.roughness_m(),
            waypoints: vec![Vec3(0.0, 0.0, 0.0), Vec3(50.0, 0.0, 0.0)],
            fittings: vec![],
            auto_detect_elbows: false,
            bend_radius_ratio: 1.5,
            pump_efficiency: 0.75,
            gravity_m_s2: 9.80665,
            circular_segments: 16,
            elbow_arc_segments: 6,
            hollow_mesh: true,
        })?;
        fs.push(res.report.friction_factor);
        dps.push(res.report.pressure_drop_total_pa);
    }
    let f_mono = fs.windows(2).all(|w| w[0] < w[1]);
    let dp_mono = dps.windows(2).all(|w| w[0] < w[1]);
    let ok = f_mono && dp_mono;
    Ok((
        ok,
        format!("f=[{:.5}, {:.5}, {:.5}, {:.5}]", fs[0], fs[1], fs[2], fs[3]),
    ))
}

/// 164: 3D multi-bend pipe run with auto-detected 90°/45° elbows, tees, and valves
pub fn eval_piping_3d_elbows_valves_minor() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = PipeRunSpec {
        name: "plant_3d_manifold".into(),
        fluid: FluidProperties::from_preset(FluidPreset::Water20C),
        flow_rate_m3_s: 0.012,
        inner_diameter_m: 0.08,
        wall_thickness_m: 0.005,
        roughness_m: PipeMaterial::CommercialSteel.roughness_m(),
        waypoints: vec![
            Vec3(0.0, 0.0, 0.0),
            Vec3(5.0, 0.0, 0.0),
            Vec3(5.0, 4.0, 0.0),  // 90 deg elbow
            Vec3(5.0, 4.0, 3.0),  // 90 deg elbow upward
            Vec3(8.0, 4.0, 6.0),  // 45 deg elbow
            Vec3(12.0, 4.0, 6.0), // 45 deg elbow back to horizontal
        ],
        fittings: vec![
            PipeFittingSpec {
                kind: PipeFittingKind::EntranceSharp,
                count: 1,
                k_override: None,
            },
            PipeFittingSpec {
                kind: PipeFittingKind::GateValveOpen,
                count: 2,
                k_override: None,
            },
            PipeFittingSpec {
                kind: PipeFittingKind::TeeBranchFlow,
                count: 1,
                k_override: None,
            },
            PipeFittingSpec {
                kind: PipeFittingKind::GlobeValveOpen,
                count: 1,
                k_override: None,
            },
            PipeFittingSpec {
                kind: PipeFittingKind::CheckValveSwing,
                count: 1,
                k_override: None,
            },
            PipeFittingSpec {
                kind: PipeFittingKind::ExitDischarge,
                count: 1,
                k_override: None,
            },
        ],
        auto_detect_elbows: true,
        bend_radius_ratio: 1.5,
        pump_efficiency: 0.75,
        gravity_m_s2: 9.80665,
        circular_segments: 20,
        elbow_arc_segments: 8,
        hollow_mesh: true,
    };
    let res = solve_pipe_run(&spec)?;
    let rep = &res.report;
    // Expected K: 0.5 + 2*0.15 + 1.0 + 10.0 + 2.0 + 1.0 = 14.8 explicit + 2*0.6 + 2*0.4 = 2.0 auto -> 16.8
    let exp_k = 16.8;
    let ok = rep.detected_elbow_count == 4
        && rel_close(rep.total_minor_k, exp_k, 1e-10)
        && rel_close(rep.minor_head_loss_m, exp_k * rep.velocity_head_m, 1e-11)
        && rel_close(rep.elevation_change_m, 6.0, 1e-12)
        && rep.mesh_watertight
        && rep.mesh_euler == 0;
    Ok((
        ok,
        format!(
            "elbows={} K={:.2} h_min={:.3}m h_maj={:.3}m dZ={:.1}m watertight={}",
            rep.detected_elbow_count,
            rep.total_minor_k,
            rep.minor_head_loss_m,
            rep.major_head_loss_m,
            rep.elevation_change_m,
            rep.mesh_watertight
        ),
    ))
}

/// 165: Elevation lift (+25m) vs gravity downhill (-25m) & exact pump power
pub fn eval_piping_elevation_pump_power() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let fluid = FluidProperties::from_preset(FluidPreset::Water20C);
    let q = 0.01;
    let eta = 0.72;
    let g = 9.80665;
    let up = solve_pipe_run(&PipeRunSpec {
        name: "riser_up".into(),
        fluid: fluid.clone(),
        flow_rate_m3_s: q,
        inner_diameter_m: 0.10,
        wall_thickness_m: 0.005,
        roughness_m: PipeMaterial::CommercialSteel.roughness_m(),
        waypoints: vec![Vec3(0.0, 0.0, 0.0), Vec3(0.0, 0.0, 25.0)],
        fittings: vec![],
        auto_detect_elbows: false,
        bend_radius_ratio: 1.5,
        pump_efficiency: eta,
        gravity_m_s2: g,
        circular_segments: 20,
        elbow_arc_segments: 6,
        hollow_mesh: true,
    })?;
    let down = solve_pipe_run(&PipeRunSpec {
        name: "gravity_down".into(),
        fluid: fluid.clone(),
        flow_rate_m3_s: q,
        inner_diameter_m: 0.10,
        wall_thickness_m: 0.005,
        roughness_m: PipeMaterial::CommercialSteel.roughness_m(),
        waypoints: vec![Vec3(0.0, 0.0, 25.0), Vec3(0.0, 0.0, 0.0)],
        fittings: vec![],
        auto_detect_elbows: false,
        bend_radius_ratio: 1.5,
        pump_efficiency: eta,
        gravity_m_s2: g,
        circular_segments: 20,
        elbow_arc_segments: 6,
        hollow_mesh: true,
    })?;

    let exp_elev_pa = fluid.density_kg_m3 * g * 25.0;
    let ok = rel_close(up.report.pressure_drop_elevation_pa, exp_elev_pa, 1e-12)
        && rel_close(
            up.report.pump_shaft_power_w,
            up.report.hydraulic_power_w / eta,
            1e-12,
        )
        && down.report.pressure_drop_total_pa < 0.0
        && down.report.hydraulic_power_w == 0.0
        && down.report.friction_power_loss_w > 0.0;
    Ok((
        ok,
        format!(
            "up_dP={:.0}Pa P_hyd={:.1}W P_shaft={:.1}W down_P_hyd={:.1}W",
            up.report.pressure_drop_total_pa,
            up.report.hydraulic_power_w,
            up.report.pump_shaft_power_w,
            down.report.hydraulic_power_w
        ),
    ))
}

/// 166: Parallel 2-branch water network flow balance & equal head-loss convergence
pub fn eval_piping_parallel_two_branch() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = PipeNetworkSpec {
        name: "parallel_bypass".into(),
        topology: PipeNetworkTopology::Parallel,
        fluid: FluidProperties::from_preset(FluidPreset::Water20C),
        total_flow_rate_m3_s: 0.030,
        branches: vec![
            PipeBranchSpec {
                id: "main_dn100".into(),
                inner_diameter_m: 0.10,
                wall_thickness_m: 0.005,
                roughness_m: PipeMaterial::CommercialSteel.roughness_m(),
                waypoints: vec![Vec3(0.0, 0.0, 0.0), Vec3(40.0, 0.0, 0.0)],
                fittings: vec![PipeFittingSpec {
                    kind: PipeFittingKind::GateValveOpen,
                    count: 1,
                    k_override: None,
                }],
                auto_detect_elbows: true,
                bend_radius_ratio: 1.5,
            },
            PipeBranchSpec {
                id: "bypass_dn65".into(),
                inner_diameter_m: 0.065,
                wall_thickness_m: 0.004,
                roughness_m: PipeMaterial::CommercialSteel.roughness_m(),
                waypoints: vec![
                    Vec3(0.0, 1.0, 0.0),
                    Vec3(2.0, 2.5, 0.0),
                    Vec3(38.0, 2.5, 0.0),
                    Vec3(40.0, 1.0, 0.0),
                ],
                fittings: vec![PipeFittingSpec {
                    kind: PipeFittingKind::BallValveOpen,
                    count: 1,
                    k_override: None,
                }],
                auto_detect_elbows: true,
                bend_radius_ratio: 1.5,
            },
        ],
        pump_efficiency: 0.78,
        gravity_m_s2: 9.80665,
        circular_segments: 16,
        elbow_arc_segments: 6,
        hollow_mesh: true,
    };
    let res = solve_pipe_network(&spec)?;
    let rep = &res.report;
    let q1 = rep.branches[0].flow_rate_m3_s;
    let q2 = rep.branches[1].flow_rate_m3_s;
    let ok = rep.flow_balance_error_m3_s < 1e-10
        && rep.max_parallel_head_mismatch_m < 1e-8
        && q1 > q2
        && q2 > 0.0
        && rep.combined_mesh_watertight;
    Ok((
        ok,
        format!(
            "Q1={q1:.5} Q2={q2:.5} q_err={:.2e} dh_err={:.2e}m H={:.3}m",
            rep.flow_balance_error_m3_s, rep.max_parallel_head_mismatch_m, rep.network_head_loss_m
        ),
    ))
}

/// 167: Series 3-segment multi-diameter reducer pipe run
pub fn eval_piping_series_reducer() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = PipeNetworkSpec {
        name: "series_reducer_run".into(),
        topology: PipeNetworkTopology::Series,
        fluid: FluidProperties::from_preset(FluidPreset::Water60C),
        total_flow_rate_m3_s: 0.010,
        branches: vec![
            PipeBranchSpec {
                id: "seg_dn100".into(),
                inner_diameter_m: 0.10,
                wall_thickness_m: 0.005,
                roughness_m: PipeMaterial::DrawnTubing.roughness_m(),
                waypoints: vec![Vec3(0.0, 0.0, 0.0), Vec3(10.0, 0.0, 0.0)],
                fittings: vec![],
                auto_detect_elbows: false,
                bend_radius_ratio: 1.5,
            },
            PipeBranchSpec {
                id: "seg_dn65".into(),
                inner_diameter_m: 0.065,
                wall_thickness_m: 0.004,
                roughness_m: PipeMaterial::DrawnTubing.roughness_m(),
                waypoints: vec![Vec3(10.0, 0.0, 0.0), Vec3(20.0, 0.0, 0.0)],
                fittings: vec![],
                auto_detect_elbows: false,
                bend_radius_ratio: 1.5,
            },
            PipeBranchSpec {
                id: "seg_dn50".into(),
                inner_diameter_m: 0.05,
                wall_thickness_m: 0.003,
                roughness_m: PipeMaterial::DrawnTubing.roughness_m(),
                waypoints: vec![Vec3(20.0, 0.0, 0.0), Vec3(30.0, 0.0, 0.0)],
                fittings: vec![],
                auto_detect_elbows: false,
                bend_radius_ratio: 1.5,
            },
        ],
        pump_efficiency: 0.80,
        gravity_m_s2: 9.80665,
        circular_segments: 16,
        elbow_arc_segments: 6,
        hollow_mesh: true,
    };
    let res = solve_pipe_network(&spec)?;
    let rep = &res.report;
    // Velocity ratio DN50/DN100 must be (0.10/0.05)^2 = 4.0
    let v_ratio = rep.branches[2].velocity_m_s / rep.branches[0].velocity_m_s;
    let h_sum: f64 = rep.branches.iter().map(|b| b.total_head_loss_m).sum();
    let ok = rel_close(v_ratio, 4.0, 1e-12)
        && rel_close(rep.network_head_loss_m, h_sum, 1e-12)
        && rep.branches[2].major_head_loss_m > rep.branches[1].major_head_loss_m
        && rep.branches[1].major_head_loss_m > rep.branches[0].major_head_loss_m
        && rep.combined_mesh_watertight;
    Ok((
        ok,
        format!(
            "v_ratio={v_ratio:.4} H_total={:.4}m dP={:.1}Pa watertight={}",
            rep.network_head_loss_m, rep.total_pressure_drop_pa, rep.combined_mesh_watertight
        ),
    ))
}

/// 168: 3D swept hollow & solid pipe mesh volume accuracy + GLB & STEP AP242 export
pub fn eval_piping_mesh_volume_glb_step() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let base = PipeRunSpec {
        name: "elbow_pipe_3d".into(),
        fluid: FluidProperties::from_preset(FluidPreset::Water20C),
        flow_rate_m3_s: 0.008,
        inner_diameter_m: 0.08,
        wall_thickness_m: 0.01,
        roughness_m: PipeMaterial::DrawnTubing.roughness_m(),
        waypoints: vec![
            Vec3(0.0, 0.0, 0.0),
            Vec3(1.0, 0.0, 0.0),
            Vec3(1.0, 1.0, 0.0),
            Vec3(1.0, 1.0, 1.0),
        ],
        fittings: vec![],
        auto_detect_elbows: true,
        bend_radius_ratio: 1.5,
        pump_efficiency: 0.75,
        gravity_m_s2: 9.80665,
        circular_segments: 48,
        elbow_arc_segments: 12,
        hollow_mesh: true,
    };
    let hollow = solve_pipe_run(&base)?;
    let mut solid_spec = base;
    solid_spec.hollow_mesh = false;
    let solid = solve_pipe_run(&solid_spec)?;

    let vol_err_hollow =
        (hollow.report.mesh_volume_m3 - hollow.report.analytical_pipe_wall_volume_m3).abs()
            / hollow.report.analytical_pipe_wall_volume_m3;
    let vol_err_solid = (solid.report.mesh_volume_m3 - solid.report.analytical_pipe_wall_volume_m3)
        .abs()
        / solid.report.analytical_pipe_wall_volume_m3;

    let glb = write_glb(&hollow.mesh, "pipe_hollow")?;
    let (glb_mesh, glb_rep) = read_glb(&glb)?;
    let step = export_step_ap242(&solid.mesh, "PIPE_SOLID")?;

    let ok = hollow.report.mesh_watertight
        && hollow.report.mesh_euler == 0
        && solid.report.mesh_watertight
        && solid.report.mesh_euler == 2
        && vol_err_hollow < 0.015
        && vol_err_solid < 0.015
        && glb_rep.valid
        && glb_mesh.triangles.len() == hollow.mesh.triangles.len()
        && step.contains("MANIFOLD_SOLID_BREP");
    Ok((
        ok,
        format!(
            "hollow_err={vol_err_hollow:.4}(E={}) solid_err={vol_err_solid:.4}(E={}) glb={}B",
            hollow.report.mesh_euler,
            solid.report.mesh_euler,
            glb.len()
        ),
    ))
}

/// 169: Exact 100% utilization rectangular tiling on 1000x2000 mm stock
pub fn eval_nest_exact_tiling_100pct() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = NestJobSpec {
        name: "exact_tile_100pct".into(),
        sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 0.0),
        kerf_mm: 0.0,
        heuristic: NestHeuristic::AutoBest,
        allow_multi_sheet: false,
        parts: vec![NestPartSpec::rectangle(
            "TILE_250x400",
            250.0,
            400.0,
            20,
            RotationPolicy::OrthoAll,
        )],
    };
    let rep = nest_parts(&spec)?;
    let ok = rep.sheets_used == 1
        && rep.total_parts_placed == 20
        && rep.zero_overlaps
        && rep.all_within_bounds
        && rel_close(rep.utilization_pct, 100.0, 1e-9)
        && rep.waste_area_mm2 < 1e-6;
    Ok((
        ok,
        format!(
            "sheets={} parts={} util={:.2}% overlaps_zero={} bounds={}",
            rep.sheets_used,
            rep.total_parts_placed,
            rep.utilization_pct,
            rep.zero_overlaps,
            rep.all_within_bounds
        ),
    ))
}

/// 170: Laser kerf (3.0 mm) + border trim margin (10.0 mm) on 1220x2440 mm stock
pub fn eval_nest_kerf_and_margin() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = NestJobSpec {
        name: "kerf_3mm_margin_10mm".into(),
        sheet: StockSheetSpec::from_preset(StockSheetPreset::Standard1220x2440, 10.0),
        kerf_mm: 3.0,
        heuristic: NestHeuristic::MaxRectsBssf,
        allow_multi_sheet: true,
        parts: vec![
            NestPartSpec::rectangle("PANEL_A", 380.0, 560.0, 6, RotationPolicy::OrthoAll),
            NestPartSpec::rectangle("BRACKET_B", 190.0, 280.0, 10, RotationPolicy::OrthoAll),
        ],
    };
    let rep = nest_parts(&spec)?;
    let min_gap = rep.min_clearance_mm.unwrap_or(0.0);
    let ok = rep.sheets_used == 1
        && rep.total_parts_placed == 16
        && rep.zero_overlaps
        && rep.all_within_bounds
        && min_gap >= 3.0 - 1e-6
        && rep.utilization_pct > 55.0;
    Ok((
        ok,
        format!(
            "parts={} util={:.2}% min_gap={min_gap:.3}mm bounds={}",
            rep.total_parts_placed, rep.utilization_pct, rep.all_within_bounds
        ),
    ))
}

/// 171: Rotation unlocks fit for 1800x200 mm strips on 1000x2000 mm stock
pub fn eval_nest_rotation_unlocks_fit() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let fixed = NestJobSpec {
        name: "fixed_fail".into(),
        sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 5.0),
        kerf_mm: 2.0,
        heuristic: NestHeuristic::AutoBest,
        allow_multi_sheet: true,
        parts: vec![NestPartSpec::rectangle(
            "RAIL_1800",
            1800.0,
            200.0,
            4,
            RotationPolicy::Fixed,
        )],
    };
    let fixed_rejected = nest_parts(&fixed).is_err();

    let mut rotated = fixed;
    rotated.name = "ortho90_ok".into();
    rotated.parts[0].rotation_policy = RotationPolicy::Ortho90;
    let rep = nest_parts(&rotated)?;
    let all_rot90 = rep.sheets[0]
        .placements
        .iter()
        .all(|p| p.rotation_deg == 90);
    let ok = fixed_rejected
        && rep.sheets_used == 1
        && rep.total_parts_placed == 4
        && all_rot90
        && rep.zero_overlaps
        && rep.all_within_bounds;
    Ok((
        ok,
        format!(
            "fixed_err={fixed_rejected} rot90_all={all_rot90} util={:.2}%",
            rep.utilization_pct
        ),
    ))
}

/// 172: Multi-sheet batch nesting (45 mixed parts across multiple 1000x2000 sheets)
pub fn eval_nest_multi_sheet_batch() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = NestJobSpec {
        name: "batch_45_parts".into(),
        sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 5.0),
        kerf_mm: 2.0,
        heuristic: NestHeuristic::AutoBest,
        allow_multi_sheet: true,
        parts: vec![
            NestPartSpec::rectangle("CHASSIS_SIDE", 450.0, 320.0, 12, RotationPolicy::OrthoAll),
            NestPartSpec::rectangle("COVER_TOP", 380.0, 260.0, 15, RotationPolicy::OrthoAll),
            NestPartSpec::rectangle("GUSSET", 180.0, 140.0, 18, RotationPolicy::OrthoAll),
        ],
    };
    let rep = nest_parts(&spec)?;
    let exp_area = 12.0 * 450.0 * 320.0 + 15.0 * 380.0 * 260.0 + 18.0 * 180.0 * 140.0;
    let ok = rep.sheets_used >= 2
        && rep.total_parts_placed == 45
        && rep.zero_overlaps
        && rep.all_within_bounds
        && rel_close(rep.total_part_area_mm2, exp_area, 1e-9)
        && rep.sheets[0].utilization_pct > 75.0
        && rep.utilization_pct > 60.0;
    Ok((
        ok,
        format!(
            "sheets={} parts={} util={:.2}% waste={:.0}mm2",
            rep.sheets_used, rep.total_parts_placed, rep.utilization_pct, rep.waste_area_mm2
        ),
    ))
}

/// 173: Non-rectangular L-shape and T-shape polygon nesting + exact true-polygon area
pub fn eval_nest_non_rectangular_polygons() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // L-bracket polygon: 200x200 outer minus 120x120 cutout -> true area = 25,600 mm^2
    let l_poly = vec![
        Vec2(0.0, 0.0),
        Vec2(200.0, 0.0),
        Vec2(200.0, 80.0),
        Vec2(80.0, 80.0),
        Vec2(80.0, 200.0),
        Vec2(0.0, 200.0),
    ];
    // T-plate polygon: 240x60 bar + 80x140 stem -> true area = 25,600 mm^2
    let t_poly = vec![
        Vec2(80.0, 0.0),
        Vec2(160.0, 0.0),
        Vec2(160.0, 140.0),
        Vec2(240.0, 140.0),
        Vec2(240.0, 200.0),
        Vec2(0.0, 200.0),
        Vec2(0.0, 140.0),
        Vec2(80.0, 140.0),
    ];
    let spec = NestJobSpec {
        name: "non_rect_polygons".into(),
        sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 5.0),
        kerf_mm: 1.5,
        heuristic: NestHeuristic::AutoBest,
        allow_multi_sheet: true,
        parts: vec![
            NestPartSpec {
                id: "L_BRACKET".into(),
                polygon: l_poly,
                bend_lines: vec![],
                quantity: 10,
                rotation_policy: RotationPolicy::OrthoAll,
            },
            NestPartSpec {
                id: "T_PLATE".into(),
                polygon: t_poly,
                bend_lines: vec![],
                quantity: 8,
                rotation_policy: RotationPolicy::OrthoAll,
            },
        ],
    };
    let rep = nest_parts(&spec)?;
    let exp_part_area = 18.0 * 25_600.0;
    let ok = rep.sheets_used == 1
        && rep.total_parts_placed == 18
        && rep.zero_overlaps
        && rep.all_within_bounds
        && rel_close(rep.total_part_area_mm2, exp_part_area, 1e-9)
        && rep.utilization_pct < rep.bbox_utilization_pct;
    Ok((
        ok,
        format!(
            "parts={} poly_util={:.2}% bbox_util={:.2}% zero_overlaps={}",
            rep.total_parts_placed,
            rep.utilization_pct,
            rep.bbox_utilization_pct,
            rep.zero_overlaps
        ),
    ))
}

/// 174: Nested sheet SVG + AutoCAD DXF R12 export & DXF re-import verification
pub fn eval_nest_svg_dxf_roundtrip() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = NestJobSpec {
        name: "laser_sheet_export".into(),
        sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 10.0),
        kerf_mm: 2.0,
        heuristic: NestHeuristic::AutoBest,
        allow_multi_sheet: false,
        parts: vec![
            NestPartSpec::rectangle("PLATE_1", 300.0, 200.0, 4, RotationPolicy::OrthoAll),
            NestPartSpec::rectangle("PLATE_2", 250.0, 150.0, 6, RotationPolicy::OrthoAll),
        ],
    };
    let rep = nest_parts(&spec)?;
    let dxf = export_nest_dxf(&rep, 0)?;
    let svg = export_nest_svg(&rep, 0)?;
    let dxf_val = validate_dxf_r12(&dxf)?;
    let dxf_doc = import_dxf_2d(&dxf, &DxfImportOptions::default())?;

    // 10 placed parts + 1 sheet border = 11 closed rectangular loops
    let ok = dxf_val.valid
        && dxf_val.acad_version == "AC1009"
        && dxf_doc.closed_loops.len() >= 11
        && svg.starts_with("<?xml")
        && svg.contains("</svg>")
        && svg.contains("LASER-CUT NESTING SHEET 1/1")
        && svg.contains("PLATE_1#1")
        && svg.contains("OVERLAPS: 0");
    Ok((
        ok,
        format!(
            "dxf_lines={} dxf_loops={} svg={}B",
            dxf_val.line_count,
            dxf_doc.closed_loops.len(),
            svg.len()
        ),
    ))
}

/// 175: DXF-imported flat pattern nested across all heuristics + determinism check
pub fn eval_nest_from_dxf_and_heuristics() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let sm = SheetMetalPart {
        name: "L_CLIP_DXF".into(),
        base: BaseWall {
            width: 120.0,
            length: 180.0,
            thickness: 2.0,
            default_bend_radius: Some(2.0),
            default_k_factor: 0.40,
        },
        flanges: vec![FlangeSpec {
            id: "F1".into(),
            parent: None,
            edge: WallEdge::PosX,
            length: 60.0,
            bend_angle_deg: 90.0,
            bend_radius: None,
            k_factor: None,
            relief_margin: 0.0,
            bend_segments: 8,
        }],
    };
    let built = build_sheet_metal(&sm)?;
    let flat_dxf = export_flat_pattern_dxf(&built.flat_pattern)?;
    let dxf_part = NestPartSpec::from_dxf("L_CLIP_DXF", &flat_dxf, 16, RotationPolicy::OrthoAll)?;

    let run = |h: NestHeuristic| {
        nest_parts(&NestJobSpec {
            name: format!("heur_{h:?}"),
            sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 5.0),
            kerf_mm: 1.5,
            heuristic: h,
            allow_multi_sheet: true,
            parts: vec![dxf_part.clone()],
        })
    };

    let r_bssf = run(NestHeuristic::MaxRectsBssf)?;
    let r_baf = run(NestHeuristic::MaxRectsBaf)?;
    let r_bl = run(NestHeuristic::BottomLeft)?;
    let r_auto1 = run(NestHeuristic::AutoBest)?;
    let r_auto2 = run(NestHeuristic::AutoBest)?;

    let ok = r_auto1 == r_auto2
        && r_auto1.zero_overlaps
        && r_auto1.all_within_bounds
        && r_auto1.sheets_used
            <= r_bssf
                .sheets_used
                .min(r_baf.sheets_used)
                .min(r_bl.sheets_used)
        && rel_close(
            r_auto1.total_part_area_mm2,
            16.0 * built.flat_pattern.flat_area,
            1e-4,
        );
    Ok((
        ok,
        format!(
            "auto_sheets={} util={:.2}% heuristic={} deterministic=true",
            r_auto1.sheets_used, r_auto1.utilization_pct, r_auto1.heuristic_used
        ),
    ))
}

/// 176: Adversarial modal solver validation (non-SPD mass, asymmetric K, indefinite K, NaN, bounds)
pub fn eval_modal_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // 1. Non-SPD mass matrix
    let e1 = solve_modal_matrices(
        "non_spd",
        &[vec![10.0, 0.0], vec![0.0, 10.0]],
        &[vec![1.0, 2.0], vec![2.0, 1.0]],
        None,
        None,
    )
    .is_err();
    // 2. Asymmetric stiffness matrix
    let e2 = solve_modal_matrices(
        "asym_k",
        &[vec![10.0, 5.0], vec![-1.0, 10.0]],
        &[vec![1.0, 0.0], vec![0.0, 1.0]],
        None,
        None,
    )
    .is_err();
    // 3. Indefinite negative stiffness
    let e3 = solve_modal_matrices(
        "indef_k",
        &[vec![-100.0, 0.0], vec![0.0, 10.0]],
        &[vec![1.0, 0.0], vec![0.0, 1.0]],
        None,
        None,
    )
    .is_err();
    // 4. Zero mass in spring-mass
    let e4 = solve_spring_mass_modal(&SpringMassModalSpec {
        name: "zero_m".into(),
        masses: vec![1.0, 0.0],
        springs: vec![],
        max_modes: None,
    })
    .is_err();
    // 5. NaN in beam spec
    let e5 = solve_beam_modal(&BeamModalSpec {
        name: "nan_beam".into(),
        boundary: BeamModalBoundary::Cantilever,
        length_m: f64::NAN,
        youngs_modulus_pa: 200e9,
        moment_of_inertia_m4: 1e-7,
        density_kg_m3: 7850.0,
        area_m2: 1e-3,
        num_elements: 8,
        mass_formulation: BeamMassFormulation::Consistent,
        lumped_masses: vec![],
        max_modes: None,
    })
    .is_err();
    // 6. Excessive element count
    let e6 = solve_beam_modal(&BeamModalSpec {
        name: "huge_beam".into(),
        boundary: BeamModalBoundary::Cantilever,
        length_m: 1.0,
        youngs_modulus_pa: 200e9,
        moment_of_inertia_m4: 1e-7,
        density_kg_m3: 7850.0,
        area_m2: 1e-3,
        num_elements: 10_000,
        mass_formulation: BeamMassFormulation::Consistent,
        lumped_masses: vec![],
        max_modes: None,
    })
    .is_err();

    let ok = e1 && e2 && e3 && e4 && e5 && e6;
    Ok((ok, format!("rejected=[{e1},{e2},{e3},{e4},{e5},{e6}]")))
}

/// 177: Adversarial piping validation (zero diam, negative flow, 180° reversal, NaN, eff > 1)
pub fn eval_piping_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let valid_base = PipeRunSpec {
        name: "valid".into(),
        fluid: FluidProperties::from_preset(FluidPreset::Water20C),
        flow_rate_m3_s: 0.01,
        inner_diameter_m: 0.1,
        wall_thickness_m: 0.005,
        roughness_m: 4.5e-5,
        waypoints: vec![Vec3(0.0, 0.0, 0.0), Vec3(10.0, 0.0, 0.0)],
        fittings: vec![],
        auto_detect_elbows: true,
        bend_radius_ratio: 1.5,
        pump_efficiency: 0.75,
        gravity_m_s2: 9.80665,
        circular_segments: 16,
        elbow_arc_segments: 6,
        hollow_mesh: true,
    };

    let mut s1 = valid_base.clone();
    s1.inner_diameter_m = 0.0;
    let e1 = matches!(solve_pipe_run(&s1), Err(CadError::InvalidParameter { .. }));

    let mut s2 = valid_base.clone();
    s2.flow_rate_m3_s = -0.5;
    let e2 = solve_pipe_run(&s2).is_err();

    let mut s3 = valid_base.clone();
    s3.waypoints = vec![
        Vec3(0.0, 0.0, 0.0),
        Vec3(5.0, 0.0, 0.0),
        Vec3(0.0, 0.0, 0.0),
    ];
    let e3 = solve_pipe_run(&s3).is_err();

    let mut s4 = valid_base.clone();
    s4.waypoints = vec![Vec3(0.0, 0.0, 0.0), Vec3(f64::NAN, 1.0, 0.0)];
    let e4 = solve_pipe_run(&s4).is_err();

    let mut s5 = valid_base.clone();
    s5.pump_efficiency = 1.5;
    let e5 = solve_pipe_run(&s5).is_err();

    let mut s6 = valid_base;
    s6.waypoints = vec![Vec3(1.0, 1.0, 1.0), Vec3(1.0, 1.0, 1.0)];
    let e6 = solve_pipe_run(&s6).is_err();

    let ok = e1 && e2 && e3 && e4 && e5 && e6;
    Ok((ok, format!("rejected=[{e1},{e2},{e3},{e4},{e5},{e6}]")))
}

/// 178: Adversarial nesting validation (oversized part, zero-area polygon, negative kerf, single-sheet overflow)
pub fn eval_nest_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let sheet = StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 10.0);

    // 1. Oversized part
    let e1 = nest_parts(&NestJobSpec {
        name: "oversized".into(),
        sheet: sheet.clone(),
        kerf_mm: 1.0,
        heuristic: NestHeuristic::AutoBest,
        allow_multi_sheet: true,
        parts: vec![NestPartSpec::rectangle(
            "TOO_BIG",
            1500.0,
            2500.0,
            1,
            RotationPolicy::OrthoAll,
        )],
    })
    .is_err();

    // 2. Degenerate zero-area collinear polygon
    let e2 = nest_parts(&NestJobSpec {
        name: "zero_area".into(),
        sheet: sheet.clone(),
        kerf_mm: 1.0,
        heuristic: NestHeuristic::AutoBest,
        allow_multi_sheet: true,
        parts: vec![NestPartSpec {
            id: "LINE".into(),
            polygon: vec![Vec2(0.0, 0.0), Vec2(100.0, 0.0), Vec2(200.0, 0.0)],
            bend_lines: vec![],
            quantity: 1,
            rotation_policy: RotationPolicy::OrthoAll,
        }],
    })
    .is_err();

    // 3. Negative kerf
    let e3 = nest_parts(&NestJobSpec {
        name: "neg_kerf".into(),
        sheet: sheet.clone(),
        kerf_mm: -2.0,
        heuristic: NestHeuristic::AutoBest,
        allow_multi_sheet: true,
        parts: vec![NestPartSpec::rectangle(
            "OK",
            100.0,
            100.0,
            1,
            RotationPolicy::OrthoAll,
        )],
    })
    .is_err();

    // 4. Single-sheet overflow with allow_multi_sheet = false
    let e4 = nest_parts(&NestJobSpec {
        name: "overflow".into(),
        sheet: sheet.clone(),
        kerf_mm: 2.0,
        heuristic: NestHeuristic::MaxRectsBssf,
        allow_multi_sheet: false,
        parts: vec![NestPartSpec::rectangle(
            "BIG_TILE",
            600.0,
            600.0,
            10,
            RotationPolicy::OrthoAll,
        )],
    })
    .is_err();

    // 5. Margin >= sheet half-width
    let e5 = nest_parts(&NestJobSpec {
        name: "bad_margin".into(),
        sheet: StockSheetSpec {
            width_mm: 1000.0,
            height_mm: 2000.0,
            margin_mm: 500.0,
        },
        kerf_mm: 1.0,
        heuristic: NestHeuristic::AutoBest,
        allow_multi_sheet: true,
        parts: vec![NestPartSpec::rectangle(
            "OK",
            100.0,
            100.0,
            1,
            RotationPolicy::OrthoAll,
        )],
    })
    .is_err();

    // 6. Excessive part count (> MAX_NEST_INSTANCES)
    let e6 = nest_parts(&NestJobSpec {
        name: "too_many".into(),
        sheet,
        kerf_mm: 0.0,
        heuristic: NestHeuristic::BottomLeft,
        allow_multi_sheet: true,
        parts: vec![NestPartSpec::rectangle(
            "TINY",
            10.0,
            10.0,
            5000,
            RotationPolicy::Fixed,
        )],
    })
    .is_err();

    let ok = e1 && e2 && e3 && e4 && e5 && e6;
    Ok((ok, format!("rejected=[{e1},{e2},{e3},{e4},{e5},{e6}]")))
}

/// 179: E2E Sheet-Metal -> Unfold Flat Patterns -> Laser-Cut Nesting -> DXF R12 + SVG
pub fn eval_e2e_sheetmetal_unfold_nest_dxf() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // 1. L-Bracket
    let l_part = build_sheet_metal(&SheetMetalPart {
        name: "MOUNT_L_BRACKET".into(),
        base: BaseWall {
            width: 180.0,
            length: 120.0,
            thickness: 2.0,
            default_bend_radius: Some(2.0),
            default_k_factor: 0.40,
        },
        flanges: vec![FlangeSpec {
            id: "F1".into(),
            parent: None,
            edge: WallEdge::PosY,
            length: 80.0,
            bend_angle_deg: 90.0,
            bend_radius: None,
            k_factor: None,
            relief_margin: 0.0,
            bend_segments: 8,
        }],
    })?;

    // 2. U-Channel
    let u_part = build_sheet_metal(&SheetMetalPart {
        name: "MOTOR_U_CHANNEL".into(),
        base: BaseWall {
            width: 240.0,
            length: 160.0,
            thickness: 2.0,
            default_bend_radius: Some(2.0),
            default_k_factor: 0.40,
        },
        flanges: vec![
            FlangeSpec {
                id: "LEFT".into(),
                parent: None,
                edge: WallEdge::NegX,
                length: 65.0,
                bend_angle_deg: 90.0,
                bend_radius: None,
                k_factor: None,
                relief_margin: 0.0,
                bend_segments: 8,
            },
            FlangeSpec {
                id: "RIGHT".into(),
                parent: None,
                edge: WallEdge::PosX,
                length: 65.0,
                bend_angle_deg: 90.0,
                bend_radius: None,
                k_factor: None,
                relief_margin: 0.0,
                bend_segments: 8,
            },
        ],
    })?;

    // 3. Z-Bracket (chained reverse bend)
    let z_part = build_sheet_metal(&SheetMetalPart {
        name: "RAIL_Z_CLIP".into(),
        base: BaseWall {
            width: 140.0,
            length: 100.0,
            thickness: 2.0,
            default_bend_radius: Some(2.0),
            default_k_factor: 0.40,
        },
        flanges: vec![
            FlangeSpec {
                id: "WEB".into(),
                parent: None,
                edge: WallEdge::PosX,
                length: 50.0,
                bend_angle_deg: 90.0,
                bend_radius: None,
                k_factor: None,
                relief_margin: 0.0,
                bend_segments: 8,
            },
            FlangeSpec {
                id: "LIP".into(),
                parent: Some("WEB".into()),
                edge: WallEdge::Tip,
                length: 45.0,
                bend_angle_deg: -90.0,
                bend_radius: None,
                k_factor: None,
                relief_margin: 0.0,
                bend_segments: 8,
            },
        ],
    })?;

    let nest_spec = NestJobSpec {
        name: "enclosure_production_batch".into(),
        sheet: StockSheetSpec::from_preset(StockSheetPreset::Standard1220x2440, 10.0),
        kerf_mm: 2.0,
        heuristic: NestHeuristic::AutoBest,
        allow_multi_sheet: true,
        parts: vec![
            NestPartSpec::from_flat_pattern(&l_part.flat_pattern, 8, RotationPolicy::OrthoAll),
            NestPartSpec::from_flat_pattern(&u_part.flat_pattern, 6, RotationPolicy::OrthoAll),
            NestPartSpec::from_flat_pattern(&z_part.flat_pattern, 10, RotationPolicy::OrthoAll),
        ],
    };

    let rep = nest_parts(&nest_spec)?;
    let dxf = export_nest_dxf(&rep, 0)?;
    let svg = export_nest_svg(&rep, 0)?;
    let dxf_val = validate_dxf_r12(&dxf)?;

    // Every placed part must retain its transformed bend lines: 8*1 + 6*2 + 10*2 = 40 bend lines total
    let total_bends: usize = rep
        .sheets
        .iter()
        .flat_map(|s| s.placements.iter())
        .map(|p| p.bend_lines.len())
        .sum();

    let ok = l_part.folded_watertight
        && u_part.folded_watertight
        && z_part.folded_watertight
        && rep.sheets_used == 1
        && rep.total_parts_placed == 24
        && total_bends == 40
        && rep.zero_overlaps
        && rep.all_within_bounds
        && dxf_val.valid
        && dxf.contains("BEND_UP")
        && dxf.contains("BEND_DOWN")
        && svg.contains("bend-up")
        && svg.contains("bend-down");
    Ok((
        ok,
        format!(
            "sheets={} parts={} bends={total_bends} util={:.2}% dxf_lines={}",
            rep.sheets_used, rep.total_parts_placed, rep.utilization_pct, dxf_val.line_count
        ),
    ))
}

/// 180: Unified Structural Pipeline: Frame -> Static FEA -> Modal Vibration -> 3D Assembly STEP + BOM
pub fn eval_e2e_frame_fea_modal_step_bom() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // Steel 50x50 mm square solid bar portal frame (width 1600 mm, height 1200 mm)
    let b = 50.0_f64;
    let a = b * b;
    let iz = b.powi(4) / 12.0;
    let sz = b.powi(3) / 6.0;
    let frame = FeaModelSpec {
        name: "gantry_frame".into(),
        analysis_type: FeaAnalysisType::Frame2D,
        nodes: vec![
            FeaNode {
                id: "BASE_L".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FeaNode {
                id: "TOP_L".into(),
                position: Vec3(0.0, 1200.0, 0.0),
            },
            FeaNode {
                id: "MID_T".into(),
                position: Vec3(800.0, 1200.0, 0.0),
            },
            FeaNode {
                id: "TOP_R".into(),
                position: Vec3(1600.0, 1200.0, 0.0),
            },
            FeaNode {
                id: "BASE_R".into(),
                position: Vec3(1600.0, 0.0, 0.0),
            },
        ],
        elements: vec![
            FeaElement {
                id: "COL_L".into(),
                start_node: "BASE_L".into(),
                end_node: "TOP_L".into(),
                youngs_modulus: 205_000.0,
                area: a,
                shear_modulus: None,
                moment_of_inertia_z: Some(iz),
                moment_of_inertia_y: None,
                torsional_constant_j: None,
                section_modulus_z: Some(sz),
                section_modulus_y: None,
                yield_strength: Some(250.0),
                buckling_k_factor: 1.0,
            },
            FeaElement {
                id: "BEAM_L".into(),
                start_node: "TOP_L".into(),
                end_node: "MID_T".into(),
                youngs_modulus: 205_000.0,
                area: a,
                shear_modulus: None,
                moment_of_inertia_z: Some(iz),
                moment_of_inertia_y: None,
                torsional_constant_j: None,
                section_modulus_z: Some(sz),
                section_modulus_y: None,
                yield_strength: Some(250.0),
                buckling_k_factor: 1.0,
            },
            FeaElement {
                id: "BEAM_R".into(),
                start_node: "MID_T".into(),
                end_node: "TOP_R".into(),
                youngs_modulus: 205_000.0,
                area: a,
                shear_modulus: None,
                moment_of_inertia_z: Some(iz),
                moment_of_inertia_y: None,
                torsional_constant_j: None,
                section_modulus_z: Some(sz),
                section_modulus_y: None,
                yield_strength: Some(250.0),
                buckling_k_factor: 1.0,
            },
            FeaElement {
                id: "COL_R".into(),
                start_node: "TOP_R".into(),
                end_node: "BASE_R".into(),
                youngs_modulus: 205_000.0,
                area: a,
                shear_modulus: None,
                moment_of_inertia_z: Some(iz),
                moment_of_inertia_y: None,
                torsional_constant_j: None,
                section_modulus_z: Some(sz),
                section_modulus_y: None,
                yield_strength: Some(250.0),
                buckling_k_factor: 1.0,
            },
        ],
        supports: vec![
            FeaSupport::fixed_all("BASE_L"),
            FeaSupport::fixed_all("BASE_R"),
        ],
        loads: vec![FeaNodalLoad {
            node_id: "MID_T".into(),
            fx: 0.0,
            fy: -15_000.0,
            ..FeaNodalLoad::default()
        }],
    };

    // Stage 1: Static FEA
    let fea_sol = solve_fea_model(&frame)?;

    // Stage 2: Modal Vibration Analysis (with 80 kg mounted spindle at MID_T)
    let modal_sol = solve_fea_modal(&FeaModalSpec {
        model: frame,
        default_density_kg_m3: 7850.0,
        element_densities_kg_m3: BTreeMap::new(),
        length_to_meters: 1e-3,
        stress_to_pascals: 1e6,
        nodal_masses: vec![FeaNodalMass {
            node_id: "MID_T".into(),
            mass_kg: 80.0,
            rotary_inertia_kg_m2: 0.0,
        }],
        max_modes: Some(4),
    })?;

    // Stage 3: 3D CAD Assembly + BOM + STEP AP242
    let col_l = make_box(50.0, 1200.0, 50.0, false);
    let col_r = translate_mesh(make_box(50.0, 1200.0, 50.0, false), 1550.0, 0.0, 0.0);
    let beam_t = translate_mesh(make_box(1600.0, 50.0, 50.0, false), 0.0, 1200.0, 0.0);
    let mut asm = Assembly::new("gantry_frame_asm");
    asm.add_part_with_meta(
        "COL_L",
        col_l.clone(),
        true,
        Transform3D::identity(),
        "Steel_1018".into(),
        7.87,
        1,
        Some("STL-50X50-1200".into()),
    )?;
    asm.add_part_with_meta(
        "COL_R",
        col_r,
        true,
        Transform3D::identity(),
        "Steel_1018".into(),
        7.87,
        1,
        Some("STL-50X50-1200".into()),
    )?;
    asm.add_part_with_meta(
        "BEAM_TOP",
        beam_t,
        true,
        Transform3D::identity(),
        "Steel_1018".into(),
        7.87,
        1,
        Some("STL-50X50-1600".into()),
    )?;
    let (_, bom) = asm.compute_bom(1e-4)?;
    let bom_json = export_bom_json(&bom)?;
    let step = export_step_ap242(&col_l, "GANTRY_COL")?;

    let ok = fea_sol.equilibrium.satisfied
        && fea_sol.min_yield_safety_factor.unwrap_or(0.0) > 1.25
        && modal_sol.modes.len() == 4
        && modal_sol.modes[0].frequency_hz > 5.0
        && modal_sol.max_mass_orthogonality_error < 1e-11
        && bom.line_items.len() == 2
        && bom.total_mass_kg > 75.0
        && bom_json.contains("STL-50X50-1200")
        && step.contains("MANIFOLD_SOLID_BREP");
    Ok((
        ok,
        format!(
            "SF={:.2} f1={:.2}Hz bom_mass={:.2}kg bom_lines={}",
            fea_sol.min_yield_safety_factor.unwrap_or(0.0),
            modal_sol.modes[0].frequency_hz,
            bom.total_mass_kg,
            bom.line_items.len()
        ),
    ))
}

/// 181: Unified Thermo-Fluid Piping Pipeline: 3D Hydraulics + Radial Thermal Loss + GLB/STEP
pub fn eval_e2e_piping_thermal_glb() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let pipe_spec = PipeRunSpec {
        name: "district_hot_water".into(),
        fluid: FluidProperties::from_preset(FluidPreset::Water60C),
        flow_rate_m3_s: 0.015,
        inner_diameter_m: 0.10,
        wall_thickness_m: 0.006,
        roughness_m: PipeMaterial::CommercialSteel.roughness_m(),
        waypoints: vec![
            Vec3(0.0, 0.0, 0.0),
            Vec3(20.0, 0.0, 0.0),
            Vec3(20.0, 15.0, 0.0),
            Vec3(20.0, 15.0, 8.0),
        ],
        fittings: vec![
            PipeFittingSpec {
                kind: PipeFittingKind::BallValveOpen,
                count: 2,
                k_override: None,
            },
            PipeFittingSpec {
                kind: PipeFittingKind::CheckValveSwing,
                count: 1,
                k_override: None,
            },
        ],
        auto_detect_elbows: true,
        bend_radius_ratio: 1.5,
        pump_efficiency: 0.78,
        gravity_m_s2: 9.80665,
        circular_segments: 24,
        elbow_arc_segments: 8,
        hollow_mesh: true,
    };
    let pipe_res = solve_pipe_run(&pipe_spec)?;

    // Coupled radial heat loss along the exact centerline arc length with 40 mm mineral wool insulation
    let therm = solve_cylindrical_pipe(&CylindricalPipeSpec {
        name: "hot_water_heat_loss".into(),
        length_m: pipe_res.report.centerline_arc_length_m,
        inner_radius_m: 0.5 * pipe_spec.inner_diameter_m,
        t_inner_c: 60.0,
        t_outer_c: 5.0,
        h_inner_w_m2k: Some(2500.0),
        h_outer_w_m2k: Some(15.0),
        layers: vec![
            PipeLayerSpec {
                name: "steel_wall".into(),
                outer_radius_m: 0.5 * pipe_spec.inner_diameter_m + pipe_spec.wall_thickness_m,
                conductivity_w_mk: 45.0,
            },
            PipeLayerSpec {
                name: "mineral_wool".into(),
                outer_radius_m: 0.5 * pipe_spec.inner_diameter_m
                    + pipe_spec.wall_thickness_m
                    + 0.040,
                conductivity_w_mk: 0.040,
            },
        ],
    })?;

    let glb = write_glb(&pipe_res.mesh, "hot_water_pipe")?;
    let (_, glb_rep) = read_glb(&glb)?;
    let metrics = analyze_mesh(&pipe_res.mesh);

    let ok = pipe_res.report.mesh_watertight
        && metrics.watertight
        && pipe_res.report.flow_regime == FlowRegime::Turbulent
        && pipe_res.report.hydraulic_power_w > 1000.0
        && therm.heat_rate_w > 100.0
        && therm.heat_rate_w < 3000.0
        && glb_rep.valid;
    Ok((
        ok,
        format!(
            "L={:.2}m dP={:.0}Pa P_pump={:.0}W Q_loss={:.1}W glb={}B",
            pipe_res.report.centerline_arc_length_m,
            pipe_res.report.pressure_drop_total_pa,
            pipe_res.report.pump_shaft_power_w,
            therm.heat_rate_w,
            glb.len()
        ),
    ))
}

/// 182: Pass-9 Full Multi-Discipline Benchmark (Modal + Piping Network + Sheet-Metal Nesting)
pub fn eval_bench_pass9_pipeline() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let (ok_m, dm) = eval_modal_cantilever_analytical()?;
    let (ok_p, dp) = eval_piping_parallel_two_branch()?;
    let (ok_n, dn) = eval_e2e_sheetmetal_unfold_nest_dxf()?;
    let ok = ok_m && ok_p && ok_n;
    Ok((ok, format!("modal({dm}) | piping({dp}) | nest({dn})")))
}

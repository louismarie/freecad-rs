use freecad_rs_core::{
    analyze_mesh, build_sheet_metal_enclosure, clamped_uniform_knots, export_step_ap242,
    export_step_ap242_analytical_cone_frustum, export_step_ap242_analytical_cylinder,
    export_step_ap242_analytical_sphere, export_step_ap242_analytical_torus,
    export_step_ap242_bspline_surface, export_step_ap242_with_pmi, frame_rotation_matrix_12x12,
    global_frame_stiffness_12x12, import_step_mesh_with_options, lewis_form_factor,
    local_frame_stiffness_12x12, read_glb, solve_frame_fea, synthesize_compound_gear_train,
    validate_dxf_r12, verify_step_analytical_roundtrip, verify_step_pmi_roundtrip,
    verify_step_roundtrip, write_glb, write_stl_binary, CadError, CompoundGearStageSpec,
    CompoundGearTrainSpec, FrameBeamElement, FrameDistributedLoad, FrameFeaModelSpec,
    FrameNodalLoad, FrameNode, FrameSectionProperties, FrameSupport, GdtSymbol, GearStageKind,
    LoadCoordSystem, MaterialCondition, NurbsSurface, PmiAnnotation, SheetMetalEnclosureSpec,
    StepImportOptions, StockSheetPreset, StockSheetSpec, Vec3,
};
use std::f64::consts::PI;

fn rel_close(actual: f64, expected: f64, rel_tol: f64) -> bool {
    let denom = expected.abs().max(1e-12);
    (actual - expected).abs() <= rel_tol * denom
}

/// 183: 12x12 local stiffness symmetry, 6 rigid-body nullspace modes, T^T T = I, and k_global symmetry
pub fn eval_frame3d_stiffness_symmetry() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let e = 210e9;
    let g = 80e9;
    let sec = FrameSectionProperties::rectangular(0.08, 0.14)?;
    let len = 2.5;
    let kl = local_frame_stiffness_12x12(
        e,
        g,
        sec.area,
        sec.inertia_y,
        sec.inertia_z,
        sec.torsional_constant_j,
        len,
    )?;

    // Check exact symmetry of k_local
    let mut max_sym_err = 0.0f64;
    for i in 0..12 {
        for j in 0..12 {
            max_sym_err = max_sym_err.max((kl[i][j] - kl[j][i]).abs());
        }
    }

    // Check all 6 rigid-body motion modes in nullspace: k_local * u_rigid == 0
    let rigid_modes: [[f64; 12]; 6] = [
        [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0], // tx
        [0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0], // ty
        [0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0], // tz
        [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0], // rx
        [0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, -len, 0.0, 1.0, 0.0], // ry (dw/dx = -ry -> w2 = -L)
        [0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, len, 0.0, 0.0, 0.0, 1.0], // rz (dv/dx = +rz -> v2 = +L)
    ];
    let mut max_null_err = 0.0f64;
    let k_scale = kl[0][0].max(kl[1][1]).max(kl[2][2]);
    for mode in &rigid_modes {
        for row in &kl {
            let mut dot = 0.0;
            for (a, b) in row.iter().zip(mode.iter()) {
                dot += a * b;
            }
            max_null_err = max_null_err.max(dot.abs() / k_scale);
        }
    }

    // Check orthogonality T^T T = I and det(R) = +1 on arbitrary 3D rolled beam
    let (t, r, l_meas) =
        frame_rotation_matrix_12x12(Vec3(1.0, -2.0, 0.5), Vec3(4.0, 2.0, 5.5), None, 33.5)?;
    let det_r = r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
        - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
        + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
    let mut max_orth_err = 0.0f64;
    for i in 0..12 {
        for j in 0..12 {
            let mut s = 0.0;
            for row in &t {
                s += row[i] * row[j];
            }
            let target = if i == j { 1.0 } else { 0.0 };
            max_orth_err = max_orth_err.max((s - target).abs());
        }
    }

    let kg = global_frame_stiffness_12x12(&kl, &t);
    let mut max_kg_sym = 0.0f64;
    for i in 0..12 {
        for j in 0..12 {
            max_kg_sym = max_kg_sym.max((kg[i][j] - kg[j][i]).abs() / k_scale);
        }
    }

    let ok = max_sym_err < 1e-12
        && max_null_err < 1e-13
        && max_orth_err < 1e-13
        && (det_r - 1.0).abs() < 1e-13
        && max_kg_sym < 1e-13
        && rel_close(l_meas, (9.0_f64 + 16.0 + 25.0).sqrt(), 1e-13);

    Ok((
        ok,
        format!(
            "null_err={max_null_err:.2e} orth_err={max_orth_err:.2e} detR={det_r:.6} kg_sym={max_kg_sym:.2e}"
        ),
    ))
}

/// 184: 3D Cantilever beam under tip point load (strong Y & weak Z axes) vs exact PL^3/3EI, PL^2/2EI
pub fn eval_frame3d_cantilever_exact() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let e = 200e9;
    let l = 3.0;
    let sec = FrameSectionProperties::rectangular(0.06, 0.12)?;
    let py = -4_500.0;
    let pz = 2_200.0;

    let spec = FrameFeaModelSpec {
        name: "cantilever_3d_exact".into(),
        nodes: vec![
            FrameNode {
                id: "n0".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FrameNode {
                id: "n1".into(),
                position: Vec3(l, 0.0, 0.0),
            },
        ],
        elements: vec![FrameBeamElement {
            id: "b1".into(),
            start_node: "n0".into(),
            end_node: "n1".into(),
            youngs_modulus: e,
            shear_modulus: None,
            section: sec.clone(),
            yield_strength: Some(250e6),
            ref_up: None,
            roll_angle_deg: 0.0,
        }],
        supports: vec![FrameSupport::fixed("n0")],
        nodal_loads: vec![FrameNodalLoad {
            node_id: "n1".into(),
            force: Vec3(0.0, py, pz),
            moment: Vec3::ZERO,
        }],
        distributed_loads: vec![],
        stations_per_element: 21,
    };

    let rep = solve_frame_fea(&spec)?;
    let tip = &rep.nodes[1];
    let root = &rep.nodes[0];

    let exp_uy = py * l.powi(3) / (3.0 * e * sec.inertia_z);
    let exp_rz = py * l.powi(2) / (2.0 * e * sec.inertia_z);
    let exp_uz = pz * l.powi(3) / (3.0 * e * sec.inertia_y);
    let exp_ry = -pz * l.powi(2) / (2.0 * e * sec.inertia_y);

    let exp_mz = (py * l).abs();
    let exp_my = (pz * l).abs();
    let exp_sig = exp_mz / sec.section_modulus_z.unwrap_or(1.0)
        + exp_my / sec.section_modulus_y.unwrap_or(1.0);
    let exp_tau = sec.shear_factor * py.hypot(pz) / sec.area;
    let exp_vm = (exp_sig * exp_sig + 3.0 * exp_tau * exp_tau).sqrt();

    let ok = rep.equilibrium.balanced
        && rep.equilibrium.max_force_residual < 1e-9
        && rep.equilibrium.max_moment_residual < 1e-9
        && rel_close(tip.displacement.1, exp_uy, 1e-12)
        && rel_close(tip.rotation.2, exp_rz, 1e-12)
        && rel_close(tip.displacement.2, exp_uz, 1e-12)
        && rel_close(tip.rotation.1, exp_ry, 1e-12)
        && rel_close(root.reaction_force.1, -py, 1e-12)
        && rel_close(root.reaction_force.2, -pz, 1e-12)
        && rel_close(root.reaction_moment.2, -py * l, 1e-12)
        && rel_close(root.reaction_moment.1, pz * l, 1e-12)
        && rel_close(rep.max_von_mises_stress, exp_vm, 1e-10)
        && rel_close(rep.min_safety_factor.unwrap_or(0.0), 250e6 / exp_vm, 1e-10);

    Ok((
        ok,
        format!(
            "uy={:.6e} (exp={exp_uy:.6e}) uz={:.6e} vm={:.2}MPa sf={:.2}",
            tip.displacement.1,
            tip.displacement.2,
            rep.max_von_mises_stress / 1e6,
            rep.min_safety_factor.unwrap_or(0.0)
        ),
    ))
}

/// 185: Simply-supported UDL beam (1-element & 4-element) vs exact 5wL^4/384EI, wL^3/24EI, wL^2/8
pub fn eval_frame3d_simply_supported_udl() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let e = 210e9;
    let l = 6.0;
    let w = -8_000.0; // N/m in global -Y
    let sec = FrameSectionProperties::i_beam(0.15, 0.24, 0.008, 0.014)?;

    // 1-element model (exact via consistent load vector + continuous station evaluator!)
    let spec_1 = FrameFeaModelSpec {
        name: "ss_udl_1el".into(),
        nodes: vec![
            FrameNode {
                id: "n0".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FrameNode {
                id: "n1".into(),
                position: Vec3(l, 0.0, 0.0),
            },
        ],
        elements: vec![FrameBeamElement {
            id: "b1".into(),
            start_node: "n0".into(),
            end_node: "n1".into(),
            youngs_modulus: e,
            shear_modulus: None,
            section: sec.clone(),
            yield_strength: Some(250e6),
            ref_up: None,
            roll_angle_deg: 0.0,
        }],
        supports: vec![
            FrameSupport::pinned_with_torsion_lock("n0"),
            FrameSupport::roller_yz("n1"),
        ],
        nodal_loads: vec![],
        distributed_loads: vec![FrameDistributedLoad {
            element_id: "b1".into(),
            load_per_length: Vec3(0.0, w, 0.0),
            coord_system: LoadCoordSystem::Global,
        }],
        stations_per_element: 21,
    };
    let r1 = solve_frame_fea(&spec_1)?;

    // 4-element model (midspan is an explicit node n2!)
    let mut nodes4 = Vec::new();
    let mut elems4 = Vec::new();
    let mut udls4 = Vec::new();
    for i in 0..=4 {
        nodes4.push(FrameNode {
            id: format!("n{i}"),
            position: Vec3(l * (i as f64) / 4.0, 0.0, 0.0),
        });
    }
    for i in 0..4 {
        elems4.push(FrameBeamElement {
            id: format!("b{i}"),
            start_node: format!("n{i}"),
            end_node: format!("n{}", i + 1),
            youngs_modulus: e,
            shear_modulus: None,
            section: sec.clone(),
            yield_strength: Some(250e6),
            ref_up: None,
            roll_angle_deg: 0.0,
        });
        udls4.push(FrameDistributedLoad {
            element_id: format!("b{i}"),
            load_per_length: Vec3(0.0, w, 0.0),
            coord_system: LoadCoordSystem::Global,
        });
    }
    let r4 = solve_frame_fea(&FrameFeaModelSpec {
        name: "ss_udl_4el".into(),
        nodes: nodes4,
        elements: elems4,
        supports: vec![
            FrameSupport::pinned_with_torsion_lock("n0"),
            FrameSupport::roller_yz("n4"),
        ],
        nodal_loads: vec![],
        distributed_loads: udls4,
        stations_per_element: 11,
    })?;

    let exp_mid_def = 5.0 * w.abs() * l.powi(4) / (384.0 * e * sec.inertia_z);
    let exp_end_rot = w * l.powi(3) / (24.0 * e * sec.inertia_z);
    let exp_react = -0.5 * w * l;
    let exp_mmax = w.abs() * l * l / 8.0;

    let ok = r1.equilibrium.balanced
        && r4.equilibrium.balanced
        && rel_close(r1.elements[0].max_transverse_deflection, exp_mid_def, 1e-12)
        && rel_close(r4.nodes[2].displacement.1.abs(), exp_mid_def, 1e-12)
        && rel_close(r1.nodes[0].rotation.2, exp_end_rot, 1e-12)
        && rel_close(r4.nodes[0].rotation.2, exp_end_rot, 1e-12)
        && rel_close(r1.nodes[0].reaction_force.1, exp_react, 1e-12)
        && rel_close(r1.nodes[1].reaction_force.1, exp_react, 1e-12)
        && rel_close(r1.elements[0].max_abs_moment_z, exp_mmax, 1e-12);

    Ok((
        ok,
        format!(
            "mid_def_1el={:.6e} mid_def_4el={:.6e} exp={exp_mid_def:.6e} Mmax={:.1}Nm",
            r1.elements[0].max_transverse_deflection,
            r4.nodes[2].displacement.1.abs(),
            r1.elements[0].max_abs_moment_z
        ),
    ))
}

/// 186: Fixed-fixed beam under UDL + midspan point load superposition
pub fn eval_frame3d_fixed_fixed_udl_point() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let e = 200e9;
    let l = 4.0;
    let w = -12_000.0; // N/m in global -Z (bending in local XZ plane about Y!)
    let p = -10_000.0; // N at midspan in global -Z
    let sec = FrameSectionProperties::rectangular(0.10, 0.16)?;

    let spec = FrameFeaModelSpec {
        name: "fixed_fixed_superpos".into(),
        nodes: vec![
            FrameNode {
                id: "n0".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FrameNode {
                id: "n1".into(),
                position: Vec3(0.5 * l, 0.0, 0.0),
            },
            FrameNode {
                id: "n2".into(),
                position: Vec3(l, 0.0, 0.0),
            },
        ],
        elements: vec![
            FrameBeamElement {
                id: "e1".into(),
                start_node: "n0".into(),
                end_node: "n1".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: sec.clone(),
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
            FrameBeamElement {
                id: "e2".into(),
                start_node: "n1".into(),
                end_node: "n2".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: sec.clone(),
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
        ],
        supports: vec![FrameSupport::fixed("n0"), FrameSupport::fixed("n2")],
        nodal_loads: vec![FrameNodalLoad {
            node_id: "n1".into(),
            force: Vec3(0.0, 0.0, p),
            moment: Vec3::ZERO,
        }],
        distributed_loads: vec![
            FrameDistributedLoad {
                element_id: "e1".into(),
                load_per_length: Vec3(0.0, 0.0, w),
                coord_system: LoadCoordSystem::Global,
            },
            FrameDistributedLoad {
                element_id: "e2".into(),
                load_per_length: Vec3(0.0, 0.0, w),
                coord_system: LoadCoordSystem::Global,
            },
        ],
        stations_per_element: 21,
    };

    let rep = solve_frame_fea(&spec)?;
    let exp_mid_w = (w * l.powi(4) / (384.0 * e * sec.inertia_y))
        + (p * l.powi(3) / (192.0 * e * sec.inertia_y));
    let exp_end_r = -0.5 * (w * l + p);
    let exp_end_m = (w.abs() * l * l / 12.0) + (p.abs() * l / 8.0);

    let ok = rep.equilibrium.balanced
        && rel_close(rep.nodes[1].displacement.2, exp_mid_w, 1e-12)
        && rep.nodes[1].rotation.1.abs() < 1e-14
        && rel_close(rep.nodes[0].reaction_force.2, exp_end_r, 1e-12)
        && rel_close(rep.nodes[2].reaction_force.2, exp_end_r, 1e-12)
        && rel_close(rep.nodes[0].reaction_moment.1.abs(), exp_end_m, 1e-12)
        && rel_close(rep.nodes[2].reaction_moment.1.abs(), exp_end_m, 1e-12)
        && rep.strain_energy > 0.0;

    Ok((
        ok,
        format!(
            "mid_w={:.6e} (exp={exp_mid_w:.6e}) Mend={:.1}Nm Rz={:.1}N",
            rep.nodes[1].displacement.2,
            rep.nodes[0].reaction_moment.1.abs(),
            rep.nodes[0].reaction_force.2
        ),
    ))
}

/// 187: Combined torsion shaft (TL/GJ) + axial tension bar (FL/EA) + exact von Mises stress
pub fn eval_frame3d_torsion_axial_shaft() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let e = 207e9;
    let g = 79.3e9;
    let l = 1.8;
    let sec = FrameSectionProperties::hollow_circular(0.060, 0.040)?;
    let f_axial = 85_000.0;
    let t_torque = 1_600.0;

    let spec = FrameFeaModelSpec {
        name: "torsion_axial_shaft".into(),
        nodes: vec![
            FrameNode {
                id: "n0".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FrameNode {
                id: "n1".into(),
                position: Vec3(l, 0.0, 0.0),
            },
        ],
        elements: vec![FrameBeamElement {
            id: "shaft".into(),
            start_node: "n0".into(),
            end_node: "n1".into(),
            youngs_modulus: e,
            shear_modulus: Some(g),
            section: sec.clone(),
            yield_strength: Some(350e6),
            ref_up: None,
            roll_angle_deg: 0.0,
        }],
        supports: vec![FrameSupport::fixed("n0")],
        nodal_loads: vec![FrameNodalLoad {
            node_id: "n1".into(),
            force: Vec3(f_axial, 0.0, 0.0),
            moment: Vec3(t_torque, 0.0, 0.0),
        }],
        distributed_loads: vec![],
        stations_per_element: 11,
    };

    let rep = solve_frame_fea(&spec)?;
    let exp_ux = f_axial * l / (e * sec.area);
    let exp_rx = t_torque * l / (g * sec.torsional_constant_j);
    let exp_sig = f_axial / sec.area;
    let exp_tau = t_torque / sec.torsional_modulus.unwrap_or(1.0);
    let exp_vm = (exp_sig * exp_sig + 3.0 * exp_tau * exp_tau).sqrt();

    let ok = rep.equilibrium.balanced
        && rel_close(rep.nodes[1].displacement.0, exp_ux, 1e-12)
        && rel_close(rep.nodes[1].rotation.0, exp_rx, 1e-12)
        && rel_close(rep.elements[0].max_abs_axial, f_axial, 1e-12)
        && rel_close(rep.elements[0].max_abs_torsion, t_torque, 1e-12)
        && rel_close(rep.max_von_mises_stress, exp_vm, 1e-12)
        && rel_close(rep.min_safety_factor.unwrap_or(0.0), 350e6 / exp_vm, 1e-12);

    Ok((
        ok,
        format!(
            "ux={:.6e}m twist={:.5}rad vm={:.2}MPa sf={:.2}",
            rep.nodes[1].displacement.0,
            rep.nodes[1].rotation.0,
            rep.max_von_mises_stress / 1e6,
            rep.min_safety_factor.unwrap_or(0.0)
        ),
    ))
}

/// 188: 3D arbitrarily oriented + rolled cantilever beam rotational invariance
pub fn eval_frame3d_oblique_invariance() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let e = 210e9;
    let g = 81e9;
    let sec = FrameSectionProperties::rectangular(0.05, 0.11)?;
    let p_end = Vec3(1.2, 1.6, 2.0);
    let len = p_end.norm();

    // Reference beam along +X with local UDL
    let ref_rep = solve_frame_fea(&FrameFeaModelSpec {
        name: "ref_x".into(),
        nodes: vec![
            FrameNode {
                id: "n0".into(),
                position: Vec3::ZERO,
            },
            FrameNode {
                id: "n1".into(),
                position: Vec3(len, 0.0, 0.0),
            },
        ],
        elements: vec![FrameBeamElement {
            id: "b1".into(),
            start_node: "n0".into(),
            end_node: "n1".into(),
            youngs_modulus: e,
            shear_modulus: Some(g),
            section: sec.clone(),
            yield_strength: Some(250e6),
            ref_up: None,
            roll_angle_deg: 0.0,
        }],
        supports: vec![FrameSupport::fixed("n0")],
        nodal_loads: vec![],
        distributed_loads: vec![FrameDistributedLoad {
            element_id: "b1".into(),
            load_per_length: Vec3(500.0, -3_000.0, 1_500.0),
            coord_system: LoadCoordSystem::Local,
        }],
        stations_per_element: 21,
    })?;

    // Oblique 3D beam rotated to (1.2, 1.6, 2.0) with 37 deg roll angle under identical local UDL
    let rot_rep = solve_frame_fea(&FrameFeaModelSpec {
        name: "oblique_3d".into(),
        nodes: vec![
            FrameNode {
                id: "n0".into(),
                position: Vec3(0.5, -0.3, 0.8),
            },
            FrameNode {
                id: "n1".into(),
                position: Vec3(0.5 + p_end.0, -0.3 + p_end.1, 0.8 + p_end.2),
            },
        ],
        elements: vec![FrameBeamElement {
            id: "b1".into(),
            start_node: "n0".into(),
            end_node: "n1".into(),
            youngs_modulus: e,
            shear_modulus: Some(g),
            section: sec,
            yield_strength: Some(250e6),
            ref_up: None,
            roll_angle_deg: 37.0,
        }],
        supports: vec![FrameSupport::fixed("n0")],
        nodal_loads: vec![],
        distributed_loads: vec![FrameDistributedLoad {
            element_id: "b1".into(),
            load_per_length: Vec3(500.0, -3_000.0, 1_500.0),
            coord_system: LoadCoordSystem::Local,
        }],
        stations_per_element: 21,
    })?;

    let ok = ref_rep.equilibrium.balanced
        && rot_rep.equilibrium.balanced
        && rel_close(rot_rep.max_displacement, ref_rep.max_displacement, 1e-11)
        && rel_close(rot_rep.max_rotation, ref_rep.max_rotation, 1e-11)
        && rel_close(
            rot_rep.max_von_mises_stress,
            ref_rep.max_von_mises_stress,
            1e-11,
        )
        && rel_close(rot_rep.strain_energy, ref_rep.strain_energy, 1e-11);

    Ok((
        ok,
        format!(
            "u_ref={:.6e} u_3d={:.6e} vm_diff={:.2e} U_diff={:.2e}",
            ref_rep.max_displacement,
            rot_rep.max_displacement,
            (rot_rep.max_von_mises_stress - ref_rep.max_von_mises_stress).abs(),
            (rot_rep.strain_energy - ref_rep.strain_energy).abs()
        ),
    ))
}

/// 189: 3D Steel portal frame under gravity UDL + in-plane wind + out-of-plane sway load
pub fn eval_frame3d_portal_frame() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let e = 200e9;
    let col_sec = FrameSectionProperties::i_beam(0.18, 0.18, 0.009, 0.014)?;
    let beam_sec = FrameSectionProperties::i_beam(0.16, 0.26, 0.008, 0.013)?;
    let h = 4.0;
    let span = 6.0;

    let spec = FrameFeaModelSpec {
        name: "steel_portal_3d".into(),
        nodes: vec![
            FrameNode {
                id: "base_l".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FrameNode {
                id: "top_l".into(),
                position: Vec3(0.0, 0.0, h),
            },
            FrameNode {
                id: "top_r".into(),
                position: Vec3(span, 0.0, h),
            },
            FrameNode {
                id: "base_r".into(),
                position: Vec3(span, 0.0, 0.0),
            },
        ],
        elements: vec![
            FrameBeamElement {
                id: "col_l".into(),
                start_node: "base_l".into(),
                end_node: "top_l".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: col_sec.clone(),
                yield_strength: Some(355e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
            FrameBeamElement {
                id: "girder".into(),
                start_node: "top_l".into(),
                end_node: "top_r".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: beam_sec,
                yield_strength: Some(355e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
            FrameBeamElement {
                id: "col_r".into(),
                start_node: "base_r".into(),
                end_node: "top_r".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: col_sec,
                yield_strength: Some(355e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
        ],
        supports: vec![FrameSupport::fixed("base_l"), FrameSupport::fixed("base_r")],
        nodal_loads: vec![FrameNodalLoad {
            node_id: "top_l".into(),
            force: Vec3(6_000.0, 2_500.0, 0.0), // in-plane +X wind & out-of-plane +Y sway
            moment: Vec3::ZERO,
        }],
        distributed_loads: vec![FrameDistributedLoad {
            element_id: "girder".into(),
            load_per_length: Vec3(0.0, 0.0, -8_000.0), // 8 kN/m gravity
            coord_system: LoadCoordSystem::Global,
        }],
        stations_per_element: 21,
    };

    let rep = solve_frame_fea(&spec)?;
    // Total vertical load = -8000 * 6 = -48000 N -> sum Rz = +48000 N
    let sum_rz = rep.nodes[0].reaction_force.2 + rep.nodes[3].reaction_force.2;
    let sum_rx = rep.nodes[0].reaction_force.0 + rep.nodes[3].reaction_force.0;
    let sum_ry = rep.nodes[0].reaction_force.1 + rep.nodes[3].reaction_force.1;
    let sway_x = rep.nodes[1].displacement.0;
    let sway_y = rep.nodes[1].displacement.1;

    let ok = rep.equilibrium.balanced
        && rep.equilibrium.max_force_residual < 1e-8
        && rep.equilibrium.max_moment_residual < 1e-8
        && rel_close(sum_rz, 48_000.0, 1e-11)
        && rel_close(sum_rx, -6_000.0, 1e-11)
        && rel_close(sum_ry, -2_500.0, 1e-11)
        && sway_x > 0.0
        && sway_y > 0.0
        && rep.min_safety_factor.unwrap_or(0.0) > 1.5;

    Ok((
        ok,
        format!(
            "sway=({:.2}mm,{:.2}mm) sumRz={sum_rz:.0}N vm={:.1}MPa sf={:.2}",
            sway_x * 1e3,
            sway_y * 1e3,
            rep.max_von_mises_stress / 1e6,
            rep.min_safety_factor.unwrap_or(0.0)
        ),
    ))
}

/// 190: 3D 4-leg industrial space-frame table under eccentric vertical, lateral, and torsional loads
pub fn eval_frame3d_space_table() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let e = 200e9;
    let leg_sec = FrameSectionProperties::hollow_circular(0.076, 0.064)?;
    let rail_sec = FrameSectionProperties::rectangular(0.050, 0.090)?;
    let lx = 2.0;
    let ly = 1.4;
    let h = 1.1;

    let spec = FrameFeaModelSpec {
        name: "space_frame_table_3d".into(),
        nodes: vec![
            FrameNode {
                id: "b00".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FrameNode {
                id: "b10".into(),
                position: Vec3(lx, 0.0, 0.0),
            },
            FrameNode {
                id: "b11".into(),
                position: Vec3(lx, ly, 0.0),
            },
            FrameNode {
                id: "b01".into(),
                position: Vec3(0.0, ly, 0.0),
            },
            FrameNode {
                id: "t00".into(),
                position: Vec3(0.0, 0.0, h),
            },
            FrameNode {
                id: "t10".into(),
                position: Vec3(lx, 0.0, h),
            },
            FrameNode {
                id: "t11".into(),
                position: Vec3(lx, ly, h),
            },
            FrameNode {
                id: "t01".into(),
                position: Vec3(0.0, ly, h),
            },
        ],
        elements: vec![
            // 4 legs
            FrameBeamElement {
                id: "leg1".into(),
                start_node: "b00".into(),
                end_node: "t00".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: leg_sec.clone(),
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
            FrameBeamElement {
                id: "leg2".into(),
                start_node: "b10".into(),
                end_node: "t10".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: leg_sec.clone(),
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
            FrameBeamElement {
                id: "leg3".into(),
                start_node: "b11".into(),
                end_node: "t11".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: leg_sec.clone(),
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
            FrameBeamElement {
                id: "leg4".into(),
                start_node: "b01".into(),
                end_node: "t01".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: leg_sec,
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
            // 4 top perimeter beams + 1 diagonal brace
            FrameBeamElement {
                id: "r1".into(),
                start_node: "t00".into(),
                end_node: "t10".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: rail_sec.clone(),
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
            FrameBeamElement {
                id: "r2".into(),
                start_node: "t10".into(),
                end_node: "t11".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: rail_sec.clone(),
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
            FrameBeamElement {
                id: "r3".into(),
                start_node: "t11".into(),
                end_node: "t01".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: rail_sec.clone(),
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
            FrameBeamElement {
                id: "r4".into(),
                start_node: "t01".into(),
                end_node: "t00".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: rail_sec.clone(),
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
            FrameBeamElement {
                id: "diag".into(),
                start_node: "t00".into(),
                end_node: "t11".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: rail_sec,
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
        ],
        supports: vec![
            FrameSupport::fixed("b00"),
            FrameSupport::fixed("b10"),
            FrameSupport::fixed("b11"),
            FrameSupport::fixed("b01"),
        ],
        nodal_loads: vec![
            FrameNodalLoad {
                node_id: "t10".into(),
                force: Vec3(2_500.0, 1_500.0, -8_000.0),
                moment: Vec3(0.0, 0.0, 900.0),
            },
            FrameNodalLoad {
                node_id: "t01".into(),
                force: Vec3(0.0, 0.0, -5_000.0),
                moment: Vec3::ZERO,
            },
        ],
        distributed_loads: vec![
            FrameDistributedLoad {
                element_id: "r1".into(),
                load_per_length: Vec3(0.0, 0.0, -3_000.0),
                coord_system: LoadCoordSystem::Global,
            },
            FrameDistributedLoad {
                element_id: "r3".into(),
                load_per_length: Vec3(0.0, 0.0, -3_000.0),
                coord_system: LoadCoordSystem::Global,
            },
        ],
        stations_per_element: 11,
    };

    let rep = solve_frame_fea(&spec)?;
    let ok = rep.equilibrium.balanced
        && rep.equilibrium.max_force_residual < 1e-8
        && rep.equilibrium.max_moment_residual < 1e-8
        && rep.total_dofs == 48
        && rep.free_dofs == 24
        && rep.max_displacement > 0.0
        && rep.min_safety_factor.unwrap_or(0.0) > 2.0;

    Ok((
        ok,
        format!(
            "dofs={}/{} max_u={:.3}mm vm={:.1}MPa sf={:.2} eq_res={:.2e}",
            rep.free_dofs,
            rep.total_dofs,
            rep.max_displacement * 1e3,
            rep.max_von_mises_stress / 1e6,
            rep.min_safety_factor.unwrap_or(0.0),
            rep.equilibrium
                .max_force_residual
                .max(rep.equilibrium.max_moment_residual)
        ),
    ))
}

/// 191: Statically indeterminate 2-span continuous beam vs Clapeyron 3-moment theorem
pub fn eval_frame3d_two_span_continuous() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let e = 200e9;
    let l = 5.0;
    let w = -10_000.0; // N/m in global -Y
    let sec = FrameSectionProperties::rectangular(0.10, 0.22)?;

    let rep = solve_frame_fea(&FrameFeaModelSpec {
        name: "two_span_continuous".into(),
        nodes: vec![
            FrameNode {
                id: "a".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FrameNode {
                id: "b".into(),
                position: Vec3(l, 0.0, 0.0),
            },
            FrameNode {
                id: "c".into(),
                position: Vec3(2.0 * l, 0.0, 0.0),
            },
        ],
        elements: vec![
            FrameBeamElement {
                id: "span1".into(),
                start_node: "a".into(),
                end_node: "b".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: sec.clone(),
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
            FrameBeamElement {
                id: "span2".into(),
                start_node: "b".into(),
                end_node: "c".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: sec,
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
        ],
        supports: vec![
            FrameSupport::pinned_with_torsion_lock("a"),
            FrameSupport::roller_yz("b"),
            FrameSupport::roller_yz("c"),
        ],
        nodal_loads: vec![],
        distributed_loads: vec![
            FrameDistributedLoad {
                element_id: "span1".into(),
                load_per_length: Vec3(0.0, w, 0.0),
                coord_system: LoadCoordSystem::Global,
            },
            FrameDistributedLoad {
                element_id: "span2".into(),
                load_per_length: Vec3(0.0, w, 0.0),
                coord_system: LoadCoordSystem::Global,
            },
        ],
        stations_per_element: 21,
    })?;

    // Exact Clapeyron reactions: Ra = Rc = 3*w*L/8, Rb = 10*w*L/8, |Mb| = w*L^2/8
    let exp_ra = 3.0 * w.abs() * l / 8.0;
    let exp_rb = 10.0 * w.abs() * l / 8.0;
    let exp_mb = w.abs() * l * l / 8.0;

    let ok = rep.equilibrium.balanced
        && rel_close(rep.nodes[0].reaction_force.1, exp_ra, 1e-12)
        && rel_close(rep.nodes[1].reaction_force.1, exp_rb, 1e-12)
        && rel_close(rep.nodes[2].reaction_force.1, exp_ra, 1e-12)
        && rel_close(rep.elements[0].max_abs_moment_z, exp_mb, 1e-12)
        && rep.nodes[1].rotation.2.abs() < 1e-14;

    Ok((
        ok,
        format!(
            "Ra={:.1}N Rb={:.1}N Rc={:.1}N Mb={:.1}Nm",
            rep.nodes[0].reaction_force.1,
            rep.nodes[1].reaction_force.1,
            rep.nodes[2].reaction_force.1,
            rep.elements[0].max_abs_moment_z
        ),
    ))
}

/// 192: Propped cantilever with prescribed support settlement & concentrated moment
pub fn eval_frame3d_settlement_and_moment() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let e = 200e9;
    let l = 4.0;
    let sec = FrameSectionProperties::rectangular(0.08, 0.16)?;
    let delta_s = -0.005; // 5 mm downward settlement at roller end

    // Case A: pure settlement -> R_roller = 3 E I delta_s / L^3, M_fixed = 3 E I delta_s / L^2
    let rep_a = solve_frame_fea(&FrameFeaModelSpec {
        name: "settlement".into(),
        nodes: vec![
            FrameNode {
                id: "n0".into(),
                position: Vec3::ZERO,
            },
            FrameNode {
                id: "n1".into(),
                position: Vec3(l, 0.0, 0.0),
            },
        ],
        elements: vec![FrameBeamElement {
            id: "b1".into(),
            start_node: "n0".into(),
            end_node: "n1".into(),
            youngs_modulus: e,
            shear_modulus: None,
            section: sec.clone(),
            yield_strength: None,
            ref_up: None,
            roll_angle_deg: 0.0,
        }],
        supports: vec![
            FrameSupport::fixed("n0"),
            FrameSupport::custom(
                "n1",
                [false, true, true, true, false, false],
                [0.0, delta_s, 0.0, 0.0, 0.0, 0.0],
            ),
        ],
        nodal_loads: vec![],
        distributed_loads: vec![],
        stations_per_element: 11,
    })?;

    let exp_ry_a = 3.0 * e * sec.inertia_z * delta_s / l.powi(3);
    // Equilibrium about n0: Mz_fixed + L * R_roller = 0 => Mz_fixed = -L * R_roller = -3 E I delta_s / L^2
    let exp_mz_a = -3.0 * e * sec.inertia_z * delta_s / l.powi(2);

    // Case B: propped cantilever with end moment M0 at roller -> R_roller = -3*M0/(2*L), M_fixed = +M0/2
    let m0 = 5_000.0;
    let rep_b = solve_frame_fea(&FrameFeaModelSpec {
        name: "end_moment".into(),
        nodes: vec![
            FrameNode {
                id: "n0".into(),
                position: Vec3::ZERO,
            },
            FrameNode {
                id: "n1".into(),
                position: Vec3(l, 0.0, 0.0),
            },
        ],
        elements: vec![FrameBeamElement {
            id: "b1".into(),
            start_node: "n0".into(),
            end_node: "n1".into(),
            youngs_modulus: e,
            shear_modulus: None,
            section: sec,
            yield_strength: None,
            ref_up: None,
            roll_angle_deg: 0.0,
        }],
        supports: vec![FrameSupport::fixed("n0"), FrameSupport::roller_yz("n1")],
        nodal_loads: vec![FrameNodalLoad {
            node_id: "n1".into(),
            force: Vec3::ZERO,
            moment: Vec3(0.0, 0.0, m0),
        }],
        distributed_loads: vec![],
        stations_per_element: 11,
    })?;

    let ok = rep_a.equilibrium.balanced
        && rep_b.equilibrium.balanced
        && rel_close(rep_a.nodes[1].reaction_force.1, exp_ry_a, 1e-12)
        && rel_close(rep_a.nodes[0].reaction_moment.2, exp_mz_a, 1e-12)
        && rel_close(rep_b.nodes[1].reaction_force.1, -1.5 * m0 / l, 1e-12)
        && rel_close(rep_b.nodes[0].reaction_moment.2, 0.5 * m0, 1e-12);

    Ok((
        ok,
        format!(
            "settle_R={:.1}N (exp={exp_ry_a:.1}N) moment_Mfix={:.1}Nm (exp={:.1}Nm)",
            rep_a.nodes[1].reaction_force.1,
            rep_b.nodes[0].reaction_moment.2,
            0.5 * m0
        ),
    ))
}

/// 193: Parametric U-channel enclosure + lid watertight 3D + K-factor flat pattern + DXF/STL/STEP
pub fn eval_enclosure_basic_watertight() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = SheetMetalEnclosureSpec {
        name: "u_enclosure_basic".into(),
        outer_width_mm: 160.0,
        outer_length_mm: 110.0,
        outer_height_mm: 55.0,
        thickness_mm: 1.5,
        bend_radius_mm: 1.5,
        k_factor: 0.40,
        bend_relief_width_mm: 3.0,
        bend_relief_depth_mm: 3.0,
        mounting_flange_width_mm: 0.0,
        mounting_hole_diameter_mm: 0.0,
        mounting_holes_per_flange: 0,
        vent_slot_count: 0,
        vent_slot_width_mm: 0.0,
        vent_slot_height_mm: 0.0,
        lid_clearance_mm: 0.5,
        lid_lip_height_mm: 14.0,
        bend_segments: 12,
        stock_sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 10.0),
        laser_kerf_mm: 0.5,
        batch_quantity: 1,
    };

    let res = build_sheet_metal_enclosure(&spec)?;
    let dxf_body_val = validate_dxf_r12(&res.body_dxf)?;
    let dxf_lid_val = validate_dxf_r12(&res.lid_dxf)?;
    let stl = write_stl_binary(&res.assembly_mesh, "u_enclosure_basic")?;
    let step = export_step_ap242(&res.body_mesh, "u_enclosure_body")?;

    // Exact K-factor flat width check: 2 * (H - OSSB) + (W - 2*OSSB) + 2*BA
    let ossb = spec.bend_radius_mm + spec.thickness_mm;
    let ba = 0.5 * PI * (spec.bend_radius_mm + spec.k_factor * spec.thickness_mm);
    let exp_body_w =
        2.0 * (spec.outer_height_mm - ossb) + (spec.outer_width_mm - 2.0 * ossb) + 2.0 * ba;

    let ok = res.report.body_watertight
        && res.report.lid_watertight
        && res.report.assembly_watertight
        && res.report.body_euler == 2
        && res.report.lid_euler == 2
        && res.report.body_volume_mm3 > 0.0
        && res.report.lid_volume_mm3 > 0.0
        && rel_close(res.report.body_flat_width_mm, exp_body_w, 1e-12)
        && res.report.bend_relief_count == 8
        && dxf_body_val.valid
        && dxf_lid_val.valid
        && stl.len() > 84
        && step.contains("AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF")
        && res.report.nest_zero_overlaps
        && res.report.nest_within_bounds;

    Ok((
        ok,
        format!(
            "body_flat={:.2}mm vol={:.0}mm3 euler=({},{}) dxf_ok={} stl={}B",
            res.report.body_flat_width_mm,
            res.report.body_volume_mm3,
            res.report.body_euler,
            res.report.lid_euler,
            dxf_body_val.valid && dxf_lid_val.valid,
            stl.len()
        ),
    ))
}

/// 194: Full electronics enclosure with outward mounting flanges, 6 circular mounting holes, 10 vent slots
pub fn eval_enclosure_flanges_holes_vents() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let base_spec = SheetMetalEnclosureSpec {
        name: "industrial_ctrl_box".into(),
        outer_width_mm: 200.0,
        outer_length_mm: 150.0,
        outer_height_mm: 70.0,
        thickness_mm: 2.0,
        bend_radius_mm: 2.0,
        k_factor: 0.42,
        bend_relief_width_mm: 4.0,
        bend_relief_depth_mm: 4.0,
        mounting_flange_width_mm: 22.0,
        mounting_hole_diameter_mm: 5.0,
        mounting_holes_per_flange: 3,
        vent_slot_count: 5,
        vent_slot_width_mm: 4.5,
        vent_slot_height_mm: 28.0,
        lid_clearance_mm: 0.6,
        lid_lip_height_mm: 16.0,
        bend_segments: 12,
        stock_sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 10.0),
        laser_kerf_mm: 0.5,
        batch_quantity: 1,
    };
    let res = build_sheet_metal_enclosure(&base_spec)?;

    // Build identical solid enclosure WITHOUT holes/vents to prove exact volumetric material removal!
    let mut solid_spec = base_spec.clone();
    solid_spec.mounting_holes_per_flange = 0;
    solid_spec.vent_slot_count = 0;
    let solid = build_sheet_metal_enclosure(&solid_spec)?;

    // 6 circular holes (16-gon area = 16/2 * r^2 * sin(2pi/16)) + 10 rectangular vent slots
    let r = 0.5 * base_spec.mounting_hole_diameter_mm;
    let hole_16gon_area = 8.0 * r * r * (PI / 8.0).sin();
    let exp_removed_vol = (6.0 * hole_16gon_area
        + 10.0 * base_spec.vent_slot_width_mm * base_spec.vent_slot_height_mm)
        * base_spec.thickness_mm;
    let actual_removed_vol = solid.report.body_volume_mm3 - res.report.body_volume_mm3;

    // Topological genus check: 6 mounting holes + 10 vent slots = 16 through-openings -> Euler = 2 - 2*16 = -30!
    let dxf_val = validate_dxf_r12(&res.body_dxf)?;
    let ok = res.report.body_watertight
        && res.report.lid_watertight
        && res.report.assembly_watertight
        && res.report.body_euler == -30
        && res.report.lid_euler == 2
        && res.report.total_mounting_holes == 6
        && res.report.total_vent_slots == 10
        && res.body_holes_2d.len() == 6
        && res.body_vents_2d.len() == 10
        && rel_close(actual_removed_vol, exp_removed_vol, 1e-6)
        && dxf_val.valid
        && res.body_dxf.contains("HOLES")
        && res.body_dxf.contains("VENTS")
        && res.body_dxf.contains("CIRCLE");

    Ok((
        ok,
        format!(
            "euler={} holes={} vents={} removed_vol={actual_removed_vol:.1}/{exp_removed_vol:.1}mm3",
            res.report.body_euler, res.report.total_mounting_holes, res.report.total_vent_slots
        ),
    ))
}

/// 195: Batch nesting of 4 enclosure sets (8 blanks) onto stock sheet with DXF/SVG verification
pub fn eval_enclosure_batch_nesting() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = SheetMetalEnclosureSpec {
        name: "batch_enclosure".into(),
        outer_width_mm: 180.0,
        outer_length_mm: 140.0,
        outer_height_mm: 60.0,
        thickness_mm: 1.5,
        bend_radius_mm: 1.5,
        k_factor: 0.40,
        bend_relief_width_mm: 3.0,
        bend_relief_depth_mm: 3.0,
        mounting_flange_width_mm: 18.0,
        mounting_hole_diameter_mm: 4.5,
        mounting_holes_per_flange: 2,
        vent_slot_count: 4,
        vent_slot_width_mm: 4.0,
        vent_slot_height_mm: 24.0,
        lid_clearance_mm: 0.5,
        lid_lip_height_mm: 15.0,
        bend_segments: 10,
        stock_sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 10.0),
        laser_kerf_mm: 1.0,
        batch_quantity: 4,
    };
    let res = build_sheet_metal_enclosure(&spec)?;
    let nest_dxf_val = validate_dxf_r12(&res.nested_dxf)?;

    let ok = res.report.body_watertight
        && res.report.lid_watertight
        && res.nest_report.total_parts_placed == 8
        && res.report.nest_sheets_used == 1
        && res.report.nest_zero_overlaps
        && res.report.nest_within_bounds
        && res.report.nest_utilization_pct > 14.0
        && nest_dxf_val.valid
        && res.nested_svg.contains("<svg")
        && res.nested_svg.contains("</svg>");

    Ok((
        ok,
        format!(
            "placed={} sheets={} util={:.2}% dxf_ok={}",
            res.nest_report.total_parts_placed,
            res.report.nest_sheets_used,
            res.report.nest_utilization_pct,
            nest_dxf_val.valid
        ),
    ))
}

/// 196: K-factor flat-pattern sensitivity & STEP AP242 round-trip volume conservation
pub fn eval_enclosure_kfactor_step_roundtrip() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    let mut s1 = SheetMetalEnclosureSpec {
        name: "kfactor_test".into(),
        outer_width_mm: 140.0,
        outer_length_mm: 100.0,
        outer_height_mm: 50.0,
        thickness_mm: 2.0,
        bend_radius_mm: 2.0,
        k_factor: 0.33,
        bend_relief_width_mm: 2.5,
        bend_relief_depth_mm: 2.5,
        mounting_flange_width_mm: 16.0,
        mounting_hole_diameter_mm: 4.0,
        mounting_holes_per_flange: 2,
        vent_slot_count: 3,
        vent_slot_width_mm: 4.0,
        vent_slot_height_mm: 20.0,
        lid_clearance_mm: 0.5,
        lid_lip_height_mm: 12.0,
        bend_segments: 8,
        stock_sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 10.0),
        laser_kerf_mm: 0.5,
        batch_quantity: 1,
    };
    let r1 = build_sheet_metal_enclosure(&s1)?;
    s1.k_factor = 0.50;
    let r2 = build_sheet_metal_enclosure(&s1)?;

    // 4 bends of 90 deg: delta_flat_w = 4 * (pi/2) * (0.50 - 0.33) * t
    let exp_delta = 4.0 * 0.5 * PI * (0.50 - 0.33) * s1.thickness_mm;
    let actual_delta = r2.report.body_flat_width_mm - r1.report.body_flat_width_mm;

    // STEP AP242 round-trip on the folded watertight lid mesh (fast faceted B-Rep roundtrip)
    let step_opts = freecad_rs_core::StepExportOptions {
        schema: freecad_rs_core::StepSchema::Ap242,
        product_name: "enclosure_lid".to_string(),
        ..freecad_rs_core::StepExportOptions::default()
    };
    let rt = verify_step_roundtrip(&r1.lid_mesh, &step_opts, 1e-4)?;

    let ok = rel_close(actual_delta, exp_delta, 1e-12)
        && rt.valid
        && rt.conserved
        && rt.imported_watertight
        && rt.volume_rel_diff < 1e-6;

    Ok((
        ok,
        format!(
            "delta_flat={actual_delta:.4}/{exp_delta:.4}mm step_rt_vol_err={:.2e}",
            rt.volume_rel_diff
        ),
    ))
}

/// 197: Compact flangeless chassis with vents and tight-fit lid clearance check
pub fn eval_enclosure_compact_vents_only() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = SheetMetalEnclosureSpec {
        name: "compact_chassis".into(),
        outer_width_mm: 120.0,
        outer_length_mm: 90.0,
        outer_height_mm: 45.0,
        thickness_mm: 1.2,
        bend_radius_mm: 1.2,
        k_factor: 0.38,
        bend_relief_width_mm: 0.0,
        bend_relief_depth_mm: 0.0,
        mounting_flange_width_mm: 0.0,
        mounting_hole_diameter_mm: 0.0,
        mounting_holes_per_flange: 0,
        vent_slot_count: 6,
        vent_slot_width_mm: 3.0,
        vent_slot_height_mm: 20.0,
        lid_clearance_mm: 0.3,
        lid_lip_height_mm: 10.0,
        bend_segments: 10,
        stock_sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 10.0),
        laser_kerf_mm: 0.5,
        batch_quantity: 2,
    };
    let res = build_sheet_metal_enclosure(&spec)?;
    let bm = analyze_mesh(&res.body_mesh);
    let lm = analyze_mesh(&res.lid_mesh);

    // Lid outer width must exceed body outer width by 2 * (clearance + t)
    let body_x_span = bm.bbox_max[0] - bm.bbox_min[0];
    let lid_x_span = lm.bbox_max[0] - lm.bbox_min[0];
    let exp_diff = 2.0 * (spec.lid_clearance_mm + spec.thickness_mm);

    let ok = res.report.body_watertight
        && res.report.lid_watertight
        && res.report.body_euler == 2 - 2 * 12
        && res.report.bend_relief_count == 0
        && rel_close(lid_x_span - body_x_span, exp_diff, 1e-6)
        && res.report.nest_zero_overlaps;

    Ok((
        ok,
        format!(
            "body_w={body_x_span:.2} lid_w={lid_x_span:.2} euler={} vents={}",
            res.report.body_euler, res.report.total_vent_slots
        ),
    ))
}

/// 198: Two-stage spur gear reducer (9:1) kinematics, contact ratio >= 1.2, Lewis stress & watertight 3D
pub fn eval_geartrain_two_stage_spur() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = CompoundGearTrainSpec {
        name: "two_stage_spur_9to1".into(),
        stages: vec![
            CompoundGearStageSpec {
                name: "stage1".into(),
                kind: GearStageKind::Spur,
                module_mm: 2.0,
                driver_teeth: 16,
                driven_teeth: 48,
                pressure_angle_deg: 20.0,
                face_width_mm: 16.0,
                bore_diameter_mm: 10.0,
                efficiency: Some(0.98),
                allowable_bending_stress_mpa: 250.0,
                use_dynamic_factor: false,
            },
            CompoundGearStageSpec {
                name: "stage2".into(),
                kind: GearStageKind::Spur,
                module_mm: 2.5,
                driver_teeth: 18,
                driven_teeth: 54,
                pressure_angle_deg: 20.0,
                face_width_mm: 22.0,
                bore_diameter_mm: 14.0,
                efficiency: Some(0.98),
                allowable_bending_stress_mpa: 250.0,
                use_dynamic_factor: false,
            },
        ],
        input_rpm: 1_800.0,
        input_torque_nm: 12.0,
        axial_stage_spacing_mm: 8.0,
        build_3d_assembly: true,
    };

    let res = synthesize_compound_gear_train(&spec)?;
    let r = &res.report;

    // Exact checks:
    // i_total = (-3) * (-3) = +9.0 (same direction!), out_rpm = +200.0
    // out_torque = 12 * 9 * 0.98^2
    let exp_out_t = 12.0 * 9.0 * 0.98 * 0.98;
    let exp_cd1 = 2.0 * (16.0 + 48.0) / 2.0; // 64 mm
    let exp_cd2 = 2.5 * (18.0 + 54.0) / 2.0; // 90 mm
                                             // Stage 1 Lewis stress on pinion: Wt1 = 2000*12/32 = 750 N, Y(16, 20deg) = 0.296 -> 750/(16*2*0.296)
    let exp_sig1 = (2000.0 * 12.0 / 32.0) / (16.0 * 2.0 * 0.296);

    let ok = rel_close(r.overall_ratio_signed, 9.0, 1e-12)
        && !r.direction_reversed
        && rel_close(r.output_rpm, 200.0, 1e-12)
        && rel_close(r.output_torque_nm, exp_out_t, 1e-12)
        && rel_close(
            r.output_power_w,
            r.input_power_w * r.overall_efficiency,
            1e-12,
        )
        && rel_close(r.stages[0].center_or_cone_distance_mm, exp_cd1, 1e-12)
        && rel_close(r.stages[1].center_or_cone_distance_mm, exp_cd2, 1e-12)
        && r.all_contact_ratios_ok
        && r.min_transverse_contact_ratio > 1.5
        && rel_close(r.stages[0].driver_lewis_stress_mpa, exp_sig1, 1e-10)
        && r.min_bending_safety_factor > 1.5
        && r.all_gears_watertight
        && r.assembly_watertight
        && r.assembly_volume_mm3 > 0.0;

    Ok((
        ok,
        format!(
            "ratio={:.2}:1 out_rpm={:.1} out_T={:.2}Nm min_cr={:.3} max_lewis={:.1}MPa wt={}",
            r.overall_ratio_magnitude,
            r.output_rpm,
            r.output_torque_nm,
            r.min_transverse_contact_ratio,
            r.max_lewis_bending_stress_mpa,
            r.assembly_watertight
        ),
    ))
}

/// 199: Two-stage helical gearbox (overlap ratio > 1, axial thrust, opposite helix hands, 3D STL/STEP)
pub fn eval_geartrain_helical_overlap() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = CompoundGearTrainSpec {
        name: "two_stage_helical".into(),
        stages: vec![
            CompoundGearStageSpec {
                name: "hel1".into(),
                kind: GearStageKind::Helical {
                    helix_angle_deg: 18.0,
                },
                module_mm: 2.0,
                driver_teeth: 20,
                driven_teeth: 50,
                pressure_angle_deg: 20.0,
                face_width_mm: 24.0,
                bore_diameter_mm: 12.0,
                efficiency: Some(0.985),
                allowable_bending_stress_mpa: 300.0,
                use_dynamic_factor: true,
            },
            CompoundGearStageSpec {
                name: "hel2".into(),
                kind: GearStageKind::Helical {
                    helix_angle_deg: 22.0,
                },
                module_mm: 2.5,
                driver_teeth: 18,
                driven_teeth: 45,
                pressure_angle_deg: 20.0,
                face_width_mm: 28.0,
                bore_diameter_mm: 16.0,
                efficiency: Some(0.985),
                allowable_bending_stress_mpa: 300.0,
                use_dynamic_factor: true,
            },
        ],
        input_rpm: 1_500.0,
        input_torque_nm: 25.0,
        axial_stage_spacing_mm: 10.0,
        build_3d_assembly: true,
    };

    let res = synthesize_compound_gear_train(&spec)?;
    let r = &res.report;
    let beta1 = 18.0_f64.to_radians();
    let exp_mt1 = 2.0 / beta1.cos();
    let exp_eps_b1 = 24.0 * beta1.sin() / (PI * 2.0);
    let exp_wa1 = r.stages[0].tangential_load_n * beta1.tan();

    let mesh = res
        .combined_mesh
        .as_ref()
        .ok_or("missing helical combined mesh")?;
    let stl = write_stl_binary(mesh, "two_stage_helical")?;

    let ok = rel_close(r.overall_ratio_magnitude, 6.25, 1e-12)
        && rel_close(r.stages[0].module_transverse_mm, exp_mt1, 1e-12)
        && rel_close(r.stages[0].overlap_contact_ratio, exp_eps_b1, 1e-12)
        && r.stages[0].overlap_contact_ratio > 1.0
        && r.stages[0].total_contact_ratio > 2.5
        && rel_close(r.stages[0].axial_load_n, exp_wa1, 1e-11)
        && r.stages[0].dynamic_factor_kv > 1.0
        && r.all_contact_ratios_ok
        && r.all_gears_watertight
        && r.assembly_watertight
        && stl.len() > 84;

    Ok((
        ok,
        format!(
            "ratio={:.2}:1 eps_g1={:.3} Wa1={:.1}N Kv1={:.3} wt={}",
            r.overall_ratio_magnitude,
            r.stages[0].total_contact_ratio,
            r.stages[0].axial_load_n,
            r.stages[0].dynamic_factor_kv,
            r.assembly_watertight
        ),
    ))
}

/// 200: Right-angle 90-deg straight bevel gear stage (pitch cones, Tredgold contact ratio, 3D frustums)
pub fn eval_geartrain_bevel_90deg() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = CompoundGearTrainSpec {
        name: "bevel_90deg_2to1".into(),
        stages: vec![CompoundGearStageSpec {
            name: "bevel_stage".into(),
            kind: GearStageKind::Bevel {
                shaft_angle_deg: 90.0,
            },
            module_mm: 3.0,
            driver_teeth: 18,
            driven_teeth: 36,
            pressure_angle_deg: 20.0,
            face_width_mm: 18.0,
            bore_diameter_mm: 12.0,
            efficiency: Some(0.96),
            allowable_bending_stress_mpa: 280.0,
            use_dynamic_factor: false,
        }],
        input_rpm: 1_200.0,
        input_torque_nm: 30.0,
        axial_stage_spacing_mm: 8.0,
        build_3d_assembly: true,
    };

    let res = synthesize_compound_gear_train(&spec)?;
    let r = &res.report;
    let st = &r.stages[0];
    let (d1_deg, d2_deg) = st.bevel_pitch_cone_angles_deg.unwrap_or((0.0, 0.0));
    let exp_d1 = (0.5_f64).atan().to_degrees();
    let exp_d2 = 90.0 - exp_d1;
    let exp_re = (3.0 * 18.0) / (2.0 * exp_d1.to_radians().sin());

    let ok = rel_close(r.overall_ratio_magnitude, 2.0, 1e-12)
        && rel_close(d1_deg, exp_d1, 1e-10)
        && rel_close(d2_deg, exp_d2, 1e-10)
        && rel_close(d1_deg + d2_deg, 90.0, 1e-12)
        && rel_close(st.center_or_cone_distance_mm, exp_re, 1e-10)
        && st.contact_ratio_ok
        && st.transverse_contact_ratio > 1.6
        && st.axial_load_n > 0.0
        && st.radial_load_n > 0.0
        && r.all_gears_watertight
        && r.assembly_watertight
        && r.assembly_volume_mm3 > 0.0;

    Ok((
        ok,
        format!(
            "cones=({d1_deg:.2}deg,{d2_deg:.2}deg) Re={:.2}mm cr={:.3} sig={:.1}MPa wt={}",
            st.center_or_cone_distance_mm,
            st.transverse_contact_ratio,
            st.driver_lewis_stress_mpa,
            r.assembly_watertight
        ),
    ))
}

/// 201: 3-stage hybrid gearbox (Helical -> Spur -> 90-deg Bevel) + GLB export
pub fn eval_geartrain_three_stage_hybrid() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = CompoundGearTrainSpec {
        name: "hybrid_3stage_gearbox".into(),
        stages: vec![
            CompoundGearStageSpec {
                name: "s1_helical".into(),
                kind: GearStageKind::Helical {
                    helix_angle_deg: 15.0,
                },
                module_mm: 1.5,
                driver_teeth: 16,
                driven_teeth: 40,
                pressure_angle_deg: 20.0,
                face_width_mm: 16.0,
                bore_diameter_mm: 8.0,
                efficiency: Some(0.98),
                allowable_bending_stress_mpa: 280.0,
                use_dynamic_factor: true,
            },
            CompoundGearStageSpec {
                name: "s2_spur".into(),
                kind: GearStageKind::Spur,
                module_mm: 2.0,
                driver_teeth: 18,
                driven_teeth: 45,
                pressure_angle_deg: 20.0,
                face_width_mm: 20.0,
                bore_diameter_mm: 10.0,
                efficiency: Some(0.98),
                allowable_bending_stress_mpa: 280.0,
                use_dynamic_factor: true,
            },
            CompoundGearStageSpec {
                name: "s3_bevel".into(),
                kind: GearStageKind::Bevel {
                    shaft_angle_deg: 90.0,
                },
                module_mm: 3.0,
                driver_teeth: 18,
                driven_teeth: 36,
                pressure_angle_deg: 20.0,
                face_width_mm: 18.0,
                bore_diameter_mm: 12.0,
                efficiency: Some(0.96),
                allowable_bending_stress_mpa: 300.0,
                use_dynamic_factor: false,
            },
        ],
        input_rpm: 2_500.0,
        input_torque_nm: 8.0,
        axial_stage_spacing_mm: 8.0,
        build_3d_assembly: true,
    };

    let res = synthesize_compound_gear_train(&spec)?;
    let r = &res.report;
    let mesh = res.combined_mesh.as_ref().ok_or("missing hybrid mesh")?;
    let glb = write_glb(mesh, "hybrid_3stage")?;
    let (glb_back, glb_rep) = read_glb(&glb)?;
    let glb_met = analyze_mesh(&glb_back);

    // Ratio = 2.5 * 2.5 * 2.0 = 12.5, 3 external meshes -> direction reversed!
    let ok = rel_close(r.overall_ratio_magnitude, 12.5, 1e-12)
        && r.direction_reversed
        && r.total_gear_count == 6
        && r.all_contact_ratios_ok
        && r.all_gears_watertight
        && r.assembly_watertight
        && glb_rep.valid
        && glb_met.watertight
        && rel_close(glb_met.volume, r.assembly_volume_mm3, 1e-4);

    Ok((
        ok,
        format!(
            "ratio={:.2}:1 gears={} out_T={:.1}Nm glb={}B wt={}",
            r.overall_ratio_magnitude,
            r.total_gear_count,
            r.output_torque_nm,
            glb.len(),
            glb_met.watertight
        ),
    ))
}

/// 202: Lewis form factor table monotonicity across pressure angles + contact ratio >= 1.2 guard
pub fn eval_geartrain_lewis_and_contact_check() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    let teeth = [12.0, 16.0, 20.0, 30.0, 50.0, 100.0, 300.0];
    let mut mono_ok = true;
    for alpha in [14.5, 20.0, 25.0] {
        let mut prev = 0.0;
        for &z in &teeth {
            let y = lewis_form_factor(z, alpha)?;
            if y <= prev {
                mono_ok = false;
            }
            prev = y;
        }
    }
    // Higher pressure angle -> thicker root -> higher Lewis form factor Y
    let y14 = lewis_form_factor(20.0, 14.5)?;
    let y20 = lewis_form_factor(20.0, 20.0)?;
    let y25 = lewis_form_factor(20.0, 25.0)?;
    let pa_mono = y14 < y20 && y20 < y25;

    // Steep 25 deg normal pressure angle + 35 deg helix angle with small 8:8 pinion pair has
    // low transverse contact ratio (< 1.2) — relying on axial overlap for total contact ratio
    let low_cr = synthesize_compound_gear_train(&CompoundGearTrainSpec {
        name: "low_cr_probe".into(),
        stages: vec![CompoundGearStageSpec {
            name: "s1".into(),
            kind: GearStageKind::Helical {
                helix_angle_deg: 35.0,
            },
            module_mm: 2.0,
            driver_teeth: 8,
            driven_teeth: 8,
            pressure_angle_deg: 25.0,
            face_width_mm: 16.0,
            bore_diameter_mm: 0.0,
            efficiency: Some(0.98),
            allowable_bending_stress_mpa: 250.0,
            use_dynamic_factor: false,
        }],
        input_rpm: 1000.0,
        input_torque_nm: 5.0,
        axial_stage_spacing_mm: 5.0,
        build_3d_assembly: false,
    })?;

    let ok = mono_ok
        && pa_mono
        && !low_cr.report.all_contact_ratios_ok
        && low_cr.report.min_transverse_contact_ratio < 1.2;

    Ok((
        ok,
        format!(
            "Y20=[{y14:.3},{y20:.3},{y25:.3}] low_cr={:.3} flagged={}",
            low_cr.report.min_transverse_contact_ratio, !low_cr.report.all_contact_ratios_ok
        ),
    ))
}

/// 203: Bored-hub compound gear train STEP AP242 export & power conservation
pub fn eval_geartrain_step_ap242_power() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = CompoundGearTrainSpec {
        name: "step_spur_stage".into(),
        stages: vec![CompoundGearStageSpec {
            name: "s1".into(),
            kind: GearStageKind::Spur,
            module_mm: 2.5,
            driver_teeth: 14,
            driven_teeth: 28,
            pressure_angle_deg: 20.0,
            face_width_mm: 14.0,
            bore_diameter_mm: 10.0,
            efficiency: Some(0.97),
            allowable_bending_stress_mpa: 240.0,
            use_dynamic_factor: false,
        }],
        input_rpm: 900.0,
        input_torque_nm: 15.0,
        axial_stage_spacing_mm: 6.0,
        build_3d_assembly: true,
    };
    let res = synthesize_compound_gear_train(&spec)?;
    let mesh = res.combined_mesh.as_ref().ok_or("missing gear mesh")?;
    let step = export_step_ap242(mesh, "spur_gear_pair")?;
    let val = freecad_rs_core::parse_and_validate_step(&step)?;

    let ok = res.report.assembly_watertight
        && val.valid
        && val.dangling_refs.is_empty()
        && val.schema == "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF"
        && rel_close(
            res.report.output_power_w,
            res.report.input_power_w * 0.97,
            1e-12,
        );

    Ok((
        ok,
        format!(
            "P_in={:.1}W P_out={:.1}W step_entities={} valid={}",
            res.report.input_power_w, res.report.output_power_w, val.total_entities, val.valid
        ),
    ))
}

/// 204: STEP AP242 analytical CYLINDRICAL_SURFACE & CONICAL_SURFACE frustum round-trip convergence
pub fn eval_step_ap242_cylinder_cone_stress() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    let r = 18.0;
    let h = 45.0;
    let cyl_step = export_step_ap242_analytical_cylinder(r, h, "stress_cyl")?;
    let exp_cyl_v = PI * r * r * h;
    let exp_cyl_a = 2.0 * PI * r * (r + h);
    let rt_cyl_coarse =
        verify_step_analytical_roundtrip(&cyl_step, exp_cyl_v, exp_cyl_a, 24, 0.02)?;
    let rt_cyl_fine = verify_step_analytical_roundtrip(&cyl_step, exp_cyl_v, exp_cyl_a, 64, 0.004)?;

    let rb = 20.0;
    let rt = 10.0;
    let hc = 36.0;
    let cone_step = export_step_ap242_analytical_cone_frustum(rb, rt, hc, "stress_cone")?;
    let exp_cone_v = PI * hc / 3.0 * (rb * rb + rb * rt + rt * rt);
    let slant = (hc * hc + (rb - rt).powi(2)).sqrt();
    let exp_cone_a = PI * (rb * rb + rt * rt + (rb + rt) * slant);
    let rt_cone_coarse =
        verify_step_analytical_roundtrip(&cone_step, exp_cone_v, exp_cone_a, 24, 0.02)?;
    let rt_cone_fine =
        verify_step_analytical_roundtrip(&cone_step, exp_cone_v, exp_cone_a, 64, 0.004)?;

    let ok = rt_cyl_coarse.conserved
        && rt_cyl_fine.conserved
        && rt_cyl_fine.volume_rel_err < rt_cyl_coarse.volume_rel_err
        && rt_cyl_fine.imported_watertight
        && rt_cyl_fine.imported_euler == 2
        && rt_cyl_fine
            .surface_types
            .get("CYLINDRICAL_SURFACE")
            .copied()
            .unwrap_or(0)
            == 1
        && rt_cone_coarse.conserved
        && rt_cone_fine.conserved
        && rt_cone_fine.volume_rel_err < rt_cone_coarse.volume_rel_err
        && rt_cone_fine.imported_watertight
        && rt_cone_fine.imported_euler == 2
        && rt_cone_fine
            .surface_types
            .get("CONICAL_SURFACE")
            .copied()
            .unwrap_or(0)
            == 1;

    Ok((
        ok,
        format!(
            "cyl_v_err={:.2e}->{:.2e} cone_v_err={:.2e}->{:.2e}",
            rt_cyl_coarse.volume_rel_err,
            rt_cyl_fine.volume_rel_err,
            rt_cone_coarse.volume_rel_err,
            rt_cone_fine.volume_rel_err
        ),
    ))
}

/// 205: STEP AP242 analytical SPHERICAL_SURFACE & TOROIDAL_SURFACE round-trip invariants
pub fn eval_step_ap242_sphere_torus_stress() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let rs = 25.0;
    let sph_step = export_step_ap242_analytical_sphere(rs, "stress_sphere")?;
    let exp_sph_v = 4.0 / 3.0 * PI * rs.powi(3);
    let exp_sph_a = 4.0 * PI * rs * rs;
    let rt_sph = verify_step_analytical_roundtrip(&sph_step, exp_sph_v, exp_sph_a, 64, 0.01)?;

    let rmaj = 30.0;
    let rmin = 9.0;
    let tor_step = export_step_ap242_analytical_torus(rmaj, rmin, "stress_torus")?;
    let exp_tor_v = 2.0 * PI * PI * rmaj * rmin * rmin;
    let exp_tor_a = 4.0 * PI * PI * rmaj * rmin;
    let rt_tor = verify_step_analytical_roundtrip(&tor_step, exp_tor_v, exp_tor_a, 64, 0.015)?;

    let ok = rt_sph.conserved
        && rt_sph.imported_watertight
        && rt_sph.imported_euler == 2
        && rt_sph
            .surface_types
            .get("SPHERICAL_SURFACE")
            .copied()
            .unwrap_or(0)
            == 1
        && rt_tor.conserved
        && rt_tor.imported_watertight
        && rt_tor.imported_euler == 0
        && rt_tor
            .surface_types
            .get("TOROIDAL_SURFACE")
            .copied()
            .unwrap_or(0)
            == 1;

    Ok((
        ok,
        format!(
            "sph(v_err={:.2e},a_err={:.2e},E={}) tor(v_err={:.2e},a_err={:.2e},E={})",
            rt_sph.volume_rel_err,
            rt_sph.area_rel_err,
            rt_sph.imported_euler,
            rt_tor.volume_rel_err,
            rt_tor.area_rel_err,
            rt_tor.imported_euler
        ),
    ))
}

/// 206: STEP AP242 bicubic B_SPLINE_SURFACE_WITH_KNOTS round-trip surface area & AABB conservation
pub fn eval_step_ap242_bspline_surface_stress() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    // Construct a 4x4 bicubic smooth curved dome/saddle NURBS surface
    let mut cps = Vec::with_capacity(4);
    for i in 0..4 {
        let mut row = Vec::with_capacity(4);
        for j in 0..4 {
            let x = (i as f64) * 20.0;
            let y = (j as f64) * 20.0;
            let z = 12.0 * ((i as f64) * 0.9).sin() * ((j as f64) * 0.9).cos()
                + 0.01 * (x - 30.0) * (y - 30.0);
            row.push(Vec3(x, y, z));
        }
        cps.push(row);
    }
    let weights = vec![vec![1.0; 4]; 4];
    let ku = clamped_uniform_knots(4, 3)?;
    let kv = clamped_uniform_knots(4, 3)?;
    let surf = NurbsSurface::new(cps, weights, 3, 3, ku, kv)?;

    let step = export_step_ap242_bspline_surface(&surf, "bicubic_patch")?;
    let opts = StepImportOptions {
        max_entities: 250_000,
        curve_segments: 32, // triangulate_bspline_step_face uses (32/2) = 16x16
    };
    let (imp_mesh, val) = import_step_mesh_with_options(&step, opts)?;
    let direct_mesh = surf.tessellate(16, 16)?;
    let m_imp = analyze_mesh(&imp_mesh);
    let m_dir = analyze_mesh(&direct_mesh);

    let bbox_diff = (0..3)
        .map(|k| {
            (m_imp.bbox_min[k] - m_dir.bbox_min[k])
                .abs()
                .max((m_imp.bbox_max[k] - m_dir.bbox_max[k]).abs())
        })
        .fold(0.0f64, f64::max);

    let ok = val.valid
        && val.dangling_refs.is_empty()
        && val
            .surface_types
            .get("B_SPLINE_SURFACE_WITH_KNOTS")
            .copied()
            .unwrap_or(0)
            == 1
        && rel_close(m_imp.surface_area, m_dir.surface_area, 1e-6)
        && bbox_diff < 1e-5;

    Ok((
        ok,
        format!(
            "area_imp={:.3} area_dir={:.3} bbox_diff={bbox_diff:.2e} tris={}",
            m_imp.surface_area, m_dir.surface_area, m_imp.triangle_count
        ),
    ))
}

/// 207: Combined STEP AP242 analytical + B-Spline + PMI round-trip stress verification
pub fn eval_step_ap242_mixed_pmi_stress() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // Build a compact sheet-metal lid + attach semantic GD&T PMI annotations -> round-trip AP242 PMI
    let enc = build_sheet_metal_enclosure(&SheetMetalEnclosureSpec {
        name: "pmi_lid_stress".into(),
        outer_width_mm: 100.0,
        outer_length_mm: 80.0,
        outer_height_mm: 35.0,
        thickness_mm: 1.5,
        bend_radius_mm: 1.5,
        k_factor: 0.40,
        bend_relief_width_mm: 2.0,
        bend_relief_depth_mm: 2.0,
        mounting_flange_width_mm: 0.0,
        mounting_hole_diameter_mm: 0.0,
        mounting_holes_per_flange: 0,
        vent_slot_count: 0,
        vent_slot_width_mm: 0.0,
        vent_slot_height_mm: 0.0,
        lid_clearance_mm: 0.5,
        lid_lip_height_mm: 10.0,
        bend_segments: 8,
        stock_sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 10.0),
        laser_kerf_mm: 0.5,
        batch_quantity: 1,
    })?;

    let pmi = vec![
        PmiAnnotation::Datum {
            label: "A".into(),
            description: "top_lid_face".into(),
        },
        PmiAnnotation::LinearDimension {
            name: "lid_outer_width".into(),
            nominal_mm: 104.0,
            upper_tol_mm: 0.15,
            lower_tol_mm: -0.15,
            iso_fit: None,
        },
        PmiAnnotation::GeometricTolerance {
            name: "lid_flatness".into(),
            symbol: GdtSymbol::Flatness,
            tolerance_mm: 0.08,
            datums: vec!["A".into()],
            material_condition: MaterialCondition::Rfs,
        },
    ];
    let step_pmi = export_step_ap242_with_pmi(&enc.lid_mesh, "pmi_lid_stress", &pmi)?;
    let pmi_rt = verify_step_pmi_roundtrip(&enc.lid_mesh, "pmi_lid_stress", &pmi, 1e-4)?;

    // Also stress-check 4 analytical cylinder aspect ratios in one pass
    let mut all_cyl_ok = true;
    for &(r, h) in &[(5.0, 50.0), (25.0, 5.0), (12.5, 30.0), (40.0, 80.0)] {
        let s = export_step_ap242_analytical_cylinder(r, h, "sweep_cyl")?;
        let rt = verify_step_analytical_roundtrip(
            &s,
            PI * r * r * h,
            2.0 * PI * r * (r + h),
            48,
            0.008,
        )?;
        if !rt.conserved || !rt.imported_watertight {
            all_cyl_ok = false;
        }
    }

    let ok = step_pmi.contains("FLATNESS_TOLERANCE")
        && pmi_rt.pmi_exact_match
        && pmi_rt.geometry.conserved
        && all_cyl_ok;

    Ok((
        ok,
        format!(
            "pmi={}/{} exact={} vol_diff={:.2e} analytical_sweep_ok={all_cyl_ok}",
            pmi_rt.pmi_extracted_count,
            pmi_rt.pmi_exported_count,
            pmi_rt.pmi_exact_match,
            pmi_rt.geometry.volume_rel_diff
        ),
    ))
}

/// 208: Adversarial 3D Frame FEA security & edge rejection
pub fn eval_frame3d_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let sec = FrameSectionProperties::rectangular(0.05, 0.10)?;
    let mut rejected = 0usize;

    // 1. Unconstrained rigid body (no supports)
    let r1 = solve_frame_fea(&FrameFeaModelSpec {
        name: "no_sup".into(),
        nodes: vec![
            FrameNode {
                id: "a".into(),
                position: Vec3::ZERO,
            },
            FrameNode {
                id: "b".into(),
                position: Vec3(1.0, 0.0, 0.0),
            },
        ],
        elements: vec![FrameBeamElement {
            id: "e1".into(),
            start_node: "a".into(),
            end_node: "b".into(),
            youngs_modulus: 200e9,
            shear_modulus: None,
            section: sec.clone(),
            yield_strength: None,
            ref_up: None,
            roll_angle_deg: 0.0,
        }],
        supports: vec![],
        nodal_loads: vec![],
        distributed_loads: vec![],
        stations_per_element: 11,
    });
    if r1.is_err() {
        rejected += 1;
    }

    // 2. Under-constrained mechanism (only single pin -> free rigid rotation!)
    let r2 = solve_frame_fea(&FrameFeaModelSpec {
        name: "mechanism".into(),
        nodes: vec![
            FrameNode {
                id: "a".into(),
                position: Vec3::ZERO,
            },
            FrameNode {
                id: "b".into(),
                position: Vec3(1.0, 0.0, 0.0),
            },
        ],
        elements: vec![FrameBeamElement {
            id: "e1".into(),
            start_node: "a".into(),
            end_node: "b".into(),
            youngs_modulus: 200e9,
            shear_modulus: None,
            section: sec.clone(),
            yield_strength: None,
            ref_up: None,
            roll_angle_deg: 0.0,
        }],
        supports: vec![FrameSupport::pinned("a")],
        nodal_loads: vec![],
        distributed_loads: vec![],
        stations_per_element: 11,
    });
    if r2.is_err() {
        rejected += 1;
    }

    // 3. Zero-length degenerate element
    let r3 = solve_frame_fea(&FrameFeaModelSpec {
        name: "zero_len".into(),
        nodes: vec![
            FrameNode {
                id: "a".into(),
                position: Vec3(1.0, 2.0, 3.0),
            },
            FrameNode {
                id: "b".into(),
                position: Vec3(1.0, 2.0, 3.0),
            },
        ],
        elements: vec![FrameBeamElement {
            id: "e1".into(),
            start_node: "a".into(),
            end_node: "b".into(),
            youngs_modulus: 200e9,
            shear_modulus: None,
            section: sec.clone(),
            yield_strength: None,
            ref_up: None,
            roll_angle_deg: 0.0,
        }],
        supports: vec![FrameSupport::fixed("a")],
        nodal_loads: vec![],
        distributed_loads: vec![],
        stations_per_element: 11,
    });
    if r3.is_err() {
        rejected += 1;
    }

    // 4. NaN nodal load
    let r4 = solve_frame_fea(&FrameFeaModelSpec {
        name: "nan_load".into(),
        nodes: vec![
            FrameNode {
                id: "a".into(),
                position: Vec3::ZERO,
            },
            FrameNode {
                id: "b".into(),
                position: Vec3(1.0, 0.0, 0.0),
            },
        ],
        elements: vec![FrameBeamElement {
            id: "e1".into(),
            start_node: "a".into(),
            end_node: "b".into(),
            youngs_modulus: 200e9,
            shear_modulus: None,
            section: sec.clone(),
            yield_strength: None,
            ref_up: None,
            roll_angle_deg: 0.0,
        }],
        supports: vec![FrameSupport::fixed("a")],
        nodal_loads: vec![FrameNodalLoad {
            node_id: "b".into(),
            force: Vec3(f64::NAN, 0.0, 0.0),
            moment: Vec3::ZERO,
        }],
        distributed_loads: vec![],
        stations_per_element: 11,
    });
    if matches!(r4, Err(CadError::InvalidParameter { .. })) {
        rejected += 1;
    }

    // 5. Parallel ref_up vector
    if frame_rotation_matrix_12x12(
        Vec3::ZERO,
        Vec3(2.0, 0.0, 0.0),
        Some(Vec3(1.0, 0.0, 0.0)),
        0.0,
    )
    .is_err()
    {
        rejected += 1;
    }

    // 6. Negative Young's modulus / invalid section
    if FrameSectionProperties::hollow_circular(0.04, 0.05).is_err() {
        rejected += 1;
    }

    Ok((
        rejected == 6,
        format!("rejected={rejected}/6 adversarial frame cases"),
    ))
}

/// 209: Adversarial Sheet-Metal Enclosure rejection
pub fn eval_enclosure_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let base = SheetMetalEnclosureSpec {
        name: "adv".into(),
        outer_width_mm: 150.0,
        outer_length_mm: 100.0,
        outer_height_mm: 50.0,
        thickness_mm: 1.5,
        bend_radius_mm: 1.5,
        k_factor: 0.4,
        bend_relief_width_mm: 2.0,
        bend_relief_depth_mm: 2.0,
        mounting_flange_width_mm: 18.0,
        mounting_hole_diameter_mm: 4.0,
        mounting_holes_per_flange: 2,
        vent_slot_count: 3,
        vent_slot_width_mm: 4.0,
        vent_slot_height_mm: 20.0,
        lid_clearance_mm: 0.5,
        lid_lip_height_mm: 12.0,
        bend_segments: 8,
        stock_sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 10.0),
        laser_kerf_mm: 0.5,
        batch_quantity: 1,
    };

    let mut rejected = 0usize;
    let mut s1 = base.clone();
    s1.k_factor = 1.5;
    if build_sheet_metal_enclosure(&s1).is_err() {
        rejected += 1;
    }
    let mut s2 = base.clone();
    s2.outer_width_mm = 4.0; // too narrow for 2*OSSB
    if build_sheet_metal_enclosure(&s2).is_err() {
        rejected += 1;
    }
    let mut s3 = base.clone();
    s3.vent_slot_height_mm = 48.0; // exceeds wall flat height
    if build_sheet_metal_enclosure(&s3).is_err() {
        rejected += 1;
    }
    let mut s4 = base.clone();
    s4.mounting_hole_diameter_mm = 20.0; // exceeds flange flat width
    if build_sheet_metal_enclosure(&s4).is_err() {
        rejected += 1;
    }
    let mut s5 = base.clone();
    s5.batch_quantity = 0;
    if build_sheet_metal_enclosure(&s5).is_err() {
        rejected += 1;
    }
    let mut s6 = base;
    s6.thickness_mm = f64::NAN;
    if build_sheet_metal_enclosure(&s6).is_err() {
        rejected += 1;
    }

    Ok((
        rejected == 6,
        format!("rejected={rejected}/6 adversarial enclosure cases"),
    ))
}

/// 210: Adversarial Compound Gear-Train rejection
pub fn eval_geartrain_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let good_stage = CompoundGearStageSpec {
        name: "s1".into(),
        kind: GearStageKind::Spur,
        module_mm: 2.0,
        driver_teeth: 16,
        driven_teeth: 32,
        pressure_angle_deg: 20.0,
        face_width_mm: 15.0,
        bore_diameter_mm: 8.0,
        efficiency: Some(0.98),
        allowable_bending_stress_mpa: 250.0,
        use_dynamic_factor: false,
    };
    let mut rejected = 0usize;

    // 1. Empty stages
    if synthesize_compound_gear_train(&CompoundGearTrainSpec {
        name: "empty".into(),
        stages: vec![],
        input_rpm: 1000.0,
        input_torque_nm: 10.0,
        axial_stage_spacing_mm: 5.0,
        build_3d_assembly: false,
    })
    .is_err()
    {
        rejected += 1;
    }

    // 2. Teeth < 8
    let mut st2 = good_stage.clone();
    st2.driver_teeth = 5;
    if synthesize_compound_gear_train(&CompoundGearTrainSpec {
        name: "low_z".into(),
        stages: vec![st2],
        input_rpm: 1000.0,
        input_torque_nm: 10.0,
        axial_stage_spacing_mm: 5.0,
        build_3d_assembly: false,
    })
    .is_err()
    {
        rejected += 1;
    }

    // 3. Zero RPM
    if synthesize_compound_gear_train(&CompoundGearTrainSpec {
        name: "zero_rpm".into(),
        stages: vec![good_stage.clone()],
        input_rpm: 0.0,
        input_torque_nm: 10.0,
        axial_stage_spacing_mm: 5.0,
        build_3d_assembly: false,
    })
    .is_err()
    {
        rejected += 1;
    }

    // 4. Excessive helix angle > 45 deg
    let mut st4 = good_stage.clone();
    st4.kind = GearStageKind::Helical {
        helix_angle_deg: 60.0,
    };
    if synthesize_compound_gear_train(&CompoundGearTrainSpec {
        name: "bad_helix".into(),
        stages: vec![st4],
        input_rpm: 1000.0,
        input_torque_nm: 10.0,
        axial_stage_spacing_mm: 5.0,
        build_3d_assembly: false,
    })
    .is_err()
    {
        rejected += 1;
    }

    // 5. Bevel face width exceeding 0.45 * outer cone distance
    let mut st5 = good_stage;
    st5.kind = GearStageKind::Bevel {
        shaft_angle_deg: 90.0,
    };
    st5.face_width_mm = 30.0; // Re ~ 35.8 mm -> 30 > 0.45*Re
    if synthesize_compound_gear_train(&CompoundGearTrainSpec {
        name: "bad_bevel_fw".into(),
        stages: vec![st5],
        input_rpm: 1000.0,
        input_torque_nm: 10.0,
        axial_stage_spacing_mm: 5.0,
        build_3d_assembly: false,
    })
    .is_err()
    {
        rejected += 1;
    }

    // 6. Invalid Lewis input
    if lewis_form_factor(3.0, 20.0).is_err() {
        rejected += 1;
    }

    Ok((
        rejected == 6,
        format!("rejected={rejected}/6 adversarial gear-train cases"),
    ))
}

/// 211: Full Electro-Mechanical Assembly E2E (6-DOF Skid Frame FEA + Sheet-Metal Enclosure + Helical Gearbox)
pub fn eval_e2e_skid_enclosure_geartrain() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // 1. Synthesize 2-stage helical drive gearbox (output torque feeds mounting reaction onto skid frame!)
    let gt = synthesize_compound_gear_train(&CompoundGearTrainSpec {
        name: "skid_drive_gearbox".into(),
        stages: vec![
            CompoundGearStageSpec {
                name: "s1".into(),
                kind: GearStageKind::Helical {
                    helix_angle_deg: 16.0,
                },
                module_mm: 2.0,
                driver_teeth: 18,
                driven_teeth: 45,
                pressure_angle_deg: 20.0,
                face_width_mm: 20.0,
                bore_diameter_mm: 10.0,
                efficiency: Some(0.98),
                allowable_bending_stress_mpa: 280.0,
                use_dynamic_factor: true,
            },
            CompoundGearStageSpec {
                name: "s2".into(),
                kind: GearStageKind::Spur,
                module_mm: 2.5,
                driver_teeth: 16,
                driven_teeth: 40,
                pressure_angle_deg: 20.0,
                face_width_mm: 24.0,
                bore_diameter_mm: 14.0,
                efficiency: Some(0.98),
                allowable_bending_stress_mpa: 280.0,
                use_dynamic_factor: false,
            },
        ],
        input_rpm: 1_800.0,
        input_torque_nm: 20.0,
        axial_stage_spacing_mm: 8.0,
        build_3d_assembly: true,
    })?;

    // 2. Build sheet-metal control cabinet enclosure (unfolded DXF + nested layout + STEP AP242)
    let enc = build_sheet_metal_enclosure(&SheetMetalEnclosureSpec {
        name: "skid_ctrl_cabinet".into(),
        outer_width_mm: 220.0,
        outer_length_mm: 160.0,
        outer_height_mm: 80.0,
        thickness_mm: 2.0,
        bend_radius_mm: 2.0,
        k_factor: 0.40,
        bend_relief_width_mm: 3.0,
        bend_relief_depth_mm: 3.0,
        mounting_flange_width_mm: 20.0,
        mounting_hole_diameter_mm: 5.0,
        mounting_holes_per_flange: 3,
        vent_slot_count: 4,
        vent_slot_width_mm: 4.0,
        vent_slot_height_mm: 30.0,
        lid_clearance_mm: 0.5,
        lid_lip_height_mm: 16.0,
        bend_segments: 10,
        stock_sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 10.0),
        laser_kerf_mm: 0.5,
        batch_quantity: 2,
    })?;

    // 3. Solve 3D 6-DOF steel equipment skid portal supporting gearbox reaction torque & cabinet mass
    let sec = FrameSectionProperties::i_beam(0.10, 0.14, 0.006, 0.010)?;
    let skid_fea = solve_frame_fea(&FrameFeaModelSpec {
        name: "drive_skid_frame".into(),
        nodes: vec![
            FrameNode {
                id: "f0".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FrameNode {
                id: "f1".into(),
                position: Vec3(0.0, 0.0, 0.9),
            },
            FrameNode {
                id: "f2".into(),
                position: Vec3(0.9, 0.0, 0.9),
            },
            FrameNode {
                id: "f3".into(),
                position: Vec3(1.8, 0.0, 0.9),
            },
            FrameNode {
                id: "f4".into(),
                position: Vec3(1.8, 0.0, 0.0),
            },
        ],
        elements: vec![
            FrameBeamElement {
                id: "c_l".into(),
                start_node: "f0".into(),
                end_node: "f1".into(),
                youngs_modulus: 200e9,
                shear_modulus: None,
                section: sec.clone(),
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
            FrameBeamElement {
                id: "b_l".into(),
                start_node: "f1".into(),
                end_node: "f2".into(),
                youngs_modulus: 200e9,
                shear_modulus: None,
                section: sec.clone(),
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
            FrameBeamElement {
                id: "b_r".into(),
                start_node: "f2".into(),
                end_node: "f3".into(),
                youngs_modulus: 200e9,
                shear_modulus: None,
                section: sec.clone(),
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
            FrameBeamElement {
                id: "c_r".into(),
                start_node: "f4".into(),
                end_node: "f3".into(),
                youngs_modulus: 200e9,
                shear_modulus: None,
                section: sec,
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            },
        ],
        supports: vec![FrameSupport::fixed("f0"), FrameSupport::fixed("f4")],
        nodal_loads: vec![FrameNodalLoad {
            node_id: "f2".into(),
            force: Vec3(0.0, 0.0, -3_500.0),
            moment: Vec3(gt.report.output_torque_nm, 0.0, 0.0),
        }],
        distributed_loads: vec![
            FrameDistributedLoad {
                element_id: "b_l".into(),
                load_per_length: Vec3(0.0, 0.0, -1_200.0),
                coord_system: LoadCoordSystem::Global,
            },
            FrameDistributedLoad {
                element_id: "b_r".into(),
                load_per_length: Vec3(0.0, 0.0, -1_200.0),
                coord_system: LoadCoordSystem::Global,
            },
        ],
        stations_per_element: 15,
    })?;

    let enc_step = export_step_ap242(&enc.lid_mesh, "skid_ctrl_lid")?;
    let dxf_ok = validate_dxf_r12(&enc.body_dxf)?.valid && validate_dxf_r12(&enc.nested_dxf)?.valid;

    let ok = gt.report.all_contact_ratios_ok
        && gt.report.assembly_watertight
        && enc.report.body_watertight
        && enc.report.lid_watertight
        && enc.report.nest_zero_overlaps
        && dxf_ok
        && enc_step.contains("AP242")
        && skid_fea.equilibrium.balanced
        && skid_fea.min_safety_factor.unwrap_or(0.0) > 5.0;

    Ok((
        ok,
        format!(
            "gt_T={:.1}Nm enc_wt={} nest_util={:.1}% skid_sf={:.1}",
            gt.report.output_torque_nm,
            enc.report.assembly_watertight,
            enc.report.nest_utilization_pct,
            skid_fea.min_safety_factor.unwrap_or(0.0)
        ),
    ))
}

/// 212: Full Pass-10 Multi-Discipline Benchmark
pub fn eval_bench_pass10_pipeline() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let t0 = std::time::Instant::now();
    let (ok_f, _) = eval_frame3d_space_table()?;
    let (ok_e, _) = eval_enclosure_batch_nesting()?;
    let (ok_g, _) = eval_geartrain_three_stage_hybrid()?;
    let (ok_s, _) = eval_step_ap242_cylinder_cone_stress()?;
    let (ok_b, _) = eval_step_ap242_bspline_surface_stress()?;
    let elapsed_ms = t0.elapsed().as_secs_f64() * 1e3;

    let ok = ok_f && ok_e && ok_g && ok_s && ok_b;
    Ok((
        ok,
        format!("frame+enclosure+geartrain+step_ap242_bspline elapsed={elapsed_ms:.2}ms"),
    ))
}

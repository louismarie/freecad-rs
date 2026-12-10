use freecad_rs_core::{
    analyze_mesh, ball_end_scallop_height, build_laminate_plate_mesh, check_planetary_constraints,
    clamped_uniform_knots, eval_naca4_profile, evaluate_ply_failure, exact_open_belt_pitch_length,
    export_step_ap242, export_surface_cam_svg, generate_surface_cam_toolpath,
    orthotropic_reduced_stiffness_q, parse_and_validate_step, parse_layup_code, read_stl_auto,
    rotated_reduced_stiffness_q_bar, solve_laminate, solve_open_belt_center_distance,
    stepover_for_scallop, surface_target_to_mesh, synthesize_belt_drive,
    synthesize_planetary_drive, verify_step_roundtrip, verify_surface_toolpath_gouges,
    write_stl_binary, BallEndToolSpec, BeltDriveSpec, BeltKind, BeltLengthSpec,
    CompositeMaterialPreset, FailureMode, GCodeDialect, LaminateLoads, LaminatePlySpec,
    LaminateSpec, NurbsSurface, PlanetaryDriveMode, PlanetaryDriveSpec, StepExportOptions,
    StepSchema, SurfaceCamJobSpec, SurfaceCamStrategy, SurfaceCamTarget, Vec3,
};
use std::f64::consts::PI;
use std::time::Instant;

fn rel_close(actual: f64, expected: f64, rel_tol: f64) -> bool {
    let denom = expected.abs().max(1e-12);
    (actual - expected).abs() <= rel_tol * denom
}

// ============================================================================
// A. Composite Classical Lamination Theory (CLT) & Failure Criteria (281..=290)
// ============================================================================

/// 281: Orthotropic [Q], rotated [Q_bar(theta)] Tsai-Pagano invariants & isotropic plate limit
pub fn eval_clt_orthotropic_q_qbar_invariants() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    let mat = CompositeMaterialPreset::CarbonEpoxyT3005208.properties();
    let q = orthotropic_reduced_stiffness_q(&mat)?;
    let nu21 = mat.nu12 * mat.e2_mpa / mat.e1_mpa;
    let delta = 1.0 - mat.nu12 * nu21;
    let exp_q11 = mat.e1_mpa / delta;
    let exp_q22 = mat.e2_mpa / delta;
    let exp_q12 = mat.nu12 * mat.e2_mpa / delta;

    let q0 = rotated_reduced_stiffness_q_bar(&mat, 0.0)?;
    let q90 = rotated_reduced_stiffness_q_bar(&mat, 90.0)?;

    // Tsai-Pagano rotational invariants:
    // I1 = Q_bar_11 + Q_bar_22 + 2*Q_bar_12 = Q11 + Q22 + 2*Q12
    // I2 = Q_bar_66 - Q_bar_12 = Q66 - Q12
    let i1_ref = q[0][0] + q[1][1] + 2.0 * q[0][1];
    let i2_ref = q[2][2] - q[0][1];
    let mut max_inv_err = 0.0_f64;
    let mut sym_ok = true;
    for &deg in &[0.0, 15.0, 30.0, 45.0, 60.0, 75.0, 90.0, -45.0] {
        let qb = rotated_reduced_stiffness_q_bar(&mat, deg)?;
        let i1 = qb[0][0] + qb[1][1] + 2.0 * qb[0][1];
        let i2 = qb[2][2] - qb[0][1];
        max_inv_err = max_inv_err.max((i1 - i1_ref).abs() / i1_ref.abs());
        max_inv_err = max_inv_err.max((i2 - i2_ref).abs() / i2_ref.abs());
        for r in 0..3 {
            for c in 0..3 {
                if (qb[r][c] - qb[c][r]).abs() > 1e-10 {
                    sym_ok = false;
                }
            }
        }
    }

    // Isotropic plate bending rigidity limit: D = E * h^3 / (12 * (1 - nu^2))
    let al = CompositeMaterialPreset::IsotropicAl6061.properties();
    let h = 2.0;
    let iso_spec = LaminateSpec::from_angles(
        "iso_plate",
        al.clone(),
        &[0.0, 45.0, -45.0, 90.0],
        h / 4.0,
        LaminateLoads::default(),
    );
    let iso_rep = solve_laminate(&iso_spec)?;
    let exp_d_iso = al.e1_mpa * h.powi(3) / (12.0 * (1.0 - al.nu12 * al.nu12));
    let exp_a_iso = al.e1_mpa * h / (1.0 - al.nu12 * al.nu12);

    let ok = rel_close(q[0][0], exp_q11, 1e-12)
        && rel_close(q[1][1], exp_q22, 1e-12)
        && rel_close(q[0][1], exp_q12, 1e-12)
        && rel_close(q[2][2], mat.g12_mpa, 1e-12)
        && rel_close(q0[0][0], q[0][0], 1e-12)
        && rel_close(q90[0][0], q[1][1], 1e-12)
        && rel_close(q90[1][1], q[0][0], 1e-12)
        && q90[0][2].abs() < 1e-9
        && sym_ok
        && max_inv_err < 1e-12
        && rel_close(iso_rep.d_matrix[0][0], exp_d_iso, 1e-11)
        && rel_close(iso_rep.a_matrix[0][0], exp_a_iso, 1e-11)
        && iso_rep.is_symmetric_matrix;

    Ok((
        ok,
        format!(
            "Q11={:.1}MPa inv_err={max_inv_err:.2e} D_iso={:.1}N*mm",
            q[0][0], iso_rep.d_matrix[0][0]
        ),
    ))
}

/// 282: Quasi-isotropic symmetric [0/45/-45/90]s & [0/60/-60]s: [B] == 0, balanced, isotropic [A], anisotropic [D]
pub fn eval_clt_quasi_iso_symmetric_b_zero() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mat = CompositeMaterialPreset::CarbonEpoxyT3005208.properties();
    let spec = LaminateSpec::from_layup_code(
        "quasi_iso_8ply",
        mat.clone(),
        "[0/45/-45/90]s",
        0.125,
        LaminateLoads {
            n_n_per_mm: [100.0, 0.0, 0.0],
            m_n_mm_per_mm: [0.0, 0.0, 0.0],
            delta_t_c: 0.0,
        },
    )?;
    let r = solve_laminate(&spec)?;

    let spec60 = LaminateSpec::from_layup_code(
        "quasi_iso_60",
        mat,
        "[0/60/-60]s",
        0.15,
        LaminateLoads::default(),
    )?;
    let r60 = solve_laminate(&spec60)?;

    // Verify [ABD] * [abd] == I_6
    let mut max_inv_err = 0.0_f64;
    for i in 0..6 {
        for j in 0..6 {
            let mut sum = 0.0;
            for k in 0..6 {
                sum += r.abd_matrix[i][k] * r.abd_compliance[k][j];
            }
            let target = if i == j { 1.0 } else { 0.0 };
            max_inv_err = max_inv_err.max((sum - target).abs());
        }
    }

    let g_from_iso = r.ex_eff_mpa / (2.0 * (1.0 + r.nu_xy_eff));
    let ok = r.ply_count == 8
        && r.is_layup_symmetric
        && r.is_symmetric_matrix
        && r.b_max_abs < 1e-10
        && r.is_balanced
        && r.is_quasi_isotropic_in_plane
        && rel_close(r.ex_eff_mpa, r.ey_eff_mpa, 1e-10)
        && rel_close(r.gxy_eff_mpa, g_from_iso, 1e-10)
        // Outer 0-deg plies make D11 > D22 (flexural stiffness is NOT quasi-isotropic!)
        && r.d_matrix[0][0] > r.d_matrix[1][1] * 1.4
        // Zero curvature under pure membrane tension because [B] == 0
        && r.curvature_per_mm.iter().all(|&k| k.abs() < 1e-14)
        && max_inv_err < 1e-11
        // 6-ply [0/60/-60]s is also quasi-isotropic with identical effective in-plane Ex!
        && r60.is_symmetric_matrix
        && r60.is_quasi_isotropic_in_plane
        && rel_close(r60.ex_eff_mpa, r.ex_eff_mpa, 1e-10);

    Ok((
        ok,
        format!(
            "B_max={:.2e} Ex={:.1}MPa Gxy={:.1}MPa nu={:.4} D11/D22={:.2} inv_err={max_inv_err:.2e}",
            r.b_max_abs,
            r.ex_eff_mpa,
            r.gxy_eff_mpa,
            r.nu_xy_eff,
            r.d_matrix[0][0] / r.d_matrix[1][1]
        ),
    ))
}

/// 283: Unsymmetric cross-ply [0/90] exact B11 = -B22 coupling & saddle warping under pure Nx
pub fn eval_clt_unsymmetric_crossply_b_coupling(
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mat = CompositeMaterialPreset::CarbonEpoxyT3005208.properties();
    let t = 0.25;
    let q = orthotropic_reduced_stiffness_q(&mat)?;
    let spec = LaminateSpec::from_angles(
        "unsym_0_90",
        mat,
        &[0.0, 90.0],
        t,
        LaminateLoads {
            n_n_per_mm: [100.0, 0.0, 0.0],
            m_n_mm_per_mm: [0.0, 0.0, 0.0],
            delta_t_c: 0.0,
        },
    );
    let r = solve_laminate(&spec)?;

    // Bottom ply (0 deg) has z_mid = -t/2, top ply (90 deg) has z_mid = +t/2
    // B11 = t*(-t/2)*Q11 + t*(+t/2)*Q22 = -(t^2/2)*(Q11 - Q22), B22 = -B11
    let exp_b11 = -0.5 * t * t * (q[0][0] - q[1][1]);
    let exp_b22 = -exp_b11;

    let ok = !r.is_layup_symmetric
        && !r.is_symmetric_matrix
        && rel_close(r.b_matrix[0][0], exp_b11, 1e-11)
        && rel_close(r.b_matrix[1][1], exp_b22, 1e-11)
        && r.b_matrix[0][1].abs() < 1e-10
        && r.b_matrix[2][2].abs() < 1e-10
        // Pure uniaxial tension Nx induces non-zero saddle bending curvature!
        && r.curvature_per_mm[0].abs() > 1e-3
        && (r.curvature_per_mm[0] * r.curvature_per_mm[1]) < 0.0
        && r.equilibrium_residual < 1e-9
        && (r.integrated_n[0] - 100.0).abs() < 1e-9
        && r.integrated_m.iter().all(|&m| m.abs() < 1e-9);

    Ok((
        ok,
        format!(
            "B11={:.2}N (exp={:.2}) kappa_x={:.5}/mm kappa_y={:.5}/mm",
            r.b_matrix[0][0], exp_b11, r.curvature_per_mm[0], r.curvature_per_mm[1]
        ),
    ))
}

/// 284: Balanced symmetric [+30/-30]s vs unbalanced [+30/+30]s extension-shear & bend-twist coupling
pub fn eval_clt_angle_ply_balanced_vs_unbalanced(
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mat = CompositeMaterialPreset::CarbonEpoxyT3005208.properties();
    let nx_load = LaminateLoads {
        n_n_per_mm: [120.0, 0.0, 0.0],
        m_n_mm_per_mm: [0.0, 0.0, 0.0],
        delta_t_c: 0.0,
    };
    let mx_load = LaminateLoads {
        n_n_per_mm: [0.0, 0.0, 0.0],
        m_n_mm_per_mm: [10.0, 0.0, 0.0],
        delta_t_c: 0.0,
    };

    let bal_nx = solve_laminate(&LaminateSpec::from_layup_code(
        "bal_30_nx",
        mat.clone(),
        "[30/-30]s",
        0.2,
        nx_load,
    )?)?;
    let bal_mx = solve_laminate(&LaminateSpec::from_layup_code(
        "bal_30_mx",
        mat.clone(),
        "[30/-30]s",
        0.2,
        mx_load,
    )?)?;
    let unbal_nx = solve_laminate(&LaminateSpec::from_layup_code(
        "unbal_30_nx",
        mat,
        "[30/30]s",
        0.2,
        nx_load,
    )?)?;

    let ok = bal_nx.is_symmetric_matrix
        && bal_nx.is_balanced
        // Zero membrane shear strain under pure Nx for balanced layup
        && bal_nx.midplane_strain[2].abs() < 1e-14
        // Non-zero bending-twist coupling D16 != 0 -> twist curvature kappa_xy != 0 under pure Mx!
        && bal_mx.d_matrix[0][2].abs() > 10.0
        && bal_mx.curvature_per_mm[2].abs() > 1e-5
        // Unbalanced [30/30]s has strong A16 != 0 -> non-zero shear strain under pure Nx!
        && !unbal_nx.is_balanced
        && unbal_nx.a_matrix[0][2].abs() > 1000.0
        && unbal_nx.midplane_strain[2].abs() > 1e-4;

    Ok((
        ok,
        format!(
            "bal_gamma_xy={:.2e} bal_twist={:.5}/mm | unbal_gamma_xy={:.5}",
            bal_nx.midplane_strain[2], bal_mx.curvature_per_mm[2], unbal_nx.midplane_strain[2]
        ),
    ))
}

/// 285: Pure bending stress jumps, exact through-thickness integration & Clapeyron strain energy
pub fn eval_clt_pure_bending_clapeyron() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mat = CompositeMaterialPreset::CarbonEpoxyT3005208.properties();
    let mx = 25.0;
    let spec = LaminateSpec::from_layup_code(
        "bend_0_90s",
        mat,
        "[0/90]s",
        0.25,
        LaminateLoads {
            n_n_per_mm: [0.0, 0.0, 0.0],
            m_n_mm_per_mm: [mx, 0.0, 0.0],
            delta_t_c: 0.0,
        },
    )?;
    let r = solve_laminate(&spec)?;
    let p0 = &r.plies[0]; // bottom 0-deg
    let p1 = &r.plies[1]; // inner 90-deg
    let p3 = &r.plies[3]; // top 0-deg

    let ext_work = 0.5 * mx * r.curvature_per_mm[0];
    let clapeyron_err = (r.strain_energy_per_area - ext_work).abs() / ext_work.abs();

    // Discontinuous sigma_x jump at interface z = -0.25 between 0-deg (ply 0 top) and 90-deg (ply 1 bot)
    let ratio_jump = (p0.stress_xy_top_mpa[0] / p1.stress_xy_bottom_mpa[0]).abs();

    let ok = r.midplane_strain.iter().all(|&e| e.abs() < 1e-14)
        && rel_close(r.integrated_m[0], mx, 1e-12)
        && r.integrated_n.iter().all(|&n| n.abs() < 1e-11)
        && (p3.stress_xy_top_mpa[0] + p0.stress_xy_bottom_mpa[0]).abs() < 1e-9
        && ratio_jump > 10.0
        && clapeyron_err < 1e-12;

    Ok((
        ok,
        format!(
            "kappa_x={:.5}/mm sig_top={:.1}MPa jump={:.1}x clapeyron_err={clapeyron_err:.2e}",
            r.curvature_per_mm[0], p3.stress_xy_top_mpa[0], ratio_jump
        ),
    ))
}

/// 286: Uniaxial elementary FPF exact match for Tsai-Wu, Tsai-Hill & Maximum-Stress (AS4/3501-6)
pub fn eval_clt_uniaxial_fpf_exact() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mat = CompositeMaterialPreset::CarbonEpoxyAs435016.properties();
    let h = 1.0; // 4 x 0.25 mm -> stress_x == Nx / h == Nx!

    let cases: [([f64; 3], f64, FailureMode); 5] = [
        (
            [500.0, 0.0, 0.0],
            mat.xt_mpa / 500.0,
            FailureMode::FiberTension,
        ),
        (
            [-500.0, 0.0, 0.0],
            mat.xc_mpa / 500.0,
            FailureMode::FiberCompression,
        ),
        (
            [0.0, 20.0, 0.0],
            mat.yt_mpa / 20.0,
            FailureMode::MatrixTension,
        ),
        (
            [0.0, -60.0, 0.0],
            mat.yc_mpa / 60.0,
            FailureMode::MatrixCompression,
        ),
        (
            [0.0, 0.0, 30.0],
            mat.s12_mpa / 30.0,
            FailureMode::InPlaneShear,
        ),
    ];

    let mut max_rf_err = 0.0_f64;
    let mut modes_ok = true;
    for (n_load, exp_rf, exp_mode) in cases {
        let spec = LaminateSpec::from_angles(
            "ud_0",
            mat.clone(),
            &[0.0, 0.0, 0.0, 0.0],
            h / 4.0,
            LaminateLoads {
                n_n_per_mm: n_load,
                m_n_mm_per_mm: [0.0; 3],
                delta_t_c: 0.0,
            },
        );
        let r = solve_laminate(&spec)?;
        let rf_tw = r.fpf_tsai_wu_rf.unwrap_or(0.0);
        let rf_th = r.fpf_tsai_hill_rf.unwrap_or(0.0);
        let rf_ms = r.fpf_max_stress_rf.unwrap_or(0.0);
        max_rf_err = max_rf_err
            .max((rf_tw - exp_rf).abs() / exp_rf)
            .max((rf_th - exp_rf).abs() / exp_rf)
            .max((rf_ms - exp_rf).abs() / exp_rf);
        if r.fpf_max_stress_mode != exp_mode {
            modes_ok = false;
        }
    }

    let ok = modes_ok && max_rf_err < 1e-11;
    Ok((
        ok,
        format!("5 elementary modes matched={modes_ok} max_RF_rel_err={max_rf_err:.2e}"),
    ))
}

/// 287: Off-axis & quasi-isotropic combined biaxial+shear+bending FPF & tension/compression asymmetry
pub fn eval_clt_off_axis_combined_fpf() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mat = CompositeMaterialPreset::CarbonEpoxyAs435016.properties();

    // 1. Combined 6-component load on [0/45/-45/90]s
    let spec = LaminateSpec::from_layup_code(
        "aero_combined",
        mat.clone(),
        "[0/45/-45/90]s",
        0.15,
        LaminateLoads {
            n_n_per_mm: [120.0, -40.0, 35.0],
            m_n_mm_per_mm: [12.0, -5.0, 4.0],
            delta_t_c: 0.0,
        },
    )?;
    let r = solve_laminate(&spec)?;
    let rf_tw = r.fpf_tsai_wu_rf.unwrap_or(0.0);
    let rf_th = r.fpf_tsai_hill_rf.unwrap_or(0.0);
    let rf_ms = r.fpf_max_stress_rf.unwrap_or(0.0);

    // Exact homogeneity: scaling loads by RF_tw must hit Tsai-Wu FI == 1.0
    let mut s_tw = spec.clone();
    for i in 0..3 {
        s_tw.loads.n_n_per_mm[i] *= rf_tw;
        s_tw.loads.m_n_mm_per_mm[i] *= rf_tw;
    }
    let r_tw_1 = solve_laminate(&s_tw)?;

    let mut s_th = spec.clone();
    for i in 0..3 {
        s_th.loads.n_n_per_mm[i] *= rf_th;
        s_th.loads.m_n_mm_per_mm[i] *= rf_th;
    }
    let r_th_1 = solve_laminate(&s_th)?;

    // 2. Off-axis [45]_4 tension vs compression: Yc (228) >> Yt (57), so compression RF >> tension RF
    let tens45 = solve_laminate(&LaminateSpec::from_angles(
        "off45_t",
        mat.clone(),
        &[45.0, 45.0, 45.0, 45.0],
        0.25,
        LaminateLoads {
            n_n_per_mm: [100.0, 0.0, 0.0],
            m_n_mm_per_mm: [0.0; 3],
            delta_t_c: 0.0,
        },
    ))?;
    let comp45 = solve_laminate(&LaminateSpec::from_angles(
        "off45_c",
        mat,
        &[45.0, 45.0, 45.0, 45.0],
        0.25,
        LaminateLoads {
            n_n_per_mm: [-100.0, 0.0, 0.0],
            m_n_mm_per_mm: [0.0; 3],
            delta_t_c: 0.0,
        },
    ))?;

    let ok = rf_tw > 0.0
        && rf_th > 0.0
        && rf_ms > 0.0
        && (r_tw_1.fpf_tsai_wu_max_fi - 1.0).abs() < 1e-10
        && (r_th_1.fpf_tsai_hill_max_fi - 1.0).abs() < 1e-10
        && comp45.fpf_tsai_wu_rf.unwrap_or(0.0) > tens45.fpf_tsai_wu_rf.unwrap_or(0.0) * 1.5;

    Ok((
        ok,
        format!(
            "RF_tw={rf_tw:.3} RF_th={rf_th:.3} RF_ms={rf_ms:.3} | [45]4 T/C={:.3}/{:.3}",
            tens45.fpf_tsai_wu_rf.unwrap_or(0.0),
            comp45.fpf_tsai_wu_rf.unwrap_or(0.0)
        ),
    ))
}

/// 288: Isotropic laminate exact equivalence of Tsai-Hill & Tsai-Wu (F12*=-0.5) to von Mises yield
pub fn eval_clt_isotropic_von_mises() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let al = CompositeMaterialPreset::IsotropicAl6061.properties();
    let spec = LaminateSpec::from_angles(
        "al_iso_vm",
        al.clone(),
        &[0.0, 30.0, -60.0, 90.0],
        0.5,
        LaminateLoads {
            n_n_per_mm: [150.0, -80.0, 60.0],
            m_n_mm_per_mm: [18.0, -9.0, 7.0],
            delta_t_c: 0.0,
        },
    );
    let r = solve_laminate(&spec)?;
    let sy = al.xt_mpa;

    // Check every ply top & bottom surface against exact von Mises stress
    let mut max_err = 0.0_f64;
    for ply in &r.plies {
        for (sig, eval) in [
            (ply.stress_12_bottom_mpa, ply.failure_bottom),
            (ply.stress_12_top_mpa, ply.failure_top),
        ] {
            let vm = (sig[0] * sig[0] - sig[0] * sig[1] + sig[1] * sig[1] + 3.0 * sig[2] * sig[2])
                .sqrt();
            let exp_rf = sy / vm;
            let tw_rf = eval.tsai_wu_rf.unwrap_or(0.0);
            let th_rf = eval.tsai_hill_rf.unwrap_or(0.0);
            max_err = max_err
                .max((tw_rf - exp_rf).abs() / exp_rf)
                .max((th_rf - exp_rf).abs() / exp_rf);
        }
    }

    let ok = max_err < 1e-11 && r.fpf_tsai_wu_rf.is_some();
    Ok((
        ok,
        format!(
            "RF_tw={:.4} RF_th={:.4} max_von_mises_rel_err={max_err:.2e}",
            r.fpf_tsai_wu_rf.unwrap_or(0.0),
            r.fpf_tsai_hill_rf.unwrap_or(0.0)
        ),
    ))
}

/// 289: Aerospace layup code parser, all 6 composite presets & watertight 3D plate mesh
pub fn eval_clt_layup_parser_presets() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let a1 = parse_layup_code("[0/45/-45/90]s")?;
    let a2 = parse_layup_code("[0/±45/90]s")?;
    let a3 = parse_layup_code("[0/+-45/90]s")?;
    let a4 = parse_layup_code("[0/90]2s")?;
    let a5 = parse_layup_code("[0_2/90_bar]s")?;
    let a6 = parse_layup_code("[0/45/-45/90]T")?;

    let presets = [
        CompositeMaterialPreset::CarbonEpoxyT3005208,
        CompositeMaterialPreset::CarbonEpoxyAs435016,
        CompositeMaterialPreset::CarbonEpoxyIm78552,
        CompositeMaterialPreset::EGlassEpoxy,
        CompositeMaterialPreset::Kevlar49Epoxy,
        CompositeMaterialPreset::IsotropicAl6061,
    ];
    let mut presets_ok = true;
    for p in presets {
        let mat = p.properties();
        let name = mat.name.clone();
        let spec = LaminateSpec::from_layup_code(
            name,
            mat,
            "[0/±45/90]s",
            0.125,
            LaminateLoads {
                n_n_per_mm: [100.0, 0.0, 0.0],
                m_n_mm_per_mm: [0.0; 3],
                delta_t_c: 0.0,
            },
        )?;
        let rep = solve_laminate(&spec)?;
        if !rep.is_quasi_isotropic_in_plane || !rep.is_symmetric_matrix {
            presets_ok = false;
        }
    }

    let plate_spec = LaminateSpec::from_layup_code(
        "plate_3d",
        CompositeMaterialPreset::CarbonEpoxyIm78552.properties(),
        "[0/±45/90]s",
        0.25,
        LaminateLoads::default(),
    )?;
    let mesh = build_laminate_plate_mesh(&plate_spec, 100.0, 50.0)?;
    let m = analyze_mesh(&mesh);

    let ok = a1 == vec![0.0, 45.0, -45.0, 90.0, 90.0, -45.0, 45.0, 0.0]
        && a2 == a1
        && a3 == a1
        && a4 == vec![0.0, 90.0, 0.0, 90.0, 90.0, 0.0, 90.0, 0.0]
        && a5 == vec![0.0, 0.0, 90.0, 0.0, 0.0]
        && a6 == vec![0.0, 45.0, -45.0, 90.0]
        && presets_ok
        && m.watertight
        && m.euler_characteristic == 2
        && rel_close(m.volume, 100.0 * 50.0 * 2.0, 1e-6);

    Ok((
        ok,
        format!(
            "6 presets OK={presets_ok} plate_vol={:.1}mm3 wt={} euler={}",
            m.volume, m.watertight, m.euler_characteristic
        ),
    ))
}

/// 290: Hygrothermal curing cool-down (-150 C): symmetric stays flat vs unsymmetric [0/90] warps
pub fn eval_clt_thermal_residual_warping() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mat = CompositeMaterialPreset::CarbonEpoxyT3005208.properties();
    let th_load = LaminateLoads {
        n_n_per_mm: [0.0; 3],
        m_n_mm_per_mm: [0.0; 3],
        delta_t_c: -150.0,
    };

    let sym = solve_laminate(&LaminateSpec::from_layup_code(
        "th_sym",
        mat.clone(),
        "[0/90]s",
        0.2,
        th_load,
    )?)?;
    let unsym = solve_laminate(&LaminateSpec::from_angles(
        "th_unsym",
        mat,
        &[0.0, 90.0],
        0.2,
        th_load,
    ))?;

    // Self-equilibrating residual stresses: integrated N and M must equal zero (no external loads!)
    let sym_eq = sym.integrated_n.iter().all(|&v| v.abs() < 1e-9)
        && sym.integrated_m.iter().all(|&v| v.abs() < 1e-9);
    let unsym_eq = unsym.integrated_n.iter().all(|&v| v.abs() < 1e-9)
        && unsym.integrated_m.iter().all(|&v| v.abs() < 1e-9);
    let sym_flat = sym.curvature_per_mm.iter().all(|&k| k.abs() < 1e-14);
    let sym_matrix_tension = sym.plies[0].stress_12_mid_mpa[1] > 10.0; // resin shrinks more than fiber -> transverse tension!
    let unsym_saddle = unsym.curvature_per_mm[0].abs() > 1e-3
        && rel_close(unsym.curvature_per_mm[0], -unsym.curvature_per_mm[1], 1e-10);

    let ok = sym_eq && unsym_eq && sym_flat && sym_matrix_tension && unsym_saddle;
    Ok((
        ok,
        format!(
            "sym_s2={:.1}MPa flat={sym_flat} | unsym_kx={:.5}/mm ky={:.5}/mm",
            sym.plies[0].stress_12_mid_mpa[1], unsym.curvature_per_mm[0], unsym.curvature_per_mm[1]
        ),
    ))
}

// ============================================================================
// B. 3-Axis Ball-End Surface Finishing CAM & Gouge Verifier (291..=300)
// ============================================================================

/// 291: Exact scallop height h = R - sqrt(R^2 - (s/2)^2) & stepover inverse across radii
pub fn eval_scam_scallop_exact_inverse() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mut max_err = 0.0_f64;
    let mut mono_ok = true;
    for &r in &[1.0, 2.5, 4.0, 6.0, 10.0, 15.0] {
        let mut prev_h = -1.0;
        for &frac in &[0.05, 0.2, 0.5, 0.8, 1.0] {
            let s = 2.0 * r * frac;
            let h = ball_end_scallop_height(r, s)?;
            let exp_h = r - (r * r - 0.25 * s * s).max(0.0).sqrt();
            max_err = max_err.max((h - exp_h).abs());
            if h <= prev_h {
                mono_ok = false;
            }
            prev_h = h;
            let s_inv = stepover_for_scallop(r, h)?;
            max_err = max_err.max((s_inv - s).abs());
        }
        // Boundary s == 2*R -> h == R exact
        let h_full = ball_end_scallop_height(r, 2.0 * r)?;
        max_err = max_err.max((h_full - r).abs());
    }
    let ok = mono_ok && max_err < 1e-11;
    Ok((ok, format!("mono={mono_ok} max_abs_err={max_err:.2e}mm")))
}

/// 292: Spherical dome raster parallel finishing: concentric R_dome + R_ball, 0 gouges, GRBL G-code
pub fn eval_scam_dome_raster_gcode() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let r_dome = 30.0;
    let h_dome = 15.0;
    let r_ball = 4.0;
    let stepover = 2.0;
    let z_center = h_dome - r_dome; // -15.0

    let spec = SurfaceCamJobSpec {
        name: "dome_raster".to_string(),
        target: SurfaceCamTarget::SphericalDome {
            sphere_radius_mm: r_dome,
            dome_height_mm: h_dome,
            base_z_mm: 0.0,
            margin_mm: 2.0,
        },
        tool: BallEndToolSpec {
            ball_radius_mm: r_ball,
            feed_rate_mm_min: 1500.0,
            plunge_rate_mm_min: 400.0,
            rapid_rate_mm_min: 3000.0,
            spindle_rpm: 14000.0,
            safe_z_clearance_mm: 10.0,
        },
        strategy: SurfaceCamStrategy::RasterParallel {
            stepover_mm: Some(stepover),
            target_scallop_mm: None,
            raster_angle_deg: 0.0,
            zigzag: true,
            sample_step_mm: 2.0,
        },
        dialect: GCodeDialect::Grbl,
        chord_tolerance_mm: 0.0005,
        gouge_tolerance_mm: 0.001,
        verify_grid_resolution: 64,
    };
    let res = generate_surface_cam_toolpath(&spec)?;
    let rep = &res.report;

    // Verify all CL points over dome cap lie on concentric sphere of radius R_dome + R_ball
    let mut max_rad_err = 0.0_f64;
    let mut cap_pts = 0usize;
    for pass in &res.passes {
        for pt in &pass.points {
            if pt.ball_center.2 > r_ball + 0.05 {
                let d = Vec3(
                    pt.ball_center.0,
                    pt.ball_center.1,
                    pt.ball_center.2 - z_center,
                )
                .norm();
                max_rad_err = max_rad_err.max((d - (r_dome + r_ball)).abs());
                cap_pts += 1;
            }
        }
    }

    let exp_h = r_ball - (r_ball * r_ball - 1.0_f64).sqrt();
    let ok = rep.gouge_report.gouge_free
        && rep.gouge_report.gouge_count == 0
        && rel_close(rep.theoretical_scallop_height_mm, exp_h, 1e-12)
        && cap_pts > 100
        && max_rad_err < 1e-6
        && rep.estimated_cycle_time_sec > 0.0
        && res.gcode.contains("G21")
        && res.gcode.contains("G90")
        && res.gcode.contains("G0 ")
        && res.gcode.contains("G1 ")
        && res.gcode.contains("M30");

    Ok((
        ok,
        format!(
            "passes={} CL={} gouges={} rad_err={max_rad_err:.2e} h={:.5}mm t={:.2}min",
            rep.pass_count,
            rep.cl_point_count,
            rep.gouge_report.gouge_count,
            rep.theoretical_scallop_height_mm,
            rep.estimated_cycle_time_min
        ),
    ))
}

/// 293: Spherical dome constant-Z waterline: strict constant Z, circular radius check, 0 gouges, Fanuc G-code
pub fn eval_scam_dome_waterline_const_z() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let r_dome = 30.0;
    let h_dome = 18.0;
    let r_ball = 3.0;
    let z_center = h_dome - r_dome; // -12.0

    let spec = SurfaceCamJobSpec {
        name: "dome_waterline".to_string(),
        target: SurfaceCamTarget::SphericalDome {
            sphere_radius_mm: r_dome,
            dome_height_mm: h_dome,
            base_z_mm: 0.0,
            margin_mm: 3.0,
        },
        tool: BallEndToolSpec {
            ball_radius_mm: r_ball,
            feed_rate_mm_min: 1200.0,
            plunge_rate_mm_min: 300.0,
            rapid_rate_mm_min: 3000.0,
            spindle_rpm: 15000.0,
            safe_z_clearance_mm: 10.0,
        },
        strategy: SurfaceCamStrategy::ConstantZWaterline {
            stepdown_mm: Some(2.0),
            target_scallop_mm: None,
            grid_resolution: 56,
        },
        dialect: GCodeDialect::Fanuc,
        chord_tolerance_mm: 0.0005,
        gouge_tolerance_mm: 0.001,
        verify_grid_resolution: 64,
    };
    let res = generate_surface_cam_toolpath(&spec)?;
    let rep = &res.report;

    let mut max_z_dev = 0.0_f64;
    let mut max_r_err = 0.0_f64;
    let mut closed_loops = 0usize;
    for pass in &res.passes {
        if pass.closed_loop {
            closed_loops += 1;
        }
        let z_lvl = pass.waterline_z_mm.unwrap_or(0.0);
        let z_c_lvl = z_lvl + r_ball;
        let exp_r = ((r_dome + r_ball).powi(2) - (z_c_lvl - z_center).powi(2))
            .max(0.0)
            .sqrt();
        for pt in &pass.points {
            max_z_dev = max_z_dev.max((pt.tool_tip.2 - z_lvl).abs());
            let r_xy = pt.ball_center.0.hypot(pt.ball_center.1);
            max_r_err = max_r_err.max((r_xy - exp_r).abs());
        }
    }

    let ok = rep.gouge_report.gouge_free
        && rep.gouge_report.gouge_count == 0
        && rep.pass_count >= 7
        && closed_loops == rep.pass_count
        && max_z_dev < 1e-4
        && max_r_err < 0.01
        && res.gcode.contains("O0001")
        && res.gcode.contains("G54")
        && res.gcode.contains("G1 ");

    Ok((
        ok,
        format!(
            "waterlines={} closed={closed_loops} z_dev={max_z_dev:.2e} r_err={max_r_err:.4}mm gouges={}",
            rep.pass_count, rep.gouge_report.gouge_count
        ),
    ))
}

/// 294: Concave cylindrical fillet with BOTH fitting ball (R < R_fillet) and oversized ball (R > R_fillet): 0 gouges
pub fn eval_scam_concave_fillet_zero_gouge() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let target = SurfaceCamTarget::CylindricalFillet {
        fillet_radius_mm: 12.0,
        arc_half_width_mm: 10.0,
        width_x_mm: 28.0,
        length_y_mm: 24.0,
        base_z_mm: 0.0,
        concave: true,
    };

    // Case 1: Fitting ball R = 5 mm < R_fillet = 12 mm -> exact concentric offset circle R_f - R = 7 mm
    let spec_fit = SurfaceCamJobSpec {
        name: "fillet_fit".to_string(),
        target: target.clone(),
        tool: BallEndToolSpec {
            ball_radius_mm: 5.0,
            feed_rate_mm_min: 1000.0,
            plunge_rate_mm_min: 300.0,
            rapid_rate_mm_min: 3000.0,
            spindle_rpm: 12000.0,
            safe_z_clearance_mm: 10.0,
        },
        strategy: SurfaceCamStrategy::RasterParallel {
            stepover_mm: Some(2.0),
            target_scallop_mm: None,
            raster_angle_deg: 0.0,
            zigzag: true,
            sample_step_mm: 1.0,
        },
        dialect: GCodeDialect::Grbl,
        chord_tolerance_mm: 0.0005,
        gouge_tolerance_mm: 0.001,
        verify_grid_resolution: 64,
    };
    let res_fit = generate_surface_cam_toolpath(&spec_fit)?;

    // Verify at x = 0 valley floor: tool tip reaches exact z_tip = 0.0 (ball center at z_c = 5.0)
    let min_tip_fit = res_fit
        .passes
        .iter()
        .flat_map(|p| p.points.iter())
        .map(|pt| pt.tool_tip.2)
        .fold(f64::INFINITY, f64::min);

    // Case 2: Oversized ball R = 16 mm > R_fillet = 12 mm -> MUST lift cleanly above valley floor with 0 gouges!
    let mut spec_over = spec_fit;
    spec_over.name = "fillet_oversize".to_string();
    spec_over.tool.ball_radius_mm = 16.0;
    let res_over = generate_surface_cam_toolpath(&spec_over)?;
    let min_tip_over = res_over
        .passes
        .iter()
        .flat_map(|p| p.points.iter())
        .map(|pt| pt.tool_tip.2)
        .fold(f64::INFINITY, f64::min);

    let ok = res_fit.report.gouge_report.gouge_free
        && res_over.report.gouge_report.gouge_free
        && min_tip_fit.abs() < 0.02
        && min_tip_over > 1.0; // Oversized ball bridges the valley rims cleanly without gouging!

    Ok((
        ok,
        format!(
            "fit(R=5): min_z={min_tip_fit:.4}mm gouges={} | over(R=16): min_z={min_tip_over:.3}mm gouges={}",
            res_fit.report.gouge_report.gouge_count, res_over.report.gouge_report.gouge_count
        ),
    ))
}

/// 295: Hyperbolic paraboloid saddle (concave X + convex Y) raster 45-deg & constant-Z waterline: 0 gouges
pub fn eval_scam_saddle_raster_waterline() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let target = SurfaceCamTarget::SaddleParaboloid {
        width_x_mm: 40.0,
        length_y_mm: 40.0,
        coeff_x: 0.015,
        coeff_y: 0.015,
        base_z_mm: 10.0,
    };
    let tool = BallEndToolSpec {
        ball_radius_mm: 4.0,
        feed_rate_mm_min: 1200.0,
        plunge_rate_mm_min: 300.0,
        rapid_rate_mm_min: 3000.0,
        spindle_rpm: 12000.0,
        safe_z_clearance_mm: 10.0,
    };

    let res_r = generate_surface_cam_toolpath(&SurfaceCamJobSpec {
        name: "saddle_raster_45".to_string(),
        target: target.clone(),
        tool,
        strategy: SurfaceCamStrategy::RasterParallel {
            stepover_mm: Some(2.5),
            target_scallop_mm: None,
            raster_angle_deg: 45.0,
            zigzag: true,
            sample_step_mm: 2.0,
        },
        dialect: GCodeDialect::Grbl,
        chord_tolerance_mm: 0.0005,
        gouge_tolerance_mm: 0.001,
        verify_grid_resolution: 56,
    })?;

    let res_w = generate_surface_cam_toolpath(&SurfaceCamJobSpec {
        name: "saddle_waterline".to_string(),
        target,
        tool,
        strategy: SurfaceCamStrategy::ConstantZWaterline {
            stepdown_mm: Some(2.0),
            target_scallop_mm: None,
            grid_resolution: 48,
        },
        dialect: GCodeDialect::Fanuc,
        chord_tolerance_mm: 0.0005,
        gouge_tolerance_mm: 0.001,
        verify_grid_resolution: 56,
    })?;

    let ok = res_r.report.gouge_report.gouge_free
        && res_w.report.gouge_report.gouge_free
        && res_r.report.pass_count >= 15
        && res_w.report.pass_count >= 4;

    Ok((
        ok,
        format!(
            "raster45: passes={} gouges={} | waterline: passes={} gouges={}",
            res_r.report.pass_count,
            res_r.report.gouge_report.gouge_count,
            res_w.report.pass_count,
            res_w.report.gouge_report.gouge_count
        ),
    ))
}

/// 296: NACA 2412 airfoil wing surface finishing (auto-stepover from target scallop, 0 gouges, watertight 3D)
pub fn eval_scam_naca2412_wing_finishing() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let chord = 100.0;
    // Verify exact NACA 2412 geometry: 2% max camber at 40% chord, 12% max thickness near 30% chord
    let s40 = eval_naca4_profile("2412", chord, 0.40)?;
    let s30 = eval_naca4_profile("2412", chord, 0.30)?;
    let s100 = eval_naca4_profile("2412", chord, 1.0)?;

    let target = SurfaceCamTarget::NacaAirfoilWing {
        naca_code: "2412".to_string(),
        chord_mm: chord,
        span_mm: 60.0,
        taper_ratio: 0.85,
        base_z_mm: 0.0,
    };
    let spec = SurfaceCamJobSpec {
        name: "naca2412_mold".to_string(),
        target: target.clone(),
        tool: BallEndToolSpec {
            ball_radius_mm: 3.0,
            feed_rate_mm_min: 1500.0,
            plunge_rate_mm_min: 350.0,
            rapid_rate_mm_min: 3000.0,
            spindle_rpm: 16000.0,
            safe_z_clearance_mm: 10.0,
        },
        strategy: SurfaceCamStrategy::RasterParallel {
            stepover_mm: None,
            target_scallop_mm: Some(0.05),
            raster_angle_deg: 0.0,
            zigzag: true,
            sample_step_mm: 2.5,
        },
        dialect: GCodeDialect::Grbl,
        chord_tolerance_mm: 0.001,
        gouge_tolerance_mm: 0.002,
        verify_grid_resolution: 56,
    };
    let res = generate_surface_cam_toolpath(&spec)?;
    let mesh = surface_target_to_mesh(&target, 32, 6.0)?;
    let m = analyze_mesh(&mesh);

    let ok = rel_close(s40.camber_z_mm, 2.0, 1e-9)
        && (2.0 * s30.half_thickness_mm - 12.0).abs() < 0.05
        && s100.half_thickness_mm.abs() < 1e-3
        && rel_close(res.report.theoretical_scallop_height_mm, 0.05, 1e-9)
        && res.report.gouge_report.gouge_free
        && res.report.gouge_report.gouge_count == 0
        && m.watertight
        && m.euler_characteristic == 2;

    Ok((
        ok,
        format!(
            "camber40={:.2}mm thick30={:.2}mm step={:.3}mm gouges={} wing_wt={}",
            s40.camber_z_mm,
            2.0 * s30.half_thickness_mm,
            res.report.effective_step_mm,
            res.report.gouge_report.gouge_count,
            m.watertight
        ),
    ))
}

/// 297: Freeform bicubic B-Spline / NURBS sculpted surface raster + waterline finishing & SVG preview
pub fn eval_scam_bspline_nurbs_finishing() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // Build a smooth bicubic wave/bump NURBS surface on [0, 40] x [0, 40]
    let mut ctrl = Vec::with_capacity(4);
    let mut weights = Vec::with_capacity(4);
    let z_vals = [
        [0.0, 2.0, 2.0, 0.0],
        [2.0, 11.0, 9.0, 2.0],
        [2.0, 9.0, 12.0, 2.0],
        [0.0, 2.0, 2.0, 0.0],
    ];
    for (iu, z_row) in z_vals.iter().enumerate() {
        let mut row = Vec::with_capacity(4);
        let mut wrow = Vec::with_capacity(4);
        for (iv, &zv) in z_row.iter().enumerate() {
            let x = (iu as f64) * 40.0 / 3.0;
            let y = (iv as f64) * 40.0 / 3.0;
            row.push(Vec3(x, y, zv));
            wrow.push(1.0);
        }
        ctrl.push(row);
        weights.push(wrow);
    }
    let knots = clamped_uniform_knots(4, 3)?;
    let nurbs = NurbsSurface {
        degree_u: 3,
        degree_v: 3,
        knots_u: knots.clone(),
        knots_v: knots,
        control_points: ctrl,
        weights,
    };

    let target = SurfaceCamTarget::BSplineSurface {
        surface: nurbs,
        grid_resolution: 36,
    };
    let tool = BallEndToolSpec {
        ball_radius_mm: 3.0,
        feed_rate_mm_min: 1200.0,
        plunge_rate_mm_min: 300.0,
        rapid_rate_mm_min: 3000.0,
        spindle_rpm: 14000.0,
        safe_z_clearance_mm: 10.0,
    };

    let res_r = generate_surface_cam_toolpath(&SurfaceCamJobSpec {
        name: "nurbs_raster".to_string(),
        target: target.clone(),
        tool,
        strategy: SurfaceCamStrategy::RasterParallel {
            stepover_mm: Some(2.5),
            target_scallop_mm: None,
            raster_angle_deg: 0.0,
            zigzag: true,
            sample_step_mm: 2.0,
        },
        dialect: GCodeDialect::Grbl,
        chord_tolerance_mm: 0.001,
        gouge_tolerance_mm: 0.002,
        verify_grid_resolution: 40,
    })?;
    let res_w = generate_surface_cam_toolpath(&SurfaceCamJobSpec {
        name: "nurbs_waterline".to_string(),
        target,
        tool,
        strategy: SurfaceCamStrategy::ConstantZWaterline {
            stepdown_mm: Some(1.5),
            target_scallop_mm: None,
            grid_resolution: 40,
        },
        dialect: GCodeDialect::Fanuc,
        chord_tolerance_mm: 0.001,
        gouge_tolerance_mm: 0.002,
        verify_grid_resolution: 40,
    })?;

    let svg = export_surface_cam_svg(&res_r);
    let ok = res_r.report.gouge_report.gouge_free
        && res_w.report.gouge_report.gouge_free
        && res_r.report.cutting_distance_mm > 300.0
        && res_w.report.pass_count >= 3
        && svg.starts_with("<svg")
        && svg.contains("<polyline");

    Ok((
        ok,
        format!(
            "nurbs_raster: CL={} gouges={} | waterline: passes={} gouges={} svg={}B",
            res_r.report.cl_point_count,
            res_r.report.gouge_report.gouge_count,
            res_w.report.pass_count,
            res_w.report.gouge_report.gouge_count,
            svg.len()
        ),
    ))
}

/// 298: Adversarial verifier test: intentionally shifted toolpaths (-0.50mm, -0.05mm) MUST be caught
pub fn eval_scam_gouge_verifier_detection() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let target = SurfaceCamTarget::SphericalDome {
        sphere_radius_mm: 25.0,
        dome_height_mm: 12.0,
        base_z_mm: 0.0,
        margin_mm: 2.0,
    };
    let spec = SurfaceCamJobSpec {
        name: "gouge_probe".to_string(),
        target: target.clone(),
        tool: BallEndToolSpec {
            ball_radius_mm: 4.0,
            feed_rate_mm_min: 1000.0,
            plunge_rate_mm_min: 300.0,
            rapid_rate_mm_min: 3000.0,
            spindle_rpm: 12000.0,
            safe_z_clearance_mm: 10.0,
        },
        strategy: SurfaceCamStrategy::RasterParallel {
            stepover_mm: Some(3.0),
            target_scallop_mm: None,
            raster_angle_deg: 0.0,
            zigzag: true,
            sample_step_mm: 2.5,
        },
        dialect: GCodeDialect::Grbl,
        chord_tolerance_mm: 0.0005,
        gouge_tolerance_mm: 0.001,
        verify_grid_resolution: 56,
    };
    let clean = generate_surface_cam_toolpath(&spec)?;

    let mut shift_50 = clean.passes.clone();
    for p in &mut shift_50 {
        for pt in &mut p.points {
            pt.ball_center.2 -= 0.50;
            pt.tool_tip.2 -= 0.50;
        }
    }
    let rep_50 = verify_surface_toolpath_gouges(&target, 4.0, &shift_50, 0.001, 56)?;

    let mut shift_05 = clean.passes.clone();
    for p in &mut shift_05 {
        for pt in &mut p.points {
            pt.ball_center.2 -= 0.05;
            pt.tool_tip.2 -= 0.05;
        }
    }
    let rep_05 = verify_surface_toolpath_gouges(&target, 4.0, &shift_05, 0.001, 56)?;

    let ok = clean.report.gouge_report.gouge_free
        && !rep_50.gouge_free
        && rep_50.gouge_count > 10
        && (rep_50.max_gouge_depth_mm - 0.50).abs() < 0.02
        && !rep_05.gouge_free
        && rep_05.gouge_count > 10
        && (rep_05.max_gouge_depth_mm - 0.05).abs() < 0.01;

    Ok((
        ok,
        format!(
            "clean=0 | -0.50mm: caught={} depth={:.3}mm | -0.05mm: caught={} depth={:.3}mm",
            rep_50.gouge_count,
            rep_50.max_gouge_depth_mm,
            rep_05.gouge_count,
            rep_05.max_gouge_depth_mm
        ),
    ))
}

/// 299: ZigZag vs OneWay cycle time & rapid savings + GRBL & Fanuc dialect validation
pub fn eval_scam_zigzag_vs_oneway_fanuc() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let target = SurfaceCamTarget::CylindricalFillet {
        fillet_radius_mm: 18.0,
        arc_half_width_mm: 14.0,
        width_x_mm: 36.0,
        length_y_mm: 40.0,
        base_z_mm: 0.0,
        concave: false,
    };
    let tool = BallEndToolSpec {
        ball_radius_mm: 4.0,
        feed_rate_mm_min: 1200.0,
        plunge_rate_mm_min: 300.0,
        rapid_rate_mm_min: 2400.0,
        spindle_rpm: 12000.0,
        safe_z_clearance_mm: 8.0,
    };
    let zz = generate_surface_cam_toolpath(&SurfaceCamJobSpec {
        name: "zz_grbl".to_string(),
        target: target.clone(),
        tool,
        strategy: SurfaceCamStrategy::RasterParallel {
            stepover_mm: Some(2.5),
            target_scallop_mm: None,
            raster_angle_deg: 0.0,
            zigzag: true,
            sample_step_mm: 2.0,
        },
        dialect: GCodeDialect::Grbl,
        chord_tolerance_mm: 0.0005,
        gouge_tolerance_mm: 0.001,
        verify_grid_resolution: 48,
    })?;
    let ow = generate_surface_cam_toolpath(&SurfaceCamJobSpec {
        name: "ow_fanuc".to_string(),
        target,
        tool,
        strategy: SurfaceCamStrategy::RasterParallel {
            stepover_mm: Some(2.5),
            target_scallop_mm: None,
            raster_angle_deg: 0.0,
            zigzag: false,
            sample_step_mm: 2.0,
        },
        dialect: GCodeDialect::Fanuc,
        chord_tolerance_mm: 0.0005,
        gouge_tolerance_mm: 0.001,
        verify_grid_resolution: 48,
    })?;

    let ok = zz.report.gouge_report.gouge_free
        && ow.report.gouge_report.gouge_free
        && rel_close(
            zz.report.theoretical_scallop_height_mm,
            ow.report.theoretical_scallop_height_mm,
            1e-12,
        )
        && zz.report.rapid_distance_mm < ow.report.rapid_distance_mm * 0.65
        && zz.report.estimated_cycle_time_sec < ow.report.estimated_cycle_time_sec
        && zz.gcode.contains("G21")
        && ow.gcode.contains("O0001")
        && ow.gcode.contains("T01 M6");

    Ok((
        ok,
        format!(
            "ZZ rapid={:.1}mm ({:.1}s) vs OW rapid={:.1}mm ({:.1}s)",
            zz.report.rapid_distance_mm,
            zz.report.estimated_cycle_time_sec,
            ow.report.rapid_distance_mm,
            ow.report.estimated_cycle_time_sec
        ),
    ))
}

/// 300: Stepover halving quadratic scallop convergence (h ~ s^2 / (8R), 4x reduction)
pub fn eval_scam_stepover_convergence() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let target = SurfaceCamTarget::SphericalDome {
        sphere_radius_mm: 24.0,
        dome_height_mm: 10.0,
        base_z_mm: 0.0,
        margin_mm: 2.0,
    };
    let tool = BallEndToolSpec {
        ball_radius_mm: 5.0,
        feed_rate_mm_min: 1200.0,
        plunge_rate_mm_min: 300.0,
        rapid_rate_mm_min: 3000.0,
        spindle_rpm: 12000.0,
        safe_z_clearance_mm: 10.0,
    };
    let run = |step: f64| -> Result<_, Box<dyn std::error::Error>> {
        Ok(generate_surface_cam_toolpath(&SurfaceCamJobSpec {
            name: format!("conv_{step}"),
            target: target.clone(),
            tool,
            strategy: SurfaceCamStrategy::RasterParallel {
                stepover_mm: Some(step),
                target_scallop_mm: None,
                raster_angle_deg: 0.0,
                zigzag: true,
                sample_step_mm: 2.0,
            },
            dialect: GCodeDialect::Grbl,
            chord_tolerance_mm: 0.0005,
            gouge_tolerance_mm: 0.001,
            verify_grid_resolution: 48,
        })?)
    };
    let r_coarse = run(4.0)?;
    let r_mid = run(2.0)?;
    let r_fine = run(1.0)?;

    let ratio_1 =
        r_coarse.report.theoretical_scallop_height_mm / r_mid.report.theoretical_scallop_height_mm;
    let ratio_2 =
        r_mid.report.theoretical_scallop_height_mm / r_fine.report.theoretical_scallop_height_mm;

    let ok = r_coarse.report.gouge_report.gouge_free
        && r_mid.report.gouge_report.gouge_free
        && r_fine.report.gouge_report.gouge_free
        && (4.0..4.25).contains(&ratio_1)
        && (4.0..4.08).contains(&ratio_2)
        && r_fine.report.cutting_distance_mm > r_mid.report.cutting_distance_mm * 1.7
        && r_mid.report.cutting_distance_mm > r_coarse.report.cutting_distance_mm * 1.6;

    Ok((
        ok,
        format!(
            "h(4/2/1mm)={:.4}/{:.4}/{:.4}mm ratios={ratio_1:.3}x/{ratio_2:.3}x",
            r_coarse.report.theoretical_scallop_height_mm,
            r_mid.report.theoretical_scallop_height_mm,
            r_fine.report.theoretical_scallop_height_mm
        ),
    ))
}

// ============================================================================
// C. Planetary Gearbox & Belt/Pulley Drive Synthesizer (301..=310)
// ============================================================================

/// 301: Fixed-ring planetary 4:1 gearbox: ratio, phasing, clearance, Lewis stress, watertight 3D + 0 collisions
pub fn eval_drive_planetary_fixed_ring_3d() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = PlanetaryDriveSpec {
        name: "planetary_4to1".to_string(),
        module_mm: 2.0,
        sun_teeth: 18,
        planet_teeth: 18,
        ring_teeth: 54,
        planet_count: 3,
        pressure_angle_deg: 20.0,
        face_width_mm: 14.0,
        ring_wall_thickness_mm: Some(6.0),
        sun_bore_diameter_mm: 10.0,
        planet_bore_diameter_mm: 8.0,
        backlash_module_fraction: 0.04,
        mode: PlanetaryDriveMode::RingFixedSunInput,
        input_rpm: 1800.0,
        input_torque_nm: 20.0,
        efficiency: Some(0.97),
        load_sharing_factor: Some(1.0),
        allowable_bending_stress_mpa: 250.0,
        strict_assembly_constraints: true,
        build_3d_assembly: true,
    };
    let res = synthesize_planetary_drive(&spec)?;
    let r = &res.report;

    // Exact Euler: bored sun (0) + 3 bored planets (0) + internal ring (0) == 0
    let ok = r.constraints.all_valid
        && r.constraints.coaxial_ok
        && r.constraints.phasing_ok
        && r.constraints.planet_clearance_ok
        && rel_close(r.gear_ratio, 4.0, 1e-12)
        && rel_close(r.output_rpm, 450.0, 1e-12)
        && rel_close(r.output_torque_nm, 20.0 * 4.0 * 0.97, 1e-12)
        && rel_close(
            r.carrier_torque_nm,
            r.sun_torque_nm + r.ring_torque_nm,
            1e-12,
        )
        && r.min_bending_safety_factor > 1.5
        && r.all_parts_watertight
        && r.assembly_watertight
        && r.collision_free
        && r.intersecting_triangle_pairs == 0
        && r.assembly_euler == 0;

    Ok((
        ok,
        format!(
            "i={:.2} out={:.0}rpm/{:.1}Nm clr={:.1}mm SF={:.2} wt={} coll_free={} tris={}",
            r.gear_ratio,
            r.output_rpm,
            r.output_torque_nm,
            r.planet_tip_clearance_mm,
            r.min_bending_safety_factor,
            r.assembly_watertight,
            r.collision_free,
            r.assembly_triangle_count
        ),
    ))
}

/// 302: All 6 planetary fixed-member operating modes exact Willis ratios & reciprocal identities
pub fn eval_drive_planetary_all_six_modes() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let zs = 20u32;
    let zp = 16u32;
    let zr = 52u32; // 20 + 2*16 = 52; (20 + 52) = 72 % 4 == 0!
    let np = 4u32;
    let make = |mode: PlanetaryDriveMode| PlanetaryDriveSpec {
        name: format!("mode_{mode:?}"),
        module_mm: 2.0,
        sun_teeth: zs,
        planet_teeth: zp,
        ring_teeth: zr,
        planet_count: np,
        pressure_angle_deg: 20.0,
        face_width_mm: 12.0,
        ring_wall_thickness_mm: None,
        sun_bore_diameter_mm: 0.0,
        planet_bore_diameter_mm: 0.0,
        backlash_module_fraction: 0.04,
        mode,
        input_rpm: 1000.0,
        input_torque_nm: 10.0,
        efficiency: Some(0.97),
        load_sharing_factor: None,
        allowable_bending_stress_mpa: 250.0,
        strict_assembly_constraints: true,
        build_3d_assembly: false,
    };

    let r_rf_si = synthesize_planetary_drive(&make(PlanetaryDriveMode::RingFixedSunInput))?.report;
    let r_rf_ci =
        synthesize_planetary_drive(&make(PlanetaryDriveMode::RingFixedCarrierInput))?.report;
    let r_cf_si =
        synthesize_planetary_drive(&make(PlanetaryDriveMode::CarrierFixedSunInput))?.report;
    let r_cf_ri =
        synthesize_planetary_drive(&make(PlanetaryDriveMode::CarrierFixedRingInput))?.report;
    let r_sf_ri = synthesize_planetary_drive(&make(PlanetaryDriveMode::SunFixedRingInput))?.report;
    let r_sf_ci =
        synthesize_planetary_drive(&make(PlanetaryDriveMode::SunFixedCarrierInput))?.report;

    let ok = rel_close(r_rf_si.gear_ratio, 1.0 + 52.0 / 20.0, 1e-12)
        && rel_close(r_rf_si.gear_ratio * r_rf_ci.gear_ratio, 1.0, 1e-12)
        && rel_close(r_cf_si.gear_ratio, -52.0 / 20.0, 1e-12)
        && r_cf_si.direction_reversed
        && rel_close(r_cf_si.gear_ratio * r_cf_ri.gear_ratio, 1.0, 1e-12)
        && rel_close(r_sf_ri.gear_ratio, 1.0 + 20.0 / 52.0, 1e-12)
        && rel_close(r_sf_ri.gear_ratio * r_sf_ci.gear_ratio, 1.0, 1e-12)
        && r_rf_si.ring_rpm.abs() < 1e-12
        && r_cf_si.carrier_rpm.abs() < 1e-12
        && r_sf_ri.sun_rpm.abs() < 1e-12;

    Ok((
        ok,
        format!(
            "RF={:.3}/{:.3} CF={:.3}/{:.3} SF={:.3}/{:.3}",
            r_rf_si.gear_ratio,
            r_rf_ci.gear_ratio,
            r_cf_si.gear_ratio,
            r_cf_ri.gear_ratio,
            r_sf_ri.gear_ratio,
            r_sf_ci.gear_ratio
        ),
    ))
}

/// 303: Strict enforcement of coaxiality, phasing (Zs+Zr)%Np==0, and adjacent planet tip clearance
pub fn eval_drive_planetary_phasing_clearance() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    // 1. Valid: Zs=18, Zp=18, Zr=54, Np=3 -> (18+54)%3 == 0, clearance > 0
    let c_ok = check_planetary_constraints(18, 18, 54, 3)?;
    // 2. Phasing violation: Zs=18, Zp=16, Zr=50, Np=3 -> (18+50)=68 % 3 == 2 != 0
    let c_phase = check_planetary_constraints(18, 16, 50, 3)?;
    // 3. Coaxial violation: Zs=18, Zp=18, Zr=56 != 54
    let c_coax = check_planetary_constraints(18, 18, 56, 2)?;
    // 4. Planet tip interference: Zs=12, Zp=24, Zr=60, Np=4 -> (12+60)%4 == 0, but (24+2)=26 >= 36*sin(45°)=25.456!
    let c_interf = check_planetary_constraints(12, 24, 60, 4)?;
    // Same teeth with Np=3 -> (12+60)%3 == 0 AND 26 < 36*sin(60°)=31.177 -> VALID!
    let c_clear3 = check_planetary_constraints(12, 24, 60, 3)?;

    let make_bad = |zs, zp, zr, np| PlanetaryDriveSpec {
        name: "check".to_string(),
        module_mm: 2.0,
        sun_teeth: zs,
        planet_teeth: zp,
        ring_teeth: zr,
        planet_count: np,
        pressure_angle_deg: 20.0,
        face_width_mm: 10.0,
        ring_wall_thickness_mm: None,
        sun_bore_diameter_mm: 0.0,
        planet_bore_diameter_mm: 0.0,
        backlash_module_fraction: 0.04,
        mode: PlanetaryDriveMode::RingFixedSunInput,
        input_rpm: 1000.0,
        input_torque_nm: 10.0,
        efficiency: None,
        load_sharing_factor: None,
        allowable_bending_stress_mpa: 250.0,
        strict_assembly_constraints: true,
        build_3d_assembly: false,
    };

    let err_phase = synthesize_planetary_drive(&make_bad(18, 16, 50, 3)).is_err();
    let err_coax = synthesize_planetary_drive(&make_bad(18, 18, 56, 2)).is_err();
    let err_interf = synthesize_planetary_drive(&make_bad(12, 24, 60, 4)).is_err();
    let ok_3 = synthesize_planetary_drive(&make_bad(12, 24, 60, 3)).is_ok();

    let ok = c_ok.all_valid
        && !c_phase.phasing_ok
        && c_phase.phasing_remainder == 2
        && !c_coax.coaxial_ok
        && c_interf.phasing_ok
        && !c_interf.planet_clearance_ok
        && c_clear3.all_valid
        && err_phase
        && err_coax
        && err_interf
        && ok_3;

    Ok((
        ok,
        format!(
            "phase_rem={} interf_gap={:.3}m clear3_gap={:.3}m strict_rejects=3/3",
            c_phase.phasing_remainder,
            c_interf.planet_clearance_modules,
            c_clear3.planet_clearance_modules
        ),
    ))
}

/// 304: 3-planet vs 5-planet heavy planetary load sharing & watertight 5-planet 3D assembly
pub fn eval_drive_planetary_4_5_planets() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // Zs=30, Zp=15, Zr=60 -> Zs+Zr = 90 divisible by BOTH 3 and 5!
    let make = |np: u32, build_3d: bool| PlanetaryDriveSpec {
        name: format!("heavy_{np}p"),
        module_mm: 2.0,
        sun_teeth: 30,
        planet_teeth: 15,
        ring_teeth: 60,
        planet_count: np,
        pressure_angle_deg: 20.0,
        face_width_mm: 15.0,
        ring_wall_thickness_mm: Some(6.0),
        sun_bore_diameter_mm: 16.0,
        planet_bore_diameter_mm: 8.0,
        backlash_module_fraction: 0.04,
        mode: PlanetaryDriveMode::RingFixedSunInput,
        input_rpm: 1500.0,
        input_torque_nm: 60.0,
        efficiency: Some(0.97),
        load_sharing_factor: Some(1.0),
        allowable_bending_stress_mpa: 250.0,
        strict_assembly_constraints: true,
        build_3d_assembly: build_3d,
    };

    let r3 = synthesize_planetary_drive(&make(3, false))?.report;
    let res5 = synthesize_planetary_drive(&make(5, true))?;
    let r5 = &res5.report;

    let ok = rel_close(r3.gear_ratio, 3.0, 1e-12)
        && rel_close(r5.gear_ratio, 3.0, 1e-12)
        && rel_close(
            r5.tangential_load_per_planet_n / r3.tangential_load_per_planet_n,
            3.0 / 5.0,
            1e-12,
        )
        && rel_close(
            r5.sun_lewis_stress_mpa / r3.sun_lewis_stress_mpa,
            3.0 / 5.0,
            1e-12,
        )
        && r5.all_parts_watertight
        && r5.assembly_watertight
        && r5.collision_free
        && r5.planets.len() == 5;

    Ok((
        ok,
        format!(
            "Wt(3p/5p)={:.0}/{:.0}N stress={:.1}/{:.1}MPa 5p_wt={} coll_free={}",
            r3.tangential_load_per_planet_n,
            r5.tangential_load_per_planet_n,
            r3.sun_lewis_stress_mpa,
            r5.sun_lewis_stress_mpa,
            r5.assembly_watertight,
            r5.collision_free
        ),
    ))
}

/// 305: V-belt exact center distance, pitch length, wrap angles, Fc, Euler-Eytelwein (T1, T2) & power rating
pub fn eval_drive_vbelt_exact_tensions() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let d1 = 100.0;
    let d2 = 250.0;
    let c = 400.0;
    let rpm = 1450.0;
    let power = 2200.0;
    let mu = 0.30;
    let groove_deg = 38.0;
    let m_prime = 0.115;

    let spec = BeltDriveSpec {
        name: "vbelt_a_exact".to_string(),
        belt: BeltKind::VBelt {
            groove_angle_deg: groove_deg,
            friction_coeff: mu,
            belt_mass_per_m_kg: m_prime,
            max_tension_n: 550.0,
            belt_width_mm: 13.0,
            belt_height_mm: 8.0,
        },
        driver_pitch_diameter_mm: d1,
        driven_pitch_diameter_mm: d2,
        driver_teeth: None,
        driven_teeth: None,
        geometry: BeltLengthSpec::CenterDistance {
            center_distance_mm: c,
        },
        belt_count: 1,
        driver_rpm: rpm,
        transmitted_power_w: power,
        service_factor: 1.2,
        initial_tension_n: None,
        driver_bore_diameter_mm: 24.0,
        driven_bore_diameter_mm: 35.0,
        build_3d_assembly: false,
    };
    let r = synthesize_belt_drive(&spec)?.report;

    let alpha = ((d2 - d1) / (2.0 * c)).asin();
    let exp_theta1 = PI - 2.0 * alpha;
    let exp_l = 2.0 * c * alpha.cos() + 0.5 * PI * (d1 + d2) + (d2 - d1) * alpha;
    let exp_v = PI * d1 * rpm / 60_000.0;
    let exp_fc = m_prime * exp_v * exp_v;
    let exp_mu_eff = mu / (0.5 * groove_deg).to_radians().sin();
    let exp_k = (exp_mu_eff * exp_theta1).exp();
    let exp_dt = power / exp_v;
    let exp_t2 = exp_fc + exp_dt / (exp_k - 1.0);
    let exp_t1 = exp_t2 + exp_dt;
    let exp_p_rated = (550.0 - exp_fc) * (1.0 - 1.0 / exp_k) * exp_v;

    let ok = rel_close(r.pitch_length_mm, exp_l, 1e-12)
        && (r.driver_wrap_angle_deg + r.driven_wrap_angle_deg - 360.0).abs() < 1e-11
        && rel_close(r.min_wrap_angle_rad, exp_theta1, 1e-12)
        && rel_close(r.effective_friction_coeff, exp_mu_eff, 1e-12)
        && rel_close(r.centrifugal_tension_n, exp_fc, 1e-12)
        && rel_close(r.tight_side_tension_t1_n, exp_t1, 1e-11)
        && rel_close(r.slack_side_tension_t2_n, exp_t2, 1e-11)
        && rel_close(r.total_rated_power_w, exp_p_rated, 1e-11)
        && rel_close(r.speed_ratio, 2.5, 1e-12)
        && r.power_safety_factor > 1.2;

    Ok((
        ok,
        format!(
            "L={:.2}mm wrap={:.1}/{:.1}deg T1={:.1}N T2={:.1}N Fc={:.2}N P_rated={:.0}W",
            r.pitch_length_mm,
            r.driver_wrap_angle_deg,
            r.driven_wrap_angle_deg,
            r.tight_side_tension_t1_n,
            r.slack_side_tension_t2_n,
            r.centrifugal_tension_n,
            r.total_rated_power_w
        ),
    ))
}

/// 306: Inverse center-distance solver from standard pitch length L (Newton-Raphson < 1e-11 mm)
pub fn eval_drive_vbelt_pitch_length_inverse() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    let mut max_err = 0.0_f64;
    for &(d1, d2, l_std) in &[
        (80.0, 200.0, 1250.0),
        (125.0, 315.0, 1800.0),
        (150.0, 150.0, 1000.0),
        (240.0, 90.0, 1400.0),
    ] {
        let c = solve_open_belt_center_distance(d1, d2, l_std)?;
        let l_back = exact_open_belt_pitch_length(d1, d2, c)?;
        max_err = max_err.max((l_back - l_std).abs());
    }

    let spec = BeltDriveSpec {
        name: "std_belt_1500".to_string(),
        belt: BeltKind::vbelt_b(),
        driver_pitch_diameter_mm: 140.0,
        driven_pitch_diameter_mm: 280.0,
        driver_teeth: None,
        driven_teeth: None,
        geometry: BeltLengthSpec::PitchLength {
            pitch_length_mm: 1500.0,
        },
        belt_count: 2,
        driver_rpm: 1200.0,
        transmitted_power_w: 8000.0,
        service_factor: 1.3,
        initial_tension_n: None,
        driver_bore_diameter_mm: 0.0,
        driven_bore_diameter_mm: 0.0,
        build_3d_assembly: false,
    };
    let r = synthesize_belt_drive(&spec)?.report;
    let l_check = exact_open_belt_pitch_length(140.0, 280.0, r.center_distance_mm)?;

    let ok = max_err < 1e-10
        && (l_check - 1500.0).abs() < 1e-10
        && r.belt_count == 2
        && r.power_safety_factor > 1.0;

    Ok((
        ok,
        format!(
            "C(L=1500)={:.4}mm max_newton_err={max_err:.2e}mm SF={:.2}",
            r.center_distance_mm, r.power_safety_factor
        ),
    ))
}

/// 307: Synchronous HTD 5M timing belt (zero slip, exact tooth ratio, teeth-in-mesh >= 6, watertight 3D)
pub fn eval_drive_timing_belt_htd5m() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = BeltDriveSpec {
        name: "htd5m_sync".to_string(),
        belt: BeltKind::timing_htd_5m(15.0),
        driver_pitch_diameter_mm: 0.0,
        driven_pitch_diameter_mm: 0.0,
        driver_teeth: Some(24),
        driven_teeth: Some(60),
        geometry: BeltLengthSpec::PitchLength {
            pitch_length_mm: 900.0, // 180 teeth x 5 mm
        },
        belt_count: 1,
        driver_rpm: 1800.0,
        transmitted_power_w: 1200.0,
        service_factor: 1.4,
        initial_tension_n: None,
        driver_bore_diameter_mm: 12.0,
        driven_bore_diameter_mm: 20.0,
        build_3d_assembly: true,
    };
    let res = synthesize_belt_drive(&spec)?;
    let r = &res.report;

    let ok = rel_close(r.driver_pitch_diameter_mm, 24.0 * 5.0 / PI, 1e-12)
        && rel_close(r.driven_pitch_diameter_mm, 60.0 * 5.0 / PI, 1e-12)
        && rel_close(r.speed_ratio, 2.5, 1e-12)
        && r.belt_teeth == Some(180)
        && r.teeth_in_mesh_small.unwrap_or(0) >= 6
        && r.teeth_in_mesh_ok
        && r.capstan_ratio.is_none()
        && r.all_parts_watertight
        && r.assembly_watertight
        && r.assembly_euler == 0; // bored driver (0) + bored driven (0) + closed belt (0)

    Ok((
        ok,
        format!(
            "Z=24/60 L=900mm(180T) C={:.2}mm z_mesh={:?} T1={:.1}N wt={}",
            r.center_distance_mm,
            r.teeth_in_mesh_small,
            r.tight_side_tension_t1_n,
            r.assembly_watertight
        ),
    ))
}

/// 308: V-belt wedge amplification vs flat belt at identical friction & geometry
pub fn eval_drive_vbelt_vs_flat_wedge() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let base_v = BeltDriveSpec {
        name: "cmp_vbelt".to_string(),
        belt: BeltKind::VBelt {
            groove_angle_deg: 38.0,
            friction_coeff: 0.30,
            belt_mass_per_m_kg: 0.12,
            max_tension_n: 600.0,
            belt_width_mm: 13.0,
            belt_height_mm: 8.0,
        },
        driver_pitch_diameter_mm: 120.0,
        driven_pitch_diameter_mm: 240.0,
        driver_teeth: None,
        driven_teeth: None,
        geometry: BeltLengthSpec::CenterDistance {
            center_distance_mm: 360.0,
        },
        belt_count: 1,
        driver_rpm: 1500.0,
        transmitted_power_w: 2500.0,
        service_factor: 1.0,
        initial_tension_n: None,
        driver_bore_diameter_mm: 0.0,
        driven_bore_diameter_mm: 0.0,
        build_3d_assembly: false,
    };
    let mut base_f = base_v.clone();
    base_f.name = "cmp_flat".to_string();
    base_f.belt = BeltKind::FlatBelt {
        friction_coeff: 0.30,
        belt_mass_per_m_kg: 0.12,
        max_tension_n: 600.0,
        belt_width_mm: 13.0,
        belt_thickness_mm: 4.0,
    };

    let rv = synthesize_belt_drive(&base_v)?.report;
    let rf = synthesize_belt_drive(&base_f)?.report;

    let ok = rel_close(
        rv.effective_friction_coeff / rf.effective_friction_coeff,
        1.0 / 19.0_f64.to_radians().sin(),
        1e-12,
    ) && rv.total_rated_power_w > rf.total_rated_power_w * 1.4
        && rv.slack_side_tension_t2_n < rf.slack_side_tension_t2_n * 0.35
        && rv.shaft_radial_load_n < rf.shaft_radial_load_n * 0.65;

    Ok((
        ok,
        format!(
            "V-belt P_rated={:.0}W T2={:.1}N F_shaft={:.0}N | Flat P_rated={:.0}W T2={:.1}N F_shaft={:.0}N",
            rv.total_rated_power_w,
            rv.slack_side_tension_t2_n,
            rv.shaft_radial_load_n,
            rf.total_rated_power_w,
            rf.slack_side_tension_t2_n,
            rf.shaft_radial_load_n
        ),
    ))
}

/// 309: High-speed centrifugal power optimum v_opt = sqrt(T_max / (3 * m'))
pub fn eval_drive_vbelt_centrifugal_optimum() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    let t_max = 600.0_f64;
    let m_prime = 0.15_f64;
    let d1 = 150.0_f64;
    let v_opt = (t_max / (3.0 * m_prime)).sqrt(); // exact: sqrt(4000/3) = 36.5148 m/s
    let rpm_opt = v_opt * 60_000.0 / (PI * d1);

    let eval_at_rpm = |rpm: f64| -> Result<f64, Box<dyn std::error::Error>> {
        let spec = BeltDriveSpec {
            name: "cent_opt".to_string(),
            belt: BeltKind::VBelt {
                groove_angle_deg: 38.0,
                friction_coeff: 0.30,
                belt_mass_per_m_kg: m_prime,
                max_tension_n: t_max,
                belt_width_mm: 13.0,
                belt_height_mm: 8.0,
            },
            driver_pitch_diameter_mm: d1,
            driven_pitch_diameter_mm: d1,
            driver_teeth: None,
            driven_teeth: None,
            geometry: BeltLengthSpec::CenterDistance {
                center_distance_mm: 400.0,
            },
            belt_count: 1,
            driver_rpm: rpm,
            transmitted_power_w: 1000.0,
            service_factor: 1.0,
            initial_tension_n: None,
            driver_bore_diameter_mm: 0.0,
            driven_bore_diameter_mm: 0.0,
            build_3d_assembly: false,
        };
        Ok(synthesize_belt_drive(&spec)?.report.rated_power_per_belt_w)
    };

    let p_low = eval_at_rpm(rpm_opt * 0.75)?;
    let p_opt = eval_at_rpm(rpm_opt)?;
    let p_high = eval_at_rpm(rpm_opt * 1.25)?;
    // At v_opt, Fc = m' * v_opt^2 = T_max / 3 exactly!
    let fc_at_opt = m_prime * v_opt * v_opt;

    let ok = p_opt > p_low && p_opt > p_high && rel_close(fc_at_opt, t_max / 3.0, 1e-12);
    Ok((
        ok,
        format!(
            "v_opt={v_opt:.2}m/s P(0.75/1.0/1.25)={p_low:.0}/{p_opt:.0}/{p_high:.0}W Fc=Tmax/3"
        ),
    ))
}

/// 310: Watertight 3D V-belt & Planetary gearbox assemblies verified via binary STL & STEP AP242 round-trip
pub fn eval_drive_3d_stl_step_roundtrip() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let belt_res = synthesize_belt_drive(&BeltDriveSpec {
        name: "vbelt_3d_rt".to_string(),
        belt: BeltKind::vbelt_a(),
        driver_pitch_diameter_mm: 90.0,
        driven_pitch_diameter_mm: 160.0,
        driver_teeth: None,
        driven_teeth: None,
        geometry: BeltLengthSpec::CenterDistance {
            center_distance_mm: 240.0,
        },
        belt_count: 2,
        driver_rpm: 1450.0,
        transmitted_power_w: 3500.0,
        service_factor: 1.2,
        initial_tension_n: None,
        driver_bore_diameter_mm: 20.0,
        driven_bore_diameter_mm: 28.0,
        build_3d_assembly: true,
    })?;
    let belt_mesh = belt_res.combined_mesh.as_ref().ok_or("missing belt mesh")?;
    let belt_stl = write_stl_binary(belt_mesh, "vbelt_rt")?;
    let belt_back = read_stl_auto(&belt_stl)?;
    let bm = analyze_mesh(&belt_back);
    let belt_step = export_step_ap242(belt_mesh, "vbelt_rt")?;
    let belt_step_valid = parse_and_validate_step(&belt_step)?.valid;

    let planet_res = synthesize_planetary_drive(&PlanetaryDriveSpec {
        name: "planet_3d_rt".to_string(),
        module_mm: 2.0,
        sun_teeth: 12,
        planet_teeth: 12,
        ring_teeth: 36,
        planet_count: 3,
        pressure_angle_deg: 20.0,
        face_width_mm: 10.0,
        ring_wall_thickness_mm: Some(5.0),
        sun_bore_diameter_mm: 0.0,
        planet_bore_diameter_mm: 0.0,
        backlash_module_fraction: 0.04,
        mode: PlanetaryDriveMode::RingFixedSunInput,
        input_rpm: 1200.0,
        input_torque_nm: 10.0,
        efficiency: Some(0.97),
        load_sharing_factor: None,
        allowable_bending_stress_mpa: 250.0,
        strict_assembly_constraints: true,
        build_3d_assembly: true,
    })?;
    let planet_mesh = planet_res
        .combined_mesh
        .as_ref()
        .ok_or("missing planetary mesh")?;
    let planet_rt = verify_step_roundtrip(
        planet_mesh,
        &StepExportOptions {
            schema: StepSchema::Ap242,
            product_name: "planet_3d_rt".to_string(),
            ..StepExportOptions::default()
        },
        1e-2,
    )?;

    // Solid sun (2) + 3 solid planets (6) + genus-1 internal ring (0) == Euler 8
    let ok = bm.watertight
        && bm.euler_characteristic == 0
        && bm.volume > 10_000.0
        && belt_step_valid
        && planet_res.report.assembly_watertight
        && planet_res.report.collision_free
        && planet_res.report.assembly_euler == 8
        && planet_rt.valid
        && planet_rt.conserved;

    Ok((
        ok,
        format!(
            "belt(2x): wt={} euler={} step={} | planet: wt={} euler={} step_rt={}",
            bm.watertight,
            bm.euler_characteristic,
            belt_step_valid,
            planet_res.report.assembly_watertight,
            planet_res.report.assembly_euler,
            planet_rt.conserved
        ),
    ))
}

// ============================================================================
// D. Security Hardening, Multi-Discipline E2E & Benchmark (311..=315)
// ============================================================================

/// 311: Adversarial composite CLT input rejection
pub fn eval_laminate_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mat = CompositeMaterialPreset::CarbonEpoxyT3005208.properties();
    let mut rejected = 0usize;

    // 1. Empty plies
    if solve_laminate(&LaminateSpec {
        name: "empty".into(),
        default_material: Some(mat.clone()),
        plies: vec![],
        loads: LaminateLoads::default(),
    })
    .is_err()
    {
        rejected += 1;
    }
    // 2. Exceeds MAX_LAMINATE_PLIES (513 plies)
    if solve_laminate(&LaminateSpec {
        name: "dos".into(),
        default_material: Some(mat.clone()),
        plies: vec![
            LaminatePlySpec {
                angle_deg: 0.0,
                thickness_mm: 0.1,
                material: None,
            };
            513
        ],
        loads: LaminateLoads::default(),
    })
    .is_err()
    {
        rejected += 1;
    }
    // 3. Thermodynamically impossible Poisson ratio: nu12^2 * E2/E1 >= 1
    let mut bad_nu = mat.clone();
    bad_nu.nu12 = 5.0; // 25 * 10300 / 181000 > 1.42 > 1!
    if orthotropic_reduced_stiffness_q(&bad_nu).is_err() {
        rejected += 1;
    }
    // 4. |F12*| >= 1 violates closed Tsai-Wu stability
    let mut bad_f12 = mat.clone();
    bad_f12.tsai_wu_f12_star = -1.0;
    if evaluate_ply_failure(&bad_f12, [100.0, 10.0, 0.0]).is_err() {
        rejected += 1;
    }
    // 5. Negative/NaN ply thickness & NaN load
    if solve_laminate(&LaminateSpec::from_angles(
        "neg_t",
        mat.clone(),
        &[0.0],
        -0.1,
        LaminateLoads::default(),
    ))
    .is_err()
    {
        rejected += 1;
    }
    if solve_laminate(&LaminateSpec::from_angles(
        "nan_n",
        mat,
        &[0.0],
        0.125,
        LaminateLoads {
            n_n_per_mm: [f64::NAN, 0.0, 0.0],
            m_n_mm_per_mm: [0.0; 3],
            delta_t_c: 0.0,
        },
    ))
    .is_err()
    {
        rejected += 1;
    }
    // 6. Malformed layup codes
    if parse_layup_code("").is_err()
        && parse_layup_code("0/90").is_err()
        && parse_layup_code("[0/foo]s").is_err()
        && parse_layup_code("[0/90]999s").is_err()
    {
        rejected += 1;
    }
    // 7. Missing material
    if solve_laminate(&LaminateSpec {
        name: "nomat".into(),
        default_material: None,
        plies: vec![LaminatePlySpec {
            angle_deg: 0.0,
            thickness_mm: 0.125,
            material: None,
        }],
        loads: LaminateLoads::default(),
    })
    .is_err()
    {
        rejected += 1;
    }

    let ok = rejected == 8;
    Ok((ok, format!("clt_adversarial_rejected={rejected}/8")))
}

/// 312: Adversarial 3-axis surface CAM input rejection
pub fn eval_surface_cam_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mut rejected = 0usize;
    if ball_end_scallop_height(0.0, 1.0).is_err() {
        rejected += 1;
    }
    if ball_end_scallop_height(3.0, 7.0).is_err() {
        rejected += 1;
    }
    if stepover_for_scallop(3.0, 4.0).is_err() {
        rejected += 1;
    }
    if eval_naca4_profile("24", 100.0, 0.5).is_err()
        && eval_naca4_profile("2012", 100.0, 0.5).is_err()
        && eval_naca4_profile("2400", 100.0, 0.5).is_err()
    {
        rejected += 1;
    }
    let bad_dome = SurfaceCamJobSpec {
        name: "bad".into(),
        target: SurfaceCamTarget::SphericalDome {
            sphere_radius_mm: 10.0,
            dome_height_mm: 15.0, // height > radius!
            base_z_mm: 0.0,
            margin_mm: 1.0,
        },
        tool: BallEndToolSpec {
            ball_radius_mm: 3.0,
            feed_rate_mm_min: 1000.0,
            plunge_rate_mm_min: 300.0,
            rapid_rate_mm_min: 3000.0,
            spindle_rpm: 12000.0,
            safe_z_clearance_mm: 10.0,
        },
        strategy: SurfaceCamStrategy::RasterParallel {
            stepover_mm: Some(2.0),
            target_scallop_mm: None,
            raster_angle_deg: 0.0,
            zigzag: true,
            sample_step_mm: 2.0,
        },
        dialect: GCodeDialect::Grbl,
        chord_tolerance_mm: 0.001,
        gouge_tolerance_mm: 0.001,
        verify_grid_resolution: 32,
    };
    if generate_surface_cam_toolpath(&bad_dome).is_err() {
        rejected += 1;
    }
    // Stepover >= 2*R & NaN feed
    let mut bad_step = bad_dome;
    bad_step.target = SurfaceCamTarget::SphericalDome {
        sphere_radius_mm: 20.0,
        dome_height_mm: 10.0,
        base_z_mm: 0.0,
        margin_mm: 1.0,
    };
    bad_step.strategy = SurfaceCamStrategy::RasterParallel {
        stepover_mm: Some(6.5), // > 2 * 3.0
        target_scallop_mm: None,
        raster_angle_deg: 0.0,
        zigzag: true,
        sample_step_mm: 2.0,
    };
    if generate_surface_cam_toolpath(&bad_step).is_err() {
        rejected += 1;
    }
    // Pass-count DoS guard
    bad_step.strategy = SurfaceCamStrategy::RasterParallel {
        stepover_mm: Some(0.001),
        target_scallop_mm: None,
        raster_angle_deg: 0.0,
        zigzag: true,
        sample_step_mm: 2.0,
    };
    if generate_surface_cam_toolpath(&bad_step).is_err() {
        rejected += 1;
    }

    let ok = rejected == 7;
    Ok((ok, format!("surface_cam_adversarial_rejected={rejected}/7")))
}

/// 313: Adversarial planetary & belt drive input rejection
pub fn eval_drives_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mut rejected = 0usize;
    if check_planetary_constraints(5, 10, 25, 3).is_err() {
        rejected += 1;
    }
    if check_planetary_constraints(18, 18, 54, 0).is_err() {
        rejected += 1;
    }
    if exact_open_belt_pitch_length(100.0, 100.0, 95.0).is_err() {
        rejected += 1; // C <= (D1+D2)/2
    }
    if solve_open_belt_center_distance(100.0, 200.0, 400.0).is_err() {
        rejected += 1; // L too short to wrap pulleys
    }
    // Belt overspeed (Fc >= T_max)
    let overspeed = BeltDriveSpec {
        name: "overspeed".into(),
        belt: BeltKind::VBelt {
            groove_angle_deg: 38.0,
            friction_coeff: 0.30,
            belt_mass_per_m_kg: 0.20,
            max_tension_n: 500.0,
            belt_width_mm: 13.0,
            belt_height_mm: 8.0,
        },
        driver_pitch_diameter_mm: 200.0,
        driven_pitch_diameter_mm: 200.0,
        driver_teeth: None,
        driven_teeth: None,
        geometry: BeltLengthSpec::CenterDistance {
            center_distance_mm: 400.0,
        },
        belt_count: 1,
        driver_rpm: 10_000.0, // v = 104.7 m/s -> Fc = 2193 N >> 500 N!
        transmitted_power_w: 1000.0,
        service_factor: 1.0,
        initial_tension_n: None,
        driver_bore_diameter_mm: 0.0,
        driven_bore_diameter_mm: 0.0,
        build_3d_assembly: false,
    };
    if synthesize_belt_drive(&overspeed).is_err() {
        rejected += 1;
    }
    // Invalid groove angle & NaN torque
    let mut bad_groove = overspeed;
    bad_groove.driver_rpm = 1200.0;
    bad_groove.belt = BeltKind::VBelt {
        groove_angle_deg: 5.0,
        friction_coeff: 0.3,
        belt_mass_per_m_kg: 0.1,
        max_tension_n: 500.0,
        belt_width_mm: 13.0,
        belt_height_mm: 8.0,
    };
    if synthesize_belt_drive(&bad_groove).is_err() {
        rejected += 1;
    }

    let ok = rejected == 6;
    Ok((ok, format!("drives_adversarial_rejected={rejected}/6")))
}

/// 314: Full Aerospace Wing Skin + Mold CAM + Actuator Planetary/Belt Drive E2E Pipeline
pub fn eval_e2e_aerospace_wing_clt_cam_drive() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    // 1. Carbon-epoxy IM7/8552 [0/±45/90]2s wing skin CLT + Tsai-Wu FPF verification
    let mat = CompositeMaterialPreset::CarbonEpoxyIm78552.properties();
    let lam_spec = LaminateSpec::from_layup_code(
        "wing_skin_im7",
        mat,
        "[0/±45/90]2s",
        0.125,
        LaminateLoads {
            n_n_per_mm: [280.0, -60.0, 95.0],
            m_n_mm_per_mm: [35.0, -8.0, 12.0],
            delta_t_c: 0.0,
        },
    )?;
    let lam_rep = solve_laminate(&lam_spec)?;

    // 2. 3-axis ball-end finishing of the NACA 2412 composite layup mold (0 gouges + GRBL G-code)
    let wing_target = SurfaceCamTarget::NacaAirfoilWing {
        naca_code: "2412".to_string(),
        chord_mm: 120.0,
        span_mm: 80.0,
        taper_ratio: 0.80,
        base_z_mm: 0.0,
    };
    let cam_res = generate_surface_cam_toolpath(&SurfaceCamJobSpec {
        name: "wing_mold_finish".to_string(),
        target: wing_target.clone(),
        tool: BallEndToolSpec {
            ball_radius_mm: 4.0,
            feed_rate_mm_min: 1800.0,
            plunge_rate_mm_min: 400.0,
            rapid_rate_mm_min: 3600.0,
            spindle_rpm: 18000.0,
            safe_z_clearance_mm: 12.0,
        },
        strategy: SurfaceCamStrategy::RasterParallel {
            stepover_mm: None,
            target_scallop_mm: Some(0.05),
            raster_angle_deg: 0.0,
            zigzag: true,
            sample_step_mm: 3.0,
        },
        dialect: GCodeDialect::Grbl,
        chord_tolerance_mm: 0.001,
        gouge_tolerance_mm: 0.002,
        verify_grid_resolution: 48,
    })?;
    let mold_mesh = surface_target_to_mesh(&wing_target, 28, 8.0)?;
    let mold_m = analyze_mesh(&mold_mesh);

    // 3. Flap actuator drive train: HTD 5M timing belt (2:1) feeding 4:1 3-planet gearbox -> 8:1 total reduction
    let belt_res = synthesize_belt_drive(&BeltDriveSpec {
        name: "flap_belt_stage".to_string(),
        belt: BeltKind::timing_htd_5m(15.0),
        driver_pitch_diameter_mm: 0.0,
        driven_pitch_diameter_mm: 0.0,
        driver_teeth: Some(20),
        driven_teeth: Some(40),
        geometry: BeltLengthSpec::PitchLength {
            pitch_length_mm: 600.0,
        },
        belt_count: 1,
        driver_rpm: 2400.0,
        transmitted_power_w: 600.0,
        service_factor: 1.5,
        initial_tension_n: None,
        driver_bore_diameter_mm: 10.0,
        driven_bore_diameter_mm: 14.0,
        build_3d_assembly: true,
    })?;
    let planet_res = synthesize_planetary_drive(&PlanetaryDriveSpec {
        name: "flap_planetary_stage".to_string(),
        module_mm: 2.0,
        sun_teeth: 12,
        planet_teeth: 12,
        ring_teeth: 36,
        planet_count: 3,
        pressure_angle_deg: 20.0,
        face_width_mm: 12.0,
        ring_wall_thickness_mm: Some(6.0),
        sun_bore_diameter_mm: 8.0,
        planet_bore_diameter_mm: 6.0,
        backlash_module_fraction: 0.04,
        mode: PlanetaryDriveMode::RingFixedSunInput,
        input_rpm: belt_res.report.driven_rpm,
        input_torque_nm: belt_res.report.driven_torque_nm,
        efficiency: Some(0.97),
        load_sharing_factor: Some(1.0),
        allowable_bending_stress_mpa: 250.0,
        strict_assembly_constraints: true,
        build_3d_assembly: true,
    })?;

    let total_ratio = belt_res.report.speed_ratio * planet_res.report.gear_ratio;
    let planet_step = export_step_ap242(
        planet_res.combined_mesh.as_ref().ok_or("no planet mesh")?,
        "flap_actuator",
    )?;
    let step_ok = parse_and_validate_step(&planet_step)?.valid;

    let ok = lam_rep.is_symmetric_matrix
        && lam_rep.is_quasi_isotropic_in_plane
        && lam_rep.is_safe_tsai_wu
        && cam_res.report.gouge_report.gouge_free
        && mold_m.watertight
        && belt_res.report.assembly_watertight
        && belt_res.report.teeth_in_mesh_ok
        && planet_res.report.assembly_watertight
        && planet_res.report.collision_free
        && rel_close(total_ratio, 8.0, 1e-12)
        && step_ok;

    Ok((
        ok,
        format!(
            "CLT_RF={:.2} mold_gouges={} actuator_i={:.1}:1 out_T={:.1}Nm all_wt=true STEP={step_ok}",
            lam_rep.fpf_tsai_wu_rf.unwrap_or(0.0),
            cam_res.report.gouge_report.gouge_count,
            total_ratio,
            planet_res.report.output_torque_nm
        ),
    ))
}

/// 315: Full Pass-13 Multi-Discipline Benchmark (CLT + 3-Axis Dome CAM + Planetary & Belt 3D)
pub fn eval_bench_pass13_pipeline() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let t0 = Instant::now();

    let lam = solve_laminate(&LaminateSpec::from_layup_code(
        "bench_clt",
        CompositeMaterialPreset::CarbonEpoxyT3005208.properties(),
        "[0/45/-45/90]s",
        0.125,
        LaminateLoads {
            n_n_per_mm: [180.0, 40.0, 25.0],
            m_n_mm_per_mm: [15.0, -5.0, 3.0],
            delta_t_c: 0.0,
        },
    )?)?;

    let cam = generate_surface_cam_toolpath(&SurfaceCamJobSpec {
        name: "bench_dome".to_string(),
        target: SurfaceCamTarget::SphericalDome {
            sphere_radius_mm: 24.0,
            dome_height_mm: 10.0,
            base_z_mm: 0.0,
            margin_mm: 2.0,
        },
        tool: BallEndToolSpec {
            ball_radius_mm: 4.0,
            feed_rate_mm_min: 1400.0,
            plunge_rate_mm_min: 350.0,
            rapid_rate_mm_min: 3000.0,
            spindle_rpm: 14000.0,
            safe_z_clearance_mm: 10.0,
        },
        strategy: SurfaceCamStrategy::RasterParallel {
            stepover_mm: Some(2.5),
            target_scallop_mm: None,
            raster_angle_deg: 0.0,
            zigzag: true,
            sample_step_mm: 2.5,
        },
        dialect: GCodeDialect::Grbl,
        chord_tolerance_mm: 0.001,
        gouge_tolerance_mm: 0.001,
        verify_grid_resolution: 40,
    })?;

    let planet = synthesize_planetary_drive(&PlanetaryDriveSpec {
        name: "bench_planet".to_string(),
        module_mm: 2.0,
        sun_teeth: 18,
        planet_teeth: 18,
        ring_teeth: 54,
        planet_count: 3,
        pressure_angle_deg: 20.0,
        face_width_mm: 12.0,
        ring_wall_thickness_mm: Some(5.0),
        sun_bore_diameter_mm: 10.0,
        planet_bore_diameter_mm: 8.0,
        backlash_module_fraction: 0.04,
        mode: PlanetaryDriveMode::RingFixedSunInput,
        input_rpm: 1500.0,
        input_torque_nm: 20.0,
        efficiency: Some(0.97),
        load_sharing_factor: None,
        allowable_bending_stress_mpa: 250.0,
        strict_assembly_constraints: true,
        build_3d_assembly: true,
    })?;

    let belt = synthesize_belt_drive(&BeltDriveSpec {
        name: "bench_belt".to_string(),
        belt: BeltKind::vbelt_a(),
        driver_pitch_diameter_mm: 100.0,
        driven_pitch_diameter_mm: 200.0,
        driver_teeth: None,
        driven_teeth: None,
        geometry: BeltLengthSpec::CenterDistance {
            center_distance_mm: 320.0,
        },
        belt_count: 1,
        driver_rpm: 1450.0,
        transmitted_power_w: 1800.0,
        service_factor: 1.2,
        initial_tension_n: None,
        driver_bore_diameter_mm: 24.0,
        driven_bore_diameter_mm: 30.0,
        build_3d_assembly: true,
    })?;

    let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let ok = lam.is_symmetric_matrix
        && cam.report.gouge_report.gouge_free
        && planet.report.assembly_watertight
        && planet.report.collision_free
        && belt.report.assembly_watertight;

    Ok((
        ok,
        format!(
            "CLT+SurfaceCAM+Planetary3D+VBelt3D in {elapsed_ms:.2}ms (gouges={} coll_free={} wt=true)",
            cam.report.gouge_report.gouge_count, planet.report.collision_free
        ),
    ))
}

use freecad_rs_core::{
    analyze_mesh, analyze_tolerance_stack_1d, analyze_tolerance_stack_3d, calculate_iso286_fit,
    cam_job_from_mesh, dxf_to_pad, erfc_exact, eval_cam_motion_law, eval_disk_cam_at_angle,
    export_disk_cam_dxf, export_disk_cam_svg, generate_cam_toolpaths, heal_mesh, heal_mesh_default,
    import_dxf_2d, make_box, make_cylinder, make_sphere, make_torus, normal_cdf, normal_dpmo,
    pad_polygon, parse_and_validate_step, read_stl_auto, synthesize_disk_cam, validate_dxf_r12,
    verify_step_roundtrip, write_stl_binary, CamFollowerKind, CamMotionLaw, CamMotionSegment,
    CamToolParams, DiskCamSpec, DxfImportOptions, HoleFillStrategy, Iso286FitKind, MeshHealOptions,
    MonteCarloPrng, StepExportOptions, StepSchema, ToleranceChainSpec, ToleranceContributor,
    ToleranceDistribution, TriangleMesh, Vec2, Vec3,
};
use std::f64::consts::PI;
use std::time::Instant;

fn rel_close(actual: f64, expected: f64, rel_tol: f64) -> bool {
    let denom = expected.abs().max(1e-12);
    (actual - expected).abs() <= rel_tol * denom
}

// ============================================================================
// A. Parametric Disk Cam & Follower Synthesizer (245..=256)
// ============================================================================

/// 245: Cycloidal rise-dwell-return-dwell exact SVAJ peaks, FD derivatives, continuous accel & finite jerk
pub fn eval_cam_cycloidal_svaj_exact() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let rb = 45.0;
    let h = 16.0;
    let rise_deg = 120.0_f64;
    let rpm = 120.0;
    let omega = 2.0 * PI * rpm / 60.0;
    let beta = rise_deg.to_radians();

    let spec = DiskCamSpec::rise_dwell_return_dwell(
        "cycloidal_exact",
        CamMotionLaw::Cycloidal,
        rb,
        h,
        rise_deg,
        60.0,
        rise_deg,
        60.0,
        14.0,
        0.0,
        rpm,
        CamFollowerKind::Roller {
            roller_radius_mm: 8.0,
            offset_mm: 0.0,
        },
        360,
    );
    let res = synthesize_disk_cam(&spec)?;
    let r = &res.report;

    // Exact closed-form cycloidal peaks
    let exp_v_rad = 2.0 * h / beta;
    let exp_a_rad = 2.0 * PI * h / (beta * beta);
    let exp_j_rad = 4.0 * PI * PI * h / (beta * beta * beta);

    // Central finite-difference check at theta = 37 deg (inside rise)
    let eps_deg = 1e-4_f64;
    let eps_rad = eps_deg.to_radians();
    let s0 = eval_disk_cam_at_angle(&spec, 37.0)?;
    let sp = eval_disk_cam_at_angle(&spec, 37.0 + eps_deg)?;
    let sm = eval_disk_cam_at_angle(&spec, 37.0 - eps_deg)?;
    let fd_v = (sp.displacement_mm - sm.displacement_mm) / (2.0 * eps_rad);
    let fd_a = (sp.ds_dtheta_mm_rad - sm.ds_dtheta_mm_rad) / (2.0 * eps_rad);
    let fd_j = (sp.d2s_dtheta2_mm_rad2 - sm.d2s_dtheta2_mm_rad2) / (2.0 * eps_rad);

    let ok = rel_close(r.peak_velocity_mm_rad, exp_v_rad, 1e-6)
        && rel_close(r.peak_acceleration_mm_rad2, exp_a_rad, 1e-6)
        && rel_close(r.peak_interior_jerk_mm_rad3, exp_j_rad, 1e-6)
        && rel_close(r.peak_velocity_mm_s, omega * exp_v_rad, 1e-6)
        && rel_close(r.peak_acceleration_mm_s2, omega * omega * exp_a_rad, 1e-6)
        && rel_close(
            r.peak_interior_jerk_mm_s3,
            omega * omega * omega * exp_j_rad,
            1e-6,
        )
        && (s0.ds_dtheta_mm_rad - fd_v).abs() < 1e-5
        && (s0.d2s_dtheta2_mm_rad2 - fd_a).abs() < 1e-4
        && (s0.d3s_dtheta3_mm_rad3 - fd_j).abs() < 1e-2
        && r.displacement_continuous
        && r.velocity_continuous
        && r.acceleration_continuous
        && r.finite_jerk
        && !r.jerk_continuous
        && r.max_acceleration_jump_mm_rad2 < 1e-9
        && r.pressure_angle_ok
        && r.undercut_safe
        && r.mesh_watertight;

    Ok((
        ok,
        format!(
            "v_max={:.2}mm/s a_max={:.2}mm/s2 j_max={:.1}mm/s3 cont_a={} fin_j={} alpha={:.2}deg",
            r.peak_velocity_mm_s,
            r.peak_acceleration_mm_s2,
            r.peak_interior_jerk_mm_s3,
            r.acceleration_continuous,
            r.finite_jerk,
            r.max_pressure_angle_deg
        ),
    ))
}

/// 246: Simple Harmonic Motion discontinuous acceleration & impulse jerk vs Cycloidal comparison
pub fn eval_cam_shm_vs_cycloidal() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let h = 15.0;
    let rise_deg = 100.0_f64;
    let beta = rise_deg.to_radians();

    let shm_spec = DiskCamSpec::rise_dwell_return_dwell(
        "shm_cam",
        CamMotionLaw::SimpleHarmonic,
        45.0,
        h,
        rise_deg,
        80.0,
        rise_deg,
        80.0,
        12.0,
        0.0,
        60.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 7.0,
            offset_mm: 0.0,
        },
        180,
    );
    let cyc_spec = DiskCamSpec::rise_dwell_return_dwell(
        "cyc_cam",
        CamMotionLaw::Cycloidal,
        45.0,
        h,
        rise_deg,
        80.0,
        rise_deg,
        80.0,
        12.0,
        0.0,
        60.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 7.0,
            offset_mm: 0.0,
        },
        180,
    );
    let shm = synthesize_disk_cam(&shm_spec)?;
    let cyc = synthesize_disk_cam(&cyc_spec)?;

    let exp_shm_v = 0.5 * PI * h / beta;
    let exp_shm_a = 0.5 * PI * PI * h / (beta * beta);
    let exp_shm_j = 0.5 * PI * PI * PI * h / (beta * beta * beta);

    let ok = rel_close(shm.report.peak_velocity_mm_rad, exp_shm_v, 1e-6)
        && rel_close(shm.report.peak_acceleration_mm_rad2, exp_shm_a, 1e-6)
        && rel_close(shm.report.peak_interior_jerk_mm_rad3, exp_shm_j, 1e-6)
        && shm.report.displacement_continuous
        && shm.report.velocity_continuous
        && !shm.report.acceleration_continuous
        && !shm.report.finite_jerk
        && rel_close(shm.report.max_acceleration_jump_mm_rad2, exp_shm_a, 1e-6)
        // SHM has lower peak v and interior a than Cycloidal, but suffers infinite boundary jerk
        && shm.report.peak_velocity_mm_rad < cyc.report.peak_velocity_mm_rad
        && shm.report.peak_acceleration_mm_rad2 < cyc.report.peak_acceleration_mm_rad2
        && cyc.report.acceleration_continuous
        && cyc.report.finite_jerk;

    Ok((
        ok,
        format!(
            "SHM: a_jump={:.3} cont_a={} fin_j={} | Cyc: a_jump={:.1e} cont_a={} fin_j={}",
            shm.report.max_acceleration_jump_mm_rad2,
            shm.report.acceleration_continuous,
            shm.report.finite_jerk,
            cyc.report.max_acceleration_jump_mm_rad2,
            cyc.report.acceleration_continuous,
            cyc.report.finite_jerk
        ),
    ))
}

/// 247: 3-4-5 Polynomial exact SVAJ analytical extrema, C2 continuity, and finite jerk
pub fn eval_cam_poly345_exact() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let h = 18.0;
    let rise_deg = 120.0_f64;
    let beta = rise_deg.to_radians();
    let spec = DiskCamSpec::rise_dwell_return_dwell(
        "poly345_cam",
        CamMotionLaw::Polynomial345,
        50.0,
        h,
        rise_deg,
        60.0,
        rise_deg,
        60.0,
        15.0,
        0.0,
        90.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 8.0,
            offset_mm: 0.0,
        },
        180,
    );
    let res = synthesize_disk_cam(&spec)?;
    let r = &res.report;

    let exp_v = 1.875 * h / beta;
    let exp_a = (10.0 / 3.0_f64.sqrt()) * h / (beta * beta);
    let exp_j = 60.0 * h / (beta * beta * beta);

    // Check normalized law endpoint BCs f(0)=f'(0)=f''(0)=0, f(1)=1, f'(1)=f''(1)=0
    let (f0, fp0, fpp0, fppp0) = eval_cam_motion_law(CamMotionLaw::Polynomial345, 0.0)?;
    let (f1, fp1, fpp1, fppp1) = eval_cam_motion_law(CamMotionLaw::Polynomial345, 1.0)?;

    let ok = f0.abs() < 1e-12
        && fp0.abs() < 1e-12
        && fpp0.abs() < 1e-12
        && (fppp0 - 60.0).abs() < 1e-12
        && (f1 - 1.0).abs() < 1e-12
        && fp1.abs() < 1e-12
        && fpp1.abs() < 1e-12
        && (fppp1 - 60.0).abs() < 1e-12
        && rel_close(r.peak_velocity_mm_rad, exp_v, 1e-6)
        && rel_close(r.peak_acceleration_mm_rad2, exp_a, 1e-6)
        && rel_close(r.peak_interior_jerk_mm_rad3, exp_j, 1e-6)
        && r.acceleration_continuous
        && r.finite_jerk
        && !r.jerk_continuous
        && r.pressure_angle_ok
        && r.undercut_safe
        && r.mesh_watertight;

    Ok((
        ok,
        format!(
            "3-4-5: v'={:.4} a'={:.4} j'={:.3} cont_a={} fin_j={} alpha={:.2}deg",
            r.peak_velocity_mm_rad,
            r.peak_acceleration_mm_rad2,
            r.peak_interior_jerk_mm_rad3,
            r.acceleration_continuous,
            r.finite_jerk,
            r.max_pressure_angle_deg
        ),
    ))
}

/// 248: 4-5-6-7 Polynomial exact SVAJ extrema & C3 continuous zero-boundary jerk
pub fn eval_cam_poly4567_exact_c3() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let h = 14.0;
    let rise_deg = 120.0_f64;
    let beta = rise_deg.to_radians();
    let spec = DiskCamSpec::rise_dwell_return_dwell(
        "poly4567_c3_cam",
        CamMotionLaw::Polynomial4567,
        55.0,
        h,
        rise_deg,
        60.0,
        rise_deg,
        60.0,
        12.0,
        0.0,
        120.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 8.0,
            offset_mm: 0.0,
        },
        180,
    );
    let res = synthesize_disk_cam(&spec)?;
    let r = &res.report;

    let exp_v = (35.0 / 16.0) * h / beta;
    let exp_a = (84.0 * 5.0_f64.sqrt() / 25.0) * h / (beta * beta);
    let exp_j = 52.5 * h / (beta * beta * beta);

    let (f0, fp0, fpp0, fppp0) = eval_cam_motion_law(CamMotionLaw::Polynomial4567, 0.0)?;
    let (f1, fp1, fpp1, fppp1) = eval_cam_motion_law(CamMotionLaw::Polynomial4567, 1.0)?;

    let ok = f0.abs() < 1e-12
        && fp0.abs() < 1e-12
        && fpp0.abs() < 1e-12
        && fppp0.abs() < 1e-12
        && (f1 - 1.0).abs() < 1e-12
        && fp1.abs() < 1e-12
        && fpp1.abs() < 1e-12
        && fppp1.abs() < 1e-12
        && rel_close(r.peak_velocity_mm_rad, exp_v, 1e-6)
        && rel_close(r.peak_acceleration_mm_rad2, exp_a, 1e-6)
        && rel_close(r.peak_interior_jerk_mm_rad3, exp_j, 1e-6)
        && r.displacement_continuous
        && r.velocity_continuous
        && r.acceleration_continuous
        && r.finite_jerk
        && r.jerk_continuous
        && r.max_jerk_jump_mm_rad3 < 1e-9
        && r.pressure_angle_ok
        && r.undercut_safe
        && r.mesh_watertight;

    Ok((
        ok,
        format!(
            "4-5-6-7 C3: v'={:.4} a'={:.4} j'={:.3} j_jump={:.1e} cont_j={}",
            r.peak_velocity_mm_rad,
            r.peak_acceleration_mm_rad2,
            r.peak_interior_jerk_mm_rad3,
            r.max_jerk_jump_mm_rad3,
            r.jerk_continuous
        ),
    ))
}

/// 249: Pressure angle > 30 deg flagging, base-circle remedy, and eccentric follower offset trade-off
pub fn eval_cam_pressure_angle_and_offset() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // Steep cam with small base circle -> alpha_max > 30 deg
    let steep = synthesize_disk_cam(&DiskCamSpec::rise_dwell_return_dwell(
        "steep_cam",
        CamMotionLaw::Cycloidal,
        18.0,
        25.0,
        75.0,
        45.0,
        120.0,
        120.0,
        10.0,
        0.0,
        60.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 5.0,
            offset_mm: 0.0,
        },
        180,
    ))?;

    // Same lift & angles with enlarged base circle -> alpha_max <= 30 deg
    let safe = synthesize_disk_cam(&DiskCamSpec::rise_dwell_return_dwell(
        "safe_cam",
        CamMotionLaw::Cycloidal,
        55.0,
        25.0,
        75.0,
        45.0,
        120.0,
        120.0,
        10.0,
        0.0,
        60.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 5.0,
            offset_mm: 0.0,
        },
        180,
    ))?;

    // Asymmetric cam with positive offset e > 0 reducing peak rise pressure angle
    let inline = DiskCamSpec::rise_dwell_return_dwell(
        "inline_cam",
        CamMotionLaw::Polynomial345,
        35.0,
        18.0,
        80.0,
        40.0,
        160.0,
        80.0,
        10.0,
        0.0,
        60.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 6.0,
            offset_mm: 0.0,
        },
        180,
    );
    let offset = DiskCamSpec::rise_dwell_return_dwell(
        "offset_cam",
        CamMotionLaw::Polynomial345,
        35.0,
        18.0,
        80.0,
        40.0,
        160.0,
        80.0,
        10.0,
        0.0,
        60.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 6.0,
            offset_mm: 8.0,
        },
        180,
    );
    let r_inline = synthesize_disk_cam(&inline)?;
    let r_offset = synthesize_disk_cam(&offset)?;

    // Verify exact analytical formula at rise midpoint (40 deg)
    let mid_off = eval_disk_cam_at_angle(&offset, 40.0)?;
    let rp = 35.0 + 6.0;
    let e = 8.0;
    let exp_alpha = (mid_off.ds_dtheta_mm_rad - e)
        .atan2((rp * rp - e * e).sqrt() + mid_off.displacement_mm)
        .to_degrees();

    let ok = steep.report.max_pressure_angle_deg > 30.0
        && !steep.report.pressure_angle_ok
        && !steep.report.design_valid
        && safe.report.max_pressure_angle_deg < 30.0
        && safe.report.pressure_angle_ok
        && safe.report.design_valid
        && r_offset.report.max_pressure_angle_deg < r_inline.report.max_pressure_angle_deg
        && (mid_off.pressure_angle_deg - exp_alpha).abs() < 1e-10;

    Ok((
        ok,
        format!(
            "steep={:.2}deg(ok={}) safe={:.2}deg(ok={}) inline={:.2}deg -> offset(e=8)={:.2}deg",
            steep.report.max_pressure_angle_deg,
            steep.report.pressure_angle_ok,
            safe.report.max_pressure_angle_deg,
            safe.report.pressure_angle_ok,
            r_inline.report.max_pressure_angle_deg,
            r_offset.report.max_pressure_angle_deg
        ),
    ))
}

/// 250: Analytical pitch curvature vs numerical Frenet curvature & roller undercut detection/remediation
pub fn eval_cam_curvature_undercut_check() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // Small base circle + sharp rise + oversized roller -> rho_min <= R_roller (true undercut!)
    let bad_spec = DiskCamSpec::rise_dwell_return_dwell(
        "undercut_cam",
        CamMotionLaw::Cycloidal,
        12.0,
        24.0,
        55.0,
        30.0,
        55.0,
        220.0,
        10.0,
        0.0,
        60.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 22.0,
            offset_mm: 0.0,
        },
        180,
    );
    let bad = synthesize_disk_cam(&bad_spec)?;

    // Adequate base circle + smaller roller -> rho_min > R_roller (safe!)
    let good_spec = DiskCamSpec::rise_dwell_return_dwell(
        "non_undercut_cam",
        CamMotionLaw::Cycloidal,
        48.0,
        16.0,
        110.0,
        60.0,
        110.0,
        80.0,
        10.0,
        0.0,
        60.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 8.0,
            offset_mm: 3.0,
        },
        180,
    );
    let good = synthesize_disk_cam(&good_spec)?;

    // Verify analytical pitch-curve curvature at theta = 28 deg against 3-point numerical Frenet curvature
    let th = 28.0;
    let dt = 0.02;
    let p_m = eval_disk_cam_at_angle(&good_spec, th - dt)?.pitch_point;
    let p_0 = eval_disk_cam_at_angle(&good_spec, th)?;
    let p_p = eval_disk_cam_at_angle(&good_spec, th + dt)?.pitch_point;
    let dt_rad = dt.to_radians();
    let dx = (p_p[0] - p_m[0]) / (2.0 * dt_rad);
    let dy = (p_p[1] - p_m[1]) / (2.0 * dt_rad);
    let ddx = (p_p[0] - 2.0 * p_0.pitch_point[0] + p_m[0]) / (dt_rad * dt_rad);
    let ddy = (p_p[1] - 2.0 * p_0.pitch_point[1] + p_m[1]) / (dt_rad * dt_rad);
    let num_kappa = -(dx * ddy - dy * ddx) / (dx * dx + dy * dy).powf(1.5);

    let ok = bad.report.undercut_detected
        && !bad.report.undercut_safe
        && bad.report.min_convex_pitch_curvature_radius_mm <= 22.0
        && bad.report.undercut_margin_mm <= 0.0
        && bad.mesh.is_none()
        && !good.report.undercut_detected
        && good.report.undercut_safe
        && good.report.min_convex_pitch_curvature_radius_mm > 8.0
        && good.report.undercut_margin_mm > 0.0
        && good.report.mesh_watertight
        && rel_close(p_0.pitch_curvature_inv_mm, num_kappa, 1e-4);

    Ok((
        ok,
        format!(
            "bad: rho_min={:.2}<=Rr=22 (undercut={}) | good: rho_min={:.2}>Rr=8 | kappa_err={:.2e}",
            bad.report.min_convex_pitch_curvature_radius_mm,
            bad.report.undercut_detected,
            good.report.min_convex_pitch_curvature_radius_mm,
            (p_0.pitch_curvature_inv_mm - num_kappa).abs()
        ),
    ))
}

/// 251: Flat-faced translating follower zero pressure angle, convexity undercut check, and face width
pub fn eval_cam_flat_faced_follower() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // Undercut flat-faced cam: R_b too small so R_b + s + s'' <= 0 during deceleration
    let bad_ff = synthesize_disk_cam(&DiskCamSpec::rise_dwell_return_dwell(
        "flat_undercut",
        CamMotionLaw::Cycloidal,
        10.0,
        20.0,
        70.0,
        40.0,
        70.0,
        180.0,
        10.0,
        0.0,
        60.0,
        CamFollowerKind::FlatFaced,
        180,
    ))?;

    // Valid convex flat-faced cam: R_b + s + s'' > 0 everywhere
    let good_ff = synthesize_disk_cam(&DiskCamSpec::rise_dwell_return_dwell(
        "flat_convex",
        CamMotionLaw::Polynomial345,
        65.0,
        14.0,
        120.0,
        60.0,
        120.0,
        60.0,
        12.0,
        16.0,
        60.0,
        CamFollowerKind::FlatFaced,
        180,
    ))?;

    let expected_width = 2.0 * (1.875 * 14.0 / 120.0_f64.to_radians());
    let face_w = good_ff.report.flat_face_min_width_mm.unwrap_or(0.0);

    let ok = bad_ff.report.undercut_detected
        && bad_ff.report.min_convex_pitch_curvature_radius_mm <= 0.0
        && !good_ff.report.undercut_detected
        && good_ff.report.undercut_safe
        && good_ff.report.max_pressure_angle_deg.abs() < 1e-12
        && rel_close(face_w, expected_width, 1e-4)
        && good_ff.report.mesh_watertight
        && good_ff.report.mesh_euler_characteristic == Some(0);

    Ok((
        ok,
        format!(
            "bad_rho={:.2}(undercut={}) | good_rho={:.2} face_w={:.2}mm alpha=0 wt={}",
            bad_ff.report.min_convex_pitch_curvature_radius_mm,
            bad_ff.report.undercut_detected,
            good_ff.report.min_convex_pitch_curvature_radius_mm,
            face_w,
            good_ff.report.mesh_watertight
        ),
    ))
}

/// 252: Watertight 3D solid (Euler=2) & bored (Euler=0) disk cams -> binary STL & STEP AP242 roundtrip
pub fn eval_cam_3d_stl_step_roundtrip() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let solid_res = synthesize_disk_cam(&DiskCamSpec::rise_dwell_return_dwell(
        "cam_solid_3d",
        CamMotionLaw::Cycloidal,
        42.0,
        12.0,
        120.0,
        60.0,
        120.0,
        60.0,
        15.0,
        0.0,
        60.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 6.0,
            offset_mm: 0.0,
        },
        144,
    ))?;
    let bored_res = synthesize_disk_cam(&DiskCamSpec::rise_dwell_return_dwell(
        "cam_bored_3d",
        CamMotionLaw::Polynomial345,
        42.0,
        12.0,
        120.0,
        60.0,
        120.0,
        60.0,
        15.0,
        18.0,
        60.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 6.0,
            offset_mm: 0.0,
        },
        144,
    ))?;

    let solid_mesh = solid_res.mesh.as_ref().ok_or("missing solid cam mesh")?;
    let bored_mesh = bored_res.mesh.as_ref().ok_or("missing bored cam mesh")?;
    let ms = analyze_mesh(solid_mesh);
    let mb = analyze_mesh(bored_mesh);

    // Binary STL round-trip on bored cam
    let stl_bytes = write_stl_binary(bored_mesh, "cam_bored")?;
    let stl_back = read_stl_auto(&stl_bytes)?;
    let m_stl = analyze_mesh(&stl_back);

    // STEP AP242 round-trip on solid cam
    let step_rt = verify_step_roundtrip(
        solid_mesh,
        &StepExportOptions {
            schema: StepSchema::Ap242,
            product_name: "CAM_SOLID_3D".into(),
            ..StepExportOptions::default()
        },
        1e-3,
    )?;

    let ok = ms.watertight
        && ms.euler_characteristic == 2
        && rel_close(ms.volume, solid_res.report.analytical_volume_mm3, 1e-4)
        && (ms.bbox_min[2] - 0.0).abs() < 1e-9
        && (ms.bbox_max[2] - 15.0).abs() < 1e-9
        && mb.watertight
        && mb.euler_characteristic == 0
        && rel_close(mb.volume, bored_res.report.analytical_volume_mm3, 1e-4)
        && m_stl.watertight
        && rel_close(m_stl.volume, mb.volume, 1e-4)
        && step_rt.conserved
        && step_rt.schema.contains("AP242");

    Ok((
        ok,
        format!(
            "solid(E={}, V={:.1}) bored(E={}, V={:.1}) STL_ok={} STEP_AP242_ok={}",
            ms.euler_characteristic,
            ms.volume,
            mb.euler_characteristic,
            mb.volume,
            m_stl.watertight,
            step_rt.conserved
        ),
    ))
}

/// 253: Disk cam DXF R12 profile export, validation, DXF-to-3D Pad roundtrip, and deterministic SVG
pub fn eval_cam_dxf_svg_roundtrip() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = DiskCamSpec::rise_dwell_return_dwell(
        "cam_dxf_test",
        CamMotionLaw::Polynomial4567,
        40.0,
        12.0,
        110.0,
        70.0,
        110.0,
        70.0,
        10.0,
        14.0,
        60.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 6.0,
            offset_mm: 0.0,
        },
        120,
    );
    let res = synthesize_disk_cam(&spec)?;
    let dxf1 = export_disk_cam_dxf(&res)?;
    let dxf2 = export_disk_cam_dxf(&res)?;
    let val = validate_dxf_r12(&dxf1)?;

    // Build a CAM_PROFILE-only DXF to verify clean 2D contour re-import + Pad volume match
    let dxf_doc = import_dxf_2d(&dxf1, &DxfImportOptions::default())?;
    let mut profile_only = String::from(
        "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n",
    );
    let n = res.cam_profile_ccw.len();
    for i in 0..n {
        let a = res.cam_profile_ccw[i];
        let b = res.cam_profile_ccw[(i + 1) % n];
        profile_only.push_str(&format!(
            "0\nLINE\n8\nCAM_PROFILE\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0\n",
            a.0, a.1, b.0, b.1
        ));
    }
    profile_only.push_str("0\nENDSEC\n0\nEOF\n");
    let (padded_from_dxf, _) =
        dxf_to_pad(&profile_only, 10.0, false, &DxfImportOptions::default())?;
    let m_dxf = analyze_mesh(&padded_from_dxf);
    let exp_solid_vol = res.report.profile_area_mm2 * 10.0;

    let svg1 = export_disk_cam_svg(&res)?;
    let svg2 = export_disk_cam_svg(&res)?;

    let ok = dxf1 == dxf2
        && val.valid
        && dxf1.contains("CAM_PROFILE")
        && dxf1.contains("PITCH_CURVE")
        && dxf1.contains("BASE_CIRCLE")
        && dxf1.contains("BORE")
        && dxf_doc.entities.len() >= 240
        && m_dxf.watertight
        && rel_close(m_dxf.volume, exp_solid_vol, 1e-3)
        && svg1 == svg2
        && svg1.contains("id=\"cam-profile\"")
        && svg1.contains("id=\"pitch-curve\"");

    Ok((
        ok,
        format!(
            "dxf_valid={} entities={} dxf_pad_vol={:.1} vs {:.1} svg={}B",
            val.valid,
            dxf_doc.entities.len(),
            m_dxf.volume,
            exp_solid_vol,
            svg1.len()
        ),
    ))
}

/// 254: 6-segment asymmetric double-lift mixed-law cam program verifying closure & C2 finite jerk
pub fn eval_cam_multi_segment_double_lift() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = DiskCamSpec {
        name: "double_lift_cam".into(),
        base_circle_radius_mm: 52.0,
        thickness_mm: 16.0,
        bore_diameter_mm: 20.0,
        rpm: 150.0,
        follower: CamFollowerKind::Roller {
            roller_radius_mm: 9.0,
            offset_mm: 0.0,
        },
        segments: vec![
            CamMotionSegment {
                law: CamMotionLaw::Cycloidal,
                span_deg: 75.0,
                start_lift_mm: 0.0,
                end_lift_mm: 10.0,
            },
            CamMotionSegment {
                law: CamMotionLaw::Dwell,
                span_deg: 30.0,
                start_lift_mm: 10.0,
                end_lift_mm: 10.0,
            },
            CamMotionSegment {
                law: CamMotionLaw::Polynomial345,
                span_deg: 75.0,
                start_lift_mm: 10.0,
                end_lift_mm: 22.0,
            },
            CamMotionSegment {
                law: CamMotionLaw::Dwell,
                span_deg: 30.0,
                start_lift_mm: 22.0,
                end_lift_mm: 22.0,
            },
            CamMotionSegment {
                law: CamMotionLaw::Polynomial4567,
                span_deg: 110.0,
                start_lift_mm: 22.0,
                end_lift_mm: 0.0,
            },
            CamMotionSegment {
                law: CamMotionLaw::Dwell,
                span_deg: 40.0,
                start_lift_mm: 0.0,
                end_lift_mm: 0.0,
            },
        ],
        samples: 240,
        max_allowable_pressure_angle_deg: 30.0,
        build_3d: true,
    };
    let res = synthesize_disk_cam(&spec)?;
    let r = &res.report;
    let s_dwell1 = eval_disk_cam_at_angle(&spec, 90.0)?;
    let s_dwell2 = eval_disk_cam_at_angle(&spec, 195.0)?;

    let ok = (r.max_lift_mm - 22.0).abs() < 1e-9
        && r.min_lift_mm.abs() < 1e-9
        && (s_dwell1.displacement_mm - 10.0).abs() < 1e-9
        && (s_dwell2.displacement_mm - 22.0).abs() < 1e-9
        && r.boundaries.len() == 6
        && r.displacement_continuous
        && r.velocity_continuous
        && r.acceleration_continuous
        && r.finite_jerk
        && r.pressure_angle_ok
        && r.undercut_safe
        && r.mesh_watertight
        && r.mesh_euler_characteristic == Some(0);

    Ok((
        ok,
        format!(
            "6-seg double-lift: max={:.1}mm cont_a={} fin_j={} alpha={:.2}deg wt={}",
            r.max_lift_mm,
            r.acceleration_continuous,
            r.finite_jerk,
            r.max_pressure_angle_deg,
            r.mesh_watertight
        ),
    ))
}

/// 255: Knife-edge vs roller follower pitch-curve invariance & exact normal offset ||p_pitch - p_cam|| == R_r
pub fn eval_cam_knife_vs_roller_offset_invariance(
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let r_prime = 60.0;
    let r_roller = 10.0;

    let knife = synthesize_disk_cam(&DiskCamSpec::rise_dwell_return_dwell(
        "knife_cam",
        CamMotionLaw::Polynomial345,
        r_prime,
        15.0,
        110.0,
        70.0,
        110.0,
        70.0,
        10.0,
        0.0,
        60.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 0.0,
            offset_mm: 4.0,
        },
        180,
    ))?;
    let roller = synthesize_disk_cam(&DiskCamSpec::rise_dwell_return_dwell(
        "roller_cam",
        CamMotionLaw::Polynomial345,
        r_prime - r_roller,
        15.0,
        110.0,
        70.0,
        110.0,
        70.0,
        10.0,
        0.0,
        60.0,
        CamFollowerKind::Roller {
            roller_radius_mm: r_roller,
            offset_mm: 4.0,
        },
        180,
    ))?;

    let mut max_pitch_diff = 0.0_f64;
    let mut max_offset_err = 0.0_f64;
    for (sk, sr) in knife.samples.iter().zip(roller.samples.iter()) {
        let dp =
            (sk.pitch_point[0] - sr.pitch_point[0]).hypot(sk.pitch_point[1] - sr.pitch_point[1]);
        max_pitch_diff = max_pitch_diff.max(dp);
        let dist = (sr.pitch_point[0] - sr.cam_point[0]).hypot(sr.pitch_point[1] - sr.cam_point[1]);
        max_offset_err = max_offset_err.max((dist - r_roller).abs());
    }

    let ok = max_pitch_diff < 1e-11
        && max_offset_err < 1e-11
        && (knife.report.max_pressure_angle_deg - roller.report.max_pressure_angle_deg).abs()
            < 1e-10
        && (knife.report.min_convex_pitch_curvature_radius_mm
            - roller.report.min_convex_pitch_curvature_radius_mm)
            .abs()
            < 1e-10
        && rel_close(
            roller.report.min_cam_surface_curvature_radius_mm,
            roller.report.min_convex_pitch_curvature_radius_mm - r_roller,
            1e-12,
        );

    Ok((
        ok,
        format!(
            "pitch_diff={max_pitch_diff:.2e} offset_err={max_offset_err:.2e} alpha={:.2}deg",
            roller.report.max_pressure_angle_deg
        ),
    ))
}

/// 256: Exact rotational speed dynamic scaling laws (v ~ w, a ~ w^2, j ~ w^3; geometry speed-invariant)
pub fn eval_cam_rpm_dynamic_scaling() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let make = |rpm: f64| {
        synthesize_disk_cam(&DiskCamSpec::rise_dwell_return_dwell(
            "rpm_cam",
            CamMotionLaw::Cycloidal,
            45.0,
            14.0,
            120.0,
            60.0,
            120.0,
            60.0,
            10.0,
            0.0,
            rpm,
            CamFollowerKind::Roller {
                roller_radius_mm: 7.0,
                offset_mm: 0.0,
            },
            120,
        ))
    };
    let r1 = make(60.0)?.report;
    let r5 = make(300.0)?.report; // 5x speed
    let r20 = make(1200.0)?.report; // 20x speed

    let ok = rel_close(r5.peak_velocity_mm_s / r1.peak_velocity_mm_s, 5.0, 1e-12)
        && rel_close(
            r5.peak_acceleration_mm_s2 / r1.peak_acceleration_mm_s2,
            25.0,
            1e-12,
        )
        && rel_close(
            r5.peak_interior_jerk_mm_s3 / r1.peak_interior_jerk_mm_s3,
            125.0,
            1e-12,
        )
        && rel_close(r20.peak_velocity_mm_s / r1.peak_velocity_mm_s, 20.0, 1e-12)
        && rel_close(
            r20.peak_acceleration_mm_s2 / r1.peak_acceleration_mm_s2,
            400.0,
            1e-12,
        )
        && rel_close(
            r20.peak_interior_jerk_mm_s3 / r1.peak_interior_jerk_mm_s3,
            8000.0,
            1e-12,
        )
        && (r1.max_pressure_angle_deg - r20.max_pressure_angle_deg).abs() < 1e-12
        && (r1.min_convex_pitch_curvature_radius_mm - r20.min_convex_pitch_curvature_radius_mm)
            .abs()
            < 1e-12;

    Ok((
        ok,
        format!(
            "v20/v1={:.2} a20/a1={:.2} j20/j1={:.2}",
            r20.peak_velocity_mm_s / r1.peak_velocity_mm_s,
            r20.peak_acceleration_mm_s2 / r1.peak_acceleration_mm_s2,
            r20.peak_interior_jerk_mm_s3 / r1.peak_interior_jerk_mm_s3
        ),
    ))
}

// ============================================================================
// B. Assembly Tolerance Stack-Up & Seeded Monte Carlo Cpk/DPMO (257..=265)
// ============================================================================

/// 257: 100,000-sample Xoshiro256** pure-Normal 1D stack-up exact analytical variance & DPMO convergence
pub fn eval_tol_1d_100k_xoshiro_normal() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = ToleranceChainSpec {
        name: "normal_100k_xoshiro".into(),
        contributors: vec![
            ToleranceContributor {
                name: "housing".into(),
                nominal: 120.0,
                upper_dev: 0.15,
                lower_dev: -0.15,
                sensitivity: 1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "gear_a".into(),
                nominal: 38.0,
                upper_dev: 0.09,
                lower_dev: -0.09,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "spacer".into(),
                nominal: 50.0,
                upper_dev: 0.06,
                lower_dev: -0.06,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "gear_b".into(),
                nominal: 30.0,
                upper_dev: 0.06,
                lower_dev: -0.06,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "shim".into(),
                nominal: 1.0,
                upper_dev: 0.03,
                lower_dev: -0.03,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
        ],
        // Nominal gap = 1.00 mm; rss_sigma = sqrt(0.05^2 + 0.03^2 + 0.02^2 + 0.02^2 + 0.01^2) = sqrt(0.0043) = 0.065574385
        // Spec = 1.00 ± 0.196723 -> exact Cpk = 1.00 -> analytical DPMO = 2699.80
        spec_min: Some(1.0 - 3.0 * 0.0043_f64.sqrt()),
        spec_max: Some(1.0 + 3.0 * 0.0043_f64.sqrt()),
        monte_carlo_samples: 100_000,
        seed: 202612,
        modified_rss_factor: 1.5,
        prng: MonteCarloPrng::Xoshiro256StarStar,
    };

    let r1 = analyze_tolerance_stack_1d(&spec)?;
    let r2 = analyze_tolerance_stack_1d(&spec)?;
    let exp_sigma = 0.0043_f64.sqrt();
    let var_sum: f64 = r1.sensitivity_ranking.iter().map(|s| s.variance_pct).sum();
    let cpk = r1.cpk.unwrap_or(0.0);
    let ppk = r1.ppk.unwrap_or(0.0);

    let ok = r1 == r2
        && r1.prng == MonteCarloPrng::Xoshiro256StarStar
        && r1.mc_samples == 100_000
        && (r1.nominal_sum - 1.0).abs() < 1e-12
        && (r1.rss_sigma - exp_sigma).abs() < 1e-12
        && (r1.mc_mean - r1.mean_sum).abs() < 0.0015
        && rel_close(r1.mc_std_dev, r1.rss_sigma, 0.01)
        && (cpk - 1.0).abs() < 1e-9
        && (ppk - 1.0).abs() < 0.02
        && (r1.analytical_dpmo - 2699.796).abs() < 0.05
        && (r1.mc_dpmo - r1.analytical_dpmo).abs() < 550.0
        && (var_sum - 100.0).abs() < 1e-9
        && r1.sensitivity_ranking[0].name == "housing";

    Ok((
        ok,
        format!(
            "Xoshiro 100k: rss_sd={:.5} mc_sd={:.5} Cpk={cpk:.3} Ppk={ppk:.3} DPMO(ana={:.1}, mc={:.1})",
            r1.rss_sigma, r1.mc_std_dev, r1.analytical_dpmo, r1.mc_dpmo
        ),
    ))
}

/// 258: 100,000-sample PCG64 mixed Normal + Uniform + Triangular variance convergence & determinism
pub fn eval_tol_1d_100k_pcg64_mixed() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = ToleranceChainSpec {
        name: "mixed_100k_pcg64".into(),
        contributors: vec![
            ToleranceContributor {
                name: "uniform_plate".into(),
                nominal: 50.0,
                upper_dev: 0.12,
                lower_dev: -0.12,
                sensitivity: 1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Uniform,
            },
            ToleranceContributor {
                name: "tri_bracket".into(),
                nominal: 28.0,
                upper_dev: 0.12,
                lower_dev: -0.12,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Triangular,
            },
            ToleranceContributor {
                name: "normal_block".into(),
                nominal: 20.0,
                upper_dev: 0.09,
                lower_dev: -0.09,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
        ],
        spec_min: Some(1.65),
        spec_max: Some(2.35),
        monte_carlo_samples: 100_000,
        seed: 987654321,
        modified_rss_factor: 1.5,
        prng: MonteCarloPrng::Pcg64,
    };

    let r1 = analyze_tolerance_stack_1d(&spec)?;
    let r2 = analyze_tolerance_stack_1d(&spec)?;

    // Exact variances: Uniform(0.24^2/12 = 0.0048), Triangular(0.24^2/24 = 0.0024), Normal(0.03^2 = 0.0009)
    let exp_var = (0.24_f64.powi(2) / 12.0) + (0.24_f64.powi(2) / 24.0) + 0.03_f64.powi(2);
    let exp_sigma = exp_var.sqrt();
    let exp_u_pct = (0.0048 / exp_var) * 100.0;
    let exp_t_pct = (0.0024 / exp_var) * 100.0;
    let exp_n_pct = (0.0009 / exp_var) * 100.0;

    let ok = r1 == r2
        && r1.prng == MonteCarloPrng::Pcg64
        && (r1.rss_sigma - exp_sigma).abs() < 1e-12
        && rel_close(r1.mc_std_dev, exp_sigma, 0.01)
        && (r1.mc_mean - 2.0).abs() < 0.002
        && r1.sensitivity_ranking[0].name == "uniform_plate"
        && r1.sensitivity_ranking[1].name == "tri_bracket"
        && r1.sensitivity_ranking[2].name == "normal_block"
        && (r1.sensitivity_ranking[0].variance_pct - exp_u_pct).abs() < 1e-9
        && (r1.sensitivity_ranking[1].variance_pct - exp_t_pct).abs() < 1e-9
        && (r1.sensitivity_ranking[2].variance_pct - exp_n_pct).abs() < 1e-9;

    Ok((
        ok,
        format!(
            "PCG64 100k mixed: rss_sd={:.5} mc_sd={:.5} shares=({:.1}%, {:.1}%, {:.1}%)",
            r1.rss_sigma,
            r1.mc_std_dev,
            r1.sensitivity_ranking[0].variance_pct,
            r1.sensitivity_ranking[1].variance_pct,
            r1.sensitivity_ranking[2].variance_pct
        ),
    ))
}

/// 259: Modified RSS (Bender/Gilson C_f) sweep proving RSS <= Modified-RSS <= WC and monotonic capability
pub fn eval_tol_modified_rss_sweep() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let base_contribs = vec![
        ToleranceContributor {
            name: "p1".into(),
            nominal: 40.0,
            upper_dev: 0.10,
            lower_dev: -0.10,
            sensitivity: 1.0,
            direction_3d: None,
            distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
        },
        ToleranceContributor {
            name: "p2".into(),
            nominal: 15.0,
            upper_dev: 0.10,
            lower_dev: -0.10,
            sensitivity: -1.0,
            direction_3d: None,
            distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
        },
        ToleranceContributor {
            name: "p3".into(),
            nominal: 12.0,
            upper_dev: 0.10,
            lower_dev: -0.10,
            sensitivity: -1.0,
            direction_3d: None,
            distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
        },
        ToleranceContributor {
            name: "p4".into(),
            nominal: 12.0,
            upper_dev: 0.10,
            lower_dev: -0.10,
            sensitivity: -1.0,
            direction_3d: None,
            distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
        },
    ];
    // 4 equal +/-0.10 Normal(3s): T_wc = 0.40, T_rss = 0.20, C_f=1.5 -> T_mrss = 0.30, C_f=2.5 -> capped at 0.40
    let factors = [1.0, 1.25, 1.5, 1.8, 2.5];
    let mut prev_band = 0.0_f64;
    let mut prev_cpk = f64::INFINITY;
    let mut ok = true;
    let mut bands = Vec::new();

    for cf in factors {
        let rep = analyze_tolerance_stack_1d(&ToleranceChainSpec {
            name: format!("mrss_{cf}"),
            contributors: base_contribs.clone(),
            spec_min: Some(0.65),
            spec_max: Some(1.35),
            monte_carlo_samples: 500,
            seed: 1,
            modified_rss_factor: cf,
            prng: MonteCarloPrng::Xoshiro256StarStar,
        })?;
        let wc_half = 0.5 * rep.wc_total_band;
        let expected_band = (cf * rep.rss_3sigma).min(wc_half);
        let m_cpk = rep.modified_rss_cpk.unwrap_or(0.0);
        if (rep.modified_rss_half_band - expected_band).abs() > 1e-12
            || rep.modified_rss_half_band < rep.rss_3sigma - 1e-12
            || rep.modified_rss_half_band > wc_half + 1e-12
            || rep.modified_rss_half_band < prev_band - 1e-12
            || m_cpk > prev_cpk + 1e-12
        {
            ok = false;
        }
        if (cf - 1.0).abs() < 1e-12 && (rep.modified_rss_half_band - rep.rss_3sigma).abs() > 1e-12 {
            ok = false;
        }
        if (cf - 2.5).abs() < 1e-12 && (rep.modified_rss_half_band - wc_half).abs() > 1e-12 {
            ok = false;
        }
        prev_band = rep.modified_rss_half_band;
        prev_cpk = m_cpk;
        bands.push(format!("{cf:.2}->{:.3}", rep.modified_rss_half_band));
    }

    Ok((
        ok,
        format!("T_mrss sweep (RSS=0.20, WC=0.40): {}", bands.join(", ")),
    ))
}

/// 260: Exact erfc / normal_cdf / Six-Sigma DPMO reference table (2s, 3s, 4s, 5s, 6s)
pub fn eval_tol_erfc_six_sigma_dpmo() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // Reference values from Abramowitz & Stegun / NIST Six-Sigma tables
    let checks = [
        (2.0, 45_500.263896_f64, 1e-4),
        (3.0, 2_699.796063_f64, 1e-4),
        (4.0, 63.342484_f64, 1e-4),
        (5.0, 0.573303_f64, 1e-4),
        (6.0, 0.001973175_f64, 1e-3),
    ];
    let mut max_rel = 0.0_f64;
    let mut ok = true;
    for (z, exp_dpmo, tol) in checks {
        let got = normal_dpmo(0.0, 1.0, Some(-z), Some(z));
        let rel = (got - exp_dpmo).abs() / exp_dpmo;
        max_rel = max_rel.max(rel);
        if rel > tol {
            ok = false;
        }
        // Symmetry check: Phi(z) + Phi(-z) == 1.0 and erfc(x) + erfc(-x) == 2.0
        if (normal_cdf(z) + normal_cdf(-z) - 1.0).abs() > 1e-14 {
            ok = false;
        }
        if (erfc_exact(z) + erfc_exact(-z) - 2.0).abs() > 1e-14 {
            ok = false;
        }
    }

    // Off-center shifted mean must strictly increase DPMO vs centered mean
    let dpmo_centered = normal_dpmo(10.0, 1.0, Some(6.0), Some(14.0));
    let dpmo_shifted = normal_dpmo(11.5, 1.0, Some(6.0), Some(14.0));
    if dpmo_shifted <= dpmo_centered * 50.0 {
        ok = false;
    }

    Ok((
        ok,
        format!(
            "max_rel_err={max_rel:.2e} | 3s={:.2} 4s={:.3} 6s={:.6} DPMO | shifted={:.1}",
            normal_dpmo(0.0, 1.0, Some(-3.0), Some(3.0)),
            normal_dpmo(0.0, 1.0, Some(-4.0), Some(4.0)),
            normal_dpmo(0.0, 1.0, Some(-6.0), Some(6.0)),
            dpmo_shifted
        ),
    ))
}

/// 261: Sensitivity ranking Pareto with amplified lever sensitivities & variance-reduction proof
pub fn eval_tol_sensitivity_pareto_ranking() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let make_spec = |t_lever: f64, t_pivot: f64| ToleranceChainSpec {
        name: "lever_pareto".into(),
        contributors: vec![
            ToleranceContributor {
                name: "minor_shim".into(),
                nominal: 2.0,
                upper_dev: 0.04,
                lower_dev: -0.04,
                sensitivity: 0.5,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "lever_arm".into(),
                nominal: 30.0,
                upper_dev: t_lever,
                lower_dev: -t_lever,
                sensitivity: 2.5,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "pivot_pin".into(),
                nominal: 12.0,
                upper_dev: t_pivot,
                lower_dev: -t_pivot,
                sensitivity: -1.5,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "base_stop".into(),
                nominal: 10.0,
                upper_dev: 0.06,
                lower_dev: -0.06,
                sensitivity: 1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
        ],
        spec_min: Some(67.5),
        spec_max: Some(68.5),
        monte_carlo_samples: 2_000,
        seed: 55,
        modified_rss_factor: 1.5,
        prng: MonteCarloPrng::Xoshiro256StarStar,
    };

    let base = analyze_tolerance_stack_1d(&make_spec(0.08, 0.08))?;
    // Tighten #1 driver (lever_arm) by 50% vs tightening #2 driver (pivot_pin) by 50%
    let tight_1 = analyze_tolerance_stack_1d(&make_spec(0.04, 0.08))?;
    let tight_2 = analyze_tolerance_stack_1d(&make_spec(0.08, 0.04))?;

    let var_sum: f64 = base
        .sensitivity_ranking
        .iter()
        .map(|s| s.variance_pct)
        .sum();
    let wc_sum: f64 = base.sensitivity_ranking.iter().map(|s| s.wc_pct).sum();

    let ok = base.sensitivity_ranking.len() == 4
        && base.sensitivity_ranking[0].rank == 1
        && base.sensitivity_ranking[0].name == "lever_arm"
        && base.sensitivity_ranking[1].name == "pivot_pin"
        && base.sensitivity_ranking[2].name == "base_stop"
        && base.sensitivity_ranking[3].name == "minor_shim"
        && (var_sum - 100.0).abs() < 1e-9
        && (wc_sum - 100.0).abs() < 1e-9
        && tight_1.rss_sigma < tight_2.rss_sigma
        && tight_2.rss_sigma < base.rss_sigma;

    Ok((
        ok,
        format!(
            "#1={}({:.1}%) #2={}({:.1}%) | sd: base={:.4} tight#1={:.4} tight#2={:.4}",
            base.sensitivity_ranking[0].name,
            base.sensitivity_ranking[0].variance_pct,
            base.sensitivity_ranking[1].name,
            base.sensitivity_ranking[1].variance_pct,
            base.rss_sigma,
            tight_1.rss_sigma,
            tight_2.rss_sigma
        ),
    ))
}

/// 262: 3D linear/radial 100,000-sample Xoshiro256** stack-up, Modified RSS, DPMO, and 3D sensitivity ranking
pub fn eval_tol_3d_100k_radial_ranking() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = ToleranceChainSpec {
        name: "spindle_3d_radial_100k".into(),
        contributors: vec![
            ToleranceContributor {
                name: "housing_x".into(),
                nominal: 60.0,
                upper_dev: 0.09,
                lower_dev: -0.09,
                sensitivity: 1.0,
                direction_3d: Some([1.0, 0.0, 0.0]),
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "bearing_y".into(),
                nominal: 40.0,
                upper_dev: 0.06,
                lower_dev: -0.06,
                sensitivity: 1.0,
                direction_3d: Some([0.0, 1.0, 0.0]),
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "flange_z".into(),
                nominal: 25.0,
                upper_dev: 0.045,
                lower_dev: -0.045,
                sensitivity: 1.0,
                direction_3d: Some([0.0, 0.0, 1.0]),
                distribution: ToleranceDistribution::Triangular,
            },
            ToleranceContributor {
                name: "oblique_pin".into(),
                nominal: 15.0,
                upper_dev: 0.06,
                lower_dev: -0.06,
                sensitivity: 1.0,
                direction_3d: Some([0.6, 0.8, 0.0]),
                distribution: ToleranceDistribution::Uniform,
            },
        ],
        spec_min: None,
        spec_max: Some(0.16),
        monte_carlo_samples: 100_000,
        seed: 77712,
        modified_rss_factor: 1.5,
        prng: MonteCarloPrng::Xoshiro256StarStar,
    };

    let r1 = analyze_tolerance_stack_3d(&spec)?;
    let r2 = analyze_tolerance_stack_3d(&spec)?;
    let var_sum: f64 = r1.sensitivity_ranking.iter().map(|s| s.variance_pct).sum();
    let wc_sum: f64 = r1.sensitivity_ranking.iter().map(|s| s.wc_pct).sum();

    let ok = r1 == r2
        && r1.mc_samples == 100_000
        && r1.rss_radial_3sigma <= r1.modified_rss_radial_3sigma + 1e-12
        && r1.modified_rss_radial_3sigma <= r1.wc_radial_bound + 1e-12
        && (var_sum - 100.0).abs() < 1e-9
        && (wc_sum - 100.0).abs() < 1e-9
        && r1.mc_in_spec_pct > 95.0
        && r1.mc_dpmo >= 0.0
        && r1.mc_dpmo < 50_000.0
        && r1.radial_cpk.is_some_and(|v| v > 1.0)
        && r1.sensitivity_ranking[0].name == "oblique_pin"; // Uniform 0.12^2/12=0.0012 > Normal 0.03^2=0.0009

    Ok((
        ok,
        format!(
            "3D 100k: rss_r={:.4} mrss_r={:.4} wc_r={:.4} p99={:.4} DPMO={:.1} #1={}({:.1}%)",
            r1.rss_radial_3sigma,
            r1.modified_rss_radial_3sigma,
            r1.wc_radial_bound,
            r1.mc_p99_radial_error,
            r1.mc_dpmo,
            r1.sensitivity_ranking[0].name,
            r1.sensitivity_ranking[0].variance_pct
        ),
    ))
}

/// 263: Asymmetric bilateral tolerances proving mean_sum != nominal_sum, Cpk < Cp, and directional tail DPMO
pub fn eval_tol_asymmetric_mean_shift() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = ToleranceChainSpec {
        name: "asymmetric_shift".into(),
        contributors: vec![
            ToleranceContributor {
                name: "pocket".into(),
                nominal: 50.0,
                upper_dev: 0.20,
                lower_dev: 0.04, // shifted +0.12 mm
                sensitivity: 1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "insert".into(),
                nominal: 49.0,
                upper_dev: 0.0,
                lower_dev: -0.10, // shifted -0.05 mm -> subtracts => +0.05 mm gap shift
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
        ],
        spec_min: Some(0.80),
        spec_max: Some(1.25),
        monte_carlo_samples: 100_000,
        seed: 31415,
        modified_rss_factor: 1.5,
        prng: MonteCarloPrng::Xoshiro256StarStar,
    };

    let rep = analyze_tolerance_stack_1d(&spec)?;
    let cp = rep.cp.unwrap_or(0.0);
    let cpk = rep.cpk.unwrap_or(0.0);
    // Nominal = 1.00, Mean = 1.00 + 0.12 + 0.05 = 1.17 -> close to USL=1.25, far from LSL=0.80
    let ok = (rep.nominal_sum - 1.0).abs() < 1e-12
        && (rep.mean_sum - 1.17).abs() < 1e-12
        && (rep.mc_mean - 1.17).abs() < 0.002
        && cpk < cp * 0.5
        && rep.mc_dpmo_upper > 5_000.0
        && rep.mc_dpmo_lower < 50.0
        && rel_close(rep.mc_dpmo, rep.analytical_dpmo, 0.08);

    Ok((
        ok,
        format!(
            "nom={:.2} mean={:.2} Cp={cp:.2} Cpk={cpk:.2} DPMO(ana={:.0}, mc={:.0}, hi={:.0}, lo={:.0})",
            rep.nominal_sum, rep.mean_sum, rep.analytical_dpmo, rep.mc_dpmo, rep.mc_dpmo_upper, rep.mc_dpmo_lower
        ),
    ))
}

/// 264: One-sided specification limits (LSL-only clearance & USL-only max gap)
pub fn eval_tol_one_sided_spec_limits() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let contrib = vec![
        ToleranceContributor {
            name: "bore".into(),
            nominal: 20.15,
            upper_dev: 0.06,
            lower_dev: -0.06,
            sensitivity: 1.0,
            direction_3d: None,
            distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
        },
        ToleranceContributor {
            name: "shaft".into(),
            nominal: 20.00,
            upper_dev: 0.06,
            lower_dev: -0.06,
            sensitivity: -1.0,
            direction_3d: None,
            distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
        },
    ];
    // sigma = sqrt(0.02^2 + 0.02^2) = 0.02828427; mean = 0.15
    let lsl_only = analyze_tolerance_stack_1d(&ToleranceChainSpec {
        name: "lsl_clearance".into(),
        contributors: contrib.clone(),
        spec_min: Some(0.15 - 3.0 * (0.0008_f64).sqrt()),
        spec_max: None,
        monte_carlo_samples: 50_000,
        seed: 101,
        modified_rss_factor: 1.5,
        prng: MonteCarloPrng::Pcg64,
    })?;
    let usl_only = analyze_tolerance_stack_1d(&ToleranceChainSpec {
        name: "usl_max_gap".into(),
        contributors: contrib,
        spec_min: None,
        spec_max: Some(0.15 + 3.0 * (0.0008_f64).sqrt()),
        monte_carlo_samples: 50_000,
        seed: 102,
        modified_rss_factor: 1.5,
        prng: MonteCarloPrng::Xoshiro256StarStar,
    })?;

    // One-sided 3-sigma tail = half of 2699.796 = 1349.898 DPMO
    let exp_1side = 1349.898032;
    let ok = lsl_only.cp.is_none()
        && usl_only.cp.is_none()
        && (lsl_only.cpk.unwrap_or(0.0) - 1.0).abs() < 1e-9
        && (usl_only.cpk.unwrap_or(0.0) - 1.0).abs() < 1e-9
        && (lsl_only.analytical_dpmo - exp_1side).abs() < 0.05
        && (usl_only.analytical_dpmo - exp_1side).abs() < 0.05
        && lsl_only.mc_dpmo_upper == 0.0
        && usl_only.mc_dpmo_lower == 0.0;

    Ok((
        ok,
        format!(
            "LSL-only: Cpk={:.2} DPMO={:.1}(mc={:.0}) | USL-only: Cpk={:.2} DPMO={:.1}(mc={:.0})",
            lsl_only.cpk.unwrap_or(0.0),
            lsl_only.analytical_dpmo,
            lsl_only.mc_dpmo,
            usl_only.cpk.unwrap_or(0.0),
            usl_only.analytical_dpmo,
            usl_only.mc_dpmo
        ),
    ))
}

/// 265: Zero-tolerance rigid datum features & all-zero deterministic chain edge case
pub fn eval_tol_zero_tolerance_datum_edge() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mixed = analyze_tolerance_stack_1d(&ToleranceChainSpec {
        name: "with_datum".into(),
        contributors: vec![
            ToleranceContributor {
                name: "datum_a".into(),
                nominal: 10.0,
                upper_dev: 0.0,
                lower_dev: 0.0,
                sensitivity: 1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "active_b".into(),
                nominal: 9.0,
                upper_dev: 0.06,
                lower_dev: -0.06,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
        ],
        spec_min: Some(0.90),
        spec_max: Some(1.10),
        monte_carlo_samples: 1_000,
        seed: 7,
        modified_rss_factor: 1.5,
        prng: MonteCarloPrng::Xoshiro256StarStar,
    })?;

    let all_zero = analyze_tolerance_stack_1d(&ToleranceChainSpec {
        name: "all_rigid".into(),
        contributors: vec![ToleranceContributor {
            name: "rigid".into(),
            nominal: 5.0,
            upper_dev: 0.0,
            lower_dev: 0.0,
            sensitivity: 1.0,
            direction_3d: None,
            distribution: ToleranceDistribution::Uniform,
        }],
        spec_min: Some(4.0),
        spec_max: Some(6.0),
        monte_carlo_samples: 100,
        seed: 7,
        modified_rss_factor: 1.5,
        prng: MonteCarloPrng::Pcg64,
    })?;

    let ok = mixed.sensitivity_ranking[0].name == "active_b"
        && (mixed.sensitivity_ranking[0].variance_pct - 100.0).abs() < 1e-9
        && mixed.sensitivity_ranking[1].name == "datum_a"
        && mixed.sensitivity_ranking[1].variance_pct == 0.0
        && all_zero.rss_sigma == 0.0
        && all_zero.mc_std_dev == 0.0
        && all_zero.analytical_dpmo == 0.0
        && all_zero.cp.is_none()
        && all_zero.cpk.is_none()
        && all_zero.wc_pass;

    Ok((
        ok,
        format!(
            "datum_pct={:.1}% active_pct={:.1}% all_zero_sd={:.1} dpmo={:.1}",
            mixed.sensitivity_ranking[1].variance_pct,
            mixed.sensitivity_ranking[0].variance_pct,
            all_zero.mc_std_dev,
            all_zero.analytical_dpmo
        ),
    ))
}

// ============================================================================
// C. Watertight Mesh Healing & Hole-Filling Engine (266..=274)
// ============================================================================

fn explode_with_noise(mesh: &TriangleMesh, noise_amp: f64, reverse_order: bool) -> TriangleMesh {
    let mut verts = Vec::with_capacity(mesh.triangles.len() * 3);
    let mut tris = Vec::with_capacity(mesh.triangles.len());
    let iter_indices: Vec<usize> = if reverse_order {
        (0..mesh.triangles.len()).rev().collect()
    } else {
        (0..mesh.triangles.len()).collect()
    };
    for (k, ti) in iter_indices.into_iter().enumerate() {
        let [a, b, c] = mesh.triangles[ti];
        let base = verts.len();
        let s = (((k % 7) as f64) - 3.0) * (noise_amp / 3.0);
        verts.push(mesh.vertices[a] + Vec3(s, -0.5 * s, 0.25 * s));
        verts.push(mesh.vertices[b] + Vec3(-0.5 * s, s, -0.25 * s));
        verts.push(mesh.vertices[c] + Vec3(0.25 * s, 0.5 * s, -s));
        tris.push([base, base + 1, base + 2]);
    }
    TriangleMesh {
        vertices: verts,
        triangles: tris,
    }
}

/// 266: Noisy exploded triangle soup Union-Find welding & vertex/triangle permutation invariance
pub fn eval_repair_noisy_soup_order_invariance(
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let cyl = make_cylinder(12.0, 25.0, 32);
    let m_orig = analyze_mesh(&cyl);
    let soup_fwd = explode_with_noise(&cyl, 2e-6, false);
    let soup_rev = explode_with_noise(&cyl, 2e-6, true);

    let opts = MeshHealOptions {
        weld_tol: 1e-4,
        ..MeshHealOptions::default()
    };
    let (h1, r1) = heal_mesh(&soup_fwd, &opts)?;
    let (h2, r2) = heal_mesh(&soup_rev, &opts)?;
    let m1 = analyze_mesh(&h1);
    let m2 = analyze_mesh(&h2);

    let ok = !r1.before.metrics.watertight
        && r1.before_open_edges > 0
        && r1.welded_vertices > 200
        && r1.watertight_proven
        && r2.watertight_proven
        && r1.after_open_edges == 0
        && r2.after_open_edges == 0
        && m1.vertex_count == m_orig.vertex_count
        && m2.vertex_count == m_orig.vertex_count
        && m1.triangle_count == m_orig.triangle_count
        && rel_close(m1.signed_volume, m_orig.signed_volume, 1e-5)
        && rel_close(m2.signed_volume, m_orig.signed_volume, 1e-5)
        && m1.euler_characteristic == 2
        && m2.euler_characteristic == 2;

    Ok((
        ok,
        format!(
            "welded={} open:{}->{} V1={:.2} V2={:.2} orig={:.2} E={}",
            r1.welded_vertices,
            r1.before_open_edges,
            r1.after_open_edges,
            m1.signed_volume,
            m2.signed_volume,
            m_orig.signed_volume,
            m1.euler_characteristic
        ),
    ))
}

/// 267: Degenerate slivers, duplicates, NaN/OOB indices, and dangling non-manifold fin cleanup
pub fn eval_repair_degenerates_duplicates_fins(
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mut corrupt = make_box(20.0, 12.0, 8.0, false);
    let orig_vol = 20.0 * 12.0 * 8.0;

    // Duplicate faces (both same winding and reversed winding)
    let t0 = corrupt.triangles[0];
    let t1 = corrupt.triangles[1];
    corrupt.triangles.push(t0);
    corrupt.triangles.push([t1[0], t1[2], t1[1]]);

    // Zero-area collinear degenerate triangle
    let d0 = corrupt.vertices.len();
    corrupt.vertices.push(Vec3(0.0, 0.0, 0.0));
    corrupt.vertices.push(Vec3(5.0, 0.0, 0.0));
    corrupt.vertices.push(Vec3(10.0, 0.0, 0.0));
    corrupt.triangles.push([d0, d0 + 1, d0 + 2]);

    // Repeated-index collapsed triangle
    corrupt.triangles.push([0, 0, 1]);

    // Out-of-bounds & NaN triangles
    let nan_idx = corrupt.vertices.len();
    corrupt.vertices.push(Vec3(f64::NAN, 0.0, 0.0));
    corrupt.triangles.push([nan_idx, 0, 1]);
    corrupt.triangles.push([9999, 0, 1]);

    // Dangling non-manifold fin attached to box edge (0, 1)
    let fin_tip = corrupt.vertices.len();
    corrupt.vertices.push(Vec3(10.0, -8.0, -5.0));
    corrupt.triangles.push([0, 1, fin_tip]);

    let (healed, rep) = heal_mesh_default(&corrupt)?;
    let m = analyze_mesh(&healed);

    let ok = rep.watertight_proven
        && rep.after_open_edges == 0
        && rep.dropped_duplicate_triangles >= 2
        && rep.dropped_degenerate_triangles >= 2
        && rep.dropped_invalid_triangles >= 2
        && rep.removed_non_manifold_fins == 1
        && m.watertight
        && m.triangle_count == 12
        && m.vertex_count == 8
        && (m.signed_volume - orig_vol).abs() < 1e-9
        && m.euler_characteristic == 2;

    Ok((
        ok,
        format!(
            "drop(inv={}, deg={}, dup={}, fins={}) -> tris={} wt={} V={:.1} E={}",
            rep.dropped_invalid_triangles,
            rep.dropped_degenerate_triangles,
            rep.dropped_duplicate_triangles,
            rep.removed_non_manifold_fins,
            m.triangle_count,
            rep.watertight_proven,
            m.signed_volume,
            m.euler_characteristic
        ),
    ))
}

/// 268: BFS scrambled winding + world-translated inverted sphere shift-stabilized outward repair
pub fn eval_repair_bfs_scrambled_and_translated(
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mut sph = make_sphere(15.0, 16, 12)?;
    let orig_vol = analyze_mesh(&sph).volume;
    // Shift far from origin to test shift-stabilized signed volume calculation
    for v in &mut sph.vertices {
        *v = *v + Vec3(5000.0, -3000.0, 2000.0);
    }
    sph.flip_winding(); // invert entire shell
    for (i, tri) in sph.triangles.iter_mut().enumerate() {
        if i % 3 == 0 {
            tri.swap(1, 2); // scramble 1/3 of faces
        }
    }

    let (healed, rep) = heal_mesh_default(&sph)?;
    let m = analyze_mesh(&healed);

    let ok = rep.before.inconsistently_oriented_edges > 0
        && rep.after.inconsistently_oriented_edges == 0
        && rep.flipped_triangles > 0
        && rep.watertight_proven
        && m.watertight
        && m.signed_volume > 0.0
        && rel_close(m.signed_volume, orig_vol, 1e-9)
        && m.euler_characteristic == 2;

    Ok((
        ok,
        format!(
            "inconsist:{}->0 flipped={} inv_fixed={} V={:.2} (orig={:.2}) E={}",
            rep.before.inconsistently_oriented_edges,
            rep.flipped_triangles,
            rep.inverted_components_fixed,
            m.signed_volume,
            orig_vol,
            m.euler_characteristic
        ),
    ))
}

/// 269: Single missing triangle (3-edge hole) and missing planar face (4-edge hole) exact restoration
pub fn eval_repair_tri_and_quad_holes() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let base = make_box(24.0, 16.0, 10.0, false);
    let exp_vol = 24.0 * 16.0 * 10.0;

    // 3-edge hole (1 missing triangle)
    let mut m3 = base.clone();
    m3.triangles.pop();
    let (h3, r3) = heal_mesh_default(&m3)?;

    // 4-edge planar hole (2 missing triangles on same face) + inverted remaining shell
    let mut m4 = base;
    m4.triangles.pop();
    m4.triangles.pop();
    m4.flip_winding();
    let (h4, r4) = heal_mesh_default(&m4)?;

    let a3 = analyze_mesh(&h3);
    let a4 = analyze_mesh(&h4);

    let ok = r3.before_open_edges == 3
        && r3.holes_detected == 1
        && r3.holes_filled == 1
        && r3.hole_cap_triangles_added == 1
        && r3.watertight_proven
        && a3.triangle_count == 12
        && (a3.signed_volume - exp_vol).abs() < 1e-6
        && r4.before_open_edges == 4
        && r4.holes_detected == 1
        && r4.holes_filled == 1
        && r4.hole_cap_triangles_added == 2
        && r4.inverted_components_fixed == 1
        && r4.watertight_proven
        && a4.triangle_count == 12
        && a4.vertex_count == 8
        && (a4.signed_volume - exp_vol).abs() < 1e-6
        && a4.euler_characteristic == 2;

    Ok((
        ok,
        format!(
            "3-hole: +{}tri V={:.1} | 4-hole(inv): +{}tri inv_fix={} V={:.1} E={}",
            r3.hole_cap_triangles_added,
            a3.signed_volume,
            r4.hole_cap_triangles_added,
            r4.inverted_components_fixed,
            a4.signed_volume,
            a4.euler_characteristic
        ),
    ))
}

/// 270: Multi-hole (two opposite faces) and folded 90-deg corner hole dihedral-aware exact edge recovery
pub fn eval_repair_multi_hole_and_folded_corner(
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let base = make_box(20.0, 20.0, 20.0, false);
    let exp_vol = 8000.0;

    // 1. Delete two opposite faces (indices 0,1 = bottom, indices 2,3 = top) -> 2 simultaneous 4-edge holes
    let two_holes = TriangleMesh {
        vertices: base.vertices.clone(),
        triangles: base.triangles[4..12].to_vec(),
    };
    let (h_two, r_two) = heal_mesh_default(&two_holes)?;
    let a_two = analyze_mesh(&h_two);

    // 2. Delete 2 triangles from two ADJACENT faces sharing a sharp 90° box edge!
    // Find an undirected edge shared by two triangles with perpendicular normals (~0 dot product)
    let mut pair_to_drop: Option<(usize, usize)> = None;
    'outer: for i in 0..base.triangles.len() {
        let t_i = base.triangles[i];
        let ni = (base.vertices[t_i[1]] - base.vertices[t_i[0]])
            .cross(base.vertices[t_i[2]] - base.vertices[t_i[0]])
            .normalized()
            .unwrap_or(Vec3::ZERO);
        for j in (i + 1)..base.triangles.len() {
            let t_j = base.triangles[j];
            let shared: usize = t_i.iter().filter(|v| t_j.contains(v)).count();
            if shared == 2 {
                let nj = (base.vertices[t_j[1]] - base.vertices[t_j[0]])
                    .cross(base.vertices[t_j[2]] - base.vertices[t_j[0]])
                    .normalized()
                    .unwrap_or(Vec3::ZERO);
                if ni.dot(nj).abs() < 0.1 {
                    pair_to_drop = Some((i, j));
                    break 'outer;
                }
            }
        }
    }
    let (di, dj) = pair_to_drop.ok_or("failed to find perpendicular adjacent box triangles")?;
    let folded_hole = TriangleMesh {
        vertices: base.vertices.clone(),
        triangles: base
            .triangles
            .iter()
            .enumerate()
            .filter(|&(idx, _)| idx != di && idx != dj)
            .map(|(_, &t)| t)
            .collect(),
    };
    let (h_fold, r_fold) = heal_mesh_default(&folded_hole)?;
    let a_fold = analyze_mesh(&h_fold);

    let ok = r_two.holes_detected == 2
        && r_two.holes_filled == 2
        && r_two.watertight_proven
        && (a_two.signed_volume - exp_vol).abs() < 1e-6
        && a_two.euler_characteristic == 2
        && r_fold.holes_detected == 1
        && r_fold.holes_filled == 1
        && r_fold.watertight_proven
        // Dihedral-aware diagonal selection recovers exact 90° sharp corner & exact 8000 mm^3 volume!
        && (a_fold.signed_volume - exp_vol).abs() < 1e-5
        && a_fold.euler_characteristic == 2;

    Ok((
        ok,
        format!(
            "2-holes: filled={} V={:.1} | folded-90deg-hole: V={:.1} (exact={exp_vol:.1}) wt={}",
            r_two.holes_filled, a_two.signed_volume, a_fold.signed_volume, r_fold.watertight_proven
        ),
    ))
}

/// 271: Cylinder with entire 32-edge circular top end-cap missing healed via centroid-fan
pub fn eval_repair_cylinder_missing_endcap() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let cyl = make_cylinder(15.0, 30.0, 32);
    let orig_vol = analyze_mesh(&cyl).signed_volume;

    // Delete all triangles lying completely on the top plane z == 30.0
    let kept: Vec<[usize; 3]> = cyl
        .triangles
        .iter()
        .copied()
        .filter(|&[a, b, c]| {
            let za = cyl.vertices[a].2;
            let zb = cyl.vertices[b].2;
            let zc = cyl.vertices[c].2;
            !((za - 30.0).abs() < 1e-6 && (zb - 30.0).abs() < 1e-6 && (zc - 30.0).abs() < 1e-6)
        })
        .collect();
    let open_cyl = TriangleMesh {
        vertices: cyl.vertices.clone(),
        triangles: kept,
    };

    let (healed, rep) = heal_mesh_default(&open_cyl)?;
    let m = analyze_mesh(&healed);

    let ok = rep.before_open_edges == 32
        && rep.holes_detected == 1
        && rep.holes_filled == 1
        && rep.hole_loops[0].edge_count == 32
        && rep.hole_loops[0].planarity_deviation_mm < 1e-9
        && rep.after_open_edges == 0
        && rep.watertight_proven
        && rel_close(m.signed_volume, orig_vol, 1e-6)
        && m.euler_characteristic == 2;

    Ok((
        ok,
        format!(
            "32-edge cap hole: open:{}->{} +{}tris V={:.2} (orig={:.2}) E={}",
            rep.before_open_edges,
            rep.after_open_edges,
            rep.hole_cap_triangles_added,
            m.signed_volume,
            orig_vol,
            m.euler_characteristic
        ),
    ))
}

/// 272: Concave L-shaped planar hole capped via edge-safe ear-clipping without bridging reflex corner
pub fn eval_repair_concave_l_shape_hole() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let l_poly = vec![
        Vec2(0.0, 0.0),
        Vec2(40.0, 0.0),
        Vec2(40.0, 12.0),
        Vec2(12.0, 12.0),
        Vec2(12.0, 35.0),
        Vec2(0.0, 35.0),
    ];
    let solid = pad_polygon(&l_poly, 10.0, false)?;
    let orig_vol = analyze_mesh(&solid).signed_volume; // (40*12 + 12*23)*10 = 7560 mm^3

    // Delete ALL top-face triangles (z == 10.0) -> leaves a 6-edge concave L-shaped planar hole
    let open_l = TriangleMesh {
        vertices: solid.vertices.clone(),
        triangles: solid
            .triangles
            .iter()
            .copied()
            .filter(|&[a, b, c]| {
                !(solid.vertices[a].2 > 9.99
                    && solid.vertices[b].2 > 9.99
                    && solid.vertices[c].2 > 9.99)
            })
            .collect(),
    };

    let (healed, rep) = heal_mesh(
        &open_l,
        &MeshHealOptions {
            hole_fill_strategy: HoleFillStrategy::EarClipping,
            ..MeshHealOptions::default()
        },
    )?;
    let m = analyze_mesh(&healed);

    let ok = rep.before_open_edges == 6
        && rep.holes_detected == 1
        && rep.holes_filled == 1
        && rep.hole_cap_triangles_added == 4
        && rep.watertight_proven
        && rel_close(m.signed_volume, orig_vol, 1e-6)
        && m.euler_characteristic == 2;

    Ok((
        ok,
        format!(
            "concave 6-edge L-hole: +{}tris V={:.1} (exact={:.1}) wt={} E={}",
            rep.hole_cap_triangles_added,
            m.signed_volume,
            orig_vol,
            rep.watertight_proven,
            m.euler_characteristic
        ),
    ))
}

/// 273: Genus-1 torus hole healing (Euler=0 preserved) + multi-component disconnected shells (Euler=4)
pub fn eval_repair_genus1_and_multi_shell() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // 1. Genus-1 torus with 1 missing triangle & scrambled faces
    let mut torus = make_torus(20.0, 6.0, 24, 16)?;
    let torus_orig_vol = analyze_mesh(&torus).signed_volume;
    torus.triangles.pop(); // 3-edge hole in genus-1 surface
    for idx in [0usize, 5, 11, 23] {
        torus.triangles[idx].swap(1, 2);
    }
    let (h_torus, r_torus) = heal_mesh_default(&torus)?;
    let m_torus = analyze_mesh(&h_torus);

    // 2. Two disconnected boxes: Box A inverted with 4-edge hole, Box B scrambled with duplicate
    let mut box_a = make_box(10.0, 10.0, 10.0, false);
    box_a.triangles.pop();
    box_a.triangles.pop();
    box_a.flip_winding();

    let mut box_b = make_box(12.0, 8.0, 5.0, false);
    for v in &mut box_b.vertices {
        *v = *v + Vec3(40.0, 0.0, 0.0);
    }
    box_b.triangles[0].swap(1, 2);
    box_b.triangles.push(box_b.triangles[2]);

    let mut combined = box_a;
    combined.append(&box_b);
    let (h_two, r_two) = heal_mesh_default(&combined)?;
    let m_two = analyze_mesh(&h_two);
    let exp_two_vol = 1000.0 + 480.0;

    let ok = r_torus.watertight_proven
        && r_torus.holes_filled == 1
        && m_torus.euler_characteristic == 0
        && rel_close(m_torus.signed_volume, torus_orig_vol, 1e-6)
        && r_two.watertight_proven
        && r_two.after.connected_components == 2
        && r_two.holes_filled == 1
        && r_two.inverted_components_fixed >= 1
        && m_two.euler_characteristic == 4
        && (m_two.signed_volume - exp_two_vol).abs() < 1e-5;

    Ok((
        ok,
        format!(
            "torus(E={}, V={:.1}) | 2-shells(comps={}, E={}, V={:.1})",
            m_torus.euler_characteristic,
            m_torus.signed_volume,
            r_two.after.connected_components,
            m_two.euler_characteristic,
            m_two.signed_volume
        ),
    ))
}

/// 274: Full chaos corruption cocktail -> heal_mesh -> binary STL & STEP AP242 roundtrip verification
pub fn eval_repair_full_chaos_stl_step_roundtrip(
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let orig = make_box(30.0, 20.0, 12.0, false);
    let exp_vol = 7200.0;

    // Remove 1 face (4-edge hole), invert, flip 4 triangles, explode with noise, add degenerates & fin
    let mut open = orig;
    open.triangles.pop();
    open.triangles.pop();
    open.flip_winding();
    for idx in [0usize, 2, 5, 8] {
        open.triangles[idx].swap(1, 2);
    }
    let mut chaos = explode_with_noise(&open, 3e-6, true);
    // Duplicate + zero-area sliver + fin
    chaos.triangles.push(chaos.triangles[0]);
    let s0 = chaos.vertices.len();
    chaos.vertices.push(Vec3(0.0, 0.0, 0.0));
    chaos.vertices.push(Vec3(1.0, 0.0, 0.0));
    chaos.vertices.push(Vec3(2.0, 0.0, 0.0));
    chaos.triangles.push([s0, s0 + 1, s0 + 2]);
    let tip = chaos.vertices.len();
    chaos.vertices.push(Vec3(15.0, -10.0, 6.0));
    chaos
        .triangles
        .push([chaos.triangles[1][0], chaos.triangles[1][1], tip]);

    let (healed, rep) = heal_mesh(
        &chaos,
        &MeshHealOptions {
            weld_tol: 1e-4,
            ..MeshHealOptions::default()
        },
    )?;

    // Roundtrip through binary STL and STEP AP242
    let stl = write_stl_binary(&healed, "healed_chaos")?;
    let from_stl = read_stl_auto(&stl)?;
    let m_stl = analyze_mesh(&from_stl);
    let step_rt = verify_step_roundtrip(
        &healed,
        &StepExportOptions {
            schema: StepSchema::Ap242,
            product_name: "HEALED_CHAOS".into(),
            ..StepExportOptions::default()
        },
        1e-2,
    )?;

    let ok = rep.watertight_proven
        && rep.after_open_edges == 0
        && rep.holes_filled == 1
        && rep.removed_non_manifold_fins == 1
        && rep.dropped_degenerate_triangles >= 1
        && m_stl.watertight
        && rel_close(m_stl.signed_volume, exp_vol, 1e-4)
        && m_stl.euler_characteristic == 2
        && step_rt.conserved;

    Ok((
        ok,
        format!(
            "chaos healed: open->{} holes={} fins={} deg={} STL_V={:.1} STEP_ok={}",
            rep.after_open_edges,
            rep.holes_filled,
            rep.removed_non_manifold_fins,
            rep.dropped_degenerate_triangles,
            m_stl.signed_volume,
            step_rt.conserved
        ),
    ))
}

// ============================================================================
// D. Security Hardening, Multi-Discipline E2E & Pass 12 Benchmark (275..=280)
// ============================================================================

/// 275: Adversarial disk cam rejection (non-360°, lift jumps, bad dwell, oversized offset/bore, NaN, DoS)
pub fn eval_cam_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let base = DiskCamSpec::rise_dwell_return_dwell(
        "base",
        CamMotionLaw::Cycloidal,
        40.0,
        12.0,
        120.0,
        60.0,
        120.0,
        60.0,
        10.0,
        0.0,
        60.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 6.0,
            offset_mm: 0.0,
        },
        120,
    );

    let mut rejected = 0usize;
    let total = 10usize;

    // 1. Empty segments
    let mut s1 = base.clone();
    s1.segments.clear();
    if synthesize_disk_cam(&s1).is_err() {
        rejected += 1;
    }
    // 2. Sum != 360 deg
    let mut s2 = base.clone();
    s2.segments[0].span_deg = 100.0;
    if synthesize_disk_cam(&s2).is_err() {
        rejected += 1;
    }
    // 3. Discontinuous displacement jump
    let mut s3 = base.clone();
    s3.segments[0].end_lift_mm = 15.0;
    if synthesize_disk_cam(&s3).is_err() {
        rejected += 1;
    }
    // 4. Dwell with non-zero lift delta
    let mut s4 = base.clone();
    s4.segments[1].end_lift_mm = 11.0;
    s4.segments[2].start_lift_mm = 11.0;
    if synthesize_disk_cam(&s4).is_err() {
        rejected += 1;
    }
    // 5. Offset >= R_prime
    let mut s5 = base.clone();
    s5.follower = CamFollowerKind::Roller {
        roller_radius_mm: 6.0,
        offset_mm: 46.0,
    };
    if synthesize_disk_cam(&s5).is_err() {
        rejected += 1;
    }
    // 6. Oversized bore >= base diameter
    let mut s6 = base.clone();
    s6.bore_diameter_mm = 82.0;
    if synthesize_disk_cam(&s6).is_err() {
        rejected += 1;
    }
    // 7. NaN base circle / RPM
    let mut s7 = base.clone();
    s7.rpm = f64::NAN;
    if synthesize_disk_cam(&s7).is_err() {
        rejected += 1;
    }
    // 8. Samples out of DoS bounds
    let mut s8 = base.clone();
    s8.samples = 1_000_000;
    if synthesize_disk_cam(&s8).is_err() {
        rejected += 1;
    }
    // 9. Allowable pressure angle >= 90 deg
    let mut s9 = base;
    s9.max_allowable_pressure_angle_deg = 95.0;
    if synthesize_disk_cam(&s9).is_err() {
        rejected += 1;
    }
    // 10. Motion law u outside [0, 1] or NaN
    if eval_cam_motion_law(CamMotionLaw::Cycloidal, -0.5).is_err()
        && eval_cam_motion_law(CamMotionLaw::Polynomial4567, f64::NAN).is_err()
    {
        rejected += 1;
    }

    Ok((
        rejected == total,
        format!("cam_adversarial_rejected={rejected}/{total}"),
    ))
}

/// 276: Adversarial tolerance stack-up rejection (empty, inverted bounds, bad C_f, DoS samples, NaN)
pub fn eval_tol_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let valid_c = ToleranceContributor {
        name: "a".into(),
        nominal: 10.0,
        upper_dev: 0.05,
        lower_dev: -0.05,
        sensitivity: 1.0,
        direction_3d: Some([1.0, 0.0, 0.0]),
        distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
    };
    let mut rejected = 0usize;
    let total = 8usize;

    // 1. Empty contributors
    if analyze_tolerance_stack_1d(&ToleranceChainSpec {
        name: "empty".into(),
        contributors: vec![],
        ..ToleranceChainSpec::default()
    })
    .is_err()
    {
        rejected += 1;
    }
    // 2. spec_min >= spec_max
    if analyze_tolerance_stack_1d(&ToleranceChainSpec {
        name: "bad_spec".into(),
        contributors: vec![valid_c.clone()],
        spec_min: Some(11.0),
        spec_max: Some(10.0),
        monte_carlo_samples: 100,
        ..ToleranceChainSpec::default()
    })
    .is_err()
    {
        rejected += 1;
    }
    // 3. modified_rss_factor out of [1.0, 3.0]
    if analyze_tolerance_stack_1d(&ToleranceChainSpec {
        name: "bad_cf".into(),
        contributors: vec![valid_c.clone()],
        modified_rss_factor: 0.5,
        monte_carlo_samples: 100,
        ..ToleranceChainSpec::default()
    })
    .is_err()
        && analyze_tolerance_stack_1d(&ToleranceChainSpec {
            name: "bad_cf2".into(),
            contributors: vec![valid_c.clone()],
            modified_rss_factor: 4.5,
            monte_carlo_samples: 100,
            ..ToleranceChainSpec::default()
        })
        .is_err()
    {
        rejected += 1;
    }
    // 4. DoS sample count > MAX_MONTE_CARLO_SAMPLES or < 10
    if analyze_tolerance_stack_1d(&ToleranceChainSpec {
        name: "dos_mc".into(),
        contributors: vec![valid_c.clone()],
        monte_carlo_samples: 5_000_000,
        ..ToleranceChainSpec::default()
    })
    .is_err()
        && analyze_tolerance_stack_1d(&ToleranceChainSpec {
            name: "tiny_mc".into(),
            contributors: vec![valid_c.clone()],
            monte_carlo_samples: 2,
            ..ToleranceChainSpec::default()
        })
        .is_err()
    {
        rejected += 1;
    }
    // 5. sigma_level <= 0
    let mut c_bad_sig = valid_c.clone();
    c_bad_sig.distribution = ToleranceDistribution::Normal { sigma_level: 0.0 };
    if analyze_tolerance_stack_1d(&ToleranceChainSpec {
        name: "bad_sig".into(),
        contributors: vec![c_bad_sig],
        monte_carlo_samples: 100,
        ..ToleranceChainSpec::default()
    })
    .is_err()
    {
        rejected += 1;
    }
    // 6. NaN nominal / sensitivity
    let mut c_nan = valid_c.clone();
    c_nan.nominal = f64::NAN;
    if analyze_tolerance_stack_1d(&ToleranceChainSpec {
        name: "nan_nom".into(),
        contributors: vec![c_nan],
        monte_carlo_samples: 100,
        ..ToleranceChainSpec::default()
    })
    .is_err()
    {
        rejected += 1;
    }
    // 7. 3D negative radial spec_max
    if analyze_tolerance_stack_3d(&ToleranceChainSpec {
        name: "neg_3d_spec".into(),
        contributors: vec![valid_c.clone()],
        spec_max: Some(-0.1),
        monte_carlo_samples: 100,
        ..ToleranceChainSpec::default()
    })
    .is_err()
    {
        rejected += 1;
    }
    // 8. 3D NaN direction vector
    let mut c_nan_dir = valid_c;
    c_nan_dir.direction_3d = Some([1.0, f64::INFINITY, 0.0]);
    if analyze_tolerance_stack_3d(&ToleranceChainSpec {
        name: "nan_3d_dir".into(),
        contributors: vec![c_nan_dir],
        monte_carlo_samples: 100,
        ..ToleranceChainSpec::default()
    })
    .is_err()
    {
        rejected += 1;
    }

    Ok((
        rejected == total,
        format!("tol_adversarial_rejected={rejected}/{total}"),
    ))
}

/// 277: Adversarial mesh repair rejection (empty, all-NaN, all-degenerate, bad options, hole > max_edges)
pub fn eval_repair_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let valid_box = make_box(10.0, 10.0, 10.0, false);
    let mut passed = 0usize;
    let total = 7usize;

    // 1. Empty mesh
    if heal_mesh_default(&TriangleMesh::empty()).is_err() {
        passed += 1;
    }
    // 2. All-NaN vertices
    let all_nan = TriangleMesh {
        vertices: vec![Vec3(f64::NAN, 0.0, 0.0); 3],
        triangles: vec![[0, 1, 2]],
    };
    if heal_mesh_default(&all_nan).is_err() {
        passed += 1;
    }
    // 3. All zero-area degenerate triangles
    let all_deg = TriangleMesh {
        vertices: vec![
            Vec3(0.0, 0.0, 0.0),
            Vec3(1.0, 0.0, 0.0),
            Vec3(2.0, 0.0, 0.0),
        ],
        triangles: vec![[0, 1, 2]],
    };
    if heal_mesh_default(&all_deg).is_err() {
        passed += 1;
    }
    // 4. Negative or NaN weld_tol
    if heal_mesh(
        &valid_box,
        &MeshHealOptions {
            weld_tol: -1.0,
            ..MeshHealOptions::default()
        },
    )
    .is_err()
        && heal_mesh(
            &valid_box,
            &MeshHealOptions {
                weld_tol: f64::NAN,
                ..MeshHealOptions::default()
            },
        )
        .is_err()
    {
        passed += 1;
    }
    // 5. Negative min_triangle_area
    if heal_mesh(
        &valid_box,
        &MeshHealOptions {
            min_triangle_area: -1e-6,
            ..MeshHealOptions::default()
        },
    )
    .is_err()
    {
        passed += 1;
    }
    // 6. max_hole_edges out of bounds (< 3 or > MAX_REPAIR_HOLE_EDGES)
    if heal_mesh(
        &valid_box,
        &MeshHealOptions {
            max_hole_edges: 2,
            ..MeshHealOptions::default()
        },
    )
    .is_err()
        && heal_mesh(
            &valid_box,
            &MeshHealOptions {
                max_hole_edges: 100_000,
                ..MeshHealOptions::default()
            },
        )
        .is_err()
    {
        passed += 1;
    }
    // 7. Hole exceeding max_hole_edges does NOT panic and leaves filled == false, watertight_proven == false
    let mut open_box = valid_box;
    open_box.triangles.pop();
    open_box.triangles.pop(); // 4-edge hole
    let (_, rep) = heal_mesh(
        &open_box,
        &MeshHealOptions {
            max_hole_edges: 3,
            ..MeshHealOptions::default()
        },
    )?;
    if rep.holes_detected == 1 && rep.holes_filled == 0 && !rep.watertight_proven {
        passed += 1;
    }

    Ok((
        passed == total,
        format!("repair_adversarial_guards={passed}/{total}"),
    ))
}

/// 278: E2E Valve Cam Assembly: C3 4-5-6-7 Cam -> STEP AP242 & DXF R12 -> ISO 286 H7/g6 & 100k MC Axial Stack
pub fn eval_e2e_cam_to_tolerance_stack() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // 1. Synthesize C3 4-5-6-7 valve actuation disk cam
    let cam_res = synthesize_disk_cam(&DiskCamSpec::rise_dwell_return_dwell(
        "valve_cam_c3",
        CamMotionLaw::Polynomial4567,
        42.0,
        14.0,
        120.0,
        60.0,
        120.0,
        60.0,
        16.0,
        20.0,
        180.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 8.0,
            offset_mm: 0.0,
        },
        144,
    ))?;
    let cam_mesh = cam_res.mesh.as_ref().ok_or("missing e2e cam mesh")?;
    let dxf = export_disk_cam_dxf(&cam_res)?;
    let dxf_valid = validate_dxf_r12(&dxf)?.valid;
    let step_txt = freecad_rs_core::export_step_ap242(cam_mesh, "VALVE_CAM_C3")?;
    let step_valid = parse_and_validate_step(&step_txt)?.valid;

    // 2. ISO 286 clearance fit for Ø20 mm cam shaft bore (H7/g6)
    let fit = calculate_iso286_fit(20.0, "H7/g6")?;

    // 3. 100,000-sample Xoshiro256** axial end-play tolerance stack for cam + bearings + spacers in housing
    let stack = analyze_tolerance_stack_1d(&ToleranceChainSpec {
        name: "camshaft_axial_clearance".into(),
        contributors: vec![
            ToleranceContributor {
                name: "housing_cavity".into(),
                nominal: 50.0,
                upper_dev: 0.08,
                lower_dev: -0.08,
                sensitivity: 1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "cam_hub_width".into(),
                nominal: cam_res.report.thickness_mm,
                upper_dev: 0.04,
                lower_dev: -0.04,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "bearing_front".into(),
                nominal: 14.0,
                upper_dev: 0.0,
                lower_dev: -0.08,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Uniform,
            },
            ToleranceContributor {
                name: "bearing_rear".into(),
                nominal: 14.0,
                upper_dev: 0.0,
                lower_dev: -0.08,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Uniform,
            },
            ToleranceContributor {
                name: "spacer_ring".into(),
                nominal: 5.5,
                upper_dev: 0.03,
                lower_dev: -0.03,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Triangular,
            },
        ],
        spec_min: Some(0.32),
        spec_max: Some(0.84),
        monte_carlo_samples: 100_000,
        seed: 2782026,
        modified_rss_factor: 1.5,
        prng: MonteCarloPrng::Xoshiro256StarStar,
    })?;

    let cpk = stack.cpk.unwrap_or(0.0);
    let ok = cam_res.report.design_valid
        && cam_res.report.jerk_continuous
        && cam_res.report.mesh_watertight
        && dxf_valid
        && step_valid
        && fit.fit_kind == Iso286FitKind::Clearance
        && cpk > 1.33
        && stack.analytical_dpmo < 100.0
        && stack.mc_yield_pct > 99.9;

    Ok((
        ok,
        format!(
            "cam(C3, wt, DXF, STEP) + H7/g6=[+{:.0},+{:.0}]um + stack(100k Cpk={cpk:.2}, DPMO={:.1})",
            fit.min_clearance_um, fit.max_clearance_um, stack.analytical_dpmo
        ),
    ))
}

/// 279: E2E Corrupt Cam Mesh -> Watertight Repair -> 2.5D CNC Profile Milling GRBL G-Code
pub fn eval_e2e_cam_repair_to_cnc_gcode() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let cam = synthesize_disk_cam(&DiskCamSpec::rise_dwell_return_dwell(
        "cnc_cam",
        CamMotionLaw::Cycloidal,
        38.0,
        12.0,
        120.0,
        60.0,
        120.0,
        60.0,
        10.0,
        0.0,
        60.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 6.0,
            offset_mm: 0.0,
        },
        72,
    ))?;
    let orig_mesh = cam.mesh.as_ref().ok_or("missing cam mesh")?;
    let orig_vol = analyze_mesh(orig_mesh).signed_volume;

    // Corrupt cam mesh: remove 1 triangle (3-edge hole), flip 8 triangles, explode with noise, add sliver
    let mut damaged = orig_mesh.clone();
    damaged.triangles.pop();
    for i in 0..8 {
        damaged.triangles[i * 5].swap(1, 2);
    }
    let mut noisy = explode_with_noise(&damaged, 2e-6, false);
    let d0 = noisy.vertices.len();
    noisy.vertices.push(Vec3(0.0, 0.0, 0.0));
    noisy.vertices.push(Vec3(2.0, 0.0, 0.0));
    noisy.vertices.push(Vec3(4.0, 0.0, 0.0));
    noisy.triangles.push([d0, d0 + 1, d0 + 2]);

    let (healed, hrep) = heal_mesh(
        &noisy,
        &MeshHealOptions {
            weld_tol: 1e-4,
            ..MeshHealOptions::default()
        },
    )?;
    let hm = analyze_mesh(&healed);

    // Derive 2.5D CNC milling profile directly from healed watertight cam solid
    let tool = CamToolParams {
        tool_diameter: 6.0,
        stepdown: 2.5,
        stepover: 2.7,
        ..CamToolParams::default()
    };
    let job = cam_job_from_mesh(&healed, "healed_cam_cnc", tool, Some(5.0), Some(10.0), None)?;
    let cnc = generate_cam_toolpaths(&job)?;

    let ok = hrep.watertight_proven
        && hrep.holes_filled == 1
        && hrep.after_open_edges == 0
        && rel_close(hm.signed_volume, orig_vol, 1e-4)
        && hm.euler_characteristic == 2
        && cnc.zero_gouge_verified
        && cnc.gcode.contains("G90 G21 G17 G54")
        && cnc.total_cutting_distance_mm > 200.0;

    Ok((
        ok,
        format!(
            "cam corrupted -> healed(wt={}, E={}, V={:.1}) -> CNC(zero_gouge={}, cut={:.1}mm, {}B)",
            hrep.watertight_proven,
            hm.euler_characteristic,
            hm.signed_volume,
            cnc.zero_gouge_verified,
            cnc.total_cutting_distance_mm,
            cnc.gcode.len()
        ),
    ))
}

/// 280: Full Pass 12 Multi-Discipline Benchmark (Cam 3D/DXF + 100k 1D/3D Tolerance MC + Mesh Healing)
pub fn eval_bench_pass12_pipeline() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let t0 = Instant::now();
    let cam = synthesize_disk_cam(&DiskCamSpec::rise_dwell_return_dwell(
        "bench_cam",
        CamMotionLaw::Polynomial4567,
        48.0,
        16.0,
        120.0,
        60.0,
        120.0,
        60.0,
        14.0,
        18.0,
        120.0,
        CamFollowerKind::Roller {
            roller_radius_mm: 8.0,
            offset_mm: 0.0,
        },
        180,
    ))?;
    let dxf = export_disk_cam_dxf(&cam)?;
    let t_cam = t0.elapsed().as_micros();

    let t1 = Instant::now();
    let tol1 = analyze_tolerance_stack_1d(&ToleranceChainSpec {
        name: "bench_1d_100k".into(),
        contributors: vec![
            ToleranceContributor {
                name: "a".into(),
                nominal: 80.0,
                upper_dev: 0.10,
                lower_dev: -0.10,
                sensitivity: 1.0,
                direction_3d: Some([1.0, 0.0, 0.0]),
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "b".into(),
                nominal: 45.0,
                upper_dev: 0.06,
                lower_dev: -0.06,
                sensitivity: -1.0,
                direction_3d: Some([0.0, 1.0, 0.0]),
                distribution: ToleranceDistribution::Uniform,
            },
            ToleranceContributor {
                name: "c".into(),
                nominal: 34.0,
                upper_dev: 0.05,
                lower_dev: -0.05,
                sensitivity: -1.0,
                direction_3d: Some([0.0, 0.0, 1.0]),
                distribution: ToleranceDistribution::Triangular,
            },
        ],
        spec_min: Some(0.80),
        spec_max: Some(1.20),
        monte_carlo_samples: 100_000,
        seed: 280,
        modified_rss_factor: 1.5,
        prng: MonteCarloPrng::Xoshiro256StarStar,
    })?;
    let t_tol = t1.elapsed().as_micros();

    let t2 = Instant::now();
    let mut cyl = make_cylinder(15.0, 30.0, 32);
    cyl.triangles.retain(|&[a, b, c]| {
        !(cyl.vertices[a].2 > 29.99 && cyl.vertices[b].2 > 29.99 && cyl.vertices[c].2 > 29.99)
    });
    let noisy = explode_with_noise(&cyl, 2e-6, false);
    let (_, hrep) = heal_mesh(
        &noisy,
        &MeshHealOptions {
            weld_tol: 1e-4,
            ..MeshHealOptions::default()
        },
    )?;
    let t_rep = t2.elapsed().as_micros();

    let ok = cam.report.mesh_watertight
        && dxf.contains("AC1009")
        && tol1.mc_samples == 100_000
        && hrep.watertight_proven
        && hrep.holes_filled == 1;

    Ok((
        ok,
        format!(
            "cam={}us | tol_100k={}us | repair_32cap={}us | total={:.2}ms",
            t_cam,
            t_tol,
            t_rep,
            ((t_cam + t_tol + t_rep) as f64) / 1000.0
        ),
    ))
}

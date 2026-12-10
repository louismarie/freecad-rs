use freecad_rs_core::{
    analyze_mesh, bergstrasser_factor, compression_spring_rate, constitutive_matrix_2d,
    cst_element_stiffness, cst_strain_displacement_matrix, design_bolted_flange,
    design_compression_spring, design_torsion_spring, export_plane_fea_svg,
    generate_notched_plate_mesh, generate_plate_with_hole_mesh,
    generate_quarter_plate_with_hole_mesh, generate_rect_plate_mesh, iso_bolt_tensile_stress_area,
    read_glb, read_stl_auto, solve_plane_fea, spring_index, torsion_inner_factor,
    verify_step_roundtrip, wahl_factor, write_glb, write_stl_binary, BoltedFlangeSpec,
    CompressionEndStyle, CompressionSpringSpec, DiagonalPattern, GasketSpec, PlaneAnalysisMode,
    PlaneCstElement, PlaneFeaModelSpec, PlaneFeaNode, PlaneMesh2D, PlaneNodalLoad, PlaneSupport,
    PlaneSvgOptions, SpringEndCondition, SpringMaterialPreset, SpringMaterialSpec,
    StepExportOptions, StepSchema, TorsionSpringSpec, Vec2,
};
use std::f64::consts::PI;

fn rel_close(actual: f64, expected: f64, rel_tol: f64) -> bool {
    let denom = expected.abs().max(1e-12);
    (actual - expected).abs() <= rel_tol * denom
}

/// 213: 2D CST stiffness matrix symmetry, rigid-body nullspace (tx, ty, rz), and CW/CCW invariance
pub fn eval_plane_fea_cst_stiffness_symmetry() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    let e = 210_000.0;
    let nu = 0.30;
    let t = 6.0;
    let p1 = Vec2(1.5, 2.0);
    let p2 = Vec2(8.5, 3.2);
    let p3 = Vec2(4.0, 9.5);

    let d_ps = constitutive_matrix_2d(PlaneAnalysisMode::PlaneStress, e, nu)?;
    let d_pe = constitutive_matrix_2d(PlaneAnalysisMode::PlaneStrain, e, nu)?;
    let ke_ps = cst_element_stiffness(p1, p2, p3, t, &d_ps)?;
    let ke_pe = cst_element_stiffness(p1, p2, p3, t, &d_pe)?;
    let ke_cw = cst_element_stiffness(p1, p3, p2, t, &d_ps)?; // swapped p2 <-> p3

    // Exact symmetry & CW/CCW invariance (with node indices 2 <-> 3 swapped back)
    let mut max_sym_err = 0.0f64;
    let mut max_cw_err = 0.0f64;
    let perm_cw = [0usize, 1, 4, 5, 2, 3];
    let k_scale = ke_ps[0][0].max(ke_ps[1][1]).max(1.0);
    for i in 0..6 {
        for j in 0..6 {
            max_sym_err = max_sym_err
                .max((ke_ps[i][j] - ke_ps[j][i]).abs() / k_scale)
                .max((ke_pe[i][j] - ke_pe[j][i]).abs() / k_scale);
            max_cw_err =
                max_cw_err.max((ke_ps[i][j] - ke_cw[perm_cw[i]][perm_cw[j]]).abs() / k_scale);
        }
    }

    // 3 exact rigid-body nullspace modes: tx, ty, infinitesimal rotation rz = (-y, +x)
    let rigid_modes: [[f64; 6]; 3] = [
        [1.0, 0.0, 1.0, 0.0, 1.0, 0.0],
        [0.0, 1.0, 0.0, 1.0, 0.0, 1.0],
        [-p1.1, p1.0, -p2.1, p2.0, -p3.1, p3.0],
    ];
    let mut max_null_err = 0.0f64;
    for ke in [&ke_ps, &ke_pe] {
        for mode in &rigid_modes {
            for row in ke {
                let dot: f64 = row.iter().zip(mode.iter()).map(|(a, b)| a * b).sum();
                max_null_err = max_null_err.max(dot.abs() / k_scale);
            }
        }
    }

    // Positive strain energy on pure uniaxial stretch u = [x1, 0, x2, 0, x3, 0]
    let stretch = [p1.0, 0.0, p2.0, 0.0, p3.0, 0.0];
    let mut energy_ps = 0.0;
    let mut energy_pe = 0.0;
    for i in 0..6 {
        for j in 0..6 {
            energy_ps += 0.5 * stretch[i] * ke_ps[i][j] * stretch[j];
            energy_pe += 0.5 * stretch[i] * ke_pe[i][j] * stretch[j];
        }
    }
    let (_, area) = cst_strain_displacement_matrix(p1, p2, p3)?;
    let exp_e_ps = 0.5 * t * area * d_ps[0][0];
    let exp_e_pe = 0.5 * t * area * d_pe[0][0];

    let ok = max_sym_err < 1e-14
        && max_cw_err < 1e-14
        && max_null_err < 1e-13
        && rel_close(energy_ps, exp_e_ps, 1e-12)
        && rel_close(energy_pe, exp_e_pe, 1e-12)
        && energy_pe > energy_ps;

    Ok((
        ok,
        format!(
            "sym={max_sym_err:.2e} null={max_null_err:.2e} cw_inv={max_cw_err:.2e} U_ps={energy_ps:.2} U_pe={energy_pe:.2}"
        ),
    ))
}

/// 214: Exact uniaxial tension patch test (structured + distorted interior node) verifying Hooke & Poisson
pub fn eval_plane_fea_uniaxial_tension_patch() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    let w = 100.0;
    let h = 50.0;
    let t = 4.0;
    let e = 200_000.0;
    let nu = 0.30;
    let sigma0 = 120.0; // MPa -> F = 120 * 50 * 4 = 24,000 N

    // 1. Structured 8x4 mesh
    let mesh = generate_rect_plate_mesh(
        w,
        h,
        8,
        4,
        t,
        e,
        nu,
        Some(250.0),
        DiagonalPattern::Alternating,
    )?;
    let supports: Vec<PlaneSupport> = mesh
        .left_edge
        .iter()
        .enumerate()
        .map(|(i, id)| {
            if i == 0 {
                PlaneSupport::fixed(id)
            } else {
                PlaneSupport::roller_y(id)
            }
        })
        .collect();
    let tractions = PlaneMesh2D::edge_tractions_on(&mesh.right_edge, sigma0, 0.0, t);
    let spec = mesh.into_model_spec(
        "uniaxial_patch_structured",
        PlaneAnalysisMode::PlaneStress,
        supports,
        vec![],
        tractions,
    );
    let rep = solve_plane_fea(&spec)?;

    let exp_ex = sigma0 / e;
    let exp_ey = -nu * exp_ex;
    let exp_ux_right = exp_ex * w;
    let exp_uy_top = exp_ey * h;

    let mut max_stress_err = 0.0f64;
    let mut max_strain_err = 0.0f64;
    for el in &rep.elements {
        max_stress_err = max_stress_err
            .max((el.stress_x - sigma0).abs())
            .max(el.stress_y.abs())
            .max(el.shear_stress_xy.abs())
            .max((el.von_mises_stress - sigma0).abs());
        max_strain_err = max_strain_err
            .max((el.strain_x - exp_ex).abs())
            .max((el.strain_y - exp_ey).abs())
            .max(el.shear_strain_xy.abs());
    }

    // 2. Classic MacNeal-Harder distorted 5-node interior-node patch test
    let dist_spec = PlaneFeaModelSpec {
        name: "uniaxial_patch_distorted".into(),
        mode: PlaneAnalysisMode::PlaneStress,
        nodes: vec![
            PlaneFeaNode {
                id: "n0".into(),
                position: Vec2(0.0, 0.0),
            },
            PlaneFeaNode {
                id: "n1".into(),
                position: Vec2(w, 0.0),
            },
            PlaneFeaNode {
                id: "n2".into(),
                position: Vec2(w, h),
            },
            PlaneFeaNode {
                id: "n3".into(),
                position: Vec2(0.0, h),
            },
            PlaneFeaNode {
                id: "nc".into(),
                position: Vec2(37.0, 19.0),
            }, // asymmetric interior node
        ],
        elements: vec![
            PlaneCstElement {
                id: "e0".into(),
                nodes: ["n0".into(), "n1".into(), "nc".into()],
                thickness: t,
                youngs_modulus: e,
                poissons_ratio: nu,
                yield_strength: None,
            },
            PlaneCstElement {
                id: "e1".into(),
                nodes: ["n1".into(), "n2".into(), "nc".into()],
                thickness: t,
                youngs_modulus: e,
                poissons_ratio: nu,
                yield_strength: None,
            },
            PlaneCstElement {
                id: "e2".into(),
                nodes: ["n2".into(), "n3".into(), "nc".into()],
                thickness: t,
                youngs_modulus: e,
                poissons_ratio: nu,
                yield_strength: None,
            },
            PlaneCstElement {
                id: "e3".into(),
                nodes: ["n3".into(), "n0".into(), "nc".into()],
                thickness: t,
                youngs_modulus: e,
                poissons_ratio: nu,
                yield_strength: None,
            },
        ],
        supports: vec![PlaneSupport::fixed("n0"), PlaneSupport::roller_y("n3")],
        nodal_loads: vec![],
        edge_tractions: vec![freecad_rs_core::PlaneEdgeTraction {
            node_a: "n1".into(),
            node_b: "n2".into(),
            tx: sigma0,
            ty: 0.0,
            thickness: t,
        }],
    };
    let rep_d = solve_plane_fea(&dist_spec)?;
    for el in &rep_d.elements {
        max_stress_err = max_stress_err
            .max((el.stress_x - sigma0).abs())
            .max(el.stress_y.abs())
            .max(el.shear_stress_xy.abs());
    }

    let n_tr = rep
        .nodes
        .iter()
        .find(|n| (n.position.0 - w).abs() < 1e-9 && (n.position.1 - h).abs() < 1e-9)
        .ok_or("missing top-right node")?;
    let ux_err = (n_tr.ux - exp_ux_right).abs();
    let uy_err = (n_tr.uy - exp_uy_top).abs();

    let ok = rep.equilibrium.balanced
        && rep_d.equilibrium.balanced
        && max_stress_err < 1e-9
        && max_strain_err < 1e-13
        && ux_err < 1e-11
        && uy_err < 1e-11;

    Ok((
        ok,
        format!(
            "sx={sigma0:.1} ex={exp_ex:.3e} ey={exp_ey:.3e} stress_err={max_stress_err:.2e} ux_err={ux_err:.2e} uy_err={uy_err:.2e}"
        ),
    ))
}

/// 215: Plane Strain vs Plane Stress exact constitutive comparison (out-of-plane sigma_z & stiffness ratio)
pub fn eval_plane_fea_plane_strain_vs_stress() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    let w = 80.0;
    let h = 40.0;
    let t = 1.0;
    let e = 210_000.0;
    let nu = 0.30;
    let sigma0 = 100.0;

    let build = |mode: PlaneAnalysisMode| -> Result<freecad_rs_core::PlaneFeaSolutionReport, Box<dyn std::error::Error>> {
        let mesh = generate_rect_plate_mesh(
            w,
            h,
            6,
            3,
            t,
            e,
            nu,
            Some(300.0),
            DiagonalPattern::Alternating,
        )?;
        let supports: Vec<PlaneSupport> = mesh
            .left_edge
            .iter()
            .enumerate()
            .map(|(i, id)| {
                if i == 0 {
                    PlaneSupport::fixed(id)
                } else {
                    PlaneSupport::roller_y(id)
                }
            })
            .collect();
        let tractions = PlaneMesh2D::edge_tractions_on(&mesh.right_edge, sigma0, 0.0, t);
        let spec = mesh.into_model_spec("ps_vs_pe", mode, supports, vec![], tractions);
        Ok(solve_plane_fea(&spec)?)
    };

    let rep_ps = build(PlaneAnalysisMode::PlaneStress)?;
    let rep_pe = build(PlaneAnalysisMode::PlaneStrain)?;

    let el_ps = rep_ps.elements.first().ok_or("no ps elem")?;
    let el_pe = rep_pe.elements.first().ok_or("no pe elem")?;

    let exp_ex_pe = (1.0 - nu * nu) * sigma0 / e;
    let exp_ey_pe = -nu * (1.0 + nu) * sigma0 / e;
    let exp_sz_pe = nu * sigma0;
    let exp_vm_pe = sigma0 * (1.0 - nu + nu * nu).sqrt();
    let ratio = el_pe.strain_x / el_ps.strain_x;

    let ok = rep_ps.equilibrium.balanced
        && rep_pe.equilibrium.balanced
        && rel_close(el_pe.strain_x, exp_ex_pe, 1e-11)
        && rel_close(el_pe.strain_y, exp_ey_pe, 1e-11)
        && rel_close(el_pe.stress_z, exp_sz_pe, 1e-11)
        && el_ps.stress_z.abs() < 1e-12
        && rel_close(el_pe.von_mises_stress, exp_vm_pe, 1e-11)
        && rel_close(ratio, 1.0 - nu * nu, 1e-11);

    Ok((
        ok,
        format!(
            "ex_ratio={ratio:.6}(exp=0.910000) sz_pe={:.2} vm_pe={:.3}(exp={exp_vm_pe:.3})",
            el_pe.stress_z, el_pe.von_mises_stress
        ),
    ))
}

/// 216: Pure shear patch test (tau_xy = tau_0 -> s1 = +tau_0, s2 = -tau_0 at 45 deg, vm = sqrt(3)*tau_0)
pub fn eval_plane_fea_pure_shear_patch() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let w = 60.0;
    let h = 60.0;
    let t = 5.0;
    let e = 200_000.0;
    let nu = 0.25;
    let g = e / (2.0 * (1.0 + nu));
    let tau0 = 50.0;

    let mesh = generate_rect_plate_mesh(
        w,
        h,
        6,
        6,
        t,
        e,
        nu,
        Some(250.0),
        DiagonalPattern::Alternating,
    )?;
    // Minimal statically determinate 3-DOF supports (pin bottom-left, vertical roller bottom-right)
    let supports = vec![
        PlaneSupport::fixed(mesh.bottom_edge.first().ok_or("missing bl")?),
        PlaneSupport::roller_x(mesh.bottom_edge.last().ok_or("missing br")?),
    ];
    let mut tractions = Vec::new();
    tractions.extend(PlaneMesh2D::edge_tractions_on(&mesh.top_edge, tau0, 0.0, t));
    tractions.extend(PlaneMesh2D::edge_tractions_on(
        &mesh.bottom_edge,
        -tau0,
        0.0,
        t,
    ));
    tractions.extend(PlaneMesh2D::edge_tractions_on(
        &mesh.right_edge,
        0.0,
        tau0,
        t,
    ));
    tractions.extend(PlaneMesh2D::edge_tractions_on(
        &mesh.left_edge,
        0.0,
        -tau0,
        t,
    ));

    let spec = mesh.into_model_spec(
        "pure_shear_patch",
        PlaneAnalysisMode::PlaneStress,
        supports,
        vec![],
        tractions,
    );
    let rep = solve_plane_fea(&spec)?;

    let exp_gxy = tau0 / g;
    let exp_vm = 3.0_f64.sqrt() * tau0;
    let mut max_err = 0.0f64;
    for el in &rep.elements {
        max_err = max_err
            .max(el.stress_x.abs())
            .max(el.stress_y.abs())
            .max((el.shear_stress_xy - tau0).abs())
            .max((el.shear_strain_xy - exp_gxy).abs() * e)
            .max((el.principal_s1 - tau0).abs())
            .max((el.principal_s2 + tau0).abs())
            .max((el.principal_angle_deg - 45.0).abs())
            .max((el.von_mises_stress - exp_vm).abs());
    }

    let ok = rep.equilibrium.balanced && max_err < 1e-8;
    Ok((
        ok,
        format!(
            "tau={tau0:.1} gxy={exp_gxy:.4e} s1=+50 s2=-50 angle=45.0 vm={exp_vm:.3} max_err={max_err:.2e}"
        ),
    ))
}

/// 217: 2D Cantilever plate mesh refinement convergence toward Timoshenko/Euler-Bernoulli beam
pub fn eval_plane_fea_cantilever_convergence() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    let l: f64 = 200.0;
    let h: f64 = 40.0;
    let t: f64 = 5.0;
    let e: f64 = 200_000.0;
    let nu: f64 = 0.30;
    let g = e / (2.0 * (1.0 + nu));
    let p_total: f64 = -2_000.0; // N downward
    let ty = p_total / (h * t);

    let i_z = t * h.powi(3) / 12.0;
    let area = h * t;
    let kappa = 5.0 / 6.0;
    let delta_timoshenko =
        p_total.abs() * l.powi(3) / (3.0 * e * i_z) + p_total.abs() * l / (kappa * g * area);

    let mut tip_disps = Vec::new();
    let mut all_eq = true;
    for &(nx, ny) in &[(8, 4), (16, 8), (28, 12)] {
        let mesh = generate_rect_plate_mesh(
            l,
            h,
            nx,
            ny,
            t,
            e,
            nu,
            Some(250.0),
            DiagonalPattern::Alternating,
        )?;
        let supports: Vec<PlaneSupport> = mesh.left_edge.iter().map(PlaneSupport::fixed).collect();
        let tractions = PlaneMesh2D::edge_tractions_on(&mesh.right_edge, 0.0, ty, t);
        let mid_right = mesh
            .right_edge
            .get(ny / 2)
            .cloned()
            .ok_or("missing mid right")?;
        let spec = mesh.into_model_spec(
            format!("cantilever_{nx}x{ny}"),
            PlaneAnalysisMode::PlaneStress,
            supports,
            vec![],
            tractions,
        );
        let rep = solve_plane_fea(&spec)?;
        all_eq = all_eq && rep.equilibrium.balanced;
        let tip = rep
            .nodes
            .iter()
            .find(|n| n.id == mid_right)
            .ok_or("missing tip node")?;
        tip_disps.push(tip.uy.abs());
    }

    let d0 = tip_disps[0];
    let d1 = tip_disps[1];
    let d2 = tip_disps[2];
    let rel_fine = (d2 - delta_timoshenko).abs() / delta_timoshenko;
    // CST elements converge monotonically upward toward exact continuum compliance from below
    let ok = all_eq && d0 < d1 && d1 < d2 && d2 <= delta_timoshenko * 1.02 && rel_fine < 0.12;

    Ok((
        ok,
        format!(
            "d=[{d0:.4}, {d1:.4}, {d2:.4}]mm vs Timoshenko={delta_timoshenko:.4}mm (err={:.2}%)",
            rel_fine * 100.0
        ),
    ))
}

/// 218: Full plate with central circular hole under uniaxial tension (K_t > 2.4 + Kirsch compressive pole)
pub fn eval_plane_fea_plate_with_hole_kt() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let w = 140.0;
    let h = 100.0;
    let r = 10.0;
    let t = 5.0;
    let e = 200_000.0;
    let nu = 0.30;
    let sigma0 = 100.0;

    let mesh = generate_plate_with_hole_mesh(w, h, r, 10, 8, t, e, nu, Some(400.0))?;
    let mid = mesh.left_edge.len() / 2;
    let supports: Vec<PlaneSupport> = mesh
        .left_edge
        .iter()
        .enumerate()
        .map(|(i, id)| {
            if i == mid {
                PlaneSupport::fixed(id)
            } else {
                PlaneSupport::roller_y(id)
            }
        })
        .collect();
    let tractions = PlaneMesh2D::edge_tractions_on(&mesh.right_edge, sigma0, 0.0, t);
    let spec = mesh.into_model_spec(
        "plate_with_hole",
        PlaneAnalysisMode::PlaneStress,
        supports,
        vec![],
        tractions,
    );
    let rep = solve_plane_fea(&spec)?;

    let kt_vm = rep.max_von_mises_stress / sigma0;
    let kt_s1 = rep.max_principal_s1 / sigma0;
    // Verify peak stress element sits near the hole crown (|x| < 1.8*r, |y| near r)
    let peak_el = rep
        .elements
        .iter()
        .find(|el| el.id == rep.max_element_id)
        .ok_or("missing peak element")?;
    let near_crown = peak_el.centroid.0.abs() < 1.8 * r && peak_el.centroid.1.abs() < 2.2 * r;
    // Verify compressive Kirsch pole (sigma_y < -0.3 * sigma0 near (x = +/- r, y = 0))
    let min_sy = rep
        .elements
        .iter()
        .map(|el| el.stress_y)
        .fold(f64::INFINITY, f64::min);

    let ok = rep.equilibrium.balanced
        && kt_vm > 2.4
        && kt_vm < 4.2
        && kt_s1 > 2.4
        && near_crown
        && min_sy < -0.35 * sigma0;

    Ok((
        ok,
        format!(
            "Kt_vm={kt_vm:.3} Kt_s1={kt_s1:.3} min_sy={min_sy:.1}MPa peak=({:.1},{:.1}) bw={}",
            peak_el.centroid.0, peak_el.centroid.1, rep.skyline_bandwidth
        ),
    ))
}

/// 219: Quarter-symmetry plate with circular hole converging toward Kirsch / Peterson analytical K_t
pub fn eval_plane_fea_quarter_hole_kirsch() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let hw = 80.0;
    let hh = 80.0;
    let r = 10.0;
    let t = 4.0;
    let e = 200_000.0;
    let nu = 0.30;
    let sigma0 = 100.0;

    let run = |nr: usize, ns: usize| -> Result<(f64, bool, f64), Box<dyn std::error::Error>> {
        let mesh = generate_quarter_plate_with_hole_mesh(hw, hh, r, nr, ns, t, e, nu, Some(400.0))?;
        let mut supports: Vec<PlaneSupport> =
            mesh.left_edge.iter().map(PlaneSupport::roller_y).collect();
        supports.extend(mesh.bottom_edge.iter().map(PlaneSupport::roller_x));
        let tractions = PlaneMesh2D::edge_tractions_on(&mesh.right_edge, sigma0, 0.0, t);
        let spec = mesh.into_model_spec(
            format!("qhole_{nr}x{ns}"),
            PlaneAnalysisMode::PlaneStress,
            supports,
            vec![],
            tractions,
        );
        let rep = solve_plane_fea(&spec)?;
        let clapeyron_err = (rep.total_strain_energy - rep.external_work).abs()
            / rep.total_strain_energy.max(1e-12);
        Ok((
            rep.max_principal_s1 / sigma0,
            rep.equilibrium.balanced,
            clapeyron_err,
        ))
    };

    let (kt_coarse, eq1, cl1) = run(6, 5)?;
    let (kt_fine, eq2, cl2) = run(12, 10)?;

    // Peterson/Howland finite-width gross K_t for d/H = 20/160 = 0.125 is ~3.05
    let ok = eq1
        && eq2
        && cl1 < 1e-10
        && cl2 < 1e-10
        && kt_fine > kt_coarse
        && kt_fine > 2.60
        && kt_fine < 3.45;

    Ok((
        ok,
        format!(
            "Kt_coarse={kt_coarse:.3} -> Kt_fine={kt_fine:.3} (Kirsch~3.05) clapeyron={cl2:.2e}"
        ),
    ))
}

/// 220: Double-edge semicircular notched plate stress concentration (K_t > 2.0 + sharper radius monotonicity)
pub fn eval_plane_fea_notched_plate_kt() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let w = 120.0;
    let h = 60.0;
    let depth = 12.0;
    let t = 5.0;
    let e = 200_000.0;
    let nu = 0.30;
    let sigma0 = 100.0;

    let run = |r_notch: f64| -> Result<(f64, bool), Box<dyn std::error::Error>> {
        let mesh = generate_notched_plate_mesh(w, h, depth, r_notch, 6, 12, t, e, nu, Some(450.0))?;
        let mid = mesh.left_edge.len() / 2;
        let supports: Vec<PlaneSupport> = mesh
            .left_edge
            .iter()
            .enumerate()
            .map(|(i, id)| {
                if i == mid {
                    PlaneSupport::fixed(id)
                } else {
                    PlaneSupport::roller_y(id)
                }
            })
            .collect();
        let tractions = PlaneMesh2D::edge_tractions_on(&mesh.right_edge, sigma0, 0.0, t);
        let spec = mesh.into_model_spec(
            format!("notched_r{r_notch}"),
            PlaneAnalysisMode::PlaneStress,
            supports,
            vec![],
            tractions,
        );
        let rep = solve_plane_fea(&spec)?;
        Ok((rep.max_von_mises_stress / sigma0, rep.equilibrium.balanced))
    };

    let (kt_blunt, eq1) = run(14.0)?;
    let (kt_sharp, eq2) = run(5.0)?;

    let ok = eq1 && eq2 && kt_blunt > 2.0 && kt_sharp > kt_blunt && kt_sharp > 2.5;
    Ok((
        ok,
        format!("Kt(r=14mm)={kt_blunt:.3} < Kt(r=5mm)={kt_sharp:.3}"),
    ))
}

/// 221: Biaxial tension + prescribed non-zero nodal displacement + Clapeyron strain-energy equality
pub fn eval_plane_fea_biaxial_prescribed_clapeyron(
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let w = 80.0;
    let h = 50.0;
    let t = 4.0;
    let e = 200_000.0;
    let nu = 0.30;
    let sx0 = 120.0;
    let sy0 = 60.0;

    // 1. Biaxial tension patch
    let mesh1 = generate_rect_plate_mesh(
        w,
        h,
        4,
        4,
        t,
        e,
        nu,
        Some(250.0),
        DiagonalPattern::Alternating,
    )?;
    let mut supports1: Vec<PlaneSupport> =
        mesh1.left_edge.iter().map(PlaneSupport::roller_y).collect();
    supports1.extend(mesh1.bottom_edge.iter().map(PlaneSupport::roller_x));
    let mut tr1 = PlaneMesh2D::edge_tractions_on(&mesh1.right_edge, sx0, 0.0, t);
    tr1.extend(PlaneMesh2D::edge_tractions_on(&mesh1.top_edge, 0.0, sy0, t));
    let spec1 = mesh1.into_model_spec(
        "biaxial",
        PlaneAnalysisMode::PlaneStress,
        supports1,
        vec![],
        tr1,
    );
    let rep1 = solve_plane_fea(&spec1)?;
    let el1 = rep1.elements.first().ok_or("no elem")?;
    let exp_ex = (sx0 - nu * sy0) / e;
    let exp_ey = (sy0 - nu * sx0) / e;
    let exp_vm = (sx0 * sx0 - sx0 * sy0 + sy0 * sy0).sqrt();

    // 2. Prescribed axial displacement delta = +0.20 mm on right edge (no external force)
    let delta = 0.20;
    let mesh2 = generate_rect_plate_mesh(
        w,
        h,
        4,
        3,
        t,
        e,
        nu,
        Some(600.0),
        DiagonalPattern::Alternating,
    )?;
    let mut supports2: Vec<PlaneSupport> = mesh2
        .left_edge
        .iter()
        .enumerate()
        .map(|(i, id)| {
            if i == 0 {
                PlaneSupport::fixed(id)
            } else {
                PlaneSupport::roller_y(id)
            }
        })
        .collect();
    for id in &mesh2.right_edge {
        supports2.push(PlaneSupport::prescribed(id, true, false, delta, 0.0));
    }
    let spec2 = mesh2.into_model_spec(
        "prescribed_disp",
        PlaneAnalysisMode::PlaneStress,
        supports2,
        vec![],
        vec![],
    );
    let rep2 = solve_plane_fea(&spec2)?;
    let exp_sx2 = e * delta / w;
    let exp_rx_right = exp_sx2 * h * t;
    let sum_rx_right: f64 = rep2
        .nodes
        .iter()
        .filter(|n| (n.position.0 - w).abs() < 1e-9)
        .map(|n| n.reaction_fx)
        .sum();
    let clapeyron_err =
        (rep2.total_strain_energy - rep2.external_work).abs() / rep2.total_strain_energy.max(1e-12);
    let exp_energy = 0.5 * exp_rx_right * delta;

    let ok = rep1.equilibrium.balanced
        && rep2.equilibrium.balanced
        && rel_close(el1.strain_x, exp_ex, 1e-11)
        && rel_close(el1.strain_y, exp_ey, 1e-11)
        && rel_close(el1.von_mises_stress, exp_vm, 1e-11)
        && rel_close(sum_rx_right, exp_rx_right, 1e-10)
        && rel_close(rep2.total_strain_energy, exp_energy, 1e-10)
        && clapeyron_err < 1e-11;

    Ok((
        ok,
        format!(
            "biax_vm={:.3}(exp={exp_vm:.3}) Rx={sum_rx_right:.1}N(exp={exp_rx_right:.1}) U={:.2} clap_err={clapeyron_err:.2e}",
            el1.von_mises_stress, rep2.total_strain_energy
        ),
    ))
}

/// 222: Color-mapped SVG von Mises stress contour plot export & byte-for-byte determinism
pub fn eval_plane_fea_svg_contour_export() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mesh =
        generate_plate_with_hole_mesh(120.0, 80.0, 12.0, 6, 6, 4.0, 200_000.0, 0.30, Some(350.0))?;
    let mid = mesh.left_edge.len() / 2;
    let supports: Vec<PlaneSupport> = mesh
        .left_edge
        .iter()
        .enumerate()
        .map(|(i, id)| {
            if i == mid {
                PlaneSupport::fixed(id)
            } else {
                PlaneSupport::roller_y(id)
            }
        })
        .collect();
    let tractions = PlaneMesh2D::edge_tractions_on(&mesh.right_edge, 80.0, 0.0, 4.0);
    let spec = mesh.into_model_spec(
        "svg_hole_plate",
        PlaneAnalysisMode::PlaneStress,
        supports,
        vec![],
        tractions,
    );
    let rep = solve_plane_fea(&spec)?;

    let opts = PlaneSvgOptions {
        title: "Plate with Hole — von Mises".into(),
        deformation_scale: 150.0,
        show_undeformed_wireframe: true,
        ..PlaneSvgOptions::default()
    };
    let svg1 = export_plane_fea_svg(&spec, &rep, &opts)?;
    let svg2 = export_plane_fea_svg(&spec, &rep, &opts)?;

    let tri_count = svg1.matches("class=\"cst-tri\"").count();
    let has_valid_tags = svg1.starts_with("<?xml")
        && svg1.contains("<svg ")
        && svg1.contains("id=\"contour-mesh\"")
        && svg1.contains("id=\"colorbar\"")
        && svg1.contains("id=\"undeformed-wireframe\"")
        && svg1.contains("id=\"boundary-conditions\"")
        && svg1.contains("url(#vm-grad)")
        && svg1.trim_end().ends_with("</svg>");
    // Check multiple thermal colors present (at least min blue & max red)
    let has_colormap_span = svg1.contains("#2b5c8f") && svg1.contains("#c91d24");

    let ok = svg1 == svg2 && has_valid_tags && tri_count == rep.element_count && has_colormap_span;
    Ok((
        ok,
        format!(
            "svg_bytes={} tris={tri_count}/{} deterministic={} colormap={has_colormap_span}",
            svg1.len(),
            rep.element_count,
            svg1 == svg2
        ),
    ))
}

/// 223: Custom unstructured multi-material L-bracket CST mesh with yield SF & nodal VM averaging
pub fn eval_plane_fea_custom_unstructured_yield(
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    // 6-node tapered bracket: 2 zones (Steel root E=210 GPa Sy=250, Aluminum tip E=70 GPa Sy=150)
    let spec = PlaneFeaModelSpec {
        name: "custom_bimaterial_bracket".into(),
        mode: PlaneAnalysisMode::PlaneStress,
        nodes: vec![
            PlaneFeaNode {
                id: "n0".into(),
                position: Vec2(0.0, 0.0),
            },
            PlaneFeaNode {
                id: "n1".into(),
                position: Vec2(0.0, 40.0),
            },
            PlaneFeaNode {
                id: "n2".into(),
                position: Vec2(40.0, 5.0),
            },
            PlaneFeaNode {
                id: "n3".into(),
                position: Vec2(40.0, 35.0),
            },
            PlaneFeaNode {
                id: "n4".into(),
                position: Vec2(80.0, 12.0),
            },
            PlaneFeaNode {
                id: "n5".into(),
                position: Vec2(80.0, 28.0),
            },
        ],
        elements: vec![
            PlaneCstElement {
                id: "s1".into(),
                nodes: ["n0".into(), "n2".into(), "n3".into()],
                thickness: 6.0,
                youngs_modulus: 210_000.0,
                poissons_ratio: 0.30,
                yield_strength: Some(250.0),
            },
            PlaneCstElement {
                id: "s2".into(),
                nodes: ["n0".into(), "n3".into(), "n1".into()],
                thickness: 6.0,
                youngs_modulus: 210_000.0,
                poissons_ratio: 0.30,
                yield_strength: Some(250.0),
            },
            PlaneCstElement {
                id: "a1".into(),
                nodes: ["n2".into(), "n4".into(), "n5".into()],
                thickness: 6.0,
                youngs_modulus: 70_000.0,
                poissons_ratio: 0.33,
                yield_strength: Some(150.0),
            },
            PlaneCstElement {
                id: "a2".into(),
                nodes: ["n2".into(), "n5".into(), "n3".into()],
                thickness: 6.0,
                youngs_modulus: 70_000.0,
                poissons_ratio: 0.33,
                yield_strength: Some(150.0),
            },
        ],
        supports: vec![PlaneSupport::fixed("n0"), PlaneSupport::fixed("n1")],
        nodal_loads: vec![
            PlaneNodalLoad {
                node_id: "n4".into(),
                fx: 1_500.0,
                fy: -800.0,
            },
            PlaneNodalLoad {
                node_id: "n5".into(),
                fx: 1_500.0,
                fy: -800.0,
            },
        ],
        edge_tractions: vec![],
    };
    let rep = solve_plane_fea(&spec)?;
    let min_sf = rep.min_safety_factor_yield.unwrap_or(0.0);
    let clapeyron_err =
        (rep.total_strain_energy - rep.external_work).abs() / rep.total_strain_energy.max(1e-12);
    let all_nodal_vm_pos = rep.nodes.iter().all(|n| n.nodal_von_mises > 0.0);

    let ok = rep.equilibrium.balanced
        && clapeyron_err < 1e-12
        && min_sf > 1.0
        && all_nodal_vm_pos
        && rel_close(rep.equilibrium.sum_reaction_fx, -3_000.0, 1e-11)
        && rel_close(rep.equilibrium.sum_reaction_fy, 1_600.0, 1e-11);

    Ok((
        ok,
        format!(
            "max_vm={:.2}MPa min_sf={min_sf:.2} Rx={:.1}N Ry={:.1}N clap={clapeyron_err:.2e}",
            rep.max_von_mises_stress,
            rep.equilibrium.sum_reaction_fx,
            rep.equilibrium.sum_reaction_fy
        ),
    ))
}

/// 224: Helical compression spring exact Wahl Kw, rate k, tau_max, solid heights across all 4 end styles
pub fn eval_spring_compression_wahl_rate_exact(
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let d: f64 = 3.0;
    let big_d: f64 = 24.0;
    let na: f64 = 8.0;
    let l0: f64 = 65.0;
    let f_max: f64 = 180.0;
    let mat = SpringMaterialSpec::from_preset(SpringMaterialPreset::MusicWireA228);

    let exp_c = 8.0;
    let exp_kw = (4.0 * exp_c - 1.0) / (4.0 * exp_c - 4.0) + 0.615 / exp_c;
    let exp_kb = (4.0 * exp_c + 2.0) / (4.0 * exp_c - 3.0);
    let exp_k = mat.shear_modulus_mpa * d.powi(4) / (8.0 * big_d.powi(3) * na);
    let exp_tau = exp_kw * 8.0 * f_max * big_d / (PI * d.powi(3));

    let expected_ends = [
        (CompressionEndStyle::Plain, na, d * (na + 1.0)),
        (CompressionEndStyle::PlainGround, na + 1.0, d * (na + 1.0)),
        (CompressionEndStyle::Squared, na + 2.0, d * (na + 3.0)),
        (CompressionEndStyle::SquaredGround, na + 2.0, d * (na + 2.0)),
    ];

    let mut all_ok = rel_close(spring_index(big_d, d)?, exp_c, 1e-14)
        && rel_close(wahl_factor(exp_c)?, exp_kw, 1e-14)
        && rel_close(bergstrasser_factor(exp_c)?, exp_kb, 1e-14)
        && rel_close(
            compression_spring_rate(mat.shear_modulus_mpa, d, big_d, na)?,
            exp_k,
            1e-14,
        );

    let mut surge_hz = 0.0;
    for &(style, exp_nt, exp_ls) in &expected_ends {
        let res = design_compression_spring(&CompressionSpringSpec {
            name: format!("comp_{style:?}"),
            wire_diameter_mm: d,
            mean_diameter_mm: big_d,
            active_coils: na,
            free_length_mm: l0,
            end_style: style,
            end_condition: SpringEndCondition::FixedFixed,
            material: mat.clone(),
            min_load_n: 40.0,
            max_load_n: f_max,
            left_handed: false,
            segments_per_turn: 24,
            wire_segments: 12,
            build_3d_mesh: false,
        })?;
        let r = &res.report;
        surge_hz = r.fundamental_surge_freq_hz;
        all_ok = all_ok
            && rel_close(r.spring_index_c, exp_c, 1e-12)
            && rel_close(r.wahl_factor_kw, exp_kw, 1e-12)
            && rel_close(r.spring_rate_n_per_mm, exp_k, 1e-12)
            && rel_close(r.tau_max_mpa, exp_tau, 1e-12)
            && rel_close(r.total_coils, exp_nt, 1e-12)
            && rel_close(r.solid_height_mm, exp_ls, 1e-12)
            && rel_close(r.max_deflection_mm, f_max / exp_k, 1e-12)
            && r.fundamental_surge_freq_hz > 100.0
            && r.design_safe;
    }

    Ok((
        all_ok,
        format!(
            "C={exp_c:.1} Kw={exp_kw:.5} k={exp_k:.4}N/mm tau={exp_tau:.2}MPa f_surge={surge_hz:.1}Hz (4/4 end styles exact)"
        ),
    ))
}

/// 225: Compression spring buckling slenderness check L_0 / D across all 4 end-fixity conditions
pub fn eval_spring_buckling_slenderness() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mat = SpringMaterialSpec::from_preset(SpringMaterialPreset::MusicWireA228);
    let make =
        |l0: f64,
         cond: SpringEndCondition|
         -> Result<freecad_rs_core::CompressionSpringReport, Box<dyn std::error::Error>> {
            Ok(design_compression_spring(&CompressionSpringSpec {
                name: "buck".into(),
                wire_diameter_mm: 2.0,
                mean_diameter_mm: 16.0,
                active_coils: 8.0,
                free_length_mm: l0,
                end_style: CompressionEndStyle::SquaredGround,
                end_condition: cond,
                material: mat.clone(),
                min_load_n: 0.0,
                max_load_n: 30.0,
                left_handed: false,
                segments_per_turn: 24,
                wire_segments: 12,
                build_3d_mesh: false,
            })?
            .report)
        };

    // L0 / D = 67.2 / 16 = 4.2 -> safe for FixedFixed (~5.26), unsafe for FixedHinged (~3.72), HingedHinged (~2.63), FixedFree (~1.31)
    let r_ff = make(67.2, SpringEndCondition::FixedFixed)?;
    let r_fh = make(67.2, SpringEndCondition::FixedHinged)?;
    let r_hh = make(67.2, SpringEndCondition::HingedHinged)?;
    let r_fr = make(67.2, SpringEndCondition::FixedFree)?;

    // Exact transition across FixedFixed boundary (~5.26 * 16 = 84.16 mm)
    let r_just_safe = make(83.0, SpringEndCondition::FixedFixed)?;
    let r_just_unsafe = make(86.0, SpringEndCondition::FixedFixed)?;

    let ok = r_ff.buckling_safe
        && !r_fh.buckling_safe
        && !r_hh.buckling_safe
        && !r_fr.buckling_safe
        && r_just_safe.buckling_safe
        && !r_just_unsafe.buckling_safe
        && rel_close(
            r_ff.critical_slenderness_ratio,
            2.0 * r_hh.critical_slenderness_ratio,
            1e-12,
        )
        && rel_close(
            r_hh.critical_slenderness_ratio,
            2.0 * r_fr.critical_slenderness_ratio,
            1e-12,
        );

    Ok((
        ok,
        format!(
            "crit_L0/D: FF={:.2} FH={:.2} HH={:.2} FFree={:.2} (boundary 83mm=safe, 86mm=unsafe)",
            r_ff.critical_slenderness_ratio,
            r_fh.critical_slenderness_ratio,
            r_hh.critical_slenderness_ratio,
            r_fr.critical_slenderness_ratio
        ),
    ))
}

/// 226: Compression spring Modified Goodman fatigue safety factor across materials & cyclic amplitudes
pub fn eval_spring_fatigue_goodman() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let run = |preset: SpringMaterialPreset,
               f_min: f64,
               f_max: f64|
     -> Result<freecad_rs_core::CompressionSpringReport, Box<dyn std::error::Error>> {
        Ok(design_compression_spring(&CompressionSpringSpec {
            name: "fatigue".into(),
            wire_diameter_mm: 3.0,
            mean_diameter_mm: 24.0,
            active_coils: 7.0,
            free_length_mm: 60.0,
            end_style: CompressionEndStyle::SquaredGround,
            end_condition: SpringEndCondition::FixedFixed,
            material: SpringMaterialSpec::from_preset(preset),
            min_load_n: f_min,
            max_load_n: f_max,
            left_handed: false,
            segments_per_turn: 24,
            wire_segments: 12,
            build_3d_mesh: false,
        })?
        .report)
    };

    let r_zero_to_max = run(SpringMaterialPreset::MusicWireA228, 0.0, 150.0)?;
    let r_preloaded = run(SpringMaterialPreset::MusicWireA228, 75.0, 150.0)?;
    let r_static = run(SpringMaterialPreset::MusicWireA228, 150.0, 150.0)?;
    let r_cv = run(SpringMaterialPreset::ChromeVanadiumA231, 0.0, 150.0)?;
    let r_ss = run(SpringMaterialPreset::Stainless302A313, 0.0, 150.0)?;

    let mat = SpringMaterialSpec::from_preset(SpringMaterialPreset::MusicWireA228);
    let exp_goodman_0 = 1.0
        / (r_zero_to_max.tau_alt_mpa / mat.shear_endurance_mpa
            + r_zero_to_max.tau_mean_mpa / mat.shear_ultimate_mpa);
    let g0 = r_zero_to_max.goodman_fatigue_safety_factor.unwrap_or(0.0);
    let g1 = r_preloaded.goodman_fatigue_safety_factor.unwrap_or(0.0);
    let g2 = r_static.goodman_fatigue_safety_factor.unwrap_or(0.0);
    let g_cv = r_cv.goodman_fatigue_safety_factor.unwrap_or(0.0);
    let g_ss = r_ss.goodman_fatigue_safety_factor.unwrap_or(0.0);

    // Higher mean preload (same F_max) reduces alternating amplitude -> strictly higher Goodman SF
    let ok = rel_close(g0, exp_goodman_0, 1e-12)
        && g0 < g1
        && g1 < g2
        && g_cv > g_ss
        && r_zero_to_max.design_safe;

    Ok((
        ok,
        format!("Goodman_SF: [0..150N]={g0:.3} < [75..150N]={g1:.3} < [150N static]={g2:.3} | CV={g_cv:.3} SS302={g_ss:.3}"),
    ))
}

/// 227: Watertight 3D swept helical compression spring (Euler=2, exact volume & bbox, STL + STEP AP242)
pub fn eval_spring_compression_3d_stl_step() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let d = 3.0;
    let big_d = 22.0;
    let l0 = 55.0;
    let res = design_compression_spring(&CompressionSpringSpec {
        name: "coil_3d_stl_step".into(),
        wire_diameter_mm: d,
        mean_diameter_mm: big_d,
        active_coils: 5.0,
        free_length_mm: l0,
        end_style: CompressionEndStyle::SquaredGround,
        end_condition: SpringEndCondition::FixedFixed,
        material: SpringMaterialSpec::from_preset(SpringMaterialPreset::MusicWireA228),
        min_load_n: 20.0,
        max_load_n: 120.0,
        left_handed: false,
        segments_per_turn: 24,
        wire_segments: 16,
        build_3d_mesh: true,
    })?;
    let mesh = res.mesh.as_ref().ok_or("missing 3D spring mesh")?;
    let m = analyze_mesh(mesh);

    // Binary STL round-trip
    let stl_bytes = write_stl_binary(mesh, "coil_3d")?;
    let from_stl = read_stl_auto(&stl_bytes)?;
    let m_stl = analyze_mesh(&from_stl);

    // STEP AP242 round-trip (coarser wire mesh so STEP test stays fast)
    let step_res = design_compression_spring(&CompressionSpringSpec {
        name: "coil_step".into(),
        wire_diameter_mm: d,
        mean_diameter_mm: big_d,
        active_coils: 3.0,
        free_length_mm: 36.0,
        end_style: CompressionEndStyle::Plain,
        end_condition: SpringEndCondition::FixedFixed,
        material: SpringMaterialSpec::default(),
        min_load_n: 0.0,
        max_load_n: 80.0,
        left_handed: false,
        segments_per_turn: 16,
        wire_segments: 10,
        build_3d_mesh: true,
    })?;
    let step_mesh = step_res.mesh.as_ref().ok_or("missing step spring mesh")?;
    let step_opts = StepExportOptions {
        schema: StepSchema::Ap242,
        product_name: "coil_step".into(),
        ..StepExportOptions::default()
    };
    let rt = verify_step_roundtrip(step_mesh, &step_opts, 1e-3)?;

    let vol_rel =
        (m.volume - res.report.analytical_volume_mm3).abs() / res.report.analytical_volume_mm3;
    let z_span = m.bbox_max[2] - m.bbox_min[2];
    let x_span = m.bbox_max[0] - m.bbox_min[0];

    let ok = m.watertight
        && m.euler_characteristic == 2
        && m_stl.watertight
        && m_stl.euler_characteristic == 2
        && rel_close(m_stl.volume, m.volume, 1e-4)
        && vol_rel < 0.035
        && (z_span - l0).abs() < 0.15
        && (x_span - (big_d + d)).abs() < 0.15
        && rt.conserved
        && rt.valid;

    Ok((
        ok,
        format!(
            "tris={} wt={} euler={} vol={:.1}mm3(err={:.2}%) Z={z_span:.2}/{l0:.1} STEP_ok={}",
            m.triangle_count,
            m.watertight,
            m.euler_characteristic,
            m.volume,
            vol_rel * 100.0,
            rt.conserved
        ),
    ))
}

/// 228: Helical torsion spring exact K_i, N_e, angular rate k_theta, bending stress & wind-up shrinkage
pub fn eval_spring_torsion_exact() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let d = 2.5;
    let big_d = 20.0;
    let nb = 5.0;
    let l1 = 25.0;
    let l2 = 25.0;
    let m_min = 200.0;
    let m_max = 900.0;
    let mat = SpringMaterialSpec::from_preset(SpringMaterialPreset::MusicWireA228);

    let res = design_torsion_spring(&TorsionSpringSpec {
        name: "torsion_exact".into(),
        wire_diameter_mm: d,
        mean_diameter_mm: big_d,
        body_coils: nb,
        coil_pitch_mm: Some(2.7),
        leg1_length_mm: l1,
        leg2_length_mm: l2,
        material: mat.clone(),
        min_torque_n_mm: m_min,
        max_torque_n_mm: m_max,
        left_handed: false,
        segments_per_turn: 24,
        wire_segments: 12,
        build_3d_mesh: false,
    })?;
    let r = &res.report;

    let exp_c = 8.0;
    let exp_ki = (4.0 * exp_c * exp_c - exp_c - 1.0) / (4.0 * exp_c * (exp_c - 1.0));
    let exp_ne = nb + (l1 + l2) / (3.0 * PI * big_d);
    let exp_k_rad = mat.youngs_modulus_mpa * d.powi(4) / (64.0 * big_d * exp_ne);
    let exp_theta = m_max / exp_k_rad;
    let exp_sig = exp_ki * 32.0 * m_max / (PI * d.powi(3));
    let exp_wound_d = big_d * nb / (nb + exp_theta / (2.0 * PI));
    let sig_m = 0.5 * exp_ki * 32.0 * (m_max + m_min) / (PI * d.powi(3));
    let sig_a = 0.5 * exp_ki * 32.0 * (m_max - m_min) / (PI * d.powi(3));
    let exp_goodman = 1.0 / (sig_a / mat.bending_endurance_mpa + sig_m / mat.ultimate_tensile_mpa);

    let ok = rel_close(torsion_inner_factor(exp_c)?, exp_ki, 1e-14)
        && rel_close(r.inner_curvature_factor_ki, exp_ki, 1e-12)
        && rel_close(r.effective_coils_ne, exp_ne, 1e-12)
        && rel_close(r.angular_rate_n_mm_per_rad, exp_k_rad, 1e-12)
        && rel_close(r.deflection_rad, exp_theta, 1e-12)
        && rel_close(r.sigma_max_mpa, exp_sig, 1e-12)
        && rel_close(r.wound_mean_diameter_mm, exp_wound_d, 1e-12)
        && r.wound_mean_diameter_mm < big_d
        && rel_close(
            r.goodman_fatigue_safety_factor.unwrap_or(0.0),
            exp_goodman,
            1e-12,
        )
        && r.design_safe;

    Ok((
        ok,
        format!(
            "Ki={exp_ki:.5} Ne={exp_ne:.4} k={exp_k_rad:.2}Nmm/rad theta={:.2}deg sig={exp_sig:.1}MPa D'={exp_wound_d:.2}mm",
            r.deflection_deg
        ),
    ))
}

/// 229: Watertight 3D helical torsion spring with straight tangential legs + GLB round-trip
pub fn eval_spring_torsion_3d_legs_glb() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let d = 2.5;
    let big_d = 18.0;
    let res = design_torsion_spring(&TorsionSpringSpec {
        name: "torsion_3d_legs".into(),
        wire_diameter_mm: d,
        mean_diameter_mm: big_d,
        body_coils: 4.5,
        coil_pitch_mm: Some(2.8),
        leg1_length_mm: 22.0,
        leg2_length_mm: 22.0,
        material: SpringMaterialSpec::from_preset(SpringMaterialPreset::ChromeVanadiumA231),
        min_torque_n_mm: 100.0,
        max_torque_n_mm: 650.0,
        left_handed: false,
        segments_per_turn: 24,
        wire_segments: 14,
        build_3d_mesh: true,
    })?;
    let mesh = res.mesh.as_ref().ok_or("missing 3D torsion spring")?;
    let m = analyze_mesh(mesh);

    let glb = write_glb(mesh, "torsion_spring")?;
    let (from_glb, glb_rep) = read_glb(&glb)?;
    let m_glb = analyze_mesh(&from_glb);

    let vol_rel =
        (m.volume - res.report.analytical_volume_mm3).abs() / res.report.analytical_volume_mm3;
    // Straight tangential legs must extend strictly outside coil outer radius
    let max_extent = m.bbox_max[0]
        .abs()
        .max(m.bbox_min[0].abs())
        .max(m.bbox_max[1].abs())
        .max(m.bbox_min[1].abs());

    let ok = m.watertight
        && m.euler_characteristic == 2
        && vol_rel < 0.045
        && max_extent > 0.5 * (big_d + d) + 10.0
        && glb_rep.valid
        && m_glb.triangle_count == m.triangle_count
        && rel_close(m_glb.volume, m.volume, 1e-4);

    Ok((
        ok,
        format!(
            "tris={} wt={} euler={} vol={:.1}mm3(err={:.2}%) max_leg_xy={max_extent:.1}mm glb={}B",
            m.triangle_count,
            m.watertight,
            m.euler_characteristic,
            m.volume,
            vol_rel * 100.0,
            glb.len()
        ),
    ))
}

/// 230: Spring scaling laws (k ~ d^4, D^-3, Na^-1) and Wahl factor monotonicity over C in [4, 12]
pub fn eval_spring_scaling_laws() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let g = 79_300.0;
    let k_base = compression_spring_rate(g, 2.0, 20.0, 8.0)?;
    let k_2d = compression_spring_rate(g, 4.0, 20.0, 8.0)?;
    let k_2big_d = compression_spring_rate(g, 2.0, 40.0, 8.0)?;
    let k_2na = compression_spring_rate(g, 2.0, 20.0, 16.0)?;

    let mut prev_kw = f64::INFINITY;
    let mut kw_mono = true;
    for c_int in 4..=12 {
        let kw = wahl_factor(c_int as f64)?;
        if !(kw < prev_kw && kw > 1.0) {
            kw_mono = false;
        }
        prev_kw = kw;
    }

    let r_d4 = k_2d / k_base;
    let r_bigd3 = k_base / k_2big_d;
    let r_na = k_base / k_2na;
    let ok = rel_close(r_d4, 16.0, 1e-13)
        && rel_close(r_bigd3, 8.0, 1e-13)
        && rel_close(r_na, 2.0, 1e-13)
        && kw_mono;

    Ok((
        ok,
        format!(
            "ratios: (2d)^4={r_d4:.6} (2D)^3={r_bigd3:.6} (2Na)={r_na:.6} Kw_monotone={kw_mono}"
        ),
    ))
}

/// 231: Solid-bind clash detection and static shear yield failure detection
pub fn eval_spring_clash_and_yield_flags() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // 1. Excessive load exceeding solid force -> clashes_solid = true
    let clash_res = design_compression_spring(&CompressionSpringSpec {
        name: "clash_test".into(),
        wire_diameter_mm: 2.5,
        mean_diameter_mm: 20.0,
        active_coils: 8.0,
        free_length_mm: 40.0,
        end_style: CompressionEndStyle::SquaredGround,
        end_condition: SpringEndCondition::FixedFixed,
        material: SpringMaterialSpec::from_preset(SpringMaterialPreset::MusicWireA228),
        min_load_n: 0.0,
        max_load_n: 500.0,
        left_handed: false,
        segments_per_turn: 24,
        wire_segments: 12,
        build_3d_mesh: false,
    })?;

    // 2. High load on softer phosphor bronze wire -> yields before solid bind
    let yield_res = design_compression_spring(&CompressionSpringSpec {
        name: "yield_test".into(),
        wire_diameter_mm: 2.0,
        mean_diameter_mm: 20.0,
        active_coils: 6.0,
        free_length_mm: 75.0,
        end_style: CompressionEndStyle::Plain,
        end_condition: SpringEndCondition::FixedFixed,
        material: SpringMaterialSpec::from_preset(SpringMaterialPreset::PhosphorBronzeB159),
        min_load_n: 0.0,
        max_load_n: 65.0,
        left_handed: false,
        segments_per_turn: 24,
        wire_segments: 12,
        build_3d_mesh: false,
    })?;

    let ok = clash_res.report.clashes_solid
        && !clash_res.report.design_safe
        && !yield_res.report.clashes_solid
        && yield_res.report.static_yield_safety_factor.unwrap_or(9.0) < 1.0
        && !yield_res.report.design_safe;

    Ok((
        ok,
        format!(
            "clash_case(y={:.1}>ys={:.1}, clash={}) | yield_case(tau={:.1}>Ssy=315, sf={:.2})",
            clash_res.report.max_deflection_mm,
            clash_res.report.solid_deflection_mm,
            clash_res.report.clashes_solid,
            yield_res.report.tau_max_mpa,
            yield_res.report.static_yield_safety_factor.unwrap_or(0.0)
        ),
    ))
}

fn default_dn100_flange_spec(pressure_mpa: f64) -> BoltedFlangeSpec {
    BoltedFlangeSpec {
        name: "dn100_flange".into(),
        bore_diameter_mm: 100.0,
        outer_diameter_mm: 220.0,
        flange_thickness_mm: 22.0,
        hub_outer_diameter_mm: 0.0,
        hub_height_mm: 0.0,
        bolt_circle_diameter_mm: Some(180.0),
        bolt_count: 8,
        bolt_size: "M16".into(),
        bolt_hole_clearance_mm: Some(2.0),
        bolt_proof_strength_mpa: 600.0,
        bolt_yield_strength_mpa: 640.0,
        preload_ratio: 0.70,
        explicit_bolt_preload_n: None,
        bolt_youngs_modulus_mpa: 207_000.0,
        flange_youngs_modulus_mpa: 207_000.0,
        flange_yield_strength_mpa: 250.0,
        friction_coefficient: 0.15,
        nut_torque_factor: 0.20,
        gasket: GasketSpec {
            inner_diameter_mm: 108.0,
            outer_diameter_mm: 152.0,
            thickness_mm: 3.0,
            youngs_modulus_mpa: 1_500.0,
            min_seating_pressure_mpa: 20.0,
            max_crush_pressure_mpa: 160.0,
            gasket_factor_m: 2.5,
        },
        internal_pressure_mpa: pressure_mpa,
        external_axial_tension_n: 0.0,
        external_shear_force_n: 0.0,
        external_torque_nm: 0.0,
        external_bending_moment_nm: 0.0,
        include_washers: true,
        sector_subdivisions: 6,
        build_3d_assembly: false,
    }
}

/// 232: ASME / VDI 2230 DN100 bolted pipe flange exact analytical verification
pub fn eval_flange_asme_preload_separation_exact(
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    let spec = default_dn100_flange_spec(2.5);
    let res = design_bolted_flange(&spec)?;
    let r = &res.report;

    // Independent analytical verification
    let exp_at = iso_bolt_tensile_stress_area(16.0, 2.0)?;
    let exp_fi = 0.70 * 600.0 * exp_at;
    let exp_t = 0.20 * exp_fi * 16.0 * 1e-3;
    let exp_g_eff = 0.5 * (108.0 + 152.0);
    let exp_fh = 2.5 * 0.25 * PI * exp_g_eff * exp_g_eff;
    let exp_g_area = 0.25 * PI * (152.0_f64.powi(2) - 108.0_f64.powi(2));
    let exp_p_seat = 8.0 * exp_fi / exp_g_area;
    let p_bolt = exp_fh / 8.0;
    let exp_fb = exp_fi + r.joint_stiffness_factor_c * p_bolt;
    let exp_sep_sf = exp_fi / ((1.0 - r.joint_stiffness_factor_c) * p_bolt);

    let ok = rel_close(r.bolt_tensile_area_mm2, exp_at, 1e-12)
        && rel_close(r.bolt_preload_n, exp_fi, 1e-12)
        && rel_close(r.tightening_torque_nm, exp_t, 1e-12)
        && rel_close(r.hydrostatic_end_force_n, exp_fh, 1e-12)
        && rel_close(r.gasket_seating_pressure_mpa, exp_p_seat, 1e-12)
        && rel_close(r.operating_bolt_tension_n, exp_fb, 1e-12)
        && rel_close(r.separation_safety_factor.unwrap_or(0.0), exp_sep_sf, 1e-12)
        && r.joint_stiffness_factor_c > 0.05
        && r.joint_stiffness_factor_c < 0.95
        && r.gasket_seated
        && r.gasket_not_crushed
        && r.gasket_operating_seal_ok
        && r.joint_safe;

    Ok((
        ok,
        format!(
            "8xM16 At={exp_at:.2}mm2 Fi={exp_fi:.0}N T={exp_t:.1}Nm Cj={:.3} seat={exp_p_seat:.1}MPa sep_sf={exp_sep_sf:.2}",
            r.joint_stiffness_factor_c
        ),
    ))
}

/// 233: Internal pressure sweep verifying monotonic gasket unloading & exact separation threshold (n_sep = 1)
pub fn eval_flange_pressure_sweep_separation() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    let r0 = design_bolted_flange(&default_dn100_flange_spec(0.0))?.report;
    let r2 = design_bolted_flange(&default_dn100_flange_spec(2.5))?.report;
    let r6 = design_bolted_flange(&default_dn100_flange_spec(6.0))?.report;
    let r20 = design_bolted_flange(&default_dn100_flange_spec(20.0))?.report;

    // Exact separation pressure where F_i == (1 - C_j) * F_H / N_b
    let area_eff = 0.25 * PI * r0.gasket_effective_diameter_mm.powi(2);
    let p_sep_exact = r0.total_preload_n / ((1.0 - r0.joint_stiffness_factor_c) * area_eff);
    let r_at_sep = design_bolted_flange(&default_dn100_flange_spec(p_sep_exact))?.report;
    let r_over_sep = design_bolted_flange(&default_dn100_flange_spec(1.2 * p_sep_exact))?.report;

    let mono_gasket = r0.gasket_operating_pressure_mpa > r2.gasket_operating_pressure_mpa
        && r2.gasket_operating_pressure_mpa > r6.gasket_operating_pressure_mpa
        && r6.gasket_operating_pressure_mpa > r20.gasket_operating_pressure_mpa;

    // At 20 MPa, ASME operating seal (p_oper >= m*P = 50 MPa) fails before physical separation;
    // at P_sep_exact, n_sep == 1.0 exactly; above P_sep_exact, n_sep < 1.0 and clamp < 0.
    let ok = mono_gasket
        && r2.joint_safe
        && !r20.gasket_operating_seal_ok
        && !r20.joint_safe
        && rel_close(r_at_sep.separation_safety_factor.unwrap_or(0.0), 1.0, 1e-11)
        && r_at_sep.residual_clamp_per_bolt_n.abs() < 1e-7
        && !r_at_sep.joint_safe
        && r_over_sep.separation_safety_factor.unwrap_or(9.0) < 1.0
        && r_over_sep.residual_clamp_per_bolt_n < 0.0
        && !r_over_sep.joint_safe;

    Ok((
        ok,
        format!(
            "p_oper=[{:.1},{:.1},{:.1},{:.1}]MPa(20MPa leaks) P_sep={p_sep_exact:.2}MPa(n_sep={:.6}) over_n_sep={:.3}",
            r0.gasket_operating_pressure_mpa,
            r2.gasket_operating_pressure_mpa,
            r6.gasket_operating_pressure_mpa,
            r20.gasket_operating_pressure_mpa,
            r_at_sep.separation_safety_factor.unwrap_or(0.0),
            r_over_sep.separation_safety_factor.unwrap_or(0.0)
        ),
    ))
}

/// 234: Bolted shaft coupling flange under combined tension, transverse shear, torque & bending moment
pub fn eval_flange_shear_torque_bending_vm() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mut spec = BoltedFlangeSpec {
        name: "shaft_coupling".into(),
        bore_diameter_mm: 50.0,
        outer_diameter_mm: 150.0,
        flange_thickness_mm: 18.0,
        hub_outer_diameter_mm: 0.0,
        hub_height_mm: 0.0,
        bolt_circle_diameter_mm: Some(120.0),
        bolt_count: 6,
        bolt_size: "M12".into(),
        bolt_hole_clearance_mm: Some(1.5),
        bolt_proof_strength_mpa: 830.0, // Class 10.9
        bolt_yield_strength_mpa: 940.0,
        preload_ratio: 0.70,
        explicit_bolt_preload_n: None,
        bolt_youngs_modulus_mpa: 207_000.0,
        flange_youngs_modulus_mpa: 207_000.0,
        flange_yield_strength_mpa: 350.0,
        friction_coefficient: 0.18,
        nut_torque_factor: 0.20,
        gasket: GasketSpec {
            inner_diameter_mm: 56.0,
            outer_diameter_mm: 96.0,
            thickness_mm: 2.0,
            youngs_modulus_mpa: 3_000.0,
            min_seating_pressure_mpa: 25.0,
            max_crush_pressure_mpa: 200.0,
            gasket_factor_m: 2.0,
        },
        internal_pressure_mpa: 0.0,
        external_axial_tension_n: 15_000.0,
        external_shear_force_n: 12_000.0,
        external_torque_nm: 900.0,
        external_bending_moment_nm: 600.0,
        include_washers: false,
        sector_subdivisions: 6,
        build_3d_assembly: false,
    };
    let r = design_bolted_flange(&spec)?.report;

    // Exact analytical cross-checks
    let exp_p_bolt = 15_000.0 / 6.0 + 4.0 * 600_000.0 / (6.0 * 120.0);
    let exp_v_bolt = 12_000.0 / 6.0 + 2.0 * 900_000.0 / (6.0 * 120.0);
    let exp_tau = exp_v_bolt / r.bolt_tensile_area_mm2;
    let exp_vm = (r.bolt_tensile_stress_mpa.powi(2) + 3.0 * exp_tau.powi(2)).sqrt();
    let exp_shear_sf = (940.0 / 3.0_f64.sqrt()) / exp_tau;

    // Verify zero-shear baseline has strictly lower von Mises stress
    spec.external_shear_force_n = 0.0;
    spec.external_torque_nm = 0.0;
    let r_no_shear = design_bolted_flange(&spec)?.report;

    let ok = rel_close(r.peak_axial_load_per_bolt_n, exp_p_bolt, 1e-12)
        && rel_close(r.bolt_shear_force_n, exp_v_bolt, 1e-12)
        && rel_close(r.bolt_shear_stress_mpa, exp_tau, 1e-12)
        && rel_close(r.bolt_von_mises_stress_mpa, exp_vm, 1e-12)
        && rel_close(
            r.bolt_shear_safety_factor.unwrap_or(0.0),
            exp_shear_sf,
            1e-12,
        )
        && r.bolt_von_mises_stress_mpa > r_no_shear.bolt_von_mises_stress_mpa
        && r.slip_safety_factor.unwrap_or(0.0) > 1.0
        && r.joint_safe;

    Ok((
        ok,
        format!(
            "Vb={exp_v_bolt:.0}N tau={exp_tau:.1}MPa vm={exp_vm:.1}MPa shear_sf={exp_shear_sf:.2} slip_sf={:.2}",
            r.slip_safety_factor.unwrap_or(0.0)
        ),
    ))
}

/// 235: Gasket seating lower-bound and crush upper-bound window enforcement
pub fn eval_flange_gasket_seating_and_crush() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    let mut s_low = default_dn100_flange_spec(1.0);
    s_low.preload_ratio = 0.05; // way too loose -> below y_seat = 20 MPa
    let r_low = design_bolted_flange(&s_low)?.report;

    let s_ok = default_dn100_flange_spec(1.0);
    let r_ok = design_bolted_flange(&s_ok)?.report;

    let mut s_crush = default_dn100_flange_spec(1.0);
    s_crush.gasket.inner_diameter_mm = 120.0;
    s_crush.gasket.outer_diameter_mm = 132.0; // narrow ring -> high seating pressure > 160 MPa
    s_crush.preload_ratio = 0.90;
    let r_crush = design_bolted_flange(&s_crush)?.report;

    let ok = !r_low.gasket_seated
        && !r_low.joint_safe
        && r_ok.gasket_seated
        && r_ok.gasket_not_crushed
        && r_ok.joint_safe
        && r_crush.gasket_seated
        && !r_crush.gasket_not_crushed
        && !r_crush.joint_safe;

    Ok((
        ok,
        format!(
            "p_seat: low={:.1}MPa(seated={}) ok={:.1}MPa(safe={}) crush={:.1}MPa(not_crushed={})",
            r_low.gasket_seating_pressure_mpa,
            r_low.gasket_seated,
            r_ok.gasket_seating_pressure_mpa,
            r_ok.joint_safe,
            r_crush.gasket_seating_pressure_mpa,
            r_crush.gasket_not_crushed
        ),
    ))
}

/// 236: Watertight 3D flat-plate bolted flange assembly (Euler = -2*N_b, exact analytical volume)
pub fn eval_flange_3d_watertight_euler_volume() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    let spec = BoltedFlangeSpec {
        name: "flange_6xM12_3d".into(),
        bore_diameter_mm: 60.0,
        outer_diameter_mm: 160.0,
        flange_thickness_mm: 16.0,
        hub_outer_diameter_mm: 0.0,
        hub_height_mm: 0.0,
        bolt_circle_diameter_mm: Some(128.0),
        bolt_count: 6,
        bolt_size: "M12".into(),
        bolt_hole_clearance_mm: Some(1.5),
        bolt_proof_strength_mpa: 600.0,
        bolt_yield_strength_mpa: 640.0,
        preload_ratio: 0.70,
        explicit_bolt_preload_n: None,
        bolt_youngs_modulus_mpa: 207_000.0,
        flange_youngs_modulus_mpa: 207_000.0,
        flange_yield_strength_mpa: 250.0,
        friction_coefficient: 0.15,
        nut_torque_factor: 0.20,
        gasket: GasketSpec {
            inner_diameter_mm: 66.0,
            outer_diameter_mm: 106.0,
            thickness_mm: 3.0,
            youngs_modulus_mpa: 1_200.0,
            min_seating_pressure_mpa: 20.0,
            max_crush_pressure_mpa: 160.0,
            gasket_factor_m: 2.5,
        },
        internal_pressure_mpa: 2.0,
        external_axial_tension_n: 0.0,
        external_shear_force_n: 0.0,
        external_torque_nm: 0.0,
        external_bending_moment_nm: 0.0,
        include_washers: true,
        sector_subdivisions: 6,
        build_3d_assembly: true,
    };
    let res = design_bolted_flange(&spec)?;
    let r = &res.report;
    let low_vol = r.lower_flange_volume_mm3.unwrap_or(0.0);
    let vol_rel = (low_vol - r.analytical_single_flange_volume_mm3).abs()
        / r.analytical_single_flange_volume_mm3;

    let ok = r.all_components_watertight
        && r.lower_flange_euler == Some(-12)
        && r.upper_flange_euler == Some(-12)
        && r.gasket_euler == Some(0)
        && vol_rel < 0.015
        && r.joint_safe
        && res.assembly.is_some();

    Ok((
        ok,
        format!(
            "6xM12 wt={} euler=({:?},{:?},g={:?}) vol={low_vol:.1}mm3(err={:.2}%) tris={}",
            r.all_components_watertight,
            r.lower_flange_euler,
            r.upper_flange_euler,
            r.gasket_euler,
            vol_rel * 100.0,
            r.total_triangle_count
        ),
    ))
}

/// 237: Watertight 3D raised-hub bolted flange assembly + STL, GLB, and STEP AP242 round-trip
pub fn eval_flange_3d_raised_hub_step_glb() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mut spec = default_dn100_flange_spec(2.5);
    spec.name = "raised_hub_8xM16".into();
    spec.hub_outer_diameter_mm = 130.0;
    spec.hub_height_mm = 24.0;
    spec.include_washers = false;
    spec.sector_subdivisions = 4; // compact STEP AP242 round-trip while still smooth & exact Euler
    spec.build_3d_assembly = true;

    let res = design_bolted_flange(&spec)?;
    let r = &res.report;
    let lower = res
        .lower_flange_mesh
        .as_ref()
        .ok_or("missing lower flange")?;
    let combined = res.combined_mesh.as_ref().ok_or("missing combined mesh")?;

    // Binary STL & GLB round-trips on complete assembly
    let stl = write_stl_binary(combined, "flange_asm")?;
    let from_stl = read_stl_auto(&stl)?;
    let m_stl = analyze_mesh(&from_stl);

    let glb = write_glb(combined, "flange_asm")?;
    let (from_glb, glb_rep) = read_glb(&glb)?;
    let m_glb = analyze_mesh(&from_glb);

    // STEP AP242 round-trip on the perforated raised-hub lower flange
    let step_opts = StepExportOptions {
        schema: StepSchema::Ap242,
        product_name: "raised_hub_flange".into(),
        ..StepExportOptions::default()
    };
    let rt = verify_step_roundtrip(lower, &step_opts, 1e-3)?;

    let low_vol = r.lower_flange_volume_mm3.unwrap_or(0.0);
    let vol_rel = (low_vol - r.analytical_single_flange_volume_mm3).abs()
        / r.analytical_single_flange_volume_mm3;

    let ok = r.all_components_watertight
        && r.lower_flange_euler == Some(-16)
        && r.upper_flange_euler == Some(-16)
        && r.gasket_euler == Some(0)
        && vol_rel < 0.025
        && m_stl.watertight
        && glb_rep.valid
        && m_glb.triangle_count == r.total_triangle_count
        && rt.conserved
        && rt.valid;

    Ok((
        ok,
        format!(
            "8xM16+hub euler={:?} vol_err={:.2}% stl_wt={} glb={}B STEP_ok={}",
            r.lower_flange_euler,
            vol_rel * 100.0,
            m_stl.watertight,
            glb.len(),
            rt.conserved
        ),
    ))
}

/// 238: Bolted flange scaling across 4xM10, 8xM12, 12xM16 verifying Euler = -2*N_b & clamp capacity
pub fn eval_flange_bolt_count_scaling() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let cases = [
        (4usize, "M10", 40.0, 120.0, 88.0, 46.0, 68.0, 14.0),
        (8usize, "M12", 70.0, 180.0, 142.0, 76.0, 118.0, 18.0),
        (12usize, "M16", 130.0, 270.0, 224.0, 140.0, 194.0, 24.0),
    ];

    let mut prev_preload = 0.0;
    let mut all_ok = true;
    let mut summary = Vec::new();
    for &(nb, sz, bore, od, bcd, gi, go, tf) in &cases {
        let res = design_bolted_flange(&BoltedFlangeSpec {
            name: format!("scale_{nb}x{sz}"),
            bore_diameter_mm: bore,
            outer_diameter_mm: od,
            flange_thickness_mm: tf,
            hub_outer_diameter_mm: 0.0,
            hub_height_mm: 0.0,
            bolt_circle_diameter_mm: Some(bcd),
            bolt_count: nb,
            bolt_size: sz.into(),
            bolt_hole_clearance_mm: None,
            bolt_proof_strength_mpa: 600.0,
            bolt_yield_strength_mpa: 640.0,
            preload_ratio: 0.70,
            explicit_bolt_preload_n: None,
            bolt_youngs_modulus_mpa: 207_000.0,
            flange_youngs_modulus_mpa: 207_000.0,
            flange_yield_strength_mpa: 250.0,
            friction_coefficient: 0.15,
            nut_torque_factor: 0.20,
            gasket: GasketSpec {
                inner_diameter_mm: gi,
                outer_diameter_mm: go,
                thickness_mm: 3.0,
                youngs_modulus_mpa: 1_500.0,
                min_seating_pressure_mpa: 15.0,
                max_crush_pressure_mpa: 180.0,
                gasket_factor_m: 2.5,
            },
            internal_pressure_mpa: 2.0,
            external_axial_tension_n: 0.0,
            external_shear_force_n: 0.0,
            external_torque_nm: 0.0,
            external_bending_moment_nm: 0.0,
            include_washers: false,
            sector_subdivisions: 4,
            build_3d_assembly: true,
        })?;
        let r = &res.report;
        let exp_euler = -2 * (nb as i64);
        all_ok = all_ok
            && r.all_components_watertight
            && r.lower_flange_euler == Some(exp_euler)
            && r.upper_flange_euler == Some(exp_euler)
            && r.wrench_clearance_ok
            && r.total_preload_n > prev_preload
            && r.joint_safe;
        prev_preload = r.total_preload_n;
        summary.push(format!("{nb}x{sz}:euler={exp_euler}"));
    }

    Ok((all_ok, summary.join(" | ")))
}

/// 239: Adversarial 2D CST continuum FEA security & robustness rejection
pub fn eval_plane_fea_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mut rejected = 0usize;
    let total = 10usize;

    // 1. Empty model
    if solve_plane_fea(&PlaneFeaModelSpec {
        name: "empty".into(),
        mode: PlaneAnalysisMode::PlaneStress,
        nodes: vec![],
        elements: vec![],
        supports: vec![],
        nodal_loads: vec![],
        edge_tractions: vec![],
    })
    .is_err()
    {
        rejected += 1;
    }

    // 2. Poisson's ratio >= 0.5 (incompressible singularity)
    if constitutive_matrix_2d(PlaneAnalysisMode::PlaneStrain, 200_000.0, 0.5).is_err() {
        rejected += 1;
    }

    // 3. Negative Poisson's ratio
    if constitutive_matrix_2d(PlaneAnalysisMode::PlaneStress, 200_000.0, -0.1).is_err() {
        rejected += 1;
    }

    // 4. Degenerate collinear zero-area CST triangle
    if cst_strain_displacement_matrix(Vec2(0.0, 0.0), Vec2(5.0, 5.0), Vec2(10.0, 10.0)).is_err() {
        rejected += 1;
    }

    // 5. Unconstrained rigid body (only 2 fixed DOFs)
    let m5 = generate_rect_plate_mesh(
        20.0,
        10.0,
        2,
        2,
        2.0,
        200_000.0,
        0.3,
        None,
        DiagonalPattern::Alternating,
    )?;
    if solve_plane_fea(&m5.into_model_spec(
        "unconstrained",
        PlaneAnalysisMode::PlaneStress,
        vec![PlaneSupport::fixed("n_0_0")],
        vec![PlaneNodalLoad {
            node_id: "n_2_2".into(),
            fx: 100.0,
            fy: 0.0,
        }],
        vec![],
    ))
    .is_err()
    {
        rejected += 1;
    }

    // 6. 3 parallel rollers (all fix_x only -> free rigid-body Y translation mechanism caught by Skyline Cholesky!)
    let m6 = generate_rect_plate_mesh(
        20.0,
        10.0,
        2,
        2,
        2.0,
        200_000.0,
        0.3,
        None,
        DiagonalPattern::Alternating,
    )?;
    let sups6: Vec<PlaneSupport> = m6.left_edge.iter().map(PlaneSupport::roller_y).collect();
    if solve_plane_fea(&m6.into_model_spec(
        "mechanism_y",
        PlaneAnalysisMode::PlaneStress,
        sups6,
        vec![PlaneNodalLoad {
            node_id: "n_2_2".into(),
            fx: 0.0,
            fy: 100.0,
        }],
        vec![],
    ))
    .is_err()
    {
        rejected += 1;
    }

    // 7. NaN nodal load
    let m7 = generate_rect_plate_mesh(
        20.0,
        10.0,
        2,
        2,
        2.0,
        200_000.0,
        0.3,
        None,
        DiagonalPattern::Alternating,
    )?;
    let sups7: Vec<PlaneSupport> = m7.left_edge.iter().map(PlaneSupport::fixed).collect();
    if solve_plane_fea(&m7.into_model_spec(
        "nan_load",
        PlaneAnalysisMode::PlaneStress,
        sups7,
        vec![PlaneNodalLoad {
            node_id: "n_2_2".into(),
            fx: f64::NAN,
            fy: 0.0,
        }],
        vec![],
    ))
    .is_err()
    {
        rejected += 1;
    }

    // 8. Non-positive Young's modulus
    if generate_rect_plate_mesh(
        20.0,
        10.0,
        2,
        2,
        2.0,
        0.0,
        0.3,
        None,
        DiagonalPattern::Alternating,
    )
    .is_err()
    {
        rejected += 1;
    }

    // 9. Oversized hole radius >= 0.48 * min(W, H)
    if generate_plate_with_hole_mesh(50.0, 40.0, 21.0, 4, 4, 2.0, 200_000.0, 0.3, None).is_err() {
        rejected += 1;
    }

    // 10. Excessive mesh size DoS guard (> MAX_PLANE_FEA_NODES)
    if generate_rect_plate_mesh(
        100.0,
        100.0,
        100,
        100,
        2.0,
        200_000.0,
        0.3,
        None,
        DiagonalPattern::Alternating,
    )
    .is_err()
    {
        rejected += 1;
    }

    Ok((rejected == total, format!("rejected={rejected}/{total}")))
}

/// 240: Adversarial helical compression & torsion spring security rejection
pub fn eval_spring_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mut rejected = 0usize;
    let total = 8usize;

    let base_comp = CompressionSpringSpec {
        name: "ok".into(),
        wire_diameter_mm: 3.0,
        mean_diameter_mm: 24.0,
        active_coils: 6.0,
        free_length_mm: 60.0,
        end_style: CompressionEndStyle::SquaredGround,
        end_condition: SpringEndCondition::FixedFixed,
        material: SpringMaterialSpec::default(),
        min_load_n: 0.0,
        max_load_n: 100.0,
        left_handed: false,
        segments_per_turn: 24,
        wire_segments: 12,
        build_3d_mesh: false,
    };

    // 1. Self-intersecting spring index C <= 1.5
    let mut s1 = base_comp.clone();
    s1.mean_diameter_mm = 4.2;
    if design_compression_spring(&s1).is_err() {
        rejected += 1;
    }

    // 2. Free length <= solid height
    let mut s2 = base_comp.clone();
    s2.free_length_mm = 20.0;
    if design_compression_spring(&s2).is_err() {
        rejected += 1;
    }

    // 3. NaN wire diameter
    let mut s3 = base_comp.clone();
    s3.wire_diameter_mm = f64::NAN;
    if design_compression_spring(&s3).is_err() {
        rejected += 1;
    }

    // 4. min_load > max_load
    let mut s4 = base_comp.clone();
    s4.min_load_n = 150.0;
    s4.max_load_n = 100.0;
    if design_compression_spring(&s4).is_err() {
        rejected += 1;
    }

    // 5. Negative load
    let mut s5 = base_comp.clone();
    s5.max_load_n = -10.0;
    if design_compression_spring(&s5).is_err() {
        rejected += 1;
    }

    // 6. Zero active coils
    let mut s6 = base_comp.clone();
    s6.active_coils = 0.0;
    if design_compression_spring(&s6).is_err() {
        rejected += 1;
    }

    // 7. Invalid isotropic material (E <= G)
    let mut s7 = base_comp;
    s7.material.youngs_modulus_mpa = 50_000.0;
    if design_compression_spring(&s7).is_err() {
        rejected += 1;
    }

    // 8. Torsion spring coil pitch < 1.02 * d (wire overlap)
    if design_torsion_spring(&TorsionSpringSpec {
        name: "bad_pitch".into(),
        wire_diameter_mm: 3.0,
        mean_diameter_mm: 24.0,
        body_coils: 5.0,
        coil_pitch_mm: Some(2.5),
        leg1_length_mm: 15.0,
        leg2_length_mm: 15.0,
        material: SpringMaterialSpec::default(),
        min_torque_n_mm: 0.0,
        max_torque_n_mm: 200.0,
        left_handed: false,
        segments_per_turn: 24,
        wire_segments: 12,
        build_3d_mesh: false,
    })
    .is_err()
    {
        rejected += 1;
    }

    Ok((rejected == total, format!("rejected={rejected}/{total}")))
}

/// 241: Adversarial bolted flange joint security & geometric constraint rejection
pub fn eval_flange_security_edges() -> Result<(bool, String), Box<dyn std::error::Error>> {
    let mut rejected = 0usize;
    let total = 8usize;
    let base = default_dn100_flange_spec(2.0);

    // 1. D_o <= D_i
    let mut f1 = base.clone();
    f1.outer_diameter_mm = 90.0;
    if design_bolted_flange(&f1).is_err() {
        rejected += 1;
    }

    // 2. bolt_count < 3
    let mut f2 = base.clone();
    f2.bolt_count = 2;
    if design_bolted_flange(&f2).is_err() {
        rejected += 1;
    }

    // 3. Unknown bolt size
    let mut f3 = base.clone();
    f3.bolt_size = "M99".into();
    if design_bolted_flange(&f3).is_err() {
        rejected += 1;
    }

    // 4. Gasket OD colliding with bolt holes
    let mut f4 = base.clone();
    f4.gasket.outer_diameter_mm = 172.0;
    if design_bolted_flange(&f4).is_err() {
        rejected += 1;
    }

    // 5. Gasket ID smaller than pipe bore
    let mut f5 = base.clone();
    f5.gasket.inner_diameter_mm = 90.0;
    if design_bolted_flange(&f5).is_err() {
        rejected += 1;
    }

    // 6. preload_ratio > 1.0
    let mut f6 = base.clone();
    f6.preload_ratio = 1.25;
    if design_bolted_flange(&f6).is_err() {
        rejected += 1;
    }

    // 7. Negative internal pressure
    let mut f7 = base.clone();
    f7.internal_pressure_mpa = -1.0;
    if design_bolted_flange(&f7).is_err() {
        rejected += 1;
    }

    // 8. NaN flange thickness
    let mut f8 = base;
    f8.flange_thickness_mm = f64::NAN;
    if design_bolted_flange(&f8).is_err() {
        rejected += 1;
    }

    Ok((rejected == total, format!("rejected={rejected}/{total}")))
}

/// 242: E2E Pressure-Relief Valve Assembly: Bolted Flange -> Relief Spring -> Perforated Mounting Plate FEA + SVG + STEP
pub fn eval_e2e_valve_flange_spring_plate_fea() -> Result<(bool, String), Box<dyn std::error::Error>>
{
    let p_sys = 3.0; // MPa system pressure

    // 1. Bolted pipe flange (8x M12 Class 10.9) sealing the 3.0 MPa relief manifold
    let flange_res = design_bolted_flange(&BoltedFlangeSpec {
        name: "relief_valve_flange".into(),
        bore_diameter_mm: 60.0,
        outer_diameter_mm: 165.0,
        flange_thickness_mm: 18.0,
        hub_outer_diameter_mm: 82.0,
        hub_height_mm: 16.0,
        bolt_circle_diameter_mm: Some(132.0),
        bolt_count: 8,
        bolt_size: "M12".into(),
        bolt_hole_clearance_mm: Some(1.5),
        bolt_proof_strength_mpa: 830.0,
        bolt_yield_strength_mpa: 940.0,
        preload_ratio: 0.70,
        explicit_bolt_preload_n: None,
        bolt_youngs_modulus_mpa: 207_000.0,
        flange_youngs_modulus_mpa: 207_000.0,
        flange_yield_strength_mpa: 250.0,
        friction_coefficient: 0.15,
        nut_torque_factor: 0.20,
        gasket: GasketSpec {
            inner_diameter_mm: 68.0,
            outer_diameter_mm: 108.0,
            thickness_mm: 3.0,
            youngs_modulus_mpa: 2_000.0,
            min_seating_pressure_mpa: 25.0,
            max_crush_pressure_mpa: 180.0,
            gasket_factor_m: 2.5,
        },
        internal_pressure_mpa: p_sys,
        external_axial_tension_n: 0.0,
        external_shear_force_n: 0.0,
        external_torque_nm: 0.0,
        external_bending_moment_nm: 0.0,
        include_washers: false,
        sector_subdivisions: 4,
        build_3d_assembly: true,
    })?;

    // 2. Relief valve helical compression spring holding 16 mm valve seat against 3.0 MPa
    let seat_force = p_sys * 0.25 * PI * 16.0_f64.powi(2); // ~603.2 N
    let spring_res = design_compression_spring(&CompressionSpringSpec {
        name: "relief_valve_spring".into(),
        wire_diameter_mm: 5.0,
        mean_diameter_mm: 32.0,
        active_coils: 7.0,
        free_length_mm: 88.0,
        end_style: CompressionEndStyle::SquaredGround,
        end_condition: SpringEndCondition::FixedFixed,
        material: SpringMaterialSpec::from_preset(SpringMaterialPreset::ChromeVanadiumA231),
        min_load_n: 0.65 * seat_force,
        max_load_n: 1.15 * seat_force,
        left_handed: false,
        segments_per_turn: 20,
        wire_segments: 12,
        build_3d_mesh: true,
    })?;
    let spring_mesh = spring_res.mesh.as_ref().ok_or("missing spring mesh")?;
    let spring_step_opts = StepExportOptions {
        schema: StepSchema::Ap242,
        product_name: "relief_spring".into(),
        ..StepExportOptions::default()
    };
    let spring_rt = verify_step_roundtrip(spring_mesh, &spring_step_opts, 1e-3)?;

    // 3. 2D CST continuum FEA of perforated steel valve mounting bracket under tensile reaction
    let plate_w = 120.0;
    let plate_h = 80.0;
    let plate_t = 6.0;
    let gross_traction = (flange_res.report.hydrostatic_end_force_n) / (plate_h * plate_t);
    let mesh = generate_plate_with_hole_mesh(
        plate_w,
        plate_h,
        10.0,
        8,
        6,
        plate_t,
        207_000.0,
        0.30,
        Some(250.0),
    )?;
    let mid = mesh.left_edge.len() / 2;
    let sups: Vec<PlaneSupport> = mesh
        .left_edge
        .iter()
        .enumerate()
        .map(|(i, id)| {
            if i == mid {
                PlaneSupport::fixed(id)
            } else {
                PlaneSupport::roller_y(id)
            }
        })
        .collect();
    let trs = PlaneMesh2D::edge_tractions_on(&mesh.right_edge, gross_traction, 0.0, plate_t);
    let fea_spec = mesh.into_model_spec(
        "valve_mounting_plate",
        PlaneAnalysisMode::PlaneStress,
        sups,
        vec![],
        trs,
    );
    let fea_rep = solve_plane_fea(&fea_spec)?;
    let svg = export_plane_fea_svg(&fea_spec, &fea_rep, &PlaneSvgOptions::default())?;
    let kt = fea_rep.max_von_mises_stress / gross_traction;

    let ok = flange_res.report.joint_safe
        && flange_res.report.all_components_watertight
        && flange_res.report.lower_flange_euler == Some(-16)
        && spring_res.report.design_safe
        && spring_res.report.mesh_watertight
        && spring_res.report.mesh_euler == Some(2)
        && spring_rt.conserved
        && fea_rep.equilibrium.balanced
        && kt > 2.3
        && fea_rep.min_safety_factor_yield.unwrap_or(0.0) > 1.5
        && svg.contains("id=\"contour-mesh\"");

    Ok((
        ok,
        format!(
            "flange(safe={},sep_sf={:.2}) spring(safe={},goodman={:.2},STEP={}) bracket(Kt={kt:.2},SF={:.2},svg={}B)",
            flange_res.report.joint_safe,
            flange_res.report.separation_safety_factor.unwrap_or(0.0),
            spring_res.report.design_safe,
            spring_res.report.goodman_fatigue_safety_factor.unwrap_or(0.0),
            spring_rt.conserved,
            fea_rep.min_safety_factor_yield.unwrap_or(0.0),
            svg.len()
        ),
    ))
}

/// 243: E2E Torsion Return Spring + Bolted Shaft Coupling Flange + 2D Notched Bracket FEA & GLB
pub fn eval_e2e_torsion_spring_flange_notched_fea(
) -> Result<(bool, String), Box<dyn std::error::Error>> {
    // 1. Bolted shaft flange coupling transmitting 250 N*m torque
    let flange_res = design_bolted_flange(&BoltedFlangeSpec {
        name: "actuator_coupling".into(),
        bore_diameter_mm: 35.0,
        outer_diameter_mm: 120.0,
        flange_thickness_mm: 14.0,
        hub_outer_diameter_mm: 0.0,
        hub_height_mm: 0.0,
        bolt_circle_diameter_mm: Some(92.0),
        bolt_count: 6,
        bolt_size: "M10".into(),
        bolt_hole_clearance_mm: Some(1.0),
        bolt_proof_strength_mpa: 600.0,
        bolt_yield_strength_mpa: 640.0,
        preload_ratio: 0.70,
        explicit_bolt_preload_n: None,
        bolt_youngs_modulus_mpa: 207_000.0,
        flange_youngs_modulus_mpa: 207_000.0,
        flange_yield_strength_mpa: 250.0,
        friction_coefficient: 0.18,
        nut_torque_factor: 0.20,
        gasket: GasketSpec {
            inner_diameter_mm: 40.0,
            outer_diameter_mm: 72.0,
            thickness_mm: 2.0,
            youngs_modulus_mpa: 2_500.0,
            min_seating_pressure_mpa: 15.0,
            max_crush_pressure_mpa: 180.0,
            gasket_factor_m: 2.0,
        },
        internal_pressure_mpa: 0.0,
        external_axial_tension_n: 2_000.0,
        external_shear_force_n: 1_500.0,
        external_torque_nm: 250.0,
        external_bending_moment_nm: 80.0,
        include_washers: false,
        sector_subdivisions: 4,
        build_3d_assembly: true,
    })?;

    // 2. Torsion return spring
    let tor_res = design_torsion_spring(&TorsionSpringSpec {
        name: "actuator_return_spring".into(),
        wire_diameter_mm: 3.2,
        mean_diameter_mm: 24.0,
        body_coils: 5.0,
        coil_pitch_mm: Some(3.5),
        leg1_length_mm: 24.0,
        leg2_length_mm: 24.0,
        material: SpringMaterialSpec::from_preset(SpringMaterialPreset::MusicWireA228),
        min_torque_n_mm: 250.0,
        max_torque_n_mm: 1_400.0,
        left_handed: false,
        segments_per_turn: 20,
        wire_segments: 12,
        build_3d_mesh: true,
    })?;
    let tor_mesh = tor_res.mesh.as_ref().ok_or("missing torsion mesh")?;
    let glb = write_glb(tor_mesh, "torsion_return")?;
    let (_, glb_rep) = read_glb(&glb)?;

    // 3. 2D notched tension link CST FEA + SVG contour
    let mesh = generate_notched_plate_mesh(
        100.0,
        50.0,
        10.0,
        6.0,
        5,
        10,
        5.0,
        207_000.0,
        0.30,
        Some(300.0),
    )?;
    let mid = mesh.left_edge.len() / 2;
    let sups: Vec<PlaneSupport> = mesh
        .left_edge
        .iter()
        .enumerate()
        .map(|(i, id)| {
            if i == mid {
                PlaneSupport::fixed(id)
            } else {
                PlaneSupport::roller_y(id)
            }
        })
        .collect();
    let trs = PlaneMesh2D::edge_tractions_on(&mesh.right_edge, 60.0, 0.0, 5.0);
    let fea_spec = mesh.into_model_spec(
        "notched_link",
        PlaneAnalysisMode::PlaneStress,
        sups,
        vec![],
        trs,
    );
    let fea_rep = solve_plane_fea(&fea_spec)?;
    let svg = export_plane_fea_svg(&fea_spec, &fea_rep, &PlaneSvgOptions::default())?;
    let kt = fea_rep.max_von_mises_stress / 60.0;

    let ok = flange_res.report.joint_safe
        && flange_res.report.all_components_watertight
        && flange_res.report.lower_flange_euler == Some(-12)
        && flange_res.report.slip_safety_factor.unwrap_or(0.0) > 1.5
        && tor_res.report.design_safe
        && tor_res.report.mesh_watertight
        && tor_res.report.mesh_euler == Some(2)
        && glb_rep.valid
        && fea_rep.equilibrium.balanced
        && kt > 2.2
        && svg.contains("id=\"colorbar\"");

    Ok((
        ok,
        format!(
            "coupling(slip_sf={:.2},euler={:?}) torsion(goodman={:.2},glb={}B) notched_link(Kt={kt:.2})",
            flange_res.report.slip_safety_factor.unwrap_or(0.0),
            flange_res.report.lower_flange_euler,
            tor_res.report.goodman_fatigue_safety_factor.unwrap_or(0.0),
            glb.len()
        ),
    ))
}

/// 244: Full Pass-11 Multi-Discipline Benchmark (2D CST Hole FEA + SVG + 3D Springs + 8-Bolt Hubbed Flange)
pub fn eval_bench_pass11_pipeline() -> Result<(bool, String), Box<dyn std::error::Error>> {
    // 1. 2D CST plate-with-hole FEA + SVG contour
    let mesh =
        generate_plate_with_hole_mesh(120.0, 80.0, 10.0, 8, 6, 4.0, 200_000.0, 0.30, Some(350.0))?;
    let mid = mesh.left_edge.len() / 2;
    let sups: Vec<PlaneSupport> = mesh
        .left_edge
        .iter()
        .enumerate()
        .map(|(i, id)| {
            if i == mid {
                PlaneSupport::fixed(id)
            } else {
                PlaneSupport::roller_y(id)
            }
        })
        .collect();
    let trs = PlaneMesh2D::edge_tractions_on(&mesh.right_edge, 100.0, 0.0, 4.0);
    let fea_spec = mesh.into_model_spec(
        "bench11_hole_fea",
        PlaneAnalysisMode::PlaneStress,
        sups,
        vec![],
        trs,
    );
    let fea_rep = solve_plane_fea(&fea_spec)?;
    let svg = export_plane_fea_svg(&fea_spec, &fea_rep, &PlaneSvgOptions::default())?;

    // 2. Watertight 3D compression + torsion springs
    let comp = design_compression_spring(&CompressionSpringSpec {
        name: "bench11_comp".into(),
        wire_diameter_mm: 3.0,
        mean_diameter_mm: 24.0,
        active_coils: 6.0,
        free_length_mm: 56.0,
        end_style: CompressionEndStyle::SquaredGround,
        end_condition: SpringEndCondition::FixedFixed,
        material: SpringMaterialSpec::default(),
        min_load_n: 30.0,
        max_load_n: 140.0,
        left_handed: false,
        segments_per_turn: 20,
        wire_segments: 12,
        build_3d_mesh: true,
    })?;
    let tors = design_torsion_spring(&TorsionSpringSpec {
        name: "bench11_tors".into(),
        wire_diameter_mm: 2.5,
        mean_diameter_mm: 20.0,
        body_coils: 4.5,
        coil_pitch_mm: Some(2.8),
        leg1_length_mm: 20.0,
        leg2_length_mm: 20.0,
        material: SpringMaterialSpec::default(),
        min_torque_n_mm: 100.0,
        max_torque_n_mm: 700.0,
        left_handed: false,
        segments_per_turn: 20,
        wire_segments: 12,
        build_3d_mesh: true,
    })?;

    // 3. Watertight 8-bolt raised-hub flange assembly + STL verification
    let mut fspec = default_dn100_flange_spec(2.5);
    fspec.name = "bench11_flange".into();
    fspec.hub_outer_diameter_mm = 128.0;
    fspec.hub_height_mm = 20.0;
    fspec.include_washers = true;
    fspec.sector_subdivisions = 4;
    fspec.build_3d_assembly = true;
    let flg = design_bolted_flange(&fspec)?;
    let comb = flg.combined_mesh.as_ref().ok_or("missing flange mesh")?;
    let stl = write_stl_binary(comb, "bench11_flange")?;

    let ok = fea_rep.equilibrium.balanced
        && fea_rep.max_von_mises_stress / 100.0 > 2.3
        && svg.len() > 2_000
        && comp.report.mesh_watertight
        && comp.report.mesh_euler == Some(2)
        && tors.report.mesh_watertight
        && tors.report.mesh_euler == Some(2)
        && flg.report.all_components_watertight
        && flg.report.lower_flange_euler == Some(-16)
        && stl.len() > 10_000;

    Ok((
        ok,
        format!(
            "fea(dofs={},Kt={:.2}) springs(comp={}t,tors={}t) flange(tris={},stl={}KB)",
            fea_rep.total_dofs,
            fea_rep.max_von_mises_stress / 100.0,
            comp.report.triangle_count,
            tors.report.triangle_count,
            flg.report.total_triangle_count,
            stl.len() / 1024
        ),
    ))
}

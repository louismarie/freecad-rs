use freecad_rs_core::*;
use proptest::prelude::*;
use std::collections::BTreeMap;
use std::f64::consts::PI;

// =============================================================================
// 1. 2D Parametric Sketch & Constraint Solver Tests
// =============================================================================

#[test]
fn sketch_right_triangle_3_4_5() {
    let mut sk = Sketch2D::new();
    sk.add_point("p0", 0.2, -0.3)
        .add_point("p1", 2.5, 0.4)
        .add_point("p2", 0.5, 3.2)
        .add_line("base", "p0", "p1")
        .add_line("height", "p0", "p2")
        .add_line("hyp", "p1", "p2")
        .add_constraint(Constraint2D::Fixed {
            point: "p0".into(),
            x: 0.0,
            y: 0.0,
        })
        .add_constraint(Constraint2D::Horizontal {
            p1: "p0".into(),
            p2: "p1".into(),
        })
        .add_constraint(Constraint2D::Distance {
            p1: "p0".into(),
            p2: "p1".into(),
            value: 3.0,
        })
        .add_constraint(Constraint2D::Perpendicular {
            line1: "base".into(),
            line2: "height".into(),
        })
        .add_constraint(Constraint2D::Distance {
            p1: "p1".into(),
            p2: "p2".into(),
            value: 5.0,
        });

    let solved = sk.solve().expect("right triangle should converge");
    assert!(solved.converged);
    assert!(solved.residual < 1e-9, "residual={}", solved.residual);
    assert_eq!(solved.dof, 0);
    assert_eq!(solved.status, DofStatus::FullyConstrained);

    let p0 = solved.point("p0").unwrap();
    let p1 = solved.point("p1").unwrap();
    let p2 = solved.point("p2").unwrap();
    assert!((p0.0).abs() < 1e-9 && (p0.1).abs() < 1e-9);
    assert!((p1.0 - 3.0).abs() < 1e-9 && (p1.1).abs() < 1e-9);
    assert!((p2.0).abs() < 1e-9 && (p2.1 - 4.0).abs() < 1e-9);
}

#[test]
fn sketch_rectangle_constraints_and_pad() {
    let mut sk = Sketch2D::new();
    sk.add_point("p0", 1.0, 1.0)
        .add_point("p1", 10.0, 2.0)
        .add_point("p2", 11.0, 8.0)
        .add_point("p3", 0.5, 7.5)
        .add_rectangle("r0", "p0", "p1", "p2", "p3")
        .add_constraint(Constraint2D::Fixed {
            point: "p0".into(),
            x: 0.0,
            y: 0.0,
        })
        .add_constraint(Constraint2D::HorizontalDistance {
            p1: "p0".into(),
            p2: "p1".into(),
            value: 20.0,
        })
        .add_constraint(Constraint2D::VerticalDistance {
            p1: "p1".into(),
            p2: "p2".into(),
            value: 15.0,
        });
    sk.profile = vec!["p0".into(), "p1".into(), "p2".into(), "p3".into()];

    let solved = sk.solve().expect("rectangle should converge");
    assert!(solved.residual < 1e-9);
    assert_eq!(solved.dof, 0);

    let poly = solved.to_polygon().unwrap();
    let mesh = pad_polygon(&poly, 10.0, false).unwrap();
    let m = analyze_mesh(&mesh);
    assert!((m.volume - 3000.0).abs() < 1e-6);
    assert!(m.watertight);
    assert_eq!(m.euler_characteristic, 2);
}

#[test]
fn sketch_concentric_circles_coincident_and_radius() {
    let mut sk = Sketch2D::new();
    sk.add_point("c1", 2.0, 3.0)
        .add_point("c2", 8.0, 9.0)
        .add_circle("inner", "c1", 1.0)
        .add_circle("outer", "c2", 2.0)
        .add_constraint(Constraint2D::Fixed {
            point: "c1".into(),
            x: 10.0,
            y: 5.0,
        })
        .add_constraint(Constraint2D::Coincident {
            p1: "c1".into(),
            p2: "c2".into(),
        })
        .add_constraint(Constraint2D::Radius {
            entity: "inner".into(),
            value: 4.5,
        })
        .add_constraint(Constraint2D::Radius {
            entity: "outer".into(),
            value: 9.0,
        });

    let solved = sk.solve().expect("concentric circles should converge");
    assert!(solved.residual < 1e-9);
    assert_eq!(solved.status, DofStatus::FullyConstrained);
    assert_eq!(solved.dof, 0);
    let c2 = solved.point("c2").unwrap();
    assert!((c2.0 - 10.0).abs() < 1e-9 && (c2.1 - 5.0).abs() < 1e-9);
    assert!((solved.radius("inner").unwrap() - 4.5).abs() < 1e-9);
    assert!((solved.radius("outer").unwrap() - 9.0).abs() < 1e-9);
}

#[test]
fn sketch_parallel_and_equal_length_parallelogram() {
    let mut sk = Sketch2D::new();
    sk.add_point("a", 0.0, 0.0)
        .add_point("b", 9.0, 1.0)
        .add_point("c", 11.0, 6.0)
        .add_point("d", 3.0, 5.0)
        .add_line("ab", "a", "b")
        .add_line("cd", "d", "c")
        .add_line("ad", "a", "d")
        .add_line("bc", "b", "c")
        .add_constraint(Constraint2D::Fixed {
            point: "a".into(),
            x: 0.0,
            y: 0.0,
        })
        .add_constraint(Constraint2D::Fixed {
            point: "b".into(),
            x: 10.0,
            y: 0.0,
        })
        .add_constraint(Constraint2D::Fixed {
            point: "d".into(),
            x: 2.0,
            y: 6.0,
        })
        .add_constraint(Constraint2D::Parallel {
            line1: "ab".into(),
            line2: "cd".into(),
        })
        .add_constraint(Constraint2D::EqualLength {
            line1: "ab".into(),
            line2: "cd".into(),
        });

    let solved = sk.solve().expect("parallelogram should converge");
    assert!(solved.residual < 1e-9);
    let c = solved.point("c").unwrap();
    assert!((c.0 - 12.0).abs() < 1e-8 && (c.1 - 6.0).abs() < 1e-8);
}

#[test]
fn sketch_arc_implicit_radial_constraints() {
    let mut sk = Sketch2D::new();
    sk.add_point("ctr", 0.0, 0.0)
        .add_point("s", 4.0, 0.5)
        .add_point("e", 0.5, 4.0)
        .add_arc("arc0", "ctr", "s", "e", 3.0)
        .add_constraint(Constraint2D::Fixed {
            point: "ctr".into(),
            x: 0.0,
            y: 0.0,
        })
        .add_constraint(Constraint2D::Radius {
            entity: "arc0".into(),
            value: 5.0,
        })
        .add_constraint(Constraint2D::Horizontal {
            p1: "ctr".into(),
            p2: "s".into(),
        })
        .add_constraint(Constraint2D::Vertical {
            p1: "ctr".into(),
            p2: "e".into(),
        });

    let solved = sk.solve().expect("arc should converge");
    assert!(solved.residual < 1e-9);
    assert_eq!(solved.status, DofStatus::FullyConstrained);
    let s = solved.point("s").unwrap();
    let e = solved.point("e").unwrap();
    assert!((s.0 - 5.0).abs() < 1e-9 && s.1.abs() < 1e-9);
    assert!(e.0.abs() < 1e-9 && (e.1 - 5.0).abs() < 1e-9);
}

#[test]
fn sketch_dof_under_over_and_conflicting_status() {
    // Under-constrained: 2 points (4 vars), 2 equations -> dof = 2
    let mut under = Sketch2D::new();
    under
        .add_point("a", 0.0, 0.0)
        .add_point("b", 3.0, 1.0)
        .add_constraint(Constraint2D::Fixed {
            point: "a".into(),
            x: 0.0,
            y: 0.0,
        });
    let res_under = under.solve().unwrap();
    assert_eq!(res_under.status, DofStatus::UnderConstrained);
    assert_eq!(res_under.dof, 2);

    // Over-constrained consistent: duplicate Fixed constraint
    let mut over = Sketch2D::new();
    over.add_point("a", 1.0, 2.0)
        .add_constraint(Constraint2D::Fixed {
            point: "a".into(),
            x: 5.0,
            y: 6.0,
        })
        .add_constraint(Constraint2D::Fixed {
            point: "a".into(),
            x: 5.0,
            y: 6.0,
        });
    let res_over = over.solve().unwrap();
    assert_eq!(res_over.status, DofStatus::OverConstrained);
    assert_eq!(res_over.redundant_constraints, 2);

    // Conflicting constraints -> clean error
    let mut conflict = Sketch2D::new();
    conflict
        .add_point("a", 0.0, 0.0)
        .add_constraint(Constraint2D::Fixed {
            point: "a".into(),
            x: 0.0,
            y: 0.0,
        })
        .add_constraint(Constraint2D::Fixed {
            point: "a".into(),
            x: 10.0,
            y: 0.0,
        });
    let err = conflict.solve().unwrap_err();
    assert!(matches!(err, CadError::SketchDidNotConverge { .. }));
}

// =============================================================================
// 2. 3D Primitives & Feature Operations Tests
// =============================================================================

#[test]
fn primitive_box_exact_invariants() {
    let mesh = try_make_box(10.0, 20.0, 30.0, false).unwrap();
    let m = analyze_mesh(&mesh);
    assert!((m.volume - 6000.0).abs() < 1e-9);
    assert!((m.signed_volume - 6000.0).abs() < 1e-9);
    assert!((m.surface_area - 2200.0).abs() < 1e-9);
    assert!(m.watertight);
    assert_eq!(m.euler_characteristic, 2);
    assert_eq!(m.bbox_min, [0.0, 0.0, 0.0]);
    assert_eq!(m.bbox_max, [10.0, 20.0, 30.0]);
}

#[test]
fn primitive_sphere_volume_area_watertight() {
    let r = 10.0;
    let mesh = make_sphere(r, 64, 32).unwrap();
    let m = analyze_mesh(&mesh);
    let expected_vol = (4.0 / 3.0) * PI * r.powi(3);
    let expected_area = 4.0 * PI * r.powi(2);
    assert!(((m.volume - expected_vol).abs() / expected_vol) < 0.01);
    assert!(((m.surface_area - expected_area).abs() / expected_area) < 0.01);
    assert!(m.signed_volume > 0.0);
    assert!(m.watertight);
    assert_eq!(m.euler_characteristic, 2);
}

#[test]
fn primitive_cone_and_frustum_invariants() {
    // Pointed cone: V = 1/3 * pi * r^2 * h
    let cone = make_cone(6.0, 0.0, 12.0, 64).unwrap();
    let mc = analyze_mesh(&cone);
    let expected_cone_v = PI * 36.0 * 12.0 / 3.0;
    assert!(((mc.volume - expected_cone_v).abs() / expected_cone_v) < 0.01);
    assert!(mc.watertight);
    assert_eq!(mc.euler_characteristic, 2);

    // Frustum: V = pi * h / 3 * (R^2 + Rr + r^2)
    let frustum = make_cone(6.0, 3.0, 10.0, 64).unwrap();
    let mf = analyze_mesh(&frustum);
    let expected_frust_v = PI * 10.0 / 3.0 * (36.0 + 18.0 + 9.0);
    assert!(((mf.volume - expected_frust_v).abs() / expected_frust_v) < 0.01);
    assert!(mf.watertight);
    assert_eq!(mf.euler_characteristic, 2);
}

#[test]
fn primitive_torus_genus_1_invariants() {
    let (maj, min) = (15.0, 4.0);
    let torus = make_torus(maj, min, 64, 32).unwrap();
    let m = analyze_mesh(&torus);
    let expected_vol = 2.0 * PI * PI * maj * min * min;
    let expected_area = 4.0 * PI * PI * maj * min;
    assert!(((m.volume - expected_vol).abs() / expected_vol) < 0.01);
    assert!(((m.surface_area - expected_area).abs() / expected_area) < 0.01);
    assert!(m.watertight);
    assert_eq!(m.euler_characteristic, 0); // Genus-1 manifold
}

#[test]
fn pad_concave_l_shape_exact_volume() {
    // L-shape: 20x20 square minus 10x10 top-right corner => area = 300
    let l_shape = vec![
        Vec2(0.0, 0.0),
        Vec2(20.0, 0.0),
        Vec2(20.0, 10.0),
        Vec2(10.0, 10.0),
        Vec2(10.0, 20.0),
        Vec2(0.0, 20.0),
    ];
    let mesh = pad_polygon(&l_shape, 15.0, false).unwrap();
    let m = analyze_mesh(&mesh);
    assert!((m.volume - 4500.0).abs() < 1e-6);
    assert!(m.signed_volume > 0.0);
    assert!(m.watertight);
    assert_eq!(m.euler_characteristic, 2);
}

#[test]
fn pad_symmetric_centered_bbox() {
    let rect = vec![
        Vec2(0.0, 0.0),
        Vec2(10.0, 0.0),
        Vec2(10.0, 5.0),
        Vec2(0.0, 5.0),
    ];
    let mesh = pad_polygon(&rect, 8.0, true).unwrap();
    let m = analyze_mesh(&mesh);
    assert!((m.volume - 400.0).abs() < 1e-9);
    assert!((m.bbox_min[2] + 4.0).abs() < 1e-9);
    assert!((m.bbox_max[2] - 4.0).abs() < 1e-9);
    assert!(m.watertight);
}

#[test]
fn revolve_cylinder_vase_and_torus() {
    // Cylinder via half-profile touching Z axis
    let cyl_prof = vec![
        Vec2(0.0, 0.0),
        Vec2(5.0, 0.0),
        Vec2(5.0, 12.0),
        Vec2(0.0, 12.0),
    ];
    let cyl = revolve_profile(&cyl_prof, RevolveAxis::Z, 360.0, 64).unwrap();
    let mc = analyze_mesh(&cyl);
    let expected_cyl = PI * 25.0 * 12.0;
    assert!(((mc.volume - expected_cyl).abs() / expected_cyl) < 0.01);
    assert!(mc.watertight);
    assert_eq!(mc.euler_characteristic, 2);

    // Vase profile touching axis at z=0 and z=15
    // Bottom frustum (r=4->7, h=8) + top frustum (r=7->3, h=7)
    let vase_prof = vec![
        Vec2(0.0, 0.0),
        Vec2(4.0, 0.0),
        Vec2(7.0, 8.0),
        Vec2(3.0, 15.0),
        Vec2(0.0, 15.0),
    ];
    let vase = revolve_profile(&vase_prof, RevolveAxis::Z, 360.0, 64).unwrap();
    let mv = analyze_mesh(&vase);
    let expected_vase =
        PI * 8.0 / 3.0 * (16.0 + 28.0 + 49.0) + PI * 7.0 / 3.0 * (49.0 + 21.0 + 9.0);
    assert!(((mv.volume - expected_vase).abs() / expected_vase) < 0.01);
    assert!(mv.watertight);
    assert_eq!(mv.euler_characteristic, 2);

    // Torus via circular profile off-axis
    let (maj, min) = (12.0, 3.0);
    let circle_prof: Vec<Vec2> = (0..32)
        .map(|i| {
            let a = 2.0 * PI * (i as f64) / 32.0;
            Vec2(maj + min * a.cos(), min * a.sin())
        })
        .collect();
    let tor = revolve_profile(&circle_prof, RevolveAxis::Z, 360.0, 64).unwrap();
    let mt = analyze_mesh(&tor);
    let expected_tor = 2.0 * PI * PI * maj * min * min;
    assert!(((mt.volume - expected_tor).abs() / expected_tor) < 0.01);
    assert!(mt.watertight);
    assert_eq!(mt.euler_characteristic, 0);
}

#[test]
fn revolve_partial_180_degrees_watertight() {
    let half_rect = vec![
        Vec2(2.0, 0.0),
        Vec2(6.0, 0.0),
        Vec2(6.0, 10.0),
        Vec2(2.0, 10.0),
    ];
    let mesh = revolve_profile(&half_rect, RevolveAxis::Z, 180.0, 48).unwrap();
    let m = analyze_mesh(&mesh);
    let expected = 0.5 * PI * (36.0 - 4.0) * 10.0;
    assert!(((m.volume - expected).abs() / expected) < 0.01);
    assert!(m.watertight);
    assert_eq!(m.euler_characteristic, 2);
}

#[test]
fn transforms_rotate_mirror_scale_and_linear_pattern() {
    let b = make_box(10.0, 4.0, 2.0, false);

    // Rotate 90 deg around Z: X=[0,10], Y=[0,4] -> X=[-4,0], Y=[0,10]
    let rot = rotate_mesh(b.clone(), Vec3(0.0, 0.0, 1.0), 90.0).unwrap();
    let mr = analyze_mesh(&rot);
    assert!((mr.volume - 80.0).abs() < 1e-6);
    assert!((mr.bbox_min[0] + 4.0).abs() < 1e-6);
    assert!((mr.bbox_max[1] - 10.0).abs() < 1e-6);
    assert!(mr.watertight);

    // Mirror across YZ plane at x=0 -> X=[-10,0], positive volume preserved
    let mir = mirror_mesh(b.clone(), Vec3::ZERO, Vec3(1.0, 0.0, 0.0)).unwrap();
    let mm = analyze_mesh(&mir);
    assert!((mm.signed_volume - 80.0).abs() < 1e-6);
    assert!((mm.bbox_min[0] + 10.0).abs() < 1e-6);
    assert!(mm.watertight);

    // Negative scale preserves positive signed volume
    let sc = scale_mesh(b.clone(), -2.0, 1.0, 1.0);
    let ms = analyze_mesh(&sc);
    assert!((ms.signed_volume - 160.0).abs() < 1e-6);
    assert!(ms.watertight);

    // Linear pattern (3 disjoint boxes spaced by 15 along X)
    let pat = linear_pattern(&b, Vec3(1.0, 0.0, 0.0), 15.0, 3, false).unwrap();
    let mp = analyze_mesh(&pat);
    assert!((mp.volume - 240.0).abs() < 1e-6);
    assert!(mp.watertight);
}

// =============================================================================
// 3. Boolean CSG Tests
// =============================================================================

#[test]
fn csg_cut_plate_with_through_hole_cylinder() {
    let plate = make_box(40.0, 40.0, 10.0, false);
    let cyl = translate_mesh(make_cylinder(6.0, 14.0, 32), 20.0, 20.0, -2.0);
    let result = csg_cut(&plate, &cyl).unwrap();
    let m = analyze_mesh(&result);

    let cyl_in_plate = analyze_mesh(&make_cylinder(6.0, 10.0, 32)).volume;
    let expected_vol = 40.0 * 40.0 * 10.0 - cyl_in_plate;
    assert!(
        (m.volume - expected_vol).abs() < 1e-2,
        "got {}, expected {}",
        m.volume,
        expected_vol
    );
    assert!(
        m.watertight,
        "boundary={}, non_manifold={}",
        m.boundary_edges, m.non_manifold_edges
    );
    assert_eq!(m.euler_characteristic, 0); // Plate with through-hole has genus 1
}

#[test]
fn csg_cut_plate_with_exact_coplanar_hole() {
    let plate = make_box(30.0, 30.0, 10.0, false);
    let cyl = translate_mesh(make_cylinder(5.0, 10.0, 24), 15.0, 15.0, 0.0);
    let result = csg_cut(&plate, &cyl).unwrap();
    let m = analyze_mesh(&result);

    let cyl_vol = analyze_mesh(&make_cylinder(5.0, 10.0, 24)).volume;
    let expected_vol = 30.0 * 30.0 * 10.0 - cyl_vol;
    assert!(
        (m.volume - expected_vol).abs() < 1e-2,
        "got {}, expected {}",
        m.volume,
        expected_vol
    );
    assert!(m.watertight);
}

#[test]
fn csg_cut_blind_pocket_genus_0() {
    let block = make_box(20.0, 20.0, 10.0, false);
    let pocket = translate_mesh(make_box(10.0, 10.0, 6.0, false), 5.0, 5.0, 5.0);
    let result = csg_cut(&block, &pocket).unwrap();
    let m = analyze_mesh(&result);
    // Pocket depth inside block is z=[5,10] => 5mm deep => 10*10*5 = 500
    assert!((m.volume - 3500.0).abs() < 1e-3);
    assert!(m.watertight);
    assert_eq!(m.euler_characteristic, 2);
}

#[test]
fn csg_union_overlapping_boxes() {
    let a = make_box(10.0, 10.0, 10.0, false);
    let b = translate_mesh(make_box(10.0, 10.0, 10.0, false), 5.0, 0.0, 0.0);
    let u = csg_union(&a, &b).unwrap();
    let m = analyze_mesh(&u);
    // 1000 + 1000 - 500 = 1500
    assert!((m.volume - 1500.0).abs() < 1e-3);
    assert!(m.watertight);
    assert_eq!(m.euler_characteristic, 2);
}

#[test]
fn csg_common_overlapping_boxes() {
    let a = make_box(10.0, 10.0, 10.0, false);
    let b = translate_mesh(make_box(10.0, 10.0, 10.0, false), 4.0, 3.0, 2.0);
    let inter = csg_common(&a, &b).unwrap();
    let m = analyze_mesh(&inter);
    // Overlap: [4,10] x [3,10] x [2,10] => 6 * 7 * 8 = 336
    assert!((m.volume - 336.0).abs() < 1e-3);
    assert!(m.watertight);
    assert_eq!(m.euler_characteristic, 2);
}

// =============================================================================
// 4. Parametric Document DAG Engine Tests
// =============================================================================

#[test]
fn dag_expressions_and_incremental_dirty_recompute() {
    let mut doc = Document::new("bracket");
    doc.set_parameter("w", 40.0).unwrap();
    doc.set_parameter("d", "w / 2").unwrap();
    doc.set_parameter("h", 10.0).unwrap();
    doc.set_parameter("r", 4.0).unwrap();

    doc.add_feature(
        "plate",
        FeatureOp::Box {
            sx: "w".into(),
            sy: "d".into(),
            sz: "h".into(),
            center: false,
        },
    )
    .unwrap();
    doc.add_feature(
        "hole_raw",
        FeatureOp::Cylinder {
            radius: "r".into(),
            height: "h + 4".into(),
            segments: 32,
        },
    )
    .unwrap();
    doc.add_feature(
        "hole",
        FeatureOp::Translate {
            input: "hole_raw".into(),
            dx: "w / 2".into(),
            dy: "d / 2".into(),
            dz: (-2.0).into(),
        },
    )
    .unwrap();
    doc.add_feature(
        "part",
        FeatureOp::BooleanCut {
            base: "plate".into(),
            tool: "hole".into(),
        },
    )
    .unwrap();
    doc.set_output("part");

    let rep1 = doc.recompute().unwrap();
    assert_eq!(rep1.evaluated_nodes.len(), 4);
    assert!(rep1.skipped_nodes.is_empty());

    // Now change ONLY `r`: `plate` does NOT depend on `r` and must be skipped!
    doc.set_parameter("r", 5.0).unwrap();
    let rep2 = doc.recompute().unwrap();
    assert!(rep2.skipped_nodes.contains(&"plate".to_string()));
    assert!(rep2.evaluated_nodes.contains(&"hole_raw".to_string()));
    assert!(rep2.evaluated_nodes.contains(&"hole".to_string()));
    assert!(rep2.evaluated_nodes.contains(&"part".to_string()));
    assert_eq!(doc.recompute_count("plate"), 1);
    assert_eq!(doc.recompute_count("part"), 2);

    let m = analyze_mesh(doc.output_mesh().unwrap());
    let cyl_vol = analyze_mesh(&make_cylinder(5.0, 10.0, 32)).volume;
    let expected = 40.0 * 20.0 * 10.0 - cyl_vol;
    assert!((m.volume - expected).abs() < 1e-2);
    assert!(m.watertight);
}

#[test]
fn dag_cycle_detection_nodes_and_parameters() {
    // Node cycle: a -> b -> a
    let mut doc = Document::new("cyclic");
    doc.add_feature(
        "a",
        FeatureOp::Translate {
            input: "b".into(),
            dx: 1.0.into(),
            dy: 0.0.into(),
            dz: 0.0.into(),
        },
    )
    .unwrap();
    doc.add_feature(
        "b",
        FeatureOp::Translate {
            input: "a".into(),
            dx: 1.0.into(),
            dy: 0.0.into(),
            dz: 0.0.into(),
        },
    )
    .unwrap();
    let err = doc.recompute().unwrap_err();
    assert!(matches!(err, CadError::CycleDetected(_)));

    // Parameter cycle: x = y + 1, y = x + 1
    let mut pdoc = Document::new("param_cycle");
    pdoc.set_parameter("x", "y + 1").unwrap();
    pdoc.set_parameter("y", "x + 1").unwrap();
    let perr = pdoc.resolve_parameters().unwrap_err();
    assert!(matches!(perr, CadError::CycleDetected(_)));
}

#[test]
fn dag_expression_evaluator_functions_and_precedence() {
    let mut params = BTreeMap::new();
    params.insert("a".to_string(), 3.0);
    params.insert("b".to_string(), 4.0);
    let val = dag::eval_expression("sqrt(a^2 + b^2) + min(10, max(2, 7))", &params).unwrap();
    assert!((val - 12.0).abs() < 1e-12);
}

// =============================================================================
// 5. Mesh I/O, STEP Summary & Hausdorff Diff Tests
// =============================================================================

#[test]
fn stl_binary_and_ascii_roundtrip() {
    let mesh = make_box(12.5, 8.0, 4.0, false);

    // Binary round-trip
    let bin = write_stl_binary(&mesh, "box_part").unwrap();
    let from_bin = read_stl_auto(&bin).unwrap();
    let diff_bin = diff_meshes(&mesh, &from_bin, 1e-4);
    assert!(diff_bin.within_tolerance);
    assert!(diff_bin.metrics_b.watertight);
    assert_eq!(diff_bin.metrics_b.euler_characteristic, 2);
    assert!(diff_bin.hausdorff_distance < 1e-5);

    // ASCII round-trip
    let ascii = write_stl_ascii(&mesh, "box_part").unwrap();
    let from_ascii = read_stl_auto(ascii.as_bytes()).unwrap();
    let diff_ascii = diff_meshes(&mesh, &from_ascii, 1e-5);
    assert!(diff_ascii.within_tolerance);
    assert!(diff_ascii.metrics_b.watertight);
    assert_eq!(diff_ascii.metrics_b.euler_characteristic, 2);
}

#[test]
fn obj_and_step_summary_roundtrip() {
    let mesh = make_cone(5.0, 2.0, 9.0, 32).unwrap();

    let obj = write_obj(&mesh, "frustum").unwrap();
    let from_obj = read_obj(&obj).unwrap();
    let diff = diff_meshes(&mesh, &from_obj, 1e-6);
    assert!(diff.within_tolerance);
    assert!(diff.metrics_b.watertight);
    assert_eq!(diff.metrics_b.euler_characteristic, 2);

    let step = write_step_summary(&mesh, "FRUSTUM_PART").unwrap();
    let summary = parse_step_summary(&step).unwrap();
    assert_eq!(summary.schema, "AUTOMOTIVE_DESIGN");
    assert_eq!(summary.product_name, "FRUSTUM_PART");
    assert_eq!(summary.vertex_count, mesh.vertices.len());
    assert_eq!(summary.face_count, mesh.triangles.len());
    assert!(summary.watertight);
    assert_eq!(summary.euler_characteristic, 2);
}

#[test]
fn hausdorff_distance_translation_accuracy() {
    let a = make_box(10.0, 10.0, 10.0, false);
    let b = translate_mesh(a.clone(), 0.25, 0.0, 0.0);
    let hd = hausdorff_distance(&a, &b);
    assert!((hd - 0.25).abs() < 1e-6, "hd={hd}");

    let self_hd = hausdorff_distance(&a, &a);
    assert!(self_hd < 1e-12);
}

#[test]
fn malformed_io_inputs_return_clean_errors() {
    assert!(read_stl_binary(&[0u8; 10]).is_err());
    assert!(read_stl_ascii("not an stl file").is_err());
    assert!(read_obj("v 1 2 3\nf 99 100 101\n").is_err());
    assert!(parse_step_summary("garbage").is_err());
}

// =============================================================================
// 6. Property-Based Fuzzing Tests (proptest)
// =============================================================================

proptest! {
    #[test]
    fn prop_box_volume_area_watertight_euler(
        x in 0.5f64..100.0,
        y in 0.5f64..100.0,
        z in 0.5f64..100.0
    ) {
        let m = analyze_mesh(&make_box(x, y, z, false));
        prop_assert!((m.volume - x * y * z).abs() < 1e-6);
        prop_assert!((m.surface_area - 2.0 * (x * y + y * z + z * x)).abs() < 1e-6);
        prop_assert!(m.watertight);
        prop_assert_eq!(m.euler_characteristic, 2);
    }

    #[test]
    fn prop_pad_l_shape_volume_equals_area_times_height(
        w in 4.0f64..50.0,
        h_y in 4.0f64..50.0,
        cut_frac_x in 0.2f64..0.7,
        cut_frac_y in 0.2f64..0.7,
        extrude_h in 0.5f64..40.0
    ) {
        let cx = w * cut_frac_x;
        let cy = h_y * cut_frac_y;
        let poly = vec![
            Vec2(0.0, 0.0),
            Vec2(w, 0.0),
            Vec2(w, cy),
            Vec2(cx, cy),
            Vec2(cx, h_y),
            Vec2(0.0, h_y),
        ];
        let area = polygon_signed_area_2d(&poly).abs();
        let mesh = pad_polygon(&poly, extrude_h, false).unwrap();
        let m = analyze_mesh(&mesh);
        prop_assert!((m.volume - area * extrude_h).abs() < 1e-4);
        prop_assert!(m.watertight);
        prop_assert_eq!(m.euler_characteristic, 2);
    }

    #[test]
    fn prop_revolve_cylinder_and_torus_match_analytical_volume(
        r in 1.0f64..20.0,
        h in 1.0f64..30.0,
        major_extra in 1.5f64..20.0
    ) {
        // Cylinder via revolve
        let cyl_prof = vec![
            Vec2(0.0, 0.0),
            Vec2(r, 0.0),
            Vec2(r, h),
            Vec2(0.0, h),
        ];
        let cyl = revolve_profile(&cyl_prof, RevolveAxis::Z, 360.0, 64).unwrap();
        let mc = analyze_mesh(&cyl);
        let expected_cyl = PI * r * r * h;
        prop_assert!(((mc.volume - expected_cyl).abs() / expected_cyl) < 0.01);
        prop_assert!(mc.watertight);

        // Torus via revolve
        let major_r = r + major_extra;
        let minor_r = r * 0.5;
        let circle: Vec<Vec2> = (0..32)
            .map(|i| {
                let a = 2.0 * PI * (i as f64) / 32.0;
                Vec2(major_r + minor_r * a.cos(), minor_r * a.sin())
            })
            .collect();
        let tor = revolve_profile(&circle, RevolveAxis::Z, 360.0, 64).unwrap();
        let mt = analyze_mesh(&tor);
        let expected_tor = 2.0 * PI * PI * major_r * minor_r * minor_r;
        prop_assert!(((mt.volume - expected_tor).abs() / expected_tor) < 0.01);
        prop_assert!(mt.watertight);
        prop_assert_eq!(mt.euler_characteristic, 0);
    }

    #[test]
    fn prop_arbitrary_sketch_constraints_converge_or_error_never_panic(
        x1 in -50.0f64..50.0,
        y1 in -50.0f64..50.0,
        x2 in -50.0f64..50.0,
        y2 in -50.0f64..50.0,
        dist1 in 0.5f64..30.0,
        dist2 in 0.5f64..30.0,
    ) {
        let mut sk = Sketch2D::new();
        sk.add_point("p0", 0.0, 0.0)
            .add_point("p1", x1, y1)
            .add_point("p2", x2, y2)
            .add_line("l1", "p0", "p1")
            .add_line("l2", "p0", "p2")
            .add_constraint(Constraint2D::Fixed { point: "p0".into(), x: 0.0, y: 0.0 })
            .add_constraint(Constraint2D::Distance { p1: "p0".into(), p2: "p1".into(), value: dist1 })
            .add_constraint(Constraint2D::Distance { p1: "p0".into(), p2: "p2".into(), value: dist2 })
            .add_constraint(Constraint2D::Perpendicular { line1: "l1".into(), line2: "l2".into() });

        match sk.solve() {
            Ok(solved) => {
                prop_assert!(solved.converged);
                prop_assert!(solved.residual < 1e-9);
            }
            Err(CadError::SketchDidNotConverge { .. }) => {}
            Err(other) => prop_assert!(false, "unexpected error: {other}"),
        }
    }

    #[test]
    fn prop_stl_and_obj_roundtrip_preserve_invariants(
        sx in 1.0f64..50.0,
        sy in 1.0f64..50.0,
        sz in 1.0f64..50.0,
    ) {
        let b = make_box(sx, sy, sz, false);
        let stl_bytes = write_stl_binary(&b, "fuzz").unwrap();
        let b_stl = read_stl_binary(&stl_bytes).unwrap();
        let ms = analyze_mesh(&b_stl);
        prop_assert!(ms.watertight);
        prop_assert_eq!(ms.euler_characteristic, 2);
        prop_assert!(((ms.volume - sx * sy * sz).abs() / (sx * sy * sz)) < 1e-4);

        let obj_text = write_obj(&b, "fuzz").unwrap();
        let b_obj = read_obj(&obj_text).unwrap();
        let mo = analyze_mesh(&b_obj);
        prop_assert!(mo.watertight);
        prop_assert_eq!(mo.euler_characteristic, 2);
        prop_assert!((mo.volume - sx * sy * sz).abs() < 1e-5);
    }

    #[test]
    fn prop_malformed_io_never_panics(bytes in prop::collection::vec(any::<u8>(), 0..256)) {
        let _ = read_stl_auto(&bytes);
        let _ = read_stl_binary(&bytes);
        if let Ok(s) = std::str::from_utf8(&bytes) {
            let _ = read_stl_ascii(s);
            let _ = read_obj(s);
            let _ = parse_step_summary(s);
        }
    }
}

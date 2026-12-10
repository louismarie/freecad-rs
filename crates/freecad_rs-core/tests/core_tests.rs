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
        let _ = read_fcstd_bytes(&bytes);
        let _ = inspect_fcstd_bytes(&bytes);
        if let Ok(s) = std::str::from_utf8(&bytes) {
            let _ = read_stl_ascii(s);
            let _ = read_obj(s);
            let _ = parse_step_summary(s);
            let _ = parse_and_validate_step(s);
            let _ = import_step_mesh(s);
            let _ = validate_svg_drawing(s);
            let _ = validate_dxf_r12(s);
        }
    }

    #[test]
    fn prop_chamfer_box_exact_analytical_volume_all_modes(
        sx in 6.0f64..40.0,
        sy in 6.0f64..40.0,
        sz in 6.0f64..40.0,
        frac in 0.05f64..0.35,
    ) {
        let d = sx.min(sy).min(sz) * frac;
        for edges in [EdgeSelector::All, EdgeSelector::Vertical, EdgeSelector::Top, EdgeSelector::Bottom] {
            let mesh = chamfer_box(sx, sy, sz, d, edges, false).unwrap();
            let m = analyze_mesh(&mesh);
            let expected = chamfer_box_analytical_volume(sx, sy, sz, d, edges);
            prop_assert!(m.watertight, "chamfer {:?} not watertight", edges);
            prop_assert_eq!(m.euler_characteristic, 2);
            prop_assert!((m.volume - expected).abs() < 1e-3, "edges={:?} vol={} exp={}", edges, m.volume, expected);
        }
    }

    #[test]
    fn prop_fillet_box_watertight_and_near_steiner_volume(
        sx in 8.0f64..40.0,
        sy in 8.0f64..40.0,
        sz in 8.0f64..40.0,
        frac in 0.05f64..0.30,
    ) {
        let r = sx.min(sy).min(sz) * frac;
        for edges in [EdgeSelector::Vertical, EdgeSelector::All, EdgeSelector::Top, EdgeSelector::Bottom] {
            let mesh = fillet_box(sx, sy, sz, r, 10, edges, false).unwrap();
            let m = analyze_mesh(&mesh);
            let expected = fillet_box_analytical_volume(sx, sy, sz, r, edges);
            prop_assert!(m.watertight, "fillet {:?} not watertight", edges);
            prop_assert_eq!(m.euler_characteristic, 2);
            let rel = (m.volume - expected).abs() / expected;
            prop_assert!(rel < 0.015, "edges={:?} vol={} exp={} rel={}", edges, m.volume, expected, rel);
        }
    }

    #[test]
    fn prop_step_ap214_and_ap242_roundtrip_preserve_topology(
        sx in 2.0f64..30.0,
        sy in 2.0f64..30.0,
        sz in 2.0f64..30.0,
    ) {
        let b = make_box(sx, sy, sz, false);
        let step = export_step_ap214(&b, "PROP_BOX").unwrap();
        let (rebuilt, report) = import_step_mesh(&step).unwrap();
        prop_assert!(report.valid);
        prop_assert!(report.dangling_refs.is_empty());
        prop_assert!(report.duplicate_ids.is_empty());
        prop_assert!(report.has_closed_shell);
        prop_assert!(report.has_manifold_solid_brep);
        prop_assert_eq!(report.vertex_count, 8);
        prop_assert_eq!(report.advanced_face_count, 12);
        let m = analyze_mesh(&rebuilt);
        prop_assert!(m.watertight);
        prop_assert_eq!(m.euler_characteristic, 2);
        prop_assert!((m.volume - sx * sy * sz).abs() < 1e-4);
    }

    #[test]
    fn prop_shell_box_exact_volume(
        sx in 8.0f64..40.0,
        sy in 8.0f64..40.0,
        sz in 8.0f64..40.0,
        t_frac in 0.05f64..0.3,
    ) {
        let t = sx.min(sy).min(sz) * t_frac;
        let open = shell_box(sx, sy, sz, t, true, false).unwrap();
        let m_open = analyze_mesh(&open);
        let exp_open = sx * sy * sz - (sx - 2.0 * t) * (sy - 2.0 * t) * (sz - t);
        prop_assert!(m_open.watertight);
        prop_assert_eq!(m_open.euler_characteristic, 2);
        prop_assert!((m_open.volume - exp_open).abs() < 1e-4);

        let closed = shell_box(sx, sy, sz, t, false, false).unwrap();
        let m_closed = analyze_mesh(&closed);
        let exp_closed = sx * sy * sz - (sx - 2.0 * t) * (sy - 2.0 * t) * (sz - 2.0 * t);
        prop_assert!(m_closed.watertight);
        prop_assert_eq!(m_closed.euler_characteristic, 4);
        prop_assert!((m_closed.volume - exp_closed).abs() < 1e-4);
    }
}

// =============================================================================
// 7. Pass 2 Unit Tests: STEP AP214/AP242, .FCStd, Features, 2D Drawings, Parallel DAG
// =============================================================================

#[test]
fn step_validator_detects_dangling_references_and_missing_shell() {
    let box_mesh = make_box(10.0, 10.0, 10.0, false);
    let step = export_step_ap242(&box_mesh, "TEST_AP242").unwrap();
    let rep = parse_and_validate_step(&step).unwrap();
    assert!(rep.valid);
    assert_eq!(
        rep.schema,
        "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF"
    );
    assert!(rep.dangling_refs.is_empty());
    assert!(rep.has_closed_shell);
    assert!(rep.has_manifold_solid_brep);

    // Corrupt a #ref to point to non-existent #999999
    let broken_simple = step.replace("(#12,", "(#999999,");
    assert_ne!(broken_simple, step);
    let bad_rep = parse_and_validate_step(&broken_simple).unwrap();
    assert!(!bad_rep.valid);
    assert!(!bad_rep.dangling_refs.is_empty());
}

#[test]
fn fcstd_archive_supports_all_core_freecad_objects_and_deterministic_bytes() {
    let mut doc = Document::new("multi_object_part");
    doc.set_parameter("w", 20.0).unwrap();
    doc.set_parameter("r", 4.0).unwrap();

    doc.add_feature(
        "box1",
        FeatureOp::Box {
            sx: "w".into(),
            sy: 20.0.into(),
            sz: 10.0.into(),
            center: false,
        },
    )
    .unwrap();
    doc.add_feature(
        "cyl1",
        FeatureOp::Cylinder {
            radius: "r".into(),
            height: 14.0.into(),
            segments: 32,
        },
    )
    .unwrap();
    doc.add_feature(
        "cyl_placed",
        FeatureOp::Translate {
            input: "cyl1".into(),
            dx: 10.0.into(),
            dy: 10.0.into(),
            dz: (-2.0).into(),
        },
    )
    .unwrap();
    doc.add_feature(
        "cut1",
        FeatureOp::BooleanCut {
            base: "box1".into(),
            tool: "cyl_placed".into(),
        },
    )
    .unwrap();
    doc.set_output("cut1");
    doc.recompute().unwrap();
    let mesh = doc.output_mesh().unwrap().clone();

    let zip1 = write_fcstd_bytes(&doc, Some(&mesh)).unwrap();
    let zip2 = write_fcstd_bytes(&doc, Some(&mesh)).unwrap();
    assert_eq!(zip1, zip2, "FCStd ZIP output must be byte-deterministic");

    let (mut loaded, summary) = read_fcstd_bytes(&zip1).unwrap();
    assert_eq!(summary.document_name, "multi_object_part");
    assert_eq!(summary.object_count, 4);
    assert!(summary.has_gui_document);
    assert!(summary.has_embedded_mesh);
    assert_eq!(summary.object_types.get("Part::Box"), Some(&1));
    assert_eq!(summary.object_types.get("Part::Cylinder"), Some(&1));
    assert_eq!(summary.object_types.get("Part::Cut"), Some(&1));

    loaded.recompute().unwrap();
    let diff = diff_meshes(&mesh, loaded.output_mesh().unwrap(), 1e-6);
    assert!(diff.within_tolerance);
}

#[test]
fn loft_differing_vertex_counts_and_polar_pattern_fused() {
    // Loft from square (4 verts) to octagon (8 verts)
    let sq = vec![
        Vec2(-10.0, -10.0),
        Vec2(10.0, -10.0),
        Vec2(10.0, 10.0),
        Vec2(-10.0, 10.0),
    ];
    let oct: Vec<Vec2> = (0..8)
        .map(|i| {
            let a = 2.0 * PI * (i as f64) / 8.0;
            Vec2(6.0 * a.cos(), 6.0 * a.sin())
        })
        .collect();
    let lofted = loft_sections(&[(sq, 0.0), (oct, 12.0)]).unwrap();
    let ml = analyze_mesh(&lofted);
    assert!(ml.watertight);
    assert_eq!(ml.euler_characteristic, 2);
    assert!(ml.volume > 1500.0 && ml.volume < 3500.0);

    // Polar pattern (4 overlapping bars fused via CSG union)
    let bar = translate_mesh(make_box(12.0, 4.0, 4.0, true), 4.0, 0.0, 0.0);
    let cross = polar_pattern(&bar, Vec3::ZERO, Vec3(0.0, 0.0, 1.0), 4, 360.0, true).unwrap();
    let mc = analyze_mesh(&cross);
    assert!(mc.watertight);
    assert_eq!(mc.euler_characteristic, 2);
    assert!(mc.volume > 400.0);
}

#[test]
fn drawing_svg_and_dxf_r12_validate_orthographic_views() {
    let solid = chamfer_box(30.0, 20.0, 12.0, 2.0, EdgeSelector::All, false).unwrap();
    let opts = DrawingOptions {
        title: "CHAMFERED_BLOCK".to_string(),
        ..DrawingOptions::default()
    };

    let svg = export_drawing_svg(&solid, &opts).unwrap();
    let svg_rep = validate_svg_drawing(&svg).unwrap();
    assert!(svg_rep.valid);
    assert_eq!(svg_rep.views_found.len(), 4);
    assert!(svg_rep.visible_lines >= 20);
    assert!(svg_rep.dimension_lines >= 8);

    let dxf = export_drawing_dxf(&solid, &opts).unwrap();
    let dxf_rep = validate_dxf_r12(&dxf).unwrap();
    assert!(dxf_rep.valid);
    assert_eq!(dxf_rep.acad_version, "AC1009");
    assert!(dxf_rep.line_count >= 20);
    assert!(dxf_rep.visible_line_count > 0);
    assert!(dxf_rep.text_count >= 4);
}

#[test]
fn sketch_angle_symmetric_tangent_constraints_solve_exactly() {
    let mut sk = Sketch2D::new();
    sk.add_point("o", 0.0, 0.0)
        .add_point("ax", 0.0, 20.0)
        .add_point("p1", 4.5, 9.0)
        .add_point("p2", -4.0, 8.0)
        .add_point("cc", 0.4, 11.5)
        .add_line("axis", "o", "ax")
        .add_line("leg", "o", "p1")
        .add_circle("c1", "cc", 4.5)
        .add_constraint(Constraint2D::Fixed {
            point: "o".into(),
            x: 0.0,
            y: 0.0,
        })
        .add_constraint(Constraint2D::Fixed {
            point: "ax".into(),
            x: 0.0,
            y: 20.0,
        })
        .add_constraint(Constraint2D::Distance {
            p1: "o".into(),
            p2: "p1".into(),
            value: 10.0,
        })
        .add_constraint(Constraint2D::Angle {
            line1: "leg".into(),
            line2: "axis".into(),
            angle_deg: 30.0,
        })
        .add_constraint(Constraint2D::Symmetric {
            p1: "p1".into(),
            p2: "p2".into(),
            axis: "axis".into(),
        })
        .add_constraint(Constraint2D::Vertical {
            p1: "o".into(),
            p2: "cc".into(),
        })
        .add_constraint(Constraint2D::Radius {
            entity: "c1".into(),
            value: 5.0,
        })
        .add_constraint(Constraint2D::Tangent {
            line: "leg".into(),
            circle: "c1".into(),
        });

    let solved = sk.solve().unwrap();
    assert!(solved.converged);
    assert!(solved.residual < 1e-9);
    assert_eq!(solved.dof, 0);
    assert_eq!(solved.status, DofStatus::FullyConstrained);

    let p1 = solved.point("p1").unwrap();
    let p2 = solved.point("p2").unwrap();
    let cc = solved.point("cc").unwrap();
    assert!((p1.0 - 5.0).abs() < 1e-8);
    assert!((p1.1 - 5.0 * 3.0_f64.sqrt()).abs() < 1e-8);
    assert!((p2.0 + 5.0).abs() < 1e-8);
    assert!((p2.1 - p1.1).abs() < 1e-8);
    assert!(cc.0.abs() < 1e-8);
    assert!((cc.1 - 10.0).abs() < 1e-8);
}

#[test]
fn parallel_dag_matches_sequential_bit_for_bit() {
    let build = || {
        let mut doc = Document::new("par_test");
        doc.set_parameter("s", 10.0).unwrap();
        let mut leaves = Vec::new();
        for i in 0..12 {
            let b = format!("box_{i:02}");
            let c = format!("chamf_{i:02}");
            let t = format!("move_{i:02}");
            doc.add_feature(
                b.clone(),
                FeatureOp::Box {
                    sx: "s".into(),
                    sy: "s".into(),
                    sz: "s".into(),
                    center: false,
                },
            )
            .unwrap();
            doc.add_feature(
                c.clone(),
                FeatureOp::Chamfer {
                    input: b,
                    distance: 1.0.into(),
                    edges: EdgeSelector::All,
                },
            )
            .unwrap();
            doc.add_feature(
                t.clone(),
                FeatureOp::Translate {
                    input: c,
                    dx: ((i as f64) * 15.0).into(),
                    dy: 0.0.into(),
                    dz: 0.0.into(),
                },
            )
            .unwrap();
            leaves.push(t);
        }
        doc.add_feature("out", FeatureOp::Compound { inputs: leaves })
            .unwrap();
        doc.set_output("out");
        doc
    };

    let mut seq = build();
    let mut par = build();
    let r_seq = seq.recompute().unwrap();
    let r_par = par.recompute_parallel().unwrap();
    assert_eq!(r_seq.evaluated_nodes.len(), r_par.evaluated_nodes.len());
    assert_eq!(seq.output_mesh().unwrap(), par.output_mesh().unwrap());
}

// =============================================================================
// 8. Pass 3 Unit Tests: Bidirectional STEP, NURBS, Sweep, Hole, Assembly, Mass, Repair, Security
// =============================================================================

#[test]
fn step_analytical_cylindrical_surface_and_bspline_import_watertight() {
    // Hand-authored ISO-10303-21 STEP AP242 analytical cylinder (R=5, H=10) with
    // CYLINDRICAL_SURFACE, PLANE caps, CIRCLE edges, and B_SPLINE_CURVE_WITH_KNOTS validation.
    let step = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Analytical cylinder B-Rep'),'2;1');
FILE_NAME('cyl.step','2026-01-01T00:00:00',('freecad-rs'),('freecad-rs'),'freecad-rs','freecad-rs','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=PRODUCT('ANALYTICAL_CYL','ANALYTICAL_CYL','',());
#2=CARTESIAN_POINT('',(0.0,0.0,0.0));
#3=CARTESIAN_POINT('',(0.0,0.0,10.0));
#4=DIRECTION('',(0.0,0.0,1.0));
#5=DIRECTION('',(1.0,0.0,0.0));
#6=AXIS2_PLACEMENT_3D('',#2,#4,#5);
#7=AXIS2_PLACEMENT_3D('',#3,#4,#5);
#8=CARTESIAN_POINT('',(5.0,0.0,0.0));
#9=CARTESIAN_POINT('',(5.0,0.0,10.0));
#10=VERTEX_POINT('',#8);
#11=VERTEX_POINT('',#9);
#12=CIRCLE('',#6,5.0);
#13=CIRCLE('',#7,5.0);
#14=EDGE_CURVE('',#10,#10,#12,.T.);
#15=EDGE_CURVE('',#11,#11,#13,.T.);
#16=ORIENTED_EDGE('',*,*,#14,.F.);
#17=ORIENTED_EDGE('',*,*,#15,.T.);
#18=ORIENTED_EDGE('',*,*,#14,.T.);
#19=ORIENTED_EDGE('',*,*,#15,.F.);
#20=EDGE_LOOP('',(#16));
#21=EDGE_LOOP('',(#17));
#22=EDGE_LOOP('',(#18));
#23=EDGE_LOOP('',(#19));
#24=FACE_OUTER_BOUND('',#20,.T.);
#25=FACE_OUTER_BOUND('',#21,.T.);
#26=FACE_OUTER_BOUND('',#22,.T.);
#27=FACE_BOUND('',#23,.T.);
#28=PLANE('',#6);
#29=PLANE('',#7);
#30=CYLINDRICAL_SURFACE('',#6,5.0);
#31=ADVANCED_FACE('',(#24),#28,.F.);
#32=ADVANCED_FACE('',(#25),#29,.T.);
#33=ADVANCED_FACE('',(#26,#27),#30,.T.);
#34=CLOSED_SHELL('',(#31,#32,#33));
#35=MANIFOLD_SOLID_BREP('ANALYTICAL_CYL',#34);
ENDSEC;
END-ISO-10303-21;
"#;
    let opts = StepImportOptions {
        curve_segments: 48,
        ..StepImportOptions::default()
    };
    let (mesh, rep) = import_step_mesh_with_options(step, opts).unwrap();
    assert!(rep.valid, "errors: {:?}", rep.errors);
    assert_eq!(rep.product_name, "ANALYTICAL_CYL");
    let m = analyze_mesh(&mesh);
    assert!(m.watertight, "analytical cylinder must weld watertight");
    assert_eq!(m.euler_characteristic, 2);
    let expected_vol = PI * 25.0 * 10.0;
    assert!(
        ((m.volume - expected_vol).abs() / expected_vol) < 0.005,
        "vol={} expected={}",
        m.volume,
        expected_vol
    );
    assert!((m.bbox_min[0] + 5.0).abs() < 1e-3);
    assert!((m.bbox_max[0] - 5.0).abs() < 1e-3);
    assert!((m.bbox_max[2] - 10.0).abs() < 1e-6);
}

#[test]
fn step_cyclic_refs_and_excessive_entity_count_rejected() {
    let cyclic = r#"ISO-10303-21;
HEADER;
FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));
ENDSEC;
DATA;
#1=EDGE_LOOP('',(#2));
#2=ORIENTED_EDGE('',*,*,#3,.T.);
#3=EDGE_CURVE('',#1,#2,#1,.T.);
ENDSEC;
END-ISO-10303-21;
"#;
    let err = parse_and_validate_step(cyclic).unwrap_err();
    assert!(
        err.to_string().contains("cyclic entity reference"),
        "expected cyclic error, got: {err}"
    );

    let self_loop = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1=EDGE_LOOP('',(#1));\nENDSEC;\nEND-ISO-10303-21;\n";
    assert!(parse_and_validate_step(self_loop).is_err());

    // Entity count limit check
    let mut big = String::from("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n");
    for i in 1..=50 {
        big.push_str(&format!("#{i}=CARTESIAN_POINT('',(0.0,0.0,0.0));\n"));
    }
    big.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
    let strict_opts = StepImportOptions {
        max_entities: 20,
        ..StepImportOptions::default()
    };
    let err_lim = parse_and_validate_step_with_options(&big, strict_opts).unwrap_err();
    assert!(err_lim.to_string().contains("exceeds limit"));
}

#[test]
fn nurbs_rational_circle_and_surface_derivatives_exact() {
    // 1. Exact rational quadratic NURBS full circle of radius 10
    let arc = NurbsCurve::rational_circle_arc(
        Vec3(1.0, 2.0, 3.0),
        Vec3(1.0, 0.0, 0.0),
        Vec3(0.0, 1.0, 0.0),
        10.0,
        0.0,
        2.0 * PI,
    )
    .unwrap();
    for k in 0..=40 {
        let u = (k as f64) / 40.0;
        let p = arc.evaluate(u).unwrap();
        let r = ((p.0 - 1.0).powi(2) + (p.1 - 2.0).powi(2)).sqrt();
        assert!((r - 10.0).abs() < 1e-12, "u={u} r={r}");
        assert!((p.2 - 3.0).abs() < 1e-12);

        // Analytical tangent must be orthogonal to radius vector
        let t = arc.tangent(u).unwrap();
        let rad_vec = Vec3(p.0 - 1.0, p.1 - 2.0, 0.0);
        assert!(t.dot(rad_vec).abs() < 1e-10);
    }
    let len = arc.arc_length(256).unwrap();
    assert!((len - 20.0 * PI).abs() < 1e-2);

    // 2. Periodic closed cubic B-spline
    let per = NurbsCurve::periodic_uniform(
        vec![
            Vec3(10.0, 0.0, 0.0),
            Vec3(0.0, 10.0, 0.0),
            Vec3(-10.0, 0.0, 0.0),
            Vec3(0.0, -10.0, 0.0),
        ],
        3,
    )
    .unwrap();
    let (u0, u1) = per.domain().unwrap();
    let p_start = per.evaluate(u0).unwrap();
    let p_end = per.evaluate(u1).unwrap();
    assert!(p_start.dist(p_end) < 1e-12);
    let t_start = per.tangent(u0).unwrap();
    let t_end = per.tangent(u1).unwrap();
    assert!(t_start.dist(t_end) < 1e-12);

    // 3. NURBS bilinear/bicubic surface derivatives & normal
    let grid = vec![
        vec![
            Vec3(0.0, 0.0, 0.0),
            Vec3(0.0, 5.0, 0.0),
            Vec3(0.0, 10.0, 0.0),
        ],
        vec![
            Vec3(5.0, 0.0, 0.0),
            Vec3(5.0, 5.0, 4.0),
            Vec3(5.0, 10.0, 0.0),
        ],
        vec![
            Vec3(10.0, 0.0, 0.0),
            Vec3(10.0, 5.0, 0.0),
            Vec3(10.0, 10.0, 0.0),
        ],
    ];
    let surf = NurbsSurface::clamped_uniform(grid, None, 2, 2).unwrap();
    let (s_mid, su, sv) = surf.derivatives(0.5, 0.5).unwrap();
    // At center of symmetric dome, dS/du and dS/dv have zero Z component -> normal is +Z
    assert!((s_mid.0 - 5.0).abs() < 1e-12);
    assert!((s_mid.1 - 5.0).abs() < 1e-12);
    assert!((s_mid.2 - 1.0).abs() < 1e-12); // B_{1,2}(0.5)^2 * 4 = 0.5^2 * 4 = 1.0
    assert!(su.2.abs() < 1e-12);
    assert!(sv.2.abs() < 1e-12);
    let n = surf.normal(0.5, 0.5).unwrap();
    assert!(n.dist(Vec3(0.0, 0.0, 1.0)) < 1e-12);
    let mesh = surf.tessellate(8, 8).unwrap();
    assert_eq!(mesh.triangles.len(), 128);
}

#[test]
fn sweep_bishop_frame_and_hole_countersink_counterbore_exact() {
    // 1. Sweep square profile along 3D S-curve NURBS spine (has inflection point!)
    let square = vec![
        Vec2(-1.0, -1.0),
        Vec2(1.0, -1.0),
        Vec2(1.0, 1.0),
        Vec2(-1.0, 1.0),
    ];
    let spine = NurbsCurve::clamped_uniform(
        vec![
            Vec3(0.0, 0.0, 0.0),
            Vec3(10.0, 8.0, 4.0),
            Vec3(20.0, -8.0, 8.0),
            Vec3(30.0, 0.0, 12.0),
        ],
        None,
        3,
    )
    .unwrap();
    let pipe = sweep_profile_along_nurbs(&square, &spine, 40, SweepFrameMode::Bishop).unwrap();
    let mp = analyze_mesh(&pipe);
    assert!(mp.watertight);
    assert_eq!(mp.euler_characteristic, 2);
    let expected_vol = 4.0 * spine.arc_length(200).unwrap();
    assert!(
        ((mp.volume - expected_vol).abs() / expected_vol) < 0.02,
        "pipe vol={} expected={}",
        mp.volume,
        expected_vol
    );

    // 2. Blind Counterbore & Through Countersink holes on 40x40x12 plate
    let plate = make_box(40.0, 40.0, 12.0, false);
    let cb_spec = HoleSpec {
        origin: Vec3(12.0, 20.0, 12.0),
        direction: Vec3(0.0, 0.0, -1.0),
        radius: 3.0,
        depth: Some(9.0),
        head: HoleHead::Counterbore {
            radius: 5.5,
            depth: 3.0,
        },
        segments: 36,
    };
    let with_cb = hole_mesh(&plate, &cb_spec).unwrap();
    let m_cb = analyze_mesh(&with_cb);
    let v_cb_removed = hole_analytical_volume(&cb_spec, 12.0).unwrap();
    assert!(m_cb.watertight);
    assert_eq!(m_cb.euler_characteristic, 2); // blind hole keeps genus 0
    assert!(
        ((m_cb.volume - (19200.0 - v_cb_removed)).abs() / v_cb_removed) < 0.015,
        "cb vol={} exp={}",
        m_cb.volume,
        19200.0 - v_cb_removed
    );

    let cs_spec = HoleSpec {
        origin: Vec3(28.0, 20.0, 12.0),
        direction: Vec3(0.0, 0.0, -1.0),
        radius: 3.0,
        depth: None, // through hole
        head: HoleHead::Countersink {
            top_radius: 6.0,
            angle_deg: 90.0,
        },
        segments: 36,
    };
    let with_both = hole_mesh(&with_cb, &cs_spec).unwrap();
    let m_both = analyze_mesh(&with_both);
    let v_cs_removed = hole_analytical_volume(&cs_spec, 12.0).unwrap();
    assert!(m_both.watertight);
    assert_eq!(m_both.euler_characteristic, 0); // 1 through-hole => genus 1 => Euler 0
    let exp_final = 19200.0 - v_cb_removed - v_cs_removed;
    assert!(
        ((m_both.volume - exp_final).abs() / exp_final) < 0.005,
        "both vol={} exp={}",
        m_both.volume,
        exp_final
    );
}

#[test]
fn assembly_mates_and_interference_detection() {
    // Grounded plate [0..30, 0..30, 0..10] with coaxial pin & coplanar cap + distance spacer
    let plate = make_box(30.0, 30.0, 10.0, false);
    let pin = make_cylinder(4.0, 15.0, 32);
    let block = make_box(10.0, 10.0, 10.0, false);

    let mut asm = Assembly::new("precision_stack");
    asm.add_part("plate", plate.clone(), true, Transform3D::identity())
        .unwrap();
    asm.add_part(
        "pin",
        pin,
        false,
        Transform3D::from_euler_deg([45.0, 30.0, 10.0], [100.0, -50.0, 20.0]),
    )
    .unwrap();
    asm.add_part("spacer", block, false, Transform3D::identity())
        .unwrap();

    // Pin coaxial with (15, 15, *) along +Z and bottom face coplanar with plate top face z=10
    asm.add_mate(Mate::Coaxial {
        part_a: "plate".into(),
        axis_a_origin: [15.0, 15.0, 10.0],
        axis_a_dir: [0.0, 0.0, 1.0],
        part_b: "pin".into(),
        axis_b_origin: [0.0, 0.0, 0.0],
        axis_b_dir: [0.0, 0.0, 1.0],
        offset: None,
        flip: false,
    })
    .unwrap();
    asm.add_mate(Mate::Coplanar {
        part_a: "plate".into(),
        plane_a_point: [15.0, 15.0, 10.0],
        plane_a_normal: [0.0, 0.0, 1.0],
        part_b: "pin".into(),
        plane_b_point: [0.0, 0.0, 0.0],
        plane_b_normal: [0.0, 0.0, -1.0],
        anti_aligned: true,
        offset: 0.0,
    })
    .unwrap();
    // Spacer placed at exact distance 5 mm past plate +X face (x = 35..45)
    asm.add_mate(Mate::Distance {
        part_a: "plate".into(),
        point_a: [30.0, 0.0, 0.0],
        part_b: "spacer".into(),
        point_b: [0.0, 0.0, 0.0],
        direction: [1.0, 0.0, 0.0],
        distance: 5.0,
    })
    .unwrap();

    let (_, rep) = asm.solve_and_check(1e-6).unwrap();
    assert!(rep.mates_satisfied, "residuals: {:?}", rep.mate_residuals);
    assert!(rep.max_mate_residual < 1e-9);
    assert!(
        !rep.has_interference,
        "flush mated assembly must not collide"
    );

    // Colliding assembly: two 10x10x10 boxes overlapping by 4x10x10 = 400 mm^3
    let mut bad = Assembly::new("collision_case");
    bad.add_part(
        "box_a",
        make_box(10.0, 10.0, 10.0, false),
        true,
        Transform3D::identity(),
    )
    .unwrap();
    bad.add_part(
        "box_b",
        make_box(10.0, 10.0, 10.0, false),
        false,
        Transform3D::identity(),
    )
    .unwrap();
    bad.add_mate(Mate::Rigid {
        part_a: "box_a".into(),
        part_b: "box_b".into(),
        offset: [6.0, 0.0, 0.0],
        rotation_deg: [0.0, 0.0, 0.0],
    })
    .unwrap();
    let (_, bad_rep) = bad.solve_and_check(1e-6).unwrap();
    assert!(bad_rep.mates_satisfied);
    assert!(bad_rep.has_interference);
    assert_eq!(bad_rep.collisions.len(), 1);
    assert!((bad_rep.total_interference_volume - 400.0).abs() < 1e-4);
}

#[test]
fn mass_properties_match_closed_form_analytical_inertia() {
    // 1. Box 10 x 20 x 30 shifted far from origin, density = 2.7
    let b = translate_mesh(make_box(10.0, 20.0, 30.0, false), 500.0, -300.0, 120.0);
    let rho = 2.7;
    let mp = compute_mass_properties(&b, rho).unwrap();
    let m = 10.0 * 20.0 * 30.0 * rho;
    assert!((mp.volume - 6000.0).abs() < 1e-6);
    assert!((mp.mass - m).abs() < 1e-6);
    assert!((mp.center_of_mass[0] - 505.0).abs() < 1e-9);
    assert!((mp.center_of_mass[1] + 290.0).abs() < 1e-9);
    assert!((mp.center_of_mass[2] - 135.0).abs() < 1e-9);
    assert!((mp.ixx - m * (400.0 + 900.0) / 12.0).abs() < 1e-5);
    assert!((mp.iyy - m * (100.0 + 900.0) / 12.0).abs() < 1e-5);
    assert!((mp.izz - m * (100.0 + 400.0) / 12.0).abs() < 1e-5);
    assert!(mp.ixy.abs() < 1e-6);
    assert!(mp.ixz.abs() < 1e-6);
    assert!(mp.iyz.abs() < 1e-6);

    // 2. Cylinder R=6, H=20
    let cyl = make_cylinder(6.0, 20.0, 96);
    let mpc = compute_mass_properties(&cyl, 1.0).unwrap();
    let exp_izz = 0.5 * mpc.mass * 36.0;
    let exp_ixx = mpc.mass * (3.0 * 36.0 + 400.0) / 12.0;
    assert!(((mpc.izz - exp_izz).abs() / exp_izz) < 0.005);
    assert!(((mpc.ixx - exp_ixx).abs() / exp_ixx) < 0.005);
    assert!((mpc.center_of_mass[2] - 10.0).abs() < 1e-6);

    // 3. Sphere R=10: I = 2/5 m R^2
    let sph = make_sphere(10.0, 64, 32).unwrap();
    let mps = compute_mass_properties(&sph, 1.0).unwrap();
    let exp_is = 0.4 * mps.mass * 100.0;
    assert!(((mps.ixx - exp_is).abs() / exp_is) < 0.01);
    assert!(((mps.iyy - exp_is).abs() / exp_is) < 0.01);
    assert!(((mps.izz - exp_is).abs() / exp_is) < 0.01);
}

#[test]
fn repair_mesh_fixes_scrambled_winding_and_inverted_normals() {
    let mut b = make_box(10.0, 20.0, 30.0, false);
    // Flip half the triangles arbitrarily + duplicate vertices
    for (idx, tri) in b.triangles.iter_mut().enumerate() {
        if idx % 2 == 0 {
            tri.swap(1, 2);
        }
    }
    let diag_bad = diagnose_mesh(&b);
    assert!(!diag_bad.metrics.watertight);
    assert!(diag_bad.inconsistently_oriented_edges > 0);

    let (repaired, rep) = repair_mesh(&b, 1e-6);
    assert!(rep.after.metrics.watertight);
    assert!(rep.after.metrics.signed_volume > 0.0);
    assert!((rep.after.metrics.volume - 6000.0).abs() < 1e-6);
    assert_eq!(rep.after.metrics.euler_characteristic, 2);
    assert_eq!(rep.after.inconsistently_oriented_edges, 0);
    assert!(rep.flipped_triangles > 0);
    assert_eq!(analyze_mesh(&repaired).euler_characteristic, 2);
}

#[test]
fn fcstd_security_rejects_zip_bomb_and_path_traversal() {
    use std::io::{Cursor, Write};
    use zip::write::SimpleFileOptions;
    use zip::{CompressionMethod, ZipWriter};

    // 1. Path traversal `../evil.txt`
    let mut trav_buf = Cursor::new(Vec::new());
    {
        let mut zw = ZipWriter::new(&mut trav_buf);
        let opts = SimpleFileOptions::default().compression_method(CompressionMethod::Deflated);
        zw.start_file("../evil.txt", opts).unwrap();
        zw.write_all(b"pwned").unwrap();
        zw.start_file("Document.xml", opts).unwrap();
        zw.write_all(b"<Document SchemaVersion=\"4\"/>").unwrap();
        zw.finish().unwrap();
    }
    let err_trav = read_fcstd_bytes(&trav_buf.into_inner()).unwrap_err();
    assert!(
        err_trav.to_string().contains("path traversal"),
        "expected path traversal error, got: {err_trav}"
    );

    // 2. High-ratio deflate zip-bomb (512 KiB of zeroes compresses to < 1 KiB -> > 500x ratio)
    let mut bomb_buf = Cursor::new(Vec::new());
    {
        let mut zw = ZipWriter::new(&mut bomb_buf);
        let opts = SimpleFileOptions::default().compression_method(CompressionMethod::Deflated);
        zw.start_file("Document.xml", opts).unwrap();
        zw.write_all(&vec![b'A'; 512 * 1024]).unwrap();
        zw.finish().unwrap();
    }
    let err_bomb = read_fcstd_bytes(&bomb_buf.into_inner()).unwrap_err();
    assert!(
        err_bomb.to_string().contains("zip-bomb guard"),
        "expected zip-bomb error, got: {err_bomb}"
    );
}

// =============================================================================
// 9. Pass 3 Adversarial Proptest Fuzzing
// =============================================================================

proptest! {
    #[test]
    fn prop_cyclic_and_malformed_step_never_panics(
        n in 2usize..20,
        body in "[A-Z0-9_#(),.' ;\\-\\n]{0,200}"
    ) {
        // Explicit synthetic cyclic STEP file must always return Err(StepError)
        let mut cyc = String::from("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n");
        for i in 1..=n {
            let next = if i == n { 1 } else { i + 1 };
            cyc.push_str(&format!("#{i}=EDGE_LOOP('',(#{next}));\n"));
        }
        cyc.push_str("ENDSEC;\nEND-ISO-10303-21;\n");
        prop_assert!(parse_and_validate_step(&cyc).is_err());

        // Random STEP-like payload must never panic
        let wrapped = format!("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n{body}\nENDSEC;\nEND-ISO-10303-21;\n");
        let _ = parse_and_validate_step(&wrapped);
        let _ = import_step_mesh(&wrapped);
    }

    #[test]
    fn prop_extreme_nurbs_inputs_never_panic(
        degree in 0usize..12,
        n_ctrl in 0usize..10,
        knots in prop::collection::vec(-100.0f64..100.0, 0..24),
        weights in prop::collection::vec(-10.0f64..10.0, 0..10),
        u in -5.0f64..5.0,
    ) {
        let pts: Vec<Vec3> = (0..n_ctrl)
            .map(|i| Vec3(i as f64, (i * i) as f64, 0.0))
            .collect();
        if let Ok(curve) = NurbsCurve::new(pts, weights, degree, knots, false) {
            let _ = curve.evaluate(u);
            let _ = curve.evaluate_derivatives(u);
            let _ = curve.sample(8);
        }
    }

    #[test]
    fn prop_mass_properties_box_exact_inertia(
        sx in 1.0f64..40.0,
        sy in 1.0f64..40.0,
        sz in 1.0f64..40.0,
        ox in -200.0f64..200.0,
        oy in -200.0f64..200.0,
        oz in -200.0f64..200.0,
        density in 0.5f64..10.0,
    ) {
        let b = translate_mesh(make_box(sx, sy, sz, false), ox, oy, oz);
        let mp = compute_mass_properties(&b, density).unwrap();
        let m = sx * sy * sz * density;
        prop_assert!(((mp.mass - m).abs() / m) < 1e-9);
        prop_assert!((mp.center_of_mass[0] - (ox + sx * 0.5)).abs() < 1e-8);
        prop_assert!((mp.center_of_mass[1] - (oy + sy * 0.5)).abs() < 1e-8);
        prop_assert!((mp.center_of_mass[2] - (oz + sz * 0.5)).abs() < 1e-8);
        let exp_ixx = m * (sy * sy + sz * sz) / 12.0;
        let exp_iyy = m * (sx * sx + sz * sz) / 12.0;
        let exp_izz = m * (sx * sx + sy * sy) / 12.0;
        prop_assert!(((mp.ixx - exp_ixx).abs() / exp_ixx) < 1e-8);
        prop_assert!(((mp.iyy - exp_iyy).abs() / exp_iyy) < 1e-8);
        prop_assert!(((mp.izz - exp_izz).abs() / exp_izz) < 1e-8);
        prop_assert!(mp.ixy.abs() < 1e-6 * exp_ixx.max(1.0));
    }

    #[test]
    fn prop_degenerate_features_never_panic(
        r in -5.0f64..20.0,
        d in -5.0f64..20.0,
        cb_r in -5.0f64..20.0,
        cb_d in -5.0f64..20.0,
    ) {
        let base = make_box(20.0, 20.0, 10.0, false);
        let spec = HoleSpec {
            origin: Vec3(10.0, 10.0, 10.0),
            direction: Vec3(0.0, 0.0, -1.0),
            radius: r,
            depth: Some(d),
            head: HoleHead::Counterbore { radius: cb_r, depth: cb_d },
            segments: 16,
        };
        let _ = hole_analytical_volume(&spec, 10.0);
        if r > 0.5 && r < 4.0 && d > 2.0 && d < 9.0 && cb_r > r + 0.5 && cb_r < 6.0 && cb_d > 0.5 && cb_d < d - 0.5 {
            let res = hole_mesh(&base, &spec);
            prop_assert!(res.is_ok());
        } else if r <= 0.0 || d <= 0.0 || cb_r <= r || cb_d <= 0.0 || cb_d >= d {
            prop_assert!(hole_mesh(&base, &spec).is_err());
        }
    }
}

// =============================================================================
// 10. Pass 4 Unit Tests: Spreadsheet/VarSet, DXF->3D, Helix/Thread/Draft/Pocket/Groove/Rib,
//     glTF/GLB/3MF, Multi-Surface & Multi-Shell STEP
// =============================================================================

#[test]
fn spreadsheet_varset_units_and_cycle_detection() {
    let mut sheet = Spreadsheet::new("Params");
    sheet
        .set_cell("B1", "2 in", Some("length"))
        .set_cell("B2", "1.5 cm", Some("width"))
        .set_cell("B3", "=length * 2 + 5 mm", Some("total_len"))
        .set_cell(
            "B4",
            "=sin(30 deg) * 20 + cos(60 deg) * 20",
            Some("trig_val"),
        )
        .set_cell("B5", "=min(max(sqrt(16), 3), 10) + pi * 0", Some("clamped"));

    let resolved = sheet.resolve(&BTreeMap::new()).unwrap();
    assert!((resolved["length"] - 50.8).abs() < 1e-9);
    assert!((resolved["width"] - 15.0).abs() < 1e-9);
    assert!((resolved["total_len"] - 106.6).abs() < 1e-9);
    assert!((resolved["trig_val"] - 20.0).abs() < 1e-9);
    assert!((resolved["clamped"] - 4.0).abs() < 1e-9);

    // Qualified <<Params>>.length syntax and VarSet cross-reference
    let mut vs = VarSet::new("Housing");
    vs.set("wall", "0.004 m")
        .set("inner_len", "<<Params>>.length - 2 * Housing.wall");

    let mut doc = Document::new("expr_test");
    doc.add_spreadsheet(sheet).unwrap();
    doc.add_varset(vs).unwrap();
    let p = doc.resolve_parameters().unwrap();
    assert!((p["Housing.wall"] - 4.0).abs() < 1e-9);
    assert!((p["inner_len"] - 42.8).abs() < 1e-9);

    // Cycle A -> B -> A must return CycleDetected
    let mut cyc = Spreadsheet::new("Cycle");
    cyc.set_cell("A1", "=B1 + 1", Some("a"))
        .set_cell("B1", "=A1 + 1", Some("b"));
    let err = cyc.resolve(&BTreeMap::new()).unwrap_err();
    assert!(matches!(err, CadError::CycleDetected(_)), "got {err:?}");
}

#[test]
fn spreadsheet_drives_sketch_pad_hole_pattern_and_incremental_recompute() {
    let mut sheet = Spreadsheet::new("Sheet");
    sheet
        .set_cell("B1", "40 mm", Some("length"))
        .set_cell("B2", "2 cm", Some("width"))
        .set_cell("B3", "10 mm", Some("depth"))
        .set_cell("B4", "8 mm", Some("hole_dia"))
        .set_cell("B5", "3", Some("boss_count"));

    let mut sk = Sketch2D::new();
    sk.add_point("p0", 0.0, 0.0)
        .add_point("p1", 10.0, 0.2)
        .add_point("p2", 10.2, 8.0)
        .add_point("p3", -0.2, 8.2)
        .add_rectangle("r0", "p0", "p1", "p2", "p3")
        .add_constraint(Constraint2D::Fixed {
            point: "p0".into(),
            x: 0.0,
            y: 0.0,
        })
        .add_constraint(Constraint2D::HorizontalDistance {
            p1: "p0".into(),
            p2: "p1".into(),
            value: 10.0,
        })
        .add_constraint(Constraint2D::VerticalDistance {
            p1: "p1".into(),
            p2: "p2".into(),
            value: 8.0,
        })
        .add_expression("hdist.p0.p1", "Sheet.length")
        .add_expression("vdist.p1.p2", "Sheet.width");
    sk.profile = vec!["p0".into(), "p1".into(), "p2".into(), "p3".into()];

    let mut doc = Document::new("parametric_bracket");
    doc.add_spreadsheet(sheet).unwrap();
    doc.add_feature("sk", FeatureOp::Sketch { sketch: sk })
        .unwrap();
    doc.add_feature(
        "plate",
        FeatureOp::Pad {
            sketch: Some("sk".into()),
            profile: None,
            height: "Sheet.depth".into(),
            symmetric: false,
            draft_angle_deg: 0.0.into(),
        },
    )
    .unwrap();
    doc.add_feature(
        "drilled",
        FeatureOp::Hole {
            input: "plate".into(),
            origin: ["length / 2".into(), "width / 2".into(), "depth".into()],
            direction: [0.0.into(), 0.0.into(), (-1.0).into()],
            radius: 0.0.into(),
            diameter: Some("hole_dia".into()),
            depth: None,
            head: HoleHead::Simple,
            segments: 32,
        },
    )
    .unwrap();
    doc.add_feature(
        "boss",
        FeatureOp::Box {
            sx: 4.0.into(),
            sy: 4.0.into(),
            sz: 5.0.into(),
            center: false,
        },
    )
    .unwrap();
    doc.add_feature(
        "boss_row",
        FeatureOp::LinearPattern {
            input: "boss".into(),
            direction: [1.0.into(), 0.0.into(), 0.0.into()],
            spacing: 10.0.into(),
            count: "boss_count".into(),
            fuse: false,
        },
    )
    .unwrap();
    doc.add_feature(
        "out",
        FeatureOp::Compound {
            inputs: vec!["drilled".into(), "boss_row".into()],
        },
    )
    .unwrap();
    doc.set_output("out");

    let rep1 = doc.recompute().unwrap();
    assert_eq!(rep1.evaluated_nodes.len(), 6);
    let m1 = analyze_mesh(doc.output_mesh().unwrap());
    let exp_v1 = (40.0 * 20.0 * 10.0 - PI * 16.0 * 10.0) + 3.0 * (4.0 * 4.0 * 5.0);
    assert!(m1.watertight);
    assert!(
        (m1.volume - exp_v1).abs() / exp_v1 < 1e-3,
        "v1={} exp={}",
        m1.volume,
        exp_v1
    );

    // Mutate only B5 (boss_count = 5) -> sk, plate, drilled, boss MUST be skipped!
    doc.set_spreadsheet_cell("Sheet", "B5", "5").unwrap();
    let rep2 = doc.recompute().unwrap();
    assert!(rep2.skipped_nodes.contains(&"sk".to_string()));
    assert!(rep2.skipped_nodes.contains(&"plate".to_string()));
    assert!(rep2.skipped_nodes.contains(&"drilled".to_string()));
    assert_eq!(rep2.evaluated_nodes, vec!["boss_row", "out"]);
    let m2 = analyze_mesh(doc.output_mesh().unwrap());
    assert!((m2.volume - (m1.volume + 2.0 * 80.0)).abs() < 1e-6);
}

#[test]
fn dxf_r12_and_r2000_import_to_sketch_pad_and_revolve() {
    // R12 DXF: 40x20 rectangle made of 4 LINEs + r=4 CIRCLE center hole
    let dxf_r12 = "\
0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n0\nENDSEC\n\
0\nSECTION\n2\nENTITIES\n\
0\nLINE\n8\nOUTER\n10\n0.0\n20\n0.0\n11\n40.0\n21\n0.0\n\
0\nLINE\n8\nOUTER\n10\n40.0\n20\n0.0\n11\n40.0\n21\n20.0\n\
0\nLINE\n8\nOUTER\n10\n40.0\n20\n20.0\n11\n0.0\n21\n20.0\n\
0\nLINE\n8\nOUTER\n10\n0.0\n20\n20.0\n11\n0.0\n21\n0.0\n\
0\nCIRCLE\n8\nHOLE\n10\n20.0\n20\n10.0\n40\n4.0\n\
0\nENDSEC\n0\nEOF\n";

    let opts = DxfImportOptions {
        curve_segments: 48,
        ..DxfImportOptions::default()
    };
    let (solid, dxf_doc) = dxf_to_pad(dxf_r12, 5.0, false, &opts).unwrap();
    assert_eq!(dxf_doc.acad_version, "AC1009");
    assert_eq!(dxf_doc.profiles.len(), 1);
    assert_eq!(dxf_doc.profiles[0].holes.len(), 1);
    let m = analyze_mesh(&solid);
    let exp_vol = (40.0 * 20.0 - PI * 16.0) * 5.0;
    assert!(m.watertight);
    assert_eq!(m.euler_characteristic, 0);
    assert!(
        (m.volume - exp_vol).abs() < 2.0,
        "vol={} exp={}",
        m.volume,
        exp_vol
    );

    let sk = dxf_to_sketch(&dxf_doc).unwrap();
    assert_eq!(sk.profile.len(), 4);
    assert_eq!(sk.circles.len(), 1);

    // R2000 LWPOLYLINE (off-axis square 10..14 x 0..6) -> 360-deg Revolve around Z
    let dxf_r2000 = "\
0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1015\n0\nENDSEC\n\
0\nSECTION\n2\nENTITIES\n\
0\nLWPOLYLINE\n8\nPROFILE\n90\n4\n70\n1\n\
10\n10.0\n20\n0.0\n\
10\n14.0\n20\n0.0\n\
10\n14.0\n20\n6.0\n\
10\n10.0\n20\n6.0\n\
0\nENDSEC\n0\nEOF\n";
    let (rev_solid, rev_doc) = dxf_to_revolve(dxf_r2000, RevolveAxis::Z, 360.0, 48, &opts).unwrap();
    assert_eq!(rev_doc.acad_version, "AC1015");
    let mr = analyze_mesh(&rev_solid);
    let exp_rev = PI * (14.0 * 14.0 - 10.0 * 10.0) * 6.0;
    assert!(mr.watertight);
    assert_eq!(mr.euler_characteristic, 0);
    assert!((mr.volume - exp_rev).abs() / exp_rev < 0.01);
}

#[test]
fn helix_thread_draft_pocket_groove_rib_analytical_volumes() {
    // 1. Helix coil spring
    let wire_r = 1.0;
    let wire_poly: Vec<Vec2> = (0..24)
        .map(|i| {
            let a = 2.0 * PI * (i as f64) / 24.0;
            Vec2(wire_r * a.cos(), wire_r * a.sin())
        })
        .collect();
    let hspec = HelixSpec {
        radius: 10.0,
        pitch: 6.0,
        height: 18.0,
        left_handed: false,
        taper_angle_deg: 0.0,
        segments_per_turn: 48,
    };
    let spring = helix_sweep(&wire_poly, &hspec).unwrap();
    let ms = analyze_mesh(&spring);
    let exp_spring = PI * wire_r * wire_r * helix_arc_length(&hspec).unwrap();
    assert!(ms.watertight);
    assert_eq!(ms.euler_characteristic, 2);
    assert!(
        (ms.volume - exp_spring).abs() / exp_spring < 0.02,
        "vol={} exp={}",
        ms.volume,
        exp_spring
    );

    // 2. ISO M10x1.5 metric thread
    let tspec = ThreadSpec {
        nominal_diameter: 10.0,
        pitch: 1.5,
        length: 12.0,
        internal: false,
        left_handed: false,
        segments_per_turn: 48,
        axial_steps_per_pitch: 12,
    };
    let bolt = make_iso_metric_thread(&tspec).unwrap();
    let mt = analyze_mesh(&bolt);
    let exp_thread = iso_metric_thread_analytical_volume(&tspec).unwrap();
    assert!(mt.watertight);
    assert_eq!(mt.euler_characteristic, 2);
    assert!(
        (mt.volume - exp_thread).abs() / exp_thread < 0.015,
        "vol={} exp={}",
        mt.volume,
        exp_thread
    );

    // 3. Draft tapered pad
    let rect = vec![
        Vec2(0.0, 0.0),
        Vec2(30.0, 0.0),
        Vec2(30.0, 20.0),
        Vec2(0.0, 20.0),
    ];
    let tapered = pad_polygon_draft(&rect, 12.0, 5.0, false).unwrap();
    let md = analyze_mesh(&tapered);
    let exp_draft = draft_box_analytical_volume(30.0, 20.0, 12.0, 5.0);
    assert!(md.watertight);
    assert_eq!(md.euler_characteristic, 2);
    assert!((md.volume - exp_draft).abs() < 1e-4);

    // 4. Pocket + Rib
    let block = make_box(40.0, 30.0, 12.0, false);
    let cavity = vec![
        Vec2(10.0, 5.0),
        Vec2(30.0, 5.0),
        Vec2(30.0, 25.0),
        Vec2(10.0, 25.0),
    ];
    let pocketed = pocket_mesh(&block, &cavity, Some(6.0), None, 0.0).unwrap();
    let mp = analyze_mesh(&pocketed);
    assert!(mp.watertight);
    assert!((mp.volume - (40.0 * 30.0 * 12.0 - 20.0 * 20.0 * 6.0)).abs() < 1e-3);

    let rib_tri = vec![Vec2(0.0, 11.0), Vec2(10.0, 11.0), Vec2(0.0, 21.0)];
    let ribbed = rib_mesh(
        &pocketed,
        &rib_tri,
        4.0,
        Vec3(0.0, 15.0, 0.0),
        Vec3(1.0, 0.0, 0.0),
        Vec3(0.0, 0.0, 1.0),
    )
    .unwrap();
    let mrib = analyze_mesh(&ribbed);
    // Exposed rib above z=12 has base 9mm x height 9mm -> area 40.5 x thickness 4 = 162 mm^3
    assert!(mrib.watertight);
    assert!((mrib.volume - (mp.volume + 162.0)).abs() < 0.5);

    // 5. Groove (O-ring channel around cylinder)
    let shaft = make_cylinder(10.0, 20.0, 48);
    let groove_prof = vec![
        Vec2(8.0, 8.0),
        Vec2(11.0, 8.0),
        Vec2(11.0, 12.0),
        Vec2(8.0, 12.0),
    ];
    let grooved = groove_mesh(&shaft, &groove_prof, RevolveAxis::Z, 360.0, 48).unwrap();
    let mg = analyze_mesh(&grooved);
    let exp_grooved = PI * 100.0 * 20.0 - PI * (100.0 - 64.0) * 4.0;
    assert!(mg.watertight);
    assert!((mg.volume - exp_grooved).abs() / exp_grooved < 0.015);
}

#[test]
fn gltf_glb_and_3mf_roundtrip_conservation() {
    let orig = chamfer_box(20.0, 15.0, 10.0, 2.0, EdgeSelector::All, false).unwrap();

    // Binary GLB round-trip
    let glb_bytes = write_glb(&orig, "chamfer_part").unwrap();
    assert_eq!(&glb_bytes[0..4], b"glTF");
    let (from_glb, glb_rep) = read_glb(&glb_bytes).unwrap();
    assert!(glb_rep.valid);
    assert_eq!(glb_rep.format, "glb");
    assert_eq!(glb_rep.version, "2.0");
    assert_eq!(glb_rep.normal_count, glb_rep.vertex_count);
    let d_glb = diff_meshes(&orig, &from_glb, 1e-4);
    assert!(d_glb.within_tolerance && d_glb.metrics_b.watertight);

    // ASCII glTF 2.0 round-trip
    let gltf_str = write_gltf(&orig, "chamfer_part").unwrap();
    let (from_gltf, gltf_rep) = read_gltf(&gltf_str).unwrap();
    assert!(gltf_rep.valid);
    assert_eq!(gltf_rep.format, "gltf");
    let d_gltf = diff_meshes(&orig, &from_gltf, 1e-4);
    assert!(d_gltf.within_tolerance && d_gltf.metrics_b.watertight);

    // 3MF OPC ZIP round-trip
    let tmf_bytes = write_3mf_bytes(&orig, "chamfer_part").unwrap();
    let (from_3mf, tmf_sum) = read_3mf_bytes(&tmf_bytes).unwrap();
    assert_eq!(tmf_sum.unit, "millimeter");
    assert_eq!(tmf_sum.object_count, 1);
    let d_3mf = diff_meshes(&orig, &from_3mf, 1e-4);
    assert!(d_3mf.within_tolerance && d_3mf.metrics_b.watertight);
}

#[test]
fn step_conical_spherical_toroidal_bspline_and_deep_parens_guard() {
    // 1. Spherical surface with comments & scientific notation
    let sphere_step = "\
ISO-10303-21;\n\
HEADER;\n\
/* Sphere analytical STEP test */\n\
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));\n\
ENDSEC;\n\
DATA;\n\
#1=PRODUCT('SPHERE_PART','SPHERE_PART','',());\n\
#2=CARTESIAN_POINT('',(0.0E+00, 0.0E+00, 0.0E+00));\n\
#3=DIRECTION('',(0.0,0.0,1.0));\n\
#4=DIRECTION('',(1.0,0.0,0.0));\n\
#5=AXIS2_PLACEMENT_3D('',#2,#3,#4);\n\
#6=SPHERICAL_SURFACE('sphere',#5,1.0E+01);\n\
#7=ADVANCED_FACE('',(),#6,.T.);\n\
#8=CLOSED_SHELL('',(#7));\n\
#9=MANIFOLD_SOLID_BREP('sphere_solid',#8);\n\
ENDSEC;\n\
END-ISO-10303-21;\n";
    let (sp_mesh, sp_rep) = import_step_mesh_with_options(
        sphere_step,
        StepImportOptions {
            curve_segments: 48,
            ..StepImportOptions::default()
        },
    )
    .unwrap();
    assert!(sp_rep.valid);
    assert_eq!(sp_rep.surface_types.get("SPHERICAL_SURFACE"), Some(&1));
    let m_sp = analyze_mesh(&sp_mesh);
    let exp_sp = (4.0 / 3.0) * PI * 1000.0;
    assert!(m_sp.watertight && m_sp.euler_characteristic == 2);
    assert!((m_sp.volume - exp_sp).abs() / exp_sp < 0.015);

    // 2. Toroidal surface
    let torus_step = "\
ISO-10303-21;\nHEADER;\nFILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n\
#1=PRODUCT('TORUS_PART','TORUS_PART','',());\n\
#2=CARTESIAN_POINT('',(0.,0.,0.));\n\
#3=DIRECTION('',(0.,0.,1.));\n\
#4=DIRECTION('',(1.,0.,0.));\n\
#5=AXIS2_PLACEMENT_3D('',#2,#3,#4);\n\
#6=TOROIDAL_SURFACE('torus',#5,1.5E+01,4.0E+00);\n\
#7=ADVANCED_FACE('',(),#6,.T.);\n\
#8=CLOSED_SHELL('',(#7));\n\
#9=MANIFOLD_SOLID_BREP('torus_solid',#8);\n\
ENDSEC;\nEND-ISO-10303-21;\n";
    let (tor_mesh, tor_rep) = import_step_mesh_with_options(
        torus_step,
        StepImportOptions {
            curve_segments: 48,
            ..StepImportOptions::default()
        },
    )
    .unwrap();
    assert!(tor_rep.valid);
    let m_tor = analyze_mesh(&tor_mesh);
    let exp_tor = 2.0 * PI * PI * 15.0 * 16.0;
    assert!(m_tor.watertight && m_tor.euler_characteristic == 0);
    assert!((m_tor.volume - exp_tor).abs() / exp_tor < 0.02);

    // 3. Deeply nested parens must be rejected cleanly with StepError
    let mut deep = String::from("ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1=FOO(");
    for _ in 0..80 {
        deep.push('(');
    }
    deep.push('1');
    for _ in 0..80 {
        deep.push(')');
    }
    deep.push_str(");\nENDSEC;\nEND-ISO-10303-21;\n");
    let err = parse_and_validate_step(&deep).unwrap_err();
    assert!(
        err.to_string().contains("nesting depth"),
        "expected nesting depth error, got: {err}"
    );
}

// =============================================================================
// 11. Pass 4 Proptest Fuzzing: Expressions, DXF Importer, glTF/GLB, Multi-Shell STEP
// =============================================================================

proptest! {
    #[test]
    fn prop_expression_parser_never_panics_and_units_exact(
        raw in "[a-zA-Z0-9_+\\-*/^()., <>%=]{0,120}",
        val_in in 0.1f64..100.0,
        deg_ang in -360.0f64..360.0,
    ) {
        let mut params = BTreeMap::new();
        params.insert("x".to_string(), 10.0);
        params.insert("Sheet.len".to_string(), 25.0);
        let _ = eval_expression(&raw, &params);
        let _ = collect_expr_identifiers(&raw);

        // Exact unit conversion identities
        let mm = eval_expression(&format!("{val_in} in"), &params).unwrap();
        prop_assert!((mm - val_in * 25.4).abs() < 1e-9);
        let s = eval_expression(&format!("sin({deg_ang} deg)"), &params).unwrap();
        prop_assert!((s - deg_ang.to_radians().sin()).abs() < 1e-12);
    }

    #[test]
    fn prop_dxf_importer_never_panics_and_valid_rect_extrudes_exact(
        malformed in "[A-Z0-9.\\-\\n $]{0,200}",
        w in 2.0f64..80.0,
        h in 2.0f64..80.0,
        z in 1.0f64..40.0,
    ) {
        let opts = DxfImportOptions::default();
        let _ = import_dxf_2d(&malformed, &opts);

        let dxf = format!(
            "0\nSECTION\n2\nENTITIES\n0\nLWPOLYLINE\n8\n0\n90\n4\n70\n1\n\
             10\n0\n20\n0\n10\n{w}\n20\n0\n10\n{w}\n20\n{h}\n10\n0\n20\n{h}\n\
             0\nENDSEC\n0\nEOF\n"
        );
        let (mesh, _) = dxf_to_pad(&dxf, z, false, &opts).unwrap();
        let m = analyze_mesh(&mesh);
        prop_assert!(m.watertight);
        prop_assert_eq!(m.euler_characteristic, 2);
        prop_assert!(((m.volume - w * h * z).abs() / (w * h * z)) < 1e-6);
    }

    #[test]
    fn prop_gltf_glb_roundtrip_and_malformed_bytes_never_panic(
        sx in 1.0f64..50.0,
        sy in 1.0f64..50.0,
        sz in 1.0f64..50.0,
        junk in prop::collection::vec(any::<u8>(), 0..160),
    ) {
        let _ = read_glb(&junk);
        let _ = read_3mf_bytes(&junk);
        if let Ok(s) = std::str::from_utf8(&junk) {
            let _ = read_gltf(s);
        }

        let b = make_box(sx, sy, sz, false);
        let glb = write_glb(&b, "fuzz_box").unwrap();
        let (re, rep) = read_glb(&glb).unwrap();
        prop_assert!(rep.valid);
        let d = diff_meshes(&b, &re, 1e-3);
        prop_assert!(d.within_tolerance);
        prop_assert!(d.metrics_b.watertight);
    }

    #[test]
    fn prop_step_deep_parens_and_comments_never_panic(
        depth in 1usize..90,
        comment in "[a-zA-Z0-9 ,.;()#]{0,40}",
        sci_exp in -6i32..6,
    ) {
        let mut s = format!("ISO-10303-21;\nHEADER;\n/* {comment} */\nENDSEC;\nDATA;\n#1=TEST(");
        for _ in 0..depth {
            s.push('(');
        }
        s.push_str(&format!("1.5E{sci_exp:+03}"));
        for _ in 0..depth {
            s.push(')');
        }
        s.push_str(");\nENDSEC;\nEND-ISO-10303-21;\n");
        let res = parse_and_validate_step(&s);
        if depth + 1 > MAX_STEP_PAREN_DEPTH {
            prop_assert!(res.is_err());
        }
    }
}

// =============================================================================
// 12. Pass 5 Unit Tests: HLR Drawings, Sheet Metal Unfolding, 3D Slicer & Structural Sections
// =============================================================================

#[test]
fn hlr_stepped_block_and_through_hole_occlusion_exact() {
    // Stepped block: back tower (30x10x24 at y=[10,20]) + narrower front step (18x10x12 at x=[6,24], y=[0,10])
    let back = translate_mesh(make_box(30.0, 10.0, 24.0, false), 0.0, 10.0, 0.0);
    let front = translate_mesh(make_box(18.0, 10.0, 12.0, false), 6.0, 0.0, 0.0);
    let stepped = csg_union(&back, &front).unwrap();

    let opts = DrawingOptions {
        title: "STEPPED HLR TEST".to_string(),
        ..DrawingOptions::default()
    };
    let views = project_mesh_views(&stepped, &opts).unwrap();
    assert_eq!(views.len(), 4);
    let iso = views
        .iter()
        .find(|v| v.view == ProjectionView::Isometric)
        .unwrap();
    assert!(iso.visible_count >= 12);
    assert!(iso.hidden_count >= 3, "iso hidden={}", iso.hidden_count);

    let svg = export_drawing_svg(&stepped, &opts).unwrap();
    let svg_rep = validate_svg_drawing(&svg).unwrap();
    assert!(svg_rep.valid);
    assert!(svg_rep.has_iso_a4_title_block);
    assert!(svg_rep.hidden_lines >= 3);
    assert!(svg_rep.dimension_lines >= 8);

    let dxf = export_drawing_dxf(&stepped, &opts).unwrap();
    let dxf_rep = validate_dxf_r12(&dxf).unwrap();
    assert!(dxf_rep.valid);
    assert!(dxf_rep.has_iso_a4_title_block);
    assert_eq!(dxf_rep.visible_line_count, svg_rep.visible_lines);
    assert_eq!(dxf_rep.hidden_line_count, svg_rep.hidden_lines);

    // Through-hole plate: Front & Right views must reveal hidden cylindrical bore silhouettes
    let plate = make_box(40.0, 30.0, 10.0, false);
    let bore = translate_mesh(make_cylinder(6.0, 14.0, 24), 20.0, 15.0, -2.0);
    let holed = csg_cut(&plate, &bore).unwrap();
    let front_v = project_mesh_view(&holed, ProjectionView::Front, 20.0, true).unwrap();
    let right_v = project_mesh_view(&holed, ProjectionView::Right, 20.0, true).unwrap();
    assert!(
        front_v.hidden_count >= 2,
        "expected hidden bore silhouette in Front view, got {}",
        front_v.hidden_count
    );
    assert!(
        right_v.hidden_count >= 2,
        "expected hidden bore silhouette in Right view, got {}",
        right_v.hidden_count
    );

    // Toggling include_hidden_lines = false removes all hidden edges while keeping identical visible count
    let front_no_hid = project_mesh_view(&holed, ProjectionView::Front, 20.0, false).unwrap();
    assert_eq!(front_no_hid.hidden_count, 0);
    assert_eq!(front_no_hid.visible_count, front_v.visible_count);
}

#[test]
fn sheetmetal_l_u_z_brackets_and_four_wall_tray_exact() {
    // 1. Exact analytical bend allowance / OSSB / bend deduction check
    let ba = bend_allowance(90.0, 3.0, 2.0, 0.40).unwrap();
    let exp_ba = (PI * 0.5) * (3.0 + 0.40 * 2.0);
    assert!((ba - exp_ba).abs() < 1e-12);
    let ossb = outside_setback(90.0, 3.0, 2.0).unwrap();
    assert!((ossb - 5.0).abs() < 1e-12);
    let bd = bend_deduction(90.0, 3.0, 2.0, 0.40).unwrap();
    assert!((bd - (10.0 - exp_ba)).abs() < 1e-12);

    // 2. Z-bracket with chained +90 and -90 bends
    let z_part = SheetMetalPart {
        name: "z_bracket".to_string(),
        base: BaseWall {
            width: 40.0,
            length: 30.0,
            thickness: 1.5,
            default_bend_radius: Some(2.0),
            default_k_factor: 0.40,
        },
        flanges: vec![
            FlangeSpec {
                id: "riser".into(),
                parent: None,
                edge: WallEdge::PosX,
                length: 18.0,
                bend_angle_deg: 90.0,
                bend_radius: None,
                k_factor: None,
                relief_margin: 0.0,
                bend_segments: 24,
            },
            FlangeSpec {
                id: "top_tab".into(),
                parent: Some("riser".into()),
                edge: WallEdge::Tip,
                length: 22.0,
                bend_angle_deg: -90.0,
                bend_radius: None,
                k_factor: None,
                relief_margin: 0.0,
                bend_segments: 24,
            },
        ],
    };
    let z_res = build_sheet_metal(&z_part).unwrap();
    assert!(z_res.folded_watertight);
    assert_eq!(z_res.folded_euler, 2);
    let vol_rel = (z_res.folded_volume - z_res.analytical_folded_volume).abs()
        / z_res.analytical_folded_volume;
    assert!(vol_rel < 0.005, "z_bracket vol_rel={vol_rel}");
    let exp_z_ba = 2.0 * (PI * 0.5) * (2.0 + 0.40 * 1.5);
    assert!((z_res.flat_pattern.total_bend_allowance - exp_z_ba).abs() < 1e-9);
    assert!((z_res.flat_pattern.flat_width - (40.0 + 18.0 + 22.0 + exp_z_ba)).abs() < 1e-9);

    let dxf = export_flat_pattern_dxf(&z_res.flat_pattern).unwrap();
    let dxf_rep = validate_dxf_r12(&dxf).unwrap();
    assert!(dxf_rep.valid);
    assert!(dxf.contains("BEND_UP") && dxf.contains("BEND_DOWN"));
    let svg = export_flat_pattern_svg(&z_res.flat_pattern).unwrap();
    assert!(svg.contains("bend-up") && svg.contains("bend-down"));

    // 3. 4-wall tray with corner relief margins
    let tray = SheetMetalPart {
        name: "tray_4wall".to_string(),
        base: BaseWall {
            width: 70.0,
            length: 50.0,
            thickness: 2.0,
            default_bend_radius: Some(2.0),
            default_k_factor: 0.50,
        },
        flanges: vec![
            FlangeSpec {
                id: "n".into(),
                parent: None,
                edge: WallEdge::PosY,
                length: 12.0,
                bend_angle_deg: 90.0,
                bend_radius: None,
                k_factor: None,
                relief_margin: 4.0,
                bend_segments: 16,
            },
            FlangeSpec {
                id: "s".into(),
                parent: None,
                edge: WallEdge::NegY,
                length: 12.0,
                bend_angle_deg: 90.0,
                bend_radius: None,
                k_factor: None,
                relief_margin: 4.0,
                bend_segments: 16,
            },
            FlangeSpec {
                id: "e".into(),
                parent: None,
                edge: WallEdge::PosX,
                length: 12.0,
                bend_angle_deg: 90.0,
                bend_radius: None,
                k_factor: None,
                relief_margin: 4.0,
                bend_segments: 16,
            },
            FlangeSpec {
                id: "w".into(),
                parent: None,
                edge: WallEdge::NegX,
                length: 12.0,
                bend_angle_deg: 90.0,
                bend_radius: None,
                k_factor: None,
                relief_margin: 4.0,
                bend_segments: 16,
            },
        ],
    };
    let tray_res = build_sheet_metal(&tray).unwrap();
    assert!(tray_res.folded_watertight);
    assert_eq!(tray_res.folded_euler, 2);
    // At K=0.50, flat_area * thickness == exact analytical 3D folded volume
    let flat_vol = tray_res.flat_pattern.flat_area * 2.0;
    assert!((flat_vol - tray_res.analytical_folded_volume).abs() < 1e-4);
}

#[test]
fn slicer_plane_mesh_volume_convergence_and_gcode() {
    let box_mesh = make_box(20.0, 30.0, 10.0, false);
    let opts = SliceOptions {
        layer_height: 0.2,
        ..SliceOptions::default()
    };
    let res = slice_mesh(&box_mesh, &opts).unwrap();
    assert_eq!(res.layers.len(), 50);
    assert!((res.estimate.riemann_volume_mm3 - 6000.0).abs() < 1e-6);
    assert!((res.estimate.total_contour_length_mm - 5000.0).abs() < 1e-4);
    assert!(res.estimate.estimated_print_time_s > 0.0);
    assert!(res.estimate.filament_length_mm > 0.0);
    let g1 = generate_gcode(&res.layers, &res.estimate, &opts, None);
    let g2 = generate_gcode(&res.layers, &res.estimate, &opts, None);
    assert_eq!(g1, g2);
    assert!(g1.contains(";LAYER:49"));

    // Holed plate: every layer has 1 CCW outer loop + 1 CW hole loop
    let plate = make_box(40.0, 30.0, 10.0, false);
    let bore = translate_mesh(make_cylinder(6.0, 14.0, 48), 20.0, 15.0, -2.0);
    let holed = csg_cut(&plate, &bore).unwrap();
    let h_res = slice_mesh(
        &holed,
        &SliceOptions {
            layer_height: 0.5,
            ..SliceOptions::default()
        },
    )
    .unwrap();
    assert_eq!(h_res.layers.len(), 20);
    for l in &h_res.layers {
        assert_eq!(l.outer_loop_count, 1);
        assert_eq!(l.hole_loop_count, 1);
    }
    assert!(h_res.estimate.volume_convergence_rel_err < 0.005);

    // Coplanar vertex plane Z=0 and Z=10 must never panic
    let l0 = slice_mesh_at_z(&box_mesh, 0.0).unwrap();
    assert!(l0.area.is_finite());
    let l10 = slice_mesh_at_z(&box_mesh, 10.0).unwrap();
    assert_eq!(l10.contours.len(), 0);
}

#[test]
fn section_structural_properties_rect_pipe_ibeam_lbeam() {
    // 1. Rectangular beam 20x40x100
    let beam = make_box(20.0, 40.0, 100.0, false);
    let sp = analyze_mesh_section(&beam, &SectionPlane::Xy { z: 50.0 }).unwrap();
    assert!((sp.area - 800.0).abs() < 1e-6);
    assert!((sp.centroid[0] - 10.0).abs() < 1e-6);
    assert!((sp.centroid[1] - 20.0).abs() < 1e-6);
    assert!((sp.ix - (20.0 * 40.0_f64.powi(3) / 12.0)).abs() < 1e-4);
    assert!((sp.iy - (40.0 * 20.0_f64.powi(3) / 12.0)).abs() < 1e-4);
    assert!(sp.ixy.abs() < 1e-6);
    assert!((sp.polar_j - (sp.ix + sp.iy)).abs() < 1e-6);
    assert!((sp.section_modulus_x - (20.0 * 1600.0 / 6.0)).abs() < 1e-4);

    // 2. Hollow pipe D=40, d=24
    let outer = make_cylinder(20.0, 80.0, 64);
    let inner = translate_mesh(make_cylinder(12.0, 88.0, 64), 0.0, 0.0, -4.0);
    let pipe = csg_cut(&outer, &inner).unwrap();
    let pp = analyze_mesh_section(&pipe, &SectionPlane::Xy { z: 40.0 }).unwrap();
    let exp_j = (PI / 32.0) * (40.0_f64.powi(4) - 24.0_f64.powi(4));
    assert_eq!(pp.outer_loop_count, 1);
    assert_eq!(pp.hole_loop_count, 1);
    assert!((pp.polar_j - exp_j).abs() / exp_j < 0.006);

    // 3. I-beam B=40, H=60, tf=6, tw=4
    let ibeam_prof = vec![
        Vec2(-20.0, -30.0),
        Vec2(20.0, -30.0),
        Vec2(20.0, -24.0),
        Vec2(2.0, -24.0),
        Vec2(2.0, 24.0),
        Vec2(20.0, 24.0),
        Vec2(20.0, 30.0),
        Vec2(-20.0, 30.0),
        Vec2(-20.0, 24.0),
        Vec2(-2.0, 24.0),
        Vec2(-2.0, -24.0),
        Vec2(-20.0, -24.0),
    ];
    let ibeam = pad_polygon(&ibeam_prof, 100.0, false).unwrap();
    let ip = analyze_mesh_section(&ibeam, &SectionPlane::Xy { z: 50.0 }).unwrap();
    assert!((ip.area - 672.0).abs() < 1e-6);
    assert!((ip.ix - 388224.0).abs() < 1e-3);
    assert!((ip.iy - 64256.0).abs() < 1e-3);
    assert!((ip.section_modulus_x - 12940.8).abs() < 1e-3);
    let svg = export_section_svg(&ip, "I-BEAM").unwrap();
    assert!(svg.contains("<path class=\"section\""));

    // 4. Plane string parser
    assert_eq!(
        SectionPlane::parse_str("z=12.5").unwrap(),
        SectionPlane::Xy { z: 12.5 }
    );
    assert!(SectionPlane::parse_str("0,0,5:0,1,1").is_ok());
    assert!(SectionPlane::parse_str("bad_plane").is_err());
}

// =============================================================================
// 13. Pass 5 Proptest Fuzzing: HLR, Sheet Metal, Slicer/G-Code, Structural Sections
// =============================================================================

proptest! {
    #[test]
    fn prop_sheetmetal_l_bracket_unfolding_and_folded_volume_exact(
        w in 15.0f64..80.0,
        l in 15.0f64..80.0,
        t in 0.5f64..4.0,
        r in 0.5f64..8.0,
        flange_len in 8.0f64..50.0,
        angle in 15.0f64..150.0,
        k in 0.1f64..0.9,
    ) {
        let part = SheetMetalPart {
            name: "prop_l".into(),
            base: BaseWall {
                width: w,
                length: l,
                thickness: t,
                default_bend_radius: Some(r),
                default_k_factor: k,
            },
            flanges: vec![FlangeSpec {
                id: "f1".into(),
                parent: None,
                edge: WallEdge::PosX,
                length: flange_len,
                bend_angle_deg: angle,
                bend_radius: Some(r),
                k_factor: Some(k),
                relief_margin: 0.0,
                bend_segments: 24,
            }],
        };
        let res = build_sheet_metal(&part).unwrap();
        let exp_ba = angle.to_radians() * (r + k * t);
        prop_assert!(res.folded_watertight);
        prop_assert_eq!(res.folded_euler, 2);
        prop_assert!((res.flat_pattern.total_bend_allowance - exp_ba).abs() < 1e-9);
        prop_assert!((res.flat_pattern.flat_width - (w + exp_ba + flange_len)).abs() < 1e-8);
        prop_assert!((res.flat_pattern.flat_area - l * (w + exp_ba + flange_len)).abs() < 1e-6);
        let rel_vol = (res.folded_volume - res.analytical_folded_volume).abs()
            / res.analytical_folded_volume.max(1e-9);
        prop_assert!(rel_vol < 0.008, "rel_vol={}", rel_vol);
    }

    #[test]
    fn prop_slicer_box_riemann_volume_and_gcode_deterministic(
        sx in 4.0f64..60.0,
        sy in 4.0f64..60.0,
        sz in 2.0f64..30.0,
        lh in 0.25f64..2.0,
    ) {
        let m = make_box(sx, sy, sz, false);
        let opts = SliceOptions {
            layer_height: lh,
            ..SliceOptions::default()
        };
        let res = slice_mesh(&m, &opts).unwrap();
        let expected_vol = sx * sy * sz;
        prop_assert!((res.estimate.riemann_volume_mm3 - expected_vol).abs() / expected_vol < 1e-6);
        for l in &res.layers {
            prop_assert!((l.area - sx * sy).abs() < 1e-5);
            prop_assert!((l.contour_length - 2.0 * (sx + sy)).abs() < 1e-4);
        }
        let g1 = generate_gcode(&res.layers, &res.estimate, &opts, Some(3));
        let g2 = generate_gcode(&res.layers, &res.estimate, &opts, Some(3));
        prop_assert_eq!(g1, g2);
    }

    #[test]
    fn prop_section_rect_beam_analytical_moments_exact(
        b in 4.0f64..80.0,
        h in 4.0f64..80.0,
        len in 10.0f64..100.0,
        frac in 0.1f64..0.9,
    ) {
        let beam = make_box(b, h, len, false);
        let props = analyze_mesh_section(&beam, &SectionPlane::Xy { z: len * frac }).unwrap();
        let exp_a = b * h;
        let exp_ix = b * h * h * h / 12.0;
        let exp_iy = h * b * b * b / 12.0;
        prop_assert!((props.area - exp_a).abs() / exp_a < 1e-6);
        prop_assert!((props.ix - exp_ix).abs() / exp_ix < 1e-6);
        prop_assert!((props.iy - exp_iy).abs() / exp_iy < 1e-6);
        prop_assert!(props.ixy.abs() < 1e-5);
        prop_assert!((props.polar_j - (exp_ix + exp_iy)).abs() / (exp_ix + exp_iy) < 1e-6);
        prop_assert!((props.section_modulus_x - (b * h * h / 6.0)).abs() / (b * h * h / 6.0) < 1e-6);
    }

    #[test]
    fn prop_hlr_random_boxes_valid_and_deterministic(
        sx in 5.0f64..60.0,
        sy in 5.0f64..60.0,
        sz in 5.0f64..60.0,
    ) {
        let m = make_box(sx, sy, sz, false);
        let opts = DrawingOptions {
            title: "PROP_HLR".into(),
            ..DrawingOptions::default()
        };
        let svg1 = export_drawing_svg(&m, &opts).unwrap();
        let svg2 = export_drawing_svg(&m, &opts).unwrap();
        prop_assert_eq!(&svg1, &svg2);
        let rep = validate_svg_drawing(&svg1).unwrap();
        prop_assert!(rep.valid);
        prop_assert!(rep.has_iso_a4_title_block);
        prop_assert!(rep.visible_lines >= 12);
        prop_assert!(rep.hidden_lines >= 3);

        let dxf = export_drawing_dxf(&m, &opts).unwrap();
        let drep = validate_dxf_r12(&dxf).unwrap();
        prop_assert!(drep.valid);
        prop_assert!(drep.has_iso_a4_title_block);
        prop_assert_eq!(drep.visible_line_count, rep.visible_lines);
        prop_assert_eq!(drep.hidden_line_count, rep.hidden_lines);
    }

    #[test]
    fn prop_cam_profile_and_pocket_zero_gouge_and_deterministic(
        w in 25.0f64..120.0,
        h in 25.0f64..120.0,
        tool_d in 2.0f64..8.0,
        stepover_frac in 0.3f64..0.75,
        depth in 1.0f64..10.0,
        stepdown in 1.0f64..4.0,
    ) {
        let stepover = (tool_d * stepover_frac).max(0.5);
        let tool = CamToolParams {
            tool_diameter: tool_d,
            stepdown,
            stepover,
            feed_rate: 800.0,
            plunge_rate: 250.0,
            spindle_rpm: 12_000,
            safe_z: 10.0,
            retract_z: 2.0,
            ..CamToolParams::default()
        };
        let contour = vec![[0.0, 0.0], [w, 0.0], [w, h], [0.0, h]];
        let job = CamJobSpec {
            name: "prop_cam".into(),
            tool,
            operations: vec![
                CamOperation::Pocket {
                    name: "p".into(),
                    boundary: contour.clone(),
                    depth,
                    stepover: None,
                    finish_allowance: 0.0,
                },
                CamOperation::Profile {
                    name: "outer".into(),
                    contour,
                    depth,
                    side: ProfileSide::Outside,
                    tabs: Some(HoldingTabs { count: 4, width: 4.0, height: 1.0 }),
                    climb_milling: true,
                },
            ],
        };
        let r1 = generate_cam_toolpaths(&job).unwrap();
        let r2 = generate_cam_toolpaths(&job).unwrap();
        prop_assert_eq!(&r1.gcode, &r2.gcode);
        prop_assert!(r1.zero_gouge_verified, "max_gouge={}", r1.max_gouge_mm);
        prop_assert!(r1.max_gouge_mm <= 1e-3);
        prop_assert!(r1.estimated_time_s > 0.0);
        // Outside profile expected XY cut length = z_passes * 2*((w+tool_d)+(h+tool_d))
        let z_passes = (depth / stepdown).ceil().max(1.0);
        let exp_outer_cut = z_passes * 2.0 * ((w + tool_d) + (h + tool_d));
        let outer_op = &r1.operations[1];
        prop_assert!(
            (outer_op.cutting_distance_mm - exp_outer_cut).abs() < 1e-3,
            "got {} exp {}",
            outer_op.cutting_distance_mm,
            exp_outer_cut
        );
    }

    #[test]
    fn prop_beam_stress_all_four_cases_exact(
        b in 6.0f64..50.0,
        h in 6.0f64..50.0,
        len in 60.0f64..400.0,
        load in 10.0f64..2000.0,
        axial in -500.0f64..500.0,
        case_idx in 0usize..4,
    ) {
        let beam = make_box(b, h, len, false);
        let mat = material_by_name("Al_6061_T6").unwrap();
        let support = match case_idx {
            0 => BeamSupportCase::CantileverTipLoad,
            1 => BeamSupportCase::CantileverUdl,
            2 => BeamSupportCase::SimplySupportedMidpoint,
            _ => BeamSupportCase::SimplySupportedUdl,
        };
        let load_val = if matches!(support, BeamSupportCase::CantileverUdl | BeamSupportCase::SimplySupportedUdl) {
            load / len
        } else {
            load
        };
        let rep = analyze_mesh_beam_stress(
            &beam,
            &SectionPlane::Xy { z: 0.5 * len },
            &mat,
            &BeamLoadSpec {
                support,
                span_length_mm: None,
                load_value: load_val,
                axial_load_n: axial,
                bending_axis: BendingAxis::X,
                required_safety_factor: 1.5,
            },
        )
        .unwrap();

        let ix = b * h * h * h / 12.0;
        let sx = b * h * h / 6.0;
        let ei = mat.youngs_modulus_mpa * ix;
        let (exp_m, exp_d) = match support {
            BeamSupportCase::CantileverTipLoad => (load_val * len, load_val * len.powi(3) / (3.0 * ei)),
            BeamSupportCase::CantileverUdl => (0.5 * load_val * len.powi(2), load_val * len.powi(4) / (8.0 * ei)),
            BeamSupportCase::SimplySupportedMidpoint => (0.25 * load_val * len, load_val * len.powi(3) / (48.0 * ei)),
            BeamSupportCase::SimplySupportedUdl => (load_val * len.powi(2) / 8.0, 5.0 * load_val * len.powi(4) / (384.0 * ei)),
        };
        let exp_sb = exp_m / sx;
        let exp_sa = axial / (b * h);
        let exp_smax = exp_sb + exp_sa.abs();
        let exp_sf = mat.yield_strength_mpa / exp_smax;

        prop_assert!((rep.max_bending_moment_n_mm - exp_m).abs() / exp_m.max(1e-9) < 1e-6);
        prop_assert!((rep.max_bending_stress_mpa - exp_sb).abs() / exp_sb.max(1e-9) < 1e-6);
        prop_assert!((rep.axial_stress_mpa - exp_sa).abs() < 1e-6);
        prop_assert!((rep.max_combined_stress_mpa - exp_smax).abs() / exp_smax.max(1e-9) < 1e-6);
        prop_assert!((rep.max_deflection_mm - exp_d).abs() / exp_d.max(1e-9) < 1e-6);
        prop_assert!((rep.safety_factor_yield - exp_sf).abs() / exp_sf.max(1e-9) < 1e-6);
    }

    #[test]
    fn prop_assembly_bom_global_com_and_explode_exact(
        s1 in 10.0f64..40.0,
        s2 in 10.0f64..40.0,
        gap in 2.0f64..30.0,
        explode_factor in 0.2f64..2.0,
    ) {
        let mut asm = Assembly::new("prop_bom");
        asm.add_part_with_meta(
            "p1",
            make_box(s1, s1, s1, false),
            true,
            Transform3D::identity(),
            "Al_6061_T6".into(),
            2.70,
            1,
            None,
        )
        .unwrap();
        asm.add_part_with_meta(
            "p2",
            make_box(s2, s2, s2, false),
            false,
            Transform3D::identity(),
            "Steel_1018".into(),
            7.87,
            1,
            None,
        )
        .unwrap();
        asm.add_mate(Mate::Rigid {
            part_a: "p1".into(),
            part_b: "p2".into(),
            offset: [s1 + gap, 0.0, 0.0],
            rotation_deg: [0.0, 0.0, 0.0],
        })
        .unwrap();

        let (exploded, bom) = asm.explode(1e-4, explode_factor).unwrap();
        let m1 = s1.powi(3) * 2.70 * 1e-3;
        let m2 = s2.powi(3) * 7.87 * 1e-3;
        let m_tot = m1 + m2;
        let exp_com_x = (m1 * (0.5 * s1) + m2 * (s1 + gap + 0.5 * s2)) / m_tot;
        prop_assert!((bom.total_mass_g - m_tot).abs() / m_tot < 1e-6);
        prop_assert!((bom.global_center_of_mass[0] - exp_com_x).abs() < 1e-5);
        prop_assert!(!bom.has_interference);
        let exp_m = analyze_mesh(&exploded.combined_mesh);
        prop_assert!(
            (exp_m.bbox_max[0] - exp_m.bbox_min[0]) > (bom.assembly_bbox_max[0] - bom.assembly_bbox_min[0])
        );
    }

    #[test]
    fn prop_loop_subdivision_and_qem_preserve_watertight_manifold(
        sx in 6.0f64..40.0,
        sy in 6.0f64..40.0,
        sz in 6.0f64..40.0,
    ) {
        let bx = make_box(sx, sy, sz, true);
        let (s1, r1) = subdivide_loop(&bx, 1).unwrap();
        prop_assert!(r1.watertight);
        prop_assert_eq!(r1.euler_characteristic, 2);
        prop_assert_eq!(r1.after_triangles, 48);

        let (s2, r2) = subdivide_loop(&bx, 2).unwrap();
        prop_assert!(r2.watertight);
        prop_assert_eq!(r2.euler_characteristic, 2);
        prop_assert_eq!(r2.after_triangles, 192);
        prop_assert_eq!(s1.triangles.len(), 48);

        let (_, dr) = decimate_mesh_qem(&s2, 0.5).unwrap();
        prop_assert!(dr.watertight);
        prop_assert_eq!(dr.euler_characteristic, 2);
        prop_assert!(dr.after_triangles < r2.after_triangles);
    }
}

// =============================================================================
// 11. Pass 6 Unit Tests: CNC 2.5D CAM, Beam Stress, Assembly BOM/Explode, Mesh Ops
// =============================================================================

#[test]
fn cam_25d_profile_tabs_pocket_and_peck_drill_exact() {
    let spec = CamJobSpec {
        name: "unit_cam_part".into(),
        tool: CamToolParams {
            tool_diameter: 6.0,
            stepdown: 2.0,
            stepover: 2.5,
            feed_rate: 800.0,
            plunge_rate: 240.0,
            spindle_rpm: 12_000,
            safe_z: 10.0,
            retract_z: 2.0,
            ..CamToolParams::default()
        },
        operations: vec![
            CamOperation::Drill {
                name: "spot".into(),
                holes: vec![[10.0, 10.0], [50.0, 10.0]],
                depth: 3.0,
                peck_depth: None,
                retract_z: None,
            },
            CamOperation::Drill {
                name: "peck".into(),
                holes: vec![[10.0, 30.0], [50.0, 30.0]],
                depth: 9.0,
                peck_depth: Some(3.0),
                retract_z: None,
            },
            CamOperation::Pocket {
                name: "cavity".into(),
                boundary: vec![[15.0, 10.0], [45.0, 10.0], [45.0, 30.0], [15.0, 30.0]],
                depth: 4.0,
                stepover: None,
                finish_allowance: 0.0,
            },
            CamOperation::Profile {
                name: "cutout".into(),
                contour: vec![[0.0, 0.0], [60.0, 0.0], [60.0, 40.0], [0.0, 40.0]],
                depth: 6.0,
                side: ProfileSide::Outside,
                tabs: Some(HoldingTabs {
                    count: 4,
                    width: 6.0,
                    height: 2.0,
                }),
                climb_milling: true,
            },
        ],
    };

    let res = generate_cam_toolpaths(&spec).unwrap();
    assert!(res.zero_gouge_verified);
    assert!(res.max_gouge_mm <= 1e-6);
    assert_eq!(res.total_drill_holes, 4);
    assert_eq!(res.total_tab_count, 4);
    assert!(res.gcode.contains("G81 "));
    assert!(res.gcode.contains("G83 "));
    assert!(res.gcode.contains("Q3.0000"));
    assert!(res.gcode.contains("G80"));
    assert!(res.estimated_time_s > 0.0);

    let svg = export_cam_svg(&spec, &res).unwrap();
    assert!(svg.contains("<svg") && svg.contains("id=\"tabs\"") && svg.contains("id=\"drills\""));
}

#[test]
fn beam_stress_builtin_materials_and_all_support_cases() {
    let mats = builtin_materials();
    assert_eq!(mats.len(), 7);
    let beam = make_box(20.0, 40.0, 200.0, false);
    let al = material_by_name("Al_6061_T6").unwrap();
    let rep = analyze_mesh_beam_stress(
        &beam,
        &SectionPlane::Xy { z: 100.0 },
        &al,
        &BeamLoadSpec {
            support: BeamSupportCase::CantileverTipLoad,
            span_length_mm: None,
            load_value: 1000.0,
            axial_load_n: 0.0,
            bending_axis: BendingAxis::X,
            required_safety_factor: 1.5,
        },
    )
    .unwrap();
    assert!((rep.max_bending_moment_n_mm - 200_000.0).abs() < 1e-6);
    assert!((rep.max_bending_stress_mpa - 37.5).abs() < 1e-6);
    assert!((rep.safety_factor_yield - 7.36).abs() < 1e-6);
    assert!(rep.passes_yield);
}

#[test]
fn assembly_bom_and_exploded_glb_svg_roundtrip() {
    let mut asm = Assembly::new("unit_bom_asm");
    asm.add_part_with_meta(
        "base",
        make_box(40.0, 40.0, 10.0, false),
        true,
        Transform3D::identity(),
        "Al_6061_T6".into(),
        2.70,
        1,
        Some("BASE-01".into()),
    )
    .unwrap();
    asm.add_part_with_meta(
        "pin_a",
        make_cylinder(4.0, 20.0, 24),
        false,
        Transform3D::identity(),
        "Steel_4140".into(),
        7.85,
        1,
        Some("PIN-M8".into()),
    )
    .unwrap();
    asm.add_part_with_meta(
        "pin_b",
        make_cylinder(4.0, 20.0, 24),
        false,
        Transform3D::identity(),
        "Steel_4140".into(),
        7.85,
        1,
        Some("PIN-M8".into()),
    )
    .unwrap();
    asm.add_mate(Mate::Rigid {
        part_a: "base".into(),
        part_b: "pin_a".into(),
        offset: [10.0, 20.0, 10.0],
        rotation_deg: [0.0, 0.0, 0.0],
    })
    .unwrap();
    asm.add_mate(Mate::Rigid {
        part_a: "base".into(),
        part_b: "pin_b".into(),
        offset: [30.0, 20.0, 10.0],
        rotation_deg: [0.0, 0.0, 0.0],
    })
    .unwrap();

    let (exp, bom) = asm.explode(1e-4, 0.8).unwrap();
    assert_eq!(bom.unique_part_count, 2);
    assert_eq!(bom.total_part_instances, 3);
    assert!(!bom.has_interference);
    assert!(export_bom_csv(&bom).contains("PIN-M8"));
    assert!(export_bom_markdown(&bom).contains("# Bill of Materials"));
    assert!(export_bom_json(&bom)
        .unwrap()
        .contains("global_center_of_mass"));

    let glb = export_exploded_glb(&exp).unwrap();
    let (mesh, rep) = read_glb(&glb).unwrap();
    assert!(rep.valid);
    assert_eq!(mesh.triangles.len(), exp.combined_mesh.triangles.len());
    let svg = export_exploded_svg(&exp, &bom).unwrap();
    assert!(svg.contains("EXPLODED VIEW:") && svg.contains("explosion-leaders"));
}

#[test]
fn mesh_subdivision_and_decimation_algorithms() {
    let cube = make_box(20.0, 20.0, 20.0, true);
    let (sub2, srep) = subdivide_loop(&cube, 2).unwrap();
    assert_eq!(srep.after_triangles, 192);
    assert!(srep.watertight);
    assert_eq!(srep.euler_characteristic, 2);

    let sphere = make_sphere(20.0, 20, 14).unwrap();
    let (_, qrep) = decimate_mesh_qem(&sphere, 0.5).unwrap();
    assert!(qrep.watertight);
    assert_eq!(qrep.euler_characteristic, 2);
    assert!(qrep.reduction_ratio >= 0.35);
    assert!(qrep.volume_rel_err < 0.05);

    let (_, crep) = decimate_mesh_clustering(&sphere, 4.5).unwrap();
    assert!(
        crep.reduction_ratio > 0.2,
        "clustering reduction={}",
        crep.reduction_ratio
    );
    assert!(crep.bbox_max_err <= 4.5 + 1e-6);
    assert!(sub2.triangles.len() == 192);
}

// ============================================================================
// Pass 7: Kinematics (4-bar, Slider-Crank, Gear Train, FK/IK), ISO Standards,
//         GD&T Tolerance Stack-Up, ISO 286 Fits, and STEP AP242 PMI
// ============================================================================

#[test]
fn kinematics_fourbar_slider_crank_geartrain_and_6dof_fk_ik() {
    // 1. Grashof 4-bar crank-rocker
    let fb = FourBarLinkage {
        ground: 100.0,
        crank: 30.0,
        coupler: 80.0,
        rocker: 70.0,
        coupler_point: Some([40.0, 20.0]),
        assembly_mode: FourBarAssemblyMode::Open,
    };
    let cls = fb.classify().unwrap();
    assert_eq!(cls.grashof_class, GrashofClass::CrankRocker);
    assert!(cls.is_grashof && cls.crank_fully_rotatable);
    let sweep = fb.trace_coupler_curve(0.0, 360.0, 73, 10.0).unwrap();
    assert_eq!(sweep.valid_poses, 73);
    assert!(sweep.max_loop_residual < 1e-10);
    assert!(sweep.coupler_curve_length > 100.0);
    let ana_min = cls.analytical_min_transmission_deg.unwrap();
    assert!((sweep.min_transmission_angle_deg - ana_min).abs() < 0.25);

    // 2. Slider-crank exact TDC/BDC/velocity/acceleration vs finite difference
    let sc = SliderCrankMechanism {
        crank_radius: 40.0,
        rod_length: 140.0,
        offset: 10.0,
    };
    let st = sc.solve_state(47.0, 120.0, 0.0).unwrap();
    let eps = 1e-5;
    let st_p = sc.solve_state(47.0 + eps, 120.0, 0.0).unwrap();
    let st_m = sc.solve_state(47.0 - eps, 120.0, 0.0).unwrap();
    let d_rad = (2.0 * eps).to_radians();
    let fd_dx = (st_p.piston_position - st_m.piston_position) / d_rad;
    let fd_d2x = (st_p.dx_dtheta - st_m.dx_dtheta) / d_rad;
    assert!((st.dx_dtheta - fd_dx).abs() < 1e-6);
    assert!((st.d2x_dtheta2 - fd_d2x).abs() < 1e-5);

    // 3. Planetary gearbox Willis equation
    let plan = PlanetaryGearboxSpec {
        sun_teeth: 20,
        planet_teeth: 20,
        ring_teeth: 60,
        planet_count: 4,
        mode: PlanetaryMode::RingFixedSunInput,
        efficiency: 0.97,
        input_rpm: 1200.0,
        input_torque_nm: 5.0,
    };
    let prep = solve_planetary_gearbox(&plan).unwrap();
    assert!(prep.assembly_valid);
    assert!((prep.gear_ratio - 4.0).abs() < 1e-12);
    assert!((prep.output_rpm - 300.0).abs() < 1e-9);
    assert!((prep.output_torque_nm - 19.4).abs() < 1e-9);

    // 4. 6-DOF articulated industrial robot arm FK/IK pose round-trip & Jacobian verification
    let arm6 = KinematicChain {
        name: "industrial_6dof".into(),
        base_transform: Transform3D::identity(),
        joints: vec![
            KinematicJoint {
                name: "j1_base".into(),
                kind: JointKind::Revolute,
                a: 0.0,
                alpha_rad: std::f64::consts::FRAC_PI_2,
                d: 120.0,
                theta_offset_rad: 0.0,
                min_limit: -std::f64::consts::PI,
                max_limit: std::f64::consts::PI,
            },
            KinematicJoint {
                name: "j2_shoulder".into(),
                kind: JointKind::Revolute,
                a: 200.0,
                alpha_rad: 0.0,
                d: 0.0,
                theta_offset_rad: 0.0,
                min_limit: -std::f64::consts::PI,
                max_limit: std::f64::consts::PI,
            },
            KinematicJoint {
                name: "j3_elbow".into(),
                kind: JointKind::Revolute,
                a: 180.0,
                alpha_rad: 0.0,
                d: 0.0,
                theta_offset_rad: 0.0,
                min_limit: -std::f64::consts::PI,
                max_limit: std::f64::consts::PI,
            },
            KinematicJoint {
                name: "j4_wrist1".into(),
                kind: JointKind::Revolute,
                a: 0.0,
                alpha_rad: std::f64::consts::FRAC_PI_2,
                d: 60.0,
                theta_offset_rad: 0.0,
                min_limit: -std::f64::consts::PI,
                max_limit: std::f64::consts::PI,
            },
            KinematicJoint {
                name: "j5_wrist2".into(),
                kind: JointKind::Revolute,
                a: 0.0,
                alpha_rad: -std::f64::consts::FRAC_PI_2,
                d: 0.0,
                theta_offset_rad: 0.0,
                min_limit: -std::f64::consts::PI,
                max_limit: std::f64::consts::PI,
            },
            KinematicJoint {
                name: "j6_flange".into(),
                kind: JointKind::Revolute,
                a: 0.0,
                alpha_rad: 0.0,
                d: 50.0,
                theta_offset_rad: 0.0,
                min_limit: -std::f64::consts::PI,
                max_limit: std::f64::consts::PI,
            },
        ],
        tool_offset: Vec3(0.0, 0.0, 20.0),
    };
    let q_true = [0.4, 0.5, -0.7, 0.3, 0.6, -0.4];
    let fk_true = arm6.forward_kinematics(&q_true).unwrap();
    // Verify analytical Jacobian against finite differences
    let jac = arm6.geometric_jacobian(&q_true).unwrap();
    let dq = 1e-6;
    for i in 0..6 {
        let mut qp = q_true;
        let mut qm = q_true;
        qp[i] += dq;
        qm[i] -= dq;
        let fp = arm6.forward_kinematics(&qp).unwrap().end_effector_position;
        let fm = arm6.forward_kinematics(&qm).unwrap().end_effector_position;
        let fd_v = (fp - fm).scale(0.5 / dq);
        assert!((jac[i][0] - fd_v.0).abs() < 1e-4);
        assert!((jac[i][1] - fd_v.1).abs() < 1e-4);
        assert!((jac[i][2] - fd_v.2).abs() < 1e-4);
    }

    let ik = arm6
        .solve_ik_pose(&fk_true.end_effector_pose, None, &IkOptions::default())
        .unwrap();
    assert!(ik.converged && ik.reachable && ik.within_limits);
    assert!(ik.position_error < 1e-5);
    assert!(ik.orientation_error_rad < 1e-4);

    // Unreachable target detection
    let far = arm6
        .solve_ik_position(Vec3(5000.0, 0.0, 0.0), None, &IkOptions::default())
        .unwrap();
    assert!(!far.reachable && !far.workspace.within_max_reach);
}

#[test]
fn iso_standards_gears_fasteners_bearings_and_step_ap242() {
    let g1 = InvoluteGearSpec {
        module_mm: 2.0,
        teeth: 16,
        pressure_angle_deg: 20.0,
        face_width_mm: 10.0,
        helix_angle_deg: 0.0,
        profile_shift: 0.0,
        bore_diameter_mm: 10.0,
        backlash_mm: 0.05,
        flank_points: 6,
    };
    let g2 = InvoluteGearSpec {
        module_mm: 2.0,
        teeth: 32,
        pressure_angle_deg: 20.0,
        face_width_mm: 10.0,
        helix_angle_deg: 0.0,
        profile_shift: 0.0,
        bore_diameter_mm: 12.0,
        backlash_mm: 0.05,
        flank_points: 6,
    };
    let (pair_rep, m1, m2) = analyze_gear_mesh_pair(&g1, &g2).unwrap();
    assert!((pair_rep.center_distance_mm - 48.0).abs() < 1e-9);
    assert!(pair_rep.transverse_contact_ratio > 1.4);
    assert!(pair_rep.collision_free);
    assert!(pair_rep.mesh_valid);
    assert!(analyze_mesh(&m1).watertight && analyze_mesh(&m1).euler_characteristic == 0);
    assert!(analyze_mesh(&m2).watertight && analyze_mesh(&m2).euler_characteristic == 0);

    let (bolt, bmet) = make_iso4017_hex_bolt(&Iso4017HexBoltSpec {
        size: "M8".into(),
        length_mm: 30.0,
        tip_chamfer_mm: None,
        segments: 48,
    })
    .unwrap();
    let bm = analyze_mesh(&bolt);
    assert!(bm.watertight && bm.euler_characteristic == 2);
    assert!(((bm.volume - bmet.analytical_volume_mm3) / bmet.analytical_volume_mm3).abs() < 0.01);

    let (nut, nmet) = make_iso4032_hex_nut(&Iso4032HexNutSpec {
        size: "M8".into(),
        clearance_bore: false,
        segments: 48,
    })
    .unwrap();
    let nm = analyze_mesh(&nut);
    assert!(nm.watertight && nm.euler_characteristic == 0);
    assert!(((nm.volume - nmet.analytical_volume_mm3) / nmet.analytical_volume_mm3).abs() < 0.01);

    let (washer, wmet) = make_iso7089_washer(&Iso7089WasherSpec {
        size: "M8".into(),
        segments: 48,
    })
    .unwrap();
    let wm = analyze_mesh(&washer);
    assert!(wm.watertight && wm.euler_characteristic == 0);
    assert!(((wm.volume - wmet.analytical_volume_mm3) / wmet.analytical_volume_mm3).abs() < 0.01);

    let brg = make_din625_ball_bearing(&Din625BearingSpec {
        designation: "6204".into(),
        bore_diameter_mm: None,
        outer_diameter_mm: None,
        width_mm: None,
        ball_count: None,
        segments: 36,
    })
    .unwrap();
    assert!(brg.metrics.internal_collision_free);
    let cm = analyze_mesh(&brg.compound_mesh);
    assert!(cm.watertight);
    assert_eq!(cm.euler_characteristic, brg.metrics.expected_compound_euler);
    let step_brg = export_step_ap242(&brg.inner_ring, "DIN625_6204_INNER").unwrap();
    assert!(parse_and_validate_step(&step_brg).unwrap().valid);
}

#[test]
fn gdt_tolerance_stackup_iso286_fits_and_step_ap242_pmi_roundtrip() {
    // ISO 286 exact textbook values at Ø20 mm
    let fit_cl = calculate_iso286_fit(20.0, "H7/g6").unwrap();
    assert_eq!(fit_cl.fit_kind, Iso286FitKind::Clearance);
    assert!((fit_cl.min_clearance_um - 7.0).abs() < 1e-9);
    assert!((fit_cl.max_clearance_um - 41.0).abs() < 1e-9);

    let fit_tr = calculate_iso286_fit(20.0, "H7/k6").unwrap();
    assert_eq!(fit_tr.fit_kind, Iso286FitKind::Transition);
    assert!((fit_tr.min_clearance_um - (-15.0)).abs() < 1e-9);
    assert!((fit_tr.max_clearance_um - 19.0).abs() < 1e-9);

    let fit_in = calculate_iso286_fit(20.0, "H7/p6").unwrap();
    assert_eq!(fit_in.fit_kind, Iso286FitKind::Interference);
    assert!((fit_in.min_clearance_um - (-35.0)).abs() < 1e-9);
    assert!((fit_in.max_clearance_um - (-1.0)).abs() < 1e-9);
    assert!((fit_in.min_interference_um - 1.0).abs() < 1e-9);
    assert!((fit_in.max_interference_um - 35.0).abs() < 1e-9);

    // 1D Tolerance stack-up WC / RSS / Monte-Carlo N=10,000 + Cpk/Ppk
    let chain = ToleranceChainSpec {
        name: "housing_axial_gap".into(),
        contributors: vec![
            ToleranceContributor {
                name: "housing_pocket".into(),
                nominal: 50.0,
                upper_dev: 0.08,
                lower_dev: -0.08,
                sensitivity: 1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "bearing_width".into(),
                nominal: 14.0,
                upper_dev: 0.0,
                lower_dev: -0.12,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Uniform,
            },
            ToleranceContributor {
                name: "gear_hub".into(),
                nominal: 35.0,
                upper_dev: 0.05,
                lower_dev: -0.05,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
        ],
        spec_min: Some(0.5),
        spec_max: Some(1.6),
        monte_carlo_samples: 10_000,
        seed: 2026,
        ..ToleranceChainSpec::default()
    };
    let rep1 = analyze_tolerance_stack_1d(&chain).unwrap();
    let rep2 = analyze_tolerance_stack_1d(&chain).unwrap();
    assert_eq!(rep1, rep2); // exact determinism
    assert!(rep1.wc_min <= rep1.rss_min_3sigma);
    assert!(rep1.rss_max_3sigma <= rep1.wc_max);
    assert!((rep1.mc_mean - rep1.mean_sum).abs() < 0.01);
    assert!((rep1.mc_std_dev - rep1.rss_sigma).abs() < 0.01);
    assert!(rep1.cpk.unwrap() > 1.0 && rep1.ppk.unwrap() > 1.0);

    // STEP AP242 PMI export & semantic entity round-trip
    let solid = make_box(40.0, 20.0, 15.0, false);
    let pmi = vec![
        PmiAnnotation::Datum {
            label: "A".into(),
            description: "Primary mounting base".into(),
        },
        PmiAnnotation::LinearDimension {
            name: "BORE_DIA".into(),
            nominal_mm: 20.0,
            upper_tol_mm: 0.021,
            lower_tol_mm: 0.0,
            iso_fit: Some("H7/g6".into()),
        },
        PmiAnnotation::GeometricTolerance {
            name: "TOP_FLATNESS".into(),
            symbol: GdtSymbol::Flatness,
            tolerance_mm: 0.02,
            datums: vec![],
            material_condition: MaterialCondition::Rfs,
        },
        PmiAnnotation::GeometricTolerance {
            name: "BORE_POS".into(),
            symbol: GdtSymbol::Position,
            tolerance_mm: 0.05,
            datums: vec!["A".into()],
            material_condition: MaterialCondition::Mmc,
        },
    ];
    let rt = verify_step_pmi_roundtrip(&solid, "HOUSING_PMI", &pmi, 1e-4).unwrap();
    assert!(rt.geometry.conserved);
    assert!(rt.pmi_exact_match);
    assert_eq!(rt.pmi_extracted_count, 4);
}

proptest! {
    #[test]
    fn prop_fourbar_grashof_crank_rocker_closure(
        crank in 15.0f64..35.0,
        margin in 5.0f64..30.0,
        angle_deg in 0.0f64..360.0
    ) {
        // Construct guaranteed Grashof crank-rocker: s = crank, l = ground = crank + 50,
        // coupler + rocker > ground + crank
        let ground = crank + 50.0;
        let coupler = crank + 35.0 + margin * 0.5;
        let rocker = crank + 30.0 + margin * 0.5;
        let fb = FourBarLinkage {
            ground,
            crank,
            coupler,
            rocker,
            coupler_point: None,
            assembly_mode: FourBarAssemblyMode::Open,
        };
        let cls = fb.classify().unwrap();
        prop_assert_eq!(cls.grashof_class, GrashofClass::CrankRocker);
        let pose = fb.solve_pose(angle_deg, 10.0).unwrap();
        prop_assert!(pose.loop_residual < 1e-9);
        prop_assert!(pose.transmission_angle_deg > 0.0 && pose.transmission_angle_deg <= 90.0 + 1e-9);
    }

    #[test]
    fn prop_slider_crank_stroke_and_velocity(
        r in 10.0f64..60.0,
        ratio in 2.2f64..5.0,
        theta_deg in 0.0f64..360.0
    ) {
        let l = r * ratio;
        let sc = SliderCrankMechanism {
            crank_radius: r,
            rod_length: l,
            offset: 0.0,
        };
        let (_, _, stroke, _, _) = sc.stroke_metrics().unwrap();
        prop_assert!((stroke - 2.0 * r).abs() < 1e-9);
        let st = sc.solve_state(theta_deg, 50.0, 0.0).unwrap();
        prop_assert!(st.piston_position >= l - r - 1e-9 && st.piston_position <= l + r + 1e-9);
        let eps = 1e-4;
        let sp = sc.solve_state(theta_deg + eps, 50.0, 0.0).unwrap();
        let sm = sc.solve_state(theta_deg - eps, 50.0, 0.0).unwrap();
        let fd = (sp.piston_position - sm.piston_position) / (2.0 * eps).to_radians();
        prop_assert!((st.dx_dtheta - fd).abs() < 1e-4);
    }

    #[test]
    fn prop_3dof_arm_fk_ik_roundtrip(
        q1 in -1.8f64..1.8,
        q2 in -1.6f64..1.6,
        q3 in -1.6f64..1.6
    ) {
        let chain = KinematicChain {
            name: "rrr_3dof".into(),
            base_transform: Transform3D::identity(),
            joints: vec![
                KinematicJoint {
                    name: "j1".into(),
                    kind: JointKind::Revolute,
                    a: 100.0,
                    alpha_rad: 0.0,
                    d: 0.0,
                    theta_offset_rad: 0.0,
                    min_limit: -std::f64::consts::PI,
                    max_limit: std::f64::consts::PI,
                },
                KinematicJoint {
                    name: "j2".into(),
                    kind: JointKind::Revolute,
                    a: 80.0,
                    alpha_rad: 0.0,
                    d: 0.0,
                    theta_offset_rad: 0.0,
                    min_limit: -std::f64::consts::PI,
                    max_limit: std::f64::consts::PI,
                },
                KinematicJoint {
                    name: "j3".into(),
                    kind: JointKind::Revolute,
                    a: 50.0,
                    alpha_rad: 0.0,
                    d: 0.0,
                    theta_offset_rad: 0.0,
                    min_limit: -std::f64::consts::PI,
                    max_limit: std::f64::consts::PI,
                },
            ],
            tool_offset: Vec3::ZERO,
        };
        let target = chain.forward_kinematics(&[q1, q2, q3]).unwrap().end_effector_position;
        let opts = IkOptions {
            max_iterations: 120,
            pos_tolerance: 1e-4,
            ..IkOptions::default()
        };
        let sol = chain.solve_ik_position(target, None, &opts).unwrap();
        prop_assert!(sol.converged && sol.reachable && sol.within_limits);
        prop_assert!(sol.position_error < 1e-4);
    }

    #[test]
    fn prop_iso21771_spur_gear_watertight(
        module_mm in 1.0f64..5.0,
        teeth in 10u32..36,
        face_width_mm in 4.0f64..20.0
    ) {
        let spec = InvoluteGearSpec {
            module_mm,
            teeth,
            pressure_angle_deg: 20.0,
            face_width_mm,
            helix_angle_deg: 0.0,
            profile_shift: 0.0,
            bore_diameter_mm: 0.0,
            backlash_mm: 0.0,
            flank_points: 4,
        };
        let res = spec.build().unwrap();
        let m = analyze_mesh(&res.mesh);
        prop_assert!(m.watertight);
        prop_assert_eq!(m.euler_characteristic, 2);
        prop_assert!(m.volume > 0.0);
        prop_assert!((res.metrics.pitch_diameter_mm - module_mm * (teeth as f64)).abs() < 1e-9);
    }

    #[test]
    fn prop_tolerance_stack_and_iso286_invariants(
        nominal in 18.5f64..450.0,
        t1 in 0.01f64..0.5,
        t2 in 0.01f64..0.5,
        t3 in 0.01f64..0.5
    ) {
        let cl = calculate_iso286_fit(nominal, "H7/g6").unwrap();
        let inf = calculate_iso286_fit(nominal, "H7/p6").unwrap();
        prop_assert_eq!(cl.fit_kind, Iso286FitKind::Clearance);
        prop_assert!(cl.min_clearance_um > 0.0 && cl.max_clearance_um > cl.min_clearance_um);
        prop_assert_eq!(inf.fit_kind, Iso286FitKind::Interference);
        prop_assert!(inf.max_clearance_um < 0.0 && inf.min_interference_um > 0.0);

        let chain = ToleranceChainSpec {
            name: "prop_chain".into(),
            contributors: vec![
                ToleranceContributor {
                    name: "a".into(),
                    nominal: 50.0,
                    upper_dev: t1,
                    lower_dev: -t1,
                    sensitivity: 1.0,
                    direction_3d: None,
                    distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
                },
                ToleranceContributor {
                    name: "b".into(),
                    nominal: 20.0,
                    upper_dev: t2,
                    lower_dev: -t2,
                    sensitivity: -1.0,
                    direction_3d: None,
                    distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
                },
                ToleranceContributor {
                    name: "c".into(),
                    nominal: 15.0,
                    upper_dev: t3,
                    lower_dev: -t3,
                    sensitivity: -1.0,
                    direction_3d: None,
                    distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
                },
            ],
            spec_min: Some(14.0),
            spec_max: Some(16.0),
            monte_carlo_samples: 200,
            seed: 7,
            ..ToleranceChainSpec::default()
        };
        let rep = analyze_tolerance_stack_1d(&chain).unwrap();
        // L2 <= L1 norm inequality: for 3-sigma normal contributors, RSS 3-sigma always lies within WC
        prop_assert!(rep.wc_min <= rep.rss_min_3sigma + 1e-12);
        prop_assert!(rep.rss_max_3sigma <= rep.wc_max + 1e-12);
        let expected_rss = ((t1 * t1 + t2 * t2 + t3 * t3).sqrt()) / 3.0;
        prop_assert!((rep.rss_sigma - expected_rss).abs() < 1e-12);
        let pct_sum: f64 = rep.breakdown.iter().map(|b| b.variance_pct).sum();
        prop_assert!((pct_sum - 100.0).abs() < 1e-6);
    }
}

// =============================================================================
// Pass 8: 2D/3D Truss & Frame FEA, Steady-State Thermal, Arch BIM, and ISO IGES
// =============================================================================

#[test]
fn fea_2d_truss_indeterminate_and_3d_tripod_and_frame_exact() {
    // 1) Statically indeterminate 3-bar symmetric truss:
    // Node O at (0, 0) loaded by Fy = -P (-100_000 N).
    // Bar 1 (left 45°): (-L, L) -> (0, 0), length L*sqrt(2)
    // Bar 2 (vertical): (0, L) -> (0, 0), length L
    // Bar 3 (right 45°): (L, L) -> (0, 0), length L*sqrt(2)
    // Exact analytical Castigliano / direct stiffness solution for equal E, A:
    // K_yy = EA/L * (1 + 2 * sin^2(45°) / sqrt(2)) = EA/L * (1 + 1/sqrt(2))
    // u_y = -P / K_yy; F_vert = P / (1 + 1/sqrt(2)); F_diag = P / (sqrt(2) + 1)
    let l = 1000.0f64;
    let e = 200_000.0f64;
    let a = 500.0f64;
    let p = 100_000.0f64;
    let spec = FeaModelSpec {
        name: "indeterminate_3bar".into(),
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
            FeaElement {
                id: "M_L".into(),
                start_node: "A".into(),
                end_node: "O".into(),
                youngs_modulus: e,
                area: a,
                shear_modulus: None,
                moment_of_inertia_z: Some(20_000.0),
                moment_of_inertia_y: None,
                torsional_constant_j: None,
                section_modulus_z: None,
                section_modulus_y: None,
                yield_strength: Some(250.0),
                buckling_k_factor: 1.0,
            },
            FeaElement {
                id: "M_V".into(),
                start_node: "B".into(),
                end_node: "O".into(),
                youngs_modulus: e,
                area: a,
                shear_modulus: None,
                moment_of_inertia_z: Some(20_000.0),
                moment_of_inertia_y: None,
                torsional_constant_j: None,
                section_modulus_z: None,
                section_modulus_y: None,
                yield_strength: Some(250.0),
                buckling_k_factor: 1.0,
            },
            FeaElement {
                id: "M_R".into(),
                start_node: "C".into(),
                end_node: "O".into(),
                youngs_modulus: e,
                area: a,
                shear_modulus: None,
                moment_of_inertia_z: Some(20_000.0),
                moment_of_inertia_y: None,
                torsional_constant_j: None,
                section_modulus_z: None,
                section_modulus_y: None,
                yield_strength: Some(250.0),
                buckling_k_factor: 1.0,
            },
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
    let sol = solve_fea_model(&spec).unwrap();
    assert!(sol.equilibrium.satisfied);
    assert!(sol.equilibrium.max_force_residual < 1e-9);
    assert!(sol.equilibrium.max_moment_residual < 1e-6);

    let k_yy = (e * a / l) * (1.0 + 1.0 / 2.0_f64.sqrt());
    let expected_uy = -p / k_yy;
    let expected_fv = p / (1.0 + 1.0 / 2.0_f64.sqrt());
    let expected_fd = p / (2.0 + 2.0_f64.sqrt());
    let node_o = sol.nodes.iter().find(|n| n.node_id == "O").unwrap();
    assert!((node_o.displacement[1] - expected_uy).abs() / expected_uy.abs() < 1e-10);
    let mv = sol.members.iter().find(|m| m.element_id == "M_V").unwrap();
    let ml = sol.members.iter().find(|m| m.element_id == "M_L").unwrap();
    assert!((mv.axial_force - expected_fv).abs() / expected_fv < 1e-10);
    assert!((ml.axial_force - expected_fd).abs() / expected_fd < 1e-10);

    // 2) 3D Frame cantilever under combined axial, bending (Y & Z), and torsion
    let f3_len = 2000.0f64;
    let iz = 1.0e6f64;
    let iy = 0.5e6f64;
    let j_t = 1.5e6f64;
    let g = 80_000.0f64;
    let fx = 10_000.0f64;
    let fy = 2_000.0f64;
    let fz = 1_500.0f64;
    let mx = 500_000.0f64;
    let frame3d = FeaModelSpec {
        name: "cantilever_3d".into(),
        analysis_type: FeaAnalysisType::Frame3D,
        nodes: vec![
            FeaNode {
                id: "ROOT".into(),
                position: Vec3(0.0, 0.0, 0.0),
            },
            FeaNode {
                id: "TIP".into(),
                position: Vec3(f3_len, 0.0, 0.0),
            },
        ],
        elements: vec![FeaElement {
            id: "BEAM".into(),
            start_node: "ROOT".into(),
            end_node: "TIP".into(),
            youngs_modulus: e,
            area: a,
            shear_modulus: Some(g),
            moment_of_inertia_z: Some(iz),
            moment_of_inertia_y: Some(iy),
            torsional_constant_j: Some(j_t),
            section_modulus_z: Some(20_000.0),
            section_modulus_y: Some(12_500.0),
            yield_strength: Some(350.0),
            buckling_k_factor: 2.0,
        }],
        supports: vec![FeaSupport::fixed_all("ROOT")],
        loads: vec![FeaNodalLoad {
            node_id: "TIP".into(),
            fx,
            fy,
            fz,
            mx,
            my: 0.0,
            mz: 0.0,
        }],
    };
    let f3_sol = solve_fea_model(&frame3d).unwrap();
    assert!(f3_sol.equilibrium.satisfied);
    let tip = f3_sol.nodes.iter().find(|n| n.node_id == "TIP").unwrap();
    let exp_ux = fx * f3_len / (e * a);
    let exp_uy = fy * f3_len.powi(3) / (3.0 * e * iz);
    let exp_uz = fz * f3_len.powi(3) / (3.0 * e * iy);
    let exp_rx = mx * f3_len / (g * j_t);
    let exp_ry = -fz * f3_len.powi(2) / (2.0 * e * iy);
    let exp_rz = fy * f3_len.powi(2) / (2.0 * e * iz);
    assert!((tip.displacement[0] - exp_ux).abs() / exp_ux.abs() < 1e-10);
    assert!((tip.displacement[1] - exp_uy).abs() / exp_uy.abs() < 1e-10);
    assert!((tip.displacement[2] - exp_uz).abs() / exp_uz.abs() < 1e-10);
    assert!((tip.displacement[3] - exp_rx).abs() / exp_rx.abs() < 1e-10);
    assert!((tip.displacement[4] - exp_ry).abs() / exp_ry.abs() < 1e-10);
    assert!((tip.displacement[5] - exp_rz).abs() / exp_rz.abs() < 1e-10);

    // 3) Unconstrained mechanism must be cleanly rejected
    let mut singular = spec.clone();
    singular.supports = vec![FeaSupport::roller_y_2d("A")];
    assert!(solve_fea_model(&singular).is_err());
}

#[test]
fn thermal_1d_wall_pipe_fin_and_2d_3d_exact_analytical() {
    // 1) 1D composite wall with inner & outer convection
    let wall = solve_composite_wall(&CompositeWallSpec {
        name: "insulated_wall".into(),
        area_m2: 10.0,
        t_hot_c: 22.0,
        t_cold_c: -8.0,
        h_hot_w_m2k: Some(10.0),
        h_cold_w_m2k: Some(25.0),
        layers: vec![
            WallLayerSpec {
                name: "concrete".into(),
                thickness_m: 0.20,
                conductivity_w_mk: 1.4,
                parallel_conductivity_w_mk: None,
                parallel_area_fraction: None,
            },
            WallLayerSpec {
                name: "mineral_wool".into(),
                thickness_m: 0.12,
                conductivity_w_mk: 0.04,
                parallel_conductivity_w_mk: None,
                parallel_area_fraction: None,
            },
        ],
    })
    .unwrap();
    let expected_r_unit = 1.0 / 10.0 + 0.20 / 1.4 + 0.12 / 0.04 + 1.0 / 25.0;
    assert!((wall.r_total_kw - expected_r_unit / 10.0).abs() < 1e-12);
    assert!((wall.heat_rate_w - 30.0 / (expected_r_unit / 10.0)).abs() < 1e-10);

    // 2) 1D cylindrical pipe radial conduction
    let pipe = solve_cylindrical_pipe(&CylindricalPipeSpec {
        name: "steam_pipe".into(),
        inner_radius_m: 0.05,
        length_m: 10.0,
        t_inner_c: 150.0,
        t_outer_c: 20.0,
        h_inner_w_m2k: Some(500.0),
        h_outer_w_m2k: Some(15.0),
        layers: vec![
            PipeLayerSpec {
                name: "steel".into(),
                outer_radius_m: 0.055,
                conductivity_w_mk: 45.0,
            },
            PipeLayerSpec {
                name: "fiberglass".into(),
                outer_radius_m: 0.105,
                conductivity_w_mk: 0.05,
            },
        ],
    })
    .unwrap();
    let r_exp = 1.0 / (2.0 * PI * 0.05 * 10.0 * 500.0)
        + (0.055 / 0.05_f64).ln() / (2.0 * PI * 45.0 * 10.0)
        + (0.105 / 0.055_f64).ln() / (2.0 * PI * 0.05 * 10.0)
        + 1.0 / (2.0 * PI * 0.105 * 10.0 * 15.0);
    assert!((pipe.r_total_kw - r_exp).abs() < 1e-12);
    assert!((pipe.heat_rate_w - 130.0 / r_exp).abs() < 1e-10);

    // 3) 2D Laplace sinusoidal Fourier analytical verification
    let g2 = solve_thermal_2d_grid(&ThermalGrid2DSpec {
        name: "laplace_square".into(),
        width_m: 1.0,
        height_m: 1.0,
        thickness_m: 1.0,
        nx: 31,
        ny: 31,
        conductivity_w_mk: 50.0,
        heat_generation_w_m3: 0.0,
        left: ThermalBoundary2D::Dirichlet { temperature_c: 0.0 },
        right: ThermalBoundary2D::Dirichlet { temperature_c: 0.0 },
        bottom: ThermalBoundary2D::Dirichlet { temperature_c: 0.0 },
        top: ThermalBoundary2D::DirichletSinusoidal {
            base_c: 0.0,
            amplitude_c: 100.0,
        },
    })
    .unwrap();
    let exact_center = laplace_2d_analytical_sinusoidal(0.5, 0.5, 1.0, 1.0, 0.0, 100.0);
    assert!((g2.t_center_c - exact_center).abs() < 0.06);
    assert!(g2.energy_balance_residual_w < 1e-8);

    // 4) 3D block steady-state conduction
    let g3 = solve_thermal_3d_grid(&ThermalGrid3DSpec {
        name: "cube_3d".into(),
        length_x_m: 1.0,
        length_y_m: 1.0,
        length_z_m: 1.0,
        nx: 9,
        ny: 9,
        nz: 9,
        conductivity_w_mk: 25.0,
        heat_generation_w_m3: 0.0,
        x_min: ThermalBoundary3D::Dirichlet {
            temperature_c: 100.0,
        },
        x_max: ThermalBoundary3D::Dirichlet {
            temperature_c: 20.0,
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
    .unwrap();
    assert!((g3.t_center_c - 60.0).abs() < 1e-8);
    assert!((g3.q_x_min_w - 2000.0).abs() < 1e-6);
    assert!((g3.q_x_min_w + g3.q_x_max_w).abs() < 1e-6);
}

#[test]
fn arch_bim_room_doors_windows_stairs_roof_and_iges_roundtrip() {
    let spec = ArchBuildingSpec {
        name: "test_cabin".into(),
        walls: vec![
            ArchWallSpec {
                id: "W_SOUTH".into(),
                start: Vec2(0.0, 0.0),
                end: Vec2(6000.0, 0.0),
                thickness_mm: 200.0,
                height_mm: 3000.0,
                base_z_mm: 0.0,
                material: "concrete".into(),
            },
            ArchWallSpec {
                id: "W_EAST".into(),
                start: Vec2(6000.0, 0.0),
                end: Vec2(6000.0, 4000.0),
                thickness_mm: 200.0,
                height_mm: 3000.0,
                base_z_mm: 0.0,
                material: "concrete".into(),
            },
            ArchWallSpec {
                id: "W_NORTH".into(),
                start: Vec2(6000.0, 4000.0),
                end: Vec2(0.0, 4000.0),
                thickness_mm: 200.0,
                height_mm: 3000.0,
                base_z_mm: 0.0,
                material: "concrete".into(),
            },
            ArchWallSpec {
                id: "W_WEST".into(),
                start: Vec2(0.0, 4000.0),
                end: Vec2(0.0, 0.0),
                thickness_mm: 200.0,
                height_mm: 3000.0,
                base_z_mm: 0.0,
                material: "concrete".into(),
            },
        ],
        openings: vec![
            ArchOpeningSpec {
                id: "D1".into(),
                wall_id: "W_SOUTH".into(),
                kind: ArchOpeningKind::Door,
                offset_mm: 1000.0,
                width_mm: 900.0,
                height_mm: 2100.0,
                sill_height_mm: 0.0,
            },
            ArchOpeningSpec {
                id: "WIN1".into(),
                wall_id: "W_SOUTH".into(),
                kind: ArchOpeningKind::Window,
                offset_mm: 3200.0,
                width_mm: 1400.0,
                height_mm: 1200.0,
                sill_height_mm: 900.0,
            },
        ],
        slabs: vec![ArchSlabSpec {
            id: "SLAB_GROUND".into(),
            footprint: vec![
                Vec2(-100.0, -100.0),
                Vec2(6100.0, -100.0),
                Vec2(6100.0, 4100.0),
                Vec2(-100.0, 4100.0),
            ],
            thickness_mm: 200.0,
            base_z_mm: -200.0,
            material: "concrete".into(),
        }],
        stairs: vec![ArchStairsSpec {
            id: "STAIR_1".into(),
            origin: Vec3(1000.0, 2600.0, 0.0),
            direction_deg: 0.0,
            width_mm: 1000.0,
            total_rise_mm: 2800.0,
            tread_depth_mm: 280.0,
            num_risers: 16,
            waist_thickness_mm: 150.0,
            material: "concrete".into(),
        }],
        roof_trusses: vec![ArchRoofTrussSpec {
            id: "TRUSS_MAIN".into(),
            origin: Vec3(0.0, 0.0, 3000.0),
            direction_deg: 0.0,
            span_mm: 6000.0,
            ridge_height_mm: 1800.0,
            building_length_mm: 4000.0,
            truss_count: 5,
            chord_width_mm: 60.0,
            chord_depth_mm: 140.0,
            include_webs: true,
            material: "timber".into(),
        }],
        room_labels: vec![ArchRoomLabel {
            name: "LIVING".into(),
            position: Vec2(3000.0, 2000.0),
            area_m2: Some(24.0),
        }],
    };
    let built = build_arch_building(&spec).unwrap();
    assert!(built.mesh_metrics.watertight);
    assert_eq!(built.mesh_metrics.boundary_edges, 0);
    assert_eq!(built.mesh_metrics.non_manifold_edges, 0);
    // Gross wall area = 2*(6+4)*3 = 60 m^2; openings = 0.9*2.1 + 1.4*1.2 = 1.89 + 1.68 = 3.57 m^2
    assert!((built.bom.gross_wall_area_m2 - 60.0).abs() < 1e-6);
    assert!((built.bom.openings_area_m2 - 3.57).abs() < 1e-6);
    assert!((built.bom.net_wall_area_m2 - 56.43).abs() < 1e-6);
    assert!((built.bom.wall_volume_m3 - 56.43 * 0.2).abs() < 1e-4);

    let svg = export_arch_floorplan_svg(&built, "TEST_CABIN");
    assert!(validate_svg_drawing(&svg).unwrap().valid);
    let dxf = export_arch_floorplan_dxf(&built);
    assert!(validate_dxf_r12(&dxf).unwrap().valid);

    // Export building to GLB & STEP AP242
    let glb = write_glb(&built.mesh, "TEST_CABIN").unwrap();
    let (_, glb_rep) = read_glb(&glb).unwrap();
    assert!(glb_rep.valid);

    // IGES round-trip of all 5 entity types (100, 110, 116, 124, 126)
    let xform = IgesTransformMatrix {
        r: [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
        t: [10.0, 20.0, 5.0],
    };
    let iges_txt = export_iges(&IgesExportSpec {
        product_id: "ROUNDTRIP_5".into(),
        author: "freecad-rs".into(),
        entities: vec![
            IgesExportEntity::Transform {
                label: "XFORM1".into(),
                matrix: xform,
                parent_transform_index: None,
            },
            IgesExportEntity::Point {
                label: "P1".into(),
                point: Vec3(1.0, 0.0, 0.0),
                transform_index: Some(0),
            },
            IgesExportEntity::Line {
                label: "L1".into(),
                start: Vec3(0.0, 0.0, 0.0),
                end: Vec3(10.0, 0.0, 0.0),
                transform_index: Some(0),
            },
            IgesExportEntity::CircularArc {
                label: "A1".into(),
                zt: 0.0,
                center: Vec2(0.0, 0.0),
                start: Vec2(5.0, 0.0),
                end: Vec2(0.0, 5.0),
                transform_index: Some(0),
            },
            IgesExportEntity::NurbsCurve {
                label: "N1".into(),
                degree: 2,
                knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
                weights: vec![1.0, 2.0_f64.sqrt() * 0.5, 1.0],
                control_points: vec![
                    Vec3(10.0, 0.0, 0.0),
                    Vec3(10.0, 10.0, 0.0),
                    Vec3(0.0, 10.0, 0.0),
                ],
                param_start: 0.0,
                param_end: 1.0,
                transform_index: None,
            },
        ],
    })
    .unwrap();
    let parsed = parse_iges(&iges_txt).unwrap();
    assert_eq!(parsed.entities.len(), 5);
    assert_eq!(parsed.nurbs_curves().unwrap().len(), 1);
    if let IgesEntity::Point { world, .. } = &parsed.entities[1] {
        // 90 deg CCW rot of (1,0,0) = (0,1,0) + (10,20,5) = (10,21,5)
        assert!((world.0 - 10.0).abs() < 1e-9);
        assert!((world.1 - 21.0).abs() < 1e-9);
        assert!((world.2 - 5.0).abs() < 1e-9);
    } else {
        panic!("expected Point entity");
    }
}

proptest! {
    #[test]
    fn prop_fea_2d_truss_equilibrium_and_linear_scaling(
        span in 500.0f64..4000.0,
        height in 300.0f64..2000.0,
        load_y in 100.0f64..50_000.0,
        load_x in -20_000.0f64..20_000.0
    ) {
        let e = 200_000.0;
        let a = 400.0;
        let iz = 15_000.0;
        let make_model = |scale: f64| FeaModelSpec {
            name: "prop_tri_truss".into(),
            analysis_type: FeaAnalysisType::Truss2D,
            nodes: vec![
                FeaNode { id: "A".into(), position: Vec3(0.0, 0.0, 0.0) },
                FeaNode { id: "B".into(), position: Vec3(span, 0.0, 0.0) },
                FeaNode { id: "C".into(), position: Vec3(0.5 * span, height, 0.0) },
            ],
            elements: vec![
                FeaElement {
                    id: "AB".into(), start_node: "A".into(), end_node: "B".into(),
                    youngs_modulus: e, area: a, shear_modulus: None,
                    moment_of_inertia_z: Some(iz), moment_of_inertia_y: None,
                    torsional_constant_j: None, section_modulus_z: None, section_modulus_y: None,
                    yield_strength: Some(250.0), buckling_k_factor: 1.0,
                },
                FeaElement {
                    id: "AC".into(), start_node: "A".into(), end_node: "C".into(),
                    youngs_modulus: e, area: a, shear_modulus: None,
                    moment_of_inertia_z: Some(iz), moment_of_inertia_y: None,
                    torsional_constant_j: None, section_modulus_z: None, section_modulus_y: None,
                    yield_strength: Some(250.0), buckling_k_factor: 1.0,
                },
                FeaElement {
                    id: "BC".into(), start_node: "B".into(), end_node: "C".into(),
                    youngs_modulus: e, area: a, shear_modulus: None,
                    moment_of_inertia_z: Some(iz), moment_of_inertia_y: None,
                    torsional_constant_j: None, section_modulus_z: None, section_modulus_y: None,
                    yield_strength: Some(250.0), buckling_k_factor: 1.0,
                },
            ],
            supports: vec![FeaSupport::pin_2d("A"), FeaSupport::roller_y_2d("B")],
            loads: vec![FeaNodalLoad {
                node_id: "C".into(),
                fx: load_x * scale,
                fy: -load_y * scale,
                ..FeaNodalLoad::default()
            }],
        };
        let s1 = solve_fea_model(&make_model(1.0)).unwrap();
        let s2 = solve_fea_model(&make_model(2.0)).unwrap();
        prop_assert!(s1.equilibrium.satisfied);
        prop_assert!(s2.equilibrium.satisfied);
        // Linearity: doubling all loads doubles displacements and quadruples strain energy
        prop_assert!((s2.max_displacement - 2.0 * s1.max_displacement).abs() <= 1e-7 * s2.max_displacement.max(1.0));
        prop_assert!((s2.total_strain_energy - 4.0 * s1.total_strain_energy).abs() <= 1e-6 * s2.total_strain_energy.max(1.0));
    }

    #[test]
    fn prop_thermal_wall_and_2d_convective_energy_conservation(
        k in 0.05f64..200.0,
        l1 in 0.02f64..0.5,
        l2 in 0.02f64..0.5,
        h_conv in 5.0f64..200.0,
        t_hot in 40.0f64..300.0,
        t_cold in -20.0f64..30.0
    ) {
        let w = solve_composite_wall(&CompositeWallSpec {
            name: "prop_wall".into(),
            area_m2: 2.0,
            t_hot_c: t_hot,
            t_cold_c: t_cold,
            h_hot_w_m2k: Some(h_conv),
            h_cold_w_m2k: Some(h_conv),
            layers: vec![
                WallLayerSpec {
                    name: "L1".into(), thickness_m: l1, conductivity_w_mk: k,
                    parallel_conductivity_w_mk: None, parallel_area_fraction: None,
                },
                WallLayerSpec {
                    name: "L2".into(), thickness_m: l2, conductivity_w_mk: k * 0.5,
                    parallel_conductivity_w_mk: None, parallel_area_fraction: None,
                },
            ],
        }).unwrap();
        prop_assert!(w.r_total_kw > 0.0 && w.heat_rate_w > 0.0);
        // Monotonic temperature drop from hot side to cold side
        prop_assert!(t_hot >= w.interface_temperatures_c[0]);
        prop_assert!(w.interface_temperatures_c[0] >= w.interface_temperatures_c[1]);
        prop_assert!(w.interface_temperatures_c[1] >= w.interface_temperatures_c[2]);
        prop_assert!(w.interface_temperatures_c[2] >= t_cold);

        // 2D plate with hot Dirichlet left, convective right, adiabatic top/bottom
        // Exact 1D-in-2D analytical heat flow Q = (T_hot - T_cold) / (W/(k*H) + 1/(h*H))
        let g = solve_thermal_2d_grid(&ThermalGrid2DSpec {
            name: "prop_2d".into(),
            width_m: l1,
            height_m: 1.0,
            thickness_m: 1.0,
            nx: 9,
            ny: 5,
            conductivity_w_mk: k,
            heat_generation_w_m3: 0.0,
            left: ThermalBoundary2D::Dirichlet { temperature_c: t_hot },
            right: ThermalBoundary2D::Convective { h_w_m2k: h_conv, t_ambient_c: t_cold },
            bottom: ThermalBoundary2D::NeumannFlux { heat_flux_w_m2: 0.0 },
            top: ThermalBoundary2D::NeumannFlux { heat_flux_w_m2: 0.0 },
        }).unwrap();
        let exact_q = (t_hot - t_cold) / (l1 / k + 1.0 / h_conv);
        prop_assert!((g.q_left_w - exact_q).abs() <= 1e-6 * exact_q.max(1.0));
        prop_assert!(g.energy_balance_residual_w <= 1e-6 * exact_q.max(1.0));
    }

    #[test]
    fn prop_arch_bim_mitered_room_watertight_and_exact_volume(
        room_w in 3000.0f64..8000.0,
        room_d in 3000.0f64..8000.0,
        thick in 120.0f64..350.0,
        height in 2400.0f64..4000.0
    ) {
        let door_w = 900.0;
        let door_h = 2000.0;
        let spec = ArchBuildingSpec {
            name: "prop_room".into(),
            walls: vec![
                ArchWallSpec { id: "W1".into(), start: Vec2(0.0, 0.0), end: Vec2(room_w, 0.0), thickness_mm: thick, height_mm: height, base_z_mm: 0.0, material: "concrete".into() },
                ArchWallSpec { id: "W2".into(), start: Vec2(room_w, 0.0), end: Vec2(room_w, room_d), thickness_mm: thick, height_mm: height, base_z_mm: 0.0, material: "concrete".into() },
                ArchWallSpec { id: "W3".into(), start: Vec2(room_w, room_d), end: Vec2(0.0, room_d), thickness_mm: thick, height_mm: height, base_z_mm: 0.0, material: "concrete".into() },
                ArchWallSpec { id: "W4".into(), start: Vec2(0.0, room_d), end: Vec2(0.0, 0.0), thickness_mm: thick, height_mm: height, base_z_mm: 0.0, material: "concrete".into() },
            ],
            openings: vec![ArchOpeningSpec {
                id: "D1".into(), wall_id: "W1".into(), kind: ArchOpeningKind::Door,
                offset_mm: 0.5 * (room_w - door_w), width_mm: door_w, height_mm: door_h, sill_height_mm: 0.0,
            }],
            slabs: vec![],
            stairs: vec![],
            roof_trusses: vec![],
            room_labels: vec![],
        };
        let built = build_arch_building(&spec).unwrap();
        prop_assert!(built.mesh_metrics.watertight);
        prop_assert_eq!(built.mesh_metrics.boundary_edges, 0);
        prop_assert_eq!(built.mesh_metrics.non_manifold_edges, 0);
        let expected_vol_m3 = (2.0 * (room_w + room_d) * height - door_w * door_h) * thick * 1e-9;
        prop_assert!((built.bom.wall_volume_m3 - expected_vol_m3).abs() <= 1e-4 * expected_vol_m3);
    }

    #[test]
    fn prop_iges_parser_never_panics_on_arbitrary_text(raw in "[A-Za-z0-9 ,;.+\\-\\n]{0,400}") {
        let _ = parse_iges(&raw);
    }

    #[test]
    fn prop_modal_spring_mass_orthogonality_and_scaling(
        m1 in 0.5f64..50.0,
        m2 in 0.5f64..50.0,
        m3 in 0.5f64..50.0,
        k0 in 50.0f64..10_000.0,
        k12 in 50.0f64..10_000.0,
        k23 in 50.0f64..10_000.0
    ) {
        let spec1 = SpringMassModalSpec {
            name: "prop_3dof".into(),
            masses: vec![m1, m2, m3],
            springs: vec![
                SpringConnection { dof_a: 0, dof_b: None, stiffness: k0 },
                SpringConnection { dof_a: 0, dof_b: Some(1), stiffness: k12 },
                SpringConnection { dof_a: 1, dof_b: Some(2), stiffness: k23 },
            ],
            max_modes: None,
        };
        let r1 = solve_spring_mass_modal(&spec1).unwrap();
        prop_assert_eq!(r1.modes.len(), 3);
        prop_assert!(r1.max_eigen_residual < 1e-10);
        prop_assert!(r1.max_mass_orthogonality_error < 1e-10);
        prop_assert!(r1.max_stiffness_orthogonality_error < 1e-10);

        let eff_sum: f64 = r1.modes.iter().filter_map(|m| m.effective_modal_mass).sum();
        let total_m = m1 + m2 + m3;
        prop_assert!((eff_sum - total_m).abs() <= 1e-9 * total_m);

        // Scaling all stiffnesses by 4x must exactly double every natural frequency
        let mut spec4 = spec1;
        for sp in &mut spec4.springs {
            sp.stiffness *= 4.0;
        }
        let r4 = solve_spring_mass_modal(&spec4).unwrap();
        for (a, b) in r1.modes.iter().zip(r4.modes.iter()) {
            prop_assert!((b.frequency_hz - 2.0 * a.frequency_hz).abs() <= 1e-9 * b.frequency_hz.max(1.0));
        }
    }

    #[test]
    fn prop_modal_cantilever_beam_matches_analytical(
        length_m in 0.4f64..4.0,
        width_m in 0.01f64..0.15,
        height_m in 0.01f64..0.15,
        e_gpa in 50.0f64..250.0,
        rho in 1000.0f64..9000.0
    ) {
        let area = width_m * height_m;
        let inertia = width_m * height_m.powi(3) / 12.0;
        let e_pa = e_gpa * 1e9;
        let rep = solve_beam_modal(&BeamModalSpec {
            name: "prop_cant".into(),
            boundary: BeamModalBoundary::Cantilever,
            length_m,
            youngs_modulus_pa: e_pa,
            moment_of_inertia_m4: inertia,
            density_kg_m3: rho,
            area_m2: area,
            num_elements: 10,
            mass_formulation: BeamMassFormulation::Consistent,
            lumped_masses: vec![],
            max_modes: Some(3),
        }).unwrap();
        let anal = analytical_beam_natural_frequencies(
            BeamModalBoundary::Cantilever,
            length_m,
            e_pa,
            inertia,
            rho,
            area,
            1,
        ).unwrap();
        let rel_err = (rep.modes[0].frequency_hz - anal[0]).abs() / anal[0];
        prop_assert!(rel_err < 1e-3, "rel_err={rel_err}");
        prop_assert!(rep.max_mass_orthogonality_error < 1e-10);
        prop_assert!(rep.max_eigen_residual < 1e-10);
    }

    #[test]
    fn prop_piping_colebrook_and_laminar_darcy_invariants(
        re_lam in 10.0f64..2250.0,
        re_turb in 4500.0f64..5_000_000.0,
        ed1 in 0.0f64..0.02,
        ed_delta in 1e-5f64..0.03
    ) {
        let (f_lam, reg_lam) = darcy_friction_factor(re_lam, ed1).unwrap();
        prop_assert_eq!(reg_lam, FlowRegime::Laminar);
        prop_assert!((f_lam - 64.0 / re_lam).abs() <= 1e-12);

        let (f_t1, reg_t1) = darcy_friction_factor(re_turb, ed1).unwrap();
        prop_assert_eq!(reg_t1, FlowRegime::Turbulent);
        let lhs = 1.0 / f_t1.sqrt();
        let rhs = -2.0 * (ed1 / 3.7 + 2.51 / (re_turb * f_t1.sqrt())).log10();
        prop_assert!((lhs - rhs).abs() < 1e-12, "colebrook residual={}", (lhs - rhs).abs());

        // Increasing relative roughness strictly increases turbulent friction factor
        let f_t2 = colebrook_white_friction_factor(re_turb, ed1 + ed_delta).unwrap();
        prop_assert!(f_t2 > f_t1);
    }

    #[test]
    fn prop_piping_3d_run_watertight_and_parallel_balance(
        d1 in 0.04f64..0.15,
        d2 in 0.04f64..0.15,
        l_run in 2.0f64..30.0,
        q_total in 0.001f64..0.05
    ) {
        let fluid = FluidProperties::from_preset(FluidPreset::Water20C);
        let run = solve_pipe_run(&PipeRunSpec {
            name: "prop_run".into(),
            fluid: fluid.clone(),
            flow_rate_m3_s: q_total,
            inner_diameter_m: d1,
            wall_thickness_m: 0.005,
            roughness_m: PipeMaterial::CommercialSteel.roughness_m(),
            waypoints: vec![
                Vec3(0.0, 0.0, 0.0),
                Vec3(l_run, 0.0, 0.0),
                Vec3(l_run, l_run * 0.5, 0.0),
            ],
            fittings: vec![],
            auto_detect_elbows: true,
            bend_radius_ratio: 1.5,
            pump_efficiency: 0.75,
            gravity_m_s2: STANDARD_GRAVITY_M_S2,
            circular_segments: 12,
            elbow_arc_segments: 4,
            hollow_mesh: true,
        }).unwrap();
        prop_assert!(run.report.mesh_watertight);
        prop_assert_eq!(run.report.mesh_euler, 0);
        prop_assert!(run.report.pressure_drop_friction_pa > 0.0);

        let net = solve_pipe_network(&PipeNetworkSpec {
            name: "prop_par".into(),
            topology: PipeNetworkTopology::Parallel,
            fluid,
            total_flow_rate_m3_s: q_total,
            branches: vec![
                PipeBranchSpec {
                    id: "b1".into(),
                    inner_diameter_m: d1,
                    wall_thickness_m: 0.005,
                    roughness_m: 4.5e-5,
                    waypoints: vec![Vec3(0.0, 0.0, 0.0), Vec3(l_run, 0.0, 0.0)],
                    fittings: vec![],
                    auto_detect_elbows: false,
                    bend_radius_ratio: 1.5,
                },
                PipeBranchSpec {
                    id: "b2".into(),
                    inner_diameter_m: d2,
                    wall_thickness_m: 0.005,
                    roughness_m: 4.5e-5,
                    waypoints: vec![Vec3(0.0, 1.0, 0.0), Vec3(l_run, 1.0, 0.0)],
                    fittings: vec![],
                    auto_detect_elbows: false,
                    bend_radius_ratio: 1.5,
                },
            ],
            pump_efficiency: 0.75,
            gravity_m_s2: STANDARD_GRAVITY_M_S2,
            circular_segments: 10,
            elbow_arc_segments: 4,
            hollow_mesh: true,
        }).unwrap();
        prop_assert!(net.report.flow_balance_error_m3_s < 1e-9);
        prop_assert!(net.report.max_parallel_head_mismatch_m < 1e-6 * net.report.network_head_loss_m.max(1.0));
        prop_assert!(net.report.combined_mesh_watertight);
    }

    #[test]
    fn prop_nest_zero_overlaps_bounds_and_kerf_clearance(
        kerf in 0.0f64..8.0,
        margin in 0.0f64..20.0,
        w1 in 80.0f64..350.0,
        h1 in 60.0f64..300.0,
        w2 in 70.0f64..320.0,
        h2 in 50.0f64..280.0,
        q1 in 2usize..7,
        q2 in 2usize..7
    ) {
        let rep = nest_parts(&NestJobSpec {
            name: "prop_nest".into(),
            sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, margin),
            kerf_mm: kerf,
            heuristic: NestHeuristic::MaxRectsBssf,
            allow_multi_sheet: true,
            parts: vec![
                NestPartSpec::rectangle("P1", w1, h1, q1, RotationPolicy::OrthoAll),
                NestPartSpec::rectangle("P2", w2, h2, q2, RotationPolicy::OrthoAll),
            ],
        }).unwrap();

        prop_assert!(rep.zero_overlaps);
        prop_assert!(rep.all_within_bounds);
        prop_assert_eq!(rep.total_parts_placed, q1 + q2);
        if let Some(gap) = rep.min_clearance_mm {
            prop_assert!(gap >= kerf - 1e-5, "gap={gap} < kerf={kerf}");
        }
        let expected_area = (q1 as f64) * w1 * h1 + (q2 as f64) * w2 * h2;
        prop_assert!((rep.total_part_area_mm2 - expected_area).abs() <= 1e-6 * expected_area);
        prop_assert!(rep.utilization_pct > 0.0 && rep.utilization_pct <= 100.0001);
    }

    #[test]
    fn prop_nest_dxf_svg_export_always_valid(
        w in 100.0f64..400.0,
        h in 100.0f64..400.0,
        qty in 1usize..6
    ) {
        let rep = nest_parts(&NestJobSpec {
            name: "prop_export".into(),
            sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 5.0),
            kerf_mm: 2.0,
            heuristic: NestHeuristic::BottomLeft,
            allow_multi_sheet: true,
            parts: vec![NestPartSpec::rectangle("PART", w, h, qty, RotationPolicy::Ortho90)],
        }).unwrap();
        let dxf = export_nest_dxf(&rep, 0).unwrap();
        let dxf_check = validate_dxf_r12(&dxf).unwrap();
        prop_assert!(dxf_check.valid);
        let svg = export_nest_svg(&rep, 0).unwrap();
        prop_assert!(svg.starts_with("<?xml") && svg.contains("</svg>"));
    }
}

#[test]
fn pass9_unit_modal_piping_nest_smoke() {
    // Modal: clamped-clamped beam analytical check
    let bm = solve_beam_modal(&BeamModalSpec {
        name: "unit_beam".into(),
        boundary: BeamModalBoundary::FixedFixed,
        length_m: 1.0,
        youngs_modulus_pa: 200e9,
        moment_of_inertia_m4: 1e-7,
        density_kg_m3: 7850.0,
        area_m2: 1e-3,
        num_elements: 16,
        mass_formulation: BeamMassFormulation::Consistent,
        lumped_masses: vec![],
        max_modes: Some(3),
    })
    .unwrap();
    assert!(bm.max_analytical_rel_error.unwrap() < 3e-3);

    // Piping: zero flow yields zero head loss and still builds watertight mesh
    let p0 = solve_pipe_run(&PipeRunSpec {
        name: "zero_flow".into(),
        fluid: FluidProperties::from_preset(FluidPreset::Water20C),
        flow_rate_m3_s: 0.0,
        inner_diameter_m: 0.05,
        wall_thickness_m: 0.004,
        roughness_m: 4.5e-5,
        waypoints: vec![Vec3(0.0, 0.0, 0.0), Vec3(2.0, 0.0, 0.0)],
        fittings: vec![],
        auto_detect_elbows: false,
        bend_radius_ratio: 1.5,
        pump_efficiency: 0.75,
        gravity_m_s2: STANDARD_GRAVITY_M_S2,
        circular_segments: 16,
        elbow_arc_segments: 6,
        hollow_mesh: true,
    })
    .unwrap();
    assert_eq!(p0.report.friction_factor, 0.0);
    assert_eq!(p0.report.total_head_loss_m, 0.0);
    assert!(p0.report.mesh_watertight);

    // Nest: single exact-fit sheet with margin & kerf
    let n1 = nest_parts(&NestJobSpec {
        name: "exact_single".into(),
        sheet: StockSheetSpec {
            width_mm: 500.0,
            height_mm: 500.0,
            margin_mm: 10.0,
        },
        kerf_mm: 5.0,
        heuristic: NestHeuristic::AutoBest,
        allow_multi_sheet: false,
        parts: vec![NestPartSpec::rectangle(
            "EXACT",
            480.0,
            480.0,
            1,
            RotationPolicy::Fixed,
        )],
    })
    .unwrap();
    assert_eq!(n1.sheets_used, 1);
    assert!(n1.zero_overlaps && n1.all_within_bounds);
}

proptest! {
    #[test]
    fn prop_frame3d_cantilever_udl_torsion_analytical_equilibrium(
        len in 0.8f64..6.0,
        b in 0.04f64..0.20,
        h in 0.06f64..0.28,
        e_gpa in 60.0f64..250.0,
        py in -8000.0f64..8000.0,
        pz in -6000.0f64..6000.0,
        tx in -1500.0f64..1500.0,
        w_udl in -5000.0f64..5000.0
    ) {
        let e = e_gpa * 1e9;
        let g = e / 2.6;
        let sec = FrameSectionProperties::rectangular(b, h).unwrap();

        // 1. Cantilever under tip (Py, Pz) + tip torque Tx
        let cant = solve_frame_fea(&FrameFeaModelSpec {
            name: "prop_cant3d".into(),
            nodes: vec![
                FrameNode { id: "a".into(), position: Vec3::ZERO },
                FrameNode { id: "b".into(), position: Vec3(len, 0.0, 0.0) },
            ],
            elements: vec![FrameBeamElement {
                id: "e1".into(),
                start_node: "a".into(),
                end_node: "b".into(),
                youngs_modulus: e,
                shear_modulus: Some(g),
                section: sec.clone(),
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            }],
            supports: vec![FrameSupport::fixed("a")],
            nodal_loads: vec![FrameNodalLoad {
                node_id: "b".into(),
                force: Vec3(0.0, py, pz),
                moment: Vec3(tx, 0.0, 0.0),
            }],
            distributed_loads: vec![],
            stations_per_element: 11,
        }).unwrap();

        let exp_uy = py * len.powi(3) / (3.0 * e * sec.inertia_z);
        let exp_rz = py * len.powi(2) / (2.0 * e * sec.inertia_z);
        let exp_uz = pz * len.powi(3) / (3.0 * e * sec.inertia_y);
        let exp_rx = tx * len / (g * sec.torsional_constant_j);

        prop_assert!(cant.equilibrium.balanced);
        prop_assert!((cant.nodes[1].displacement.1 - exp_uy).abs() <= 1e-10 * exp_uy.abs().max(1e-12));
        prop_assert!((cant.nodes[1].rotation.2 - exp_rz).abs() <= 1e-10 * exp_rz.abs().max(1e-12));
        prop_assert!((cant.nodes[1].displacement.2 - exp_uz).abs() <= 1e-10 * exp_uz.abs().max(1e-12));
        prop_assert!((cant.nodes[1].rotation.0 - exp_rx).abs() <= 1e-10 * exp_rx.abs().max(1e-12));

        // 2. Simply-supported UDL beam -> exact 5wL^4 / (384EI) & equilibrium
        let ss = solve_frame_fea(&FrameFeaModelSpec {
            name: "prop_ss_udl".into(),
            nodes: vec![
                FrameNode { id: "a".into(), position: Vec3::ZERO },
                FrameNode { id: "b".into(), position: Vec3(len, 0.0, 0.0) },
            ],
            elements: vec![FrameBeamElement {
                id: "e1".into(),
                start_node: "a".into(),
                end_node: "b".into(),
                youngs_modulus: e,
                shear_modulus: Some(g),
                section: sec.clone(),
                yield_strength: None,
                ref_up: None,
                roll_angle_deg: 0.0,
            }],
            supports: vec![
                FrameSupport::pinned_with_torsion_lock("a"),
                FrameSupport::roller_yz("b"),
            ],
            nodal_loads: vec![],
            distributed_loads: vec![FrameDistributedLoad {
                element_id: "e1".into(),
                load_per_length: Vec3(0.0, w_udl, 0.0),
                coord_system: LoadCoordSystem::Global,
            }],
            stations_per_element: 11,
        }).unwrap();
        let exp_mid = 5.0 * w_udl.abs() * len.powi(4) / (384.0 * e * sec.inertia_z);
        prop_assert!(ss.equilibrium.balanced);
        prop_assert!(
            (ss.elements[0].max_transverse_deflection - exp_mid).abs()
                <= 1e-10 * exp_mid.max(1e-12)
        );
    }

    #[test]
    fn prop_frame3d_oblique_beam_rotational_invariance(
        dx in -3.0f64..3.0,
        dy in -3.0f64..3.0,
        dz in -3.0f64..3.0,
        roll in -180.0f64..180.0,
        qy in -4000.0f64..4000.0,
        qz in -4000.0f64..4000.0
    ) {
        let dir = Vec3(dx, dy, dz);
        let len = dir.norm();
        prop_assume!(len > 0.5);
        let sec = FrameSectionProperties::rectangular(0.05, 0.11).unwrap();
        let e = 200e9;

        let (t, r, l_meas) = frame_rotation_matrix_12x12(Vec3::ZERO, dir, None, roll).unwrap();
        prop_assert!((l_meas - len).abs() < 1e-12);
        let det_r = r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
            - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
            + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]);
        prop_assert!((det_r - 1.0).abs() < 1e-11);
        let _ = t;

        let r_ref = solve_frame_fea(&FrameFeaModelSpec {
            name: "ref".into(),
            nodes: vec![
                FrameNode { id: "a".into(), position: Vec3::ZERO },
                FrameNode { id: "b".into(), position: Vec3(len, 0.0, 0.0) },
            ],
            elements: vec![FrameBeamElement {
                id: "e1".into(),
                start_node: "a".into(),
                end_node: "b".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: sec.clone(),
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: 0.0,
            }],
            supports: vec![FrameSupport::fixed("a")],
            nodal_loads: vec![],
            distributed_loads: vec![FrameDistributedLoad {
                element_id: "e1".into(),
                load_per_length: Vec3(0.0, qy, qz),
                coord_system: LoadCoordSystem::Local,
            }],
            stations_per_element: 9,
        }).unwrap();

        let r_rot = solve_frame_fea(&FrameFeaModelSpec {
            name: "rot".into(),
            nodes: vec![
                FrameNode { id: "a".into(), position: Vec3::ZERO },
                FrameNode { id: "b".into(), position: dir },
            ],
            elements: vec![FrameBeamElement {
                id: "e1".into(),
                start_node: "a".into(),
                end_node: "b".into(),
                youngs_modulus: e,
                shear_modulus: None,
                section: sec,
                yield_strength: Some(250e6),
                ref_up: None,
                roll_angle_deg: roll,
            }],
            supports: vec![FrameSupport::fixed("a")],
            nodal_loads: vec![],
            distributed_loads: vec![FrameDistributedLoad {
                element_id: "e1".into(),
                load_per_length: Vec3(0.0, qy, qz),
                coord_system: LoadCoordSystem::Local,
            }],
            stations_per_element: 9,
        }).unwrap();

        prop_assert!(r_rot.equilibrium.balanced);
        prop_assert!(
            (r_rot.max_displacement - r_ref.max_displacement).abs()
                <= 1e-9 * r_ref.max_displacement.max(1e-12)
        );
        prop_assert!(
            (r_rot.max_von_mises_stress - r_ref.max_von_mises_stress).abs()
                <= 1e-9 * r_ref.max_von_mises_stress.max(1e-12)
        );
    }

    #[test]
    fn prop_enclosure_watertight_euler_kfactor_and_nest(
        w in 120.0f64..260.0,
        l in 90.0f64..200.0,
        h in 45.0f64..95.0,
        t in 1.0f64..2.5,
        k_fac in 0.25f64..0.55,
        n_holes in 0usize..4,
        n_vents in 0usize..5
    ) {
        let r_in = t;
        let spec = SheetMetalEnclosureSpec {
            name: "prop_enc".into(),
            outer_width_mm: w,
            outer_length_mm: l,
            outer_height_mm: h,
            thickness_mm: t,
            bend_radius_mm: r_in,
            k_factor: k_fac,
            bend_relief_width_mm: 2.5,
            bend_relief_depth_mm: 2.5,
            mounting_flange_width_mm: 18.0,
            mounting_hole_diameter_mm: 4.0,
            mounting_holes_per_flange: n_holes,
            vent_slot_count: n_vents,
            vent_slot_width_mm: 3.5,
            vent_slot_height_mm: 16.0,
            lid_clearance_mm: 0.5,
            lid_lip_height_mm: 12.0,
            bend_segments: 6,
            stock_sheet: StockSheetSpec::from_preset(StockSheetPreset::Metric1000x2000, 10.0),
            laser_kerf_mm: 0.5,
            batch_quantity: 1,
        };
        let res = build_sheet_metal_enclosure(&spec).unwrap();
        let expected_euler = 2 - 2 * ((n_holes * 2 + n_vents * 2) as i64);
        prop_assert!(res.report.body_watertight);
        prop_assert!(res.report.lid_watertight);
        prop_assert!(res.report.assembly_watertight);
        prop_assert_eq!(res.report.body_euler, expected_euler);
        prop_assert_eq!(res.report.lid_euler, 2);
        prop_assert!(res.report.body_volume_mm3 > 0.0);
        prop_assert!(res.report.nest_zero_overlaps);
        prop_assert!(res.report.nest_within_bounds);
        prop_assert!(validate_dxf_r12(&res.body_dxf).unwrap().valid);
    }

    #[test]
    fn prop_geartrain_ratio_power_and_lewis_invariants(
        z1 in 12u32..32,
        z2 in 24u32..64,
        z3 in 12u32..28,
        z4 in 24u32..60,
        m1 in 1.5f64..4.0,
        beta in 0.0f64..30.0,
        rpm in 200.0f64..3000.0,
        torque in 5.0f64..100.0
    ) {
        let kind1 = if beta < 1.0 {
            GearStageKind::Spur
        } else {
            GearStageKind::Helical { helix_angle_deg: beta }
        };
        let res = synthesize_compound_gear_train(&CompoundGearTrainSpec {
            name: "prop_gt".into(),
            stages: vec![
                CompoundGearStageSpec {
                    name: "s1".into(),
                    kind: kind1,
                    module_mm: m1,
                    driver_teeth: z1,
                    driven_teeth: z2,
                    pressure_angle_deg: 20.0,
                    face_width_mm: 8.0 * m1,
                    bore_diameter_mm: 0.0,
                    efficiency: Some(0.98),
                    allowable_bending_stress_mpa: 250.0,
                    use_dynamic_factor: false,
                },
                CompoundGearStageSpec {
                    name: "s2".into(),
                    kind: GearStageKind::Spur,
                    module_mm: m1,
                    driver_teeth: z3,
                    driven_teeth: z4,
                    pressure_angle_deg: 20.0,
                    face_width_mm: 10.0 * m1,
                    bore_diameter_mm: 0.0,
                    efficiency: Some(0.97),
                    allowable_bending_stress_mpa: 250.0,
                    use_dynamic_factor: false,
                },
            ],
            input_rpm: rpm,
            input_torque_nm: torque,
            axial_stage_spacing_mm: 6.0,
            build_3d_assembly: false,
        }).unwrap();

        let exp_ratio = (z2 as f64 / z1 as f64) * (z4 as f64 / z3 as f64);
        prop_assert!((res.report.overall_ratio_magnitude - exp_ratio).abs() <= 1e-11 * exp_ratio);
        prop_assert!(
            (res.report.output_power_w - res.report.input_power_w * 0.98 * 0.97).abs()
                <= 1e-9 * res.report.input_power_w
        );
        prop_assert!(res.report.max_lewis_bending_stress_mpa > 0.0);
        prop_assert!(res.report.min_transverse_contact_ratio > 1.2);
        prop_assert!(res.report.all_contact_ratios_ok);
    }

    #[test]
    fn prop_step_ap242_analytical_cylinder_sphere_roundtrip(
        r in 5.0f64..50.0,
        h in 8.0f64..80.0
    ) {
        let cyl = export_step_ap242_analytical_cylinder(r, h, "prop_cyl").unwrap();
        let rt_c = verify_step_analytical_roundtrip(
            &cyl,
            std::f64::consts::PI * r * r * h,
            2.0 * std::f64::consts::PI * r * (r + h),
            36,
            0.015,
        ).unwrap();
        prop_assert!(rt_c.conserved);
        prop_assert!(rt_c.imported_watertight);
        prop_assert_eq!(rt_c.imported_euler, 2);

        let sph = export_step_ap242_analytical_sphere(r, "prop_sph").unwrap();
        let rt_s = verify_step_analytical_roundtrip(
            &sph,
            4.0 / 3.0 * std::f64::consts::PI * r.powi(3),
            4.0 * std::f64::consts::PI * r * r,
            36,
            0.02,
        ).unwrap();
        prop_assert!(rt_s.conserved);
        prop_assert!(rt_s.imported_watertight);
        prop_assert_eq!(rt_s.imported_euler, 2);
    }
}

#[test]
fn pass10_unit_frame_enclosure_geartrain_step_smoke() {
    // 1. 3D Frame FEA single-element UDL exact midspan moment check
    let sec = FrameSectionProperties::circular(0.08).unwrap();
    let rep = solve_frame_fea(&FrameFeaModelSpec {
        name: "unit_ss".into(),
        nodes: vec![
            FrameNode {
                id: "a".into(),
                position: Vec3::ZERO,
            },
            FrameNode {
                id: "b".into(),
                position: Vec3(4.0, 0.0, 0.0),
            },
        ],
        elements: vec![FrameBeamElement {
            id: "b1".into(),
            start_node: "a".into(),
            end_node: "b".into(),
            youngs_modulus: 200e9,
            shear_modulus: None,
            section: sec,
            yield_strength: Some(250e6),
            ref_up: None,
            roll_angle_deg: 0.0,
        }],
        supports: vec![
            FrameSupport::pinned_with_torsion_lock("a"),
            FrameSupport::roller_yz("b"),
        ],
        nodal_loads: vec![],
        distributed_loads: vec![FrameDistributedLoad {
            element_id: "b1".into(),
            load_per_length: Vec3(0.0, -2_000.0, 0.0),
            coord_system: LoadCoordSystem::Global,
        }],
        stations_per_element: 11,
    })
    .unwrap();
    assert!(rep.equilibrium.balanced);
    assert!((rep.elements[0].max_abs_moment_z - 4_000.0).abs() < 1e-9);

    // 2. Compound 3D gear train watertight bevel + spur assembly
    let gt = synthesize_compound_gear_train(&CompoundGearTrainSpec {
        name: "unit_gt_3d".into(),
        stages: vec![
            CompoundGearStageSpec {
                name: "s1".into(),
                kind: GearStageKind::Spur,
                module_mm: 2.0,
                driver_teeth: 16,
                driven_teeth: 32,
                pressure_angle_deg: 20.0,
                face_width_mm: 12.0,
                bore_diameter_mm: 8.0,
                efficiency: Some(0.98),
                allowable_bending_stress_mpa: 250.0,
                use_dynamic_factor: false,
            },
            CompoundGearStageSpec {
                name: "s2".into(),
                kind: GearStageKind::Bevel {
                    shaft_angle_deg: 90.0,
                },
                module_mm: 2.5,
                driver_teeth: 16,
                driven_teeth: 32,
                pressure_angle_deg: 20.0,
                face_width_mm: 14.0,
                bore_diameter_mm: 8.0,
                efficiency: Some(0.96),
                allowable_bending_stress_mpa: 250.0,
                use_dynamic_factor: false,
            },
        ],
        input_rpm: 1_200.0,
        input_torque_nm: 10.0,
        axial_stage_spacing_mm: 6.0,
        build_3d_assembly: true,
    })
    .unwrap();
    assert!(gt.report.all_gears_watertight);
    assert!(gt.report.assembly_watertight);
    assert!((gt.report.overall_ratio_magnitude - 4.0).abs() < 1e-12);

    // 3. STEP AP242 analytical cone frustum + torus + BSpline smoke
    let cone = export_step_ap242_analytical_cone_frustum(16.0, 8.0, 24.0, "unit_cone").unwrap();
    let rt_cone = verify_step_analytical_roundtrip(
        &cone,
        std::f64::consts::PI * 24.0 / 3.0 * (256.0 + 128.0 + 64.0),
        std::f64::consts::PI * (256.0 + 64.0 + 24.0 * (24.0_f64.hypot(8.0))),
        48,
        0.01,
    )
    .unwrap();
    assert!(rt_cone.conserved && rt_cone.imported_watertight);

    let tor = export_step_ap242_analytical_torus(24.0, 7.0, "unit_torus").unwrap();
    let rt_tor = verify_step_analytical_roundtrip(
        &tor,
        2.0 * std::f64::consts::PI * std::f64::consts::PI * 24.0 * 49.0,
        4.0 * std::f64::consts::PI * std::f64::consts::PI * 24.0 * 7.0,
        48,
        0.02,
    )
    .unwrap();
    assert!(rt_tor.conserved && rt_tor.imported_watertight && rt_tor.imported_euler == 0);
}

// =============================================================================
// 15. Pass 11 Proptest Fuzzing & Unit Tests: 2D CST FEA, Helical Springs, Bolted Flanges
// =============================================================================

proptest! {
    #[test]
    fn prop_plane_fea_uniaxial_tension_and_pure_shear_patch_exact(
        w in 20.0f64..150.0,
        h in 15.0f64..100.0,
        t in 1.0f64..12.0,
        e_mpa in 50_000.0f64..250_000.0,
        nu in 0.05f64..0.44,
        sigma0 in 10.0f64..250.0,
        tau0 in 10.0f64..150.0
    ) {
        // 1. Plane-Stress uniaxial tension patch test
        let mesh = generate_rect_plate_mesh(
            w, h, 3, 2, t, e_mpa, nu, Some(400.0), DiagonalPattern::Alternating
        ).unwrap();
        let sups: Vec<PlaneSupport> = mesh.left_edge.iter().enumerate().map(|(i, id)| {
            if i == 0 { PlaneSupport::fixed(id) } else { PlaneSupport::roller_y(id) }
        }).collect();
        let trs = PlaneMesh2D::edge_tractions_on(&mesh.right_edge, sigma0, 0.0, t);
        let spec_ps = mesh.clone().into_model_spec(
            "prop_uniaxial_ps",
            PlaneAnalysisMode::PlaneStress,
            sups.clone(),
            vec![],
            trs.clone(),
        );
        let rep_ps = solve_plane_fea(&spec_ps).unwrap();
        prop_assert!(rep_ps.equilibrium.balanced);
        let exp_ex = sigma0 / e_mpa;
        let exp_ey = -nu * exp_ex;
        for el in &rep_ps.elements {
            prop_assert!((el.stress_x - sigma0).abs() <= 1e-8 * sigma0);
            prop_assert!(el.stress_y.abs() <= 1e-8 * sigma0);
            prop_assert!(el.shear_stress_xy.abs() <= 1e-8 * sigma0);
            prop_assert!((el.strain_x - exp_ex).abs() <= 1e-9 * exp_ex);
            prop_assert!((el.strain_y - exp_ey).abs() <= 1e-9 * exp_ex);
            prop_assert!((el.von_mises_stress - sigma0).abs() <= 1e-8 * sigma0);
        }

        // 2. Plane-Strain uniaxial comparison: exact (1 - nu^2) axial compliance & sigma_z = nu*sigma_x
        let spec_pe = mesh.clone().into_model_spec(
            "prop_uniaxial_pe",
            PlaneAnalysisMode::PlaneStrain,
            sups,
            vec![],
            trs,
        );
        let rep_pe = solve_plane_fea(&spec_pe).unwrap();
        prop_assert!(rep_pe.equilibrium.balanced);
        let el_pe = &rep_pe.elements[0];
        prop_assert!((el_pe.strain_x / exp_ex - (1.0 - nu * nu)).abs() < 1e-9);
        prop_assert!((el_pe.stress_z - nu * sigma0).abs() <= 1e-8 * sigma0);

        // 3. Pure shear patch test: s1 = +tau0, s2 = -tau0, vm = sqrt(3)*tau0
        let sups_sh = vec![
            PlaneSupport::fixed(&mesh.bottom_edge[0]),
            PlaneSupport::roller_x(mesh.bottom_edge.last().unwrap()),
        ];
        let mut trs_sh = Vec::new();
        trs_sh.extend(PlaneMesh2D::edge_tractions_on(&mesh.top_edge, tau0, 0.0, t));
        trs_sh.extend(PlaneMesh2D::edge_tractions_on(&mesh.bottom_edge, -tau0, 0.0, t));
        trs_sh.extend(PlaneMesh2D::edge_tractions_on(&mesh.right_edge, 0.0, tau0, t));
        trs_sh.extend(PlaneMesh2D::edge_tractions_on(&mesh.left_edge, 0.0, -tau0, t));
        let spec_sh = mesh.into_model_spec(
            "prop_shear",
            PlaneAnalysisMode::PlaneStress,
            sups_sh,
            vec![],
            trs_sh,
        );
        let rep_sh = solve_plane_fea(&spec_sh).unwrap();
        prop_assert!(rep_sh.equilibrium.balanced);
        let exp_vm_sh = 3.0_f64.sqrt() * tau0;
        for el in &rep_sh.elements {
            prop_assert!((el.shear_stress_xy - tau0).abs() <= 1e-7 * tau0);
            prop_assert!((el.principal_s1 - tau0).abs() <= 1e-7 * tau0);
            prop_assert!((el.principal_s2 + tau0).abs() <= 1e-7 * tau0);
            prop_assert!((el.von_mises_stress - exp_vm_sh).abs() <= 1e-7 * exp_vm_sh);
        }
    }

    #[test]
    fn prop_plane_fea_plate_with_hole_kt_and_svg_deterministic(
        w in 80.0f64..180.0,
        h in 60.0f64..140.0,
        r_frac in 0.12f64..0.28,
        sigma0 in 20.0f64..180.0,
        nu in 0.15f64..0.40
    ) {
        let r = r_frac * w.min(h);
        let mesh = generate_plate_with_hole_mesh(
            w, h, r, 7, 6, 4.0, 200_000.0, nu, Some(500.0)
        ).unwrap();
        let mid = mesh.left_edge.len() / 2;
        let sups: Vec<PlaneSupport> = mesh.left_edge.iter().enumerate().map(|(i, id)| {
            if i == mid { PlaneSupport::fixed(id) } else { PlaneSupport::roller_y(id) }
        }).collect();
        let trs = PlaneMesh2D::edge_tractions_on(&mesh.right_edge, sigma0, 0.0, 4.0);
        let spec = mesh.into_model_spec("prop_hole", PlaneAnalysisMode::PlaneStress, sups, vec![], trs);
        let rep = solve_plane_fea(&spec).unwrap();
        prop_assert!(rep.equilibrium.balanced);
        let kt = rep.max_von_mises_stress / sigma0;
        prop_assert!(kt > 2.0, "expected stress concentration Kt > 2.0, got {kt}");
        let opts = PlaneSvgOptions::default();
        let svg1 = export_plane_fea_svg(&spec, &rep, &opts).unwrap();
        let svg2 = export_plane_fea_svg(&spec, &rep, &opts).unwrap();
        prop_assert_eq!(&svg1, &svg2);
        prop_assert!(svg1.contains("id=\"contour-mesh\""));
        prop_assert!(svg1.contains("id=\"colorbar\""));
    }

    #[test]
    fn prop_spring_compression_and_torsion_formulas_and_watertight_3d(
        d in 1.2f64..6.0,
        c_idx in 4.0f64..12.0,
        na in 3.0f64..7.0,
        pitch_mult in 1.5f64..3.5,
        load_frac in 0.15f64..0.70,
        min_frac in 0.0f64..0.5
    ) {
        let big_d = d * c_idx;
        let ls = d * (na + 2.0);
        let l0 = ls + na * d * (pitch_mult - 1.0) + 2.0 * d;
        let mat = SpringMaterialSpec::from_preset(SpringMaterialPreset::MusicWireA228);
        let exp_kw = (4.0 * c_idx - 1.0) / (4.0 * c_idx - 4.0) + 0.615 / c_idx;
        let exp_k = mat.shear_modulus_mpa * d.powi(4) / (8.0 * big_d.powi(3) * na);
        let f_solid = exp_k * (l0 - ls);
        let f_max = f_solid * load_frac;
        let f_min = f_max * min_frac;

        let comp = design_compression_spring(&CompressionSpringSpec {
            name: "prop_comp".into(),
            wire_diameter_mm: d,
            mean_diameter_mm: big_d,
            active_coils: na,
            free_length_mm: l0,
            end_style: CompressionEndStyle::SquaredGround,
            end_condition: SpringEndCondition::FixedFixed,
            material: mat.clone(),
            min_load_n: f_min,
            max_load_n: f_max,
            left_handed: false,
            segments_per_turn: 14,
            wire_segments: 8,
            build_3d_mesh: true,
        }).unwrap();
        let rc = &comp.report;
        prop_assert!((rc.spring_index_c - c_idx).abs() < 1e-10);
        prop_assert!((rc.wahl_factor_kw - exp_kw).abs() < 1e-10);
        prop_assert!((rc.spring_rate_n_per_mm - exp_k).abs() <= 1e-10 * exp_k);
        let exp_tau = exp_kw * 8.0 * f_max * big_d / (PI * d.powi(3));
        prop_assert!((rc.tau_max_mpa - exp_tau).abs() <= 1e-10 * exp_tau);
        prop_assert!(!rc.clashes_solid);
        prop_assert!(rc.mesh_watertight);
        prop_assert_eq!(rc.mesh_euler, Some(2));
        prop_assert!(rc.goodman_fatigue_safety_factor.unwrap() > 0.0);

        let tors = design_torsion_spring(&TorsionSpringSpec {
            name: "prop_tors".into(),
            wire_diameter_mm: d,
            mean_diameter_mm: big_d,
            body_coils: na,
            coil_pitch_mm: Some(1.12 * d),
            leg1_length_mm: 2.0 * big_d,
            leg2_length_mm: 2.0 * big_d,
            material: mat,
            min_torque_n_mm: 10.0,
            max_torque_n_mm: 100.0,
            left_handed: false,
            segments_per_turn: 14,
            wire_segments: 8,
            build_3d_mesh: true,
        }).unwrap();
        let rt = &tors.report;
        prop_assert!(rt.mesh_watertight);
        prop_assert_eq!(rt.mesh_euler, Some(2));
        prop_assert!(rt.wound_mean_diameter_mm < big_d);
        prop_assert!(rt.inner_curvature_factor_ki > 1.0);
    }

    #[test]
    fn prop_flange_asme_invariants_and_watertight_euler_3d(
        bore in 45.0f64..110.0,
        nb_idx in 0usize..3,
        tf in 12.0f64..28.0,
        has_hub in prop::bool::ANY,
        p_int in 0.0f64..3.5,
        torque_nm in 0.0f64..400.0
    ) {
        let nb = match nb_idx {
            0 => 4usize,
            1 => 6usize,
            _ => 8usize,
        };
        let bolt_size = if bore < 70.0 { "M10" } else { "M12" };
        let g_in = bore + 6.0;
        let g_out = g_in + 26.0;
        let hub_od = if has_hub { bore + 18.0 } else { 0.0 };
        let hub_h = if has_hub { 14.0 } else { 0.0 };
        let bcd = g_out + 24.0;
        let od = bcd + 34.0;

        let res = design_bolted_flange(&BoltedFlangeSpec {
            name: "prop_flange".into(),
            bore_diameter_mm: bore,
            outer_diameter_mm: od,
            flange_thickness_mm: tf,
            hub_outer_diameter_mm: hub_od,
            hub_height_mm: hub_h,
            bolt_circle_diameter_mm: Some(bcd),
            bolt_count: nb,
            bolt_size: bolt_size.into(),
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
                inner_diameter_mm: g_in,
                outer_diameter_mm: g_out,
                thickness_mm: 3.0,
                youngs_modulus_mpa: 1_500.0,
                min_seating_pressure_mpa: 15.0,
                max_crush_pressure_mpa: 220.0,
                gasket_factor_m: 2.5,
            },
            internal_pressure_mpa: p_int,
            external_axial_tension_n: 0.0,
            external_shear_force_n: 0.0,
            external_torque_nm: torque_nm,
            external_bending_moment_nm: 0.0,
            include_washers: false,
            sector_subdivisions: 4,
            build_3d_assembly: true,
        }).unwrap();
        let r = &res.report;
        let exp_euler = -2 * (nb as i64);
        prop_assert!(r.all_components_watertight);
        prop_assert_eq!(r.lower_flange_euler, Some(exp_euler));
        prop_assert_eq!(r.upper_flange_euler, Some(exp_euler));
        prop_assert_eq!(r.gasket_euler, Some(0));
        prop_assert!(r.joint_stiffness_factor_c > 0.0 && r.joint_stiffness_factor_c < 1.0);
        // Exact force balance: F_b - F_m == P_bolt
        let force_diff = r.operating_bolt_tension_n - r.residual_clamp_per_bolt_n;
        prop_assert!(
            (force_diff - r.peak_axial_load_per_bolt_n).abs()
                <= 1e-8 * r.bolt_preload_n.max(1.0)
        );
        let low_vol = r.lower_flange_volume_mm3.unwrap();
        let vol_err = (low_vol - r.analytical_single_flange_volume_mm3).abs()
            / r.analytical_single_flange_volume_mm3;
        prop_assert!(vol_err < 0.035, "vol_err={vol_err}");
    }
}

#[test]
fn pass11_unit_plane_fea_spring_flange_smoke() {
    // 1. Notched plate CST FEA + SVG
    let mesh = generate_notched_plate_mesh(
        100.0,
        50.0,
        10.0,
        6.0,
        5,
        10,
        4.0,
        200_000.0,
        0.30,
        Some(300.0),
    )
    .unwrap();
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
    let trs = PlaneMesh2D::edge_tractions_on(&mesh.right_edge, 80.0, 0.0, 4.0);
    let spec = mesh.into_model_spec(
        "unit_notch",
        PlaneAnalysisMode::PlaneStress,
        sups,
        vec![],
        trs,
    );
    let rep = solve_plane_fea(&spec).unwrap();
    assert!(rep.equilibrium.balanced);
    assert!(rep.max_von_mises_stress / 80.0 > 2.0);
    let svg = export_plane_fea_svg(&spec, &rep, &PlaneSvgOptions::default()).unwrap();
    assert!(svg.contains("<svg") && svg.contains("id=\"contour-mesh\""));

    // 2. Watertight 3D compression spring
    let sp = design_compression_spring(&CompressionSpringSpec {
        name: "unit_spring".into(),
        wire_diameter_mm: 3.0,
        mean_diameter_mm: 24.0,
        active_coils: 6.0,
        free_length_mm: 60.0,
        end_style: CompressionEndStyle::SquaredGround,
        end_condition: SpringEndCondition::FixedFixed,
        material: SpringMaterialSpec::default(),
        min_load_n: 20.0,
        max_load_n: 120.0,
        left_handed: false,
        segments_per_turn: 20,
        wire_segments: 12,
        build_3d_mesh: true,
    })
    .unwrap();
    assert!(sp.report.design_safe && sp.report.mesh_watertight && sp.report.mesh_euler == Some(2));

    // 3. Watertight 3D raised-hub bolted flange
    let fl = design_bolted_flange(&BoltedFlangeSpec {
        name: "unit_flange".into(),
        bore_diameter_mm: 60.0,
        outer_diameter_mm: 165.0,
        flange_thickness_mm: 18.0,
        hub_outer_diameter_mm: 84.0,
        hub_height_mm: 16.0,
        bolt_circle_diameter_mm: Some(132.0),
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
            youngs_modulus_mpa: 1_500.0,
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
        sector_subdivisions: 5,
        build_3d_assembly: true,
    })
    .unwrap();
    assert!(fl.report.joint_safe && fl.report.all_components_watertight);
    assert_eq!(fl.report.lower_flange_euler, Some(-12));
}

// =============================================================================
// Pass 12: Parametric Disk Cam & Follower Synthesizer,
//          1D/3D Modified-RSS & Xoshiro256**/PCG64 Monte Carlo Tolerance Stack-Up,
//          and Watertight Mesh Healing & Hole-Filling Engine
// =============================================================================

#[test]
fn pass12_unit_disk_cam_tolerance_and_mesh_repair_smoke() {
    // 1. Disk cam synthesis across all 4 motion laws + continuity + watertight 3D + DXF R12
    for (law, exp_cont_a, exp_cont_j) in [
        (CamMotionLaw::SimpleHarmonic, false, false),
        (CamMotionLaw::Cycloidal, true, false),
        (CamMotionLaw::Polynomial345, true, false),
        (CamMotionLaw::Polynomial4567, true, true),
    ] {
        let spec = DiskCamSpec::rise_dwell_return_dwell(
            format!("unit_{law:?}"),
            law,
            45.0,
            15.0,
            120.0,
            60.0,
            120.0,
            60.0,
            14.0,
            16.0,
            120.0,
            CamFollowerKind::Roller {
                roller_radius_mm: 8.0,
                offset_mm: 0.0,
            },
            180,
        );
        let res = synthesize_disk_cam(&spec).unwrap();
        let r = &res.report;
        assert_eq!(r.acceleration_continuous, exp_cont_a, "law={law:?}");
        assert_eq!(r.finite_jerk, exp_cont_a, "law={law:?}");
        assert_eq!(r.jerk_continuous, exp_cont_j, "law={law:?}");
        assert!(
            r.pressure_angle_ok,
            "law={law:?} alpha={}",
            r.max_pressure_angle_deg
        );
        assert!(
            r.undercut_safe,
            "law={law:?} rho_min={}",
            r.min_convex_pitch_curvature_radius_mm
        );
        assert!(r.mesh_watertight);
        assert_eq!(r.mesh_euler_characteristic, Some(0));
        let mv = r.mesh_volume_mm3.unwrap();
        assert!((mv - r.analytical_volume_mm3).abs() / r.analytical_volume_mm3 < 1e-3);

        let dxf = export_disk_cam_dxf(&res).unwrap();
        assert!(validate_dxf_r12(&dxf).unwrap().valid);
        let svg = export_disk_cam_svg(&res).unwrap();
        assert!(svg.contains("<svg") && svg.contains("id=\"cam-profile\""));
    }

    // 2. Tolerance stack-up 100k Xoshiro256** & PCG64 + exact normal erfc DPMO + sensitivity ranking
    let dpmo_3s = normal_dpmo(10.0, 1.0, Some(7.0), Some(13.0));
    assert!((dpmo_3s - 2699.796063).abs() < 1e-3, "dpmo_3s={dpmo_3s}");
    let dpmo_4s = normal_dpmo(10.0, 1.0, Some(6.0), Some(14.0));
    assert!((dpmo_4s - 63.342484).abs() < 1e-3, "dpmo_4s={dpmo_4s}");

    let tol_spec = ToleranceChainSpec {
        name: "unit_100k_stack".into(),
        contributors: vec![
            ToleranceContributor {
                name: "housing".into(),
                nominal: 100.0,
                upper_dev: 0.12,
                lower_dev: -0.12,
                sensitivity: 1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "spacer".into(),
                nominal: 60.0,
                upper_dev: 0.06,
                lower_dev: -0.06,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
            ToleranceContributor {
                name: "washer".into(),
                nominal: 39.0,
                upper_dev: 0.03,
                lower_dev: -0.03,
                sensitivity: -1.0,
                direction_3d: None,
                distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
            },
        ],
        spec_min: Some(0.82),
        spec_max: Some(1.18),
        monte_carlo_samples: 100_000,
        seed: 20261210,
        modified_rss_factor: 1.5,
        prng: MonteCarloPrng::Xoshiro256StarStar,
    };
    let rep = analyze_tolerance_stack_1d(&tol_spec).unwrap();
    assert!((rep.nominal_sum - 1.0).abs() < 1e-12);
    assert!(rep.wc_min <= rep.modified_rss_min && rep.modified_rss_min <= rep.rss_min_3sigma);
    assert!(rep.rss_max_3sigma <= rep.modified_rss_max && rep.modified_rss_max <= rep.wc_max);
    assert!((rep.mc_std_dev - rep.rss_sigma).abs() / rep.rss_sigma < 0.015);
    assert_eq!(rep.sensitivity_ranking[0].name, "housing");
    assert_eq!(rep.sensitivity_ranking[1].name, "spacer");
    assert_eq!(rep.sensitivity_ranking[2].name, "washer");
    let var_sum: f64 = rep.sensitivity_ranking.iter().map(|s| s.variance_pct).sum();
    assert!((var_sum - 100.0).abs() < 1e-9);

    // 3. Watertight mesh healing: noisy duplicate vertices + degenerates + flipped faces + open hole
    let mut box_m = make_box(20.0, 15.0, 10.0, false);
    // Remove 2 triangles forming one planar face (4-edge open hole)
    box_m.triangles.pop();
    box_m.triangles.pop();
    // Flip 3 remaining triangles
    for idx in [0usize, 3, 6] {
        box_m.triangles[idx].swap(1, 2);
    }
    // Explode into unshared vertices with micro-noise + inject zero-area degenerate triangle
    let mut corrupt_verts = Vec::new();
    let mut corrupt_tris = Vec::new();
    for (ti, &[a, b, c]) in box_m.triangles.iter().enumerate() {
        let base = corrupt_verts.len();
        let eps = ((ti % 5) as f64 - 2.0) * 1e-7;
        corrupt_verts.push(box_m.vertices[a] + Vec3(eps, -eps, 0.5 * eps));
        corrupt_verts.push(box_m.vertices[b] + Vec3(-eps, eps, 0.25 * eps));
        corrupt_verts.push(box_m.vertices[c] + Vec3(0.5 * eps, 0.5 * eps, -eps));
        corrupt_tris.push([base, base + 1, base + 2]);
    }
    let d0 = corrupt_verts.len();
    corrupt_verts.push(Vec3(0.0, 0.0, 0.0));
    corrupt_verts.push(Vec3(5.0, 0.0, 0.0));
    corrupt_verts.push(Vec3(10.0, 0.0, 0.0));
    corrupt_tris.push([d0, d0 + 1, d0 + 2]);

    let corrupt = TriangleMesh {
        vertices: corrupt_verts,
        triangles: corrupt_tris,
    };
    let (healed, hrep) = heal_mesh(
        &corrupt,
        &MeshHealOptions {
            weld_tol: 1e-4,
            ..MeshHealOptions::default()
        },
    )
    .unwrap();
    assert!(hrep.watertight_proven);
    assert_eq!(hrep.after_open_edges, 0);
    assert_eq!(hrep.holes_filled, 1);
    assert!(hrep.dropped_degenerate_triangles >= 1);
    let m = analyze_mesh(&healed);
    assert!(m.watertight && m.signed_volume > 0.0);
    assert!((m.signed_volume - 3000.0).abs() < 1e-2);
    assert_eq!(m.euler_characteristic, 2);
}

proptest! {
    #[test]
    fn prop_disk_cam_motion_laws_derivatives_and_watertight_3d(
        law_idx in 0usize..4,
        rb in 35.0f64..75.0,
        lift in 4.0f64..14.0,
        rise_deg in 80.0f64..120.0,
        high_dwell_deg in 25.0f64..55.0,
        return_deg in 80.0f64..120.0,
        rr in 0.0f64..8.0,
        has_bore in prop::bool::ANY,
        u in 0.08f64..0.92
    ) {
        let law = match law_idx {
            0 => CamMotionLaw::SimpleHarmonic,
            1 => CamMotionLaw::Cycloidal,
            2 => CamMotionLaw::Polynomial345,
            _ => CamMotionLaw::Polynomial4567,
        };
        let low_dwell_deg = 360.0 - rise_deg - high_dwell_deg - return_deg;
        prop_assume!(low_dwell_deg >= 15.0);

        // Verify analytical derivatives against central finite differences
        let h = 1e-5;
        let (f0, fp, fpp, fppp) = eval_cam_motion_law(law, u).unwrap();
        let (fp_p, fp_1p, fpp_1p, _) = eval_cam_motion_law(law, u + h).unwrap();
        let (fp_m, fp_1m, fpp_1m, _) = eval_cam_motion_law(law, u - h).unwrap();
        prop_assert!((0.0..=1.0).contains(&f0));
        prop_assert!((fp - (fp_p - fp_m) / (2.0 * h)).abs() < 1e-5);
        prop_assert!((fpp - (fp_1p - fp_1m) / (2.0 * h)).abs() < 1e-4);
        prop_assert!((fppp - (fpp_1p - fpp_1m) / (2.0 * h)).abs() < 5e-3);

        let bore = if has_bore { (rb * 0.4).min(20.0) } else { 0.0 };
        let spec = DiskCamSpec::rise_dwell_return_dwell(
            "prop_cam",
            law,
            rb,
            lift,
            rise_deg,
            high_dwell_deg,
            return_deg,
            low_dwell_deg,
            10.0,
            bore,
            60.0,
            CamFollowerKind::Roller {
                roller_radius_mm: rr,
                offset_mm: 0.0,
            },
            72,
        );
        let res = synthesize_disk_cam(&spec).unwrap();
        let r = &res.report;
        let expect_cont_a = !matches!(law, CamMotionLaw::SimpleHarmonic);
        prop_assert_eq!(r.acceleration_continuous, expect_cont_a);
        prop_assert_eq!(r.finite_jerk, expect_cont_a);
        prop_assert_eq!(r.jerk_continuous, matches!(law, CamMotionLaw::Polynomial4567));
        prop_assert!((r.max_lift_mm - lift).abs() < 1e-6);
        prop_assert!(r.max_pressure_angle_deg > 0.0 && r.max_pressure_angle_deg < 90.0);
        if r.undercut_safe {
            prop_assert!(r.mesh_watertight);
            prop_assert_eq!(r.mesh_euler_characteristic, Some(if has_bore { 0 } else { 2 }));
            let mv = r.mesh_volume_mm3.unwrap();
            prop_assert!((mv - r.analytical_volume_mm3).abs() / r.analytical_volume_mm3.max(1.0) < 0.01);
        }
    }

    #[test]
    fn prop_tolerance_1d_3d_wc_rss_mrss_and_sensitivity_invariants(
        t1 in 0.02f64..0.25,
        t2 in 0.02f64..0.25,
        t3 in 0.02f64..0.25,
        cf in 1.0f64..2.0,
        prng_idx in 0usize..3,
        dist_idx in 0usize..3,
        seed in 1u64..100_000
    ) {
        let prng = match prng_idx {
            0 => MonteCarloPrng::Xoshiro256StarStar,
            1 => MonteCarloPrng::Pcg64,
            _ => MonteCarloPrng::SplitMix64,
        };
        let d2 = match dist_idx {
            0 => ToleranceDistribution::Normal { sigma_level: 3.0 },
            1 => ToleranceDistribution::Uniform,
            _ => ToleranceDistribution::Triangular,
        };
        let spec = ToleranceChainSpec {
            name: "prop_tol12".into(),
            contributors: vec![
                ToleranceContributor {
                    name: "c1".into(),
                    nominal: 60.0,
                    upper_dev: t1,
                    lower_dev: -t1,
                    sensitivity: 1.0,
                    direction_3d: Some([1.0, 0.0, 0.0]),
                    distribution: ToleranceDistribution::Normal { sigma_level: 3.0 },
                },
                ToleranceContributor {
                    name: "c2".into(),
                    nominal: 35.0,
                    upper_dev: t2,
                    lower_dev: -t2,
                    sensitivity: -1.0,
                    direction_3d: Some([0.0, 1.0, 0.0]),
                    distribution: d2,
                },
                ToleranceContributor {
                    name: "c3".into(),
                    nominal: 20.0,
                    upper_dev: t3,
                    lower_dev: -t3,
                    sensitivity: -1.0,
                    direction_3d: Some([0.0, 0.0, 1.0]),
                    distribution: ToleranceDistribution::Triangular,
                },
            ],
            spec_min: Some(4.5),
            spec_max: Some(5.5),
            monte_carlo_samples: 400,
            seed,
            modified_rss_factor: cf,
            prng,
        };
        let r1 = analyze_tolerance_stack_1d(&spec).unwrap();
        let r2 = analyze_tolerance_stack_1d(&spec).unwrap();
        prop_assert_eq!(&r1, &r2);
        prop_assert!(r1.wc_min <= r1.modified_rss_min + 1e-12);
        prop_assert!(r1.modified_rss_max <= r1.wc_max + 1e-12);
        // For Normal/Triangular/Uniform, check Modified RSS <= WC and >= min(WC, RSS)
        prop_assert!(r1.modified_rss_half_band <= 0.5 * r1.wc_total_band + 1e-12);
        prop_assert!(r1.analytical_dpmo >= 0.0 && r1.analytical_dpmo <= 1_000_000.0);
        prop_assert!(r1.mc_dpmo >= 0.0 && r1.mc_dpmo <= 1_000_000.0);
        let vsum: f64 = r1.sensitivity_ranking.iter().map(|s| s.variance_pct).sum();
        let wsum: f64 = r1.sensitivity_ranking.iter().map(|s| s.wc_pct).sum();
        prop_assert!((vsum - 100.0).abs() < 1e-6);
        prop_assert!((wsum - 100.0).abs() < 1e-6);
        for w in r1.sensitivity_ranking.windows(2) {
            prop_assert!(w[0].variance_pct >= w[1].variance_pct - 1e-12);
        }

        // 3D radial chain invariants
        let mut spec3 = spec;
        spec3.spec_min = None;
        spec3.spec_max = Some(0.45);
        let r3 = analyze_tolerance_stack_3d(&spec3).unwrap();
        prop_assert!(r3.modified_rss_radial_3sigma <= r3.wc_radial_bound + 1e-12);
        let v3sum: f64 = r3.sensitivity_ranking.iter().map(|s| s.variance_pct).sum();
        prop_assert!((v3sum - 100.0).abs() < 1e-6);
    }

    #[test]
    fn prop_mesh_repair_corrupted_solids_watertight_proof(
        sx in 6.0f64..50.0,
        sy in 6.0f64..50.0,
        sz in 6.0f64..50.0,
        tx in -250.0f64..250.0,
        ty in -250.0f64..250.0,
        tz in -250.0f64..250.0,
        hole_mode in 0usize..3,
        flip_mask in 0u32..4096
    ) {
        let mut base = make_box(sx, sy, sz, false);
        for v in &mut base.vertices {
            *v = *v + Vec3(tx, ty, tz);
        }
        // Create deterministic open hole(s):
        // 0: delete 1 triangle (3-edge hole)
        // 1: delete 2 triangles on right face (4-edge planar hole)
        // 2: delete 2 triangles on bottom face (0,1) + 2 triangles on top face (2,3) (two opposite 4-edge planar holes)
        let kept_tris: Vec<[usize; 3]> = base
            .triangles
            .iter()
            .enumerate()
            .filter(|&(idx, _)| match hole_mode {
                0 => idx != 11,
                1 => idx < 10,
                _ => idx >= 4,
            })
            .map(|(_, &t)| t)
            .collect();

        // Explode vertices with micro-noise + apply flip_mask + inject degenerate & duplicate triangles
        let mut verts = Vec::new();
        let mut tris = Vec::new();
        for (ti, &[a, b, c]) in kept_tris.iter().enumerate() {
            let v0 = verts.len();
            let j = (((ti as i32) % 3) - 1) as f64 * 1e-7;
            verts.push(base.vertices[a] + Vec3(j, -j, 0.5 * j));
            verts.push(base.vertices[b] + Vec3(-0.5 * j, j, j));
            verts.push(base.vertices[c] + Vec3(j, 0.5 * j, -j));
            if ((flip_mask >> (ti % 12)) & 1) == 1 {
                tris.push([v0, v0 + 2, v0 + 1]);
            } else {
                tris.push([v0, v0 + 1, v0 + 2]);
            }
        }
        // Duplicate first triangle + add collinear zero-area degenerate triangle
        if let Some(&first) = tris.first() {
            tris.push(first);
        }
        let d0 = verts.len();
        verts.push(Vec3(tx, ty, tz));
        verts.push(Vec3(tx + 1.0, ty, tz));
        verts.push(Vec3(tx + 2.0, ty, tz));
        tris.push([d0, d0 + 1, d0 + 2]);

        let corrupted = TriangleMesh {
            vertices: verts,
            triangles: tris,
        };
        let (healed, rep) = heal_mesh(
            &corrupted,
            &MeshHealOptions {
                weld_tol: 1e-4,
                ..MeshHealOptions::default()
            },
        )
        .unwrap();
        prop_assert!(rep.watertight_proven);
        prop_assert_eq!(rep.after_open_edges, 0);
        prop_assert_eq!(rep.after.metrics.non_manifold_edges, 0);
        prop_assert_eq!(rep.after.inconsistently_oriented_edges, 0);
        let m = analyze_mesh(&healed);
        prop_assert!(m.watertight);
        prop_assert!(m.signed_volume > 0.0);
        let exp_vol = sx * sy * sz;
        prop_assert!((m.signed_volume - exp_vol).abs() / exp_vol < 1e-4);
        prop_assert_eq!(m.euler_characteristic, 2);
    }
}

// =============================================================================
// 13. Pass 13 Unit & Property Tests: Composite CLT, 3-Axis Surface CAM, Drives
// =============================================================================

#[test]
fn clt_symmetric_quasi_isotropic_b_zero_and_fpf_exact() {
    let mat = CompositeMaterialPreset::CarbonEpoxyT3005208.properties();
    let spec = LaminateSpec::from_layup_code(
        "aero_quasi_iso",
        mat,
        "[0/45/-45/90]s",
        0.125,
        LaminateLoads {
            n_n_per_mm: [200.0, 0.0, 0.0],
            m_n_mm_per_mm: [0.0, 0.0, 0.0],
            delta_t_c: 0.0,
        },
    )
    .unwrap();
    let rep = solve_laminate(&spec).unwrap();
    assert_eq!(rep.ply_count, 8);
    assert!((rep.total_thickness_mm - 1.0).abs() < 1e-12);
    assert!(rep.is_layup_symmetric);
    assert!(rep.is_symmetric_matrix);
    assert!(rep.b_max_abs < 1e-10);
    assert!(rep.is_balanced);
    assert!(rep.is_quasi_isotropic_in_plane);
    assert!((rep.ex_eff_mpa - rep.ey_eff_mpa).abs() < 1e-6);
    let g_iso = rep.ex_eff_mpa / (2.0 * (1.0 + rep.nu_xy_eff));
    assert!((rep.gxy_eff_mpa - g_iso).abs() / g_iso < 1e-9);
    assert!(rep.equilibrium_residual < 1e-9);

    // Scaling by Tsai-Wu RF must hit FI == 1.0 exactly
    let rf_tw = rep.fpf_tsai_wu_rf.unwrap();
    let mut scaled = spec.clone();
    scaled.loads.n_n_per_mm[0] *= rf_tw;
    let rep_fpf = solve_laminate(&scaled).unwrap();
    assert!((rep_fpf.fpf_tsai_wu_max_fi - 1.0).abs() < 1e-9);
}

#[test]
fn surface_cam_dome_fillet_naca_zero_gouge_and_adversarial_detection() {
    let dome_spec = SurfaceCamJobSpec {
        name: "unit_dome".to_string(),
        target: SurfaceCamTarget::SphericalDome {
            sphere_radius_mm: 25.0,
            dome_height_mm: 12.0,
            base_z_mm: 0.0,
            margin_mm: 2.0,
        },
        tool: BallEndToolSpec {
            ball_radius_mm: 4.0,
            feed_rate_mm_min: 1200.0,
            plunge_rate_mm_min: 300.0,
            rapid_rate_mm_min: 3000.0,
            spindle_rpm: 12000.0,
            safe_z_clearance_mm: 10.0,
        },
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
    };
    let res = generate_surface_cam_toolpath(&dome_spec).unwrap();
    assert!(res.report.gouge_report.gouge_free);
    assert_eq!(res.report.gouge_report.gouge_count, 0);
    let exp_h = 4.0 - (16.0_f64 - 1.25 * 1.25).sqrt();
    assert!((res.report.theoretical_scallop_height_mm - exp_h).abs() < 1e-12);
    assert!(res.gcode.contains("G0 ") && res.gcode.contains("G1 "));

    // Intentionally gouge by shifting Z down 0.4 mm -> verifier MUST catch it
    let mut bad_passes = res.passes.clone();
    for p in &mut bad_passes {
        for pt in &mut p.points {
            pt.ball_center.2 -= 0.4;
            pt.tool_tip.2 -= 0.4;
        }
    }
    let bad_rep =
        verify_surface_toolpath_gouges(&dome_spec.target, 4.0, &bad_passes, 0.001, 48).unwrap();
    assert!(!bad_rep.gouge_free);
    assert!(bad_rep.gouge_count > 0);
    assert!((bad_rep.max_gouge_depth_mm - 0.4).abs() < 0.02);
}

#[test]
fn drives_planetary_and_belt_watertight_stl_step() {
    let pspec = PlanetaryDriveSpec {
        name: "unit_planet".to_string(),
        module_mm: 2.0,
        sun_teeth: 18,
        planet_teeth: 18,
        ring_teeth: 54,
        planet_count: 3,
        pressure_angle_deg: 20.0,
        face_width_mm: 12.0,
        ring_wall_thickness_mm: Some(6.0),
        sun_bore_diameter_mm: 10.0,
        planet_bore_diameter_mm: 8.0,
        backlash_module_fraction: 0.04,
        mode: PlanetaryDriveMode::RingFixedSunInput,
        input_rpm: 1200.0,
        input_torque_nm: 15.0,
        efficiency: Some(0.97),
        load_sharing_factor: None,
        allowable_bending_stress_mpa: 250.0,
        strict_assembly_constraints: true,
        build_3d_assembly: true,
    };
    let pres = synthesize_planetary_drive(&pspec).unwrap();
    assert!((pres.report.gear_ratio - 4.0).abs() < 1e-12);
    assert!(pres.report.constraints.all_valid);
    assert!(pres.report.all_parts_watertight);
    assert!(pres.report.assembly_watertight);
    assert!(pres.report.collision_free);

    // Belt drive watertight 3D + exact Euler-Eytelwein tensions
    let bspec = BeltDriveSpec {
        name: "unit_vbelt".to_string(),
        belt: BeltKind::vbelt_a(),
        driver_pitch_diameter_mm: 100.0,
        driven_pitch_diameter_mm: 200.0,
        driver_teeth: None,
        driven_teeth: None,
        geometry: BeltLengthSpec::CenterDistance {
            center_distance_mm: 350.0,
        },
        belt_count: 1,
        driver_rpm: 1500.0,
        transmitted_power_w: 1500.0,
        service_factor: 1.2,
        initial_tension_n: None,
        driver_bore_diameter_mm: 24.0,
        driven_bore_diameter_mm: 32.0,
        build_3d_assembly: true,
    };
    let bres = synthesize_belt_drive(&bspec).unwrap();
    assert!(bres.report.all_parts_watertight);
    assert!(bres.report.assembly_watertight);
    assert!(
        (bres.report.driver_wrap_angle_deg + bres.report.driven_wrap_angle_deg - 360.0).abs()
            < 1e-9
    );
    let c_inv = solve_open_belt_center_distance(100.0, 200.0, bres.report.pitch_length_mm).unwrap();
    assert!((c_inv - 350.0).abs() < 1e-9);
}

proptest! {
    #[test]
    fn prop_clt_symmetric_unsymmetric_abd_and_fpf_invariants(
        a0 in -90.0f64..90.0,
        a1 in -90.0f64..90.0,
        a2 in -90.0f64..90.0,
        a3 in -90.0f64..90.0,
        ply_t in 0.08f64..0.5,
        preset_idx in 0usize..6,
        nx in -300.0f64..300.0,
        ny in -300.0f64..300.0,
        nxy in -150.0f64..150.0,
        mx in -80.0f64..80.0,
        my in -80.0f64..80.0,
        mxy in -40.0f64..40.0
    ) {
        let preset = match preset_idx {
            0 => CompositeMaterialPreset::CarbonEpoxyT3005208,
            1 => CompositeMaterialPreset::CarbonEpoxyAs435016,
            2 => CompositeMaterialPreset::CarbonEpoxyIm78552,
            3 => CompositeMaterialPreset::EGlassEpoxy,
            4 => CompositeMaterialPreset::Kevlar49Epoxy,
            _ => CompositeMaterialPreset::IsotropicAl6061,
        };
        let mat = preset.properties();
        let loads = LaminateLoads {
            n_n_per_mm: [nx, ny, nxy],
            m_n_mm_per_mm: [mx, my, mxy],
            delta_t_c: 0.0,
        };
        let load_norm = nx.abs().max(ny.abs()).max(nxy.abs()).max(mx.abs()).max(my.abs()).max(mxy.abs());
        prop_assume!(load_norm > 1.0);

        // 1. Symmetric layup: [B] == 0, exact equilibrium, stress integration & Tsai-Wu / Tsai-Hill RF homogeneity
        let sym_spec = LaminateSpec::symmetric("prop_sym", mat.clone(), &[a0, a1, a2, a3], ply_t, loads);
        let sym = solve_laminate(&sym_spec).unwrap();
        prop_assert!(sym.is_layup_symmetric);
        prop_assert!(sym.is_symmetric_matrix);
        prop_assert!(sym.b_relative_norm < 1e-10);
        prop_assert!(sym.equilibrium_residual < 1e-6 * load_norm.max(1.0));
        for i in 0..3 {
            prop_assert!((sym.integrated_n[i] - loads.n_n_per_mm[i]).abs() < 1e-6 * load_norm.max(1.0));
            prop_assert!((sym.integrated_m[i] - loads.m_n_mm_per_mm[i]).abs() < 1e-6 * load_norm.max(1.0));
        }
        // Clapeyron identity: U = 0.5 * (N . eps0 + M . kappa)
        let ext_work = 0.5
            * (loads.n_n_per_mm[0] * sym.midplane_strain[0]
                + loads.n_n_per_mm[1] * sym.midplane_strain[1]
                + loads.n_n_per_mm[2] * sym.midplane_strain[2]
                + loads.m_n_mm_per_mm[0] * sym.curvature_per_mm[0]
                + loads.m_n_mm_per_mm[1] * sym.curvature_per_mm[1]
                + loads.m_n_mm_per_mm[2] * sym.curvature_per_mm[2]);
        prop_assert!((sym.strain_energy_per_area - ext_work).abs() <= 1e-7 * ext_work.abs().max(1.0));

        if let Some(rf_tw) = sym.fpf_tsai_wu_rf {
            prop_assert!(rf_tw > 0.0 && rf_tw.is_finite());
            let mut scaled = sym_spec.clone();
            for i in 0..3 {
                scaled.loads.n_n_per_mm[i] *= rf_tw;
                scaled.loads.m_n_mm_per_mm[i] *= rf_tw;
            }
            let r_fpf = solve_laminate(&scaled).unwrap();
            prop_assert!((r_fpf.fpf_tsai_wu_max_fi - 1.0).abs() < 1e-6);
        }
        if let Some(rf_th) = sym.fpf_tsai_hill_rf {
            prop_assert!(rf_th > 0.0 && rf_th.is_finite());
            let mut scaled = sym_spec;
            for i in 0..3 {
                scaled.loads.n_n_per_mm[i] *= rf_th;
                scaled.loads.m_n_mm_per_mm[i] *= rf_th;
            }
            let r_fpf = solve_laminate(&scaled).unwrap();
            prop_assert!((r_fpf.fpf_tsai_hill_max_fi - 1.0).abs() < 1e-6);
        }

        // 2. Unsymmetric 2-ply layup: exact [ABD] symmetry, equilibrium & reconstructed [N, M]
        let unsym_spec = LaminateSpec::from_angles("prop_unsym", mat, &[a0, a1], ply_t, loads);
        let unsym = solve_laminate(&unsym_spec).unwrap();
        for r in 0..6 {
            for c in 0..6 {
                let denom = unsym.abd_matrix[r][c].abs().max(1.0);
                prop_assert!((unsym.abd_matrix[r][c] - unsym.abd_matrix[c][r]).abs() <= 1e-10 * denom);
            }
        }
        for i in 0..3 {
            prop_assert!((unsym.integrated_n[i] - loads.n_n_per_mm[i]).abs() < 1e-6 * load_norm.max(1.0));
            prop_assert!((unsym.integrated_m[i] - loads.m_n_mm_per_mm[i]).abs() < 1e-6 * load_norm.max(1.0));
        }
    }

    #[test]
    fn prop_surface_cam_scallop_and_zero_gouge_invariants(
        ball_r in 2.0f64..10.0,
        step_frac in 0.15f64..0.85,
        kind_idx in 0usize..3,
        angle_deg in 0.0f64..90.0
    ) {
        let step = 2.0 * ball_r * step_frac;
        let h = ball_end_scallop_height(ball_r, step).unwrap();
        let exp_h = ball_r - (ball_r * ball_r - 0.25 * step * step).sqrt();
        prop_assert!((h - exp_h).abs() < 1e-11);
        let s_back = stepover_for_scallop(ball_r, h).unwrap();
        prop_assert!((s_back - step).abs() < 1e-9);

        let target = match kind_idx {
            0 => SurfaceCamTarget::SphericalDome {
                sphere_radius_mm: 20.0,
                dome_height_mm: 8.0,
                base_z_mm: 0.0,
                margin_mm: 1.5,
            },
            1 => SurfaceCamTarget::CylindricalFillet {
                fillet_radius_mm: 7.0,
                arc_half_width_mm: 5.5,
                width_x_mm: 16.0,
                length_y_mm: 14.0,
                base_z_mm: 0.0,
                concave: true,
            },
            _ => SurfaceCamTarget::SaddleParaboloid {
                width_x_mm: 16.0,
                length_y_mm: 16.0,
                coeff_x: 0.02,
                coeff_y: 0.02,
                base_z_mm: 5.0,
            },
        };
        let stepover = (step).clamp(3.0, 6.0).min(1.8 * ball_r);
        let spec = SurfaceCamJobSpec {
            name: "prop_scam".to_string(),
            target,
            tool: BallEndToolSpec {
                ball_radius_mm: ball_r,
                feed_rate_mm_min: 1000.0,
                plunge_rate_mm_min: 300.0,
                rapid_rate_mm_min: 3000.0,
                spindle_rpm: 12000.0,
                safe_z_clearance_mm: 8.0,
            },
            strategy: SurfaceCamStrategy::RasterParallel {
                stepover_mm: Some(stepover),
                target_scallop_mm: None,
                raster_angle_deg: angle_deg,
                zigzag: true,
                sample_step_mm: 4.0,
            },
            dialect: GCodeDialect::Grbl,
            chord_tolerance_mm: 0.0005,
            gouge_tolerance_mm: 0.002,
            verify_grid_resolution: 24,
        };
        let res = generate_surface_cam_toolpath(&spec).unwrap();
        prop_assert!(res.report.gouge_report.gouge_free);
        prop_assert_eq!(res.report.gouge_report.gouge_count, 0);
        prop_assert!(res.report.estimated_cycle_time_sec > 0.0);
        prop_assert!(res.gcode.contains("G0 ") && res.gcode.contains("G1 "));
    }

    #[test]
    fn prop_planetary_phasing_and_belt_tension_invariants(
        np in 2u32..=5,
        k_sun in 4u32..=10,
        k_planet in 4u32..=8,
        mode_idx in 0usize..6,
        d1 in 60.0f64..160.0,
        d2 in 80.0f64..320.0,
        c_extra in 40.0f64..300.0,
        rpm in 300.0f64..2400.0,
        power in 200.0f64..4000.0,
        mu in 0.20f64..0.42
    ) {
        // Construct guaranteed-valid phased planetary tooth counts: Zs = np * k_sun, Zp = np * k_planet (both >= 8)
        let zs = np * k_sun;
        let zp = np * k_planet;
        let zr = zs + 2 * zp;
        let chk = check_planetary_constraints(zs, zp, zr, np).unwrap();
        prop_assert!(chk.coaxial_ok);
        prop_assert!(chk.phasing_ok);
        if chk.planet_clearance_ok {
            let mode = match mode_idx {
                0 => PlanetaryDriveMode::RingFixedSunInput,
                1 => PlanetaryDriveMode::RingFixedCarrierInput,
                2 => PlanetaryDriveMode::CarrierFixedSunInput,
                3 => PlanetaryDriveMode::CarrierFixedRingInput,
                4 => PlanetaryDriveMode::SunFixedRingInput,
                _ => PlanetaryDriveMode::SunFixedCarrierInput,
            };
            let pspec = PlanetaryDriveSpec {
                name: "prop_planet".to_string(),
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
                input_rpm: rpm,
                input_torque_nm: 20.0,
                efficiency: Some(0.97),
                load_sharing_factor: None,
                allowable_bending_stress_mpa: 250.0,
                strict_assembly_constraints: true,
                build_3d_assembly: false,
            };
            let pr = synthesize_planetary_drive(&pspec).unwrap().report;
            // Exact Willis equation invariant: (ws - wc) * Zs + (wr - wc) * Zr == 0
            let willis_res = (pr.sun_rpm - pr.carrier_rpm) * (zs as f64)
                + (pr.ring_rpm - pr.carrier_rpm) * (zr as f64);
            prop_assert!(willis_res.abs() < 1e-7 * rpm.max(1.0));
            prop_assert!((pr.carrier_torque_nm - (pr.sun_torque_nm + pr.ring_torque_nm)).abs() < 1e-9);
        }

        // V-Belt geometry, inverse Newton center-distance, and Euler-Eytelwein tension invariants
        let c = 0.5 * (d1 + d2) + c_extra;
        let bspec = BeltDriveSpec {
            name: "prop_vbelt".to_string(),
            belt: BeltKind::VBelt {
                groove_angle_deg: 38.0,
                friction_coeff: mu,
                belt_mass_per_m_kg: 0.12,
                max_tension_n: 800.0,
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
            service_factor: 1.0,
            initial_tension_n: None,
            driver_bore_diameter_mm: 0.0,
            driven_bore_diameter_mm: 0.0,
            build_3d_assembly: false,
        };
        let br = synthesize_belt_drive(&bspec).unwrap().report;
        prop_assert!((br.driver_wrap_angle_deg + br.driven_wrap_angle_deg - 360.0).abs() < 1e-9);
        let c_inv = solve_open_belt_center_distance(d1, d2, br.pitch_length_mm).unwrap();
        prop_assert!((c_inv - c).abs() < 1e-7);
        let k_belt = br.capstan_ratio.unwrap();
        let actual_ratio = (br.tight_side_tension_t1_n - br.centrifugal_tension_n)
            / (br.slack_side_tension_t2_n - br.centrifugal_tension_n);
        prop_assert!((actual_ratio - k_belt).abs() / k_belt < 1e-8);
        let exp_dt = power / br.belt_speed_m_s;
        prop_assert!((br.tight_side_tension_t1_n - br.slack_side_tension_t2_n - exp_dt).abs() < 1e-7 * exp_dt.max(1.0));
    }
}

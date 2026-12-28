use rabbit_body::{
    joint_bend_correctives, measure_edge_strain, AnatomyProfile, BodyDynamics, BodyMotion, Joint,
    SkinCorrectiveError, BEND_CORRECTIVE_JOINTS, NUM_JOINTS,
};

fn near(a: f64, b: f64, eps: f64) {
    assert!((a - b).abs() <= eps, "{a} != {b} (tol {eps})");
}

// Four independent generic hinges. Left/right limbs are mirrored across X.
// Rest geometry is synthetic, not a medical model or importer fixture.
fn pose(bends_deg: [f64; 4]) -> [[f32; 3]; NUM_JOINTS] {
    let mut p = [[0.; 3]; NUM_JOINTS];
    for (i, (parent, joint, child)) in [
        (Joint::LeftShoulder, Joint::LeftElbow, Joint::LeftWrist),
        (Joint::RightShoulder, Joint::RightElbow, Joint::RightWrist),
        (Joint::LeftHip, Joint::LeftKnee, Joint::LeftAnkle),
        (Joint::RightHip, Joint::RightKnee, Joint::RightAnkle),
    ]
    .into_iter()
    .enumerate()
    {
        let angle = bends_deg[i].to_radians();
        let (sn, cs) = angle.sin_cos();
        let side = if i % 2 == 0 { 1. } else { -1. };
        let (a, b, c) = if i < 2 {
            (
                [side * 0.1, 1.3, 0.],
                [side * 0.4, 1.3, 0.],
                [side * (0.4 + 0.27 * cs), 1.3 + 0.27 * sn, 0.],
            )
        } else {
            (
                [side * 0.1, 1., 0.],
                [side * 0.1, 0.6, 0.],
                [side * 0.1, 0.6 - 0.4 * cs, 0.4 * sn],
            )
        };
        p[parent as usize] = a.map(|v| v as f32);
        p[joint as usize] = b.map(|v| v as f32);
        p[child as usize] = c.map(|v| v as f32);
    }
    p
}

fn rotate_translate(p: [f32; 3], angle: f64, shift: [f64; 3]) -> [f32; 3] {
    let [x, y, z] = p.map(f64::from);
    let (sn, cs) = angle.sin_cos();
    [
        x * cs - z * sn + shift[0],
        y + shift[1],
        x * sn + z * cs + shift[2],
    ]
    .map(|v| v as f32)
}

#[test]
fn straight_45_90_and_bent_rest_are_local_no_op_or_smooth_activation() {
    let straight = pose([0.; 4]);
    for (degrees, expected_weight) in [(0., 0.), (45., 0.5), (90., 1.), (160., 1.)] {
        let r = joint_bend_correctives(&straight, &pose([degrees; 4])).unwrap();
        assert_eq!(r.map(|x| x.joint), BEND_CORRECTIVE_JOINTS);
        for c in r {
            near(c.rest_flexion_rad, 0., 1e-10);
            near(c.flexion_rad, degrees.to_radians(), 1e-6);
            near(c.weight, expected_weight, 2e-6);
            assert!((0. ..=1.).contains(&c.weight));
            if degrees == 0. {
                assert_eq!(c.weight, 0.);
                assert_eq!(c.flexion_delta_rad, 0.);
            }
        }
        near(r[0].weight, r[1].weight, 1e-10);
        near(r[2].weight, r[3].weight, 1e-10);
    }
    let bent = pose([30.; 4]);
    let identical = joint_bend_correctives(&bent, &bent).unwrap();
    assert!(identical
        .iter()
        .all(|c| c.weight == 0. && c.flexion_delta_rad == 0.));
    assert!(joint_bend_correctives(&bent, &pose([10.; 4]))
        .unwrap()
        .iter()
        .all(|c| c.weight == 0.));
    for c in joint_bend_correctives(&bent, &pose([75.; 4])).unwrap() {
        near(c.flexion_delta_rad, 45_f64.to_radians(), 1e-6);
        near(c.weight, 0.5, 2e-6);
    }
    let independent = joint_bend_correctives(&straight, &pose([0., 90., 45., 30.])).unwrap();
    assert_eq!(independent[0].weight, 0.);
    near(independent[1].weight, 1., 1e-6);
    near(independent[2].weight, 0.5, 2e-6);
    assert!(independent[3].weight > 0. && independent[3].weight < 0.5);
}

#[test]
fn rigid_transforms_and_reflections_preserve_the_driver_and_monotonicity() {
    let rest = pose([0., 15., 30., 5.]);
    // Deterministic angle grid, not a sampled animation file. Assert the
    // invariance against transformations of only the current pose as well.
    let mut prev = [0.; 4];
    for deg in 0..=180 {
        let deg = f64::from(deg);
        let current = pose([deg; 4]);
        let base = joint_bend_correctives(&rest, &current).unwrap();
        for (c, last) in base.iter().zip(&mut prev) {
            assert!(c.weight >= *last - 1e-9);
            *last = c.weight;
        }
        for k in 0..9 {
            let transformed =
                current.map(|p| rotate_translate(p, f64::from(k) * 0.36, [0.3, -0.5, 0.7]));
            let reflected = transformed.map(|[x, y, z]| [-x, y, z]);
            for other in [transformed, reflected] {
                let other = joint_bend_correctives(&rest, &other).unwrap();
                for (a, b) in base.iter().zip(other) {
                    near(a.flexion_rad, b.flexion_rad, 2e-6);
                    near(a.weight, b.weight, 3e-6);
                }
            }
        }
    }
    for i in 0..50 {
        let transformed_rest =
            rest.map(|p| rotate_translate(p, f64::from(i) * 0.11, [0.3, -0.5, 0.7]));
        assert!(joint_bend_correctives(&rest, &transformed_rest)
            .unwrap()
            .iter()
            .all(|c| c.weight == 0.));
    }
}

#[test]
fn measured_edge_strain_collapse_compression_extension_and_bounds() {
    for (rest, current, expected) in [
        (0.01, 0.01, 0.),
        (0.01, 0.0075, -0.25),
        (0.02, 0.03, 0.5),
        (0.02, 0., -1.),
    ] {
        let m = measure_edge_strain(rest, current).unwrap();
        near(m.engineering_strain, expected, 1e-12);
        near(m.stretch_ratio, expected + 1., 1e-12);
        near(m.compression, (-expected).clamp(0., 1.), 1e-12);
        near(m.elongation, expected.clamp(0., 1.), 1e-12);
    }
    // Actual synthetic geometry: same topological edge before and after a
    // proper rigid transform. Exact integer-axis rotation preserves length.
    let a: [f64; 3] = [0.1, 0.2, 0.3];
    let b: [f64; 3] = [0.2, 0.4, 0.5];
    let length =
        |u: [f64; 3], v: [f64; 3]| (0..3).map(|i| (u[i] - v[i]).powi(2)).sum::<f64>().sqrt();
    let rotate = |[x, y, z]: [f64; 3]| [-y, x, z];
    assert_eq!(
        measure_edge_strain(length(a, b), length(rotate(a), rotate(b)))
            .unwrap()
            .compression,
        0.
    );
    for i in 0..=200 {
        let ratio = f64::from(i) / 100.;
        let m = measure_edge_strain(0.001, 0.001 * ratio).unwrap();
        assert!((0. ..=1.).contains(&m.compression));
        assert!((0. ..=1.).contains(&m.elongation));
        near(m.compression * m.elongation, 0., 1e-12);
        near(m.stretch_ratio, ratio, 1e-12);
    }
    let large = measure_edge_strain(1e-8, 10.).unwrap();
    assert_eq!(large.elongation, 1.);
    assert!(large.engineering_strain.is_finite() && large.engineering_strain > 1.);
    for (r, c) in [
        (0., 0.001),
        (-0.1, 1.),
        (f64::NAN, 1.),
        (0.01, -1.),
        (0.01, f64::INFINITY),
        (1e-9, 0.01),
        (0.1, 10.1),
    ] {
        assert_eq!(
            measure_edge_strain(r, c),
            Err(SkinCorrectiveError::InvalidEdgeLength)
        );
    }
}

#[test]
fn invalid_pose_is_rejected_without_fabricated_correctives() {
    let valid = pose([0.; 4]);
    let mut invalid = valid;
    invalid[Joint::LeftWrist as usize] = invalid[Joint::LeftElbow as usize];
    assert_eq!(
        joint_bend_correctives(&valid, &invalid),
        Err(SkinCorrectiveError::InvalidSegment(Joint::LeftElbow))
    );
    invalid = valid;
    invalid[Joint::RightAnkle as usize][1] = f32::NAN;
    assert_eq!(
        joint_bend_correctives(&invalid, &valid),
        Err(SkinCorrectiveError::InvalidPosition(Joint::RightAnkle))
    );
    invalid = valid;
    invalid[Joint::Head as usize][0] = f32::INFINITY;
    assert!(joint_bend_correctives(&valid, &invalid).is_err());
    invalid = valid.map(|p| p.map(|x| x * 1000.));
    assert!(joint_bend_correctives(&valid, &invalid).is_err());
}

#[test]
fn deterministic_at_matching_body_ticks_without_mutating_the_solver() {
    let profile = AnatomyProfile::reference();
    let rest = profile.rest_joints_m.map(|p| p.map(|x| x as f32));
    let mut a = BodyDynamics::with_anatomy(profile.clone()).unwrap();
    let mut b = BodyDynamics::with_anatomy(profile).unwrap();
    for motion in [BodyMotion::Walk, BodyMotion::Jump, BodyMotion::Stand] {
        for _ in 0..30 {
            a.advance(1. / 30., motion).unwrap();
            for _ in 0..4 {
                b.advance(1. / 120., motion).unwrap();
            }
            let c = joint_bend_correctives(&rest, a.joints()).unwrap();
            assert_eq!(c, joint_bend_correctives(&rest, b.joints()).unwrap());
            let metrics = a.body_metrics();
            assert_eq!(metrics.step_count, b.body_metrics().step_count);
            assert_eq!(a.joints(), b.joints());
            assert_eq!(
                metrics.tissues.map(|z| z.displacement_m),
                b.body_metrics().tissues.map(|z| z.displacement_m)
            );
            // Re-evaluating the same immutable input produces the same output.
            assert_eq!(c, joint_bend_correctives(&rest, a.joints()).unwrap());
        }
    }
}

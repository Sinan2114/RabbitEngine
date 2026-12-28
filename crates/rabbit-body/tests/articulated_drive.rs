use rabbit_body::*;

fn rig(n: usize) -> ArticulatedDrive {
    ArticulatedDrive::new(
        (0..n)
            .map(|i| ArticulatedJoint {
                parent: (i > 0).then(|| (i - 1) / 2),
                rest_offset_m: if i == 0 { [0.; 3] } else { [0.05, 0.02, -0.01] },
                response: if i % 4 == 0 {
                    JointResponse::Kinematic
                } else {
                    JointResponse::Spring {
                        frequency_hz: 8.,
                        damping_ratio: 0.8,
                    }
                },
                min_rotation_rad: [-0.7, -0.2, 0.],
                max_rotation_rad: [0.6, 0.3, 1.3],
                max_speed_rad_s: 5.,
            })
            .collect(),
    )
    .unwrap()
}
fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f64>().sqrt()
}
#[test]
fn full_52_joint_tree_is_deterministic_bounded_and_preserves_every_link() {
    let mut a = rig(52);
    let mut b = rig(52);
    let goals: Vec<_> = (0..52)
        .map(|i| [if i % 2 == 0 { 1. } else { -1. }, 0.25, 1.25])
        .collect();
    for _ in 0..120 {
        a.advance(1. / 120., &goals).unwrap();
    }
    for _ in 0..30 {
        b.advance(1. / 30., &goals).unwrap();
    }
    assert_eq!(a.angles_rad(), b.angles_rad());
    assert_eq!(a.velocities_rad_s(), b.velocities_rad_s());
    let m = a.metrics();
    assert_eq!(m.spring_joints + m.kinematic_joints, 52);
    assert_eq!(m.substeps, 2);
    assert_eq!(m.max_limit_violation_rad, 0.);
    assert!(m.max_speed_rad_s <= 5.);
    assert!((m.max_target_clamp_rad - 0.4).abs() < 1e-12);
    assert!(m.max_target_error_rad < 0.003);
    let fk = a
        .evaluate_fk([0.1, 1.2, 0.3], &[[0., 0., 0., 1.]; 52])
        .unwrap();
    assert_eq!(fk[0].position_m, [0.1, 1.2, 0.3]);
    let mut max_error: f64 = 0.;
    for (i, j) in a.joints().iter().enumerate().skip(1) {
        max_error = max_error.max(
            (dist(fk[i].position_m, fk[j.parent.unwrap()].position_m)
                - dist(j.rest_offset_m, [0.; 3]))
            .abs(),
        );
    }
    assert!(max_error < 1e-12);
    println!("52 joints: max link error {max_error:.3e}m, spring joints {}, kinematic {}, target residual {:.3e}rad",m.spring_joints,m.kinematic_joints,m.max_target_error_rad);
}

#[test]
fn hard_projection_reconciles_once_and_rejects_outside_bounds_atomically() {
    let mut d = rig(6);
    let goal = [[0.4, 0., 0.6]; 6];
    d.advance(1. / 120., &goal).unwrap();
    let mut actual = d.angles_rad().to_vec();
    actual[1] = [0.6, 0., 0.4];
    let mut invalid = actual.clone();
    invalid[1][0] = 0.7;
    let before = d.angles_rad().to_vec();
    assert_eq!(
        d.commit_projected(&invalid, 1. / 120.),
        Err(ArticulatedError::InvalidProjection)
    );
    assert_eq!(d.angles_rad(), before);
    d.commit_projected(&actual, 1. / 120.).unwrap();
    assert_eq!(d.angles_rad(), actual);
    assert_eq!(d.velocities_rad_s()[1][0], 0.); // outward at upper limit
    assert_eq!(d.metrics().external_projection_joints, 1);
    assert!(d.metrics().max_external_projection_rad > 0.1);
    assert_eq!(
        d.commit_projected(&actual, 1. / 120.),
        Err(ArticulatedError::InvalidProjection)
    );
}

#[test]
fn articulated_fk_rotation_vector_and_parent_local_bind() {
    let mut d = rig(3);
    d.settle(&[[0., 0., std::f64::consts::FRAC_PI_3], [0.; 3], [0.; 3]])
        .unwrap();
    let fk = d.evaluate_fk([0.; 3], &[[0., 0., 0., 1.]; 3]).unwrap();
    let offset = d.joints()[1].rest_offset_m;
    let a = std::f64::consts::FRAC_PI_3;
    let expected = [
        a.cos() * offset[0] - a.sin() * offset[1],
        a.sin() * offset[0] + a.cos() * offset[1],
        offset[2],
    ];
    assert!(dist(fk[1].position_m, expected) < 1e-12);
    assert_eq!(fk[1].position_m, fk[2].position_m);
}

#[test]
fn strong_high_frequency_overshoot_is_bounded_and_dt_errors_are_atomic() {
    let mut j = rig(2).joints()[1];
    j.parent = None;
    j.rest_offset_m = [0.; 3];
    j.response = JointResponse::Spring {
        frequency_hz: 60.,
        damping_ratio: 0.,
    };
    let mut d = ArticulatedDrive::new(vec![j]).unwrap();
    for k in 0..200 {
        let v = if k % 2 == 0 { 2. } else { -2. };
        d.advance(0.25, &[[v, v, v]]).unwrap();
        assert_eq!(d.metrics().max_limit_violation_rad, 0.);
        assert!(d.metrics().max_speed_rad_s <= 5.);
    }
    let before = (
        d.angles_rad().to_vec(),
        d.velocities_rad_s().to_vec(),
        d.metrics(),
    );
    assert!(d.advance(f64::NAN, &[[0.; 3]]).is_err());
    assert!(d.advance(0.26, &[[0.; 3]]).is_err());
    assert!(d.advance(0.25, &[[f64::INFINITY, 0., 0.]]).is_err());
    assert_eq!(
        before,
        (
            d.angles_rad().to_vec(),
            d.velocities_rad_s().to_vec(),
            d.metrics()
        )
    );
    d.settle(&[[0.; 3]]).unwrap();
    d.advance(1. / 480., &[[0.6, 0., 0.]]).unwrap();
    assert_eq!(d.metrics().substeps, 0);
    assert_eq!(d.angles_rad(), &[[0.; 3]]);
    d.advance(1. / 480., &[[0.6, 0., 0.]]).unwrap();
    assert_eq!(d.metrics().substeps, 1);
    assert!(d.angles_rad()[0][0] > 0.);
}

#[test]
fn invalid_hierarchy_bounds_and_pose_are_rejected() {
    let mut j = rig(2).joints().to_vec();
    j[1].parent = Some(1);
    assert!(matches!(
        ArticulatedDrive::new(j),
        Err(ArticulatedError::InvalidHierarchy)
    ));
    let mut j = rig(2).joints().to_vec();
    j[1].min_rotation_rad[0] = 0.1;
    assert!(matches!(
        ArticulatedDrive::new(j),
        Err(ArticulatedError::InvalidJoint)
    ));
    assert!(rig(2).evaluate_fk([0.; 3], &[[0.; 4]; 2]).is_err());
}

#[test]
fn identity_hard_projection_cannot_change_integrated_motion() {
    let mut a = rig(52);
    let mut b = rig(52);
    let target = [[0.4, 0., 0.6]; 52];
    for _ in 0..120 {
        a.advance(1. / 120., &target).unwrap();
        b.advance(1. / 120., &target).unwrap();
        let same = b.angles_rad().to_vec();
        b.commit_projected(&same, 1. / 120.).unwrap();
        assert_eq!(a.angles_rad(), b.angles_rad());
        assert_eq!(a.velocities_rad_s(), b.velocities_rad_s());
    }
}

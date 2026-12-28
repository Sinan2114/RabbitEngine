use rabbit_body::{
    sample_barbell_squat, solve_two_bone_ik, AnatomyProfile, BodyDynamics, BodyError, BodyMotion,
    BodyRig, Detail, Joint, SquatIkError, BARBELL_MASS_KG, BARBELL_SQUAT_PERIOD_S,
    TISSUE_FIXED_STEP_S,
};
use rabbit_contracts::SurfaceSource;

fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i] - b[i])
}
fn length(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}
fn distance(a: [f64; 3], b: [f64; 3]) -> f64 {
    length(sub(a, b))
}
fn near(a: f64, b: f64, e: f64) {
    assert!((a - b).abs() <= e, "{a} != {b} tol {e}");
}
fn angle(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dot = a.into_iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
    (dot / (length(a) * length(b))).clamp(-1., 1.).acos()
}

#[test]
fn strict_analytic_ik_preserves_segments_and_rejects_bad_goals() {
    let root = [0.; 3];
    let goal = [1., 0., 0.];
    let a = solve_two_bone_ik(root, goal, [0., 1., 0.], 0.75, 0.75).unwrap();
    near(distance(a.middle_m, root), 0.75, 1e-12);
    near(distance(a.middle_m, goal), 0.75, 1e-12);
    assert_eq!(a.end_m, goal);
    assert!(a.middle_m[1] > 0. && a.residual_m < 1e-12);
    let b = solve_two_bone_ik(root, goal, [0., -1., 0.], 0.75, 0.75).unwrap();
    assert_eq!(a.middle_m.map(|x| x.abs()), b.middle_m.map(|x| x.abs()));
    assert!(b.middle_m[1] < 0.);
    assert_eq!(
        solve_two_bone_ik(root, [2., 0., 0.], [0., 1., 0.], 0.75, 0.75),
        Err(SquatIkError::UnreachableTarget)
    );
    assert_eq!(
        solve_two_bone_ik(root, [0.1, 0., 0.], [0., 1., 0.], 0.75, 0.3),
        Err(SquatIkError::UnreachableTarget)
    );
    assert_eq!(
        solve_two_bone_ik(root, goal, [2., 0., 0.], 0.75, 0.75),
        Err(SquatIkError::DegeneratePole)
    );
    assert_eq!(
        solve_two_bone_ik(root, goal, [0., 1., 0.], 0., 0.75),
        Err(SquatIkError::InvalidInput)
    );
    assert!(solve_two_bone_ik(root, [f64::NAN, 0., 0.], [0., 1., 0.], 0.75, 0.75).is_err());
    let straight = solve_two_bone_ik(root, [1.5, 0., 0.], [2., 0., 0.], 0.75, 0.75).unwrap();
    assert_eq!(straight.middle_m, [0.75, 0., 0.]);
}

#[test]
fn full_cycle_preserves_limb_lengths_feet_virtual_grips_and_bar_path() {
    for p in [AnatomyProfile::reference(), AnatomyProfile::compact_adult()] {
        let top = sample_barbell_squat(&p, 0.).unwrap();
        let bottom = sample_barbell_squat(&p, 1.8).unwrap();
        let mut max_length_error = 0_f64;
        let mut max_ik_error = 0_f64;
        let mut max_bar_z_error = 0_f64;
        let mut max_foot_drift = 0_f64;
        let mut max_grip_error = 0_f64;
        let mut last_bar_y = top.metrics.bar_center_m[1];
        let mut max_knee_bend = 0_f64;
        for k in 0..=960 {
            let t = k as f64 * TISSUE_FIXED_STEP_S;
            let s = sample_barbell_squat(&p, t).unwrap();
            let m = s.metrics;
            let j = s.joints_m;
            assert!(j.iter().flatten().all(|n| n.is_finite()));
            assert!((0. ..1.).contains(&m.phase));
            assert!((0. ..=1.).contains(&m.depth_fraction));
            for seg in &p.segments {
                max_length_error = max_length_error
                    .max((distance(j[seg.a as usize], j[seg.b as usize]) - seg.length_m).abs());
            }
            for (i, (hip, knee, ankle, toe, wrist, hand)) in [
                (
                    Joint::LeftHip,
                    Joint::LeftKnee,
                    Joint::LeftAnkle,
                    Joint::LeftToe,
                    Joint::LeftWrist,
                    Joint::LeftHand,
                ),
                (
                    Joint::RightHip,
                    Joint::RightKnee,
                    Joint::RightAnkle,
                    Joint::RightToe,
                    Joint::RightWrist,
                    Joint::RightHand,
                ),
            ]
            .into_iter()
            .enumerate()
            {
                assert_eq!(j[ankle as usize], p.rest_joints_m[ankle as usize]);
                assert_eq!(j[toe as usize], p.rest_joints_m[toe as usize]);
                max_foot_drift = max_foot_drift
                    .max(distance(j[ankle as usize], top.joints_m[ankle as usize]))
                    .max(distance(j[toe as usize], top.joints_m[toe as usize]));
                let a = sub(j[knee as usize], j[hip as usize]);
                let b = sub(j[ankle as usize], j[knee as usize]);
                max_knee_bend = max_knee_bend.max(angle(a, b).to_degrees());
                assert!(j[knee as usize][2] > 0.5 * (j[hip as usize][2] + j[ankle as usize][2]));
                assert_eq!(j[wrist as usize], m.wrist_targets_m[i]);
                let hand_direction = sub(j[hand as usize], j[wrist as usize]);
                let virtual_grip = std::array::from_fn(|axis| {
                    j[wrist as usize][axis]
                        + hand_direction[axis] * m.virtual_grip_offset_m[i] / length(hand_direction)
                });
                max_grip_error = max_grip_error.max(distance(virtual_grip, m.grip_targets_m[i]));
                max_ik_error = max_ik_error
                    .max(m.hand_ik_residual_m[i])
                    .max(m.ankle_ik_residual_m[i]);
                near(m.grip_targets_m[i][1], m.bar_center_m[1], 1e-12);
                near(m.grip_targets_m[i][2], m.bar_center_m[2], 1e-12);
            }
            max_bar_z_error =
                max_bar_z_error.max((m.bar_center_m[2] - top.metrics.bar_center_m[2]).abs());
            assert_eq!(m.bar_axis_world, [1., 0., 0.]);
            assert_eq!(m.bar_mass_kg, BARBELL_MASS_KG);
            if t > 0.4 && t < 1.6 {
                assert!(m.bar_center_m[1] <= last_bar_y + 1e-12)
            }
            if t > 2.2 && t < 3.4 {
                assert!(m.bar_center_m[1] >= last_bar_y - 1e-12)
            }
            last_bar_y = m.bar_center_m[1];
        }
        assert_eq!(max_foot_drift, 0.);
        assert!(
            max_length_error < 1e-9
                && max_ik_error < 1e-9
                && max_grip_error < 1e-9
                && max_bar_z_error < 1e-10
        );
        assert!(max_knee_bend > 75. && max_knee_bend < 150.);
        assert!(top.metrics.bar_center_m[1] - bottom.metrics.bar_center_m[1] > 0.25);
        assert_eq!(
            sample_barbell_squat(&p, BARBELL_SQUAT_PERIOD_S).unwrap(),
            top
        );
        println!("{} pose_top_root={:.6} bottom_root={:.6} top_bar={:.6} bottom_bar={:.6} max_knee_deg={:.3} max_length_error_m={:.3e} max_ik_error_m={:.3e} grip_error_m={:.3e} foot_drift_m={max_foot_drift} bar_z_error_m={max_bar_z_error:.3e}",p.id,top.joints_m[0][1],bottom.joints_m[0][1],top.metrics.bar_center_m[1],bottom.metrics.bar_center_m[1],max_knee_bend,max_length_error,max_ik_error,max_grip_error);
    }
}

#[test]
fn cycle_phase_joins_are_smooth_and_loop_exactly() {
    let p = AnatomyProfile::reference();
    let d = |t| sample_barbell_squat(&p, t).unwrap().metrics.depth_fraction;
    for (t, expected) in [
        (0., 0.),
        (0.4, 0.),
        (1.6, 1.),
        (2.2, 1.),
        (3.4, 0.),
        (4., 0.),
    ] {
        near(d(t), expected, 1e-12);
        if t == 0. {
            continue;
        }
        let e = 1e-4;
        let before = d(t - e);
        let now = d(t);
        let after = d(t + e);
        assert!(((after - before) / (2. * e)).abs() < 1e-5);
        assert!(((after - 2. * now + before) / (e * e)).abs() < 0.01);
    }
    near(d(1.), 0.5, 1e-12);
    near(d(2.8), 0.5, 1e-12);
    assert!(sample_barbell_squat(&p, -1.).is_err());
    assert!(sample_barbell_squat(&p, f64::NAN).is_err());
}

#[test]
fn body_dynamics_and_surface_group_deterministically_and_support_nominal_bar() {
    let p = AnatomyProfile::reference();
    let mut a = BodyDynamics::with_anatomy(p.clone()).unwrap();
    let mut b = BodyDynamics::with_anatomy(p.clone()).unwrap();
    assert!(a.body_metrics().barbell_squat.is_none());
    let mut rig = BodyRig::with_anatomy(Detail::Far, p.clone()).unwrap();
    let mut lo = f64::INFINITY;
    let mut hi = 0_f64;
    for k in 1..=120 {
        a.advance(1. / 30., BodyMotion::BarbellSquat).unwrap();
        for _ in 0..4 {
            b.advance(1. / 120., BodyMotion::BarbellSquat).unwrap();
        }
        rig.advance(1. / 30., BodyMotion::BarbellSquat).unwrap();
        let m = a.body_metrics();
        let n = b.body_metrics();
        let r = rig.body_metrics();
        assert_eq!(m.barbell_squat, n.barbell_squat);
        assert_eq!(m.barbell_squat, r.barbell_squat);
        assert_eq!(m.step_count, n.step_count);
        assert_eq!(m.step_count, r.step_count);
        assert_eq!(a.joints(), b.joints());
        assert_eq!(a.joints(), rig.joints());
        assert_eq!(
            m.tissues.map(|t| t.displacement_m),
            n.tissues.map(|t| t.displacement_m)
        );
        assert!(m.floor_contact.iter().all(|x| *x));
        assert!(m.support_force_n.is_finite() && m.support_force_n >= 0.);
        near(
            m.contact_load_n.iter().sum::<f64>(),
            m.support_force_n,
            1e-8,
        );
        lo = lo.min(m.support_force_n);
        hi = hi.max(m.support_force_n);
        if k == 1 {
            near(
                m.support_force_n,
                (p.body.mass_kg + BARBELL_MASS_KG) * 9.80665,
                1e-6,
            );
            near(length(m.root_acceleration_m_s2), 0., 1e-10);
        }
        rig.topology().validate_frame(rig.frame()).unwrap();
    }
    assert_eq!(a.body_metrics().step_count, 960);
    assert_eq!(a.body_metrics().time_s, 4.);
    assert_eq!(a.body_metrics().barbell_squat.unwrap().phase, 0.);
    println!("nominal bar support estimate min_n={lo:.3} max_n={hi:.3}");
    a.advance(1. / 120., BodyMotion::Stand).unwrap();
    assert!(a.body_metrics().barbell_squat.is_none());
    assert!(a.body_metrics().support_force_n.is_finite());
}

#[test]
fn unreachable_rig_is_rejected_before_mutating_legacy_state() {
    let p = AnatomyProfile::reference();
    let mut j = p.rest_joints_m.map(|v| v.map(|a| a as f32));
    // Synthetic unusually short arms remain valid SI segments but cannot reach
    // the authored wide grip. This must not stretch bones or silently clamp.
    for sh in [5, 9] {
        for k in 1..=3 {
            j[sh + k] = j[sh];
            j[sh + k][1] -= 0.06 * k as f32;
        }
    }
    let q = AnatomyProfile::from_canonical_joints("short-arm-ik-fixture", p.body, j).unwrap();
    assert_eq!(
        sample_barbell_squat(&q, 0.),
        Err(SquatIkError::UnreachableTarget)
    );
    let mut d = BodyDynamics::with_anatomy(q).unwrap();
    let before = *d.joints();
    let time = d.body_metrics().time_s;
    assert_eq!(
        d.advance(1. / 120., BodyMotion::BarbellSquat),
        Err(BodyError::SquatIk)
    );
    assert_eq!(*d.joints(), before);
    assert_eq!(d.body_metrics().time_s, time);
    assert!(d.body_metrics().barbell_squat.is_none());
    d.advance(1. / 120., BodyMotion::Stand).unwrap();
    assert!(d.body_metrics().time_s > time);
}

#[test]
fn ready_setup_is_zero_time_and_matches_first_pose_and_surface() {
    let p = AnatomyProfile::reference();
    let top = sample_barbell_squat(&p, 0.).unwrap();
    let mut d = BodyDynamics::with_anatomy(p.clone()).unwrap();
    let mut rig = BodyRig::with_anatomy(Detail::Far, p.clone()).unwrap();
    let before = d.body_metrics();
    d.prepare_barbell_squat().unwrap();
    rig.prepare_barbell_squat().unwrap();
    let ready = d.body_metrics();
    assert_eq!(ready.step_count, before.step_count);
    assert_eq!(ready.time_s, before.time_s);
    assert_eq!(ready.barbell_squat, Some(top.metrics));
    assert_eq!(
        ready.tissues.map(|t| t.displacement_m),
        before.tissues.map(|t| t.displacement_m)
    );
    assert_eq!(*d.joints(), top.joints_m.map(|v| v.map(|a| a as f32)));
    assert_eq!(d.joints(), rig.joints());
    assert_eq!(rig.body_metrics().barbell_squat, Some(top.metrics));
    near(
        ready.support_force_n,
        (p.body.mass_kg + BARBELL_MASS_KG) * 9.80665,
        1e-8,
    );
    rig.topology().validate_frame(rig.frame()).unwrap();
    let mut auto = BodyRig::with_anatomy(Detail::Far, p).unwrap();
    auto.advance(TISSUE_FIXED_STEP_S / 2., BodyMotion::BarbellSquat)
        .unwrap();
    assert_eq!(auto.body_metrics().step_count, 0);
    assert_eq!(auto.joints(), rig.joints());
    assert_eq!(auto.frame().positions, rig.frame().positions);
}

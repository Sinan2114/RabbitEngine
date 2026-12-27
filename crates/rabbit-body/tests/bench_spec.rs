use rabbit_body::{ArmRig, BodyError, Detail, MAX_ANGLE_RAD};
use rabbit_contracts::SurfaceSource;
use std::f64::consts::FRAC_PI_2 as Q;
fn held(q: f64, load: f64, fps: usize) -> ArmRig {
    let mut rig = ArmRig::new(Detail::Far);
    for _ in 0..fps {
        rig.advance(1. / fps as f64, q, load).unwrap();
    }
    rig
}
#[test]
fn same_pose_different_load_reaches_surface_and_balances_external_moment() {
    let a = held(Q, 0., 60);
    let b = held(Q, 1., 60);
    let (ma, mb) = (a.metrics(), b.metrics());
    assert_eq!(a.wrist_center_m(), b.wrist_center_m());
    assert_eq!(a.topology().mesh_id, b.topology().mesh_id);
    assert!((mb.required_torque_nm - ma.required_torque_nm - 9.80665 * 0.30).abs() < 1e-8);
    assert!(ma.residual_torque_nm.abs() < 1e-5 && mb.residual_torque_nm.abs() < 1e-5);
    assert!(
        mb.flexor.activation > ma.flexor.activation
            && mb.flexor.tendon_extension_m > ma.flexor.tendon_extension_m
    );
    assert!(
        mb.flexor.fiber_length_m < ma.flexor.fiber_length_m
            && mb.flexor.belly_radius_m > ma.flexor.belly_radius_m
    );
    let inv = |m: rabbit_body::MuscleState| m.fiber_length_m * m.belly_radius_m.powi(2);
    assert!((inv(ma.flexor) - inv(mb.flexor)).abs() < 1e-15);
    let max = a
        .frame()
        .positions
        .iter()
        .zip(&b.frame().positions)
        .map(|(x, y)| (x[0] - y[0]).abs())
        .fold(0., f32::max);
    assert!(
        max > 0.00005 && max < 0.004,
        "same-angle surface moved {max} m"
    );
}
#[test]
fn activation_transient_and_overload_are_observable() {
    let mut a = held(Q, 0., 60);
    let initial = a.metrics().flexor.activation;
    a.advance(1. / 120., Q, 1.).unwrap();
    let step = a.metrics();
    let final_state = held(Q, 1., 60).metrics();
    assert!(
        step.flexor.activation > initial && step.flexor.activation < final_state.flexor.activation
    );
    assert!(step.residual_torque_nm > 0.1);
    let overloaded = held(Q, 20., 60).metrics();
    assert!(overloaded.flexor.activation > 0.99 && overloaded.residual_torque_nm > 1.);
    let down = held(0., 1., 60).metrics();
    assert_eq!(down.required_torque_nm, 0.);
}
#[test]
fn same_duration_independent_of_fps_under_piecewise_constant_inputs() {
    let solve = |fps: usize| {
        let mut r = ArmRig::new(Detail::Far);
        for (q, l) in [(0.8, 1.), (1.3, 1.8), (1.2, 0.)] {
            for _ in 0..fps / 10 {
                r.advance(1. / fps as f64, q, l).unwrap();
            }
        }
        r
    };
    let a = solve(30);
    for fps in [60, 120] {
        let b = solve(fps);
        assert!((a.frame().time_s - b.frame().time_s).abs() < 1e-12);
        assert!((a.metrics().flexor.activation - b.metrics().flexor.activation).abs() < 1e-10);
        assert_eq!(a.frame().positions, b.frame().positions);
    }
}
#[test]
fn mesh_is_watertight_and_ccw_at_limit_poses_and_lods() {
    use std::collections::BTreeMap;
    for detail in [Detail::Close, Detail::Far] {
        let mut a = ArmRig::new(detail);
        let mut edges = BTreeMap::new();
        for t in a.topology().indices.chunks_exact(3) {
            for (v, w) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                let e = edges.entry((v.min(w), v.max(w))).or_insert((0usize, 0i32));
                e.0 += 1;
                e.1 += if v < w { 1 } else { -1 };
            }
        }
        assert!(edges.values().all(|e| *e == (2, 0)));
        for angle in [0., 1e-10, Q, MAX_ANGLE_RAD] {
            a.advance(1. / 60., angle, 1.).unwrap();
            a.topology().validate().unwrap();
            a.topology().validate_frame(a.frame()).unwrap();
            let p = &a.frame().positions;
            let mut vol6 = 0.;
            for t in a.topology().indices.chunks_exact(3) {
                let [a, b, c] = [p[t[0] as usize], p[t[1] as usize], p[t[2] as usize]];
                let sub = |u: [f32; 3], v: [f32; 3]| [u[0] - v[0], u[1] - v[1], u[2] - v[2]];
                let (u, v) = (sub(b, a), sub(c, a));
                let area = [
                    u[1] * v[2] - u[2] * v[1],
                    u[2] * v[0] - u[0] * v[2],
                    u[0] * v[1] - u[1] * v[0],
                ];
                assert!(area.iter().map(|x| x * x).sum::<f32>() > 1e-18);
                vol6 += f64::from(a[0] * area[0] + a[1] * area[1] + a[2] * area[2]);
            }
            assert!(vol6 > 0.006 && vol6 < 0.05);
        }
    }
}
#[test]
fn rejects_bad_inputs_atomically_and_reuses_buffers() {
    let mut a = held(Q, 1., 60);
    let t = a.frame().time_s;
    let p = a.frame().positions.as_ptr();
    let n = a.frame().normals.as_ptr();
    for (dt, q, m, e) in [
        (f64::NAN, Q, 0., BodyError::TimeStep),
        (0., Q, 0., BodyError::TimeStep),
        (0.26, Q, 0., BodyError::TimeStep),
        (0.1, f64::INFINITY, 0., BodyError::ElbowAngle),
        (0.1, Q, -1., BodyError::HandLoad),
        (0.1, Q, f64::NAN, BodyError::HandLoad),
    ] {
        assert_eq!(a.advance(dt, q, m), Err(e));
    }
    assert_eq!(a.frame().time_s, t);
    a.advance(0.1, Q - 0.1, 2.).unwrap();
    assert_eq!(a.frame().positions.as_ptr(), p);
    assert_eq!(a.frame().normals.as_ptr(), n);
}

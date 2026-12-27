use rabbit_body::{
    AnatomyProfile, BodyDynamics, BodyMotion, BodyPoseSource, BodyRig, Detail, Joint, Orientation,
    PoseDriver, TissueInput, TissueSolver, TissueZone, ZoneKinematics, ANATOMY_SCHEMA_VERSION,
    SEGMENT_PAIRS, TISSUE_FIXED_STEP_S,
};
use rabbit_contracts::SurfaceSource;
use std::f64::consts::TAU;
const Z: TissueZone = TissueZone::LeftChest;
const H: f64 = TISSUE_FIXED_STEP_S;
fn len(x: [f64; 3]) -> f64 {
    x.iter().map(|x| x * x).sum::<f64>().sqrt()
}
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i] - b[i])
}
fn fresh(p: &AnatomyProfile) -> (TissueSolver, TissueInput) {
    let d = PoseDriver::new(p, &p.rest_joints_m).unwrap();
    (
        TissueSolver::new(p).unwrap(),
        TissueInput::from_zones(d.frames()),
    )
}
fn solve(s: &mut TissueSolver, i: &TissueInput, sec: f64, fps: usize) {
    for _ in 0..(sec * fps as f64).round() as usize {
        s.advance(1. / fps as f64, i).unwrap();
    }
}
#[test]
fn profile_roundtrip_and_semantic_validation_reject_wrong_units_lengths_and_inertia() {
    for p in [AnatomyProfile::reference(), AnatomyProfile::compact_adult()] {
        assert_eq!(p.schema_version, ANATOMY_SCHEMA_VERSION);
        p.validate().unwrap();
        let q = AnatomyProfile::from_json(&p.to_json().unwrap()).unwrap();
        assert_eq!(q.id, p.id);
        assert_eq!(q.segments.map(|s| (s.a, s.b)), SEGMENT_PAIRS);
        for (a, b) in p.rest_joints_m.iter().zip(q.rest_joints_m) {
            assert!(len(sub(*a, b)) < 1e-12);
        }
        let mut bad = p.clone();
        bad.segments[0].mass_kg *= 2.;
        assert!(bad.validate().is_err());
        let mut bad = p.clone();
        bad.segments[0].length_m += 0.1;
        assert!(bad.validate().is_err());
        let mut bad = p.clone();
        bad.segments[0].principal_inertia_kg_m2 = [0.00001, 0.2, 0.00001];
        assert!(bad.validate().is_err());
        let mut bad = p.clone();
        bad.zones[Z as usize].orientation_local[0][0] = -1.;
        assert!(bad.validate().is_err());
        let mut bad = p.clone();
        bad.zones[Z as usize].segment = 999;
        assert!(bad.validate().is_err());
        let mut bad = p.clone();
        bad.zones[Z as usize].frequency_axis_scale[0] = f64::NAN;
        assert!(bad.validate().is_err());
        let json = p.to_json().unwrap();
        assert!(AnatomyProfile::from_json(&json.replace("SI_m_kg_s_rad", "mm_g_ms_deg")).is_err());
        let mut v: serde_json::Value = serde_json::from_str(&json).unwrap();
        v["schema_version"] = 2.into();
        assert!(AnatomyProfile::from_json(&v.to_string()).is_err());
    }
    let p = AnatomyProfile::reference();
    let mut j = p.rest_joints_m.map(|v| v.map(|x| x as f32));
    let before = j[Joint::LeftElbow as usize];
    j[Joint::LeftWrist as usize][1] -= 0.025;
    j[Joint::LeftHand as usize][1] -= 0.025;
    let q = AnatomyProfile::from_canonical_joints("arbitrary-adult", p.body, j).unwrap();
    assert_eq!(
        q.rest_joints_m[Joint::LeftElbow as usize],
        before.map(f64::from)
    );
    assert!(q.segments[5].length_m > p.segments[5].length_m + 0.02);
    let r = BodyDynamics::with_anatomy(q).unwrap();
    assert_eq!(r.anatomy().id, "arbitrary-adult");
}
#[test]
fn profiles_have_distinct_analytic_response_to_the_same_si_drive() {
    let mut result = [0.; 2];
    for (idx, p) in [AnatomyProfile::reference(), AnatomyProfile::compact_adult()]
        .into_iter()
        .enumerate()
    {
        let (mut s, mut i) = fresh(&p);
        i.zones[Z as usize].linear_acceleration_m_s2 = [0., 5., 0.];
        solve(&mut s, &i, 1.5, 60);
        let f = p.zone(Z).params.frequency_hz * p.zone(Z).frequency_axis_scale[1];
        let expected = -5. / (TAU * f).powi(2);
        let m = s.metrics()[Z as usize];
        assert!((m.displacement_m[1] - expected).abs() < 2e-6);
        result[idx] = m.displacement_m[1].abs();
        i.zones[Z as usize].linear_acceleration_m_s2 = [0.; 3];
        solve(&mut s, &i, 1.5, 60);
        assert!(s.metrics()[Z as usize].energy_j < 1e-10);
    }
    assert!(result[1] < result[0] * 0.75, "{result:?}");
    let p = AnatomyProfile::compact_adult();
    let (mut s, mut i) = fresh(&p);
    i.zones[Z as usize].linear_acceleration_m_s2 = [5., 0., 0.];
    solve(&mut s, &i, 1.5, 60);
    assert!(s.metrics()[Z as usize].displacement_m[0].abs() < result[1] * 0.85);
}
#[test]
fn unforced_impulse_is_passive_and_bounded() {
    let p = AnatomyProfile::reference();
    let (mut s, i) = fresh(&p);
    let impulse = [0.08, 0., 0.];
    s.apply_zone_impulse_world(Z, impulse).unwrap();
    let mass = p.zone(Z).params.effective_mass_kg;
    let expected = 0.5 * len(impulse).powi(2) / mass;
    assert!((s.local_state(Z).kinetic_energy_j - expected).abs() < 1e-12);
    let mut last = s.metrics()[Z as usize].energy_j;
    let mut peak = 0_f64;
    for _ in 0..480 {
        s.advance(H, &i).unwrap();
        let m = s.metrics()[Z as usize];
        peak = peak.max(len(m.displacement_m));
        assert!(m.energy_j <= last + 1e-12);
        assert!(len(m.displacement_m) <= m.limit_m + 1e-10);
        last = m.energy_j;
    }
    assert!(peak > 0.001 && last < 1e-12);
    assert!(s.apply_base_velocity_jump([f64::NAN, 0., 0.]).is_err());
    assert!(s.apply_zone_impulse_world(Z, [100., 0., 0.]).is_err());
    s.apply_base_velocity_jump([0., -3., 0.]).unwrap();
    assert!(s.metrics()[Z as usize].velocity_m_s[1] > 2.9);
    for _ in 0..240 {
        s.advance(H, &i).unwrap();
        assert!(
            len(s.metrics()[Z as usize].displacement_m) <= s.metrics()[Z as usize].limit_m + 1e-10
        );
    }
}
#[test]
fn tilt_changes_gravity_rest_load_and_rotation_adds_centrifugal_response() {
    let p = AnatomyProfile::reference();
    let (mut s, mut i) = fresh(&p);
    let a = 30_f64.to_radians();
    let (sin, cos) = a.sin_cos();
    let r = Orientation::from_axes([[cos, sin, 0.], [-sin, cos, 0.], [0., 0., 1.]]).unwrap();
    i.zones[Z as usize].orientation = r;
    solve(&mut s, &i, 2., 120);
    let local_g = r.to_local([0., -9.80665, 0.]);
    let f = sub(local_g, [0., -9.80665, 0.]);
    let expected = f.map(|x| x / (TAU * 3.6).powi(2));
    assert!(len(sub(s.local_state(Z).displacement_m, expected)) < 1e-7);
    assert!(
        len(sub(
            s.metrics()[Z as usize].displacement_m,
            r.to_world(expected)
        )) < 1e-7
    );
    // Constant rotation about Y, gravity is unchanged in the local frame.
    // A +X acceleration rotates with the input basis; the steady radial
    // equilibrium includes -Omega x (Omega x q): denominator k-Omega^2.
    let (mut s, mut i) = fresh(&p);
    let omega = 2.;
    for k in 1..=600 {
        let a = k as f64 * H * omega;
        let (sn, cs) = a.sin_cos();
        let r = Orientation::from_axes([[cs, 0., -sn], [0., 1., 0.], [sn, 0., cs]]).unwrap();
        let d = &mut i.zones[Z as usize];
        d.orientation = r;
        d.angular_velocity_rad_s = [0., omega, 0.];
        d.linear_acceleration_m_s2 = r.to_world([5., 0., 0.]);
        s.advance(H, &i).unwrap();
    }
    let q = s.local_state(Z).displacement_m;
    let expect = -5. / ((TAU * 3.6).powi(2) - omega * omega);
    assert!((q[0] - expect).abs() < 2e-6 && q[2].abs() < 2e-6, "{q:?}");
    // World relative velocity includes the rotating offset even at local equilibrium.
    assert!((len(s.metrics()[Z as usize].velocity_m_s) - omega * q[0].abs()).abs() < 1e-5);
}
#[test]
fn pose_driver_rotating_anchor_has_centripetal_acceleration_and_returns_to_same_frame() {
    let p = AnatomyProfile::reference();
    let mut d = PoseDriver::new(&p, &p.rest_joints_m).unwrap();
    let initial = d.frames()[Z as usize];
    let w = 2.;
    let mut last = ZoneKinematics::default();
    for k in 1..=240 {
        let (sn, cs) = (k as f64 * H * w).sin_cos();
        let pose = p
            .rest_joints_m
            .map(|v| [v[0], cs * v[1] - sn * v[2], sn * v[1] + cs * v[2]]);
        last = d.sample_fixed(&pose, [0.; 3]).unwrap()[Z as usize];
    }
    let expected = [0., -w * w * last.anchor_m[1], -w * w * last.anchor_m[2]];
    assert!(
        len(sub(expected, last.linear_acceleration_m_s2)) < 0.06,
        "expected {expected:?}; {:?}",
        last.linear_acceleration_m_s2
    );
    assert!(len(sub(last.angular_velocity_rad_s, [w, 0., 0.])) < 1e-8);
    assert!(len(last.angular_acceleration_rad_s2) < 1e-6);
    let returned = d.sample_fixed(&p.rest_joints_m, [0.; 3]).unwrap()[Z as usize];
    assert_eq!(returned.orientation, initial.orientation);
    assert_eq!(returned.anchor_m, initial.anchor_m);
}
#[test]
fn pure_dynamics_matches_surface_facade_and_lod_changes_do_not_reset_state() {
    fn pose_access(s: &impl BodyPoseSource) -> usize {
        s.joints().len()
    }
    for p in [AnatomyProfile::reference(), AnatomyProfile::compact_adult()] {
        let mut pure = BodyDynamics::with_anatomy(p.clone()).unwrap();
        let mut rig = BodyRig::with_anatomy(Detail::Far, p.clone()).unwrap();
        assert_eq!(pose_access(&pure), 21);
        assert_eq!(pose_access(&rig), 21);
        assert!(!pure.body_metrics().envelope_volume_evaluated);
        assert!(rig.body_metrics().envelope_volume_evaluated);
        for (k, motion) in [BodyMotion::Walk, BodyMotion::Jump, BodyMotion::Stand]
            .into_iter()
            .enumerate()
        {
            let a = if k == 0 { [2., 3., 1.] } else { [0.; 3] };
            pure.set_base_acceleration_m_s2(a).unwrap();
            rig.set_base_acceleration_m_s2(a).unwrap();
            for _ in 0..30 {
                pure.advance(1. / 30., motion).unwrap();
                rig.advance(1. / 30., motion).unwrap();
            }
            let m = pure.body_metrics();
            let n = rig.body_metrics();
            assert_eq!(m.step_count, n.step_count);
            assert_eq!(pure.joints(), rig.joints());
            for (a, b) in m.tissues.iter().zip(n.tissues) {
                assert_eq!(a.displacement_m, b.displacement_m);
                assert_eq!(a.energy_j, b.energy_j);
                assert!(len(a.displacement_m) <= a.limit_m + 1e-10);
            }
            assert!(n.max_envelope_volume_error < 2e-4);
            let steps = n.step_count;
            rig.set_surface_lod([0, 2, 1][k]).unwrap();
            assert_eq!(rig.body_metrics().step_count, steps);
            assert_eq!(
                rig.body_metrics().tissues[0].displacement_m,
                n.tissues[0].displacement_m
            );
            rig.topology().validate_frame(rig.frame()).unwrap();
        }
    }
}
#[test]
fn per_profile_frame_group_repeatability_and_ground_force_consistency() {
    for p in [AnatomyProfile::reference(), AnatomyProfile::compact_adult()] {
        let run = |fps| {
            let mut r = BodyDynamics::with_anatomy(p.clone()).unwrap();
            let m = r.body_metrics();
            assert!(m.floor_contact.iter().any(|&v| v));
            assert!((m.support_force_n - p.body.mass_kg * 9.80665).abs() < 1e-6);
            let mut air = false;
            let mut landing = false;
            for motion in [BodyMotion::Walk, BodyMotion::Jump, BodyMotion::Stand] {
                for _ in 0..fps {
                    r.advance(1. / fps as f64, motion).unwrap();
                    let m = r.body_metrics();
                    assert!(m.support_force_n.is_finite() && m.support_force_n >= 0.);
                    assert!(
                        (m.contact_load_n.iter().sum::<f64>() - m.support_force_n).abs() < 1e-8
                    );
                    if !m.floor_contact.iter().any(|&v| v) {
                        assert_eq!(m.support_force_n, 0.);
                        if motion == BodyMotion::Jump {
                            air = true;
                        }
                    } else if air && motion == BodyMotion::Jump && m.support_force_n > 0. {
                        landing = true;
                    }
                }
            }
            assert!(air && landing);
            r
        };
        let r = run(60);
        for fps in [30, 60, 120] {
            let other = run(fps);
            assert_eq!(r.joints(), other.joints());
            assert_eq!(r.body_metrics().step_count, other.body_metrics().step_count);
            for (a, b) in r
                .body_metrics()
                .tissues
                .iter()
                .zip(other.body_metrics().tissues)
            {
                assert_eq!(a.displacement_m, b.displacement_m);
                assert_eq!(a.energy_j, b.energy_j);
            }
        }
    }
}

use rabbit_body::{
    BodyEquipment, BodyMotion, BodyProfile, BodyRig, Detail, Joint, TissueZone, JOINTS,
    JOINT_PARENTS, NUM_JOINTS, TISSUE_ZONES,
};
use rabbit_contracts::SurfaceSource;
fn dist(a: [f32; 3], b: [f32; 3]) -> f32 {
    a.iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f32>()
        .sqrt()
}
fn run(r: &mut BodyRig, m: BodyMotion, n: usize, h: f64) {
    for _ in 0..n {
        r.advance(h, m).unwrap();
    }
}
fn validate(r: &BodyRig) {
    assert_eq!(r.joints().len(), NUM_JOINTS);
    assert_eq!(JOINTS[0], Joint::Pelvis);
    for (i, p) in JOINT_PARENTS.into_iter().enumerate() {
        if let Some(p) = p {
            assert!((p as usize) < i);
        }
    }
    assert!(r.joints().iter().flatten().all(|v| v.is_finite()));
    r.topology().validate().unwrap();
    r.topology().validate_frame(r.frame()).unwrap();
    let mut at = 0;
    for reg in r.regions() {
        assert_eq!(reg.first_index, at);
        assert_eq!(reg.index_count % 3, 0);
        at += reg.index_count;
    }
    assert_eq!(at as usize, r.topology().indices.len());
    let m = r.body_metrics();
    assert!(
        m.max_envelope_volume_error < 2e-4,
        "volume error {}",
        m.max_envelope_volume_error
    );
    assert!(m.max_tissue_displacement_m <= 0.022);
    for t in m.tissues {
        let n = t.displacement_m.iter().map(|x| x * x).sum::<f64>().sqrt();
        assert!(n <= t.limit_m + 1e-10, "{t:?}");
        assert!(t.energy_j.is_finite() && t.energy_j >= 0.);
    }
    for (a, b, len) in [
        (Joint::LeftHip, Joint::LeftKnee, 0.418),
        (Joint::LeftKnee, Joint::LeftAnkle, 0.418),
        (Joint::RightHip, Joint::RightKnee, 0.418),
        (Joint::RightKnee, Joint::RightAnkle, 0.418),
        (Joint::LeftShoulder, Joint::LeftElbow, 0.279),
        (Joint::LeftElbow, Joint::LeftWrist, 0.246),
        (Joint::RightShoulder, Joint::RightElbow, 0.279),
        (Joint::RightElbow, Joint::RightWrist, 0.246),
    ] {
        let d = dist(r.joint(a), r.joint(b));
        let expected = len * (r.profile().height_m / 1.68) as f32;
        assert!(
            (d - expected).abs() < 2e-5,
            "length {a:?} {b:?}: {d} vs {expected}"
        );
    }
}
#[test]
fn full_body_is_closed_by_components_and_stable_in_motion() {
    use std::collections::BTreeMap;
    for detail in [Detail::Close, Detail::Far] {
        let mut r = BodyRig::new(detail);
        let topo = r.topology();
        let p = r.frame().positions.as_ptr();
        let n = r.frame().normals.as_ptr();
        let mut edges = BTreeMap::new();
        for t in topo.indices.chunks_exact(3) {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                let e = edges.entry((a.min(b), a.max(b))).or_insert((0usize, 0i32));
                e.0 += 1;
                e.1 += if a < b { 1 } else { -1 };
            }
        }
        assert!(edges.values().all(|e| *e == (2, 0)));
        assert_eq!(r.body_metrics().floor_contact, [true; 2]);
        assert_eq!(r.body_metrics().time_s, 0.);
        assert!(r.body_metrics().thighs[0].force_n > 0.);
        let settled = r.frame().positions.clone();
        r.advance(1. / 60., BodyMotion::Stand).unwrap();
        assert!(
            settled
                .iter()
                .zip(&r.frame().positions)
                .map(|(a, b)| dist(*a, *b))
                .fold(0., f32::max)
                < 0.000002
        );
        let h = r.frame().positions.iter().map(|v| v[1]).fold(0., f32::max);
        assert!((h - 1.68).abs() < 0.015);
        for m in [
            BodyMotion::Stand,
            BodyMotion::Walk,
            BodyMotion::Jump,
            BodyMotion::Stand,
        ] {
            for i in 0..45 {
                r.advance(1. / 30., m).unwrap();
                if i % 3 == 0 {
                    validate(&r);
                }
            }
        }
        assert_eq!(r.frame().positions.as_ptr(), p);
        assert_eq!(r.frame().normals.as_ptr(), n);
    }
}
#[test]
fn walking_contacts_and_jump_recovery_are_real_pose_changes() {
    let mut r = BodyRig::new(Detail::Far);
    run(&mut r, BodyMotion::Stand, 30, 1. / 60.);
    let base = r.body_metrics().root_y_m;
    let initial = r.frame().positions.clone();
    let mut left = false;
    let mut right = false;
    let mut swing = 0.;
    for _ in 0..120 {
        r.advance(1. / 60., BodyMotion::Walk).unwrap();
        let m = r.body_metrics();
        if m.floor_contact == [true, false] {
            left = true;
        }
        if m.floor_contact == [false, true] {
            right = true;
        }
        swing = f32::max(
            swing,
            r.joint(Joint::LeftAnkle)[1].max(r.joint(Joint::RightAnkle)[1]),
        );
    }
    assert!(left && right && swing > 0.14);
    run(&mut r, BodyMotion::Stand, 40, 1. / 60.);
    let mut airborne = false;
    let mut impact_motion = 0_f64;
    let mut peak = 0_f64;
    for _ in 0..90 {
        r.advance(1. / 60., BodyMotion::Jump).unwrap();
        let m = r.body_metrics();
        if m.floor_contact == [false; 2] && m.root_y_m > base + 0.035 {
            airborne = true;
        }
        peak = peak.max(m.root_y_m);
        impact_motion = impact_motion.max(m.max_tissue_displacement_m);
    }
    assert!(airborne && peak > base + 0.10 && impact_motion > 0.001);
    run(&mut r, BodyMotion::Stand, 90, 1. / 60.);
    let m = r.body_metrics();
    assert_eq!(m.floor_contact, [true; 2]);
    assert!((m.root_y_m - base).abs() < 1e-10);
    assert!(
        m.tissue_energy_j < 1e-8,
        "residual energy {}",
        m.tissue_energy_j
    );
    // Stand has an identical skeleton; transient skin offsets have settled.
    assert!(
        r.frame()
            .positions
            .iter()
            .zip(initial)
            .map(|(a, b)| dist(*a, b))
            .fold(0., f32::max)
            < 0.0001
    );
}
#[test]
fn support_reduces_regional_motion_and_armor_increases_holding_load() {
    let mut soft = BodyRig::new(Detail::Far);
    let mut armor = BodyRig::new(Detail::Far);
    armor.set_equipment(BodyEquipment::Armor);
    run(&mut soft, BodyMotion::Stand, 120, 1. / 60.);
    run(&mut armor, BodyMotion::Stand, 120, 1. / 60.);
    assert!(armor.body_metrics().equipment_mass_kg > 15.9);
    assert!(armor.body_metrics().thighs[0].force_n > soft.body_metrics().thighs[0].force_n);
    let mut peaks = [[0_f64; 3]; 2];
    for (i, rig) in [&mut soft, &mut armor].into_iter().enumerate() {
        for _ in 0..90 {
            rig.advance(1. / 60., BodyMotion::Jump).unwrap();
            let m = rig.body_metrics();
            for (j, zone) in [
                TissueZone::LeftChest,
                TissueZone::LeftHip,
                TissueZone::LeftThigh,
            ]
            .into_iter()
            .enumerate()
            {
                let v = m.tissues[zone as usize].displacement_m;
                let d = v.iter().map(|x| x * x).sum::<f64>().sqrt();
                peaks[i][j] = peaks[i][j].max(d);
            }
        }
        validate(rig);
    }
    for j in 0..3 {
        assert!(peaks[1][j] < peaks[0][j] * 0.85, "peaks={peaks:?}");
    }
}
#[test]
fn fixed_substeps_and_lod_have_identical_mechanics() {
    assert_eq!(TISSUE_ZONES.len(), 11);
    let mut base = BodyRig::new(Detail::Far);
    let simulate = |r: &mut BodyRig, fps: usize| {
        r.set_equipment(BodyEquipment::Armor);
        for m in [BodyMotion::Walk, BodyMotion::Jump, BodyMotion::Stand] {
            run(r, m, fps, 1. / fps as f64);
        }
    };
    simulate(&mut base, 20);
    assert_eq!(base.body_metrics().step_count, 720);
    for (d, fps) in [
        (Detail::Far, 30),
        (Detail::Far, 60),
        (Detail::Far, 120),
        (Detail::Close, 60),
    ] {
        let mut r = BodyRig::new(d);
        simulate(&mut r, fps);
        assert_eq!(r.body_metrics().step_count, 720);
        assert_eq!(r.joints(), base.joints());
        assert_eq!(
            r.body_metrics().tissues[0].displacement_m,
            base.body_metrics().tissues[0].displacement_m
        );
        if d == Detail::Far {
            assert_eq!(r.frame().positions, base.frame().positions);
        } else {
            assert!(r.topology().vertex_count > base.topology().vertex_count);
        }
    }
    let old = base.body_metrics().step_count;
    assert!(base.advance(f64::NAN, BodyMotion::Jump).is_err());
    assert!(base.advance(0.26, BodyMotion::Walk).is_err());
    assert_eq!(base.body_metrics().step_count, old);
}
#[test]
fn profile_and_headless_cli_are_validated() {
    assert!(BodyRig::with_profile(
        Detail::Far,
        BodyProfile {
            height_m: f64::NAN,
            mass_kg: 70.
        }
    )
    .is_err());
    let mut r = BodyRig::with_profile(
        Detail::Far,
        BodyProfile {
            height_m: 1.9,
            mass_kg: 81.,
        },
    )
    .unwrap();
    r.advance(1. / 20., BodyMotion::Walk).unwrap();
    validate(&r);
    let exe = env!("CARGO_BIN_EXE_rabbit-body");
    let r = std::process::Command::new(exe)
        .args(["body", "walk", "armor", "0.25", "far"])
        .output()
        .unwrap();
    assert!(r.status.success(), "{:?}", r.stderr);
    let s = String::from_utf8(r.stdout).unwrap();
    assert!(s.starts_with("time_s,root_y_m,left_contact"));
    assert!(s.lines().count() >= 3);
    let r = std::process::Command::new(exe)
        .args(["body", "jump", "armor", "NaN", "far"])
        .output()
        .unwrap();
    assert_eq!(r.status.code(), Some(2));
}

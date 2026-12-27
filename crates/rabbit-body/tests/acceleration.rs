use rabbit_body::{
    BodyEquipment, BodyError, BodyMotion, BodyRig, Detail, TissueParameters, TissueZone,
};
use rabbit_contracts::SurfaceSource;
const Z: TissueZone = TissueZone::LeftChest;
fn evolve(r: &mut BodyRig, n: usize) {
    for _ in 0..n {
        r.advance(1. / 60., BodyMotion::Stand).unwrap();
    }
}
#[test]
fn same_world_acceleration_drives_different_support_without_kinematic_changes() {
    let mut baseline = BodyRig::new(Detail::Far);
    let mut cloth = BodyRig::new(Detail::Far);
    let mut armor = BodyRig::new(Detail::Far);
    assert_eq!(baseline.equipment(), BodyEquipment::Baseline);
    cloth.set_equipment(BodyEquipment::Cloth);
    armor.set_equipment(BodyEquipment::Armor);
    for r in [&mut baseline, &mut cloth, &mut armor] {
        evolve(r, 120);
        r.set_base_acceleration_m_s2([0., 5., 0.]).unwrap();
        evolve(r, 90);
    }
    assert_eq!(baseline.joints(), cloth.joints());
    assert_eq!(baseline.joints(), armor.joints());
    let a = baseline.body_metrics().tissues[Z as usize].displacement_m[1];
    let b = cloth.body_metrics().tissues[Z as usize].displacement_m[1];
    let c = armor.body_metrics().tissues[Z as usize].displacement_m[1];
    let expected = -5. / (std::f64::consts::TAU * 3.6).powi(2);
    assert!((a - expected).abs() < 2e-6);
    assert!(a < b && b < c && c < 0.);
    assert_eq!(
        baseline.set_base_acceleration_m_s2([f64::NAN, 0., 0.]),
        Err(BodyError::BaseAcceleration)
    );
    assert!(baseline.set_base_acceleration_m_s2([60., 60., 0.]).is_err());
    baseline.advance(1. / 60., BodyMotion::Stand).unwrap();
    assert_eq!(
        baseline.body_metrics().external_acceleration_m_s2,
        [0., 5., 0.]
    );
    let deformed = baseline.frame().positions.clone();
    baseline.set_base_acceleration_m_s2([0.; 3]).unwrap();
    evolve(&mut baseline, 100);
    assert!(baseline.body_metrics().tissue_energy_j < 1e-8);
    assert!(baseline
        .frame()
        .positions
        .iter()
        .zip(deformed)
        .any(|(a, b)| (a[1] - b[1]).abs() > 0.001));
}
#[test]
fn high_detail_has_the_same_dynamics_and_configurable_bounded_tissue() {
    let mut high = BodyRig::new_high_detail();
    let mut far = BodyRig::new(Detail::Far);
    assert!(high.topology().vertex_count > 35_000);
    assert_ne!(high.topology().mesh_id, far.topology().mesh_id);
    let params = TissueParameters::for_zone(Z);
    let mut stiff = params;
    stiff.frequency_hz = 8.;
    for r in [&mut high, &mut far] {
        r.set_tissue_parameters(Z, stiff).unwrap();
        assert_eq!(r.tissue_parameters(Z), stiff);
        let mut bad = stiff;
        bad.frequency_hz = 100.;
        assert_eq!(
            r.set_tissue_parameters(Z, bad),
            Err(BodyError::TissueParameters)
        );
        assert_eq!(r.tissue_parameters(Z), stiff);
        r.set_base_acceleration_m_s2([0., 5., 0.]).unwrap();
        evolve(r, 90);
        r.topology().validate_frame(r.frame()).unwrap();
        assert!(r.body_metrics().max_envelope_volume_error < 2e-4);
    }
    assert_eq!(
        high.body_metrics().tissues[Z as usize].displacement_m,
        far.body_metrics().tissues[Z as usize].displacement_m
    );
    assert_eq!(high.joints(), far.joints());
    let expected = -5. / (std::f64::consts::TAU * 8.).powi(2);
    assert!((high.body_metrics().tissues[Z as usize].displacement_m[1] - expected).abs() < 2e-6);
}
#[test]
fn public_pulse_cli_responds_without_changing_joint_pose() {
    let exe = env!("CARGO_BIN_EXE_rabbit-body");
    let r = std::process::Command::new(exe)
        .args(["body-pulse", "z", "5", "baseline", "far"])
        .output()
        .unwrap();
    assert!(r.status.success(), "{:?}", r.stderr);
    let csv = String::from_utf8(r.stdout).unwrap();
    assert!(csv.starts_with("time_s,accel_m_s2"));
    assert_eq!(csv.lines().count(), 21);
    let rows = csv
        .lines()
        .skip(1)
        .map(|s| {
            s.split(',')
                .map(|x| x.parse::<f64>().unwrap())
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    assert!(rows[9][2] < -9.0);
    assert!(rows[19][2].abs() < 0.01);
}

use rabbit_body::*;
use std::time::Instant;
const Z: TissueZone = TissueZone::LeftCalf;
fn fresh(p: &AnatomyProfile) -> (TissueSolver, TissueInput) {
    let d = PoseDriver::new(p, &p.rest_joints_m).unwrap();
    let mut s = TissueSolver::new(p).unwrap();
    s.set_tissue_attachments(Some(TissueAttachments::for_profile(p)))
        .unwrap();
    (s, TissueInput::from_zones(d.frames()))
}
fn held(s: &mut TissueSolver, i: &TissueInput, hz: usize) {
    for _ in 0..hz {
        s.advance(1. / hz as f64, i).unwrap();
    }
}
fn traction(f: f64) -> ZoneLoad {
    ZoneLoad::Traction(ZoneTraction {
        direction_world: [1., 0., 0.],
        force_n: f,
        area_m2: 0.005,
    })
}
#[test]
fn anchors_rest_scale_and_validate() {
    let p = AnatomyProfile::reference();
    let q = AnatomyProfile::compact_adult();
    let (mut s, i) = fresh(&p);
    held(&mut s, &i, 60);
    let m = s.attachment_metrics(Z).unwrap();
    assert!(m.usage < 1e-10);
    let a = TissueAttachments::for_profile(&p);
    let b = TissueAttachments::for_profile(&q);
    let l = a.zones[Z as usize].regions[0].reference_length_m;
    let r = b.zones[Z as usize].regions[0].reference_length_m;
    assert_ne!(l, r);
    let mut invalid = a;
    invalid.zones[0].regions[0].extension_limit = f64::NAN;
    assert!(s.set_tissue_attachments(Some(invalid)).is_err());
    assert!(s.attachment_metrics(Z).is_some());
}
#[test]
fn bounded_traction_transfer_recovery_and_contact_telemetry() {
    let p = AnatomyProfile::reference_coupled();
    let (mut s, mut i) = fresh(&p);
    i.loads[Z as usize] = traction(60.);
    for _ in 0..120 {
        s.advance(1. / 60., &i).unwrap();
        assert!(s.attachment_metrics(Z).unwrap().usage <= 1. + 1e-9);
    }
    let m = s.attachment_metrics(Z).unwrap();
    assert!(m.usage > 0.1);
    assert_eq!(s.network_metrics().contact_loads[Z as usize].force_n, 60.);
    assert!(s
        .local_state(TissueZone::LeftThigh)
        .displacement_m
        .iter()
        .any(|v| v.abs() > 1e-5));
    i.loads[Z as usize] = ZoneLoad::None;
    let before = s.network_metrics().total_internal_energy_j;
    held(&mut s, &i, 60);
    assert!(s.network_metrics().total_internal_energy_j < before * 0.02);
    assert!(s.attachment_metrics(Z).unwrap().usage < 0.02);
}
#[test]
fn stiffness_monotonic_and_grouped_steps() {
    let p = AnatomyProfile::reference_coupled();
    let mut history = Vec::new();
    for hz in [30, 60, 120] {
        let (mut s, mut i) = fresh(&p);
        i.loads[Z as usize] = traction(2.);
        held(&mut s, &i, hz);
        history.push(s.local_state(Z).displacement_m);
    }
    assert_eq!(history[0], history[1]);
    assert_eq!(history[0], history[2]);
    let (mut s, mut i) = fresh(&p);
    let mut a = TissueAttachments::for_profile(&p);
    for r in &mut a.zones[Z as usize].regions {
        r.axial_stiffness_n_m *= 3.;
        r.shear_stiffness_n_m *= 3.;
    }
    s.set_tissue_attachments(Some(a)).unwrap();
    i.loads[Z as usize] = traction(2.);
    held(&mut s, &i, 60);
    let n = |q: [f64; 3]| q.iter().map(|x| x * x).sum::<f64>();
    assert!(n(s.local_state(Z).displacement_m) < n(history[0]));
}
#[test]
fn pressure_bend_and_cpu_sample() {
    let p = AnatomyProfile::reference_coupled();
    let (mut s, mut i) = fresh(&p);
    i.loads[Z as usize] = ZoneLoad::Pressure(ZonePressure {
        direction_world: [0., 0., -1.],
        pressure_pa: 4000.,
        area_m2: 0.003,
    });
    held(&mut s, &i, 60);
    assert!(s.attachment_metrics(Z).unwrap().usage > 0.);
    let mut ms = Vec::new();
    for _ in 0..500 {
        let t = Instant::now();
        i.zones[Z as usize].angular_velocity_rad_s = [1.0, 0., 0.];
        s.advance(1. / 60., &i).unwrap();
        ms.push(t.elapsed().as_secs_f64() * 1000.);
        assert!(s.attachment_metrics(Z).unwrap().usage <= 1. + 1e-9);
    }
    ms.sort_by(f64::total_cmp);
    println!(
        "anchored coupled CPU, 4x240Hz per frame, p95 ms = {:.4}",
        ms[475]
    );
}

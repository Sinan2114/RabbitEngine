use rabbit_body::{
    AnatomyProfile, Orientation, PoseDriver, TissueInput, TissueSolver, TissueZone, ZoneLoad,
    ZonePressure, TISSUE_FIXED_STEP_S,
};
const A: TissueZone = TissueZone::LeftChest;
const B: TissueZone = TissueZone::Abdomen;
const H: f64 = TISSUE_FIXED_STEP_S;
fn n(a: [f64; 3]) -> f64 {
    a.iter().map(|x| x * x).sum::<f64>().sqrt()
}
#[test]
fn coupled_relative_world_transform_handles_different_local_rotation_frames() {
    let mut p = AnatomyProfile::reference_coupled();
    p.zones[A as usize].frequency_axis_scale = [1.2, 0.9, 1.1];
    p.zones[B as usize].frequency_axis_scale = [0.8, 1.3, 1.2];
    let d = PoseDriver::new(&p, &p.rest_joints_m).unwrap();
    let frames = d.frames();
    let mut input = TissueInput::from_zones(frames);
    let mut s = TissueSolver::new(&p).unwrap();
    // Unforced neutral pose is exactly at rest, including every coupling.
    for _ in 0..120 {
        s.advance(H, &input).unwrap();
    }
    assert!(s.metrics().iter().all(|m| n(m.displacement_m) < 1e-14));
    assert!(s.network_metrics().total_internal_energy_j < 1e-20);
    let mut neighbor = 0_f64;
    let mut edge = 0_f64;
    input.loads[A as usize] = ZoneLoad::Pressure(ZonePressure {
        direction_world: [1., 0., 0.],
        pressure_pa: 1500.,
        area_m2: 0.002,
    });
    for k in 1..=240 {
        let (sn, cs) = (k as f64 * H * 2.).sin_cos();
        input.zones[A as usize].orientation =
            Orientation::from_axes([[cs, 0., -sn], [0., 1., 0.], [sn, 0., cs]]).unwrap();
        input.zones[A as usize].angular_velocity_rad_s = [0., 2., 0.];
        s.advance(H, &input).unwrap();
        let m = s.metrics();
        let q = s.network_metrics();
        neighbor = neighbor.max(n(m[B as usize].displacement_m));
        edge = edge.max(q.coupling_force_max_n);
        assert!(q.internal_force_residual_n < 1e-10 && q.linear_residual_n_s < 1e-10);
        assert!(m.iter().all(|m| n(m.displacement_m) <= m.limit_m + 1e-10));
    }
    assert!(neighbor > 0.0001 && edge > 0.1);
    input.loads[A as usize] = ZoneLoad::None;
    input.zones = frames;
    // Rotation change itself can supply/remove energy. Start passive measurement after it.
    s.advance(H, &input).unwrap();
    let mut e = s.network_metrics().total_internal_energy_j;
    for _ in 0..480 {
        s.advance(H, &input).unwrap();
        let now = s.network_metrics().total_internal_energy_j;
        assert!(now <= e + 1e-11);
        e = now;
    }
    assert!(e < 1e-10);
}
#[test]
fn public_cli_runs_real_baseline_coupled_contact_comparison() {
    let exe = env!("CARGO_BIN_EXE_rabbit-body");
    let r = std::process::Command::new(exe)
        .arg("coupling-compare")
        .output()
        .unwrap();
    assert!(
        r.status.success(),
        "{:?}; {:?}",
        String::from_utf8_lossy(&r.stdout),
        String::from_utf8_lossy(&r.stderr)
    );
    let v: serde_json::Value = serde_json::from_slice(&r.stdout).unwrap();
    assert_eq!(v["pass"], true);
    assert_eq!(v["baseline"]["trial"]["neighbor_hold_y_m"], 0.0);
    assert!(v["coupled"]["trial"]["neighbor_hold_y_m"].as_f64().unwrap() > 0.0001);
    assert_eq!(v["analytic"]["pass"], true);
    assert!(
        v["indenter_cycles"][1]["peak_force_n"].as_f64().unwrap()
            > v["indenter_cycles"][0]["peak_force_n"].as_f64().unwrap()
    );
}

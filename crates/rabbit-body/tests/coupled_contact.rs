use rabbit_body::{
    reference_couplings, AnatomyProfile, BodyDynamics, BodyMotion, BodyRig, Detail, PoseDriver,
    TissueCoupling, TissueInput, TissueSolver, TissueZone, ZoneIndenter, ZoneLoad, ZonePressure,
    TISSUE_FIXED_STEP_S,
};
const H: f64 = TISSUE_FIXED_STEP_S;
const A: TissueZone = TissueZone::LeftChest;
const B: TissueZone = TissueZone::Abdomen;
const Y: [f64; 3] = [0., 1., 0.];
fn n(a: [f64; 3]) -> f64 {
    a.iter().map(|x| x * x).sum::<f64>().sqrt()
}
fn fresh(p: &AnatomyProfile) -> (TissueSolver, TissueInput) {
    let d = PoseDriver::new(p, &p.rest_joints_m).unwrap();
    (
        TissueSolver::new(p).unwrap(),
        TissueInput::from_zones(d.frames()),
    )
}
fn solve(s: &mut TissueSolver, i: &TissueInput, seconds: f64) {
    for _ in 0..(seconds / H).round() as usize {
        s.advance(H, i).unwrap();
    }
}
fn pressure(pa: f64, area: f64) -> ZoneLoad {
    ZoneLoad::Pressure(ZonePressure {
        direction_world: Y,
        pressure_pa: pa,
        area_m2: area,
    })
}
fn indenter(depth: f64, speed: f64, cap: f64) -> ZoneLoad {
    ZoneLoad::Indenter(ZoneIndenter {
        direction_world: Y,
        depth_m: depth,
        speed_m_s: speed,
        area_m2: 0.002,
        stiffness_pa_per_m: 1e6,
        damping_pa_s_per_m: 2000.,
        max_pressure_pa: cap,
    })
}
fn spring(p: &AnatomyProfile, z: TissueZone) -> f64 {
    let q = &p.zone(z);
    q.params.effective_mass_kg
        * (std::f64::consts::TAU * q.params.frequency_hz * q.frequency_axis_scale[1]).powi(2)
}
#[test]
fn optional_graph_is_backward_compatible_and_validated() {
    let original = AnatomyProfile::reference();
    assert!(original.couplings.is_empty());
    assert!(!original.to_json().unwrap().contains("\"couplings\""));
    let p = AnatomyProfile::reference_coupled();
    assert_eq!(p.couplings, reference_couplings());
    p.validate().unwrap();
    let q = AnatomyProfile::from_json(&p.to_json().unwrap()).unwrap();
    assert_eq!(q.couplings, p.couplings);
    let mut bad = p.clone();
    bad.couplings.push(bad.couplings[0]);
    assert!(bad.validate().is_err());
    let mut bad = p.clone();
    bad.couplings[0].b = bad.couplings[0].a;
    assert!(bad.validate().is_err());
    let mut bad = p.clone();
    bad.couplings[0].stiffness_n_m = f64::NAN;
    assert!(bad.validate().is_err());
    let mut j: serde_json::Value = serde_json::from_str(&p.to_json().unwrap()).unwrap();
    j["couplings"][0]["damping_n_s_m"] = (-1.).into();
    assert!(AnatomyProfile::from_json(&j.to_string()).is_err());
}
#[test]
fn coupled_static_load_matches_two_node_analytic_solution_and_transfers_to_neighbor() {
    let mut p = AnatomyProfile::reference();
    let k = 150.;
    p.couplings = vec![TissueCoupling {
        a: A,
        b: B,
        stiffness_n_m: k,
        damping_n_s_m: 3.,
    }];
    let (mut s, mut i) = fresh(&p);
    i.loads[A as usize] = pressure(1000., 0.002);
    solve(&mut s, &i, 2.);
    let (ka, kb) = (spring(&p, A), spring(&p, B));
    let force = 2.;
    let det = ka * kb + k * (ka + kb);
    let qa = force * (kb + k) / det;
    let qb = force * k / det;
    let m = s.metrics();
    assert!((m[A as usize].displacement_m[1] - qa).abs() < 2e-6);
    assert!((m[B as usize].displacement_m[1] - qb).abs() < 2e-6 && qb > 0.0005);
    let stats = s.network_metrics();
    assert!(stats.coupling_enabled && stats.coupling_energy_j > 0.);
    assert!(stats.internal_force_residual_n < 1e-12);
    assert!(stats.linear_residual_n_s < 1e-11);
    assert!((stats.coupling_force_max_n - k * (qa - qb)).abs() < 1e-4);
    let c = stats.contact_loads[A as usize];
    assert_eq!(c.pressure_pa, 1000.);
    assert_eq!(c.force_n, 2.);
    assert!(c.active && !c.saturated);
    let (mut baseline, mut b) = fresh(&AnatomyProfile::reference());
    b.loads[A as usize] = i.loads[A as usize];
    solve(&mut baseline, &b, 2.);
    assert_eq!(baseline.metrics()[B as usize].displacement_m, [0.; 3]);
    assert!((baseline.metrics()[A as usize].displacement_m[1] - force / ka).abs() < 2e-6);
    assert!(baseline.metrics()[A as usize].displacement_m[1] > qa);
}
#[test]
fn compliant_plane_matches_static_series_compliance_and_releases_without_tension() {
    let p = AnatomyProfile::reference();
    let (mut s, mut i) = fresh(&p);
    i.loads[A as usize] = indenter(0.008, 0., 12000.);
    solve(&mut s, &i, 2.);
    let k = spring(&p, A);
    let kc = 2000.;
    let expected = 0.008 * kc / (kc + k);
    let f = k * expected;
    let c = s.network_metrics().contact_loads[A as usize];
    assert!(c.active && !c.saturated && s.network_metrics().active_set_converged);
    assert!((c.indentation_m - expected).abs() < 1e-7, "{c:?}");
    assert!((c.force_n - f).abs() < 1e-5);
    assert!((c.penetration_m - (0.008 - expected)).abs() < 1e-7);
    i.loads[A as usize] = ZoneLoad::None;
    s.advance(H, &i).unwrap();
    let c = s.network_metrics().contact_loads[A as usize];
    assert!(!c.active && c.force_n == 0.);
    solve(&mut s, &i, 1.5);
    assert!(n(s.metrics()[A as usize].displacement_m) < 1e-6);
    // Exact pressure cap applies even when the prescribed plane demands more.
    i.loads[A as usize] = indenter(0.030, 0., 100.);
    s.advance(H, &i).unwrap();
    let c = s.network_metrics().contact_loads[A as usize];
    assert!(c.saturated && c.pressure_pa <= 100. + 1e-10);
    assert!(c.force_world_n[1] >= 0.);
}
#[test]
fn coupled_release_and_near_clamp_projection_are_passive_with_no_external_load() {
    let mut p = AnatomyProfile::reference_coupled();
    p.zones[A as usize].params.max_displacement_m = 0.003;
    p.zones[B as usize].params.max_displacement_m = 0.003;
    let (mut s, mut i) = fresh(&p);
    i.loads[A as usize] = pressure(12000., 0.020);
    solve(&mut s, &i, 0.2);
    assert!(n(s.metrics()[A as usize].displacement_m) > 0.0029);
    for m in s.metrics() {
        assert!(n(m.displacement_m) <= m.limit_m + 1e-10);
    }
    i.loads[A as usize] = ZoneLoad::None;
    let mut energy = s.network_metrics().total_internal_energy_j;
    let mut neighbor = 0_f64;
    for _ in 0..600 {
        s.advance(H, &i).unwrap();
        let m = s.network_metrics();
        neighbor = neighbor.max(n(s.metrics()[B as usize].displacement_m));
        assert!(
            m.total_internal_energy_j <= energy + 1e-11,
            "energy increased {energy} -> {}",
            m.total_internal_energy_j
        );
        assert!(m.internal_force_residual_n < 1e-10 && m.linear_residual_n_s < 1e-10);
        for x in s.metrics() {
            assert!(n(x.displacement_m) <= x.limit_m + 1e-10);
        }
        energy = m.total_internal_energy_j;
    }
    assert!(neighbor > 1e-5 && energy < 1e-10);
    // Single impulse propagates to neighbor through graph, without injecting
    // energy after application.
    let (mut s, i) = fresh(&p);
    s.apply_zone_impulse_world(A, [0., 0.04, 0.]).unwrap();
    let initial = s.network_metrics().total_internal_energy_j;
    solve(&mut s, &i, 0.08);
    assert!(n(s.metrics()[B as usize].displacement_m) > 1e-5);
    assert!(s.network_metrics().total_internal_energy_j < initial);
}
#[test]
fn anisotropic_graph_with_indenter_preserves_grouped_step_invariance() {
    let p = AnatomyProfile::compact_adult()
        .with_default_couplings()
        .unwrap();
    let run = |fps| {
        let (mut s, mut i) = fresh(&p);
        for load in [
            pressure(1000., 0.002),
            indenter(0.009, 0., 8000.),
            ZoneLoad::None,
        ] {
            i.loads[A as usize] = load;
            for _ in 0..fps {
                s.advance(1. / fps as f64, &i).unwrap();
                for m in s.metrics() {
                    assert!(n(m.displacement_m) <= m.limit_m + 1e-10);
                }
                let t = s.network_metrics();
                assert!(t.internal_force_residual_n < 1e-10 && t.linear_residual_n_s < 1e-10);
                assert!(
                    t.contact_loads[A as usize].force_n >= 0.
                        && t.contact_loads[A as usize].pressure_pa <= 12000.1
                );
            }
        }
        s
    };
    let a = run(60);
    for fps in [30, 60, 120] {
        let b = run(fps);
        assert_eq!(a.steps(), b.steps());
        for (x, y) in a.metrics().iter().zip(b.metrics()) {
            assert_eq!(x.displacement_m, y.displacement_m);
            assert_eq!(x.energy_j, y.energy_j);
        }
        assert_eq!(
            a.network_metrics().total_internal_energy_j,
            b.network_metrics().total_internal_energy_j
        );
    }
}
#[test]
fn pressure_area_scales_force_and_rate_driven_contact_dissipates_work() {
    let p = AnatomyProfile::reference();
    let run = |area| {
        let (mut s, mut i) = fresh(&p);
        i.loads[A as usize] = pressure(500., area);
        solve(&mut s, &i, 1.5);
        s.metrics()[A as usize].displacement_m[1]
    };
    assert!((run(0.002) - 2. * run(0.001)).abs() < 1e-10);
    let cycles = |hz: f64| {
        let (mut s, mut input) = fresh(&p);
        let frames = (1. / hz / H).round() as usize;
        let mut work = 0.;
        let mut peak = 0_f64;
        let mut prev = 0.;
        for k in 0..frames * 5 + 1 {
            let phase = k as f64 * H * std::f64::consts::TAU * hz;
            let d = 0.006 - 0.002 * phase.cos();
            let v = 0.002 * std::f64::consts::TAU * hz * phase.sin();
            input.loads[A as usize] = indenter(d, v, 12000.);
            s.advance(H, &input).unwrap();
            let c = s.network_metrics().contact_loads[A as usize];
            assert!(c.force_n >= 0. && c.pressure_pa <= 12000. + 1e-8);
            if k > frames * 4 {
                work += c.force_n * (d - prev);
                peak = peak.max(c.force_n);
            }
            prev = d;
        }
        (work, peak)
    };
    let (w1, f1) = cycles(0.5);
    let (w2, f2) = cycles(5.);
    assert!(w1 > 0. && w2 > w1, "work {w1} {w2}");
    assert!(f2 > f1, "force {f1} {f2}");
}
#[test]
fn facade_pure_and_contact_commands_are_atomic() {
    let p = AnatomyProfile::reference_coupled();
    let mut d = BodyDynamics::with_anatomy(p.clone()).unwrap();
    let mut r = BodyRig::with_anatomy(Detail::Far, p).unwrap();
    assert_eq!(d.nearest_zone(d.zone_anchor(A)).unwrap(), A);
    let load = pressure(1800., 0.003);
    d.set_zone_load(A, load).unwrap();
    r.set_zone_load(A, load).unwrap();
    assert!(d.set_zone_load(A, pressure(-1., 0.003)).is_err());
    assert_eq!(d.zone_load(A), load);
    for _ in 0..40 {
        d.advance(1. / 60., BodyMotion::Stand).unwrap();
        r.advance(1. / 60., BodyMotion::Stand).unwrap();
    }
    let a = d.body_metrics();
    let b = r.body_metrics();
    assert_eq!(
        a.tissues[A as usize].displacement_m,
        b.tissues[A as usize].displacement_m
    );
    assert_eq!(a.network_energy_j, b.network_energy_j);
    assert!(a.coupling_enabled && a.contact_loads[A as usize].active);
    r.set_zone_load(A, ZoneLoad::None).unwrap();
    r.advance(1. / 60., BodyMotion::Stand).unwrap();
    assert_eq!(r.body_metrics().contact_loads[A as usize].force_n, 0.);
}

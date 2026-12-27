use rabbit_body::{
    sample_c2_gait, AnatomyProfile, C2GaitDynamics, C2GaitPlan, GaitVariable, TissueZone, ZoneLoad,
    ZonePressure, C2_VERTICAL_ACCEL_LIMIT_M_S2, EARTH_GRAVITY_M_S2, GAIT_COMPARABLE, NUM_JOINTS,
};
fn near(a: f64, b: f64, e: f64) {
    assert!((a - b).abs() <= e, "{a} vs {b} tol {e}");
}
fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.into_iter()
        .zip(b)
        .map(|(x, y)| (x - y).powi(2))
        .sum::<f64>()
        .sqrt()
}
#[test]
fn c2_unilateral_support_ellipse_and_segment_constraints_hold_dense_phase_grid() {
    for p in [AnatomyProfile::reference(), AnatomyProfile::compact_adult()] {
        let plan = C2GaitPlan::new(p.clone(), 0.9).unwrap();
        let m = p.body.mass_kg;
        let g = -EARTH_GRAVITY_M_S2[1];
        for i in 0..1000 {
            // Interleaved off-grid phases, not the constructor's validation grid.
            let s = plan.sample((i as f64 + 0.371) / 1000.).unwrap();
            assert!(s.floor_contact.iter().any(|&x| x));
            assert!(s.com_acceleration_m_s2[1].abs() <= C2_VERTICAL_ACCEL_LIMIT_M_S2);
            near(
                s.support_force_n,
                m * (g + s.com_acceleration_m_s2[1]),
                1e-10,
            );
            near(s.foot_force_n.iter().sum(), s.support_force_n, 1e-10);
            for k in 0..2 {
                assert!(s.foot_force_n[k] >= 0.);
                assert!(s.sole_clearance_m[k] >= 0.);
                near(s.support_points_m[k][1], s.sole_clearance_m[k], 1e-12);
                near(s.foot_force_n[k] * s.sole_clearance_m[k], 0., 1e-10);
                if s.floor_contact[k] {
                    near(s.sole_clearance_m[k], 0., 1e-12);
                } else {
                    near(s.foot_force_n[k], 0., 1e-10);
                }
            }
            assert!(s.minimum_leg_reach_margin_m > 0.004);
            for seg in &p.segments {
                near(
                    dist(s.joints_m[seg.a as usize], s.joints_m[seg.b as usize]),
                    seg.length_m,
                    1e-8,
                );
            }
        }
        let s = plan.sample(0.).unwrap();
        let e = plan.sample(1.).unwrap();
        assert_eq!(s.joints_m, e.joints_m);
        assert_eq!(s.foot_force_n, e.foot_force_n);
        assert_eq!(s.com_velocity_m_s, e.com_velocity_m_s);
        assert_eq!(s.com_acceleration_m_s2, e.com_acceleration_m_s2);
    }
}
#[test]
fn c2_position_velocity_and_curvature_match_at_all_piecewise_knots() {
    let plan = C2GaitPlan::new(AnatomyProfile::reference(), 0.9).unwrap();
    // Includes pitch knots, either leg's toe-off/landing and handovers.
    for p in [0., 0.10, 0.30, 0.45, 0.50, 0.60, 0.80, 0.95, 1.] {
        let h = 1e-5;
        let ss = [p - 2. * h, p - h, p, p + h, p + 2. * h].map(|x| plan.sample(x).unwrap());
        for j in 0..NUM_JOINTS {
            for axis in 0..3 {
                let [a, b, c, d, e] = ss.map(|s| s.joints_m[j][axis]);
                let vl = (c - b) / h;
                let vr = (d - c) / h;
                let al = (c - 2. * b + a) / (h * h);
                let ar = (e - 2. * d + c) / (h * h);
                // One-sided approximations converge across every spline/stance
                // join; tiny numerical finite difference margin, far below prior
                // 52 m/s jump. A pose clamp at the seam fails this test.
                assert!(
                    (vl - vr).abs() < 0.003,
                    "phase {p} joint {j} axis {axis} velocity {vl} {vr}"
                );
                assert!(
                    (al - ar).abs() < 0.25,
                    "phase {p} joint {j} axis {axis} curvature {al} {ar}"
                );
            }
        }
        for axis in 0..3 {
            near(
                ss[1].com_velocity_m_s[axis],
                ss[3].com_velocity_m_s[axis],
                0.001,
            );
            near(
                ss[1].com_acceleration_m_s2[axis],
                ss[3].com_acceleration_m_s2[axis],
                0.02,
            );
        }
        // Positive vertical support distributed smoothly; no event impulses.
        for k in 0..2 {
            near(ss[1].foot_force_n[k], ss[3].foot_force_n[k], 0.5);
        }
    }
}
#[test]
fn physical_impulse_and_work_cycle_closure_and_cadence_cap() {
    for (p, hz) in [
        (AnatomyProfile::reference(), 0.9),
        (AnatomyProfile::compact_adult(), 1.8),
    ] {
        let c = sample_c2_gait(&p, hz).unwrap();
        let d = c.support_diagnostics;
        assert!(c.effective_frequency_hz <= hz);
        near(c.stride_duration_s, 1. / c.effective_frequency_hz, 1e-12);
        if hz == 1.8 {
            assert!(c.effective_frequency_hz < hz);
        }
        near(d.normalized_vertical_impulse, 1., 2e-6);
        near(d.net_vertical_com_work_j, 0., 0.0001);
        near(d.max_contact_complementarity_n_m, 0., 1e-10);
        assert!((0.35..=1.65).contains(&d.min_total_support_bw));
        assert!((0.35..=1.65).contains(&d.max_total_support_bw));
        assert!(d.max_com_vertical_accel_m_s2 <= C2_VERTICAL_ACCEL_LIMIT_M_S2);
        assert_eq!(c.samples[5].contact, [true, true]);
        assert_eq!(c.samples[30].contact, [false, true]);
        assert_eq!(c.samples[55].contact, [true, true]);
        assert_eq!(c.samples[80].contact, [true, false]);
        for v in GAIT_COMPARABLE {
            near(
                c.samples[0].angle_deg(v).unwrap(),
                c.samples[100].angle_deg(v).unwrap(),
                1e-8,
            );
        }
        assert!(c.samples[0].angle_deg(GaitVariable::PelvicTilt).is_none());
        assert_eq!(c.diagnostics.supported_tick_fraction, 1.);
    }
}
#[test]
fn coupled_c2_tissue_pressure_and_fixed_step_grouping() {
    let p = AnatomyProfile::reference_coupled();
    let mut baseline = None;
    for fps in [30, 60, 120] {
        let mut r = C2GaitDynamics::with_anatomy(p.clone(), 0.9).unwrap();
        let z = TissueZone::LeftChest;
        let load = ZoneLoad::Pressure(ZonePressure {
            direction_world: [0., 0., -1.],
            pressure_pa: 1500.,
            area_m2: 0.002,
        });
        r.set_zone_load(z, load).unwrap();
        r.set_base_acceleration_m_s2([0., 2., 0.]).unwrap();
        for _ in 0..fps {
            r.advance(1. / fps as f64).unwrap();
        }
        let held = r.body_metrics();
        assert!(held.coupling_enabled && held.contact_active_set_converged);
        near(held.contact_loads[z as usize].force_n, 3., 1e-9);
        r.set_zone_load(z, ZoneLoad::None).unwrap();
        r.set_base_acceleration_m_s2([0.; 3]).unwrap();
        for _ in 0..fps {
            r.advance(1. / fps as f64).unwrap();
        }
        let m = r.body_metrics();
        assert_eq!(m.step_count, 480);
        assert_eq!(m.contact_loads[z as usize].force_n, 0.);
        assert!(
            m.coupling_enabled && m.network_energy_j.is_finite() && m.contact_active_set_converged
        );
        for t in m.tissues {
            assert!(dist(t.displacement_m, [0.; 3]) <= t.limit_m + 1e-10);
        }
        let joints = *r.joints();
        let offsets = m.tissues.map(|t| t.displacement_m);
        if let Some((j, x, force)) = baseline {
            assert_eq!(j, joints);
            assert_eq!(x, offsets);
            near(force, m.support_force_n, 1e-10);
        } else {
            baseline = Some((joints, offsets, m.support_force_n));
        }
    }
}
#[test]
fn c2_public_api_and_cli_reject_invalid_frequency() {
    for hz in [f64::NAN, 0.1, 2.] {
        assert!(C2GaitPlan::new(AnatomyProfile::reference(), hz).is_err());
    }
    let mut rig = C2GaitDynamics::with_anatomy(AnatomyProfile::reference(), 0.9).unwrap();
    let before = rig.body_metrics().time_s;
    assert!(rig.advance(f64::NAN).is_err());
    assert!(rig.advance(1.).is_err());
    near(rig.body_metrics().time_s, before, 1e-12);
    let ok = std::process::Command::new(env!("CARGO_BIN_EXE_rabbit-body"))
        .args(["c2-cycle", "reference", "0.9"])
        .output()
        .unwrap();
    assert!(
        ok.status.success(),
        "{}",
        String::from_utf8_lossy(&ok.stderr)
    );
    let j: serde_json::Value = serde_json::from_slice(&ok.stdout).unwrap();
    assert_eq!(j["effective_hz"], 0.9);
    let bad = std::process::Command::new(env!("CARGO_BIN_EXE_rabbit-body"))
        .args(["c2-cycle", "reference", "0.1"])
        .output()
        .unwrap();
    assert_eq!(bad.status.code(), Some(2));
}

use rabbit_body::{
    compare_gait, compare_gait_curve, compare_holdout, compare_vertical_grf, sample_gait,
    AnatomyProfile, BodyDynamics, BodyMotion, BodyRig, Detail, ForceBandPoint, GaitHoldout,
    GaitReference, GaitStyle, GaitVariable, Joint, BASE_WALK_FREQUENCY_HZ, GAIT_COMPARABLE,
    GAIT_PHASE_POINTS,
};
fn near(a: f64, b: f64, e: f64) {
    assert!((a - b).abs() <= e, "{a} vs {b}, tolerance={e}");
}
const ANGLES: &str =
    include_str!("../fixtures/reference-motion/holdout-schreiber-2019/schreiber_angles_101.csv");
const VERTICAL: &str = include_str!(
    "../fixtures/reference-motion/holdout-schreiber-2019/schreiber_vertical_grf_101.csv"
);

#[test]
fn calibrated_mode_improves_same_cohort_ankle_and_stays_explicit() {
    let r = GaitReference::embedded().unwrap();
    let p = AnatomyProfile::reference();
    let a = compare_gait(&p, GaitStyle::Legacy, &r).unwrap();
    let b = compare_gait(&p, GaitStyle::ReferenceCalibrated, &r).unwrap();
    assert_eq!(BodyDynamics::new().gait_style(), GaitStyle::Legacy);
    assert!(b.metrics[2].rmse_deg < a.metrics[2].rmse_deg * 0.25);
    assert!(b.metrics[1].engine_min_deg < 3.);
    assert!(b.metrics[2].peak_phase_error_percent.abs() < 5.);
    // The global knee peak is still mistimed; do not make a clinical pass.
    assert!(b.metrics[1].peak_phase_error_percent.abs() > 10.);
}
#[test]
fn calibrated_virtual_sole_no_teleport_and_bounded_cycle_on_two_profiles() {
    for p in [AnatomyProfile::reference(), AnatomyProfile::compact_adult()] {
        let r = sample_gait(&p, GaitStyle::ReferenceCalibrated, 0.9).unwrap();
        let d = r.diagnostics;
        assert!(d.fixed_ticks >= 266 && d.fixed_ticks <= 267);
        assert!(d.minimum_sole_clearance_m.unwrap() > -0.0025);
        assert!(d.peak_swing_clearance_m.unwrap() > 0.03);
        near(d.supported_tick_fraction, 1., 1e-12);
        // Engineering regression bound, not a physiological speed threshold.
        // Old near-hard roller switch caused 52 m/s spikes. No such teleport.
        assert!(d.max_joint_speed_m_s < 7., "{d:?}");
        assert!(d.max_root_speed_m_s < 2., "{d:?}");
        // Acceleration spikes remain and are explicitly exposed, not hidden.
        assert!(d.max_root_accel_m_s2.is_finite());
        assert!(d.max_tissue_displacement_m <= 0.03000001);
        near(r.samples[0].pelvis_y_m, r.samples[100].pelvis_y_m, 0.001);
        for v in GAIT_COMPARABLE {
            near(
                r.samples[0].angle_deg(v).unwrap(),
                r.samples[100].angle_deg(v).unwrap(),
                0.55,
            );
        }
        assert_eq!(r.samples[5].contact, [true, true]);
        assert_eq!(r.samples[30].contact, [false, true]);
        assert_eq!(r.samples[55].contact, [true, true]);
        assert_eq!(r.samples[80].contact, [true, false]);
        for s in r.samples {
            assert!(s.virtual_sole_evaluated);
            assert!(s.foot_sole_clearance_m.iter().all(|d| d.is_finite()));
        }
        // Virtual (not real COP) support point follows a monotonic AP path
        // during interior stance; actual foot IK preserves modeled contact.
        for pair in r.samples[10..50].windows(2) {
            assert!(
                pair[1].foot_support_point_m[1][2] <= pair[0].foot_support_point_m[1][2] + 0.0001
            );
        }
    }
}
#[test]
fn calibrated_grouping_cadence_and_surface_facade_are_deterministic() {
    let p = AnatomyProfile::reference_coupled();
    let mut baseline: Option<(
        [[f32; 3]; rabbit_body::NUM_JOINTS],
        rabbit_body::BodyMetrics,
    )> = None;
    for fps in [30, 60, 120] {
        let mut r = BodyDynamics::with_anatomy(p.clone()).unwrap();
        r.set_walk_frequency_hz(1.05).unwrap();
        r.set_gait_style(GaitStyle::ReferenceCalibrated);
        for _ in 0..fps * 2 {
            r.advance(1. / fps as f64, BodyMotion::Walk).unwrap();
        }
        // Frequency change while walking is smoothed and phase continuous.
        let before = r.body_metrics();
        assert!(r.set_walk_frequency_hz(f64::NAN).is_err());
        assert!(r.set_walk_frequency_hz(2.).is_err());
        near(r.walk_frequency_hz(), 1.05, 1e-12);
        r.set_walk_frequency_hz(0.7).unwrap();
        for _ in 0..fps {
            r.advance(1. / fps as f64, BodyMotion::Walk).unwrap();
        }
        let m = r.body_metrics();
        assert_eq!(m.step_count, 720);
        near(before.walk_frequency_hz, 1.05, 1e-12);
        assert!(m.walk_frequency_hz > 0.7 && m.walk_frequency_hz < 0.701);
        assert!(m.contact_active_set_converged);
        assert!(m.tissues.iter().all(|t| t
            .displacement_m
            .iter()
            .map(|x| x * x)
            .sum::<f64>()
            .sqrt()
            <= t.limit_m + 1e-10));
        if let Some((j, ref_m)) = baseline {
            assert_eq!(j, *r.joints());
            near(m.walk_phase, ref_m.walk_phase, 1e-12);
            for (a, b) in m.tissues.iter().zip(ref_m.tissues) {
                for (x, y) in a.displacement_m.iter().zip(b.displacement_m) {
                    near(*x, y, 1e-12);
                }
            }
        } else {
            baseline = Some((*r.joints(), m));
        }
    }
    let mut a = BodyDynamics::with_anatomy(p.clone()).unwrap();
    let mut b = BodyRig::with_anatomy(Detail::Far, p.clone()).unwrap();
    a.set_gait_style(GaitStyle::ReferenceCalibrated);
    b.set_gait_style(GaitStyle::ReferenceCalibrated);
    a.set_walk_frequency_hz(0.8).unwrap();
    b.set_walk_frequency_hz(0.8).unwrap();
    for _ in 0..150 {
        a.advance(1. / 60., BodyMotion::Walk).unwrap();
        b.advance(1. / 60., BodyMotion::Walk).unwrap();
    }
    assert_eq!(a.joints(), b.joints());
    for (i, s) in p.segments.iter().enumerate() {
        let x = b.joint(s.a);
        let y = b.joint(s.b);
        let len = x
            .iter()
            .zip(y)
            .map(|(a, b)| f64::from(a - b).powi(2))
            .sum::<f64>()
            .sqrt();
        assert!((len - s.length_m).abs() < 2e-6, "segment {i}: {len}");
    }
    assert!(b.joint(Joint::RightToe)[1].is_finite());
    let slow = sample_gait(&p, GaitStyle::ReferenceCalibrated, 0.6).unwrap();
    let fast = sample_gait(&p, GaitStyle::ReferenceCalibrated, 1.2).unwrap();
    near(slow.stride_duration_s, 1. / 0.6, 1e-12);
    near(fast.stride_duration_s, 1. / 1.2, 1e-12);
    assert!(slow.diagnostics.fixed_ticks > fast.diagnostics.fixed_ticks);
    assert!(fast.diagnostics.max_root_speed_m_s > slow.diagnostics.max_root_speed_m_s);
}
#[test]
fn holdout_schema_identity_separate_partial_variables_and_force_units() {
    let h = GaitHoldout::embedded().unwrap();
    assert_eq!(ANGLES.lines().count(), 304);
    assert_eq!(VERTICAL.lines().count(), 102);
    for v in GAIT_COMPARABLE {
        assert_eq!(h.band(v).unwrap().len(), 101);
    }
    assert!(h.band(GaitVariable::PelvicTilt).is_none());
    near(
        h.band(GaitVariable::HipFlexion).unwrap()[0].mean_deg,
        21.28,
        1e-12,
    );
    near(h.vertical_grf_band()[0].mean_bw, 0.033, 1e-12);
    let invalid = ANGLES.replacen("\"0\",\"1\"", "\"1\",\"1\"", 1);
    assert!(GaitHoldout::parse(&invalid, VERTICAL).is_err());
    let invalid = VERTICAL.replacen("\"0.033\"", "\"NaN\"", 1);
    assert!(GaitHoldout::parse(ANGLES, &invalid).is_err());
    let invalid = VERTICAL.replacen("\"vertical_grf\"", "\"hip_flexion\"", 1);
    assert!(GaitHoldout::parse(ANGLES, &invalid).is_err());
    let missing = ANGLES.lines().take(303).collect::<Vec<_>>().join("\n");
    assert!(GaitHoldout::parse(&missing, VERTICAL).is_err());
}
#[test]
fn force_comparator_known_bw_waveform_is_not_angle_score() {
    let band: [ForceBandPoint; GAIT_PHASE_POINTS] = std::array::from_fn(|i| ForceBandPoint {
        mean_bw: if i < 60 { 1. } else { 0. },
        sd_bw: 0.1,
    });
    let equal = band.map(|b| b.mean_bw);
    let contacts = equal.map(|x| x > 0.05);
    let same = compare_vertical_grf(&equal, &contacts, &band).unwrap();
    near(same.rmse_bw, 0., 1e-12);
    near(same.within_one_sd_percent, 100., 1e-12);
    near(
        same.engine_phase_above_threshold_percent,
        60. / 101. * 100.,
        1e-12,
    );
    let shifted = equal.map(|x| x + 0.2);
    let m = compare_vertical_grf(&shifted, &contacts, &band).unwrap();
    near(m.rmse_bw, 0.2, 1e-12);
    near(m.bias_bw, 0.2, 1e-12);
    near(m.within_one_sd_percent, 0., 1e-12);
    assert_eq!(m.engine_phase_above_threshold_percent, 100.);
    assert!(compare_vertical_grf(&[-1.; 101], &contacts, &band).is_err());
}
#[test]
fn frozen_holdout_evaluation_never_changes_generated_trajectory() {
    let h = GaitHoldout::embedded().unwrap();
    let p = AnatomyProfile::reference();
    let training = GaitReference::embedded().unwrap();
    for s in [
        GaitStyle::Legacy,
        GaitStyle::Pendular,
        GaitStyle::ReferenceCalibrated,
    ] {
        let c = compare_holdout(&p, s, &h).unwrap();
        let a = compare_gait(&p, s, &training).unwrap();
        let original = sample_gait(&p, s, BASE_WALK_FREQUENCY_HZ).unwrap();
        assert_eq!(c.cycle.samples, original.samples);
        assert_eq!(c.cycle.samples, a.samples);
        for (i, v) in GAIT_COMPARABLE.into_iter().enumerate() {
            let direct = compare_gait_curve(
                v,
                &original.samples.map(|s| s.angle_deg(v).unwrap()),
                h.band(v).unwrap(),
            )
            .unwrap();
            assert_eq!(c.metrics[i], direct);
        }
        assert!(c.vertical_grf_metrics.rmse_bw.is_finite());
        assert!(c
            .cycle
            .samples
            .iter()
            .all(|s| s.estimated_right_support_bw >= 0.));
    }
}

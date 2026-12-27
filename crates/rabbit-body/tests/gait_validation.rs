use rabbit_body::{
    compare_gait, compare_gait_curve, right_sagittal_angles, AnatomyProfile, BodyDynamics,
    BodyMotion, BodyRig, Detail, GaitBandPoint, GaitReference, GaitStyle, GaitVariable, Joint,
    GAIT_COMPARABLE, GAIT_PHASE_POINTS, GAIT_VARIABLES, TISSUE_FIXED_STEP_S,
};
const CSV: &str = include_str!("../fixtures/reference-motion/adult_reference_bands_101.csv");
fn near(a: f64, b: f64, e: f64) {
    assert!((a - b).abs() <= e, "{a} vs {b}, tol={e}");
}
#[test]
fn actual_reference_matches_published_schema_and_extrema() {
    let r = GaitReference::embedded().unwrap();
    assert_eq!(CSV.len(), 35_510);
    assert_eq!(CSV.lines().count(), 910);
    assert_eq!(GAIT_VARIABLES.len(), 9);
    assert_eq!(GAIT_COMPARABLE.len(), 3);
    for v in GAIT_VARIABLES {
        assert_eq!(r.band(v).len(), 101);
        assert!(r
            .band(v)
            .iter()
            .all(|p| p.mean_deg.is_finite() && p.sd_deg.is_finite() && p.sd_deg >= 0.));
        assert_eq!(v.comparable(), GAIT_COMPARABLE.contains(&v));
    }
    for (v, min_i, min, max_i, max) in [
        (GaitVariable::HipFlexion, 54, -7.74633, 89, 31.91948),
        (GaitVariable::KneeFlexion, 98, -1.40772, 73, 62.22485),
        (GaitVariable::AnkleDorsiflexion, 65, -13.01886, 45, 13.21814),
    ] {
        let b = r.band(v);
        near(b[min_i].mean_deg, min, 1e-8);
        near(b[max_i].mean_deg, max, 1e-8);
        assert!(b.iter().all(|p| p.mean_deg >= min && p.mean_deg <= max));
    }
}
#[test]
fn parser_is_order_invariant_and_rejects_malformed_domain() {
    let embedded = GaitReference::embedded().unwrap();
    let mut rows: Vec<_> = CSV.lines().skip(1).collect();
    // Deterministic varied order, completeness independent of row ordering.
    for shift in [1, 100, 101, 505, 908] {
        rows.rotate_left(shift);
        let text = format!("{}\n{}\n", CSV.lines().next().unwrap(), rows.join("\n"));
        let actual = GaitReference::parse(&text).unwrap();
        for v in GAIT_VARIABLES {
            assert_eq!(actual.band(v), embedded.band(v));
        }
    }
    for (before, after) in [
        ("11.14225,4.84637", "NaN,4.84637"),
        ("11.14225,4.84637", "11.14225,-0.1"),
        ("11.14225,4.84637", "11.14225,inf"),
        ("11.14225,4.84637", "181,4.84637"),
        ("11.14225,4.84637", "11.14225,4.84637,extra"),
        ("\"pelvic_tilt\",0,1,", "\"pelvic_tilt\",0,2,"),
        ("\"pelvic_tilt\",0,1,", "\"pelvic_tilt\",1,2,"),
        ("\"pelvic_tilt\",0,1,", "\"unknown_variable\",0,1,"),
        ("\"pelvic_tilt\",0,1,", "\"pelvic_tilt\",101,102,"),
    ] {
        assert!(
            GaitReference::parse(&CSV.replacen(before, after, 1)).is_err(),
            "{before} => {after}"
        );
    }
    let missing = CSV.lines().take(909).collect::<Vec<_>>().join("\n");
    assert!(GaitReference::parse(&missing).is_err());
    let extra = format!("{CSV}{}", CSV.lines().nth(1).unwrap());
    assert!(GaitReference::parse(&extra).is_err());
    assert!(GaitReference::parse(&"x".repeat(65 * 1024)).is_err());
}
#[test]
fn sagittal_mapping_signs_rest_offset_and_translation_are_geometric() {
    fn vector(a: f64, length: f64) -> [f64; 3] {
        let t = a.to_radians();
        [0., -t.cos() * length, t.sin() * length]
    }
    fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
        std::array::from_fn(|i| a[i] + b[i])
    }
    // Forward generated limb at a range of joint angles. Translation, segment
    // length, and different neutral toe axis pitch must not change the result.
    for hip_deg in [-25., 0., 18., 50.] {
        for knee_deg in [-2., 0., 20., 70.] {
            for ankle_deg in [-15., 0., 12.] {
                for neutral in [-18_f64, 0., 10.] {
                    for h in [[0., 1., 0.], [-0.2, 0.87, 0.3]] {
                        let k = add(h, vector(hip_deg, 0.41));
                        let shin = hip_deg - knee_deg;
                        let a = add(k, vector(shin, 0.37));
                        let pitch = (neutral + ankle_deg + shin).to_radians();
                        let t = add(a, [0., 0.16 * pitch.sin(), 0.16 * pitch.cos()]);
                        let b = right_sagittal_angles(
                            h,
                            k,
                            a,
                            t,
                            [0., neutral.to_radians().sin(), neutral.to_radians().cos()],
                        )
                        .unwrap();
                        near(b.hip_flexion_deg, hip_deg, 1e-10);
                        near(b.knee_flexion_deg, knee_deg, 1e-10);
                        near(b.ankle_dorsiflexion_deg, ankle_deg, 1e-10);
                    }
                }
            }
        }
    }
    assert!(
        right_sagittal_angles([0.; 3], [0.; 3], [0., -1., 0.], [0., -1., 1.], [0., 0., 1.])
            .is_err()
    );
    assert!(right_sagittal_angles(
        [0., f64::NAN, 0.],
        [0.; 3],
        [0., -1., 0.],
        [0., -1., 1.],
        [0., 0., 1.]
    )
    .is_err());
}
#[test]
fn comparison_scores_known_offset_and_wrapped_peak_without_fit() {
    let band: [GaitBandPoint; GAIT_PHASE_POINTS] = std::array::from_fn(|i| GaitBandPoint {
        mean_deg: if i == 98 { 20. } else { 10. },
        sd_deg: 2.,
    });
    let equal = band.map(|b| b.mean_deg);
    let same = compare_gait_curve(GaitVariable::KneeFlexion, &equal, &band).unwrap();
    near(same.rmse_deg, 0., 1e-12);
    near(same.within_one_sd_percent, 100., 1e-12);
    let offset = equal.map(|x| x + 3.);
    let m = compare_gait_curve(GaitVariable::KneeFlexion, &offset, &band).unwrap();
    near(m.rmse_deg, 3., 1e-12);
    near(m.mae_deg, 3., 1e-12);
    near(m.bias_deg, 3., 1e-12);
    near(m.within_one_sd_percent, 0., 1e-12);
    let shift = std::array::from_fn(|i| if i == 2 { 20. } else { 10. });
    let m = compare_gait_curve(GaitVariable::KneeFlexion, &shift, &band).unwrap();
    near(m.peak_phase_error_percent, 4., 1e-12);
    near(m.rmse_deg, (200_f64 / 101.).sqrt(), 1e-12);
    assert!(compare_gait_curve(GaitVariable::PelvicTilt, &equal, &band).is_err());
}
#[test]
fn real_gait_comparison_is_phase_aligned_and_deterministic_for_profiles() {
    let reference = GaitReference::embedded().unwrap();
    for p in [AnatomyProfile::reference(), AnatomyProfile::compact_adult()] {
        for style in [GaitStyle::Legacy, GaitStyle::Pendular] {
            let a = compare_gait(&p, style, &reference).unwrap();
            let b = compare_gait(&p, style, &reference).unwrap();
            assert_eq!(a.samples, b.samples);
            assert_eq!(a.metrics, b.metrics);
            assert_eq!(a.profile_id, p.id);
            assert_eq!(a.style, style);
            near(a.stride_duration_s, 1. / 0.9, 1e-14);
            assert_eq!(a.samples[5].contact, [true, true]);
            assert_eq!(a.samples[30].contact, [false, true]);
            assert_eq!(a.samples[55].contact, [true, true]);
            assert_eq!(a.samples[80].contact, [true, false]);
            for (i, s) in a.samples.iter().enumerate() {
                assert_eq!(usize::from(s.phase_percent), i);
                assert!(s.angle_deg(GaitVariable::PelvicTilt).is_none());
                for v in GAIT_COMPARABLE {
                    assert!(s.angle_deg(v).unwrap().is_finite());
                }
            }
            // Endpoint interpolation across the non-C1 stance/swing change:
            // tolerate a fraction of a degree; no seam averaging or phase fit.
            for v in GAIT_COMPARABLE {
                near(
                    a.samples[0].angle_deg(v).unwrap(),
                    a.samples[100].angle_deg(v).unwrap(),
                    0.25,
                );
            }
            assert!(
                a.metrics
                    .iter()
                    .all(|m| m.rmse_deg.is_finite()
                        && (0. ..=100.).contains(&m.within_one_sd_percent))
            );
        }
    }
}
#[test]
fn pendular_variant_passes_independent_com_phase_check_without_claiming_joint_fit() {
    let r = GaitReference::embedded().unwrap();
    let a = compare_gait(&AnatomyProfile::reference(), GaitStyle::Legacy, &r).unwrap();
    let b = compare_gait(&AnatomyProfile::reference(), GaitStyle::Pendular, &r).unwrap();
    assert!(a.samples[30].com_y_m < a.samples[5].com_y_m);
    assert!(b.samples[30].com_y_m > b.samples[5].com_y_m);
    assert!(b.samples[30].pelvis_y_m > b.samples[5].pelvis_y_m);
    // Geometry-only phase improvement is separate from the measured angle
    // metrics: knee error still exists, and no "clinical acceptance" threshold.
    assert!(b.metrics[1].rmse_deg > 10.);
}
#[test]
fn actual_body_facade_and_geometry_free_dynamics_share_gait_style() {
    let mut r = BodyRig::new(Detail::Far);
    let mut pure = BodyDynamics::new();
    assert_eq!(r.gait_style(), GaitStyle::Legacy);
    r.set_gait_style(GaitStyle::Pendular);
    pure.set_gait_style(GaitStyle::Pendular);
    for _ in 0..120 {
        r.advance(1. / 60., BodyMotion::Walk).unwrap();
        pure.advance(1. / 60., BodyMotion::Walk).unwrap();
        assert_eq!(r.joints(), pure.joints());
        // Valid segment lengths + bounded simulation, not fit to reference.
        let p = r.joint(Joint::RightKnee);
        let q = r.joint(Joint::RightHip);
        let l = p
            .into_iter()
            .zip(q)
            .map(|(x, y)| f64::from(x - y).powi(2))
            .sum::<f64>()
            .sqrt();
        near(l, 0.418, 1e-6);
        for t in r.body_metrics().tissues {
            let d = t
                .displacement_m
                .into_iter()
                .map(|x| x * x)
                .sum::<f64>()
                .sqrt();
            assert!(d <= t.limit_m + 1e-10);
        }
    }
    // Changing style during motion restarts via blended controls, not a snap.
    let before = r.joint(Joint::Pelvis);
    r.set_gait_style(GaitStyle::Legacy);
    r.advance(TISSUE_FIXED_STEP_S, BodyMotion::Walk).unwrap();
    let after = r.joint(Joint::Pelvis);
    assert!((before[1] - after[1]).abs() < 0.001);
}

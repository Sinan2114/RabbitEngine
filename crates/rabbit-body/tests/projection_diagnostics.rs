use rabbit_body::{
    reference_couplings, AnatomyProfile, BodyDynamics, BodyEquipment, BodyMotion,
    ConstraintProjectionMetrics, PoseDriver, ProjectionMetrics, TissueAttachments, TissueInput,
    TissueSolver, TissueZone, TISSUE_FIXED_STEP_S,
};

const NATIVE_DT: f64 = 1. / 120.;
const TARGET_ZONE: TissueZone = TissueZone::LeftChest;
const TARGET: usize = TARGET_ZONE as usize;

fn magnitude(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

fn combine_count(dst: &mut ConstraintProjectionMetrics, src: ConstraintProjectionMetrics) {
    dst.count += src.count;
    dst.max_correction_m = dst.max_correction_m.max(src.max_correction_m);
}

fn combine(dst: &mut ProjectionMetrics, src: ProjectionMetrics) {
    dst.steps += src.steps;
    combine_count(&mut dst.energy_scale, src.energy_scale);
    for (a, b) in dst.zones.iter_mut().zip(src.zones) {
        combine_count(&mut a.radial, b.radial);
        combine_count(&mut a.attachment, b.attachment);
        a.max_total_correction_m = a.max_total_correction_m.max(b.max_total_correction_m);
        a.max_removed_outward_speed_m_s = a
            .max_removed_outward_speed_m_s
            .max(b.max_removed_outward_speed_m_s);
    }
}

#[test]
fn reference_pulse_reproduces_twenty_mm_peak() {
    for (amplitude, equipment) in [
        (0.5, BodyEquipment::Baseline),
        (12., BodyEquipment::Baseline),
        (12., BodyEquipment::Cloth),
    ] {
        let mut body = BodyDynamics::with_anatomy(AnatomyProfile::reference()).unwrap();
        body.set_equipment(equipment);
        assert_eq!(body.projection_metrics(), ProjectionMetrics::default());
        let mut peak = 0_f64;
        let mut projection = ProjectionMetrics::default();
        for tick in 0..390 {
            let a = if (60..90).contains(&tick) {
                amplitude
            } else {
                0.
            };
            body.set_base_acceleration_m_s2([a, 0., 0.]).unwrap();
            body.advance(NATIVE_DT, BodyMotion::Stand).unwrap();
            let metric = body.body_metrics().tissues[TARGET];
            peak = peak.max(magnitude(metric.displacement_m));
            assert!(magnitude(metric.displacement_m) <= metric.limit_m + 1e-10);
            let sample = body.projection_metrics();
            assert_eq!(sample.steps, 2);
            combine(&mut projection, sample);
        }
        assert_eq!(projection.steps, 780);
        let z = projection.zones[TARGET];
        println!("pulse amplitude_m_s2={amplitude}, equipment={equipment:?}, peak_m={peak:.17}, radial_count={}, radial_max_m={:.9}, attachment_count={}, attachment_max_m={:.9}, removed_speed_m_s={:.9}", z.radial.count,z.radial.max_correction_m,z.attachment.count,z.attachment.max_correction_m,z.max_removed_outward_speed_m_s);
        assert_eq!(z.attachment.count, 0);
        if amplitude == 0.5 {
            assert!((peak - 0.00117182437118829).abs() < 1e-10);
            assert_eq!(z.radial.count, 0);
        } else {
            // Baseline values independently measured before instrumentation.
            let expected_peak = if equipment == BodyEquipment::Baseline {
                0.020
            } else {
                0.017806601480640533
            };
            assert!((peak - expected_peak).abs() < 1e-10);
            assert!(z.radial.count > 0);
            assert!(z.radial.max_correction_m > 0.);
        }
    }
}

fn fixture(coupled: bool, tight_attachments: bool) -> (TissueSolver, TissueInput, f64) {
    let profile = AnatomyProfile::reference();
    let d = PoseDriver::new(&profile, &profile.rest_joints_m).unwrap();
    let mut solver = TissueSolver::new(&profile).unwrap();
    if coupled {
        solver.set_couplings(reference_couplings()).unwrap();
    }
    if tight_attachments {
        // A purposely tight, valid synthetic attachment fixture isolates the
        // extra correction. It is not a new authored anatomical parameter set.
        let mut a = TissueAttachments::for_profile(&profile);
        for region in &mut a.zones[TARGET].regions {
            region.reference_length_m = 0.01;
            region.extension_limit = 0.05;
            region.shear_limit = 0.05;
            region.axial_stiffness_n_m = 0.;
            region.shear_stiffness_n_m = 0.;
        }
        solver.set_tissue_attachments(Some(a)).unwrap();
    }
    (
        solver,
        TissueInput::from_zones(d.frames()),
        profile.zone(TARGET_ZONE).params.effective_mass_kg,
    )
}

#[test]
fn weak_and_strong_impulses_aggregate_both_substeps_without_changing_state() {
    let h = TISSUE_FIXED_STEP_S;
    for coupled in [false, true] {
        for (tight, speed) in [(false, 0.1), (false, 7.5), (true, 0.1), (true, 7.5)] {
            let (mut pair, input, mass) = fixture(coupled, tight);
            let (mut single, _, _) = fixture(coupled, tight);
            let impulse = [speed * mass, 0., 0.];
            pair.apply_zone_impulse_world(TARGET_ZONE, impulse).unwrap();
            single
                .apply_zone_impulse_world(TARGET_ZONE, impulse)
                .unwrap();
            let mut episode = ProjectionMetrics::default();
            let mut peak = 0_f64;
            let mut first_only = false;
            let mut peak_240_hz = 0_f64;
            for _ in 0..120 {
                pair.advance(2. * h, &input).unwrap();
                single.advance(h, &input).unwrap();
                let a = single.projection_metrics();
                peak_240_hz =
                    peak_240_hz.max(magnitude(single.local_state(TARGET_ZONE).displacement_m));
                single.advance(h, &input).unwrap();
                let b = single.projection_metrics();
                peak_240_hz =
                    peak_240_hz.max(magnitude(single.local_state(TARGET_ZONE).displacement_m));
                assert_eq!(a.steps, 1);
                assert_eq!(b.steps, 1);
                let mut expected = a;
                combine(&mut expected, b);
                let got = pair.projection_metrics();
                assert_eq!(got.steps, 2);
                assert_eq!(got, expected);
                // Detect the first-substep-only event which a final-tick
                // sample alone would miss.
                first_only |= a.zones[TARGET].max_total_correction_m > 0.
                    && b.zones[TARGET].max_total_correction_m == 0.;
                let x = pair.local_state(TARGET_ZONE);
                let y = single.local_state(TARGET_ZONE);
                assert_eq!(x.displacement_m, y.displacement_m);
                assert_eq!(x.velocity_m_s, y.velocity_m_s);
                assert_eq!(x.kinetic_energy_j, y.kinetic_energy_j);
                peak = peak.max(magnitude(x.displacement_m));
                combine(&mut episode, got);
            }
            let z = episode.zones[TARGET];
            println!("impulse_n_s={:.6}, coupled={coupled}, tight={tight}, peak_120hz_m={peak:.9}, peak_240hz_m={peak_240_hz:.9}, radial_count={}, radial_max_m={:.9}, attachment_count={}, attachment_max_m={:.9}, removed_m_s={:.9}, first_only={first_only}, energy_scale_count={}", impulse[0],z.radial.count,z.radial.max_correction_m,z.attachment.count,z.attachment.max_correction_m,z.max_removed_outward_speed_m_s,episode.energy_scale.count);
            if !tight && speed == 0.1 {
                assert_eq!(z.radial.count, 0);
                assert_eq!(z.attachment.count, 0);
            }
            if speed == 7.5 {
                assert!(z.radial.count > 0);
                assert!(z.radial.max_correction_m > 0.);
                assert!(z.max_removed_outward_speed_m_s > 0.);
                if !tight {
                    assert!(first_only);
                    // The clipped peak is invisible at 120 Hz in this fixture.
                    assert!(peak < 0.020 && (peak_240_hz - 0.020).abs() < 1e-10);
                }
            }
            if tight && speed == 7.5 {
                assert!(z.attachment.count > 0);
                assert!(z.attachment.max_correction_m > 0.);
                assert!(peak_240_hz <= 0.0005 + 1e-10);
            } else if !tight {
                assert_eq!(z.attachment.count, 0);
            }
            if coupled && tight && speed == 7.5 {
                assert!(episode.energy_scale.count > 0);
                assert!(episode.energy_scale.max_correction_m > 0.);
            }
            assert_eq!(episode.steps, 240);
            let before = pair.projection_metrics();
            assert!(pair.advance(f64::NAN, &input).is_err());
            assert_eq!(pair.projection_metrics(), before);
            pair.advance(h / 2., &input).unwrap();
            assert_eq!(pair.projection_metrics(), ProjectionMetrics::default());
            pair.advance(h / 2., &input).unwrap();
            assert_eq!(pair.projection_metrics().steps, 1);
        }
    }
}

use rabbit_body::*;
fn length(q: [f64; 3]) -> f64 {
    q.iter().map(|x| x * x).sum::<f64>().sqrt()
}
const Z: TissueZone = TissueZone::LeftChest;
fn sample(
    p: &AnatomyProfile,
    e: BodyEquipment,
    anchor: bool,
    coupled: bool,
    motion: BodyMotion,
    style: GaitStyle,
    frequency: f64,
) -> [f64; 7] {
    let mut d = BodyDynamics::with_anatomy(p.clone()).unwrap();
    if coupled {
        d.set_couplings(reference_couplings()).unwrap();
    }
    if anchor {
        d.set_tissue_attachments(Some(TissueAttachments::for_profile(p)))
            .unwrap();
    }
    d.set_equipment(e);
    d.set_gait_style(style);
    d.set_walk_frequency_hz(frequency).unwrap();
    for _ in 0..120 {
        d.advance(1. / 120., BodyMotion::Stand).unwrap();
    }
    let (mut min, mut max) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    let (mut peak, mut vel, mut acc, mut strain, mut hip) = (0f64, 0f64, 0f64, 0f64, 0f64);
    for n in 0..600 {
        d.advance(1. / 120., motion).unwrap();
        if n < 240 && motion == BodyMotion::Walk {
            continue;
        }
        let l = d.local_tissue_state(Z);
        for i in 0..3 {
            min[i] = min[i].min(l.displacement_m[i]);
            max[i] = max[i].max(l.displacement_m[i]);
        }
        peak = peak.max(length(l.displacement_m));
        vel = vel.max(length(l.velocity_m_s));
        acc = acc.max(length(d.zone_kinematics(Z).linear_acceleration_m_s2));
        hip = hip.max(length(
            d.local_tissue_state(TissueZone::LeftHip).displacement_m,
        ));
        if let Some(a) = d.attachment_metrics(Z) {
            strain = strain.max(a.usage);
        }
    }
    let range = length(std::array::from_fn(|i| max[i] - min[i]));
    [
        range * 1000.,
        peak * 1000.,
        vel * 1000.,
        acc,
        strain,
        hip * 1000.,
        (max[1] - min[1]) * 1000.,
    ]
}
#[test]
fn actual_profile_secondary_motion_diagnostics() {
    let p = match std::env::var("RABBIT_TEST_PROFILE") {
        Ok(path) => AnatomyProfile::from_json(&std::fs::read_to_string(path).unwrap()).unwrap(),
        Err(_) => AnatomyProfile::reference(),
    };
    println!("profile {}: [range diagonal mm, peak mm, speed mm/s, anchor acceleration m/s², strain usage, hip peak mm, vertical span mm]",p.id);
    for motion in [BodyMotion::Walk, BodyMotion::Jump] {
        for (a, c) in [(false, false), (false, true), (true, false), (true, true)] {
            let base = sample(
                &p,
                BodyEquipment::Baseline,
                a,
                c,
                motion,
                GaitStyle::Legacy,
                0.9,
            );
            let cloth = sample(
                &p,
                BodyEquipment::Cloth,
                a,
                c,
                motion,
                GaitStyle::Legacy,
                0.9,
            );
            println!("{motion:?} anchored={a} coupled={c} BASE={base:?} CLOTH={cloth:?}");
            assert!(base[0] > cloth[0]);
            assert!(base[4] <= 1. + 1e-8);
        }
    }
    for style in [
        GaitStyle::Legacy,
        GaitStyle::Pendular,
        GaitStyle::ReferenceCalibrated,
    ] {
        for frequency in [0.9, 1.1, 1.25] {
            let b = sample(
                &p,
                BodyEquipment::Baseline,
                true,
                true,
                BodyMotion::Walk,
                style,
                frequency,
            );
            let c = sample(
                &p,
                BodyEquipment::Cloth,
                true,
                true,
                BodyMotion::Walk,
                style,
                frequency,
            );
            println!("CADENCE {style:?} {frequency}Hz BASE={b:?} CLOTH={c:?}");
        }
    }
}
#[test]
fn regional_shape_scales_mass_stiffness_and_limits_without_restarting() {
    let p = AnatomyProfile::reference();
    let mut d = BodyDynamics::with_anatomy(p.clone()).unwrap();
    d.set_tissue_attachments(Some(TissueAttachments::for_profile(&p)))
        .unwrap();
    let original = d.tissue_parameters(Z);
    let old = d.attachment_metrics(Z).unwrap();
    let center = d.zone_anchor(Z);
    let radius = |a: [f64; 3]| length(std::array::from_fn(|i| a[i] - center[i]));
    d.set_regional_tissue_shape(1.06, 0.94).unwrap();
    let new = d.tissue_parameters(Z);
    assert!((new.effective_mass_kg / original.effective_mass_kg - 1.06_f64.powi(3)).abs() < 1e-10);
    assert!((new.frequency_hz / original.frequency_hz - 1. / 1.06).abs() < 1e-10);
    let newm = d.attachment_metrics(Z).unwrap();
    assert!((radius(newm.anchor_world_m[0]) / radius(old.anchor_world_m[0]) - 1.06).abs() < 1e-8);
    d.set_regional_tissue_shape(1., 1.).unwrap();
    assert!((d.tissue_parameters(Z).effective_mass_kg - original.effective_mass_kg).abs() < 1e-10);
    assert!(d.set_regional_tissue_shape(1.1, 1.).is_err());
}

#[test]
fn scaled_anchored_acceleration_recovery_dt_invariant() {
    let p = AnatomyProfile::reference_coupled();
    let mut states = Vec::new();
    for hz in [30, 60, 120] {
        let mut d = BodyDynamics::with_anatomy(p.clone()).unwrap();
        d.set_tissue_attachments(Some(TissueAttachments::for_profile(&p)))
            .unwrap();
        d.set_regional_tissue_shape(1.06, 0.94).unwrap();
        d.set_base_acceleration_m_s2([0., 6., 0.]).unwrap();
        for _ in 0..hz {
            d.advance(1. / hz as f64, BodyMotion::Stand).unwrap();
        }
        let before = length(d.local_tissue_state(Z).displacement_m);
        assert!(before > 0.001);
        assert!(d.attachment_metrics(Z).unwrap().usage <= 1.);
        d.set_base_acceleration_m_s2([0.; 3]).unwrap();
        for _ in 0..2 * hz {
            d.advance(1. / hz as f64, BodyMotion::Stand).unwrap();
        }
        let after = d.local_tissue_state(Z).displacement_m;
        assert!(length(after) < before * 0.02);
        states.push(after);
    }
    assert_eq!(states[0], states[1]);
    assert_eq!(states[0], states[2]);
}

use rabbit_body::{BodyEquipment, BodyMotion, Detail};
use rabbit_lab::{
    full::{FullLab, FullParams},
    local_asset_full::{self, LocalLocalAsset},
    model_binding,
};
use rabbit_render::RenderOptions;

#[test]
fn cc0_squat_model_profile_reaches_top_bottom_and_setup_clock_is_zero() {
    let m = model_binding::cc0_model().unwrap();
    let mut r = m.rig(Detail::Far, BodyEquipment::Baseline).unwrap();
    r.prepare_barbell_squat().unwrap();
    let ready = r.body_metrics();
    assert_eq!(ready.time_s, 0.);
    assert_eq!(ready.barbell_squat.unwrap().depth_fraction, 0.);
    let start = *r.joints();
    for _ in 0..216 {
        r.advance(1. / 120., BodyMotion::BarbellSquat).unwrap();
    }
    let bottom = r.body_metrics();
    let b = bottom.barbell_squat.unwrap();
    assert_eq!(b.depth_fraction, 1.);
    assert_eq!(bottom.floor_contact, [true, true]);
    assert!(b.hand_ik_residual_m.iter().all(|v| *v < 1e-6));
    assert!(b.ankle_ik_residual_m.iter().all(|v| *v < 1e-6));
    assert!((r.joints()[0][1] - start[0][1]).abs() > 0.10);
    for _ in 216..480 {
        r.advance(1. / 120., BodyMotion::BarbellSquat).unwrap();
    }
    assert!(r
        .joints()
        .iter()
        .zip(start)
        .all(|(a, b)| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 2e-6)));
}

#[test]
#[ignore = "offscreen GPU required"]
fn cc0_squat_renders_real_rigid_prop_and_disables_it() {
    let mut l = FullLab::new(FullParams {
        width: 480,
        height: 480,
        detail: Detail::Far,
        motion: BodyMotion::BarbellSquat,
        ..Default::default()
    })
    .unwrap();
    assert_eq!(l.rig.body_metrics().time_s, 0.);
    assert_eq!(l.squat_info()["bar_visible"], true);
    assert_eq!(l.squat_info()["source_joint_count"], 0);
    l.draw(0.35, 1.).unwrap();
    let top = l.renderer.capture().unwrap();
    for _ in 0..216 {
        l.tick().unwrap();
    }
    l.update_visual().unwrap();
    l.draw(0.35, 1.).unwrap();
    let bottom = l.renderer.capture().unwrap();
    assert!(top.rgba != bottom.rgba);
    assert_eq!(
        l.rig.body_metrics().barbell_squat.unwrap().depth_fraction,
        1.
    );
    l.p.motion = BodyMotion::Stand;
    l.update_visual().unwrap();
    assert_eq!(l.squat_info()["bar_visible"], false);
}

#[test]
#[ignore = "authorized local clothed LocalSample's prepared 52-source-joint cache and offscreen GPU required"]
fn actual_source_squat_grip_feet_and_cloth_lifecycle() {
    let mut l = LocalLocalAsset::new_local_sample(600, 600, Detail::Far).unwrap();
    l.set_cloth_enabled(false).unwrap();
    assert!(l.squat_available());
    let cam = local_asset_full::camera(0.3, 1., false);
    l.draw(cam, RenderOptions::default()).unwrap();
    let source = l.renderer.capture().unwrap().rgba;
    l.prepare_barbell_squat().unwrap();
    assert_eq!(l.rig.body_metrics().time_s, 0.);
    let check = |l: &LocalLocalAsset| {
        let j = l.squat_info();
        for k in [
            "source_joint_count",
            "weighted_joint_count",
            "retargeted_joint_count",
        ] {
            assert_eq!(j[k], 52);
        }
        assert_eq!(j["articulated_hand_joint_count"], 32);
        assert_eq!(j["bar_visible"], true);
        let poses = l.squat_rig_joints().unwrap();
        assert_eq!(poses.len(), 52);
        for (i, p) in poses.iter().enumerate() {
            assert!(p.position_m.iter().all(|x| x.is_finite()));
            assert!(p.parent.is_none_or(|parent| parent < i));
        }
        for side in 0..2 {
            for k in [
                "wrist_residual_m",
                "ankle_residual_m",
                "phalanx_length_residual_m",
            ] {
                assert!(j[k][side].as_f64().unwrap() < 1e-5);
            }
            assert!(j["shoe_min_y_m"][side].as_f64().unwrap().abs() < 0.001);
            for k in ["palm_contact", "finger_contact"] {
                assert!(j[k]["contact_within_3mm"][side].as_u64().unwrap() > 0);
                assert_eq!(j[k]["penetration_over_1mm"][side], 0);
                assert!(j[k]["min_surface_clearance_m"][side].as_f64().unwrap() > 0.);
            }
            assert!(j["contact_projection_max_m"][side].as_f64().unwrap() <= 0.010);
        }
    };
    check(&l);
    l.draw(cam, RenderOptions::default()).unwrap();
    let top = l.renderer.capture().unwrap().rgba;
    assert!(top != source);
    for _ in 0..216 {
        l.tick().unwrap();
    }
    l.update_pose().unwrap();
    check(&l);
    l.draw(cam, RenderOptions::default()).unwrap();
    assert!(l.renderer.capture().unwrap().rgba != top);
    assert_eq!(
        l.rig.body_metrics().barbell_squat.unwrap().depth_fraction,
        1.
    );
    l.set_cloth_enabled(true).unwrap();
    for _ in 0..8 {
        l.tick().unwrap();
    }
    l.update_pose().unwrap();
    check(&l);
    let cloth = l.cloth_info();
    assert_eq!(cloth["metrics_valid"], true);
    assert_eq!(cloth["fine_metrics_valid"], true);
    assert_eq!(cloth["steps"], 8);
    l.reset_source_pose();
    assert_eq!(l.squat_info()["bar_visible"], false);
    assert!(l.squat_rig_joints().is_none());
    l.draw(cam, RenderOptions::default()).unwrap();
    assert!(l.renderer.capture().unwrap().rgba == source);
}

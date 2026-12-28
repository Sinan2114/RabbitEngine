use rabbit_body::{BodyMotion, Detail};
use rabbit_lab::local_asset_full::{self, LocalLocalAsset};
use rabbit_render::{Camera, RenderOptions};

#[test]
#[ignore = "authorized clothed local LocalSample source-rig and offscreen GPU required"]
fn actual_source_drive_identity_edits_motion_and_optics() {
    let mut l = LocalLocalAsset::new_local_sample(600, 600, Detail::Far).unwrap();
    l.set_cloth_enabled(false).unwrap();
    l.update_pose().unwrap();
    let check = |m: &LocalLocalAsset| {
        let q = m.source_rig_info();
        assert_eq!(q["source_joint_count"], 52);
        assert_eq!(q["weighted_joint_count"], 52);
        assert_eq!(q["drive_metrics"]["spring_joints"], 52);
        assert_eq!(q["rotation_state_components"], 156);
        assert!(q["max_link_error_m"].as_f64().unwrap() < 1e-5);
        let parity = m.verify_source_skin();
        eprintln!("SOURCE-SKIN-PARITY {}", parity);
        assert_eq!(parity["valid"], true);
        assert!(parity["max_position_error_m"].as_f64().unwrap() < 1e-5);
        assert!(parity["max_normal_vector_error"].as_f64().unwrap() < 1e-4);
    };
    check(&l);
    let initial = l.source_joints().unwrap().to_vec();
    let idx = initial
        .iter()
        .position(|p| p.name == "mixamorigLeftHandIndex2")
        .unwrap();
    let tip = initial
        .iter()
        .position(|p| p.name == "mixamorigLeftHandIndex3")
        .unwrap();
    let other = initial
        .iter()
        .position(|p| p.name == "mixamorigLeftHandPinky3")
        .unwrap();
    let center = l.source_skin_center(tip).unwrap();
    let ticks = l.source_rig_info()["drive_step_count"].clone();
    l.edit_source_joint(idx, [0., 0., 25.], l.source_curl().unwrap())
        .unwrap();
    check(&l);
    let poses = l.source_joints().unwrap();
    let dist = |a: [f32; 3], b: [f32; 3]| {
        a.into_iter()
            .zip(b)
            .map(|(x, y)| (x - y).powi(2))
            .sum::<f32>()
            .sqrt()
    };
    let tip_delta = dist(poses[tip].position_m, initial[tip].position_m);
    let other_delta = dist(poses[other].position_m, initial[other].position_m);
    let skin_delta = dist(l.source_skin_center(tip).unwrap(), center);
    eprintln!("SOURCE-FINGER-EDIT tip_m={tip_delta} independent_sibling_m={other_delta} weighted_skin_center_m={skin_delta}");
    assert!(tip_delta > 0.001 && skin_delta > 0.001 && other_delta < 0.0001);
    assert_eq!(l.source_rig_info()["drive_step_count"], ticks);
    assert_eq!(l.source_rig_info()["world_velocity_valid"], false);
    l.clear_source_edits().unwrap();
    check(&l);
    for (m, ticks) in [
        (BodyMotion::Stand, 20),
        (BodyMotion::Walk, 40),
        (BodyMotion::Jump, 65),
        (BodyMotion::BarbellSquat, 216),
    ] {
        if m == BodyMotion::BarbellSquat {
            l.prepare_barbell_squat().unwrap();
        } else {
            l.motion = m;
        }
        for _ in 0..ticks {
            l.tick().unwrap();
        }
        l.update_pose().unwrap();
        check(&l);
        let info = l.source_rig_info();
        eprintln!("SOURCE-ACTUAL-MOTION {m:?} {info}");
        assert_eq!(info["world_velocity_valid"], true);
        let pose = l.source_joints().unwrap().to_vec();
        let clock = info["drive_step_count"].clone();
        l.update_pose().unwrap();
        assert_eq!(l.source_rig_info()["drive_step_count"], clock);
        assert!(pose
            .iter()
            .zip(l.source_joints().unwrap())
            .all(|(a, b)| a.position_m == b.position_m
                && a.rotation_xyzw == b.rotation_xyzw
                && a.angular_velocity_rad_s == b.angular_velocity_rad_s));
    }
    // Both optical options independently apply to verified real materials and
    // disabled source rendering exactly restores the previous pixels.
    l.reset_source_pose();
    let opt = RenderOptions::default();
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../artifacts/live-rig-v2");
    std::fs::create_dir_all(&dir).unwrap();
    let head = local_asset_full::camera(0.35, 1.0, true);
    let fabric = Camera {
        eye: [0.7, 1.41, 2.0],
        target: [0.12, 1.29, 0.0],
        up: [0., 1., 0.],
        vertical_span_m: 0.52,
        near_m: 0.01,
        far_m: 9.,
    };
    for (cam, name) in [(head, "skin-optics"), (fabric, "fabric-optics")] {
        l.draw(cam, opt).unwrap();
        let off = l.renderer.capture().unwrap();
        off.save_png(dir.join(format!("{name}-off.png"))).unwrap();
        if name == "skin-optics" {
            l.set_skin_scattering_profile_enabled(true).unwrap();
        } else {
            l.set_directional_fabric_strength(0.7).unwrap();
        }
        l.draw(cam, opt).unwrap();
        let on = l.renderer.capture().unwrap();
        on.save_png(dir.join(format!("{name}-on.png"))).unwrap();
        let changed = off
            .rgba
            .chunks_exact(4)
            .zip(on.rgba.chunks_exact(4))
            .filter(|(a, b)| a != b)
            .count();
        eprintln!("ACTUAL-OPTICS {name} changed_pixels={changed}");
        assert!(changed > 0);
        l.set_skin_scattering_profile_enabled(false).unwrap();
        l.set_directional_fabric_strength(0.).unwrap();
        l.draw(cam, opt).unwrap();
        assert!(l.renderer.capture().unwrap().rgba == off.rgba);
    }
}

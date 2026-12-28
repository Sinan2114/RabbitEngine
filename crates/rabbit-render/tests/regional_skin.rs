use glam::Vec3;
use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use rabbit_render::{
    BoundSurface, Camera, Dielectric, MaterialChannel, OffscreenRenderer, PbrAtlas, PbrVertex,
    RenderOptions, RgbaImage, SkinRegion, SkinRegionWeights, VertexMaterial,
};

const WIDTH: u32 = 640;
const HEIGHT: u32 = 640;
const NX: usize = 32;
const NY: usize = 64;

struct Patch {
    topology: SurfaceTopology,
    rest: SurfaceFrame,
    bent: SurfaceFrame,
    uv: Vec<PbrVertex>,
}
fn patch() -> Patch {
    let count = (NX + 1) * (NY + 1);
    let mut indices = Vec::new();
    let mut rest = SurfaceFrame {
        mesh_id: 47,
        time_s: 0.,
        positions: Vec::with_capacity(count),
        normals: Vec::with_capacity(count),
    };
    let mut bent = rest.clone();
    let mut uv = Vec::with_capacity(count);
    for j in 0..=NY {
        let v = j as f32 / NY as f32;
        let y = (v - 0.5) * 0.24;
        let t = (y / 0.033).tanh();
        let y_bent = y - 0.014 * t;
        let dz = 0.018 * (1. - t * t);
        let dy = 1. - 0.014 / 0.033 * (1. - t * t);
        let dz_dy = -0.036 / 0.033 * t * (1. - t * t);
        for i in 0..=NX {
            let u = i as f32 / NX as f32;
            let x = (u - 0.5) * 0.16;
            let z = 0.018 * (1. - (x / 0.08).powi(2));
            let dz_dx = -0.036 * x / (0.08 * 0.08);
            rest.positions.push([x, y, z]);
            rest.normals
                .push(Vec3::new(-dz_dx, 0., 1.).normalize().to_array());
            bent.positions.push([x, y_bent, z + dz]);
            bent.normals
                .push(Vec3::new(-dz_dx * dy, -dz_dy, dy).normalize().to_array());
            uv.push(PbrVertex::new([u, v], 0.));
            if i < NX && j < NY {
                let a = (j * (NX + 1) + i) as u32;
                let b = a + 1;
                let c = a + (NX + 1) as u32;
                let d = c + 1;
                indices.extend([a, b, d, a, d, c]);
            }
        }
    }
    Patch {
        topology: SurfaceTopology {
            mesh_id: rest.mesh_id,
            lod: 0,
            vertex_count: count as u32,
            indices,
        },
        rest,
        bent,
        uv,
    }
}
fn camera(offset: [f32; 3]) -> Camera {
    Camera {
        eye: [offset[0], offset[1], offset[2] + 0.6],
        target: offset,
        up: [0., 1., 0.],
        vertical_span_m: 0.28,
        near_m: 0.01,
        far_m: 10.,
    }
}
fn palette(skin: bool, patch: &Patch) -> Vec<VertexMaterial> {
    let material = VertexMaterial::gltf([0.49, 0.245, 0.16], 0.5, 0., skin).with_character_detail();
    vec![material; patch.topology.vertex_count as usize]
}
fn bind(renderer: &OffscreenRenderer, patch: &Patch, palette: &[VertexMaterial]) -> BoundSurface {
    let mesh = renderer
        .bind_pbr(&patch.topology, palette, &patch.uv, &PbrAtlas::default())
        .unwrap();
    renderer
        .init_material_reference(&mesh, &patch.rest)
        .unwrap();
    mesh
}
fn capture(
    renderer: &OffscreenRenderer,
    mesh: &BoundSurface,
    frame: &SurfaceFrame,
    channel: MaterialChannel,
    micro_normal: bool,
    offset: [f32; 3],
) -> RgbaImage {
    capture_camera(renderer, mesh, frame, channel, micro_normal, camera(offset))
}
fn capture_camera(
    renderer: &OffscreenRenderer,
    mesh: &BoundSurface,
    frame: &SurfaceFrame,
    channel: MaterialChannel,
    micro_normal: bool,
    camera: Camera,
) -> RgbaImage {
    renderer
        .draw_options(
            mesh,
            frame,
            camera,
            Dielectric::default(),
            RenderOptions {
                channel,
                micro_normal,
                shadows: false,
                ..RenderOptions::default()
            },
        )
        .unwrap();
    renderer.capture().unwrap()
}
fn save(image: &RgbaImage, name: &str) {
    if let Some(dir) = std::env::var_os("RABBIT_REGIONAL_SKIN_CAPTURE_DIR") {
        let path = std::path::PathBuf::from(dir);
        std::fs::create_dir_all(&path).unwrap();
        image.save_png(path.join(name)).unwrap();
    }
}

/// Same fixture before/after introducing the zero-default additional layer.
#[test]
#[ignore = "requires a compatible GPU adapter"]
fn capture_regional_skin_baseline() {
    let patch = patch();
    let renderer = OffscreenRenderer::new(WIDTH, HEIGHT).unwrap();
    println!("adapter {:?}", renderer.adapter());
    for skin in [true, false] {
        let mesh = bind(&renderer, &patch, &palette(skin, &patch));
        for (pose, frame) in [("rest", &patch.rest), ("bend", &patch.bent)] {
            for channel in [
                MaterialChannel::Lit,
                MaterialChannel::WorldNormal,
                MaterialChannel::Roughness,
                MaterialChannel::BaseColor,
            ] {
                for micro in [true, false] {
                    let image = capture(&renderer, &mesh, frame, channel, micro, [0.; 3]);
                    assert!(image.covered_pixels() > 150_000);
                    save(
                        &image,
                        &format!("baseline-skin-{skin}-{pose}-{channel:?}-micro-{micro}.png"),
                    );
                }
            }
        }
    }
}

fn mask_region(base: &[VertexMaterial], region: SkinRegion) -> Vec<VertexMaterial> {
    base.iter()
        .map(|m| m.with_regional_skin_wrinkles(region))
        .collect()
}

#[derive(Debug)]
struct RoiDelta {
    mean: f64,
    signed: f64,
    max: u8,
    changed: usize,
}
fn center_delta(before: &RgbaImage, after: &RgbaImage) -> RoiDelta {
    assert_eq!((before.width, before.height), (WIDTH, HEIGHT));
    assert_eq!((after.width, after.height), (WIDTH, HEIGHT));
    let mut total = 0u64;
    let mut signed = 0i64;
    let mut max = 0u8;
    let mut changed = 0usize;
    let mut count = 0usize;
    // Fixed center covering the most compressed band; safely inside the
    // surface for all evaluated poses, so silhouettes cannot fake differences.
    for y in 275..365 {
        for x in 240..400 {
            let at = ((y * WIDTH + x) * 4) as usize;
            assert_eq!(before.rgba[at + 3], 255, "control ROI not covered");
            assert_eq!(after.rgba[at + 3], 255, "test ROI not covered");
            let mut px_changed = false;
            for k in 0..3 {
                let d = before.rgba[at + k].abs_diff(after.rgba[at + k]);
                total += u64::from(d);
                signed += i64::from(after.rgba[at + k]) - i64::from(before.rgba[at + k]);
                max = max.max(d);
                px_changed |= d > 1;
                count += 1;
            }
            changed += usize::from(px_changed);
        }
    }
    RoiDelta {
        mean: total as f64 / count as f64,
        signed: signed as f64 / count as f64,
        max,
        changed,
    }
}

#[test]
#[ignore = "requires a compatible GPU adapter"]
fn regional_skin_responds_to_compression_not_rigid_motion() {
    let patch = patch();
    let renderer = OffscreenRenderer::new(WIDTH, HEIGHT).unwrap();
    let base = palette(true, &patch);
    let mesh = bind(&renderer, &patch, &base);
    let channel = MaterialChannel::Roughness;
    let rest_control = capture(&renderer, &mesh, &patch.rest, channel, true, [0.; 3]);
    let bend_control = capture(&renderer, &mesh, &patch.bent, channel, true, [0.; 3]);
    let rest_normal = capture(
        &renderer,
        &mesh,
        &patch.rest,
        MaterialChannel::WorldNormal,
        true,
        [0.; 3],
    );
    let bend_normal = capture(
        &renderer,
        &mesh,
        &patch.bent,
        MaterialChannel::WorldNormal,
        true,
        [0.; 3],
    );
    let rest_lit = capture(
        &renderer,
        &mesh,
        &patch.rest,
        MaterialChannel::Lit,
        true,
        [0.; 3],
    );
    let bend_lit = capture(
        &renderer,
        &mesh,
        &patch.bent,
        MaterialChannel::Lit,
        true,
        [0.; 3],
    );
    save(&rest_lit, "rest-control-lit.png");
    save(&bend_lit, "bend-control-lit.png");
    save(&rest_normal, "rest-control-normal.png");
    save(&bend_normal, "bend-control-normal.png");
    let mut dynamic_roughness = Vec::new();
    for region in [
        SkinRegion::General,
        SkinRegion::Forearm,
        SkinRegion::Flexion,
    ] {
        let materials = mask_region(&base, region);
        let regional = bind(&renderer, &patch, &materials);
        let rest = capture(&renderer, &regional, &patch.rest, channel, true, [0.; 3]);
        let bend = capture(&renderer, &regional, &patch.bent, channel, true, [0.; 3]);
        let a = center_delta(&rest_control, &rest);
        let b = center_delta(&bend_control, &bend);
        println!("{region:?} roughness rest delta={a:?}, bend delta={b:?}");
        assert!(
            b.signed > a.signed + 1.0,
            "compression didn't roughen {region:?}"
        );
        dynamic_roughness.push(b.signed - a.signed);
        let rn = capture(
            &renderer,
            &regional,
            &patch.rest,
            MaterialChannel::WorldNormal,
            true,
            [0.; 3],
        );
        let bn = capture(
            &renderer,
            &regional,
            &patch.bent,
            MaterialChannel::WorldNormal,
            true,
            [0.; 3],
        );
        let a = center_delta(&rest_normal, &rn);
        let b = center_delta(&bend_normal, &bn);
        println!("{region:?} normal rest delta={a:?}, bend delta={b:?}");
        assert!(
            b.mean > a.mean + 0.1 && b.changed > 100 && b.max >= 2,
            "compression didn't produce extra resolved normal detail"
        );
        save(&rn, &format!("rest-{region:?}-normal.png"));
        save(&bn, &format!("bend-{region:?}-normal.png"));
        save(&rest, &format!("rest-{region:?}-roughness.png"));
        save(&bend, &format!("bend-{region:?}-roughness.png"));
        let rest_img = capture(
            &renderer,
            &regional,
            &patch.rest,
            MaterialChannel::Lit,
            true,
            [0.; 3],
        );
        let bend_img = capture(
            &renderer,
            &regional,
            &patch.bent,
            MaterialChannel::Lit,
            true,
            [0.; 3],
        );
        save(&rest_img, &format!("rest-{region:?}-lit.png"));
        save(&bend_img, &format!("bend-{region:?}-lit.png"));
        // Opt-in master disable must be pixel-identical for all output modes.
        for channel in [
            MaterialChannel::Lit,
            MaterialChannel::WorldNormal,
            MaterialChannel::Roughness,
            MaterialChannel::BaseColor,
        ] {
            let old = capture(&renderer, &mesh, &patch.bent, channel, false, [0.; 3]);
            let new = capture(&renderer, &regional, &patch.bent, channel, false, [0.; 3]);
            assert_eq!(
                old.rgba, new.rgba,
                "master off not exact, {region:?}/{channel:?}"
            );
        }
    }
    // Same physical patch, explicitly different regions. Flexion should be
    // more responsive than generic skin, not merely a different label.
    assert!(dynamic_roughness[2] > dynamic_roughness[0]);

    let regional = bind(&renderer, &patch, &mask_region(&base, SkinRegion::Flexion));
    let rest = capture(&renderer, &regional, &patch.rest, channel, true, [0.; 3]);
    // Translation with co-moving camera: reference coordinates remain frozen.
    let offset = [0.03125, 0.015625, 0.0625];
    let mut moved = patch.rest.clone();
    for p in &mut moved.positions {
        *p = (Vec3::from_array(*p) + Vec3::from_array(offset)).to_array();
    }
    let translated = capture(&renderer, &regional, &moved, channel, true, offset);
    let translation_delta = center_delta(&rest, &translated);
    println!("rigid translation roughness={translation_delta:?}");
    assert!(translation_delta.mean <= 0.05 && translation_delta.max <= 2);

    // Spin the mesh and camera together to preserve the same projected rest
    // points. Roughness is view-light independent, hence must not accumulate
    // fictitious strain under a rigid rotation.
    let spin = glam::Quat::from_rotation_z(0.63);
    let mut rotated = patch.rest.clone();
    for p in &mut rotated.positions {
        *p = (spin * Vec3::from_array(*p)).to_array();
    }
    for n in &mut rotated.normals {
        *n = (spin * Vec3::from_array(*n)).to_array();
    }
    let mut rotated_camera = camera([0.; 3]);
    rotated_camera.up = (spin * Vec3::Y).to_array();
    let rotated_img = capture_camera(
        &renderer,
        &regional,
        &rotated,
        channel,
        true,
        rotated_camera,
    );
    let rotation_delta = center_delta(&rest, &rotated_img);
    println!("rigid rotation roughness={rotation_delta:?}");
    assert!(rotation_delta.mean <= 0.05 && rotation_delta.max <= 2);

    // A real extension is not treated as compression.
    let mut stretched = patch.rest.clone();
    for p in &mut stretched.positions {
        p[1] *= 1.25;
    }
    let sc = capture(&renderer, &mesh, &stretched, channel, true, [0.; 3]);
    let si = capture(&renderer, &regional, &stretched, channel, true, [0.; 3]);
    let stretch_delta = center_delta(&sc, &si);
    let rest_delta = center_delta(&rest_control, &rest);
    println!("stretched skin roughness delta={stretch_delta:?}");
    assert!(stretch_delta.signed < rest_delta.signed - 0.5);

    // Smooth overlapping regional weights with no hardcoded anatomy or phase shift.
    let mixed: Vec<_> = base
        .iter()
        .zip(&patch.rest.positions)
        .map(|(m, p)| {
            let t = (1. - (p[1].abs() - 0.012) / 0.065).clamp(0., 1.);
            let flex = t * t * (3. - 2. * t);
            m.with_regional_skin_weights(SkinRegionWeights {
                general: (1. - flex) * 0.25,
                forearm: (1. - flex) * 0.75,
                flexion: flex,
            })
        })
        .collect();
    let blended = bind(&renderer, &patch, &mixed);
    for (name, frame) in [("rest", &patch.rest), ("bend", &patch.bent)] {
        let lit = capture(
            &renderer,
            &blended,
            frame,
            MaterialChannel::Lit,
            true,
            [0.; 3],
        );
        save(&lit, &format!("{name}-blended-lit.png"));
    }

    // Non-skin cannot opt in through palette control; test GPU parity too.
    let not_skin = palette(false, &patch);
    let plain = bind(&renderer, &patch, &not_skin);
    let attempted = bind(
        &renderer,
        &patch,
        &mask_region(&not_skin, SkinRegion::Flexion),
    );
    for channel in [
        MaterialChannel::Lit,
        MaterialChannel::WorldNormal,
        MaterialChannel::BaseColor,
        MaterialChannel::Roughness,
    ] {
        let a = capture(&renderer, &plain, &patch.bent, channel, true, [0.; 3]);
        let b = capture(&renderer, &attempted, &patch.bent, channel, true, [0.; 3]);
        assert_eq!(a.rgba, b.rgba, "non-skin changed: {channel:?}");
    }
}

#[test]
#[ignore = "requires a compatible GPU with timestamp queries; run without competing GPU jobs"]
fn measure_regional_skin_close_gpu_overhead() {
    let patch = patch();
    let renderer = OffscreenRenderer::new(1280, 720).unwrap();
    let base = palette(true, &patch);
    let plain = bind(&renderer, &patch, &base);
    let active = bind(&renderer, &patch, &mask_region(&base, SkinRegion::Flexion));
    let mut camera = camera([0.; 3]);
    camera.vertical_span_m = 0.18;
    let material = Dielectric::default();
    let options = RenderOptions {
        shadows: false,
        ..RenderOptions::default()
    };
    let run = |mesh: &BoundSurface| {
        renderer
            .draw_options(mesh, &patch.bent, camera, material, options)
            .unwrap();
        renderer
            .pass_ms()
            .unwrap()
            .expect("GPU timestamps unavailable")
    };
    for _ in 0..20 {
        run(&plain);
        run(&active);
    }
    let mut times = [Vec::new(), Vec::new()];
    for frame in 0..100 {
        // Counterbalance order to reduce thermal/clock bias.
        for i in [frame % 2, 1 - (frame % 2)] {
            let ms = run(if i == 0 { &plain } else { &active });
            times[i].push(ms);
        }
    }
    let stats = |v: &mut [f64]| {
        v.sort_by(f64::total_cmp);
        [v[49], v[94], v[99]]
    };
    let a = stats(&mut times[0]);
    let b = stats(&mut times[1]);
    let covered = renderer.capture().unwrap().covered_pixels();
    println!("adapter {:?}, 1280x720, 100 frames each, coverage {}, GPU-pass base p50/p95/max {:?}, regional {:?}, p95 overhead {:.4} ms",renderer.adapter(),covered,a,b,b[1]-a[1]);
}

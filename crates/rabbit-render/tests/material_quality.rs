use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use rabbit_render::{
    BoundSurface, Camera, Dielectric, DisplayLook, MaterialChannel, OffscreenRenderer, PbrAtlas,
    PbrVertex, RenderOptions, RgbaImage, SkinScatteringProfile, StudioLight, VertexMaterial,
};

const WIDTH: u32 = 480;
const HEIGHT: u32 = 320;

struct Fixture {
    topology: SurfaceTopology,
    frame: SurfaceFrame,
    materials: Vec<VertexMaterial>,
    uv: Vec<PbrVertex>,
}
fn fixture(left: VertexMaterial, right: VertexMaterial, step: f32, rotate_uv: bool) -> Fixture {
    let mut materials = vec![left; 4];
    materials.extend([right; 4]);
    let mut uv = Vec::new();
    for _ in 0..2 {
        uv.extend(
            [[0., 0.], [1., 0.], [1., 1.], [0., 1.]]
                .map(|[u, v]| PbrVertex::new(if rotate_uv { [v, 1. - u] } else { [u, v] }, 0.)),
        );
    }
    Fixture {
        topology: SurfaceTopology {
            mesh_id: 1,
            lod: 0,
            vertex_count: 8,
            indices: vec![0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7],
        },
        frame: SurfaceFrame {
            mesh_id: 1,
            time_s: 0.,
            positions: vec![
                [-0.04, -0.024, step],
                [0., -0.024, step],
                [0., 0.024, step],
                [-0.04, 0.024, step],
                [0., -0.024, 0.],
                [0.04, -0.024, 0.],
                [0.04, 0.024, 0.],
                [0., 0.024, 0.],
            ],
            normals: vec![[0., 0., 1.]; 8],
        },
        materials,
        uv,
    }
}
fn camera(distance: f32) -> Camera {
    Camera {
        eye: [0., 0., distance],
        target: [0.; 3],
        up: [0., 1., 0.],
        vertical_span_m: 0.06,
        near_m: 0.01,
        far_m: 10.,
    }
}
fn bind(r: &OffscreenRenderer, fixture: &Fixture) -> BoundSurface {
    let mesh = r
        .bind_pbr(
            &fixture.topology,
            &fixture.materials,
            &fixture.uv,
            &PbrAtlas::default(),
        )
        .unwrap();
    r.init_material_reference(&mesh, &fixture.frame).unwrap();
    mesh
}
fn draw(
    r: &OffscreenRenderer,
    mesh: &BoundSurface,
    frame: &SurfaceFrame,
    camera: Camera,
    channel: MaterialChannel,
    skin_diffusion: bool,
    ibl: bool,
) -> RgbaImage {
    r.draw_options(
        mesh,
        frame,
        camera,
        Dielectric {
            skin_diffusion,
            ..Dielectric::default()
        },
        RenderOptions {
            channel,
            studio: StudioLight::Side,
            display: DisplayLook {
                studio_ibl: ibl,
                ..DisplayLook::default()
            },
            micro_normal: false,
            shadows: false,
            ..RenderOptions::default()
        },
    )
    .unwrap();
    r.capture().unwrap()
}
fn save(img: &RgbaImage, name: &str) {
    if let Some(dir) = std::env::var_os("RABBIT_MATERIAL_QUALITY_CAPTURE_DIR") {
        let path = std::path::PathBuf::from(dir);
        std::fs::create_dir_all(&path).unwrap();
        img.save_png(path.join(name)).unwrap();
    }
}
fn skin(base: [f32; 3]) -> VertexMaterial {
    VertexMaterial::gltf(base, 0.48, 0., true).with_character_detail()
}
fn fabric() -> VertexMaterial {
    VertexMaterial::gltf([0.24, 0.13, 0.075], 0.38, 0., false)
        .as_fabric()
        .with_character_detail()
}
#[test]
#[ignore = "requires a compatible GPU adapter"]
fn capture_default_material_baseline() {
    let r = OffscreenRenderer::new(WIDTH, HEIGHT).unwrap();
    let left = skin([0.075, 0.035, 0.02]);
    let right = skin([0.65, 0.34, 0.225]);
    println!("adapter {:?}", r.adapter());
    for (depth_name, step) in [("coplanar", 0.), ("separated", 0.012)] {
        let f = fixture(left, right, step, false);
        let mesh = bind(&r, &f);
        for channel in [
            MaterialChannel::Lit,
            MaterialChannel::Diffuse,
            MaterialChannel::Specular,
        ] {
            for sss in [false, true] {
                let image = draw(&r, &mesh, &f.frame, camera(0.25), channel, sss, true);
                assert!(image.covered_pixels() > 90_000);
                save(
                    &image,
                    &format!("baseline-skin-{depth_name}-{channel:?}-sss-{sss}.png"),
                );
            }
        }
    }
    for rotate_uv in [false, true] {
        let f = fixture(fabric(), fabric(), 0., rotate_uv);
        let mesh = bind(&r, &f);
        for channel in [MaterialChannel::Lit, MaterialChannel::Specular] {
            for ibl in [false, true] {
                let image = draw(&r, &mesh, &f.frame, camera(0.25), channel, true, ibl);
                assert!(image.covered_pixels() > 90_000);
                save(
                    &image,
                    &format!("baseline-fabric-rotated-{rotate_uv}-{channel:?}-ibl-{ibl}.png"),
                );
            }
        }
    }
}

#[derive(Debug)]
struct Delta {
    mean: f64,
    max: u8,
    changed: usize,
}
fn delta(
    a: &RgbaImage,
    b: &RgbaImage,
    xs: std::ops::Range<u32>,
    ys: std::ops::Range<u32>,
) -> Delta {
    assert_eq!((a.width, a.height), (WIDTH, HEIGHT));
    assert_eq!((b.width, b.height), (WIDTH, HEIGHT));
    let mut total = 0u64;
    let mut max = 0u8;
    let mut count = 0usize;
    let mut changed = 0usize;
    for y in ys {
        for x in xs.clone() {
            let i = ((y * WIDTH + x) * 4) as usize;
            assert_eq!(a.rgba[i + 3], 255);
            assert_eq!(b.rgba[i + 3], 255);
            let mut px = false;
            for k in 0..3 {
                let d = a.rgba[i + k].abs_diff(b.rgba[i + k]);
                total += u64::from(d);
                max = max.max(d);
                px |= d > 1;
                count += 1;
            }
            changed += usize::from(px);
        }
    }
    Delta {
        mean: total as f64 / count as f64,
        max,
        changed,
    }
}
fn signed_red(out: &RgbaImage, base: &RgbaImage, xs: std::ops::Range<u32>) -> f64 {
    let mut sum = 0i64;
    let mut count = 0;
    for y in 145..175 {
        for x in xs.clone() {
            let i = ((y * WIDTH + x) * 4) as usize;
            assert_eq!(out.rgba[i + 3], 255);
            sum += i64::from(out.rgba[i]) - i64::from(base.rgba[i]);
            count += 1;
        }
    }
    sum as f64 / f64::from(count)
}
#[test]
#[ignore = "requires a compatible GPU adapter"]
fn skin_profiles_scatter_diffuse_and_reject_depth_seams() {
    let r = OffscreenRenderer::new(WIDTH, HEIGHT).unwrap();
    let left = skin([0.075, 0.035, 0.02]);
    let right = skin([0.65, 0.34, 0.225]);
    let c = fixture(left, right, 0., false);
    let mesh = bind(&r, &c);
    let cam = camera(0.25);
    let no_sss = draw(&r, &mesh, &c.frame, cam, MaterialChannel::Lit, false, true);
    let legacy = draw(&r, &mesh, &c.frame, cam, MaterialChannel::Lit, true, true);
    save(&no_sss, "skin-no-sss-lit.png");
    save(&legacy, "skin-legacy-sss-lit.png");
    let mut reach = Vec::new();
    for kind in [
        SkinScatteringProfile::Body,
        SkinScatteringProfile::Face,
        SkinScatteringProfile::Ear,
    ] {
        let f = fixture(
            left.with_skin_scattering_profile(kind),
            right.with_skin_scattering_profile(kind),
            0.,
            false,
        );
        let m = bind(&r, &f);
        let a = draw(&r, &m, &f.frame, cam, MaterialChannel::Lit, true, true);
        let d = delta(&legacy, &a, 224..256, 145..175);
        let red = signed_red(&a, &no_sss, 226..234);
        println!(
            "{kind:?} vs legacy edge delta={d:?}; red diffusion beyond near edge {red:.3} codes"
        );
        assert!(d.mean > 0.1 && d.max > 1 && d.changed > 20);
        reach.push(red);
        save(&a, &format!("skin-{kind:?}-sss-lit.png"));
        // Diagnostics and disabling the scattering master preserve exact prior pixels.
        for channel in [
            MaterialChannel::Diffuse,
            MaterialChannel::Specular,
            MaterialChannel::BaseColor,
        ] {
            let prev = draw(&r, &mesh, &c.frame, cam, channel, true, true);
            let next = draw(&r, &m, &f.frame, cam, channel, true, true);
            assert_eq!(
                prev.rgba, next.rgba,
                "Profile affected non-composited {channel:?}"
            );
        }
        let disabled = draw(&r, &m, &f.frame, cam, MaterialChannel::Lit, false, true);
        assert_eq!(
            no_sss.rgba, disabled.rgba,
            "scattering master off changed output"
        );
        // Correct axial depth must retain the exact profile under axial eye translation.
        let far = draw(
            &r,
            &m,
            &f.frame,
            camera(1.),
            MaterialChannel::Lit,
            true,
            true,
        );
        assert_eq!(
            a.rgba, far.rgba,
            "profile shading changed under ortho axial camera translation"
        );
    }
    assert!(
        reach[0] > reach[2] + 0.2,
        "Body broad profile should scatter further than compact Ear art preset: {reach:?}"
    );

    // A real 12mm surface step is wider than the depth gate; no cross-bleed.
    let f = fixture(
        left.with_skin_scattering_profile(SkinScatteringProfile::Body),
        right.with_skin_scattering_profile(SkinScatteringProfile::Body),
        0.012,
        false,
    );
    let m = bind(&r, &f);
    let off = draw(&r, &m, &f.frame, cam, MaterialChannel::Lit, false, true);
    let on = draw(&r, &m, &f.frame, cam, MaterialChannel::Lit, true, true);
    let seam = delta(&off, &on, 220..260, 145..175);
    println!("axial 12mm depth seam {seam:?}");
    assert!(seam.mean <= 0.05 && seam.max <= 1);
    save(&off, "skin-depth-step-off.png");
    save(&on, "skin-depth-step-profiled.png");

    // Uniform radiance remains uniform under normalized, bilaterally gated mass.
    let white = skin([0.18; 3]).with_skin_scattering_profile(SkinScatteringProfile::Body);
    let f = fixture(white, white, 0., false);
    let m = bind(&r, &f);
    let off = draw(&r, &m, &f.frame, cam, MaterialChannel::Lit, false, true);
    let on = draw(&r, &m, &f.frame, cam, MaterialChannel::Lit, true, true);
    assert_eq!(off.rgba, on.rgba, "uniform radiance was not preserved");

    // Profile and legacy skin depths have separate tags; do not transport
    // diffuse pixels across that mode boundary, and never blur fabric.
    let clad = fabric().with_skin_scattering_profile(SkinScatteringProfile::Body);
    let base_fixture = fixture(left, clad, 0., false);
    let base_mesh = bind(&r, &base_fixture);
    let f = fixture(
        left.with_skin_scattering_profile(SkinScatteringProfile::Body),
        clad,
        0.,
        false,
    );
    let m = bind(&r, &f);
    let before = draw(
        &r,
        &base_mesh,
        &base_fixture.frame,
        cam,
        MaterialChannel::Lit,
        true,
        true,
    );
    let after = draw(&r, &m, &f.frame, cam, MaterialChannel::Lit, true, true);
    let other = delta(&before, &after, 240..260, 145..175);
    assert_eq!(other.max, 0);
}

#[test]
#[ignore = "requires a compatible GPU adapter"]
fn directional_fabric_responds_to_uv_orientation_and_preserves_controls() {
    // Tilt the panel towards the side softbox reflection. A frontal plane
    // looking away from the back-biased probe shows little IBL highlight;
    // this is a physical geometry/control change, not shader retuning.
    let tilt = |mut f: Fixture| {
        let rotation = glam::Quat::from_rotation_y(-0.45);
        for p in &mut f.frame.positions {
            *p = (rotation * glam::Vec3::from_array(*p)).to_array();
        }
        for n in &mut f.frame.normals {
            *n = (rotation * glam::Vec3::from_array(*n)).to_array();
        }
        f
    };
    let r = OffscreenRenderer::new(WIDTH, HEIGHT).unwrap();
    let plain = fabric();
    let cam = camera(0.25);
    let f0 = tilt(fixture(plain, plain, 0., false));
    let f1 = tilt(fixture(plain, plain, 0., true));
    let m0 = bind(&r, &f0);
    let m1 = bind(&r, &f1);
    let directional = plain.with_directional_fabric(1.);
    let fa = tilt(fixture(directional, directional, 0., false));
    let fb = tilt(fixture(directional, directional, 0., true));
    let ma = bind(&r, &fa);
    let mb = bind(&r, &fb);
    for ibl in [false, true] {
        let control = draw(
            &r,
            &m0,
            &f0.frame,
            cam,
            MaterialChannel::Specular,
            true,
            ibl,
        );
        let rotated = draw(
            &r,
            &m1,
            &f1.frame,
            cam,
            MaterialChannel::Specular,
            true,
            ibl,
        );
        assert_eq!(
            control.rgba, rotated.rgba,
            "constant map/isotropic material depends on UV orientation"
        );
        let a = draw(
            &r,
            &ma,
            &fa.frame,
            cam,
            MaterialChannel::Specular,
            true,
            ibl,
        );
        let b = draw(
            &r,
            &mb,
            &fb.frame,
            cam,
            MaterialChannel::Specular,
            true,
            ibl,
        );
        let d = delta(&a, &b, 70..410, 45..275);
        println!("fabric UV rotation, ibl={ibl}: {d:?}");
        assert!(d.mean > 0.2 && d.max > 1 && d.changed > 100);
        save(&control, &format!("fabric-isotropic-spec-ibl-{ibl}.png"));
        save(&a, &format!("fabric-direction-u-spec-ibl-{ibl}.png"));
        save(&b, &format!("fabric-direction-v-spec-ibl-{ibl}.png"));
        for (f, m, name) in [(&fa, &ma, "u"), (&fb, &mb, "v")] {
            let image = draw(&r, m, &f.frame, cam, MaterialChannel::Lit, true, ibl);
            save(
                &image,
                &format!("fabric-direction-{name}-lit-ibl-{ibl}.png"),
            );
        }
    }
    // A degenerate UV chart cannot infer a fiber direction, so the complete
    // optical result must be byte-identical to the old isotropic material.
    let mut invalid = fixture(directional, directional, 0., false);
    invalid.uv.fill(PbrVertex::new([0.; 2], 0.));
    let im = bind(&r, &invalid);
    let mut legacy = fixture(plain, plain, 0., false);
    legacy.uv = invalid.uv.clone();
    let lm = bind(&r, &legacy);
    for ibl in [false, true] {
        let a = draw(
            &r,
            &im,
            &invalid.frame,
            cam,
            MaterialChannel::Lit,
            true,
            ibl,
        );
        let b = draw(&r, &lm, &legacy.frame, cam, MaterialChannel::Lit, true, ibl);
        assert_eq!(a.rgba, b.rgba, "degenerate UV did not fall back");
    }
}

#[test]
#[ignore = "requires GPU timestamp queries and exclusive renderer access"]
fn measure_optical_quality_gpu_overhead() {
    let r = OffscreenRenderer::new(1280, 720).unwrap();
    let skin = skin([0.45, 0.21, 0.13]);
    let fabric = fabric();
    let base = fixture(skin, fabric, 0., false);
    let quality = fixture(
        skin.with_skin_scattering_profile(SkinScatteringProfile::Body),
        fabric.with_directional_fabric(1.),
        0.,
        false,
    );
    let m0 = bind(&r, &base);
    let m1 = bind(&r, &quality);
    let mut camera = camera(0.25);
    camera.vertical_span_m = 0.042;
    let opts = RenderOptions {
        shadows: false,
        micro_normal: false,
        ..RenderOptions::default()
    };
    let run = |mesh: &BoundSurface, frame: &SurfaceFrame| {
        r.draw_options(mesh, frame, camera, Dielectric::default(), opts)
            .unwrap();
        r.pass_ms().unwrap().expect("unavailable GPU timestamps")
    };
    for _ in 0..20 {
        run(&m0, &base.frame);
        run(&m1, &quality.frame);
    }
    let mut times = [Vec::new(), Vec::new()];
    for frame in 0..100 {
        for i in [frame % 2, 1 - (frame % 2)] {
            let ms = if i == 0 {
                run(&m0, &base.frame)
            } else {
                run(&m1, &quality.frame)
            };
            times[i].push(ms);
        }
    }
    let statistics = |v: &mut [f64]| {
        v.sort_by(f64::total_cmp);
        [v[49], v[94], v[99]]
    };
    let a = statistics(&mut times[0]);
    let b = statistics(&mut times[1]);
    let coverage = r.capture().unwrap().covered_pixels();
    println!("adapter {:?}; 1280x720 {}, 100 samples each; base GPU p50/p95/max {:?}, profiled skin+fabric {:?}, p95 overhead {:.4} ms",r.adapter(),coverage,a,b,b[1]-a[1]);
}

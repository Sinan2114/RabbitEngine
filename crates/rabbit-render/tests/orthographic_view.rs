use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use rabbit_render::{
    Camera, Dielectric, DisplayLook, MaterialChannel, OffscreenRenderer, PbrAtlas, PbrVertex,
    RenderOptions, RgbaImage, VertexMaterial,
};

const WIDTH: u32 = 384;
const HEIGHT: u32 = 256;

fn camera(eye: [f32; 3]) -> Camera {
    Camera {
        eye,
        target: [0.; 3],
        up: [0., 1., 0.],
        vertical_span_m: 0.65,
        near_m: 0.01,
        far_m: 10.,
    }
}

fn save(image: &RgbaImage, name: &str) {
    if let Some(dir) = std::env::var_os("RABBIT_ORTHO_CAPTURE_DIR") {
        let path = std::path::PathBuf::from(dir);
        std::fs::create_dir_all(&path).unwrap();
        image.save_png(path.join(name)).unwrap();
    }
}

#[derive(Debug)]
struct Difference {
    mean: f64,
    max: u8,
    changed: usize,
}

fn difference(a: &RgbaImage, b: &RgbaImage, left: bool) -> Difference {
    assert_eq!((a.width, a.height), (WIDTH, HEIGHT));
    assert_eq!((a.width, a.height), (b.width, b.height));
    let xs = if left { 40..163 } else { 222..344 };
    let mut sum = 0u64;
    let mut max = 0u8;
    let mut changed = 0;
    let mut count = 0;
    for y in 55..201 {
        for x in xs.clone() {
            let at = ((y * WIDTH + x) * 4) as usize;
            assert_eq!(a.rgba[at + 3], 255, "ROI not covered");
            assert_eq!(b.rgba[at + 3], 255, "ROI not covered");
            let mut px_changed = false;
            for k in 0..3 {
                let d = a.rgba[at + k].abs_diff(b.rgba[at + k]);
                sum += u64::from(d);
                max = max.max(d);
                px_changed |= d > 1;
                count += 1;
            }
            changed += usize::from(px_changed);
        }
    }
    Difference {
        mean: sum as f64 / count as f64,
        max,
        changed,
    }
}

/// Opt-in real GPU regression. Run with:
/// cargo test --release --locked -p rabbit-render --test orthographic_view -- --ignored --nocapture
#[test]
#[ignore = "requires a compatible GPU adapter"]
fn axial_camera_translation_preserves_orthographic_shading() {
    let renderer = OffscreenRenderer::new(WIDTH, HEIGHT).unwrap();
    println!("adapter: {:?}", renderer.adapter());
    let topology = SurfaceTopology {
        mesh_id: 1,
        lod: 0,
        vertex_count: 8,
        indices: vec![0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7],
    };
    let frame = SurfaceFrame {
        mesh_id: 1,
        time_s: 0.,
        positions: vec![
            [-0.42, -0.22, 0.],
            [-0.04, -0.22, 0.],
            [-0.04, 0.22, 0.],
            [-0.42, 0.22, 0.],
            [0.04, -0.22, 0.],
            [0.42, -0.22, 0.],
            [0.42, 0.22, 0.],
            [0.04, 0.22, 0.],
        ],
        normals: vec![[0., 0., 1.]; 8],
    };
    // Two uniform PBR rectangles. White constant maps replace procedural
    // albedo/roughness; normal_scale=0 disables texture normal perturbation.
    let mut palette = vec![VertexMaterial::gltf([0.3; 3], 0.85, 0., false); 4];
    palette.extend([VertexMaterial::gltf([0.3; 3], 0.16, 0., false); 4]);
    let uvs = [
        [0., 0.],
        [1., 0.],
        [1., 1.],
        [0., 1.],
        [0., 0.],
        [1., 0.],
        [1., 1.],
        [0., 1.],
    ]
    .map(|uv| PbrVertex::new(uv, 0.));
    let mesh = renderer
        .bind_pbr(&topology, &palette, &uvs, &PbrAtlas::default())
        .unwrap();
    let material = Dielectric {
        skin_diffusion: false,
        ..Dielectric::default()
    };
    let mut results = Vec::new();
    for ibl in [true, false] {
        let prefix = if ibl { "ibl" } else { "analytic" };
        for channel in [
            MaterialChannel::BaseColor,
            MaterialChannel::Roughness,
            MaterialChannel::Specular,
            MaterialChannel::Lit,
        ] {
            let draw = |eye| {
                renderer
                    .draw_options(
                        &mesh,
                        &frame,
                        camera(eye),
                        material,
                        RenderOptions {
                            channel,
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
                renderer.capture().unwrap()
            };
            let near = draw([0., 0., 0.55]);
            let far = draw([0., 0., 2.]);
            let coverage_changes = near
                .rgba
                .chunks_exact(4)
                .zip(far.rgba.chunks_exact(4))
                .filter(|(a, b)| a[3] != b[3])
                .count();
            let matte = difference(&near, &far, true);
            let glossy = difference(&near, &far, false);
            println!(
                "{prefix} {channel:?} coverage={} coverage_delta={coverage_changes} matte={matte:?} glossy={glossy:?}",
                near.covered_pixels(),
            );
            save(&near, &format!("{prefix}-{channel:?}-near.png"));
            save(&far, &format!("{prefix}-{channel:?}-far.png"));
            assert_eq!(coverage_changes, 0);
            assert!(near.covered_pixels() > 40_000);
            if channel == MaterialChannel::Specular {
                let rotated = draw([0.4, 0., 1.]);
                let rotation = difference(&far, &rotated, false);
                println!("{prefix} rotated glossy={rotation:?}");
                save(&rotated, &format!("{prefix}-{channel:?}-rotated.png"));
                assert!(rotation.mean > 0.5, "rotation must change reflection");
            }
            results.push((prefix, channel, matte, glossy));
        }
    }
    // A one-code tolerance permits minor capture quantization; axial translation
    // changes no material or light coordinate in the tested orthographic setup.
    for (prefix, channel, matte, glossy) in results {
        for d in [matte, glossy] {
            assert!(
                d.max <= 1 && d.mean <= 0.01 && d.changed == 0,
                "{prefix} {channel:?} changed under axial eye translation: {d:?}"
            );
        }
    }
}

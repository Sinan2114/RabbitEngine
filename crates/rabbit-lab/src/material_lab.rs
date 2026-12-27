//! Synthetic, original glTF PBR fixture. No downloaded material maps.
use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use rabbit_render::{
    linear_to_srgb, Camera, Dielectric, ImageRgba8, MaterialChannel, OffscreenRenderer, PbrAtlas,
    PbrVertex, RenderOptions, RenderResult, StudioLight, VertexMaterial, WrapMode,
};
use serde_json::{json, Value};
use std::path::{Path, PathBuf};
pub fn channel(v: &str) -> RenderResult<MaterialChannel> {
    Ok(match v {
        "lit" => MaterialChannel::Lit,
        "base-color" => MaterialChannel::BaseColor,
        "roughness" => MaterialChannel::Roughness,
        "metallic" => MaterialChannel::Metallic,
        "normal" => MaterialChannel::WorldNormal,
        "diffuse" => MaterialChannel::Diffuse,
        "specular" => MaterialChannel::Specular,
        "skin-mask" => MaterialChannel::SkinMask,
        "tissue-transfer" => MaterialChannel::TissueTransfer,
        "cloth-displacement"=>MaterialChannel::ClothDisplacement,
        "anatomy-grid" => MaterialChannel::AnatomyGrid,
        "shadow-visibility" => MaterialChannel::ShadowVisibility,
        "hair-tangent" => MaterialChannel::HairTangent,
        "wet-field" => MaterialChannel::WetField,
        _ => {
            return Err(
                "channel: lit|base-color|roughness|metallic|normal|diffuse|specular|skin-mask|tissue-transfer|anatomy-grid|shadow-visibility"
                    .into(),
            )
        }
    })
}
pub fn studio(v: &str) -> RenderResult<StudioLight> {
    Ok(match v {
        "neutral" => StudioLight::Neutral,
        "side" => StudioLight::Side,
        "rim" => StudioLight::Rim,
        _ => return Err("studio: neutral|side|rim".into()),
    })
}
fn opts(c: MaterialChannel, s: StudioLight, m: bool) -> RenderOptions {
    RenderOptions {
        channel: c,
        studio: s,
        micro_normal: m,
        ..Default::default()
    }
}
fn cam() -> Camera {
    Camera {
        eye: [0., 0., 2.],
        target: [0.; 3],
        up: [0., 1., 0.],
        vertical_span_m: 1.12,
        near_m: 0.01,
        far_m: 6.,
    }
}
fn pixel(img: &rabbit_render::RgbaImage, x: u32, y: u32) -> [u8; 4] {
    let i = ((y * img.width + x) * 4) as usize;
    img.rgba[i..i + 4].try_into().unwrap()
}
fn srgb_byte(linear: f32) -> u8 {
    (linear_to_srgb(linear).clamp(0., 1.) * 255.).round() as u8
}
pub fn gpu_check() -> RenderResult<Value> {
    let renderer = OffscreenRenderer::new(192, 192)?;
    let t = SurfaceTopology {
        mesh_id: 0x504252,
        lod: 0,
        vertex_count: 4,
        indices: vec![0, 1, 2, 0, 2, 3],
    };
    let f = SurfaceFrame {
        mesh_id: t.mesh_id,
        time_s: 0.,
        positions: vec![
            [-0.5, -0.5, 0.],
            [0.5, -0.5, 0.],
            [0.5, 0.5, 0.],
            [-0.5, 0.5, 0.],
        ],
        normals: vec![[0., 0., 1.]; 4],
    };
    let uv = [[0., 1.], [1., 1.], [1., 0.], [0., 0.]].map(|u| PbrVertex::new(u, 1.));
    let maps = PbrAtlas {
        base_color: Some(ImageRgba8::solid([128, 64, 200, 255])),
        metallic_roughness: Some(ImageRgba8::solid([19, 128, 210, 255])),
        normal: Some(ImageRgba8::solid([217, 128, 217, 255])),
        wrap_u: WrapMode::Clamp,
        wrap_v: WrapMode::Clamp,
    };
    let mesh = renderer.bind_pbr(
        &t,
        &[VertexMaterial::gltf([1.; 3], 0.8, 0.5, false); 4],
        &uv,
        &maps,
    )?;
    let mut readings = serde_json::Map::new();
    for (name, mode, want) in [
        ("base_color", MaterialChannel::BaseColor, [128, 64, 200]),
        (
            "roughness_G_factor",
            MaterialChannel::Roughness,
            [srgb_byte(128. / 255. * 0.8); 3],
        ),
        (
            "metallic_B_factor",
            MaterialChannel::Metallic,
            [srgb_byte(210. / 255. * 0.5); 3],
        ),
        (
            "world_normal_tangent_X",
            MaterialChannel::WorldNormal,
            [
                srgb_byte(0.5 + 0.5 / std::f32::consts::SQRT_2),
                srgb_byte(0.5),
                srgb_byte(0.5 + 0.5 / std::f32::consts::SQRT_2),
            ],
        ),
    ] {
        renderer.draw_options(
            &mesh,
            &f,
            cam(),
            Dielectric::default(),
            opts(mode, StudioLight::Neutral, false),
        )?;
        let got = pixel(&renderer.capture()?, 96, 96);
        if got[..3].iter().zip(want).any(|(&g, w)| g.abs_diff(w) > 3) || got[3] != 255 {
            return Err(format!("GPU glTF fixture {name}: got {got:?}, expected {want:?}").into());
        }
        readings.insert(
            name.into(),
            json!({"actual":got,"expected_rgb":want,"tolerance":3}),
        );
    }
    // UV handedness check: +Y in tangent space follows increasing V, which is down on this quad.
    let y_atlas = PbrAtlas {
        normal: Some(ImageRgba8::solid([128, 217, 217, 255])),
        ..maps.clone()
    };
    let m = renderer.bind_pbr(
        &t,
        &[VertexMaterial::gltf([1.; 3], 1., 0., false); 4],
        &uv,
        &y_atlas,
    )?;
    renderer.draw_options(
        &m,
        &f,
        cam(),
        Dielectric::default(),
        opts(MaterialChannel::WorldNormal, StudioLight::Neutral, false),
    )?;
    let got = pixel(&renderer.capture()?, 96, 96);
    let want = [
        srgb_byte(0.5),
        srgb_byte(0.5 - 0.5 / std::f32::consts::SQRT_2),
        srgb_byte(0.5 + 0.5 / std::f32::consts::SQRT_2),
    ];
    if got[..3].iter().zip(want).any(|(&g, w)| g.abs_diff(w) > 3) {
        return Err(format!("TBN V orientation: {got:?} expected {want:?}").into());
    }
    readings.insert(
        "world_normal_tangent_Y".into(),
        json!({"actual":got,"expected_rgb":want,"tolerance":3}),
    );
    Ok(
        json!({"adapter":renderer.adapter().name,"backend":format!("{:?}",renderer.adapter().backend),"tested":"actual GPU readback, not a CPU-only prediction","checks":readings}),
    )
}
/// Deterministic two-plane actual GPU shadow experiment. The receiver probe
/// is camera-visible and behind the caster along the neutral key light, not
/// behind it along the view ray. A transparent MASK caster must not occlude.
pub fn shadow_check(out: &Path) -> RenderResult<Value> {
    let renderer = OffscreenRenderer::new(256, 256)?;
    let make = |id: u64, center: [f32; 3], half: f32| {
        let [x, y, z] = center;
        let t = SurfaceTopology {
            mesh_id: id,
            lod: 0,
            vertex_count: 4,
            indices: vec![0, 1, 2, 0, 2, 3],
        };
        let f = SurfaceFrame {
            mesh_id: id,
            time_s: 0.,
            positions: vec![
                [x - half, y - half, z],
                [x + half, y - half, z],
                [x + half, y + half, z],
                [x - half, y + half, z],
            ],
            normals: vec![[0., 0., 1.]; 4],
        };
        (t, f)
    };
    let (rt, rf) = make(0x7368616401, [0., 0., 0.], 0.5);
    let (ct, cf) = make(0x7368616402, [-0.1, 0.10, 0.24], 0.09);
    let receiver = renderer.bind_materials(
        &rt,
        &[VertexMaterial::new([0.55, 0.55, 0.55], 0.9, 0., false); 4],
    )?;
    let caster = renderer.bind_materials(
        &ct,
        &[VertexMaterial::new([0.75, 0.40, 0.10], 0.9, 0., false); 4],
    )?;
    let uv = [[0., 1.], [1., 1.], [1., 0.], [0., 0.]]
        .map(|u| PbrVertex::new(u, 0.).with_alpha_cutoff(0.5));
    let cutout = renderer.bind_pbr(
        &ct,
        &[VertexMaterial::gltf([1.; 3], 1., 0., false); 4],
        &uv,
        &PbrAtlas {
            base_color: Some(ImageRgba8::solid([255, 255, 255, 0])),
            ..Default::default()
        },
    )?;
    let c = cam();
    let m = Dielectric {
        skin_diffusion: false,
        ..Default::default()
    };
    std::fs::create_dir_all(out)?;
    let probe = [135, 151];
    let lit_probe = [205, 70];
    let mut results = serde_json::Map::new();
    let mut images = vec![];
    for (name, channel, shadows, occluder) in [
        (
            "visibility",
            MaterialChannel::ShadowVisibility,
            true,
            &caster,
        ),
        (
            "visibility-off",
            MaterialChannel::ShadowVisibility,
            false,
            &caster,
        ),
        (
            "masked-visibility",
            MaterialChannel::ShadowVisibility,
            true,
            &cutout,
        ),
        ("lit-on", MaterialChannel::Lit, true, &caster),
        ("lit-off", MaterialChannel::Lit, false, &caster),
    ] {
        renderer.draw_surfaces(
            &[(&receiver, &rf), (occluder, &cf)],
            c,
            m,
            RenderOptions {
                channel,
                studio: StudioLight::Neutral,
                micro_normal: false,
                shadows,
                ..Default::default()
            },
        )?;
        let im = renderer.capture()?;
        let dark = pixel(&im, probe[0], probe[1]);
        let bright = pixel(&im, lit_probe[0], lit_probe[1]);
        let path = out.join(format!("{name}.png"));
        im.save_png(&path)?;
        results.insert(name.into(),json!({"receiver_shadow_probe":dark,"receiver_lit_probe":bright,"covered_pixels":im.covered_pixels(),"output":path}));
        images.push((dark, bright, im.covered_pixels()));
    }
    type Probe = ([u8; 4], [u8; 4], usize);
    let [(shadow,clear,c0),(off,_,c1),(masked,_,_),(on_lit,on_clear,c3),(off_lit,off_clear,c4)]:[Probe;5]=images.try_into().map_err(|_|"missing fixture frames")?;
    if shadow[0] > 35
        || clear[0] < 250
        || off[0] < 230
        || masked[0] < 250
        || on_lit[0] >= off_lit[0].saturating_sub(12)
        || on_clear[..3]
            .iter()
            .zip(&off_clear[..3])
            .any(|(&a, &b)| a.abs_diff(b) > 2)
        || c0 != c1
        || c3 != c4
        || shadow[3] != 255
        || off[3] != 255
        || masked[3] != 255
    {
        return Err(format!("GPU shadow validation failed: shadow={shadow:?} clear={clear:?} off={off:?} masked={masked:?} lit_on={on_lit:?} lit_off={off_lit:?} coverage={c0}/{c1}/{c3}/{c4}").into());
    }
    Ok(
        json!({"adapter":renderer.adapter().name,"backend":format!("{:?}",renderer.adapter().backend),
        "passed":true,"method":"actual GPU depth caster, PCF comparison, key light, alpha mask, same camera",
        "shadow_probe_xy":probe,"lit_probe_xy":lit_probe,"checks":results}),
    )
}

fn sphere_mesh() -> (
    SurfaceTopology,
    SurfaceFrame,
    Vec<VertexMaterial>,
    Vec<PbrVertex>,
) {
    let (mut pos, mut nor, mut ind, mut mat, mut uv) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
    let rings = 64u32;
    let cols = 96u32;
    for (k, cx) in [-0.46, 0., 0.46].into_iter().enumerate() {
        let start = pos.len() as u32;
        for j in 0..=rings {
            let theta = std::f32::consts::PI * j as f32 / rings as f32;
            for x in 0..=cols {
                let phi = std::f32::consts::TAU * x as f32 / cols as f32;
                let n = [
                    theta.sin() * phi.sin(),
                    theta.cos(),
                    theta.sin() * phi.cos(),
                ];
                nor.push(n);
                pos.push([cx + 0.208 * n[0], 0.208 * n[1], 0.208 * n[2]]);
                let m = match k {
                    0 => VertexMaterial::new([0.54, 0.30, 0.21], 0.65, 0., true),
                    1 => VertexMaterial::gltf([1.; 3], 1., 0., false).as_fabric(),
                    _ => VertexMaterial::gltf([1.; 3], 1., 1., false),
                };
                mat.push(m);
                uv.push(if k == 0 {
                    PbrVertex::disabled()
                } else {
                    PbrVertex::new([x as f32 / cols as f32, j as f32 / rings as f32], 0.45)
                });
            }
        }
        for y in 0..rings {
            for x in 0..cols {
                let a = start + y * (cols + 1) + x;
                let b = a + 1;
                let c = a + cols + 1;
                let d = c + 1;
                ind.extend([a, c, b, b, c, d])
            }
        }
    }
    let t = SurfaceTopology {
        mesh_id: 0x504252534f,
        lod: 0,
        vertex_count: pos.len() as u32,
        indices: ind,
    };
    let f = SurfaceFrame {
        mesh_id: t.mesh_id,
        time_s: 0.,
        positions: pos,
        normals: nor,
    };
    (t, f, mat, uv)
}
pub fn capture(
    out: &Path,
    channel: MaterialChannel,
    lighting: StudioLight,
    micro: bool,
) -> RenderResult<Value> {
    capture_with_shadows(out, channel, lighting, micro, true, Default::default())
}
fn capture_with_shadows(
    out: &Path,
    channel: MaterialChannel,
    lighting: StudioLight,
    micro: bool,
    shadows: bool,
    wet: rabbit_render::WetSurface,
) -> RenderResult<Value> {
    let renderer = OffscreenRenderer::new(1152, 512)?;
    let (t, f, mat, uv) = sphere_mesh();
    let mut base = Vec::new();
    let mut mr = Vec::new();
    let mut normals = Vec::new();
    for y in 0..128 {
        for x in 0..128 {
            // Original texture: checker colour and 4 roughness strips. R in MR is deliberately irrelevant.
            let checker = ((x / 16 + y / 16) % 2) as u8;
            let r = if checker == 0 { 152 } else { 78 };
            let g = if checker == 0 { 113 } else { 108 };
            base.extend([r, g, if checker == 0 { 78 } else { 160 }, 255]);
            let rough = [67, 112, 159, 212][(x / 32) as usize];
            let metal = if y < 64 { 0 } else { 255 };
            mr.extend([19, rough, metal, 255]);
            let a = (x as f32 * 0.23).sin() * 0.22;
            let b = (y as f32 * 0.23).sin() * 0.22;
            let z = (1. - a * a - b * b).sqrt();
            let q = |x: f32| ((x * 0.5 + 0.5) * 255.).round() as u8;
            normals.extend([q(a), q(b), q(z), 255]);
        }
    }
    let atlas = PbrAtlas {
        base_color: Some(ImageRgba8::new(128, 128, base)?),
        metallic_roughness: Some(ImageRgba8::new(128, 128, mr)?),
        normal: Some(ImageRgba8::new(128, 128, normals)?),
        ..Default::default()
    };
    let mesh = renderer.bind_pbr(&t, &mat, &uv, &atlas)?;
    let c = Camera {
        vertical_span_m: 0.66,
        ..cam()
    };
    renderer.draw_options(
        &mesh,
        &f,
        c,
        Dielectric::default(),
        RenderOptions {
            shadows,
            wet,
            ..opts(channel, lighting, micro)
        },
    )?;
    let img = renderer.capture()?;
    if img.covered_pixels() < 100 {
        return Err("blank fixture".into());
    }
    if let Some(dir) = out.parent().filter(|p| !p.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir)?
    }
    img.save_png(out)?;
    Ok(
        json!({"adapter":renderer.adapter().name,"mode":format!("{channel:?}"),"studio":format!("{lighting:?}"),"micro_normal":micro,"shadows":shadows,"output":out,"covered_pixels":img.covered_pixels(),"vertices":t.vertex_count,"triangles":t.indices.len()/3}),
    )
}
pub fn cli(mode: &str, mut args: impl Iterator<Item = String>) -> RenderResult<()> {
    if mode == "material-shadow-check" {
        let mut out = PathBuf::from("artifacts/shadow-fixture");
        if let Some(k) = args.next() {
            if k != "--out" {
                return Err("material-shadow-check [--out DIR]".into());
            }
            out = PathBuf::from(args.next().ok_or("missing --out")?);
        }
        if args.next().is_some() {
            return Err("unexpected material-shadow-check argument".into());
        }
        println!("{}", serde_json::to_string_pretty(&shadow_check(&out)?)?);
        return Ok(());
    }
    if mode == "material-check" {
        if args.next().is_some() {
            return Err("material-check takes no arguments".into());
        }
        println!("{}", serde_json::to_string_pretty(&gpu_check()?)?);
        return Ok(());
    }
    if mode != "material-capture" {
        return Err("unknown material mode".into());
    }
    let mut c = MaterialChannel::Lit;
    let mut s = StudioLight::Neutral;
    let mut wet = rabbit_render::WetSurface::default();
    let mut micro = true;
    let mut shadows = true;
    let mut out = PathBuf::from("artifacts/material/fixture.png");
    while let Some(k) = args.next() {
        if k == "--no-shadows" {
            shadows = false;
            continue;
        }
        if k == "--no-micro-normal" {
            micro = false;
            continue;
        }
        let v = args.next().ok_or("missing value")?;
        match k.as_str() {
            "--wetness" => wet.load = v.parse()?,
            "--wet-time" => wet.elapsed_s = v.parse()?,
            "--channel" => c = channel(&v)?,
            "--studio" => s = studio(&v)?,
            "--out" => out = PathBuf::from(v),
            _ => return Err("unexpected material flag".into()),
        }
    }
    println!(
        "{}",
        serde_json::to_string_pretty(&capture_with_shadows(&out, c, s, micro, shadows, wet)?)?
    );
    Ok(())
}

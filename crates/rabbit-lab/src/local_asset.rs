//! Authorised local, geometry-only LocalAsset-01 face preview. No texture maps or old engine code.
use glam::Vec3;
use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use rabbit_render::{
    Camera, Dielectric, MaterialChannel, OffscreenRenderer, RenderOptions, RenderResult,
    StudioLight, VertexMaterial,
};
use serde_json::{json, Value};
use std::path::{Path, PathBuf};
const ASSET: &str = "optional-model-neutral-head.glb";
#[derive(Clone)]
pub struct HeadGeometry {
    pub topology: SurfaceTopology,
    pub frame: SurfaceFrame,
    pub palette: Vec<VertexMaterial>,
    pub source_vertices: u32,
    pub source_triangles: u32,
}
fn u32_at(b: &[u8], i: usize) -> RenderResult<u32> {
    let end = i.checked_add(4).ok_or("offset overflow")?;
    Ok(u32::from_le_bytes(
        b.get(i..end).ok_or("truncated GLB")?.try_into()?,
    ))
}
fn value_usize(v: &Value) -> RenderResult<usize> {
    Ok(usize::try_from(
        v.as_u64().ok_or("invalid unsigned integer")?,
    )?)
}
fn accession<'a>(
    j: &Value,
    blob: &'a [u8],
    i: usize,
    ty: &str,
    component: u64,
) -> RenderResult<(&'a [u8], usize)> {
    let a = j["accessors"].get(i).ok_or("accessor missing")?;
    if a["type"] != ty || a["componentType"] != component || a.get("sparse").is_some() {
        return Err("unexpected accessor type or sparse data".into());
    }
    let view = j["bufferViews"]
        .get(value_usize(&a["bufferView"])?)
        .ok_or("view missing")?;
    if view["buffer"] != 0 || view.get("byteStride").is_some() {
        return Err("only tightly packed local neutral GLB is supported".into());
    }
    let start = value_usize(&view["byteOffset"].as_u64().unwrap_or(0).into())?
        .checked_add(value_usize(&a["byteOffset"].as_u64().unwrap_or(0).into())?)
        .ok_or("offset overflow")?;
    let n = value_usize(&a["count"])?;
    let dim = match ty {
        "SCALAR" => 1,
        "VEC3" => 3,
        _ => return Err("unsupported accessor grid".into()),
    };
    let size = if component == 5123 { 2 } else { 4 };
    let len = n
        .checked_mul(dim * size)
        .ok_or("accessor length overflow")?;
    let view_len = value_usize(&view["byteLength"])?;
    if len > view_len || a["byteOffset"].as_u64().unwrap_or(0) as usize + len > view_len {
        return Err("out-of-view data".into());
    }
    let end = start.checked_add(len).ok_or("data overflow")?;
    Ok((blob.get(start..end).ok_or("truncated accessor")?, n))
}
fn vecs(j: &Value, b: &[u8], i: usize) -> RenderResult<Vec<[f32; 3]>> {
    let (a, n) = accession(j, b, i, "VEC3", 5126)?;
    if n > 1_000_000 {
        return Err("mesh too large".into());
    }
    let p: Vec<[f32; 3]> = a
        .chunks_exact(12)
        .map(|p| {
            std::array::from_fn(|i| f32::from_le_bytes(p[i * 4..i * 4 + 4].try_into().unwrap()))
        })
        .collect();
    if p.iter().flatten().any(|f| !f.is_finite()) {
        return Err("nonfinite glTF positions/normals".into());
    }
    Ok(p)
}
fn ids(j: &Value, b: &[u8], i: usize) -> RenderResult<Vec<u32>> {
    let a = &j["accessors"][i];
    let comp = a["componentType"].as_u64().ok_or("missing index type")?;
    let (a, n) = accession(j, b, i, "SCALAR", comp)?;
    if n > 4_000_000 {
        return Err("indices too large".into());
    }
    match comp {
        5123 => Ok(a
            .chunks_exact(2)
            .map(|p| u16::from_le_bytes(p.try_into().unwrap()) as u32)
            .collect()),
        5125 => Ok(a
            .chunks_exact(4)
            .map(|p| u32::from_le_bytes(p.try_into().unwrap()))
            .collect()),
        _ => Err("indices must be u16/u32".into()),
    }
}
pub fn approved_asset_path() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../assets/disabled-local-import")
        .join(ASSET)
}
/// Keeps the explicitly approved head crop only. Hands/morphs remain in the local original,
/// not in the active preview; no source texture or imported material is used.
pub fn local_head(hair: bool, eyes: bool) -> RenderResult<HeadGeometry> {
    let p = approved_asset_path();
    let md = std::fs::metadata(&p)
        .map_err(|_| "Local approved LocalAsset geometry-only archive is unavailable")?;
    if md.len() > 128 * 1024 * 1024 {
        return Err("local geometry archive exceeds bound".into());
    }
    let b = std::fs::read(p)?;
    if b.get(..4) != Some(b"glTF") || u32_at(&b, 4)? != 2 || u32_at(&b, 8)? as usize != b.len() {
        return Err("invalid GLB 2.0".into());
    }
    let json_len = u32_at(&b, 12)? as usize;
    let end = 20usize.checked_add(json_len).ok_or("JSON overflow")?;
    if b.get(16..20) != Some(b"JSON") || b.get(end + 4..end + 8) != Some(b"BIN\0") {
        return Err("expected JSON/BIN GLB chunks".into());
    }
    let j: Value = serde_json::from_slice(b.get(20..end).ok_or("truncated json")?)?;
    let nbin = u32_at(&b, end)? as usize;
    let blob = b.get(end + 8..end + 8 + nbin).ok_or("truncated BIN")?;
    if j["images"].as_array().is_some_and(|a| !a.is_empty())
        || j["textures"].as_array().is_some_and(|a| !a.is_empty())
        || j["meshes"].as_array().map(Vec::len) != Some(1)
        || j["meshes"][0]["primitives"].as_array().map(Vec::len) != Some(1)
    {
        return Err("this loader accepts only verified geometry-only head/hands package".into());
    }
    let p = &j["meshes"][0]["primitives"][0];
    if p["mode"].as_u64().unwrap_or(4) != 4 {
        return Err("triangle mode required".into());
    }
    let pos = vecs(&j, blob, value_usize(&p["attributes"]["POSITION"])?)?;
    let nor = vecs(&j, blob, value_usize(&p["attributes"]["NORMAL"])?)?;
    let idx = ids(&j, blob, value_usize(&p["indices"])?)?;
    if pos.len() != nor.len() || idx.len() % 3 != 0 || idx.iter().any(|&i| i as usize >= pos.len())
    {
        return Err("invalid mesh topology or normals".into());
    }
    let mut map = vec![u32::MAX; pos.len()];
    let mut vertices = Vec::new();
    let mut normals = Vec::new();
    let mut palette = Vec::new();
    let mut indices = Vec::new();
    for tr in idx.chunks_exact(3) {
        if tr.iter().any(|&i| pos[i as usize][1] < 1.47)
            || tr[0] == tr[1]
            || tr[0] == tr[2]
            || tr[1] == tr[2]
        {
            continue;
        }
        for &i in tr {
            let i = i as usize;
            if map[i] == u32::MAX {
                map[i] = vertices.len() as u32;
                let v = pos[i];
                vertices.push(v);
                normals.push(
                    Vec3::from_array(nor[i])
                        .try_normalize()
                        .unwrap_or(Vec3::Y)
                        .to_array(),
                );
                let cheek = (-((v[0].abs() - 0.050) / 0.026).powi(2)
                    - ((v[1] - 1.568) / 0.032).powi(2))
                .exp()
                    * (v[2] / 0.12).clamp(0., 1.);
                let lip = (-((v[1] - 1.516) / 0.0065).powi(2) - ((v[0] / 0.026).powi(4))).exp()
                    * ((v[2] - 0.096) / 0.012).clamp(0., 1.);
                palette.push(VertexMaterial::new(
                    [
                        0.49 + cheek * 0.025 - lip * 0.03,
                        0.279 - cheek * 0.025 - lip * 0.075,
                        0.211 - cheek * 0.022 - lip * 0.035,
                    ],
                    0.64,
                    0.,
                    true,
                ));
            }
            indices.push(map[i]);
        }
    }
    let source_vertices = vertices.len() as u32;
    let source_triangles = (indices.len() / 3) as u32;
    if !(20_000..=50_000).contains(&source_vertices) || source_triangles < 30_000 {
        return Err("approved package head crop not recognized".into());
    }
    let mut h = HeadGeometry {
        topology: SurfaceTopology {
            mesh_id: 0x4c4f434d4f44,
            lod: 0,
            vertex_count: source_vertices,
            indices,
        },
        frame: SurfaceFrame {
            mesh_id: 0x4c4f434d4f44,
            time_s: 0.,
            positions: vertices,
            normals,
        },
        palette,
        source_vertices,
        source_triangles,
    };
    if eyes {
        h.eyes();
    }
    if hair {
        h.hair();
    }
    h.topology.vertex_count = h.frame.positions.len() as u32;
    h.topology.validate()?;
    h.topology.validate_frame(&h.frame)?;
    Ok(h)
}
impl HeadGeometry {
    fn vert(&mut self, p: Vec3, n: Vec3, m: VertexMaterial) -> u32 {
        let i = self.frame.positions.len() as u32;
        self.frame.positions.push(p.to_array());
        self.frame
            .normals
            .push(n.try_normalize().unwrap_or(Vec3::Y).to_array());
        self.palette.push(m);
        i
    }
    fn eyes(&mut self) {
        // Own neutral exposed ocular patches, limited to the measured aperture of the imported
        // eyelids. This avoids an eyeball protruding through the lid. No omitted eye asset is copied.
        for sign in [-1., 1.] {
            let center = Vec3::new(sign * 0.0315, 1.584, 0.086);
            let rad = 0.0128;
            let cols = 80u32;
            let rows = 30u32;
            let start = self.frame.positions.len() as u32;
            for j in 0..=rows {
                let v = 2. * j as f32 / rows as f32 - 1.;
                for i in 0..=cols {
                    let u = 2. * i as f32 / cols as f32 - 1.;
                    let x = u * 0.0121;
                    let edge = (1. - u * u).max(0.001).powf(0.65);
                    let y = v * edge * if v > 0. { 0.0034 } else { 0.0027 };
                    let z = (rad * rad - x * x - y * y).max(0.000005).sqrt();
                    let n = Vec3::new(x, y, z).normalize();
                    let rr = (x * x + y * y).sqrt();
                    let iris = if rr < 0.0056 {
                        let hue = (y.atan2(x) * 41.).sin() * 0.10 + 0.90;
                        let k = ((rr - 0.0040) / 0.0016).clamp(0., 1.);
                        Vec3::new(0.11, 0.064, 0.033) * hue * (1. - k * 0.45)
                    } else {
                        Vec3::new(0.69, 0.66, 0.60)
                    };
                    let pupil = (1. - ((rr - 0.0022) / 0.0008).clamp(0., 1.)).powf(0.85);
                    let color = iris.lerp(Vec3::splat(0.008), pupil).to_array();
                    self.vert(
                        center + Vec3::new(x, y, z),
                        n,
                        VertexMaterial::new(color, 0.35, 0., false),
                    );
                }
            }
            for j in 0..rows {
                for i in 0..cols {
                    let a = start + j * (cols + 1) + i;
                    let b = a + 1;
                    let c = a + cols + 1;
                    let d = c + 1;
                    self.topology.indices.extend([a, b, c, b, d, c]);
                }
            }
        }
    }

    fn hair_allowed(p: Vec3) -> bool {
        // Smooth hairline in source metres. Front and temple remain open; the back tapers lower.
        let front = ((p.z - 0.015) / 0.090).clamp(0., 1.);
        let temple = (p.x.abs() / 0.075).clamp(0., 1.);
        let y = 1.570 + 0.065 * front + 0.011 * front * temple;
        p.y > y && (p.x.abs() < 0.072 || p.y > 1.615)
    }
    fn hair(&mut self) {
        let head_tri = self.topology.indices[..self.source_triangles as usize * 3].to_vec();
        let mut map = vec![u32::MAX; self.source_vertices as usize];
        let mat = |t: f32| VertexMaterial::new([0.048 * t, 0.023 * t, 0.013 * t], 0.65, 0., false);
        let mut roots = Vec::new();
        // Conform to true imported scalp instead of an oversized ellipsoid/mushroom cap.
        for tr in head_tri.chunks_exact(3) {
            let ps: [Vec3; 3] =
                std::array::from_fn(|i| Vec3::from_array(self.frame.positions[tr[i] as usize]));
            if !ps.iter().copied().all(Self::hair_allowed) {
                continue;
            }
            let mut center = Vec3::ZERO;
            let mut norm = Vec3::ZERO;
            for k in 0..3 {
                let i = tr[k] as usize;
                let p = ps[k];
                let n = Vec3::from_array(self.frame.normals[i]);
                center += p / 3.;
                norm += n / 3.;
                if map[i] == u32::MAX {
                    let shade = 0.88 + 0.12 * (190. * p.x + 85. * p.z + 36. * p.y).sin();
                    map[i] = self.vert(p + n * 0.0014, n, mat(shade));
                }
                self.topology.indices.push(map[i]);
            }
            if norm.length_squared() > 0.01 {
                roots.push((center, norm.normalize()));
            }
        }
        // Short combed strands tracking the scalp, narrow swept ribbons with a small curved lift.
        for i in 0..roots.len().min(3600) {
            let (origin, n) = roots[(i * 997) % roots.len()];
            let f = i as f32;
            let flow = Vec3::new(0.35 * (origin.x.signum()), -0.28, -1.0);
            let t = (flow - n * flow.dot(n)).try_normalize().unwrap_or(Vec3::X);
            let side = n.cross(t).try_normalize().unwrap_or(Vec3::Y);
            let shade = 0.63 + 0.75 * (f * 0.61803395).fract();
            let len = 0.006 + 0.006 * (f * 0.3849).fract();
            let index = self.frame.positions.len() as u32;
            for j in 0..=4 {
                let q = j as f32 / 4.;
                let p = origin
                    + t * (q * len)
                    + n * (0.0022 + 0.0013 * (std::f32::consts::PI * q).sin() - 0.0007 * q * q);
                let width = (0.00020 + 0.00011 * (f * 0.173).fract()) * (1. - q * 0.72);
                self.vert(p - side * width, n, mat(shade));
                self.vert(p + side * width, n, mat(shade));
            }
            for j in 0..4 {
                let a = index + j * 2;
                let b = a + 1;
                let c = a + 2;
                let d = c + 1;
                self.topology
                    .indices
                    .extend([a, c, b, b, c, d, a, b, c, b, d, c]);
            }
        }
    }
}
pub fn preview(
    out: &Path,
    lighting: StudioLight,
    channel: MaterialChannel,
    hair: bool,
    eyes: bool,
    yaw: f32,
) -> RenderResult<Value> {
    let h = local_head(hair, eyes)?;
    let renderer = OffscreenRenderer::new(900, 900)?;
    let mesh = renderer.bind_materials(&h.topology, &h.palette)?;
    let angle = yaw.to_radians();
    let (s, c) = angle.sin_cos();
    let center = [0., 1.585, 0.02];
    let camera = Camera {
        eye: [s * 0.65, center[1] + 0.01, center[2] + c * 0.65],
        target: center,
        up: [0., 1., 0.],
        vertical_span_m: 0.285,
        near_m: 0.01,
        far_m: 3.,
    };
    renderer.draw_options(
        &mesh,
        &h.frame,
        camera,
        Dielectric::default(),
        RenderOptions {
            channel,
            studio: lighting,
            ..Default::default()
        },
    )?;
    let img = renderer.capture()?;
    let covered = img.covered_pixels();
    if covered < 100 {
        return Err("head crop not visible".into());
    }
    if let Some(dir) = out.parent().filter(|p| !p.as_os_str().is_empty()) {
        std::fs::create_dir_all(dir)?
    }
    img.save_png(out)?;
    Ok(
        json!({"source":"approved local LocalAsset-01 head geometry only, untextured","adapter":renderer.adapter().name,"source_vertices":h.source_vertices,"source_triangles":h.source_triangles,"render_vertices":h.topology.vertex_count,"render_triangles":h.topology.indices.len()/3,"procedural_hair":hair,"procedural_eyes":eyes,"studio":format!("{lighting:?}"),"channel":format!("{channel:?}"),"covered_pixels":covered,"output":out}),
    )
}
pub fn cli(mode: &str, mut args: impl Iterator<Item = String>) -> RenderResult<()> {
    if mode != "local_asset-preview" {
        return Err("mode: local_asset-preview".into());
    }
    let mut out = PathBuf::from("artifacts/material/local_asset-neutral.png");
    let mut s = StudioLight::Neutral;
    let mut c = MaterialChannel::Lit;
    let mut hair = true;
    let mut eyes = true;
    let mut yaw = 8.;
    while let Some(k) = args.next() {
        match k.as_str() {
            "--no-hair" => {
                hair = false;
                continue;
            }
            "--no-eyes" => {
                eyes = false;
                continue;
            }
            _ => {}
        }
        let val = args.next().ok_or("flag needs value")?;
        match k.as_str() {
            "--out" => out = PathBuf::from(val),
            "--studio" => s = crate::material_lab::studio(&val)?,
            "--channel" => c = crate::material_lab::channel(&val)?,
            "--yaw" => yaw = val.parse::<f32>()?,
            _ => return Err("invalid local_asset-preview flag".into()),
        }
    }
    if !yaw.is_finite() || yaw.abs() > 360. {
        return Err("yaw -360..360".into());
    }
    println!(
        "{}",
        serde_json::to_string_pretty(&preview(&out, s, c, hair, eyes, yaw)?)?
    );
    Ok(())
}

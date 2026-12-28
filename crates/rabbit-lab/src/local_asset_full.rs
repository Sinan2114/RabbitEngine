//! Private local full LocalAsset asset importer. Prepared data stays in gitignored artifacts/disabled-local-asset-local.
mod body_shape;
mod cloth_adapter;
mod contact_mesh;
mod ground;
mod source_rig;
use crate::barbell_prop::{self, BarbellProp};
pub use source_rig::SourceJointPose;
use source_rig::{ContactStats, SourceRig};
pub mod knit;
use crate::hair_motion::{HairMotion, HeadPose};
use crate::joint_corrective::{
    self, BindInfluence, CorrectionStats, CorrectiveBinding, CorrectivePose,
};
pub use body_shape::BodyShape;
pub use contact_mesh::{ContactHit, ContactSegment, ContactVertex};
use glam::{Mat3, Mat3A, Quat, Vec3, Vec3A};
use rabbit_body::{BodyEquipment, BodyMotion, BodyPoseSource, BodyRig, Detail};
use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use rabbit_render::{
    BoundSurface, Camera, Dielectric, ImageRgba8, MaterialChannel, OffscreenRenderer, PbrAtlas,
    PbrVertex, RenderOptions, RenderResult, SkinRegionWeights, VertexMaterial, WrapMode,
};
use serde_json::{json, Value};
use std::io::{Cursor, Read};
use std::path::{Path, PathBuf};
use std::time::Instant;

#[derive(Clone, Copy)]
struct Bone {
    a: usize,
    b: usize,
    o: Vec3,
    d: Vec3,
    len: f32,
}
#[derive(Clone, Copy)]
struct Transform {
    o: Vec3,
    q: Quat,
    s: f32,
}
#[derive(Clone, Copy)]
struct Vertex {
    p: Vec3,
    n: Vec3,
    ids: [usize; 4],
    w: [f32; 4],
    soft: [f32; 11],
    bone_mask: u8,
    tissue_mask: u16,
    corrective: Option<BindInfluence>,
}
/// Cache the complete position and inverse-transpose normal transform once per
/// canonical segment, for each new solver pose. Per-vertex hot path no longer
/// rebuilds axial stretch, rest-space projection, or quaternion rotation.
#[derive(Clone, Copy)]
struct CachedTransform {
    position: Mat3A,
    offset: Vec3A,
    normal: Mat3A,
}
impl From<CachedTransform> for HeadPose {
    fn from(t: CachedTransform) -> Self {
        Self {
            position: t.position,
            offset: t.offset,
            normal: t.normal,
        }
    }
}
fn cached_transform(b: Bone, t: Transform) -> CachedTransform {
    let pos = |axis: Vec3| Vec3A::from(t.q * (axis + b.d * axis.dot(b.d) * (t.s - 1.)));
    let nor = |axis: Vec3| Vec3A::from(t.q * (axis + b.d * axis.dot(b.d) * (1. / t.s - 1.)));
    let position = Mat3A::from_cols(pos(Vec3::X), pos(Vec3::Y), pos(Vec3::Z));
    let normal = Mat3A::from_cols(nor(Vec3::X), nor(Vec3::Y), nor(Vec3::Z));
    CachedTransform {
        position,
        offset: Vec3A::from(t.o) - position * Vec3A::from(b.o),
        normal,
    }
}
fn influence_mask(w: &[f32]) -> u16 {
    w.iter().enumerate().fold(
        0u16,
        |mask, (i, &v)| if v > 0. { mask | (1 << i) } else { mask },
    )
}
impl Vertex {
    fn new(p: Vec3, n: Vec3, ids: [usize; 4], w: [f32; 4], soft: [f32; 11]) -> Self {
        Self {
            p,
            n,
            ids,
            w,
            soft,
            bone_mask: influence_mask(&w) as u8,
            tissue_mask: influence_mask(&soft),
            corrective: None,
        }
    }
}
/// Compute the previous canonical pose transforms exactly, independently of
/// any source vertex or surface. The source sole support-pitch rule is preserved.
fn pose_inputs(
    bones: &[Bone; 16],
    pose: &dyn BodyPoseSource,
) -> ([Transform; 16], [Vec3; 11], f64) {
    let js = pose.joints();
    let m = pose.body_metrics();
    let t = std::array::from_fn(|i| {
        let b = bones[i];
        let mut o = Vec3::from_array(js[b.a]);
        let d = Vec3::from_array(js[b.b]) - o;
        let mut axis = d.try_normalize().unwrap_or(b.d);
        let planted = (i == 12 && m.floor_contact[0]) || (i == 15 && m.floor_contact[1]);
        if planted {
            let h = Vec3::new(axis.x, 0., axis.z)
                .try_normalize()
                .unwrap_or(Vec3::Z);
            axis = h * (1. - b.d.y * b.d.y).sqrt() + Vec3::Y * b.d.y;
            o.y = b.o.y;
        }
        Transform {
            o,
            q: Quat::from_rotation_arc(b.d, axis),
            s: (d.length() / b.len).clamp(0.4, 2.4),
        }
    });
    let soft =
        std::array::from_fn(|i| Vec3::from_array(m.tissues[i].displacement_m.map(|v| v as f32)));
    (t, soft, m.time_s)
}
fn skin_cached(v: &Vertex, t: &[CachedTransform], soft: &[Vec3A; 11]) -> ([f32; 3], [f32; 3], f32) {
    let (mut p, mut n) = (Vec3A::ZERO, Vec3A::ZERO);
    let vp = Vec3A::from(v.p);
    let vn = Vec3A::from(v.n);
    let mut mask = v.bone_mask;
    while mask != 0 {
        let i = mask.trailing_zeros() as usize;
        mask &= mask - 1;
        let m = t[v.ids[i]];
        let w = v.w[i];
        p += (m.position * vp + m.offset) * w;
        n += (m.normal * vn) * w;
    }
    let mut d = Vec3A::ZERO;
    let mut mask = v.tissue_mask;
    while mask != 0 {
        let i = mask.trailing_zeros() as usize;
        mask &= mask - 1;
        d += soft[i] * v.soft[i];
    }
    (
        (p + d).to_array(),
        n.try_normalize().unwrap_or(Vec3A::Y).to_array(),
        d.length(),
    )
}
/// Shared optional correction path for the actual visible vertex and the
/// exact same cloth proxy / body collision samples. The disabled branch
/// returns the old skin_cached tuple unchanged, including tissue transfer.
fn skin_cached_corrected(
    v: &Vertex,
    t: &[CachedTransform],
    soft: &[Vec3A; 11],
    pose: Option<&CorrectivePose>,
) -> ([f32; 3], [f32; 3], f32, Vec3) {
    let (p, n, transfer) = skin_cached(v, t, soft);
    let (Some(pose), Some(bind)) = (pose, v.corrective) else {
        return (p, n, transfer, Vec3::ZERO);
    };
    let mut linear = Mat3A::ZERO;
    for (id, w) in v.ids.into_iter().zip(v.w) {
        if w > 0. {
            linear += t[id].position * w;
        }
    }
    let linear = Mat3::from_cols(
        Vec3::from(linear.x_axis),
        Vec3::from(linear.y_axis),
        Vec3::from(linear.z_axis),
    );
    let (delta, normal) = pose.correct_normal(bind, Vec3::from_array(n), linear);
    if delta == Vec3::ZERO {
        return (p, n, transfer, delta);
    }
    (
        (Vec3::from_array(p) + delta).to_array(),
        normal.to_array(),
        transfer,
        delta,
    )
}
fn local_regional_palette(
    binding: Option<&CorrectiveBinding>,
    skin: bool,
    verts: &[Vertex],
    base: &[VertexMaterial],
) -> Option<Vec<VertexMaterial>> {
    if !skin {
        return None;
    }
    let binding = binding?;
    let mut count = 0usize;
    let palette: Vec<_> = verts
        .iter()
        .zip(base)
        .map(|(v, &mat)| {
            let w = binding.regions(v.p, v.ids, v.w);
            if w.flexion + w.forearm <= 1e-5 {
                return mat;
            }
            count += 1;
            mat.with_regional_skin_weights(SkinRegionWeights {
                general: 0.,
                forearm: w.forearm,
                flexion: w.flexion,
            })
        })
        .collect();
    (count > 0).then_some(palette)
}
/// Prior scalar formula retained solely for an explicit correctness/performance
/// verifier. No runtime fallback or reference evaluation in the normal draw path.
fn skin_reference(
    v: &Vertex,
    bones: &[Bone; 16],
    t: &[Transform; 16],
    soft: &[Vec3; 11],
) -> ([f32; 3], [f32; 3], f32) {
    let (mut p, mut n) = (Vec3::ZERO, Vec3::ZERO);
    for (id, w) in v.ids.into_iter().zip(v.w) {
        if w <= 0. {
            continue;
        }
        let b = bones[id];
        let t = t[id];
        let q = v.p - b.o;
        p += (t.o + t.q * (q + b.d * q.dot(b.d) * (t.s - 1.))) * w;
        n += t.q * (v.n + b.d * v.n.dot(b.d) * (1. / t.s - 1.)) * w;
    }
    let mut d = Vec3::ZERO;
    for (s, w) in soft.iter().zip(v.soft) {
        d += *s * w;
    }
    (
        (p + d).to_array(),
        n.try_normalize().unwrap_or(Vec3::Y).to_array(),
        d.length(),
    )
}

struct Part {
    source_index: Option<usize>,
    source_rig_ids: Option<Vec<[u8; 4]>>,
    cloth_part: bool,
    cloth_offset_m: Vec<f32>,
    skin: bool,
    fabric: bool,
    sleeve_contact: bool,
    indices: Vec<u32>,
    frame: SurfaceFrame,
    mesh: BoundSurface,
    verts: Vec<Vertex>,
    shape_bind: Option<Vec<(Vec3, Vec3)>>,
    /// A rigid head-attached groom needs no dense skin/tissue influence records.
    rigid_rest: Option<SurfaceFrame>,
    original_palette: Vec<VertexMaterial>,
    regional_palette: Option<Vec<VertexMaterial>>,
    transfer_m: Vec<f32>,
}
pub struct LocalLocalAsset {
    pub renderer: OffscreenRenderer,
    pub rig: BodyRig,
    body_shape: BodyShape,
    source_rig: Option<Box<SourceRig>>,
    source_rig_error: Option<String>,
    squat_bar: Option<BarbellProp>,
    squat_report: Value,
    floor: Option<ground::Ground>,
    floor_visible: bool,
    scene_placement: rabbit_render::ScenePlacement,
    parts: Vec<Part>,
    cloth: Option<cloth_adapter::ClothAdapter>,
    cloth_enabled: bool,
    bones: [Bone; 16],
    corrective_binding: Option<CorrectiveBinding>,
    corrective_mapped_vertices: usize,
    pose_correctives_enabled: bool,
    corrective_report: Value,
    regional_skin_detail_enabled: bool,
    skin_scattering_profile_enabled: bool,
    directional_fabric_strength: f32,
    regional_palette_dirty: std::cell::Cell<bool>,
    pub motion: BodyMotion,
    pub skin_diffusion: bool,
    pub source_pose: bool,
    pub procedural_hair: bool,
    pub hair_stats: Value,
    hair_motion: Option<HairMotion>,
    hair_dynamics: bool,
    hair_triangles: usize,
    detail: Detail,
    pub neutral_derivative: bool,
    pub local_sample: bool,
    palette_channel: std::cell::Cell<MaterialChannel>,
    pub max_transfer_m: f32,
    pub source_triangles: u64,
    pub rendered_triangles: usize,
    pub vertices: usize,
}
fn u(r: &mut impl Read) -> RenderResult<u32> {
    let mut b = [0; 4];
    r.read_exact(&mut b)?;
    Ok(u32::from_le_bytes(b))
}
fn f(r: &mut impl Read) -> RenderResult<f32> {
    Ok(f32::from_bits(u(r)?))
}
fn v3(r: &mut impl Read) -> RenderResult<Vec3> {
    Ok(Vec3::new(f(r)?, f(r)?, f(r)?))
}
fn number(v: &Value) -> RenderResult<f32> {
    let n = v.as_f64().ok_or("expected number")? as f32;
    if !n.is_finite() {
        return Err("nonfinite number".into());
    }
    Ok(n)
}
fn vec3(v: &Value) -> RenderResult<Vec3> {
    Ok(Vec3::new(number(&v[0])?, number(&v[1])?, number(&v[2])?))
}
fn safe_path(base: &Path, name: &str) -> RenderResult<PathBuf> {
    if name.is_empty() || name.contains('/') || name.contains('\\') || name.contains("..") {
        return Err("invalid prepared local asset filename".into());
    }
    Ok(base.join(name))
}
fn map(base: &Path, v: &Value) -> RenderResult<Option<ImageRgba8>> {
    match v.as_str() {
        Some(n) => Ok(Some(ImageRgba8::open_png(safe_path(base, n)?)?)),
        None => Ok(None),
    }
}
fn wrap(n: u64) -> RenderResult<WrapMode> {
    match n {
        33071 => Ok(WrapMode::Clamp),
        33648 => Ok(WrapMode::Mirror),
        10497 => Ok(WrapMode::Repeat),
        _ => Err("unsupported sampler wrap".into()),
    }
}
fn smooth(x: f32) -> f32 {
    let x = x.clamp(0., 1.);
    x * x * (3. - 2. * x)
}
fn tissue(p: Vec3, bones: &[Bone; 16], ids: [usize; 4], w: [f32; 4]) -> [f32; 11] {
    let mut res = [0.; 11];
    let left = smooth((p.x + 0.05) / 0.10);
    // Tissue contribution is regional, not merely proportional to joint
    // motion. In the actual imported torso the old vertical-only weighting
    // assigned near-identical chest gain to front and back of the shirt.
    let chest_front = smooth((p.z - 0.012) / 0.07);
    let hip_back = smooth((0.028 - p.z) / 0.08);
    for (i, w) in ids.into_iter().zip(w) {
        let b = bones[i];
        let u = ((p - b.o).dot(b.d) / b.len).clamp(0., 1.);
        let bell = (4. * u * (1. - u)).sqrt();
        match i {
            0..=2 => {
                let y = (p.y - bones[0].o.y)
                    / (bones[2].o.y + bones[2].d.y * bones[2].len - bones[0].o.y).max(0.10);
                let c = (-((y - 0.69) / 0.25).powi(2)).exp() * chest_front;
                let a = (-((y - 0.43) / 0.24).powi(2)).exp();
                let h = (-((y + 0.095) / 0.24).powi(2)).exp() * hip_back;
                let w = w / (c + a + h).max(1.);
                res[0] += w * c * left;
                res[1] += w * c * (1. - left);
                res[2] += w * a;
                res[3] += w * h * left;
                res[4] += w * h * (1. - left);
            }
            4 => res[9] += w * bell,
            7 => res[10] += w * bell,
            10 => {
                res[5] += w * bell;
                res[3] += w * (1. - smooth(u * 3.)) * 0.6 * hip_back
            }
            13 => {
                res[6] += w * bell;
                res[4] += w * (1. - smooth(u * 3.)) * 0.6 * hip_back
            }
            11 => res[7] += w * bell,
            14 => res[8] += w * bell,
            _ => {}
        }
    }
    let sum: f32 = res.iter().sum();
    if sum > 1. {
        for x in &mut res {
            *x /= sum
        }
    }
    res
}
impl LocalLocalAsset {
    pub fn new(width: u32, height: u32, detail: Detail) -> RenderResult<Self> {
        Self::new_kind(width, height, detail, false, false, false)
    }
    /// Neutral fitted CC0 surrogate with previously selected LocalAsset head/hands.
    /// No source garment or hidden-body vertices, textures or morphs in the packet.
    pub fn new_neutral(width: u32, height: u32, detail: Detail) -> RenderResult<Self> {
        Self::new_kind(width, height, detail, true, false, false)
    }
    pub fn new_local_sample(width: u32, height: u32, detail: Detail) -> RenderResult<Self> {
        if !crate::model_binding::local_sample_ready() {
            return Err("LocalSample local original or verified packet missing; restore optional-model-v1.glb and run prep".into());
        }
        Self::new_kind(width, height, detail, false, true, false)
    }
    fn new_local_sample_legacy(width: u32, height: u32, detail: Detail) -> RenderResult<Self> {
        Self::new_kind(width, height, detail, false, true, true)
    }
    fn new_kind(
        width: u32,
        height: u32,
        detail: Detail,
        neutral_derivative: bool,
        local_sample: bool,
        legacy_local_sample: bool,
    ) -> RenderResult<Self> {
        let use_fibres =
            local_sample && !legacy_local_sample && crate::local_sample_hair::look_v2()?;
        let base = Path::new(env!("CARGO_MANIFEST_DIR")).join(if local_sample {
            if legacy_local_sample {
                "../../artifacts/disabled-local-sample-local"
            } else if use_fibres {
                "../../artifacts/disabled-local-sample-look-v2"
            } else {
                "../../artifacts/disabled-local-sample-cloth-local"
            }
        } else if neutral_derivative {
            if detail == Detail::Close {
                "../../artifacts/disabled-local-asset-neutral/close"
            } else {
                "../../artifacts/disabled-local-asset-neutral/far"
            }
        } else {
            "../../artifacts/disabled-local-asset-local"
        });
        let mf: Value =
            serde_json::from_slice(&std::fs::read(base.join("manifest.json")).map_err(|_| {
                if use_fibres {"LocalSample studio packet missing; restore the accepted local packet, or explicitly select RABBIT_DISABLED_SAMPLE_LOOK=v1 for recovery"} else if local_sample {"Local LocalSample packets missing; prepare verified local export first"} else if neutral_derivative {"Neutral fitted LocalAsset packets missing; run python scripts/prepare-local_asset-neutral.py first"} else {"Local LocalAsset packets missing; run python scripts/prepare-local-local_asset.py first"}
            })?)?;
        if mf["neutral_derivative"].as_bool().unwrap_or(false) != neutral_derivative {
            return Err("prepared neutral asset kind mismatch".into());
        }
        if use_fibres && mf["look_variant"].as_str() != Some("face-fibers-v2") {
            return Err(
                "LocalSample studio packet manifest does not declare face-fibers-v2".into(),
            );
        }
        if local_sample && !legacy_local_sample && mf["collar_overlap_v2"] != true {
            return Err("LocalSample cloth-v2 packet not prepared".into());
        }
        let source_rest = if local_sample {
            crate::model_binding::validate_local_sample_manifest(&mf)?
        } else {
            crate::model_binding::validate_local_manifest(&mf)?
        };
        let model = if local_sample {
            crate::model_binding::local_sample_model()?
        } else {
            crate::model_binding::local_asset_model()?
        };
        if &source_rest != model.source_joints_m() {
            return Err("LOD/derivative source landmark mismatch".into());
        }
        let corrective_binding = CorrectiveBinding::new(source_rest).ok();
        let source_joints = source_rest.map(Vec3::from_array);
        let mut bs = Vec::new();
        for [a, b] in crate::model_binding::SEGMENT_PAIRS {
            let o = source_joints[a];
            let dir = source_joints[b] - o;
            let len = dir.length();
            if len < 1e-5 {
                return Err("zero length source bone".into());
            }
            bs.push(Bone {
                a,
                b,
                o,
                d: dir / len,
                len,
            });
        }
        let bones: [Bone; 16] = bs.try_into().map_err(|_| "bad bones")?;
        let renderer = OffscreenRenderer::new(width, height)?;
        let (mut source_rig, mut source_rig_error) = if local_sample {
            match SourceRig::load(&base, &mf) {
                Ok(r) => (Some(Box::new(r)), None),
                Err(e) => (None, Some(e.to_string())),
            }
        } else {
            (
                None,
                Some("no validated 52-joint source sidecar for this model".to_owned()),
            )
        };
        let mut parts = Vec::new();
        let (mut total_v, mut total_t) = (0, 0);
        for (i, p) in mf["parts"]
            .as_array()
            .filter(|p| p.len() <= if local_sample { 64 } else { 32 })
            .ok_or("invalid primitive list")?
            .iter()
            .enumerate()
        {
            let name = p["name"].as_str().ok_or("missing primitive name")?;
            if detail == Detail::Far && name.starts_with("Teeth /") {
                continue;
            } // interior teeth absent at full-body LOD; not decimating open surfaces.
            let file = safe_path(&base, p["mesh_file"].as_str().ok_or("mesh file")?)?;
            let data = std::fs::read(file)?;
            let mut r = Cursor::new(&data);
            let n = u(&mut r)?;
            let k = u(&mut r)?;
            if n > 300000
                || k > 2_000_000
                || n < 3
                || k % 3 != 0
                || data.len() != 8 + n as usize * 64 + k as usize * 4
            {
                return Err("bad prepared mesh length".into());
            }
            let skin = p["skin"].as_bool().ok_or("skin flag")?;
            let base_factor = vec3(&p["base_factor"])?;
            let roughness = number(&p["roughness"])?;
            let metallic = number(&p["metallic"])?;
            let mp = &p["maps"];
            if neutral_derivative
                && (skin || ["base", "mr", "normal"].iter().any(|k| !mp[*k].is_null()))
            {
                return Err(
                    "neutral derivative must not contain source skin materials or maps".into(),
                );
            }
            let normal_scale = number(&mp["normal_scale"])?;
            let double = p["double_sided"].as_bool().unwrap_or(false);
            let alpha = p["alpha_mode"].as_str().unwrap_or("OPAQUE");
            let mut verts = Vec::with_capacity(n as usize);
            let mut pos = Vec::with_capacity(n as usize);
            let mut nor = Vec::with_capacity(n as usize);
            let mut uv = Vec::with_capacity(n as usize);
            for _ in 0..n {
                let p = v3(&mut r)?;
                let m = v3(&mut r)?.try_normalize().ok_or("bad normal")?;
                let uv0 = [f(&mut r)?, f(&mut r)?];
                let ids = [
                    u(&mut r)? as usize,
                    u(&mut r)? as usize,
                    u(&mut r)? as usize,
                    u(&mut r)? as usize,
                ];
                let w = [f(&mut r)?, f(&mut r)?, f(&mut r)?, f(&mut r)?];
                if !p.is_finite()
                    || ids.iter().any(|&i| i >= 16)
                    || w.iter().any(|v| !(0.0..=1.0).contains(v))
                    || (w.iter().sum::<f32>() - 1.).abs() > 0.005
                {
                    return Err("invalid prepared binding".into());
                }
                pos.push(p.to_array());
                nor.push(m.to_array());
                let mut vertex = Vertex::new(p, m, ids, w, tissue(p, &bones, ids, w));
                vertex.corrective = corrective_binding
                    .as_ref()
                    .and_then(|b| b.influence(p, ids, w));
                verts.push(vertex);
                let mut v = PbrVertex::new(uv0, normal_scale);
                if alpha == "MASK" {
                    v = v.with_alpha_cutoff(number(&pjson_cutoff(&mf, i))?);
                }
                // These specific BLEND brows/lashes use constant opacity without maps; approximate depth-tested opaque hairs.
                uv.push(v.with_double_sided(double));
            }
            let mut indices = Vec::with_capacity(k as usize);
            for _ in 0..k {
                indices.push(u(&mut r)?)
            }
            let topology = SurfaceTopology {
                mesh_id: 0x4c4f434d4f441000 + i as u64,
                lod: if detail == Detail::Close { 0 } else { 1 },
                vertex_count: n,
                indices,
            };
            let frame = SurfaceFrame {
                mesh_id: topology.mesh_id,
                time_s: 0.,
                positions: pos,
                normals: nor,
            };
            topology.validate()?;
            topology.validate_frame(&frame)?;
            let atlas = PbrAtlas {
                base_color: map(&base, &mp["base"])?,
                metallic_roughness: map(&base, &mp["mr"])?,
                normal: map(&base, &mp["normal"])?,
                wrap_u: wrap(mp["wrap_u"].as_u64().ok_or("wrap u")?)?,
                wrap_v: wrap(mp["wrap_v"].as_u64().ok_or("wrap v")?)?,
            };
            let mat = VertexMaterial::gltf(base_factor.to_array(), roughness, metallic, skin);
            let textile = if local_sample {
                p["textile"].as_bool().unwrap_or(false)
            } else {
                !neutral_derivative
                    && (name.starts_with("Local garment /")
                        || name.starts_with("Sand track shorts /"))
                    && !name.ends_with("/ snaps")
            };
            let mat = if textile { mat.as_fabric() } else { mat };
            let mat = match (local_sample, name) {
                (true, "Right eye / Cornea and iris") => mat.as_disc_eye(true),
                (true, "Left eye / Cornea and iris") => mat.as_disc_eye(false),
                _ => mat,
            };
            let mat = if !neutral_derivative && (textile || skin) {
                mat.with_character_detail()
            } else {
                mat
            };
            let original_palette = vec![mat; n as usize];
            let regional_palette = local_regional_palette(
                corrective_binding.as_ref(),
                skin && !neutral_derivative,
                &verts,
                &original_palette,
            );
            let mesh = renderer.bind_pbr(&topology, &original_palette, &uv, &atlas)?;
            renderer.init_material_reference(&mesh, &frame)?;
            let triangles = (k / 3) as usize;
            total_t += triangles;
            total_v += n as usize;
            let cloth_part =
                local_sample && !legacy_local_sample && name.starts_with("Local garment /");
            let source_rig_ids = if let Some(sr) = &source_rig {
                match sr
                    .ids(&base, i, p["mesh_file"].as_str().ok_or("mesh file")?, &data)
                    .and_then(|ids| {
                        sr.validate_weights(&verts, &ids)?;
                        Ok(ids)
                    }) {
                    Ok(ids) => Some(ids),
                    Err(e) => {
                        source_rig_error = Some(e.to_string());
                        None
                    }
                }
            } else {
                None
            };
            parts.push(Part {
                source_index: Some(i),
                source_rig_ids,
                cloth_part,
                cloth_offset_m: if cloth_part {
                    vec![0.; n as usize]
                } else {
                    Vec::new()
                },
                skin,
                fabric: textile,
                sleeve_contact: !local_sample
                    && !neutral_derivative
                    && matches!(
                        name,
                        "Local garment / sleeves"
                            | "Local garment / cuffs"
                            | "Local garment / hem"
                            | "Local garment / seams"
                    ),
                indices: topology.indices.clone(),
                frame,
                mesh,
                verts,
                shape_bind: None,
                rigid_rest: None,
                original_palette,
                regional_palette,
                transfer_m: vec![0.; n as usize],
            });
        }
        if parts.iter().any(|p| p.source_rig_ids.is_none()) {
            source_rig = None;
        }
        let rig = model.rig(detail, BodyEquipment::Baseline)?;
        let cloth = if local_sample && !legacy_local_sample {
            Some(cloth_adapter::ClothAdapter::from_packet(
                &base,
                &parts,
                &bones,
                corrective_binding.as_ref(),
                source_rig.as_deref(),
            )?)
        } else {
            None
        };
        let cloth_enabled = cloth.is_some();
        let corrective_mapped_vertices = parts
            .iter()
            .flat_map(|p| &p.verts)
            .filter(|v| v.corrective.is_some())
            .count();
        let corrective_report = joint_corrective::report(
            false,
            corrective_mapped_vertices > 0,
            true,
            None,
            CorrectionStats::default(),
        );
        Ok(Self {
            renderer,
            rig,
            body_shape: BodyShape::default(),
            source_rig,
            source_rig_error,
            squat_bar: None,
            squat_report: Value::Null,
            floor: None,
            floor_visible: false,
            scene_placement: Default::default(),
            parts,
            cloth,
            cloth_enabled,
            bones,
            corrective_binding,
            corrective_mapped_vertices,
            pose_correctives_enabled: false,
            corrective_report,
            regional_skin_detail_enabled: false,
            skin_scattering_profile_enabled: false,
            directional_fabric_strength: 0.,
            regional_palette_dirty: std::cell::Cell::new(false),
            motion: BodyMotion::Stand,
            skin_diffusion: true,
            source_pose: true,
            procedural_hair: false,
            hair_stats: Value::Null,
            hair_motion: None,
            hair_dynamics: false,
            hair_triangles: 0,
            detail,
            neutral_derivative,
            local_sample,
            palette_channel: std::cell::Cell::new(MaterialChannel::Lit),
            max_transfer_m: 0.,
            source_triangles: mf["source_triangles"].as_u64().unwrap_or(0),
            rendered_triangles: total_t,
            vertices: total_v,
        })
    }
    /// Set explicit world placement, without stepping/resetting the actor's
    /// local solver or mutating any source/garment/contact vertex buffers.
    pub fn set_scene_placement(&mut self, p: rabbit_render::ScenePlacement) {
        self.scene_placement = p;
    }
    pub fn scene_placement(&self) -> rabbit_render::ScenePlacement {
        self.scene_placement
    }
    pub fn set_floor_visible(&mut self, visible: bool) -> RenderResult<()> {
        if visible && self.floor.is_none() {
            self.floor = Some(ground::Ground::new(&self.renderer)?);
        }
        self.floor_visible = visible;
        Ok(())
    }
    pub fn body_shape(&self) -> BodyShape {
        self.body_shape
    }
    /// Edit both the skin and its clothing from immutable original coordinates.
    /// No cumulative rescaling, no per-frame new work; physics mass and bones are unchanged.
    pub fn set_body_shape(&mut self, shape: BodyShape) -> RenderResult<()> {
        let shape = shape.validate()?;
        if self.local_sample && shape != BodyShape::default() {
            return Err(
                "LocalSample shape edits need separately calibrated bind-space controls".into(),
            );
        }
        if self.body_shape == shape {
            return Ok(());
        }
        self.rig.set_regional_tissue_shape(
            f64::from(shape.chest_scale).clamp(0.94, 1.06),
            f64::from(shape.glute_scale).clamp(0.94, 1.06),
        )?;
        for part in &mut self.parts {
            if part.verts.is_empty()
                || !part
                    .verts
                    .iter()
                    .any(|v| v.p.y >= 0.745 && v.p.y <= 1.423 && v.p.x.abs() < 0.28)
            {
                continue;
            }
            let rest = part
                .shape_bind
                .get_or_insert_with(|| part.verts.iter().map(|v| (v.p, v.n)).collect());
            for (v, &(p, n)) in part.verts.iter_mut().zip(rest.iter()) {
                (v.p, v.n) = shape.deform(p, n);
                v.corrective = self
                    .corrective_binding
                    .as_ref()
                    .and_then(|b| b.influence(v.p, v.ids, v.w));
            }
            part.regional_palette = local_regional_palette(
                self.corrective_binding.as_ref(),
                part.skin && !self.neutral_derivative,
                &part.verts,
                &part.original_palette,
            );
        }
        self.corrective_mapped_vertices = self
            .parts
            .iter()
            .flat_map(|p| &p.verts)
            .filter(|v| v.corrective.is_some())
            .count();
        self.regional_palette_dirty.set(true);
        self.body_shape = shape;
        if self.source_pose {
            self.reset_source_pose();
            Ok(())
        } else {
            self.update_pose()
        }
    }
    pub fn add_procedural_hair(&mut self) -> RenderResult<()> {
        if self.procedural_hair {
            return Ok(());
        }
        let (h, long) = if self.local_sample {
            let skin = self
                .parts
                .iter()
                .find(|p| p.skin)
                .ok_or("LocalSample skin mesh unavailable")?;
            let head = skin.verts.iter().map(|v| v.p).collect::<Vec<_>>();
            let exterior = self
                .parts
                .iter()
                .filter(|p| p.skin || p.cloth_part || p.sleeve_contact)
                .flat_map(|p| {
                    p.verts
                        .iter()
                        .filter(|v| v.p.y >= 0.94 && v.p.y <= 1.50)
                        .map(|v| v.p)
                })
                .collect::<Vec<_>>();
            let (h, profile) =
                crate::local_sample_hair::generate(self.detail, &head, &skin.indices, &exterior)?;
            (h, Some(profile))
        } else {
            (crate::hair::generate(self.detail)?, None)
        };
        let count = h.frame.positions.len();
        let tri = h.topology.indices.len() / 3;
        let rigid_rest = Some(h.frame.clone());
        let mesh = self
            .renderer
            .bind_pbr(&h.topology, &h.palette, &h.uv, &h.atlas)?;
        self.renderer.init_material_reference(&mesh, &h.frame)?;
        self.hair_stats = h.stats;
        self.hair_motion = Some(match long {
            Some(profile) => HairMotion::new_long(h.motion, profile),
            None => HairMotion::new(h.motion),
        });
        self.hair_triangles = tri;
        self.parts.push(Part {
            source_index: None,
            source_rig_ids: None,
            cloth_part: false,
            cloth_offset_m: Vec::new(),
            skin: false,
            fabric: false,
            sleeve_contact: false,
            indices: h.topology.indices,
            frame: h.frame,
            mesh,
            verts: Vec::new(),
            shape_bind: None,
            rigid_rest,
            original_palette: h.palette,
            regional_palette: None,
            transfer_m: vec![0.; count],
        });
        self.rendered_triangles += tri;
        self.vertices += count;
        self.procedural_hair = true;
        // Force a clean palette transition if a display mode was already active.
        for p in &self.parts {
            self.renderer
                .update_materials(&p.mesh, &p.original_palette)?;
        }
        self.palette_channel.set(MaterialChannel::Lit);
        self.regional_palette_dirty
            .set(self.regional_skin_detail_enabled);
        if !self.source_pose {
            self.update_pose()?;
        }
        Ok(())
    }
    /// Toggle the procedural groom independently of source geometry/materials.
    /// The optional part is always appended last; removing it preserves body state.
    pub fn set_procedural_hair(&mut self, enabled: bool) -> RenderResult<()> {
        if enabled {
            return self.add_procedural_hair();
        }
        if self.procedural_hair {
            let last = self.parts.last().ok_or("missing procedural groom")?;
            if !matches!(
                last.frame.mesh_id,
                0x4c4f434d48410100
                    | 0x4c4f434d48410101
                    | crate::local_sample_hair::CLOSE_ID
                    | crate::local_sample_hair::FAR_ID
            ) || self.rendered_triangles < self.hair_triangles
                || last.rigid_rest.is_none()
                || self.vertices < last.frame.positions.len()
            {
                return Err("invalid procedural groom attachment".into());
            }
            let count = last.frame.positions.len();
            self.parts.pop();
            self.vertices -= count;
            self.rendered_triangles -= self.hair_triangles;
            self.hair_triangles = 0;
            self.hair_stats = Value::Null;
            self.hair_motion = None;
            self.hair_dynamics = false;
            self.procedural_hair = false;
            if !self.source_pose {
                self.update_pose()?;
            }
        }
        Ok(())
    }
    /// Optional fixed-step guide-chain solver, separate from the body and groom
    /// attachments. Enabling also attaches the groom; disabling reverts to rigid.
    /// Source pose remains exact and static when no body ticks are requested.
    pub fn set_hair_dynamics(&mut self, enabled: bool) -> RenderResult<()> {
        if enabled {
            self.add_procedural_hair()?;
        }
        if self.hair_dynamics != enabled {
            self.hair_dynamics = enabled;
            if let Some(h) = &mut self.hair_motion {
                h.clear();
            }
            if self.source_pose {
                self.reset_source_pose();
            } else {
                self.update_pose()?;
            }
        }
        Ok(())
    }
    pub fn hair_dynamics_enabled(&self) -> bool {
        self.hair_dynamics
    }
    pub fn pose_correctives_available(&self) -> bool {
        self.corrective_mapped_vertices > 0
    }
    pub fn pose_correctives_enabled(&self) -> bool {
        self.pose_correctives_enabled
    }
    pub fn pose_correctives_info(&self) -> Value {
        let mut info = self.corrective_report.clone();
        info["mapped_vertices"] = json!(self.corrective_mapped_vertices);
        info
    }
    pub fn set_pose_correctives_enabled(&mut self, enabled: bool) -> RenderResult<()> {
        if enabled && !self.pose_correctives_available() {
            return Err("no validated canonical local joint corrective mapping".into());
        }
        if self.pose_correctives_enabled == enabled {
            return Ok(());
        }
        let previous = self.pose_correctives_enabled;
        self.pose_correctives_enabled = enabled;
        // Corrected targets/body samples change together; a prior cloth
        // episode cannot be carried across this spatial discontinuity.
        if let Some(c) = &mut self.cloth {
            c.invalidate();
        }
        if self.source_pose {
            self.corrective_report = joint_corrective::report(
                enabled,
                self.pose_correctives_available(),
                true,
                None,
                CorrectionStats::default(),
            );
            Ok(())
        } else if let Err(e) = self.update_pose() {
            self.pose_correctives_enabled = previous;
            if let Some(c) = &mut self.cloth {
                c.invalidate();
            }
            let _ = self.update_pose();
            Err(e)
        } else {
            Ok(())
        }
    }
    pub fn regional_skin_detail_available(&self) -> bool {
        self.parts.iter().any(|p| p.regional_palette.is_some())
    }
    pub fn regional_skin_detail_enabled(&self) -> bool {
        self.regional_skin_detail_enabled
    }
    pub fn set_regional_skin_detail_enabled(&mut self, enabled: bool) -> RenderResult<()> {
        if enabled && !self.regional_skin_detail_available() {
            return Err("regional skin detail requires verified visible skin reference".into());
        }
        if self.regional_skin_detail_enabled != enabled {
            self.regional_skin_detail_enabled = enabled;
            self.regional_palette_dirty.set(true);
        }
        Ok(())
    }
    fn pose_corrective_frame(&self, transforms: &[Transform; 16]) -> Option<CorrectivePose> {
        if !self.pose_correctives_enabled {
            return None;
        }
        let binding = self.corrective_binding.as_ref()?;
        if let Some(r) = &self.source_rig {
            let joints = r.canonical_pose();
            let rotations = std::array::from_fn(|i| r.segment_pose(i).1);
            binding.pose(&joints, &rotations).ok()
        } else {
            binding
                .pose(self.rig.joints(), &transforms.map(|t| t.q))
                .ok()
        }
    }
    pub fn cloth_enabled(&self) -> bool {
        self.cloth_enabled
    }
    pub fn cloth_available(&self) -> bool {
        self.cloth.is_some()
    }
    pub fn cloth_info(&self) -> Value {
        let v = self
            .cloth
            .as_ref()
            .map(|x| {
                let mut v = x.info();
                v["enabled"] = json!(self.cloth_enabled);
                v
            })
            .unwrap_or(json!({"enabled":false,"available":false}));
        v
    }
    pub fn set_cloth_enabled(&mut self, enabled: bool) -> RenderResult<()> {
        if enabled && self.cloth.is_none() {
            return Err("cloth top is not prepared for this model".into());
        }
        if self.cloth_enabled == enabled {
            return Ok(());
        }
        self.cloth_enabled = enabled;
        if let Some(c) = &mut self.cloth {
            c.invalidate();
        }
        if self.source_pose {
            self.reset_source_pose();
            Ok(())
        } else {
            self.update_pose()
        }
    }
    fn cloth_step_ms(&self) -> f64 {
        if self.cloth_enabled {
            self.cloth.as_ref().map_or(0., |c| c.step_ms)
        } else {
            0.
        }
    }
    fn cloth_apply_ms(&self) -> f64 {
        if self.cloth_enabled {
            self.cloth.as_ref().map_or(0., |c| c.apply_ms)
        } else {
            0.
        }
    }
    pub fn skin_scattering_profile_available(&self) -> bool {
        self.parts.iter().any(|p| p.skin)
    }
    pub fn skin_scattering_profile_enabled(&self) -> bool {
        self.skin_scattering_profile_enabled
    }
    pub fn set_skin_scattering_profile_enabled(&mut self, enabled: bool) -> RenderResult<()> {
        if enabled && !self.skin_scattering_profile_available() {
            return Err("validated visible skin unavailable".into());
        }
        if self.skin_scattering_profile_enabled != enabled {
            self.skin_scattering_profile_enabled = enabled;
            self.regional_palette_dirty.set(true);
        }
        Ok(())
    }
    pub fn directional_fabric_available(&self) -> bool {
        self.parts.iter().any(|p| p.fabric)
    }
    pub fn directional_fabric_strength(&self) -> f32 {
        self.directional_fabric_strength
    }
    pub fn set_directional_fabric_strength(&mut self, strength: f32) -> RenderResult<()> {
        if !strength.is_finite() || !(0.0..=1.0).contains(&strength) {
            return Err("directional fabric strength: 0..1".into());
        }
        if strength > 0. && !self.directional_fabric_available() {
            return Err("validated local fabric UV unavailable".into());
        }
        if self.directional_fabric_strength != strength {
            self.directional_fabric_strength = strength;
            self.regional_palette_dirty.set(true);
        }
        Ok(())
    }
    pub fn source_rig_info(&self) -> Value {
        self.source_rig.as_deref().map(|r|r.info(!self.source_pose)).unwrap_or_else(||json!({"available":false,"active":false,"canonical_target_count":21,"source_joint_count":0,"weighted_joint_count":0,"rotation_state_components":0,"drive_valid":false,"world_velocity_valid":false,"unavailable_reason":self.source_rig_error}))
    }
    /// On-demand numerical comparison of actual visible skin and an
    /// independent scalar source hierarchy LBS. Excludes explicitly projected
    /// bar-grasp hand vertices and optional nonlinear elbow/knee correctives.
    pub fn verify_source_skin(&self) -> Value {
        let Some(r) = &self.source_rig else {
            return json!({"valid":false,"reason":"no validated source rig"});
        };
        if self.source_pose || self.pose_correctives_enabled {
            return json!({"valid":false,"reason":"requires active retarget with pose correctives off"});
        }
        let metrics = self.rig.body_metrics();
        let soft: [Vec3; 11] = std::array::from_fn(|i| {
            Vec3::from_array(metrics.tissues[i].displacement_m.map(|v| v as f32))
        });
        let (mut count, mut skipped, mut max, mut sq, mut nmax) =
            (0usize, 0usize, 0f32, 0f64, 0f32);
        for part in self.parts.iter().filter(|p| p.skin) {
            let Some(ids) = &part.source_rig_ids else {
                return json!({"valid":false,"reason":"source skin IDs missing"});
            };
            for (i, v) in part.verts.iter().enumerate() {
                if self.motion == BodyMotion::BarbellSquat {
                    let (a, b) = r.side_weights(ids[i], v.w);
                    if (a[0] + b[0]).max(a[1] + b[1]) > 0.5 {
                        skipped += 1;
                        continue;
                    }
                }
                let (p, n) = r.reference_skin(v, ids[i], &soft);
                let error = p.distance(Vec3::from_array(part.frame.positions[i]));
                max = max.max(error);
                sq += f64::from(error).powi(2);
                count += 1;
                nmax = nmax.max(n.distance(Vec3::from_array(part.frame.normals[i])));
            }
        }
        json!({"valid":count>0,"measured_vertices":count,"skipped_geometric_grip_vertices":skipped,"max_position_error_m":max,"rms_position_error_m":(sq/(count.max(1)as f64)).sqrt(),"max_normal_vector_error":nmax,"scope":"actual visible skin vs independent source-matrix LBS + tissue transfer; optional downstream contact deformation would contribute residual"})
    }
    pub fn source_joints(&self) -> Option<&[SourceJointPose]> {
        self.source_rig.as_deref().map(|r| r.poses.as_slice())
    }
    /// Diagnostics on actual visible skin, weighted by original JOINTS_0.
    pub fn source_skin_center(&self, joint: usize) -> Option<[f32; 3]> {
        let mut center = Vec3::ZERO;
        let mut mass = 0.;
        for part in self.parts.iter().filter(|p| p.skin) {
            for ((ids, v), p) in part
                .source_rig_ids
                .as_ref()?
                .iter()
                .zip(&part.verts)
                .zip(&part.frame.positions)
            {
                for (&id, w) in ids.iter().zip(v.w) {
                    if id as usize == joint && w > 0. {
                        center += Vec3::from_array(*p) * w;
                        mass += w;
                    }
                }
            }
        }
        (mass > 0.).then(|| (center / mass).to_array())
    }
    pub fn source_link_error_m(&self) -> Option<f32> {
        self.source_rig.as_deref().map(SourceRig::max_link_error)
    }
    pub fn source_joint_offset(&self, id: usize) -> Option<[f32; 3]> {
        self.source_rig.as_deref()?.offset(id)
    }
    pub fn source_curl(&self) -> Option<[f32; 2]> {
        self.source_rig.as_deref().map(SourceRig::curl)
    }
    pub fn edit_source_joint(
        &mut self,
        id: usize,
        degrees: [f32; 3],
        curl: [f32; 2],
    ) -> RenderResult<()> {
        if self.motion == BodyMotion::BarbellSquat {
            return Err("barbell IK controls this pose".into());
        }
        if !curl.iter().all(|v| (0.0..=1.0).contains(v)) {
            return Err("invalid curl".into());
        }
        let rig = self.source_rig.as_deref_mut().ok_or("missing source rig")?;
        rig.set_offset(id, degrees)?;
        for (i, c) in curl.into_iter().enumerate() {
            rig.set_curl(i, c)?;
        }
        rig.settle_hands();
        if let Some(c) = &mut self.cloth {
            c.invalidate();
        }
        self.update_pose()
    }
    pub fn clear_source_edits(&mut self) -> RenderResult<()> {
        if let Some(r) = &mut self.source_rig {
            r.reset_drive();
        }
        if let Some(c) = &mut self.cloth {
            c.invalidate();
        }
        if !self.source_pose {
            self.update_pose()?;
        }
        Ok(())
    }
    pub fn squat_available(&self) -> bool {
        self.source_rig.is_some()
    }
    pub fn squat_rig_joints(&self) -> Option<&[SourceJointPose]> {
        let r = self.source_rig.as_deref()?;
        (!self.source_pose && self.motion == BodyMotion::BarbellSquat && !r.poses.is_empty())
            .then_some(r.poses.as_slice())
    }
    pub fn squat_info(&self) -> Value {
        let active = self.squat_bar.as_ref().is_some_and(|b| b.active)
            && !self.source_pose
            && self.motion == BodyMotion::BarbellSquat;
        let mut j = if active {
            self.squat_report.clone()
        } else {
            json!({})
        };
        j["available"] = json!(self.squat_available());
        j["active"] = json!(active);
        j["bar_visible"] = json!(active);
        j["source_joint_count"] = json!(self.source_rig.as_deref().map_or(0, SourceRig::count));
        j["weighted_joint_count"] = json!(self
            .source_rig
            .as_deref()
            .map_or(0, SourceRig::weighted_count));
        j["retargeted_joint_count"] = json!(if active { 52 } else { 0 });
        j["canonical_joint_count"] = json!(21);
        if !self.squat_available() {
            j["unavailable_reason"] = json!(self.source_rig_error);
        }
        j
    }
    pub fn prepare_barbell_squat(&mut self) -> RenderResult<()> {
        if !self.squat_available() {
            return Err("barbell squat requires validated actual 52-joint local source rig".into());
        }
        self.rig.prepare_barbell_squat()?;
        self.motion = BodyMotion::BarbellSquat;
        if let Some(c) = &mut self.cloth {
            c.invalidate();
        }
        if let Some(h) = &mut self.hair_motion {
            h.clear();
        }
        self.update_pose()
    }
    pub fn tick(&mut self) -> RenderResult<()> {
        if self.motion == BodyMotion::BarbellSquat && !self.squat_available() {
            return Err("barbell squat unavailable on unverified local rig".into());
        }
        if (self.motion == BodyMotion::BarbellSquat)
            != self.rig.body_metrics().barbell_squat.is_some()
        {
            if let Some(c) = &mut self.cloth {
                c.invalidate();
            }
            if let Some(h) = &mut self.hair_motion {
                h.clear();
            }
        }
        self.rig.advance(1. / 120., self.motion)?;
        let (tf, soft, time) = pose_inputs(&self.bones, self.rig.dynamics());
        let metrics = self.rig.body_metrics();
        let source_frame = if let Some(source) = self.source_rig.as_deref_mut() {
            Some(source.frame(
                &tf,
                metrics.floor_contact,
                self.motion,
                metrics.barbell_squat,
                time,
                true,
            )?)
        } else {
            None
        };
        let anchors = source_frame
            .as_ref()
            .map(|f| f.anchors())
            .unwrap_or_else(|| std::array::from_fn(|i| cached_transform(self.bones[i], tf[i])));
        if self.cloth_enabled && self.cloth.is_some() {
            let corrective = self.pose_corrective_frame(&tf);
            if let Some(c) = &mut self.cloth {
                c.tick(
                    &anchors,
                    &soft.map(Vec3A::from),
                    time,
                    corrective.as_ref(),
                    source_frame.as_ref().map(|f| &f.palette),
                )?;
            }
        }
        if self.hair_dynamics {
            let pose = HeadPose::from(anchors[3]);
            let torso_pose = HeadPose::from(anchors[1]);
            if let Some(h) = &mut self.hair_motion {
                h.set_body_pose(torso_pose);
            }
            let accel = Vec3A::from_array(
                self.rig
                    .body_metrics()
                    .external_acceleration_m_s2
                    .map(|x| x as f32),
            );
            self.hair_motion
                .as_mut()
                .ok_or("missing hair dynamics")?
                .step(pose, time, accel);
        }
        Ok(())
    }
    pub fn update_pose(&mut self) -> RenderResult<()> {
        if self.source_pose && self.regional_skin_detail_enabled {
            self.regional_palette_dirty.set(true);
        }
        self.source_pose = false;
        // External skinning consumes only the read-only, mesh-independent pose interface.
        let (transforms, soft, time) = pose_inputs(&self.bones, self.rig.dynamics());
        let cached: [CachedTransform; 16] =
            std::array::from_fn(|i| cached_transform(self.bones[i], transforms[i]));
        let squat_metrics = if self.motion == BodyMotion::BarbellSquat {
            self.rig.body_metrics().barbell_squat
        } else {
            None
        };
        let source_frame = if let Some(source) = self.source_rig.as_deref_mut() {
            Some(source.frame(
                &transforms,
                self.rig.body_metrics().floor_contact,
                self.motion,
                squat_metrics,
                time,
                false,
            )?)
        } else {
            None
        };
        let grasp = source_frame.as_ref().and_then(|f| f.grasp.as_ref());
        if squat_metrics.is_some() && self.squat_bar.is_none() {
            self.squat_bar = Some(BarbellProp::new(&self.renderer)?);
        }
        let live = source_frame.as_ref().map(|f| &f.palette);
        let cached = source_frame.as_ref().map(|f| f.anchors()).unwrap_or(cached);
        if let Some(bar) = &mut self.squat_bar {
            bar.update(squat_metrics, time);
        }
        let mut palm = ContactStats::default();
        let mut finger = ContactStats::default();
        let mut raw_palm = ContactStats::default();
        let mut raw_finger = ContactStats::default();
        let mut contact_projected = [0usize; 2];
        let mut contact_projection_max = [0f32; 2];
        let mut shoe_min = [None::<f32>; 2];
        let corrective = self.pose_corrective_frame(&transforms);
        let mut corrective_stats = CorrectionStats::default();
        let soft = soft.map(Vec3A::from);
        let mut mx = 0.0f32;
        for part in &mut self.parts {
            if let Some(rest) = &part.rigid_rest {
                let m = &cached[3];
                if self.local_sample {
                    let h = self
                        .hair_motion
                        .as_mut()
                        .ok_or("missing LocalSample groom service")?;
                    let pose = HeadPose::from(*m);
                    h.set_body_pose(HeadPose::from(cached[1]));
                    if self.hair_dynamics {
                        h.synchronize(pose, time);
                        h.deform(rest, &mut part.frame, pose);
                    } else {
                        h.deform_rigid(rest, &mut part.frame, pose);
                    }
                    part.frame.time_s = time;
                    continue;
                }

                if self.hair_dynamics {
                    let h = self.hair_motion.as_mut().ok_or("missing hair dynamics")?;
                    let pose = HeadPose::from(*m);
                    h.synchronize(pose, time);
                    h.deform(rest, &mut part.frame, pose);
                    part.frame.time_s = time;
                    continue;
                }
                for ((p, n), (&rp, &rn)) in part
                    .frame
                    .positions
                    .iter_mut()
                    .zip(&mut part.frame.normals)
                    .zip(rest.positions.iter().zip(&rest.normals))
                {
                    *p = (m.position * Vec3A::from_array(rp) + m.offset).to_array();
                    *n = (m.normal * Vec3A::from_array(rn))
                        .try_normalize()
                        .unwrap_or(Vec3A::Y)
                        .to_array();
                }
                // Transfers are identically zero for all rigid groom vertices.
                part.frame.time_s = time;
                continue;
            }
            for (i, v) in part.verts.iter().enumerate() {
                let (mut p, n, d, delta) =
                    if let (Some(palette), Some(ids)) = (live, &part.source_rig_ids) {
                        let source_vertex = Vertex {
                            ids: ids[i].map(usize::from),
                            ..*v
                        };
                        skin_cached_corrected(&source_vertex, palette, &soft, corrective.as_ref())
                    } else {
                        skin_cached_corrected(v, &cached, &soft, corrective.as_ref())
                    };
                if let (Some(_g), Some(ids), Some(sr), Some(m)) = (
                    grasp,
                    part.source_rig_ids.as_ref(),
                    self.source_rig.as_deref(),
                    squat_metrics,
                ) {
                    let ids = ids[i];
                    if part.skin {
                        let (pw, fw) = sr.side_weights(ids, v.w);
                        let axis = Vec3::from_array(m.bar_axis_world.map(|v| v as f32));
                        for j in 0..2 {
                            let grip = Vec3::from_array(m.grip_targets_m[j].map(|v| v as f32));
                            let before = Vec3::from_array(p);
                            if pw[j] > 0.5 {
                                raw_palm.record(j, before, grip, axis);
                            }
                            if fw[j] > 0.5 {
                                raw_finger.record(j, before, grip, axis);
                            }
                            if pw[j] + fw[j] > 0.5 {
                                let (after, push) = source_rig::project_shaft(before, grip, axis);
                                if push > 0. {
                                    p = after.to_array();
                                    contact_projected[j] += 1;
                                    contact_projection_max[j] = contact_projection_max[j].max(push);
                                }
                            }
                            if pw[j] > 0.5 {
                                palm.record(j, Vec3::from_array(p), grip, axis);
                            }
                            if fw[j] > 0.5 {
                                finger.record(j, Vec3::from_array(p), grip, axis);
                            }
                        }
                    }
                    // Real shoe sole samples: visible rest vertices within 3mm
                    // of imported shoe ground plane, weighted to a foot segment.
                    if !part.skin && v.p.y <= 0.003 {
                        for (j, id) in [12usize, 15].into_iter().enumerate() {
                            if v.ids
                                .into_iter()
                                .zip(v.w)
                                .filter(|(i, _)| *i == id)
                                .map(|(_, w)| w)
                                .sum::<f32>()
                                > 0.8
                            {
                                shoe_min[j] = Some(shoe_min[j].map_or(p[1], |old| old.min(p[1])));
                            }
                        }
                    }
                }
                corrective_stats.record(delta);
                part.frame.positions[i] = p;
                part.frame.normals[i] = n;
                part.transfer_m[i] = d;
                mx = mx.max(d);
            }
            part.frame.time_s = time;
        }
        self.max_transfer_m = mx;
        self.squat_report = match (grasp, squat_metrics) {
            (Some(g), Some(m)) => {
                json!({"body_ik":barbell_prop::metrics_json(m),"wrist_residual_m":g.wrist_residual,"ankle_residual_m":g.ankle_residual,"palm_contact":palm.json(),"finger_contact":finger.json(),"raw_palm_contact":raw_palm.json(),"raw_finger_contact":raw_finger.json(),"contact_projected_vertices":contact_projected,"contact_projection_max_m":contact_projection_max,"phalanx_length_residual_m":g.phalanx_length_residual,"shoe_min_y_m":shoe_min,"articulated_hand_joint_count":g.active_hand.iter().filter(|&&b|b).count(),"mapping":"actual 52 source joint IDs + constrained source-local angular drive including hard shaft palm/phalanx IK","contact_model":"surface-to-shaft geometric samples after bounded 10mm skin-shell projection; raw pre-projection measured separately; not collision-force simulation or triangle CCD"})
            }
            _ => Value::Null,
        };
        if self.cloth_enabled {
            if let Some(c) = &mut self.cloth {
                c.apply(
                    &mut self.parts,
                    &cached,
                    &soft,
                    time,
                    corrective.as_ref(),
                    live,
                )?;
            }
        } else {
            for p in &mut self.parts {
                p.cloth_offset_m.fill(0.);
            }
        }
        self.corrective_report = joint_corrective::report(
            self.pose_correctives_enabled,
            self.pose_correctives_available(),
            false,
            corrective.as_ref(),
            corrective_stats,
        );
        Ok(())
    }
    /// Compare the previous scalar algorithm to the cached affine path on the
    /// exact same actual local mesh, solver snapshots and output array layout.
    /// CPU-only timings exclude GPU draw/fence and body advance.
    pub fn verify_retarget(&mut self, frames: u32) -> RenderResult<Value> {
        if self.hair_dynamics {
            return Err("rigid retarget parity requires hair dynamics disabled".into());
        }
        if !(1..=120).contains(&frames) {
            return Err("retarget check frames: 1..120".into());
        }
        struct Reference {
            positions: Vec<[f32; 3]>,
            normals: Vec<[f32; 3]>,
            transfer: Vec<f32>,
        }
        let mut refs: Vec<_> = self
            .parts
            .iter()
            .map(|p| Reference {
                positions: vec![[0.; 3]; p.frame.positions.len()],
                normals: vec![[0.; 3]; p.frame.positions.len()],
                transfer: vec![0.; p.frame.positions.len()],
            })
            .collect();
        let (mut scalar_times, mut cached_times) = (Vec::new(), Vec::new());
        let (mut position_error, mut normal_error, mut transfer_error) = (0f32, 0f32, 0f32);
        let mut max_transfer = 0f32;
        let solve_scalar = |this: &Self, refs: &mut [Reference]| {
            let (tf, soft, _) = pose_inputs(&this.bones, this.rig.dynamics());
            for (part, r) in this.parts.iter().zip(refs) {
                if let Some(rest) = &part.rigid_rest {
                    for (i, (&p, &n)) in rest.positions.iter().zip(&rest.normals).enumerate() {
                        let v = Vertex::new(
                            Vec3::from_array(p),
                            Vec3::from_array(n),
                            [3; 4],
                            [1., 0., 0., 0.],
                            [0.; 11],
                        );
                        let (p, n, d) = skin_reference(&v, &this.bones, &tf, &soft);
                        r.positions[i] = p;
                        r.normals[i] = n;
                        r.transfer[i] = d;
                    }
                    continue;
                }
                for (i, v) in part.verts.iter().enumerate() {
                    let (p, n, d) = skin_reference(v, &this.bones, &tf, &soft);
                    r.positions[i] = p;
                    r.normals[i] = n;
                    r.transfer[i] = d;
                }
            }
        };
        // Same initial warm-up and a mixed order to reduce systematic CPU cache bias.
        for _ in 0..5 {
            self.tick()?;
            self.tick()?;
            self.update_pose()?;
            solve_scalar(self, &mut refs);
        }
        for frame in 0..frames {
            self.tick()?;
            self.tick()?;
            if frame % 2 == 0 {
                let t = Instant::now();
                solve_scalar(self, &mut refs);
                scalar_times.push(crate::lab::ms(t.elapsed()));
                let t = Instant::now();
                self.update_pose()?;
                cached_times.push(crate::lab::ms(t.elapsed()));
            } else {
                let t = Instant::now();
                self.update_pose()?;
                cached_times.push(crate::lab::ms(t.elapsed()));
                let t = Instant::now();
                solve_scalar(self, &mut refs);
                scalar_times.push(crate::lab::ms(t.elapsed()));
            }
            for (p, r) in self.parts.iter().zip(&refs) {
                for i in 0..p.frame.positions.len() {
                    let a = Vec3::from_array(p.frame.positions[i]);
                    let b = Vec3::from_array(r.positions[i]);
                    let an = Vec3::from_array(p.frame.normals[i]);
                    let bn = Vec3::from_array(r.normals[i]);
                    let d = p.transfer_m[i];
                    let dr = r.transfer[i];
                    if !a.is_finite()
                        || !b.is_finite()
                        || !an.is_finite()
                        || !bn.is_finite()
                        || !d.is_finite()
                        || !dr.is_finite()
                    {
                        return Err("nonfinite reference/cached skinning output".into());
                    }
                    position_error = position_error.max(a.distance(b));
                    normal_error = normal_error.max(an.distance(bn));
                    transfer_error = transfer_error.max((d - dr).abs());
                    max_transfer = max_transfer.max(d);
                }
            }
        }
        if position_error > 0.000005 || normal_error > 0.00001 || transfer_error > 0.000001 {
            return Err(format!("cached retarget exceeds tolerance: position {position_error}, normal {normal_error}, transfer {transfer_error}").into());
        }
        Ok(
            json!({"mode":"actual_local_mesh_cpu_retarget_parity","frames":frames,"profile":self.rig.anatomy().id,
            "vertices":self.vertices,"triangles":self.rendered_triangles,"scalar_ms":crate::lab::summary(scalar_times),
            "cached_ms":crate::lab::summary(cached_times),"position_max_error_m":position_error,
            "normal_max_vector_error":normal_error,"transfer_max_error_m":transfer_error,"max_observed_transfer_m":max_transfer,
            "body_advance_gpu_upload_draw_readback_excluded":true,"passed":true}),
        )
    }
    pub fn reset_source_pose(&mut self) {
        if let Some(r) = &mut self.source_rig {
            r.reset_drive();
        }
        if !self.source_pose && self.regional_skin_detail_enabled {
            self.regional_palette_dirty.set(true);
        }
        self.source_pose = true;
        if let Some(b) = &mut self.squat_bar {
            b.active = false;
        }
        self.squat_report = Value::Null;
        self.corrective_report = joint_corrective::report(
            self.pose_correctives_enabled,
            self.pose_correctives_available(),
            true,
            None,
            CorrectionStats::default(),
        );
        if let Some(c) = &mut self.cloth {
            c.invalidate();
        }
        if let Some(h) = &mut self.hair_motion {
            h.clear();
        }
        for part in &mut self.parts {
            if let Some(rest) = &part.rigid_rest {
                part.frame.positions.copy_from_slice(&rest.positions);
                part.frame.normals.copy_from_slice(&rest.normals);
            } else {
                for (i, v) in part.verts.iter().enumerate() {
                    part.frame.positions[i] = v.p.to_array();
                    part.frame.normals[i] = v.n.to_array();
                }
            }
            part.transfer_m.fill(0.);
            part.cloth_offset_m.fill(0.);
            part.frame.time_s = 0.;
        }
        self.max_transfer_m = 0.;
    }
    pub fn draw(&self, camera: Camera, opt: RenderOptions) -> RenderResult<()> {
        self.draw_with_surfaces(camera, opt, &[])
    }
    pub fn draw_with_surfaces(
        &self,
        camera: Camera,
        mut opt: RenderOptions,
        extra: &[(&BoundSurface, &SurfaceFrame)],
    ) -> RenderResult<()> {
        if self.neutral_derivative && opt.channel == MaterialChannel::Lit {
            opt.channel = MaterialChannel::AnatomyGrid;
        }
        let regional_dirty = self.regional_palette_dirty.replace(false);
        let mode = match opt.channel {
            MaterialChannel::TissueTransfer => MaterialChannel::TissueTransfer,
            MaterialChannel::ClothDisplacement => MaterialChannel::ClothDisplacement,
            MaterialChannel::AnatomyGrid => MaterialChannel::AnatomyGrid,
            _ => MaterialChannel::Lit,
        };
        if mode == MaterialChannel::TissueTransfer {
            for part in &self.parts {
                let palette: Vec<_> = part.transfer_m.iter().map(|m| transfer_color(*m)).collect();
                self.renderer.update_materials(&part.mesh, &palette)?;
            }
        } else if mode == MaterialChannel::ClothDisplacement {
            for part in &self.parts {
                let palette: Vec<_> = if part.cloth_part {
                    part.cloth_offset_m
                        .iter()
                        .map(|m| transfer_color(*m))
                        .collect()
                } else {
                    vec![
                        VertexMaterial::new([0.035, 0.045, 0.05], 0.7, 0., false);
                        part.frame.positions.len()
                    ]
                };
                self.renderer.update_materials(&part.mesh, &palette)?;
            }
        } else if mode != self.palette_channel.get() || regional_dirty {
            for part in &self.parts {
                if mode == MaterialChannel::AnatomyGrid {
                    let colors: Vec<_> = if part.rigid_rest.is_some() {
                        vec![
                            crate::human_visual::technical_region_material(&[0.; 11]);
                            part.frame.positions.len()
                        ]
                    } else {
                        part.verts
                            .iter()
                            .map(|v| crate::human_visual::technical_region_material(&v.soft))
                            .collect()
                    };
                    self.renderer.update_materials(&part.mesh, &colors)?;
                } else {
                    let palette = if self.regional_skin_detail_enabled && !self.source_pose {
                        part.regional_palette
                            .as_ref()
                            .unwrap_or(&part.original_palette)
                    } else {
                        &part.original_palette
                    };
                    // Separate opt-in optical layers composed after the existing
                    // per-vertex regional palette. No face/ear thickness is inferred.
                    let scattering = self.skin_scattering_profile_enabled && part.skin;
                    let fabric = self.directional_fabric_strength > 0. && part.fabric;
                    if scattering || fabric {
                        let optical: Vec<_> = palette
                            .iter()
                            .map(|&m| {
                                let m = if scattering {
                                    m.with_skin_scattering_profile(
                                        rabbit_render::SkinScatteringProfile::Body,
                                    )
                                } else {
                                    m
                                };
                                if fabric {
                                    m.with_directional_fabric(self.directional_fabric_strength)
                                } else {
                                    m
                                }
                            })
                            .collect();
                        self.renderer.update_materials(&part.mesh, &optical)?;
                    } else {
                        self.renderer.update_materials(&part.mesh, palette)?;
                    }
                }
            }
        }
        self.palette_channel.set(mode);
        let mut views: Vec<_> = self.parts.iter().map(|p| (&p.mesh, &p.frame)).collect();
        views.extend_from_slice(extra);
        if self.motion == BodyMotion::BarbellSquat && !self.source_pose {
            if let Some(b) = &self.squat_bar {
                if b.active {
                    views.push((&b.mesh, &b.frame));
                }
            }
        }
        let ground = self
            .floor
            .as_ref()
            .filter(|_| self.floor_visible && matches!(opt.channel, MaterialChannel::Lit))
            .map(|floor| (&floor.mesh, &floor.frame));
        self.renderer.draw_surfaces_placed(
            &views,
            ground,
            self.scene_placement,
            camera,
            Dielectric {
                skin_diffusion: self.skin_diffusion && mode == MaterialChannel::Lit,
                ..Dielectric::default()
            },
            opt,
        )
    }
    /// Actual current exterior displacement from bone-only pose, grouped by
    /// each vertex's dominant tissue weight. No inferred motion from pixels.
    pub fn surface_tissue_telemetry(&self) -> Value {
        let mut count = [0usize; 11];
        let mut sum = [0.0f64; 11];
        let mut sq = [0.0f64; 11];
        let mut max = [0.0f32; 11];
        let mut weight = [0.0f32; 11];
        for p in &self.parts {
            for (v, &d) in p.verts.iter().zip(&p.transfer_m) {
                let Some((i, &w)) = v.soft.iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1))
                else {
                    continue;
                };
                if w < 0.25 {
                    continue;
                }
                count[i] += 1;
                sum[i] += f64::from(d);
                sq[i] += f64::from(d) * f64::from(d);
                max[i] = max[i].max(d);
                weight[i] = weight[i].max(w);
            }
        }
        let metrics = self.rig.dynamics().body_metrics();
        json!(std::array::from_fn::<_, 11, _>(|i| {
            let z = rabbit_body::TISSUE_ZONES[i];
            let denom = count[i].max(1) as f64;
            json!({"zone":format!("{z:?}"),"visible_vertex_count":count[i],"max_transfer_weight":weight[i],
                "visible_mean_transfer_m":sum[i]/denom,"visible_rms_transfer_m":(sq[i]/denom).sqrt(),"visible_max_transfer_m":max[i],
                "solver_displacement_m":metrics.tissues[i].displacement_m,
                "solver_anchor_world_m":self.rig.dynamics().zone_anchor(z)})
        }))
    }
    pub fn info(&self) -> Value {
        json!({"source_triangles":self.source_triangles,"render_triangles":self.rendered_triangles,"vertices":self.vertices,"primitives":self.parts.len(),
       "skin_scattering_profile":{"available":self.skin_scattering_profile_available(),"enabled":self.skin_scattering_profile_enabled(),"profile":"Body","skin_diffusion_master":self.skin_diffusion},"directional_fabric":{"available":self.directional_fabric_available(),"strength":self.directional_fabric_strength(),"model":"artistic UV-aligned orientation, not measured textile fiber direction"},"source_rig":self.source_rig_info(),"barbell_squat":self.squat_info(),"pose_correctives":self.pose_correctives_info(),"regional_skin_detail":{"available":self.regional_skin_detail_available(),"enabled":self.regional_skin_detail_enabled,"active":self.regional_skin_detail_enabled&&!self.source_pose},"cloth":self.cloth_info(),"render_tissue_transfer_max_m":self.max_transfer_m,"surface_tissue_telemetry":self.surface_tissue_telemetry(),"neutral_derivative":self.neutral_derivative,"asset_kind":if self.local_sample {"LocalSample-v1 local authorized clothed export"} else if self.neutral_derivative {"LocalAsset-aligned CC0 neutral surrogate with safe source head/hands/eyes"} else {"original local LocalAsset visible clothed topology"},"source_pose":self.source_pose,"procedural_hair":self.procedural_hair,"hair_groom":self.hair_stats,"hair_dynamics_enabled":self.hair_dynamics,"hair_dynamics":if self.hair_dynamics {self.hair_motion.as_ref().map(HairMotion::info).unwrap_or(Value::Null)} else {Value::Null},"cpu_body":crate::full::metrics(&self.rig),"adapter":self.renderer.adapter().name,"backend":format!("{:?}",self.renderer.adapter().backend)})
    }
}
fn transfer_color(m: f32) -> VertexMaterial {
    let x = (m / 0.020).clamp(0., 1.);
    let a = Vec3::new(0.015, 0.12, 0.36);
    let b = Vec3::new(0.93, 0.46, 0.025);
    let c = Vec3::new(0.8, 0.025, 0.01);
    let color = if x < 0.5 {
        a.lerp(b, x * 2.)
    } else {
        b.lerp(c, x * 2. - 1.)
    };
    VertexMaterial::new(color.to_array(), 0.74, 0., false)
}
#[cfg(test)]
mod retarget_tests {
    use super::*;
    #[test]
    fn cached_affine_and_sparse_masks_match_scalar_formula() {
        let bones: [Bone; 16] = std::array::from_fn(|i| {
            let f = i as f32;
            Bone {
                a: 0,
                b: 1,
                o: Vec3::new(f * 0.015, 0.5 + f * 0.045, 0.1 - f * 0.007),
                d: Vec3::new((f * 0.4).cos(), 0.74, (f * 0.4).sin()).normalize(),
                len: 0.22 + f * 0.01,
            }
        });
        let transforms: [Transform; 16] = std::array::from_fn(|i| {
            let f = i as f32;
            Transform {
                o: Vec3::new(-f * 0.019, 0.65 + f * 0.04, f * 0.013),
                q: Quat::from_axis_angle(
                    Vec3::new(0.6, 0.3, (f * 0.2).sin()).normalize(),
                    0.31 * f - 1.6,
                ),
                s: 0.4 + 2. * f / 15.,
            }
        });
        let cache: [_; 16] = std::array::from_fn(|i| cached_transform(bones[i], transforms[i]));
        let tissue: [Vec3; 11] =
            std::array::from_fn(|i| Vec3::new(i as f32 * 0.0005, -0.003, 0.002));
        let sparse = tissue.map(Vec3A::from);
        for i in 0..512 {
            let f = i as f32;
            let ids = [i % 16, (i / 3) % 16, (i / 7) % 16, i % 16];
            let w = match i % 4 {
                0 => [1., 0., 0., 0.],
                1 => [0.5, 0.5, 0., 0.],
                2 => [0.2, 0.3, 0.5, 0.],
                _ => [0.25, 0.25, 0.25, 0.25],
            };
            let mut s = [0.; 11];
            s[i % 11] = 0.31;
            s[(i + 2) % 11] = 0.27;
            let p = Vec3::new(
                (f * 0.1).sin() * 0.45,
                0.15 + (f * 0.07).cos().abs() * 1.5,
                (f * 0.06).sin() * 0.2,
            );
            let n = Vec3::new((f * 0.13).sin(), 0.77, (f * 0.11).cos()).normalize();
            let v = Vertex::new(p, n, ids, w, s);
            let (a, an, at) = skin_reference(&v, &bones, &transforms, &tissue);
            let (b, bn, bt) = skin_cached(&v, &cache, &sparse);
            assert!(Vec3::from_array(a).distance(Vec3::from_array(b)) < 0.000005);
            assert!(Vec3::from_array(an).distance(Vec3::from_array(bn)) < 0.00001);
            assert!((at - bt).abs() < 0.000001);
        }
    }
    /// Actual local clothed mesh lifecycle, deliberately separate from public CI.
    #[test]
    #[ignore = "requires authorized local LocalSample packet and offscreen GPU"]
    fn actual_local_sample_cloth_reset_and_off_render_match() {
        let mut scene = LocalLocalAsset::new_local_sample(320, 480, Detail::Far).unwrap();
        scene.set_cloth_enabled(false).unwrap();
        assert_eq!(scene.cloth_info()["steps"], 0);
        assert_eq!(scene.cloth_info()["metrics_valid"], false);
        scene.set_cloth_enabled(true).unwrap();
        assert_eq!(scene.cloth_info()["steps"], 0);
        assert_eq!(scene.cloth_info()["metrics_valid"], false);
        scene.motion = BodyMotion::Walk;
        for _ in 0..120 {
            scene.tick().unwrap();
        }
        scene.update_pose().unwrap();
        let live = scene.cloth_info();
        assert_eq!(live["steps"], 120);
        assert_eq!(live["metrics_valid"], true);
        assert_eq!(live["fine_metrics_valid"], true);
        assert_eq!(live["constraint_counts_valid"], true);
        assert_eq!(live["metrics_time_s"], live["fine_metrics_time_s"]);
        assert!(live["active_contacts"].as_u64().unwrap() > 0);
        assert!(live["rms_edge_strain"].as_f64().unwrap() > 0.);
        // A paused repeated visual update may not execute another solver step.
        scene.update_pose().unwrap();
        assert_eq!(scene.cloth_info()["steps"], live["steps"]);
        assert_eq!(
            scene.cloth_info()["active_contacts"],
            live["active_contacts"]
        );
        eprintln!(
            "actual live steps={} contacts={} rms={}",
            live["steps"], live["active_contacts"], live["rms_edge_strain"]
        );
        scene.set_cloth_enabled(false).unwrap();
        let off = scene.cloth_info();
        eprintln!(
            "actual OFF steps={} contacts={} rms={}",
            off["steps"], off["active_contacts"], off["rms_edge_strain"]
        );
        assert_eq!(off["steps"], 0);
        assert_eq!(off["active_contacts"], 0);
        assert_eq!(off["rms_edge_strain"], 0.);
        assert_eq!(off["metrics_valid"], false);
        assert_eq!(off["fine_metrics_valid"], false);
        assert_eq!(off["step_ms"], 0.);
        assert_eq!(off["render_apply_ms"], 0.);
        assert_eq!(off["episode_peak_strain"], 0.);
        assert_eq!(off["edge_constraints"], live["edge_constraints"]);
        assert_eq!(off["constraint_counts_valid"], true);
        let cam = camera(0.35, 1., false);
        scene.draw(cam, RenderOptions::default()).unwrap();
        let off_pixels = scene.renderer.capture().unwrap().rgba;
        let mut pure_off = LocalLocalAsset::new_local_sample(320, 480, Detail::Far).unwrap();
        pure_off.set_cloth_enabled(false).unwrap();
        pure_off.motion = BodyMotion::Walk;
        for _ in 0..120 {
            pure_off.tick().unwrap();
        }
        pure_off.update_pose().unwrap();
        pure_off.draw(cam, RenderOptions::default()).unwrap();
        assert_eq!(off_pixels, pure_off.renderer.capture().unwrap().rgba);
        drop(pure_off);
        // Re-enable while already retargeted and paused: targets and visual
        // may initialize, but no old or fake completed step is published.
        let previous_time = scene.rig.body_metrics().time_s;
        scene.set_cloth_enabled(true).unwrap();
        let pending = scene.cloth_info();
        assert_eq!(pending["initialized"], true);
        assert_eq!(pending["metrics_valid"], false);
        assert_eq!(pending["fine_metrics_valid"], false);
        assert_eq!(pending["steps"], 0);
        assert_eq!(pending["render_apply_ms"], 0.);
        assert_eq!(scene.rig.body_metrics().time_s, previous_time);
        scene.set_cloth_enabled(false).unwrap();
        scene.reset_source_pose();
        assert_eq!(scene.cloth_info()["steps"], 0);
        scene.set_cloth_enabled(true).unwrap();
        assert_eq!(scene.cloth_info()["steps"], 0);
        scene.tick().unwrap();
        scene.update_pose().unwrap();
        let fresh = scene.cloth_info();
        assert_eq!(fresh["steps"], 1);
        assert_eq!(fresh["metrics_valid"], true);
        assert_eq!(fresh["fine_metrics_valid"], true);
        assert!(fresh["episode_id"].as_u64().unwrap() > live["episode_id"].as_u64().unwrap());
        eprintln!(
            "actual new episode={} steps={} contacts={} off_pixels_exact=true",
            fresh["episode_id"], fresh["steps"], fresh["active_contacts"]
        );
    }
    #[test]
    #[ignore = "requires authorized local LocalSample skin, garment and GPU"]
    fn actual_local_correctives_source_and_off_identity_with_cloth() {
        let mut l = LocalLocalAsset::new_local_sample(650, 650, Detail::Far).unwrap();
        l.set_cloth_enabled(false).unwrap();
        assert!(l.pose_correctives_available());
        assert!(l.regional_skin_detail_available());
        let cam = camera(0.35, 1., false);
        let opt = RenderOptions::default();
        l.draw(cam, opt).unwrap();
        let source = l.renderer.capture().unwrap().rgba;
        l.set_pose_correctives_enabled(true).unwrap();
        l.set_regional_skin_detail_enabled(true).unwrap();
        l.draw(cam, opt).unwrap();
        assert!(
            l.renderer.capture().unwrap().rgba == source,
            "source pose must remain exact"
        );
        assert_eq!(l.pose_correctives_info()["affected_vertices"], 0);
        l.set_regional_skin_detail_enabled(false).unwrap();
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../artifacts/skin-correctives-lab");
        std::fs::create_dir_all(&root).unwrap();
        let model = crate::model_binding::local_sample_model().unwrap();
        let rest = model.source_joints_m();
        let mut best = (
            0f64,
            BodyMotion::Jump,
            23usize,
            rabbit_body::Joint::LeftKnee,
        );
        for motion in [BodyMotion::Walk, BodyMotion::Jump] {
            let mut r = model
                .rig(Detail::Far, rabbit_body::BodyEquipment::Baseline)
                .unwrap();
            let (mut peaks, mut ticks) = ([0f64; 4], [0usize; 4]);
            for tick in 1..=120 {
                r.advance(1. / 120., motion).unwrap();
                for (i, b) in rabbit_body::joint_bend_correctives(rest, r.joints())
                    .unwrap()
                    .iter()
                    .enumerate()
                {
                    if b.weight > peaks[i] {
                        peaks[i] = b.weight;
                        ticks[i] = tick;
                        if b.weight > best.0 {
                            best = (b.weight, motion, tick, b.joint);
                        }
                    }
                }
            }
            eprintln!(
                "ACTUAL_LOCAL_SAMPLE_RUNTIME_SCAN {motion:?} peaks={peaks:?} ticks={ticks:?}"
            );
        }
        let (weight, motion, ticks, joint) = best;
        l.motion = motion;
        for _ in 0..ticks {
            l.tick().unwrap();
        }
        l.update_pose().unwrap();
        let target = Vec3::from_array(l.rig.joints()[joint as usize]);
        let pelvis = Vec3::from_array(l.rig.joints()[rabbit_body::Joint::Pelvis as usize]);
        let outward = (target.x - pelvis.x).signum();
        let close = Camera {
            eye: (target + Vec3::new(outward, 0.12, 0.7) * 3.).to_array(),
            target: target.to_array(),
            up: [0., 1., 0.],
            vertical_span_m: 0.48,
            near_m: 0.01,
            far_m: 9.,
        };
        let time = l.rig.body_metrics().time_s;
        let info = l.pose_correctives_info();
        eprintln!("ACTUAL_LOCAL_SAMPLE_GPU strongest {joint:?} {motion:?} tick={ticks} weight={weight} info={info}");
        if weight > 0. {
            assert!(info["max_displacement_m"].as_f64().unwrap() > 0.);
        } else {
            assert_eq!(info["affected_vertices"], 0);
        }
        l.set_pose_correctives_enabled(false).unwrap();
        let off_frames: Vec<_> = l.parts.iter().map(|p| p.frame.clone()).collect();
        l.draw(cam, opt).unwrap();
        let off = l.renderer.capture().unwrap().rgba;
        l.draw(close, opt).unwrap();
        let off_close = l.renderer.capture().unwrap();
        off_close
            .save_png(root.join("local_sample-joint-off.png"))
            .unwrap();
        l.set_pose_correctives_enabled(true).unwrap();
        assert_eq!(l.rig.body_metrics().time_s, time);
        assert_eq!(
            l.parts
                .iter()
                .zip(&off_frames)
                .any(|(a, b)| a.frame.positions != b.positions),
            weight > 0.
        );
        l.draw(close, opt).unwrap();
        let geo = l.renderer.capture().unwrap();
        geo.save_png(root.join("local_sample-joint-corrective.png"))
            .unwrap();
        let normal = RenderOptions {
            channel: rabbit_render::MaterialChannel::WorldNormal,
            ..opt
        };
        l.draw(close, normal).unwrap();
        let normal_off = l.renderer.capture().unwrap();
        normal_off
            .save_png(root.join("local_sample-joint-normal-off.png"))
            .unwrap();
        assert!(l.parts.iter().all(|p| p
            .frame
            .normals
            .iter()
            .all(|n| Vec3::from_array(*n).is_finite())));
        l.set_regional_skin_detail_enabled(true).unwrap();
        l.draw(close, opt).unwrap();
        let regional = l.renderer.capture().unwrap();
        regional
            .save_png(root.join("local_sample-joint-regional.png"))
            .unwrap();
        l.draw(close, normal).unwrap();
        let normal_on = l.renderer.capture().unwrap();
        normal_on
            .save_png(root.join("local_sample-joint-normal-on.png"))
            .unwrap();
        let different = |a: &[u8], b: &[u8]| {
            a.chunks_exact(4)
                .zip(b.chunks_exact(4))
                .filter(|(x, y)| x != y)
                .count()
        };
        eprintln!(
            "ACTUAL_LOCAL_SAMPLE_AB pixels geometry={} regional={} world_normal={} regional_info={}",
            different(&off_close.rgba, &geo.rgba),
            different(&geo.rgba, &regional.rgba),
            different(&normal_off.rgba, &normal_on.rgba),
            l.regional_skin_detail_enabled()
        );
        l.draw(cam, opt).unwrap();
        let enabled = l.renderer.capture().unwrap().rgba;
        assert!(
            enabled != off,
            "regional or geometric effect must be visible"
        );
        l.set_pose_correctives_enabled(false).unwrap();
        l.set_regional_skin_detail_enabled(false).unwrap();
        for (a, b) in l.parts.iter().zip(&off_frames) {
            assert_eq!(a.frame.positions, b.positions);
            assert_eq!(a.frame.normals, b.normals);
        }
        l.draw(cam, opt).unwrap();
        assert!(
            l.renderer.capture().unwrap().rgba == off,
            "OFF restore must match"
        );
        l.set_pose_correctives_enabled(true).unwrap();
        l.set_cloth_enabled(true).unwrap();
        for _ in 0..8 {
            l.tick().unwrap();
        }
        l.update_pose().unwrap();
        assert_eq!(l.cloth_info()["metrics_valid"], true);
        assert_eq!(l.cloth_info()["fine_metrics_valid"], true);
        assert_eq!(l.cloth_info()["steps"], 8);
        eprintln!("local actual corrected cloth {}", l.cloth_info());
        l.reset_source_pose();
        l.draw(cam, opt).unwrap();
        assert!(
            l.renderer.capture().unwrap().rgba == source,
            "source reset must match"
        );
    }
}
fn pjson_cutoff(m: &Value, i: usize) -> Value {
    m["parts"][i]["alpha_cutoff"].clone()
}
pub fn camera(yaw: f32, zoom: f32, head: bool) -> Camera {
    let (s, c) = yaw.sin_cos();
    let y = if head { 1.585 } else { 0.86 };
    let z = if head { 0.03 } else { 0.05 };
    Camera {
        eye: [s * 3.0, y + if head { 0.03 } else { 0.18 }, z + c * 3.0],
        target: [0., y, z],
        up: [0., 1., 0.],
        vertical_span_m: if head { 0.30 / zoom } else { 1.98 / zoom },
        near_m: 0.01,
        far_m: 9.,
    }
}
#[derive(Clone, Copy)]
enum Pose {
    Source,
    Stand,
    Walk,
    Jump,
    Squat,
}
impl Pose {
    fn motion(self) -> BodyMotion {
        match self {
            Self::Source | Self::Stand => BodyMotion::Stand,
            Self::Walk => BodyMotion::Walk,
            Self::Jump => BodyMotion::Jump,
            Self::Squat => BodyMotion::BarbellSquat,
        }
    }
}
pub fn cli(mode: &str, mut args: impl Iterator<Item = String>) -> RenderResult<()> {
    if matches!(mode, "local_asset-full-mcp" | "local_sample-full-mcp") {
        if args.next().is_some() {
            return Err("local_asset-full-mcp takes no flags".into());
        }
        return if mode == "local_sample-full-mcp" {
            crate::mcp::serve_local_sample(std::io::stdin().lock(), std::io::stdout().lock())
        } else {
            crate::mcp::serve_local_asset(std::io::stdin().lock(), std::io::stdout().lock())
        };
    }
    if matches!(
        mode,
        "local_asset-full-hair-check"
            | "local_asset-full-hair-motion-check"
            | "local_sample-full-hair-check"
    ) {
        let mut detail = Detail::Close;
        let mut out = PathBuf::from("artifacts/hair-validation");
        while let Some(k) = args.next() {
            let v = args.next().ok_or("missing hair-check flag value")?;
            match k.as_str() {
                "--detail" => {
                    detail = match v.as_str() {
                        "far" => Detail::Far,
                        "close" => Detail::Close,
                        _ => return Err("detail: close|far".into()),
                    }
                }
                "--out" => out = PathBuf::from(v),
                _ => return Err("unexpected hair-check flag".into()),
            }
        }
        println!(
            "{}",
            serde_json::to_string_pretty(&if mode == "local_asset-full-hair-motion-check" {
                hair_motion_check(detail, &out)?
            } else if mode == "local_sample-full-hair-check" {
                hair_check_kind(detail, &out, true)?
            } else {
                hair_check(detail, &out)?
            })?
        );
        return Ok(());
    }
    if matches!(
        mode,
        "local_asset-full-retarget-check" | "local_asset-neutral-retarget-check"
    ) {
        let mut detail = Detail::Close;
        let mut frames = 60;
        let mut with_hair = false;
        let mut motion = BodyMotion::Walk;
        let mut accel = [0., 0., 8.];
        while let Some(k) = args.next() {
            if k == "--hair" {
                with_hair = true;
                continue;
            }
            let v = args.next().ok_or("missing retarget-check flag value")?;
            match k.as_str() {
                "--detail" => {
                    detail = match v.as_str() {
                        "far" => Detail::Far,
                        "close" => Detail::Close,
                        _ => return Err("detail: close|far".into()),
                    }
                }
                "--frames" => frames = v.parse::<u32>()?,
                "--motion" => {
                    motion = match v.as_str() {
                        "stand" => BodyMotion::Stand,
                        "walk" => BodyMotion::Walk,
                        "jump" => BodyMotion::Jump,
                        _ => return Err("motion: stand|walk|jump".into()),
                    }
                }
                "--accel" => {
                    let a = v
                        .split(',')
                        .map(str::parse::<f64>)
                        .collect::<Result<Vec<_>, _>>()?;
                    if a.len() != 3 {
                        return Err("accel x,y,z".into());
                    }
                    accel.copy_from_slice(&a);
                }
                _ => return Err("unexpected retarget-check flag".into()),
            }
        }
        let mut l = if mode == "local_asset-neutral-retarget-check" {
            LocalLocalAsset::new_neutral(64, 64, detail)?
        } else {
            LocalLocalAsset::new(64, 64, detail)?
        };
        l.motion = motion;
        l.rig.set_base_acceleration_m_s2(accel)?;
        if with_hair {
            l.set_procedural_hair(true)?;
        }
        println!(
            "{}",
            serde_json::to_string_pretty(&l.verify_retarget(frames)?)?
        );
        return Ok(());
    }
    let neutral = matches!(
        mode,
        "local_asset-neutral-capture" | "local_asset-neutral-bench"
    );
    let local_sample = matches!(
        mode,
        "local_sample-full-capture" | "local_sample-full-bench"
    );
    if !(neutral
        || local_sample
        || matches!(mode, "local_asset-full-capture" | "local_asset-full-bench"))
    {
        return Err("local_asset-full-capture|local_asset-full-bench|local_asset-full-mcp|local_asset-neutral-capture|local_asset-neutral-bench".into());
    }
    let (mut width, mut height) = (900, 1000);
    let (mut pose, mut seconds, mut yaw) = (Pose::Source, 1.0, 12.0f32);
    let mut out = if local_sample {
        PathBuf::from("artifacts/disabled-local-sample-local/full.png")
    } else {
        PathBuf::from("artifacts/disabled-local-asset-local/full.png")
    };
    let mut opts = RenderOptions::default();
    let mut detail = Detail::Close;
    let mut head = false;
    let mut hair_view = false;
    let mut garment = false;
    let mut collar = false;
    let mut legacy_skin_mask = false;
    let mut no_cloth = false;
    let mut waist = false;
    let mut floor = false;
    let mut calf = false;
    let mut anchors = false;
    let mut body_shape = BodyShape::default();
    let mut frames = 120;
    let mut accel = [0.; 3];
    let mut hair = false;
    let mut hair_dynamics = false;
    let mut sss = true;
    let mut pose_correctives = false;
    let mut regional_skin = false;
    let mut skin_scattering_profile = false;
    let mut directional_fabric_strength = 0f32;
    while let Some(k) = args.next() {
        if k == "--pose-correctives" {
            pose_correctives = true;
            continue;
        }
        if k == "--skin-scattering-profile" {
            skin_scattering_profile = true;
            continue;
        }
        if k == "--regional-skin-detail" {
            regional_skin = true;
            continue;
        }
        if k == "--hair-dynamics" {
            hair = true;
            hair_dynamics = true;
            continue;
        }
        if k == "--hair" {
            hair = true;
            continue;
        }
        if k == "--no-sss" {
            sss = false;
            continue;
        }
        if k == "--waist" {
            waist = true;
            continue;
        }
        if k == "--anchors" {
            anchors = true;
            continue;
        }
        if k == "--calf" {
            calf = true;
            continue;
        }
        if k == "--floor" {
            floor = true;
            continue;
        }
        if k == "--collar" {
            collar = true;
            continue;
        }
        if k == "--no-cloth" {
            no_cloth = true;
            continue;
        }
        if k == "--legacy-skin-mask" {
            legacy_skin_mask = true;
            continue;
        }
        if k == "--garment" {
            garment = true;
            continue;
        }
        if k == "--hair-view" {
            hair_view = true;
            continue;
        }
        if k == "--head" {
            head = true;
            continue;
        }
        if k == "--no-shadows" {
            opts.shadows = false;
            continue;
        }
        if k == "--no-micro-normal" {
            opts.micro_normal = false;
            continue;
        }
        let v = args.next().ok_or("missing flag value")?;
        match k.as_str() {
            "--waist-scale" => body_shape.waist_scale = v.parse()?,
            "--hip-scale" => body_shape.hip_scale = v.parse()?,
            "--chest-scale" => body_shape.chest_scale = v.parse()?,
            "--glute-scale" => body_shape.glute_scale = v.parse()?,
            "--width" => width = v.parse()?,
            "--height" => height = v.parse()?,
            "--time" => seconds = v.parse::<f64>()?,
            "--yaw" => yaw = v.parse()?,
            "--out" => out = PathBuf::from(v),
            "--pose" => {
                pose = match v.as_str() {
                    "source" => Pose::Source,
                    "stand" => Pose::Stand,
                    "walk" => Pose::Walk,
                    "jump" => Pose::Jump,
                    "squat" | "barbell-squat" => Pose::Squat,
                    _ => return Err("pose: source|stand|walk|jump".into()),
                }
            }
            "--detail" => {
                detail = match v.as_str() {
                    "close" => Detail::Close,
                    "far" => Detail::Far,
                    _ => return Err("detail: close|far".into()),
                }
            }
            "--frames" => frames = v.parse::<u32>()?,
            "--accel" => {
                let a = v
                    .split(',')
                    .map(str::parse::<f64>)
                    .collect::<Result<Vec<_>, _>>()?;
                if a.len() != 3 {
                    return Err("accel x,y,z in m/s²".into());
                }
                accel.copy_from_slice(&a);
            }
            "--directional-fabric-strength" => directional_fabric_strength = v.parse()?,
            "--wetness" => opts.wet.load = v.parse()?,
            "--wet-time" => opts.wet.elapsed_s = v.parse()?,
            "--wet-spot" => {
                let spot = v
                    .split(',')
                    .map(str::parse::<f32>)
                    .collect::<Result<Vec<_>, _>>()?;
                opts.wet.spot = spot
                    .try_into()
                    .map_err(|_| "wet-spot requires x,y,z,r (metres)")?;
            }
            "--wet-half-life" => opts.wet.half_life_s = v.parse()?,
            "--wet-absorbency" => opts.wet.absorbency = v.parse()?,
            "--film-roughness" => opts.wet.film_roughness = v.parse()?,
            "--graphics" => {
                opts.display.studio_ibl = match v.as_str() {
                    "studio" => true,
                    "legacy" => false,
                    _ => return Err("graphics: studio|legacy".into()),
                };
            }
            "--exposure" => opts.display.exposure_ev = v.parse()?,
            "--studio" => opts.studio = crate::material_lab::studio(&v)?,
            "--channel" => opts.channel = crate::material_lab::channel(&v)?,
            _ => return Err("unexpected local LocalAsset flag".into()),
        }
    }
    opts.wet.uniform()?;
    if !seconds.is_finite()
        || !(0.0..=5.).contains(&seconds)
        || !yaw.is_finite()
        || yaw.abs() > 360.
        || !(1..=600).contains(&frames)
    {
        return Err("bounded time, yaw and frame count required".into());
    }
    if legacy_skin_mask && !local_sample {
        return Err("legacy skin mask only exists for LocalSample".into());
    }
    let mut l = if local_sample {
        if legacy_skin_mask {
            LocalLocalAsset::new_local_sample_legacy(width, height, detail)?
        } else {
            LocalLocalAsset::new_local_sample(width, height, detail)?
        }
    } else if neutral {
        LocalLocalAsset::new_neutral(width, height, detail)?
    } else {
        LocalLocalAsset::new(width, height, detail)?
    };
    if anchors {
        let attachments = rabbit_body::TissueAttachments::for_profile(l.rig.anatomy());
        l.rig.set_tissue_attachments(Some(attachments))?;
    }
    l.set_body_shape(body_shape)?;
    if pose_correctives {
        l.set_pose_correctives_enabled(true)?;
    }
    if regional_skin {
        l.set_regional_skin_detail_enabled(true)?;
    }
    l.set_skin_scattering_profile_enabled(skin_scattering_profile)?;
    l.set_directional_fabric_strength(directional_fabric_strength)?;
    if no_cloth {
        l.set_cloth_enabled(false)?;
    }
    l.set_floor_visible(floor)?;
    l.motion = pose.motion();
    l.skin_diffusion = sss;
    l.rig.set_base_acceleration_m_s2(accel)?;
    if hair {
        l.add_procedural_hair()?;
    }
    l.set_hair_dynamics(hair_dynamics)?;
    if (garment as u8)
        + (head as u8)
        + (waist as u8)
        + (calf as u8)
        + (collar as u8)
        + (hair_view as u8)
        > 1
    {
        return Err("choose at most one framing: --garment, --waist, --head or --calf".into());
    }
    let mut cam = camera(yaw.to_radians(), 1., head);
    if hair_view {
        cam.target[1] = 1.39;
        cam.target[2] = 0.017;
        cam.eye[1] = 1.39;
        cam.vertical_span_m = 0.78;
    }
    if collar {
        cam.target[1] = 1.36;
        cam.eye[1] = 3.0;
        cam.vertical_span_m = 0.56;
    }
    if calf {
        cam.eye[0] += 0.09;
        cam.target[0] += 0.09;
        cam.eye[1] -= 0.56;
        cam.target[1] -= 0.56;
        cam.vertical_span_m = 0.32;
    }
    if waist {
        cam.eye[1] += 0.072;
        cam.target[1] += 0.072;
        cam.vertical_span_m = 0.46;
    }
    if garment {
        cam.eye[1] += 0.31;
        cam.target[1] += 0.31;
        cam.vertical_span_m = 0.76;
    }
    if matches!(pose, Pose::Squat) {
        l.prepare_barbell_squat()?;
    }
    if matches!(
        mode,
        "local_asset-full-capture" | "local_asset-neutral-capture" | "local_sample-full-capture"
    ) {
        if !matches!(pose, Pose::Source) {
            for _ in 0..(seconds * 120.).round() as usize {
                l.tick()?
            }
            l.update_pose()?;
        }
        l.draw(cam, opts)?;
        let img = l.renderer.capture()?;
        let coverage = img.covered_pixels();
        if coverage < 100 {
            return Err("blank local GLB image".into());
        }
        if let Some(dir) = out.parent().filter(|p| !p.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir)?
        }
        img.save_png(&out)?;
        println!(
            "{}",
            serde_json::to_string_pretty(
                &json!({"mode":if local_sample{"local_local_sample_capture"}else if neutral{"local_asset_neutral_surrogate_capture"}else{"local_local_asset_full_capture"},"pose":if matches!(pose,Pose::Source){"source bind pose"}else{"retargeted BodyRig pose"},"width":width,"height":height,"channel":format!("{:?}",opts.channel),"shadows":opts.shadows,"wet_load":opts.wet.load,"wet_seconds":opts.wet.elapsed_s,"covered_pixels":coverage,"output":out,"source_skin_verification":l.verify_source_skin(),"state":l.info()})
            )?
        );
    } else if matches!(
        mode,
        "local_asset-full-bench" | "local_asset-neutral-bench" | "local_sample-full-bench"
    ) {
        println!(
            "{}",
            serde_json::to_string_pretty(&bench_run(&mut l, cam, opts, frames, width, height)?)?
        );
    } else {
        return Err("mode: local_asset-full-capture|local_asset-full-bench".into());
    }
    Ok(())
}

/// Real in-instance toggle test. Exact source framebuffer restoration, actual
/// silhouette and tangent/visibility diagnostic; motion is rigid head attachment only.
pub fn hair_check(detail: Detail, out: &Path) -> RenderResult<Value> {
    hair_check_kind(detail, out, false)
}
fn hair_check_kind(detail: Detail, out: &Path, local_sample: bool) -> RenderResult<Value> {
    let mut l = if local_sample {
        LocalLocalAsset::new_local_sample(960, 960, detail)?
    } else {
        LocalLocalAsset::new(960, 960, detail)?
    };
    let c = camera(17_f32.to_radians(), 1., true);
    let opt = RenderOptions::default();
    std::fs::create_dir_all(out)?;
    let base = (l.vertices, l.rendered_triangles);
    l.draw(c, opt)?;
    let before = l.renderer.capture()?;
    before.save_png(out.join("head-hair-off.png"))?;
    l.set_procedural_hair(true)?;
    let stats = l.hair_stats.clone();
    if l.vertices <= base.0 || l.rendered_triangles <= base.1 || !l.source_pose {
        return Err("groom attachment did not preserve source pose".into());
    }
    l.draw(c, opt)?;
    let after = l.renderer.capture()?;
    after.save_png(out.join("head-hair-on.png"))?;
    l.draw(
        c,
        RenderOptions {
            channel: MaterialChannel::HairTangent,
            ..opt
        },
    )?;
    l.renderer
        .capture()?
        .save_png(out.join("hair-tangent.png"))?;
    l.draw(
        c,
        RenderOptions {
            channel: MaterialChannel::ShadowVisibility,
            ..opt
        },
    )?;
    l.renderer
        .capture()?
        .save_png(out.join("hair-shadow-visibility.png"))?;
    let rgb_changed = before
        .rgba
        .chunks_exact(4)
        .zip(after.rgba.chunks_exact(4))
        .filter(|(a, b)| a[..3] != b[..3])
        .count();
    if rgb_changed < 100 || after.covered_pixels() <= before.covered_pixels() {
        return Err("groom not visibly changing source silhouette".into());
    }
    l.set_procedural_hair(false)?;
    l.draw(c, opt)?;
    let restored = l.renderer.capture()?;
    if restored.rgba != before.rgba
        || (l.vertices, l.rendered_triangles) != base
        || !l.source_pose
        || l.procedural_hair
    {
        return Err("groom removal did not exactly restore source frame".into());
    }
    // Real head following in motion: compare identical root/card vertices at
    // different actual solver poses, not an independently animated strand solver.
    l.set_procedural_hair(true)?;
    l.motion = BodyMotion::Walk;
    for _ in 0..30 {
        l.tick()?;
    }
    l.update_pose()?;
    let first = l
        .parts
        .last()
        .ok_or("missing groom part")?
        .frame
        .positions
        .clone();
    let head_before = l.rig.joints()[4];
    for _ in 0..30 {
        l.tick()?;
    }
    l.update_pose()?;
    let last = l.parts.last().ok_or("missing groom part")?;
    let peak = first
        .iter()
        .zip(&last.frame.positions)
        .map(|(a, b)| Vec3::from_array(*a).distance(Vec3::from_array(*b)))
        .fold(0., f32::max);
    let head = Vec3::from_array(l.rig.joints()[4]).distance(Vec3::from_array(head_before));
    let time = l.rig.body_metrics().time_s;
    l.draw(c, opt)?;
    l.renderer
        .capture()?
        .save_png(out.join("hair-head-following.png"))?;
    l.set_procedural_hair(false)?;
    if l.rig.body_metrics().time_s != time
        || l.source_pose
        || (l.vertices, l.rendered_triangles) != base
    {
        return Err("dynamic groom removal changed solver state".into());
    }
    Ok(
        json!({"passed":true,"stats":stats,"source_pose_restore_exact_rgba":true,"base_vertices":base.0,"base_triangles":base.1,
        "head_coverage_without":before.covered_pixels(),"head_coverage_with":after.covered_pixels(),"changed_rgb_pixels":rgb_changed,
        "rigid_attachment_peak_displacement_m":peak,"head_joint_displacement_m":head,
        "independent_hair_solver":false,"pose_state_preserved_on_dynamic_remove":true,"output_directory":out}),
    )
}

/// Fixed head, same source body/camera/light. An explicitly commanded non-inertial
/// base pulse acts on actual persistent guide particles; only the hair mesh changes.
/// Reference is a settled gravity-only state, not the authored rigid curve.
pub fn hair_motion_check(detail: Detail, out: &Path) -> RenderResult<Value> {
    let mut l = LocalLocalAsset::new(960, 960, detail)?;
    let c = camera(0.35, 1., true);
    let opt = RenderOptions::default();
    std::fs::create_dir_all(out)?;
    l.set_procedural_hair(true)?;
    l.draw(c, opt)?;
    let rigid = l.renderer.capture()?;
    rigid.save_png(out.join("hair-rigid.png"))?;
    l.set_hair_dynamics(true)?;
    let mut timings = Vec::new();
    let mut max_length = 0f64;
    let mut max_relative = 0f64;
    let mut worst_relative = Value::Null;
    let mut max_root = 0f64;
    let mut max_penetration = 0f64;
    let mut max_speed = 0f64;
    let mut contacts = 0u64;
    let mut peak_tip = 0f64;
    let mut time = 0f64;
    let mut step = |scene: &mut LocalLocalAsset, accel: Vec3A| -> RenderResult<()> {
        time += 1. / 120.;
        let motion = scene.hair_motion.as_mut().ok_or("missing motion solver")?;
        let start = Instant::now();
        motion.step(HeadPose::IDENTITY, time, accel);
        timings.push(crate::lab::ms(start.elapsed()));
        let m = motion.info();
        let val = |key| m[key].as_f64().unwrap_or(f64::INFINITY);
        max_length = max_length.max(val("max_segment_length_error_m"));
        if val("max_segment_length_relative_error") > max_relative {
            max_relative = val("max_segment_length_relative_error");
            worst_relative = m.clone();
        }
        max_root = max_root.max(val("max_root_error_m"));
        max_penetration = max_penetration.max(val("max_collision_penetration_m"));
        max_speed = max_speed.max(val("max_speed_m_s"));
        peak_tip = peak_tip.max(val("max_tip_lag_m"));
        contacts += m["collision_projections_last_step"].as_u64().unwrap_or(0);
        Ok(())
    };
    let rebuild = |scene: &mut LocalLocalAsset| -> RenderResult<Vec<[f32; 3]>> {
        let part = scene.parts.last_mut().ok_or("missing groom part")?;
        let motion = scene.hair_motion.as_ref().ok_or("missing motion solver")?;
        motion.deform(
            part.rigid_rest.as_ref().ok_or("missing rigid rest")?,
            &mut part.frame,
            HeadPose::IDENTITY,
        );
        if part
            .frame
            .positions
            .iter()
            .any(|p| p.iter().any(|x| !x.is_finite()))
            || part
                .frame
                .normals
                .iter()
                .any(|n| (Vec3A::from_array(*n).length() - 1.).abs() > 0.0001)
        {
            return Err("invalid hair follower position/normal".into());
        }
        Ok(part.frame.positions.clone())
    };
    for _ in 0..180 {
        step(&mut l, Vec3A::ZERO)?;
    }
    let rest_vertices = rebuild(&mut l)?;
    let settled = l.hair_motion.as_ref().unwrap().info();
    l.draw(c, opt)?;
    let rest = l.renderer.capture()?;
    rest.save_png(out.join("hair-settled.png"))?;
    // 0.20 s pulse, 28 m/s^2 along world +X, no joint motion.
    for _ in 0..24 {
        step(&mut l, Vec3A::X * 28.)?;
    }
    let pulse_vertices = rebuild(&mut l)?;
    let pulse_info = l.hair_motion.as_ref().unwrap().info();
    l.draw(c, opt)?;
    let pulse = l.renderer.capture()?;
    pulse.save_png(out.join("hair-pulse.png"))?;
    for _ in 0..240 {
        step(&mut l, Vec3A::ZERO)?;
    }
    let recovered_vertices = rebuild(&mut l)?;
    let recovered_info = l.hair_motion.as_ref().unwrap().info();
    l.draw(c, opt)?;
    l.renderer
        .capture()?
        .save_png(out.join("hair-recovered.png"))?;
    let delta = |a: &[[f32; 3]], b: &[[f32; 3]]| {
        a.iter()
            .zip(b)
            .map(|(x, y)| Vec3A::from_array(*x).distance(Vec3A::from_array(*y)))
            .fold(0., f32::max)
    };
    let pulse_delta = delta(&rest_vertices, &pulse_vertices);
    let recover_delta = delta(&rest_vertices, &recovered_vertices);
    let rgb_changed = rest
        .rgba
        .chunks_exact(4)
        .zip(pulse.rgba.chunks_exact(4))
        .filter(|(a, b)| a[..3] != b[..3])
        .count();
    l.set_hair_dynamics(false)?;
    l.draw(c, opt)?;
    let restored = l.renderer.capture()?;
    if restored.rgba != rigid.rgba
        || pulse_delta < 0.003
        || rgb_changed < 100
        || recover_delta > 0.001
        || max_root > 1e-6
        || max_relative > 0.02
        || max_length > 0.0002
        || recovered_info["mean_specific_kinetic_energy_m2_s2"]
            .as_f64()
            .unwrap_or(f64::INFINITY)
            > 0.0001
        || max_penetration > 0.00001
        || !max_speed.is_finite()
        || max_speed > 10.
    {
        return Err(format!("hair guide check failed: pulse {pulse_delta}, recover {recover_delta}, rgb {rgb_changed}, root {max_root}, absolute length {max_length}, relative {max_relative}, penetration {max_penetration}, speed {max_speed}, source exact {}, worst {worst_relative}",restored.rgba==rigid.rgba).into());
    }
    Ok(json!({
        "passed":true,"synthetic_fixed_source_head":true,"pulse_base_accel_m_s2":[28.,0.,0.],
        "pulse_duration_s":0.2,"settle_s":1.5,"recovery_s":2.,
        "same_camera_light_source_geometry":true,"rigid_mode_restore_exact_rgba":true,
        "max_follower_delta_pulse_vs_settled_m":pulse_delta,
        "max_follower_recovery_residual_m":recover_delta,"changed_rgb_pixels":rgb_changed,
        "max_guide_tip_lag_vs_rigid_m":peak_tip,
        "max_segment_length_error_m":max_length,"max_segment_relative_error":max_relative,
        "max_root_error_m":max_root,"max_head_proxy_penetration_m":max_penetration,
        "max_speed_m_s":max_speed,"total_collision_projections":contacts,
        "guide_step_cpu_ms":crate::lab::summary(timings),
        "settled":settled,"pulse":pulse_info,"recovered":recovered_info,"worst_length_step":worst_relative,"output_directory":out
    }))
}

pub fn bench_run(
    l: &mut LocalLocalAsset,
    cam: Camera,
    opts: RenderOptions,
    frames: u32,
    width: u32,
    height: u32,
) -> RenderResult<Value> {
    if !(1..=600).contains(&frames) {
        return Err("frames: integer 1..600".into());
    }
    let base_s = opts.wet.elapsed_s;
    let mut wet_frame = 0_u32;
    let mut next_opts = || {
        let mut frame = opts;
        frame.wet.elapsed_s = (base_s + wet_frame as f32 / 60.).min(86400.);
        wet_frame += 1;
        frame
    };
    for _ in 0..10 {
        l.tick()?;
        l.tick()?;
        l.update_pose()?;
        l.draw(cam, next_opts())?;
    }
    l.renderer.wait();
    let (mut sim, mut deform, mut total) = (vec![], vec![], vec![]);
    let (mut cloth_step, mut cloth_apply) = (vec![], vec![]);
    let start = Instant::now();
    for _ in 0..frames {
        let t = Instant::now();
        l.tick()?;
        let c1 = l.cloth_step_ms();
        l.tick()?;
        cloth_step.push(c1 + l.cloth_step_ms());
        let a = Instant::now();
        l.update_pose()?;
        cloth_apply.push(l.cloth_apply_ms());
        let b = Instant::now();
        l.draw(cam, next_opts())?;
        l.renderer.wait();
        let z = Instant::now();
        sim.push(crate::lab::ms(a - t));
        deform.push(crate::lab::ms(b - a));
        total.push(crate::lab::ms(z - t));
    }
    let elapsed = start.elapsed().as_secs_f64();
    let mut gpu = Vec::new();
    for _ in 0..frames.min(30) {
        l.tick()?;
        l.tick()?;
        l.update_pose()?;
        l.draw(cam, next_opts())?;
        if let Some(ms) = l.renderer.pass_ms()? {
            gpu.push(ms);
        }
    }
    let coverage = l.renderer.capture()?.covered_pixels();
    if coverage < 100 {
        return Err("blank retargeted local asset".into());
    }
    Ok(
        json!({"mode":if l.local_sample{"local_local_sample_dynamic_headless"}else if l.neutral_derivative{"local_asset_neutral_surrogate_headless"}else{"local_local_asset_dynamic_headless"},"shadows":opts.shadows,"channel":format!("{:?}",opts.channel),"gpu_timestamp_includes_shadow_depth":opts.key_shadows_enabled() && !(l.neutral_derivative && opts.channel==MaterialChannel::Lit),"frames":frames,"width":width,"height":height,"end_to_end_fps":frames as f64/elapsed,"end_to_end_ms":crate::lab::summary(total),"cpu_sim_ms":crate::lab::summary(sim),"cloth_step_per_frame_ms":crate::lab::summary(cloth_step),"cloth_render_apply_ms":crate::lab::summary(cloth_apply),"cpu_deform_ms":crate::lab::summary(deform),"gpu_surface_and_diffusion_pass_ms":crate::lab::summary(gpu),"wet_load":opts.wet.load,"wet_start_seconds":opts.wet.elapsed_s,"includes_image_readback":false,"includes_present":false,"covered_pixels":coverage,"state":l.info()}),
    )
}
pub struct LocalSession {
    p: crate::full::FullParams,
    local_sample: bool,
    r: BodyRig,
    hair: bool,
    hair_dynamics: bool,
    regional_skin_detail: bool,
    wet: rabbit_render::WetSurface,
    last: Value,
}
impl LocalSession {
    pub fn new() -> RenderResult<Self> {
        Self::new_kind(false)
    }
    pub fn new_local_sample() -> RenderResult<Self> {
        Self::new_kind(true)
    }
    fn new_kind(local_sample: bool) -> RenderResult<Self> {
        let p = crate::full::FullParams {
            detail: Detail::Far,
            ..crate::full::FullParams::default()
        };
        let binding = if local_sample {
            crate::model_binding::local_sample_model()?
        } else {
            crate::model_binding::local_asset_model()?
        };
        let r = binding.rig(p.detail, BodyEquipment::Baseline)?;
        Ok(Self {
            r,
            p,
            local_sample,
            hair: false,
            hair_dynamics: false,
            regional_skin_detail: false,
            wet: Default::default(),
            last: Value::Null,
        })
    }
    fn params(&self) -> Value {
        let mut p = self.p.json();
        p["wet_spot"] = json!(self.wet.spot);
        p["wetness"] = json!(self.wet.load);
        p["wet_time"] = json!(self.wet.elapsed_s);
        p["wet_absorbency"] = json!(self.wet.absorbency);
        p["wet_half_life"] = json!(self.wet.half_life_s);
        p["film_roughness"] = json!(self.wet.film_roughness);
        p["hair"] = json!(self.hair);
        p["hair_dynamics"] = json!(self.hair_dynamics);
        p["regional_skin_detail"] = json!(self.regional_skin_detail);
        p
    }
    pub fn schema(&self) -> Value {
        let mut s = crate::full::FullParams::schema();
        for (k, min, max) in [
            ("wetness", 0., 1.),
            ("wet_time", 0., 86400.),
            ("wet_absorbency", 0., 1.),
            ("wet_half_life", 0., 86400.),
            ("film_roughness", 0.04, 0.6),
        ] {
            s[k] = json!({"type":"number","minimum":min,"maximum":max});
        }
        s["wet_spot"] = json!({"type":"array","minItems":4,"maxItems":4,"items":{"type":"number"},"description":"optional local water brush x,y,z,r in bind metres; radius zero means global"});
        s["equipment"] = json!({"enum":["baseline"]});
        if !self.local_sample {
            s["motion"] = json!({"enum":["stand","walk","jump"]});
        }
        s["hair"] = json!({"type":"boolean","description":"Optional original procedural groom, rigid head attachment by default"});
        s["regional_skin_detail"] = json!({"type":"boolean","description":"Optional regional skin microdetail on the validated visible local skin atlas in the actual render benchmark; source pose remains unchanged"});
        s["hair_dynamics"] = json!({"type":"boolean","description":"Enable coarse dynamic guide solver in actual render benchmark; requires hair (source pose stays static)"});
        s
    }
    pub fn tool(&mut self, name: &str, a: &Value) -> RenderResult<Value> {
        let obj = a.as_object().ok_or("arguments must be object")?;
        let only = |k: &str| -> RenderResult<()> {
            if obj.is_empty() || (!k.is_empty() && obj.keys().all(|v| v == k)) {
                Ok(())
            } else {
                Err("unexpected tool argument".into())
            }
        };
        let bounded = |k: &str, d: u32| -> RenderResult<u32> {
            match obj.get(k) {
                None => Ok(d),
                Some(v) => v
                    .as_u64()
                    .filter(|n| (1..=600).contains(n))
                    .map(|n| n as u32)
                    .ok_or("expected integer 1..600".into()),
            }
        };
        match name {
            "engine_configure" => {
                let mut fields = obj.clone();
                let hair = match fields.remove("hair") {
                    Some(v) => v.as_bool().ok_or("hair: boolean")?,
                    None => self.hair,
                };
                let hair_dynamics = match fields.remove("hair_dynamics") {
                    Some(v) => v.as_bool().ok_or("hair_dynamics: boolean")?,
                    None => self.hair_dynamics && hair,
                };
                if hair_dynamics && !hair {
                    return Err("hair_dynamics requires hair=true".into());
                }
                let regional_skin_detail = match fields.remove("regional_skin_detail") {
                    Some(v) => v.as_bool().ok_or("regional_skin_detail: boolean")?,
                    None => self.regional_skin_detail,
                };
                let mut wet = self.wet;
                if let Some(v) = fields.remove("wet_spot") {
                    wet.spot = serde_json::from_value(v)?;
                }
                for (key, out) in [
                    ("wetness", &mut wet.load),
                    ("wet_time", &mut wet.elapsed_s),
                    ("wet_half_life", &mut wet.half_life_s),
                    ("wet_absorbency", &mut wet.absorbency),
                    ("film_roughness", &mut wet.film_roughness),
                ] {
                    if let Some(v) = fields.remove(key) {
                        *out = v.as_f64().ok_or("wet controls must be numbers")? as f32;
                    }
                }
                wet.uniform()?;
                let p = self.p.update(&Value::Object(fields))?;
                if p.motion == BodyMotion::BarbellSquat && !self.local_sample {
                    return Err(
                        "squat requires actual verified LocalSample source rig (local_sample-full-mcp)".into(),
                    );
                }
                if p.motion == BodyMotion::BarbellSquat && self.p.motion != p.motion {
                    self.r.prepare_barbell_squat()?;
                }
                if p.equipment != BodyEquipment::Baseline {
                    return Err("local LocalAsset physical baseline only".into());
                }
                if p.detail != self.p.detail {
                    self.r
                        .set_surface_lod(if p.detail == Detail::Close { 0 } else { 1 })?;
                };
                self.r.set_base_acceleration_m_s2(p.external_accel_m_s2)?;
                self.wet = wet;
                self.p = p;
                self.hair = hair;
                self.hair_dynamics = hair_dynamics;
                self.regional_skin_detail = regional_skin_detail;
                Ok(self.params())
            }
            "engine_state" => {
                only("")?;
                Ok(
                    json!({"asset":if self.local_sample{"local approved clothed LocalSample"}else{"local approved clothed LocalAsset"}, "params":self.params(),"live":crate::full::metrics(&self.r),"last_benchmark":self.last}),
                )
            }
            "engine_step" => {
                only("steps")?;
                for _ in 0..bounded("steps", 1)? {
                    self.r.advance(1. / 120., self.p.motion)?;
                }
                Ok(crate::full::metrics(&self.r))
            }
            "engine_benchmark" => {
                only("frames")?;
                let p = self.p.clone();
                let mut s = if self.local_sample {
                    LocalLocalAsset::new_local_sample(p.width, p.height, p.detail)?
                } else {
                    LocalLocalAsset::new(p.width, p.height, p.detail)?
                };
                if p.pose_correctives {
                    s.set_pose_correctives_enabled(true)?;
                }
                s.set_regional_skin_detail_enabled(self.regional_skin_detail)?;
                s.set_procedural_hair(self.hair)?;
                s.set_hair_dynamics(self.hair_dynamics)?;
                s.motion = p.motion;
                if p.motion == BodyMotion::BarbellSquat {
                    s.prepare_barbell_squat()?;
                }
                s.skin_diffusion = p.skin_diffusion;
                s.rig.set_base_acceleration_m_s2(p.external_accel_m_s2)?;
                let opts = RenderOptions {
                    channel: if p.diagnostic {
                        MaterialChannel::TissueTransfer
                    } else {
                        MaterialChannel::Lit
                    },
                    shadows: p.shadows,
                    wet: self.wet,
                    ..Default::default()
                };
                let r = bench_run(
                    &mut s,
                    camera(0.35, 1., false),
                    opts,
                    bounded("frames", 120)?,
                    p.width,
                    p.height,
                )?;
                self.last = r.clone();
                Ok(r)
            }
            _ => Err("unknown tool".into()),
        }
    }
}

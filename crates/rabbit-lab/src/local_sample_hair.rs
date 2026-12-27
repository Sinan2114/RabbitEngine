//! Original reference-conditioned procedural strands, fitted to the actual authorized LocalSample scalp.
//! No copied game hair, hidden-body content, or modified source GLB.
use crate::hair::HairGeometry;
use crate::hair_motion::{MotionGeometry, RowBinding, N};
use glam::{Vec3, Vec3A};
use rabbit_body::Detail;
use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use rabbit_render::{
    srgb_to_linear, ImageRgba8, PbrAtlas, PbrVertex, RenderResult, VertexMaterial, WrapMode,
};
use serde_json::{json, Value};
use std::f32::consts::{PI, TAU};
const S: usize = 24;
/// One selection governs both the importer packet and the groom; an invalid
/// value must not silently mix legacy facial geometry with newer fibre shading.
fn parse_look(value: Option<&std::ffi::OsStr>) -> RenderResult<bool> {
    match value {
        None => Ok(true),
        Some(v) if v == std::ffi::OsStr::new("v2") => Ok(true),
        Some(v) if v == std::ffi::OsStr::new("v1") => Ok(false),
        _ => {
            Err("RABBIT_DISABLED_SAMPLE_LOOK must be v2 (default) or v1 (old local packet)".into())
        }
    }
}
pub(crate) fn look_v2() -> RenderResult<bool> {
    parse_look(std::env::var_os("RABBIT_DISABLED_SAMPLE_LOOK").as_deref())
}
const G: usize = 480;
const F: usize = 20_000;
pub(crate) const CLOSE_ID: u64 = 0x4c53_4d50_4841_0100;
pub(crate) const FAR_ID: u64 = 0x4c53_4d50_4841_0101;
const T: usize = 40;
const A: usize = 80;
fn smooth(x: f32) -> f32 {
    let x = x.clamp(0., 1.);
    x * x * (3. - 2. * x)
}
fn rand(i: u32, s: u32) -> f32 {
    let mut x = i
        .wrapping_mul(0x9e3779b9)
        .wrapping_add(s.wrapping_mul(0x85ebca6b));
    x ^= x >> 16;
    x = x.wrapping_mul(0x7feb352d);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846ca68b);
    x ^= x >> 16;
    (x >> 8) as f32 / 16_777_216.
}
fn u32_at(b: &[u8], i: usize) -> u32 {
    u32::from_le_bytes(b[i..i + 4].try_into().unwrap())
}
struct Recipe {
    guides: Vec<[Vec3; S]>,
    fibers: Vec<[Vec3; S]>,
    links: Vec<usize>,
    groups: Vec<usize>,
    names: Vec<String>,
    meta: Value,
}
impl Recipe {
    fn load() -> RenderResult<Self> {
        let base = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../artifacts/disabled-local-sample-hair");
        let meta:Value=serde_json::from_slice(&std::fs::read(base.join("manifest.json")).map_err(|_|"LocalSample groom packet missing; run scripts/prepare-local_sample-hair.mjs with the approved private design")?)?;
        let bytes = std::fs::read(base.join("disabled-local-groom.bin"))?;
        let expected = 24 + (G + F) * S * 12 + F * 2 + G * 2;
        if bytes.len() != expected
            || &bytes[..4] != b"LHG1"
            || u32_at(&bytes, 4) != 1
            || u32_at(&bytes, 8) != G as u32
            || u32_at(&bytes, 12) != F as u32
            || u32_at(&bytes, 16) != S as u32
        {
            return Err("invalid LocalSample groom packet".into());
        }
        let names = meta["lock_groups"]
            .as_array()
            .ok_or("missing lock list")?
            .iter()
            .map(|v| v.as_str().unwrap_or("").to_string())
            .collect::<Vec<_>>();
        if names.len() != u32_at(&bytes, 20) as usize
            || !(1..=128).contains(&names.len())
            || names.iter().any(|x| x.is_empty() || x.len() > 64)
        {
            return Err("invalid named locks".into());
        }
        let mut at = 24;
        let read_curve = |at: &mut usize| -> RenderResult<[Vec3; S]> {
            let p = std::array::from_fn(|_| {
                let x = Vec3::new(
                    f32::from_bits(u32_at(&bytes, *at)),
                    f32::from_bits(u32_at(&bytes, *at + 4)),
                    f32::from_bits(u32_at(&bytes, *at + 8)),
                );
                *at += 12;
                x
            });
            if p.iter().any(|v| {
                !v.is_finite() || v.x.abs() > 0.5 || !(0.6..=2.0).contains(&v.y) || v.z.abs() > 0.5
            }) || p.windows(2).any(|p| p[0].distance(p[1]) < 1e-5)
            {
                return Err("invalid authored strand geometry".into());
            }
            Ok(p)
        };
        let guides = (0..G)
            .map(|_| read_curve(&mut at))
            .collect::<RenderResult<Vec<_>>>()?;
        let fibers = (0..F)
            .map(|_| read_curve(&mut at))
            .collect::<RenderResult<Vec<_>>>()?;
        let mut read_ids = |n: usize| {
            (0..n)
                .map(|_| {
                    let v = u16::from_le_bytes(bytes[at..at + 2].try_into().unwrap()) as usize;
                    at += 2;
                    v
                })
                .collect::<Vec<_>>()
        };
        let links = read_ids(F);
        let groups = read_ids(G);
        if links.iter().any(|i| *i >= G) || groups.iter().any(|i| *i >= names.len()) {
            return Err("invalid follower mapping".into());
        }
        Ok(Self {
            guides,
            fibers,
            links,
            groups,
            names,
            meta,
        })
    }
}
fn ray_triangle(o: Vec3, d: Vec3, p: [Vec3; 3]) -> Option<f32> {
    let e = p[1] - p[0];
    let f = p[2] - p[0];
    let h = d.cross(f);
    let det = e.dot(h);
    if det.abs() < 1e-9 {
        return None;
    }
    let s = o - p[0];
    let u = s.dot(h) / det;
    if !(0.0..=1.).contains(&u) {
        return None;
    }
    let q = s.cross(e);
    let v = d.dot(q) / det;
    if v < 0. || u + v > 1. {
        return None;
    }
    let t = f.dot(q) / det;
    (t > 0.02 && t < 0.20).then_some(t)
}
fn spherical(v: Vec3) -> (f32, f32) {
    let d = v.try_normalize().unwrap_or(Vec3::Y);
    (d.y.clamp(-1., 1.).acos(), d.x.atan2(d.z))
}
fn bin(t: f32, a: f32) -> (usize, usize) {
    (
        ((t / PI * T as f32) as usize).min(T - 1),
        (((a + PI).rem_euclid(TAU) / TAU * A as f32) as usize).min(A - 1),
    )
}
struct Scalp {
    center: Vec3,
    radii: Vec3,
    triangles: Vec<[Vec3; 3]>,
    env: Vec<f32>,
}
impl Scalp {
    fn new(pos: &[Vec3], indices: &[u32]) -> RenderResult<Self> {
        let top = pos.iter().map(|v| v.y).fold(f32::NEG_INFINITY, f32::max);
        if !(1.50..=1.95).contains(&top) {
            return Err("invalid LocalSample head height".into());
        }
        let high = pos
            .iter()
            .filter(|v| v.y > top - 0.155 && v.x.abs() < 0.13)
            .collect::<Vec<_>>();
        let mut lo = Vec3::splat(f32::INFINITY);
        let mut hi = Vec3::splat(f32::NEG_INFINITY);
        for p in high {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
        let center = Vec3::new((lo.x + hi.x) * 0.5, top - 0.107, (lo.z + hi.z) * 0.5);
        let radii = Vec3::new((hi.x - lo.x) * 0.5, 0.107, (hi.z - lo.z) * 0.5);
        if radii.x < 0.06 || radii.x > 0.115 || radii.z < 0.065 || radii.z > 0.14 {
            return Err("invalid scalp extents".into());
        }
        let mut tri = Vec::new();
        for t in indices.chunks_exact(3) {
            let ps = [pos[t[0] as usize], pos[t[1] as usize], pos[t[2] as usize]];
            if ps.iter().all(|v| v.y > center.y - 0.11 && v.x.abs() < 0.14) {
                tri.push(ps);
            }
        }
        let mut bins = vec![0.0f32; T * A];
        for p in pos
            .iter()
            .filter(|p| p.y > center.y - 0.11 && p.x.abs() < 0.14)
        {
            let v = (*p - center) / radii;
            let (t, a) = spherical(v);
            let (i, j) = bin(t, a);
            bins[i * A + j] = bins[i * A + j].max(v.length());
        }
        let mut env = vec![0.92f32; T * A];
        for i in 0..T {
            for j in 0..A {
                let mut r = 0.92f32;
                for di in -1..=1 {
                    for dj in -1..=1 {
                        let a = (i as i32 + di).clamp(0, T as i32 - 1) as usize;
                        let b = (j as i32 + dj).rem_euclid(A as i32) as usize;
                        r = r.max(bins[a * A + b]);
                    }
                }
                env[i * A + j] = r;
            }
        }
        let old = env.clone();
        for i in 0..T {
            for j in 0..A {
                let mut sum = 0.;
                let mut weight = 0.;
                for di in -1i32..=1 {
                    for dj in -1i32..=1 {
                        let ii = (i as i32 + di).clamp(0, T as i32 - 1) as usize;
                        let jj = (j as i32 + dj).rem_euclid(A as i32) as usize;
                        let w = ((2 - di.abs()) * (2 - dj.abs())) as f32;
                        sum += old[ii * A + jj] * w;
                        weight += w;
                    }
                }
                env[i * A + j] = sum / weight + 0.006;
            }
        }
        if tri.len() < 300 {
            return Err("insufficient actual LocalSample scalp triangles".into());
        }
        Ok(Self {
            center,
            radii,
            triangles: tri,
            env,
        })
    }
    fn map(&self, p: Vec3) -> Vec3 {
        let d = p - Vec3::new(0., 1.61, 0.01);
        let scale = self.radii / Vec3::new(0.084, 0.111, 0.105);
        let k = smooth((-d.y - 0.075) / 0.12);
        self.center + d * scale.lerp(Vec3::new(1.0, 1.0, 1.0), k)
    }
    fn root(&self, p: Vec3) -> Option<Vec3> {
        let d = (p - self.center).try_normalize()?;
        let t = self
            .triangles
            .iter()
            .filter_map(|x| ray_triangle(self.center, d, *x))
            .fold(0., f32::max);
        (t > 0.04).then_some(self.center + d * (t - 0.00015))
    }
    fn limit(&self, p: Vec3, margin: f32) -> Vec3 {
        if p.y < self.center.y - 0.10 {
            return p;
        }
        let v = (p - self.center) / self.radii;
        let r = v.length();
        if r < 1e-5 {
            return p;
        }
        let (t, a) = spherical(v);
        let y = (t / PI * T as f32 - 0.5).clamp(0., (T - 1) as f32);
        let x = ((a + PI).rem_euclid(TAU) / TAU * A as f32 - 0.5).rem_euclid(A as f32);
        let i = y.floor() as usize;
        let j = x.floor() as usize;
        let i1 = (i + 1).min(T - 1);
        let j1 = (j + 1) % A;
        let (u, w) = (x.fract(), y.fract());
        let r0 = self.env[i * A + j] * (1. - u) + self.env[i * A + j1] * u;
        let r1 = self.env[i1 * A + j] * (1. - u) + self.env[i1 * A + j1] * u;
        let bound = r0 * (1. - w) + r1 * w + margin / 0.09;
        if r < bound {
            self.center + (p - self.center) * (bound / r)
        } else {
            p
        }
    }
}
const BX: usize = 53;
const BY: usize = 85;
const X0: f32 = -0.26;
const X1: f32 = 0.26;
const Y0: f32 = 0.94;
const Y1: f32 = 1.50;
/// Sampled exterior of the actual clothed shoulder/torso. Conservative local
/// radial support, not cloth/strand self-collision or hidden anatomy.
#[derive(Clone)]
pub(crate) struct TorsoEnvelope {
    front: Vec<f32>,
    back: Vec<f32>,
}
impl TorsoEnvelope {
    fn new(points: &[Vec3]) -> Self {
        let mut front = vec![f32::NEG_INFINITY; BX * BY];
        let mut back = vec![f32::INFINITY; BX * BY];
        for p in points {
            if !(X0..=X1).contains(&p.x) || !(Y0..=Y1).contains(&p.y) {
                continue;
            }
            let i = ((p.x - X0) / (X1 - X0) * (BX - 1) as f32).round() as usize;
            let j = ((p.y - Y0) / (Y1 - Y0) * (BY - 1) as f32).round() as usize;
            front[j * BX + i] = front[j * BX + i].max(p.z);
            back[j * BX + i] = back[j * BX + i].min(p.z);
        }
        let mut f = front.clone();
        let mut b = back.clone();
        for j in 0..BY {
            for i in 0..BX {
                let idx = j * BX + i;
                for dy in -1..=1 {
                    for dx in -1..=1 {
                        let ii = (i as i32 + dx).clamp(0, BX as i32 - 1) as usize;
                        let jj = (j as i32 + dy).clamp(0, BY as i32 - 1) as usize;
                        f[idx] = f[idx].max(front[jj * BX + ii]);
                        b[idx] = b[idx].min(back[jj * BX + ii]);
                    }
                }
            }
        }
        Self { front: f, back: b }
    }
    pub(crate) fn project(&self, p: Vec3, front_side: bool, margin: f32) -> Vec3 {
        if !(X0..=X1).contains(&p.x) || !(Y0..=Y1).contains(&p.y) {
            return p;
        }
        let i = ((p.x - X0) / (X1 - X0) * (BX - 1) as f32).round() as usize;
        let j = ((p.y - Y0) / (Y1 - Y0) * (BY - 1) as f32).round() as usize;
        let a = self.front[j * BX + i];
        let b = self.back[j * BX + i];
        if !a.is_finite() || !b.is_finite() || a - b < 0.008 {
            return p;
        }
        let mut q = p;
        if front_side && p.z > b - 0.01 {
            q.z = p.z.max(a + margin)
        }
        if !front_side && p.z < a + 0.01 {
            q.z = p.z.min(b - margin)
        }
        q
    }
}
#[derive(Clone)]
pub(crate) struct LongHairProfile {
    pub scalp_center: Vec3,
    pub scalp_radii: Vec3,
    pub torso: TorsoEnvelope,
}
impl LongHairProfile {
    pub(crate) fn blend(&self, y: f32) -> f32 {
        smooth((self.scalp_center.y - 0.10 - y) / 0.24)
    }
}
fn sample(p: &[Vec3; S], s: f32) -> Vec3 {
    let x = s.clamp(0., 1.) * (S - 1) as f32;
    let i = (x.floor() as usize).min(S - 2);
    let u = x - i as f32;
    let v = u * u;
    let w = v * u;
    let (a, b, c, d) = (
        p[i.saturating_sub(1)],
        p[i],
        p[i + 1],
        p[(i + 2).min(S - 1)],
    );
    0.5 * ((2. * b)
        + (-a + c) * u
        + (2. * a - 5. * b + 4. * c - d) * v
        + (-a + 3. * b - 3. * c + d) * w)
}
fn fit_curve(
    raw: &[Vec3; S],
    scalp: &Scalp,
    torso: &TorsoEnvelope,
    fringe: bool,
    seed: u32,
) -> RenderResult<([Vec3; S], f32, f32)> {
    let mut p = raw.map(|v| scalp.map(v));
    for (i, v) in p.iter_mut().enumerate() {
        let q = i as f32 / (S - 1) as f32;
        if fringe {
            v.y += (0.012 + 0.007 * rand(seed, 101)) * smooth((q - 0.32) / 0.68);
        } else {
            v.y -= 0.105 * smooth((1.61 - raw[i].y - 0.12) / 0.37);
        }
    }
    let root = scalp
        .root(p[0])
        .ok_or("authored follicle ray missed actual scalp")?;
    let shift = root - p[0];
    let side = raw[S - 1].z > 0.025;
    let mut max = 0f32;
    for (i, v) in p.iter_mut().enumerate() {
        let q = i as f32 / (S - 1) as f32;
        let initial = *v;
        *v += shift * (1. - smooth(q / 0.19));
        if i > 0 {
            // Exact follicle at index 0; continue tangentially over sampled
            // head envelope, feather clearance near scalp. No solid skull cap.
            *v = scalp.limit(
                *v,
                0.0007 + (0.0010 + 0.0017 * rand(seed, 121)) * smooth(q * 7.),
            );
            *v = torso.project(*v, side, 0.0025);
        }
        max = max.max(v.distance(initial));
    }
    p[0] = root;
    // A continuous scalp-conforming arc smooths the initial fan of long
    // authored locks. The measured follicle stays fixed; the lower design is
    // unchanged and per-follower lift preserves group separation.
    if !fringe && p[S - 1].y < scalp.center.y - 0.18 {
        let k = (3..10)
            .find(|i| p[*i].y < scalp.center.y + 0.036)
            .unwrap_or(6);
        let a = (root - scalp.center) / scalp.radii;
        let b = (p[k] - scalp.center) / scalp.radii;
        let da = a.try_normalize().unwrap_or(Vec3::Y);
        let db = b.try_normalize().unwrap_or(da);
        let angle = da.dot(db).clamp(-1., 1.).acos();
        let sn = angle.sin();
        for (i, v) in p.iter_mut().enumerate().take(k).skip(1) {
            let t = i as f32 / k as f32;
            let dir = if sn.abs() > 1e-4 {
                (da * ((1. - t) * angle).sin() + db * (t * angle).sin()) / sn
            } else {
                da.lerp(db, t).normalize()
            };
            let r = a.length() * (1. - t)
                + b.length() * t
                + (0.017 + 0.018 * rand(seed, 143)) * (PI * t).sin();
            let arc = scalp.limit(scalp.center + dir * scalp.radii * r, 0.0009);
            let weight = 0.76 * (1. - smooth((t - 0.68) / 0.32));
            *v = v.lerp(arc, weight);
        }
    }
    // The local contact projection may introduce a staircase along the torso.
    // Smooth only hanging stations, then reapply the sampled support inequality.
    for _ in 0..2 {
        let old = p;
        for i in 2..S - 1 {
            if p[i].y < scalp.center.y - 0.10 {
                p[i] = old[i] * 0.64 + (old[i - 1] + old[i + 1]) * 0.18;
                p[i] = torso.project(p[i], side, 0.0025);
            }
        }
    }
    Ok((p, shift.length(), max))
}
fn atlas() -> RenderResult<PbrAtlas> {
    let (w, h) = (128u32, 256u32);
    let mut rgba = Vec::with_capacity((w * h * 4) as usize);
    for y in 0..h {
        let v = y as f32 / (h - 1) as f32;
        for x in 0..w {
            let u = x as f32 / (w - 1) as f32;
            let mut cover = 0f32;
            let mut tone = 0.90;
            for k in 0..7 {
                let c = (k as f32 + 0.5) / 7.
                    + 0.013 * (v * TAU * (1.8 + rand(k, 2)) + rand(k, 6) * TAU).sin();
                let thick = 0.043 + 0.009 * rand(k, 8);
                let strand = 1. - smooth(((u - c).abs() - thick * 0.50) / (thick * 0.58));
                let tip = 0.89 + 0.11 * rand(k, 13);
                let strand = strand * (1. - smooth((v - tip) / 0.035));
                if strand > cover {
                    cover = strand;
                    tone = 0.77 + 0.22 * rand(k, 19);
                }
            }
            // High-resolution longitudinal filaments; per-texel fractional
            // coverage and dense interiors survive ordinary area averaged mips.
            let a = cover.max(0.48 * (1. - smooth(v / 0.018)))
                * smooth(u / 0.025)
                * smooth((1. - u) / 0.025);
            let c = (tone * 255.) as u8;
            rgba.extend([c, c, c, (a * 255.) as u8]);
        }
    }
    Ok(PbrAtlas {
        base_color: Some(ImageRgba8::new(w, h, rgba)?),
        wrap_u: WrapMode::Clamp,
        wrap_v: WrapMode::Clamp,
        ..Default::default()
    })
}
/// Three distinct fine bundle profiles plus a solitary flyaway. Tiles have
/// transparent guard edges; only the selected filaments cast actual shadows.
fn atlas_v2() -> RenderResult<PbrAtlas> {
    let (w, h) = (512u32, 256u32);
    let mut rgba = Vec::with_capacity((w * h * 4) as usize);
    for y in 0..h {
        let v = y as f32 / (h - 1) as f32;
        for x in 0..w {
            let tile = x / 128;
            let u = (x % 128) as f32 / 127.;
            let count = [4, 5, 3, 1][tile as usize];
            let mut cover = 0f32;
            let mut tone = 0.90;
            for k in 0..count {
                let key = tile * 19 + k;
                let c = (k as f32 + 0.5) / count as f32
                    + (0.008 + 0.009 * rand(key, 42))
                        * (v * TAU * (1.1 + 1.3 * rand(key, 4)) + rand(key, 17) * TAU).sin();
                let thick = if count == 1 {
                    0.22
                } else {
                    0.052 + 0.025 * rand(key, 9)
                };
                let strand = 1. - smooth(((u - c).abs() - thick * 0.50) / (thick * 0.48));
                let tip = 0.84 + 0.16 * rand(key, 13);
                let strand = strand * (1. - smooth((v - tip) / 0.07));
                if strand > cover {
                    cover = strand;
                    tone = 0.82 + 0.17 * rand(key, 19);
                }
            }
            // No artificial root-wide band; scalp support closes part gaps.
            let a = cover * smooth(u / 0.036) * smooth((1. - u) / 0.036);
            let c = (tone * 255.) as u8;
            rgba.extend([c, c, c, (a * 255.) as u8]);
        }
    }
    Ok(PbrAtlas {
        base_color: Some(ImageRgba8::new(w, h, rgba)?),
        wrap_u: WrapMode::Clamp,
        wrap_v: WrapMode::Clamp,
        ..Default::default()
    })
}
fn look_uv(q: f32, tile: usize, side: bool, v2: bool) -> PbrVertex {
    let u = if v2 {
        (tile as f32 + if side { 0.980 } else { 0.020 }) / 4.
    } else {
        if side {
            1.
        } else {
            0.
        }
    };
    PbrVertex::new([u, q], 0.)
        .with_alpha_cutoff(if v2 { 0.19 } else { 0.24 })
        .with_double_sided(true)
}
fn color(s: &str) -> Vec3 {
    let mut c = [0.0; 3];
    if s.len() == 7 && s.starts_with('#') {
        for (i, v) in c.iter_mut().enumerate() {
            *v = srgb_to_linear(
                u8::from_str_radix(&s[1 + i * 2..3 + i * 2], 16).unwrap_or(48) as f32 / 255.,
            );
        }
    }
    Vec3::from_array(c)
}
pub(crate) fn generate(
    detail: Detail,
    head: &[Vec3],
    indices: &[u32],
    exterior: &[Vec3],
) -> RenderResult<(HairGeometry, LongHairProfile)> {
    let v2 = look_v2()?;
    let spec = Recipe::load()?;
    let scalp = Scalp::new(head, indices)?;
    let torso = TorsoEnvelope::new(exterior);
    let start = std::time::Instant::now();
    let (cards, segments, physics) = if detail == Detail::Close {
        (10usize, 30usize, 240usize)
    } else {
        (5, 16, 120)
    };
    let mut fitted = Vec::with_capacity(G);
    let mut max_root_shift = 0f32;
    let mut max_fit = 0f32;
    for (i, p) in spec.guides.iter().enumerate() {
        let fringe = spec.names[spec.groups[i]].contains("fringe");
        let (q, r, f) = fit_curve(p, &scalp, &torso, fringe, i as u32)?;
        max_root_shift = max_root_shift.max(r);
        max_fit = max_fit.max(f);
        fitted.push(q);
    }
    // Keep at least one physical guide for every named lock at both LODs.
    let mut selected = Vec::new();
    for group in 0..spec.names.len() {
        if let Some(i) = spec.groups.iter().position(|g| *g == group) {
            selected.push(i)
        }
    }
    for i in 0..G {
        if selected.len() >= physics {
            break;
        }
        let j = (i * 173) % G;
        if !selected.contains(&j) {
            selected.push(j)
        }
    }
    let mut chains = Vec::new();
    for &i in &selected {
        chains.push(std::array::from_fn(|k| {
            Vec3A::from(sample(&fitted[i], k as f32 / (N - 1) as f32))
        }));
    }
    let mut binding = [0usize; G];
    for (i, p) in fitted.iter().enumerate() {
        binding[i] = selected
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                let score = |j: usize| {
                    p[0].distance_squared(fitted[j][0])
                        + 0.16 * p[S - 1].distance_squared(fitted[j][S - 1])
                        + if spec.groups[j] == spec.groups[i] {
                            0.
                        } else {
                            1.
                        }
                };
                score(**a).total_cmp(&score(**b))
            })
            .map(|(i, _)| i)
            .ok_or("empty simulated guide map")?;
    }
    let mut members = vec![Vec::<usize>::new(); G];
    for (i, &g) in spec.links.iter().enumerate() {
        members[g].push(i)
    }
    let tint = color(spec.meta["color"].as_str().unwrap_or("#45352D"));
    let root_color = color(spec.meta["rootColor"].as_str().unwrap_or("#2C2420"));
    let accent = color(spec.meta["accent"].as_str().unwrap_or("#6A4D3D"));
    let mut pos = Vec::new();
    let mut nor = Vec::new();
    let mut pal = Vec::new();
    let mut uv = Vec::new();
    let mut ix = Vec::new();
    let mut rows = Vec::new();
    let mut shortest = f32::INFINITY;
    let mut longest = 0f32;
    let mut root_count = 0usize;
    for (g, list) in members.iter().enumerate() {
        if list.len() < cards {
            return Err("missing author follower distribution".into());
        }
        for j in 0..cards {
            let seed = (g * 31 + j) as u32;
            let index = list[(j * list.len() + list.len() / 2) / cards];
            let fringe = spec.names[spec.groups[g]].contains("fringe");
            let (p, r, f) = fit_curve(&spec.fibers[index], &scalp, &torso, fringe, seed)?;
            max_root_shift = max_root_shift.max(r);
            max_fit = max_fit.max(f);
            root_count += 1;
            let length = p.windows(2).map(|w| w[0].distance(w[1])).sum::<f32>();
            shortest = shortest.min(length);
            longest = longest.max(length);
            let base = pos.len() as u32;
            let flyaway = v2 && j % 7 == 0 && !fringe;
            let tile = if flyaway { 3 } else { (seed as usize + j) % 3 };
            let last = if v2 && fringe {
                0.85 + 0.15 * rand(seed, 3).sqrt()
            } else if fringe {
                0.93 + 0.07 * rand(seed, 3)
            } else {
                0.88 + 0.12 * rand(seed, 3).sqrt()
            };
            // Narrow cards with several actual alpha filaments. Width compensates
            // the lower deterministic density at the distant LOD.
            let width = (if v2 {
                if flyaway {
                    if detail == Detail::Close {
                        0.00027
                    } else {
                        0.00042
                    }
                } else if detail == Detail::Close {
                    if j % 4 == 0 {
                        0.00046
                    } else {
                        0.00073
                    }
                } else {
                    0.00124
                }
            } else if detail == Detail::Close {
                if j % 4 == 0 {
                    0.00042
                } else {
                    0.00082
                }
            } else {
                0.00138
            }) * (0.78 + 0.52 * rand(seed, 8));
            let fiber_tint = if v2 {
                tint.lerp(accent, rand(seed, 14).powi(2) * 0.20) * (0.84 + 0.33 * rand(seed, 22))
            } else {
                tint.lerp(accent, rand(seed, 14).powi(5) * 0.30) * (0.72 + 0.56 * rand(seed, 22))
            };
            let mut axis = Vec3::X;
            let mut initial = true;
            let front_side = p[S - 1].z > 0.025;
            let centers = (0..=segments)
                .map(|k| {
                    let q = k as f32 / segments as f32;
                    let mut c = sample(&p, q * last);
                    if k > 0 {
                        if v2 {
                            // Individual smooth loose-fiber arcs. Preserve every
                            // follicle and project onto the existing envelope.
                            let lift = if flyaway {
                                0.004 + 0.008 * rand(seed, 63)
                            } else {
                                0.0004 + 0.0016 * rand(seed, 63)
                            };
                            let away = Vec3::new(
                                c.x - scalp.center.x,
                                0.22 * (c.y - scalp.center.y),
                                c.z - scalp.center.z,
                            )
                            .try_normalize()
                            .unwrap_or(Vec3::X);
                            let amplitude = lift * (PI * q).sin() * smooth(q * 7.);
                            c += away * amplitude;
                            c.x += (if flyaway { 0.003 } else { 0.0007 })
                                * (q * TAU * 1.1 + rand(seed, 61) * TAU).sin()
                                * smooth(q * 5.);
                        }
                        c = scalp.limit(c, 0.00055);
                        c = torso.project(c, front_side, 0.0025);
                    }
                    c
                })
                .collect::<Vec<_>>();

            for k in 0..=segments {
                let q = k as f32 / segments as f32;
                let s = q * last;
                let c = centers[k];
                let tangent = (centers[(k + 1).min(segments)] - centers[k.saturating_sub(1)])
                    .try_normalize()
                    .unwrap_or(Vec3::NEG_Y);
                if initial {
                    axis = tangent
                        .cross(c - scalp.center)
                        .try_normalize()
                        .unwrap_or(Vec3::X);
                    initial = false;
                }
                axis = (axis - tangent * axis.dot(tangent))
                    .try_normalize()
                    .unwrap_or_else(|| tangent.cross(Vec3::Z).try_normalize().unwrap_or(Vec3::X));
                let orth = axis.cross(tangent).try_normalize().unwrap_or(Vec3::Z);
                let twist = (rand(seed, 31) - 0.5) * 1.6
                    + 0.22 * (q * PI + rand(seed, 37) * TAU).sin() * smooth(q * 3.);
                let side = (axis * twist.cos() + orth * twist.sin()).normalize();
                let n = side.cross(tangent).try_normalize().unwrap_or(orth);
                let neighbor = c + side
                    * (0.00025 * (s * TAU * 1.6 + rand(seed, 32) * TAU).sin() * smooth(s * 5.));
                let half = width * (1. - 0.70 * smooth((q - 0.58) / 0.42));
                let m = VertexMaterial::hair(
                    root_color.lerp(fiber_tint, smooth(s * 17.)).to_array(),
                    0.65 + 0.16 * rand(seed, 18),
                )
                .with_fine_hair_look();
                let a = s * (N - 1) as f32;
                let i = (a.floor() as usize).min(N - 2);
                rows.push(RowBinding {
                    chain: binding[g],
                    segment: i,
                    t: a - i as f32,
                });
                pos.extend([
                    (neighbor - side * half).to_array(),
                    (neighbor + side * half).to_array(),
                ]);
                nor.extend([n.to_array(); 2]);
                pal.extend([m; 2]);
                uv.extend([look_uv(q, tile, false, v2), look_uv(q, tile, true, v2)]);
            }
            for k in 0..segments as u32 {
                let a = base + k * 2;
                ix.extend([a, a + 1, a + 2, a + 1, a + 3, a + 2]);
            }
        }
    }
    // A sparse underlayer of short, real scalp-rooted fibers closes gaps
    // beneath the part/temples without an opaque cap or a borrowed texture.
    // They follow the surface and taper underneath the long outer guides.
    let support_count = if v2 {
        if detail == Detail::Close {
            1080
        } else {
            460
        }
    } else if detail == Detail::Close {
        720
    } else {
        360
    };
    let support_segments = 10usize;
    for i in 0..support_count {
        let seed = (100_000 + i) as u32;
        // Golden-angle distribution on a hemisphere, restricted to scalp.
        let u = (i as f32 + 0.5) / support_count as f32;
        let theta = (1. - u * 1.04).clamp(-1., 1.).acos();
        let phi = (i as f32 * 2.399963 + 0.11 * rand(seed, 2)).rem_euclid(TAU) - PI;
        let d = Vec3::new(
            theta.sin() * phi.sin(),
            theta.cos(),
            theta.sin() * phi.cos(),
        );
        let Some(root) = scalp.root(scalp.center + d * scalp.radii) else {
            continue;
        };
        let front = smooth((root.z - scalp.center.z) / 0.075);
        let line = scalp.center.y - 0.032 + 0.075 * front;
        if root.y < line {
            continue;
        }
        let side = if root.x + 0.001 * (rand(seed, 3) - 0.5) < 0. {
            -1.
        } else {
            1.
        };
        let target = if front > 0.15 {
            side * (phi.abs().max(0.68) + 0.34 + 0.25 * rand(seed, 6))
        } else {
            phi + side * 0.24
        };
        let delta = (target - phi + PI).rem_euclid(TAU) - PI;
        let rise = 0.28 + 0.19 * rand(seed, 10);
        let p: Vec<Vec3> = (0..=support_segments)
            .map(|k| {
                if k == 0 {
                    return root;
                }
                let q = k as f32 / support_segments as f32;
                let th = theta + rise * q;
                let ph = phi + delta * smooth(q);
                let d = Vec3::new(th.sin() * ph.sin(), th.cos(), th.sin() * ph.cos());
                scalp.limit(
                    scalp.center + d * scalp.radii * (0.94 + 0.014 * (PI * q).sin()),
                    0.0011,
                )
            })
            .collect();
        let root_guide = chains
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| {
                Vec3A::from(root)
                    .distance_squared(a[0])
                    .total_cmp(&Vec3A::from(root).distance_squared(b[0]))
            })
            .map(|(i, _)| i)
            .ok_or("no support guide")?;
        let base = pos.len() as u32;
        let width = (if detail == Detail::Close {
            0.00068
        } else {
            0.00112
        }) * (0.8 + 0.4 * rand(seed, 14));
        let m = VertexMaterial::hair(
            root_color
                .lerp(tint, 0.36 + 0.22 * rand(seed, 21))
                .to_array(),
            0.79,
        )
        .with_fine_hair_look();
        for k in 0..=support_segments {
            let q = k as f32 / support_segments as f32;
            let dir = (p[(k + 1).min(support_segments)] - p[k.saturating_sub(1)])
                .try_normalize()
                .unwrap_or(Vec3::NEG_Y);
            let side = dir
                .cross(p[k] - scalp.center)
                .try_normalize()
                .unwrap_or(Vec3::X);
            let n = side.cross(dir).try_normalize().unwrap_or(Vec3::Y);
            let half = width * (1. - 0.8 * smooth((q - 0.6) / 0.4));
            let x = (q * 0.20) * (N - 1) as f32;
            let seg = (x.floor() as usize).min(N - 2);
            rows.push(RowBinding {
                chain: root_guide,
                segment: seg,
                t: x - seg as f32,
            });
            pos.extend([
                (p[k] - side * half).to_array(),
                (p[k] + side * half).to_array(),
            ]);
            nor.extend([n.to_array(); 2]);
            pal.extend([m; 2]);
            uv.extend([look_uv(q, i % 3, false, v2), look_uv(q, i % 3, true, v2)]);
        }
        for k in 0..support_segments as u32 {
            let a = base + k * 2;
            ix.extend([a, a + 1, a + 2, a + 1, a + 3, a + 2]);
        }
        root_count += 1;
    }
    let id = if detail == Detail::Close {
        CLOSE_ID
    } else {
        FAR_ID
    };
    let top = SurfaceTopology {
        mesh_id: id,
        lod: u8::from(detail != Detail::Close),
        vertex_count: pos.len() as u32,
        indices: ix,
    };
    let frame = SurfaceFrame {
        mesh_id: id,
        time_s: 0.,
        positions: pos,
        normals: nor,
    };
    top.validate()?;
    top.validate_frame(&frame)?;
    let stats = json!({"style":"Optional procedural groom", "named_lock_groups":spec.names.len(),"source_guides":G,"source_fibers":F,
        "ribbons":root_count,"long_ribbons":G*cards,"scalp_support_ribbons":root_count-G*cards,"ribbon_segments":segments,"render_vertices":top.vertex_count,"render_triangles":top.indices.len()/3,
        "actual_scalp_attached_roots":root_count,"root_ray_miss":0,"root_burial_m":0.00015,"max_scalp_retarget_m":max_root_shift,"max_authored_fit_correction_m":max_fit,
        "scalp_center_m":scalp.center.to_array(),"scalp_radii_m":scalp.radii.to_array(),"length_min_m":shortest,"length_max_m":longest,
        "precontact_front_edge_mean_mm":spec.meta["precontact_front_mm"],"precontact_profile_edge_mean_mm":spec.meta["precontact_profile_mm"],
        "alpha_cutoff":if v2{0.19}else{0.24},"look_variant":if v2{"v2"}else{"v1"},"filaments_per_card":if v2{5}else{7},"filament_layouts":if v2{4}else{1},"solid_cap_triangles":0,"generation_ms":start.elapsed().as_secs_f64()*1000.,
        "motion":"model-specific guide/followers, sampled scalp and clothed shoulder envelope; no strand self collision","source":"local editable 106-lock procedural reference-conditioned groom"});
    let profile = LongHairProfile {
        scalp_center: scalp.center,
        scalp_radii: scalp.radii,
        torso,
    };
    Ok((
        HairGeometry {
            topology: top,
            frame,
            palette: pal,
            uv,
            atlas: if v2 { atlas_v2()? } else { atlas()? },
            stats,
            motion: MotionGeometry { chains, rows },
        },
        profile,
    ))
}
#[cfg(test)]
mod tests {
    #[test]
    fn alpha_has_fine_coverage_and_gaps() {
        let img = super::atlas().unwrap().base_color.unwrap();
        assert!(img.rgba.chunks_exact(4).any(|p| p[3] > 240));
        assert!(img.rgba.chunks_exact(4).any(|p| p[3] < 10));
    }
    #[test]
    fn v2_coverage_tiles_have_guarded_edges_and_independent_patterns() {
        let img = super::atlas_v2().unwrap().base_color.unwrap();
        assert_eq!((img.width, img.height), (512, 256));
        let row = &img.rgba[100 * 512 * 4..101 * 512 * 4];
        let counts: Vec<usize> = (0..4)
            .map(|k| {
                let tile = &row[k * 128 * 4..(k + 1) * 128 * 4];
                assert_eq!(tile[3], 0);
                assert_eq!(tile[tile.len() - 1], 0);
                tile.chunks_exact(4).filter(|p| p[3] > 128).count()
            })
            .collect();
        assert_ne!(counts[0], counts[3]);
        assert!(counts.iter().all(|n| *n > 0 && *n < 85));
    }
}

#[cfg(test)]
mod look_selection_tests {
    use super::*;
    use std::ffi::OsStr;
    #[test]
    fn supported_looks_and_explicit_recovery() {
        assert!(parse_look(None).unwrap());
        assert!(parse_look(Some(OsStr::new("v2"))).unwrap());
        assert!(!parse_look(Some(OsStr::new("v1"))).unwrap());
        assert!(parse_look(Some(OsStr::new("other"))).is_err());
    }
}

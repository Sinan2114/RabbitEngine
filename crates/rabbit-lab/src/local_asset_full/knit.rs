//! Shared material surface for the animated actor and the optional static fixture.
mod mounted;
use super::{Camera, Detail, LocalLocalAsset, RenderOptions, RenderResult, Vec3};
use glam::Vec2;
pub use mounted::{MountedKnit, MountedKnitDiagnostics, MountedKnitView};
use rabbit_cloth::sleeve::{Sleeve, COLUMNS as W, HZ, ROWS as H};
use rabbit_render::{
    knit::{KnitPass, KnitVertex},
    RgbaImage,
};
use std::f32::consts::TAU;

const STRIDE: usize = W + 1;
const SIZE: u32 = 896;

struct Sample {
    run: f32,
    part: usize,
    triangle: [usize; 3],
    weights: Vec3,
    body: Vec3,
    dir: Vec3,
    fold: f32,
    area: f32,
    rest_warp: f32,
    rest_weft: f32,
    rest_shear: f32,
}

fn fit(model: &LocalLocalAsset, side: f32, y0: f32, dy: f32) -> RenderResult<Vec<Sample>> {
    let mut sections = vec![Vec::new(); H];
    for (part_idx, part) in model.parts.iter().enumerate().filter(|(_, p)| p.skin) {
        for tri in part.indices.chunks_exact(3) {
            let triangle = [0, 1, 2].map(|i| tri[i] as usize);
            let t = triangle.map(|i| part.verts[i].p);
            if t.iter().any(|p| p.x * side <= 0.) {
                continue;
            }
            let lo = t[0].min(t[1]).min(t[2]).y;
            let hi = t[0].max(t[1]).max(t[2]).y;
            let first = ((lo - y0) / dy).floor().max(0.) as usize;
            let end = ((((hi - y0) / dy).ceil() as usize) + 1).min(H);
            for (r, segments) in sections.iter_mut().enumerate().take(end).skip(first) {
                let y = y0 + dy * r as f32;
                let mut start = None;
                for k in 0..3 {
                    let (a, b) = (t[k], t[(k + 1) % 3]);
                    if (a.y > y) != (b.y > y) {
                        let f = (y - a.y) / (b.y - a.y);
                        let p = a.lerp(b, f);
                        let axes = [Vec3::X, Vec3::Y, Vec3::Z];
                        let bary = axes[k].lerp(axes[(k + 1) % 3], f);
                        let point = Vec2::new(p.x, p.z);
                        if let Some((q, weights)) = start {
                            segments.push((q, point, weights, bary, part_idx, triangle));
                        }
                        start = Some((point, bary));
                    }
                }
            }
        }
    }
    let mut samples = Vec::with_capacity(W * H);
    for (r, segments) in sections.iter().enumerate() {
        let mut min = Vec2::splat(f32::MAX);
        let mut max = -min;
        for &(a, b, ..) in segments {
            min = min.min(a).min(b);
            max = max.max(a).max(b);
        }
        let mid = (min + max) * 0.5;
        let s = r as f32 * dy;
        for c in 0..W {
            let angle = TAU * (c as f32 / W as f32 - 0.5);
            let d = Vec2::new(angle.sin(), angle.cos());
            let mut radius = 0_f32;
            let mut bind = None;
            for &(a, b, wa, wb, part, tri) in segments {
                let edge = b - a;
                let denom = d.perp_dot(edge);
                if denom.abs() < 1e-10 {
                    continue;
                }
                let u = (a - mid).perp_dot(d) / denom;
                if (-0.0001..=1.0001).contains(&u) {
                    let hit = (a - mid).perp_dot(edge) / denom;
                    if hit > radius {
                        radius = hit;
                        bind = Some((part, tri, wa.lerp(wb, u.clamp(0., 1.))));
                    }
                }
            }
            if !(0.012..0.105).contains(&radius) {
                return Err(format!("open calf section at ring {r}, column {c}").into());
            }
            let p = mid + d * (radius + 0.00085);
            let y = y0 + s;
            let envelope = (-((y - 0.160) / 0.034).powi(2)).exp()
                + 0.62 * (-((y - 0.458) / 0.028).powi(2)).exp();
            let phase =
                395. * s + 2. * (angle * 2. + 30. * s).sin() + 0.75 * (angle * 4. - 45. * s).cos();
            let fold = 0.0026
                * envelope
                * (0.5 + 0.5 * phase.sin()).powi(2)
                * (0.72 + 0.28 * (angle * 3. + s * 71.).cos());
            let (part, triangle, weights) = bind.ok_or("missing stocking contact triangle")?;
            samples.push(Sample {
                run: 3.,
                part,
                triangle,
                weights,
                body: Vec3::new(p.x, y, p.y),
                dir: Vec3::new(d.x, 0., d.y),
                fold,
                area: 0.,
                rest_warp: 0.,
                rest_weft: 0.,
                rest_shear: 0.,
            });
        }
    }
    for i in 0..samples.len() {
        let [a, b, c, d] = neighbors(i);
        let warp = samples[b].body - samples[a].body;
        let weft = samples[d].body - samples[c].body;
        samples[i].area = warp.cross(weft).length().max(1e-8);
        samples[i].rest_warp = warp.length().max(1e-6);
        samples[i].rest_weft = weft.length().max(1e-6);
        samples[i].rest_shear = warp.normalize_or_zero().dot(weft.normalize_or_zero());
    }
    Ok(samples)
}
fn neighbors(i: usize) -> [usize; 4] {
    let r = i / W;
    [
        r * W + (i + W - 1) % W,
        r * W + (i + 1) % W,
        if r == 0 { i } else { i - W },
        if r == H - 1 { i } else { i + W },
    ]
}
pub struct KnitLab {
    model: LocalLocalAsset,
    surface: KnitSurface,
}
impl std::ops::Deref for KnitLab {
    type Target = KnitSurface;
    fn deref(&self) -> &KnitSurface {
        &self.surface
    }
}
impl std::ops::DerefMut for KnitLab {
    fn deref_mut(&mut self) -> &mut KnitSurface {
        &mut self.surface
    }
}
pub struct KnitSurface {
    dy: f32,
    shear: Vec2,
    pass: KnitPass,
    samples: Vec<Sample>,
    sleeve: Sleeve,
    points: Vec<Vec3>,
    vertices: Vec<KnitVertex>,
    cached: Option<[f32; 3]>,
    pub yaw: f32,
    pub span: f32,
    pub focus: f32,
    pub density: f32,
    pub ivory: bool,
    pub wet: bool,
    pub folds: f32,
    pub automatic: bool,
    pub seconds: f32,
    carry: f32,
    drop_y: f32,
    speed: f32,
    grip: Option<usize>,
}
impl KnitLab {
    pub fn new() -> RenderResult<Self> {
        let mut model = LocalLocalAsset::new_local_sample(SIZE, SIZE, Detail::Far)?;
        model.set_cloth_enabled(false)?;
        let surface = KnitSurface::new(&mut model, 1., 0.12, 0.002)?;
        Ok(Self { model, surface })
    }
    pub fn adapter(&self) -> String {
        let a = self.model.renderer.adapter();
        format!("{} / {:?}", a.name, a.backend)
    }
}
impl KnitSurface {
    fn new(model: &mut LocalLocalAsset, side: f32, y0: f32, dy: f32) -> RenderResult<Self> {
        let samples = fit(model, side, y0, dy)?;
        let mut indices = Vec::with_capacity(6 * W * (H - 1));
        for r in 0..H - 1 {
            for c in 0..W {
                let i = (r * STRIDE + c) as u32;
                let j = i + STRIDE as u32;
                indices.extend_from_slice(&[i, i + 1, j, j, i + 1, j + 1]);
            }
        }
        let pass = KnitPass::new(&mut model.renderer, STRIDE * H, &indices)?;
        let mut lab = Self {
            dy,
            shear: Vec2::ZERO,
            pass,
            samples,
            sleeve: Sleeve::default(),
            points: vec![Vec3::ZERO; W * H],
            vertices: vec![KnitVertex::default(); STRIDE * H],
            cached: None,
            yaw: -0.22,
            span: 0.305,
            focus: 0.31,
            density: 1.04,
            ivory: false,
            wet: true,
            folds: 1.,
            automatic: true,
            seconds: 0.,
            carry: 0.,
            drop_y: 0.262,
            speed: 0.,
            grip: None,
        };
        lab.update_mesh();
        Ok(lab)
    }
    pub fn lift_mm(&self) -> f32 {
        self.sleeve.heights().iter().copied().fold(0., f32::max) * 1000.
    }
    pub fn grip_uv(&self) -> Option<[f32; 2]> {
        let i = if self.automatic {
            88 * W + 110
        } else {
            self.grip?
        };
        let dir = self.eye_dir();
        if self.sleeve.heights()[i] < 0.001
            || self.samples[i].dir.dot(dir) < -0.04
            || self.density == 0.
        {
            return None;
        }
        let p = (self.points[i] - self.target()) / self.span;
        Some([0.5 + p.dot(Vec3::Y.cross(dir)), 0.5 - p.y])
    }
    fn target(&self) -> Vec3 {
        Vec3::new(0.13, self.focus, -0.016)
    }
    fn eye_dir(&self) -> Vec3 {
        Vec3::new(self.yaw.sin(), 0., self.yaw.cos())
    }
    pub fn release(&mut self) {
        self.grip = None;
        self.sleeve.release();
    }
    pub fn reset(&mut self) {
        for sample in &mut self.samples {
            sample.run = 3.;
        }
        self.shear = Vec2::ZERO;
        self.release();
        self.sleeve = Sleeve::default();
        self.seconds = 0.;
        self.carry = 0.;
        self.drop_y = 0.262;
        self.speed = 0.;
        self.update_mesh();
    }
    /// Orthographic pick. Select the outermost sample in a 3 mm aperture.
    pub fn pick(&mut self, uv: [f32; 2]) -> bool {
        self.release();
        let dir = self.eye_dir();
        let right = Vec3::Y.cross(dir);
        let target = self.target() + self.span * ((uv[0] - 0.5) * right + (0.5 - uv[1]) * Vec3::Y);
        self.grip = self
            .points
            .iter()
            .enumerate()
            .filter(|(i, p)| {
                let d = **p - target;
                (4..H - 4).contains(&(i / W))
                    && d.dot(right).hypot(d.y) < 0.003
                    && self.samples[*i].dir.dot(dir) > -0.04
            })
            .max_by(|(_, a), (_, b)| a.dot(dir).total_cmp(&b.dot(dir)))
            .map(|(i, _)| i);
        if self.grip.is_some() {
            self.automatic = false;
        }
        self.grip.is_some()
    }
    pub fn drag(&mut self, distance_m: f32) -> RenderResult<()> {
        if let Some(i) = self.grip {
            self.sleeve.pull(i % W, i / W, distance_m)?;
        }
        Ok(())
    }
    pub fn advance(&mut self, dt: f32) -> RenderResult<()> {
        self.advance_internal(dt, true)
    }
    fn advance_internal(&mut self, dt: f32, solve: bool) -> RenderResult<()> {
        self.carry += dt.clamp(0., 0.1) * HZ;
        while self.carry >= 1. {
            self.carry -= 1.;
            self.seconds += 1. / HZ;
            if self.automatic {
                let phase = (self.seconds * TAU / 4.5).sin();
                if phase > 0. {
                    self.sleeve.pull(110, 88, 0.059 * phase)?;
                } else {
                    self.sleeve.release();
                }
            } else if self.grip.is_none() {
                self.sleeve.release();
            }
            if solve {
                self.sleeve.tick();
            }
            if self.wet {
                self.speed += (0.058 - self.speed) * 3. / HZ;
                self.drop_y -= self.speed / HZ;
                if self.drop_y < -0.07 {
                    self.drop_y = self.dy * (H - 1) as f32 + 0.05;
                    self.speed = 0.;
                }
            }
        }
        Ok(())
    }
    fn update_mesh(&mut self) {
        self.update_points();
        self.update_vertices(None);
    }
    fn update_points(&mut self) {
        let apex = if self.automatic {
            Some(88 * W + 110)
        } else {
            self.grip
        };
        for (i, p) in self.points.iter_mut().enumerate() {
            let q = &self.samples[i];
            let h = self.sleeve.heights()[i];
            // Secondary gathers follow the load, with a fade at the grip and support.
            let gather = if let Some(g) = apex.filter(|_| h > 0.0004) {
                let x = ((i % W + W + W / 2 - g % W) % W) as f32 - (W / 2) as f32;
                let y = (i / W) as f32 - (g / W) as f32;
                let amplitude = (h * 0.095).min(0.00125) * (x.hypot(y) * 0.12 - 0.42).clamp(0., 1.);
                amplitude * (9. * y.atan2(x) + 0.085 * y).sin()
            } else {
                0.
            };
            let [a, b, c, d] = neighbors(i);
            let meridian = self.samples[d].body - self.samples[c].body;
            let short = (1.
                - meridian.length()
                    / (if c == i || d == i {
                        self.dy
                    } else {
                        2. * self.dy
                    }))
            .clamp(0., 0.6);
            let shear = if h > 0.00001 && self.shear != Vec2::ZERO {
                let tangent = (self.samples[b].body - self.samples[a].body).normalize_or_zero();
                let wish = tangent * self.shear.x + meridian.normalize_or_zero() * self.shear.y;
                h * (wish - q.dir * q.dir.dot(wish))
            } else {
                Vec3::ZERO
            };
            let edge = (1. - (q.run - 1.).abs() * 3.).max(0.);
            let wrinkle = q.fold * (1. + 3. * short) + edge * edge * 0.0016;
            *p = q.body + q.dir * (h + self.folds * (wrinkle / (1. + 400. * h) + gather)) + shear;
        }
    }
    fn update_vertices(&mut self, saturation: Option<&[f32]>) -> StrainSummary {
        let p = &self.points;
        let mut stats = StrainSummary::default();
        for i in 0..W * H {
            let [a, b, c, d] = neighbors(i);
            let warp = p[b] - p[a];
            let weft = p[d] - p[c];
            let n = warp.cross(weft);
            let sample = &self.samples[i];
            let warp_len = warp.length();
            let weft_len = weft.length();
            let cross_len = n.length();
            let sx = warp_len / sample.rest_warp - 1.;
            let sy = weft_len / sample.rest_weft - 1.;
            let cosine = if warp_len * weft_len > 1e-14 {
                (warp.dot(weft) / (warp_len * weft_len)).clamp(-1., 1.)
            } else {
                0.
            };
            let shear = (cosine - sample.rest_shear).abs();
            let tensile = sx.max(sy).max(0.);
            let strain = (sx * sx + sy * sy + shear * shear).sqrt();
            if !self.sleeve.holes()[i] && [a, b, c, d].iter().all(|&j| !self.sleeve.holes()[j]) {
                stats.max_tensile = stats.max_tensile.max(tensile);
                stats.max_shear = stats.max_shear.max(shear);
                stats.sum_squared += strain * strain;
                stats.samples += 1;
            }
            let idx = i + i / W;
            let mut v = KnitVertex {
                run: self.samples[i].run,
                saturation: saturation.map_or(0., |wet| wet[i]).clamp(0., 1.),
                strain: strain.min(8.),
                position: p[i].to_array(),
                normal: if cross_len > 1e-10 {
                    (n / cross_len).to_array()
                } else {
                    sample.dir.to_array()
                },
                material: [
                    (i % W) as f32 / W as f32,
                    (i / W) as f32 * self.dy,
                    cross_len / self.samples[i].area,
                    (H - 1) as f32 * self.dy,
                ],
            };
            self.vertices[idx] = v;
            if i % W == 0 {
                v.material[0] = 1.;
                self.vertices[idx + W] = v;
            }
        }
        stats
    }
}
#[derive(Default)]
struct StrainSummary {
    max_tensile: f32,
    max_shear: f32,
    sum_squared: f32,
    samples: usize,
}
impl KnitLab {
    pub fn render(&mut self) -> RenderResult<RgbaImage> {
        let key = [self.yaw, self.focus, self.span];
        let fresh = self.cached != Some(key);
        if fresh {
            let target = self.target();
            self.model.draw(
                Camera {
                    target: target.to_array(),
                    eye: (target + self.eye_dir() * 1.5).to_array(),
                    up: Vec3::Y.to_array(),
                    vertical_span_m: self.span,
                    near_m: 0.02,
                    far_m: 4.,
                },
                RenderOptions::default(),
            )?;
        }
        self.update_mesh();
        self.pass.draw(
            &self.model.renderer,
            &self.vertices,
            [
                self.density,
                self.ivory as u8 as f32,
                self.wet as u8 as f32,
                self.drop_y,
            ],
            fresh,
        )?;
        self.cached = Some(key);
        self.model.renderer.capture()
    }
}

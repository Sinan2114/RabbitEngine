//! CPU proxy envelope: closed torso, swept linked limbs, hands/feet/head.
//! These components overlap at anatomical joints. This is not a watertight
//! whole-person scan or a model of sliding layered continuum tissue.
use super::{
    add, cross, dot, mix, mul, norm, sub, unit, BodyMetrics, BodyPart, BodyProfile, BodyRegion,
    Joint, NUM_JOINTS, V,
};
use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use std::f64::consts::TAU;

#[derive(Clone, Copy)]
enum Kind {
    Torso,
    Neck,
    Head,
    Arm(usize),
    Leg(usize),
    Hand(usize),
    Foot(usize),
}
#[derive(Clone, Copy)]
struct Curve {
    a: V,
    b: V,
    c: V,
    joined: bool,
    reference: V,
}
impl Curve {
    fn linear(a: V, c: V, reference: V) -> Self {
        Self {
            a,
            b: mix(a, c, 0.5),
            c,
            joined: false,
            reference,
        }
    }
    fn sample(self, t: f64) -> (V, V, V) {
        let ab = sub(self.b, self.a);
        let bc = sub(self.c, self.b);
        let l1 = norm(ab);
        let l2 = norm(bc);
        let s = t * (l1 + l2);
        let u = unit(ab);
        let v = unit(bc);
        let (p, d) = if !self.joined {
            (mix(self.a, self.c, t), unit(sub(self.c, self.a)))
        } else {
            // Tangent-continuous quadratic bevel at hinge. Its endpoints
            // remain on the two axial segments outside the bend neighborhood.
            let h = l1.min(l2) * 0.20;
            if s <= l1 - h {
                (add(self.a, mul(u, s)), u)
            } else if s >= l1 + h {
                (add(self.b, mul(v, s - l1)), v)
            } else {
                let q = (s - l1 + h) / (2. * h);
                let x = sub(self.b, mul(u, h));
                let y = add(self.b, mul(v, h));
                (
                    mix(mix(x, self.b, q), mix(self.b, y, q), q),
                    unit(mix(u, v, q)),
                )
            }
        };
        let axis = unit(sub(self.reference, mul(d, dot(d, self.reference))));
        (p, axis, unit(cross(d, axis)))
    }
}
#[derive(Clone, Copy)]
struct Point {
    t: f64,
    ru: f64,
    rv: f64,
    co: f64,
    si: f64,
    weights: [(usize, f64); 3],
    muscle: f64,
}
struct Tube {
    kind: Kind,
    first: usize,
    len: usize,
    first_index: usize,
    end_index: usize,
    points: Vec<Point>,
}
pub(super) struct Envelope {
    profile: BodyProfile,
    tubes: Vec<Tube>,
    base: Vec<[f32; 3]>,
    pub topology: SurfaceTopology,
    pub frame: SurfaceFrame,
    pub regions: Vec<BodyRegion>,
}
fn sample(k: Kind, t: f64) -> (f64, f64) {
    // Authored neutral profile cross-sections, in metres at reference height.
    // The points at each tube's ends are closed with separate poles.
    let table: &[(f64, f64, f64)] = match k {
        Kind::Torso => &[
            (0., 0., 0.),
            (0.08, 0.121, 0.083),
            (0.19, 0.168, 0.104),
            (0.30, 0.161, 0.102),
            (0.42, 0.125, 0.082),
            (0.54, 0.118, 0.079),
            (0.72, 0.151, 0.105),
            (0.89, 0.180, 0.090),
            (0.96, 0.106, 0.064),
            (1., 0., 0.),
        ],
        Kind::Neck => &[
            (0., 0., 0.),
            (0.12, 0.068, 0.054),
            (0.35, 0.052, 0.045),
            (0.80, 0.048, 0.045),
            (0.95, 0.055, 0.048),
            (1., 0., 0.),
        ],
        Kind::Head => &[
            (0., 0., 0.),
            (0.10, 0.047, 0.049),
            (0.25, 0.065, 0.077),
            (0.48, 0.077, 0.090),
            (0.70, 0.075, 0.088),
            (0.90, 0.054, 0.064),
            (1., 0., 0.),
        ],
        Kind::Arm(_) => &[
            (0., 0., 0.),
            (0.08, 0.051, 0.054),
            (0.22, 0.047, 0.045),
            (0.43, 0.033, 0.031),
            (0.53, 0.032, 0.030),
            (0.64, 0.039, 0.034),
            (0.84, 0.030, 0.025),
            (0.96, 0.021, 0.020),
            (1., 0., 0.),
        ],
        Kind::Leg(_) => &[
            (0., 0., 0.),
            (0.07, 0.084, 0.085),
            (0.21, 0.089, 0.083),
            (0.38, 0.063, 0.062),
            (0.50, 0.047, 0.049),
            (0.58, 0.047, 0.047),
            (0.68, 0.057, 0.050),
            (0.83, 0.043, 0.039),
            (0.94, 0.029, 0.028),
            (1., 0., 0.),
        ],
        Kind::Hand(_) => &[
            (0., 0., 0.),
            (0.15, 0.024, 0.025),
            (0.32, 0.021, 0.036),
            (0.66, 0.016, 0.034),
            (0.90, 0.012, 0.021),
            (1., 0., 0.),
        ],
        Kind::Foot(_) => &[
            (0., 0., 0.),
            (0.12, 0.037, 0.035),
            (0.34, 0.044, 0.035),
            (0.57, 0.050, 0.030),
            (0.79, 0.045, 0.024),
            (0.94, 0.035, 0.015),
            (1., 0., 0.),
        ],
    };
    for p in table.windows(2) {
        if t <= p[1].0 {
            let u = (t - p[0].0) / (p[1].0 - p[0].0);
            let q = u * u * (3. - 2. * u);
            return (
                p[0].1 * (1. - q) + p[1].1 * q,
                p[0].2 * (1. - q) + p[1].2 * q,
            );
        }
    }
    (0., 0.)
}
fn gauss(x: f64, c: f64, r: f64) -> f64 {
    (-((x - c) / r).powi(2)).exp()
}
fn weights(k: Kind, t: f64, co: f64, si: f64) -> ([(usize, f64); 3], f64) {
    let smooth_end = (t * 12.).min(1.) * ((1. - t) * 12.).min(1.);
    let p = match k {
        Kind::Torso => {
            let side = if co >= 0. { 0 } else { 1 };
            let gh = side + 3;
            let front = (-si).max(0.);
            let back = si.max(0.);
            [
                (
                    side,
                    gauss(t, 0.76, 0.14) * front * co.abs().sqrt() * smooth_end,
                ),
                (2, gauss(t, 0.44, 0.17) * front * smooth_end),
                (
                    gh,
                    gauss(t, 0.19, 0.15) * back * co.abs().sqrt() * smooth_end,
                ),
            ]
        }
        Kind::Arm(i) => [(9 + i, gauss(t, 0.22, 0.17) * smooth_end), (0, 0.), (0, 0.)],
        Kind::Leg(i) => [
            (5 + i, gauss(t, 0.22, 0.22) * smooth_end),
            (7 + i, gauss(t, 0.71, 0.18) * smooth_end),
            (3 + i, gauss(t, 0.10, 0.10) * smooth_end * 0.30),
        ],
        _ => [(0, 0.); 3],
    };
    let active_weight = match k {
        Kind::Arm(_) => gauss(t, 0.24, 0.14),
        Kind::Leg(_) => gauss(t, 0.23, 0.15) + gauss(t, 0.72, 0.15),
        _ => 0.,
    };
    (p, smooth_end * active_weight)
}
fn part(k: Kind, t: f64) -> BodyPart {
    match k {
        Kind::Torso => BodyPart::Torso,
        Kind::Neck => BodyPart::Neck,
        Kind::Head => BodyPart::Head,
        Kind::Arm(_) => {
            if t <= 0.54 {
                BodyPart::UpperArm
            } else {
                BodyPart::Forearm
            }
        }
        Kind::Leg(_) => {
            if t <= 0.53 {
                BodyPart::Thigh
            } else {
                BodyPart::Shin
            }
        }
        Kind::Hand(_) => BodyPart::Hand,
        Kind::Foot(_) => BodyPart::Foot,
    }
}
fn curve(k: Kind, j: &[V; NUM_JOINTS], s: f64) -> Curve {
    use Joint::*;
    let p = |i: Joint| j[i as usize];
    let x = [1., 0., 0.];
    let z = [0., 0., 1.];
    let up = unit(sub(p(Neck), p(Pelvis)));
    match k {
        Kind::Torso => Curve::linear(
            sub(p(Pelvis), mul(up, 0.13 * s)),
            add(p(Neck), mul(up, 0.012 * s)),
            x,
        ),
        Kind::Neck => Curve::linear(
            sub(p(Neck), mul(up, 0.075 * s)),
            sub(p(Head), mul(up, 0.012 * s)),
            x,
        ),
        Kind::Head => Curve::linear(
            sub(p(Head), mul(up, 0.102 * s)),
            add(p(Head), mul(up, 0.150 * s)),
            x,
        ),
        Kind::Arm(i) => {
            let q = if i == 0 {
                LeftShoulder as usize
            } else {
                RightShoulder as usize
            };
            let u = unit(sub(j[q + 1], j[q]));
            let v = unit(sub(j[q + 2], j[q + 1]));
            Curve {
                a: sub(j[q], mul(u, 0.043 * s)),
                b: j[q + 1],
                c: add(j[q + 2], mul(v, 0.015 * s)),
                joined: true,
                reference: z,
            }
        }
        Kind::Leg(i) => {
            let q = if i == 0 {
                LeftHip as usize
            } else {
                RightHip as usize
            };
            let u = unit(sub(j[q + 1], j[q]));
            let v = unit(sub(j[q + 2], j[q + 1]));
            Curve {
                a: sub(j[q], mul(u, 0.052 * s)),
                b: j[q + 1],
                c: add(j[q + 2], mul(v, 0.016 * s)),
                joined: true,
                reference: z,
            }
        }
        Kind::Hand(i) => {
            let q = if i == 0 {
                LeftWrist as usize
            } else {
                RightWrist as usize
            };
            let u = unit(sub(j[q + 1], j[q]));
            Curve::linear(
                sub(j[q], mul(u, 0.025 * s)),
                add(j[q + 1], mul(u, 0.012 * s)),
                z,
            )
        }
        Kind::Foot(i) => {
            let q = if i == 0 {
                LeftAnkle as usize
            } else {
                RightAnkle as usize
            };
            let a = add(j[q], [0., -0.026 * s, -0.073 * s]);
            let b = add(j[q + 1], [0., -0.003 * s, 0.016 * s]);
            Curve::linear(a, b, x)
        }
    }
}
fn f32v(v: V) -> [f32; 3] {
    v.map(|s| s as f32)
}
fn f64v(v: [f32; 3]) -> V {
    v.map(f64::from)
}
fn volume(p: &[[f32; 3]], indices: &[u32]) -> f64 {
    if indices.is_empty() {
        return 0.;
    }
    let origin = f64v(p[indices[0] as usize]);
    indices
        .chunks_exact(3)
        .map(|t| {
            let a = sub(f64v(p[t[0] as usize]), origin);
            let b = sub(f64v(p[t[1] as usize]), origin);
            let c = sub(f64v(p[t[2] as usize]), origin);
            dot(a, cross(b, c)) / 6.
        })
        .sum::<f64>()
}
impl Envelope {
    pub fn new(d: u8, profile: BodyProfile) -> Self {
        let kinds = [
            Kind::Torso,
            Kind::Neck,
            Kind::Head,
            Kind::Arm(0),
            Kind::Arm(1),
            Kind::Hand(0),
            Kind::Hand(1),
            Kind::Leg(0),
            Kind::Leg(1),
            Kind::Foot(0),
            Kind::Foot(1),
        ];
        let mut tubes = Vec::new();
        let mut regions: Vec<BodyRegion> = Vec::new();
        let mut ix = Vec::new();
        let mut total = 0usize;
        for kind in kinds {
            let (nr, na) = match (kind, d) {
                (Kind::Torso | Kind::Arm(_) | Kind::Leg(_), 2) => (80usize, 64usize),
                (_, 2) => (40, 48),
                (Kind::Torso | Kind::Arm(_) | Kind::Leg(_), 0) => (40usize, 32usize),
                (Kind::Torso | Kind::Arm(_) | Kind::Leg(_), _) => (20, 16),
                (_, 0) => (20, 24),
                _ => (10, 12),
            };
            let first = total;
            let first_index = ix.len();
            let len = nr * na + 2;
            total += len;
            let start = (first + len - 2) as u32;
            let end = (first + len - 1) as u32;
            let mut add_face = |triangle: &[u32], part: BodyPart| {
                let first_index = ix.len() as u32;
                ix.extend_from_slice(triangle);
                if let Some(r) = regions.last_mut() {
                    if r.part == part && r.first_index + r.index_count == first_index {
                        r.index_count += triangle.len() as u32;
                        return;
                    }
                }
                regions.push(BodyRegion {
                    part,
                    first_index,
                    index_count: triangle.len() as u32,
                });
            };
            let mut points = Vec::with_capacity(nr * na);
            for i in 0..nr {
                let t = (i + 1) as f64 / (nr + 1) as f64;
                let (ru, rv) = sample(kind, t);
                let width = profile.width();
                for j in 0..na {
                    let (si, co) = (TAU * j as f64 / na as f64).sin_cos();
                    let (weights, muscle) = weights(kind, t, co, si);
                    points.push(Point {
                        t,
                        ru: ru * width * profile.scale(),
                        rv: rv * width * profile.scale(),
                        co,
                        si,
                        weights,
                        muscle,
                    });
                }
            }
            for j in 0..na {
                add_face(
                    &[start, (first + (j + 1) % na) as u32, (first + j) as u32],
                    part(kind, 0.),
                );
            }
            for i in 0..nr - 1 {
                let p = part(kind, (i as f64 + 1.5) / (nr + 1) as f64);
                for j in 0..na {
                    let k = (j + 1) % na;
                    let a = (first + i * na + j) as u32;
                    let b = (first + i * na + k) as u32;
                    let c = (first + (i + 1) * na + j) as u32;
                    let d = (first + (i + 1) * na + k) as u32;
                    add_face(&[a, b, c, b, d, c], p);
                }
            }
            for j in 0..na {
                add_face(
                    &[
                        (first + (nr - 1) * na + j) as u32,
                        (first + (nr - 1) * na + (j + 1) % na) as u32,
                        end,
                    ],
                    part(kind, 1.),
                );
            }
            tubes.push(Tube {
                kind,
                first,
                len,
                first_index,
                end_index: ix.len(),
                points,
            });
        }
        let mesh_id = 0x5241_4242_424f_4400 + u64::from(d);
        Self {
            profile,
            tubes,
            base: vec![[0.; 3]; total],
            topology: SurfaceTopology {
                mesh_id,
                lod: d,
                vertex_count: total as u32,
                indices: ix,
            },
            frame: SurfaceFrame {
                mesh_id,
                time_s: 0.,
                positions: vec![[0.; 3]; total],
                normals: vec![[0.; 3]; total],
            },
            regions,
        }
    }
    pub fn update(&mut self, pose: &[V; NUM_JOINTS], m: &BodyMetrics) -> f64 {
        let mut error = 0_f64;
        self.frame.time_s = m.time_s;
        let pos = &mut self.frame.positions;
        for tube in &self.tubes {
            let curve = curve(tube.kind, pose, self.profile.scale());
            let mut last_t = -1.;
            let mut p = [0.; 3];
            let mut u = p;
            let mut v = p;
            for (i, q) in tube.points.iter().enumerate() {
                if q.t != last_t {
                    (p, u, v) = curve.sample(q.t);
                    last_t = q.t;
                }
                let ratio = match tube.kind {
                    Kind::Arm(k) => m.upper_arms[k].belly_radius_m / 0.023,
                    Kind::Leg(k) if q.t < 0.51 => m.thighs[k].belly_radius_m / 0.038,
                    Kind::Leg(k) => m.calves[k].belly_radius_m / 0.028,
                    _ => 1.,
                };
                let ratio = if ratio > 0. {
                    ratio.clamp(0.84, 1.18)
                } else {
                    1.
                };
                let radius_factor = 1. + (ratio - 1.) * q.muscle;
                let rest = add(
                    p,
                    add(
                        mul(u, q.co * q.ru * radius_factor),
                        mul(v, q.si * q.rv * radius_factor),
                    ),
                );
                let mut offset = [0.; 3];
                for (k, w) in q.weights {
                    offset = add(offset, mul(m.tissues[k].displacement_m, w));
                }
                self.base[tube.first + i] = f32v(rest);
                pos[tube.first + i] = f32v(add(rest, offset));
            }
            let a = tube.first + tube.len - 2;
            let b = a + 1;
            self.base[a] = f32v(curve.a);
            self.base[b] = f32v(curve.c);
            pos[a] = self.base[a];
            pos[b] = self.base[b];
            let ix = &self.topology.indices[tube.first_index..tube.end_index];
            let target = volume(&self.base, ix);
            let current = volume(pos, ix);
            // Correct total shell volume *relative to this pose and actuator
            // state*, not volume of individual organs or the entire person.
            // An affine X stretch has determinant target/current and hence
            // restores signed volume. The centers remain in the same rig frame.
            if target > 1e-10 && current > 1e-10 {
                let f = (target / current).clamp(0.88, 1.12);
                let center = (curve.a[0] + curve.c[0]) * 0.5;
                if (f - 1.).abs() > 1e-8 {
                    for p in &mut pos[tube.first..tube.first + tube.len] {
                        p[0] = (center + (f64::from(p[0]) - center) * f) as f32;
                    }
                }
                let got = volume(pos, ix);
                error = error.max((got / target - 1.).abs());
            } else {
                error = 1.;
            }
        }
        let normals = &mut self.frame.normals;
        normals.fill([0.; 3]);
        for t in self.topology.indices.chunks_exact(3) {
            let [a, b, c] = t.map_index();
            let x = f64v(pos[a]);
            let y = f64v(pos[b]);
            let z = f64v(pos[c]);
            let n = f32v(cross(sub(y, x), sub(z, x)));
            for i in [a, b, c] {
                for k in 0..3 {
                    normals[i][k] += n[k];
                }
            }
        }
        for n in normals {
            let l = (n.iter().map(|x| x * x).sum::<f32>()).sqrt();
            if l > 1e-15 {
                for v in n {
                    *v /= l;
                }
            } else {
                *n = [0., 1., 0.];
            }
        }
        error
    }
}
trait IndexTriangle {
    fn map_index(&self) -> [usize; 3];
}
impl IndexTriangle for [u32] {
    fn map_index(&self) -> [usize; 3] {
        [self[0] as usize, self[1] as usize, self[2] as usize]
    }
}

use crate::{ArmMetrics, Detail, LOWER_M, UPPER_M};
use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use std::f64::consts::TAU;

#[derive(Clone, Copy)]
struct Ring {
    s: f64, // axial rest coordinate; poles close the ends
    base: f64,
    flex: f64,
    ext: f64,
    crease: f64,
    width: f64,
    patch_weight: f64,
}

pub(super) struct Skin {
    rings: Vec<Ring>,
    angles: Vec<(f64, f64, f64, f64, f64)>,
    pub topology: SurfaceTopology,
    pub frame: SurfaceFrame,
}

fn gauss(x: f64, center: f64, width: f64) -> f64 {
    (-((x - center) / width).powi(2)).exp()
}

// A C1 arc joins the two bones. Its radius exceeds the local skin envelope.
// Flat skinning a tight hinge collapses the inside and stretches the outside.
fn center(s: f64, angle: f64) -> (f64, f64, f64) {
    let h = 0.057 * (angle * 0.5).tan();
    let d = s - UPPER_M;
    if d <= -h {
        return (0., -s, 0.);
    }
    if d >= h {
        return (d * angle.sin(), -UPPER_M - d * angle.cos(), angle);
    }
    let phi = angle * (d + h) / (2. * h);
    (
        0.057 * (1. - phi.cos()),
        -UPPER_M + h - 0.057 * phi.sin(),
        phi,
    )
}

impl Skin {
    pub fn new(detail: Detail) -> Self {
        let (nr, na, lod) = match detail {
            Detail::Close => (76usize, 48usize, 0u8),
            Detail::Far => (38, 24, 1),
        };
        let mesh_id = 0x5241_4242_4152_4d00 + lod as u64;
        let start = -0.045;
        let end = UPPER_M + LOWER_M + 0.014;
        let mut rings = Vec::with_capacity(nr);
        for i in 0..nr {
            let s = start + (end - start) * (i as f64 + 1.) / (nr as f64 + 1.);
            // Arm envelope: deltoid cap, two longitudinal bellies, forearm, wrist.
            let cap = if s < 0.01 {
                (1. - ((s - 0.01) / 0.055).powi(2)).max(0.).sqrt()
            } else if s > UPPER_M + LOWER_M {
                (1. - ((s - UPPER_M - LOWER_M) / 0.014).powi(2))
                    .max(0.)
                    .sqrt()
            } else {
                1.
            };
            rings.push(Ring {
                s,
                base: cap
                    * (0.024
                        + 0.022 * gauss(s, 0.01, 0.068)
                        + 0.008 * gauss(s, 0.16, 0.12)
                        + 0.012 * gauss(s, UPPER_M + 0.07, 0.08)),
                flex: cap * gauss(s, 0.155, 0.083),
                ext: cap * gauss(s, 0.13, 0.097),
                crease: gauss(s, UPPER_M, 0.008) - 0.36 * gauss(s, UPPER_M + 0.014, 0.009),
                patch_weight: gauss(s, UPPER_M + 0.095, 0.022),
                width: 0.95 - 0.12 * gauss(s, UPPER_M + LOWER_M - 0.035, 0.065),
            });
        }
        let angles = (0..na)
            .map(|j| {
                let (sin, cos) = (TAU * j as f64 / na as f64).sin_cos();
                (
                    cos,
                    sin,
                    ((cos + 1.) * 0.5).powi(3),
                    ((1. - cos) * 0.5).powi(2),
                    (-8.0 * (1.0 - sin)).exp(),
                )
            })
            .collect();
        let count = nr * na + 2;
        let (first, last) = ((count - 2) as u32, (count - 1) as u32);
        let mut indices = Vec::with_capacity(6 * nr * na);
        for j in 0..na {
            let k = (j + 1) % na;
            indices.extend_from_slice(&[first, k as u32, j as u32]);
            for i in 0..nr - 1 {
                let (a, b, c, d) = (
                    (i * na + j) as u32,
                    (i * na + k) as u32,
                    ((i + 1) * na + j) as u32,
                    ((i + 1) * na + k) as u32,
                );
                indices.extend_from_slice(&[a, b, c, b, d, c]);
            }
            indices.extend_from_slice(&[
                ((nr - 1) * na + j) as u32,
                ((nr - 1) * na + k) as u32,
                last,
            ]);
        }
        Self {
            rings,
            angles,
            topology: SurfaceTopology {
                mesh_id,
                lod,
                vertex_count: count as u32,
                indices,
            },
            frame: SurfaceFrame {
                mesh_id,
                time_s: 0.,
                positions: vec![[0.; 3]; count],
                normals: vec![[0.; 3]; count],
            },
        }
    }

    pub fn update(&mut self, angle: f64, m: ArmMetrics, time: f64) {
        self.frame.time_s = time;
        let pos = &mut self.frame.positions;
        let n = self.angles.len();
        for (i, r) in self.rings.iter().enumerate() {
            let (x, y, phi) = center(r.s, angle);
            let (sn, cs) = phi.sin_cos();
            for (j, &(co, si, front, back, patch_weight)) in self.angles.iter().enumerate() {
                let muscle = r.flex * m.flexor.belly_radius_m * front * 0.82
                    + r.ext * m.extensor.belly_radius_m * back * 0.65;
                // Kinematic compression crease, not a skin-contact solver.
                let fold = 0.0025 * (angle / 2.4).powi(2) * r.crease * front;
                let radius = r.base + muscle - fold;
                // Material-fixed pressure field on +Z-facing forearm; move along radial unit direction.
                let indent = m.skin_indentation_m * r.patch_weight * patch_weight;
                pos[i * n + j] = [
                    (x + (radius - indent) * co * cs) as f32,
                    (y + (radius - indent) * co * sn) as f32,
                    ((radius * r.width - indent) * si) as f32,
                ];
            }
        }
        let v = pos.len();
        pos[v - 2] = [0., 0.045, 0.];
        let (x, y, _) = center(UPPER_M + LOWER_M + 0.014, angle);
        pos[v - 1] = [x as f32, y as f32, 0.];
        let normals = &mut self.frame.normals;
        normals.fill([0.; 3]);
        for tri in self.topology.indices.chunks_exact(3) {
            let [a, b, c] = [tri[0] as usize, tri[1] as usize, tri[2] as usize];
            let u = sub(pos[b], pos[a]);
            let v = sub(pos[c], pos[a]);
            let cross = [
                u[1] * v[2] - u[2] * v[1],
                u[2] * v[0] - u[0] * v[2],
                u[0] * v[1] - u[1] * v[0],
            ];
            for i in [a, b, c] {
                for (n, v) in normals[i].iter_mut().zip(cross) {
                    *n += v;
                }
            }
        }
        for n in normals {
            let inv = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().recip();
            for v in n {
                *v *= inv;
            }
        }
    }
}
fn sub(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

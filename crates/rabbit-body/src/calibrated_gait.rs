//! Explicit WBDS-aggregate-conditioned procedural gait, not a measured pose replay.
//! Sagittal target interpolation + in-place contact path + two-link IK. No
//! reference force, mesh collisions, clinical inference, or sample fitting loop.
use crate::{
    full_body::two_link,
    math::{sub, V},
    AnatomyProfile, GaitReference, GaitVariable,
};
use std::f64::consts::PI;

pub(crate) const STANCE_FRACTION: f64 = 0.60;
const DOUBLE_SUPPORT: f64 = STANCE_FRACTION - 0.5;
const PERIOD_POINTS: usize = 100;
/// Centered-slope periodic cubic interpolation over the reference mean, with
/// the two reported seam samples averaged once. This is a target curve, not a
/// participant trajectory or biomechanical parameter estimate.
#[derive(Clone)]
pub(crate) struct ReferenceCycle {
    knots_rad: [[f64; PERIOD_POINTS]; 3],
}
impl ReferenceCycle {
    pub(crate) fn new(r: &GaitReference) -> Self {
        let knots_rad = [
            GaitVariable::HipFlexion,
            GaitVariable::KneeFlexion,
            GaitVariable::AnkleDorsiflexion,
        ]
        .map(|v| {
            let b = r.band(v);
            std::array::from_fn(|i| {
                if i == 0 {
                    (0.5 * (b[0].mean_deg + b[100].mean_deg)).to_radians()
                } else {
                    b[i].mean_deg.to_radians()
                }
            })
        });
        Self { knots_rad }
    }
    fn angles(&self, p: f64) -> V {
        let q = p.rem_euclid(1.) * PERIOD_POINTS as f64;
        let j = (q.floor() as usize).min(PERIOD_POINTS - 1);
        let u = q - j as f64;
        let mut a = self.knots_rad.map(|k| {
            let p0 = k[(j + PERIOD_POINTS - 1) % PERIOD_POINTS];
            let p1 = k[j];
            let p2 = k[(j + 1) % PERIOD_POINTS];
            let p3 = k[(j + 2) % PERIOD_POINTS];
            cubic(p1, p2, 0.5 * (p2 - p0), 0.5 * (p3 - p1), u)
        });
        // The hinge IK cannot represent knee hyperextension. Smooth positive
        // bend floor keeps the two-link Jacobian away from exact singularity.
        a[1] = soft_max(a[1], 0.5_f64.to_radians(), 0.15_f64.to_radians());
        a
    }
}
fn cubic(a: f64, b: f64, m0: f64, m1: f64, t: f64) -> f64 {
    let t2 = t * t;
    let t3 = t2 * t;
    (2. * t3 - 3. * t2 + 1.) * a
        + (t3 - 2. * t2 + t) * m0
        + (-2. * t3 + 3. * t2) * b
        + (t3 - t2) * m1
}
fn smooth(x: f64) -> f64 {
    let t = x.clamp(0., 1.);
    t * t * (3. - 2. * t)
}
fn soft_max(a: f64, b: f64, eps: f64) -> f64 {
    0.5 * (a + b + (a - b).hypot(eps))
}
fn soft_min(a: f64, b: f64, eps: f64) -> f64 {
    0.5 * (a + b - (a - b).hypot(eps))
}
pub(crate) fn pitch_vector(v: V, pitch: f64) -> V {
    let (s, c) = pitch.sin_cos();
    [v[0], c * v[1] + s * v[2], c * v[2] - s * v[1]]
}

#[derive(Clone, Copy)]
struct Leg {
    hip: V,
    ankle: V,
    l1: f64,
    l2: f64,
    scale: f64,
    floor_y: f64,
    heel: V,
    fore: V,
}
impl Leg {
    fn new(a: &AnatomyProfile, k: usize) -> Self {
        let i = 13 + 4 * k;
        let ix = 10 + 3 * k;
        let r = &a.rest_joints_m;
        let scale = a.body.height_m / 1.68;
        let ankle = r[i + 2];
        let toe = r[i + 3];
        // Floor-normalized model imports usually place the ankle ~0.06–0.10m
        // above the plane. For outlying imported landmarks infer local rest
        // floor from bounded proxy sole thickness rather than changing geometry.
        let sole_depth = ankle[1].clamp(0.035 * scale, 0.13 * scale);
        let floor_y = ankle[1] - sole_depth;
        let toe_d = sub(toe, ankle);
        let heel_z = -0.42 * toe_d[2].abs().max(0.10 * scale);
        Self {
            hip: r[i],
            ankle,
            l1: a.segments[ix].length_m,
            l2: a.segments[ix + 1].length_m,
            scale,
            floor_y,
            heel: [0., -sole_depth, heel_z],
            fore: [toe_d[0], -sole_depth, toe_d[2]],
        }
    }
    fn support(self, pitch: f64) -> Sole {
        let h = pitch_vector(self.heel, pitch);
        let f = pitch_vector(self.fore, pitch);
        // Smooth approximation to the lower endpoint. This is a geometric
        // virtual heel/toe sole roller, not a mesh collision or force model.
        let eps = 0.0008 * self.scale;
        // Height keeps the nonpenetrating lower endpoint bound. A virtual
        // belt pivot is a *separate* smooth roller coordinate; using the same
        // near-hard minimum for its horizontal offset would move the ankle
        // by a foot length in one tick as pitch crosses zero. Roll through
        // an angular transition (0.25 rad characteristic width) instead.
        let w = 0.5 * (1. - (pitch / 0.25).tanh());
        Sole {
            ankle_y: self.floor_y - soft_min(h[1], f[1], eps),
            offset_z: h[2] * (1. - w) + f[2] * w,
            min_y: h[1].min(f[1]),
            offset_x: h[0] * (1. - w) + f[0] * w,
        }
    }
    fn endpoint(self, q: V) -> f64 {
        let a = q[0];
        let shin = q[0] - q[1];
        let pitch = (shin + q[2]).clamp(-PI / 3., PI / 3.);
        self.hip[2] + self.l1 * a.sin() + self.l2 * shin.sin() + self.support(pitch).offset_z
    }
    fn drop(self, span_sq: f64, dx: f64, dz: f64) -> f64 {
        // Degenerate externally specified profiles can make an ideal reference
        // span unreachable. Preserve bounded finite IK; diagnostics reveal
        // actual rather than commanded contact clearance.
        (span_sq - dx * dx - dz * dz)
            .max((0.20 * (self.l1 + self.l2)).powi(2))
            .sqrt()
    }
    fn span_sq(self, knee: f64) -> f64 {
        self.l1 * self.l1 + self.l2 * self.l2 + 2. * self.l1 * self.l2 * knee.cos()
    }
}
#[derive(Clone, Copy)]
struct Sole {
    ankle_y: f64,
    offset_z: f64,
    min_y: f64,
    offset_x: f64,
}
/// In-place treadmill mode: stance support point translates monotonically
/// from the geometry-derived initial-contact endpoint to toe-off endpoint.
/// Cubic Hermite return matches both the value and the stance slope at seams.
fn contact_path(start: f64, end: f64, p: f64) -> f64 {
    let slope = (end - start) / STANCE_FRACTION;
    if p < STANCE_FRACTION {
        start + slope * p
    } else {
        let duration = 1. - STANCE_FRACTION;
        let u = (p - STANCE_FRACTION) / duration;
        cubic(end, start, slope * duration, slope * duration, u)
    }
}
#[derive(Clone, Copy)]
pub(crate) struct CalibratedTarget {
    pub pelvis_y: f64,
    pub ankles: [V; 2],
    pub pitch: [f64; 2],
}
/// Compute target ankle positions and pelvis height in model-space metres.
/// A stance leg target span follows desired knee flexion. In double support,
/// blend support hips, limit to reachable stance length, then solve exact segment
/// lengths. Swing uses a bounded smooth clearance gate. The target ankle angle
/// receives a short fixed-point geometric correction based on actual shin pose.
pub(crate) fn target(
    a: &AnatomyProfile,
    r: &ReferenceCycle,
    phase: f64,
    pelvis_x: f64,
    pelvis_z: f64,
) -> CalibratedTarget {
    let legs = [Leg::new(a, 0), Leg::new(a, 1)];
    let p = [phase.rem_euclid(1.), (phase + 0.5).rem_euclid(1.)];
    let q = p.map(|t| r.angles(t));
    let stance = p.map(|t| t < STANCE_FRACTION);
    let plant = legs.map(|l| {
        [
            l.endpoint(r.angles(0.)),
            l.endpoint(r.angles(STANCE_FRACTION)),
        ]
    });
    let path = std::array::from_fn::<_, 2, _>(|k| contact_path(plant[k][0], plant[k][1], p[k]));
    let hip_offset = legs.map(|l| l.hip[1] - a.rest_joints_m[0][1]);
    let scale = a.body.height_m / 1.68;
    let mut pitch = q.map(|j| (j[0] - j[1] + j[2]).clamp(-PI / 3., PI / 3.));
    let mut out = CalibratedTarget {
        pelvis_y: a.rest_joints_m[0][1],
        ankles: legs.map(|l| l.ankle),
        pitch,
    };
    // Fixed solve budget, no data-specific iteration selection or mesh scan.
    for pass in 0..4 {
        let sole = std::array::from_fn::<_, 2, _>(|k| legs[k].support(pitch[k]));
        let az = std::array::from_fn::<_, 2, _>(|k| path[k] - sole[k].offset_z);
        let dx = std::array::from_fn::<_, 2, _>(|k| {
            legs[k].ankle[0] - (legs[k].hip[0] + pelvis_x - a.rest_joints_m[0][0])
        });
        let dz = std::array::from_fn::<_, 2, _>(|k| {
            az[k] - (legs[k].hip[2] + pelvis_z - a.rest_joints_m[0][2])
        });
        let dy = std::array::from_fn::<_, 2, _>(|k| {
            legs[k].drop(legs[k].span_sq(q[k][1]), dx[k], dz[k])
        });
        let root = std::array::from_fn::<_, 2, _>(|k| sole[k].ankle_y + dy[k] - hip_offset[k]);
        // phase 0..10%: left leading, right trailing; 50..60% inverse.
        let mut y = if p[0] < DOUBLE_SUPPORT {
            let w = smooth(p[0] / DOUBLE_SUPPORT);
            root[1] * (1. - w) + root[0] * w
        } else if p[1] < DOUBLE_SUPPORT {
            let w = smooth(p[1] / DOUBLE_SUPPORT);
            root[0] * (1. - w) + root[1] * w
        } else if stance[0] {
            root[0]
        } else {
            root[1]
        };
        // Reach anticipation: prepare for the landing constraint continuously
        // over the last 12% of the cycle, then release the take-off constraint
        // over the first 10% after toe-off. A new support must not suddenly
        // teleport the pelvis down to make the approaching foot reachable.
        for k in 0..2 {
            let w = if stance[k] {
                1.
            } else if p[k] > 0.88 {
                smooth((p[k] - 0.88) / 0.12)
            } else if p[k] < 0.70 {
                smooth((0.70 - p[k]) / 0.10)
            } else {
                0.
            };
            if w > 0. {
                let max_drop = legs[k].drop(
                    (legs[k].l1 + legs[k].l2 - 0.0001 * scale).powi(2),
                    dx[k],
                    dz[k],
                );
                let constrained = soft_min(
                    y,
                    sole[k].ankle_y + max_drop - hip_offset[k],
                    0.0005 * scale,
                );
                y += w * (constrained - y);
            }
        }
        let ankles = std::array::from_fn::<_, 2, _>(|k| {
            let ground = sole[k].ankle_y;
            let ay = if stance[k] {
                ground
            } else {
                let u = (p[k] - STANCE_FRACTION) / (1. - STANCE_FRACTION);
                let gate = smooth(u / 0.12) * smooth((1. - u) / 0.12);
                let ideal = y + hip_offset[k] - dy[k];
                let clearance = 0.015 * scale * (PI * u).sin().powi(2);
                ground + gate * soft_max(ideal - ground, clearance, 0.001 * scale)
            };
            [legs[k].ankle[0], ay, az[k]]
        });
        out = CalibratedTarget {
            pelvis_y: y,
            ankles,
            pitch,
        };
        if pass < 3 {
            for k in 0..2 {
                let hip = [
                    legs[k].hip[0] + pelvis_x - a.rest_joints_m[0][0],
                    y + hip_offset[k],
                    legs[k].hip[2] + pelvis_z - a.rest_joints_m[0][2],
                ];
                let (knee, ankle) = two_link(hip, ankles[k], legs[k].l1, legs[k].l2);
                let shank = sub(ankle, knee);
                let actual_pitch = (shank[2].atan2(-shank[1]) + q[k][2]).clamp(-PI / 3., PI / 3.);
                pitch[k] = 0.5 * (pitch[k] + actual_pitch);
            }
        }
    }
    out
}
/// Model sole diagnostic: signed lower virtual endpoint clearance, approximate
/// corresponding belt-support point. Negative is penetration of the proxy.
pub(crate) fn sole_diagnostic(a: &AnatomyProfile, k: usize, ankle: V, pitch: f64) -> (f64, V) {
    let l = Leg::new(a, k);
    let s = l.support(pitch);
    (
        ankle[1] + s.min_y - l.floor_y,
        [
            ankle[0] + s.offset_x,
            ankle[1] + s.min_y,
            ankle[2] + s.offset_z,
        ],
    )
}

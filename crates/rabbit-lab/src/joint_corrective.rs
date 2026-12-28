//! Original, bounded pose-space correction of the existing limb skinning.
//! No external shape keys or anatomy geometry. All lengths derive from the
//! imported model's canonical rest landmarks and actual skin influences.
use glam::{Mat3, Quat, Vec3};
use rabbit_body::{
    joint_bend_correctives, Joint, JointBendCorrective, BEND_CORRECTIVE_JOINTS, NUM_JOINTS,
};
use rabbit_render::RenderResult;
use serde_json::{json, Value};

const COUNT: usize = 4;
#[derive(Clone, Copy, Debug)]
struct JointBinding {
    joint: Joint,
    proximal: usize,
    distal: usize,
    pivot: Vec3,
    axis: Vec3,
    axial_support: f32,
    radial_support: f32,
    cap_m: f32,
}
#[derive(Clone, Debug)]
pub(crate) struct CorrectiveBinding {
    rest: [[f32; 3]; NUM_JOINTS],
    joints: [JointBinding; COUNT],
}
/// Cached per-vertex rest-space data. At most one nearby joint may own a
/// vertex; adjacent joint supports cannot overlap along ordinary limbs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct BindInfluence {
    joint: usize,
    mix: f32,
    gain: f32,
    grad_gain: Vec3,
    radial: Vec3,
}
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct RegionWeights {
    pub flexion: f32,
    pub forearm: f32,
}
#[derive(Clone, Copy)]
struct JointPose {
    binding: JointBinding,
    q0: Quat,
    q1: Quat,
    m0: Mat3,
    m1: Mat3,
    amount: f32,
}
#[derive(Clone)]
pub(crate) struct CorrectivePose {
    bends: [JointBendCorrective; COUNT],
    joints: [JointPose; COUNT],
}
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct CorrectionStats {
    max_m: f32,
    sum_squared: f64,
    count: usize,
}
impl CorrectionStats {
    pub fn record(&mut self, delta: Vec3) {
        let q = delta.length_squared();
        if q > 1e-16 && q.is_finite() {
            self.count += 1;
            self.max_m = self.max_m.max(q.sqrt());
            self.sum_squared += f64::from(q);
        }
    }
}
fn smooth01(x: f32) -> f32 {
    let x = x.clamp(0., 1.);
    x * x * (3. - 2. * x)
}
/// Compact C1 radial/axial support and derivative with respect to distance.
fn compact(distance: f32, radius: f32) -> (f32, f32) {
    let u = (distance / radius).clamp(0., 1.);
    (1. - smooth01(u), -6. * u * (1. - u) / radius)
}
fn outer(a: Vec3, b: Vec3) -> Mat3 {
    Mat3::from_cols(a * b.x, a * b.y, a * b.z)
}
impl CorrectiveBinding {
    pub fn new(rest: [[f32; 3]; NUM_JOINTS]) -> RenderResult<Self> {
        // Also checks finite/nondegenerate adjacent segments through the
        // exact body-authoritative bend-angle API. Unsupported bindings
        // remain opted out, not silently guessed from world coordinates.
        joint_bend_correctives(&rest, &rest)?;
        let mut joints = Vec::with_capacity(COUNT);
        for joint in BEND_CORRECTIVE_JOINTS {
            let proximal = rabbit_body::SEGMENT_PAIRS
                .iter()
                .position(|&(_, end)| end == joint)
                .ok_or("missing proximal corrective segment")?;
            let distal = rabbit_body::SEGMENT_PAIRS
                .iter()
                .position(|&(start, _)| start == joint)
                .ok_or("missing distal corrective segment")?;
            let (a, _) = rabbit_body::SEGMENT_PAIRS[proximal];
            let (_, c) = rabbit_body::SEGMENT_PAIRS[distal];
            let pivot = Vec3::from_array(rest[joint as usize]);
            let p = pivot - Vec3::from_array(rest[a as usize]);
            let d = Vec3::from_array(rest[c as usize]) - pivot;
            let length = p.length().min(d.length());
            if !length.is_finite() || length < 0.015 {
                return Err("degenerate corrective bind segment".into());
            }
            let axis = (p.normalize() + d.normalize())
                .try_normalize()
                .ok_or("folded corrective bind axis")?;
            joints.push(JointBinding {
                joint,
                proximal,
                distal,
                pivot,
                axis,
                axial_support: 0.36 * length,
                radial_support: 0.46 * length,
                cap_m: (0.06 * length).min(0.018),
            });
        }
        Ok(Self {
            rest,
            joints: joints.try_into().map_err(|_| "corrective joint count")?,
        })
    }
    fn weights(j: &JointBinding, ids: [usize; 4], weights: [f32; 4]) -> (f32, f32) {
        let mut a = 0.;
        let mut b = 0.;
        for (i, w) in ids.into_iter().zip(weights) {
            if i == j.proximal {
                a += w;
            }
            if i == j.distal {
                b += w;
            }
        }
        (a, b)
    }
    fn locality(j: &JointBinding, p: Vec3) -> (f32, Vec3, Vec3) {
        let x = p - j.pivot;
        let v = x.dot(j.axis);
        let radial = x - j.axis * v;
        let r = radial.length();
        let (ax, dax) = compact(v.abs(), j.axial_support);
        let (rad, drad) = compact(r, j.radial_support);
        let g = j.axis * (dax * v.signum() * rad)
            + radial.try_normalize().unwrap_or(Vec3::ZERO) * (drad * ax);
        (ax * rad, g, radial)
    }
    pub fn influence(&self, p: Vec3, ids: [usize; 4], weights: [f32; 4]) -> Option<BindInfluence> {
        let mut best: Option<BindInfluence> = None;
        for (index, j) in self.joints.iter().enumerate() {
            let (a, b) = Self::weights(j, ids, weights);
            let sum = a + b;
            if a <= 1e-5 || b <= 1e-5 || sum <= 1e-5 {
                continue;
            }
            let mix = b / sum;
            let pair = sum.min(1.) * 4. * mix * (1. - mix);
            let (loc, grad, radial) = Self::locality(j, p);
            let gain = pair * loc;
            if gain <= 1e-5 {
                continue;
            }
            let influence = BindInfluence {
                joint: index,
                mix,
                gain,
                grad_gain: grad * pair,
                radial,
            };
            if best.is_none_or(|x| gain > x.gain) {
                best = Some(influence);
            }
        }
        best
    }
    /// Region weights are independent of whether skin geometry correction is
    /// enabled. No uniform face/torso or unrelated material mask, no anatomy
    /// painted into textures. Single-weight vertices may still be flexion skin.
    pub fn regions(&self, p: Vec3, ids: [usize; 4], weights: [f32; 4]) -> RegionWeights {
        let mut flexion = 0f32;
        let mut forearm = 0f32;
        for j in &self.joints {
            let (a, b) = Self::weights(j, ids, weights);
            let (loc, _, _) = Self::locality(j, p);
            flexion = flexion.max((a + b).min(1.) * loc);
            if matches!(j.joint, Joint::LeftElbow | Joint::RightElbow) {
                let (_, end) = rabbit_body::SEGMENT_PAIRS[j.distal];
                let axis = Vec3::from_array(self.rest[end as usize]) - j.pivot;
                let u = (p - j.pivot).dot(axis) / axis.length_squared();
                let window = smooth01(u / 0.16) * smooth01((1. - u) / 0.16);
                forearm = forearm.max(b * window);
            }
        }
        RegionWeights {
            flexion: flexion.clamp(0., 1.),
            forearm: forearm.clamp(0., 1.) * (1. - flexion.clamp(0., 1.)),
        }
    }
    pub fn pose(
        &self,
        current: &[[f32; 3]; NUM_JOINTS],
        rotations: &[Quat; 16],
    ) -> RenderResult<CorrectivePose> {
        let bends = joint_bend_correctives(&self.rest, current)?;
        let joints = std::array::from_fn(|i| {
            let binding = self.joints[i];
            let q0 = rotations[binding.proximal];
            let mut q1 = rotations[binding.distal];
            if q0.dot(q1) < 0. {
                q1 = -q1;
            }
            JointPose {
                binding,
                q0,
                q1,
                m0: Mat3::from_quat(q0),
                m1: Mat3::from_quat(q1),
                amount: (bends[i].weight as f32).clamp(0., 1.),
            }
        });
        Ok(CorrectivePose { bends, joints })
    }
}
impl CorrectivePose {
    fn evaluation(&self, bind: BindInfluence, gradient: bool) -> (Vec3, Mat3) {
        let j = self.joints[bind.joint];
        if j.amount <= 0. || bind.gain <= 0. {
            return (Vec3::ZERO, Mat3::ZERO);
        }
        // Hemisphere-corrected normalized rotation interpolation preserves
        // radial size lost by blending two differently rotated vectors.
        // We only correct the local radial component, never move the joint
        // centre or replace global skinning/axial length alignment.
        let q = j.q0.lerp(j.q1, bind.mix).normalize();
        let diff = Mat3::from_quat(q) - (j.m0 * (1. - bind.mix) + j.m1 * bind.mix);
        let base = diff * bind.radial;
        let raw = base * (bind.gain * j.amount);
        // Smooth saturating norm with explicit maximum based on adjacent
        // actual segment length. C1 falloff is zero at support boundaries.
        let cap = j.binding.cap_m;
        let s = (1. + raw.length_squared() / (cap * cap)).sqrt().recip();
        let delta = raw * s;
        if !gradient {
            return (delta, Mat3::ZERO);
        }
        let projector = Mat3::IDENTITY - outer(j.binding.axis, j.binding.axis);
        let jac = (diff * projector * bind.gain + outer(base, bind.grad_gain)) * j.amount;
        // Exact derivative of the bounded vector for locally fixed imported
        // skin weights. The original weights themselves remain unmodified.
        let saturation = Mat3::IDENTITY * s - outer(raw, raw) * (s * s * s / (cap * cap));
        (delta, saturation * jac)
    }
    pub fn delta(&self, bind: Option<BindInfluence>) -> Vec3 {
        bind.map_or(Vec3::ZERO, |b| self.evaluation(b, false).0)
    }
    pub fn correct_normal(&self, bind: BindInfluence, n: Vec3, linear: Mat3) -> (Vec3, Vec3) {
        let (d, derivative) = self.evaluation(bind, true);
        if d.length_squared() <= 1e-16 {
            return (d, n);
        }
        // Incremental inverse transpose in the already skinned frame. Fixed
        // skin weights are a local approximation, not a medical shell. A
        // near-singular baseline or correction preserves its old finite normal.
        let det = linear.determinant();
        if !det.is_finite() || det.abs() < 0.08 {
            return (d, n);
        }
        let jac = Mat3::IDENTITY + derivative * linear.inverse();
        let det = jac.determinant();
        if !det.is_finite() || det < 0.20 {
            return (d, n);
        }
        let corrected = (jac.inverse().transpose() * n).try_normalize().unwrap_or(n);
        (d, if corrected.is_finite() { corrected } else { n })
    }
}
pub(crate) fn report(
    enabled: bool,
    available: bool,
    source_pose: bool,
    pose: Option<&CorrectivePose>,
    stats: CorrectionStats,
) -> Value {
    json!({"enabled":enabled,"available":available,"source_pose":source_pose,
        "pose_valid":pose.is_some() && enabled && !source_pose,
        "max_displacement_m":stats.max_m,"rms_displacement_m":(stats.sum_squared/stats.count.max(1) as f64).sqrt(),
        "affected_vertices":stats.count,
        "joint_weights":pose.map(|p|p.bends.iter().map(|b|json!({"joint":format!("{:?}",b.joint),
            "rest_flexion_rad":b.rest_flexion_rad,"flexion_rad":b.flexion_rad,"flexion_delta_rad":b.flexion_delta_rad,"weight":b.weight})).collect::<Vec<_>>()).unwrap_or_default(),
        "model":"bounded radial pose-space correction of existing skinning, not clinical anatomy"})
}

#[cfg(test)]
mod tests {
    use super::*;
    fn fixture() -> (CorrectiveBinding, [[f32; 3]; NUM_JOINTS], [Quat; 16]) {
        let model = crate::model_binding::cc0_model().unwrap();
        let rest = *model.source_joints_m();
        let map = CorrectiveBinding::new(rest).unwrap();
        let mut current = rest;
        let mut rots = [Quat::IDENTITY; 16];
        // Real source joint geometry, one articulated adjacent segment. Use
        // exact canonical rest and a 90° elbow/knee bend in the test fixture.
        for j in &map.joints {
            let (_, end) = rabbit_body::SEGMENT_PAIRS[j.distal];
            let d = Vec3::from_array(rest[end as usize]) - j.pivot;
            let q = Quat::from_axis_angle(
                d.normalize().any_orthonormal_vector(),
                std::f32::consts::FRAC_PI_2,
            );
            current[end as usize] = (j.pivot + q * d).to_array();
            rots[j.distal] = q;
        }
        (map, current, rots)
    }
    #[test]
    fn exact_rest_single_weight_outside_and_bounded_delta() {
        let (map, current, rots) = fixture();
        let rest = map.pose(&map.rest, &[Quat::IDENTITY; 16]).unwrap();
        let pose = map.pose(&current, &rots).unwrap();
        let mut max = 0f32;
        for j in &map.joints {
            let n = j.axis.any_orthonormal_vector();
            let p = j.pivot + n * j.radial_support * 0.4;
            let ids = [j.proximal, j.distal, 0, 0];
            let bind = map.influence(p, ids, [0.5, 0.5, 0., 0.]).unwrap();
            assert_eq!(rest.delta(Some(bind)), Vec3::ZERO);
            assert!(map.influence(p, ids, [1., 0., 0., 0.]).is_none());
            assert!(map
                .influence(p + j.axis * j.axial_support * 1.1, ids, [0.5, 0.5, 0., 0.])
                .is_none());
            let d = pose.delta(Some(bind));
            assert!(d.is_finite());
            assert!(d.length() <= j.cap_m);
            max = max.max(d.length());
            let (d2, n2) = pose.correct_normal(bind, n, Mat3::IDENTITY);
            assert!((d - d2).length() < 1e-7 && n2.is_finite() && (n2.length() - 1.).abs() < 1e-5);
        }
        assert!(max > 0.0001);
    }
    #[test]
    fn analytic_incremental_normal_matches_finite_difference() {
        let (map, current, rots) = fixture();
        let pose = map.pose(&current, &rots).unwrap();
        let j = map
            .joints
            .iter()
            .find(|j| {
                pose.joints[map.joints.iter().position(|x| x.joint == j.joint).unwrap()].amount
                    > 0.15
            })
            .unwrap();
        let a = j.axis.any_orthonormal_vector();
        let p = j.pivot + a * j.radial_support * 0.35 + j.axis * j.axial_support * 0.2;
        let ids = [j.proximal, j.distal, 0, 0];
        let weights = [0.5, 0.5, 0., 0.];
        let bind = map.influence(p, ids, weights).unwrap();
        let (d, n) = pose.correct_normal(bind, a, Mat3::IDENTITY);
        assert!(d.length() > 1e-5);
        for tangent in [j.axis, a.cross(j.axis).normalize()] {
            let eps = 0.0001;
            let f = |x: Vec3| x + pose.delta(map.influence(x, ids, weights));
            let t = (f(p + tangent * eps) - f(p - tangent * eps)).normalize();
            assert!(t.dot(n).abs() < 0.004, "normal/tangent dot={}", t.dot(n));
        }
    }
    #[test]
    fn flexion_region_is_bounded_and_unrelated_surface_zero() {
        let (map, _, _) = fixture();
        for j in &map.joints {
            let p = j.pivot + j.axis.any_orthonormal_vector() * j.radial_support * 0.3;
            let w = map.regions(p, [j.proximal, j.distal, 0, 0], [0.5, 0.5, 0., 0.]);
            assert!(w.flexion > 0. && w.flexion + w.forearm <= 1.00001);
        }
        let w = map.regions(Vec3::new(0., 1.5, 0.), [2, 3, 0, 0], [0.5, 0.5, 0., 0.]);
        assert_eq!((w.flexion, w.forearm), (0., 0.));
    }
    #[test]
    fn synthetic_bent_ring_improves_radial_area_retention() {
        // Closed artificial ring in the joint's neutral cross section, not
        // a claim of volume conservation on an open imported human mesh.
        let mut rest = *crate::model_binding::cc0_model().unwrap().source_joints_m();
        let joint = Joint::LeftElbow;
        let a = Vec3::from_array(rest[Joint::LeftShoulder as usize]);
        let b = Vec3::from_array(rest[joint as usize]);
        let c = Vec3::from_array(rest[Joint::LeftWrist as usize]);
        let axis = (b - a).normalize();
        rest[Joint::LeftWrist as usize] = (b + axis * c.distance(b)).to_array();
        let map = CorrectiveBinding::new(rest).unwrap();
        let j = map.joints.iter().find(|j| j.joint == joint).unwrap();
        let u = axis.any_orthonormal_vector();
        let v = axis.cross(u);
        let q = Quat::from_axis_angle(u, std::f32::consts::FRAC_PI_2);
        let mut current = rest;
        current[Joint::LeftWrist as usize] = (b + q * axis * c.distance(b)).to_array();
        let mut rotations = [Quat::IDENTITY; 16];
        rotations[j.distal] = q;
        let pose = map.pose(&current, &rotations).unwrap();
        let middle = Quat::IDENTITY.lerp(q, 0.5) * axis;
        let radius = j.radial_support * 0.30;
        let (mut original, mut off, mut on) = (Vec::new(), Vec::new(), Vec::new());
        for k in 0..64 {
            let t = std::f32::consts::TAU * k as f32 / 64.;
            let r = (u * t.cos() + v * t.sin()) * radius;
            let base = (r + q * r) * 0.5;
            let bind = map
                .influence(b + r, [j.proximal, j.distal, 0, 0], [0.5, 0.5, 0., 0.])
                .unwrap();
            original.push(r);
            off.push(base);
            on.push(base + pose.delta(Some(bind)));
        }
        let area = |ring: &[Vec3], normal: Vec3| -> f32 {
            0.5 * ring
                .iter()
                .enumerate()
                .map(|(i, &r)| r.cross(ring[(i + 1) % ring.len()]).dot(normal))
                .sum::<f32>()
                .abs()
        };
        let ref_area = area(&original, axis);
        let a = area(&off, middle) / ref_area;
        let b = area(&on, middle) / ref_area;
        eprintln!(
            "synthetic ring radial area ratio off={a:.6} on={b:.6}, rest area_m2={ref_area:.8}"
        );
        assert!(a < 0.8 && b > a + 0.12 && b <= 1.01);
    }
}

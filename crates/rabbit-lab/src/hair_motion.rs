//! Small, deterministic guide-chain dynamics service. Positions and lengths are SI.
//! The authored rest curves define a soft shape goal; only coarse actual guides are
//! integrated. Follower card vertices are reconstructed from guide segment motion.
//! This is an engineering PBD approximation, not a calibrated constitutive hair model.
use glam::{Mat3A, Quat, Vec3A};
use rabbit_contracts::SurfaceFrame;
use serde_json::{json, Value};

pub(crate) const N: usize = 7;
const DT: f32 = 1. / 120.;
// Short segments constrained beside the scalp converge more slowly than
// unconstrained hanging chains; 24 symmetric sweeps bound residuals on the real groom.
const ITERATIONS: usize = 24;
const SHAPE_K: f32 = 1000.; // s^-2, normalized per unit mass
const DAMP: f32 = 0.87; // retained velocity per 120 Hz step
const SCALP_CENTER: Vec3A = Vec3A::new(0., 1.595, 0.014);
// Conservative interior of authored/source scalp, not its exact triangle collision.
const SCALP_RADII: Vec3A = Vec3A::new(0.078 * 0.88, 0.096 * 0.88, 0.096 * 0.88);

#[derive(Clone, Copy)]
pub(crate) struct RowBinding {
    pub chain: usize,
    pub segment: usize,
    pub t: f32,
}

pub(crate) struct MotionGeometry {
    pub chains: Vec<[Vec3A; N]>,
    pub rows: Vec<RowBinding>,
}

#[derive(Clone, Copy)]
pub(crate) struct HeadPose {
    pub position: Mat3A,
    pub offset: Vec3A,
    pub normal: Mat3A,
}
impl HeadPose {
    pub const IDENTITY: Self = Self {
        position: Mat3A::IDENTITY,
        offset: Vec3A::ZERO,
        normal: Mat3A::IDENTITY,
    };
    fn point(self, p: Vec3A) -> Vec3A {
        self.position * p + self.offset
    }
}
#[derive(Clone, Copy, Default)]
struct Metrics {
    max_tip_lag_m: f32,
    rms_tip_lag_m: f32,
    max_length_error_m: f32,
    max_length_relative_error: f32,
    worst_relative_segment_length_m: f32,
    worst_relative_chain: usize,
    worst_relative_segment: usize,
    max_root_error_m: f32,
    max_speed_m_s: f32,
    max_collision_penetration_m: f32,
    specific_kinetic_energy_m2_s2: f32,
    collision_projections: u64,
}
struct Chain {
    rest: [Vec3A; N],
    goal: [Vec3A; N],
    p: [Vec3A; N],
    previous: [Vec3A; N],
}
#[derive(Clone, Copy)]
struct Segment {
    d0: Vec3A,
    d1: Vec3A,
    rotation: Mat3A,
}
pub(crate) struct HairMotion {
    chains: Vec<Chain>,
    rows: Vec<RowBinding>,
    segments: Vec<[Segment; N - 1]>,
    initialized: bool,
    last_time: f64,
    steps: u64,
    discontinuity_resets: u64,
    metrics: Metrics,
    long: Option<crate::local_sample_hair::LongHairProfile>,
    body_pose: HeadPose,
}
fn project_length(p: &mut [Vec3A; N], i: usize, length: f32) {
    // Root and first node are fixed, remaining nodes have equal inverse mass.
    let a = p[i];
    let b = p[i + 1];
    let delta = b - a;
    let dist = delta.length();
    if dist < 1e-8 {
        return;
    }
    let correction = delta * (1. - length / dist);
    if i < 2 {
        p[i + 1] -= correction;
    } else {
        p[i] += correction * 0.5;
        p[i + 1] -= correction * 0.5;
    }
}
fn scalp_projection(p: Vec3A, pose: HeadPose, inverse: Mat3A) -> Option<Vec3A> {
    let v = (inverse * (p - pose.offset) - SCALP_CENTER) / SCALP_RADII;
    let r = v.length();
    if r >= 1. {
        return None;
    }
    // Radial conservative projection, not exact closest point on ellipsoid.
    let dir = if r > 1e-6 { v / r } else { Vec3A::Y };
    Some(pose.point(SCALP_CENTER + SCALP_RADII * dir * 1.0001))
}

fn goal_point(
    p: Vec3A,
    pose: HeadPose,
    body: HeadPose,
    long: Option<&crate::local_sample_hair::LongHairProfile>,
) -> Vec3A {
    if let Some(l) = long {
        pose.point(p).lerp(body.point(p), l.blend(p.y))
    } else {
        pose.point(p)
    }
}
fn contact_project(
    p: Vec3A,
    rest: Vec3A,
    pose: HeadPose,
    inverse: Mat3A,
    body: HeadPose,
    body_inverse: Mat3A,
    long: Option<&crate::local_sample_hair::LongHairProfile>,
) -> Option<Vec3A> {
    let Some(l) = long else {
        return scalp_projection(p, pose, inverse);
    };
    let center = Vec3A::from(l.scalp_center);
    let radii = Vec3A::from(l.scalp_radii) * 0.90;
    let local = inverse * (p - pose.offset);
    let scaled = (local - center) / radii;
    let r = scaled.length();
    let mut q = if r < 1. && r > 1e-6 {
        pose.point(center + radii * scaled / r * 1.0001)
    } else {
        p
    };
    if rest.y < l.scalp_center.y - 0.09 {
        let body_local = body_inverse * (q - body.offset);
        let projected = l.torso.project(body_local.into(), rest.z > 0.025, 0.0025);
        q = body.point(projected.into());
    }
    ((q - p).length_squared() > 1e-12).then_some(q)
}

impl HairMotion {
    pub fn new(geometry: MotionGeometry) -> Self {
        let chains = geometry
            .chains
            .into_iter()
            .map(|rest| Chain {
                rest,
                goal: rest,
                p: rest,
                previous: rest,
            })
            .collect::<Vec<_>>();
        let segments = vec![
            [Segment {
                d0: Vec3A::ZERO,
                d1: Vec3A::ZERO,
                rotation: Mat3A::IDENTITY,
            }; N - 1];
            chains.len()
        ];
        Self {
            chains,
            rows: geometry.rows,
            segments,
            initialized: false,
            last_time: 0.,
            steps: 0,
            discontinuity_resets: 0,
            metrics: Metrics::default(),
            long: None,
            body_pose: HeadPose::IDENTITY,
        }
    }
    pub fn new_long(
        geometry: MotionGeometry,
        profile: crate::local_sample_hair::LongHairProfile,
    ) -> Self {
        let mut h = Self::new(geometry);
        h.long = Some(profile);
        h
    }
    pub fn set_body_pose(&mut self, pose: HeadPose) {
        self.body_pose = pose;
    }
    pub fn clear(&mut self) {
        self.initialized = false;
        self.last_time = 0.;
        self.steps = 0;
        self.discontinuity_resets = 0;
        self.metrics = Metrics::default();
    }
    fn reset(&mut self, pose: HeadPose, time: f64) {
        for c in &mut self.chains {
            c.goal = c
                .rest
                .map(|p| goal_point(p, pose, self.body_pose, self.long.as_ref()));
            c.p = c.goal;
            c.previous = c.goal;
        }
        self.initialized = true;
        self.last_time = time;
        self.metrics = Metrics::default();
        self.update_segments();
    }
    pub fn synchronize(&mut self, pose: HeadPose, time: f64) {
        // If a caller advanced the body externally or reset its clock, do not
        // replay fictitious intermediate hair history.
        if !self.initialized || (time - self.last_time).abs() > 0.00001 {
            if self.initialized {
                self.discontinuity_resets += 1;
            }
            self.reset(pose, time);
        }
    }
    pub fn step(&mut self, pose: HeadPose, time: f64, base_accel: Vec3A) {
        if !self.initialized {
            self.reset(pose, time - f64::from(DT));
        } else if (time - self.last_time - f64::from(DT)).abs() > 0.0001
            || self
                .chains
                .iter()
                .any(|c| c.goal[0].distance(pose.point(c.rest[0])) > 0.10)
        {
            self.discontinuity_resets += 1;
            self.reset(pose, time - f64::from(DT));
        }
        // World-space inertia arises from persistent particle positions while
        // actual head anchors move. Base acceleration is an explicit non-inertial
        // frame input; it is not also estimated from root motion.
        let acceleration = Vec3A::new(0., -9.80665, 0.) - base_accel;
        let inverse = pose.position.inverse();
        let body_inverse = self.body_pose.position.inverse();
        let mut m = Metrics::default();
        let mut tip_sum = 0.;
        let mut ke_sum = 0.;
        for (chain_id, c) in self.chains.iter_mut().enumerate() {
            c.goal = c
                .rest
                .map(|p| goal_point(p, pose, self.body_pose, self.long.as_ref()));
            let lengths: [f32; N - 1] = std::array::from_fn(|i| c.goal[i].distance(c.goal[i + 1]));
            c.p[0] = c.goal[0];
            c.p[1] = c.goal[1];
            c.previous[0] = c.goal[0];
            c.previous[1] = c.goal[1];
            for i in 2..N {
                let p = c.p[i];
                let vdt = (p - c.previous[i]) * DAMP;
                c.p[i] = p + vdt + (acceleration + (c.goal[i] - p) * SHAPE_K) * (DT * DT);
                c.previous[i] = p;
            }
            for _ in 0..ITERATIONS {
                for (i, &length) in lengths.iter().enumerate().skip(1) {
                    project_length(&mut c.p, i, length);
                }
                for (i, &length) in lengths.iter().enumerate().skip(1).rev() {
                    project_length(&mut c.p, i, length);
                }
                for i in 2..N {
                    if let Some(q) = contact_project(
                        c.p[i],
                        c.rest[i],
                        pose,
                        inverse,
                        self.body_pose,
                        body_inverse,
                        self.long.as_ref(),
                    ) {
                        c.p[i] = q;
                        m.collision_projections += 1;
                    }
                }
            }
            for (i, &length) in lengths.iter().enumerate() {
                let error = (c.p[i].distance(c.p[i + 1]) - length).abs();
                m.max_length_error_m = m.max_length_error_m.max(error);
                let relative = error / length.max(1e-6);
                if relative > m.max_length_relative_error {
                    m.max_length_relative_error = relative;
                    m.worst_relative_segment_length_m = length;
                    m.worst_relative_chain = chain_id;
                    m.worst_relative_segment = i;
                }
            }
            m.max_root_error_m = m.max_root_error_m.max(c.p[0].distance(c.goal[0]));
            for i in 2..N {
                if let Some(q) = contact_project(
                    c.p[i],
                    c.rest[i],
                    pose,
                    inverse,
                    self.body_pose,
                    body_inverse,
                    self.long.as_ref(),
                ) {
                    m.max_collision_penetration_m =
                        m.max_collision_penetration_m.max(c.p[i].distance(q));
                }
                let speed = c.p[i].distance(c.previous[i]) / DT;
                m.max_speed_m_s = m.max_speed_m_s.max(speed);
                ke_sum += 0.5 * speed * speed;
            }
            let tip = c.p[N - 1].distance(c.goal[N - 1]);
            m.max_tip_lag_m = m.max_tip_lag_m.max(tip);
            tip_sum += tip * tip;
        }
        m.rms_tip_lag_m = (tip_sum / self.chains.len() as f32).sqrt();
        m.specific_kinetic_energy_m2_s2 = ke_sum / (self.chains.len() * (N - 2)) as f32;
        self.steps += 1;
        self.last_time = time;
        self.metrics = m;
        self.update_segments();
    }
    fn update_segments(&mut self) {
        for (c, segments) in self.chains.iter().zip(&mut self.segments) {
            for (i, s) in segments.iter_mut().enumerate() {
                let a = (c.goal[i + 1] - c.goal[i])
                    .try_normalize()
                    .unwrap_or(Vec3A::NEG_Y);
                let b = (c.p[i + 1] - c.p[i]).try_normalize().unwrap_or(a);
                let rotation = Mat3A::from_quat(Quat::from_rotation_arc(a.into(), b.into()));
                *s = Segment {
                    d0: c.p[i] - c.goal[i],
                    d1: c.p[i + 1] - c.goal[i + 1],
                    rotation,
                };
            }
        }
    }
    pub fn deform_rigid(&self, rest: &SurfaceFrame, frame: &mut SurfaceFrame, pose: HeadPose) {
        self.deform_impl(rest, frame, pose, false);
    }
    pub fn deform(&self, rest: &SurfaceFrame, frame: &mut SurfaceFrame, pose: HeadPose) {
        self.deform_impl(rest, frame, pose, true);
    }
    fn deform_impl(
        &self,
        rest: &SurfaceFrame,
        frame: &mut SurfaceFrame,
        pose: HeadPose,
        dynamic: bool,
    ) {
        debug_assert_eq!(rest.positions.len(), self.rows.len() * 2);
        // Each row has only two vertices, sharing a normal. Translate its center
        // by the interpolated simulated guide residual, and rotate its width
        // and normal by the simulated segment tangent change.
        let inverse = pose.position.inverse();
        let body_inverse = self.body_pose.position.inverse();
        for (j, r) in self.rows.iter().enumerate() {
            let i = 2 * j;
            let a = Vec3A::from_array(rest.positions[i]);
            let b = Vec3A::from_array(rest.positions[i + 1]);
            let s = &self.segments[r.chain][r.segment];
            let rest_center = (a + b) * 0.5;
            let (goal, half, norm) = if let Some(l) = &self.long {
                let w = l.blend(rest_center.y);
                let half = (pose.position * ((b - a) * 0.5))
                    .lerp(self.body_pose.position * ((b - a) * 0.5), w);
                let n = Vec3A::from_array(rest.normals[i]);
                (
                    goal_point(rest_center, pose, self.body_pose, Some(l)),
                    half,
                    (pose.normal * n).lerp(self.body_pose.normal * n, w),
                )
            } else {
                (
                    pose.point(rest_center),
                    pose.position * ((b - a) * 0.5),
                    pose.normal * Vec3A::from_array(rest.normals[i]),
                )
            };
            let mut center = if dynamic {
                goal + s.d0.lerp(s.d1, r.t)
            } else {
                goal
            };
            if self.long.is_some() && (r.segment > 0 || r.t > 0.3) {
                if let Some(p) = contact_project(
                    center,
                    rest_center,
                    pose,
                    inverse,
                    self.body_pose,
                    body_inverse,
                    self.long.as_ref(),
                ) {
                    center = p;
                }
            }
            let half = if dynamic { s.rotation * half } else { half };
            let n = (if dynamic { s.rotation * norm } else { norm })
                .try_normalize()
                .unwrap_or(Vec3A::Y)
                .to_array();
            frame.positions[i] = (center - half).to_array();
            frame.positions[i + 1] = (center + half).to_array();
            frame.normals[i] = n;
            frame.normals[i + 1] = n;
        }
    }
    pub fn info(&self) -> Value {
        let m = self.metrics;
        json!({
            "algorithm":"world-space damped Verlet, PBD length constraints, soft authored-shape attraction",
            "steps_per_second":120, "iterations":ITERATIONS,
            "physics_guides":self.chains.len(), "particles_per_guide":N,
            "simulated_particles":self.chains.len() * N,
            "pinned_particles_per_guide":2, "follower_rows":self.rows.len(),
            "steps":self.steps, "discontinuity_resets":self.discontinuity_resets,
            "initialized":self.initialized,"last_time_s":self.last_time,
            "shape_stiffness_per_mass_s2":SHAPE_K,"velocity_retention_per_step":DAMP,
            "max_tip_lag_m":m.max_tip_lag_m, "rms_tip_lag_m":m.rms_tip_lag_m,
            "max_segment_length_error_m":m.max_length_error_m,
            "max_segment_length_relative_error":m.max_length_relative_error,
            "worst_relative_segment_rest_length_m":m.worst_relative_segment_length_m,
            "worst_relative_chain":m.worst_relative_chain,"worst_relative_segment":m.worst_relative_segment,
            "max_root_error_m":m.max_root_error_m,
            "max_speed_m_s":m.max_speed_m_s,
            "mean_specific_kinetic_energy_m2_s2":m.specific_kinetic_energy_m2_s2,
            "max_collision_penetration_m":m.max_collision_penetration_m,
            "collision_projections_last_step":m.collision_projections,
            "collision":if self.long.is_some(){"fitted scalp proxy and sampled clothed torso envelope, coarse guides plus follower projection"}else{"conservative interior head ellipsoid, free guide nodes only"},
            "strand_self_collision":false,"neck_shoulder_collision":self.long.is_some()
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn chain() -> HairMotion {
        let rest = std::array::from_fn(|i| Vec3A::new(0.11, 1.65 - i as f32 * 0.025, 0.01));
        HairMotion::new(MotionGeometry {
            chains: vec![rest],
            rows: vec![],
        })
    }
    #[test]
    fn fixed_head_base_pulse_has_lag_length_bounds_and_recovery() {
        let mut a = chain();
        let mut b = chain();
        let mut time = 0.;
        let mut peak = 0f32;
        for i in 0..360 {
            time += f64::from(DT);
            let accel = if (120..144).contains(&i) {
                Vec3A::X * 24.
            } else {
                Vec3A::ZERO
            };
            a.step(HeadPose::IDENTITY, time, accel);
            b.step(HeadPose::IDENTITY, time, Vec3A::ZERO);
            peak = peak.max(a.chains[0].p[N - 1].distance(b.chains[0].p[N - 1]));
            assert!(a.chains[0].p.iter().all(|p| p.is_finite()));
            assert!(a.metrics.max_root_error_m == 0.);
            assert!(a.metrics.max_length_relative_error < 0.025);
            assert!(a.metrics.max_collision_penetration_m < 0.00001);
        }
        assert!(peak > 0.005);
        assert!(a.chains[0].p[N - 1].distance(b.chains[0].p[N - 1]) < 0.0001);
        assert!(a.metrics.specific_kinetic_energy_m2_s2 < 0.0001);
    }
    #[test]
    fn actual_moving_anchor_produces_inertia_and_reset_clears_history() {
        let mut a = chain();
        let mut time = 0.;
        for _ in 0..120 {
            time += f64::from(DT);
            a.step(HeadPose::IDENTITY, time, Vec3A::ZERO);
        }
        let previous = a.chains[0].p[N - 1];
        time += f64::from(DT);
        let pose = HeadPose {
            offset: Vec3A::X * 0.012,
            ..HeadPose::IDENTITY
        };
        a.step(pose, time, Vec3A::ZERO);
        let actual = a.chains[0].p[N - 1] - previous;
        assert!(actual.x < 0.010);
        assert!(a.metrics.max_root_error_m == 0.);
        a.synchronize(HeadPose::IDENTITY, 0.);
        assert_eq!(a.discontinuity_resets, 1);
        assert_eq!(a.chains[0].p, a.chains[0].rest);
        a.clear();
        assert_eq!(a.steps, 0);
        assert!(!a.initialized);
    }
    #[test]
    fn interior_scalp_projection_is_outside_and_deterministic() {
        let p = SCALP_CENTER + Vec3A::Y * 0.04;
        let q = scalp_projection(p, HeadPose::IDENTITY, Mat3A::IDENTITY).unwrap();
        assert!(q.y > p.y);
        assert!(scalp_projection(q, HeadPose::IDENTITY, Mat3A::IDENTITY).is_none());
        assert_eq!(
            q,
            scalp_projection(p, HeadPose::IDENTITY, Mat3A::IDENTITY).unwrap()
        );
    }
}

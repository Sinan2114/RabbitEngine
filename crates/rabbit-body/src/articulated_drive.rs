use crate::math::{add, cross, mul, norm};
use std::fmt;

pub const ARTICULATED_FIXED_STEP_S: f64 = 1. / 240.;
const MAX_JOINTS: usize = 4096;
const MAX_COMPONENT_RAD: f64 = std::f64::consts::TAU;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum JointResponse {
    /// Prescribed target; no inertial claim or implied angular momentum.
    Kinematic,
    /// Independent, mass-normalized damped angular response (not joint torque).
    Spring {
        frequency_hz: f64,
        damping_ratio: f64,
    },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArticulatedJoint {
    pub parent: Option<usize>,
    /// Rest vector from the parent, in parent-local coordinates, meters.
    pub rest_offset_m: [f64; 3],
    pub response: JointResponse,
    /// Bounds on local rotation-vector components; not a swing/twist cone.
    pub min_rotation_rad: [f64; 3],
    pub max_rotation_rad: [f64; 3],
    /// Maximum absolute speed of each spring coordinate (rad/s).
    pub max_speed_rad_s: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ArticulatedMetrics {
    pub substeps: usize,
    pub spring_joints: usize,
    pub kinematic_joints: usize,
    pub max_limit_violation_rad: f64,
    pub max_target_error_rad: f64,
    pub max_target_clamp_rad: f64,
    pub max_speed_rad_s: f64,
    pub limit_projections: usize,
    pub max_external_projection_rad: f64,
    pub external_projection_joints: usize,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ArticulatedPose {
    pub position_m: [f64; 3],
    pub rotation_xyzw: [f64; 4],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArticulatedError {
    InvalidHierarchy,
    InvalidJoint,
    InvalidTargets,
    InvalidTimeStep,
    InvalidProjection,
    InvalidBasePose,
}
impl fmt::Display for ArticulatedError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::InvalidHierarchy => "expected a nonempty, parent-first tree (up to 4096 joints)",
            Self::InvalidJoint => {
                "invalid joint rest offset, component bounds, spring or speed limit"
            }
            Self::InvalidTargets => "expected one finite rotation vector per joint",
            Self::InvalidTimeStep => "articulated dt must be in (0, 0.25] seconds",
            Self::InvalidProjection => {
                "projection must follow an advance with the same dt and remain within bounds"
            }
            Self::InvalidBasePose => "invalid root or local base quaternion",
        })
    }
}
impl std::error::Error for ArticulatedError {}

/// Deterministic independent angular spring coordinates for a parent-first rig.
/// Source IK and kinematic targets remain the caller's responsibility. The
/// offset vector is axis * radians, interpreted relative to caller base frame.
pub struct ArticulatedDrive {
    joints: Vec<ArticulatedJoint>,
    angles: Vec<[f64; 3]>,
    speeds: Vec<[f64; 3]>,
    previous: Vec<[f64; 3]>,
    remainder_s: f64,
    last_dt_s: Option<f64>,
    metrics: ArticulatedMetrics,
}

impl ArticulatedDrive {
    pub fn new(joints: Vec<ArticulatedJoint>) -> Result<Self, ArticulatedError> {
        if joints.is_empty() || joints.len() > MAX_JOINTS {
            return Err(ArticulatedError::InvalidHierarchy);
        }
        let mut metrics = ArticulatedMetrics::default();
        for (i, j) in joints.iter().enumerate() {
            if (i == 0 && j.parent.is_some()) || (i > 0 && !j.parent.is_some_and(|p| p < i)) {
                return Err(ArticulatedError::InvalidHierarchy);
            }
            if !j.rest_offset_m.iter().all(|v| v.is_finite())
                || norm(j.rest_offset_m) > 10.
                || (i == 0 && norm(j.rest_offset_m) > 1e-12)
                || !(0. ..=100.).contains(&j.max_speed_rad_s)
                || (0..3).any(|a| {
                    !(-MAX_COMPONENT_RAD..=0.).contains(&j.min_rotation_rad[a])
                        || !(0. ..=MAX_COMPONENT_RAD).contains(&j.max_rotation_rad[a])
                })
            {
                return Err(ArticulatedError::InvalidJoint);
            }
            match j.response {
                JointResponse::Kinematic => metrics.kinematic_joints += 1,
                JointResponse::Spring {
                    frequency_hz,
                    damping_ratio,
                } => {
                    if !(0.1..=60.).contains(&frequency_hz)
                        || !(0. ..=4.).contains(&damping_ratio)
                        || j.max_speed_rad_s <= 0.
                    {
                        return Err(ArticulatedError::InvalidJoint);
                    }
                    metrics.spring_joints += 1;
                }
            }
        }
        let n = joints.len();
        Ok(Self {
            joints,
            angles: vec![[0.; 3]; n],
            speeds: vec![[0.; 3]; n],
            previous: vec![[0.; 3]; n],
            remainder_s: 0.,
            last_dt_s: None,
            metrics,
        })
    }

    pub fn joints(&self) -> &[ArticulatedJoint] {
        &self.joints
    }
    pub fn angles_rad(&self) -> &[[f64; 3]] {
        &self.angles
    }
    pub fn velocities_rad_s(&self) -> &[[f64; 3]] {
        &self.speeds
    }
    pub fn metrics(&self) -> ArticulatedMetrics {
        self.metrics
    }

    fn validate_targets(&self, targets: &[[f64; 3]]) -> Result<(), ArticulatedError> {
        if targets.len() != self.joints.len()
            || targets
                .iter()
                .flatten()
                .any(|a| !a.is_finite() || a.abs() > 1e6)
        {
            return Err(ArticulatedError::InvalidTargets);
        }
        Ok(())
    }

    fn refresh(&mut self, targets: &[[f64; 3]]) {
        self.metrics.max_limit_violation_rad = 0.;
        self.metrics.max_speed_rad_s = 0.;
        self.metrics.max_target_error_rad = 0.;
        self.metrics.max_target_clamp_rad = 0.;
        for (i, j) in self.joints.iter().enumerate() {
            for (a, &t) in targets[i].iter().enumerate() {
                let x = self.angles[i][a];
                let goal = t.clamp(j.min_rotation_rad[a], j.max_rotation_rad[a]);
                self.metrics.max_limit_violation_rad = self.metrics.max_limit_violation_rad.max(
                    (j.min_rotation_rad[a] - x)
                        .max(x - j.max_rotation_rad[a])
                        .max(0.),
                );
                self.metrics.max_speed_rad_s =
                    self.metrics.max_speed_rad_s.max(self.speeds[i][a].abs());
                self.metrics.max_target_error_rad =
                    self.metrics.max_target_error_rad.max((goal - x).abs());
                self.metrics.max_target_clamp_rad =
                    self.metrics.max_target_clamp_rad.max((t - goal).abs());
            }
        }
    }

    fn clear_metrics(&mut self) {
        self.metrics = ArticulatedMetrics {
            spring_joints: self.metrics.spring_joints,
            kinematic_joints: self.metrics.kinematic_joints,
            ..Default::default()
        };
    }

    /// Explicit setup cut: set bounded targets, zero speed and clock remainder.
    pub fn settle(&mut self, targets_rad: &[[f64; 3]]) -> Result<(), ArticulatedError> {
        self.validate_targets(targets_rad)?;
        for (i, j) in self.joints.iter().enumerate() {
            for (a, &target) in targets_rad[i].iter().enumerate() {
                self.angles[i][a] = target.clamp(j.min_rotation_rad[a], j.max_rotation_rad[a]);
            }
        }
        self.speeds.fill([0.; 3]);
        self.previous.copy_from_slice(&self.angles);
        self.remainder_s = 0.;
        self.last_dt_s = None;
        self.clear_metrics();
        self.refresh(targets_rad);
        Ok(())
    }

    /// Constant target across this call. Fixed 240 Hz implicit Euler for
    /// normalized springs: a = omega²(target-angle) - 2*zeta*omega*speed.
    /// No time is advanced on invalid input.
    pub fn advance(&mut self, dt_s: f64, targets_rad: &[[f64; 3]]) -> Result<(), ArticulatedError> {
        if !(dt_s > 0. && dt_s <= 0.25) {
            return Err(ArticulatedError::InvalidTimeStep);
        }
        self.validate_targets(targets_rad)?;
        self.previous.copy_from_slice(&self.angles);
        self.clear_metrics();
        let h = ARTICULATED_FIXED_STEP_S;
        let total = self.remainder_s + dt_s;
        let steps = ((total + 1e-12) / h).floor() as usize;
        self.remainder_s = (total - steps as f64 * h).max(0.);
        self.last_dt_s = (steps > 0).then_some(dt_s);
        self.metrics.substeps = steps;
        for _ in 0..steps {
            for (i, j) in self.joints.iter().enumerate() {
                let coeff = match j.response {
                    JointResponse::Kinematic => None,
                    JointResponse::Spring {
                        frequency_hz,
                        damping_ratio,
                    } => {
                        let w = std::f64::consts::TAU * frequency_hz;
                        Some((w * w * h, 1. + 2. * damping_ratio * w * h + w * w * h * h))
                    }
                };
                for (a, &target) in targets_rad[i].iter().enumerate() {
                    let lo = j.min_rotation_rad[a];
                    let hi = j.max_rotation_rad[a];
                    let goal = target.clamp(lo, hi);
                    if let Some((spring, denom)) = coeff {
                        let x = self.angles[i][a];
                        let mut v = ((self.speeds[i][a] + spring * (goal - x)) / denom)
                            .clamp(-j.max_speed_rad_s, j.max_speed_rad_s);
                        let raw = x + h * v;
                        let next = raw.clamp(lo, hi);
                        if raw != next {
                            self.metrics.limit_projections += 1;
                        }
                        if (next <= lo && v < 0.) || (next >= hi && v > 0.) {
                            v = 0.;
                        }
                        self.angles[i][a] = next;
                        self.speeds[i][a] = v;
                    } else {
                        self.angles[i][a] = goal;
                        self.speeds[i][a] = 0.;
                    }
                }
            }
        }
        self.refresh(targets_rad);
        Ok(())
    }

    /// Reconcile a caller's hard kinematic constraints without advancing time.
    /// Actual rotation vectors must be within configured component bounds.
    /// Report corrections separately from internal spring limits. Consume
    /// the last nonzero-step advance; call at most once per advance.
    pub fn commit_projected(
        &mut self,
        actual_rad: &[[f64; 3]],
        dt_s: f64,
    ) -> Result<(), ArticulatedError> {
        self.validate_targets(actual_rad)?;
        if self.last_dt_s != Some(dt_s)
            || self.joints.iter().enumerate().any(|(i, j)| {
                (0..3).any(|a| {
                    actual_rad[i][a] < j.min_rotation_rad[a]
                        || actual_rad[i][a] > j.max_rotation_rad[a]
                })
            })
        {
            return Err(ArticulatedError::InvalidProjection);
        }
        self.last_dt_s = None;
        self.metrics.max_speed_rad_s = 0.;
        for (i, j) in self.joints.iter().enumerate() {
            let correction = norm(crate::math::sub(actual_rad[i], self.angles[i]));
            self.metrics.max_external_projection_rad =
                self.metrics.max_external_projection_rad.max(correction);
            if correction > 1e-12 {
                self.metrics.external_projection_joints += 1;
            }
            for (a, &x) in actual_rad[i].iter().enumerate() {
                let mut v = if matches!(j.response, JointResponse::Spring { .. }) {
                    if (x - self.angles[i][a]).abs() <= 1e-12 {
                        self.speeds[i][a]
                    } else {
                        ((x - self.previous[i][a]) / dt_s)
                            .clamp(-j.max_speed_rad_s, j.max_speed_rad_s)
                    }
                } else {
                    0.
                };
                if (x <= j.min_rotation_rad[a] && v < 0.) || (x >= j.max_rotation_rad[a] && v > 0.)
                {
                    v = 0.;
                }
                self.speeds[i][a] = v;
                self.angles[i][a] = x;
                self.metrics.max_speed_rad_s = self.metrics.max_speed_rad_s.max(v.abs());
            }
        }
        // Target tracking metrics describe the spring before caller IK.
        Ok(())
    }

    /// Optional pure FK evaluator. The base local quaternions and rest
    /// offsets must be expressed in the same parent-local basis. Root
    /// translation is prescribed; offsets never stretch any link.
    pub fn evaluate_fk(
        &self,
        root_m: [f64; 3],
        base_local_xyzw: &[[f64; 4]],
    ) -> Result<Vec<ArticulatedPose>, ArticulatedError> {
        if root_m.iter().any(|v| !v.is_finite() || v.abs() > 1e6)
            || base_local_xyzw.len() != self.joints.len()
        {
            return Err(ArticulatedError::InvalidBasePose);
        }
        let mut out: Vec<ArticulatedPose> = Vec::with_capacity(self.joints.len());
        for (i, j) in self.joints.iter().enumerate() {
            let q = normalize_quat(base_local_xyzw[i]).ok_or(ArticulatedError::InvalidBasePose)?;
            let local = quat_mul(q, rotation_vector(self.angles[i]));
            let (position, world) = if let Some(p) = j.parent {
                let parent = out[p];
                (
                    add(
                        parent.position_m,
                        rotate(parent.rotation_xyzw, j.rest_offset_m),
                    ),
                    quat_mul(parent.rotation_xyzw, local),
                )
            } else {
                (root_m, local)
            };
            out.push(ArticulatedPose {
                position_m: position,
                rotation_xyzw: normalize_quat(world).ok_or(ArticulatedError::InvalidBasePose)?,
            });
        }
        Ok(out)
    }
}

fn normalize_quat(q: [f64; 4]) -> Option<[f64; 4]> {
    let len = q.iter().map(|x| x * x).sum::<f64>().sqrt();
    if !len.is_finite() || !(1e-9..=1e9).contains(&len) {
        return None;
    }
    Some(q.map(|x| x / len))
}
fn rotation_vector(v: [f64; 3]) -> [f64; 4] {
    let a = norm(v);
    let s = if a < 1e-10 { 0.5 } else { (0.5 * a).sin() / a };
    [v[0] * s, v[1] * s, v[2] * s, (0.5 * a).cos()]
}
fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let u = [a[0], a[1], a[2]];
    let v = [b[0], b[1], b[2]];
    let xyz = add(add(mul(v, a[3]), mul(u, b[3])), cross(u, v));
    [xyz[0], xyz[1], xyz[2], a[3] * b[3] - crate::math::dot(u, v)]
}
fn rotate(q: [f64; 4], v: [f64; 3]) -> [f64; 3] {
    let u = [q[0], q[1], q[2]];
    let t = mul(cross(u, v), 2.);
    add(v, add(mul(t, q[3]), cross(u, t)))
}

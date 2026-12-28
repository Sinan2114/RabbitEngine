//! Prescribed back-squat setup and repeated trajectory with analytical IK.
//! No inverse dynamics, collision, strength model, or clinical claim.
use crate::{
    body_types::{Joint, NUM_JOINTS},
    math::{add, dot, mul, norm, sub, V},
    AnatomyProfile,
};
use std::fmt;

pub const BARBELL_SQUAT_PERIOD_S: f64 = 4.;
pub const BARBELL_MASS_KG: f64 = 20.;
pub const BARBELL_RADIUS_M: f64 = 0.014;
pub(crate) const SQUAT_CYCLE_STEPS: u64 = 960;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BarbellSquatMetrics {
    /// Cycle fraction [0,1); top/down/bottom/up/top holds in the authored schedule.
    pub phase: f64,
    pub depth_fraction: f64,
    pub bar_center_m: [f64; 3],
    pub bar_axis_world: [f64; 3],
    /// Left/right virtual grip centers along the hand segment, on the shaft.
    /// A canonical hand endpoint may be a distal finger landmark, not a palm.
    pub grip_targets_m: [[f64; 3]; 2],
    pub wrist_targets_m: [[f64; 3]; 2],
    /// Distance from wrist to virtual grip center along the canonical hand.
    pub virtual_grip_offset_m: [f64; 2],
    pub ankle_targets_m: [[f64; 3]; 2],
    /// Maximum of arm/hand chain length and virtual grip residual, not skin contact.
    pub hand_ik_residual_m: [f64; 2],
    pub ankle_ik_residual_m: [f64; 2],
    /// Nominal bar mass used for the existing kinematic support estimate only.
    pub bar_mass_kg: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BarbellSquatSample {
    pub joints_m: [[f64; 3]; NUM_JOINTS],
    pub metrics: BarbellSquatMetrics,
    pub torso_lean_rad: f64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TwoBoneIkSolution {
    pub middle_m: [f64; 3],
    pub end_m: [f64; 3],
    /// Maximum of endpoint error and both segment-length errors (meters).
    pub residual_m: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SquatIkError {
    InvalidInput,
    InvalidProfile,
    UnreachableTarget,
    DegeneratePole,
}
impl fmt::Display for SquatIkError {
    fn fmt(&self, out: &mut fmt::Formatter<'_>) -> fmt::Result {
        out.write_str(match self {
            Self::InvalidInput => "IK requires finite SI positions, positive lengths and time",
            Self::InvalidProfile => "invalid anatomy profile for barbell squat",
            Self::UnreachableTarget => "two-bone IK target is outside the reachable interval",
            Self::DegeneratePole => "two-bone IK pole does not define a bending plane",
        })
    }
}
impl std::error::Error for SquatIkError {}

fn finite_position(p: V) -> bool {
    p.into_iter().all(|v| v.is_finite() && v.abs() <= 1e6)
}

/// Strict analytic two-bone IK. `pole_m` is a point in the desired bending
/// plane (knee/elbow toward the pole). No stretching or silent endpoint clamp.
/// All positions and lengths are SI, and the same inputs always give the
/// same solution. At a straight hinge the pole is not needed.
pub fn solve_two_bone_ik(
    root_m: [f64; 3],
    target_m: [f64; 3],
    pole_m: [f64; 3],
    proximal_length_m: f64,
    distal_length_m: f64,
) -> Result<TwoBoneIkSolution, SquatIkError> {
    let l1 = proximal_length_m;
    let l2 = distal_length_m;
    if !finite_position(root_m)
        || !finite_position(target_m)
        || !finite_position(pole_m)
        || !(1e-5..=10.).contains(&l1)
        || !(1e-5..=10.).contains(&l2)
    {
        return Err(SquatIkError::InvalidInput);
    }
    let d = sub(target_m, root_m);
    let distance = norm(d);
    if distance < 1e-10 || distance < (l1 - l2).abs() - 1e-10 || distance > l1 + l2 + 1e-10 {
        return Err(SquatIkError::UnreachableTarget);
    }
    let axis = mul(d, 1. / distance);
    let a = (l1 * l1 - l2 * l2 + distance * distance) / (2. * distance);
    let h = (l1 * l1 - a * a).max(0.).sqrt();
    let toward = sub(pole_m, root_m);
    let perpendicular = sub(toward, mul(axis, dot(toward, axis)));
    let n = norm(perpendicular);
    let middle_m = if h < 1e-9 {
        add(root_m, mul(axis, a))
    } else {
        if n < 1e-10 {
            return Err(SquatIkError::DegeneratePole);
        }
        add(root_m, add(mul(axis, a), mul(perpendicular, h / n)))
    };
    let residual_m = (norm(sub(middle_m, root_m)) - l1)
        .abs()
        .max((norm(sub(target_m, middle_m)) - l2).abs());
    if !residual_m.is_finite() || residual_m > 1e-7 {
        return Err(SquatIkError::UnreachableTarget);
    }
    Ok(TwoBoneIkSolution {
        middle_m,
        end_m: target_m,
        residual_m,
    })
}

// Quintic transition with zero first and second derivatives at phase joins.
fn ease(x: f64) -> f64 {
    let x = x.clamp(0., 1.);
    x * x * x * (x * (6. * x - 15.) + 10.)
}
fn squat_depth(phase: f64) -> f64 {
    match phase {
        p if p < 0.1 => 0.,
        p if p < 0.4 => ease((p - 0.1) / 0.3),
        p if p < 0.55 => 1.,
        p if p < 0.85 => 1. - ease((p - 0.55) / 0.3),
        _ => 0.,
    }
}
fn rotate_x(p: V, angle: f64) -> V {
    let (sn, cs) = angle.sin_cos();
    [p[0], cs * p[1] - sn * p[2], sn * p[1] + cs * p[2]]
}

/// Sample the cycle at elapsed seconds since its ready pose. The feet stay
/// at the profile rest ankle/toe positions; the bar is mounted behind the
/// shoulders on the X axis and follows a vertical path above the mean of the
/// ankle/toe anchors. Explicit IK error for a rig this template cannot reach.
pub fn sample_barbell_squat(
    anatomy: &AnatomyProfile,
    time_s: f64,
) -> Result<BarbellSquatSample, SquatIkError> {
    anatomy
        .validate()
        .map_err(|_| SquatIkError::InvalidProfile)?;
    if !time_s.is_finite() || time_s < 0. {
        return Err(SquatIkError::InvalidInput);
    }
    sample_phase(
        anatomy,
        time_s.rem_euclid(BARBELL_SQUAT_PERIOD_S) / BARBELL_SQUAT_PERIOD_S,
    )
}

pub(crate) fn sample_fixed(
    anatomy: &AnatomyProfile,
    step: u64,
) -> Result<BarbellSquatSample, SquatIkError> {
    sample_phase(
        anatomy,
        (step % SQUAT_CYCLE_STEPS) as f64 / SQUAT_CYCLE_STEPS as f64,
    )
}

fn sample_phase(anatomy: &AnatomyProfile, phase: f64) -> Result<BarbellSquatSample, SquatIkError> {
    let r = &anatomy.rest_joints_m;
    let scale = anatomy.body.scale();
    let depth = squat_depth(phase);
    let lean = 0.10 + 0.58 * depth;
    let midfoot_x = (r[Joint::LeftAnkle as usize][0]
        + r[Joint::RightAnkle as usize][0]
        + r[Joint::LeftToe as usize][0]
        + r[Joint::RightToe as usize][0])
        * 0.25;
    let midfoot_z = (r[Joint::LeftAnkle as usize][2]
        + r[Joint::RightAnkle as usize][2]
        + r[Joint::LeftToe as usize][2]
        + r[Joint::RightToe as usize][2])
        * 0.25;
    let shoulder_mid = mul(
        add(
            r[Joint::LeftShoulder as usize],
            r[Joint::RightShoulder as usize],
        ),
        0.5,
    );
    let bar_local = add(
        sub(shoulder_mid, r[0]),
        [0., -0.035 * scale, -0.075 * scale],
    );
    let bar_offset = rotate_x(bar_local, lean);
    let top_offset = rotate_x(bar_local, 0.10);
    let top_x = midfoot_x - top_offset[0];
    let top_z = midfoot_z - top_offset[2];
    // Strictly choose the ready height below all two-link reach bounds, leaving
    // a small flexion margin. No dynamic endpoint clipping in the actual IK.
    let mut top_y = r[0][1];
    for (hip, ankle, leg) in [(13, 15, 10), (17, 19, 13)] {
        let local = sub(r[hip], r[0]);
        let x = top_x + local[0] - r[ankle][0];
        let z = top_z + local[2] - r[ankle][2];
        let reach =
            anatomy.segments[leg].length_m + anatomy.segments[leg + 1].length_m - 0.005 * scale;
        let vertical_sq = reach * reach - x * x - z * z;
        if vertical_sq <= 0. {
            return Err(SquatIkError::UnreachableTarget);
        }
        top_y = top_y.min(r[ankle][1] + vertical_sq.sqrt() - local[1] - 0.008 * scale);
    }
    let pelvis = [
        midfoot_x - bar_offset[0],
        top_y - 0.28 * scale * depth,
        midfoot_z - bar_offset[2],
    ];
    let mut pose = *r;
    pose[0] = pelvis;
    for i in 1..5 {
        pose[i] = add(pelvis, rotate_x(sub(r[i], r[0]), lean));
    }
    let center = add(pelvis, bar_offset);
    let half_grip =
        (r[Joint::LeftShoulder as usize][0] - r[Joint::RightShoulder as usize][0]).abs() * 0.5
            + 0.18 * scale;
    let mut metrics = BarbellSquatMetrics {
        phase,
        depth_fraction: depth,
        bar_center_m: center,
        bar_axis_world: [1., 0., 0.],
        bar_mass_kg: BARBELL_MASS_KG,
        ..BarbellSquatMetrics::default()
    };
    for (k, side, sh, hi, arm, leg) in [(0, 1., 5, 13, 4, 10), (1, -1., 9, 17, 7, 13)] {
        let hip = add(pelvis, sub(r[hi], r[0]));
        let ankle = r[hi + 2];
        let knee_pole = add(hip, [side * 0.10 * scale, -0.18 * scale, 0.55 * scale]);
        let leg_ik = solve_two_bone_ik(
            hip,
            ankle,
            knee_pole,
            anatomy.segments[leg].length_m,
            anatomy.segments[leg + 1].length_m,
        )?;
        pose[hi] = hip;
        pose[hi + 1] = leg_ik.middle_m;
        pose[hi + 2] = leg_ik.end_m;
        // Profile rest ankle-to-toe orientation; no rolling or sliding feet.
        pose[hi + 3] = r[hi + 3];
        metrics.ankle_targets_m[k] = ankle;
        metrics.ankle_ik_residual_m[k] = leg_ik.residual_m;

        let shoulder = add(pelvis, rotate_x(sub(r[sh], r[0]), lean));
        let grip = add(center, [side * half_grip, 0., 0.]);
        // Canonical hand endpoints can be distal finger landmarks. Place a
        // virtual grip along the measured hand segment so the wrist-to-hand
        // bone remains its true length; the skin/finger adapter may curl it.
        let hand_len = anatomy.segments[arm + 2].length_m;
        let hand_dir = rotate_x([-side * 0.20, 0.82, 0.57], lean);
        let hand_dir = mul(hand_dir, 1. / norm(hand_dir));
        let grip_offset = (0.5 * hand_len + BARBELL_RADIUS_M).min(hand_len);
        let wrist = sub(grip, mul(hand_dir, grip_offset));
        let hand = add(wrist, mul(hand_dir, hand_len));
        let pole = add(
            shoulder,
            rotate_x([side * 0.26 * scale, -0.30 * scale, -0.25 * scale], lean),
        );
        let arm_ik = solve_two_bone_ik(
            shoulder,
            wrist,
            pole,
            anatomy.segments[arm].length_m,
            anatomy.segments[arm + 1].length_m,
        )?;
        pose[sh] = shoulder;
        pose[sh + 1] = arm_ik.middle_m;
        pose[sh + 2] = arm_ik.end_m;
        pose[sh + 3] = hand;
        metrics.grip_targets_m[k] = grip;
        metrics.wrist_targets_m[k] = wrist;
        metrics.virtual_grip_offset_m[k] = grip_offset;
        metrics.hand_ik_residual_m[k] = arm_ik
            .residual_m
            .max((norm(sub(hand, wrist)) - hand_len).abs())
            .max(norm(sub(
                add(arm_ik.end_m, mul(hand_dir, grip_offset)),
                grip,
            )));
    }
    Ok(BarbellSquatSample {
        joints_m: pose,
        metrics,
        torso_lean_rad: lean,
    })
}

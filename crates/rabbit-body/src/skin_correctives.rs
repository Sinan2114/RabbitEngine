//! Pose-space corrective drivers and measured geometric edge strain.
//!
//! Stateless visual-deformation controls only. This module does not change
//! body mechanics, simulate skin, or infer contact pressure from a pose.
use crate::{
    body_types::{Joint, JOINTS, NUM_JOINTS},
    math::{cross, dot, mul, norm, sub},
};
use std::{f64::consts::FRAC_PI_2, fmt};

pub const BEND_CORRECTIVE_JOINTS: [Joint; 4] = [
    Joint::LeftElbow,
    Joint::RightElbow,
    Joint::LeftKnee,
    Joint::RightKnee,
];
const HINGES: [(Joint, Joint, Joint); 4] = [
    (Joint::LeftShoulder, Joint::LeftElbow, Joint::LeftWrist),
    (Joint::RightShoulder, Joint::RightElbow, Joint::RightWrist),
    (Joint::LeftHip, Joint::LeftKnee, Joint::LeftAnkle),
    (Joint::RightHip, Joint::RightKnee, Joint::RightAnkle),
];
const MAX_POSITION_M: f64 = 1e6;
const MIN_SEGMENT_M: f64 = 1e-5;
const MAX_LENGTH_M: f64 = 10.;
const MIN_REST_EDGE_M: f64 = 1e-8;
// Ignore insignificant f32 rest/pose conversion noise near neutral. This is
// deliberately much smaller than the authored 90-degree weight interval.
const BEND_NOISE_RAD: f64 = 1e-6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SkinCorrectiveError {
    InvalidPosition(Joint),
    InvalidSegment(Joint),
    InvalidEdgeLength,
}
impl fmt::Display for SkinCorrectiveError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidPosition(joint) => write!(f, "invalid finite SI position for {joint:?}"),
            Self::InvalidSegment(joint) => write!(f, "invalid SI hinge segments at {joint:?}"),
            Self::InvalidEdgeLength => f.write_str("invalid finite SI rest/current edge length"),
        }
    }
}
impl std::error::Error for SkinCorrectiveError {}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointBendCorrective {
    pub joint: Joint,
    /// Unsigned rest flexion angle, 0 at straight and pi at a fully folded hinge.
    pub rest_flexion_rad: f64,
    /// Unsigned current flexion angle in radians, not axial twist or signed rotation.
    pub flexion_rad: f64,
    /// Nonnegative additional bend relative to the authored rest pose.
    pub flexion_delta_rad: f64,
    /// Smooth corrective activation in [0,1], saturating at pi/2 added bend.
    pub weight: f64,
}

fn validate_pose(pose: &[[f32; 3]; NUM_JOINTS]) -> Result<(), SkinCorrectiveError> {
    for (joint, point) in JOINTS.into_iter().zip(pose) {
        if !point
            .iter()
            .all(|&x| x.is_finite() && f64::from(x).abs() <= MAX_POSITION_M)
        {
            return Err(SkinCorrectiveError::InvalidPosition(joint));
        }
    }
    Ok(())
}

fn flexion(
    pose: &[[f32; 3]; NUM_JOINTS],
    (parent, joint, child): (Joint, Joint, Joint),
) -> Result<f64, SkinCorrectiveError> {
    // Convert before subtraction so precision loss is only from the caller's
    // original f32 positions, not another f32 subtraction.
    let p = pose[parent as usize].map(f64::from);
    let j = pose[joint as usize].map(f64::from);
    let c = pose[child as usize].map(f64::from);
    let a = sub(j, p);
    let b = sub(c, j);
    let la = norm(a);
    let lb = norm(b);
    if !(MIN_SEGMENT_M..=MAX_LENGTH_M).contains(&la)
        || !(MIN_SEGMENT_M..=MAX_LENGTH_M).contains(&lb)
    {
        return Err(SkinCorrectiveError::InvalidSegment(joint));
    }
    let a = mul(a, 1. / la);
    let b = mul(b, 1. / lb);
    // atan2 is stable near parallel and antiparallel. Clamp the dot against
    // floating-point overshoot even though both vectors were normalized.
    Ok(norm(cross(a, b)).atan2(dot(a, b).clamp(-1., 1.)))
}

/// Four model-independent elbow/knee drivers from canonical joint positions
/// (meters, same semantic order as `BodyPoseSource::joints`).
/// The result order is [`BEND_CORRECTIVE_JOINTS`]. Positions must be finite
/// (coordinate magnitude <= 1e6 m), limb segments 1e-5..=10 m. These are
/// numerical input bounds, not human anthropometric calibration.
/// Pure rigid transforms and reflections preserve the unsigned hinge angle.
/// An unchanged/below-rest flexion angle yields exact zero weight; numerical
/// differences <= 1e-6 rad are also treated as neutral. A signed hinge axis,
/// twist, and authored corrective geometry are the adapter's responsibility.
pub fn joint_bend_correctives(
    rest: &[[f32; 3]; NUM_JOINTS],
    current: &[[f32; 3]; NUM_JOINTS],
) -> Result<[JointBendCorrective; 4], SkinCorrectiveError> {
    validate_pose(rest)?;
    validate_pose(current)?;
    // Explicit fixed-size stack array, no allocation or temporal state.
    let mut result = BEND_CORRECTIVE_JOINTS.map(|joint| JointBendCorrective {
        joint,
        rest_flexion_rad: 0.,
        flexion_rad: 0.,
        flexion_delta_rad: 0.,
        weight: 0.,
    });
    for (out, hinge) in result.iter_mut().zip(HINGES) {
        let r = flexion(rest, hinge)?;
        let a = flexion(current, hinge)?;
        let delta = (a - r).max(0.);
        let t = ((delta - BEND_NOISE_RAD) / (FRAC_PI_2 - BEND_NOISE_RAD)).clamp(0., 1.);
        *out = JointBendCorrective {
            joint: hinge.1,
            rest_flexion_rad: r,
            flexion_rad: a,
            flexion_delta_rad: delta,
            weight: t * t * (3. - 2. * t),
        };
    }
    Ok(result)
}

/// Measurements of the actual change of an edge's length. Not predicted skin
/// strain from a joint angle, physical stress, contact pressure, or wrinkles.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgeStrain {
    /// Current length / rest length.
    pub stretch_ratio: f64,
    /// Signed engineering strain (stretch_ratio - 1), unclipped.
    pub engineering_strain: f64,
    /// Geometric shortening relative to rest in [0,1]; 1 for a collapsed edge.
    pub compression: f64,
    /// Positive strain capped to [0,1] for a visualization channel.
    pub elongation: f64,
}

/// Measure a corresponding rest/deformed mesh edge from SI lengths. The
/// adapter must pass endpoints of the same topological edge. Rest length is
/// 1e-8..=10 m (a degenerate rest edge is undefined), current length 0..=10 m.
/// A zero-length current edge is a valid collapse with compression 1. Equal
/// lengths yield exact zero strain and no corrective-channel activation.
pub fn measure_edge_strain(
    rest_length_m: f64,
    current_length_m: f64,
) -> Result<EdgeStrain, SkinCorrectiveError> {
    if !(MIN_REST_EDGE_M..=MAX_LENGTH_M).contains(&rest_length_m)
        || !(0. ..=MAX_LENGTH_M).contains(&current_length_m)
    {
        return Err(SkinCorrectiveError::InvalidEdgeLength);
    }
    let ratio = current_length_m / rest_length_m;
    let strain = ratio - 1.;
    Ok(EdgeStrain {
        stretch_ratio: ratio,
        engineering_strain: strain,
        compression: (-strain).clamp(0., 1.),
        elongation: strain.clamp(0., 1.),
    })
}

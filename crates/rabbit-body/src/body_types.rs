//! Shared engine-independent canonical body types.
use crate::{contact_load::ZoneContactMetrics, BodyError, MuscleState};
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyMotion {
    Stand,
    Walk,
    Jump,
    BarbellSquat,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyEquipment {
    Baseline,
    Cloth,
    Armor,
}
#[derive(Clone, Copy, Debug)]
pub struct BodyProfile {
    pub height_m: f64,
    pub mass_kg: f64,
}
impl Default for BodyProfile {
    fn default() -> Self {
        Self {
            height_m: 1.68,
            mass_kg: 64.,
        }
    }
}
impl BodyProfile {
    pub fn validate(self) -> Result<Self, BodyError> {
        if !(1.45..=2.0).contains(&self.height_m) || !(45. ..=120.).contains(&self.mass_kg) {
            Err(BodyError::BodyProfile)
        } else {
            Ok(self)
        }
    }
    pub(crate) fn scale(self) -> f64 {
        self.height_m / 1.68
    }
    pub(crate) fn width(self) -> f64 {
        (self.mass_kg / 64. / self.scale()).sqrt().clamp(0.82, 1.30)
    }
}
#[repr(usize)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Joint {
    Pelvis,
    Lumbar,
    Chest,
    Neck,
    Head,
    LeftShoulder,
    LeftElbow,
    LeftWrist,
    LeftHand,
    RightShoulder,
    RightElbow,
    RightWrist,
    RightHand,
    LeftHip,
    LeftKnee,
    LeftAnkle,
    LeftToe,
    RightHip,
    RightKnee,
    RightAnkle,
    RightToe,
}
pub const NUM_JOINTS: usize = 21;
pub const JOINTS: [Joint; NUM_JOINTS] = [
    Joint::Pelvis,
    Joint::Lumbar,
    Joint::Chest,
    Joint::Neck,
    Joint::Head,
    Joint::LeftShoulder,
    Joint::LeftElbow,
    Joint::LeftWrist,
    Joint::LeftHand,
    Joint::RightShoulder,
    Joint::RightElbow,
    Joint::RightWrist,
    Joint::RightHand,
    Joint::LeftHip,
    Joint::LeftKnee,
    Joint::LeftAnkle,
    Joint::LeftToe,
    Joint::RightHip,
    Joint::RightKnee,
    Joint::RightAnkle,
    Joint::RightToe,
];
pub const JOINT_PARENTS: [Option<Joint>; NUM_JOINTS] = [
    None,
    Some(Joint::Pelvis),
    Some(Joint::Lumbar),
    Some(Joint::Chest),
    Some(Joint::Neck),
    Some(Joint::Chest),
    Some(Joint::LeftShoulder),
    Some(Joint::LeftElbow),
    Some(Joint::LeftWrist),
    Some(Joint::Chest),
    Some(Joint::RightShoulder),
    Some(Joint::RightElbow),
    Some(Joint::RightWrist),
    Some(Joint::Pelvis),
    Some(Joint::LeftHip),
    Some(Joint::LeftKnee),
    Some(Joint::LeftAnkle),
    Some(Joint::Pelvis),
    Some(Joint::RightHip),
    Some(Joint::RightKnee),
    Some(Joint::RightAnkle),
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodyPart {
    Torso,
    Head,
    Neck,
    UpperArm,
    Forearm,
    Hand,
    Thigh,
    Shin,
    Foot,
}
#[derive(Clone, Copy, Debug)]
pub struct BodyRegion {
    pub part: BodyPart,
    pub first_index: u32,
    pub index_count: u32,
}
#[repr(usize)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TissueZone {
    LeftChest,
    RightChest,
    Abdomen,
    LeftHip,
    RightHip,
    LeftThigh,
    RightThigh,
    LeftCalf,
    RightCalf,
    LeftUpperArm,
    RightUpperArm,
}
pub const TISSUE_ZONES: [TissueZone; 11] = [
    TissueZone::LeftChest,
    TissueZone::RightChest,
    TissueZone::Abdomen,
    TissueZone::LeftHip,
    TissueZone::RightHip,
    TissueZone::LeftThigh,
    TissueZone::RightThigh,
    TissueZone::LeftCalf,
    TissueZone::RightCalf,
    TissueZone::LeftUpperArm,
    TissueZone::RightUpperArm,
];
#[derive(Clone, Copy, Debug, Default)]
pub struct TissueMetrics {
    pub displacement_m: [f64; 3],
    pub velocity_m_s: [f64; 3],
    pub limit_m: f64,
    pub energy_j: f64,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct BodyMetrics {
    pub time_s: f64,
    pub equipment_mass_kg: f64,
    pub root_y_m: f64,
    pub floor_contact: [bool; 2],
    /// Geometric virtual sole diagnostics only for reference-calibrated Walk.
    pub gait_virtual_sole_evaluated: bool,
    pub foot_sole_clearance_m: [f64; 2],
    pub foot_support_point_m: [[f64; 3]; 2],
    /// Current effective gait cycle frequency (in-place treadmill, not m/s).
    pub walk_frequency_hz: f64,
    pub walk_phase: f64,
    /// Present only in the prescribed two-bone-IK barbell squat scene.
    pub barbell_squat: Option<crate::BarbellSquatMetrics>,
    pub root_acceleration_m_s2: [f64; 3],
    pub external_acceleration_m_s2: [f64; 3],
    pub tissues: [TissueMetrics; 11],
    pub thighs: [MuscleState; 2],
    pub calves: [MuscleState; 2],
    pub upper_arms: [MuscleState; 2],
    pub max_tissue_displacement_m: f64,
    pub tissue_energy_j: f64,
    pub max_envelope_volume_error: f64,
    pub envelope_volume_evaluated: bool,
    /// Kinematic segment-mass centroid and inferred vertical support, not inverse dynamics.
    pub center_of_mass_m: [f64; 3],
    pub center_of_mass_acceleration_m_s2: [f64; 3],
    pub support_force_n: f64,
    pub contact_load_n: [f64; 2],
    pub coupling_enabled: bool,
    pub coupling_energy_j: f64,
    pub coupling_force_max_n: f64,
    pub network_internal_force_residual_n: f64,
    pub network_energy_j: f64,
    pub network_linear_residual_n_s: f64,
    pub contact_active_set_converged: bool,
    pub contact_loads: [ZoneContactMetrics; 11],
    pub step_count: u64,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TissueParameters {
    pub frequency_hz: f64,
    pub damping_ratio: f64,
    pub max_displacement_m: f64,
    pub effective_mass_kg: f64,
    pub support_sensitivity: f64,
}
impl TissueParameters {
    pub fn for_zone(zone: TissueZone) -> Self {
        let (hz, zeta, max, mass, support) = match zone {
            TissueZone::LeftChest | TissueZone::RightChest => (3.6, 0.42, 0.020, 0.45, 1.0),
            TissueZone::Abdomen => (4.5, 0.50, 0.012, 1.1, 0.8),
            TissueZone::LeftHip | TissueZone::RightHip => (4.8, 0.44, 0.016, 0.8, 0.9),
            TissueZone::LeftThigh | TissueZone::RightThigh => (6.2, 0.38, 0.012, 1.2, 0.6),
            TissueZone::LeftCalf | TissueZone::RightCalf => (7.1, 0.42, 0.009, 0.5, 0.4),
            _ => (5.8, 0.41, 0.010, 0.35, 0.5),
        };
        Self {
            frequency_hz: hz,
            damping_ratio: zeta,
            max_displacement_m: max,
            effective_mass_kg: mass,
            support_sensitivity: support,
        }
    }
    pub fn validate(self) -> Result<Self, BodyError> {
        if !(2. ..=8.5).contains(&self.frequency_hz)
            || !(0.25..=0.95).contains(&self.damping_ratio)
            || !(0.001..=0.030).contains(&self.max_displacement_m)
            || !(0.1..=5.).contains(&self.effective_mass_kg)
            || !(0. ..=1.).contains(&self.support_sensitivity)
        {
            Err(BodyError::TissueParameters)
        } else {
            Ok(self)
        }
    }
}

//! External aggregate gait comparator. No clinical pass threshold, fitted phase,
//! force validation, or individual motion trajectory. All comparisons are 2-D
//! landmark proxies at an explicitly aligned, normalized gait phase.
use crate::{
    math::{mix, sub, V},
    AnatomyProfile, BodyDynamics, BodyMotion, Joint, NUM_JOINTS, TISSUE_FIXED_STEP_S,
};
use std::fmt;

pub const GAIT_PHASE_POINTS: usize = 101;
pub const GAIT_REFERENCE_SHA256: &str =
    "cf23a09af08e4377f8ee1cb07aeeb8839451eb240fff962dd1ca2e24faaf8c68";
pub const GAIT_REFERENCE_VERSION: &str =
    "PhysioGaitNorm adult_reference v2.0.0 (WBDS Fukuchi, 24 adults)";
pub const GAIT_REFERENCE_LICENSE: &str = "CC-BY-4.0";
pub const GAIT_REFERENCE_COMMIT: &str = "d0515106eb093134aa9afce99a087d0b4b6af86a";
pub const BASE_WALK_FREQUENCY_HZ: f64 = 0.90;
const N: usize = GAIT_PHASE_POINTS;
const FIXTURE: &str = include_str!("../fixtures/reference-motion/adult_reference_bands_101.csv");
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum GaitStyle {
    #[default]
    Legacy,
    Pendular,
    /// Explicit aggregate-mean-conditioned procedural IK; not validation on its training cohort.
    ReferenceCalibrated,
}
impl GaitStyle {
    pub fn name(self) -> &'static str {
        match self {
            Self::Legacy => "legacy",
            Self::Pendular => "pendular",
            Self::ReferenceCalibrated => "reference-calibrated",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum GaitVariable {
    PelvicTilt,
    PelvicObliquity,
    PelvicRotation,
    HipFlexion,
    HipAdduction,
    HipRotation,
    KneeFlexion,
    AnkleDorsiflexion,
    FootProgression,
}
pub const GAIT_VARIABLES: [GaitVariable; 9] = [
    GaitVariable::PelvicTilt,
    GaitVariable::PelvicObliquity,
    GaitVariable::PelvicRotation,
    GaitVariable::HipFlexion,
    GaitVariable::HipAdduction,
    GaitVariable::HipRotation,
    GaitVariable::KneeFlexion,
    GaitVariable::AnkleDorsiflexion,
    GaitVariable::FootProgression,
];
pub const GAIT_COMPARABLE: [GaitVariable; 3] = [
    GaitVariable::HipFlexion,
    GaitVariable::KneeFlexion,
    GaitVariable::AnkleDorsiflexion,
];
impl GaitVariable {
    pub fn name(self) -> &'static str {
        match self {
            Self::PelvicTilt => "pelvic_tilt",
            Self::PelvicObliquity => "pelvic_obliquity",
            Self::PelvicRotation => "pelvic_rotation",
            Self::HipFlexion => "hip_flexion",
            Self::HipAdduction => "hip_adduction",
            Self::HipRotation => "hip_rotation",
            Self::KneeFlexion => "knee_flexion",
            Self::AnkleDorsiflexion => "ankle_dorsiflexion",
            Self::FootProgression => "foot_progression",
        }
    }
    /// Explicit comparison assumption or reason the reference channel is not compared.
    pub fn convention(self) -> &'static str {
        match self {
            Self::HipFlexion => "2D thigh from downward world vertical; + anterior flexion; neutral pelvis assumed, no anatomic pelvis frame",
            Self::KneeFlexion => "2D thigh minus shank inclination; + flexion; negative extension permitted; no transverse rotation",
            Self::AnkleDorsiflexion => "2D toe-axis pitch minus authored rest foot pitch minus shank inclination; + dorsiflexion; authored neutral offset, not calibrated anatomic foot frame",
            Self::PelvicTilt | Self::PelvicObliquity | Self::PelvicRotation => "not comparable: no anatomical pelvis orientation landmarks/frame",
            Self::HipAdduction | Self::HipRotation => "not comparable: no full 3D thigh/pelvis joint coordinate systems",
            Self::FootProgression => "not comparable: no independent 3D foot segment coordinate frame or stance roll/yaw",
        }
    }
    pub fn comparable(self) -> bool {
        GAIT_COMPARABLE.contains(&self)
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GaitBandPoint {
    pub mean_deg: f64,
    pub sd_deg: f64,
}
#[derive(Clone, Debug)]
pub struct GaitReference {
    bands: [[GaitBandPoint; N]; 9],
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct GaitError(pub String);
impl fmt::Display for GaitError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for GaitError {}
fn error(message: impl Into<String>) -> GaitError {
    GaitError(message.into())
}

impl GaitReference {
    /// Exact bundled aggregate; SHA/MD5 verification against published source is
    /// separate from schema validation (see fixture README and verification script).
    pub fn embedded() -> Result<Self, GaitError> {
        Self::parse(FIXTURE)
    }
    /// Parse only the named, bounded five-column aggregate format. The order of
    /// variables is not significant; every variable must have exactly phases 0..100.
    /// A parsed external table does not inherit the embedded fixture's provenance.
    pub fn parse(csv: &str) -> Result<Self, GaitError> {
        if csv.len() > 64 * 1024 {
            return Err(error("gait table exceeds 64 KiB"));
        }
        let mut lines = csv.lines();
        if lines.next() != Some("\"variable\",\"percent\",\"point\",\"mean\",\"sd\"") {
            return Err(error("invalid aggregate gait CSV header"));
        }
        let mut bands = [[GaitBandPoint::default(); N]; 9];
        let mut seen = [[false; N]; 9];
        for (row, line) in lines.enumerate() {
            let fail = || error(format!("invalid/duplicate gait row {}", row + 2));
            if row >= 9 * N {
                return Err(fail());
            }
            let mut cells = line.split(',');
            let name = cells
                .next()
                .and_then(|s| s.strip_prefix('"'))
                .and_then(|s| s.strip_suffix('"'))
                .ok_or_else(fail)?;
            let variable = GAIT_VARIABLES
                .into_iter()
                .find(|&v| v.name() == name)
                .ok_or_else(fail)?;
            let phase = cells
                .next()
                .and_then(|s| s.parse::<usize>().ok())
                .filter(|&p| p < N)
                .ok_or_else(fail)?;
            let point = cells
                .next()
                .and_then(|s| s.parse::<usize>().ok())
                .ok_or_else(fail)?;
            let mean_deg = cells
                .next()
                .and_then(|s| s.parse::<f64>().ok())
                .ok_or_else(fail)?;
            let sd_deg = cells
                .next()
                .and_then(|s| s.parse::<f64>().ok())
                .ok_or_else(fail)?;
            if cells.next().is_some()
                || point != phase + 1
                || seen[variable as usize][phase]
                || !(-180. ..=180.).contains(&mean_deg)
                || !(0. ..=180.).contains(&sd_deg)
            {
                return Err(fail());
            }
            seen[variable as usize][phase] = true;
            bands[variable as usize][phase] = GaitBandPoint { mean_deg, sd_deg };
        }
        if seen.iter().flatten().any(|&v| !v) {
            return Err(error("gait table missing variable/phase rows"));
        }
        Ok(Self { bands })
    }
    pub fn band(&self, variable: GaitVariable) -> &[GaitBandPoint; N] {
        &self.bands[variable as usize]
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SagittalAngles {
    pub hip_flexion_deg: f64,
    pub knee_flexion_deg: f64,
    pub ankle_dorsiflexion_deg: f64,
}
fn signed_degrees(a: f64) -> f64 {
    (a + 180.).rem_euclid(360.) - 180.
}
fn inclination(v: V, from_down: bool) -> Result<f64, GaitError> {
    if v.iter().any(|x| !x.is_finite()) || v[1].hypot(v[2]) < 1e-8 {
        return Err(error("nonfinite or degenerate sagittal landmark vector"));
    }
    Ok(if from_down {
        v[2].atan2(-v[1])
    } else {
        v[1].atan2(v[2])
    }
    .to_degrees())
}
/// Right-leg flexion from the canonical world +Y up, +Z front projection.
/// Rest foot pitch is from the profile, not estimated from reference curves.
pub fn right_sagittal_angles(
    hip: V,
    knee: V,
    ankle: V,
    toe: V,
    rest_foot: V,
) -> Result<SagittalAngles, GaitError> {
    let thigh = inclination(sub(knee, hip), true)?;
    let shin = inclination(sub(ankle, knee), true)?;
    let foot = inclination(sub(toe, ankle), false)?;
    let neutral = inclination(rest_foot, false)?;
    Ok(SagittalAngles {
        hip_flexion_deg: thigh,
        knee_flexion_deg: signed_degrees(thigh - shin),
        ankle_dorsiflexion_deg: signed_degrees(foot - neutral - shin),
    })
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct GaitSample {
    pub phase_percent: u8,
    pub hip_flexion_deg: f64,
    pub knee_flexion_deg: f64,
    pub ankle_dorsiflexion_deg: f64,
    pub pelvis_y_m: f64,
    pub com_y_m: f64,
    /// [left, right], sampled nearest simulation tick; not measured contact events.
    pub contact: [bool; 2],
    /// Estimated right support divided by model body weight. Not measured or inverse dynamics.
    pub estimated_right_support_bw: f64,
    pub virtual_sole_evaluated: bool,
    pub foot_sole_clearance_m: [f64; 2],
    pub foot_support_point_m: [[f64; 3]; 2],
}
impl GaitSample {
    pub fn angle_deg(self, variable: GaitVariable) -> Option<f64> {
        match variable {
            GaitVariable::HipFlexion => Some(self.hip_flexion_deg),
            GaitVariable::KneeFlexion => Some(self.knee_flexion_deg),
            GaitVariable::AnkleDorsiflexion => Some(self.ankle_dorsiflexion_deg),
            _ => None,
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GaitCurveMetrics {
    pub variable: GaitVariable,
    pub rmse_deg: f64,
    pub mae_deg: f64,
    pub bias_deg: f64,
    pub reference_min_deg: f64,
    pub reference_max_deg: f64,
    pub engine_min_deg: f64,
    pub engine_max_deg: f64,
    pub within_one_sd_percent: f64,
    pub reference_peak_phase_percent: u8,
    pub engine_peak_phase_percent: u8,
    /// Shortest signed engine minus measured maximum phase (percentage points).
    pub peak_phase_error_percent: f64,
}
/// Equal weights over the 101 reported points including the 0/100 endpoints;
/// mean +/- one between-participant SD is descriptive, not confidence interval
/// or clinical success. No phase/offset/scale fitting is performed.
pub fn compare_gait_curve(
    variable: GaitVariable,
    sample: &[f64; N],
    band: &[GaitBandPoint; N],
) -> Result<GaitCurveMetrics, GaitError> {
    if !variable.comparable()
        || sample.iter().any(|x| !(-180. ..=180.).contains(x))
        || band
            .iter()
            .any(|x| !(-180. ..=180.).contains(&x.mean_deg) || !(0. ..=180.).contains(&x.sd_deg))
    {
        return Err(error("noncomparable channel or invalid gait angle"));
    }
    let mut m = GaitCurveMetrics {
        variable,
        rmse_deg: 0.,
        mae_deg: 0.,
        bias_deg: 0.,
        reference_min_deg: band[0].mean_deg,
        reference_max_deg: band[0].mean_deg,
        engine_min_deg: sample[0],
        engine_max_deg: sample[0],
        within_one_sd_percent: 0.,
        reference_peak_phase_percent: 0,
        engine_peak_phase_percent: 0,
        peak_phase_error_percent: 0.,
    };
    for i in 0..N {
        let residual = sample[i] - band[i].mean_deg;
        m.rmse_deg += residual * residual;
        m.mae_deg += residual.abs();
        m.bias_deg += residual;
        if residual.abs() <= band[i].sd_deg {
            m.within_one_sd_percent += 1.;
        }
        m.reference_min_deg = m.reference_min_deg.min(band[i].mean_deg);
        m.engine_min_deg = m.engine_min_deg.min(sample[i]);
        // Ties select earliest phase; 100 is cyclically equivalent to 0.
        if band[i].mean_deg > m.reference_max_deg {
            m.reference_max_deg = band[i].mean_deg;
            m.reference_peak_phase_percent = i as u8;
        }
        if sample[i] > m.engine_max_deg {
            m.engine_max_deg = sample[i];
            m.engine_peak_phase_percent = i as u8;
        }
    }
    m.rmse_deg = (m.rmse_deg / N as f64).sqrt();
    m.mae_deg /= N as f64;
    m.bias_deg /= N as f64;
    m.within_one_sd_percent *= 100. / N as f64;
    m.peak_phase_error_percent =
        (f64::from(m.engine_peak_phase_percent) - f64::from(m.reference_peak_phase_percent) + 50.)
            .rem_euclid(100.)
            - 50.;
    Ok(m)
}
#[derive(Clone, Debug)]
pub struct GaitCycle {
    pub style: GaitStyle,
    pub profile_id: String,
    pub stride_duration_s: f64,
    pub samples: [GaitSample; N],
    pub diagnostics: GaitDiagnostics,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct GaitDiagnostics {
    pub fixed_ticks: usize,
    pub max_root_speed_m_s: f64,
    pub max_joint_speed_m_s: f64,
    pub max_root_accel_m_s2: f64,
    pub minimum_sole_clearance_m: Option<f64>,
    pub peak_swing_clearance_m: Option<f64>,
    pub supported_tick_fraction: f64,
    pub max_tissue_displacement_m: f64,
}
#[derive(Clone, Debug)]
pub struct GaitComparison {
    pub style: GaitStyle,
    pub profile_id: String,
    /// Model stride duration, not known/measured reference duration.
    pub stride_duration_s: f64,
    pub samples: [GaitSample; N],
    pub metrics: [GaitCurveMetrics; 3],
    pub diagnostics: GaitDiagnostics,
}
#[derive(Clone, Copy)]
struct Snapshot {
    joints: [V; NUM_JOINTS],
    com_y_m: f64,
    contact: [bool; 2],
    estimated_right_support_bw: f64,
    virtual_sole_evaluated: bool,
    foot_sole_clearance_m: [f64; 2],
    foot_support_point_m: [[f64; 3]; 2],
    root_accel_m_s2: f64,
    max_tissue_displacement_m: f64,
}
impl Snapshot {
    fn capture(r: &BodyDynamics) -> Self {
        let m = r.body_metrics();
        Self {
            joints: r.joints().map(|p| p.map(f64::from)),
            com_y_m: m.center_of_mass_m[1],
            contact: m.floor_contact,
            estimated_right_support_bw: m.contact_load_n[1]
                / (r.profile().mass_kg * (-crate::EARTH_GRAVITY_M_S2[1])),
            virtual_sole_evaluated: m.gait_virtual_sole_evaluated,
            foot_sole_clearance_m: m.foot_sole_clearance_m,
            foot_support_point_m: m.foot_support_point_m,
            root_accel_m_s2: crate::math::norm(m.root_acceleration_m_s2),
            max_tissue_displacement_m: m.max_tissue_displacement_m,
        }
    }
}
/// Sample actual baseline-support 240Hz dynamics over normalized right-limb
/// phase at the requested in-place cadence. For ReferenceCalibrated, the
/// immutable embedded WBDS mean is the target, independent of the comparator.
/// No phase alignment optimization, no mesh, no measured force input.
pub fn sample_gait(
    anatomy: &AnatomyProfile,
    style: GaitStyle,
    frequency_hz: f64,
) -> Result<GaitCycle, GaitError> {
    let mut rig = BodyDynamics::with_anatomy(anatomy.clone()).map_err(|e| error(e.to_string()))?;
    rig.set_gait_style(style);
    rig.set_walk_frequency_hz(frequency_hz)
        .map_err(|e| error(e.to_string()))?;
    let stride = 1. / frequency_hz;
    let start_s = 1.5 * stride;
    let rest = &anatomy.rest_joints_m;
    let hip = Joint::RightHip as usize;
    let rest_foot = sub(rest[hip + 3], rest[hip + 2]);
    let mut samples = [GaitSample::default(); N];
    let mut previous = Snapshot::capture(&rig);
    let mut current = previous;
    let mut tick = 0_u64;
    let mut diagnostics = GaitDiagnostics::default();
    let mut supported = 0_usize;
    for (phase, out) in samples.iter_mut().enumerate() {
        let sample_s = start_s + stride * phase as f64 / 100.;
        let target_tick = sample_s / TISSUE_FIXED_STEP_S;
        while (tick as f64) + 1e-8 < target_tick {
            previous = current;
            rig.advance(TISSUE_FIXED_STEP_S, BodyMotion::Walk)
                .map_err(|e| error(e.to_string()))?;
            current = Snapshot::capture(&rig);
            tick += 1;
            if tick as f64 * TISSUE_FIXED_STEP_S >= start_s
                && tick as f64 * TISSUE_FIXED_STEP_S <= start_s + stride
            {
                diagnostics.fixed_ticks += 1;
                supported += usize::from(current.contact.iter().any(|&v| v));
                let root_speed = crate::math::norm(sub(current.joints[0], previous.joints[0]))
                    / TISSUE_FIXED_STEP_S;
                diagnostics.max_root_speed_m_s = diagnostics.max_root_speed_m_s.max(root_speed);
                for (a, b) in current.joints.iter().zip(previous.joints) {
                    diagnostics.max_joint_speed_m_s = diagnostics
                        .max_joint_speed_m_s
                        .max(crate::math::norm(sub(*a, b)) / TISSUE_FIXED_STEP_S);
                }
                diagnostics.max_root_accel_m_s2 =
                    diagnostics.max_root_accel_m_s2.max(current.root_accel_m_s2);
                diagnostics.max_tissue_displacement_m = diagnostics
                    .max_tissue_displacement_m
                    .max(current.max_tissue_displacement_m);
                if current.virtual_sole_evaluated {
                    for k in 0..2 {
                        let d = current.foot_sole_clearance_m[k];
                        diagnostics.minimum_sole_clearance_m =
                            Some(diagnostics.minimum_sole_clearance_m.map_or(d, |x| x.min(d)));
                        if !current.contact[k] {
                            diagnostics.peak_swing_clearance_m =
                                Some(diagnostics.peak_swing_clearance_m.map_or(d, |x| x.max(d)));
                        }
                    }
                }
            }
        }
        let u = (target_tick - (tick as f64 - 1.)).clamp(0., 1.);
        let at = |i: usize| mix(previous.joints[i], current.joints[i], u);
        let a = right_sagittal_angles(at(hip), at(hip + 1), at(hip + 2), at(hip + 3), rest_foot)?;
        *out = GaitSample {
            phase_percent: phase as u8,
            hip_flexion_deg: a.hip_flexion_deg,
            knee_flexion_deg: a.knee_flexion_deg,
            ankle_dorsiflexion_deg: a.ankle_dorsiflexion_deg,
            pelvis_y_m: at(Joint::Pelvis as usize)[1],
            com_y_m: previous.com_y_m * (1. - u) + current.com_y_m * u,
            contact: if u >= 0.5 {
                current.contact
            } else {
                previous.contact
            },
            estimated_right_support_bw: previous.estimated_right_support_bw * (1. - u)
                + current.estimated_right_support_bw * u,
            virtual_sole_evaluated: current.virtual_sole_evaluated
                && previous.virtual_sole_evaluated,
            foot_sole_clearance_m: std::array::from_fn(|i| {
                previous.foot_sole_clearance_m[i] * (1. - u) + current.foot_sole_clearance_m[i] * u
            }),
            foot_support_point_m: std::array::from_fn(|i| {
                mix(
                    previous.foot_support_point_m[i],
                    current.foot_support_point_m[i],
                    u,
                )
            }),
        };
    }
    diagnostics.supported_tick_fraction = supported as f64 / diagnostics.fixed_ticks as f64;
    Ok(GaitCycle {
        style,
        profile_id: anatomy.id.clone(),
        stride_duration_s: stride,
        samples,
        diagnostics,
    })
}
/// Default cadence comparison. The ReferenceCalibrated result on the embedded
/// same-cohort reference is calibration agreement only, not validation.
pub fn compare_gait(
    anatomy: &AnatomyProfile,
    style: GaitStyle,
    reference: &GaitReference,
) -> Result<GaitComparison, GaitError> {
    compare_gait_at_frequency(anatomy, style, reference, BASE_WALK_FREQUENCY_HZ)
}
pub fn compare_gait_at_frequency(
    anatomy: &AnatomyProfile,
    style: GaitStyle,
    reference: &GaitReference,
    frequency_hz: f64,
) -> Result<GaitComparison, GaitError> {
    let cycle = sample_gait(anatomy, style, frequency_hz)?;
    let samples = cycle.samples;
    let metric = |v| {
        compare_gait_curve(
            v,
            &samples.map(|s| s.angle_deg(v).expect("only compared channels")),
            reference.band(v),
        )
    };
    let metrics = [
        metric(GaitVariable::HipFlexion)?,
        metric(GaitVariable::KneeFlexion)?,
        metric(GaitVariable::AnkleDorsiflexion)?,
    ];
    Ok(GaitComparison {
        style,
        profile_id: anatomy.id.clone(),
        stride_duration_s: cycle.stride_duration_s,
        samples,
        metrics,
        diagnostics: cycle.diagnostics,
    })
}

//! Schreiber & Moissenet / GaitAtlas independent aggregate comparison.
//! These data are NEVER used to generate a trajectory or choose solver parameters.
use crate::{
    compare_gait_curve, sample_gait, AnatomyProfile, GaitBandPoint, GaitCurveMetrics, GaitCycle,
    GaitError, GaitStyle, GaitVariable, BASE_WALK_FREQUENCY_HZ, GAIT_COMPARABLE, GAIT_PHASE_POINTS,
};
const N: usize = GAIT_PHASE_POINTS;
const ANGLES: &str =
    include_str!("../fixtures/reference-motion/holdout-schreiber-2019/schreiber_angles_101.csv");
const VERTICAL: &str = include_str!(
    "../fixtures/reference-motion/holdout-schreiber-2019/schreiber_vertical_grf_101.csv"
);
pub const GAIT_HOLDOUT_VERSION: &str =
    "GaitAtlas v1.0.0, Schreiber & Moissenet 2019, Level Walking (50 adults)";
pub const GAIT_HOLDOUT_LICENSE: &str = "CC-BY-4.0";
pub const GAIT_HOLDOUT_ANGLES_SHA256: &str =
    "5533533a8013ae7f0df2f1a8b3cb0f2aef527daa52870bf09e28cbed7d9fa648";
pub const GAIT_HOLDOUT_GRF_SHA256: &str =
    "f1dc6fd305812a64bb6a1c37770d1770e06805deb3e72a1b57f3f3eca2d0aa5e";
/// Descriptive right-foot force threshold for phase-above-threshold checks.
/// Not a gait-event detector based on individual observations.
pub const GRF_PHASE_THRESHOLD_BW: f64 = 0.05;
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ForceBandPoint {
    pub mean_bw: f64,
    pub sd_bw: f64,
}
#[derive(Clone, Debug)]
pub struct GaitHoldout {
    bands: [[GaitBandPoint; N]; 3],
    vertical: [ForceBandPoint; N],
}
fn error(s: impl Into<String>) -> GaitError {
    GaitError(s.into())
}
fn unquote(s: &str) -> Option<&str> {
    s.strip_prefix('"')?.strip_suffix('"')
}
fn table<const C: usize>(
    csv: &str,
    variables: [&str; C],
    mean_bounds: [f64; 2],
    sd_max: f64,
) -> Result<[[[f64; 2]; N]; C], GaitError> {
    if csv.len() > 64 * 1024 {
        return Err(error("holdout table exceeds 64 KiB"));
    }
    let mut lines = csv.lines();
    if lines.next() != Some("\"variable\",\"percent\",\"point\",\"mean\",\"sd\"") {
        return Err(error("invalid holdout header"));
    }
    let mut seen = [[false; N]; C];
    let mut table = [[[0.; 2]; N]; C];
    for (row, line) in lines.enumerate() {
        let fail = || error(format!("invalid/duplicate holdout row {}", row + 2));
        if row >= C * N {
            return Err(fail());
        }
        let mut cells = line.split(',');
        let name = cells.next().and_then(unquote).ok_or_else(fail)?;
        let channel = variables.iter().position(|&n| n == name).ok_or_else(fail)?;
        let phase = cells
            .next()
            .and_then(unquote)
            .and_then(|s| s.parse::<usize>().ok())
            .filter(|&p| p < N)
            .ok_or_else(fail)?;
        let point = cells
            .next()
            .and_then(unquote)
            .and_then(|s| s.parse::<usize>().ok())
            .ok_or_else(fail)?;
        let mean = cells
            .next()
            .and_then(unquote)
            .and_then(|s| s.parse::<f64>().ok())
            .filter(|x| (mean_bounds[0]..=mean_bounds[1]).contains(x))
            .ok_or_else(fail)?;
        let sd = cells
            .next()
            .and_then(unquote)
            .and_then(|s| s.parse::<f64>().ok())
            .filter(|x| (0. ..=sd_max).contains(x))
            .ok_or_else(fail)?;
        if cells.next().is_some() || point != phase + 1 || seen[channel][phase] {
            return Err(fail());
        }
        seen[channel][phase] = true;
        table[channel][phase] = [mean, sd];
    }
    if seen.iter().flatten().any(|&v| !v) {
        return Err(error("holdout missing phase/channel"));
    }
    Ok(table)
}
impl GaitHoldout {
    pub fn embedded() -> Result<Self, GaitError> {
        Self::parse(ANGLES, VERTICAL)
    }
    /// Same strict aggregate phase schema; external inputs do not inherit fixture provenance.
    pub fn parse(angle_csv: &str, vertical_csv: &str) -> Result<Self, GaitError> {
        let bands = table(
            angle_csv,
            GAIT_COMPARABLE.map(GaitVariable::name),
            [-180., 180.],
            180.,
        )?
        .map(|band| band.map(|[mean_deg, sd_deg]| GaitBandPoint { mean_deg, sd_deg }));
        let vertical = table(vertical_csv, ["vertical_grf"], [-0.2, 6.], 6.)?[0]
            .map(|[mean_bw, sd_bw]| ForceBandPoint { mean_bw, sd_bw });
        Ok(Self { bands, vertical })
    }
    pub fn band(&self, v: GaitVariable) -> Option<&[GaitBandPoint; N]> {
        GAIT_COMPARABLE
            .iter()
            .position(|&x| x == v)
            .map(|i| &self.bands[i])
    }
    pub fn vertical_grf_band(&self) -> &[ForceBandPoint; N] {
        &self.vertical
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VerticalGrfMetrics {
    pub rmse_bw: f64,
    pub mae_bw: f64,
    pub bias_bw: f64,
    pub reference_peak_bw: f64,
    pub engine_peak_bw: f64,
    pub reference_peak_phase_percent: u8,
    pub engine_peak_phase_percent: u8,
    pub peak_phase_error_percent: f64,
    pub within_one_sd_percent: f64,
    pub reference_phase_above_threshold_percent: f64,
    pub engine_phase_above_threshold_percent: f64,
    pub engine_contact_flag_percent: f64,
}
/// Dimensionless BW waveform score vs inferred right support only. No measured
/// physical time, impulse, absolute newtons, lateral GRF, or tissue validation.
pub fn compare_vertical_grf(
    sample: &[f64; N],
    contacts: &[bool; N],
    reference: &[ForceBandPoint; N],
) -> Result<VerticalGrfMetrics, GaitError> {
    if sample.iter().any(|x| !(0. ..=6.000001).contains(x))
        || reference
            .iter()
            .any(|b| !(-0.2..=6.).contains(&b.mean_bw) || !(0. ..=6.).contains(&b.sd_bw))
    {
        return Err(error("invalid GRF waveform values"));
    }
    let mut m = VerticalGrfMetrics {
        rmse_bw: 0.,
        mae_bw: 0.,
        bias_bw: 0.,
        reference_peak_bw: reference[0].mean_bw,
        engine_peak_bw: sample[0],
        reference_peak_phase_percent: 0,
        engine_peak_phase_percent: 0,
        peak_phase_error_percent: 0.,
        within_one_sd_percent: 0.,
        reference_phase_above_threshold_percent: 0.,
        engine_phase_above_threshold_percent: 0.,
        engine_contact_flag_percent: 0.,
    };
    for i in 0..N {
        let r = sample[i] - reference[i].mean_bw;
        m.rmse_bw += r * r;
        m.mae_bw += r.abs();
        m.bias_bw += r;
        if r.abs() <= reference[i].sd_bw {
            m.within_one_sd_percent += 1.;
        }
        if reference[i].mean_bw > GRF_PHASE_THRESHOLD_BW {
            m.reference_phase_above_threshold_percent += 1.;
        }
        if sample[i] > GRF_PHASE_THRESHOLD_BW {
            m.engine_phase_above_threshold_percent += 1.;
        }
        if contacts[i] {
            m.engine_contact_flag_percent += 1.;
        }
        if sample[i] > m.engine_peak_bw {
            m.engine_peak_bw = sample[i];
            m.engine_peak_phase_percent = i as u8;
        }
        if reference[i].mean_bw > m.reference_peak_bw {
            m.reference_peak_bw = reference[i].mean_bw;
            m.reference_peak_phase_percent = i as u8;
        }
    }
    m.rmse_bw = (m.rmse_bw / N as f64).sqrt();
    m.mae_bw /= N as f64;
    m.bias_bw /= N as f64;
    let factor = 100. / N as f64;
    m.within_one_sd_percent *= factor;
    m.reference_phase_above_threshold_percent *= factor;
    m.engine_phase_above_threshold_percent *= factor;
    m.engine_contact_flag_percent *= factor;
    m.peak_phase_error_percent =
        (f64::from(m.engine_peak_phase_percent) - f64::from(m.reference_peak_phase_percent) + 50.)
            .rem_euclid(100.)
            - 50.;
    Ok(m)
}
#[derive(Clone, Debug)]
pub struct GaitHoldoutComparison {
    pub cycle: GaitCycle,
    pub metrics: [GaitCurveMetrics; 3],
    pub vertical_grf_metrics: VerticalGrfMetrics,
}
/// Run the frozen gait at its default cadence with no holdout input to dynamics.
/// Only after the independent cycle is generated, evaluate its curves.
pub fn compare_holdout(
    anatomy: &AnatomyProfile,
    style: GaitStyle,
    holdout: &GaitHoldout,
) -> Result<GaitHoldoutComparison, GaitError> {
    let cycle = sample_gait(anatomy, style, BASE_WALK_FREQUENCY_HZ)?;
    let metrics_for = |v: GaitVariable| {
        compare_gait_curve(
            v,
            &cycle
                .samples
                .map(|s| s.angle_deg(v).expect("compatible variable")),
            holdout.band(v).expect("three holdout channels"),
        )
    };
    let metrics = [
        metrics_for(GaitVariable::HipFlexion)?,
        metrics_for(GaitVariable::KneeFlexion)?,
        metrics_for(GaitVariable::AnkleDorsiflexion)?,
    ];
    let vertical_grf_metrics = compare_vertical_grf(
        &cycle.samples.map(|s| s.estimated_right_support_bw),
        &cycle.samples.map(|s| s.contact[1]),
        holdout.vertical_grf_band(),
    )?;
    Ok(GaitHoldoutComparison {
        cycle,
        metrics,
        vertical_grf_metrics,
    })
}

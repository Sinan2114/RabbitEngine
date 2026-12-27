//! Independent Schreiber held-out aggregate, never a calibration source.
use crate::measured::{chart_units, Curve};
use eframe::egui::{self, Color32, RichText};
use rabbit_body::{
    compare_holdout, AnatomyProfile, GaitCurveMetrics, GaitDiagnostics, GaitHoldout,
    GaitHoldoutComparison, GaitStyle, GaitVariable, VerticalGrfMetrics, GAIT_COMPARABLE,
    GAIT_HOLDOUT_ANGLES_SHA256, GAIT_HOLDOUT_GRF_SHA256, GAIT_HOLDOUT_LICENSE,
    GAIT_HOLDOUT_VERSION, GRF_PHASE_THRESHOLD_BW,
};
use rabbit_render::RenderResult;
use serde_json::{json, Value};
const N: usize = 101;
const MUTED: Color32 = Color32::from_rgb(160, 177, 190);
const WARN: Color32 = Color32::from_rgb(248, 138, 142);
const PAPER: &str = "https://doi.org/10.1038/s41597-019-0124-4";
const DATA: &str = "https://doi.org/10.6084/m9.figshare.7734767";
const RELEASE: &str = "https://doi.org/10.5281/zenodo.24016895";
const ATTRIBUTION:&str="Schreiber C. & Moissenet F. (2019), Scientific Data 6:111. Aggregate: Zhou J. et al. (2026), GaitAtlas v1.0.0, Zenodo 24016895.";
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Channel {
    Vertical,
    Hip,
    Knee,
    Ankle,
}
impl Channel {
    const ALL: [Self; 4] = [Self::Vertical, Self::Hip, Self::Knee, Self::Ankle];
    fn name(self) -> &'static str {
        match self {
            Self::Vertical => "vertical GRF (BW)",
            Self::Hip => "hip flexion (degrees)",
            Self::Knee => "knee flexion (degrees)",
            Self::Ankle => "ankle dorsiflexion (degrees)",
        }
    }
    fn variable(self) -> Option<GaitVariable> {
        match self {
            Self::Vertical => None,
            Self::Hip => Some(GaitVariable::HipFlexion),
            Self::Knee => Some(GaitVariable::KneeFlexion),
            Self::Ankle => Some(GaitVariable::AnkleDorsiflexion),
        }
    }
}
pub(crate) struct HoldoutReport {
    pub selected: GaitHoldoutComparison,
    pub legacy: GaitHoldoutComparison,
    reference: GaitHoldout,
}
fn diag(d: GaitDiagnostics) -> Value {
    json!({"fixed_ticks":d.fixed_ticks,"max_root_speed_m_s":d.max_root_speed_m_s,"max_joint_speed_m_s":d.max_joint_speed_m_s,"max_root_accel_m_s2":d.max_root_accel_m_s2,"minimum_sole_clearance_m":d.minimum_sole_clearance_m,"peak_swing_clearance_m":d.peak_swing_clearance_m,"supported_tick_fraction":d.supported_tick_fraction,"max_tissue_displacement_m":d.max_tissue_displacement_m})
}
fn angle_metrics(m: &GaitCurveMetrics) -> Value {
    json!({"variable":m.variable.name(),"rmse_deg":m.rmse_deg,"mae_deg":m.mae_deg,"bias_deg":m.bias_deg,"reference_min_deg":m.reference_min_deg,"reference_max_deg":m.reference_max_deg,"engine_min_deg":m.engine_min_deg,"engine_max_deg":m.engine_max_deg,"within_one_sd_percent":m.within_one_sd_percent,"reference_peak_phase_percent":m.reference_peak_phase_percent,"engine_peak_phase_percent":m.engine_peak_phase_percent,"peak_phase_error_percent":m.peak_phase_error_percent})
}
fn grf_metrics(m: VerticalGrfMetrics) -> Value {
    json!({"rmse_bw":m.rmse_bw,"mae_bw":m.mae_bw,"bias_bw":m.bias_bw,"reference_peak_bw":m.reference_peak_bw,"engine_peak_bw":m.engine_peak_bw,"reference_peak_phase_percent":m.reference_peak_phase_percent,"engine_peak_phase_percent":m.engine_peak_phase_percent,"peak_phase_error_percent":m.peak_phase_error_percent,"within_one_sd_percent":m.within_one_sd_percent,"reference_phase_above_threshold_percent":m.reference_phase_above_threshold_percent,"engine_phase_above_threshold_percent":m.engine_phase_above_threshold_percent,"engine_contact_flag_percent":m.engine_contact_flag_percent})
}
impl HoldoutReport {
    pub(crate) fn run(profile: &AnatomyProfile, style: GaitStyle) -> RenderResult<Self> {
        let reference = GaitHoldout::embedded()?;
        let selected = compare_holdout(profile, style, &reference)?;
        let legacy = if style == GaitStyle::Legacy {
            selected.clone()
        } else {
            compare_holdout(profile, GaitStyle::Legacy, &reference)?
        };
        let result = Self {
            selected,
            legacy,
            reference,
        };
        for channel in Channel::ALL {
            let (curve, base) = result.curve(channel);
            if !curve.valid() || base.iter().any(|x| !x.is_finite()) {
                return Err("invalid held-out comparison curves".into());
            }
        }
        Ok(result)
    }
    fn curve(&self, channel: Channel) -> (Curve, [f64; N]) {
        let (mean, sd, model, baseline, note) = if let Some(v) = channel.variable() {
            let band = self.reference.band(v).expect("comparable holdout channel");
            (
                band.map(|b| b.mean_deg),
                band.map(|b| b.sd_deg),
                self.selected
                    .cycle
                    .samples
                    .map(|s| s.angle_deg(v).unwrap_or(f64::NAN)),
                self.legacy
                    .cycle
                    .samples
                    .map(|s| s.angle_deg(v).unwrap_or(f64::NAN)),
                v.convention(),
            )
        } else {
            let band = self.reference.vertical_grf_band();
            (band.map(|b|b.mean_bw),band.map(|b|b.sd_bw),self.selected.cycle.samples.map(|s|s.estimated_right_support_bw),self.legacy.cycle.samples.map(|s|s.estimated_right_support_bw),"Measured vertical GRF vs inferred kinematic right-foot support (not a solved or measured engine force)")
        };
        (
            Curve {
                name: channel.name().into(),
                note: note.into(),
                mean,
                sd,
                model: Some(model),
            },
            baseline,
        )
    }
    pub(crate) fn json(&self) -> Value {
        let curves=Channel::ALL.iter().map(|&ch|{let(c,b)=self.curve(ch);json!({"variable":ch.variable().map_or("vertical_grf",GaitVariable::name),"units":if ch==Channel::Vertical{"BW"}else{"deg"},"mapping":c.note,"points":(0..N).map(|i|json!({"phase_percent":i,"mean":c.mean[i],"sd":c.sd[i],"selected_proxy":c.model.unwrap()[i],"legacy_proxy":b[i]})).collect::<Vec<_>>()})}).collect::<Vec<_>>();
        let summary = |c: &GaitHoldoutComparison| json!({"style":c.cycle.style.name(),"profile_id":c.cycle.profile_id,"model_stride_duration_s":c.cycle.stride_duration_s,"angle_metrics":c.metrics.iter().map(angle_metrics).collect::<Vec<_>>(),"vertical_grf_metrics":grf_metrics(c.vertical_grf_metrics),"diagnostics":diag(c.cycle.diagnostics)});
        json!({"reference":{"role":"independent frozen holdout, never used for fit","version":GAIT_HOLDOUT_VERSION,"license":GAIT_HOLDOUT_LICENSE,"angles_sha256":GAIT_HOLDOUT_ANGLES_SHA256,"grf_sha256":GAIT_HOLDOUT_GRF_SHA256,"participants":50,"leg":"right","condition":"comfortable overground walking","paper":PAPER,"data":DATA,"aggregation_release":RELEASE,"attribution":ATTRIBUTION,"has_measured_vertical_grf":true,"has_measured_physical_duration":false},"scope":"Measured vertical GRF vs engine inferred right support, not solved contact force; descriptive independent evidence, no clinical or physical validation threshold","force_threshold_bw":GRF_PHASE_THRESHOLD_BW,"selected":summary(&self.selected),"legacy":summary(&self.legacy),"curves":curves})
    }
    pub(crate) fn save_csv(&self, base: &std::path::Path) -> RenderResult<()> {
        use std::fmt::Write;
        let mut csv =
            String::from("variable,units,phase_percent,mean,sd,selected_proxy,legacy_proxy\n");
        for ch in Channel::ALL {
            let (c, b) = self.curve(ch);
            let m = c.model.unwrap();
            let name = ch.variable().map_or("vertical_grf", GaitVariable::name);
            let units = if ch == Channel::Vertical { "BW" } else { "deg" };
            for i in 0..N {
                writeln!(
                    &mut csv,
                    "{name},{units},{i},{:.8},{:.8},{:.8},{:.8}",
                    c.mean[i], c.sd[i], m[i], b[i]
                )?;
            }
        }
        std::fs::write(base.with_extension("holdout.csv"), csv)?;
        Ok(())
    }
    pub(crate) fn ui(&self, ui: &mut egui::Ui, channel: &mut Channel) {
        let c = &self.selected;
        let legacy = &self.legacy;
        let a = c.vertical_grf_metrics;
        let b = legacy.vertical_grf_metrics;
        ui.label(
            RichText::new("Independent holdout · 50 adults")
                .strong()
                .size(16.),
        );
        small(ui,"Schreiber & Moissenet 2019 / GaitAtlas v1.0.0; frozen model evaluated after calibration.");
        if c.cycle.style == GaitStyle::ReferenceCalibrated {
            ui.label(
                RichText::new("EXPERIMENTAL: NOT eligible for live preview")
                    .strong()
                    .color(WARN),
            );
        }
        ui.label(
            RichText::new(format!(
                "Vertical force mismatch: {:.2} BW model peak vs {:.2} BW measured",
                a.engine_peak_bw, a.reference_peak_bw
            ))
            .strong()
            .color(WARN),
        );
        small(ui,format!("Root accel {:.1} m/s² (model diagnostic, not measured). Legacy force RMSE {:.3} BW; selected {:.3} BW.",c.cycle.diagnostics.max_root_accel_m_s2,b.rmse_bw,a.rmse_bw));
        egui::ComboBox::from_id_salt("holdout-channel")
            .selected_text(channel.name())
            .width(ui.available_width() - 8.)
            .show_ui(ui, |ui| {
                for v in Channel::ALL {
                    ui.selectable_value(channel, v, v.name());
                }
            });
        let (curve, baseline) = self.curve(*channel);
        let selected = c.cycle.style.name();
        chart_units(
            ui,
            &curve,
            if *channel == Channel::Vertical {
                "BW"
            } else {
                "°"
            },
            (c.cycle.style != GaitStyle::Legacy).then_some(&baseline),
            selected,
            "Legacy baseline",
        );
        if *channel == Channel::Vertical {
            table(
                ui,
                &[
                    (
                        "RMSE (BW)",
                        format!("{:.3}", b.rmse_bw),
                        format!("{:.3}", a.rmse_bw),
                    ),
                    (
                        "Peak (BW)",
                        format!("{:.3}", b.engine_peak_bw),
                        format!("{:.3}", a.engine_peak_bw),
                    ),
                    (
                        "Inside ±1 SD (%)",
                        format!("{:.1}", b.within_one_sd_percent),
                        format!("{:.1}", a.within_one_sd_percent),
                    ),
                    (
                        "Above 0.05 BW (%)",
                        format!("{:.1}", b.engine_phase_above_threshold_percent),
                        format!("{:.1}", a.engine_phase_above_threshold_percent),
                    ),
                ],
            );
            small(
                ui,
                format!(
                    "Measured peak {:.3} BW; observed phase points above 0.05 BW {:.1}%.",
                    a.reference_peak_bw, a.reference_phase_above_threshold_percent
                ),
            );
        } else if let Some(v) = channel.variable() {
            let m = c.metrics.iter().find(|m| m.variable == v).unwrap();
            let l = legacy.metrics.iter().find(|m| m.variable == v).unwrap();
            table(
                ui,
                &[
                    (
                        "RMSE (deg)",
                        format!("{:.2}", l.rmse_deg),
                        format!("{:.2}", m.rmse_deg),
                    ),
                    (
                        "MAE (deg)",
                        format!("{:.2}", l.mae_deg),
                        format!("{:.2}", m.mae_deg),
                    ),
                    (
                        "Inside ±1 SD (%)",
                        format!("{:.1}", l.within_one_sd_percent),
                        format!("{:.1}", m.within_one_sd_percent),
                    ),
                    (
                        "Peak phase lag (pp)",
                        format!("{:+.1}", l.peak_phase_error_percent),
                        format!("{:+.1}", m.peak_phase_error_percent),
                    ),
                ],
            );
        }
        small(ui, &curve.note);
        small(ui,"BW = body weight. Selected and Legacy use same profile and fixed default model cadence. No measured duration, impulse, lateral GRF, tissue or clinical validation. No PASS/FAIL threshold.");
        egui::CollapsingHeader::new("Holdout angle RMSE / provenance").show(ui, |ui| {
            for v in GAIT_COMPARABLE {
                let m = c.metrics.iter().find(|m| m.variable == v).unwrap();
                let l = legacy.metrics.iter().find(|m| m.variable == v).unwrap();
                small(
                    ui,
                    format!(
                        "{}: legacy {:.2}°, selected {:.2}°",
                        v.name(),
                        l.rmse_deg,
                        m.rmse_deg
                    ),
                );
            }
            source(ui);
        });
    }
}
fn small(ui: &mut egui::Ui, s: impl Into<String>) {
    ui.label(RichText::new(s.into()).small().color(MUTED));
}
fn table(ui: &mut egui::Ui, rows: &[(&str, String, String)]) {
    egui::Grid::new("holdout_metrics")
        .num_columns(3)
        .striped(true)
        .show(ui, |ui| {
            ui.label("Metric");
            ui.label("Legacy");
            ui.label("Selected");
            ui.end_row();
            for (k, b, c) in rows {
                small(ui, *k);
                ui.label(RichText::new(b).small().monospace());
                ui.label(RichText::new(c).small().monospace());
                ui.end_row();
            }
        });
}
pub(crate) fn source(ui: &mut egui::Ui) {
    small(ui, GAIT_HOLDOUT_VERSION);
    small(ui, ATTRIBUTION);
    ui.hyperlink_to("Schreiber study", PAPER);
    ui.hyperlink_to("Original holdout dataset", DATA);
    ui.hyperlink_to("GaitAtlas aggregate release", RELEASE);
    ui.hyperlink_to("CC BY 4.0", "https://creativecommons.org/licenses/by/4.0/");
    small(ui, format!("Angles SHA256 {GAIT_HOLDOUT_ANGLES_SHA256}"));
    small(ui, format!("GRF SHA256 {GAIT_HOLDOUT_GRF_SHA256}"));
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn frozen_holdout_actual_force_exposes_mismatch() {
        let r = HoldoutReport::run(&AnatomyProfile::reference(), GaitStyle::ReferenceCalibrated)
            .unwrap();
        assert!(r.selected.vertical_grf_metrics.rmse_bw > r.legacy.vertical_grf_metrics.rmse_bw);
        assert!(
            r.selected.vertical_grf_metrics.engine_peak_bw
                > r.selected.vertical_grf_metrics.reference_peak_bw * 2.
        );
        let j = r.json();
        assert_eq!(j["reference"]["participants"], 50);
        assert_eq!(j["curves"].as_array().unwrap().len(), 4);
        assert_eq!(j["curves"][0]["points"].as_array().unwrap().len(), 101);
    }
}

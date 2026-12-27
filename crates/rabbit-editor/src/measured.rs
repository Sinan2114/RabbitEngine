//! Measured gait reference: chart and evidence report, never a tissue validation.
use eframe::egui::{self, Color32, RichText, Stroke};
const REF: Color32 = Color32::from_rgb(111, 194, 228);
const ENGINE: Color32 = Color32::from_rgb(242, 192, 109);
const MUTED: Color32 = Color32::from_rgb(160, 177, 190);
const BG: Color32 = Color32::from_rgb(14, 22, 30);
const GRID: Color32 = Color32::from_rgb(47, 60, 74);
const N: usize = 101;
#[derive(Clone, Debug)]
pub(crate) struct Curve {
    pub name: String,
    pub note: String,
    pub mean: [f64; N],
    pub sd: [f64; N],
    pub model: Option<[f64; N]>,
}
impl Curve {
    fn bounds(&self) -> (f64, f64) {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for i in 0..N {
            lo = lo.min(self.mean[i] - self.sd[i]);
            hi = hi.max(self.mean[i] + self.sd[i]);
            if let Some(m) = &self.model {
                lo = lo.min(m[i]);
                hi = hi.max(m[i]);
            }
        }
        let padding = ((hi - lo) * 0.07).max(0.5);
        (lo - padding, hi + padding)
    }
    pub(crate) fn valid(&self) -> bool {
        self.mean.iter().all(|v| v.is_finite())
            && self.sd.iter().all(|v| v.is_finite() && *v >= 0.)
            && self
                .model
                .as_ref()
                .is_none_or(|m| m.iter().all(|v| v.is_finite()))
    }
}
fn small(ui: &mut egui::Ui, s: impl Into<String>) {
    ui.label(RichText::new(s.into()).small().color(MUTED));
}
fn point(rect: egui::Rect, phase: f32, x: f64, lo: f64, hi: f64) -> egui::Pos2 {
    egui::pos2(
        rect.left() + rect.width() * phase / 100.,
        rect.bottom() - rect.height() * ((x - lo) / (hi - lo)) as f32,
    )
}
pub(crate) fn chart(ui: &mut egui::Ui, curve: &Curve) {
    chart_units(ui, curve, "°", None, "Model proxy", "Legacy baseline");
}
pub(crate) fn chart_units(
    ui: &mut egui::Ui,
    curve: &Curve,
    units: &str,
    baseline: Option<&[f64; N]>,
    candidate_label: &str,
    baseline_label: &str,
) {
    let (outer, response) = ui.allocate_exact_size(
        egui::vec2(ui.available_width().max(80.), 218.),
        egui::Sense::hover(),
    );
    let p = ui.painter_at(outer);
    p.rect_filled(outer, 4., BG);
    let rect = egui::Rect::from_min_max(
        outer.min + egui::vec2(38., 12.),
        outer.max - egui::vec2(12., 30.),
    );
    let (mut lo, mut hi) = curve.bounds();
    if let Some(b) = baseline {
        for x in b {
            lo = lo.min(*x);
            hi = hi.max(*x);
        }
    }
    for i in 0..=4 {
        let t = f64::from(i) / 4.;
        let v = lo + (hi - lo) * t;
        let y = rect.bottom() - rect.height() * t as f32;
        p.line_segment(
            [egui::pos2(rect.left(), y), egui::pos2(rect.right(), y)],
            Stroke::new(1., GRID),
        );
        p.text(
            egui::pos2(rect.left() - 5., y),
            egui::Align2::RIGHT_CENTER,
            if units == "BW" {
                format!("{v:.1}")
            } else {
                format!("{v:.0}°")
            },
            egui::FontId::proportional(11.),
            MUTED,
        );
    }
    for i in [0, 25, 50, 75, 100] {
        let x = rect.left() + rect.width() * i as f32 / 100.;
        p.line_segment(
            [egui::pos2(x, rect.top()), egui::pos2(x, rect.bottom())],
            Stroke::new(1., GRID),
        );
        p.text(
            egui::pos2(x, rect.bottom() + 6.),
            egui::Align2::CENTER_TOP,
            format!("{i}%"),
            egui::FontId::proportional(11.),
            MUTED,
        );
    }
    // Draw band as adjacent convex trapezoids, not a possibly non-convex polygon.
    for i in 0..N - 1 {
        let a = i as f32;
        let b = a + 1.;
        let pts = vec![
            point(rect, a, curve.mean[i] + curve.sd[i], lo, hi),
            point(rect, b, curve.mean[i + 1] + curve.sd[i + 1], lo, hi),
            point(rect, b, curve.mean[i + 1] - curve.sd[i + 1], lo, hi),
            point(rect, a, curve.mean[i] - curve.sd[i], lo, hi),
        ];
        p.add(egui::Shape::convex_polygon(
            pts,
            Color32::from_rgba_unmultiplied(111, 194, 228, 45),
            Stroke::NONE,
        ));
    }
    p.add(egui::Shape::line(
        curve
            .mean
            .iter()
            .enumerate()
            .map(|(i, &v)| point(rect, i as f32, v, lo, hi))
            .collect(),
        Stroke::new(2., REF),
    ));
    if let Some(b) = baseline {
        p.add(egui::Shape::line(
            b.iter()
                .enumerate()
                .map(|(i, &v)| point(rect, i as f32, v, lo, hi))
                .collect(),
            Stroke::new(1.7, Color32::from_rgb(128, 211, 174)),
        ));
    }
    if let Some(model) = &curve.model {
        p.add(egui::Shape::line(
            model
                .iter()
                .enumerate()
                .map(|(i, &v)| point(rect, i as f32, v, lo, hi))
                .collect(),
            Stroke::new(2., ENGINE),
        ));
    }
    if let Some(pos) = response.hover_pos().filter(|pos| rect.contains(*pos)) {
        let i = ((pos.x - rect.left()) / rect.width() * 100.)
            .round()
            .clamp(0., 100.) as usize;
        let x = point(rect, i as f32, 0., lo, hi).x;
        p.line_segment(
            [egui::pos2(x, rect.top()), egui::pos2(x, rect.bottom())],
            Stroke::new(1., MUTED),
        );
        let detail = format!(
            "Phase {i}%\nMeasured {:.2} {units} ± {:.2} {units} SD{}",
            curve.mean[i],
            curve.sd[i],
            curve
                .model
                .as_ref()
                .map_or(String::new(), |m| format!("\nModel {:.2} {units}", m[i]))
        );
        response.on_hover_text(detail);
    }
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("Measured mean").color(REF).small());
        ui.label(RichText::new("Band ±1 SD").color(REF).small());
        if baseline.is_some() {
            ui.label(
                RichText::new(baseline_label)
                    .small()
                    .color(Color32::from_rgb(128, 211, 174)),
            );
        }
        if curve.model.is_some() {
            ui.label(RichText::new(candidate_label).color(ENGINE).small());
        }
    });
    small(
        ui,
        "Phase normalized 0–100%; not time in seconds. Band = inter-participant SD, not confidence interval.",
    );
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bounds_include_band_and_model() {
        let mut c = Curve {
            name: "test".into(),
            note: "test".into(),
            mean: [5.; N],
            sd: [2.; N],
            model: Some([10.; N]),
        };
        assert!(c.valid());
        let (lo, hi) = c.bounds();
        assert!(lo < 3. && hi > 10.);
        c.sd[0] = -1.;
        assert!(!c.valid());
    }
}

use crate::{
    holdout::{self, Channel, HoldoutReport},
    physics_lab::ProfileChoice,
    Editor,
};
use rabbit_body::{
    compare_gait, AnatomyProfile, GaitComparison, GaitReference, GaitStyle, GaitVariable,
    GAIT_REFERENCE_COMMIT, GAIT_REFERENCE_LICENSE, GAIT_REFERENCE_SHA256, GAIT_REFERENCE_VERSION,
    GAIT_VARIABLES,
};
use rabbit_render::RenderResult;
use serde_json::{json, Value};
use std::{
    path::PathBuf,
    sync::mpsc::{self, Receiver, TryRecvError},
    time::{SystemTime, UNIX_EPOCH},
};
const SOURCE_DATA: &str = "https://doi.org/10.6084/m9.figshare.5722711";
const SOURCE_PAPER: &str = "https://doi.org/10.7717/peerj.4640";
const SOURCE_AGGREGATE: &str =
    "https://github.com/x-biosignal/PhysioGaitNorm/tree/d0515106eb093134aa9afce99a087d0b4b6af86a";
const SOURCE_ATTRIBUTION: &str = "Matsui Y., PhysioGaitNorm adult_reference v2.0.0, derived from Fukuchi CA, Fukuchi RK, Duarte M (2018), PeerJ 6:e4640.";
fn label(v: GaitVariable) -> String {
    v.name().replace('_', " ")
}
struct Report {
    profile: AnatomyProfile,
    comparison: GaitComparison,
    holdout: HoldoutReport,
    curves: Vec<Curve>,
}
impl Report {
    fn run(profile: AnatomyProfile, style: GaitStyle) -> RenderResult<Self> {
        let reference = GaitReference::embedded()?;
        let comparison = compare_gait(&profile, style, &reference)?;
        let holdout = HoldoutReport::run(&profile, style)?;
        let mut curves = Vec::new();
        for v in GAIT_VARIABLES {
            let band = reference.band(v);
            let curve = Curve {
                name: label(v),
                note: v.convention().into(),
                mean: band.map(|b| b.mean_deg),
                sd: band.map(|b| b.sd_deg),
                model: if v.comparable() {
                    Some(
                        comparison
                            .samples
                            .map(|s| s.angle_deg(v).unwrap_or(f64::NAN)),
                    )
                } else {
                    None
                },
            };
            if !curve.valid() {
                return Err("invalid measured comparison curve".into());
            }
            curves.push(curve);
        }
        Ok(Self {
            profile,
            comparison,
            holdout,
            curves,
        })
    }
    fn json(&self) -> RenderResult<Value> {
        let c = &self.comparison;
        let profile: Value = serde_json::from_str(&self.profile.to_json()?)?;
        let curves=self.curves.iter().zip(GAIT_VARIABLES).map(|(r,v)|json!({"variable":v.name(),"comparable_proxy":v.comparable(),"mapping":r.note,"points":(0..N).map(|i|json!({"phase_percent":i,"mean_deg":r.mean[i],"sd_deg":r.sd[i],"model_deg":r.model.as_ref().map(|m|m[i])})).collect::<Vec<_>>()})).collect::<Vec<_>>();
        let metrics=c.metrics.iter().map(|m|json!({"variable":m.variable.name(),"rmse_deg":m.rmse_deg,"mae_deg":m.mae_deg,"bias_deg":m.bias_deg,"reference_min_deg":m.reference_min_deg,"reference_max_deg":m.reference_max_deg,"engine_min_deg":m.engine_min_deg,"engine_max_deg":m.engine_max_deg,"within_one_sd_percent":m.within_one_sd_percent,"reference_peak_phase_percent":m.reference_peak_phase_percent,"engine_peak_phase_percent":m.engine_peak_phase_percent,"peak_phase_error_percent":m.peak_phase_error_percent})).collect::<Vec<_>>();
        Ok(
            json!({"format":"rabbit-measured-gait-v2","independent_holdout":self.holdout.json(),"attribution":SOURCE_ATTRIBUTION,"reference":{"role":"WBDS calibration/development cohort; not independent for reference-calibrated style","version":GAIT_REFERENCE_VERSION,"license":GAIT_REFERENCE_LICENSE,"commit":GAIT_REFERENCE_COMMIT,"sha256":GAIT_REFERENCE_SHA256,"paper":SOURCE_PAPER,"source_data":SOURCE_DATA,"aggregate":SOURCE_AGGREGATE,"participants":24,"leg":"right","task":"comfortable overground walking","phase_points":101,"has_grf":false,"has_measured_duration":false},"profile":profile,"profile_id":c.profile_id,"style":c.style.name(),"model_stride_duration_s":c.stride_duration_s,"scope":"WBDS calibration/development descriptive sagittal landmark proxies; no measured WBDS GRF; see separate independent holdout; no anatomical, clinical or tissue validation","curves":curves,"metrics":metrics,"model_only":c.samples.iter().map(|s|json!({"phase_percent":s.phase_percent,"pelvis_y_m":s.pelvis_y_m,"com_y_m":s.com_y_m,"contact_left":s.contact[0],"contact_right":s.contact[1]})).collect::<Vec<_>>() }),
        )
    }
    fn save(&self) -> RenderResult<PathBuf> {
        let p = PathBuf::from("artifacts/editor");
        std::fs::create_dir_all(&p)?;
        let base = p.join(format!(
            "measured-gait-{}",
            SystemTime::now().duration_since(UNIX_EPOCH)?.as_millis()
        ));
        std::fs::write(
            base.with_extension("json"),
            serde_json::to_string_pretty(&self.json()?)?,
        )?;
        use std::fmt::Write;
        let mut csv = String::from("variable,phase_percent,mean_deg,sd_deg,model_proxy_deg\n");
        for (r, v) in self.curves.iter().zip(GAIT_VARIABLES) {
            for i in 0..N {
                writeln!(
                    &mut csv,
                    "{},{},{:.8},{:.8},{}",
                    v.name(),
                    i,
                    r.mean[i],
                    r.sd[i],
                    r.model
                        .as_ref()
                        .map_or(String::new(), |m| format!("{:.8}", m[i]))
                )?;
            }
        }
        std::fs::write(base.with_extension("csv"), csv)?;
        self.holdout.save_csv(&base)?;
        Ok(base)
    }
}
pub(crate) fn headless(profile: AnatomyProfile, style: GaitStyle) -> RenderResult<Value> {
    let r = Report::run(profile, style)?;
    let path = r.save()?;
    let mut v = r.json()?;
    v["export_base"] = json!(path);
    Ok(v)
}
pub(crate) struct Measured {
    pub choice: ProfileChoice,
    pub style: GaitStyle,
    variable: GaitVariable,
    dataset_holdout: bool,
    pub c2_view: bool,
    holdout_channel: Channel,
    requested_choice: ProfileChoice,
    report: Option<Report>,
    error: Option<String>,
    worker: Option<Receiver<Result<Report, String>>>,
    pub smoke: bool,
    smoke_reported: bool,
    smoke_reference_only: bool,
}
impl Default for Measured {
    fn default() -> Self {
        Self {
            choice: ProfileChoice::Selected,
            style: GaitStyle::Legacy,
            dataset_holdout: false,
            c2_view: false,
            holdout_channel: Channel::Vertical,
            variable: GaitVariable::KneeFlexion,
            requested_choice: ProfileChoice::Selected,
            report: None,
            error: None,
            worker: None,
            smoke: false,
            smoke_reported: false,
            smoke_reference_only: false,
        }
    }
}
impl Measured {
    fn run(&mut self, profile: AnatomyProfile) {
        if self.worker.is_some() {
            return;
        }
        self.error = None;
        self.requested_choice = self.choice;
        let style = self.style;
        let (tx, rx) = mpsc::channel();
        self.worker = Some(rx);
        std::thread::spawn(move || {
            let _ = tx.send(Report::run(profile, style).map_err(|e| e.to_string()));
        });
    }
    pub(crate) fn poll(&mut self) {
        let Some(rx) = &self.worker else {
            return;
        };
        match rx.try_recv() {
            Ok(r) => {
                self.worker = None;
                match r {
                    Ok(r) => {
                        self.report = Some(r);
                        self.error = None;
                    }
                    Err(e) => self.error = Some(e),
                }
            }
            Err(TryRecvError::Disconnected) => {
                self.worker = None;
                self.error = Some("Measured comparator worker disconnected".into());
            }
            Err(TryRecvError::Empty) => {}
        }
    }
}
impl Editor {
    fn measured_start(&mut self) {
        match self.measured.choice.resolve(self.scene.rig().anatomy()) {
            Ok(profile) => self.measured.run(profile),
            Err(e) => self.measured.error = Some(e.to_string()),
        }
    }
    pub(crate) fn measured_controls(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(&mut self.measured.c2_view, false, "Reference");
            ui.selectable_value(&mut self.measured.c2_view, true, "C2 experiment");
        });
        if self.measured.c2_view {
            self.c2_controls(ui);
            return;
        }
        ui.label(RichText::new("Measured gait reference").strong().size(16.));
        small(
            ui,
            "Independent simulation + published aggregate; not a tissue or clinical check.",
        );
        ui.label("Model solver profile");
        egui::ComboBox::from_id_salt("measured-profile")
            .selected_text(self.measured.choice.label())
            .width(ui.available_width() - 8.)
            .show_ui(ui, |ui| {
                for p in ProfileChoice::ALL {
                    ui.selectable_value(&mut self.measured.choice, p, p.label());
                }
            });
        ui.label("Procedural gait style");
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.measured.style, GaitStyle::Legacy, "Legacy");
            ui.selectable_value(&mut self.measured.style, GaitStyle::Pendular, "Pendular");
        });
        ui.selectable_value(
            &mut self.measured.style,
            GaitStyle::ReferenceCalibrated,
            "Reference-calibrated (experimental)",
        );
        if self.measured.style == GaitStyle::ReferenceCalibrated {
            ui.colored_label(
                Color32::LIGHT_RED,
                "Experimental: compare only; force mismatch, no live promotion.",
            );
        }
        if ui
            .add_enabled(
                self.measured.worker.is_none(),
                egui::Button::new("Compare reference + holdout"),
            )
            .clicked()
        {
            self.measured_start();
        }
        if self.measured.worker.is_some() {
            ui.spinner();
            small(ui, "Sampling model 240 Hz, resampling normalized phase…");
        }
        if let Some(e) = &self.measured.error {
            ui.label(RichText::new(e).color(Color32::LIGHT_RED));
        }
        if ui
            .add_enabled(
                self.measured.report.is_some(),
                egui::Button::new("Export measured CSV + JSON"),
            )
            .clicked()
        {
            let result = self.measured.report.as_ref().unwrap().save();
            match result {
                Ok(p) => self.log(
                    false,
                    format!("Measured reference exported {}", p.display()),
                ),
                Err(e) => self.log(true, e.to_string()),
            }
        }
        ui.separator();
        ui.label("Preview (separate live scene)");
        let can_apply = self.measured.choice == ProfileChoice::Selected
            && !self.lab.active()
            && self.measured.style != GaitStyle::ReferenceCalibrated;
        if ui
            .add_enabled(can_apply, egui::Button::new("Preview selected gait style"))
            .clicked()
        {
            self.scene.rig_mut().set_gait_style(
                if self.measured.style == GaitStyle::ReferenceCalibrated {
                    GaitStyle::Legacy
                } else {
                    self.measured.style
                },
            );
            self.scene.retarget = true;
            self.scene.p.motion = rabbit_body::BodyMotion::Walk;
            self.running = true;
            self.restart_playback_clock();
            self.log(
                false,
                "Live procedural gait style applied; comparator phase is independent".into(),
            );
        }
        small(
            ui,
            "Preview only affects selected model solver; chart is independent fixed-step trajectory, not live phase playback.",
        );
        ui.separator();
        ui.label(RichText::new("WBDS development / calibration").strong());
        small(ui, GAIT_REFERENCE_VERSION);
        small(
            ui,
            "24 young healthy adults, right leg, comfortable overground walking, nine angular channels × 101 phases.",
        );
        small(ui, SOURCE_ATTRIBUTION);
        ui.hyperlink_to("PeerJ study", SOURCE_PAPER);
        ui.hyperlink_to("Original data DOI", SOURCE_DATA);
        ui.hyperlink_to("Pinned aggregate source", SOURCE_AGGREGATE);
        ui.hyperlink_to("CC BY 4.0", "https://creativecommons.org/licenses/by/4.0/");
        small(
            ui,
            "No participant-level records or GRF. Published SD is descriptive; no physical reference stride time and no clinical acceptance threshold.",
        );
        egui::CollapsingHeader::new("Independent holdout source").show(ui, holdout::source);
    }
    pub(crate) fn measured_results(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(&mut self.measured.c2_view, false, "Reference");
            ui.selectable_value(&mut self.measured.c2_view, true, "C2 experiment");
        });
        if self.measured.c2_view {
            self.c2_results(ui);
            return;
        }
        ui.label(RichText::new("Published gait vs engine").strong().size(16.));
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(
                &mut self.measured.dataset_holdout,
                false,
                "WBDS calibration",
            );
            ui.selectable_value(
                &mut self.measured.dataset_holdout,
                true,
                "Independent holdout",
            );
        });
        small(
            ui,
            "Measured kinematics · 101 normalized phases · aggregate right leg",
        );
        let Some(report) = &self.measured.report else {
            small(
                ui,
                "Select a profile and gait style, then run comparison from the inspector. No simulated reference values are substituted.",
            );
            return;
        };
        small(
            ui,
            format!(
                "{} · {} · model stride {:.3}s",
                report.comparison.profile_id,
                report.comparison.style.name(),
                report.comparison.stride_duration_s
            ),
        );
        if self.measured.worker.is_some() {
            small(
                ui,
                "New comparison running; displaying previous completed result.",
            );
        }
        if self.measured.style != report.comparison.style
            || self.measured.choice != self.measured.requested_choice
            || (self.measured.choice == ProfileChoice::Selected
                && self.scene.bound_profile_id != report.comparison.profile_id)
        {
            ui.label(
                RichText::new("Settings changed; run comparison to update report.").color(ENGINE),
            );
        }
        if self.measured.dataset_holdout {
            report.holdout.ui(ui, &mut self.measured.holdout_channel);
            return;
        }
        if report.comparison.style == GaitStyle::ReferenceCalibrated {
            ui.colored_label(
                Color32::LIGHT_RED,
                "Training cohort fit, not independent validation.",
            );
        }
        egui::ComboBox::from_id_salt("measured-joint")
            .selected_text(label(self.measured.variable))
            .width(ui.available_width() - 8.)
            .show_ui(ui, |ui| {
                for v in GAIT_VARIABLES {
                    ui.selectable_value(
                        &mut self.measured.variable,
                        v,
                        format!(
                            "{} — {}",
                            label(v),
                            if v.comparable() {
                                "proxy"
                            } else {
                                "reference only"
                            }
                        ),
                    );
                }
            });
        let v = self.measured.variable;
        let r = &report.curves[v as usize];
        ui.label(RichText::new(&r.name).strong());
        ui.label(
            RichText::new(if v.comparable() {
                "SAGITTAL LANDMARK PROXY"
            } else {
                "REFERENCE ONLY — NOT COMPARABLE"
            })
            .small()
            .color(if v.comparable() { ENGINE } else { MUTED }),
        );
        chart(ui, r);
        if let Some(m) = report.comparison.metrics.iter().find(|m| m.variable == v) {
            egui::Grid::new("measured-metrics")
                .num_columns(2)
                .striped(true)
                .show(ui, |ui| {
                    for (k, value) in [
                        (
                            "RMSE / MAE",
                            format!("{:.2}° / {:.2}°", m.rmse_deg, m.mae_deg),
                        ),
                        ("Signed mean bias", format!("{:+.2}°", m.bias_deg)),
                        (
                            "Measured mean range",
                            format!("{:.1}…{:.1}°", m.reference_min_deg, m.reference_max_deg),
                        ),
                        (
                            "Engine proxy range",
                            format!("{:.1}…{:.1}°", m.engine_min_deg, m.engine_max_deg),
                        ),
                        (
                            "Inside mean ±1 SD",
                            format!("{:.1}% of phases", m.within_one_sd_percent),
                        ),
                        (
                            "Peak phase ref / model",
                            format!(
                                "{}% / {}%",
                                m.reference_peak_phase_percent, m.engine_peak_phase_percent
                            ),
                        ),
                        (
                            "Signed cyclic peak lag",
                            format!("{:+.1} percentage pts", m.peak_phase_error_percent),
                        ),
                    ] {
                        ui.label(RichText::new(k).small().color(MUTED));
                        ui.label(RichText::new(value).small().monospace());
                        ui.end_row();
                    }
                });
            small(ui, "Descriptive errors, no PASS/FAIL threshold.");
        } else {
            small(
                ui,
                "No compatible anatomical frame in current model. No fabricated overlay, residual or score.",
            );
        }
        small(ui, &r.note);
        ui.separator();
        ui.label(RichText::new("Kinetics unavailable").strong().color(ENGINE));
        small(
            ui,
            "No measured GRF, forces, torques, contact events or tissue motion in this fixture. Cannot validate dynamics, contact, or tissue behavior.",
        );
        egui::CollapsingHeader::new("All scored proxies + source integrity").show(ui, |ui| {
            for m in &report.comparison.metrics {
                small(
                    ui,
                    format!(
                        "{} · RMSE {:.2}° · inside band {:.1}%",
                        label(m.variable),
                        m.rmse_deg,
                        m.within_one_sd_percent
                    ),
                );
            }
            small(ui, format!("SHA256: {}", GAIT_REFERENCE_SHA256));
            small(
                ui,
                format!(
                    "Commit: {} · {}",
                    GAIT_REFERENCE_COMMIT, GAIT_REFERENCE_LICENSE
                ),
            );
        });
    }
    pub(crate) fn measured_smoke_tick(&mut self, ctx: &egui::Context) {
        if !self.measured.smoke {
            return;
        }
        if self.frames == 1 {
            self.panels.open_physics();
            self.panels.hide_console_for_capture();
            self.lab.result_tab = 4;
            self.scene.rig_mut().set_gait_style(
                if self.measured.style == GaitStyle::ReferenceCalibrated {
                    GaitStyle::Legacy
                } else {
                    self.measured.style
                },
            );
            self.scene.p.motion = rabbit_body::BodyMotion::Walk;
            self.running = true;
            self.measured_start();
        }
        if self.measured.error.is_some() {
            eprintln!("measured smoke error {:?}", self.measured.error);
            std::process::exit(2);
        }
        if self.frames >= 8 && !self.measured.smoke_reported && self.measured.report.is_some() {
            let r = self.measured.report.as_ref().unwrap();
            assert_eq!(r.curves.len(), 9);
            assert_eq!(r.curves.iter().filter(|c| c.model.is_some()).count(), 3);
            assert!(r.comparison.metrics.iter().all(|m| m.rmse_deg.is_finite()));
            if !self.measured.smoke_reference_only {
                self.measured.variable = GaitVariable::PelvicTilt;
                assert!(r.curves[self.measured.variable as usize].model.is_none());
                self.measured.smoke_reference_only = true;
                return;
            }
            if self.frames >= 90 {
                self.measured.variable = GaitVariable::KneeFlexion;
                if self.measured.style == GaitStyle::ReferenceCalibrated {
                    self.measured.dataset_holdout = true;
                    self.measured.holdout_channel = Channel::Vertical;
                }
                match r.save() {
                    Ok(p) => println!(
                        "measured reference: 9 channels, 3 comparable proxies, {}",
                        p.display()
                    ),
                    Err(e) => {
                        eprintln!("measured export error {e}");
                        std::process::exit(2);
                    }
                }
                self.measured.smoke_reported = true;
                if let Some(p) = self.screenshot.take() {
                    self.capture_ui(ctx, p);
                }
            }
        }
        if self.max_frames.is_some_and(|n| self.frames + 1 >= n) && !self.measured.smoke_reported {
            eprintln!("measured smoke insufficient frame budget");
            std::process::exit(2);
        }
    }
}
#[cfg(test)]
mod reference_tests {
    use super::*;
    #[test]
    fn actual_reference_comparison_shape_and_metadata() {
        let report = Report::run(AnatomyProfile::reference(), GaitStyle::Legacy).unwrap();
        assert_eq!(report.curves.len(), 9);
        assert_eq!(
            report.curves.iter().filter(|c| c.model.is_some()).count(),
            3
        );
        assert!(report.curves.iter().all(Curve::valid));
        assert!(report
            .comparison
            .metrics
            .iter()
            .all(|m| m.rmse_deg.is_finite() && (0.0..=100.0).contains(&m.within_one_sd_percent)));
        assert!(report.curves[GaitVariable::PelvicTilt as usize]
            .model
            .is_none());
        let j = report.json().unwrap();
        assert_eq!(j["reference"]["participants"], 24);
        assert_eq!(j["reference"]["has_grf"], false);
        assert!(j["curves"][0]["points"][0]["model_deg"].is_null());
        assert_eq!(
            j["curves"][GaitVariable::KneeFlexion as usize]["points"]
                .as_array()
                .unwrap()
                .len(),
            101
        );
    }
}

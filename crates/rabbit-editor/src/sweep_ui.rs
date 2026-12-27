//! Calibration sweep controls and result table; GPU preview remains independent.
use crate::{
    physics_lab::{Preset, ProfileChoice},
    sweep::Metrics,
    Editor,
};
use eframe::egui::{self, Color32, RichText, Stroke};
use std::path::PathBuf;
const BLUE: Color32 = Color32::from_rgb(111, 194, 228);
const ORANGE: Color32 = Color32::from_rgb(242, 192, 109);
const GREEN: Color32 = Color32::from_rgb(128, 211, 174);
const RED: Color32 = Color32::from_rgb(248, 138, 142);
const MUTED: Color32 = Color32::from_rgb(160, 177, 190);
fn small(ui: &mut egui::Ui, s: impl Into<String>) {
    ui.label(RichText::new(s.into()).small().color(MUTED));
}
fn optional(v: Option<f64>, digits: usize) -> String {
    v.map_or("—".into(), |x| format!("{x:.digits$}"))
}
fn frequency(c: &crate::physics_lab::Config) -> f64 {
    if c.override_params {
        c.frequency
    } else {
        c.profile.zones[c.target as usize].params.frequency_hz
    }
}
fn damping(c: &crate::physics_lab::Config) -> f64 {
    if c.override_params {
        c.damping
    } else {
        c.profile.zones[c.target as usize].params.damping_ratio
    }
}
fn ratio(a: Option<f64>, b: Option<f64>) -> Option<f64> {
    match (a, b) {
        (Some(a), Some(b)) if b.abs() > 1e-12 => Some(a / b * 100.),
        _ => None,
    }
}
fn range(ui: &mut egui::Ui, on: &mut bool, ends: &mut [f64; 2], label: &str, lo: f64, hi: f64) {
    ui.checkbox(on, label);
    if *on {
        ui.horizontal(|ui| {
            ui.label("Min");
            ui.add(
                egui::DragValue::new(&mut ends[0])
                    .range(lo..=hi)
                    .speed(0.05),
            );
            ui.label("Max");
            ui.add(
                egui::DragValue::new(&mut ends[1])
                    .range(lo..=hi)
                    .speed(0.05),
            );
        });
    }
}
impl Editor {
    pub(crate) fn sweep_smoke_tick(&mut self, ctx: &egui::Context) {
        if !self.sweep_smoke {
            return;
        }
        if self.frames == 1 {
            self.panels.open_physics();
            self.lab.result_tab = 3;
            let mut c = self.lab.config.clone();
            c.profile = self.scene.rig().anatomy().clone();
            c.detail = self.scene.p.detail;
            self.sweep.start(c);
        }
        if self.frames > 1
            && !self.sweep.running
            && !self.sweep_smoke_reported
            && self.sweep.plan.is_some()
        {
            self.sweep_smoke_reported = true;
            if self.sweep.cancelled || self.sweep.error.is_some() {
                eprintln!("sweep smoke failed");
                std::process::exit(2);
            }
            match self.sweep.export() {
                Ok(p) => {
                    self.log(false, format!("Sweep smoke export {}", p.display()));
                    println!(
                        "sweep candidates={} background_ui_p95_ms={:.3} samples={}",
                        self.sweep.rows.len(),
                        preview_p95(&self.sweep.preview_ms),
                        self.sweep.preview_ms.len()
                    );
                }
                Err(e) => {
                    eprintln!("sweep export failed:{e}");
                    std::process::exit(2);
                }
            }
            if let Some(p) = self.screenshot.take() {
                self.capture_ui(ctx, p);
            }
        }
        if self.max_frames.is_some_and(|n| self.frames + 1 >= n) && !self.sweep_smoke_reported {
            eprintln!("sweep smoke insufficient frame budget");
            std::process::exit(2);
        }
    }
    pub(crate) fn sweep_controls(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Calibration sweep").strong().size(16.));
        small(
            ui,
            "Offline BodyRig sweeps; live preview remains independent.",
        );
        let count = self.sweep.settings.count();
        let valid = self.sweep.settings.valid_count();
        ui.label(
            RichText::new(format!("{count} candidates + baseline · cap 48")).color(if valid {
                GREEN
            } else {
                RED
            }),
        );
        if ui
            .add_enabled(
                !self.sweep.running && valid,
                egui::Button::new("Run bounded sweep"),
            )
            .clicked()
        {
            match self.scene.validate_binding() {
                Ok(()) => {
                    let mut base = self.lab.config.clone();
                    base.profile = self.scene.rig().anatomy().clone();
                    base.detail = self.scene.p.detail;
                    self.sweep.start(base);
                    self.log(false, "Calibration sweep started in background".into());
                }
                Err(e) => self.log(true, e.to_string()),
            }
        }
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(self.sweep.running, egui::Button::new("Cancel sweep"))
                .clicked()
            {
                self.sweep.cancel();
            }
            if ui
                .add_enabled(
                    !self.sweep.running && self.sweep.plan.is_some(),
                    egui::Button::new("Export CSV + JSON"),
                )
                .clicked()
            {
                match self.sweep.export() {
                    Ok(p) => {
                        self.sweep.replay_path = p.with_extension("json").display().to_string();
                        self.log(false, format!("Sweep exported {}", p.display()));
                    }
                    Err(e) => self.log(true, e.to_string()),
                }
            }
        });
        small(
            ui,
            format!(
                "Baseline: {} | {:?} | {:.1} m/s² | {:?}",
                self.lab.config.preset.label(),
                self.lab.config.axis,
                self.lab.config.amplitude,
                self.lab.config.target
            ),
        );
        small(
            ui,
            format!("Selected binding: {}", self.scene.rig().anatomy().id),
        );
        if ui.button("Edit single-trial baseline").clicked() {
            self.lab.result_tab = 0;
        }
        ui.separator();
        ui.add_enabled_ui(!self.sweep.running,|ui|{
            range(ui,&mut self.sweep.settings.freq_on,&mut self.sweep.settings.freq,"Frequency (stiffness surrogate), Hz",2.,8.5);
            range(ui,&mut self.sweep.settings.damping_on,&mut self.sweep.settings.damping,"Damping ratio",0.25,0.95);
            let accel=matches!(self.lab.config.preset,Preset::Pulse|Preset::Step);
            ui.add_enabled_ui(accel,|ui|{range(ui,&mut self.sweep.settings.amp_on,&mut self.sweep.settings.amp,"Acceleration amplitude, m/s²",-30.,30.);ui.checkbox(&mut self.sweep.settings.axes_on,"All X/Y/Z axes");});
            ui.checkbox(&mut self.sweep.settings.profiles_on,"Two validated profiles");if self.sweep.settings.profiles_on{egui::ComboBox::from_id_salt("sweep-other-profile").selected_text(self.sweep.settings.other_profile.label()).show_ui(ui,|ui|{for p in ProfileChoice::ALL{ui.selectable_value(&mut self.sweep.settings.other_profile,p,p.label());}});}
            egui::CollapsingHeader::new("Calibration PASS criteria").default_open(false).show(ui,|ui|{
                let c=&mut self.sweep.settings.criteria;ui.add(egui::Slider::new(&mut c.peak_limit_ratio,0.1..=1.0).text("Peak/limit max"));ui.add(egui::Slider::new(&mut c.max_settle_s,0.1..=4.0).text("Settle max s"));ui.add(egui::Slider::new(&mut c.max_rebound,0.0..=2.0).text("Rebound max ratio"));ui.add(egui::Slider::new(&mut c.solver_p95_ms,0.1..=50.0).text("CPU p95 budget ms"));small(ui,"Always finite, bounds, exact input, repeat and grouped endpoint checks. Phase is reported only (not calibrated). N/A rebound is not a failure for motion presets.");
            });
        });
        egui::CollapsingHeader::new("Replay saved sweep").default_open(false).show(ui,|ui|{small(ui,"Own sweep-*.json under artifacts/editor only, exact saved configs, max 48 candidates.");ui.text_edit_singleline(&mut self.sweep.replay_path);if ui.add_enabled(!self.sweep.running&&!self.sweep.replay_path.is_empty(),egui::Button::new("Replay saved sweep")).clicked(){self.sweep.replay(PathBuf::from(&self.sweep.replay_path));}});
        if self.sweep.running {
            let n = self
                .sweep
                .plan
                .as_ref()
                .map_or(count, |p| p.candidates.len());
            ui.add(
                egui::ProgressBar::new(self.sweep.rows.len() as f32 / n.max(1) as f32)
                    .show_percentage(),
            );
            small(
                ui,
                format!(
                    "{} / {} candidates · cancellation checked at fixed ticks",
                    self.sweep.rows.len(),
                    n
                ),
            );
        }
        if let Some(e) = &self.sweep.error {
            ui.label(RichText::new(e).color(RED));
        }
        small(ui,"Frequency is a base stiffness surrogate; support and activity still modify effective response. No medical calibration claim.");
    }
    pub(crate) fn sweep_results(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("Calibration results").strong().size(16.));
        small(
            ui,
            "Offline measurements · normalization against recorded baseline",
        );
        let Some(plan) = &self.sweep.plan else {
            small(ui, "Run a bounded sweep or replay saved configs.");
            return;
        };
        let done = self.sweep.rows.len();
        let passed = self
            .sweep
            .rows
            .iter()
            .filter(|r| r.pass(&plan.criteria))
            .count();
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new(if self.sweep.running {
                    "RUNNING"
                } else if self.sweep.cancelled {
                    "CANCELLED"
                } else {
                    "COMPLETE"
                })
                .strong()
                .color(if self.sweep.running { ORANGE } else { GREEN }),
            );
            small(
                ui,
                format!("{done}/{} · {passed} PASS", plan.candidates.len()),
            );
            ui.checkbox(&mut self.sweep.only_pass, "PASS only");
        });
        ui.add(
            egui::ProgressBar::new(done as f32 / plan.candidates.len().max(1) as f32)
                .show_percentage(),
        );
        let baseline = self
            .sweep
            .baseline
            .as_ref()
            .and_then(|b| b.metrics.as_ref());
        if let Some(m) = baseline {
            small(
                ui,
                format!(
                    "Baseline {:.3}mm peak · {:.1}% limit · settle {}s · CPU p95 {:.3}ms",
                    m.peak_mm,
                    m.peak_usage * 100.,
                    optional(m.settle, 3),
                    m.solver_p95
                ),
            );
        }
        egui::ScrollArea::vertical()
            .id_salt("sweep-table")
            .max_height(190.)
            .show(ui, |ui| {
                egui::Grid::new("sweep-table-grid")
                    .num_columns(6)
                    .striped(true)
                    .show(ui, |ui| {
                        for s in ["ID", "Hz / ζ", "Amp", "Peak%", "Settle", "Check"] {
                            ui.label(RichText::new(s).strong().small());
                        }
                        ui.end_row();
                        for (i, r) in self.sweep.rows.iter().enumerate() {
                            if self.sweep.only_pass && !r.pass(&plan.criteria) {
                                continue;
                            }
                            let pass = r.pass(&plan.criteria);
                            if ui
                                .selectable_label(self.sweep.selected == i, format!("{:02}", i + 1))
                                .clicked()
                            {
                                self.sweep.selected = i;
                            }
                            ui.label(
                                RichText::new(format!(
                                    "{:.1}/{:.2}",
                                    frequency(&r.config),
                                    damping(&r.config)
                                ))
                                .small(),
                            );
                            ui.label(
                                RichText::new(format!(
                                    "{:.0}{:?}",
                                    r.config.amplitude, r.config.axis
                                ))
                                .small(),
                            );
                            ui.label(
                                RichText::new(r.metrics.as_ref().map_or("—".into(), |m| {
                                    format!("{:.0}", m.peak_usage * 100.)
                                }))
                                .small(),
                            );
                            ui.label(
                                RichText::new(optional(
                                    r.metrics.as_ref().and_then(|m| m.settle),
                                    2,
                                ))
                                .small(),
                            );
                            ui.label(
                                RichText::new(if pass { "PASS" } else { "FAIL" })
                                    .small()
                                    .color(if pass { GREEN } else { RED }),
                            );
                            ui.end_row();
                        }
                    });
            });
        if let Some(row) = self.sweep.rows.get(self.sweep.selected) {
            let config = &row.config;
            ui.separator();
            ui.label(
                RichText::new(format!(
                    "Candidate {:02} · {}",
                    self.sweep.selected + 1,
                    config.profile.id
                ))
                .strong(),
            );
            small(
                ui,
                format!(
                    "f={:.2} Hz · ζ={:.3} · input {:.1} {:?}m/s²",
                    frequency(config),
                    damping(config),
                    config.amplitude,
                    config.axis
                ),
            );
            if let Some(m) = &row.metrics {
                render_curve(ui, baseline, m);
                egui::Grid::new("sweep-selected")
                    .num_columns(2)
                    .striped(true)
                    .show(ui, |ui| {
                        for (name, value) in [
                            (
                                "Peak / limit",
                                format!("{:.2} mm / {:.1}%", m.peak_mm, m.peak_usage * 100.),
                            ),
                            (
                                "Peak vs baseline",
                                format!(
                                    "{}%",
                                    optional(
                                        ratio(Some(m.peak_mm), baseline.map(|b| b.peak_mm)),
                                        1
                                    )
                                ),
                            ),
                            (
                                "Settling / baseline",
                                format!(
                                    "{}s / {}%",
                                    optional(m.settle, 3),
                                    optional(ratio(m.settle, baseline.and_then(|b| b.settle)), 1)
                                ),
                            ),
                            ("Opposite rebound", optional(m.rebound, 3)),
                            (
                                "Onset→peak time",
                                format!("{} s", optional(m.peak_lag_s, 3)),
                            ),
                            ("Peak velocity", format!("{:.3} m/s", m.peak_speed)),
                            (
                                "Contact maxima",
                                format!(
                                    "{:.3} N / {:.1} Pa",
                                    m.peak_contact_force_n, m.peak_contact_pressure_pa
                                ),
                            ),
                            (
                                "CPU p95 / baseline",
                                format!(
                                    "{:.3}ms / {}%",
                                    m.solver_p95,
                                    optional(
                                        ratio(Some(m.solver_p95), baseline.map(|b| b.solver_p95)),
                                        1
                                    )
                                ),
                            ),
                            (
                                "Repeat / group error",
                                format!("{:.1e}/{:.1e} m", m.repeat_error, m.group_error),
                            ),
                        ] {
                            ui.label(RichText::new(name).color(MUTED).small());
                            ui.label(RichText::new(value).monospace().small());
                            ui.end_row();
                        }
                    });
                let pass = m.pass(&plan.criteria);
                ui.label(
                    RichText::new(if pass {
                        "PASS".into()
                    } else {
                        format!("FAIL: {}", m.failure_reason(&plan.criteria))
                    })
                    .color(if pass { GREEN } else { RED }),
                );
            }
            if let Some(e) = &row.error {
                ui.label(RichText::new(format!("Solver error: {e}")).color(RED));
            }
            let matched = self.scene.p.detail == config.detail
                && self.scene.rig().anatomy().id == config.profile.id
                && self.scene.rig().anatomy().to_json().ok() == config.profile.to_json().ok();
            let choice=ui.add_enabled(matched&&!self.sweep.running,egui::Button::new("Preview selected trial in viewport")).on_hover_text("Only when the saved profile descriptor exactly matches the current model binding").clicked();
            if !matched {
                small(ui,"Switch to exact profile and LOD to replay in viewport; no mismatched retarget.");
            }
            if choice {
                let config = config.clone();
                self.lab.config = config;
                match self.begin_lab() {
                    Ok(()) => {
                        self.lab.result_tab = 0;
                    }
                    Err(e) => self.log(true, e.to_string()),
                }
            }
        }
        small(ui,"CPU p95 is offline solver step time, not UI FPS. Onset→peak is a transient time-lag proxy, not sinusoidal phase. Norm target and recovery are explicit criteria, not measured anatomy.");
    }
}
fn render_curve(ui: &mut egui::Ui, baseline: Option<&Metrics>, candidate: &Metrics) {
    let (r, _) =
        ui.allocate_exact_size(egui::vec2(ui.available_width(), 76.), egui::Sense::hover());
    let p = ui.painter().with_clip_rect(r);
    p.rect_filled(r, 2., Color32::from_rgb(15, 21, 29));
    let max_t = candidate.curve.last().map_or(1., |p| p.t).max(0.01);
    let max = baseline
        .into_iter()
        .flat_map(|m| m.curve.iter())
        .chain(&candidate.curve)
        .map(|p| p.d_mm)
        .fold(0.1, f64::max);
    let x = |t: f64| r.left() + ((t / max_t) as f32).clamp(0., 1.) * r.width();
    let y = |v: f64| r.bottom() - ((v / max) as f32).clamp(0., 1.) * r.height();
    p.text(
        r.left_top() + egui::vec2(4., 3.),
        egui::Align2::LEFT_TOP,
        format!("Displacement mm · max {max:.2} · baseline blue / candidate orange"),
        egui::FontId::proportional(10.),
        MUTED,
    );
    for (m, color) in baseline
        .map(|m| (m, BLUE))
        .into_iter()
        .chain(std::iter::once((candidate, ORANGE)))
    {
        let stride = m.curve.len().div_ceil(240).max(1);
        let pts = m
            .curve
            .iter()
            .step_by(stride)
            .map(|v| egui::pos2(x(v.t), y(v.d_mm)))
            .collect::<Vec<_>>();
        if pts.len() > 1 {
            p.add(egui::Shape::line(pts, Stroke::new(1.7, color)));
        }
    }
}

fn preview_p95(v: &[f64]) -> f64 {
    let mut x = v.to_vec();
    x.sort_by(f64::total_cmp);
    if x.is_empty() {
        0.
    } else {
        x[((x.len() as f64 * 0.95).ceil() as usize).saturating_sub(1)]
    }
}

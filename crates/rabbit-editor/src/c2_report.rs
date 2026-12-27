//! C2 physically derived experiment (report-only): compare previously seen evidence
//! without relabeling it an independent holdout or enabling a new live gait style.
use crate::{
    measured::{chart_units, Curve},
    physics_lab::ProfileChoice,
    Editor,
};
use eframe::egui::{self, Color32, RichText, Stroke};
use rabbit_body::{
    compare_gait_curve, compare_holdout, compare_vertical_grf, sample_c2_gait, AnatomyProfile,
    C2GaitCycle, C2GaitPlan, GaitCurveMetrics, GaitHoldout, GaitReference, GaitStyle, GaitVariable,
    VerticalGrfMetrics, GAIT_COMPARABLE, GAIT_HOLDOUT_ANGLES_SHA256, GAIT_HOLDOUT_GRF_SHA256,
    GAIT_HOLDOUT_LICENSE, GAIT_HOLDOUT_VERSION, GAIT_REFERENCE_LICENSE, GAIT_REFERENCE_SHA256,
    GAIT_REFERENCE_VERSION,
};
use rabbit_render::RenderResult;
use serde_json::{json, Value};
use std::{
    path::PathBuf,
    sync::mpsc::{self, Receiver, TryRecvError},
    time::{SystemTime, UNIX_EPOCH},
};
const N: usize = 101;
const MUTED: Color32 = Color32::from_rgb(160, 177, 190);
const AMBER: Color32 = Color32::from_rgb(242, 192, 109);
const BLUE: Color32 = Color32::from_rgb(111, 194, 228);
const GREEN: Color32 = Color32::from_rgb(128, 211, 174);
const SCOPE:&str="Prescribed C2 centroid/virtual sole trajectory, required vertical support only (no horizontal force or moment solve, no mesh contact). Schreiber aggregate was already inspected previously; external diagnostic only, NOT independent validation. No measured curve entered C2 generation.";
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum View {
    Support,
    SeenForce,
    SeenHip,
    SeenKnee,
    SeenAnkle,
    WbdsHip,
    WbdsKnee,
    WbdsAnkle,
}
impl View {
    const ALL: [Self; 8] = [
        Self::Support,
        Self::SeenForce,
        Self::SeenHip,
        Self::SeenKnee,
        Self::SeenAnkle,
        Self::WbdsHip,
        Self::WbdsKnee,
        Self::WbdsAnkle,
    ];
    fn label(self) -> &'static str {
        match self {
            Self::Support => "Synthetic total / foot support",
            Self::SeenForce => "Seen Schreiber · vertical BW",
            Self::SeenHip => "Seen Schreiber · hip",
            Self::SeenKnee => "Seen Schreiber · knee",
            Self::SeenAnkle => "Seen Schreiber · ankle",
            Self::WbdsHip => "WBDS known · hip",
            Self::WbdsKnee => "WBDS known · knee",
            Self::WbdsAnkle => "WBDS known · ankle",
        }
    }
    fn variable(self) -> Option<GaitVariable> {
        match self {
            Self::SeenHip | Self::WbdsHip => Some(GaitVariable::HipFlexion),
            Self::SeenKnee | Self::WbdsKnee => Some(GaitVariable::KneeFlexion),
            Self::SeenAnkle | Self::WbdsAnkle => Some(GaitVariable::AnkleDorsiflexion),
            _ => None,
        }
    }
    fn wbds(self) -> bool {
        matches!(self, Self::WbdsHip | Self::WbdsKnee | Self::WbdsAnkle)
    }
}
struct Compared {
    curve: Curve,
    legacy: [f64; N],
    frozen: [f64; N],
    metrics: [GaitCurveMetrics; 3],
}
struct C2Report {
    profile: AnatomyProfile,
    cycle: C2GaitCycle,
    support: [[f64; 3]; N],
    known: Vec<Compared>,
    seen: Vec<Compared>,
    force: Curve,
    legacy_force: [f64; N],
    frozen_force: [f64; N],
    force_metrics: [VerticalGrfMetrics; 3],
}
fn metrics(m: GaitCurveMetrics) -> Value {
    json!({"variable":m.variable.name(),"rmse_deg":m.rmse_deg,"mae_deg":m.mae_deg,"bias_deg":m.bias_deg,"within_one_sd_percent":m.within_one_sd_percent,"reference_min_deg":m.reference_min_deg,"reference_max_deg":m.reference_max_deg,"model_min_deg":m.engine_min_deg,"model_max_deg":m.engine_max_deg,"reference_peak_phase_percent":m.reference_peak_phase_percent,"model_peak_phase_percent":m.engine_peak_phase_percent,"peak_phase_error_percent":m.peak_phase_error_percent})
}
fn force_metrics(m: VerticalGrfMetrics) -> Value {
    json!({"rmse_bw":m.rmse_bw,"mae_bw":m.mae_bw,"bias_bw":m.bias_bw,"reference_peak_bw":m.reference_peak_bw,"model_peak_bw":m.engine_peak_bw,"within_one_sd_percent":m.within_one_sd_percent,"reference_peak_phase_percent":m.reference_peak_phase_percent,"model_peak_phase_percent":m.engine_peak_phase_percent,"peak_phase_error_percent":m.peak_phase_error_percent,"reference_phase_above_threshold_percent":m.reference_phase_above_threshold_percent,"model_phase_above_threshold_percent":m.engine_phase_above_threshold_percent,"model_contact_flag_percent":m.engine_contact_flag_percent})
}
impl C2Report {
    fn run(profile: AnatomyProfile, hz: f64) -> RenderResult<Self> {
        let cycle = sample_c2_gait(&profile, hz)?;
        let plan = C2GaitPlan::new(profile.clone(), hz)?;
        let bw = profile.body.mass_kg * -rabbit_body::EARTH_GRAVITY_M_S2[1];
        let mut support = [[0.; 3]; N];
        for (i, p) in support.iter_mut().enumerate() {
            let s = plan.sample(0.5 + i as f64 / 100.)?;
            *p = [
                s.support_force_n / bw,
                s.foot_force_n[0] / bw,
                s.foot_force_n[1] / bw,
            ];
        }
        let wbds = GaitReference::embedded()?;
        let ref_seen = GaitHoldout::embedded()?;
        let legacy = compare_holdout(&profile, GaitStyle::Legacy, &ref_seen)?;
        let frozen = compare_holdout(&profile, GaitStyle::ReferenceCalibrated, &ref_seen)?;
        let mut known = Vec::new();
        let mut seen = Vec::new();
        for v in GAIT_COMPARABLE {
            let c2 = cycle.samples.map(|s| s.angle_deg(v).unwrap());
            let l = legacy.cycle.samples.map(|s| s.angle_deg(v).unwrap());
            let f = frozen.cycle.samples.map(|s| s.angle_deg(v).unwrap());
            for (band, entries) in [
                (wbds.band(v), &mut known),
                (ref_seen.band(v).unwrap(), &mut seen),
            ] {
                let curve = Curve {
                    name: v.name().into(),
                    note: v.convention().into(),
                    mean: band.map(|b| b.mean_deg),
                    sd: band.map(|b| b.sd_deg),
                    model: Some(c2),
                };
                let metrics = [
                    compare_gait_curve(v, &c2, band)?,
                    compare_gait_curve(v, &l, band)?,
                    compare_gait_curve(v, &f, band)?,
                ];
                entries.push(Compared {
                    curve,
                    legacy: l,
                    frozen: f,
                    metrics,
                });
            }
        }
        let band = ref_seen.vertical_grf_band();
        let c2 = cycle.samples.map(|s| s.estimated_right_support_bw);
        let legacy_force = legacy.cycle.samples.map(|s| s.estimated_right_support_bw);
        let frozen_force = frozen.cycle.samples.map(|s| s.estimated_right_support_bw);
        let force_metrics = [
            compare_vertical_grf(&c2, &cycle.samples.map(|s| s.contact[1]), band)?,
            legacy.vertical_grf_metrics,
            frozen.vertical_grf_metrics,
        ];
        let force=Curve{name:"Right vertical support".into(),note:"Measured vertical GRF compared with model required vertical support, not solved full contact force.".into(),mean:band.map(|b|b.mean_bw),sd:band.map(|b|b.sd_bw),model:Some(c2)};
        if !force.valid()
            || known.iter().chain(&seen).any(|x| !x.curve.valid())
            || support.iter().flatten().any(|v| !v.is_finite())
        {
            return Err("Invalid C2 comparison".into());
        }
        Ok(Self {
            profile,
            cycle,
            support,
            known,
            seen,
            force,
            legacy_force,
            frozen_force,
            force_metrics,
        })
    }
    fn diag(&self) -> Value {
        let c = &self.cycle;
        let d = c.diagnostics;
        let s = c.support_diagnostics;
        json!({"profile_id":c.profile_id,"requested_hz":c.requested_frequency_hz,"effective_hz":c.effective_frequency_hz,"model_only_stride_s":c.stride_duration_s,"fixed_ticks":d.fixed_ticks,"max_root_speed_m_s":d.max_root_speed_m_s,"max_joint_speed_m_s":d.max_joint_speed_m_s,"max_root_accel_m_s2":d.max_root_accel_m_s2,"minimum_virtual_sole_clearance_m":d.minimum_sole_clearance_m,"peak_virtual_swing_clearance_m":d.peak_swing_clearance_m,"supported_tick_fraction":d.supported_tick_fraction,"max_tissue_displacement_m":d.max_tissue_displacement_m,"min_total_support_bw":s.min_total_support_bw,"max_total_support_bw":s.max_total_support_bw,"min_foot_force_n":s.min_foot_force_n,"max_com_vertical_accel_m_s2":s.max_com_vertical_accel_m_s2,"max_com_accel_m_s2":s.max_com_accel_m_s2,"normalized_vertical_impulse":s.normalized_vertical_impulse,"net_vertical_com_work_j":s.net_vertical_com_work_j,"max_contact_complementarity_n_m":s.max_contact_complementarity_n_m,"min_leg_reach_margin_m":s.min_leg_reach_margin_m})
    }
    fn json(&self) -> RenderResult<Value> {
        let angles = |entries: &[Compared]| {
            entries.iter().map(|x|json!({"comparison_order":["C2","Legacy","ReferenceCalibrated"],"mapping":x.curve.note,"metrics":x.metrics.map(metrics),"points":(0..N).map(|i|json!({"phase_percent":i,"mean_deg":x.curve.mean[i],"sd_deg":x.curve.sd[i],"c2_deg":x.curve.model.unwrap()[i],"legacy_deg":x.legacy[i],"frozen_deg":x.frozen[i]})).collect::<Vec<_>>()})).collect::<Vec<_>>()
        };
        Ok(
            json!({"format":"rabbit-c2-gait-diagnostic-v1","scope":SCOPE,"profile":serde_json::from_str::<Value>(&self.profile.to_json()?)?,"diagnostics":self.diag(),"comparison_baseline_cadence_hz":rabbit_body::BASE_WALK_FREQUENCY_HZ,"known_wbds":{"role":"known development cohort","version":GAIT_REFERENCE_VERSION,"sha256":GAIT_REFERENCE_SHA256,"license":GAIT_REFERENCE_LICENSE,"participants":24,"paper":"https://doi.org/10.7717/peerj.4640","source_data":"https://doi.org/10.6084/m9.figshare.5722711","attribution":"Matsui Y., PhysioGaitNorm adult_reference v2.0.0, Fukuchi et al. 2018","angle_comparisons":angles(&self.known)},"seen_schreiber":{"role":"already seen external diagnostic; not independent","version":GAIT_HOLDOUT_VERSION,"angles_sha256":GAIT_HOLDOUT_ANGLES_SHA256,"grf_sha256":GAIT_HOLDOUT_GRF_SHA256,"license":GAIT_HOLDOUT_LICENSE,"participants":50,"paper":"https://doi.org/10.1038/s41597-019-0124-4","source_data":"https://doi.org/10.6084/m9.figshare.7734767","aggregate_release":"https://doi.org/10.5281/zenodo.24016895","attribution":"Schreiber & Moissenet 2019; GaitAtlas Zhou et al. 2026","angle_comparisons":angles(&self.seen),"vertical_bw":{"comparison_order":["C2","Legacy","ReferenceCalibrated"],"metrics":self.force_metrics.map(force_metrics),"points":(0..N).map(|i|json!({"phase_percent":i,"mean_bw":self.force.mean[i],"sd_bw":self.force.sd[i],"c2_bw":self.force.model.unwrap()[i],"legacy_bw":self.legacy_force[i],"frozen_bw":self.frozen_force[i]})).collect::<Vec<_>>() }},"synthetic_support":(0..N).map(|i|json!({"phase_percent":i,"total_bw":self.support[i][0],"left_bw":self.support[i][1],"right_bw":self.support[i][2],"contact_left":self.cycle.samples[i].contact[0],"contact_right":self.cycle.samples[i].contact[1],"sole_clearance_m":self.cycle.samples[i].foot_sole_clearance_m,"com_y_m":self.cycle.samples[i].com_y_m})).collect::<Vec<_>>() }),
        )
    }
    fn save(&self) -> RenderResult<PathBuf> {
        let dir = PathBuf::from("artifacts/editor");
        std::fs::create_dir_all(&dir)?;
        let base = dir.join(format!(
            "c2-gait-{}",
            SystemTime::now().duration_since(UNIX_EPOCH)?.as_millis()
        ));
        std::fs::write(
            base.with_extension("json"),
            serde_json::to_string_pretty(&self.json()?)?,
        )?;
        use std::fmt::Write;
        let mut csv = String::from(
            "cohort,variable,units,phase_percent,mean,sd,c2,legacy,frozen_calibrated\n",
        );
        for (name, entries) in [("wbds-known", &self.known), ("schreiber-seen", &self.seen)] {
            for x in entries {
                for i in 0..N {
                    writeln!(
                        &mut csv,
                        "{name},{},deg,{i},{:.8},{:.8},{:.8},{:.8},{:.8}",
                        x.curve.name,
                        x.curve.mean[i],
                        x.curve.sd[i],
                        x.curve.model.unwrap()[i],
                        x.legacy[i],
                        x.frozen[i]
                    )?;
                }
            }
        }
        for i in 0..N {
            writeln!(
                &mut csv,
                "schreiber-seen,vertical_grf,BW,{i},{:.8},{:.8},{:.8},{:.8},{:.8}",
                self.force.mean[i],
                self.force.sd[i],
                self.force.model.unwrap()[i],
                self.legacy_force[i],
                self.frozen_force[i]
            )?;
        }
        std::fs::write(base.with_extension("csv"), csv)?;
        let mut s=String::from("phase_percent,total_support_bw,left_bw,right_bw,left_contact,right_contact,left_sole_clearance_m,right_sole_clearance_m,com_y_m\n");
        for i in 0..N {
            let x = self.cycle.samples[i];
            writeln!(
                &mut s,
                "{i},{:.8},{:.8},{:.8},{},{},{:.8},{:.8},{:.8}",
                self.support[i][0],
                self.support[i][1],
                self.support[i][2],
                x.contact[0],
                x.contact[1],
                x.foot_sole_clearance_m[0],
                x.foot_sole_clearance_m[1],
                x.com_y_m
            )?;
        }
        std::fs::write(base.with_extension("support.csv"), s)?;
        Ok(base)
    }
}
pub(crate) fn headless(profile: AnatomyProfile, hz: f64) -> RenderResult<Value> {
    let r = C2Report::run(profile, hz)?;
    let base = r.save()?;
    let mut j = r.json()?;
    j["export_base"] = json!(base);
    Ok(j)
}
fn small(ui: &mut egui::Ui, s: impl Into<String>) {
    ui.label(RichText::new(s.into()).small().color(MUTED));
}
fn synthetic_chart(ui: &mut egui::Ui, s: &[[f64; 3]; N]) {
    let (outer, _) = ui.allocate_exact_size(
        egui::vec2(ui.available_width().max(80.), 190.),
        egui::Sense::hover(),
    );
    let p = ui.painter_at(outer);
    p.rect_filled(outer, 4., Color32::from_rgb(14, 22, 30));
    let r = egui::Rect::from_min_max(
        outer.min + egui::vec2(36., 10.),
        outer.max - egui::vec2(12., 28.),
    );
    let hi = s.iter().flatten().copied().fold(0., f64::max).max(1.0) * 1.1;
    let y = |v: f64| r.bottom() - r.height() * (v / hi) as f32;
    let x = |i: usize| r.left() + r.width() * i as f32 / 100.;
    for i in 0..=4 {
        let v = hi * i as f64 / 4.;
        p.line_segment(
            [egui::pos2(r.left(), y(v)), egui::pos2(r.right(), y(v))],
            Stroke::new(1., Color32::from_rgb(47, 60, 74)),
        );
        p.text(
            egui::pos2(r.left() - 4., y(v)),
            egui::Align2::RIGHT_CENTER,
            format!("{v:.2}"),
            egui::FontId::proportional(11.),
            MUTED,
        );
    }
    for i in [0, 25, 50, 75, 100] {
        p.text(
            egui::pos2(x(i), r.bottom() + 5.),
            egui::Align2::CENTER_TOP,
            format!("{i}%"),
            egui::FontId::proportional(11.),
            MUTED,
        );
    }
    for (j, c) in [AMBER, BLUE, GREEN].into_iter().enumerate() {
        p.add(egui::Shape::line(
            (0..N).map(|i| egui::pos2(x(i), y(s[i][j]))).collect(),
            Stroke::new(2., c),
        ));
    }
    ui.horizontal_wrapped(|ui| {
        for (name, c) in [
            ("Total required BW", AMBER),
            ("Left", BLUE),
            ("Right", GREEN),
        ] {
            ui.label(RichText::new(name).small().color(c));
        }
    });
    small(
        ui,
        "Synthetic model support only; no measured total-force band.",
    );
}
fn row(ui: &mut egui::Ui, k: &str, v: String) {
    small(ui, k);
    ui.label(RichText::new(v).small().monospace());
    ui.end_row();
}
fn compare_table(ui: &mut egui::Ui, records: &[(&str, [f64; 3])], digits: usize) {
    egui::Grid::new("c2-compare")
        .num_columns(4)
        .striped(true)
        .show(ui, |ui| {
            for s in ["Metric", "C2", "Legacy", "Frozen"] {
                ui.label(RichText::new(s).small().strong());
            }
            ui.end_row();
            for (k, vals) in records {
                small(ui, *k);
                for v in vals {
                    ui.label(RichText::new(format!("{v:.digits$}")).monospace().small());
                }
                ui.end_row();
            }
        });
}
pub(crate) struct C2State {
    pub choice: ProfileChoice,
    pub hz: f64,
    view: View,
    overlay_frozen: bool,
    report: Option<C2Report>,
    worker: Option<Receiver<Result<C2Report, String>>>,
    error: Option<String>,
    pub smoke: bool,
    reported: bool,
}
impl Default for C2State {
    fn default() -> Self {
        Self {
            choice: ProfileChoice::Selected,
            hz: 0.9,
            view: View::SeenForce,
            overlay_frozen: false,
            report: None,
            worker: None,
            error: None,
            smoke: false,
            reported: false,
        }
    }
}
impl C2State {
    fn start(&mut self, profile: AnatomyProfile) {
        if self.worker.is_some() {
            return;
        }
        self.error = None;
        let hz = self.hz;
        let (tx, rx) = mpsc::channel();
        self.worker = Some(rx);
        std::thread::spawn(move || {
            let _ = tx.send(C2Report::run(profile, hz).map_err(|e| e.to_string()));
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
                    Ok(r) => self.report = Some(r),
                    Err(e) => self.error = Some(e),
                }
            }
            Err(TryRecvError::Disconnected) => {
                self.worker = None;
                self.error = Some("C2 worker disconnected".into());
            }
            Err(TryRecvError::Empty) => {}
        }
    }
}
impl Editor {
    fn c2_start(&mut self) {
        match self.c2.choice.resolve(self.scene.rig().anatomy()) {
            Ok(p) => self.c2.start(p),
            Err(e) => self.c2.error = Some(e.to_string()),
        }
    }
    pub(crate) fn c2_controls(&mut self, ui: &mut egui::Ui) {
        ui.label(RichText::new("C2 support experiment").strong().size(16.));
        ui.colored_label(
            AMBER,
            "Experimental, report only. Legacy live preview unchanged.",
        );
        small(ui,"Geometry-constrained trajectory and required vertical support. Already-seen external evidence, not an independent holdout.");
        egui::ComboBox::from_id_salt("c2-profile")
            .selected_text(self.c2.choice.label())
            .width(ui.available_width() - 8.)
            .show_ui(ui, |ui| {
                for p in ProfileChoice::ALL {
                    ui.selectable_value(&mut self.c2.choice, p, p.label());
                }
            });
        ui.add(egui::Slider::new(&mut self.c2.hz, 0.5..=1.8).text("Requested cycles/s"));
        small(ui,"Effective cadence may be capped. Baselines at authored default 0.9 Hz; not equal cadence if you change request.");
        if ui
            .add_enabled(
                self.c2.worker.is_none(),
                egui::Button::new("Run C2 diagnostic"),
            )
            .clicked()
        {
            self.c2_start();
        }
        if self.c2.worker.is_some() {
            ui.spinner();
            small(ui, "Computing C2 and frozen comparison trajectories…");
        }
        if let Some(e) = &self.c2.error {
            ui.colored_label(Color32::LIGHT_RED, e);
        }
        if ui
            .add_enabled(
                self.c2.report.is_some(),
                egui::Button::new("Export C2 CSV + JSON"),
            )
            .clicked()
        {
            match self.c2.report.as_ref().unwrap().save() {
                Ok(p) => self.log(false, format!("C2 diagnostic exported {}", p.display())),
                Err(e) => self.log(true, e.to_string()),
            }
        }
        ui.separator();
        small(ui, SCOPE);
        ui.hyperlink_to("WBDS study", "https://doi.org/10.7717/peerj.4640");
        ui.hyperlink_to(
            "Schreiber study (seen)",
            "https://doi.org/10.1038/s41597-019-0124-4",
        );
        ui.hyperlink_to(
            "GaitAtlas aggregate release",
            "https://doi.org/10.5281/zenodo.24016895",
        );
        ui.hyperlink_to("CC BY 4.0", "https://creativecommons.org/licenses/by/4.0/");
    }
    pub(crate) fn c2_results(&mut self, ui: &mut egui::Ui) {
        ui.label(
            RichText::new("C2 derived support diagnostic")
                .strong()
                .size(16.),
        );
        ui.colored_label(
            AMBER,
            "Previously seen external evidence — NOT independent.",
        );
        let Some(r) = &self.c2.report else {
            small(
                ui,
                "Choose profile/cadence and run C2 diagnostic. No values are substituted.",
            );
            return;
        };
        let c = &r.cycle;
        let d = c.diagnostics;
        let s = c.support_diagnostics;
        small(
            ui,
            format!(
                "{} · requested {:.3}Hz / actual {:.3}Hz",
                c.profile_id, c.requested_frequency_hz, c.effective_frequency_hz
            ),
        );
        if (c.requested_frequency_hz - self.c2.hz).abs() > 1e-8 {
            ui.colored_label(AMBER, "Requested cadence changed; rerun diagnostic.");
        }
        if c.effective_frequency_hz + 1e-8 < c.requested_frequency_hz {
            ui.colored_label(AMBER, "Cadence reduced by model feasibility bound.");
        }
        ui.label(
            RichText::new(format!(
                "Model total support {:.3}–{:.3} BW",
                s.min_total_support_bw, s.max_total_support_bw
            ))
            .strong(),
        );
        small(
            ui,
            format!(
                "Root accel {:.3} m/s² · impulse/(mgT) {:.8}",
                d.max_root_accel_m_s2, s.normalized_vertical_impulse
            ),
        );
        small(
            ui,
            format!(
                "Virtual gap {:.3} mm · complementarity {:.2e} N·m",
                d.minimum_sole_clearance_m.unwrap_or(f64::NAN) * 1000.,
                s.max_contact_complementarity_n_m
            ),
        );
        egui::ComboBox::from_id_salt("c2-view")
            .selected_text(self.c2.view.label())
            .width(ui.available_width() - 8.)
            .show_ui(ui, |ui| {
                for v in View::ALL {
                    ui.selectable_value(&mut self.c2.view, v, v.label());
                }
            });
        match self.c2.view {
            View::Support => synthetic_chart(ui, &r.support),
            View::SeenForce => {
                ui.checkbox(
                    &mut self.c2.overlay_frozen,
                    "Plot frozen baseline instead of Legacy",
                );
                chart_units(
                    ui,
                    &r.force,
                    "BW",
                    Some(if self.c2.overlay_frozen {
                        &r.frozen_force
                    } else {
                        &r.legacy_force
                    }),
                    "C2 required support",
                    if self.c2.overlay_frozen {
                        "Frozen calibrated"
                    } else {
                        "Legacy baseline"
                    },
                );
                let f = r.force_metrics;
                compare_table(
                    ui,
                    &[
                        ("RMSE BW", f.map(|m| m.rmse_bw)),
                        ("Peak BW", f.map(|m| m.engine_peak_bw)),
                        ("Inside SD %", f.map(|m| m.within_one_sd_percent)),
                    ],
                    3,
                );
                small(ui,format!("Measured peak {:.3} BW; selected curve is required right support, not solved GRF.",f[0].reference_peak_bw));
            }
            v => {
                let i = GAIT_COMPARABLE
                    .iter()
                    .position(|&x| Some(x) == v.variable())
                    .unwrap();
                let e = if v.wbds() { &r.known[i] } else { &r.seen[i] };
                ui.checkbox(
                    &mut self.c2.overlay_frozen,
                    "Plot frozen baseline instead of Legacy",
                );
                chart_units(
                    ui,
                    &e.curve,
                    "°",
                    Some(if self.c2.overlay_frozen {
                        &e.frozen
                    } else {
                        &e.legacy
                    }),
                    "C2 proxy",
                    if self.c2.overlay_frozen {
                        "Frozen calibrated"
                    } else {
                        "Legacy baseline"
                    },
                );
                compare_table(
                    ui,
                    &[
                        ("RMSE deg", e.metrics.map(|m| m.rmse_deg)),
                        ("MAE deg", e.metrics.map(|m| m.mae_deg)),
                        ("Inside SD %", e.metrics.map(|m| m.within_one_sd_percent)),
                    ],
                    2,
                );
                small(ui, &e.curve.note);
            }
        }
        egui::CollapsingHeader::new("Synthetic continuity / contact diagnostics").default_open(self.c2.view==View::Support).show(ui,|ui|{egui::Grid::new("c2-physics").num_columns(2).striped(true).show(ui,|ui|{row(ui,"Fixed 240 Hz ticks",d.fixed_ticks.to_string());row(ui,"Stride (model s)",format!("{:.5}",c.stride_duration_s));row(ui,"Peak COM accel",format!("{:.3} m/s²",s.max_com_accel_m_s2));row(ui,"Min foot force",format!("{:.3} N",s.min_foot_force_n));row(ui,"Supported ticks",format!("{:.2}%",d.supported_tick_fraction*100.));row(ui,"Peak swing clearance",format!("{:.3} mm",d.peak_swing_clearance_m.unwrap_or(f64::NAN)*1000.));row(ui,"Min reach margin",format!("{:.3} mm",s.min_leg_reach_margin_m*1000.));row(ui,"Net COM vert work",format!("{:.3e} J",s.net_vertical_com_work_j));row(ui,"Max tissue displ.",format!("{:.2} mm",d.max_tissue_displacement_m*1000.));});small(ui,"These are synthetic required-support trajectory checks, not measured biomechanical validation.");});
        egui::CollapsingHeader::new("All angle RMSE tradeoffs (degrees)").show(ui, |ui| {
            for (title, entries) in [("WBDS known", &r.known), ("Schreiber seen", &r.seen)] {
                ui.label(title);
                for x in entries {
                    small(
                        ui,
                        format!(
                            "{}: C2 {:.2} / Legacy {:.2} / Frozen {:.2}",
                            x.curve.name,
                            x.metrics[0].rmse_deg,
                            x.metrics[1].rmse_deg,
                            x.metrics[2].rmse_deg
                        ),
                    );
                }
            }
        });
        small(ui,"No horizontal force, full joint moments, clinical or tissue validation. No PASS/FAIL threshold.");
    }
    pub(crate) fn c2_smoke_tick(&mut self, ctx: &egui::Context) {
        if !self.c2.smoke {
            return;
        }
        if self.frames == 1 {
            self.panels.open_physics();
            self.panels.hide_console_for_capture();
            self.lab.result_tab = 4;
            self.measured.c2_view = true;
            self.scene.rig_mut().set_gait_style(GaitStyle::Legacy);
            self.scene.p.motion = rabbit_body::BodyMotion::Walk;
            self.running = true;
            self.c2_start();
        }
        if self.c2.error.is_some() {
            eprintln!("C2 smoke failed {:?}", self.c2.error);
            std::process::exit(2);
        }
        if self.frames >= 90 && !self.c2.reported && self.c2.report.is_some() {
            let r = self.c2.report.as_ref().unwrap();
            assert_eq!(r.support.len(), 101);
            assert!(r
                .cycle
                .support_diagnostics
                .normalized_vertical_impulse
                .is_finite());
            match r.save() {
                Ok(p) => println!("C2 diagnostics exported {}", p.display()),
                Err(e) => {
                    eprintln!("C2 export {e}");
                    std::process::exit(2);
                }
            }
            self.c2.reported = true;
            if let Some(p) = self.screenshot.take() {
                self.capture_ui(ctx, p);
            }
        }
        if self.max_frames.is_some_and(|n| self.frames + 1 >= n) && !self.c2.reported {
            eprintln!("C2 smoke insufficient frame budget");
            std::process::exit(2);
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn actual_c2_report_support_and_seen_label() {
        let r = C2Report::run(AnatomyProfile::reference(), 0.9).unwrap();
        assert!((r.cycle.support_diagnostics.normalized_vertical_impulse - 1.).abs() < 1e-5);
        assert!(r.support.iter().all(|v| (v[0] - v[1] - v[2]).abs() < 1e-6));
        assert!(r.force_metrics[0].rmse_bw < r.force_metrics[2].rmse_bw);
        let j = r.json().unwrap();
        assert_eq!(
            j["seen_schreiber"]["role"],
            "already seen external diagnostic; not independent"
        );
        assert_eq!(j["synthetic_support"].as_array().unwrap().len(), 101);
    }
}

//! Docked Physics Lab controls and live solver charts.
use super::{
    physics_lab::{
        self, magnitude, Axis, CouplingMode, Preset, ProfileChoice, ProfileComparison, State,
        Trial, DT,
    },
    Editor,
};
use eframe::egui::{self, Color32, RichText, Stroke};
use rabbit_body::{BodyEquipment, BodyMotion, TISSUE_ZONES};
use rabbit_render::RenderResult;
use std::{
    path::PathBuf,
    time::{SystemTime, UNIX_EPOCH},
};
const BLUE: Color32 = Color32::from_rgb(111, 194, 228);
const GREEN: Color32 = Color32::from_rgb(128, 211, 174);
const ORANGE: Color32 = Color32::from_rgb(242, 192, 109);
const RED: Color32 = Color32::from_rgb(248, 138, 142);
const MUTED: Color32 = Color32::from_rgb(160, 177, 190);
fn small(ui: &mut egui::Ui, s: impl Into<String>) {
    ui.label(RichText::new(s.into()).small().color(MUTED));
}
fn heading(ui: &mut egui::Ui, s: &str) {
    ui.label(RichText::new(s).strong().size(16.));
}
fn value(ui: &mut egui::Ui, name: &str, v: impl Into<String>) {
    ui.label(RichText::new(name).color(MUTED));
    ui.label(RichText::new(v.into()).monospace().small());
    ui.end_row();
}
fn check(ui: &mut egui::Ui, name: &str, pass: bool, description: &str) {
    ui.horizontal_wrapped(|ui| {
        ui.label(
            RichText::new(if pass { "PASS" } else { "FAIL" })
                .strong()
                .color(if pass { GREEN } else { RED }),
        );
        ui.label(name).on_hover_text(description);
    });
    if name == "Repeatability" || name == "Frame grouping" {
        small(ui, description);
    }
}
fn settled(v: Option<f64>) -> String {
    v.map_or("Not settled in window".into(), |x| format!("{x:.3} s"))
}
impl Editor {
    pub(crate) fn begin_lab(&mut self) -> RenderResult<()> {
        self.cancel_lab();
        if self.contact_tool() != rabbit_lab::model_contact::ContactTool::None {
            self.scene
                .enter_contact(rabbit_lab::model_contact::ContactTool::None)?;
        }
        self.scene.validate_binding()?;
        let mut config = self.lab.config.clone();
        config.detail = self.scene.p.detail;
        config.profile = self.scene.rig().anatomy().clone();
        config.set_shape(self.scene.body_shape());
        config.validate()?;
        let rig = config.prepare_rig()?;
        *self.scene.rig_mut() = rig;
        self.scene.retarget = true;
        self.scene.p.motion = BodyMotion::Stand;
        self.scene.p.external_accel_m_s2 = [0.; 3];
        self.scene.set_equipment(config.support)?;
        self.acceleration = [0.; 3];
        self.running = true;
        self.restart_playback_clock();
        self.lab.config.detail = config.detail;
        self.lab.config.profile = config.profile.clone();
        self.lab.config.set_shape(self.scene.body_shape());
        self.scene.validate_binding()?;
        self.lab.trial = Some(Trial::new(config, self.scene.asset.label().into())?);
        self.lab.reference = None;
        self.lab.error = None;
        self.log(
            false,
            "Physics trial started from fresh BodyRig (fixed 120 Hz)".into(),
        );
        Ok(())
    }
    pub(crate) fn export_lab(&mut self) -> RenderResult<PathBuf> {
        let t = self.lab.trial.as_ref().ok_or("No trial to export")?;
        let folder = PathBuf::from("artifacts/editor");
        std::fs::create_dir_all(&folder)?;
        let ts = SystemTime::now().duration_since(UNIX_EPOCH)?.as_millis();
        let p = folder.join(format!("physics-{ts}"));
        t.write(&p)?;
        if let Some(c) = &self.lab.comparison {
            std::fs::write(
                p.with_extension("validation.json"),
                serde_json::to_string_pretty(&c.json())?,
            )?;
        }
        if let Some(c) = &self.lab.profile_comparison {
            c.write(&p)?;
        }
        Ok(p)
    }
    pub(crate) fn lab_controls(&mut self, ui: &mut egui::Ui) {
        small(ui, "Physics Lab");
        if self.lab.result_tab == 4 {
            self.measured_controls(ui);
            return;
        }
        small(ui, "Reproducible solver tests · fixed 120 Hz");
        if self.lab.result_tab == 3 {
            self.sweep_controls(ui);
            return;
        }
        if ui.button("Measured reference").clicked() {
            self.lab.result_tab = 4;
        }
        if ui.button("Calibration sweep").clicked() {
            self.lab.result_tab = 3;
        }
        let current = self.scene.rig().anatomy();
        small(
            ui,
            format!(
                "Bound profile {} · v{} · {:.2}m / {:.1}kg",
                current.id, current.schema_version, current.body.height_m, current.body.mass_kg
            ),
        );
        if current.id != self.scene.bound_profile_id {
            ui.label(RichText::new("WARNING: retarget profile mismatch").color(RED));
        }
        let active = self.lab.active();
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(!active, egui::Button::new("Run experiment"))
                .clicked()
            {
                self.lab.result_tab = 0;
                if let Err(e) = self.begin_lab() {
                    self.lab.error = Some(e.to_string());
                    self.log(true, e.to_string());
                }
            }
            if ui
                .add_enabled(
                    active,
                    egui::Button::new(if self.running { "Pause" } else { "Resume" }),
                )
                .clicked()
            {
                self.set_playback_running(!self.running);
            }
            if ui.add_enabled(active, egui::Button::new("Step")).clicked() {
                self.set_playback_running(false);
                self.discard_clock_carry();
                if let Err(e) = self.advance_tick() {
                    self.lab.error = Some(e.to_string());
                }
            }
            if ui
                .add_enabled(active, egui::Button::new("Cancel"))
                .clicked()
            {
                self.cancel_lab();
            }
        });
        ui.add(egui::Slider::new(&mut self.speed, 0.25..=2.).text("Playback ×"));
        ui.separator();
        if ui
            .add_enabled(
                self.lab.worker.is_none(),
                egui::Button::new("Compare + validate"),
            )
            .clicked()
        {
            self.lab.config.detail = self.scene.p.detail;
            self.lab.config.profile = self.scene.rig().anatomy().clone();
            self.lab.config.set_shape(self.scene.body_shape());
            self.lab.result_tab = 1;
            self.lab.start_compare();
        }
        if self.lab.worker.is_some() {
            ui.spinner();
            small(ui, "Independent BodyRig comparison running in background…");
        }
        egui::CollapsingHeader::new("Model/profile A/B").default_open(false).show(ui,|ui| {
            ui.label("Same motion/input & support, two profiles");for (label,choice) in [("A",&mut self.lab.profile_a),("B",&mut self.lab.profile_b)]{ui.horizontal(|ui|{ui.label(label);egui::ComboBox::from_id_salt(("profile-choice",label)).selected_text(choice.label()).show_ui(ui,|ui|{for p in ProfileChoice::ALL{ui.selectable_value(choice,p,p.label());}});});}
            if ui.add_enabled(self.lab.profile_worker.is_none(),egui::Button::new("Compare profiles A/B")).clicked(){self.lab.config.detail=self.scene.p.detail;self.lab.config.profile=self.scene.rig().anatomy().clone();self.lab.result_tab=2;self.lab.start_profile_compare();}
            if self.lab.profile_worker.is_some(){ui.spinner();small(ui,"Independent profile rigs running…");}
            small(ui,"Headless profile comparison only: never assign mismatched profile to a visual mesh.");
            if ui.add_enabled(self.lab.profile_comparison.is_some(),egui::Button::new("Export A/B profiles")).clicked(){match self.export_profiles(){Ok(p)=>self.log(false,format!("Profile export {}",p.display())),Err(e)=>self.log(true,e.to_string())}}
        });
        ui.add_enabled_ui(!active,|ui|{
            ui.label("Experiment preset");let mut preset=self.lab.config.preset;
            egui::ComboBox::from_id_salt("physics-preset").selected_text(preset.label()).show_ui(ui,|ui|{for p in [Preset::Pulse,Preset::Step,Preset::Walk,Preset::Jump,Preset::Pressure,Preset::Indenter]{ui.selectable_value(&mut preset,p,p.label());}});
            if preset!=self.lab.config.preset{self.lab.config.select(preset);}
            if matches!(preset,Preset::Pulse|Preset::Step){
                ui.label("Acceleration axis");ui.horizontal(|ui|{for a in [Axis::X,Axis::Y,Axis::Z]{ui.selectable_value(&mut self.lab.config.axis,a,format!("{a:?}"));}});
                ui.add(egui::Slider::new(&mut self.lab.config.amplitude,-30.0..=30.0).text("m/s²")).on_hover_text("Applied base acceleration, not gravity or a direct force");
            }else if matches!(preset,Preset::Pressure|Preset::Indenter){ui.label("Inward semantic zone direction (world)");ui.horizontal(|ui|{for a in [Axis::X,Axis::Y,Axis::Z]{ui.selectable_value(&mut self.lab.config.axis,a,format!("{a:?}"));}});ui.checkbox(&mut self.lab.config.reverse_direction,"Reverse direction");
                ui.add(egui::Slider::new(&mut self.lab.config.area_m2,0.0001..=0.02).text("Area m²"));if preset==Preset::Pressure{ui.horizontal(|ui|{ui.label("Contact pressure");crate::field_guide::hint(ui,crate::field_guide::Field::Pressure,self.lab.config.pressure_pa,4000.);});ui.add(egui::Slider::new(&mut self.lab.config.pressure_pa,0.0..=12000.).suffix(" Pa"));}else{ui.add(egui::Slider::new(&mut self.lab.config.depth_m,0.0..=0.03).text("Depth m"));ui.add(egui::Slider::new(&mut self.lab.config.contact_k,1e4..=2e7).logarithmic(true).text("Contact k Pa/m"));ui.add(egui::Slider::new(&mut self.lab.config.contact_damping,0.0..=2e4).text("Contact c Pa·s/m"));ui.add(egui::Slider::new(&mut self.lab.config.pressure_cap,100.0..=12000.).text("Pressure cap Pa"));}small(ui,"Prescribed zone load or compliant modal plane; not mesh collision.");}else{small(ui,"Motion preset uses zero external acceleration; contact comes from actual solver.");}
            ui.add(egui::Slider::new(&mut self.lab.config.duration_s,0.1..=3.0).step_by(0.05).text("Active s"));
            ui.add(egui::Slider::new(&mut self.lab.config.settle_s,0.5..=4.0).step_by(0.25).text("Recovery s"));
            small(ui,"0.5 s stand pre-roll, then active input, then stand/release.");
            ui.separator();ui.label("Support");ui.horizontal(|ui|{ui.selectable_value(&mut self.lab.config.support,BodyEquipment::Baseline,"Baseline");ui.selectable_value(&mut self.lab.config.support,BodyEquipment::Cloth,"Supported");});
            ui.label("Coupling network"); ui.horizontal_wrapped(|ui|{ui.selectable_value(&mut self.lab.config.coupling,CouplingMode::Profile,"Profile");ui.selectable_value(&mut self.lab.config.coupling,CouplingMode::Off,"Off");ui.selectable_value(&mut self.lab.config.coupling,CouplingMode::Authored,"Authored edges");}); small(ui,"Runtime coupling override; original profile/mesh binding remains unchanged.");
            ui.label("Target zone");egui::ComboBox::from_id_salt("lab-zone").selected_text(format!("{:?}",self.lab.config.target)).width(ui.available_width()-12.).show_ui(ui,|ui|{for z in TISSUE_ZONES{ui.selectable_value(&mut self.lab.config.target,z,format!("{z:?}"));}});
            ui.checkbox(&mut self.lab.config.override_params,"Override zone oscillator");if self.lab.config.override_params {ui.add(egui::Slider::new(&mut self.lab.config.frequency,2.0..=8.5).text("Frequency Hz")).on_hover_text("Effective stiffness surrogate: higher frequency = stiffer oscillator for a fixed mass");ui.add(egui::Slider::new(&mut self.lab.config.damping,0.25..=0.95).text("Damping ratio"));}
        });
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(
                    self.lab
                        .trial
                        .as_ref()
                        .is_some_and(|t| !t.samples.is_empty()),
                    egui::Button::new("Freeze reference"),
                )
                .clicked()
            {
                self.set_playback_running(false);
                self.discard_clock_carry();
                self.lab.reference = self
                    .lab
                    .trial
                    .as_ref()
                    .and_then(|t| t.samples.last().copied());
                self.log(
                    false,
                    "Physics reference captured from actual solver sample".into(),
                );
            }
            if ui
                .add_enabled(self.lab.reference.is_some(), egui::Button::new("Clear ref"))
                .clicked()
            {
                self.lab.reference = None;
            }
        });
        let mut heat = if self.scene.asset == crate::scene::Asset::Cc0 {
            self.scene.p.diagnostic
        } else {
            self.render_options.channel == rabbit_render::MaterialChannel::TissueTransfer
        };
        if ui.checkbox(&mut heat, "Tissue transfer heatmap").changed() {
            if self.scene.asset == crate::scene::Asset::Cc0 {
                let r = self.scene.toggle_diagnostic();
                self.handle(r, "CC0 tissue heatmap");
            } else {
                self.render_options.channel = if heat {
                    rabbit_render::MaterialChannel::TissueTransfer
                } else {
                    rabbit_render::MaterialChannel::Lit
                };
            }
        }
        if let Some(r) = self.lab.reference {
            small(ui, format!("Frozen reference t={:.3} s", r.t));
        }
        if ui
            .add_enabled(
                self.lab.trial.is_some(),
                egui::Button::new("Export trial CSV + JSON"),
            )
            .clicked()
        {
            match self.export_lab() {
                Ok(p) => self.log(
                    false,
                    format!("Physics export: {}.csv + .json", p.display()),
                ),
                Err(e) => self.log(true, e.to_string()),
            }
        }
        if let Some(error) = &self.lab.error {
            ui.label(RichText::new(error).color(RED));
        }
        small(
            ui,
            "Numerical diagnostics only; not medical or anatomical validation. Cloth contact / morphs are not solved here.",
        );
    }
    pub(crate) fn lab_results(&mut self, ui: &mut egui::Ui) {
        heading(ui, "Physics Lab results");
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.lab.result_tab, 0, "Response");
            ui.selectable_value(&mut self.lab.result_tab, 1, "Checks");
            ui.selectable_value(&mut self.lab.result_tab, 2, "Profiles");
            ui.selectable_value(&mut self.lab.result_tab, 3, "Sweep");
            ui.selectable_value(&mut self.lab.result_tab, 4, "Measured");
        });
        if self.lab.result_tab == 3 {
            self.sweep_results(ui);
            return;
        }
        if self.lab.result_tab == 4 {
            self.measured_results(ui);
            return;
        }
        if self.lab.result_tab == 2 {
            self.profile_results(ui);
            return;
        }
        if let Some(t) = &self.lab.trial {
            let progress = t.samples.len() as f32 / t.config.total_ticks().max(1) as f32;
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new(format!("{:?}", t.state)).strong().color(
                    if t.state == State::Finished {
                        GREEN
                    } else {
                        ORANGE
                    },
                ));
                small(ui, t.config.preset.label());
            });
            ui.add(egui::ProgressBar::new(progress.clamp(0., 1.)).show_percentage());
            if let Some(s) = t.samples.last() {
                let a = s.metrics.external_acceleration_m_s2;
                small(
                    ui,
                    format!(
                        "t {:.3}s / dt {:.3}ms · {:?} · contact {} / {}",
                        s.t,
                        DT * 1000.,
                        s.command.motion,
                        s.metrics.floor_contact[0] as u8,
                        s.metrics.floor_contact[1] as u8
                    ),
                );
                small(
                    ui,
                    format!("Input xyz [{:.1}, {:.1}, {:.1}] m/s²", a[0], a[1], a[2]),
                );
                small(
                    ui,
                    format!(
                        "Solver {:.3} ms · UI p95 {:.2} ms · proxy envelope error {:.4}",
                        s.solver_ms,
                        self.p95(),
                        s.metrics.max_envelope_volume_error
                    ),
                );
                if matches!(t.config.preset, Preset::Pressure | Preset::Indenter) {
                    let c = s.metrics.contact_loads[t.config.target as usize];
                    small(
                        ui,
                        format!(
                            "Actual load {:.3} N / {:.1} Pa · indentation {:.3} mm · penetration {:.3} mm",
                            c.force_n,
                            c.pressure_pa,
                            c.indentation_m * 1000.,
                            c.penetration_m * 1000.
                        ),
                    );
                    small(
                        ui,
                        format!(
                            "Contact active {} / saturated {} / convergence {}",
                            c.active, c.saturated, s.metrics.contact_active_set_converged
                        ),
                    );
                }
                if s.metrics.coupling_enabled {
                    small(
                        ui,
                        format!(
                            "Coupling energy {:.5}J · max force {:.3}N · residual {:.2e} N·s",
                            s.metrics.coupling_energy_j,
                            s.metrics.coupling_force_max_n,
                            s.metrics.network_linear_residual_n_s
                        ),
                    );
                }
            }
            ui.separator();
            if self.lab.result_tab == 0 {
                let st = t.stats(t.config.target);
                ui.label(
                    RichText::new(format!(
                        "Peak {:.2} mm  ·  Settling {}",
                        st.peak_m * 1000.,
                        if t.active() {
                            "Pending completion".into()
                        } else {
                            settled(st.settling_s)
                        }
                    ))
                    .strong(),
                );
                heading(ui, "Response history");
                let colors = [BLUE, ORANGE, GREEN];
                for (n, color) in colors.iter().enumerate() {
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(format!("Trace {}", n + 1)).color(*color));
                        egui::ComboBox::from_id_salt(("trial-trace", n))
                            .selected_text(format!("{:?}", self.lab.plots[n]))
                            .show_ui(ui, |ui| {
                                for z in TISSUE_ZONES {
                                    ui.selectable_value(
                                        &mut self.lab.plots[n],
                                        z,
                                        format!("{z:?}"),
                                    );
                                }
                            });
                    });
                }
                graph(ui, t, &self.lab.plots, false, self.lab.reference);
                graph(ui, t, &self.lab.plots, true, self.lab.reference);
                small(
                    ui,
                    "Markers: input, release, actual landing/contact. Norms of solver vectors (not measured anatomy).",
                );
                let z = t.config.target;
                let st = t.stats(z);
                ui.separator();
                heading(ui, "Target zone summary");
                small(ui, format!("{:?} · full recorded history", z));
                egui::Grid::new("lab-summary")
                    .num_columns(2)
                    .striped(true)
                    .show(ui, |ui| {
                        value(
                            ui,
                            "Peak displacement",
                            format!("{:.3} mm", st.peak_m * 1000.),
                        );
                        value(ui, "Peak velocity", format!("{:.4} m/s", st.peak_velocity));
                        value(
                            ui,
                            "Post-release peak",
                            format!("{:.3} mm", st.release_peak_m * 1000.),
                        );
                        value(
                            ui,
                            "Opposite rebound",
                            st.rebound_ratio
                                .map_or("N/A".into(), |x| format!("{:.1}%", x * 100.)),
                        );
                        value(
                            ui,
                            "Settling",
                            if t.active() {
                                "Pending completion".into()
                            } else {
                                settled(st.settling_s)
                            },
                        );
                        value(ui, "Threshold", format!("{:.3} mm", st.threshold_m * 1000.));
                        value(
                            ui,
                            "Near-limit samples",
                            format!("{} / {}", st.limit_samples, t.samples.len()),
                        );
                        if let (Some(ref_snap), Some(cur)) = (self.lab.reference, t.samples.last())
                        {
                            let a = ref_snap.metrics.tissues[z as usize].displacement_m;
                            let b = cur.metrics.tissues[z as usize].displacement_m;
                            value(
                                ui,
                                "From reference",
                                format!(
                                    "{:.3} mm",
                                    magnitude(std::array::from_fn(|i| b[i] - a[i])) * 1000.
                                ),
                            );
                        }
                    });
                small(
                    ui,
                    "Settling: displacement ≤ max(0.1 mm, 2% peak) and speed ≤5 mm/s continuously for ≥0.25 s. Near limit: ≥99% of solver limit, not a counted clamp event.",
                );
                for e in t.events.iter().rev().take(6) {
                    small(ui, format!("{:.3} s · {}", e.t, e.label));
                }
            }
        } else {
            small(
                ui,
                "No trial yet. Open Physics Lab controls and Run experiment.",
            );
        }
        if self.lab.result_tab == 1 {
            ui.separator();
            heading(ui, "Solver comparison / checks");
            if let Some(c) = &self.lab.comparison {
                small(
                    ui,
                    format!(
                        "{} · {:?} · independent BodyRig runs",
                        c.config.preset.label(),
                        c.config.target
                    ),
                );
                egui::Grid::new("compare")
                    .num_columns(2)
                    .striped(true)
                    .show(ui, |ui| {
                        value(
                            ui,
                            "Baseline peak",
                            format!("{:.3} mm", c.baseline.peak_m * 1000.),
                        );
                        value(
                            ui,
                            "Supported peak",
                            format!("{:.3} mm", c.supported.peak_m * 1000.),
                        );
                        value(ui, "Baseline settling", settled(c.baseline.settling_s));
                        value(ui, "Supported settling", settled(c.supported.settling_s));
                    });
                check(
                    ui,
                    "Finite values",
                    c.finite,
                    "All sampled tissue displacement, velocity, limit and energy finite.",
                );
                check(
                    ui,
                    "Applied input",
                    c.input_ok,
                    "Recorded external acceleration exactly matches command.",
                );
                check(
                    ui,
                    "Displacement bound",
                    c.limits_ok,
                    "Norm ≤ reported limit + 1 µm for both support states.",
                );
                check(
                    ui,
                    "Repeatability",
                    c.repeat_error_m <= 1e-9,
                    &format!(
                        "Max trajectory error {:.3e} m; tolerance 1e-9 m.",
                        c.repeat_error_m
                    ),
                );
                check(
                    ui,
                    "Frame grouping",
                    c.frame_error_m <= 1e-6,
                    &format!(
                        "30/60/120 Hz call-group endpoint error {:.3e} m; tolerance 1e-6 m.",
                        c.frame_error_m
                    ),
                );
                check(
                    ui,
                    "Settling within window",
                    c.baseline.settling_s.is_some() && c.supported.settling_s.is_some(),
                    "Both phases meet the declared displacement/velocity band for 0.25 s; not anatomical validation.",
                );
            } else if self.lab.worker.is_some() {
                ui.spinner();
                small(ui, "Independent comparison in progress…");
            } else {
                small(
                    ui,
                    "Run Compare baseline vs supported + validate to get measurements and explicit numerical checks.",
                );
            }
        }
    }
    fn export_profiles(&self) -> RenderResult<PathBuf> {
        let c = self
            .lab
            .profile_comparison
            .as_ref()
            .ok_or("No A/B profile comparison")?;
        let folder = PathBuf::from("artifacts/editor");
        std::fs::create_dir_all(&folder)?;
        let ts = SystemTime::now().duration_since(UNIX_EPOCH)?.as_millis();
        let p = folder.join(format!("profile-ab-{ts}"));
        c.write(&p)?;
        Ok(p)
    }
    fn profile_results(&self, ui: &mut egui::Ui) {
        heading(ui, "Same-input profile A/B");
        small(
            ui,
            "Independent BodyRig trials · no mesh swapping · support held constant",
        );
        if self.lab.profile_worker.is_some() {
            ui.spinner();
            small(ui, "Running profile comparison…");
            return;
        }
        let Some(c) = &self.lab.profile_comparison else {
            small(
                ui,
                "Choose two profiles in Lab controls, then Compare profiles A/B.",
            );
            return;
        };
        let cfg = &c.a.config;
        small(
            ui,
            format!(
                "{} | {:?} | dt {:.3}ms | {:?} support",
                cfg.preset.label(),
                cfg.axis,
                DT * 1000.,
                cfg.support
            ),
        );
        small(
            ui,
            format!(
                "Amplitude {:.1} m/s² · active {:.2}s",
                cfg.amplitude, cfg.duration_s
            ),
        );
        profile_line(ui, "A", BLUE, &c.a.config, &c.label_a);
        profile_line(ui, "B", ORANGE, &c.b.config, &c.label_b);
        small(
            ui,
            "* Profile body mass is an engineering assumption, not measured. Derived base k = m(2π f × axis scale)^2; support/activity modify it.",
        );
        if c.same_profile {
            ui.label(RichText::new("Same validated descriptor: expected equivalent solver state; meshes may differ.").color(ORANGE).small());
        }
        let z = cfg.target;
        let a = c.a.stats(z);
        let b = c.b.stats(z);
        heading(ui, &format!("{:?} · A/B response", z));
        profile_graph(ui, c, z, false);
        profile_graph(ui, c, z, true);
        egui::Grid::new("ab-summary")
            .num_columns(3)
            .striped(true)
            .show(ui, |ui| {
                ui.label("Measure");
                ui.label(RichText::new("A").color(BLUE));
                ui.label(RichText::new("B").color(ORANGE));
                ui.end_row();
                ui.label("Peak mm");
                ui.label(format!("{:.3}", a.peak_m * 1000.));
                ui.label(format!("{:.3}", b.peak_m * 1000.));
                ui.end_row();
                ui.label("Peak speed m/s");
                ui.label(format!("{:.3}", a.peak_velocity));
                ui.label(format!("{:.3}", b.peak_velocity));
                ui.end_row();
                ui.label("Settling");
                ui.label(settled(a.settling_s));
                ui.label(settled(b.settling_s));
                ui.end_row();
            });
        small(
            ui,
            format!(
                "Max world-vector trajectory difference: {:.3} mm (not a validation failure)",
                c.zone_delta(z) * 1000.
            ),
        );
        egui::CollapsingHeader::new("All zone peaks (mm)")
            .default_open(false)
            .show(ui, |ui| {
                egui::Grid::new("ab-zones")
                    .num_columns(4)
                    .striped(true)
                    .show(ui, |ui| {
                        ui.label("Zone");
                        ui.label("A");
                        ui.label("B");
                        ui.label("Max Δ");
                        ui.end_row();
                        for z in TISSUE_ZONES {
                            ui.label(format!("{z:?}"));
                            ui.label(format!("{:.2}", c.a.stats(z).peak_m * 1000.));
                            ui.label(format!("{:.2}", c.b.stats(z).peak_m * 1000.));
                            ui.label(format!("{:.2}", c.zone_delta(z) * 1000.));
                            ui.end_row();
                        }
                    });
            });
        check(
            ui,
            "Same fixed input",
            c.same_input,
            "Same input schedule and fixed support; actual applied commands verified.",
        );
        check(
            ui,
            "Finite and bounded",
            c.finite && c.limits_ok,
            "All recorded tissue vectors finite and within reported limits.",
        );
        check(
            ui,
            "A/B repeatability",
            c.repeat_a_m <= 1e-9 && c.repeat_b_m <= 1e-9,
            &format!(
                "A {:.3e} m, B {:.3e} m; tolerance 1e-9 m",
                c.repeat_a_m, c.repeat_b_m
            ),
        );
        check(
            ui,
            "A/B frame grouping",
            c.group_a_m <= 1e-6 && c.group_b_m <= 1e-6,
            &format!(
                "30/60/120 Hz endpoint error A {:.3e}m, B {:.3e}m; threshold 1e-6m",
                c.group_a_m, c.group_b_m
            ),
        );
        if let Some(v) = c.same_descriptor_error_m {
            check(
                ui,
                "Shared descriptor equivalence",
                v <= 1e-9,
                &format!(
                    "A versus B max trajectory difference {:.3e} m; threshold 1e-9m",
                    v
                ),
            );
        }
        small(
            ui,
            "Different profiles can legitimately have different responses; no medical or measured person validation.",
        );
    }
    pub(crate) fn lab_smoke_tick(&mut self, ctx: &egui::Context) {
        if !self.physics_smoke {
            return;
        }
        if self.frames == 1 {
            self.panels.open_physics();
            if self.physics_profile_smoke {
                self.lab.result_tab = 2;
            }
            self.lab.config.detail = self.scene.p.detail;
            self.lab.config.profile = self.scene.rig().anatomy().clone();
            self.lab.config.set_shape(self.scene.body_shape());
            if self.physics_peak_view
                && !matches!(self.lab.config.preset, Preset::Pressure | Preset::Indenter)
            {
                self.lab.config.select(Preset::Step);
            }
            if let Err(e) = self.begin_lab() {
                eprintln!("physics smoke start failed: {e}");
                std::process::exit(2);
            }
        }
        if self.frames == 15 && self.lab.active() {
            self.running = false;
            self.carry = 0.;
            if let Err(e) = self.advance_tick() {
                eprintln!("physics smoke step failed: {e}");
                std::process::exit(2);
            }
            self.lab.reference = self
                .lab
                .trial
                .as_ref()
                .and_then(|t| t.samples.last().copied());
            self.running = true;
        }
        if self.physics_peak_view
            && self.lab.active()
            && self.screenshot.is_some()
            && self.lab.trial.as_ref().is_some_and(|t| t.elapsed() >= 0.9)
        {
            if self.scene.asset != crate::scene::Asset::Cc0 {
                self.render_options.channel = rabbit_render::MaterialChannel::TissueTransfer;
            }
            if let Some(p) = self.screenshot.take() {
                self.capture_ui(ctx, p);
            }
        }
        if !self.physics_exported
            && self
                .lab
                .trial
                .as_ref()
                .is_some_and(|t| t.state == State::Finished)
        {
            self.physics_exported = true;
            if self.physics_profile_smoke {
                self.lab.start_profile_compare();
            } else {
                self.lab.start_compare();
            }
        }
        let comparison_ready = if self.physics_profile_smoke {
            self.lab.profile_comparison.is_some()
        } else {
            self.lab.comparison.is_some()
        };
        if self.physics_exported && comparison_ready && !self.physics_reported {
            self.physics_reported = true;
            match self.export_lab() {
                Ok(base) => self.log(false, format!("Physics smoke export {}", base.display())),
                Err(e) => {
                    eprintln!("physics export failed: {e}");
                    std::process::exit(2);
                }
            }
            if let Some(p) = self.screenshot.take() {
                self.capture_ui(ctx, p);
            }
        }
        if self.max_frames.is_some_and(|n| self.frames + 1 >= n)
            && (!self.physics_exported || !comparison_ready)
        {
            eprintln!("physics smoke did not finish in frame budget");
            std::process::exit(2);
        }
    }
}
fn graph(
    ui: &mut egui::Ui,
    t: &Trial,
    zones: &[rabbit_body::TissueZone; 3],
    velocity: bool,
    reference: Option<physics_lab::Sample>,
) {
    let (r, _) =
        ui.allocate_exact_size(egui::vec2(ui.available_width(), 80.), egui::Sense::hover());
    let p = ui.painter().with_clip_rect(r);
    p.rect_filled(r, 2., Color32::from_rgb(15, 21, 29));
    let colors = [BLUE, ORANGE, GREEN];
    let max_t = (t.config.total_ticks() as f64 * DT).max(DT);
    let scale = if velocity { 1. } else { 1000. };
    let field = |s: &physics_lab::Sample, z: rabbit_body::TissueZone| {
        let v = s.metrics.tissues[z as usize];
        magnitude(if velocity {
            v.velocity_m_s
        } else {
            v.displacement_m
        }) * scale
    };
    let max = t
        .samples
        .iter()
        .flat_map(|s| zones.iter().map(move |&z| field(s, z)))
        .fold(if velocity { 0.01 } else { 0.1 }, f64::max);
    let x = |v: f64| r.left() + ((v / max_t) as f32).clamp(0., 1.) * r.width();
    let y = |v: f64| r.bottom() - ((v / max) as f32).clamp(0., 1.) * r.height();
    p.text(
        r.left_top() + egui::vec2(4., 3.),
        egui::Align2::LEFT_TOP,
        format!(
            "{} · max {:.2}",
            if velocity {
                "Speed m/s"
            } else {
                "Displacement mm"
            },
            max
        ),
        egui::FontId::proportional(10.),
        MUTED,
    );
    for e in &t.events {
        let x = x(e.t);
        p.line_segment(
            [egui::pos2(x, r.top()), egui::pos2(x, r.bottom())],
            Stroke::new(0.8, Color32::from_gray(83)),
        );
    }
    if let Some(s) = reference {
        let x = x(s.t);
        p.line_segment(
            [egui::pos2(x, r.top()), egui::pos2(x, r.bottom())],
            Stroke::new(1.2, Color32::WHITE),
        );
    }
    let skip = t.samples.len().div_ceil(240).max(1);
    for (i, &z) in zones.iter().enumerate() {
        let pts = t
            .samples
            .iter()
            .step_by(skip)
            .map(|s| egui::pos2(x(s.t), y(field(s, z))))
            .collect::<Vec<_>>();
        if pts.len() > 1 {
            p.add(egui::Shape::line(pts, Stroke::new(1.5, colors[i])));
        }
    }
}

fn profile_line(
    ui: &mut egui::Ui,
    label: &str,
    color: Color32,
    cfg: &physics_lab::Config,
    source: &str,
) {
    let profile = &cfg.profile;
    let z = &profile.zones[cfg.target as usize];
    let mut p = z.params;
    if cfg.override_params {
        p.frequency_hz = cfg.frequency;
        p.damping_ratio = cfg.damping;
    }
    let k = z.frequency_axis_scale.map(|scale| {
        p.effective_mass_kg * (std::f64::consts::TAU * p.frequency_hz * scale).powi(2)
    });
    ui.label(
        RichText::new(format!("{label}: {}", profile.id))
            .strong()
            .color(color),
    );
    small(
        ui,
        format!(
            "{source} · v{} · {:.2}m / {:.1}kg*",
            profile.schema_version, profile.body.height_m, profile.body.mass_kg
        ),
    );
    small(
        ui,
        format!(
            "SI m/kg/s/rad · {:.3}kg · {:.2}Hz · ζ {:.2} · {:.1}mm limit",
            p.effective_mass_kg,
            p.frequency_hz,
            p.damping_ratio,
            p.max_displacement_m * 1000.
        ),
    );
    small(
        ui,
        format!("Base k xyz {:.0}/{:.0}/{:.0} N/m*", k[0], k[1], k[2]),
    );
}
fn profile_graph(
    ui: &mut egui::Ui,
    c: &ProfileComparison,
    z: rabbit_body::TissueZone,
    velocity: bool,
) {
    let (r, _) =
        ui.allocate_exact_size(egui::vec2(ui.available_width(), 74.), egui::Sense::hover());
    let p = ui.painter().with_clip_rect(r);
    p.rect_filled(r, 2., Color32::from_rgb(15, 21, 29));
    let scale = if velocity { 1. } else { 1000. };
    let field = |s: &physics_lab::Sample| {
        let v = s.metrics.tissues[z as usize];
        magnitude(if velocity {
            v.velocity_m_s
        } else {
            v.displacement_m
        }) * scale
    };
    let max =
        c.a.samples
            .iter()
            .chain(&c.b.samples)
            .map(field)
            .fold(if velocity { 0.01 } else { 0.1 }, f64::max);
    let duration = (c.a.config.total_ticks() as f64 * DT).max(DT);
    let x = |t: f64| r.left() + ((t / duration) as f32).clamp(0., 1.) * r.width();
    let y = |v: f64| r.bottom() - ((v / max) as f32).clamp(0., 1.) * r.height();
    p.text(
        r.left_top() + egui::vec2(4., 3.),
        egui::Align2::LEFT_TOP,
        format!(
            "{} · max {:.2}",
            if velocity {
                "Speed m/s"
            } else {
                "Displacement mm"
            },
            max
        ),
        egui::FontId::proportional(10.),
        MUTED,
    );
    for e in &c.a.events {
        let x = x(e.t);
        p.line_segment(
            [egui::pos2(x, r.top()), egui::pos2(x, r.bottom())],
            Stroke::new(0.7, Color32::from_gray(75)),
        );
    }
    for (trial, color) in [(&c.a, BLUE), (&c.b, ORANGE)] {
        let skip = trial.samples.len().div_ceil(240).max(1);
        let pts = trial
            .samples
            .iter()
            .step_by(skip)
            .map(|s| egui::pos2(x(s.t), y(field(s))))
            .collect::<Vec<_>>();
        if pts.len() > 1 {
            p.add(egui::Shape::line(pts, Stroke::new(1.7, color)));
        }
    }
}

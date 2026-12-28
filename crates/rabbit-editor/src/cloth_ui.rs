//! Main-scene garment workflow. A fabric-only clock never advances the body
//! or the surface-water clock, and never runs concurrently with Body Play.
use crate::{clock, Editor};
use eframe::egui;
use rabbit_lab::local_asset_full::knit::{MountedKnit, MountedKnitView};
use rabbit_render::{MaterialChannel, RenderResult};
use std::time::Instant;

#[derive(Default)]
pub(crate) struct ClothUi {
    pub(crate) pull_armed: bool,
    pub(crate) fabric_running: bool,
    carry: f64,
    resumed_at: Option<Instant>,
    pub(crate) fabric_only_ticks: u64,
    pub(crate) fabric_only_dropped_s: f64,
    pub(crate) mounted_steps: u64,
}
impl ClothUi {
    pub(crate) fn start(&mut self) {
        if !self.fabric_running {
            self.fabric_running = true;
            self.carry = 0.;
            self.resumed_at = Some(Instant::now());
        }
    }
    pub(crate) fn stop(&mut self) {
        self.fabric_running = false;
        self.carry = 0.;
        self.resumed_at = None;
    }
    pub(crate) fn reset_episode(&mut self) {
        self.stop();
        self.mounted_steps = 0;
    }
    pub(crate) fn note_step(&mut self) {
        self.mounted_steps += 1;
    }
}

/// Preserve user-selected settings on a same-model LOD/reset; the garment's
/// deformation, grip, tear and water episode cannot be carried across a new
/// topology. Never copy old GPU handles or solver arrays to a new scene.
#[derive(Clone, Copy)]
pub(crate) struct FabricConfig {
    ivory: bool,
    wet: bool,
    allow_tear: bool,
    density: f32,
    folds: f32,
    self_contact: bool,
    friction: f32,
    damping: f32,
    wet_rate_g_s: f32,
    diagnostic: MountedKnitView,
}
impl FabricConfig {
    pub(crate) fn from(k: &MountedKnit) -> Self {
        Self {
            ivory: k.ivory,
            wet: k.wet,
            allow_tear: k.allow_tear,
            density: k.density,
            folds: k.folds,
            self_contact: k.self_contact,
            friction: k.friction,
            damping: k.damping,
            wet_rate_g_s: k.wet_rate_g_s,
            diagnostic: k.diagnostic,
        }
    }
    pub(crate) fn apply(self, k: &mut MountedKnit) {
        k.ivory = self.ivory;
        k.wet = self.wet;
        k.allow_tear = self.allow_tear;
        k.density = self.density;
        k.folds = self.folds;
        k.self_contact = self.self_contact;
        k.friction = self.friction;
        k.damping = self.damping;
        k.wet_rate_g_s = self.wet_rate_g_s;
        k.diagnostic = self.diagnostic;
    }
}

impl Editor {
    pub(crate) fn advance_fabric_only(&mut self, dt: f64) -> RenderResult<()> {
        if self.running || self.scene.stockings.is_none() {
            self.cloth_ui.stop();
            return Ok(());
        }
        if !self.cloth_ui.fabric_running {
            return Ok(());
        }
        let started = self
            .cloth_ui
            .resumed_at
            .take()
            .map(|t| t.elapsed().as_secs_f64());
        let plan = clock::StepPlan::new(clock::active_dt(dt, started), 1., self.cloth_ui.carry, 8)?;
        let mut completed = 0;
        let mut failure = None;
        for _ in 0..plan.scheduled {
            match self.scene.step_mounted_fabric() {
                Ok(()) => {
                    completed += 1;
                    self.cloth_ui.fabric_only_ticks += 1;
                    self.cloth_ui.note_step();
                }
                Err(e) => {
                    failure = Some(e);
                    break;
                }
            }
        }
        let report = plan.finish(completed, failure.is_none(), failure.is_some());
        self.cloth_ui.carry = report.carry_after_s;
        self.cloth_ui.fabric_only_dropped_s += report.dropped_s;
        if let Some(e) = failure {
            self.cloth_ui.stop();
            return Err(e);
        }
        Ok(())
    }

    fn fabric_single_step(&mut self) {
        if self.running || self.cloth_ui.fabric_running {
            return;
        }
        match self.scene.step_mounted_fabric() {
            Ok(()) => {
                self.cloth_ui.fabric_only_ticks += 1;
                self.cloth_ui.note_step();
            }
            Err(e) => self.log(true, format!("Fabric step failed: {e}")),
        }
    }

    pub(crate) fn cloth_inspector(&mut self, ui: &mut egui::Ui) {
        self.garment_top_controls(ui);
        ui.separator();
        ui.strong("Mounted fabric");
        let supported = self.scene.mounted_fabric_support();
        let mut enabled = self.scene.stockings.is_some();
        let response = ui.add_enabled(
            supported.is_ok() || enabled,
            egui::Checkbox::new(&mut enabled, "Mount calf knit garment"),
        );
        let response = if let Err(reason) = supported {
            response.on_disabled_hover_text(reason)
        } else {
            response
        };
        if crate::ux_smoke::tag(response, "cloth-mounted").changed() {
            self.release_fabric_grip();
            self.cloth_ui.reset_episode();
            self.cloth_ui.pull_armed = false;
            let r = self.scene.enable_stockings(enabled);
            self.handle(r, "Mounted fabric updated");
        }
        if let Err(reason) = supported {
            ui.weak(reason);
        }
        if self.scene.stockings.is_none() {
            ui.weak(
                "Mount the actual garment in this scene to inspect its local membrane response.",
            );
            return;
        }

        ui.horizontal_wrapped(|ui| {
            if crate::ux_smoke::tag(ui.button("Focus calf"), "cloth-focus").clicked() {
                self.focus_calf();
            }
            if ui.button("Frame model").clicked() {
                self.reset_camera();
            }
        });
        if self.render_options.channel != MaterialChannel::Lit {
            ui.colored_label(
                crate::workspace::WARN,
                "Mounted garment is visible in Lit view.",
            );
            if ui.button("Return to Lit").clicked() {
                self.render_options.channel = MaterialChannel::Lit;
            }
        }
        ui.horizontal_wrapped(|ui| {
            crate::ux_smoke::tag(
                ui.selectable_value(&mut self.cloth_ui.pull_armed, false, "Navigate"),
                "cloth-navigate",
            );
            let r = crate::ux_smoke::tag(
                ui.selectable_value(&mut self.cloth_ui.pull_armed, true, "Pull fabric"),
                "cloth-pull",
            );
            if r.clicked() {
                self.render_options.channel = MaterialChannel::Lit;
                self.tool_ui.picking = false;
            }
        });
        if self.cloth_ui.pull_armed {
            ui.weak("Left-drag visible knit. Alt+drag or right-drag orbits. A successful grab starts fabric playback if the character is paused.");
        } else {
            self.release_fabric_grip();
            ui.weak("Navigate freely. Arm Pull fabric to apply the local membrane constraint.");
        }
        ui.horizontal_wrapped(|ui| {
            let label = if self.cloth_ui.fabric_running {
                "Pause fabric"
            } else {
                "Run fabric only"
            };
            if crate::ux_smoke::tag(
                ui.add_enabled(!self.running, egui::Button::new(label)),
                "cloth-run",
            )
            .on_disabled_hover_text(
                "Body Play already advances this garment once per body tick. Pause the body first.",
            )
            .clicked()
            {
                if self.cloth_ui.fabric_running {
                    self.cloth_ui.stop();
                } else {
                    self.cloth_ui.start();
                }
            }
            if ui
                .add_enabled(
                    !self.running && !self.cloth_ui.fabric_running,
                    egui::Button::new("Fabric step"),
                )
                .on_hover_text("One fixed 1/120 s mounted fabric step, with body time unchanged.")
                .clicked()
            {
                self.fabric_single_step();
            }
        });
        ui.small(if self.running {
            "Body + fabric · shared fixed steps"
        } else if self.cloth_ui.fabric_running {
            "Fabric only · body frozen"
        } else {
            "Paused · no fabric tick"
        });
        ui.separator();
        let mut dirty = false;
        let mut repair = false;
        let valid = self.cloth_ui.mounted_steps > 0;
        let Some(k) = self.scene.stockings.as_mut() else {
            return;
        };
        ui.label("Mounted view");
        ui.horizontal_wrapped(|ui| {
            for (mode, label) in [
                (MountedKnitView::Material, "Material"),
                (MountedKnitView::Strain, "Strain"),
                (MountedKnitView::Moisture, "Moisture"),
            ] {
                if crate::ux_smoke::tag(
                    ui.selectable_value(&mut k.diagnostic, mode, label),
                    &format!("cloth-view:{label}"),
                )
                .changed()
                {
                    dirty = true;
                    self.render_options.channel = MaterialChannel::Lit;
                }
            }
        });
        ui.weak(match k.diagnostic {
            MountedKnitView::Material => "Lit garment appearance",
            MountedKnitView::Strain => "Green 0% → orange ≥35% local membrane strain",
            MountedKnitView::Moisture => "Dark blue dry → cyan saturated pores (0–100%)",
        });
        if valid {
            let d = k.diagnostics();
            ui.small(format!(
                "Peak strain {:.1}% · water {:.3} g",
                100. * d.max_tensile_strain,
                d.water_g
            ));
            ui.small(format!(
                "Support residual {:.3} mm · {} self pairs",
                1000. * d.max_support_error_m,
                d.self_pairs
            ));
        }
        let mechanics=egui::CollapsingHeader::new("Fabric mechanics").default_open(true).show(ui,|ui|{
            dirty|=ui.checkbox(&mut k.self_contact,"Coarse self-contact")
                .on_hover_text("Supported membrane particle proximity correction; no general triangle CCD or free-garment collision solver.").changed();
            dirty|=ui.add(egui::Slider::new(&mut k.friction,0.0..=1.0).text("Friction")).changed();
            dirty|=ui.add(egui::Slider::new(&mut k.damping,0.0..=20.).suffix(" /s").text("Damping")).changed();
            dirty|=ui.checkbox(&mut k.allow_tear,"Allow tear at 62 mm pull")
                .on_hover_text("Fixture-specific pull threshold; tears remove incident triangles, not calibrated textile fracture.").changed();
            ui.horizontal_wrapped(|ui|{
                ui.weak(format!("Pull {:.1} mm",k.lift_mm()));
                if k.broken_nodes()>0{ui.colored_label(crate::workspace::WARN,format!("{} broken nodes",k.broken_nodes()));}
                repair=crate::ux_smoke::tag(ui.button("Repair / reset"),"cloth-repair").on_hover_text("Restore original membrane topology and reset load, constraints and moisture.").clicked();
            });
        });
        crate::ux_smoke::tag(mechanics.header_response, "cloth-mechanics");
        let moisture=egui::CollapsingHeader::new("Moisture · experimental").default_open(false).show(ui,|ui|{
            dirty|=crate::ux_smoke::tag(ui.checkbox(&mut k.wet,"Enable water supply"),"cloth-wet").changed();
            dirty|=ui.add_enabled(k.wet,egui::Slider::new(&mut k.wet_rate_g_s,0.0..=3.0).suffix(" g/s").text("Supply")).changed();
            ui.weak("Membrane absorption, transport and drainage. Not fluid pressure or body-to-cloth transfer. Wet + moving body can exceed the 50 ms frame budget.");
        });
        crate::ux_smoke::tag(moisture.header_response, "cloth-moisture");
        egui::CollapsingHeader::new("Appearance")
            .default_open(false)
            .show(ui, |ui| {
                dirty |= ui.checkbox(&mut k.ivory, "Ivory yarn").changed();
                dirty |= ui
                    .add(egui::Slider::new(&mut k.density, 0.1..=3.0).text("Pattern density"))
                    .changed();
                dirty |= ui
                    .add(egui::Slider::new(&mut k.folds, 0.0..=1.6).text("Fold appearance"))
                    .changed();
            });
        egui::CollapsingHeader::new("Actual fabric readings")
            .default_open(true)
            .show(ui, |ui| {
                if !valid {
                    ui.weak("Waiting for the first successful fabric step.");
                    return;
                }
                let d = k.diagnostics();
                if d.saturated_pair_budget {
                    ui.colored_label(
                        crate::workspace::WARN,
                        "Coarse contact pair budget reached.",
                    );
                }
                let mm = |x: f32| format!("{:.3} mm", x * 1000.);
                let percent = |x: f32| format!("{:.1} %", x * 100.);
                egui::Grid::new("mounted_actual_metrics")
                    .num_columns(2)
                    .striped(true)
                    .show(ui, |ui| {
                        for (name, value) in [
                            ("Support error", mm(d.max_support_error_m)),
                            ("Self overlap", mm(d.max_self_penetration_m)),
                            ("Self pairs", d.self_pairs.to_string()),
                            ("Proxy nodes", d.proxy_nodes.to_string()),
                            ("Contact samples", d.contact_samples.to_string()),
                            ("Tensile strain", percent(d.max_tensile_strain)),
                            ("Shear strain", percent(d.max_shear_strain)),
                            ("RMS strain", percent(d.rms_strain)),
                            ("Broken nodes", d.broken_nodes.to_string()),
                            ("Removed triangles", d.removed_triangles.to_string()),
                            ("Water", format!("{:.4} g", d.water_g)),
                            ("Absorbed", format!("{:.4} g", d.absorbed_g)),
                            ("Injected", format!("{:.4} g", d.injected_g)),
                            ("Evaporated", format!("{:.4} g", d.evaporated_g)),
                            ("Drained", format!("{:.4} g", d.drained_g)),
                            (
                                "Mass balance error",
                                format!("{:.5} g", d.mass_balance_error_g),
                            ),
                            ("Solver", format!("{:.3} ms", d.solver_ms)),
                        ] {
                            ui.label(name);
                            ui.monospace(value);
                            ui.end_row();
                        }
                    });
            });
        if repair {
            k.release();
            k.repair();
            dirty = true;
            self.cloth_ui.reset_episode();
        }
        if dirty {
            self.scene.dirty();
        }
    }

    pub(crate) fn body_scattering_control(&mut self, ui: &mut egui::Ui) {
        let mut enabled = self.scene.skin_scattering_profile_enabled();
        let available = self.scene.skin_scattering_profile_available();
        if ui.add_enabled(available||enabled,egui::Checkbox::new(&mut enabled,"Body skin scattering profile"))
            .on_hover_text("Optional generic wavelength-dependent Body scattering profile on validated visible skin. The existing Skin diffusion master must be on; not a measured clinical profile.").changed() {
            let result=self.scene.set_skin_scattering_profile_enabled(enabled);
            self.handle(result,"Body scattering profile updated");
        }
        if !available {
            ui.small("No validated Body skin material on this binding.");
        } else if enabled && !self.scene.p.skin_diffusion {
            ui.small("Profile stored; Skin diffusion master is off.");
        }
    }
    pub(crate) fn directional_fabric_control(&mut self, ui: &mut egui::Ui) {
        let mut strength = self.scene.directional_fabric_strength();
        let available = self.scene.directional_fabric_available();
        ui.label("Textile directionality");
        if ui.add_enabled(available||strength>0.,egui::Slider::new(&mut strength,0.0..=1.0))
            .on_hover_text("Directional highlights follow validated clothing UV tangents. This is a material appearance weight, not a measured weave orientation or mechanical anisotropy.").changed(){
            let result=self.scene.set_directional_fabric_strength(strength);
            if let Err(e)=result{self.log(true,format!("Textile directionality rejected: {e}"));}
        }
        if !available {
            ui.small("Directional textile material is unavailable on this binding.");
        }
    }
    fn garment_top_controls(&mut self, ui: &mut egui::Ui) {
        ui.strong("Character garment · XPBD top");
        let available = self.scene.cloth_available();
        let mut enabled = self.scene.cloth_enabled();
        let r = ui
            .add_enabled(
                available,
                egui::Checkbox::new(&mut enabled, "Enable XPBD top (experimental)"),
            )
            .on_disabled_hover_text("No prepared XPBD top packet for this model.");
        if r.changed() {
            let result = self.scene.set_cloth_enabled(enabled);
            self.handle(result, "Cloth dynamics updated");
        }
        if !available {
            ui.weak("No prepared top garment on this binding.");
            return;
        }
        let stats = self.scene.cloth_info();
        if enabled {
            if stats["metrics_valid"].as_bool() == Some(true) {
                if stats["max_tensile_strain"].as_f64().is_some_and(|v| v > 1.) {
                    ui.colored_label(
                        crate::workspace::WARN,
                        "Peak stretch >100% · current top fit unreliable.",
                    );
                }
                egui::Grid::new("character_cloth_readings")
                    .num_columns(2)
                    .striped(true)
                    .show(ui, |ui| {
                        for (label, key, scale, unit) in [
                            ("Active contacts", "active_contacts", 1., ""),
                            ("Tensile strain", "max_tensile_strain", 100., "%"),
                            ("RMS strain", "rms_edge_strain", 100., "%"),
                            ("Solver step", "step_ms", 1., "ms"),
                        ] {
                            ui.label(label);
                            ui.monospace(
                                stats[key].as_f64().filter(|v| v.is_finite()).map_or_else(
                                    || "—".into(),
                                    |v| format!("{:.2} {unit}", v * scale),
                                ),
                            );
                            ui.end_row();
                        }
                        ui.label("Fine residual");
                        ui.monospace(if stats["fine_metrics_valid"].as_bool() == Some(true) {
                            stats["fine_penetration_after_m"]
                                .as_f64()
                                .map_or_else(|| "—".into(), |v| format!("{:.3} mm", v * 1000.))
                        } else {
                            "Pending".into()
                        });
                        ui.end_row();
                    });
            } else {
                ui.weak("New garment episode: waiting for a completed physical step.");
            }
        } else {
            ui.small("Off · original garment skinning");
        }
        ui.horizontal_wrapped(|ui| {
            if ui.button("Cloth displacement").clicked() {
                self.render_options.channel = MaterialChannel::ClothDisplacement;
            }
            if ui.button("Lit").clicked() {
                self.render_options.channel = MaterialChannel::Lit;
            }
        });
        ui.small("Prepared top only · sampled body contacts");
        egui::CollapsingHeader::new("Top appearance").show(ui, |ui| {
            self.directional_fabric_control(ui);
            ui.weak("No full-garment triangle CCD.");
        });
    }
}

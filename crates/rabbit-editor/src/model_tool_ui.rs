//! Model-mounted local contact instruments. A visible triangle pick places a
//! tool; it does not actuate any force. Both instruments use the actual scene
//! mesh and renderer, not the isolated calf fixture.
use super::Editor;
use eframe::egui::{self, RichText};
use rabbit_lab::model_contact::{ContactTool, ProbeAction};
use rabbit_render::RenderResult;
use serde_json::Value;

#[derive(Default)]
pub(crate) struct ModelToolUi {
    pub picking: bool,
    message: Option<(bool, String)>,
}
impl Editor {
    pub(crate) fn contact_tool(&self) -> ContactTool {
        self.scene
            .model_contact
            .as_ref()
            .map_or(ContactTool::None, |c| c.tool)
    }
    fn tool_message(&mut self, err: bool, msg: String) {
        self.tool_ui.message = Some((err, msg.clone()));
        self.log(err, msg);
    }
    pub(crate) fn open_model_tool(&mut self, mode: ContactTool) {
        self.clear_body_reference();
        self.panels.inspector = true;
        self.panels.inspector_tab = 5;
        if self.panels.debug_tab == 3 {
            self.panels.debug = false;
            self.panels.debug_tab = 0;
        }
        if self.lab.active() {
            self.tool_message(
                true,
                "Finish or cancel the physics experiment before using a contact instrument.".into(),
            );
            return;
        }
        if self.scene.asset != super::scene::Asset::LegacyModel {
            self.tool_message(
                true,
                "Select the original Local LocalAsset model for integrated contact.".into(),
            );
            return;
        }
        if self.contact_tool() == mode {
            return;
        }
        if let Err(e) = self.scene.enter_contact(mode) {
            self.tool_message(true, e.to_string());
            return;
        }
        self.tool_ui.picking = mode != ContactTool::None;
        if mode != ContactTool::None {
            // The rig drives the visible character. An instrument uses its own
            // local reduced-order field, integrated on the very same fixed tick.
            self.scene.p.motion = rabbit_body::BodyMotion::Stand;
            self.activate_retarget();
            self.set_playback_running(true);
            self.tool_message(
                false,
                "Tool ready. Pick exposed forearm or lower leg; placement alone adds no load."
                    .into(),
            );
        } else {
            self.tool_message(false, "Contact cleared.".into());
        }
    }
    pub(crate) fn contact_pick_ui(&mut self, cam: rabbit_render::Camera, u: f32, v: f32) {
        match self.scene.contact_pick(cam,u,v){
            Ok(true)=>{
                self.tool_ui.picking=false;
                if let Some(p)=self.scene.pick_world(cam,u,v){self.camera.selected=Some(p);self.camera.focus_label="Contact point";}
                self.tool_message(false,"Tool located on the visible surface. F frames the selected point.".into());
            }
            Ok(false)=>self.tool_message(true,"No eligible surface here. Band needs exposed calf. Probe supports exposed calf/forearm or the visible sleeve only.".into()),
            Err(e)=>self.tool_message(true,e.to_string()),
        }
    }
    pub(crate) fn tool_smoke_tick(&mut self, ctx: &egui::Context) {
        let mode = self.tool_smoke.expect("tool smoke mode");
        match self.frames {
            2 => self.open_model_tool(mode),
            18 => {
                assert!(self
                    .scene
                    .model_contact
                    .as_ref()
                    .is_some_and(|c| c.has_target()));
                assert!(
                    !self.tool_ui.picking,
                    "actual visible surface click must place tool"
                );
                let c = self.scene.model_contact.as_mut().unwrap();
                match mode {
                    ContactTool::Band => c.band.tightness = 0.25,
                    ContactTool::Probe => {
                        c.probe.duration_s = 1.5;
                        c.trigger(ProbeAction::Press).expect("press");
                    }
                    _ => {}
                }
            }
            40 if self.tool_macro => {
                let info = self.contact_info().expect("tool attached");
                let p = info["world_position"].as_array().expect("contact point");
                self.camera.focus_actor(
                    std::array::from_fn(|i| p[i].as_f64().unwrap_or(0.) as f32),
                    "Contact point",
                );
                self.camera.set_span(0.30);
                self.camera.pose.yaw = 1.42;
                self.camera.pose.pitch = 0.1;
            }
            55 => {
                let info = self.contact_info().expect("tool attached");
                let peak = info["peak_geometry_displacement_m"].as_f64().unwrap_or(0.);
                assert!(peak > 0.00001, "real geometry must deform: {info}");
                if let Some(p) = self.screenshot.take() {
                    self.capture_ui(ctx, p);
                }
                println!("tool_smoke_loaded={info}");
            }
            95 => {
                let c = self.scene.model_contact.as_mut().unwrap();
                c.release().expect("release load");
            }
            140 => {
                let info = self.contact_info().expect("tool state");
                println!("tool_smoke_released={info}");
            }
            _ => {}
        }
    }
    pub(crate) fn contact_info(&self) -> Option<Value> {
        self.scene.model_contact.as_ref().map(|c| {
            let mut j = c.info();
            if let Some(p) = j["world_position"].as_array().filter(|a| a.len() == 3) {
                let local: [f32; 3] = std::array::from_fn(|i| p[i].as_f64().unwrap_or(0.) as f32);
                j["actor_local_position"] = serde_json::json!(local);
                j["world_position"] = serde_json::json!(self.scene.world_point(local));
            }
            j
        })
    }
    pub(crate) fn tool_inspector(&mut self, ui: &mut egui::Ui) {
        ui.weak("Local instruments in the character scene");
        let mode = self.contact_tool();
        ui.horizontal_wrapped(|ui| {
            for (m, name) in [
                (ContactTool::None, "None"),
                (ContactTool::Band, "Band"),
                (ContactTool::Probe, "Probe"),
            ] {
                if ui.selectable_label(m == mode, name).clicked() {
                    self.open_model_tool(m);
                }
            }
        });
        if self.scene.asset != super::scene::Asset::LegacyModel {
            ui.weak("Requires the original Local LocalAsset surface. The neutral proxy has no validated mounted contact. Isolated fixtures remain in Tools.");
            return;
        }
        let Some(c) = self.scene.model_contact.as_mut() else {
            ui.weak("Select an instrument to begin.");
            return;
        };
        if c.tool == ContactTool::None {
            return;
        }
        let info = c.info();
        let metrics = &info["metrics"];
        let target_material = info["target_material"]
            .as_str()
            .unwrap_or("Select visible skin");
        let sleeve = target_material.contains("sleeve");
        ui.separator();
        ui.strong("Placement");
        ui.weak(target_material);
        if sleeve {
            ui.weak("Outer garment only · max 4 mm / 8 N; no hidden skin simulation.");
        }
        ui.label(
            info["target"]
                .as_str()
                .unwrap_or("Exposed forearm / lower leg"),
        );
        let pick_label = if self.tool_ui.picking {
            "Click a skin surface…"
        } else {
            "Pick target"
        };
        ui.toggle_value(&mut self.tool_ui.picking, pick_label);
        if self.tool_ui.picking {
            ui.colored_label(
                super::workspace::ACCENT,
                "Click exposed calf / forearm, or visible sleeve for Probe. Placement adds no load.",
            );
        } else {
            ui.weak("F frames the selected point. Orbit with right drag.");
        }
        ui.checkbox(&mut c.show_tool, "Show tool mesh")
            .on_hover_text("Hiding the tool does not remove its mechanical load.");
        ui.separator();
        ui.strong("Contact setup");
        let mut request_playback = false;
        let result = match c.tool {
            ContactTool::Band => {
                ui.label("Along selected limb");
                ui.add(egui::Slider::new(&mut c.band.position, 0.15..=0.85).fixed_decimals(2));
                ui.label("Circumference reduction");
                ui.weak("Sliding retains the selected free circumference.");
                let mut pct = c.band.tightness * 100.;
                if ui
                    .add(egui::Slider::new(&mut pct, 0.0..=35.0).suffix("%"))
                    .changed()
                {
                    c.band.tightness = pct * 0.01;
                }
                let mut width = c.band.width_m * 1000.;
                ui.label("Band width");
                if ui
                    .add(egui::Slider::new(&mut width, 8.0..=55.0).suffix(" mm"))
                    .changed()
                {
                    c.band.width_m = width * 0.001;
                }
                ui.add(
                    egui::Slider::new(&mut c.band.stiffness_n, 5.0..=100.0)
                        .suffix(" N")
                        .text("Stiffness"),
                )
                .on_hover_text("Hoop tension per unit strain");
                ui.horizontal(|ui| {
                    if ui.button("Tighten").clicked() {
                        c.band.tightness = 0.25;
                        request_playback = true;
                    }
                    if ui.button("Release").clicked() {
                        c.band.tightness = 0.;
                        request_playback = true;
                    }
                    if ui.button("Reset field").clicked() {
                        c.reset();
                    }
                });
                Ok(())
            }
            ContactTool::Probe => {
                ui.label("Along selected limb");
                ui.add(egui::Slider::new(&mut c.probe.position, 0.15..=0.85).fixed_decimals(2));
                let mut angle = c.probe.angle_rad.to_degrees();
                ui.label("Around limb");
                if ui
                    .add(egui::Slider::new(&mut angle, -180.0..=180.0).suffix("°"))
                    .changed()
                {
                    c.probe.angle_rad = angle.to_radians();
                }
                let mut travel = c.probe.depth_m * 1000.;
                ui.label("Requested travel");
                if ui
                    .add(
                        egui::Slider::new(&mut travel, 0.0..=if sleeve { 4.0 } else { 12.0 })
                            .suffix(" mm"),
                    )
                    .changed()
                {
                    c.probe.depth_m = travel * 0.001;
                }
                let mut radius = c.probe.radius_m * 1000.;
                ui.label("Contact radius");
                if ui
                    .add(egui::Slider::new(&mut radius, 9.0..=25.0).suffix(" mm"))
                    .changed()
                {
                    c.probe.radius_m = radius * 0.001;
                }
                ui.add(
                    egui::Slider::new(
                        &mut c.probe.strength_n,
                        0.0..=if sleeve { 8.0 } else { 20. },
                    )
                    .suffix(" N")
                    .text("Force cap"),
                );
                ui.add(
                    egui::Slider::new(&mut c.probe.duration_s, 0.08..=3.)
                        .suffix(" s")
                        .text("Hold"),
                );
                egui::CollapsingHeader::new("Pinch spacing").show(ui, |ui| {
                    let mut mm = c.probe.spacing_m * 1000.;
                    if ui
                        .add(egui::Slider::new(&mut mm, 25.0..=75.).suffix(" mm"))
                        .changed()
                    {
                        c.probe.spacing_m = mm * 0.001;
                    }
                });
                let mut result: RenderResult<()> = Ok(());
                ui.horizontal_wrapped(|ui| {
                    for (a, l) in [
                        (ProbeAction::Press, "Press"),
                        (ProbeAction::Pull, "Pull"),
                        (ProbeAction::Pinch, "Pinch"),
                        (ProbeAction::Tap, "Tap"),
                        (ProbeAction::Release, "Release"),
                    ] {
                        if ui.button(l).clicked() {
                            result = c.trigger(a);
                            request_playback = true;
                        }
                    }
                    if ui.button("Reset field").clicked() {
                        c.reset();
                    }
                });
                result
            }
            ContactTool::None => Ok(()),
        };
        if request_playback {
            self.set_playback_running(true);
        }
        if let Err(e) = result {
            self.tool_ui.message = Some((true, e.to_string()));
        }
        ui.separator();
        ui.strong("Actual contact readings");
        if info["band_fit_limited"].as_bool().unwrap_or(false) {
            ui.colored_label(super::workspace::WARN, "Band reached the 35% fit limit");
        }
        if metrics["near_limit"].as_bool().unwrap_or(false) {
            ui.colored_label(super::workspace::WARN, "Local deformation limit approached");
        }
        egui::Grid::new("model.contact.metrics")
            .num_columns(2)
            .show(ui, |ui| {
                let rows: &[(&str, &str, f64, &str)] = if mode == ContactTool::Band {
                    &[
                        ("Pressure", "pressure_pa", 0.001, "kPa"),
                        ("Indentation", "indentation_m", 1000., "mm"),
                        ("Peak groove", "max_indentation_m", 1000., "mm"),
                        ("Bulge", "max_bulge_m", 1000., "mm"),
                        ("Tension", "tension_n", 1., "N"),
                        ("Strain", "strain", 100., "%"),
                    ]
                } else {
                    &[
                        ("Normal", "normal_force_n", 1., "N"),
                        ("Traction", "traction_force_n", 1., "N"),
                        ("Area", "contact_area_m2", 1e6, "mm²"),
                        ("Indentation", "max_indentation_m", 1000., "mm"),
                        ("Lift", "max_lift_m", 1000., "mm"),
                        ("Shear", "max_shear_m", 1000., "mm"),
                    ]
                };
                for &(label, key, k, unit) in rows {
                    ui.label(label);
                    ui.monospace(
                        metrics[key]
                            .as_f64()
                            .map_or("—".into(), |v| format!("{:.2} {unit}", v * k)),
                    );
                    ui.end_row();
                }
                ui.label("Mesh transfer");
                ui.monospace(
                    info["peak_geometry_displacement_m"]
                        .as_f64()
                        .map_or("—".into(), |v| format!("{:.2} mm", v * 1000.)),
                );
                ui.end_row();
            });
        if let Some((err, msg)) = &self.tool_ui.message {
            ui.label(RichText::new(msg).color(if *err {
                egui::Color32::LIGHT_RED
            } else {
                super::workspace::GOOD
            }));
        }
        ui.weak("Local reduced-order surface contact. The full rig drives motion; local loads deform the visible mesh, not a medical whole-body force model.");
    }
}

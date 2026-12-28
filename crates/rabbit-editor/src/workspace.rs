//! Immediate-mode workspace. All inspected values come from the live engine.
use super::{
    scene::{Asset, Scene},
    Editor,
};
use crate::camera_rig::{plane_point, project, OrbitLock};
use crate::field_guide::{hint, Field};
use crate::ux_smoke::Tag;
use eframe::egui::{self, Color32, RichText, Stroke, Vec2};
use rabbit_body::{BodyEquipment, BodyMotion, Detail, JOINTS, JOINT_PARENTS, TISSUE_ZONES};
use rabbit_contracts::SurfaceSource;
use rabbit_lab::full::FullParams;
use rabbit_render::{MaterialChannel, StudioLight};
use std::{
    collections::VecDeque,
    path::PathBuf,
    time::{Instant, SystemTime, UNIX_EPOCH},
};

pub(super) const TEXT: Color32 = Color32::from_rgb(232, 233, 231);
pub(super) const MUTED: Color32 = Color32::from_rgb(164, 174, 178);
pub(super) const ACCENT: Color32 = Color32::from_rgb(227, 177, 119);
pub(super) const GOOD: Color32 = Color32::from_rgb(128, 211, 174);
pub(super) const WARN: Color32 = Color32::from_rgb(242, 192, 109);
const ERROR: Color32 = Color32::from_rgb(248, 138, 142);
const CANVAS: Color32 = Color32::from_rgb(45, 53, 62);
const PANEL: Color32 = Color32::from_rgb(34, 39, 43);
const LINE: Color32 = Color32::from_rgb(64, 70, 74);

pub(crate) struct Panels {
    pub(super) inspector: bool,
    pub(super) finder: bool,
    pub(super) find_focus: bool,
    pub(super) query: String,
    pub(super) material_tab: u8,
    pub(super) debug: bool,
    pub(super) console: bool,
    filter: String,
    errors_only: bool,
    pub(super) skeleton: bool,
    pub(super) body_reference_toggle: bool,
    pub(super) attachment_overlay: bool,
    pub(super) joint_labels: bool,

    auto_scroll: bool,
    zone_filter: String,
    zone_probes: bool,
    pub(super) inspector_tab: u8,
    pub(super) debug_tab: u8,
}
impl Panels {
    pub(crate) fn start_page(&mut self, page: &str) {
        match page {
            "character" => self.inspector_tab = 0,
            "body" => self.inspector_tab = 4,
            "tools" => self.inspector_tab = 5,
            "rig" => self.inspector_tab = 6,
            "cloth" => self.inspector_tab = 7,
            "tissue" => self.inspector_tab = 1,
            "experiments" => self.open_physics(),
            _ => {
                self.open_render();
                self.material_tab = match page {
                    "water" => 1,
                    "hair" => 2,
                    "camera" => 3,
                    _ => 0,
                };
            }
        }
    }
    pub(crate) fn hide_console_for_capture(&mut self) {
        self.console = false;
    }
    pub(crate) fn open_render(&mut self) {
        self.inspector = true;
        self.inspector_tab = 2;
    }
    pub(crate) fn open_physics(&mut self) {
        self.inspector = true;
        self.debug = true;
        self.inspector_tab = 3;
        self.debug_tab = 3;
    }
    pub(crate) fn set_overlay(&mut self, enabled: bool) {
        self.skeleton = enabled;
        if enabled {
            self.inspector_tab = 2;
            self.debug_tab = 2;
            self.debug = true;
            self.material_tab = 3;
        }
        self.joint_labels = enabled;
    }
}
impl Default for Panels {
    fn default() -> Self {
        Self {
            inspector: true,
            debug: false,
            console: false,
            finder: false,
            find_focus: false,
            query: String::new(),
            material_tab: 0,
            filter: String::new(),
            errors_only: false,
            skeleton: false,
            body_reference_toggle: false,
            attachment_overlay: false,
            joint_labels: false,

            auto_scroll: true,
            zone_filter: String::new(),
            zone_probes: false,
            inspector_tab: 0,
            debug_tab: 0,
        }
    }
}
#[derive(Clone, Copy, Default)]
pub(crate) struct Timings {
    pub sim_ms: f64,
    pub visual_ms: f64,
    pub submit_ms: f64,
    pub read_ms: f64,
    pub transfer_ms: f64,
    pub gpu_ms: Option<f64>,
    pub gpu_sample_frame: Option<u32>,
    pub gpu_sample_scene: Option<u64>,
    pub query_ms: f64,
}

pub(crate) fn configure(ctx: &egui::Context) {
    let mut style = (*ctx.style_of(egui::Theme::Dark)).clone();
    style.visuals = egui::Visuals::dark();
    style.visuals.override_text_color = Some(TEXT);
    style.visuals.panel_fill = PANEL;
    style.visuals.window_fill = PANEL;
    style.visuals.extreme_bg_color = CANVAS;
    style.visuals.faint_bg_color = Color32::from_rgb(38, 44, 47);
    style.visuals.selection.bg_fill = Color32::from_rgb(73, 65, 53);
    style.visuals.selection.stroke = Stroke::new(1.0, ACCENT);
    style.visuals.widgets.inactive.bg_fill = Color32::from_rgb(49, 55, 59);
    style.visuals.widgets.inactive.weak_bg_fill = Color32::from_rgb(49, 55, 59);
    style.visuals.widgets.inactive.bg_stroke = Stroke::new(1., LINE);
    style.visuals.widgets.hovered.bg_fill = Color32::from_rgb(63, 70, 75);
    style.visuals.widgets.hovered.weak_bg_fill = Color32::from_rgb(63, 70, 75);
    style.visuals.widgets.active.bg_fill = Color32::from_rgb(83, 72, 57);
    style.visuals.widgets.active.weak_bg_fill = Color32::from_rgb(83, 72, 57);
    style.visuals.widgets.noninteractive.bg_stroke = Stroke::new(1., LINE);
    for w in [
        &mut style.visuals.widgets.inactive,
        &mut style.visuals.widgets.active,
        &mut style.visuals.widgets.hovered,
        &mut style.visuals.widgets.open,
    ] {
        w.corner_radius = egui::CornerRadius::same(3);
    }
    style.spacing.item_spacing = egui::vec2(7., 6.);
    style.spacing.button_padding = egui::vec2(7., 4.);
    style.spacing.interact_size.y = 24.;
    for (kind, font) in &mut style.text_styles {
        font.size = match kind {
            egui::TextStyle::Heading => 19.,
            egui::TextStyle::Small => 11.5,
            _ => 13.5,
        };
    }
    ctx.set_theme(egui::Theme::Dark);
    ctx.set_style_of(egui::Theme::Dark, style);
}
pub(crate) fn percentile(values: &VecDeque<f64>, q: f64) -> f64 {
    let mut sorted: Vec<_> = values.iter().copied().filter(|v| v.is_finite()).collect();
    sorted.sort_by(f64::total_cmp);
    if sorted.is_empty() {
        0.
    } else {
        sorted[((sorted.len() as f64 * q.clamp(0., 1.)).ceil() as usize).saturating_sub(1)]
    }
}
fn muted(ui: &mut egui::Ui, text: impl Into<String>) {
    ui.label(RichText::new(text.into()).small().color(MUTED));
}
fn heading(ui: &mut egui::Ui, text: &str) {
    ui.label(RichText::new(text).size(16.).strong());
}
fn metric(ui: &mut egui::Ui, label: &str, value: impl Into<String>) {
    ui.label(RichText::new(label).color(MUTED));
    ui.label(RichText::new(value.into()).monospace());
    ui.end_row();
}
fn prop(
    ui: &mut egui::Ui,
    field: Field,
    x: &mut f64,
    range: std::ops::RangeInclusive<f64>,
    default: f64,
    unit: &str,
) {
    ui.horizontal(|ui| {
        ui.label(field.title());
        hint(ui, field, *x, default);
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if ui
                .add_enabled(
                    (*x - default).abs() > 1e-8,
                    egui::Button::new("Reset").frame(false),
                )
                .on_hover_text("Restore the selected zone default")
                .clicked()
            {
                *x = default;
            }
        });
    });
    ui.scope(|ui| {
        ui.spacing_mut().slider_width = (ui.available_width() - 98.).clamp(60., 167.);
        if field == Field::Travel {
            let mut mm = *x * 1000.;
            if ui
                .add(
                    egui::Slider::new(&mut mm, *range.start() * 1000.0..=*range.end() * 1000.0)
                        .suffix(" mm")
                        .max_decimals(2),
                )
                .changed()
            {
                *x = mm * 0.001;
            }
        } else {
            ui.add(egui::Slider::new(x, range).suffix(unit).max_decimals(3));
        }
    });
}
fn vec_len(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}
fn clip_log_match((error, line): &(bool, String), errors: bool, query: &str) -> bool {
    (!errors || *error) && line.to_lowercase().contains(query)
}
fn artifact_path(stem: &str, ext: &str) -> std::io::Result<PathBuf> {
    let path = PathBuf::from("artifacts/editor");
    std::fs::create_dir_all(&path)?;
    let stamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis();
    Ok(path.join(format!("{stem}-{stamp}.{ext}")))
}
impl Editor {
    pub(crate) fn activate_retarget(&mut self) {
        self.clear_body_reference();
        if !self.scene.retarget {
            self.scene.retarget = true;
            self.log(false, "Local LocalAsset: solver retarget enabled".into());
        }
    }
    pub(super) fn switch_asset(&mut self, asset: Asset) {
        self.cancel_lab();
        if asset == self.scene.asset {
            return;
        }
        self.clear_body_reference();
        let p = Scene::params_for_asset(asset, self.scene.p.clone());
        let route_enabled = asset.is_local()
            && if self.scene.asset.is_local() {
                self.scene.walk_route.enabled()
            } else {
                !self.ux_smoke && !self.camera_smoke
            };
        match Scene::new(asset, p, asset == Asset::Cc0).and_then(|mut s| {
            s.set_walk_route(route_enabled)?;
            Ok(s)
        }) {
            Ok(s) => {
                self.release_fabric_grip();
                self.cloth_ui.reset_episode();
                self.cloth_ui.pull_armed = false;
                self.rig_ui.source_overlay = false;
                self.scene = s;
                self.viewport_sizing.invalidate();
                self.camera.follow_actor = false;
                self.scene_generation += 1;
                self.timings.gpu_ms = None;
                self.timings.gpu_sample_frame = None;
                self.timings.gpu_sample_scene = None;
                self.tool_ui = Default::default();
                self.squat_targets = false;
                self.squat_show_rig = false;
                self.body_editor.reset_binding(
                    self.scene.asset,
                    &self.scene.bound_profile_id,
                    self.scene.body_shape(),
                );
                self.panels.body_reference_toggle = false;
                self.running = self.scene.retarget;
                self.restart_playback_clock();
                self.acceleration = [0.; 3];
                self.asset_error = None;
                self.samples_ms.clear();
                self.render_options = Default::default();
                self.reset_camera();
                self.log(false, format!("Opened {}", asset.label()));
            }
            Err(e) => {
                self.asset_error = Some(e.to_string());
                self.log(
                    true,
                    format!("Asset unavailable; kept {}: {e}", self.scene.asset.label()),
                );
            }
        }
    }
    fn source_pose(&mut self) {
        self.cancel_lab();
        if self.scene.asset.is_local() {
            self.release_fabric_grip();
            self.cloth_ui.reset_episode();
            self.scene.source_pose();
            self.set_playback_running(false);
            self.discard_clock_carry();
            self.log(false, "Selected asset source pose restored".into());
        }
    }
    pub(super) fn toggle_play(&mut self) {
        if !self.scene.retarget {
            self.activate_retarget();
            self.set_playback_running(false);
        }
        self.set_playback_running(!self.running);
    }
    pub(super) fn single_step(&mut self) {
        self.cloth_ui.stop();
        self.activate_retarget();
        self.set_playback_running(false);
        self.discard_clock_carry();
        let r = self.advance_tick();
        self.handle(r, "Single fixed step");
    }
    fn hair_motion_controls(&mut self, ui: &mut egui::Ui) {
        let mut enabled = self.scene.hair_dynamics_enabled();
        ui.horizontal(|ui| {
            ui.selectable_value(&mut enabled, false, "Rigid");
            ui.selectable_value(&mut enabled, true, "Dynamic guides");
        });
        if enabled != self.scene.hair_dynamics_enabled() {
            let r = self.scene.set_hair_dynamics(enabled);
            self.handle(r, "Hair mode changed");
        }
        if enabled {
            if ui.button("Reset guide history").clicked() {
                let r = self
                    .scene
                    .set_hair_dynamics(false)
                    .and_then(|_| self.scene.set_hair_dynamics(true));
                self.handle(r, "Hair guide history reset");
            }
            if let Some(m) = self.scene.hair_motion_info() {
                let mm = |k: &str| {
                    m[k].as_f64()
                        .map_or("n/a".into(), |v| format!("{:.2} mm", v * 1000.))
                };
                ui.small(format!(
                    "{} guides / {} particles · {} Hz · {} steps",
                    m["physics_guides"],
                    m["simulated_particles"],
                    m["steps_per_second"],
                    m["steps"]
                ));
                ui.small(format!(
                    "Tip lag max / RMS: {} / {}",
                    mm("max_tip_lag_m"),
                    mm("rms_tip_lag_m")
                ));
                ui.small(format!(
                    "Length error {} · root error {}",
                    mm("max_segment_length_error_m"),
                    mm("max_root_error_m")
                ));
                ui.small(format!(
                    "Head penetration {} · projections {}",
                    mm("max_collision_penetration_m"),
                    m["collision_projections_last_step"]
                ));
                ui.small(format!(
                    "History discontinuities: {}",
                    m["discontinuity_resets"]
                ));
                ui.small("Head ellipsoid only. No strand self-collision, neck/shoulder collision or fully resolved strand mechanics.");
            }
            if !self.scene.retarget {
                ui.small("Source pose static. Play or single-step to run guide chains.");
            }
        } else {
            ui.small("Rigid default: groom follows head without independent motion.");
        }
    }
    pub(super) fn reset_camera(&mut self) {
        self.scene.head_view = false;
        let h = self.scene.rig().anatomy().body.height_m as f32;
        let pelvis = self.scene.rig().joints()[0];
        let center = self.scene.world_point([pelvis[0], h * 0.49, pelvis[2]]);
        self.camera.home(h, center);
    }
    pub(super) fn frame_target(&mut self) {
        if self.camera.focus_label == "Contact point" {
            if let Some(v) = self
                .contact_info()
                .and_then(|v| v["world_position"].as_array().cloned())
                .filter(|v| v.len() == 3)
            {
                self.camera.selected =
                    Some(std::array::from_fn(|i| v[i].as_f64().unwrap_or(0.) as f32));
            }
        }
        if !self.camera.frame_selection() {
            let h = self.scene.rig().anatomy().body.height_m as f32;
            let pelvis = self.scene.rig().joints()[0];
            self.scene.head_view = false;
            self.camera
                .frame_body(h, self.scene.world_point([pelvis[0], h * 0.49, pelvis[2]]));
        }
    }
    pub(crate) fn sync_camera_mode(&mut self) {
        if self.scene.head_view != self.camera.head_mode {
            if self.scene.head_view {
                let head = self.scene.world_point(self.scene.rig().joints()[4]);
                self.camera.begin_portrait(head);
            } else if !self.camera.end_portrait() {
                let h = self.scene.rig().anatomy().body.height_m as f32;
                let pelvis = self.scene.rig().joints()[0];
                self.camera
                    .frame_body(h, self.scene.world_point([pelvis[0], h * 0.49, pelvis[2]]));
            }
        }
    }
    fn acceleration(&mut self, a: [f64; 3]) {
        match self.scene.rig_mut().set_base_acceleration_m_s2(a) {
            Ok(()) => {
                self.acceleration = a;
                self.scene.p.external_accel_m_s2 = a;
            }
            Err(e) => self.log(true, e.to_string()),
        }
    }
    pub(crate) fn capture_ui(&mut self, ctx: &egui::Context, path: PathBuf) {
        let reports = self.capture_reports.clone();
        let receipt = self.capture_receipt.clone();
        receipt.begin(&path);
        let repaint = ctx.clone();
        ctx.request_screenshot(move |image| {
            let rgba = image.pixels().iter().flat_map(|p| p.to_array()).collect();
            let screenshot = rabbit_render::RgbaImage {
                width: image.resolution()[0] as u32,
                height: image.resolution()[1] as u32,
                rgba,
            };
            let result = crate::capture::save_screenshot(&screenshot, &path);
            receipt.finish(&path, &result);
            if let Ok(mut messages) = reports.lock() {
                messages.push(match result {
                    Ok(()) => (false, format!("Saved screenshot: {}", path.display())),
                    Err(e) => (true, e),
                });
            }
            repaint.request_repaint();
        });
    }
    pub(super) fn request_user_capture(&mut self, ctx: &egui::Context) {
        match artifact_path("workspace", "png") {
            Ok(p) => self.capture_ui(ctx, p),
            Err(e) => self.log(true, format!("Cannot create capture folder: {e}")),
        }
    }
    pub(super) fn export_metrics(&mut self) {
        let gpu = self
            .timings
            .gpu_ms
            .map_or("null".into(), |v| format!("{v:.6}"));
        let json = format!(
            "{{\n\"scene\":{},\n\"parameters\":{},\n\"adapter\":{},\n\"editor\":{{\"fps_ewma\":{:.4},\"p50_ms\":{:.4},\"p95_ms\":{:.4},\"sim_ms\":{:.4},\"visual_ms\":{:.4},\"submit_ms\":{:.4},\"readback_ms\":{:.4},\"texture_update_ms\":{:.4},\"gpu_sample_ms\":{},\"physical_scanout_verified\":false}}\n}}",
            self.scene.info(),
            self.scene.p.json(),
            self.scene.adapter(),
            self.fps,
            percentile(&self.samples_ms, 0.5),
            self.p95(),
            self.timings.sim_ms,
            self.timings.visual_ms,
            self.timings.submit_ms,
            self.timings.read_ms,
            self.timings.transfer_ms,
            gpu
        );
        let result = artifact_path("metrics", "json").and_then(|p| {
            let mut value: serde_json::Value = serde_json::from_str(&json)?;
            value["editor"]["frame_profile"] = self.profile.export();
            value["editor"]["clock"] = self.clock_json();
            value["editor"]["gpu_sample_frame"] = serde_json::json!(self.timings.gpu_sample_frame);
            value["editor"]["gpu_sample_scene"] = serde_json::json!(self.timings.gpu_sample_scene);
            std::fs::write(&p, serde_json::to_string_pretty(&value)?)?;
            Ok(p)
        });
        match result {
            Ok(p) => self.log(false, format!("Exported: {}", p.display())),
            Err(e) => self.log(true, format!("Export failed: {e}")),
        }
    }
    fn visible_logs(&self) -> String {
        let query = self.panels.filter.to_lowercase();
        self.logs
            .iter()
            .filter(|l| clip_log_match(l, self.panels.errors_only, &query))
            .map(|(e, l)| format!("{} | {l}", if *e { "ERROR" } else { "INFO" }))
            .collect::<Vec<_>>()
            .join("\n")
    }
    fn key_actions(&mut self, ctx: &egui::Context) {
        if ctx.input_mut(|i| i.consume_key(egui::Modifiers::COMMAND, egui::Key::K)) {
            self.open_finder();
            return;
        }
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.camera.fly = false;
            self.tool_ui.picking = false;
        }
        if self.panels.finder || ctx.egui_wants_keyboard_input() {
            return;
        }
        let in_view = ctx.input(|i| i.pointer.hover_pos()).is_some_and(|pos| {
            self.camera
                .nav_rects
                .iter()
                .flatten()
                .any(|r| r.contains(pos))
        });
        let navigating = self.camera.fly && self.camera.nav_focus && in_view;
        if navigating {
            self.camera.navigate(ctx, ctx.input(|i| i.stable_dt));
        }
        let (play, step, reset, focus, debug, capture) = ctx.input(|i| {
            (
                i.key_pressed(egui::Key::Space),
                i.key_pressed(egui::Key::Period),
                i.key_pressed(egui::Key::R),
                i.key_pressed(egui::Key::F),
                i.key_pressed(egui::Key::D) && !navigating,
                i.key_pressed(egui::Key::F12),
            )
        });
        if play {
            self.toggle_play();
        }
        if step {
            self.single_step();
        }
        if reset {
            self.reset(self.scene.p.clone());
        }
        if focus {
            self.frame_target();
        }
        if ctx.input(|i| i.key_pressed(egui::Key::Home)) {
            self.reset_camera();
        }
        if debug {
            self.panels.debug = !self.panels.debug;
        }
        if capture {
            self.request_user_capture(ctx);
        }
    }
    fn inspector(&mut self, ui: &mut egui::Ui) {
        ui.add_space(8.);
        let name = match self.panels.inspector_tab {
            0 => "Scene",
            1 => "Tissue solver",
            2 => "Materials & view",
            4 => "Body Editor",
            5 => "Contact instruments",
            6 => "Source rig & IK",
            7 => "Cloth",
            _ => "Experiments",
        };
        heading(ui, name);
        ui.add_space(5.);
        if matches!(self.panels.inspector_tab, 6 | 7) && self.lab.active() {
            ui.colored_label(
                WARN,
                "Finish the active experiment before editing rig or cloth.",
            );
            return;
        }
        if self.panels.inspector_tab == 6 {
            self.rig_inspector(ui);
            return;
        }
        if self.panels.inspector_tab == 7 {
            self.cloth_inspector(ui);
            return;
        }
        if self.panels.inspector_tab == 5 {
            self.tool_inspector(ui);
            return;
        }
        if self.panels.inspector_tab == 4 {
            self.body_inspector(ui);
            return;
        }
        if self.panels.inspector_tab == 0 {
            ui.label("Model");
            let mut asset = self.scene.asset;
            egui::ComboBox::from_id_salt("asset-selector")
                .selected_text(asset.label())
                .show_ui(ui, |ui| {
                    for a in [
                        Asset::LocalSample,
                        Asset::LegacyModel,
                        Asset::LegacyModelNeutral,
                        Asset::Cc0,
                        Asset::Anatomy,
                    ] {
                        crate::ux_smoke::tag(
                            ui.selectable_value(&mut asset, a, a.label()),
                            a.label(),
                        );
                    }
                })
                .response
                .pipe_tag("asset selection");
            if asset != self.scene.asset {
                self.switch_asset(asset);
            }
            if let Some(error) = &self.asset_error {
                ui.label(
                    RichText::new(format!("Local asset unavailable: {error}"))
                        .color(ERROR)
                        .small(),
                );
            }
            let profile = self.scene.rig().anatomy();
            if profile.id != self.scene.bound_profile_id {
                ui.colored_label(ERROR, "Retarget profile mismatch");
            }
            egui::CollapsingHeader::new("Binding details").show(ui, |ui| {
                muted(
                    ui,
                    format!("Entity 0001 · {} · v{}", profile.id, profile.schema_version),
                );
                muted(
                    ui,
                    if self.scene.retarget {
                        "Solver retarget active"
                    } else {
                        "Original source pose"
                    },
                );
            });
            ui.horizontal_wrapped(|ui| {
                if ui.button("Rig & IK…").clicked() {
                    self.panels.inspector_tab = 6;
                }
                if ui.button("Cloth…").clicked() {
                    self.panels.inspector_tab = 7;
                }
            });
            ui.separator();
        }
        if self.panels.inspector_tab == 3 {
            self.lab_controls(ui);
            return;
        }
        if self.lab.active() && self.panels.inspector_tab != 2 {
            ui.label(
                RichText::new(
                    "Physics experiment active. Use Lab controls to preserve reproducibility.",
                )
                .color(WARN),
            );
            return;
        }
        if self.panels.inspector_tab == 0 {
            egui::CollapsingHeader::new("Motion & simulation")
                .default_open(true)
                .show(ui, |ui| {
                    if self.scene.asset.is_local() {
                        ui.horizontal_wrapped(|ui| {
                            if ui
                                .selectable_label(!self.scene.retarget, "Source pose")
                                .clicked()
                                && self.scene.retarget
                            {
                                self.source_pose();
                            }
                            if ui
                                .selectable_label(self.scene.retarget, "Retarget")
                                .clicked()
                            {
                                self.activate_retarget();
                                self.set_playback_running(true);
                            }
                        });
                        muted(
                            ui,
                            if self.scene.retarget {
                                "Playback drives the bound mesh."
                            } else {
                                "Source pose is static. Play starts the solver."
                            },
                        );
                    }
                    ui.label("Motion");
                    ui.horizontal_wrapped(|ui| {
                        for (m, label) in [
                            (BodyMotion::Stand, "Stand"),
                            (BodyMotion::Walk, "Walk"),
                            (BodyMotion::Jump, "Jump"),
                            (BodyMotion::BarbellSquat,"Squat"),
                        ] {
                            let available=self.motion_support(m);
                            let mut response=ui.add_enabled_ui(available.is_ok(),|ui|
                                ui.selectable_label(self.scene.retarget&&self.scene.p.motion==m,label)
                            ).inner;
                            if let Err(reason)=available {
                                response=response.on_disabled_hover_text(reason);
                            } else if m==BodyMotion::BarbellSquat {
                                response=response.on_hover_text("Barbell squat · actual planted foot and virtual grip IK; fixed 4 s cycle.");
                            }
                            if crate::ux_smoke::tag(response,label).clicked(){
                                if let Err(e)=self.choose_motion(m,label){self.log(true,format!("Motion unavailable: {e}"));}
                            }
                        }
                    });
                    if self.scene.p.motion!=BodyMotion::BarbellSquat {
                        if let Err(reason)=self.motion_support(BodyMotion::BarbellSquat) {
                            ui.weak(reason);
                        }
                    }
                    ui.add(egui::Slider::new(&mut self.speed, 0.25..=2.).text("Speed ×"))
                        .on_hover_text(
                            "Simulation time relative to real time; budget-limited catch-up",
                        );
                    ui.add_space(4.);
                    if self.scene.p.motion==BodyMotion::Walk{
                        self.world_walk_controls(ui);
                        let old=self.scene.rig().walk_frequency_hz();let mut hz=old;
                        ui.horizontal(|ui|{
                            ui.label("Walk cadence");
                            ui.add(egui::Button::new("?").frame_when_inactive(false)).on_hover_ui(|ui|{
                                ui.set_max_width(235.);ui.strong("Gait cadence");
                                ui.label("Stride cycles per second. One cycle contains two steps. 0.9 Hz = 108 steps/min; 1.1 Hz = 132 steps/min. Actual local solver gait timing; Roam estimates world speed from support motion, not a direct tissue gain.");
                            });
                            ui.weak(format!("{:.0} steps/min",hz*120.));
                        });
                        ui.horizontal(|ui|{
                            crate::ux_smoke::tag(ui.add(egui::Slider::new(&mut hz,0.5..=1.8).suffix(" Hz").max_decimals(2)),"cadence slider");
                            if crate::ux_smoke::tag(ui.add_enabled((hz-0.9).abs()>1e-8,egui::Button::new("Reset").frame(false)),"cadence reset").clicked(){hz=0.9;}
                        });
                        if hz!=old{let result=self.scene.rig_mut().set_walk_frequency_hz(hz);if let Err(e)=result{self.log(true,e.to_string());}}
                    }
                    self.squat_controls(ui);
                    ui.label("Support");
                    let mut eq = self.scene.p.equipment;
                    ui.horizontal(|ui| {
                        ui.selectable_value(&mut eq, BodyEquipment::Baseline, "Baseline");
                        ui.selectable_value(&mut eq, BodyEquipment::Cloth, "Cloth");
                    });
                    if eq != self.scene.p.equipment {
                        let r = self.scene.set_equipment(eq);
                        self.handle(r, "Support changed");
                    }
                });
            ui.separator();
            egui::CollapsingHeader::new("External acceleration")
                .default_open(false)
                .show(ui, |ui| {
                    muted(ui, "Actor-local driver · m/s²");
                    let mut a = self.acceleration;
                    for (i, label) in ["X · lateral", "Y · up", "Z · forward"].iter().enumerate()
                    {
                        ui.add(egui::Slider::new(&mut a[i], -25.0..=25.0).text(*label));
                    }
                    ui.horizontal_wrapped(|ui| {
                        if ui.button("Reset vector").clicked() {
                            a = [0.; 3];
                        }
                        muted(ui, format!("Magnitude {:.2}", vec_len(a)));
                    });
                    if a != self.acceleration {
                        self.acceleration(a);
                    }
                });
            self.quick_tools(ui);
        }
        if self.panels.inspector_tab == 1 {
            egui::CollapsingHeader::new("Soft tissue solver")
                .default_open(true)
                .show(ui, |ui| {
                    egui::ComboBox::from_id_salt("zone")
                        .selected_text(format!("{:?}", self.zone))
                        .width(ui.available_width() - 12.)
                        .show_ui(ui, |ui| {
                            for z in TISSUE_ZONES {
                                ui.selectable_value(&mut self.zone, z, format!("{z:?}"));
                            }
                        });
                    let old = self.scene.rig().tissue_parameters(self.zone);
                    let mut p = old;
                    let shape = self.scene.body_shape();
                    let d = crate::physics_lab::scaled_default(
                        self.scene.rig().anatomy().zone(self.zone).params,
                        self.zone,
                        f64::from(shape.chest_scale).clamp(0.94, 1.06),
                        f64::from(shape.glute_scale).clamp(0.94, 1.06),
                    );
                    prop(
                        ui,
                        Field::Frequency,
                        &mut p.frequency_hz,
                        2.0..=8.5_f64.max(d.frequency_hz).max(old.frequency_hz),
                        d.frequency_hz,
                        " Hz",
                    );
                    prop(
                        ui,
                        Field::Damping,
                        &mut p.damping_ratio,
                        0.25..=0.95,
                        d.damping_ratio,
                        "",
                    );
                    prop(
                        ui,
                        Field::Travel,
                        &mut p.max_displacement_m,
                        0.001
                            ..=0.03_f64
                                .max(d.max_displacement_m)
                                .max(old.max_displacement_m),
                        d.max_displacement_m,
                        " m",
                    );
                    egui::CollapsingHeader::new("Mass and support").show(ui, |ui| {
                        ui.add(
                            egui::Slider::new(&mut p.effective_mass_kg, 0.1..=5.)
                                .text("Mass")
                                .suffix(" kg"),
                        );
                        ui.add(
                            egui::Slider::new(&mut p.support_sensitivity, 0.0..=1.)
                                .text("Support response"),
                        );
                    });
                    if ui.button("Reset selected zone").clicked() {
                        p = d;
                    }
                    if p != old {
                        if let Err(e) = self.scene.rig_mut().set_tissue_parameters(self.zone, p) {
                            self.log(true, e.to_string());
                        }
                    }
                });
            ui.separator();
            self.pose_corrective_controls(ui);
        }
        if self.panels.inspector_tab == 2 {
            ui.horizontal_wrapped(|ui| {
                for (i, label) in ["Surface", "Water", "Hair", "Camera"].iter().enumerate() {
                    if crate::workbench::nav(ui, self.panels.material_tab == i as u8, label)
                        .clicked()
                    {
                        self.panels.material_tab = i as u8;
                    }
                }
            });
            ui.separator();
            ui.add_space(4.);
            let tab = self.panels.material_tab;
            if tab == 3 {
                ui.label("Level of detail");
                let mut d = self.scene.p.detail;
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut d, Detail::Close, "Close");
                    crate::ux_smoke::tag(
                        ui.selectable_value(&mut d, Detail::Far, "Far"),
                        "far LOD",
                    );
                });
                if d != self.scene.p.detail {
                    self.reset(FullParams {
                        detail: d,
                        ..self.scene.p.clone()
                    });
                }
            }
            if tab == 0 {
                ui.label("Studio lighting");
                ui.checkbox(&mut self.render_options.display.studio_ibl,"HDR studio reflections")
                    .on_hover_text("Use the studio light field for color, reflections and eye catchlights. Off compares the legacy lighting.");
                ui.add(
                    egui::Slider::new(&mut self.render_options.display.exposure_ev, -3.0..=3.0)
                        .text("Exposure (EV)"),
                )
                .on_hover_text(
                    "+1 EV doubles sensor exposure. Diagnostic channels stay unchanged.",
                );
                ui.horizontal_wrapped(|ui| {
                    for l in [StudioLight::Neutral, StudioLight::Side, StudioLight::Rim] {
                        ui.selectable_value(&mut self.render_options.studio, l, format!("{l:?}"));
                    }
                });
            }
            if tab == 1 {
                ui.horizontal(|ui| {
                    ui.label("Water load");
                    hint(ui, Field::Water, self.render_options.wet.load.into(), 0.);
                });
                crate::ux_smoke::tag(
                    ui.add(egui::Slider::new(
                        &mut self.render_options.wet.load,
                        0.0..=1.,
                    )),
                    "water slider",
                );
                ui.add(
                    egui::Slider::new(&mut self.render_options.wet.absorbency, 0.0..=1.)
                        .text("Cloth uptake"),
                );
                ui.add(
                    egui::Slider::new(&mut self.render_options.wet.film_roughness, 0.04..=0.6)
                        .text("Film roughness"),
                );
                ui.horizontal(|ui| {
                    ui.label("Drying half-life");
                    hint(
                        ui,
                        Field::Drying,
                        self.render_options.wet.half_life_s.into(),
                        0.,
                    );
                });
                ui.add(
                    egui::Slider::new(&mut self.render_options.wet.half_life_s, 0.0..=120.)
                        .suffix(" s"),
                );
                ui.add(
                    egui::Slider::new(&mut self.render_options.wet.spot[3], 0.0..=0.35)
                        .text("Local spill radius (m)"),
                )
                .on_hover_text("0 = global supply. Otherwise use a bind-space brush.");
                if self.render_options.wet.spot[3] > 0. {
                    ui.horizontal(|ui| {
                        for (i, key) in ["X", "Y", "Z"].iter().enumerate() {
                            ui.add(
                                egui::DragValue::new(&mut self.render_options.wet.spot[i])
                                    .speed(0.005)
                                    .prefix(*key)
                                    .range(-5.0..=5.0),
                            );
                        }
                    });
                }
                if ui.button("Restart wet clock").clicked() {
                    self.render_options.wet.elapsed_s = 0.;
                }
                ui.small("Procedural water, not contact transfer. WetField: red = film, green = uptake, blue = bead height.");
            }
            if tab == 0 {
                ui.checkbox(&mut self.render_options.micro_normal, "Micro normals");
                self.regional_skin_controls(ui);
                ui.checkbox(&mut self.render_options.shadows, "Key shadow map");
                ui.add_enabled(
                    !matches!(self.scene.asset, Asset::Anatomy | Asset::LegacyModelNeutral),
                    egui::Checkbox::new(&mut self.scene.p.skin_diffusion, "Skin diffusion"),
                );
                self.body_scattering_control(ui);
                self.directional_fabric_control(ui);
                let mut diagnostic = self.scene.p.diagnostic;
                if ui.add_enabled(self.scene.asset==Asset::Cc0,egui::Checkbox::new(&mut diagnostic,"CC0 tissue heatmap")).on_hover_text("For LocalAsset or the anatomical envelope use the viewport mode selector: Tissue transfer. Choose Lit for regular shading.").changed() {
                        let r = self.scene.toggle_diagnostic();
                        self.handle(r, "Tissue diagnostic changed");
                    }
            }
            if tab == 2 {
                if !self.scene.asset.is_local() {
                    muted(
                        ui,
                        "Guide groom is available on LocalSample, Local LocalAsset or its neutral proxy.",
                    );
                }
                if self.scene.asset.is_local() {
                    let mut hair = self.scene.hair_enabled();
                    if crate::ux_smoke::tag(
                        ui.checkbox(&mut hair, "Procedural groom (optional)"),
                        "groom toggle",
                    )
                    .changed()
                    {
                        let r = self.scene.set_hair(hair);
                        self.handle(r, "Procedural groom changed");
                        if !hair && self.render_options.channel == MaterialChannel::HairTangent {
                            self.render_options.channel = MaterialChannel::Lit;
                        }
                    }
                    if let Some(stats) = self.scene.hair_stats() {
                        ui.small(format!(
                            "{:?} LOD · {} actual guides / {} ribbons / {} tris",
                            self.scene.p.detail,
                            stats["actual_scalp_guides"],
                            stats["ribbons"],
                            stats["render_triangles"]
                        ));
                        ui.small("Authored guide ribbons; not source model hair.");
                    }
                }
                if matches!(self.scene.asset, Asset::LegacyModel | Asset::LocalSample)
                    && self.scene.hair_enabled()
                {
                    self.hair_motion_controls(ui);
                }
            }
            if tab == 3 {
                if self.scene.asset.is_local() {
                    ui.checkbox(&mut self.scene.head_view, "Head framing");
                }
                ui.add_enabled(
                    self.scene.retarget,
                    egui::Checkbox::new(&mut self.panels.skeleton, "Canonical joints"),
                )
                .on_hover_text("Overlay of actual solver joint positions; not mesh skinning bones");
                ui.add_enabled(
                    self.scene.retarget,
                    egui::Checkbox::new(&mut self.panels.zone_probes, "Zone anchor probes"),
                )
                .on_hover_text("Click a real projected solver anchor to inspect the zone");
                ui.add_enabled(
                    self.scene.actor().and_then(|a| a.source_joints()).is_some(),
                    egui::Checkbox::new(&mut self.rig_ui.source_overlay, "Imported bones"),
                );
                if (self.panels.skeleton && self.scene.retarget) || self.rig_ui.source_overlay {
                    ui.checkbox(&mut self.panels.joint_labels, "Joint labels");
                }
                self.camera.inspector(ui);
                if ui
                    .button("Frame model")
                    .on_hover_text("F — frame selected point or model")
                    .clicked()
                {
                    self.reset_camera();
                }
            }
        }
    }
    fn console(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            heading(ui, "Console");
            muted(ui, format!("{} entries", self.logs.len()));
            ui.text_edit_singleline(&mut self.panels.filter)
                .on_hover_text("Filter message text");
            ui.checkbox(&mut self.panels.errors_only, "Errors only");
            ui.checkbox(&mut self.panels.auto_scroll, "Follow");
            if ui
                .button("Copy")
                .on_hover_text("Copy visible log lines")
                .clicked()
            {
                ui.ctx().copy_text(self.visible_logs());
            }
            if ui.button("Clear").clicked() {
                self.logs.clear();
            }
            if ui.button("Export").clicked() {
                let content = self.visible_logs();
                match artifact_path("console", "txt").and_then(|p| {
                    std::fs::write(&p, content)?;
                    Ok(p)
                }) {
                    Ok(p) => self.log(false, format!("Saved {}", p.display())),
                    Err(e) => self.log(true, e.to_string()),
                }
            }
        });
        ui.separator();
        let query = self.panels.filter.to_lowercase();
        egui::ScrollArea::vertical()
            .stick_to_bottom(self.panels.auto_scroll)
            .show(ui, |ui| {
                let mut count = 0;
                for (error, line) in self
                    .logs
                    .iter()
                    .filter(|v| clip_log_match(v, self.panels.errors_only, &query))
                {
                    count += 1;
                    ui.horizontal_wrapped(|ui| {
                        ui.label(
                            RichText::new(if *error { "ERROR" } else { "INFO" })
                                .small()
                                .strong()
                                .color(if *error { ERROR } else { ACCENT }),
                        );
                        ui.label(RichText::new(line).monospace().size(11.5));
                    });
                }
                if count == 0 {
                    muted(
                        ui,
                        "No matching log messages. Change the filter or run the simulation.",
                    );
                }
            });
    }
    fn diagnostics(&mut self, ui: &mut egui::Ui) {
        heading(ui, "Diagnostics");
        muted(
            ui,
            if self.scene.retarget {
                "Live telemetry · latest completed frame"
            } else {
                "Source pose · solver values frozen"
            },
        );
        let stats = self.scene.info();
        let m = self.scene.rig().body_metrics();
        ui.label(
            RichText::new(format!(
                "{} verts · {} tris",
                stats["render_vertices"], stats["render_triangles"]
            ))
            .small()
            .monospace(),
        );
        muted(
            ui,
            format!(
                "Tissue {:.2} mm · t {:.2} s",
                m.max_tissue_displacement_m * 1000.,
                m.time_s
            ),
        );
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            ui.selectable_value(&mut self.panels.debug_tab, 0, "Performance");
            ui.selectable_value(&mut self.panels.debug_tab, 1, "Body");
            ui.selectable_value(&mut self.panels.debug_tab, 2, "Tissue");
            ui.selectable_value(&mut self.panels.debug_tab, 3, "Lab");
        });
        ui.separator();
        if self.panels.debug_tab == 3 {
            self.lab_results(ui);
            return;
        }
        if self.panels.debug_tab == 0 {
            egui::CollapsingHeader::new("Frame timing")
                .default_open(true)
                .show(ui, |ui| {
                    plot(ui, &self.samples_ms);
                    muted(ui, "UI interval · 50 ms budget line · last 240 frames");
                    egui::Grid::new("timing")
                        .num_columns(2)
                        .striped(true)
                        .show(ui, |ui| {
                            metric(
                                ui,
                                "p50 / p95",
                                format!(
                                    "{:.2} / {:.2} ms",
                                    percentile(&self.samples_ms, 0.5),
                                    self.p95()
                                ),
                            );
                            metric(ui, "Simulation", format!("{:.2} ms", self.timings.sim_ms));
                            metric(
                                ui,
                                "Mesh update",
                                format!("{:.2} ms", self.timings.visual_ms),
                            );
                            metric(
                                ui,
                                "CPU submit",
                                format!("{:.2} ms", self.timings.submit_ms),
                            );
                            metric(
                                ui,
                                "GPU readback/wait",
                                format!("{:.2} ms", self.timings.read_ms),
                            );
                            metric(
                                ui,
                                "Texture staging",
                                format!("{:.2} ms", self.timings.transfer_ms),
                            );
                            metric(
                                ui,
                                "GPU passes (sample)",
                                self.timings.gpu_ms.map_or("Unavailable".into(), |v| {
                                    format!(
                                        "{v:.3} ms · #{}",
                                        self.timings.gpu_sample_frame.unwrap_or(0)
                                    )
                                }),
                            );
                            if self.compare {
                                metric(ui, "Comparison pass", format!("{:.2} ms", self.compare_ms));
                            }
                            metric(ui, "Editor work", format!("{:.2} ms", self.work_ms));
                            metric(ui,"Primary draws / captures",format!("{} / {}",self.primary_counts.draws,self.primary_counts.captures));
                            metric(ui,"Primary cache hits",self.primary_counts.cache_hits.to_string());
                        });
                    muted(
                        ui,
                        "GPU timestamps sampled on drawn frames. UI-loop FPS includes cached views; no physical scanout measurement.",
                    );
                    if ui.button("Clear timing history").clicked() {
                        self.samples_ms.clear();
                        self.profile.clear();
                    }
                });
            ui.separator();
        }
        if self.panels.debug_tab == 1 {
            egui::CollapsingHeader::new("Body & mesh")
                .default_open(true)
                .show(ui, |ui| {
                    let m = self.scene.rig().body_metrics();
                    let info = self.scene.info();
                    egui::Grid::new("body_metrics")
                        .num_columns(2)
                        .striped(true)
                        .show(ui, |ui| {
                            metric(
                                ui,
                                "Time / steps",
                                format!("{:.2}s / {}", m.time_s, m.step_count),
                            );
                            metric(
                                ui,
                                "Body triangles",
                                format!("{}", self.scene.rig().topology().indices.len() / 3),
                            );
                            metric(
                                ui,
                                "Render vertices",
                                format!("{}", info["render_vertices"]),
                            );
                            metric(
                                ui,
                                "Render triangles",
                                format!("{}", info["render_triangles"]),
                            );
                            metric(
                                ui,
                                "Foot contact",
                                format!(
                                    "L:{} R:{}",
                                    m.floor_contact[0] as u8, m.floor_contact[1] as u8
                                ),
                            );
                            metric(ui, "Load", format!("{:.2} kg", m.equipment_mass_kg));
                            metric(
                                ui,
                                "Max displacement",
                                format!("{:.2} mm", m.max_tissue_displacement_m * 1000.),
                            );
                            metric(
                                ui,
                                "Envelope error",
                                format!("{:.4}", m.max_envelope_volume_error),
                            );
                            metric(ui, "Energy", format!("{:.5} J", m.tissue_energy_j));
                            metric(
                                ui,
                                "Base accel.",
                                format!("{:.1} m/s²", vec_len(m.external_acceleration_m_s2)),
                            );
                            if let Some(v) = info["render_tissue_transfer_max_m"].as_f64() {
                                metric(ui, "Render transfer", format!("{:.2} mm", v * 1000.));
                            }
                        });
                });
            ui.separator();
        }
        if self.panels.debug_tab == 2 {
            egui::CollapsingHeader::new("Tissue zones")
                .default_open(true)
                .show(ui, |ui| {
                    let m = self.scene.rig().body_metrics();
                    self.attachment_controls(ui);
                    muted(ui, "Displacement relative to configured limit");
                    ui.add(
                        egui::TextEdit::singleline(&mut self.panels.zone_filter)
                            .hint_text("Filter zones"),
                    );
                    let filter = self.panels.zone_filter.to_lowercase();
                    for (i, z) in TISSUE_ZONES.iter().enumerate() {
                        if !format!("{z:?}").to_lowercase().contains(&filter) {
                            continue;
                        }
                        let t = &m.tissues[i];
                        let displacement = vec_len(t.displacement_m);
                        let ratio = (displacement / t.limit_m.max(0.00001)).clamp(0., 1.) as f32;
                        ui.horizontal(|ui| {
                            if ui
                                .selectable_label(*z == self.zone, format!("{z:?}"))
                                .clicked()
                            {
                                self.zone = *z;
                                self.panels.inspector = true;
                                self.panels.inspector_tab = 1;
                            }
                            ui.label(
                                RichText::new(format!("{:.1} mm", displacement * 1000.))
                                    .monospace()
                                    .small(),
                            );
                        });
                        ui.add(
                            egui::ProgressBar::new(ratio)
                                .desired_width(ui.available_width())
                                .desired_height(4.)
                                .fill(if ratio > 0.85 { WARN } else { ACCENT }),
                        );
                    }
                    if let Some(i) = TISSUE_ZONES.iter().position(|z| *z == self.zone) {
                        let t = &m.tissues[i];
                        muted(
                            ui,
                            format!(
                                "Selected: limit {:.1} mm · velocity {:.3} m/s · {:.5} J",
                                t.limit_m * 1000.,
                                vec_len(t.velocity_m_s),
                                t.energy_j
                            ),
                        );
                        if let Some(data) = stats["surface_tissue_telemetry"]
                            .as_array()
                            .and_then(|rows| rows.get(i))
                        {
                            ui.separator();
                            ui.strong("Visible mesh transfer");
                            muted(
                                ui,
                                format!(
                                    "{} weighted vertices · RMS {:.2} mm · peak {:.2} mm",
                                    data["visible_vertex_count"],
                                    data["visible_rms_transfer_m"].as_f64().unwrap_or(0.) * 1000.,
                                    data["visible_max_transfer_m"].as_f64().unwrap_or(0.) * 1000.
                                ),
                            );
                        }
                        let k = self.scene.rig().zone_kinematics(self.zone);
                        let local = self.scene.rig().local_tissue_state(self.zone);
                        let a = k.anchor_m;
                        let d = local.displacement_m;
                        let v = local.velocity_m_s;
                        muted(
                            ui,
                            format!("World anchor [{:.3}, {:.3}, {:.3}] m", a[0], a[1], a[2]),
                        );
                        muted(
                            ui,
                            format!(
                                "Local q [{:.2}, {:.2}, {:.2}] mm",
                                d[0] * 1000.,
                                d[1] * 1000.,
                                d[2] * 1000.
                            ),
                        );
                        muted(
                            ui,
                            format!("Local v [{:.3}, {:.3}, {:.3}] m/s", v[0], v[1], v[2]),
                        );
                        muted(
                            ui,
                            format!(
                                "Anchor accel {:.3} m/s² · angular speed {:.3} rad/s",
                                vec_len(k.linear_acceleration_m_s2),
                                vec_len(k.angular_velocity_rad_s)
                            ),
                        );
                    }
                });
        }
    }
    fn world_walk_controls(&mut self, ui: &mut egui::Ui) {
        let enabled = self.scene.walk_route.enabled();
        ui.label("Walk placement");
        ui.add_enabled_ui(self.scene.asset.is_local()&&!self.lab.active(),|ui|{
            ui.horizontal_wrapped(|ui|{
                if crate::ux_smoke::tag(ui.selectable_label(!enabled,"In place"),"walk-in-place").on_hover_text("Keep the actor's current world position; use this for controlled local solver tests.").clicked()&&enabled {
                    let result=self.scene.set_walk_route(false);self.handle(result,"In-place walk");
                }
                if crate::ux_smoke::tag(ui.selectable_label(enabled,"Roam scene"),"walk-roam").on_hover_text("Follow a bounded studio route using actual ankle/toe support motion; scene pose is really translated and rotated on the GPU.").clicked()&&!enabled {
                    let result=self.scene.set_walk_route(true);
                    self.handle(result,"World walking enabled");
                    self.scene.head_view=false;
                    self.camera.frame_route();
                }
            });
            ui.horizontal_wrapped(|ui|{
                if ui.button("Frame route").clicked(){self.scene.head_view=false;self.camera.frame_route();}
                if ui.small_button("Reset position").on_hover_text("Return the stage placement to its origin without advancing the body.").clicked(){
                    let old=self.scene.placement();
                    let result=self.scene.reset_walk_position();
                    self.handle(result,"World position reset");
                    self.camera.actor_placed(old,self.scene.placement());
                    if self.camera.follow_actor{self.frame_target();}
                }
            });
        }).response.on_disabled_hover_text("World route needs a local model and is frozen during physics experiments.");
        if self.scene.asset.is_local() && enabled {
            let d = self.scene.walk_route.diagnostics();
            let p = self.scene.placement().translation_m;
            ui.small(format!("Route · X {:+.2} / Z {:+.2} m", p[0], p[2]));
            ui.small(format!(
                "{:.2} m travelled · {:.2} m/s",
                d.distance_m,
                if self.running { d.speed_m_s } else { 0. }
            ));
            egui::CollapsingHeader::new("Placement readings").show(ui,|ui|{
                ui.monospace(format!("Support proxy slip {:.2} mm",1000.*d.support_slip_max_m));
                ui.small(format!("Stable support points: {} · rejected cuts: {}",d.stable_support_count,d.rejected_steps));
                ui.weak("Fixed-tick actor-local solver plus a scene XZ / yaw transform. No collision avoidance or extra inertial forces; approximate support-point lock.");
            });
        } else if !self.scene.asset.is_local() {
            ui.small("World route requires a local character with actual ground support.");
        }
    }

    fn viewport(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.add_space(6.);
            ui.label(RichText::new(self.scene.asset.label()).strong());
            if crate::ux_smoke::tag(ui
                .toggle_value(&mut self.compare, "Compare"),"compare toggle")
                .on_hover_text("Two live passes · shared camera and solver tick")
                .clicked()
                && self.compare
                && self.render_options.channel != MaterialChannel::Lit
            {
                self.compare_channel = self.render_options.channel;
                self.render_options.channel = MaterialChannel::Lit;
            }
            ui.menu_button("Overlays", |ui| {
                ui.checkbox(&mut self.panels.attachment_overlay,"Attachment constraints").on_hover_text("Six hypothetical regional anchor supports. Enable regional constraints in Tissue diagnostics to display.");
                ui.add_enabled_ui(self.scene.retarget, |ui| {
                    ui.checkbox(&mut self.panels.skeleton, "Canonical joints")
                        .on_hover_text("21 solver joint landmarks; not imported visual skinning bones.");
                    ui.checkbox(&mut self.panels.zone_probes, "Tissue zone anchors")
                        .on_hover_text("Click a projected anchor to select a tissue zone.");
                });
                ui.add_enabled(
                    self.scene.actor().and_then(|a| a.source_joints()).is_some(),
                    egui::Checkbox::new(&mut self.rig_ui.source_overlay, "Imported bones"),
                ).on_hover_text("Actual imported skinning hierarchy.");
                ui.add_enabled(
                    self.panels.skeleton || self.rig_ui.source_overlay,
                    egui::Checkbox::new(&mut self.panels.joint_labels, "Joint names"),
                );
                if !self.scene.retarget {
                    ui.weak("Play activates canonical solver overlays.");
                }
                if ui.button("Open solver readings").clicked() {
                    self.panels.debug = true;
                    self.panels.debug_tab = 2;
                    ui.close();
                }
                if ui.button("Open pressure experiment").clicked() {
                    self.panels.open_physics();
                    if !self.lab.active() {
                        self.lab.config.select(crate::physics_lab::Preset::Pressure);
                    }
                    self.lab.result_tab = 0;
                    ui.close();
                }
            });
            let ground=self.scene.floor_visible();let mut show=ground;
            if ui.add_enabled(self.scene.asset.is_local(),egui::Checkbox::new(&mut show,"Ground")).on_hover_text("Actual world-space grid at ground level.").changed(){let r=self.scene.set_floor_visible(show);self.handle(r,"Ground visibility updated");}
            let lock=self.camera.lock;
            let view_menu=ui.menu_button(format!("View: {}",lock.label()),|ui|{
                for (m,name) in [(OrbitLock::Free,"Free orbit"),(OrbitLock::Level,"Level turntable"),(OrbitLock::Top,"Top view")]{
                    if crate::ux_smoke::tag(ui.selectable_label(lock==m,name),name).clicked(){self.camera.set_view(m);ui.close();}
                }
                ui.separator();
                if ui.button("Front").clicked(){self.camera.axis_view(0.);ui.close();}
                if ui.button("Side").clicked(){self.camera.axis_view(std::f32::consts::FRAC_PI_2);ui.close();}
            });
            crate::ux_smoke::tag(view_menu.response,"camera-view-menu").on_hover_text("Exact orthographic views. Level locks tilt, Top looks vertically down; drag horizontally to rotate.");
            let nav=crate::ux_smoke::tag(ui.toggle_value(&mut self.camera.fly,"Navigate"),"camera nav").on_hover_text("WASD translate across ground; Q/E elevation; Shift faster. Right-drag orbits; Esc releases navigation.");if nav.clicked(){self.camera.nav_focus=true;nav.surrender_focus();}
            if self.scene.asset.is_local() && self.scene.walk_route.enabled(){
                let old=self.camera.follow_actor;
                if crate::ux_smoke::tag(ui.toggle_value(&mut self.camera.follow_actor,"Track"),"camera-track").on_hover_text("Optional root follow; actual actor still walks on the fixed world floor. Turn off to watch motion from a fixed camera.").changed()&&self.camera.follow_actor&&!old&&self.camera.focus_label=="Route"{
                    self.frame_target();
                }
                if ui.button("Stage").on_hover_text("Frame the entire roaming route").clicked(){self.scene.head_view=false;self.camera.frame_route();}
            }
            ui.add(egui::Button::new("?").frame_when_inactive(false)).on_hover_ui(|ui|{
                ui.set_max_width(310.);ui.strong("Viewport navigation");
                ui.label("Wheel: smooth zoom under cursor. Alt+Wheel: zoom around center. Right-drag: orbit; middle-drag: pan. Double-click actual surface: focus, F frames it, Home frames actor. Level locks horizon; Top is overhead. Navigate: WASD, Q/E, Shift; Esc exits.");
                let c=self.camera.pose.camera();
                let (w,h)=self.scene.renderer().dimensions();
                ui.label(format!("Ortho span {:.3} m · actual {}×{} pixels",c.vertical_span_m,w,h));
                ui.label(format!("Pivot [{:.2}, {:.2}, {:.2}] m",self.camera.pose.pivot[0],self.camera.pose.pivot[1],self.camera.pose.pivot[2]));
            });
            ui.weak(format!("Ortho {:.2} m",self.camera.pose.span));
            if ui
                .button("Frame")
                .on_hover_text("F · frame model")
                .clicked()
            {
                self.frame_target();
            }
            if self.scene.asset.is_local() {
                ui.toggle_value(&mut self.scene.head_view,"Portrait")
                    .on_hover_text("Inspect the actual face and hair. Click again to restore your previous camera. Does not change detail or simulation.");
            }
        });
        if self.contact_tool() != rabbit_lab::model_contact::ContactTool::None {
            if let Some(info) = self.contact_info() {
                let m = &info["metrics"];
                ui.horizontal_wrapped(|ui| {
                    ui.strong(info["target"].as_str().unwrap_or("Contact"));
                    let metric = |key: &str, k: f64, unit: &str| {
                        m[key]
                            .as_f64()
                            .map_or_else(|| "—".into(), |v| format!("{:.2} {unit}", v * k))
                    };
                    if self.contact_tool() == rabbit_lab::model_contact::ContactTool::Band {
                        ui.monospace(format!("Pressure {}", metric("pressure_pa", 0.001, "kPa")));
                        ui.monospace(format!(
                            "Indent {}",
                            metric("max_indentation_m", 1000., "mm")
                        ));
                        ui.monospace(format!("Tension {}", metric("tension_n", 1., "N")));
                    } else {
                        ui.monospace(format!("Normal {}", metric("normal_force_n", 1., "N")));
                        ui.monospace(format!("Traction {}", metric("traction_force_n", 1., "N")));
                        ui.monospace(format!(
                            "Indent {}",
                            metric("max_indentation_m", 1000., "mm")
                        ));
                    }
                    ui.weak(info["target_material"].as_str().unwrap_or(""));
                });
            }
        }
        if self.primary_stale {
            ui.colored_label(WARN, "Last valid frame — scene render failed; see Console.");
        }
        self.camera.nav_focus = false;
        self.camera.nav_rects = [None, None];
        if !self.compare {
            self.view_pane(ui, false);
            return;
        }
        if ui.available_width() >= 675. {
            ui.columns(2, |cols| {
                self.view_pane(&mut cols[0], false);
                self.view_pane(&mut cols[1], true);
            });
        } else {
            let size = ui.available_size();
            let h = ((size.y - ui.spacing().item_spacing.y) * 0.5).max(1.);
            for other in [false, true] {
                ui.allocate_ui_with_layout(
                    egui::vec2(size.x, h),
                    egui::Layout::top_down(egui::Align::Min),
                    |ui| {
                        ui.set_max_height(h);
                        self.view_pane(ui, other);
                    },
                );
            }
        }
    }
    fn view_pane(&mut self, ui: &mut egui::Ui, other: bool) {
        let stock = self.body_editor.reference.is_some();
        let c = if other && !stock {
            &mut self.compare_channel
        } else {
            &mut self.render_options.channel
        };
        let header_start = ui.cursor().min.y;
        ui.horizontal_wrapped(|ui| {
            ui.add_space(5.);
            if self.compare {
                ui.strong(if stock {
                    if other {
                        "Stock source"
                    } else {
                        "Edited mesh"
                    }
                } else if other {
                    "B"
                } else {
                    "A"
                });
            }
            if !stock || !other {
                crate::view_modes::picker(
                    ui,
                    if other { "view.B" } else { "view.A" },
                    c,
                    self.scene.asset,
                    self.scene.hair_enabled(),
                );
            }
            crate::view_modes::legend(ui, *c);
        });
        if self.compare {
            let used = ui.cursor().min.y - header_start;
            ui.add_space((48. - used).max(0.));
        }
        let (rect, response) = ui.allocate_exact_size(
            ui.available_size().max(Vec2::splat(1.)),
            egui::Sense::click_and_drag(),
        );
        let painter = ui.painter().with_clip_rect(rect);
        painter.rect_filled(rect, 3., CANVAS);
        if !other {
            let high = self.camera.high_res_inspection
                && !self.running
                && !self.cloth_ui.fabric_running
                && !self.compare
                && self.camera.pose.span < 0.7;
            let scale = if high { 1.75_f32.sqrt() } else { 1. };
            self.viewport_sizing.observe(
                [rect.width(), rect.height()],
                ui.ctx().pixels_per_point(),
                (
                    (self.scene.p.width as f32 * scale) as u32,
                    (self.scene.p.height as f32 * scale) as u32,
                ),
            );
        }
        let texture = if other {
            self.compare_texture.clone()
        } else {
            self.texture.clone()
        };
        if let Some(texture) = texture {
            let size = texture.resolution_vec2();
            let scale = (rect.width() / size.x)
                .min(rect.height() / size.y)
                .max(0.001);
            let img = egui::Rect::from_center_size(rect.center(), size * scale);
            self.camera.nav_rects[usize::from(other)] = Some(img);
            let cam = self.rendered_camera;
            let actor_cam = self.scene.local_camera(cam);
            crate::ux_smoke::record_rect(
                ui.ctx(),
                if other { "camera B" } else { "camera A" },
                img,
            );
            if !other && (self.camera_smoke || self.tool_smoke.is_some()) {
                let js = self.scene.rig().joints();
                let p = std::array::from_fn(|i| (js[18][i] + js[19][i]) * 0.5);
                let pt = project(p, img, actor_cam);
                crate::ux_smoke::record_rect(
                    ui.ctx(),
                    "camera focus point",
                    egui::Rect::from_center_size(pt, Vec2::splat(1.)),
                );
            }
            painter.image(
                texture.id(),
                img,
                egui::Rect::from_min_max(egui::pos2(0., 0.), egui::pos2(1., 1.)),
                Color32::WHITE,
            );
            if !other {
                self.squat_target_overlay(&painter, img, actor_cam);
                self.draw_rig_constraints(&painter, img, actor_cam);
                if !self.rig_ui.source_overlay {
                    self.squat_source_rig_overlay(&painter, img, actor_cam);
                }
            }
            let pointer = ui.input(|i| i.pointer.hover_pos());
            let inside = pointer.is_some_and(|p| img.contains(p));
            if inside && response.contains_pointer() {
                self.camera.nav_focus = true;
            }
            let delta = ui.input(|i| i.pointer.delta());
            let alt = ui.input(|i| i.modifiers.alt);
            let pulling = !other && self.stocking_input(ui, &response, img, actor_cam, alt);
            if response.dragged_by(egui::PointerButton::Middle) {
                self.camera.pan(delta, img);
            } else if response.dragged_by(egui::PointerButton::Secondary)
                || response.dragged_by(egui::PointerButton::Primary)
                    && !pulling
                    && (!self.tool_ui.picking || alt)
            {
                self.camera.orbit(delta, self.camera.fly);
            }
            if inside && response.hovered() {
                if let Some(pos) = pointer {
                    self.camera.wheel(
                        ui.input(|i| crate::camera_rig::wheel_points(&i.raw.events, img.height())),
                        img,
                        if alt { img.center() } else { pos },
                    );
                }
            }
            let was_picking = self.tool_ui.picking;
            if let Some(pos) = response.interact_pointer_pos().filter(|p| img.contains(*p)) {
                let u = (pos.x - img.left()) / img.width();
                let v = (pos.y - img.top()) / img.height();
                if response.double_clicked()
                    && !self.tool_ui.picking
                    && !(self.panels.inspector_tab == 7 && self.cloth_ui.pull_armed && !alt)
                {
                    if let Some(point) = self.scene.pick_world(cam, u, v) {
                        self.camera.focus_actor(point, "Surface point");
                    } else {
                        self.camera.focus(plane_point(cam, img, pos), "Focus plane");
                    }
                } else if self.tool_ui.picking && response.clicked_by(egui::PointerButton::Primary)
                {
                    self.contact_pick_ui(cam, u, v);
                }
            }
            if self.tool_ui.picking && inside {
                ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
            }
            if let Some(info) = self.contact_info() {
                if self.contact_tool() != rabbit_lab::model_contact::ContactTool::None {
                    if let Some(a) = info["world_position"].as_array().filter(|a| a.len() == 3) {
                        let p: [f32; 3] =
                            std::array::from_fn(|i| a[i].as_f64().unwrap_or(0.) as f32);
                        let pt = project(p, img, cam);
                        painter.circle_stroke(pt, 5., Stroke::new(1.2, ACCENT));
                    }
                }
            }
            if self.panels.attachment_overlay && self.scene.retarget {
                if let Some(a) = self.scene.rig().attachment_metrics(self.zone) {
                    let center = project(
                        self.scene.rig().zone_anchor(self.zone).map(|v| v as f32),
                        img,
                        actor_cam,
                    );
                    for i in 0..6 {
                        let point = project(a.anchor_world_m[i].map(|v| v as f32), img, actor_cam);
                        let usage = (a.extension_strain[i].max(0.) / a.extension_limit[i])
                            .max(a.shear_strain[i] / a.shear_limit[i]);
                        let color = if usage > 0.85 { WARN } else { ACCENT };
                        painter.line_segment([center, point], Stroke::new(1.5, color));
                        painter.circle_filled(point, 3., color);
                    }
                }
            }
            if self.panels.zone_probes && self.scene.retarget {
                let points = TISSUE_ZONES.map(|z| {
                    let a = self.scene.rig().zone_anchor(z);
                    (z, project(a.map(|x| x as f32), img, actor_cam))
                });
                for (z, p) in points {
                    painter.circle_filled(
                        p,
                        if z == self.zone { 5. } else { 3. },
                        if z == self.zone { WARN } else { ACCENT },
                    );
                }
                if response.clicked() && !was_picking {
                    if let Some(cursor) = response.interact_pointer_pos() {
                        if let Some((zone, _)) = points
                            .iter()
                            .min_by(|(_, a), (_, b)| {
                                a.distance(cursor).total_cmp(&b.distance(cursor))
                            })
                            .filter(|(_, p)| p.distance(cursor) <= 16.)
                        {
                            self.zone = *zone;
                            self.panels.inspector = true;
                            self.panels.inspector_tab = 1;
                            self.panels.debug = true;
                            self.panels.debug_tab = 2;
                        }
                    }
                }
            }
            if self.rig_ui.source_overlay {
                self.draw_live_rig(&painter, img, actor_cam);
            }
            if self.panels.skeleton && self.scene.retarget {
                let joints = self.scene.rig().joints();
                for (i, p) in joints.iter().enumerate() {
                    let a = project(*p, img, actor_cam);
                    if let Some(parent) = JOINT_PARENTS[i] {
                        let b = project(joints[parent as usize], img, actor_cam);
                        painter.line_segment([a, b], Stroke::new(1.8, ACCENT));
                    }
                    painter.circle_filled(a, 3., ACCENT);
                    if self.panels.joint_labels {
                        let name = format!("{:?}", JOINTS[i]);
                        let (offset, align) = if name.starts_with("Right") {
                            (Vec2::new(-5., -6.), egui::Align2::RIGHT_CENTER)
                        } else if name == "Pelvis" {
                            (Vec2::new(0., -13.), egui::Align2::CENTER_CENTER)
                        } else {
                            (Vec2::new(5., -6.), egui::Align2::LEFT_CENTER)
                        };
                        painter.text(
                            a + offset,
                            align,
                            name,
                            egui::FontId::proportional(10.),
                            TEXT,
                        );
                    }
                }
            }
        } else {
            painter.text(
                rect.center(),
                egui::Align2::CENTER_CENTER,
                "Waiting for renderer…",
                egui::FontId::proportional(15.),
                MUTED,
            );
        }
    }
}
fn plot(ui: &mut egui::Ui, data: &VecDeque<f64>) {
    let (r, _) =
        ui.allocate_exact_size(egui::vec2(ui.available_width(), 76.), egui::Sense::hover());
    let p = ui.painter();
    p.rect_filled(r, 2., CANVAS);
    let max = data.iter().fold(60f64, |m, v| m.max(*v)).max(1.);
    let y = |v: f64| r.bottom() - ((v / max) as f32).clamp(0., 1.) * r.height();
    p.line_segment(
        [egui::pos2(r.left(), y(50.)), egui::pos2(r.right(), y(50.))],
        Stroke::new(1., WARN),
    );
    let step = r.width() / (data.len().saturating_sub(1).max(1) as f32);
    let pts: Vec<_> = data
        .iter()
        .enumerate()
        .map(|(i, v)| egui::pos2(r.left() + i as f32 * step, y(*v)))
        .collect();
    if pts.len() > 1 {
        p.add(egui::Shape::line(pts, Stroke::new(1.5, ACCENT)));
    }
}
impl Editor {
    fn poll_bounded_close(&mut self, ctx: &egui::Context) {
        let Some(finished) = self.bounded_finished_at else {
            return;
        };
        // A screenshot command is asynchronous. Once the final UI frame and
        // counters are frozen, wait only for the required callback (or a finite
        // timeout). A closing repaint cannot advance simulation or report twice.
        if self.capture_receipt.waiting() && finished.elapsed() < std::time::Duration::from_secs(3)
        {
            ctx.request_repaint_after(std::time::Duration::from_millis(15));
        } else {
            if self.capture_receipt.waiting() {
                self.capture_receipt.timeout();
            }
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
    }
}

impl eframe::App for Editor {
    fn raw_input_hook(&mut self, ctx: &egui::Context, input: &mut egui::RawInput) {
        if self.bounded_finished_at.is_some() {
            return;
        }
        if self.rig_ui.smoke.is_some() {
            self.rig_ui.pointer_test(self.frames, input);
        } else if self.rig_ui.workflow_smoke {
            crate::ux_smoke::rig_workflow_input(self.frames, ctx, input);
        } else if self.squat_smoke.is_some() {
            crate::ux_smoke::squat_input(self.frames, ctx, input);
        } else if self.skin_smoke.is_some() {
            crate::ux_smoke::skin_input(self.frames, ctx, input);
        } else if self.camera_smoke {
            crate::ux_smoke::camera_input(
                self.frames,
                ctx,
                input,
                self.max_frames.is_some_and(|n| n >= 240),
                self.scene.asset.is_local(),
            );
        } else if self.tool_smoke.is_some() {
            crate::ux_smoke::tool_input(self.frames, ctx, input);
        } else if self.ux_smoke {
            crate::ux_smoke::input(self.frames, ctx, input);
        } else if self.ux_show_modes {
            crate::ux_smoke::show_modes(self.frames, ctx, input, self.compare);
        }
    }
    fn ui(&mut self, ui: &mut egui::Ui, _: &mut eframe::Frame) {
        if self.bounded_finished_at.is_some() {
            self.poll_bounded_close(ui.ctx());
            return;
        }
        if self.rig_ui.workflow_smoke
            && matches!(
                self.frames,
                0 | 1 | 2 | 4 | 8 | 14 | 18 | 21 | 25 | 28 | 29 | 33 | 35 | 49 | 52
            )
        {
            eprintln!("rig_workflow frame={}", self.frames);
        }
        if let Some(panel) = self.probe_panel.as_mut() {
            if panel.panel(ui, true) {
                self.probe_panel = None;
                self.previous = Instant::now();
            }
            return;
        }
        if let Some(panel) = self.knit_panel.as_mut() {
            if panel.panel(ui, true) {
                self.knit_panel = None;
                self.previous = Instant::now();
            }
            return;
        }
        if let Some(panel) = self.band_panel.as_mut() {
            if panel.panel(ui, true) {
                self.band_panel = None;
                self.previous = Instant::now();
            }
            return;
        }

        let now = Instant::now();
        let dt = (now - self.previous).as_secs_f64();
        self.previous = now;
        self.profile.begin(dt);
        let ticks_before = self.completed_ticks;
        let primary_before = self.primary_counts;
        let secondary_before = self.secondary_counts;
        if self.frames > 0 {
            if self.samples_ms.len() == 240 {
                self.samples_ms.pop_front();
            }
            self.samples_ms.push_back(dt * 1000.);
            self.frame_ms = if self.frame_ms > 0. {
                self.frame_ms * 0.9 + dt * 100.
            } else {
                dt * 1000.
            };
            self.fps = 1000. / self.frame_ms.max(0.001);
        }
        let messages = self
            .capture_reports
            .lock()
            .map(|mut g| std::mem::take(&mut *g))
            .unwrap_or_default();
        for (err, text) in messages {
            self.log(err, text);
        }
        self.key_actions(ui.ctx());
        self.lab.poll();
        if self.sweep.running && self.sweep.preview_ms.len() < 1200 {
            self.sweep.preview_ms.push(dt * 1000.);
        }
        self.sweep.poll();
        self.sweep_smoke_tick(ui.ctx());
        self.measured.poll();
        self.c2.poll();
        self.c2_smoke_tick(ui.ctx());
        self.measured_smoke_tick(ui.ctx());
        self.lab_smoke_tick(ui.ctx());
        if self.exercise {
            if self.scene.asset.is_local() && self.frames == 2 {
                self.source_pose();
                assert_eq!(self.scene.info()["source_pose"].as_bool(), Some(true));
            }
            if self.scene.asset.is_local() && self.frames == 3 {
                self.activate_retarget();
                self.running = true;
            }
            if self.scene.asset.is_local() && self.frames == 22 {
                self.render_options.channel = MaterialChannel::TissueTransfer;
            }
            if self.scene.asset.is_local() && self.frames == 24 {
                self.render_options.channel = MaterialChannel::Lit;
                self.log(
                    false,
                    "LocalAsset transfer view restored source palette".into(),
                );
            }

            if let Err(e) = self.exercise_controls() {
                eprintln!("exercise failed: {e}");
                std::process::exit(2);
            }
            if self.frames == 12 {
                self.panels.skeleton = true;
                self.panels.joint_labels = true;
            }
            if self.frames == 18 {
                self.render_options.channel = MaterialChannel::WorldNormal;
                self.render_options.studio = StudioLight::Side;
            }
            if self.frames == 20 {
                self.render_options.channel = MaterialChannel::Lit;
                self.render_options.studio = StudioLight::Neutral;
                self.panels.joint_labels = false;
            }
            if self.frames == 40 {
                self.export_metrics();
            }
            if self.frames == 45 {
                self.panels.skeleton = false;
            }
        }
        if self.panels.inspector_tab != 4 || self.scene.retarget || !self.compare {
            self.clear_body_reference();
            self.panels.body_reference_toggle = false;
        }
        if self.body_smoke {
            self.body_smoke_tick(ui.ctx());
        }
        if self.tool_smoke.is_some() {
            self.tool_smoke_tick(ui.ctx());
        }
        if self.panels.inspector_tab != 5 {
            self.tool_ui.picking = false;
        }
        if self.panels.inspector_tab != 7 && self.rig_ui.smoke.is_none() {
            self.release_fabric_grip();
        }
        self.pause_cache_tick(ui.ctx());
        self.prepare_skin_smoke_frame();
        self.prepare_squat_smoke_frame();
        let sim_dt = self.clock_smoke_dt(dt);
        let render_scene_id = self.scene_generation;
        let start = Instant::now();
        if let Err(e) = self.step(sim_dt, ui.ctx()) {
            self.running = false;
            self.primary_key = None;
            self.primary_stale = true;
            self.log(true, format!("Frame failed: {e}"));
            if self.max_frames.is_some() || self.pause_cache_smoke.is_some() {
                eprintln!("bounded editor failed: {e}");
                std::process::exit(2);
            }
        }
        self.work_ms = start.elapsed().as_secs_f64() * 1000.;
        self.verify_clock_smoke();
        let render_timings = self.timings;
        let render_compare_ms = self.compare_ms;
        let ui_start = Instant::now();
        egui::Panel::top("workspace.toolbar").show(ui, |ui| self.workbar(ui));
        egui::Panel::bottom("workspace.status").show(ui, |ui| self.statusbar(ui));
        self.finder(ui.ctx());
        crate::field_guide::pinned(ui.ctx());
        if self.panels.console {
            egui::Panel::bottom("workspace.console")
                .default_size(132.)
                .size_range(92.0..=240.0)
                .resizable(true)
                .show(ui, |ui| self.console(ui));
        }
        if self.panels.inspector {
            egui::Panel::left("workspace.inspector")
                .default_size(282.)
                .size_range(220.0..=420.0)
                .resizable(true)
                .show(ui, |ui| {
                    egui::ScrollArea::vertical()
                        .id_salt((
                            "inspector-page",
                            self.panels.inspector_tab,
                            self.panels.material_tab,
                        ))
                        .show(ui, |ui| self.inspector(ui));
                });
        }
        if self.panels.debug {
            egui::Panel::right(if self.panels.debug_tab == 3 {
                "workspace.physics"
            } else {
                "workspace.debug"
            })
            .default_size(if self.panels.debug_tab == 3 {
                400.
            } else {
                315.
            })
            .size_range(230.0..=500.0)
            .resizable(true)
            .show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| self.diagnostics(ui));
            });
        }
        egui::Frame::NONE
            .fill(PANEL)
            .show(ui, |ui| self.viewport(ui));
        if self.ux_smoke {
            self.verify_ux(ui.ctx());
        }
        if self.camera_smoke {
            self.verify_camera_smoke(ui.ctx());
        }
        self.verify_skin_smoke(ui.ctx());
        self.verify_squat_smoke(ui.ctx());
        self.verify_rig_workflow();
        self.frames += 1;
        self.profile.finish(crate::profiling::Sample {
            scene: render_scene_id,
            scene_at_end: self.scene_generation,
            frame: self.frames,
            actual_ticks: self.completed_ticks - ticks_before,
            queue: self.step_report,
            stages: render_timings,
            compare_ms: render_compare_ms,
            work_ms: self.work_ms,
            ui_assembly_ms: ui_start.elapsed().as_secs_f64() * 1000.,
            render: self.primary_counts.since(primary_before),
            secondary: self.secondary_counts.since(secondary_before),
            ..Default::default()
        });
        if !self.camera_smoke
            && self.pause_cache_smoke.is_none()
            && self.tool_smoke.is_none()
            && !self.body_smoke
            && !self.ux_smoke
            && !self.physics_smoke
            && !self.measured.smoke
            && !self.c2.smoke
            && !self.sweep_smoke
            // The native GL integration reads the requested window on the
            // following painted pass. Request before the freeze boundary.
            && self.frames == self.max_frames.map_or(90, |n| 90.min(n.saturating_sub(2)))
        {
            if let Some(path) = self.screenshot.take() {
                self.capture_ui(ui.ctx(), path);
            }
        }
        if self.max_frames.is_some_and(|n| self.frames >= n) {
            self.bounded_finished_at = Some(Instant::now());
            self.running = false;
            if self.scene.cloth_enabled() {
                println!("native_cloth={}", self.scene.cloth_info());
            }
            if self.panels.inspector_tab == 6
                || self.rig_ui.source_overlay
                || self.scene.p.motion == BodyMotion::BarbellSquat
            {
                if let Some(actor) = self.scene.actor() {
                    println!("native_source_rig={}", actor.source_rig_info());
                }
            }
            if let Some(k) = self.scene.stockings.as_ref() {
                let d = k.diagnostics();
                println!(
                    "native_mounted={}",
                    serde_json::json!({
                        "completed_fixed_steps":self.cloth_ui.mounted_steps,
                        "fabric_only_steps":self.cloth_ui.fabric_only_ticks,
                        "max_support_error_m":d.max_support_error_m,"max_self_penetration_m":d.max_self_penetration_m,
                        "self_pairs":d.self_pairs,"contacts":d.contact_samples,"tensile_strain":d.max_tensile_strain,
                        "shear_strain":d.max_shear_strain,"broken_nodes":d.broken_nodes,"removed_triangles":d.removed_triangles,
                        "water_g":d.water_g,"injected_g":d.injected_g,"mass_balance_error_g":d.mass_balance_error_g,"solver_ms":d.solver_ms,
                        "skin_profile_enabled":self.scene.skin_scattering_profile_enabled(),"directional_fabric_strength":self.scene.directional_fabric_strength()
                    })
                );
            }
            if self.compare {
                println!(
                    "compare={} synced=true secondary_work_ms={:.3} secondary={}",
                    if self.body_editor.reference.is_some() {
                        "stock-static"
                    } else {
                        "live"
                    },
                    self.compare_ms,
                    crate::view_modes::label(self.compare_channel)
                );
            }
            println!(
                "editor frames={} frame_ms={:.3} work_ms={:.3} fps={:.2} p95_ms={:.3}",
                self.frames,
                self.frame_ms,
                self.work_ms,
                self.fps,
                self.p95()
            );
            println!("editor_clock={}", self.clock_json());
            println!("native_world_walk={}", self.scene.walk_info());
            println!(
                "native_viewport={}",
                serde_json::json!({"framebuffer":self.scene.renderer().dimensions(),"span_m":self.camera.pose.span,"pitch_rad":self.camera.pose.pitch,"yaw_rad":self.camera.pose.yaw,"track":self.camera.follow_actor,"eye_m":self.camera.pose.camera().eye,"target_m":self.camera.pose.camera().target,"clip_near_m":self.camera.pose.camera().near_m,"clip_far_m":self.camera.pose.camera().far_m})
            );
            if self.scene.p.motion == BodyMotion::BarbellSquat || self.squat_smoke.is_some() {
                println!("squat_state={}", self.squat_diagnostic_json());
            }
            println!(
                "skin_visual_state={}",
                serde_json::json!({
                    "pose_correctives":self.scene.pose_correctives_info(),
                    "regional_skin_detail":{"available":self.scene.regional_skin_detail_available(),
                        "configured":self.scene.regional_skin_detail_enabled(),
                        "micro_normal_master":self.render_options.micro_normal,
                        "pose_output_permitted":self.scene.regional_skin_detail_available()&&self.scene.regional_skin_detail_enabled()&&self.scene.retarget&&self.render_options.micro_normal}
                })
            );
            println!("editor_profile={}", self.profile.summary());
            println!(
                "editor_render_counts={}",
                serde_json::json!({"primary":self.primary_counts.json(),"secondary":self.secondary_counts.json()})
            );
            self.poll_bounded_close(ui.ctx());
            return;
        }
        ui.ctx().request_repaint();
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn percentiles() {
        let v = VecDeque::from([5., 1., 9., 3., 7.]);
        assert_eq!(percentile(&v, 0.5), 5.);
        assert_eq!(percentile(&v, 0.95), 9.);
        assert_eq!(percentile(&VecDeque::new(), 0.95), 0.);
    }
    #[test]
    fn camera_target_maps_center() {
        let rect = egui::Rect::from_min_size(egui::pos2(100., 50.), egui::vec2(500., 700.));
        let c = rabbit_lab::full::camera(0.35, 1.);
        assert!((project(c.target, rect, c) - rect.center()).length() < 0.01);
    }
    #[test]
    fn console_filter() {
        assert!(clip_log_match(
            &(true, "Renderer failed".into()),
            true,
            "failed"
        ));
        assert!(!clip_log_match(
            &(false, "Renderer ready".into()),
            true,
            "renderer"
        ));
    }
}

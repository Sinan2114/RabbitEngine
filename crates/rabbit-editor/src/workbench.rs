//! Navigation owns only editor UI state; tools dispatch the same actions as the inspector.
use super::{workspace::*, Editor};
use crate::physics_lab::Preset;
use eframe::egui::{self, RichText};

const PAGES: [(u8, &str); 8] = [
    (0, "Character"),
    (6, "Rig"),
    (4, "Body Editor"),
    (1, "Tissue"),
    (2, "Materials"),
    (7, "Cloth"),
    (3, "Experiments"),
    (5, "Contact"),
];
#[derive(Copy, Clone)]
enum Action {
    Page(u8),
    Material(u8),
    Pressure,
    Measured,
    Sweep,
    Band,
    Probe,
    BandFixture,
    ProbeFixture,
    Debug,
    Console,
    Frame,
    Capture,
    Metrics,
}
use Action::*;
const COMMANDS: &[(&str, &str, Action)] = &[
    (
        "Character and motion",
        "model source pose retarget stand walk jump squat barbell IK lifting speed select",
        Page(0),
    ),
    (
        "Source rig & IK",
        "source bones joints FK IK pose offsets finger curl skeleton search hierarchy",
        Page(6),
    ),
    (
        "Cloth on current model",
        "mounted knit fabric pull strain tear repair wetness XPBD self contact garment",
        Page(7),
    ),
    (
        "Tissue properties",
        "zone damping frequency displacement mass support solver pose correctives elbows knees joint shaping",
        Page(1),
    ),
    (
        "Surface and lighting",
        "shadows material channel normals studio skin diffusion regional skin detail wrinkles crease microdetail",
        Material(0),
    ),
    (
        "Surface water",
        "wetness liquid sweat drying half-life film cloth uptake spill",
        Material(1),
    ),
    (
        "Hair guides",
        "groom rigid dynamic guide lag hair dynamics",
        Material(2),
    ),
    (
        "Camera and overlays",
        "LOD close far skeleton orbit zoom head framing probes",
        Material(3),
    ),
    (
        "Physics experiment",
        "pulse load run profile compare validate export",
        Page(3),
    ),
    (
        "Contact pressure test",
        "zone area pascals indenter normal force",
        Pressure,
    ),
    (
        "Body editor",
        "shape proportions waist hip profile preset character",
        Page(4),
    ),
    (
        "Tool Probe",
        "hands fingers press pull pinch tap local contact calf",
        Probe,
    ),
    ("Measured reference", "gait C2 holdout report", Measured),
    ("Calibration sweep", "solver comparison", Sweep),
    (
        "Elastic Band Lab",
        "ring calf stiffness width skin indentation release",
        Band,
    ),
    (
        "Toggle diagnostics",
        "FPS performance timing charts results debug",
        Debug,
    ),
    ("Toggle console", "errors logs events messages", Console),
    ("Frame model", "reset view pan camera orbit", Frame),
    ("Capture window", "save screenshot png", Capture),
    ("Export performance metrics", "timings json", Metrics),
];
fn matches_query(name: &str, tags: &str, query: &str) -> bool {
    let hay = format!("{} {}", name.to_lowercase(), tags);
    query
        .split_whitespace()
        .all(|w| hay.contains(&w.to_lowercase()))
}
fn mark(ui: &mut egui::Ui) {
    let (r, _) = ui.allocate_exact_size(egui::vec2(23., 23.), egui::Sense::hover());
    let pt = |x, y| r.min + egui::vec2(x, y);
    let p = ui.painter();
    p.add(egui::Shape::line(
        vec![
            pt(2., 16.),
            pt(6., 10.),
            pt(4., 2.),
            pt(8., 4.),
            pt(11., 9.),
            pt(12., 1.),
            pt(15., 3.),
            pt(15., 10.),
            pt(20., 13.),
            pt(21., 16.),
            pt(15., 19.),
            pt(8., 20.),
            pt(2., 16.),
        ],
        egui::Stroke::new(1.65, ACCENT),
    ));
    p.circle_filled(pt(15., 13.), 1., ACCENT);
}
pub(crate) fn nav(ui: &mut egui::Ui, on: bool, label: &str) -> egui::Response {
    let r = ui.add(
        egui::Button::new(RichText::new(label).color(if on { TEXT } else { MUTED }))
            .min_size(egui::vec2(label.chars().count() as f32 * 7. + 12., 24.))
            .frame_when_inactive(false),
    );
    if on {
        let b = r.rect;
        ui.painter().line_segment(
            [
                b.left_bottom() + egui::vec2(4., 0.),
                b.right_bottom() - egui::vec2(4., 0.),
            ],
            egui::Stroke::new(2., ACCENT),
        );
    }
    crate::ux_smoke::tag(r, label)
}
impl Editor {
    pub(crate) fn open_scene_page(&mut self) {
        self.panels.inspector = true;
        self.panels.inspector_tab = 0;
        if self.panels.debug_tab == 3 {
            self.panels.debug = false;
            self.panels.debug_tab = 0;
        }
    }

    fn route(&mut self, action: Action, ctx: &egui::Context) {
        match action {
            Page(0) => self.open_scene_page(),
            Page(3) => self.panels.open_physics(),
            Page(4) => self.open_body(),
            Page(5) => {
                self.panels.inspector = true;
                self.panels.inspector_tab = 5;
            }
            Page(n) => {
                self.panels.inspector = true;
                self.panels.inspector_tab = n;
                if self.panels.debug_tab == 3 {
                    self.panels.debug = false;
                    self.panels.debug_tab = 0;
                }
            }
            Material(n) => {
                self.route(Page(2), ctx);
                self.panels.material_tab = n;
            }
            Pressure | Measured | Sweep => {
                self.panels.open_physics();
                self.lab.result_tab = match action {
                    Measured => 4,
                    Sweep => 3,
                    _ => 0,
                };
                if matches!(action, Pressure) && !self.lab.active() {
                    self.lab.config.select(Preset::Pressure);
                }
            }
            Band => self.open_model_tool(rabbit_lab::model_contact::ContactTool::Band),
            Probe => self.open_model_tool(rabbit_lab::model_contact::ContactTool::Probe),
            BandFixture => match crate::band_ui::BandPanel::new(None, None, false) {
                Ok(p) => self.band_panel = Some(Box::new(p)),
                Err(e) => self.log(true, format!("Band lab: {e}")),
            },
            ProbeFixture => match crate::probe_ui::ProbePanel::new(None, None, false) {
                Ok(p) => self.probe_panel = Some(Box::new(p)),
                Err(e) => self.log(true, format!("Tool probe: {e}")),
            },
            Debug => self.panels.debug = !self.panels.debug,
            Console => self.panels.console = !self.panels.console,
            Frame => self.frame_target(),
            Capture => self.request_user_capture(ctx),
            Metrics => self.export_metrics(),
        }
    }
    pub(super) fn workbar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.set_min_height(34.);
            ui.add_space(3.);
            mark(ui);
            ui.label(RichText::new("RabbitEngine").size(17.).strong());
            ui.separator();
            for (i, label) in PAGES {
                if nav(
                    ui,
                    self.panels.inspector && self.panels.inspector_tab == i,
                    label,
                )
                .clicked()
                {
                    self.route(Page(i), ui.ctx());
                }
            }
            ui.separator();
            if crate::ux_smoke::tag(
                ui.button(if self.running { "Pause" } else { "Play" }),
                "play",
            )
            .on_hover_text("Space · toggle simulation; Play enables solver retarget")
            .clicked()
            {
                self.toggle_play();
            }
            if ui
                .button("Step")
                .on_hover_text("Period · advance one fixed tick")
                .clicked()
            {
                self.single_step();
            }
            ui.menu_button("Tools", |ui| {
                if ui.button("Cloth on current model").clicked() {
                    self.route(Page(7), ui.ctx());
                    ui.close();
                }
                if ui.button("Isolated knit fixture").clicked() {
                    match crate::knit_ui::KnitPanel::new() {
                        Ok(p) => self.knit_panel = Some(Box::new(p)),
                        Err(e) => self.log(true, format!("Knit studio: {e}")),
                    }
                    ui.close();
                }
                for (title, a) in [
                    ("Elastic band on model", Band),
                    ("Tool probe on model", Probe),
                    ("Isolated elastic band fixture", BandFixture),
                    ("Isolated tool probe fixture", ProbeFixture),
                    ("Frame model     F", Frame),
                    ("Capture window     F12", Capture),
                    ("Export performance metrics", Metrics),
                ] {
                    if ui.button(title).clicked() {
                        self.route(a, ui.ctx());
                        ui.close();
                    }
                }
                ui.separator();
                ui.menu_button("Interface scale", |ui| {
                    for (zoom, label) in
                        [(1_f32, "100%"), (1.25, "125%"), (1.5, "150%"), (2., "200%")]
                    {
                        if ui
                            .selectable_label((ui.ctx().zoom_factor() - zoom).abs() < 0.01, label)
                            .clicked()
                        {
                            ui.ctx().set_zoom_factor(zoom);
                            ui.close();
                        }
                    }
                });
                if ui.button("Reset simulation     R").clicked() {
                    self.reset(self.scene.p.clone());
                    ui.close();
                }
                if ui
                    .checkbox(&mut self.panels.inspector, "Show inspector")
                    .changed()
                {
                    ui.close();
                }
            });
            if ui
                .button("Find tool…")
                .on_hover_text("Ctrl+K · search tools and properties")
                .clicked()
            {
                self.open_finder();
            }
        });
    }
    pub(super) fn statusbar(&mut self, ui: &mut egui::Ui) {
        let n = self.logs.iter().filter(|x| x.0).count();
        ui.horizontal_wrapped(|ui| {
            if nav(
                ui,
                self.panels.console,
                if n > 0 { "Console (!)" } else { "Console" },
            )
            .on_hover_text(format!("{n} errors · show or hide logs"))
            .clicked()
            {
                self.panels.console = !self.panels.console;
            }
            if nav(ui, self.panels.debug, "Diagnostics")
                .on_hover_text("D · show timing, solver and lab results")
                .clicked()
            {
                self.panels.debug = !self.panels.debug;
            }
            ui.separator();
            let state = if self.running {
                "Playing"
            } else if self.cloth_ui.fabric_running {
                "Fabric only"
            } else if self.scene.retarget {
                "Paused"
            } else {
                "Source pose"
            };
            ui.label(
                RichText::new(state).color(if self.running || self.cloth_ui.fabric_running {
                    GOOD
                } else {
                    MUTED
                }),
            );
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.label(
                    RichText::new(format!("{:.1} FPS   {:.1} ms", self.fps, self.frame_ms))
                        .monospace()
                        .color(if self.frame_ms > 50. { WARN } else { MUTED }),
                );
            });
        });
    }
    pub(super) fn open_finder(&mut self) {
        self.panels.finder = true;
        self.panels.find_focus = true;
        self.panels.query.clear();
    }
    pub(super) fn finder(&mut self, ctx: &egui::Context) {
        if !self.panels.finder {
            return;
        }
        let mut open = true;
        let mut action = None;
        egui::Window::new("Find a tool")
            .id(egui::Id::unique("workbench.find"))
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_TOP, [0., 52.])
            .fixed_size(egui::vec2(370., 350.))
            .show(ctx, |ui| {
                let input = ui.add(
                    egui::TextEdit::singleline(&mut self.panels.query)
                        .hint_text("Search actions, properties or experiments")
                        .desired_width(f32::INFINITY),
                );
                if std::mem::take(&mut self.panels.find_focus) {
                    input.request_focus();
                }
                let enter = ui.input(|i| i.key_pressed(egui::Key::Enter))
                    && (input.has_focus() || input.lost_focus());
                let mut first = true;
                egui::ScrollArea::vertical()
                    .max_height(280.)
                    .show(ui, |ui| {
                        for &(name, tags, a) in COMMANDS {
                            if !matches_query(name, tags, &self.panels.query) {
                                continue;
                            }
                            if ui.add(egui::Button::new(name).frame(false)).clicked()
                                || first && enter
                            {
                                action = Some(a);
                            }
                            first = false;
                        }
                    });
                if first {
                    ui.weak("No matches. Try “damping”, “wetness” or “band”.");
                }
            });
        if let Some(a) = action {
            self.route(a, ctx);
            open = false;
        }
        self.panels.finder = open && !ctx.input(|i| i.key_pressed(egui::Key::Escape));
    }
    pub(super) fn quick_tools(&mut self, ui: &mut egui::Ui) {
        ui.separator();
        ui.add_space(4.);
        ui.label(RichText::new("Test bench").strong());
        for (t, a) in [
            ("Open body editor", Page(4)),
            ("Run a pressure test", Pressure),
            ("Tool Probe · on model", Probe),
            ("Elastic band on model", Band),
        ] {
            if ui
                .add(
                    egui::Button::new(t)
                        .right_text("›")
                        .min_size(egui::vec2(ui.available_width(), 26.))
                        .frame_when_inactive(false),
                )
                .clicked()
            {
                self.route(a, ui.ctx());
            }
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn command_aliases_match_user_vocabulary() {
        let water = COMMANDS
            .iter()
            .find(|r| matches!(r.2, Material(1)))
            .unwrap();
        assert!(matches_query(water.0, water.1, "wetness film"));
        assert!(!matches_query(water.0, water.1, "wetness rig"));
        for (page, query) in [(6, "source IK hierarchy"), (7, "mounted tear repair")] {
            assert!(COMMANDS
                .iter()
                .any(|&(name, tags, action)| matches!(action,Page(i) if i==page)
                    && matches_query(name, tags, query)));
        }
    }
}

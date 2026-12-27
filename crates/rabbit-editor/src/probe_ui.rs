//! Explicit load fixture. Editing a control never initiates a load.
use eframe::egui::{self, RichText};
use rabbit_lab::probe::{ProbeAction, ProbeLab};
use rabbit_render::RenderResult;
use std::{collections::VecDeque, path::PathBuf, time::Instant};

pub(crate) struct ProbePanel {
    lab: ProbeLab,
    texture: Option<egui::TextureHandle>,
    previous: Instant,
    paused: bool,
    show_tool: bool,
    heatmap: bool,
    yaw: f32,
    zoom: f32,
    frames: u32,
    limit: Option<u32>,
    capture: Option<PathBuf>,
    error: Option<String>,
    exercise: bool,
    intervals: VecDeque<f64>,
    last_action: &'static str,
    peak_mm: f64,
    peak_n: f64,
    smoke_actions: u8,
}
const ACTIONS: [(ProbeAction, &str); 5] = [
    (ProbeAction::Press, "Press"),
    (ProbeAction::Pull, "Pull"),
    (ProbeAction::Pinch, "Pinch"),
    (ProbeAction::Tap, "Tap"),
    (ProbeAction::Release, "Release"),
];
impl ProbePanel {
    pub(crate) fn new(
        limit: Option<u32>,
        capture: Option<PathBuf>,
        exercise: bool,
    ) -> RenderResult<Self> {
        Ok(Self {
            lab: ProbeLab::new(768, 768)?,
            texture: None,
            previous: Instant::now(),
            paused: false,
            show_tool: true,
            heatmap: false,
            yaw: 0.25,
            zoom: 0.72,
            frames: 0,
            limit,
            capture,
            error: None,
            exercise,
            intervals: VecDeque::with_capacity(240),
            last_action: "Release",
            peak_mm: 0.,
            peak_n: 0.,
            smoke_actions: 0,
        })
    }
    fn trigger(&mut self, action: ProbeAction, label: &'static str) {
        match self.lab.trigger(action) {
            Ok(()) => {
                self.last_action = label;
                self.paused = false;
            }
            Err(e) => self.error = Some(e.to_string()),
        }
    }
    fn reset(&mut self) {
        match self.lab.reset() {
            Ok(()) => {
                self.error = None;
                self.peak_mm = 0.;
                self.peak_n = 0.;
                self.last_action = "Release";
            }
            Err(e) => self.error = Some(e.to_string()),
        }
    }
    fn capture(&mut self, ctx: &egui::Context, path: PathBuf) {
        ctx.request_screenshot(move |im| {
            let img = rabbit_render::RgbaImage {
                width: im.resolution()[0] as u32,
                height: im.resolution()[1] as u32,
                rgba: im.pixels().iter().flat_map(|x| x.to_array()).collect(),
            };
            if let Err(e) = img.save_png(&path) {
                eprintln!("probe screenshot: {e}");
            }
        });
    }
    fn frame(&mut self, ctx: &egui::Context, dt: f32) -> RenderResult<()> {
        self.lab.step(dt)?;
        self.lab
            .draw(self.yaw, self.zoom, self.heatmap, self.show_tool)?;
        super::upload_preview(
            ctx,
            &mut self.texture,
            "probe-preview",
            self.lab.renderer.capture()?,
        );
        Ok(())
    }
    pub(crate) fn panel(&mut self, ui: &mut egui::Ui, embedded: bool) -> bool {
        if self.limit.is_some_and(|n| self.frames >= n) {
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
            return false;
        }
        let now = Instant::now();
        let dt = (now - self.previous).as_secs_f32();
        self.previous = now;
        if self.frames >= 8 {
            if self.intervals.len() == 240 {
                self.intervals.pop_front();
            }
            self.intervals.push_back(f64::from(dt) * 1000.);
        }
        let mut back = false;
        let mut single = false;
        egui::Panel::top("probe.toolbar").show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                if embedded && ui.button("‹ Editor").clicked() {
                    back = true;
                }
                ui.strong("RabbitEngine");
                ui.separator();
                ui.strong("Tool Probe · Calf");
                ui.separator();
                if ui
                    .button(if self.paused { "Play" } else { "Pause" })
                    .clicked()
                {
                    self.paused = !self.paused;
                }
                if ui
                    .button("Step")
                    .on_hover_text("One fixed 120 Hz tick")
                    .clicked()
                {
                    self.paused = true;
                    single = true;
                }
                if ui.button("Reset field").clicked() {
                    self.reset();
                }
                ui.toggle_value(&mut self.show_tool, "Show tool")
                    .on_hover_text("Visibility only. The active load stays applied.");
                ui.toggle_value(&mut self.heatmap, "Deformation field")
                    .on_hover_text("Actual local indentation / displacement field.");
            });
        });
        if back {
            return true;
        }
        if self.exercise {
            match self.frames {
                5 => {
                    self.lab.params.duration_s = 0.25;
                    self.trigger(ProbeAction::Press, "Press");
                    self.smoke_actions |= 1;
                }
                24 => {
                    self.trigger(ProbeAction::Pull, "Pull");
                    self.smoke_actions |= 2;
                }
                43 => {
                    self.trigger(ProbeAction::Pinch, "Pinch");
                    self.smoke_actions |= 4;
                    self.heatmap = true;
                }
                62 => {
                    self.show_tool = false;
                    self.trigger(ProbeAction::Tap, "Tap");
                    self.smoke_actions |= 8;
                }
                81 => {
                    self.trigger(ProbeAction::Release, "Release");
                    self.smoke_actions |= 16;
                }
                95 => {
                    self.lab.params.duration_s = 1.5;
                    self.show_tool = true;
                    self.heatmap = false;
                    self.trigger(ProbeAction::Press, "Press");
                }
                155 => {
                    self.trigger(ProbeAction::Release, "Release");
                }
                _ => {}
            }
        }
        let info = self.lab.info();
        let measured = &info["metrics"];
        egui::Panel::bottom("probe.status").show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                let st = if self.paused {
                    "Paused"
                } else if measured["active"].as_bool().unwrap_or(false) {
                    "Load active"
                } else {
                    "Released / recovering"
                };
                ui.label(RichText::new(st).color(if self.paused {
                    super::workspace::MUTED
                } else {
                    super::workspace::GOOD
                }));
                ui.separator();
                ui.weak(format!(
                    "{} · {:.2} s",
                    self.last_action,
                    info["time_s"].as_f64().unwrap_or(0.)
                ));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.monospace(format!("{:.1} FPS", 1. / dt.max(0.001)))
                });
            })
        });
        egui::Panel::left("probe.controls").resizable(true).default_size(292.).size_range(255.0..=365.0).show(ui,|ui|egui::ScrollArea::vertical().show(ui,|ui|{
            ui.add_space(7.);ui.heading("Contact setup");
            ui.weak("Calf fixture · local surface");
            ui.label("Position along calf");
            ui.add(egui::Slider::new(&mut self.lab.params.position,0.15..=0.85).fixed_decimals(2)).on_hover_text("0 = ankle; 1 = knee. Next action only.");
            let mut degrees=self.lab.params.angle_rad.to_degrees();
            ui.label("Around calf");
            if ui.add(egui::Slider::new(&mut degrees,-180.0..=180.0).suffix("°")).changed(){self.lab.params.angle_rad=degrees.to_radians();}
            let mut depth=self.lab.params.depth_m*1000.;
            property_label(ui,"Travel","Press drives the tip inward. Pull requests outward travel. This is target travel, not measured indentation.");
            if ui.add(egui::Slider::new(&mut depth,0.0..=12.0).suffix(" mm")).changed(){self.lab.params.depth_m=depth*0.001;}
            property_label(ui,"Contact radius","Radius of the rounded contact tip; load is resolved on the local surface.");
            let mut radius=self.lab.params.radius_m*1000.;if ui.add(egui::Slider::new(&mut radius,9.0..=25.0).suffix(" mm")).changed(){self.lab.params.radius_m=radius*0.001;}
            property_label(ui,"Force limit","Requested force/traction cap. Read actual simulated force on the right.");
            ui.add(egui::Slider::new(&mut self.lab.params.strength_n,0.0..=20.0).suffix(" N"));
            property_label(ui,"Hold time","Press, pull and pinch automatically release after this interval. A tap is limited to 0.2 s.");
            ui.add(egui::Slider::new(&mut self.lab.params.duration_s,0.08..=3.).suffix(" s"));
            egui::CollapsingHeader::new("Pinch spacing").show(ui,|ui|{
                let mut spacing=self.lab.params.spacing_m*1000.;
                if ui.add(egui::Slider::new(&mut spacing,25.0..=75.0).suffix(" mm")).changed(){self.lab.params.spacing_m=spacing*0.001;}
            });
            ui.separator();ui.strong("Run one action");
            ui.weak("Settings above apply to the next load. Release is immediate.");
            ui.horizontal_wrapped(|ui|{
                for (a,l) in ACTIONS{if ui.button(l).clicked(){self.trigger(a,l);}}
            });
            if let Some(e)=&self.error{ui.colored_label(egui::Color32::LIGHT_RED,e);}
        }));
        egui::Panel::right("probe.readings")
            .default_size(245.)
            .size_range(210.0..=365.0)
            .resizable(true)
            .show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.add_space(7.);
                    ui.heading("Contact readings");
                    if measured["near_limit"].as_bool().unwrap_or(false) {
                        ui.colored_label(super::workspace::WARN, "Solver near deformation limit");
                    }
                    ui.weak("Live solver outputs");
                    ui.separator();
                    egui::Grid::new("probe.readings.grid")
                        .num_columns(2)
                        .show(ui, |ui| {
                            for (label, key, scale, unit) in [
                                ("Normal force", "normal_force_n", 1., "N"),
                                ("Traction force", "traction_force_n", 1., "N"),
                                ("Area", "contact_area_m2", 1e6, "mm²"),
                                ("Minimum gap", "min_gap_m", 1e3, "mm"),
                                ("Indentation", "max_indentation_m", 1e3, "mm"),
                                ("Outward lift", "max_lift_m", 1e3, "mm"),
                                ("Shear", "max_shear_m", 1e3, "mm"),
                                ("Load elapsed", "action_elapsed_s", 1., "s"),
                                ("Active tips", "active_tips", 1., ""),
                            ] {
                                ui.label(label);
                                ui.monospace(measured[key].as_f64().map_or_else(
                                    || "—".into(),
                                    |v| format!("{:.2} {unit}", v * scale),
                                ));
                                ui.end_row();
                            }
                        });
                    self.peak_mm = self
                        .peak_mm
                        .max(measured["max_indentation_m"].as_f64().unwrap_or(0.) * 1000.);
                    self.peak_n = self
                        .peak_n
                        .max(measured["normal_force_n"].as_f64().unwrap_or(0.));
                    ui.separator();
                    ui.strong("Session peak");
                    ui.monospace(format!("{:.2} mm  /  {:.2} N", self.peak_mm, self.peak_n));
                    ui.separator();
                    ui.strong("View");
                    ui.add(egui::Slider::new(&mut self.zoom, 0.68..=1.6).text("Zoom"));
                    if ui.button("Frame fixture").clicked() {
                        self.yaw = 0.25;
                        self.zoom = 0.72;
                    }
                    ui.weak("Drag image to orbit. Scroll to zoom.");
                })
            });
        let step = if single {
            1. / 120.
        } else if self.paused {
            0.
        } else {
            dt.min(0.1)
        };
        if self.error.is_none() {
            if let Err(e) = self.frame(ui.ctx(), step) {
                self.error = Some(e.to_string());
            }
        }
        egui::CentralPanel::default().show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.strong(if self.heatmap {
                    "Deformation field"
                } else {
                    "Surface appearance"
                });
                if self.heatmap {
                    ui.colored_label(egui::Color32::LIGHT_RED, "Red · indentation");
                    ui.colored_label(egui::Color32::LIGHT_BLUE, "Cyan · lift or shear");
                }
                ui.weak("Independent local fixture, not whole-body collision");
            });
            if let Some(t) = &self.texture {
                let d = ui.available_width().min(ui.available_height()).max(1.);
                ui.centered_and_justified(|ui| {
                    let r = ui.add(
                        egui::Image::new((t.id(), egui::vec2(d, d))).sense(egui::Sense::drag()),
                    );
                    if r.dragged() {
                        self.yaw = (self.yaw - ui.input(|i| i.pointer.delta().x) * 0.012
                            + std::f32::consts::PI)
                            .rem_euclid(std::f32::consts::TAU)
                            - std::f32::consts::PI;
                    }
                    if r.hovered() {
                        let scroll = ui.input(|i| i.smooth_scroll_delta.y);
                        self.zoom = (self.zoom * (scroll * 0.0018).exp()).clamp(0.68, 1.6);
                    }
                });
            }
        });
        self.frames += 1;
        if self.frames == self.limit.map_or(118, |n| 118.min(n.saturating_sub(3))) {
            if let Some(p) = self.capture.take() {
                self.capture(ui.ctx(), p);
            }
        }
        if self.limit.is_some_and(|n| self.frames >= n) {
            let p95 = super::workspace::percentile(&self.intervals, 0.95);
            println!(
                "{}",
                serde_json::json!({"editor":"tool-probe","frames":self.frames,"frame_interval_p95_ms":p95,"state":self.lab.info(),"exercise_actions":self.smoke_actions,"peak_mm":self.peak_mm,"peak_force_n":self.peak_n,"error":self.error})
            );
            if self.error.is_some()
                || self.exercise
                    && (self.smoke_actions != 31 || self.peak_mm <= 0. || self.peak_n <= 0.)
            {
                std::process::exit(2);
            }
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
        }
        ui.ctx().request_repaint();
        false
    }
}
fn property_label(ui: &mut egui::Ui, label: &str, help: &str) {
    ui.horizontal(|ui| {
        ui.label(label);
        ui.add(egui::Button::new("?").frame_when_inactive(false))
            .accessible_name(format!("Help: {label}"))
            .on_hover_text(help);
    });
}
impl eframe::App for ProbePanel {
    fn ui(&mut self, ui: &mut egui::Ui, _: &mut eframe::Frame) {
        self.panel(ui, false);
    }
}
pub fn run(args: impl Iterator<Item = String>) -> Result<(), Box<dyn std::error::Error>> {
    let (mut count, mut out, mut exercise, mut paused) = (None, None, false, false);
    let mut args = args.peekable();
    let mut size = [1440., 900.];
    while let Some(k) = args.next() {
        match k.as_str() {
            "--ui-size" => {
                let text = args.next().ok_or("missing --ui-size WIDTHxHEIGHT")?;
                let (w, h) = text.split_once('x').ok_or("use WIDTHxHEIGHT")?;
                let (w, h) = (w.parse::<u16>()?, h.parse::<u16>()?);
                if !(1030..=3840).contains(&w) || !(620..=2160).contains(&h) {
                    return Err("probe window size must be 1030..3840 x 620..2160 points".into());
                }
                size = [w as f32, h as f32];
            }
            "--frames" => {
                let n = args.next().ok_or("missing frame count")?.parse::<u32>()?;
                if !(4..=600).contains(&n) {
                    return Err("frames must be 4..600".into());
                }
                count = Some(n);
            }
            "--screenshot" => {
                out = Some(PathBuf::from(args.next().ok_or("missing screenshot path")?))
            }
            "--exercise" => exercise = true,
            "--paused" => paused = true,
            _ => return Err(format!("invalid probe option: {k}").into()),
        }
    }
    if exercise && count.is_some_and(|n| n < 170) {
        return Err("probe exercise needs at least 170 frames".into());
    }
    let mut panel = ProbePanel::new(count, out, exercise).map_err(|e| e.to_string())?;
    panel.paused = paused;
    let native = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size(size)
            .with_min_inner_size([1030., 620.]),
        renderer: eframe::Renderer::Glow,
        ..Default::default()
    };
    eframe::run_native(
        "RabbitEngine | Tool Probe",
        native,
        Box::new(move |cc| {
            super::workspace::configure(&cc.egui_ctx);
            Ok(Box::new(panel))
        }),
    )?;
    Ok(())
}

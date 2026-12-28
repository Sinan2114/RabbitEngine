use eframe::egui;
use rabbit_lab::local_asset_full::knit::KnitLab;
use rabbit_render::RenderResult;
use std::{path::PathBuf, time::Instant};

pub(crate) struct KnitPanel {
    lab: KnitLab,
    texture: Option<egui::TextureHandle>,
    prev: Instant,
    paused: bool,
    dirty: bool,
    start: Option<egui::Pos2>,
    error: Option<String>,
    frames: u32,
    limit: Option<u32>,
    capture: Option<PathBuf>,
    intervals: Vec<f32>,
    exercise: bool,
    viewport: Option<egui::Rect>,
    peak_mm: f32,
    passed: std::rc::Rc<std::cell::Cell<bool>>,
}
impl KnitPanel {
    pub(crate) fn new() -> RenderResult<Self> {
        Ok(Self {
            lab: KnitLab::new()?,
            texture: None,
            prev: Instant::now(),
            paused: false,
            dirty: true,
            start: None,
            error: None,
            frames: 0,
            limit: None,
            capture: None,
            intervals: Vec::new(),
            exercise: false,
            viewport: None,
            peak_mm: 0.,
            passed: Default::default(),
        })
    }
    pub(crate) fn panel(&mut self, ui: &mut egui::Ui, embedded: bool) -> bool {
        if self.limit.is_some_and(|n| self.frames >= n) {
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
            return false;
        }
        let now = Instant::now();
        let dt = (now - self.prev).as_secs_f32();
        self.prev = now;
        if self.limit.is_some() && self.frames >= 10 {
            self.intervals.push(dt * 1000.);
        }
        let mut back = false;
        egui::Panel::left("knit controls")
            .default_size(272.)
            .size_range(255.0..=340.)
            .show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.add_space(12.);
                    if embedded && ui.button("←  Back to editor").clicked() {
                        back = true;
                    }
                    ui.heading("Knit studio");
                    ui.weak("LOCAL_SAMPLE   /   Calf study");
                    ui.add_space(14.);
                    ui.horizontal(|ui| {
                        ui.toggle_value(&mut self.lab.automatic, "Auto pull");
                        ui.toggle_value(&mut self.paused, "Pause");
                        if ui.button("Reset").clicked() {
                            self.lab.reset();
                            self.lab.automatic = false;
                            self.dirty = true;
                        }
                    });
                    ui.add_space(8.);
                    ui.label("Drag the fabric to lift it. Release to relax.");
                    ui.weak("Right drag to orbit  ·  Scroll to zoom");
                    ui.add_space(8.);
                    let mm = self.lab.lift_mm();
                    ui.add(egui::ProgressBar::new(mm / 70.).text(format!("Lift   {mm:.1} mm")));
                    ui.add_space(16.);
                    ui.separator();
                    ui.strong("Material");
                    ui.horizontal(|ui| {
                        self.dirty |= ui
                            .selectable_value(&mut self.lab.ivory, false, "Graphite")
                            .changed();
                        self.dirty |= ui
                            .selectable_value(&mut self.lab.ivory, true, "Ivory")
                            .changed();
                    });
                    self.dirty |= ui
                        .add(egui::Slider::new(&mut self.lab.density, 0.0..=2.4).text("Density"))
                        .changed();
                    self.dirty |= ui
                        .add(egui::Slider::new(&mut self.lab.folds, 0.0..=1.6).text("Folds"))
                        .changed();
                    self.dirty |= ui.checkbox(&mut self.lab.wet, "Water droplets").changed();
                    ui.add_space(16.);
                    ui.separator();
                    ui.strong("Camera");
                    ui.horizontal_wrapped(|ui| {
                        for (label, y, span, yaw) in [
                            ("Full", 0.30, 0.44, -0.22),
                            ("Pull", 0.30, 0.225, -0.22),
                            ("Water", 0.38, 0.125, 0.),
                            ("Ankle", 0.18, 0.15, 0.15),
                        ] {
                            if ui.button(label).clicked() {
                                self.lab.focus = y;
                                self.lab.span = span;
                                self.lab.yaw = yaw;
                                self.dirty = true;
                            }
                        }
                    });
                    self.dirty |= ui
                        .add(egui::Slider::new(&mut self.lab.focus, 0.13..=0.47).text("Height"))
                        .changed();
                    self.dirty |= ui
                        .add(egui::Slider::new(&mut self.lab.span, 0.09..=0.50).text("Span"))
                        .changed();
                    self.dirty |= ui
                        .add(egui::Slider::new(&mut self.lab.yaw, -1.35..=1.35).text("Orbit"))
                        .changed();
                    ui.add_space(18.);
                    ui.weak("Fixed pose   /   120 Hz membrane");
                    ui.weak("Surface droplets   /   procedural");
                    if let Some(e) = &self.error {
                        ui.colored_label(egui::Color32::LIGHT_RED, e);
                    }
                });
            });
        if !self.paused || self.dirty {
            let step = if self.paused {
                0.
            } else if self.limit.is_some() {
                1. / 30.
            } else {
                dt
            };
            match self.lab.advance(step).and_then(|_| self.lab.render()) {
                Ok(frame) => {
                    crate::upload_preview(ui.ctx(), &mut self.texture, "knit", frame);
                    self.error = None;
                }
                Err(e) => {
                    self.error = Some(e.to_string());
                    self.paused = true;
                }
            }
            self.dirty = false;
        }
        egui::CentralPanel::default().show(ui, |ui| {
            if let Some(t) = &self.texture {
                let d = ui.available_width().min(ui.available_height()).max(32.);
                ui.vertical_centered(|ui| {
                    let res = ui.add(
                        egui::Image::new((t.id(), egui::vec2(d, d))).sense(egui::Sense::drag()),
                    );
                    self.viewport = Some(res.rect);
                    if let Some([x, y]) = self.lab.grip_uv() {
                        let point = res.rect.min + egui::vec2(x * d, y * d);
                        let painter = ui.painter().with_clip_rect(res.rect);
                        painter.circle_stroke(
                            point,
                            7.,
                            (3., egui::Color32::from_black_alpha(130)),
                        );
                        painter.circle_stroke(point, 7., (1.5, egui::Color32::WHITE));
                        painter.circle_filled(point, 1.8, egui::Color32::WHITE);
                    }
                    if res.hovered() {
                        let z = ui.input(|i| i.smooth_scroll_delta.y);
                        if z != 0. {
                            self.lab.span = (self.lab.span * (-z * 0.003).exp()).clamp(0.09, 0.50);
                            self.dirty = true;
                        }
                    }
                    if res.dragged_by(egui::PointerButton::Secondary) {
                        self.lab.yaw = (self.lab.yaw - ui.input(|i| i.pointer.delta().x) * 0.008)
                            .clamp(-1.35, 1.35);
                        self.dirty = true;
                    }
                    if res.drag_started_by(egui::PointerButton::Primary) {
                        if let Some(pos) = ui.input(|i| i.pointer.press_origin()) {
                            let q = (pos - res.rect.min) / d;
                            if self.lab.pick([q.x, q.y]) {
                                self.start = Some(pos);
                                self.paused = false;
                            }
                        }
                    }
                    if let (Some(start), Some(pos)) = (self.start, res.interact_pointer_pos()) {
                        let distance = pos.distance(start) * self.lab.span / d;
                        if let Err(e) = self.lab.drag(distance) {
                            self.error = Some(e.to_string());
                        }
                    }
                    if self.start.is_some() && !ui.input(|i| i.pointer.primary_down()) {
                        self.start = None;
                        self.lab.release();
                    }
                });
            }
        });
        self.frames += 1;
        if let Some(n) = self.limit {
            if self.exercise {
                self.peak_mm = self.peak_mm.max(self.lab.lift_mm());
            }
            if self.frames == n - 2 {
                if let Some(path) = self.capture.take() {
                    ui.ctx().request_screenshot(move |im| {
                        let rgba = im.pixels().iter().flat_map(|x| x.to_array()).collect();
                        let img = rabbit_render::RgbaImage {
                            width: im.resolution()[0] as u32,
                            height: im.resolution()[1] as u32,
                            rgba,
                        };
                        if let Err(e) = img.save_png(path) {
                            eprintln!("knit screenshot: {e}");
                        }
                    });
                }
            }
            if self.frames >= n {
                let ok = if self.exercise {
                    println!(
                        "pointer: peak_mm={} released_mm={}",
                        self.peak_mm,
                        self.lab.lift_mm()
                    );
                    self.peak_mm > 48. && self.lab.lift_mm() < 0.1 && self.start.is_none()
                } else {
                    true
                };
                self.passed.set(ok && self.error.is_none());
                self.intervals.sort_by(f32::total_cmp);
                let p95 = self
                    .intervals
                    .get((self.intervals.len() * 95).div_ceil(100).saturating_sub(1));
                println!(
                    "knit: {} frames={} samples={} p95_ms={:?} error={:?}",
                    self.lab.adapter(),
                    self.frames,
                    self.intervals.len(),
                    p95,
                    self.error
                );
                ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
            }
        }
        if !self.paused || self.dirty || self.limit.is_some() {
            ui.ctx().request_repaint();
        }
        back
    }
}
impl eframe::App for KnitPanel {
    fn raw_input_hook(&mut self, _: &egui::Context, input: &mut egui::RawInput) {
        if !self.exercise {
            return;
        }
        let Some(rect) = self.viewport else { return };
        if !(4..=36).contains(&self.frames) {
            return;
        }
        let t = ((self.frames as f32 - 5.) / 12.).clamp(0., 1.);
        let pos = rect.min + egui::vec2(rect.width() * (0.565 + 0.18 * t), rect.height() * 0.5);
        input.events.push(egui::Event::PointerMoved(pos));
        if self.frames == 5 || self.frames == 36 {
            input.events.push(egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed: self.frames == 5,
                modifiers: Default::default(),
            });
        }
    }
    fn ui(&mut self, ui: &mut egui::Ui, _: &mut eframe::Frame) {
        self.panel(ui, false);
    }
}
pub fn run(mut args: impl Iterator<Item = String>) -> Result<(), Box<dyn std::error::Error>> {
    let mut limit = None;
    let mut capture = None;
    let mut exercise = false;
    while let Some(k) = args.next() {
        match k.as_str() {
            "--exercise" => exercise = true,
            "--frames" => {
                let n = args.next().ok_or("missing frame count")?.parse::<u32>()?;
                if !(4..=600).contains(&n) {
                    return Err("frames must be 4..600".into());
                }
                limit = Some(n);
            }
            "--screenshot" => {
                capture = Some(PathBuf::from(args.next().ok_or("missing screenshot path")?))
            }
            _ => return Err(format!("invalid knit option {k}").into()),
        }
    }
    if capture.is_some() && limit.is_none() {
        return Err("--screenshot requires --frames".into());
    }
    if exercise && limit.unwrap_or_default() < 96 {
        return Err("--exercise requires at least 96 frames".into());
    }
    let mut panel = KnitPanel::new().map_err(|e| e.to_string())?;
    let passed = panel.passed.clone();
    panel.exercise = exercise;
    panel.lab.automatic = !exercise;
    panel.limit = limit;
    panel.capture = capture;
    let native = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1130., 845.])
            .with_min_inner_size([760., 520.]),
        renderer: eframe::Renderer::Glow,
        ..Default::default()
    };
    eframe::run_native(
        "RabbitEngine | Knit studio",
        native,
        Box::new(move |cc| {
            crate::workspace::configure(&cc.egui_ctx);
            Ok(Box::new(panel))
        }),
    )?;
    if limit.is_some() && !passed.get() {
        return Err("knit run incomplete or failed".into());
    }
    Ok(())
}

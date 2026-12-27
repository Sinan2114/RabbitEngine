//! Dedicated close-up workspace; can be opened from the regular editor without losing its scene.
use eframe::egui::{self, RichText};
use rabbit_lab::{
    band_protocol::{LOADED, LOWER, UPPER, YAW},
    elastic_band::ElasticBandLab,
};
use rabbit_render::RenderResult;
use std::{path::PathBuf, time::Instant};

pub(crate) struct BandPanel {
    lab: ElasticBandLab,
    texture: Option<egui::TextureHandle>,
    previous: Instant,
    paused: bool,
    heatmap: bool,
    show_band: bool,
    lock_fit: bool,
    free_length_m: f32,
    yaw: f32,
    zoom: f32,
    speed: f32,
    frames: u32,
    limit: Option<u32>,
    error: Option<String>,
    capture: Option<PathBuf>,
    smoke: bool,
    time: f32,
    intervals: Vec<f64>,
    work_ms: f64,
}
impl BandPanel {
    pub(crate) fn new(
        limit: Option<u32>,
        capture: Option<PathBuf>,
        smoke: bool,
    ) -> RenderResult<Self> {
        let mut lab = ElasticBandLab::new(768, 768)?;
        lab.params.position = LOWER;
        lab.params.tightness = LOADED;
        // Start on a settled shape. Release immediately shows the recovery transient.
        for _ in 0..8 {
            lab.step(1. / 16.)?;
        }
        let free_length_m = rabbit_lab::band_protocol::free_length(&lab);
        Ok(Self {
            lab,
            lock_fit: true,
            free_length_m,
            texture: None,
            previous: Instant::now(),
            paused: false,
            heatmap: false,
            show_band: true,
            yaw: YAW,
            zoom: 1.,
            speed: 1.,
            frames: 0,
            limit,
            error: None,
            capture,
            smoke,
            time: 0.,
            intervals: Vec::new(),
            work_ms: 0.,
        })
    }
    fn capture(&mut self, ctx: &egui::Context, path: PathBuf) {
        ctx.request_screenshot(move |im| {
            let rgba = im.pixels().iter().flat_map(|x| x.to_array()).collect();
            let img = rabbit_render::RgbaImage {
                width: im.resolution()[0] as u32,
                height: im.resolution()[1] as u32,
                rgba,
            };
            if let Err(e) = img.save_png(&path) {
                eprintln!("band screenshot: {e}");
            }
        });
    }
    fn frame(&mut self, ctx: &egui::Context, dt: f32) -> RenderResult<()> {
        if dt > 0. {
            self.lab.step(dt)?;
            self.time += dt;
        }
        self.lab
            .draw_with_band(self.yaw, self.zoom, self.heatmap, self.show_band)?;
        let mut cap = self.lab.renderer.capture()?;
        for p in cap.rgba.chunks_exact_mut(4) {
            p[3] = 255;
        }
        let image = egui::ColorImage::from_rgba_unmultiplied(
            [cap.width as usize, cap.height as usize],
            &cap.rgba,
        );
        match &mut self.texture {
            Some(t) => t.set(image, egui::TextureOptions::LINEAR),
            None => {
                self.texture =
                    Some(ctx.load_texture("band-frame", image, egui::TextureOptions::LINEAR))
            }
        }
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
                self.intervals.remove(0);
            }
            self.intervals.push(f64::from(dt) * 1000.);
        }
        let mut back = false;
        let mut single = false;
        let mut reset = false;
        egui::Panel::top("band.toolbar").show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                if embedded && ui.button("‹ Editor").clicked() {
                    back = true;
                }
                ui.label(RichText::new("RabbitEngine").strong().size(18.));
                ui.separator();
                ui.strong("Elastic Band Lab");
                ui.separator();
                if ui
                    .button(if self.paused { "Play" } else { "Pause" })
                    .clicked()
                {
                    self.paused = !self.paused;
                }
                if ui.button("Step 1/120 s").clicked() {
                    self.paused = true;
                    single = true;
                }
                if ui.button("Reset to rest").clicked() {
                    reset = true;
                }
                ui.separator();
                ui.toggle_value(&mut self.show_band, "Show band mesh")
                    .on_hover_text("Hide the rubber, not its load. Inspect the skin underneath.");
                ui.toggle_value(&mut self.heatmap, "Deformation field")
                    .on_hover_text("Red: indentation; cyan: outward bulge.");
            });
        });
        crate::field_guide::pinned(ui.ctx());
        if back {
            return true;
        }
        if self.smoke {
            match self.frames {
                4 => self.lab.params.position = UPPER,
                8 => self.lab.params.tightness = 0.,
                14 => {
                    self.lab.params.tightness = LOADED;
                    self.heatmap = true;
                }
                18 => self.show_band = false,
                21 => self.show_band = true,
                22 => self.heatmap = false,
                _ => {}
            }
        }
        let initial = self.lab.params;
        let state = self.lab.info();
        egui::Panel::left("band.controls")
            .default_size(272.)
            .size_range(245.0..=365.)
            .resizable(true)
            .show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| {
                    ui.add_space(8.);
                    ui.heading("Band fixture");
                    ui.weak("Calf section · axial contact");
                    ui.add_space(6.);
                    ui.label("Position · ankle to knee");
                    ui.add(
                        egui::Slider::new(&mut self.lab.params.position, 0.15..=0.85)
                            .fixed_decimals(2),
                    );
                    ui.horizontal(|ui| {
                        if ui.button("Lower calf").clicked() {
                            self.lab.params.position = LOWER;
                        }
                        if ui.button("Upper calf").clicked() {
                            self.lab.params.position = UPPER;
                        }
                    });
                    ui.checkbox(&mut self.lock_fit, "Keep free length while sliding");
                    ui.add_space(6.);
                    ui.label("Circumference reduction");
                    let mut pct = self.lab.params.tightness * 100.;
                    if ui
                        .add(egui::Slider::new(&mut pct, 0.0..=50.).suffix("%"))
                        .changed()
                    {
                        self.lab.params.tightness = pct / 100.;
                    }
                    ui.horizontal(|ui| {
                        if ui.button("Tighten").clicked() {
                            self.lab.params.tightness = LOADED;
                        }
                        if ui.button("Release").clicked() {
                            self.lab.params.tightness = 0.;
                        }
                    });
                    ui.horizontal(|ui| {
                        ui.label("Band width");
                        crate::field_guide::hint(
                            ui,
                            crate::field_guide::Field::Width,
                            f64::from(self.lab.params.width_m) * 1000.,
                            35.,
                        );
                    });
                    let mut mm = self.lab.params.width_m * 1000.;
                    if ui
                        .add(egui::Slider::new(&mut mm, 8.0..=55.).suffix(" mm"))
                        .changed()
                    {
                        self.lab.params.width_m = mm * 0.001;
                    }
                    ui.horizontal(|ui| {
                        ui.label("Elastic stiffness");
                        crate::field_guide::hint(
                            ui,
                            crate::field_guide::Field::Stiffness,
                            self.lab.params.stiffness_n.into(),
                            30.,
                        );
                    });
                    ui.add(
                        egui::Slider::new(&mut self.lab.params.stiffness_n, 5.0..=100.)
                            .suffix(" N"),
                    );
                    ui.add_space(8.);
                    ui.separator();
                    ui.heading("Readings");
                    let m = &state["metrics"];
                    egui::Grid::new("band.metrics")
                        .striped(true)
                        .show(ui, |ui| {
                            for (label, key, scale, unit) in [
                                ("Mean pressure", "pressure_pa", 0.001, "kPa"),
                                ("Local indentation", "indentation_m", 1000., "mm"),
                                ("Largest groove", "max_indentation_m", 1000., "mm"),
                                ("Rim bulge", "max_bulge_m", 1000., "mm"),
                                ("Band tension", "tension_n", 1., "N"),
                                ("Elastic strain", "strain", 100., "%"),
                                ("Contact load¹", "contact_force_n", 1., "N"),
                                ("Volume residual", "volume_change_m3", 1e6, "mL"),
                                ("Rest circumference", "rest_circumference_m", 1000., "mm"),
                            ] {
                                ui.label(label);
                                if let Some(n) = m[key].as_f64() {
                                    ui.monospace(format!("{:.2} {unit}", n * scale));
                                } else {
                                    ui.weak("—");
                                }
                                ui.end_row();
                            }
                        });
                    ui.small("¹ Integrated load magnitude, not net vector force.");
                    ui.separator();
                    ui.heading("View");

                    ui.add(
                        egui::Slider::new(
                            &mut self.yaw,
                            -std::f32::consts::PI..=std::f32::consts::PI,
                        )
                        .text("Orbit"),
                    );
                    ui.add(egui::Slider::new(&mut self.zoom, 0.68..=1.6).text("Zoom"));
                    ui.add(egui::Slider::new(&mut self.speed, 0.1..=1.5).text("Speed"));
                    ui.small(format!(
                        "Simulation {:.2} s  ·  work {:.1} ms",
                        self.time, self.work_ms
                    ));
                });
            });
        if self.lab.params.tightness != initial.tightness || !self.lock_fit {
            self.free_length_m = rabbit_lab::band_protocol::free_length(&self.lab);
        } else if self.lab.params.position != initial.position {
            self.lab.params.tightness = rabbit_lab::band_protocol::fit_at(
                &self.lab,
                self.lab.params.position,
                self.free_length_m,
            );
        }
        if reset {
            self.lab.params.tightness = 0.;
            self.lab.params.position = LOWER;
            self.time = 0.;
            self.free_length_m = rabbit_lab::band_protocol::free_length(&self.lab);
            if let Err(e) = self.lab.reset() {
                self.error = Some(e.to_string());
            }
        }
        let step = if single {
            1. / 120.
        } else if self.paused {
            0.
        } else {
            (dt.min(0.1) * self.speed).min(0.20)
        };
        let work = Instant::now();
        if self.error.is_none() {
            if let Err(e) = self.frame(ui.ctx(), step) {
                self.error = Some(e.to_string());
            }
        }
        self.work_ms = work.elapsed().as_secs_f64() * 1000.;
        egui::CentralPanel::default().show(ui, |ui| {
            if let Some(e) = &self.error {
                ui.colored_label(egui::Color32::LIGHT_RED, format!("Render stopped: {e}"));
                return;
            }
            ui.horizontal_wrapped(|ui| {
                ui.strong(if self.heatmap {
                    "Deformation field"
                } else {
                    "Calf contact"
                });
                ui.weak(
                    state["source"]
                        .as_str()
                        .unwrap_or("LocalAsset-aligned neutral proxy"),
                );
            });
            if self.heatmap {
                ui.weak("Red = indentation  /  cyan = outward bulge");
            } else {
                ui.weak("Drag vertically to slide the band. Orbit to inspect the silhouette.");
            }
            if let Some(t) = &self.texture {
                let d = ui.available_width().min(ui.available_height()).max(32.);
                ui.vertical_centered(|ui| {
                    let picture =
                        egui::Image::new((t.id(), egui::vec2(d, d))).sense(egui::Sense::drag());
                    if ui.add(picture).dragged() {
                        let dy = ui.input(|i| i.pointer.delta().y);
                        self.lab.params.position =
                            (self.lab.params.position - dy / d).clamp(0.15, 0.85);
                        if self.lock_fit {
                            self.lab.params.tightness = rabbit_lab::band_protocol::fit_at(
                                &self.lab,
                                self.lab.params.position,
                                self.free_length_m,
                            );
                        } else {
                            self.free_length_m = rabbit_lab::band_protocol::free_length(&self.lab);
                        }
                    }
                });
            }
        });
        self.frames += 1;
        if self.frames
            == self
                .limit
                .map_or(48, |n| 48.min(n.saturating_sub(3)).max(1))
        {
            if let Some(path) = self.capture.take() {
                self.capture(ui.ctx(), path);
            }
        }
        if self.limit.is_some_and(|x| self.frames >= x) {
            let mut s = self.intervals.clone();
            s.sort_by(f64::total_cmp);
            let p95 = s.get((s.len() as f64 * 0.95).ceil().max(1.) as usize - 1);
            println!(
                "{}",
                serde_json::json!({"editor":"elastic-band","frames":self.frames,"frame_interval_p95_ms":p95,"state":self.lab.info(),"error":self.error})
            );
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
        }
        if !self.paused || self.limit.is_some() {
            ui.ctx().request_repaint();
        }
        false
    }
}
impl eframe::App for BandPanel {
    fn ui(&mut self, ui: &mut egui::Ui, _: &mut eframe::Frame) {
        self.panel(ui, false);
    }
}
pub fn run(args: impl Iterator<Item = String>) -> Result<(), Box<dyn std::error::Error>> {
    let (mut count, mut out, mut smoke, mut paused) = (None, None, false, false);
    let mut args = args.peekable();
    while let Some(k) = args.next() {
        match k.as_str() {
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
            "--exercise" => smoke = true,
            "--paused" => paused = true,
            _ => return Err(format!("invalid elastic band editor option: {k}").into()),
        }
    }
    let mut lab = BandPanel::new(count, out, smoke).map_err(|e| e.to_string())?;
    lab.paused = paused;
    let native = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1120., 835.])
            .with_min_inner_size([780., 560.]),
        renderer: eframe::Renderer::Glow,
        ..Default::default()
    };
    eframe::run_native(
        "RabbitEngine | Elastic Band Lab",
        native,
        Box::new(move |cc| {
            crate::workspace::configure(&cc.egui_ctx);
            Ok(Box::new(lab))
        }),
    )?;
    Ok(())
}

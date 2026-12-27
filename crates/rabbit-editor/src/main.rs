use eframe::egui::{self};
mod band_ui;
mod c2_report;
mod camera_rig;
mod character_ui;
mod field_guide;
mod holdout;
mod measured;
mod model_tool_ui;
mod physics_lab;
mod physics_ui;
mod probe_ui;
mod scene;
mod sweep;
mod sweep_ui;
mod ux_smoke;
mod view_modes;
mod workbench;
mod workspace;
use rabbit_body::{BodyEquipment, BodyMotion, TissueZone};

use rabbit_lab::full::FullParams;
use rabbit_render::RenderResult;
use scene::{Asset, Scene};
use std::{collections::VecDeque, time::Instant};

struct Editor {
    scene: Scene,
    band_panel: Option<Box<band_ui::BandPanel>>,
    probe_panel: Option<Box<probe_ui::ProbePanel>>,
    body_editor: character_ui::CharacterPanel,
    body_smoke: bool,
    lab: physics_lab::Lab,
    measured: measured::Measured,
    c2: c2_report::C2State,
    sweep: sweep::Sweep,
    ux_smoke: bool,
    ux_show_modes: bool,
    sweep_smoke: bool,
    sweep_smoke_reported: bool,
    physics_smoke: bool,
    physics_exported: bool,
    physics_reported: bool,
    physics_peak_view: bool,
    physics_profile_smoke: bool,
    asset_error: Option<String>,
    texture: Option<egui::TextureHandle>,
    compare: bool,
    compare_channel: rabbit_render::MaterialChannel,
    compare_texture: Option<egui::TextureHandle>,
    compare_ms: f64,
    running: bool,
    speed: f32,
    camera: camera_rig::CameraRig,
    rendered_camera: rabbit_render::Camera,
    camera_smoke: bool,
    tool_smoke: Option<rabbit_lab::model_contact::ContactTool>,
    tool_macro: bool,
    tool_ui: model_tool_ui::ModelToolUi,
    acceleration: [f64; 3],
    zone: TissueZone,
    previous: Instant,
    carry: f64,
    frame_ms: f64,
    work_ms: f64,
    fps: f64,
    logs: VecDeque<(bool, String)>,
    frames: u32,
    max_frames: Option<u32>,
    screenshot: Option<std::path::PathBuf>,
    samples_ms: VecDeque<f64>,
    exercise: bool,
    hair_smoke: bool,
    hair_motion_smoke: bool,
    hair_motion_smoke_detail: Option<rabbit_body::Detail>,
    panels: workspace::Panels,
    timings: workspace::Timings,
    render_options: rabbit_render::RenderOptions,
    capture_reports: std::sync::Arc<std::sync::Mutex<Vec<(bool, String)>>>,
}
impl Editor {
    fn new(
        max_frames: Option<u32>,
        asset: Asset,
        retarget: bool,
        detail: Option<rabbit_body::Detail>,
        strict: bool,
    ) -> RenderResult<Self> {
        let mut p = Scene::params_for_asset(asset, FullParams::default());
        if let Some(detail) = detail {
            p.detail = detail;
        }
        let (scene, load_error) = match Scene::new(asset, p, retarget) {
            Ok(s) => (s, None),
            Err(e) if !strict && asset == Asset::LegacyModel => (
                Scene::new(
                    Asset::Cc0,
                    Scene::params_for_asset(Asset::Cc0, FullParams::default()),
                    true,
                )?,
                Some(e.to_string()),
            ),
            Err(e) => return Err(e),
        };
        let running = scene.retarget;
        let mut editor = Self {
            scene,
            band_panel: None,
            probe_panel: None,
            body_editor: Default::default(),
            body_smoke: false,
            lab: Default::default(),
            measured: Default::default(),
            c2: Default::default(),
            sweep: Default::default(),
            ux_smoke: false,
            ux_show_modes: false,
            sweep_smoke: false,
            sweep_smoke_reported: false,
            physics_smoke: false,
            physics_exported: false,
            physics_reported: false,
            physics_peak_view: false,
            physics_profile_smoke: false,
            asset_error: load_error.clone(),
            texture: None,
            compare: false,
            compare_channel: rabbit_render::MaterialChannel::TissueTransfer,
            compare_texture: None,
            compare_ms: 0.,
            running,
            speed: 1.0,
            camera: Default::default(),
            rendered_camera: camera_rig::CameraRig::default().pose.camera(),
            camera_smoke: false,
            tool_smoke: None,
            tool_macro: false,
            tool_ui: Default::default(),
            acceleration: [0.; 3],
            zone: TissueZone::LeftChest,
            previous: Instant::now(),
            carry: 0.,
            frame_ms: 0.,
            work_ms: 0.,
            fps: 0.,
            logs: VecDeque::new(),
            frames: 0,
            max_frames,
            screenshot: None,
            samples_ms: VecDeque::with_capacity(240),
            exercise: false,
            hair_smoke: false,
            hair_motion_smoke: false,
            hair_motion_smoke_detail: None,
            panels: workspace::Panels::default(),
            timings: workspace::Timings::default(),
            render_options: Default::default(),
            capture_reports: Default::default(),
        };
        editor.reset_camera();
        editor.log(
            false,
            format!(
                "Renderer initialized: {}",
                editor.scene.renderer().adapter().name
            ),
        );
        editor.log(
            false,
            format!("Scene opened: {}", editor.scene.asset.label()),
        );
        if let Some(err) = load_error {
            editor.log(
                true,
                format!("Local LocalAsset unavailable; using CC0: {err}"),
            );
        }
        Ok(editor)
    }
    fn log(&mut self, error: bool, message: String) {
        if self.logs.len() >= 128 {
            self.logs.pop_front();
        }
        self.logs.push_back((error, message));
    }
    fn handle(&mut self, result: RenderResult<()>, label: &str) {
        match result {
            Ok(()) => self.log(false, label.into()),
            Err(e) => {
                self.running = false;
                self.log(true, format!("{label}: {e}"));
            }
        }
    }
    fn reset(&mut self, mut params: FullParams) {
        self.cancel_lab();
        params.external_accel_m_s2 = [0.; 3];
        self.clear_body_reference();
        let floor = self.scene.floor_visible();
        let cadence = self.scene.rig().walk_frequency_hz();
        let shape = self.scene.body_shape();
        let attachment = self.scene.rig().attachment_metrics(self.zone).is_some();
        let hair = self.scene.hair_enabled();
        let cloth = self.scene.cloth_enabled();
        let hair_dynamics = self.scene.hair_dynamics_enabled();
        match Scene::new(self.scene.asset, params, self.scene.retarget).and_then(|mut s| {
            if s.asset.is_local() {
                s.set_floor_visible(floor)?;
                if s.asset.is_local_asset() {
                    s.set_body_shape(shape)?;
                }
            }
            s.rig_mut().set_walk_frequency_hz(cadence)?;
            if attachment {
                let a = rabbit_body::TissueAttachments::for_profile(s.rig().anatomy());
                s.rig_mut().set_tissue_attachments(Some(a))?;
            }
            s.set_hair(hair)?;
            if s.cloth_available() {
                s.set_cloth_enabled(cloth)?;
            }
            s.set_hair_dynamics(hair_dynamics)?;
            Ok(s)
        }) {
            Ok(s) => {
                self.scene = s;
                self.tool_ui = Default::default();
                self.acceleration = [0.; 3];
                self.carry = 0.;
                self.log(false, "Scene reset".into());
            }
            Err(e) => self.log(true, format!("Scene reset failed: {e}")),
        }
    }
    fn step(&mut self, dt: f64, ctx: &egui::Context) -> RenderResult<()> {
        let sim_start = Instant::now();
        if self.running {
            self.carry = (self.carry + dt.min(0.1) * f64::from(self.speed)).min(8. / 120.);
            while self.carry >= 1. / 120. {
                self.advance_tick()?;
                self.carry -= 1. / 120.;
                if !self.running {
                    self.carry = 0.;
                    break;
                }
            }
        }
        self.timings.sim_ms = sim_start.elapsed().as_secs_f64() * 1000.;
        let visual_start = Instant::now();
        self.scene.update_visual()?;
        self.timings.visual_ms = visual_start.elapsed().as_secs_f64() * 1000.;
        let submit_start = Instant::now();
        if self.running && self.render_options.wet.load > 0. {
            self.render_options.wet.elapsed_s =
                (self.render_options.wet.elapsed_s + dt.min(0.1) as f32 * self.speed).min(86400.);
        }
        self.sync_camera_mode();
        let cam = self.camera.pose.camera();
        self.rendered_camera = cam;
        self.scene.draw_camera(cam, self.render_options)?;
        self.timings.submit_ms = submit_start.elapsed().as_secs_f64() * 1000.;
        let read_start = Instant::now();
        let capture = self.scene.renderer().capture()?;
        self.timings.read_ms = read_start.elapsed().as_secs_f64() * 1000.;
        if self.frames.is_multiple_of(60) {
            self.timings.gpu_ms = self.scene.renderer().pass_ms()?;
        }
        let transfer_start = Instant::now();
        upload_preview(ctx, &mut self.texture, "engine-preview", capture);
        self.timings.transfer_ms = transfer_start.elapsed().as_secs_f64() * 1000.;
        if self.compare {
            let start = Instant::now();
            if !view_modes::available(
                self.compare_channel,
                self.scene.asset,
                self.scene.hair_enabled(),
            ) {
                self.compare_channel = rabbit_render::MaterialChannel::WorldNormal;
            }
            if let Some(reference) = &mut self.body_editor.reference {
                let key = character_ui::ReferenceKey::new(
                    self.camera.pose,
                    self.scene.floor_visible(),
                    self.render_options,
                );
                if self.body_editor.reference_key != Some(key) || self.compare_texture.is_none() {
                    reference.head_view = self.scene.head_view;
                    reference.set_floor_visible(self.scene.floor_visible())?;
                    reference.draw_camera(cam, self.render_options)?;
                    upload_preview(
                        ctx,
                        &mut self.compare_texture,
                        "engine-compare",
                        reference.renderer().capture()?,
                    );
                    self.body_editor.reference_key = Some(key);
                }
            } else {
                self.scene.draw_camera(
                    cam,
                    rabbit_render::RenderOptions {
                        channel: self.compare_channel,
                        ..self.render_options
                    },
                )?;
                upload_preview(
                    ctx,
                    &mut self.compare_texture,
                    "engine-compare",
                    self.scene.renderer().capture()?,
                );
            }
            self.compare_ms = start.elapsed().as_secs_f64() * 1000.;
        } else if self.compare_texture.is_some() {
            self.compare_texture = None;
            self.compare_ms = 0.;
        }
        Ok(())
    }
    fn advance_tick(&mut self) -> RenderResult<()> {
        if let Some(cmd) = self.lab.command() {
            self.scene.p.external_accel_m_s2 = cmd.accel;
            self.scene.p.motion = cmd.motion;
            self.acceleration = cmd.accel;
            let target = self
                .lab
                .trial
                .as_ref()
                .ok_or("missing active trial")?
                .config
                .target;
            self.scene.rig_mut().set_zone_load(target, cmd.load)?;
            let start = Instant::now();
            self.scene.tick()?;
            let solver_ms = start.elapsed().as_secs_f64() * 1000.;
            let m = self.scene.rig().body_metrics();
            if let Some(trial) = &mut self.lab.trial {
                trial.record(m, solver_ms);
            }
            if !self.lab.active() {
                self.running = false;
                self.scene
                    .rig_mut()
                    .set_zone_load(target, rabbit_body::ZoneLoad::None)?;
                self.acceleration = [0.; 3];
                self.scene.p.external_accel_m_s2 = [0.; 3];
                self.scene.rig_mut().set_base_acceleration_m_s2([0.; 3])?;
                self.log(false, "Physics trial completed; final pose frozen".into());
            }
            Ok(())
        } else {
            self.scene.tick()
        }
    }
    fn cancel_lab(&mut self) {
        if self.lab.active() {
            if let Some(t) = &self.lab.trial {
                let target = t.config.target;
                let _ = self
                    .scene
                    .rig_mut()
                    .set_zone_load(target, rabbit_body::ZoneLoad::None);
            }
            self.lab.cancel();
            self.acceleration = [0.; 3];
            self.scene.p.external_accel_m_s2 = [0.; 3];
            let _ = self.scene.rig_mut().set_base_acceleration_m_s2([0.; 3]);
            self.running = false;
            self.log(false, "Physics trial cancelled".into());
        }
    }
    fn p95(&self) -> f64 {
        workspace::percentile(&self.samples_ms, 0.95)
    }
    fn exercise_controls(&mut self) -> RenderResult<()> {
        match self.frames {
            4 => {
                self.running = false;
                self.scene.p.motion = BodyMotion::Stand;
                self.scene.tick()?;
            }
            5 => {
                self.acceleration = [0., 2., 4.];
                self.scene.p.external_accel_m_s2 = self.acceleration;
                self.scene
                    .rig_mut()
                    .set_base_acceleration_m_s2(self.acceleration)?;
                self.scene.tick()?;
                if self.scene.rig().body_metrics().external_acceleration_m_s2 != self.acceleration {
                    return Err("acceleration not applied".into());
                }
                let mut p = self.scene.rig().tissue_parameters(self.zone);
                p.damping_ratio = 0.65;
                self.scene.rig_mut().set_tissue_parameters(self.zone, p)?;
                if self.scene.rig().tissue_parameters(self.zone) != p {
                    return Err("tissue parameter not applied".into());
                }
            }
            6 => {
                self.scene.set_equipment(BodyEquipment::Cloth)?;
                for _ in 0..8 {
                    self.scene.tick()?;
                }
                if self.scene.rig().equipment() != BodyEquipment::Cloth {
                    return Err("equipment not applied".into());
                }
            }
            9 if self.hair_motion_smoke => {
                let t = self.scene.rig().body_metrics().time_s;
                self.scene.set_hair_dynamics(false)?;
                if self.scene.hair_dynamics_enabled()
                    || !self.scene.hair_enabled()
                    || t != self.scene.rig().body_metrics().time_s
                {
                    return Err("dynamic-to-rigid switch failed".into());
                }
            }
            10 if self.hair_motion_smoke => {
                self.scene.set_hair_dynamics(true)?;
                if !self.scene.hair_dynamics_enabled() {
                    return Err("dynamic guide switch failed".into());
                }
                self.log(false, "Hair guide dynamic/rigid toggle verified".into());
            }
            13 if self.hair_motion_smoke => {
                let detail = self.scene.p.detail;
                self.hair_motion_smoke_detail = Some(detail);
                let other = if detail == rabbit_body::Detail::Far {
                    rabbit_body::Detail::Close
                } else {
                    rabbit_body::Detail::Far
                };
                self.reset(FullParams {
                    detail: other,
                    ..self.scene.p.clone()
                });
                if self.scene.p.detail != other || !self.scene.hair_dynamics_enabled() {
                    return Err("hair LOD rebuild did not preserve dynamic mode".into());
                }
            }
            14 if self.hair_motion_smoke => {
                let detail = self.hair_motion_smoke_detail.ok_or("missing smoke LOD")?;
                self.reset(FullParams {
                    detail,
                    ..self.scene.p.clone()
                });
                if self.scene.p.detail != detail || !self.scene.hair_dynamics_enabled() {
                    return Err("hair LOD restore failed".into());
                }
                self.scene.head_view = true;
                self.panels.open_render();
                self.log(
                    false,
                    "Hair LOD rebuild and restore verified; guide history reset".into(),
                );
            }
            50 if self.hair_motion_smoke => {
                let t = self.scene.rig().body_metrics().time_s;
                self.scene.set_hair_dynamics(false)?;
                self.scene.set_hair_dynamics(true)?;
                if t != self.scene.rig().body_metrics().time_s {
                    return Err("hair history reset altered body time".into());
                }
                self.scene.p.external_accel_m_s2 = [12., 0., 0.];
                self.acceleration = [12., 0., 0.];
                self.scene.p.motion = BodyMotion::Stand;
                for _ in 0..24 {
                    self.scene.tick()?;
                }
                self.scene.update_visual()?;
                let stats = self
                    .scene
                    .hair_motion_info()
                    .ok_or("missing dynamic hair metrics")?;
                if stats["steps"].as_u64().unwrap_or(0) == 0
                    || stats["max_tip_lag_m"].as_f64().unwrap_or(0.) <= 0.
                {
                    return Err("dynamic hair did not respond to pulse".into());
                }
                println!("Hair pulse telemetry {}", stats);
                self.log(
                    false,
                    "Hair pulse: dynamic guide lag measured, release next frame".into(),
                );
            }
            51 if self.hair_motion_smoke => {
                self.scene.p.external_accel_m_s2 = [0.; 3];
                self.acceleration = [0.; 3];
                self.scene.p.motion = BodyMotion::Walk;
            }
            89 if self.hair_motion_smoke => {
                let stats = self
                    .scene
                    .hair_motion_info()
                    .ok_or("missing live dynamic guide telemetry")?;
                if stats["steps"].as_u64().unwrap_or(0) == 0 {
                    return Err("live dynamic guides not advancing".into());
                }
                println!("Hair live telemetry {}", stats);
                self.log(false, "Dynamic hair live telemetry verified".into());
            }
            9 if self.hair_smoke => {
                let before = self.scene.info();
                let t = self.scene.rig().body_metrics().time_s;
                self.scene.set_hair(false)?;
                let after = self.scene.info();
                if self.scene.hair_enabled()
                    || before["render_triangles"].as_u64() <= after["render_triangles"].as_u64()
                    || self.scene.rig().body_metrics().time_s != t
                {
                    return Err("groom toggle off failed".into());
                }
                self.log(
                    false,
                    "Groom off: counts restored; solver time preserved".into(),
                );
            }
            10 if self.hair_smoke => {
                self.scene.set_hair(true)?;
                if !self.scene.hair_enabled() {
                    return Err("groom toggle on failed".into());
                }
                self.render_options.channel = rabbit_render::MaterialChannel::HairTangent;
            }
            11 if self.hair_smoke => {
                self.render_options.channel = rabbit_render::MaterialChannel::Lit;
                self.scene.head_view = true;
                self.panels.open_render();
                self.log(
                    false,
                    "Groom on: visible real guide ribbons and rigid head attachment".into(),
                );
            }
            7 if self.scene.asset == Asset::Cc0 => {
                self.scene.toggle_diagnostic()?;
                if !self.scene.p.diagnostic {
                    return Err("diagnostic toggle failed".into());
                }
            }
            8 => {
                if self.scene.asset == Asset::Cc0 {
                    self.scene.toggle_diagnostic()?;
                }
                self.scene.set_equipment(BodyEquipment::Baseline)?;
                self.scene.p.motion = BodyMotion::Walk;
                self.running = true;
                self.acceleration = [0.; 3];
                self.scene.p.external_accel_m_s2 = self.acceleration;
                self.scene
                    .rig_mut()
                    .set_base_acceleration_m_s2(self.acceleration)?;
                self.log(false, "State exercise: all checks passed".into());
            }
            _ => {}
        }
        Ok(())
    }
}
fn upload_preview(
    ctx: &egui::Context,
    texture: &mut Option<egui::TextureHandle>,
    name: &'static str,
    mut frame: rabbit_render::RgbaImage,
) {
    for p in frame.rgba.chunks_exact_mut(4) {
        p[3] = 255;
    }
    let image = egui::ColorImage::from_rgba_unmultiplied(
        [frame.width as usize, frame.height as usize],
        &frame.rgba,
    );
    if let Some(t) = texture {
        t.set(image, egui::TextureOptions::LINEAR);
    } else {
        *texture = Some(ctx.load_texture(name, image, egui::TextureOptions::LINEAR));
    }
}
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1).peekable();
    if args.peek().is_some_and(|s| s == "--probe-lab") {
        args.next();
        return probe_ui::run(args);
    }
    if args.peek().is_some_and(|s| s == "--band-lab") {
        args.next();
        return band_ui::run(args);
    }
    let mut frames = None;
    let mut body_smoke = false;
    let mut camera_smoke = false;
    let mut tool_smoke = None;
    let mut tool_macro = false;
    let mut ui_size = [1500., 900.];
    let mut ui_scale = 1.0_f32;
    let mut ui_page = None;
    let mut ux_smoke = false;
    let mut compare = false;
    let mut ui_show_modes = false;
    let mut screenshot = None;
    let mut exercise = false;
    let mut wet_load: f32 = 0.;
    let mut hair = false;
    let mut hair_smoke = false;
    let mut hair_dynamics = false;
    let mut hair_motion_smoke = false;
    let mut overlay = false;
    let mut physics_smoke = false;
    let mut physics_checks_view = false;
    let mut physics_peak_view = false;
    let mut physics_profile_smoke = false;
    let mut physics_profile_check = false;
    let mut profile_a = physics_lab::ProfileChoice::Reference;
    let mut profile_b = physics_lab::ProfileChoice::Compact;
    let mut headless_profile = physics_lab::ProfileChoice::Reference;
    let mut physics_check = false;
    let mut physics_config = physics_lab::Config::default();
    let mut headless_sweep = false;
    let mut sweep_replay = None;
    let mut sweep_smoke = false;
    let mut measured_smoke = false;
    let mut measured_check = false;
    let mut c2_check = false;
    let mut c2_smoke = false;
    let mut c2_hz = 0.9f64;
    let mut gait_style = rabbit_body::GaitStyle::Legacy;
    let mut sweep_settings = sweep::Settings::default();
    let mut asset = Asset::Cc0;
    let mut asset_check: Option<std::path::PathBuf> = None;
    let mut strict_asset = false;
    let mut retarget = false;
    let mut portrait = false;
    let mut cloth_smoke = false;
    let mut detail = None;
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--frames" => {
                let n = args.next().ok_or("missing frame count")?.parse::<u32>()?;
                if !(1..=600).contains(&n) {
                    return Err("frames must be 1..600".into());
                }
                frames = Some(n);
            }
            "--ui-smoke" => ux_smoke = true,
            "--body-smoke" => body_smoke = true,
            "--camera-smoke" => camera_smoke = true,
            "--tool-macro" => tool_macro = true,
            "--tool-smoke" => {
                tool_smoke = Some(match args.next().as_deref() {
                    Some("band") => rabbit_lab::model_contact::ContactTool::Band,
                    Some("probe") => rabbit_lab::model_contact::ContactTool::Probe,
                    _ => return Err("tool-smoke must be band or probe".into()),
                })
            }
            "--compare" => compare = true,
            "--ui-show-modes" => ui_show_modes = true,
            "--ui-scale" => {
                ui_scale = args.next().ok_or("missing --ui-scale")?.parse()?;
                if !(0.75..=2.).contains(&ui_scale) {
                    return Err("UI scale must be 0.75..2.0".into());
                }
            }
            "--ui-size" => {
                let size = args.next().ok_or("missing --ui-size WIDTHxHEIGHT")?;
                let (w, h) = size.split_once('x').ok_or("use WIDTHxHEIGHT")?;
                let (w, h) = (w.parse::<u16>()?, h.parse::<u16>()?);
                if !(950..=3840).contains(&w) || !(650..=2160).contains(&h) {
                    return Err("UI size must be 950..3840 x 650..2160 points".into());
                }
                ui_size = [w as f32, h as f32];
            }
            "--ui-page" => {
                let page = args.next().ok_or("missing --ui-page")?;
                if ![
                    "character",
                    "body",
                    "tools",
                    "tissue",
                    "materials",
                    "water",
                    "hair",
                    "camera",
                    "experiments",
                ]
                .contains(&page.as_str())
                {
                    return Err("unknown UI page".into());
                }
                ui_page = Some(page);
            }
            "--exercise" => exercise = true,
            "--wetness" => {
                wet_load = args.next().ok_or("missing --wetness")?.parse()?;
                if !(0.0..=1.).contains(&wet_load) {
                    return Err("wetness must be 0..1".into());
                }
            }
            "--hair" => hair = true,
            "--hair-dynamics" => {
                hair = true;
                hair_dynamics = true;
            }
            "--hair-dynamics-smoke" => {
                hair = true;
                hair_dynamics = true;
                hair_motion_smoke = true;
                exercise = true;
            }
            "--hair-smoke" => {
                hair = true;
                hair_smoke = true;
                exercise = true;
            }
            "--overlay" => overlay = true,
            "--physics-smoke" => physics_smoke = true,
            "--physics-checks-view" => physics_checks_view = true,
            "--physics-peak-view" => physics_peak_view = true,
            "--physics-profile-smoke" => {
                physics_profile_smoke = true;
                physics_smoke = true;
            }
            "--physics-profile-check" => physics_profile_check = true,
            "--profile-a" => {
                profile_a =
                    physics_lab::ProfileChoice::parse(&args.next().ok_or("missing profile-a")?)
                        .map_err(|e| e.to_string())?
            }
            "--profile-b" => {
                profile_b =
                    physics_lab::ProfileChoice::parse(&args.next().ok_or("missing profile-b")?)
                        .map_err(|e| e.to_string())?
            }
            "--physics-profile" => {
                headless_profile = physics_lab::ProfileChoice::parse(
                    &args.next().ok_or("missing physics-profile")?,
                )
                .map_err(|e| e.to_string())?
            }
            "--physics-check" => physics_check = true,
            "--pressure-pa" => {
                physics_config.pressure_pa = args.next().ok_or("missing pressure")?.parse()?
            }
            "--contact-area" => {
                physics_config.area_m2 = args.next().ok_or("missing area")?.parse()?
            }
            "--indent-depth" => {
                physics_config.depth_m = args.next().ok_or("missing depth")?.parse()?
            }
            "--physics-coupling" => {
                physics_config.coupling = match args.next().as_deref() {
                    Some("profile") => physics_lab::CouplingMode::Profile,
                    Some("off") => physics_lab::CouplingMode::Off,
                    Some("authored") => physics_lab::CouplingMode::Authored,
                    _ => return Err("coupling must be profile/off/authored".into()),
                }
            }
            "--sweep" => headless_sweep = true,
            "--sweep-replay" => {
                sweep_replay = Some(std::path::PathBuf::from(
                    args.next().ok_or("missing sweep replay path")?,
                ))
            }
            "--sweep-smoke" => sweep_smoke = true,
            "--measured-smoke" => measured_smoke = true,
            "--measured-check" => measured_check = true,
            "--c2-check" => c2_check = true,
            "--c2-smoke" => c2_smoke = true,
            "--c2-hz" => c2_hz = args.next().ok_or("missing C2 cadence")?.parse()?,
            "--gait-style" => {
                gait_style = match args.next().as_deref() {
                    Some("legacy") => rabbit_body::GaitStyle::Legacy,
                    Some("pendular") => rabbit_body::GaitStyle::Pendular,
                    Some("reference-calibrated") => rabbit_body::GaitStyle::ReferenceCalibrated,
                    _ => {
                        return Err(
                            "gait-style must be legacy, pendular or reference-calibrated".into(),
                        )
                    }
                }
            }
            "--sweep-freq-only" => {
                sweep_settings.freq_on = true;
                sweep_settings.damping_on = false;
            }
            "--sweep-damping-only" => {
                sweep_settings.freq_on = false;
                sweep_settings.damping_on = true;
            }
            "--sweep-amplitudes" => sweep_settings.amp_on = true,
            "--sweep-all-axes" => sweep_settings.axes_on = true,
            "--sweep-profiles" => sweep_settings.profiles_on = true,
            "--physics-preset" => physics_config.select(match args.next().as_deref() {
                Some("pulse") => physics_lab::Preset::Pulse,
                Some("step") => physics_lab::Preset::Step,
                Some("walk") => physics_lab::Preset::Walk,
                Some("jump") => physics_lab::Preset::Jump,
                Some("pressure") => physics_lab::Preset::Pressure,
                Some("indenter") => physics_lab::Preset::Indenter,
                _ => {
                    return Err(
                        "physics-preset must be pulse,step,walk,jump,pressure,indenter".into(),
                    )
                }
            }),
            "--physics-axis" => {
                physics_config.axis = match args.next().as_deref() {
                    Some("x") => physics_lab::Axis::X,
                    Some("y") => physics_lab::Axis::Y,
                    Some("z") => physics_lab::Axis::Z,
                    _ => return Err("axis must be x/y/z".into()),
                }
            }
            "--physics-amplitude" => {
                physics_config.amplitude = args.next().ok_or("missing amplitude")?.parse()?
            }
            "--physics-duration" => {
                physics_config.duration_s = args.next().ok_or("missing duration")?.parse()?
            }
            "--physics-recovery" => {
                physics_config.settle_s = args.next().ok_or("missing recovery")?.parse()?
            }
            "--asset-check" => {
                asset_check = Some(std::path::PathBuf::from(
                    args.next().ok_or("missing asset-check output directory")?,
                ));
            }
            "--asset" => {
                strict_asset = true;
                asset = match args.next().as_deref() {
                    Some("cc0") => Asset::Cc0,
                    Some("local_sample") => Asset::LocalSample,
                    Some("local_asset") => Asset::LegacyModel,
                    Some("local_asset-neutral") => Asset::LegacyModelNeutral,
                    Some("anatomy") => Asset::Anatomy,
                    _ => {
                        return Err(
                            "asset must be local_sample, cc0, local_asset, local_asset-neutral or anatomy".into(),
                        )
                    }
                };
            }
            "--retarget" => retarget = true,
            "--portrait" => portrait = true,
            "--cloth-smoke" => {
                cloth_smoke = true;
                retarget = true;
            }
            "--lod" => {
                detail = Some(match args.next().as_deref() {
                    Some("far") => rabbit_body::Detail::Far,
                    Some("close") => rabbit_body::Detail::Close,
                    _ => return Err("lod must be far or close".into()),
                })
            }
            "--screenshot" => {
                screenshot = Some(std::path::PathBuf::from(
                    args.next().ok_or("missing screenshot path")?,
                ))
            }
            _ => return Err(format!("unknown argument {arg}").into()),
        }
    }
    if let Some(out) = asset_check {
        // Use the exact same Scene constructor as Editor::new, with the
        // ordinary CLI/default asset, no window or fallback. Capture actual GPU.
        let mut p = Scene::params_for_asset(asset, FullParams::default());
        if let Some(lod) = detail {
            p.detail = lod;
        }
        let mut source = Scene::new(asset, p, false).map_err(|e| e.to_string())?;
        source.set_floor_visible(false).map_err(|e| e.to_string())?;
        std::fs::create_dir_all(&out)?;
        let cam = rabbit_lab::local_asset_full::camera(20f32.to_radians(), 1., false);
        source
            .draw_camera(cam, rabbit_render::RenderOptions::default())
            .map_err(|e| e.to_string())?;
        let i = source.renderer().capture().map_err(|e| e.to_string())?;
        let coverage = i.covered_pixels();
        if coverage < 1000 {
            return Err("asset smoke returned blank GPU render".into());
        }
        i.save_png(out.join("source.png"))
            .map_err(|e| e.to_string())?;
        let info = source.info();
        if !info["source_pose"].as_bool().unwrap_or(false)
            || (asset == Asset::LocalSample && info["asset"] != "local-local_sample-v1")
        {
            return Err("loaded asset does not match source pose selection".into());
        }
        source.retarget = true;
        source.p.motion = rabbit_body::BodyMotion::Walk;
        for _ in 0..72 {
            source.tick().map_err(|e| e.to_string())?;
        }
        source.update_visual().map_err(|e| e.to_string())?;
        source
            .draw_camera(cam, rabbit_render::RenderOptions::default())
            .map_err(|e| e.to_string())?;
        let j = source.renderer().capture().map_err(|e| e.to_string())?;
        if j.covered_pixels() < 1000 || i.rgba == j.rgba {
            return Err("retarget capture blank or unchanged".into());
        }
        j.save_png(out.join("walk.png"))
            .map_err(|e| e.to_string())?;
        println!(
            "{}",
            serde_json::json!({"passed":true,"selected_asset":asset.label(),"source_coverage":coverage,"source":info,"retarget":source.info(),"target_coverage":j.covered_pixels()})
        );
        return Ok(());
    }
    sweep_settings.other_profile = profile_b;
    if !(0.5..=1.8).contains(&c2_hz) {
        return Err("C2 requested cadence must be 0.5..1.8Hz".into());
    }
    if c2_check {
        if headless_profile == physics_lab::ProfileChoice::Selected {
            return Err("selected profile requires GUI".into());
        }
        let profile = headless_profile
            .resolve(&physics_config.profile)
            .map_err(|e| e.to_string())?;
        let report = c2_report::headless(profile, c2_hz).map_err(|e| e.to_string())?;
        println!("{}", serde_json::to_string_pretty(&report)?);
        return Ok(());
    }
    if measured_check {
        if headless_profile == physics_lab::ProfileChoice::Selected {
            return Err("selected profile requires GUI".into());
        }
        let profile = headless_profile
            .resolve(&physics_config.profile)
            .map_err(|e| e.to_string())?;
        let report = measured::headless(profile, gait_style).map_err(|e| e.to_string())?;
        println!("{}", serde_json::to_string_pretty(&report)?);
        return Ok(());
    }
    if headless_sweep || sweep_replay.is_some() {
        let plan = if let Some(path) = sweep_replay {
            sweep::read_plan(&path).map_err(|e| e.to_string())?
        } else {
            if headless_profile == physics_lab::ProfileChoice::Selected {
                return Err("selected profile requires GUI".into());
            }
            physics_config.profile = headless_profile
                .resolve(&physics_config.profile)
                .map_err(|e| e.to_string())?;
            sweep::Plan::build(physics_config, &sweep_settings).map_err(|e| e.to_string())?
        };
        let stop = std::sync::atomic::AtomicBool::new(false);
        let batch = sweep::run_batch(plan, &stop, |_, _| {});
        let p = sweep::save_batch(&batch).map_err(|e| e.to_string())?;
        println!(
            "{}",
            serde_json::to_string_pretty(
                &serde_json::json!({"export_base":p,"completed":batch.rows.len(),"requested":batch.plan.candidates.len(),"pass_count":batch.rows.iter().filter(|r|r.pass(&batch.plan.criteria)).count(),"cancelled":batch.cancelled})
            )?
        );
        if batch.cancelled {
            return Err("sweep did not complete".into());
        }
        return Ok(());
    }
    if physics_profile_check {
        if [profile_a, profile_b].contains(&physics_lab::ProfileChoice::Selected) {
            return Err("selected profile requires an open GUI model".into());
        }
        let result = physics_lab::compare_profiles(physics_config, profile_a, profile_b)
            .map_err(|e| e.to_string())?;
        println!("{}", serde_json::to_string_pretty(&result.json())?);
        if !result.passed() {
            return Err("profile numerical checks failed".into());
        }
        return Ok(());
    }
    if physics_check {
        if headless_profile == physics_lab::ProfileChoice::Selected {
            return Err("selected profile requires an open GUI model".into());
        }
        physics_config.profile = headless_profile
            .resolve(&physics_config.profile)
            .map_err(|e| e.to_string())?;
        let result = physics_lab::compare(physics_config).map_err(|e| e.to_string())?;
        println!("{}", serde_json::to_string_pretty(&result.json())?);
        if !result.passed() {
            return Err("one or more numerical physics checks failed".into());
        }
        return Ok(());
    }
    if physics_smoke && exercise {
        return Err("physics-smoke and exercise are separate scenarios".into());
    }
    if sweep_smoke && (physics_smoke || exercise) {
        return Err("sweep-smoke is a separate scenario".into());
    }
    if c2_smoke && (measured_smoke || sweep_smoke || physics_smoke || exercise) {
        return Err("C2 smoke is a separate scenario".into());
    }
    if c2_smoke && frames.is_none() {
        frames = Some(240);
    }
    if measured_smoke && (sweep_smoke || physics_smoke || exercise) {
        return Err("measured-smoke is a separate scenario".into());
    }
    if measured_smoke && frames.is_none() {
        frames = Some(240);
    }
    if sweep_smoke && frames.is_none() {
        frames = Some(360);
    }
    if physics_smoke && frames.is_none() {
        frames = Some(360);
    }
    if hair_motion_smoke && frames.is_none() {
        frames = Some(240);
    }
    if hair_motion_smoke && frames.is_some_and(|n| n < 100) {
        return Err("hair-dynamics-smoke needs >=100 frames".into());
    }
    if cloth_smoke && frames.is_none() {
        frames = Some(45);
    }
    if screenshot.is_some() && frames.is_some_and(|n| n < 3) {
        return Err("screenshot requires at least 3 frames".into());
    }
    if tool_smoke.is_some() {
        if frames.is_some_and(|n| n < 145) {
            return Err("tool-smoke needs >=145 frames".into());
        }
        frames = Some(frames.unwrap_or(180));
    }
    if camera_smoke {
        if frames.is_some_and(|n| n < 170) {
            return Err("camera-smoke requires at least 170 frames".into());
        }
        frames = Some(frames.unwrap_or(200));
    }
    if body_smoke {
        if frames.is_some_and(|f| f < 90) {
            return Err("body-smoke requires 90 frames".into());
        }
        frames = Some(frames.unwrap_or(120));
    }
    if ux_smoke {
        if frames.is_some_and(|n| n < 180) {
            return Err("UI smoke needs at least 180 frames".into());
        }
        frames = Some(frames.unwrap_or(190));
    }
    let mut editor = Editor::new(
        frames,
        asset,
        retarget || camera_smoke || exercise || sweep_smoke || measured_smoke || c2_smoke,
        detail,
        strict_asset,
    )
    .map_err(|e| e.to_string())?;
    editor.ux_smoke = ux_smoke;
    editor.body_smoke = body_smoke;
    editor.camera_smoke = camera_smoke;
    if camera_smoke {
        editor.scene.p.motion = BodyMotion::Stand;
        editor.scene.tick().map_err(|e| e.to_string())?;
        editor.scene.update_visual().map_err(|e| e.to_string())?;
        editor.running = false;
    }
    editor.tool_smoke = tool_smoke;
    editor.tool_macro = tool_macro;
    editor.compare = compare;
    editor.ux_show_modes = ui_show_modes;
    editor.render_options.wet.load = wet_load;
    if wet_load > 0. {
        editor.panels.start_page("water");
    }
    if cloth_smoke {
        if !editor.scene.cloth_available() {
            return Err("cloth smoke requires local LocalSample".into());
        }
        // Exactly the same scene operation as the inspector checkbox and Walk control.
        editor
            .scene
            .set_cloth_enabled(true)
            .map_err(|e| e.to_string())?;
        editor.activate_retarget();
        editor.scene.p.motion = BodyMotion::Walk;
        editor.running = true;
    }
    if portrait && editor.scene.asset.is_local() {
        editor.scene.head_view = true;
    }
    editor.screenshot = screenshot;
    editor.exercise = exercise;
    editor.hair_smoke = hair_smoke;
    editor.hair_motion_smoke = hair_motion_smoke;
    if hair {
        editor.scene.set_hair(true).map_err(|e| e.to_string())?;
        editor
            .scene
            .set_hair_dynamics(hair_dynamics)
            .map_err(|e| e.to_string())?;
        editor.panels.start_page("hair");
    }
    editor.physics_smoke = physics_smoke;
    editor.sweep_smoke = sweep_smoke;
    editor.measured.smoke = measured_smoke;
    editor.c2.smoke = c2_smoke;
    editor.c2.hz = c2_hz;
    editor.measured.style = gait_style;
    editor.sweep.settings = sweep_settings;
    editor.lab.config = physics_config;
    editor.physics_peak_view = physics_peak_view;
    editor.physics_profile_smoke = physics_profile_smoke;
    editor.lab.profile_a = profile_a;
    editor.lab.profile_b = profile_b;
    if physics_checks_view {
        editor.lab.result_tab = 1;
    }
    editor.panels.set_overlay(overlay);
    if let Some(page) = ui_page {
        editor.panels.start_page(&page);
    }
    if body_smoke {
        editor.open_body();
    }
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size(ui_size)
            .with_min_inner_size([950., 650.]),
        renderer: eframe::Renderer::Glow,
        ..Default::default()
    };
    eframe::run_native(
        "RabbitEngine | Editor",
        options,
        Box::new(move |cc| {
            workspace::configure(&cc.egui_ctx);
            cc.egui_ctx.set_zoom_factor(ui_scale);
            Ok(Box::new(editor))
        }),
    )?;
    Ok(())
}

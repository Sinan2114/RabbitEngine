use eframe::egui::{self};
mod band_ui;
mod c2_report;
mod camera_rig;
mod capture;
mod character_ui;
mod clock;
mod cloth_ui;
mod field_guide;
mod holdout;
mod knit_ui;
mod live_rig;
mod measured;
mod model_tool_ui;
mod pause_cache;
mod physics_lab;
mod physics_ui;
mod probe_ui;
mod profiling;
mod scene;
mod skin_ui;
mod squat_ui;
mod sweep;
mod sweep_ui;
mod ux_smoke;
mod view_modes;
mod viewport_sizing;
mod workbench;
mod workspace;
mod world_walk;
use rabbit_body::{BodyEquipment, BodyMotion, TissueZone};

use rabbit_lab::full::FullParams;
use rabbit_render::RenderResult;
use scene::{Asset, Scene};
use std::{collections::VecDeque, time::Instant};

struct Editor {
    scene: Scene,
    band_panel: Option<Box<band_ui::BandPanel>>,
    knit_panel: Option<Box<knit_ui::KnitPanel>>,
    rig_ui: live_rig::RigUi,
    cloth_ui: cloth_ui::ClothUi,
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
    viewport_sizing: viewport_sizing::ViewportSizing,
    rendered_camera: rabbit_render::Camera,
    camera_smoke: bool,
    tool_smoke: Option<rabbit_lab::model_contact::ContactTool>,
    tool_macro: bool,
    tool_ui: model_tool_ui::ModelToolUi,
    acceleration: [f64; 3],
    zone: TissueZone,
    previous: Instant,
    resumed_at: Option<Instant>,
    carry: f64,
    step_report: clock::StepReport,
    effect_clock: clock::EffectClock,
    completed_ticks: u64,
    wet_ticks: u64,
    dropped_sim_s: f64,
    discarded_on_pause_s: f64,
    clock_smoke: bool,
    frame_ms: f64,
    work_ms: f64,
    fps: f64,
    logs: VecDeque<(bool, String)>,
    frames: u32,
    max_frames: Option<u32>,
    bounded_finished_at: Option<Instant>,
    screenshot: Option<std::path::PathBuf>,
    samples_ms: VecDeque<f64>,
    exercise: bool,
    hair_smoke: bool,
    hair_motion_smoke: bool,
    hair_motion_smoke_detail: Option<rabbit_body::Detail>,
    panels: workspace::Panels,
    timings: workspace::Timings,
    profile: profiling::Profile,
    scene_generation: u64,
    primary_counts: profiling::RenderCounts,
    primary_key: Option<pause_cache::PrimaryKey>,
    primary_stale: bool,
    pause_cache_smoke: Option<pause_cache::Smoke>,
    skin_smoke: Option<skin_ui::Smoke>,
    squat_smoke: Option<squat_ui::Smoke>,
    squat_targets: bool,
    squat_show_rig: bool,
    primary_smoke_hash: u64,
    secondary_counts: profiling::RenderCounts,
    render_options: rabbit_render::RenderOptions,
    capture_reports: std::sync::Arc<std::sync::Mutex<Vec<(bool, String)>>>,
    capture_receipt: capture::CaptureReceipt,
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
            knit_panel: None,
            rig_ui: Default::default(),
            cloth_ui: Default::default(),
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
            viewport_sizing: Default::default(),
            rendered_camera: camera_rig::CameraRig::default().pose.camera(),
            camera_smoke: false,
            tool_smoke: None,
            tool_macro: false,
            tool_ui: Default::default(),
            acceleration: [0.; 3],
            zone: TissueZone::LeftChest,
            previous: Instant::now(),
            resumed_at: None,
            carry: 0.,
            step_report: Default::default(),
            effect_clock: Default::default(),
            completed_ticks: 0,
            wet_ticks: 0,
            dropped_sim_s: 0.,
            discarded_on_pause_s: 0.,
            clock_smoke: false,
            frame_ms: 0.,
            work_ms: 0.,
            fps: 0.,
            logs: VecDeque::new(),
            frames: 0,
            max_frames,
            bounded_finished_at: None,
            screenshot: None,
            samples_ms: VecDeque::with_capacity(240),
            exercise: false,
            hair_smoke: false,
            hair_motion_smoke: false,
            hair_motion_smoke_detail: None,
            panels: workspace::Panels::default(),
            timings: workspace::Timings::default(),
            profile: Default::default(),
            scene_generation: 1,
            primary_counts: Default::default(),
            primary_key: None,
            primary_stale: false,
            pause_cache_smoke: None,
            skin_smoke: None,
            squat_smoke: None,
            squat_targets: false,
            squat_show_rig: false,
            primary_smoke_hash: 0,
            secondary_counts: Default::default(),
            render_options: Default::default(),
            capture_reports: Default::default(),
            capture_receipt: Default::default(),
        };
        editor.body_editor.reset_binding(
            editor.scene.asset,
            &editor.scene.bound_profile_id,
            editor.scene.body_shape(),
        );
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
        let regional_skin = self.scene.regional_skin_detail_enabled();
        let body_scattering = self.scene.skin_scattering_profile_enabled();
        let directional_fabric = self.scene.directional_fabric_strength();
        let mounted = self
            .scene
            .stockings
            .as_ref()
            .map(cloth_ui::FabricConfig::from);
        // Keep the actual setting through LOD/reset, even if an external
        // configuration path reconstructed params.
        params.pose_correctives = self.scene.pose_correctives_enabled();
        match Scene::new(self.scene.asset, params, self.scene.retarget).and_then(|mut s| {
            if s.asset.is_local() {
                s.set_floor_visible(floor)?;
                if s.asset.is_local_asset() {
                    s.set_body_shape(shape)?;
                }
            }
            s.retain_world_route(&self.scene.walk_route)?;
            s.rig_mut().set_walk_frequency_hz(cadence)?;
            if attachment {
                let a = rabbit_body::TissueAttachments::for_profile(s.rig().anatomy());
                s.rig_mut().set_tissue_attachments(Some(a))?;
            }
            s.set_hair(hair)?;
            s.set_regional_skin_detail_enabled(regional_skin)?;
            s.set_skin_scattering_profile_enabled(body_scattering)?;
            s.set_directional_fabric_strength(directional_fabric)?;
            if let Some(config) = mounted {
                s.enable_stockings(true)?;
                config.apply(s.stockings.as_mut().expect("new mounted garment"));
            }
            if s.cloth_available() {
                s.set_cloth_enabled(cloth)?;
            }
            s.set_hair_dynamics(hair_dynamics)?;
            Ok(s)
        }) {
            Ok(s) => {
                self.release_fabric_grip();
                self.cloth_ui.reset_episode();
                self.cloth_ui.pull_armed = false;
                self.scene = s;
                self.viewport_sizing.invalidate();
                if mounted.is_some() {
                    self.log(
                        false,
                        "Mounted fabric recreated; settings retained, tear and water episode reset"
                            .into(),
                    );
                }
                self.scene_generation += 1;
                self.timings.gpu_ms = None;
                self.timings.gpu_sample_frame = None;
                self.timings.gpu_sample_scene = None;
                self.body_editor.reset_binding(
                    self.scene.asset,
                    &self.scene.bound_profile_id,
                    self.scene.body_shape(),
                );
                self.tool_ui = Default::default();
                self.acceleration = [0.; 3];
                self.restart_playback_clock();
                self.log(false, "Scene reset".into());
            }
            Err(e) => self.log(true, format!("Scene reset failed: {e}")),
        }
    }
    pub(crate) fn discard_clock_carry(&mut self) {
        self.discarded_on_pause_s += self.carry;
        self.carry = 0.;
    }

    fn restart_playback_clock(&mut self) {
        self.discard_clock_carry();
        self.resumed_at = self.running.then(Instant::now);
    }

    fn set_playback_running(&mut self, running: bool) {
        if running {
            self.cloth_ui.stop();
        }
        if self.running != running {
            self.running = running;
            self.restart_playback_clock();
            if running
                && self.scene.p.motion == BodyMotion::Walk
                && self.scene.walk_route.enabled()
                && self.camera.focus_label == "Character"
                && !self.camera.follow_actor
                && self.scene.walk_route.diagnostics().ticks == 0
                && self.camera.pose.span >= 1.5
            {
                self.camera.frame_route();
            }
        }
    }

    fn clock_json(&self) -> serde_json::Value {
        serde_json::json!({"fixed_step_s":clock::DT,"completed_ticks":self.completed_ticks,
           "wet_ticks":self.wet_ticks,"wet_elapsed_s":self.render_options.wet.elapsed_s,
           "dropped_sim_time_s":self.dropped_sim_s,"discarded_on_pause_s":self.discarded_on_pause_s,
           "fabric_only_ticks":self.cloth_ui.fabric_only_ticks,"fabric_only_dropped_s":self.cloth_ui.fabric_only_dropped_s,
           "last_queue":self.step_report.json()})
    }

    fn tick_scene(&mut self) -> RenderResult<()> {
        // Source-pose exercises intentionally issue no-op ticks. Do not count
        // them as elapsed time or advance material/guide clocks.
        if self.scene.retarget {
            let support = (self.scene.p.motion == BodyMotion::Walk
                && self.scene.walk_route.enabled()
                && !self.lab.active())
            .then(|| world_walk::SupportFrame::from_rig(self.scene.rig()));
            self.scene.tick()?;
            if let Some(before) = support {
                let (old, new) = self.scene.advance_walk_placement(before)?;
                self.camera.actor_placed(old, new);
            }
            if self.scene.stockings.is_some() {
                self.cloth_ui.note_step();
            }
            self.completed_ticks += 1;
            let wet = &mut self.render_options.wet;
            let enabled = wet.load > 0.;
            self.wet_ticks += u64::from(enabled);
            wet.elapsed_s = self.effect_clock.tick(wet.elapsed_s, enabled);
        }
        Ok(())
    }

    fn step(&mut self, dt: f64, ctx: &egui::Context) -> RenderResult<()> {
        let sim_start = Instant::now();
        let raw_dt = dt;
        let body_was_running = self.running;
        if body_was_running {
            self.cloth_ui.stop();
        }
        let resumed = self.resumed_at.take().map(|t| t.elapsed().as_secs_f64());
        let dt = if self.clock_smoke {
            dt
        } else {
            clock::active_dt(dt, resumed)
        };
        let mut error = None;
        self.step_report = if self.running {
            let plan = clock::StepPlan::new(dt, f64::from(self.speed), self.carry, 8)?;
            let mut completed = 0;
            for _ in 0..plan.scheduled {
                match self.advance_tick() {
                    Ok(()) => completed += 1,
                    Err(e) => {
                        self.running = false;
                        error = Some(e);
                        break;
                    }
                }
                if !self.running {
                    break;
                }
            }
            plan.finish(completed, self.running && error.is_none(), error.is_some())
        } else {
            clock::StepReport::idle(self.carry)
        };
        self.carry = self.step_report.carry_after_s;
        self.dropped_sim_s += self.step_report.dropped_s;
        if !body_was_running && error.is_none() {
            if let Err(e) = self.advance_fabric_only(raw_dt) {
                error = Some(e);
            }
        }
        self.timings.sim_ms = sim_start.elapsed().as_secs_f64() * 1000.;
        if let Some(e) = error {
            return Err(e);
        }
        self.sync_camera_mode();
        self.camera.advance_zoom(raw_dt as f32);
        let canonical = self.scene.rig().joints().map(|p| self.scene.world_point(p));
        let source = self.scene.actor().and_then(|a| a.source_joints());
        self.camera.guard_actor(
            canonical.into_iter().chain(
                source
                    .into_iter()
                    .flatten()
                    .map(|j| self.scene.world_point(j.position_m)),
            ),
        );
        if let Some((w, h)) = self
            .viewport_sizing
            .candidate(self.scene.renderer().dimensions())
        {
            self.scene.resize_render(w, h)?;
            self.viewport_sizing.applied((w, h));
            self.primary_key = None;
            self.body_editor.reference_key = None;
        }
        let cam = self.camera.pose.camera();
        let key = pause_cache::PrimaryKey::new(self);
        // Mounted contact currently exposes direct mutable parameters. Always
        // draw it while active rather than risk a stale field on a paused pose.
        let instrument_active = self.contact_tool() != rabbit_lab::model_contact::ContactTool::None;
        let primary_hit = !self.running
            && !instrument_active
            && self.texture.is_some()
            && self.primary_key == Some(key)
            && !self.primary_stale;
        if primary_hit {
            self.primary_counts.cache_hits += 1;
            self.timings.visual_ms = 0.;
            self.timings.submit_ms = 0.;
            self.timings.read_ms = 0.;
            self.timings.transfer_ms = 0.;
            self.timings.query_ms = 0.;
        } else {
            self.primary_key = None;
            self.primary_stale = true;
            let visual_start = Instant::now();
            self.scene.update_visual()?;
            self.timings.visual_ms = visual_start.elapsed().as_secs_f64() * 1000.;
            let submit_start = Instant::now();
            self.scene.draw_camera(cam, self.render_options)?;
            self.primary_counts.draws += 1;
            self.timings.submit_ms = submit_start.elapsed().as_secs_f64() * 1000.;
            let read_start = Instant::now();
            let capture = self.scene.renderer().capture()?;
            self.primary_counts.captures += 1;
            self.primary_counts.rgba_bytes += capture.rgba.len() as u64;
            self.timings.read_ms = read_start.elapsed().as_secs_f64() * 1000.;
            self.timings.query_ms = 0.;
            if self.frames.is_multiple_of(60) {
                let query_start = Instant::now();
                self.timings.gpu_ms = self.scene.renderer().pass_ms()?;
                self.timings.gpu_sample_frame = Some(self.frames + 1);
                self.timings.gpu_sample_scene = Some(self.scene_generation);
                self.timings.query_ms = query_start.elapsed().as_secs_f64() * 1000.;
            }
            let transfer_start = Instant::now();
            if self.pause_cache_smoke.is_some() || self.skin_smoke.is_some() {
                use std::hash::{Hash, Hasher};
                let mut h = std::collections::hash_map::DefaultHasher::new();
                capture.rgba.hash(&mut h);
                self.primary_smoke_hash = h.finish();
            }
            upload_preview(ctx, &mut self.texture, "engine-preview", capture);
            self.primary_counts.uploads += 1;
            self.timings.transfer_ms = transfer_start.elapsed().as_secs_f64() * 1000.;
            self.rendered_camera = cam;
            self.primary_key = Some(key);
            self.primary_stale = false;
        }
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
                let (w, h) = self.scene.renderer().dimensions();
                if reference.resize_render(w, h)? {
                    self.body_editor.reference_key = None;
                }
                reference.set_render_placement(self.scene.placement())?;
                let key = character_ui::ReferenceKey::new(
                    self.camera.pose,
                    self.scene.floor_visible(),
                    self.render_options,
                    self.scene.placement(),
                    self.scene.renderer().dimensions(),
                );
                if self.body_editor.reference_key != Some(key) || self.compare_texture.is_none() {
                    reference.head_view = self.scene.head_view;
                    reference.set_floor_visible(self.scene.floor_visible())?;
                    reference.draw_camera(cam, self.render_options)?;
                    self.secondary_counts.draws += 1;
                    let capture = reference.renderer().capture()?;
                    self.secondary_counts.captures += 1;
                    self.secondary_counts.rgba_bytes += capture.rgba.len() as u64;
                    upload_preview(ctx, &mut self.compare_texture, "engine-compare", capture);
                    self.secondary_counts.uploads += 1;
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
                self.secondary_counts.draws += 1;
                let capture = self.scene.renderer().capture()?;
                self.secondary_counts.captures += 1;
                self.secondary_counts.rgba_bytes += capture.rgba.len() as u64;
                upload_preview(ctx, &mut self.compare_texture, "engine-compare", capture);
                self.secondary_counts.uploads += 1;
            }
            self.compare_ms = start.elapsed().as_secs_f64() * 1000.;
        } else {
            self.compare_texture = None;
            self.compare_ms = 0.;
        }
        Ok(())
    }
    fn advance_tick(&mut self) -> RenderResult<()> {
        if !self.scene.retarget {
            return Err("Cannot advance a frozen source pose; activate retarget first".into());
        }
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
            self.tick_scene()?;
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
            self.tick_scene()
        }
    }
    fn clock_smoke_dt(&mut self, real_dt: f64) -> f64 {
        if !self.clock_smoke {
            return real_dt;
        }
        match self.frames {
            0 => 0.1,
            1 => {
                self.toggle_play();
                0.25
            }
            2 => {
                self.single_step();
                0.25
            }
            3 => {
                self.toggle_play();
                1. / 60.
            }
            4 => {
                self.speed = 2.;
                0.1
            }
            5 => {
                self.render_options.wet.load = 0.;
                clock::DT
            }
            6 => {
                self.toggle_play();
                self.speed = 1.;
                self.render_options.wet.load = 0.6;
                0.1
            }
            _ => 0.,
        }
    }

    fn verify_clock_smoke(&self) {
        if !self.clock_smoke {
            return;
        }
        let expected = match self.frames {
            0 => 8,
            1 => 8,
            2 => 9,
            3 => 11,
            4 => 19,
            _ => 21,
        };
        assert_eq!(self.completed_ticks, expected, "completed scene ticks");
        let wet_expected = expected.min(19);
        assert_eq!(self.wet_ticks, wet_expected);
        assert!(
            (f64::from(self.render_options.wet.elapsed_s) - wet_expected as f64 * clock::DT).abs()
                < 1e-6
        );
        if self.frames == 6 {
            assert!(self.dropped_sim_s > 0.16);
            println!(
                "clock_workflows=pass cap pause single_step resume speed2 wet_disabled {}",
                self.clock_json()
            );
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
                self.tick_scene()?;
            }
            5 => {
                self.acceleration = [0., 2., 4.];
                self.scene.p.external_accel_m_s2 = self.acceleration;
                self.scene
                    .rig_mut()
                    .set_base_acceleration_m_s2(self.acceleration)?;
                self.tick_scene()?;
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
                    self.tick_scene()?;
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
                    self.tick_scene()?;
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
    if args.peek().is_some_and(|s| s == "--knit-lab") {
        args.next();
        return knit_ui::run(args);
    }
    if args.peek().is_some_and(|s| s == "--probe-lab") {
        args.next();
        return probe_ui::run(args);
    }
    if args.peek().is_some_and(|s| s == "--band-lab") {
        args.next();
        return band_ui::run(args);
    }
    let mut frames = None;
    let mut stockings = false;
    let mut stocking_test = false;
    let mut rig_workflow_smoke = false;
    let mut bones = false;
    let mut calf = false;
    let mut body_smoke = false;
    let mut clock_smoke = false;
    let mut pause_cache_smoke = false;
    let mut skin_smoke = false;
    let mut squat_smoke = false;
    let mut startup_motion: Option<BodyMotion> = None;
    let mut world_walk: Option<bool> = None;
    let mut camera_view: Option<String> = None;
    let mut pose_correctives = false;
    let mut regional_skin_detail = false;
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
            "--rig-workflow-smoke" => rig_workflow_smoke = true,
            "--body-smoke" => body_smoke = true,
            "--clock-smoke" => clock_smoke = true,
            "--pause-cache-smoke" => pause_cache_smoke = true,
            "--skin-smoke" => skin_smoke = true,
            "--squat-smoke" => squat_smoke = true,
            "--world-walk" => world_walk = Some(true),
            "--in-place" => world_walk = Some(false),
            "--camera-view" => {
                let v = args.next().ok_or("missing --camera-view")?;
                if !["orbit", "level", "top", "front", "side"].contains(&v.as_str()) {
                    return Err("--camera-view must be orbit, level, top, front or side".into());
                }
                camera_view = Some(v);
            }
            "--motion" => {
                startup_motion = Some(match args.next().as_deref() {
                    Some("stand") => BodyMotion::Stand,
                    Some("walk") => BodyMotion::Walk,
                    Some("jump") => BodyMotion::Jump,
                    Some("squat" | "barbell-squat") => BodyMotion::BarbellSquat,
                    _ => return Err("--motion must be stand, walk, jump or squat".into()),
                });
            }
            "--pose-correctives" => pose_correctives = true,
            "--regional-skin-detail" => regional_skin_detail = true,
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
                    "rig",
                    "cloth",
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
                        );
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
                    );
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
                        );
                    }
                };
            }
            "--retarget" => retarget = true,
            "--stockings" => stockings = true,
            "--stocking-drag-smoke" => {
                stocking_test = true;
                stockings = true;
                calf = true;
            }
            "--source-bones" => bones = true,
            "--calf" => {
                stockings = true;
                calf = true;
            }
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
        if let Err(reason) = asset.body_shape_support() {
            return Err(format!("--body-smoke is unavailable for {}: {reason}. Use --asset local_asset or --asset local_asset-neutral with a prepared local model.", asset.label()).into());
        }
        if frames.is_some_and(|f| f < 90) {
            return Err("body-smoke requires 90 frames".into());
        }
        frames = Some(frames.unwrap_or(120));
    }
    if ux_smoke {
        if asset != Asset::Cc0 {
            return Err("--ui-smoke uses the public CC0 fixture; use --asset cc0".into());
        }
        if frames.is_some_and(|n| n < 180) {
            return Err("UI smoke needs at least 180 frames".into());
        }
        frames = Some(frames.unwrap_or(190));
    }
    if clock_smoke {
        if asset != Asset::Cc0
            || exercise
            || ux_smoke
            || camera_smoke
            || body_smoke
            || tool_smoke.is_some()
            || physics_smoke
            || sweep_smoke
            || measured_smoke
            || c2_smoke
            || cloth_smoke
        {
            return Err(
                "--clock-smoke is a separate CC0-only deterministic scenario; use --asset cc0"
                    .into(),
            );
        }
        if frames.is_some_and(|n| n < 9) {
            return Err("--clock-smoke requires at least 9 frames".into());
        }
        frames = Some(frames.unwrap_or(12));
        wet_load = 0.6;
    }
    if pause_cache_smoke
        && (asset != Asset::Cc0
            || frames.is_some()
            || clock_smoke
            || exercise
            || ux_smoke
            || camera_smoke
            || body_smoke
            || tool_smoke.is_some()
            || physics_smoke
            || sweep_smoke
            || measured_smoke
            || c2_smoke
            || cloth_smoke
            || compare)
    {
        return Err(
            "--pause-cache-smoke requires --asset cc0 and no other bounded scenario/--frames"
                .into(),
        );
    }
    if regional_skin_detail && !matches!(asset, Asset::LegacyModel | Asset::LocalSample) {
        return Err("--regional-skin-detail requires a prepared Local LocalAsset or LocalSample model with visible skin reference".into());
    }
    if skin_smoke {
        if pose_correctives
            || regional_skin_detail
            || !matches!(asset, Asset::LegacyModel | Asset::LocalSample)
            || pause_cache_smoke
            || clock_smoke
            || exercise
            || ux_smoke
            || camera_smoke
            || body_smoke
            || tool_smoke.is_some()
            || physics_smoke
            || sweep_smoke
            || measured_smoke
            || c2_smoke
            || cloth_smoke
            || compare
            || portrait
            || hair_motion_smoke
            || hair_smoke
            || ui_show_modes
            || ui_page.is_some()
            || wet_load != 0.
        {
            return Err("--skin-smoke requires the prepared Local LocalAsset or LocalSample model and no other GUI scenario".into());
        }
        if frames.is_some_and(|n| n < 54) {
            return Err("--skin-smoke requires at least 54 frames".into());
        }
        frames = Some(frames.unwrap_or(56));
    }
    if startup_motion.is_some_and(|m| m == BodyMotion::BarbellSquat) && asset == Asset::Anatomy {
        return Err("--motion squat is unavailable on the anatomical envelope; select a supported human binding".into());
    }
    if startup_motion.is_some()
        && (squat_smoke
            || skin_smoke
            || pause_cache_smoke
            || clock_smoke
            || exercise
            || ux_smoke
            || camera_smoke
            || body_smoke
            || tool_smoke.is_some()
            || physics_smoke
            || sweep_smoke
            || measured_smoke
            || c2_smoke
            || cloth_smoke
            || hair_smoke
            || hair_motion_smoke)
    {
        return Err(
            "--motion is a startup motion selector, not combined with scripted GUI scenarios"
                .into(),
        );
    }
    if squat_smoke {
        if asset != Asset::LocalSample
            || skin_smoke
            || pause_cache_smoke
            || clock_smoke
            || exercise
            || ux_smoke
            || camera_smoke
            || body_smoke
            || tool_smoke.is_some()
            || physics_smoke
            || sweep_smoke
            || measured_smoke
            || c2_smoke
            || cloth_smoke
            || hair_smoke
            || hair_motion_smoke
            || compare
            || portrait
            || overlay
            || pose_correctives
            || regional_skin_detail
            || retarget
            || ui_page.is_some()
            || wet_load != 0.
        {
            return Err("--squat-smoke requires the prepared LocalSample local source and no other GUI scenario/visual opt-ins".into());
        }
        if frames.is_some_and(|n| n < 44) {
            return Err("--squat-smoke requires at least 44 frames".into());
        }
        frames = Some(frames.unwrap_or(48));
    }
    if rig_workflow_smoke {
        if asset != Asset::LocalSample
            || stocking_test
            || stockings
            || bones
            || startup_motion.is_some()
            || ui_page.is_some()
            || compare
            || ux_smoke
            || exercise
            || camera_smoke
            || skin_smoke
            || squat_smoke
            || clock_smoke
            || body_smoke
            || tool_smoke.is_some()
            || cloth_smoke
            || pause_cache_smoke
            || physics_smoke
            || sweep_smoke
            || c2_smoke
            || measured_smoke
        {
            return Err("--rig-workflow-smoke requires the prepared LocalSample binding and no other GUI scenario".into());
        }
        if frames.is_some_and(|n| n < 88) {
            return Err("--rig-workflow-smoke requires at least 88 frames".into());
        }
        frames = Some(frames.unwrap_or(90));
    }
    if rig_workflow_smoke {
        eprintln!("rig_workflow startup scene: editor_bytes={} scene_bytes={} actor_bytes={} mounted_bytes={}",
            std::mem::size_of::<Editor>(),std::mem::size_of::<Scene>(),
            std::mem::size_of::<rabbit_lab::local_asset_full::LocalLocalAsset>(),
            std::mem::size_of::<rabbit_lab::local_asset_full::knit::MountedKnit>());
    }
    let deterministic = ux_smoke
        || camera_smoke
        || body_smoke
        || skin_smoke
        || squat_smoke
        || rig_workflow_smoke
        || stocking_test
        || clock_smoke
        || exercise
        || pause_cache_smoke
        || tool_smoke.is_some()
        || physics_smoke
        || sweep_smoke
        || c2_smoke
        || measured_smoke
        || cloth_smoke
        || hair_smoke
        || hair_motion_smoke;
    if world_walk == Some(true) && deterministic {
        return Err("--world-walk is a scene playback option, not combined with deterministic solver/UI scenarios".into());
    }
    if world_walk == Some(true) && !asset.is_local() {
        return Err("--world-walk requires a local character".into());
    }
    let mut editor = Editor::new(
        frames,
        asset,
        retarget || camera_smoke || exercise || sweep_smoke || measured_smoke || c2_smoke,
        detail,
        strict_asset,
    )
    .map_err(|e| e.to_string())?;
    editor.clock_smoke = clock_smoke;
    let route_enabled = editor.scene.asset.is_local() && world_walk.unwrap_or(!deterministic);
    editor
        .scene
        .set_walk_route(route_enabled)
        .map_err(|e| e.to_string())?;
    if route_enabled && editor.running && editor.scene.p.motion == BodyMotion::Walk {
        editor.camera.frame_route();
    }
    if rig_workflow_smoke {
        eprintln!("rig_workflow scene constructed");
        editor.rig_ui.workflow_smoke = true;
        editor.activate_retarget();
        editor.set_playback_running(false);
        eprintln!("rig_workflow retarget prepared");
    }
    if let Some(motion) = startup_motion {
        editor
            .choose_motion(
                motion,
                match motion {
                    BodyMotion::Stand => "Stand",
                    BodyMotion::Walk => "Walk",
                    BodyMotion::Jump => "Jump",
                    BodyMotion::BarbellSquat => "Barbell squat",
                },
            )
            .map_err(|e| format!("--motion: {e}"))?;
    }
    if squat_smoke {
        editor
            .motion_support(BodyMotion::BarbellSquat)
            .map_err(|e| format!("--squat-smoke: {e}"))?;
        editor.squat_smoke = Some(Default::default());
        editor.panels.inspector = true;
        editor.panels.inspector_tab = 0;
    }
    if pose_correctives {
        editor
            .scene
            .set_pose_correctives_enabled(true)
            .map_err(|e| format!("--pose-correctives: {e}"))?;
    }
    if regional_skin_detail {
        editor
            .scene
            .set_regional_skin_detail_enabled(true)
            .map_err(|e| format!("--regional-skin-detail: {e}"))?;
    }
    if skin_smoke {
        if !editor.scene.pose_correctives_available()
            || !editor.scene.regional_skin_detail_available()
        {
            return Err(
                "Both visual enhancements require actual supported model bindings for --skin-smoke"
                    .into(),
            );
        }
        editor.skin_smoke = Some(Default::default());
        editor.seed_skin_smoke_pose().map_err(|e| e.to_string())?;
        editor.panels.inspector = true;
        editor.panels.inspector_tab = 1;
        editor.panels.material_tab = 0;
        editor.skin_smoke_focus_knee();
        editor.render_options.channel = rabbit_render::MaterialChannel::WorldNormal;
    }
    if pause_cache_smoke {
        editor.pause_cache_smoke = Some(Default::default());
        editor.activate_retarget();
        editor.scene.p.motion = BodyMotion::Stand;
        editor.set_playback_running(false);
    }
    editor.ux_smoke = ux_smoke;
    if ux_smoke {
        editor.set_playback_running(false);
    }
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
    let peak = std::rc::Rc::new(std::cell::Cell::new(0.0_f32));
    if stocking_test {
        if frames.unwrap_or_default() < 100 {
            return Err("--stocking-drag-smoke requires --frames 100 or more".into());
        }
        editor.rig_ui.smoke = Some(peak.clone());
    }
    if stockings || bones {
        if editor
            .scene
            .actor()
            .and_then(|a| a.source_joints())
            .is_none()
        {
            return Err("select --asset local_sample with its verified 52-joint packet".into());
        }
        if stockings {
            editor
                .scene
                .enable_stockings(true)
                .map_err(|e| e.to_string())?;
            editor.cloth_ui.pull_armed = true;
            editor.panels.inspector = true;
            editor.panels.inspector_tab = 7;
            if stocking_test {
                editor.set_playback_running(false);
                editor.cloth_ui.start();
            }
        }
        if calf {
            editor.focus_calf();
        }
    }
    let capture_receipt = capture::CaptureReceipt::new(screenshot.clone());
    editor.capture_receipt = capture_receipt.clone();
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
    if bones {
        editor.rig_ui.source_overlay = true;
        if !stockings && ui_page.is_none() {
            editor.panels.inspector_tab = 6;
        }
    }
    if let Some(page) = ui_page {
        editor.panels.start_page(&page);
    }
    if body_smoke {
        editor.open_body();
    }
    if let Some(view) = camera_view.as_deref() {
        use camera_rig::OrbitLock;
        match view {
            "level" => editor.camera.set_view(OrbitLock::Level),
            "top" => editor.camera.set_view(OrbitLock::Top),
            "front" => editor.camera.axis_view(0.),
            "side" => editor.camera.axis_view(std::f32::consts::FRAC_PI_2),
            _ => editor.camera.set_view(OrbitLock::Free),
        }
    }
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size(ui_size)
            .with_min_inner_size([950., 650.]),
        renderer: eframe::Renderer::Glow,
        ..Default::default()
    };
    if rig_workflow_smoke {
        eprintln!("rig_workflow native begin");
    }
    eframe::run_native(
        "RabbitEngine | Editor",
        options,
        Box::new(move |cc| {
            if editor.rig_ui.workflow_smoke {
                eprintln!("rig_workflow native app creation");
            }
            workspace::configure(&cc.egui_ctx);
            cc.egui_ctx.set_zoom_factor(ui_scale);
            Ok(Box::new(editor))
        }),
    )?;
    capture_receipt.verify()?;
    if stocking_test {
        println!("main_viewport_grip_peak_mm={}", peak.get());
        if peak.get() < 48. {
            return Err("main viewport failed to pick or pull the stocking".into());
        }
    }
    Ok(())
}

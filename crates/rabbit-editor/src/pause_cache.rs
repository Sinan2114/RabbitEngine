//! Paused primary-view cache. This is a conservative equality check over
//! actual rendering inputs, not an FPS estimate or an alternative solver path.
use crate::{
    camera_rig::CameraPose, character_ui::ReferenceKey, profiling::RenderCounts, scene::Asset,
    Editor,
};
use rabbit_body::{BodyEquipment, BodyMotion, Detail};
use rabbit_lab::full::FullParams;
use rabbit_render::{MaterialChannel, RenderOptions, StudioLight};
use std::time::Instant;

#[derive(Clone, Copy, PartialEq)]
pub(crate) struct PrimaryKey {
    instance: u64,
    revision: u64,
    asset: Asset,
    retarget: bool,
    head: bool,
    view: ReferenceKey,
    width: u32,
    height: u32,
    detail: Detail,
    motion: BodyMotion,
    equipment: BodyEquipment,
    diffusion: bool,
    param_shadows: bool,
    diagnostic: bool,
    pose_correctives: bool,
    acceleration: [f64; 3],
    compare: bool,
}
impl PrimaryKey {
    pub(crate) fn new(editor: &Editor) -> Self {
        let p = &editor.scene.p;
        Self {
            instance: editor.scene_generation,
            revision: editor.scene.visual_revision(),
            asset: editor.scene.asset,
            retarget: editor.scene.retarget,
            head: editor.scene.head_view,
            view: ReferenceKey::new(
                editor.camera.pose,
                editor.scene.floor_visible(),
                editor.render_options,
                editor.scene.placement(),
                editor.scene.renderer().dimensions(),
            ),
            width: editor.scene.renderer().dimensions().0,
            height: editor.scene.renderer().dimensions().1,
            detail: p.detail,
            motion: p.motion,
            equipment: p.equipment,
            diffusion: p.skin_diffusion,
            param_shadows: p.shadows,
            diagnostic: p.diagnostic,
            pose_correctives: p.pose_correctives,
            acceleration: p.external_accel_m_s2,
            compare: editor.compare,
        }
    }
}

/// Keep the ordinary egui loop alive during this test. Count real primary
/// GPU draws/readbacks/uploads for ten seconds, not just unchanged settings.
pub(crate) struct Smoke {
    phase: u8,
    start: Instant,
    idle: Option<Instant>,
    before: RenderCounts,
    ticks: u64,
    base_pose: Option<CameraPose>,
    base_hash: u64,
    framebuffer: (u32, u32),
}
impl Default for Smoke {
    fn default() -> Self {
        Self {
            phase: 0,
            start: Instant::now(),
            idle: None,
            before: Default::default(),
            ticks: 0,
            base_pose: None,
            base_hash: 0,
            framebuffer: (0, 0),
        }
    }
}
impl Smoke {
    fn expect_render(&self, e: &Editor, label: &str) {
        let r = e.primary_counts.since(self.before);
        assert_eq!(
            (r.draws, r.captures, r.uploads),
            (1, 1, 1),
            "{label}: one new primary render required"
        );
        println!("pause_cache_invalidation={label}");
    }
    fn expect_idle(&self, e: &Editor, label: &str) {
        let r = e.primary_counts.since(self.before);
        assert_eq!(
            (r.draws, r.captures, r.uploads),
            (0, 0, 0),
            "{label}: unexpected primary copy"
        );
    }
}
impl Editor {
    pub(crate) fn pause_cache_tick(&mut self, ctx: &eframe::egui::Context) {
        let Some(mut s) = self.pause_cache_smoke.take() else {
            return;
        };
        assert!(
            s.start.elapsed().as_secs_f64() < 60.,
            "paused cache test timed out"
        );
        let p = s.phase;
        match p {
            0 => {
                s.phase = 1;
            }
            1 => {
                s.expect_render(self, "initial");
                s.ticks = self.completed_ticks;
                s.framebuffer = self.scene.renderer().dimensions();
                s.phase = 22;
            }
            22 => {
                let size = self.scene.renderer().dimensions();
                if size != s.framebuffer {
                    s.expect_render(self, "initial viewport resize");
                } else {
                    s.expect_idle(self, "initial viewport settling");
                }
                s.framebuffer = size;
                if !self.viewport_sizing.pending(size) {
                    s.idle = Some(Instant::now());
                    s.phase = 2;
                }
            }
            2 => {
                s.expect_idle(self, "quiet");
                assert_eq!(self.completed_ticks, s.ticks, "paused clock moved");
                if s.idle.unwrap().elapsed().as_secs_f64() >= 10. {
                    println!(
                        "pause_cache_idle=pass quiet_seconds={:.3} draws=0 captures=0 uploads=0 ticks=0",
                        s.idle.unwrap().elapsed().as_secs_f64()
                    );
                    self.single_step();
                    assert_eq!(self.completed_ticks, s.ticks + 1);
                    s.ticks = self.completed_ticks;
                    s.phase = 3;
                }
            }
            3 => {
                s.expect_render(self, "Step");
                s.base_pose = Some(self.camera.pose);
                s.base_hash = self.primary_smoke_hash;
                self.camera.pose.yaw += 0.4;
                s.phase = 4;
            }
            4 => {
                s.expect_render(self, "orbit");
                assert_ne!(
                    self.primary_smoke_hash, s.base_hash,
                    "orbit pixels unchanged"
                );
                self.camera.pose = s.base_pose.unwrap();
                s.phase = 5;
            }
            5 => {
                s.expect_render(self, "orbit restored");
                assert_eq!(
                    self.primary_smoke_hash, s.base_hash,
                    "restored pose/lighting not pixel-identical"
                );
                self.render_options.channel = MaterialChannel::WorldNormal;
                s.phase = 6;
            }
            6 => {
                s.expect_render(self, "channel");
                self.render_options.channel = MaterialChannel::Lit;
                self.render_options.studio = StudioLight::Side;
                s.phase = 7;
            }
            7 => {
                s.expect_render(self, "light");
                self.render_options.display.exposure_ev = 0.5;
                self.render_options.micro_normal = !self.render_options.micro_normal;
                s.phase = 8;
            }
            8 => {
                s.expect_render(self, "material");
                self.scene.p.skin_diffusion = !self.scene.p.skin_diffusion;
                s.phase = 9;
            }
            9 => {
                s.expect_render(self, "skin diffusion");
                self.render_options.wet.load = 0.6;
                s.phase = 10;
            }
            10 => {
                s.expect_render(self, "wetness");
                let detail = if self.scene.p.detail == Detail::Far {
                    Detail::Close
                } else {
                    Detail::Far
                };
                self.reset(FullParams {
                    detail,
                    ..self.scene.p.clone()
                });
                assert_eq!(self.scene.p.detail, detail, "LOD reload failed");
                s.phase = 14;
            }
            14 => {
                s.expect_render(self, "LOD / scene identity");
                self.compare = true;
                self.compare_channel = MaterialChannel::WorldNormal;
                self.render_options = RenderOptions::default();
                s.phase = 18;
            }
            18 => {
                s.expect_render(self, "Compare enabled");
                assert!(self.texture.is_some() && self.compare_texture.is_some());
                assert_ne!(self.secondary_counts.captures, 0);
                s.framebuffer = self.scene.renderer().dimensions();
                s.phase = 23;
            }
            23 => {
                let size = self.scene.renderer().dimensions();
                if size != s.framebuffer {
                    s.expect_render(self, "Compare aspect resize");
                } else {
                    s.expect_idle(self, "Compare aspect settling");
                }
                s.framebuffer = size;
                if !self.viewport_sizing.pending(size) {
                    if let Some(path) = self.screenshot.take() {
                        self.capture_ui(ctx, path);
                    }
                    s.phase = 19;
                }
            }
            19 => {
                s.expect_idle(self, "Compare stable primary");
                s.phase = 20;
            }
            20 => {
                s.expect_idle(self, "Compare stable primary");
                assert_eq!(
                    self.completed_ticks, s.ticks,
                    "unexpected simulation tick on pause"
                );
                println!(
                    "pause_cache_workflows=pass step orbit_restore channel light material diffusion wetness lod compare screenshot (public CC0, no private-model fixtures)"
                );
                self.max_frames = Some(self.frames + 1);
                // Keep state until the final frame is painted, so screenshot
                // handling and the final native bounded report stay unified.
                s.phase = 21;
            }
            _ => {}
        }
        // During the long quiet period keep the original warmed counters.
        if p != 2 || s.phase != 2 {
            s.before = self.primary_counts;
        }
        self.pause_cache_smoke = Some(s);
    }
}

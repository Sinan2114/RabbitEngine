//! Bounded integration check: sends real egui pointer/keyboard events to the native
//! editor without moving the system cursor. Absent --ui-smoke, no probes are stored.
use super::{scene::Asset, Editor};
use eframe::egui::{self, Context, Event, Id, Key, Modifiers, PointerButton, RawInput, Response};
fn enabled(ctx: &Context) -> bool {
    ctx.data(|d| d.get_temp::<bool>(Id::unique("ux.record")).unwrap_or(false))
}
fn id(key: &str) -> Id {
    Id::unique(("ux.probe", key))
}
pub(crate) trait Tag {
    fn pipe_tag(self, key: &str) -> Self;
}
impl Tag for Response {
    fn pipe_tag(self, key: &str) -> Self {
        tag(self, key)
    }
}
pub(crate) fn tag(r: Response, key: &str) -> Response {
    if enabled(&r.ctx) {
        r.ctx.data_mut(|d| d.insert_temp(id(key), r.rect));
    }
    r
}
pub(crate) fn mark(ctx: &Context, key: &str) {
    if enabled(ctx) {
        ctx.data_mut(|d| d.insert_temp(id(key), true));
    }
}
fn seen(ctx: &Context, key: &str) -> bool {
    ctx.data(|d| d.get_temp::<bool>(id(key)).unwrap_or(false))
}
pub(crate) fn input(f: u32, ctx: &Context, i: &mut RawInput) {
    if f < 2 {
        ctx.data_mut(|d| d.insert_temp(Id::unique("ux.record"), true));
        return;
    }
    let pointer = |key: &str, click: bool, i: &mut RawInput| {
        let rect = ctx
            .data(|d| d.get_temp::<egui::Rect>(id(key)))
            .unwrap_or_else(|| panic!("UI smoke: missing {key} at {f}"));
        let pos = rect.center();
        i.events.push(Event::PointerMoved(pos));
        if click {
            for pressed in [true, false] {
                i.events.push(Event::PointerButton {
                    pos,
                    button: PointerButton::Primary,
                    pressed,
                    modifiers: Modifiers::NONE,
                });
            }
        }
    };
    let key = |key: Key, mods: Modifiers, i: &mut RawInput| {
        i.events.push(Event::ModifiersChanged(mods));
        for pressed in [true, false] {
            i.events.push(Event::Key {
                key,
                physical_key: Some(key),
                pressed,
                repeat: false,
                modifiers: mods,
            });
        }
    };
    match f {
        2 | 4 => pointer("play", true, i),
        6 => pointer("asset selection", true, i),
        8 => pointer("CC0 Human", true, i),
        9 | 11 => pointer("Body Editor", true, i),
        10 => pointer("body:back", true, i),
        12 => pointer("body:open-local_asset", true, i),
        // Restore the original Character workspace before its existing search
        // workflow; the new body-navigation check has already succeeded.
        13 => pointer("Character", true, i),
        14 | 33 => key(
            Key::K,
            Modifiers {
                ctrl: true,
                command: true,
                ..Modifiers::NONE
            },
            i,
        ),
        16 => i.events.push(Event::Text("drying".into())),
        18 | 37 => key(Key::Enter, Modifiers::NONE, i),
        21 | 22 => {
            let r = ctx
                .data(|d| d.get_temp::<egui::Rect>(id("water slider")))
                .expect("water slider visible");
            let pos = egui::pos2(r.left() + 34., r.center().y);
            i.events.push(Event::PointerMoved(pos));
            i.events.push(Event::PointerButton {
                pos,
                button: PointerButton::Primary,
                pressed: f == 21,
                modifiers: Modifiers::NONE,
            });
        }
        24 => pointer("Hair", true, i),
        // The public CC0 fixture has no fitted groom.
        29 => pointer("Camera", true, i),
        31 => pointer("far LOD", true, i),
        35 => i.events.push(Event::Text("contact pressure".into())),
        40 => pointer("Tissue", true, i),
        52 => i.events.push(Event::PointerMoved(egui::pos2(16., 65.))),
        64..=163 => pointer("help:damping", false, i),
        167 => pointer("help:damping", true, i),
        _ => {}
    }
}
impl Editor {
    pub(crate) fn verify_ux(&mut self, ctx: &Context) {
        if self.frames > 110 && self.frames < 165 && seen(ctx, "hovered") {
            if let Some(path) = self.screenshot.take() {
                self.capture_ui(ctx, path);
            }
        }
        match self.frames {
            3 => assert!(self.running, "Play button"),
            5 => assert!(!self.running, "Pause button"),
            9 | 11 => {
                assert_eq!(
                    self.scene.asset,
                    Asset::Cc0,
                    "opening Body Editor must not swap model"
                );
                assert_eq!(self.panels.inspector_tab, 4, "unsupported body page");
            }
            10 => {
                assert_eq!(
                    self.scene.asset,
                    Asset::Cc0,
                    "Back to Scene must keep model"
                );
                assert_eq!(self.panels.inspector_tab, 0, "Back to Scene");
            }
            13 => assert_eq!(
                self.scene.asset,
                Asset::Cc0,
                "unavailable local model must not replace the public CC0 scene"
            ),
            15 => assert!(self.panels.finder, "Ctrl+K"),
            19 => assert_eq!(
                (self.panels.inspector_tab, self.panels.material_tab),
                (2, 1),
                "keyboard search: water"
            ),
            23 => assert!(self.render_options.wet.load > 0., "water slider"),
            27 => assert!(
                !self.scene.hair_enabled(),
                "public asset must not expose a fitted groom"
            ),
            32 => assert_eq!(self.scene.p.detail, rabbit_body::Detail::Far, "LOD picker"),
            38 => {
                assert_eq!(self.panels.inspector_tab, 3, "search: pressure");
                assert!(matches!(
                    self.lab.config.preset,
                    crate::physics_lab::Preset::Pressure
                ));
            }
            41 => assert_eq!(self.panels.inspector_tab, 1, "tissue tab"),
            165 => assert!(seen(ctx, "hovered"), "actual tooltip must paint"),
            172 => {
                assert!(seen(ctx, "pinned"), "click should pin guide");
                println!(
                    "ui_workflows=pass play pause CC0-selection body-navigation disabled-local-selection search wetness no-fitted-groom lod pressure tissue hover pin"
                );
            }
            _ => {}
        }
    }
}

/// Show a real native mode menu in a bounded capture without touching the system pointer.
pub(crate) fn show_modes(frame: u32, ctx: &Context, r: &mut RawInput, compare: bool) {
    if frame < 2 {
        ctx.data_mut(|d| d.insert_temp(Id::unique("ux.record"), true));
        return;
    }
    if frame == 8 {
        let rect = ctx
            .data(|d| {
                d.get_temp::<egui::Rect>(id(if compare { "selector B" } else { "selector A" }))
            })
            .expect("visible mode chooser");
        let pos = rect.center();
        r.events.push(Event::PointerMoved(pos));
        for pressed in [true, false] {
            r.events.push(Event::PointerButton {
                pos,
                button: PointerButton::Primary,
                pressed,
                modifiers: Modifiers::NONE,
            });
        }
    }
}

pub(crate) fn record_rect(ctx: &Context, key: &str, rect: egui::Rect) {
    if enabled(ctx) {
        ctx.data_mut(|d| d.insert_temp(id(key), rect));
    }
}
fn rect(ctx: &Context, key: &str) -> egui::Rect {
    ctx.data(|d| d.get_temp::<egui::Rect>(id(key)))
        .expect("tagged editor image")
}
fn pointer(i: &mut RawInput, pos: egui::Pos2, button: PointerButton, state: bool) {
    i.events.push(Event::PointerMoved(pos));
    i.events.push(Event::PointerButton {
        pos,
        button,
        pressed: state,
        modifiers: Modifiers::NONE,
    });
}
fn key(i: &mut RawInput, key: Key, pressed: bool, mods: Modifiers) {
    i.events.push(Event::ModifiersChanged(mods));
    i.events.push(Event::Key {
        key,
        physical_key: Some(key),
        pressed,
        repeat: false,
        modifiers: mods,
    });
}
fn click(i: &mut RawInput, p: egui::Pos2) {
    pointer(i, p, PointerButton::Primary, true);
    pointer(i, p, PointerButton::Primary, false);
}
fn wheel(i: &mut RawInput, p: egui::Pos2, delta: f32) {
    i.events.push(Event::PointerMoved(p));
    i.events.push(Event::MouseWheel {
        unit: egui::MouseWheelUnit::Point,
        delta: egui::vec2(0., delta),
        phase: egui::TouchPhase::Move,
        source: egui::MouseWheelSource::Unknown,
        modifiers: Modifiers::NONE,
    });
}
pub(crate) fn camera_input(f: u32, ctx: &Context, i: &mut RawInput, extended: bool, local: bool) {
    if f < 2 {
        ctx.data_mut(|d| d.insert_temp(Id::unique("ux.record"), true));
        return;
    }
    let c = rect(ctx, "camera A").center();
    match f {
        4..=10 => wheel(i, c, 90.),
        16 => pointer(i, c, PointerButton::Secondary, true),
        17 => i.events.push(Event::PointerMoved(c + egui::vec2(42., 18.))),
        18 => pointer(i, c + egui::vec2(42., 18.), PointerButton::Secondary, false),
        22 => pointer(i, c, PointerButton::Middle, true),
        23 => i
            .events
            .push(Event::PointerMoved(c + egui::vec2(-40., 16.))),
        24 => pointer(i, c + egui::vec2(-40., 16.), PointerButton::Middle, false),
        30 | 120 => {
            key(i, Key::Home, true, Modifiers::NONE);
            key(i, Key::Home, false, Modifiers::NONE);
        }
        36 | 38 => click(i, rect(ctx, "camera focus point").center()),
        46..=50 => wheel(i, rect(ctx, "camera A").center(), 60.),
        90 => click(i, rect(ctx, "camera nav").center()),
        92 => i.events.push(Event::PointerMoved(c)),
        94 => key(i, Key::D, true, Modifiers::NONE),
        102 => key(i, Key::D, false, Modifiers::NONE),
        104 | 114 => {
            key(i, Key::Escape, true, Modifiers::NONE);
            key(i, Key::Escape, false, Modifiers::NONE);
        }
        110 => {
            let m = Modifiers {
                ctrl: true,
                command: true,
                ..Modifiers::NONE
            };
            key(i, Key::K, true, m);
            key(i, Key::K, false, m);
        }
        146 => click(i, rect(ctx, "Walk").center()),
        151 | 152 => {
            let r = rect(ctx, "cadence slider");
            let p = egui::pos2(r.left() + 45., r.center().y);
            pointer(i, p, PointerButton::Primary, f == 151);
        }
        157 => click(i, rect(ctx, "cadence reset").center()),
        163 if extended && local => click(i, rect(ctx, "compare toggle").center()),
        165 if extended && local => click(i, rect(ctx, "walk-roam").center()),
        182 if extended && local => click(i, rect(ctx, "camera-track").center()),
        192 | 204 if extended && local => click(i, rect(ctx, "play").center()),
        202 if extended && local => click(i, rect(ctx, "walk-in-place").center()),
        215 | 222 if extended => click(i, rect(ctx, "camera-view-menu").center()),
        217 if extended => click(i, rect(ctx, "Top view").center()),
        224 if extended => click(i, rect(ctx, "Level turntable").center()),
        228 if extended => pointer(i, c, PointerButton::Secondary, true),
        229 if extended => i.events.push(Event::PointerMoved(c + egui::vec2(65., 70.))),
        230 if extended => pointer(i, c + egui::vec2(65., 70.), PointerButton::Secondary, false),
        _ => {}
    }
}
pub(crate) fn squat_input(f: u32, ctx: &Context, i: &mut RawInput) {
    if f < 2 {
        ctx.data_mut(|d| d.insert_temp(Id::unique("ux.record"), true));
        return;
    }
    let label = match f {
        2 | 36 => Some("Squat"),
        33 => Some("Stand"),
        _ => None,
    };
    if let Some(label) = label {
        click(i, rect(ctx, label).center());
    }
}

pub(crate) fn skin_input(f: u32, ctx: &Context, i: &mut RawInput) {
    if f < 2 {
        ctx.data_mut(|d| d.insert_temp(Id::unique("ux.record"), true));
        return;
    }
    let which = match f {
        5 | 8 | 13 | 18 => Some("skin:regional"),
        2 | 22 | 26 => Some("skin:correctives"),
        _ => None,
    };
    if let Some(key) = which {
        click(i, rect(ctx, key).center());
    }
}

pub(crate) fn tool_input(f: u32, ctx: &Context, i: &mut RawInput) {
    if f < 2 {
        ctx.data_mut(|d| d.insert_temp(Id::unique("ux.record"), true));
        return;
    }
    if f == 12 {
        click(i, rect(ctx, "camera focus point").center());
    }
}
impl Editor {
    pub(crate) fn verify_camera_smoke(&mut self, ctx: &Context) {
        let pose = self.camera.pose;
        match self.frames {
            13 => assert!(pose.span < 1.6, "wheel must magnify actual view"),
            20 => assert!(
                (pose.yaw - 0.35).abs() > 0.05 && (pose.pitch - 0.16).abs() > 0.05,
                "right drag orbit"
            ),
            25 => {
                assert!(self.camera.selected.is_none());
                assert_eq!(self.camera.focus_label, "Free pivot");
            }
            32 => assert!(pose.span > 1.8, "Home frames model"),
            41 => {
                assert!(self.camera.selected.is_some(), "double-click focus");
                assert!(pose.span <= 0.38);
            }
            65 => {
                assert!(pose.span < 0.24, "macro focus span");
                println!("macro_framebuffer={:?}", self.scene.renderer().dimensions());
                if let Some(p) = self.screenshot.take() {
                    self.capture_ui(ctx, p);
                }
            }
            93 => {
                assert!(self.camera.fly, "navigate mode");
            }
            103 => assert_eq!(
                self.camera.focus_label, "Free navigation",
                "navigation keyboard movement"
            ),
            105 => assert!(!self.camera.fly, "Esc leaves navigation"),
            112 => assert!(
                self.panels.finder,
                "Ctrl+K search survives camera navigation"
            ),
            123 => {
                assert!(pose.span > 1.8);
                self.compare = true;
            }
            140 => {
                assert!(self.compare_texture.is_some());
                assert_eq!(self.scene.floor_visible(), self.scene.asset.is_local());
                println!(
                    "camera_workflows=pass wheel orbit pan focus macro navigate esc finder compare floor-support"
                );
            }
            148 => assert_eq!(self.scene.p.motion, rabbit_body::BodyMotion::Walk),
            154 => assert!(
                (self.scene.rig().walk_frequency_hz() - 0.9).abs() > 0.05,
                "cadence controller changes actual gait"
            ),
            160 => {
                assert!((self.scene.rig().walk_frequency_hz() - 0.9).abs() < 1e-9);
                println!("walk_cadence_ui=pass changed_and_reset");
            }
            _ => {}
        }
        if !self.max_frames.is_some_and(|n| n >= 240) {
            return;
        }
        if self.scene.asset == Asset::Cc0 {
            match self.frames {
                219 => assert!(
                    (pose.pitch - std::f32::consts::FRAC_PI_2).abs() < 1e-5,
                    "actual Top menu"
                ),
                226 => {
                    assert!(pose.pitch.abs() < 1e-5, "actual Level menu");
                    ctx.data_mut(|d| d.insert_temp(id("level_yaw"), pose.yaw));
                }
                232 => {
                    let yaw = ctx.data(|d| d.get_temp::<f32>(id("level_yaw"))).unwrap();
                    assert!(pose.pitch.abs() < 1e-5 && (pose.yaw - yaw).abs() > 0.05);
                    println!("public_camera_top_level=pass; local roam intentionally unavailable");
                }
                _ => {}
            }
            return;
        }
        type Sample = (crate::world_walk::Placement, [f32; 3], f32, u64);
        let sample = (
            self.scene.placement(),
            self.camera.pose.pivot,
            self.scene.walk_route.diagnostics().distance_m,
            self.completed_ticks,
        );
        let save = |name| ctx.data_mut(|d| d.insert_temp(id(name), sample));
        let load = |name| {
            ctx.data(|d| d.get_temp::<Sample>(id(name)))
                .expect("world camera sample")
        };
        match self.frames {
            168 => {
                assert!(
                    self.scene.walk_route.enabled() && !self.compare && !self.camera.follow_actor
                );
                save("world_fixed");
            }
            180 => {
                let old = load("world_fixed");
                assert!(sample.2 > old.2 + 0.05, "actual route distance advances");
                assert_eq!(
                    sample.1, old.1,
                    "camera remains fixed in world while the actor moves"
                );
                assert_ne!(sample.0, old.0);
            }
            185 => {
                assert!(self.camera.follow_actor);
                save("world_follow");
            }
            190 => {
                let old = load("world_follow");
                assert!(sample.2 > old.2);
                let expected = sample.0.world_point(old.0.local_point(old.1));
                let error = expected
                    .into_iter()
                    .zip(sample.1)
                    .map(|(a, b)| (a - b).powi(2))
                    .sum::<f32>()
                    .sqrt();
                assert!(error < 0.003, "actual root track mismatch {error}");
            }
            194 => {
                assert!(!self.running);
                save("world_paused");
            }
            200 => {
                let old = load("world_paused");
                assert_eq!(
                    (sample.0, sample.3),
                    (old.0, old.3),
                    "pause must freeze actor and placement"
                );
            }
            206 => assert!(self.running && !self.scene.walk_route.enabled()),
            213 => {
                let old = load("world_paused");
                assert_eq!(
                    sample.0, old.0,
                    "In place must freeze current world location"
                );
                assert!(sample.3 > old.3, "In-place playback still steps body");
            }
            219 => assert!(
                (pose.pitch - std::f32::consts::FRAC_PI_2).abs() < 1e-5,
                "actual Top menu"
            ),
            226 => {
                assert!(pose.pitch.abs() < 1e-5, "actual Level menu");
                ctx.data_mut(|d| d.insert_temp(id("level_yaw"), pose.yaw));
            }
            232 => {
                let yaw = ctx.data(|d| d.get_temp::<f32>(id("level_yaw"))).unwrap();
                assert!(
                    pose.pitch.abs() < 1e-5 && (pose.yaw - yaw).abs() > 0.05,
                    "Level turntable horizontal lock"
                );
                println!("camera_world_workflows=pass fixed_world_roam real_root_track pause_freezes_placement in_place_body_ticks top_menu level_horizontal_orbit");
            }
            _ => {}
        }
    }
}

pub(crate) fn rig_workflow_input(f: u32, ctx: &Context, i: &mut RawInput) {
    if f < 2 {
        ctx.data_mut(|d| d.insert_temp(Id::unique("ux.record"), true));
        return;
    }
    let button = match f {
        2 => Some("Rig"),
        4 => Some("rig-filter"),
        8 => Some("rig-joint:LeftForeArm"),
        10 => Some("rig-focus"),
        12 => Some("rig-pose"),
        18 => Some("rig-reset"),
        21 => Some("rig-ik"),
        25 => Some("Cloth"),
        28 => Some("cloth-mounted"),
        31 => Some("cloth-focus"),
        33 => Some("cloth-run"),
        35 => Some("cloth-mechanics"),
        46 => Some("cloth-moisture"),
        58 => Some("cloth-wet"),
        65 => Some("cloth-view:Moisture"),
        82 => Some("cloth-run"),
        _ => None,
    };
    if let Some(b) = button {
        click(i, rect(ctx, b).center());
    }
    if f == 5 {
        i.events.push(Event::Text("LeftForeArm".into()));
    }
    if matches!(f, 14 | 15) {
        let r = rect(ctx, "rig-angle-X");
        pointer(
            i,
            egui::pos2(r.left() + 34., r.center().y),
            PointerButton::Primary,
            f == 14,
        );
    }
}

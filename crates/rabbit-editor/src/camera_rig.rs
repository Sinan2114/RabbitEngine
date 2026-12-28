//! World-space orthographic workstation navigation. Zoom controls the
//! magnification independently of clip distance; stage placement is separate.
use crate::world_walk::Placement;
use eframe::egui::{self, Vec2};
use rabbit_render::Camera;
const MIN_SPAN: f32 = 0.025;
const MAX_SPAN: f32 = 20.;
const PI: f32 = std::f32::consts::PI;
const MAX_STAGE_PAN: f32 = 24.;
const EASE_S: f32 = 0.095;
type V = [f32; 3];
fn add(a: V, b: V) -> V {
    std::array::from_fn(|i| a[i] + b[i])
}
fn sub(a: V, b: V) -> V {
    std::array::from_fn(|i| a[i] - b[i])
}
fn mul(a: V, k: f32) -> V {
    a.map(|v| v * k)
}
fn dot(a: V, b: V) -> f32 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}
fn cross(a: V, b: V) -> V {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn unit(v: V) -> V {
    mul(v, 1. / dot(v, v).sqrt().max(1e-7))
}
pub(crate) fn project(p: V, rect: egui::Rect, c: Camera) -> egui::Pos2 {
    let (r, u, _) = basis(c);
    let p = sub(p, c.target);
    let k = rect.height() / c.vertical_span_m;
    rect.center() + egui::vec2(dot(p, r) * k, -dot(p, u) * k)
}
fn basis(c: Camera) -> (V, V, V) {
    let f = unit(sub(c.target, c.eye));
    let r = unit(cross(f, c.up));
    (r, cross(r, f), f)
}
/// Use raw egui 0.38 wheel events (its smoothed delta would ease a second
/// time). Convert native line wheels to the same point units as touchpads.
pub(crate) fn wheel_points(events: &[egui::Event], height: f32) -> f32 {
    events
        .iter()
        .filter_map(|e| match e {
            egui::Event::MouseWheel {
                unit,
                delta,
                phase,
                modifiers,
                ..
            } if !modifiers.command
                && !modifiers.ctrl
                && !matches!(phase, egui::TouchPhase::End | egui::TouchPhase::Cancel) =>
            {
                let scale = match unit {
                    egui::MouseWheelUnit::Point => 1.,
                    egui::MouseWheelUnit::Line => 40.,
                    egui::MouseWheelUnit::Page => height,
                };
                Some(delta.y * scale)
            }
            _ => None,
        })
        .sum()
}
pub(crate) fn plane_point(c: Camera, rect: egui::Rect, pos: egui::Pos2) -> V {
    let nd = (pos - rect.center()) / rect.height().max(1.);
    plane_offset(c, nd)
}
fn plane_offset(c: Camera, nd: Vec2) -> V {
    let (r, u, _) = basis(c);
    add(
        c.target,
        add(
            mul(r, nd.x * c.vertical_span_m),
            mul(u, -nd.y * c.vertical_span_m),
        ),
    )
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct CameraPose {
    pub pivot: V,
    pub yaw: f32,
    pub pitch: f32,
    pub span: f32,
    depth_guard_m: f32,
}
impl CameraPose {
    /// Fit the closest safe eye to the transformed joint envelope rather
    /// than move through the model as magnification increases. Avoid an
    /// unnecessarily remote virtual eye (half-float SSS depth precision).
    fn distance(self) -> f32 {
        self.depth_guard_m.max((self.span * 1.15).clamp(0.70, 24.))
    }
    fn min_pitch(self) -> f32 {
        ((0.045 - self.pivot[1]) / self.distance())
            .clamp(-1., 1.)
            .asin()
    }
    fn effective_pitch(self) -> f32 {
        self.pitch.clamp(self.min_pitch(), PI * 0.5)
    }
    fn bound(&mut self) {
        self.pivot[0] = self.pivot[0].clamp(-MAX_STAGE_PAN, MAX_STAGE_PAN);
        self.pivot[1] = self.pivot[1].clamp(0.02, 10.);
        self.pivot[2] = self.pivot[2].clamp(-MAX_STAGE_PAN, MAX_STAGE_PAN);
        self.span = self.span.clamp(MIN_SPAN, MAX_SPAN);
        self.yaw = (self.yaw + PI).rem_euclid(2. * PI) - PI;
        self.pitch = self.effective_pitch();
    }
    pub fn camera(self) -> Camera {
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.effective_pitch().sin_cos();
        let direction = [sy * cp, sp, cy * cp];
        let distance = self.distance();
        // Analytic up remains perpendicular even in exact overhead view.
        let up = [-sy * sp, cp, -cy * sp];
        Camera {
            eye: add(self.pivot, mul(direction, distance)),
            target: self.pivot,
            up,
            vertical_span_m: self.span,
            near_m: (self.span * 0.001).clamp(0.001, 0.02),
            far_m: distance + 260.,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum OrbitLock {
    #[default]
    Free,
    Level,
    Top,
}
impl OrbitLock {
    pub fn label(self) -> &'static str {
        match self {
            Self::Free => "Orbit",
            Self::Level => "Level",
            Self::Top => "Top",
        }
    }
}
#[derive(Clone, Copy)]
struct ZoomMotion {
    target_span: f32,
    anchor_world: V,
    anchor_nd: Vec2,
}
pub(crate) struct CameraRig {
    pub pose: CameraPose,
    pub selected: Option<V>,
    selected_actor: bool,
    pub focus_label: &'static str,
    pub fly: bool,
    pub head_mode: bool,
    portrait_return: Option<(CameraPose, Option<V>, &'static str, bool, OrbitLock)>,
    pub nav_focus: bool,
    pub nav_rects: [Option<egui::Rect>; 2],
    pub high_res_inspection: bool,
    pub lock: OrbitLock,
    pub follow_actor: bool,
    pub zoom_speed: f32,
    zoom: Option<ZoomMotion>,
}
impl Default for CameraRig {
    fn default() -> Self {
        Self {
            pose: CameraPose {
                pivot: [0., 0.87, 0.03],
                yaw: 0.35,
                pitch: 0.16,
                span: 2.08,
                depth_guard_m: 2.2,
            },
            selected: None,
            selected_actor: false,
            focus_label: "Character",
            fly: false,
            head_mode: false,
            portrait_return: None,
            nav_focus: false,
            nav_rects: [None, None],
            high_res_inspection: true,
            lock: OrbitLock::Free,
            follow_actor: false,
            zoom_speed: 1.,
            zoom: None,
        }
    }
}
impl CameraRig {
    fn cancel_zoom(&mut self) {
        self.zoom = None;
    }
    pub fn frame_body(&mut self, profile_height: f32, center: V) {
        self.cancel_zoom();
        self.pose.pivot = center;
        self.pose.span = (profile_height * 1.24).clamp(1.2, MAX_SPAN);
        self.pose.bound();
        self.selected = None;
        self.selected_actor = false;
        self.focus_label = "Character";
        self.head_mode = false;
        self.portrait_return = None;
    }
    pub fn frame_route(&mut self) {
        self.cancel_zoom();
        self.pose = CameraPose {
            pivot: [1.6, 0.72, 0.],
            yaw: 0.32,
            pitch: 0.54,
            span: 5.0,
            depth_guard_m: 2.2,
        };
        self.lock = OrbitLock::Free;
        self.selected = None;
        self.selected_actor = false;
        self.focus_label = "Route";
        self.follow_actor = false;
        self.head_mode = false;
        self.portrait_return = None;
    }
    pub fn begin_portrait(&mut self, head: V) {
        if self.portrait_return.is_none() {
            self.portrait_return = Some((
                self.pose,
                self.selected,
                self.focus_label,
                self.selected_actor,
                self.lock,
            ));
        }
        self.focus_actor(head, "Head");
        self.lock = OrbitLock::Free;
        self.pose.yaw = 0.19;
        self.pose.pitch = 0.025;
        self.set_span(0.35);
        self.head_mode = true;
    }
    pub fn end_portrait(&mut self) -> bool {
        self.cancel_zoom();
        self.head_mode = false;
        if let Some((pose, selected, label, actor, lock)) = self.portrait_return.take() {
            self.pose = pose;
            self.selected = selected;
            self.focus_label = label;
            self.selected_actor = actor;
            self.lock = lock;
            true
        } else {
            false
        }
    }
    pub fn home(&mut self, profile_height: f32, center: V) {
        let zoom_speed = self.zoom_speed;
        let follow = self.follow_actor;
        let high_res = self.high_res_inspection;
        *self = Self::default();
        self.zoom_speed = zoom_speed;
        self.follow_actor = follow;
        self.high_res_inspection = high_res;
        self.frame_body(profile_height, center);
    }
    pub fn focus(&mut self, p: V, label: &'static str) {
        self.focus_inner(p, label, false);
    }
    pub fn focus_actor(&mut self, p: V, label: &'static str) {
        self.focus_inner(p, label, true);
    }
    fn focus_inner(&mut self, p: V, label: &'static str, actor: bool) {
        if p.iter().all(|v| v.is_finite()) {
            self.cancel_zoom();
            self.selected = Some(p);
            self.selected_actor = actor;
            self.focus_label = label;
            self.pose.pivot = p;
            self.pose.span = self.pose.span.min(0.38);
            self.pose.bound();
        }
    }
    pub fn frame_selection(&mut self) -> bool {
        if let Some(p) = self.selected {
            self.cancel_zoom();
            self.pose.pivot = p;
            self.pose.span = 0.38;
            self.pose.bound();
            true
        } else {
            false
        }
    }
    /// Real placement changes update attached selection; optional root tracking
    /// moves the inspection pivot independently of the rendered actor transform.
    pub fn actor_placed(&mut self, old: Placement, new: Placement) {
        if old == new {
            return;
        }
        let map = |p| new.world_point(old.local_point(p));
        if self.selected_actor {
            self.selected = self.selected.map(map);
        }
        if let Some((pose, selected, _, actor, _)) = self.portrait_return.as_mut() {
            if *actor {
                *selected = selected.map(map);
            }
            if self.follow_actor {
                pose.pivot = map(pose.pivot);
                pose.bound();
            }
        }
        if self.follow_actor {
            self.pose.pivot = map(self.pose.pivot);
            if let Some(z) = self.zoom.as_mut() {
                z.anchor_world = map(z.anchor_world);
            }
            self.pose.bound();
        }
    }
    /// Actor-local physics positions are mapped to actual world joints by
    /// the editor before calling this. The additional 45cm enclosure covers
    /// surface skin, hair, local contact prop and garment beyond joint axes.
    pub fn guard_actor(&mut self, points: impl IntoIterator<Item = V>) {
        let (sy, cy) = self.pose.yaw.sin_cos();
        let (sp, cp) = self.pose.effective_pitch().sin_cos();
        let dir = [sy * cp, sp, cy * cp];
        let nearest = points
            .into_iter()
            .filter(|p| p.iter().all(|v| v.is_finite()))
            .map(|p| dot(sub(p, self.pose.pivot), dir))
            .fold(0., f32::max);
        self.pose.depth_guard_m = (nearest + 0.45).max(0.70);
    }
    pub fn set_view(&mut self, lock: OrbitLock) {
        self.cancel_zoom();
        self.lock = lock;
        match lock {
            OrbitLock::Free => {}
            OrbitLock::Level => self.pose.pitch = 0.,
            OrbitLock::Top => self.pose.pitch = PI * 0.5,
        }
        self.pose.bound();
    }
    pub fn axis_view(&mut self, yaw: f32) {
        self.set_view(OrbitLock::Free);
        self.pose.yaw = yaw;
        self.pose.pitch = 0.;
        self.pose.bound();
    }
    pub fn orbit(&mut self, d: Vec2, _navigate: bool) {
        if d == Vec2::ZERO {
            return;
        }
        self.cancel_zoom();
        self.pose.yaw -= d.x * 0.0055;
        match self.lock {
            OrbitLock::Free => self.pose.pitch += d.y * 0.0055,
            OrbitLock::Level => self.pose.pitch = 0.,
            OrbitLock::Top => self.pose.pitch = PI * 0.5,
        }
        self.pose.bound();
    }
    pub fn pan(&mut self, d: Vec2, image: egui::Rect) {
        if d == Vec2::ZERO {
            return;
        }
        self.cancel_zoom();
        let (right, up, _) = basis(self.pose.camera());
        let scale = self.pose.span / image.height().max(1.);
        self.pose.pivot = add(
            self.pose.pivot,
            add(mul(right, -d.x * scale), mul(up, d.y * scale)),
        );
        self.pose.bound();
        self.focus_label = "Free pivot";
        self.selected = None;
        self.selected_actor = false;
    }
    /// Queue exponential magnification; the actual current pose is unchanged
    /// until a time-based advance. Every sample keeps its focus ray anchored.
    pub fn wheel(&mut self, amount: f32, image: egui::Rect, at: egui::Pos2) {
        if !amount.is_finite() || amount == 0. || !image.is_positive() {
            return;
        }
        let nd = (at - image.center()) / image.height().max(1.);
        let base = self.zoom.map_or(self.pose.span, |z| z.target_span);
        let target = (base
            * (-amount * 0.0024 * self.zoom_speed)
                .clamp(-0.65, 0.65)
                .exp())
        .clamp(MIN_SPAN, MAX_SPAN);
        if (target - self.pose.span).abs() < 1e-7 {
            self.cancel_zoom();
            return;
        }
        self.zoom = Some(ZoomMotion {
            target_span: target,
            anchor_world: plane_offset(self.pose.camera(), nd),
            anchor_nd: nd,
        });
    }
    /// In logarithmic span space, alpha=1-exp(-dt/tau) gives the same
    /// trajectory at 30/60/120Hz. No per-frame fixed smoothing factor.
    pub fn advance_zoom(&mut self, dt: f32) {
        let Some(z) = self.zoom else { return };
        if !dt.is_finite() || dt <= 0. {
            return;
        }
        let alpha = 1. - (-dt.min(0.12) / EASE_S).exp();
        let log = self.pose.span.ln() + (z.target_span.ln() - self.pose.span.ln()) * alpha;
        let done = (z.target_span.ln() - log).abs() < 0.001;
        self.pose.span = if done { z.target_span } else { log.exp() };
        let after = plane_offset(self.pose.camera(), z.anchor_nd);
        self.pose.pivot = add(self.pose.pivot, sub(z.anchor_world, after));
        self.pose.bound();
        if done {
            self.cancel_zoom();
        }
    }
    pub fn navigate(&mut self, ctx: &egui::Context, dt: f32) {
        if !self.fly || !self.nav_focus || !dt.is_finite() {
            return;
        }
        let drive = ctx.input(|i| {
            let axis = |a, b| (i.key_down(a) as u8 as f32) - (i.key_down(b) as u8 as f32);
            (
                axis(egui::Key::D, egui::Key::A),
                axis(egui::Key::E, egui::Key::Q),
                axis(egui::Key::W, egui::Key::S),
                i.modifiers.shift,
            )
        });
        let (sy, cy) = self.pose.yaw.sin_cos();
        let right = [cy, 0., -sy];
        let ground = [-sy, 0., -cy];
        // Top view has no horizontal look component; use yaw basis so it
        // remains useful and predictable for W/S navigation.
        let d = add(
            add(mul(right, drive.0), [0., drive.1, 0.]),
            mul(ground, drive.2),
        );
        if dot(d, d) > 0. {
            self.cancel_zoom();
            let speed = (self.pose.span * 0.80).clamp(0.035, 5.) * if drive.3 { 3. } else { 1. };
            self.pose.pivot = add(self.pose.pivot, mul(unit(d), dt.clamp(0., 0.1) * speed));
            self.pose.bound();
            self.focus_label = "Free navigation";
            self.selected = None;
            self.selected_actor = false;
        }
    }
    pub fn set_span(&mut self, v: f32) {
        if v.is_finite() {
            self.cancel_zoom();
            self.pose.span = v.clamp(MIN_SPAN, MAX_SPAN);
        }
    }
    pub fn inspector(&mut self, ui: &mut egui::Ui) {
        let mut yaw = self.pose.yaw.to_degrees();
        let mut pitch = self.pose.effective_pitch().to_degrees();
        if ui
            .add(
                egui::Slider::new(&mut yaw, -180.0..=180.0)
                    .suffix("°")
                    .text("Azimuth"),
            )
            .changed()
        {
            self.cancel_zoom();
            self.pose.yaw = yaw.to_radians();
        }
        if ui
            .add_enabled(
                self.lock == OrbitLock::Free,
                egui::Slider::new(&mut pitch, self.pose.min_pitch().to_degrees()..=90.)
                    .suffix("°")
                    .text("Elevation"),
            )
            .changed()
        {
            self.cancel_zoom();
            self.pose.pitch = pitch.to_radians();
        }
        let mut span = self.pose.span;
        if ui
            .add(
                egui::Slider::new(&mut span, MIN_SPAN..=MAX_SPAN)
                    .logarithmic(true)
                    .suffix(" m")
                    .text("Span"),
            )
            .changed()
        {
            self.set_span(span);
        }
        ui.add(egui::Slider::new(&mut self.zoom_speed, 0.4..=2.2).text("Wheel speed"));
        ui.checkbox(&mut self.high_res_inspection,"High-res paused macro")
            .on_hover_text("When body/fabric are paused and span is below 0.7m, expand the framebuffer budget up to 75% for detail. Active playback keeps its original pixel budget.");
        let c = self.pose.camera();
        ui.monospace(format!(
            "Pivot [{:0.2}, {:0.2}, {:0.2}] m",
            self.pose.pivot[0], self.pose.pivot[1], self.pose.pivot[2]
        ));
        ui.small(format!(
            "Orthographic · {:0.1} mm / {:0.0} m clip",
            c.near_m * 1000.,
            c.far_m
        ));
        ui.weak("Clip distance independent of zoom; eye stays above ground. Exact Top and horizontal Level are available.");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn rect() -> egui::Rect {
        egui::Rect::from_min_size(egui::pos2(5., 30.), egui::vec2(800., 640.))
    }
    #[test]
    fn wheel_keeps_world_point_under_cursor() {
        let mut c = CameraRig::default();
        let r = rect();
        let pos = egui::pos2(640., 220.);
        let p = plane_point(c.pose.camera(), r, pos);
        let old = c.pose.span;
        c.wheel(140., r, pos);
        assert_eq!(c.pose.span, old);
        c.advance_zoom(1. / 60.);
        assert!(c.pose.span < old);
        for _ in 0..80 {
            c.advance_zoom(1. / 60.);
            assert!(project(p, r, c.pose.camera()).distance(pos) < 0.002);
        }
    }
    #[test]
    fn zoom_is_frame_rate_independent() {
        let run = |hz: u32| {
            let mut c = CameraRig::default();
            c.wheel(330., rect(), rect().center());
            for _ in 0..hz / 2 {
                c.advance_zoom(1. / hz as f32);
            }
            c.pose.span
        };
        assert!((run(30) - run(60)).abs() < 2e-6);
        assert!((run(60) - run(120)).abs() < 2e-6);
    }
    #[test]
    fn pan_moves_projected_point_by_pixel_delta() {
        let mut c = CameraRig::default();
        let r = rect();
        let p = c.pose.pivot;
        let before = project(p, r, c.pose.camera());
        let d = egui::vec2(23., -17.);
        c.pan(d, r);
        assert!(project(p, r, c.pose.camera()).distance(before + d) < 0.002);
    }
    #[test]
    fn portrait_restores_custom_inspection_even_after_orbit() {
        let mut c = CameraRig::default();
        c.focus([0.3, 1.1, 0.2], "Contact point");
        c.orbit(egui::vec2(17., 31.), false);
        c.set_span(0.143);
        let saved = (c.pose, c.selected, c.focus_label);
        c.begin_portrait([0., 1.62, 0.02]);
        assert!(c.head_mode);
        assert_eq!(c.pose.span, 0.35);
        c.orbit(egui::vec2(22., -18.), false);
        assert!(c.end_portrait());
        assert_eq!((c.pose, c.selected, c.focus_label), saved);
        c.begin_portrait([0., 1.6, 0.]);
        c.home(1.7, [0., 0.85, 0.]);
        assert!(!c.end_portrait());
    }
    #[test]
    fn camera_remains_finite_and_nonparallel_at_limits() {
        let mut c = CameraRig::default();
        c.orbit(egui::vec2(10000., 10000.), false);
        for _ in 0..100 {
            c.wheel(300., rect(), rect().center());
            c.advance_zoom(0.1);
        }
        for _ in 0..50 {
            c.advance_zoom(0.1);
        }
        assert_eq!(c.pose.span, MIN_SPAN);
        let cam = c.pose.camera();
        assert!(
            dot(
                cross(sub(cam.target, cam.eye), cam.up),
                cross(sub(cam.target, cam.eye), cam.up)
            ) > 0.001
        );
        assert!(cam.eye.iter().all(|v| v.is_finite()));
        assert!(cam.eye[1] >= 0.045 - 1e-5);
        assert!(dot(sub(cam.eye, cam.target), sub(cam.eye, cam.target)).sqrt() >= 2.19);
    }
    #[test]
    fn adaptive_clip_guard_keeps_actual_actor_envelope_ahead_of_eye() {
        let mut c = CameraRig::default();
        c.focus_actor([0., 0.10, 0.], "Calf");
        c.set_span(0.035);
        c.set_view(OrbitLock::Top);
        c.guard_actor([[0., 1.75, 0.], [0.2, 0.8, 0.]]);
        let cam = c.pose.camera();
        assert!(cam.eye[1] > 2.0 && cam.eye[1] < 2.5);
        c.focus_actor([0., 1.6, 0.1], "Face");
        c.axis_view(0.);
        c.guard_actor([[0., 1.7, 0.15], [0., 0.1, 0.3]]);
        let cam = c.pose.camera();
        assert!(dot(sub(cam.eye, cam.target), sub(cam.eye, cam.target)).sqrt() < 1.);
    }
    #[test]
    fn level_and_top_keep_exact_tilt_and_floor_guard() {
        let mut c = CameraRig::default();
        c.set_view(OrbitLock::Top);
        c.orbit(egui::vec2(40., -500.), false);
        assert!((c.pose.pitch - PI * 0.5).abs() < 1e-6);
        let cam = c.pose.camera();
        assert!((cam.up[1]).abs() < 1e-6);
        c.set_view(OrbitLock::Level);
        c.orbit(egui::vec2(40., 500.), false);
        assert_eq!(c.pose.pitch, 0.);
        c.set_view(OrbitLock::Free);
        c.orbit(egui::vec2(0., -10000.), false);
        assert!(c.pose.camera().eye[1] >= 0.045 - 1e-5);
    }
    #[test]
    fn actor_selection_follows_true_world_transform_without_moving_camera() {
        let mut c = CameraRig::default();
        let p = [0.1, 1., 0.2];
        c.focus_actor(p, "Surface point");
        let old = c.pose;
        let new = Placement {
            translation_m: [1., 0., 2.],
            yaw_rad: 0.5,
        };
        c.actor_placed(Placement::default(), new);
        assert_eq!(c.pose, old);
        assert_eq!(c.selected, Some(new.world_point(p)));
        c.follow_actor = true;
        c.actor_placed(new, Placement::default());
        let selected = c.selected.unwrap();
        assert!(dot(sub(selected, p), sub(selected, p)) < 1e-10);
        assert_ne!(c.pose.pivot, old.pivot);
    }
}

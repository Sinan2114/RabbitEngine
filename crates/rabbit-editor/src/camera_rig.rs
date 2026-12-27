//! World-space orthographic inspection camera. Pixel interaction is converted to metres
//! against the actual image, not translated into screen-space canvas offsets.
use eframe::egui::{self, Vec2};
use rabbit_render::Camera;
const MIN_SPAN: f32 = 0.035;
const MAX_SPAN: f32 = 8.;
const PI: f32 = std::f32::consts::PI;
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
pub(crate) fn plane_point(c: Camera, rect: egui::Rect, pos: egui::Pos2) -> V {
    let (r, u, _) = basis(c);
    let q = (pos - rect.center()) * (c.vertical_span_m / rect.height().max(1.));
    add(c.target, add(mul(r, q.x), mul(u, -q.y)))
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct CameraPose {
    pub pivot: V,
    pub yaw: f32,
    pub pitch: f32,
    pub span: f32,
}
impl CameraPose {
    pub fn camera(self) -> Camera {
        let (sy, cy) = self.yaw.sin_cos();
        let (sp, cp) = self.pitch.sin_cos();
        // Keep the eye outside the local figure even at macro span. Orthographic
        // magnification is the span, not eye distance; coupling avoids odd clipping.
        let distance = (self.span * 1.6).clamp(0.7, 14.);
        let offset = mul([sy * cp, sp, cy * cp], distance);
        Camera {
            eye: add(self.pivot, offset),
            target: self.pivot,
            up: [0., 1., 0.],
            vertical_span_m: self.span,
            near_m: 0.002,
            far_m: 40.,
        }
    }
}
pub(crate) struct CameraRig {
    pub pose: CameraPose,
    pub selected: Option<V>,
    pub focus_label: &'static str,
    pub fly: bool,
    pub head_mode: bool,
    portrait_return: Option<(CameraPose, Option<V>, &'static str)>,
    pub nav_focus: bool,
}
impl Default for CameraRig {
    fn default() -> Self {
        Self {
            pose: CameraPose {
                pivot: [0., 0.87, 0.03],
                yaw: 0.35,
                pitch: 0.16,
                span: 2.08,
            },
            selected: None,
            focus_label: "Character",
            fly: false,
            head_mode: false,
            portrait_return: None,
            nav_focus: false,
        }
    }
}
impl CameraRig {
    pub fn frame_body(&mut self, profile_height: f32, center: V) {
        self.pose.pivot = center;
        self.pose.span = (profile_height * 1.24).clamp(1.2, MAX_SPAN);
        self.selected = None;
        self.focus_label = "Character";
        self.head_mode = false;
        self.portrait_return = None;
    }
    /// Camera only: save the current inspection, do not switch asset, LOD or motion.
    pub fn begin_portrait(&mut self, head: V) {
        if self.portrait_return.is_none() {
            self.portrait_return = Some((self.pose, self.selected, self.focus_label));
        }
        self.focus(head, "Head");
        self.pose.yaw = 0.19;
        self.pose.pitch = 0.025;
        self.set_span(0.35);
        self.head_mode = true;
    }
    pub fn end_portrait(&mut self) -> bool {
        self.head_mode = false;
        if let Some((pose, selected, label)) = self.portrait_return.take() {
            self.pose = pose;
            self.selected = selected;
            self.focus_label = label;
            true
        } else {
            false
        }
    }
    pub fn home(&mut self, profile_height: f32, center: V) {
        *self = Self::default();
        self.frame_body(profile_height, center);
    }
    pub fn focus(&mut self, p: V, label: &'static str) {
        if p.iter().all(|v| v.is_finite()) {
            self.selected = Some(p);
            self.focus_label = label;
            self.pose.pivot = p;
            self.pose.span = self.pose.span.min(0.38);
        }
    }
    pub fn frame_selection(&mut self) -> bool {
        if let Some(p) = self.selected {
            self.pose.pivot = p;
            self.pose.span = 0.38;
            true
        } else {
            false
        }
    }
    pub fn orbit(&mut self, d: Vec2, look_only: bool) {
        let old_eye = self.pose.camera().eye;
        self.pose.yaw = (self.pose.yaw - d.x * 0.0075 + PI).rem_euclid(2. * PI) - PI;
        self.pose.pitch = (self.pose.pitch + d.y * 0.0075).clamp(-1.30, 1.30);
        if look_only {
            let new = self.pose.camera();
            self.pose.pivot = add(self.pose.pivot, sub(old_eye, new.eye));
        }
    }
    pub fn pan(&mut self, d: Vec2, image: egui::Rect) {
        let (right, up, _) = basis(self.pose.camera());
        let scale = self.pose.span / image.height().max(1.);
        self.pose.pivot = add(
            self.pose.pivot,
            add(mul(right, -d.x * scale), mul(up, d.y * scale)),
        );
        self.focus_label = "Free pivot";
        self.selected = None;
    }
    pub fn wheel(&mut self, amount: f32, image: egui::Rect, at: egui::Pos2) {
        if !amount.is_finite() || amount == 0. {
            return;
        }
        let old = self.pose.camera();
        let before = plane_point(old, image, at);
        self.pose.span =
            (self.pose.span * (-amount * 0.0035).clamp(-0.3, 0.3).exp()).clamp(MIN_SPAN, MAX_SPAN);
        let after = plane_point(self.pose.camera(), image, at);
        self.pose.pivot = add(self.pose.pivot, sub(before, after));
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
        let (r, _, f) = basis(self.pose.camera());
        // Pan on the floor plane for W/S; E/Q is elevation. Ortho span remains
        // independent and is controlled by wheel; moving through depth is not a zoom.
        let ground = unit([f[0], 0., f[2]]);
        let d = add(
            add(mul(r, drive.0), [0., drive.1, 0.]),
            mul(ground, drive.2),
        );
        if dot(d, d) > 0. {
            let speed = (self.pose.span * 0.85).clamp(0.04, 5.) * if drive.3 { 3. } else { 1. };
            self.pose.pivot = add(self.pose.pivot, mul(unit(d), dt.clamp(0., 0.1) * speed));
            self.focus_label = "Free navigation";
            self.selected = None;
        }
    }
    pub fn set_span(&mut self, v: f32) {
        if v.is_finite() {
            self.pose.span = v.clamp(MIN_SPAN, MAX_SPAN);
        }
    }
    pub fn inspector(&mut self, ui: &mut egui::Ui) {
        let mut yaw = self.pose.yaw.to_degrees();
        let mut pitch = self.pose.pitch.to_degrees();
        if ui
            .add(
                egui::Slider::new(&mut yaw, -180.0..=180.0)
                    .suffix("°")
                    .text("Azimuth"),
            )
            .changed()
        {
            self.pose.yaw = yaw.to_radians();
        }
        if ui
            .add(
                egui::Slider::new(&mut pitch, -74.0..=74.0)
                    .suffix("°")
                    .text("Elevation"),
            )
            .changed()
        {
            self.pose.pitch = pitch.to_radians();
        }
        let mut span = self.pose.span;
        if ui
            .add(
                egui::Slider::new(&mut span, MIN_SPAN..=MAX_SPAN)
                    .logarithmic(true)
                    .suffix(" m")
                    .text("Vertical span"),
            )
            .changed()
        {
            self.set_span(span);
        }
        ui.monospace(format!(
            "Pivot [{:.3}, {:.3}, {:.3}] m",
            self.pose.pivot[0], self.pose.pivot[1], self.pose.pivot[2]
        ));
        ui.weak("Orthographic projection · 2 mm / 40 m clipping");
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
        c.wheel(140., r, pos);
        assert!(project(p, r, c.pose.camera()).distance(pos) < 0.001);
    }
    #[test]
    fn pan_moves_projected_point_by_pixel_delta() {
        let mut c = CameraRig::default();
        let r = rect();
        let p = c.pose.pivot;
        let before = project(p, r, c.pose.camera());
        let d = egui::vec2(23., -17.);
        c.pan(d, r);
        assert!(project(p, r, c.pose.camera()).distance(before + d) < 0.001);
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
        }
        let cam = c.pose.camera();
        assert_eq!(cam.vertical_span_m, MIN_SPAN);
        assert!(
            (dot(
                cross(sub(cam.target, cam.eye), cam.up),
                cross(sub(cam.target, cam.eye), cam.up)
            )) > 0.001
        );
        assert!(cam.eye.iter().all(|v| v.is_finite()));
    }
}

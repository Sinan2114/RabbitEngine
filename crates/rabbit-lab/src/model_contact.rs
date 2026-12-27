//! Mounted contact tools on the actual visible LocalLocalAsset skin mesh.
//! Local material-coordinate contact, separate from the modal body dynamics.
//! Only exposed distal limb segments are valid. No arbitrary mesh collision claim.
#[path = "model_contact_profile.rs"]
mod profile;
use crate::{
    elastic_band as ring_mesh,
    local_asset_full::{ContactSegment, LocalLocalAsset},
    probe as glove,
};
use glam::{Quat, Vec3};
use profile::LimbRadialProfile;
pub use rabbit_body::probe_contact::ProbeAction;
use rabbit_body::{
    elastic_band::{BandParams, BandSolver},
    probe_contact::{Offset, ProbeParams, ProbeSolver},
};
use rabbit_contracts::SurfaceFrame;
use rabbit_render::{BoundSurface, Camera, RenderOptions, RenderResult, VertexMaterial};
use serde_json::{json, Value};
use std::f32::consts::{PI, TAU};
const RING_SIDE_ROWS: usize = 48;
const RING_ROWS: usize = 20 + 2 * RING_SIDE_ROWS;
const RING_ID: u64 = 0x4241_4e44_4d4f_444c;
const RING_CLEARANCE: f32 = 0.0015;
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ContactTool {
    #[default]
    None,
    Band,
    Probe,
}
impl ContactTool {
    fn name(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::Band => "band",
            Self::Probe => "probe",
        }
    }
}
fn region(s: usize) -> &'static str {
    match s {
        5 => "left forearm",
        8 => "right forearm",
        11 => "left calf",
        14 => "right calf",
        _ => "unsupported",
    }
}
struct Target {
    segment: usize,
    is_skin: bool,
    neutral: bool,
    bind: LimbRadialProfile,
    band_solver: BandSolver,
    probe_solver: ProbeSolver,
}
impl Target {
    fn new(model: &LocalLocalAsset, segment: usize, is_skin: bool) -> RenderResult<Self> {
        let s = model
            .contact_segment(segment)
            .ok_or("unsupported visible limb")?;
        let pts = model
            .contact_vertices()
            .filter(|v| v.segment == segment && v.is_skin == is_skin)
            .map(|v| Vec3::from_array(v.bind))
            .collect::<Vec<_>>();
        let bind = LimbRadialProfile::new(
            Vec3::from_array(s.bind_distal),
            Vec3::from_array(s.bind_proximal),
            &pts,
        )?;
        let length = bind.length_m();
        let band_solver = BandSolver::new(length, |t| bind.effective_radius(t).clamp(0.015, 0.15))?;
        let probe_solver =
            ProbeSolver::new(length, |t| bind.effective_radius(t).clamp(0.015, 0.15))?;
        Ok(Self {
            segment,
            is_skin,
            neutral: model.neutral_derivative,
            bind,
            band_solver,
            probe_solver,
        })
    }
    fn live(&self, model: &LocalLocalAsset, s: ContactSegment) -> RenderResult<LimbRadialProfile> {
        let q = Quat::from_array(s.world_from_bind);
        let pts = model
            .contact_vertices()
            .filter(|v| v.segment == self.segment && v.is_skin == self.is_skin)
            .map(|v| Vec3::from_array(v.position))
            .collect::<Vec<_>>();
        Ok(LimbRadialProfile::new_with_reference(
            Vec3::from_array(s.world_distal),
            Vec3::from_array(s.world_proximal),
            q * self.bind.x,
            &pts,
        )?)
    }
    fn offset(&self, tool: ContactTool, t: f32, a: f32) -> Offset {
        match tool {
            ContactTool::None => Offset::default(),
            ContactTool::Band => Offset {
                radial_m: self.band_solver.radial_offset_m(t),
                axial_m: 0.,
            },
            ContactTool::Probe => self.probe_solver.offset(t, a),
        }
    }
}
/// Orthographic camera pick. Coordinates cover the render target, not outer UI chrome.
pub fn camera_ray(camera: Camera, u: f32, v: f32, aspect: f32) -> Option<([f32; 3], [f32; 3])> {
    if !(0.0..=1.).contains(&u) || !(0.0..=1.).contains(&v) || !aspect.is_finite() || aspect <= 0. {
        return None;
    }
    let eye = Vec3::from_array(camera.eye);
    let forward = (Vec3::from_array(camera.target) - eye).try_normalize()?;
    let right = forward.cross(Vec3::from_array(camera.up)).try_normalize()?;
    let up = right.cross(forward);
    let o = eye
        + right * ((u - 0.5) * camera.vertical_span_m * aspect)
        + up * ((0.5 - v) * camera.vertical_span_m);
    Some((o.to_array(), forward.to_array()))
}
pub fn pick_world(model: &LocalLocalAsset, camera: Camera, u: f32, v: f32) -> Option<[f32; 3]> {
    let (w, h) = model.renderer.dimensions();
    let (o, d) = camera_ray(camera, u, v, w as f32 / h as f32)?;
    model.raycast_visible(o, d)
}
pub struct ModelContact {
    pub tool: ContactTool,
    pub band: BandParams,
    pub probe: ProbeParams,
    pub show_tool: bool,
    target: Option<Target>,
    active_mode: ContactTool,
    ring: BoundSurface,
    ring_frame: SurfaceFrame,
    glove: BoundSurface,
    glove_frame: SurfaceFrame,
    frame_valid: bool,
    world_position: Option<[f32; 3]>,
    max_deform: f32,
    selected_coverage: f32,
    min_sample_gap_m: Option<f32>,
    elapsed: f64,
    band_fit: Option<(f32, f32, f32)>,
    band_fit_limited: bool,
}
impl ModelContact {
    pub fn new(model: &LocalLocalAsset) -> RenderResult<Self> {
        if model.neutral_derivative {
            return Err("Mounted contact supports the original visible clothed LocalAsset. Neutral derivative uses the dedicated technical labs.".into());
        }
        let top = ring_mesh::topology(RING_ROWS, true, RING_ID);
        let band_mats = (0..top.vertex_count as usize)
            .map(|i| {
                let row = i / ring_mesh::SIDES;
                let border = if row % 12 < 3 { 0.018 } else { 0. };
                VertexMaterial::new(
                    [0.055 + border, 0.087 + border, 0.103 + border],
                    0.65,
                    0.,
                    false,
                )
                .as_fabric()
                .with_contact_lab_look()
            })
            .collect::<Vec<_>>();
        let ring = model.renderer.bind_materials(&top, &band_mats)?;
        let gt = glove::mesh();
        let glove = model
            .renderer
            .bind_materials(&gt, &glove::tool_materials(gt.vertex_count as usize))?;
        Ok(Self {
            tool: ContactTool::None,
            band: BandParams {
                tightness: 0.,
                ..Default::default()
            },
            probe: Default::default(),
            show_tool: true,
            target: None,
            active_mode: ContactTool::None,
            ring,
            ring_frame: ring_mesh::frame(&top),
            glove,
            glove_frame: ring_mesh::frame(&gt),
            frame_valid: false,
            world_position: None,
            max_deform: 0.,
            selected_coverage: 0.,
            min_sample_gap_m: None,
            elapsed: 0.,
            band_fit: None,
            band_fit_limited: false,
        })
    }
    pub fn has_target(&self) -> bool {
        self.target.is_some()
    }
    fn accept_hit(
        &mut self,
        model: &LocalLocalAsset,
        hit: crate::local_asset_full::ContactHit,
    ) -> RenderResult<bool> {
        if self.tool == ContactTool::Band && (!matches!(hit.segment, 11 | 14) || !hit.is_skin) {
            return Ok(false);
        }
        let same = self
            .target
            .as_ref()
            .is_some_and(|t| t.segment == hit.segment && t.is_skin == hit.is_skin);
        let candidate = if same {
            None
        } else {
            Some(Target::new(model, hit.segment, hit.is_skin)?)
        };
        let selected = candidate
            .as_ref()
            .or(self.target.as_ref())
            .ok_or("no contact target")?;
        let (t, a, _) = selected.bind.coordinates(Vec3::from_array(hit.bind));
        if !(0.15..=0.85).contains(&t) || selected.bind.coverage(t) < 0.25 {
            return Ok(false);
        }
        if let Some(new) = candidate {
            self.target = Some(new);
            self.band_fit = None;
            self.band.tightness = 0.;
            self.probe.action = ProbeAction::Release;
        }
        let target = self.target.as_mut().ok_or("no contact target")?;
        self.band.position = t;
        self.probe.position = t;
        self.probe.angle_rad = a;
        if !target.is_skin {
            self.probe.depth_m = self.probe.depth_m.min(0.004);
            self.probe.strength_n = self.probe.strength_n.min(8.);
        }
        if !target.probe_solver.metrics().active {
            target.probe_solver.trigger(ProbeParams {
                action: ProbeAction::Release,
                ..self.probe
            })?;
            self.probe.action = ProbeAction::Release;
        }
        self.world_position = Some(hit.position);
        self.selected_coverage = target.bind.coverage(t);
        self.frame_valid = false;
        Ok(true)
    }
    pub fn pick(
        &mut self,
        model: &LocalLocalAsset,
        camera: Camera,
        u: f32,
        v: f32,
    ) -> RenderResult<bool> {
        let (w, h) = model.renderer.dimensions();
        let Some((o, d)) = camera_ray(camera, u, v, w as f32 / h as f32) else {
            return Ok(false);
        };
        let Some(hit) = model.raycast_contact(o, d) else {
            return Ok(false);
        };
        self.accept_hit(model, hit)
    }
    pub fn select_default(&mut self, model: &LocalLocalAsset) -> RenderResult<()> {
        let seg = model
            .contact_segment(14)
            .ok_or("right calf not available")?;
        let a = Vec3::from_array(seg.world_distal);
        let b = Vec3::from_array(seg.world_proximal);
        let p = a.lerp(b, 0.50);
        let mut hit = None;
        for dy in [0., 0.02, -0.02, 0.04, -0.04] {
            let o = (p + Vec3::new(0., dy, 2.)).to_array();
            if let Some(h) = model.raycast_contact(o, [0., 0., -1.]) {
                if h.segment == 14 {
                    hit = Some(h);
                    break;
                }
            }
        }
        let h = hit.ok_or("default calf is occluded; click a visible calf")?;
        if !self.accept_hit(model, h)? {
            return Err("select the middle exposed calf surface".into());
        }
        Ok(())
    }
    fn sync_mode(&mut self) {
        if self.active_mode != self.tool {
            if let Some(t) = self.target.as_mut() {
                t.band_solver.reset();
                t.probe_solver.reset();
            }
            self.active_mode = self.tool;
            self.band_fit = None;
            self.frame_valid = false;
        }
    }
    pub fn trigger(&mut self, a: ProbeAction) -> RenderResult<()> {
        self.sync_mode();
        if self.tool != ContactTool::Probe {
            return Err("select Probe before triggering".into());
        }
        let t = self
            .target
            .as_mut()
            .ok_or("click an exposed calf or forearm")?;
        let p = ProbeParams {
            action: a,
            ..self.probe
        };
        p.validate()?;
        if a != ProbeAction::Release {
            if !t.is_skin && (p.depth_m > 0.004 || p.strength_n > 8.) {
                return Err("Sleeve-only contact limit: depth <=4 mm and force <=8 N; no hidden tissue simulation".into());
            }
            let pad_span = if a == ProbeAction::Pinch {
                p.spacing_m * 0.5 + p.radius_m
            } else {
                p.radius_m
            };
            let margin = (pad_span / t.bind.length_m() + 0.035).max(0.12);
            if !(margin..=1. - margin).contains(&p.position) {
                return Err(
                    "move target clear of wrist/ankle and knee/elbow or reduce spacing".into(),
                );
            }
            if t.bind.coverage(p.position) < 0.25 {
                return Err("not enough actual exposed skin sampling at target".into());
            }
        }
        t.probe_solver.trigger(p)?;
        self.probe = p;
        Ok(())
    }
    pub fn release(&mut self) -> RenderResult<()> {
        self.band.tightness = 0.;
        self.band_fit = None;
        self.band_fit_limited = false;
        self.probe.action = ProbeAction::Release;
        if let Some(t) = self.target.as_mut() {
            t.probe_solver.trigger(self.probe)?;
        }
        Ok(())
    }
    pub fn reset(&mut self) {
        self.band.tightness = 0.;
        self.band_fit = None;
        self.band_fit_limited = false;
        self.probe.action = ProbeAction::Release;
        if let Some(t) = self.target.as_mut() {
            t.band_solver.reset();
            t.probe_solver.reset();
        }
        self.max_deform = 0.;
        self.frame_valid = false;
    }
    pub fn step(&mut self, dt: f32) -> RenderResult<()> {
        if !(0.0..=0.25).contains(&dt) {
            return Err("mounted contact dt must be 0..=.25s".into());
        }
        self.sync_mode();
        self.elapsed += dt as f64;
        let Some(t) = self.target.as_mut() else {
            return Ok(());
        };
        match self.tool {
            ContactTool::None => {}
            ContactTool::Band => {
                if !matches!(t.segment, 11 | 14) {
                    return Err("band supported on exposed calves only; click a calf".into());
                }
                let width = self.band.width_m;
                let margin = (width * 0.5 / t.bind.length_m() + 0.04).max(0.15);
                if !(margin..=1. - margin).contains(&self.band.position) {
                    return Err("band must stay clear of ankle and knee".into());
                }
                if t.bind.coverage(self.band.position) < 0.35 {
                    return Err(
                        "insufficient measured circumference here; move band to exposed calf"
                            .into(),
                    );
                }
                // Preserve chosen material length during a slide; changing the
                // tightness control explicitly selects a new free circumference.
                let circ = TAU * t.band_solver.rest_radius_m(self.band.position);
                let mut free = circ * (1. - self.band.tightness);
                self.band_fit_limited = false;
                if let Some((_pos, fit, old_free)) = self.band_fit {
                    if (fit - self.band.tightness).abs() < 1e-6 {
                        free = old_free;
                        let desired = 1. - free / circ;
                        self.band_fit_limited = desired > 0.35;
                        self.band.tightness = desired.clamp(0., 0.35);
                    }
                }
                self.band_fit = Some((self.band.position, self.band.tightness, free));
                t.band_solver.step(self.band, dt)?;
            }
            ContactTool::Probe => {
                // Slider changes are previewed in idle state only. Explicit trigger snapshots active action.
                if !t.probe_solver.metrics().active
                    && self.probe.action == ProbeAction::Release
                    && t.probe_solver.params() != self.probe
                {
                    t.probe_solver.trigger(self.probe)?;
                }
                t.probe_solver.step(dt)?;
            }
        }
        Ok(())
    }
    /// Rebuild the base pose first, then call this once. No accumulation when
    /// paused and no extra BodyRig advance. The field only alters visible skin.
    pub fn apply(&mut self, model: &mut LocalLocalAsset) -> RenderResult<()> {
        self.sync_mode();
        self.frame_valid = false;
        self.min_sample_gap_m = None;
        self.max_deform = 0.;
        let Some(t) = self.target.as_ref() else {
            return Ok(());
        };
        if self.tool == ContactTool::None {
            return Ok(());
        }
        if self.tool == ContactTool::Band && (!matches!(t.segment, 11 | 14) || !t.is_skin) {
            return Err("choose calf for band".into());
        }
        let seg = model
            .contact_segment(t.segment)
            .ok_or("target segment removed")?;
        let q = Quat::from_array(seg.world_from_bind);
        let axis =
            (Vec3::from_array(seg.world_proximal) - Vec3::from_array(seg.world_distal)).normalize();
        let x = (q * t.bind.x).normalize();
        let z = (q * t.bind.z).normalize();
        let len = t.bind.length_m();
        let tool = self.tool;
        let mut mx = 0f32;
        model.apply_contact(|v| {
            if v.segment != t.segment || v.is_skin != t.is_skin {
                return None;
            }
            let (s, a, r) = t.bind.coordinates(Vec3::from_array(v.bind));
            if !(0.0..=1.).contains(&s) {
                return None;
            }
            let d = t.offset(tool, s, a);
            if d.radial_m.abs() + d.axial_m.abs() < 1e-8 {
                return None;
            }
            let taper = ((s.min(1. - s) / 0.07).clamp(0., 1.))
                * ((v.segment_weight - 0.60) / 0.27).clamp(0., 1.);
            let radial = x * a.cos() + z * a.sin();
            let tangent = -x * a.sin() + z * a.cos();
            let displacement = (radial * d.radial_m + axis * d.axial_m) * taper;
            if displacement.length_squared() < 1e-16 {
                return None;
            }
            // Analytic chain-rule finite differences in material coordinates,
            // for locally transformed normals. Not an imported wrinkle texture.
            let dt = 0.004;
            let da = 0.05;
            let gt = (t.offset(tool, s + dt, a).radial_m - t.offset(tool, s - dt, a).radial_m)
                / (2. * dt * len);
            let ga = (t.offset(tool, s, a + da).radial_m - t.offset(tool, s, a - da).radial_m)
                / (2. * da * r.max(0.015));
            let n = (Vec3::from_array(v.normal) - taper * (axis * gt + tangent * ga))
                .try_normalize()
                .unwrap_or(radial);
            mx = mx.max(displacement.length());
            Some((displacement.to_array(), n.to_array()))
        })?;
        self.max_deform = mx;
        // Refit visual contact pads and band to the actual posed, deformed surface.
        // This consumes only visible current vertices. It is an envelope, not a closed FEM collision.
        let live = t.live(model, seg)?;
        let (pos, angle) = if tool == ContactTool::Band {
            (self.band.position, self.probe.angle_rad)
        } else {
            let p = t.probe_solver.params();
            (p.position, p.angle_rad)
        };
        self.selected_coverage = live.coverage(pos);
        let r = live.radius(pos, angle);
        self.world_position = Some(live.point(pos, angle, r + 0.002).to_array());
        if self.show_tool {
            if tool == ContactTool::Band {
                update_ring(&mut self.ring_frame, &live, self.band)?;
                let width = self.band.width_m;
                let length = live.length_m();
                let mut min = f32::INFINITY;
                for v in model
                    .contact_vertices()
                    .filter(|v| v.segment == t.segment && v.is_skin == t.is_skin)
                {
                    let (s, a, r) = live.coordinates(Vec3::from_array(v.position));
                    if ((s - self.band.position) * length).abs() < width * 0.45 {
                        min = min.min(live.radius(s, a) + RING_CLEARANCE - r);
                    }
                }
                if min.is_finite() {
                    self.min_sample_gap_m = Some(min);
                }
                self.ring_frame.time_s = self.elapsed;
            } else {
                update_glove(&mut self.glove_frame, &live, &t.probe_solver)?;
                let mut min = f32::INFINITY;
                for tip in t.probe_solver.tips() {
                    if tip.normal_n <= 1e-4 && tip.traction_n <= 1e-4 {
                        continue;
                    }
                    for v in model
                        .contact_vertices()
                        .filter(|v| v.segment == t.segment && v.is_skin == t.is_skin)
                    {
                        let (u, a, r) = live.coordinates(Vec3::from_array(v.position));
                        let da = (a - tip.angle_rad + PI).rem_euclid(TAU) - PI;
                        let dy = (u - tip.t) * live.length_m()
                            - t.probe_solver.offset(tip.t, tip.angle_rad).axial_m;
                        if dy.hypot(da * r) < tip.radius_m * 0.7 {
                            min = min.min(live.radius(u, a) + 0.0017 - r);
                        }
                    }
                }
                if min.is_finite() {
                    self.min_sample_gap_m = Some(min);
                }

                self.glove_frame.time_s = self.elapsed;
            }
            self.frame_valid = true;
        }
        Ok(())
    }
    pub fn draw(
        &self,
        model: &LocalLocalAsset,
        camera: Camera,
        opt: RenderOptions,
    ) -> RenderResult<()> {
        if self.frame_valid && self.show_tool {
            match self.tool {
                ContactTool::Band => {
                    return model.draw_with_surfaces(camera, opt, &[(&self.ring, &self.ring_frame)])
                }
                ContactTool::Probe => {
                    return model.draw_with_surfaces(
                        camera,
                        opt,
                        &[(&self.glove, &self.glove_frame)],
                    )
                }
                ContactTool::None => {}
            }
        }
        model.draw(camera, opt)
    }
    pub fn info(&self) -> Value {
        let metrics = self.target.as_ref().map(|t| match self.tool {
            ContactTool::Band => t.band_solver.metrics().json(),
            ContactTool::Probe => t.probe_solver.metrics().json(),
            ContactTool::None => Value::Null,
        });
        json!({"tool":self.tool.name(),"target":self.target.as_ref().map(|t|region(t.segment)),"segment":self.target.as_ref().map(|t|t.segment),
            "world_position":self.world_position,"surface_coverage":self.selected_coverage,"peak_geometry_displacement_m":self.max_deform,
            "min_sample_gap_m":self.min_sample_gap_m,"metrics":metrics,"show_tool":self.show_tool,
            "band_free_length_m":self.band_fit.map(|x|x.2),"band_fit_limited":self.band_fit_limited,
            "target_material":self.target.as_ref().map(|t|if t.neutral{"neutral technical proxy"}else if t.is_skin{"exposed skin"}else{"visible sleeve only (outer garment)"}),
            "source":"actual visible original Local LocalAsset distal-limb vertices / sleeves","limits":"bounded local radial/axial field; band on calves only; no arbitrary body/self collision"})
    }
}
fn local_to_world(f: &mut SurfaceFrame, p: &LimbRadialProfile) {
    for (pos, n) in f.positions.iter_mut().zip(f.normals.iter_mut()) {
        let v = Vec3::from_array(*pos);
        *pos = (p.origin + p.x * v.x + p.axis * v.y + p.z * v.z).to_array();
        let v = Vec3::from_array(*n);
        *n = (p.x * v.x + p.axis * v.y + p.z * v.z)
            .normalize()
            .to_array();
    }
}
fn update_ring(f: &mut SurfaceFrame, p: &LimbRadialProfile, b: BandParams) -> RenderResult<()> {
    let w = b.width_m * 0.5;
    let thickness = 0.0025;
    let round = 0.00052;
    let slack = (1. - b.tightness * 25.).clamp(0., 1.) * 0.001;
    // Dense width sampling on both inner and outer walls follows the real
    // folded surface. Rounded edges and closed profile have geometric thickness.
    for j in 0..RING_ROWS {
        let (r, y) = if (10..10 + RING_SIDE_ROWS).contains(&j) {
            let t = (j - 9) as f32 / (RING_SIDE_ROWS + 1) as f32;
            (thickness, (-w + round) * (1. - t) + (w - round) * t)
        } else if j >= 20 + RING_SIDE_ROWS {
            let t = (j - (19 + RING_SIDE_ROWS)) as f32 / (RING_SIDE_ROWS + 1) as f32;
            (0., (w - round) * (1. - t) + (-w + round) * t)
        } else {
            let k = if j < 10 { j } else { j - RING_SIDE_ROWS };
            let c = k / 5;
            let u = (k % 5) as f32 / 4.;
            let a = -PI + (c as f32 + u) * PI / 2.;
            let (r0, y0) = match c {
                0 => (round, -w + round),
                1 => (thickness - round, -w + round),
                2 => (thickness - round, w - round),
                _ => (round, w - round),
            };
            (r0 + round * a.cos(), y0 + round * a.sin())
        };
        let shell = RING_CLEARANCE + slack + r;
        let t = b.position + y / p.length_m();
        if !(0.0..=1.).contains(&t) {
            return Err("band surface crosses joint bounds".into());
        }
        let max_radius = p.conservative_radius(t);
        for s in 0..ring_mesh::SIDES {
            let theta = TAU * s as f32 / ring_mesh::SIDES as f32;
            let r = p.radius(t, theta).min(max_radius) + shell;
            f.positions[j * ring_mesh::SIDES + s] =
                [r * theta.cos(), t * p.length_m(), r * theta.sin()];
        }
    }
    ring_mesh::normals(f, RING_ROWS, true);
    local_to_world(f, p);
    Ok(())
}
fn update_glove(f: &mut SurfaceFrame, p: &LimbRadialProfile, s: &ProbeSolver) -> RenderResult<()> {
    let point = |t: f32, a: f32| {
        let t = (t + s.offset(t, a).axial_m / p.length_m()).clamp(0., 1.);
        let r = p.radius(t, a) + 0.001;
        Vec3::new(r * a.cos(), t * p.length_m(), r * a.sin())
    };
    let center = |tip: rabbit_body::probe_contact::Tip| {
        let dir = glove::direction(tip.angle_rad);
        let d = s.offset(tip.t, tip.angle_rad);
        let touch = tip.normal_n > 1e-4 || tip.traction_n > 1e-4;
        let gap = if touch {
            0.0008
        } else {
            (-tip.approach_m - d.radial_m).clamp(0.0008, 0.024)
        };
        let len = tip.radius_m * 1.25;
        (point(tip.t, tip.angle_rad) + dir * (len + gap), dir, len)
    };
    let tips = s.tips();
    let (a, radial, len) = center(tips[0]);
    let rad = tips[0].radius_m;
    glove::contact_pad_on(
        f,
        s,
        0,
        tips[0],
        p.length_m(),
        p.effective_radius(tips[0].t),
        point,
    );
    let b = if tips.len() == 2 {
        let (b, _, _) = center(tips[1]);
        glove::contact_pad_on(
            f,
            s,
            1,
            tips[1],
            p.length_m(),
            p.effective_radius(tips[1].t),
            point,
        );
        b
    } else {
        let b = a + radial * (len + 0.026) + Vec3::Y * (2.15 * rad);
        glove::ellipsoid(f, 1, b, radial, [rad * 0.86, rad * 0.83, rad * 0.87]);
        b
    };
    glove::ellipsoid(
        f,
        2,
        a + radial * (len + 0.013),
        radial,
        [0.025, rad * 0.77, rad * 0.78],
    );
    glove::ellipsoid(
        f,
        3,
        b + radial * (rad * 0.81 + 0.010),
        radial,
        [0.024, rad * 0.76, rad * 0.77],
    );
    let c = (a + b) * 0.5;
    let h = (a.y - b.y).abs() * 0.5 + rad * 0.85;
    let palm = c + radial * (len + 0.035);
    glove::ellipsoid(f, 4, palm, radial, [0.034, h, rad * 1.10]);
    glove::ellipsoid(
        f,
        5,
        palm + radial * 0.045,
        radial,
        [0.031, h * 0.70, rad * 0.98],
    );
    local_to_world(f, p);
    Ok(())
}

/// Internal verification on the same full LocalAsset scene; captures are not a
/// separate cut-off model. Two-camera views retain the rest of the real model.
pub fn cli(mode: &str, mut args: impl Iterator<Item = String>) -> RenderResult<()> {
    if mode != "mounted-contact-check" {
        return Err("unknown mounted contact command".into());
    }
    let mut out = std::path::PathBuf::from("artifacts/mounted-contact");
    let mut size = (960u32, 1080u32);
    let (mut frames, mut neutral, mut close) = (60u32, false, true);
    while let Some(k) = args.next() {
        if k == "--neutral" {
            neutral = true;
            continue;
        }
        if k == "--far" {
            close = false;
            continue;
        }
        let v = args.next().ok_or_else(|| format!("missing {k} value"))?;
        match k.as_str() {
            "--out" => out = v.into(),
            "--width" | "--height" => {
                let n = v.parse::<u32>()?;
                if !(128..=2048).contains(&n) {
                    return Err("dimensions 128..2048".into());
                }
                if k == "--width" {
                    size.0 = n
                } else {
                    size.1 = n
                }
            }
            "--frames" => {
                frames = v.parse()?;
                if !(1..=240).contains(&frames) {
                    return Err("frames 1..240".into());
                }
            }
            _ => return Err(format!("unknown verification option {k}").into()),
        }
    }
    std::fs::create_dir_all(&out)?;
    if neutral {
        return Err("Mounted contact currently supports original visible clothed LocalAsset; neutral derivative is not a skin asset".into());
    }
    let detail = if close {
        rabbit_body::Detail::Close
    } else {
        rabbit_body::Detail::Far
    };
    let mut m = if neutral {
        LocalLocalAsset::new_neutral(size.0, size.1, detail)?
    } else {
        LocalLocalAsset::new(size.0, size.1, detail)?
    };
    m.motion = rabbit_body::BodyMotion::Stand;
    m.tick()?;
    m.update_pose()?;
    let camera = crate::local_asset_full::camera(0.10, 1., false);
    let opt = RenderOptions::default();
    m.draw(camera, opt)?;
    let baseline = m.renderer.capture()?;
    baseline.save_png(out.join("01-full-baseline.png"))?;
    let mut lab = ModelContact::new(&m)?;
    lab.draw(&m, camera, opt)?;
    let disabled = m.renderer.capture()?;
    if baseline.rgba != disabled.rgba {
        return Err("disabled contact modified baseline GPU output".into());
    }
    lab.tool = ContactTool::Band;
    lab.select_default(&m)?;
    lab.band.tightness = 0.24;
    lab.band.width_m = 0.035;
    for _ in 0..120 {
        lab.step(1. / 120.)?;
    }
    lab.apply(&mut m)?;
    if lab.info()["peak_geometry_displacement_m"]
        .as_f64()
        .unwrap_or(0.)
        <= 0.0005
    {
        return Err("band failed to deform actual full-model vertices".into());
    }
    let band = lab.info();
    lab.draw(&m, camera, opt)?;
    m.renderer
        .capture()?
        .save_png(out.join("02-full-band.png"))?;
    // Close-up is a second camera on the SAME full scene.
    let marker = Vec3::from_array(lab.world_position.ok_or("no marker")?);
    let detail_cam = Camera {
        eye: (marker + Vec3::new(0.85, 0.07, 1.3)).to_array(),
        target: marker.to_array(),
        up: [0., 1., 0.],
        vertical_span_m: 0.54,
        near_m: 0.01,
        far_m: 9.,
    };
    lab.draw(&m, detail_cam, opt)?;
    m.renderer
        .capture()?
        .save_png(out.join("03-band-scene-detail.png"))?;
    lab.show_tool = false;
    lab.draw(&m, detail_cam, opt)?;
    m.renderer
        .capture()?
        .save_png(out.join("04-band-under-tool.png"))?;
    lab.show_tool = true;
    let original_free = lab.band_fit.ok_or("band free circumference unavailable")?.2;
    let old_position = lab.band.position;
    for i in 1..=12 {
        lab.band.position = old_position + 0.07 * i as f32 / 12.;
        lab.step(1. / 120.)?;
    }
    m.update_pose()?;
    lab.apply(&mut m)?;
    let slide = lab.info();
    if (slide["band_free_length_m"].as_f64().unwrap_or(0.) - original_free as f64).abs() > 1e-6 {
        return Err("sliding changed band's selected free circumference".into());
    }
    lab.draw(&m, camera, opt)?;
    m.renderer
        .capture()?
        .save_png(out.join("04-full-band-slide.png"))?;
    lab.release()?;
    for _ in 0..480 {
        lab.step(1. / 120.)?;
    }
    m.update_pose()?;
    lab.apply(&mut m)?;
    let released = lab.info();
    if released["peak_geometry_displacement_m"]
        .as_f64()
        .unwrap_or(1.)
        > 1e-6
    {
        return Err("band recovery residual too large".into());
    }
    lab.tool = ContactTool::Probe;
    lab.reset();
    m.update_pose()?;
    lab.select_default(&m)?;
    let mut states = Vec::new();
    for (name, action, ticks) in [
        ("press", ProbeAction::Press, 96u32),
        ("pull", ProbeAction::Pull, 135),
        ("pinch", ProbeAction::Pinch, 95),
        ("tap", ProbeAction::Tap, 13),
    ] {
        lab.reset();
        m.update_pose()?;
        lab.probe.duration_s = 1.6;
        lab.trigger(action)?;
        for _ in 0..ticks {
            lab.step(1. / 120.)?;
        }
        lab.apply(&mut m)?;
        let state = lab.info();
        if state["peak_geometry_displacement_m"].as_f64().unwrap_or(0.) <= 0.0001 {
            return Err(format!("{name} did not deform actual model").into());
        }
        lab.draw(&m, camera, opt)?;
        m.renderer
            .capture()?
            .save_png(out.join(format!("05-full-{name}.png")))?;
        lab.draw(&m, detail_cam, opt)?;
        m.renderer
            .capture()?
            .save_png(out.join(format!("06-detail-{name}.png")))?;
        lab.show_tool = false;
        lab.draw(&m, detail_cam, opt)?;
        m.renderer
            .capture()?
            .save_png(out.join(format!("07-under-{name}.png")))?;
        lab.show_tool = true;
        lab.release()?;
        lab.step(1. / 120.)?;
        m.update_pose()?;
        lab.apply(&mut m)?;
        let immediate = lab.info();
        if immediate["metrics"]["normal_force_n"]
            .as_f64()
            .unwrap_or(1.)
            != 0.
            || immediate["metrics"]["traction_force_n"]
                .as_f64()
                .unwrap_or(1.)
                != 0.
        {
            return Err("probe release contact force not zero".into());
        }
        for _ in 0..420 {
            lab.step(1. / 120.)?;
        }
        m.update_pose()?;
        lab.apply(&mut m)?;
        let recovered = lab.info();
        if recovered["peak_geometry_displacement_m"]
            .as_f64()
            .unwrap_or(1.)
            > 1e-6
        {
            return Err("probe actual mesh did not recover".into());
        }
        let mut state = state;
        state["release_actual_geometry_m"] = immediate["peak_geometry_displacement_m"].clone();
        state["recovered_actual_geometry_m"] = recovered["peak_geometry_displacement_m"].clone();
        states.push(state);
    }
    // Same visible mesh, same pose, contact state completely disabled: exact GPU parity.
    lab.reset();
    lab.tool = ContactTool::None;
    m.update_pose()?;
    lab.apply(&mut m)?;
    lab.draw(&m, camera, opt)?;
    if m.renderer.capture()?.rgba != baseline.rgba {
        return Err("reset/disabled failed exact image parity".into());
    }
    // Forearm support: actual occlusion-tested ray on the visible forearm.
    lab.tool = ContactTool::Probe;
    let mut forearm = None;
    for seg in [5, 8] {
        let ss = m.contact_segment(seg).ok_or("forearm missing")?;
        let c = Vec3::from_array(ss.world_distal).lerp(Vec3::from_array(ss.world_proximal), 0.50);
        for dx in [0., 0.015, -0.015, 0.03, -0.03] {
            if let Some(h) =
                m.raycast_contact((c + Vec3::new(dx, 0., 2.)).to_array(), [0., 0., -1.])
            {
                if h.segment == seg && lab.accept_hit(&m, h)? {
                    forearm = Some(seg);
                    break;
                }
            }
        }
        if forearm.is_some() {
            break;
        }
    }
    let forearm_info = if forearm.is_some() {
        lab.probe.duration_s = 1.6;
        lab.trigger(ProbeAction::Press)?;
        for _ in 0..90 {
            lab.step(1. / 120.)?;
        }
        m.update_pose()?;
        lab.apply(&mut m)?;
        lab.draw(&m, camera, opt)?;
        m.renderer
            .capture()?
            .save_png(out.join("08-full-forearm-press.png"))?;
        Some(lab.info())
    } else {
        None
    };
    lab.reset();
    m.update_pose()?;
    lab.select_default(&m)?;
    lab.trigger(ProbeAction::Press)?;
    // Actual full source mesh, retarget + fixed local action + same GPU target.
    let mut samples = Vec::new();
    for i in 0..frames + 8 {
        let start = std::time::Instant::now();
        m.tick()?;
        m.tick()?;
        m.update_pose()?;
        lab.step(1. / 60.)?;
        lab.apply(&mut m)?;
        lab.draw(&m, camera, opt)?;
        m.renderer.wait();
        if i >= 8 {
            samples.push(start.elapsed().as_secs_f64() * 1000.);
        }
    }
    let report = json!({"adapter":m.renderer.adapter().name,"backend":format!("{:?}",m.renderer.adapter().backend),"resolution":[size.0,size.1],"neutral":neutral,
     "detail":if close{"close"}else{"far"},"frames":frames,"timing":"full body tick/retarget + local contact + actual GPU submit/wait; no readback/present",
     "frame_ms":crate::lab::summary(samples),"baseline_disabled_and_reset_exact_pixels":true,
     "band":band,"band_slide":slide,"band_recovery":released,"probe_actions":states,"forearm":forearm_info});
    std::fs::write(out.join("report.json"), serde_json::to_vec_pretty(&report)?)?;
    println!("{}", serde_json::to_string_pretty(&report)?);
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn ortho_ray_coordinates() {
        let c = Camera {
            eye: [0., 0., 1.],
            target: [0.; 3],
            up: [0., 1., 0.],
            vertical_span_m: 2.,
            near_m: 0.01,
            far_m: 3.,
        };
        let (o, d) = camera_ray(c, 1., 0., 2.).unwrap();
        assert_eq!(o, [2., 1., 1.]);
        assert_eq!(d, [0., 0., -1.]);
        assert!(camera_ray(c, 1.1, 0., 2.).is_none());
    }
}

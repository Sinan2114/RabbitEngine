//! Local two-finger contact demonstrator using the exact neutral calf packet shared by the band lab.
use crate::elastic_band::{self as band, Calf, ROWS, SIDES};
use glam::Vec3;
pub use rabbit_body::probe_contact::{ProbeAction, ProbeParams};
use rabbit_body::probe_contact::{ProbeSolver, Tip};
use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use rabbit_render::{
    BoundSurface, Camera, Dielectric, MaterialChannel, OffscreenRenderer, RenderOptions,
    RenderResult, StudioLight, VertexMaterial,
};
use serde_json::{json, Value};
use std::f32::consts::{PI, TAU};
const SKIN_ID: u64 = 0x5052_4f42_4500_0001;
const PAD_ID: u64 = 0x5052_4f42_4500_0002;
const PARTS: usize = 6;
pub(crate) const SECTIONS: usize = 28;
const CIRC: usize = 48;
pub(crate) const PART_VERTICES: usize = SECTIONS * CIRC;
pub(crate) fn mesh() -> SurfaceTopology {
    let mut ids = Vec::new();
    for p in 0..PARTS {
        let at = p * PART_VERTICES;
        for r in 0..SECTIONS - 1 {
            for a in 0..CIRC {
                let i = at + r * CIRC + a;
                let j = at + r * CIRC + (a + 1) % CIRC;
                let k = i + CIRC;
                let l = j + CIRC;
                ids.extend([i as u32, k as u32, j as u32, j as u32, k as u32, l as u32]);
            }
        }
    }
    SurfaceTopology {
        mesh_id: PAD_ID,
        lod: 0,
        vertex_count: (PARTS * PART_VERTICES) as u32,
        indices: ids,
    }
}
pub(crate) fn direction(a: f32) -> Vec3 {
    Vec3::new(a.cos(), 0., a.sin())
}
fn point(calf: &Calf, s: &ProbeSolver, t: f32, a: f32) -> Vec3 {
    let angle = a.rem_euclid(TAU) / TAU * SIDES as f32;
    let j = (angle.floor() as usize) % SIDES;
    let k = (j + 1) % SIDES;
    let (c0, r0) = calf.section(t, j);
    let (c1, r1) = calf.section(t, k);
    let q = angle.fract();
    let c = c0.lerp(c1, q);
    let d = s.offset(t, a);
    let r = (r0 + (r1 - r0) * q + d.radial_m).max(0.010);
    Vec3::new(c.x, (t - 0.5) * calf.length_m + d.axial_m, c.y) + direction(a) * r
}
pub(crate) fn ellipsoid(
    f: &mut SurfaceFrame,
    part: usize,
    base: Vec3,
    axis: Vec3,
    radii: [f32; 3],
) {
    let e1 = Vec3::Y;
    let e2 = e1.cross(axis).normalize();
    for r in 0..SECTIONS {
        let phi = -PI / 2. + 0.0004 + (PI - 0.0008) * r as f32 / (SECTIONS - 1) as f32;
        let (sp, cp) = phi.sin_cos();
        for j in 0..CIRC {
            let (s, c) = (TAU * j as f32 / CIRC as f32).sin_cos();
            let x = sp;
            let y = cp * c;
            let z = cp * s;
            let at = part * PART_VERTICES + r * CIRC + j;
            f.positions[at] =
                (base + axis * (x * radii[0]) + e1 * (y * radii[1]) + e2 * (z * radii[2]))
                    .to_array();
            f.normals[at] = (axis * (x / radii[0]) + e1 * (y / radii[1]) + e2 * (z / radii[2]))
                .normalize()
                .to_array();
        }
    }
}
/// Tip's rounded distal pad. The virtual pad can yield under penetration; draw its
/// contact face on the solved skin center rather than pretending it is a rigid sphere.
fn tip_center(calf: &Calf, s: &ProbeSolver, tip: Tip) -> (Vec3, Vec3, f32) {
    let axis = direction(tip.angle_rad);
    let surface = point(calf, s, tip.t, tip.angle_rad);
    let d = s.offset(tip.t, tip.angle_rad);
    let touching = tip.normal_n > 1e-4 || tip.traction_n > 1e-4;
    let gap = if touching {
        0.0008
    } else {
        (-tip.approach_m - d.radial_m).clamp(0.0008, 0.024)
    };
    let thickness = tip.radius_m * 1.25;
    (surface + axis * (thickness + gap), axis, thickness)
}
fn contact_pad(calf: &Calf, s: &ProbeSolver, f: &mut SurfaceFrame, part: usize, tip: Tip) {
    contact_pad_on(
        f,
        s,
        part,
        tip,
        calf.length_m,
        calf.effective_radius(tip.t),
        |t, a| point(calf, s, t, a),
    );
}
pub(crate) fn contact_pad_on(
    f: &mut SurfaceFrame,
    s: &ProbeSolver,
    part: usize,
    tip: Tip,
    length_m: f32,
    radius: f32,
    point: impl Fn(f32, f32) -> Vec3,
) {
    let d = s.offset(tip.t, tip.angle_rad);
    let touch = tip.normal_n > 1e-4 || tip.traction_n > 1e-4;
    let gap = if touch {
        0.0007
    } else {
        (-tip.approach_m - d.radial_m).clamp(0.0007, 0.024)
    };
    let thickness = tip.radius_m * 1.25;
    let r0 = radius;
    for r in 0..SECTIONS {
        let phi = -PI / 2. + 0.0005 + (PI - 0.001) * r as f32 / (SECTIONS - 1) as f32;
        let (sp, cp) = phi.sin_cos();
        // Rounded compliant pad follows the actual solved surface on the contact side.
        // Inner face is flat across the central footprint and turns into a rounded edge.
        let shell = if sp < 0. {
            gap + thickness * ((cp - 0.70).max(0.) / 0.30).powi(2)
        } else {
            gap + thickness * (1. + sp)
        };
        for j in 0..CIRC {
            let (sin, cos) = (TAU * j as f32 / CIRC as f32).sin_cos();
            let t = (tip.t + tip.radius_m * 0.92 * cp * cos / length_m).clamp(0., 1.);
            let angle = tip.angle_rad - tip.radius_m * cp * sin / r0;
            let at = part * PART_VERTICES + r * CIRC + j;
            f.positions[at] = (point(t, angle) + direction(angle) * shell).to_array();
        }
    }
    for r in 0..SECTIONS {
        for i in 0..CIRC {
            let get = |j, a| Vec3::from_array(f.positions[part * PART_VERTICES + j * CIRC + a]);
            let along = get((r + 1).min(SECTIONS - 1), i) - get(r.saturating_sub(1), i);
            let across = get(r, (i + 1) % CIRC) - get(r, (i + CIRC - 1) % CIRC);
            f.normals[part * PART_VERTICES + r * CIRC + i] = along
                .cross(across)
                .try_normalize()
                .unwrap_or(direction(tip.angle_rad))
                .to_array();
        }
    }
}
pub(crate) fn tool_materials(vertex_count: usize) -> Vec<VertexMaterial> {
    (0..vertex_count)
        .map(|i| {
            let part = i / PART_VERTICES;
            let section = (i % PART_VERTICES) / CIRC;
            if part >= 4 {
                let seam = if section % 8 == 3 { 0.016 } else { 0.0 };
                VertexMaterial::new([0.024 + seam, 0.10 + seam, 0.17 + seam], 0.65, 0., false)
                    .as_fabric()
                    .with_contact_lab_look()
            } else if part >= 2 {
                let seam = if section == 13 || section == 14 {
                    0.018
                } else {
                    0.
                };
                VertexMaterial::new([0.035 + seam, 0.16 + seam, 0.25 + seam], 0.58, 0., false)
                    .as_fabric()
                    .with_contact_lab_look()
            } else if section < 12 {
                VertexMaterial::new([0.026, 0.14, 0.20], 0.56, 0., false)
                    .as_fabric()
                    .with_contact_lab_look()
            } else {
                VertexMaterial::new([0.035, 0.22, 0.34], 0.42, 0., false)
            }
        })
        .collect::<Vec<_>>()
}
pub struct ProbeLab {
    pub params: ProbeParams,
    pub renderer: OffscreenRenderer,
    calf: Calf,
    solver: ProbeSolver,
    skin: BoundSurface,
    pads: BoundSurface,
    skin_frame: SurfaceFrame,
    pad_frame: SurfaceFrame,
    lit: Vec<VertexMaterial>,
    heat: Vec<VertexMaterial>,
    elapsed: f64,
}
impl ProbeLab {
    pub fn new(w: u32, h: u32) -> RenderResult<Self> {
        if !(128..=2048).contains(&w) || !(128..=2048).contains(&h) {
            return Err("probe dimensions 128..2048".into());
        }
        let calf = Calf::load()?;
        let solver = ProbeSolver::new(calf.length_m, |t| calf.effective_radius(t))?;
        let renderer = OffscreenRenderer::new(w, h)?;
        let st = band::topology(ROWS, false, SKIN_ID);
        let pt = mesh();
        let lit = vec![band::skin_color(0., 0., false); st.vertex_count as usize];
        let heat = vec![band::skin_color(0., 0., true); st.vertex_count as usize];
        let pm = tool_materials(pt.vertex_count as usize);
        let skin = renderer.bind_materials(&st, &lit)?;
        let pads = renderer.bind_materials(&pt, &pm)?;
        let mut l = Self {
            params: Default::default(),
            renderer,
            calf,
            solver,
            skin,
            pads,
            skin_frame: band::frame(&st),
            pad_frame: band::frame(&pt),
            lit,
            heat,
            elapsed: 0.,
        };
        l.refresh();
        l.renderer.init_material_reference(&l.skin, &l.skin_frame)?;
        l.renderer.init_material_reference(&l.pads, &l.pad_frame)?;
        Ok(l)
    }
    pub fn trigger(&mut self, action: ProbeAction) -> RenderResult<()> {
        let p = ProbeParams {
            action,
            ..self.params
        };
        self.solver.trigger(p)?;
        self.params = p;
        self.refresh();
        Ok(())
    }
    pub fn reset(&mut self) -> RenderResult<()> {
        self.params.action = ProbeAction::Release;
        self.solver.trigger(self.params)?;
        self.solver.reset();
        self.elapsed = 0.;
        self.refresh();
        Ok(())
    }
    pub fn step(&mut self, dt: f32) -> RenderResult<()> {
        self.solver.step(dt)?;
        self.elapsed += dt as f64;
        if !self.solver.metrics().active
            && self.params.action == ProbeAction::Release
            && self.params != self.solver.params()
        {
            self.solver.trigger(self.params)?;
        }
        self.refresh();
        Ok(())
    }
    fn refresh(&mut self) {
        for row in 0..ROWS {
            let t = row as f32 / (ROWS - 1) as f32;
            for j in 0..SIDES {
                let a = TAU * j as f32 / SIDES as f32;
                let d = self.solver.offset(t, a);
                let idx = row * SIDES + j;
                self.skin_frame.positions[idx] = point(&self.calf, &self.solver, t, a).to_array();
                self.lit[idx] = band::skin_color((-d.radial_m).max(0.), d.radial_m.max(0.), false);
                self.heat[idx] = band::skin_color(
                    (-d.radial_m).max(0.),
                    d.radial_m.max(0.) + d.axial_m.abs() * 0.22,
                    true,
                );
            }
        }
        band::normals(&mut self.skin_frame, ROWS, false);
        self.skin_frame.time_s = self.elapsed;
        let tips = self.solver.tips();
        let (a, radial, len) = tip_center(&self.calf, &self.solver, tips[0]);
        let rad = tips[0].radius_m;
        contact_pad(&self.calf, &self.solver, &mut self.pad_frame, 0, tips[0]);
        let b = if tips.len() == 2 {
            let (b, _, _) = tip_center(&self.calf, &self.solver, tips[1]);
            contact_pad(&self.calf, &self.solver, &mut self.pad_frame, 1, tips[1]);
            b
        } else {
            // The passive digit stays retracted toward the glove backing.
            let b = a + radial * (len + 0.026) + Vec3::Y * (2.15 * rad);
            ellipsoid(
                &mut self.pad_frame,
                1,
                b,
                radial,
                [rad * 0.86, rad * 0.83, rad * 0.87],
            );
            b
        };
        // Proximal padded phalanges overlap the distal pads and the palm for a
        // connected, recognizable two-finger technical glove.
        ellipsoid(
            &mut self.pad_frame,
            2,
            a + radial * (len + 0.013),
            radial,
            [0.025, rad * 0.77, rad * 0.78],
        );
        ellipsoid(
            &mut self.pad_frame,
            3,
            b + radial * (rad * 0.81 + 0.010),
            radial,
            [0.024, rad * 0.76, rad * 0.77],
        );
        let center = (a + b) * 0.5;
        let half_y = (a.y - b.y).abs() * 0.5 + rad * 0.85;
        let palm = center + radial * (len + 0.035);
        ellipsoid(
            &mut self.pad_frame,
            4,
            palm,
            radial,
            [0.034, half_y, rad * 1.10],
        );
        ellipsoid(
            &mut self.pad_frame,
            5,
            palm + radial * 0.045,
            radial,
            [0.031, half_y * 0.70, rad * 0.98],
        );
        self.pad_frame.time_s = self.elapsed;
    }
    pub fn draw(&self, yaw: f32, zoom: f32, heatmap: bool, show_probe: bool) -> RenderResult<()> {
        if !yaw.is_finite() || !(0.25..=8.).contains(&zoom) {
            return Err("invalid probe camera".into());
        }
        self.renderer
            .update_materials(&self.skin, if heatmap { &self.heat } else { &self.lit })?;
        let target_y = (self.solver.params().position - 0.5) * self.calf.length_m;
        // A three-quarter side view exposes indentation rather than looking straight through the pads.
        let (s, c) = (yaw + 1.10 + PI / 2.0 - self.solver.params().angle_rad).sin_cos();
        let target = [0., target_y, 0.015];
        let surfaces = [
            (&self.skin, &self.skin_frame),
            (&self.pads, &self.pad_frame),
        ];
        self.renderer.draw_surfaces(
            if show_probe {
                &surfaces
            } else {
                &surfaces[..1]
            },
            Camera {
                eye: [s * 1.5, target_y, c * 1.5],
                target,
                up: [0., 1., 0.],
                vertical_span_m: 0.25 / zoom,
                near_m: 0.01,
                far_m: 3.,
            },
            Dielectric {
                skin_diffusion: !heatmap,
                ..Default::default()
            },
            RenderOptions {
                channel: if heatmap {
                    MaterialChannel::BaseColor
                } else {
                    MaterialChannel::Lit
                },
                studio: StudioLight::Neutral,
                micro_normal: !heatmap,
                ..Default::default()
            },
        )
    }
    pub fn info(&self) -> Value {
        let p = self.solver.params();
        let m = self.solver.metrics();
        json!({"source":"LocalAsset-aligned CC0 neutral calf / two-finger technical glove (local contact tips)",
            "model":"Local reduced-order radial and axial tissue displacement, temporary virtual grip",
            "adapter":self.renderer.adapter().name,"backend":format!("{:?}",self.renderer.adapter().backend),"time_s":self.elapsed,"action":p.action.name(),
            "heatmap":"red=indentation; cyan=lift or shear; not stress",
            "active_params":{"position":p.position,"angle_rad":p.angle_rad,"depth_m":p.depth_m,"radius_m":p.radius_m,"duration_s":p.duration_s,"spacing_m":p.spacing_m,"strength_n":p.strength_n},
            "metrics":m.json(),"tips":self.solver.tips().iter().map(|t|json!({"position":t.t,"angle_rad":t.angle_rad,"radius_m":t.radius_m,"normal_n":t.normal_n,"traction_n":t.traction_n,"signed_shear_n":t.shear_n})).collect::<Vec<_>>()})
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    #[ignore = "requires local prepared neutral calf packet"]
    fn real_calf_pinched_geometry_and_contact_surface() {
        let c = Calf::load().unwrap();
        let mut s = ProbeSolver::new(c.length_m, |t| c.effective_radius(t)).unwrap();
        let p = ProbeParams {
            action: ProbeAction::Pinch,
            ..Default::default()
        };
        let baseline = point(&c, &s, p.position, p.angle_rad);
        s.trigger(p).unwrap();
        for _ in 0..110 {
            s.step(1. / 120.).unwrap()
        }
        let mut sk = band::frame(&band::topology(ROWS, false, SKIN_ID));
        for row in 0..ROWS {
            for j in 0..SIDES {
                let q = point(
                    &c,
                    &s,
                    row as f32 / (ROWS - 1) as f32,
                    TAU * j as f32 / SIDES as f32,
                );
                sk.positions[row * SIDES + j] = q.to_array();
                if row > 0 {
                    assert!(q.y > sk.positions[(row - 1) * SIDES + j][1]);
                }
            }
        }
        band::normals(&mut sk, ROWS, false);
        band::topology(ROWS, false, SKIN_ID)
            .validate_frame(&sk)
            .unwrap();
        let mut pad = band::frame(&mesh());
        let tip = s.tips()[0];
        contact_pad(&c, &s, &mut pad, 0, tip);
        for r in 0..SECTIONS {
            let phi = -PI / 2. + 0.0005 + (PI - 0.001) * r as f32 / (SECTIONS - 1) as f32;
            for j in 0..CIRC {
                let (sin, cos) = (TAU * j as f32 / CIRC as f32).sin_cos();
                let t = (tip.t + tip.radius_m * 0.92 * phi.cos() * cos / c.length_m).clamp(0., 1.);
                let a = tip.angle_rad - tip.radius_m * phi.cos() * sin / c.effective_radius(tip.t);
                let separation =
                    Vec3::from_array(pad.positions[r * CIRC + j]) - point(&c, &s, t, a);
                assert!(separation.dot(direction(a)) >= 0.00069);
            }
        }
        let current = point(&c, &s, p.position, p.angle_rad);
        assert!(baseline.distance(current) > 1e-6);
        s.reset();
        assert_eq!(baseline, point(&c, &s, p.position, p.angle_rad));
    }
}

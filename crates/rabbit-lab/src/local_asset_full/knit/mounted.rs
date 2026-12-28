use super::{KnitSurface, LocalLocalAsset, RenderResult, Vec3, H, W};
use glam::Vec2;
use rabbit_cloth::mounted_contact::{ContactSample, ContactSettings, MoistureGrid, MountedContact};
use rabbit_render::Camera;
use std::time::Instant;

const STRIDE: usize = 4;
const PW: usize = W / STRIDE;
const PH: usize = (H - 1) / STRIDE + 1;
const PN: usize = PW * PH;
const CONTACT_HZ: f32 = 60.;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MountedKnitView {
    #[default]
    Material,
    Strain,
    Moisture,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct MountedKnitDiagnostics {
    pub max_support_error_m: f32,
    pub max_self_penetration_m: f32,
    pub max_tensile_strain: f32,
    pub max_shear_strain: f32,
    pub rms_strain: f32,
    pub water_g: f32,
    pub absorbed_g: f32,
    pub injected_g: f32,
    pub evaporated_g: f32,
    pub drained_g: f32,
    pub mass_balance_error_g: f32,
    pub solver_ms: f32,
    pub support_ms: f32,
    pub transport_ms: f32,
    pub broadphase_ms: f32,
    pub projection_ms: f32,
    pub dense_apply_ms: f32,
    pub self_pairs: usize,
    /// Number of actual unilateral plane projections in the final solve.
    pub contact_samples: usize,
    pub broken_nodes: usize,
    pub removed_triangles: usize,
    pub saturated_pair_budget: bool,
    pub proxy_nodes: usize,
}

/// Two separate supported membrane meshes. Their material coordinates stay
/// bound to the exact original skin triangles, evaluated from the actual
/// deformed source rig frame. The coarse projection adds bounded nonlocal
/// particle contacts and conservative moisture; it is not free cloth CCD.
pub struct MountedKnit {
    legs: [KnitSurface; 2],
    pub density: f32,
    pub ivory: bool,
    /// Enable the local water inlet. Previously stored water continues to move
    /// and evaporate while the fabric clock is running.
    pub wet: bool,
    pub folds: f32,
    pub allow_tear: bool,
    pub self_contact: bool,
    pub friction: f32,
    pub damping: f32,
    pub wet_rate_g_s: f32,
    pub diagnostic: MountedKnitView,
    uploaded: [usize; 2],
    removed: [usize; 2],
    active: Option<usize>,
    settling: f32,
    max_gap_error: f32,
    contact: MountedContact,
    proxy: Vec<ContactSample>,
    proxy_positions: [Vec<Vec3>; 2],
    proxy_active: [Vec<bool>; 2],
    moisture: [MoistureGrid; 2],
    dense_saturation: [Vec<f32>; 2],
    pending_s: f32,
    diagnostics: MountedKnitDiagnostics,
}
fn dense_index(i: usize) -> usize {
    (i / PW) * STRIDE * W + (i % PW) * STRIDE
}
fn proxy_corners(i: usize) -> [(usize, f32); 4] {
    let (r, c) = (i / W, i % W);
    let (y, x) = (r / STRIDE, c / STRIDE);
    let (v, u) = (
        (r % STRIDE) as f32 / STRIDE as f32,
        (c % STRIDE) as f32 / STRIDE as f32,
    );
    let y1 = (y + 1).min(PH - 1);
    let x1 = (x + 1) % PW;
    [
        (y * PW + x, (1. - u) * (1. - v)),
        (y * PW + x1, u * (1. - v)),
        (y1 * PW + x, (1. - u) * v),
        (y1 * PW + x1, u * v),
    ]
}
fn restored_indices(holes: &[bool]) -> (Vec<u32>, usize) {
    let mut indices = Vec::with_capacity((H - 1) * W * 6);
    let mut removed = 0;
    for y in 0..H - 1 {
        for x in 0..W {
            let a = y * (W + 1) + x;
            let b = a + W + 1;
            for tri in [[a, a + 1, b], [b, a + 1, b + 1]] {
                // A missing material node has no incident triangles, including
                // the duplicate UV seam vertex. No triangle bridges a hole.
                let cut = tri
                    .iter()
                    .any(|&i| holes[(i / (W + 1)) * W + (i % (W + 1)) % W]);
                if cut {
                    removed += 1;
                    indices.extend([0; 3]);
                } else {
                    indices.extend(tri.map(|v| v as u32));
                }
            }
        }
    }
    (indices, removed)
}
impl MountedKnit {
    pub fn new(actor: &mut LocalLocalAsset) -> RenderResult<Self> {
        if actor.source_joints().is_none() {
            return Err("verified Humanoit skin required".into());
        }
        let mut legs = [
            KnitSurface::new(actor, 1., 0.063, 0.0036)?,
            KnitSurface::new(actor, -1., 0.063, 0.0036)?,
        ];
        for leg in &mut legs {
            leg.automatic = false;
            leg.wet = false; // mounted mode is driven by actual stored water
        }
        let area = |l: &KnitSurface| {
            (0..PN)
                .map(|i| {
                    // Existing centered two-neighbor area spans two dense intervals.
                    // One proxy cell covers STRIDE^2 dense intervals.
                    (l.samples[dense_index(i)].area * (STRIDE * STRIDE) as f32 / 4.).max(1e-8)
                })
                .collect::<Vec<_>>()
        };
        let moisture = [
            MoistureGrid::new(PW, PH, &area(&legs[0]))?,
            MoistureGrid::new(PW, PH, &area(&legs[1]))?,
        ];
        let mut m = Self {
            legs,
            density: 1.55,
            ivory: false,
            wet: false,
            folds: 1.,
            allow_tear: false,
            self_contact: true,
            friction: 0.35,
            damping: 9.,
            wet_rate_g_s: 0.8,
            diagnostic: MountedKnitView::Material,
            uploaded: [0; 2],
            removed: [0; 2],
            active: None,
            settling: 0.,
            max_gap_error: 0.,
            contact: MountedContact::new(PW, PH, 2)?,
            proxy: vec![ContactSample::default(); 2 * PN],
            proxy_positions: std::array::from_fn(|_| vec![Vec3::ZERO; PN]),
            proxy_active: std::array::from_fn(|_| vec![true; PN]),
            moisture,
            dense_saturation: std::array::from_fn(|_| vec![0.; W * H]),
            pending_s: 0.,
            diagnostics: MountedKnitDiagnostics::default(),
        };
        m.follow(actor)?;
        Ok(m)
    }
    pub fn diagnostics(&self) -> MountedKnitDiagnostics {
        self.diagnostics
    }
    pub fn max_support_error_m(&self) -> f32 {
        self.max_gap_error
    }
    pub fn broken_nodes(&self) -> usize {
        self.legs.iter().map(|l| l.sleeve.broken_nodes()).sum()
    }
    pub fn lift_mm(&self) -> f32 {
        self.legs
            .iter()
            .map(KnitSurface::lift_mm)
            .fold(0., f32::max)
    }
    pub fn point(&self, side: usize) -> [f32; 3] {
        self.legs[side.min(1)].points[W * 66 + W / 2].to_array()
    }
    pub fn grip(&self) -> Option<[f32; 3]> {
        let l = &self.legs[self.active?];
        Some(l.points[l.grip?].to_array())
    }
    pub fn grab(&mut self, camera: Camera, aspect: f32, uv: [f32; 2]) -> bool {
        self.release();
        if self.density <= 0. || !aspect.is_finite() || aspect <= 0. {
            return false;
        }
        let dir =
            (Vec3::from_array(camera.eye) - Vec3::from_array(camera.target)).normalize_or_zero();
        let right = Vec3::from_array(camera.up).cross(dir).normalize_or_zero();
        let up = dir.cross(right);
        let target = Vec3::from_array(camera.target)
            + camera.vertical_span_m * ((uv[0] - 0.5) * right * aspect + (0.5 - uv[1]) * up);
        // Screen-space projection in the exact main-view camera.
        let mut best = None;
        let mut depth = f32::NEG_INFINITY;
        let tol = (camera.vertical_span_m * 0.0035).max(0.0026);
        for (side, l) in self.legs.iter().enumerate() {
            for (i, p) in l.points.iter().enumerate() {
                if !(4..H - 4).contains(&(i / W)) || l.sleeve.holes()[i] || l.samples[i].run < 1. {
                    continue;
                }
                let v = *p - target;
                let xy = Vec2::new(v.dot(right), v.dot(up));
                let z = v.dot(dir);
                if z > depth && xy.length_squared() < tol * tol && l.samples[i].dir.dot(dir) > -0.04
                {
                    best = Some((side, i));
                    depth = z;
                }
            }
        }
        if let Some((side, i)) = best {
            self.active = Some(side);
            self.legs[side].grip = Some(i);
            return true;
        }
        false
    }
    pub fn drag(&mut self, m: f32) -> RenderResult<()> {
        if let Some(side) = self.active {
            self.legs[side].drag(m)?;
        }
        Ok(())
    }
    pub fn drag_screen(&mut self, cam: Camera, offset: [f32; 2]) -> RenderResult<()> {
        let Some(s) = self.active else { return Ok(()) };
        let Some(i) = self.legs[s].grip else {
            return Ok(());
        };
        let v = Vec2::from_array(offset);
        if !v.is_finite() {
            return Err("invalid drag vector".into());
        }
        let dir = (Vec3::from_array(cam.eye) - Vec3::from_array(cam.target)).normalize_or_zero();
        let right = Vec3::from_array(cam.up).cross(dir).normalize_or_zero();
        let world = (v.x * right + v.y * dir.cross(right)).normalize_or_zero();
        let [a, b, c, d] = super::neighbors(i);
        let p = &self.legs[s].samples;
        let x = (p[b].body - p[a].body).normalize_or_zero();
        let y = (p[d].body - p[c].body).normalize_or_zero();
        self.legs[s].shear = Vec2::new(world.dot(x), world.dot(y)).clamp_length_max(1.) * 0.68;
        self.drag(v.length())
    }
    pub fn release(&mut self) {
        if let Some(side) = self.active.take() {
            self.legs[side].release();
            self.settling = 1.5;
        }
    }
    pub fn repair(&mut self) {
        self.reset();
    }
    pub fn reset(&mut self) {
        self.active = None;
        self.settling = 0.;
        self.pending_s = 0.;
        self.contact.reset();
        for (l, water) in self.legs.iter_mut().zip(&mut self.moisture) {
            l.reset();
            l.wet = false;
            water.reset();
        }
        for wet in &mut self.dense_saturation {
            wet.fill(0.);
        }
        self.diagnostics = MountedKnitDiagnostics::default();
    }
    pub fn moving(&self) -> bool {
        self.active.is_some() || self.settling > 0.
    }
    pub fn step(&mut self, dt: f32, _playing: bool) -> RenderResult<()> {
        if !dt.is_finite() || dt < 0. {
            return Err("invalid mounted garment delta".into());
        }
        let dt = dt.min(0.1);
        let moving = self.moving();
        for (side, l) in self.legs.iter_mut().enumerate() {
            l.wet = false;
            if moving || self.wet || self.moisture[side].diagnostics().stored_g > 1e-6 {
                // Mass and additional gravity are already resampled by follow.
                l.advance_internal(dt, true)?;
            }
        }
        self.pending_s = (self.pending_s + dt).min(0.1);
        if self.allow_tear && self.active.is_some_and(|s| self.legs[s].sleeve.rupture()) {
            if let Some(l) = self.active.map(|s| &mut self.legs[s]) {
                if let Some(g) = l.grip {
                    for (i, sample) in l.samples.iter_mut().enumerate() {
                        let dx = ((i % W + W + W / 2 - g % W) % W) as f32 - (W / 2) as f32;
                        let dy = (i / W) as f32 - (g / W) as f32;
                        let x = dx + 0.38 * (dy * 0.65).sin();
                        let r = (x * (1. + 0.07 * dy.abs()) / 6.5).hypot(dy / 15.);
                        sample.run = sample.run.min(r);
                    }
                }
            }
            self.release();
        }
        self.settling = (self.settling - dt).max(0.);
        Ok(())
    }
    pub fn follow(&mut self, actor: &LocalLocalAsset) -> RenderResult<()> {
        self.max_gap_error = 0.;
        let support_start = Instant::now();
        // The skin has already been updated by LocalLocalAsset. Never use a
        // standalone rigid/capsule substitute for these bound material points.
        for (side, l) in self.legs.iter_mut().enumerate() {
            if self.uploaded[side] != l.sleeve.broken_nodes() {
                let (indices, removed) = restored_indices(l.sleeve.holes());
                l.pass.replace_indices(&actor.renderer, &indices)?;
                self.removed[side] = removed;
                self.uploaded[side] = l.sleeve.broken_nodes();
            }
            l.folds = self.folds;
            for sample in &mut l.samples {
                let frame = &actor.parts[sample.part].frame;
                let [a, b, c] = sample.triangle;
                let w = sample.weights;
                let blend = |data: &[[f32; 3]]| {
                    Vec3::from_array(data[a]) * w.x
                        + Vec3::from_array(data[b]) * w.y
                        + Vec3::from_array(data[c]) * w.z
                };
                let p = blend(&frame.positions);
                sample.dir = blend(&frame.normals).try_normalize().unwrap_or(sample.dir);
                sample.body = p + sample.dir * 0.00105;
            }
            l.update_points();
            for c in 0..PN {
                let i = dense_index(c);
                let q = &l.samples[i];
                let active = !l.sleeve.holes()[i];
                self.proxy_positions[side][c] = l.points[i];
                self.proxy_active[side][c] = active;
                self.proxy[side * PN + c] = ContactSample {
                    target: l.points[i],
                    support: q.body,
                    normal: q.dir,
                    active,
                    pinned: c / PW == 0 || c / PW == PH - 1,
                    water_ratio: self.moisture[side].water_ratio(c),
                };
            }
        }
        let support_ms = support_start.elapsed().as_secs_f32() * 1000.;
        let start = Instant::now();
        let mut transport_ms = 0.;
        let mut broadphase_ms = 0.;
        let mut projection_ms = 0.;
        let dt = 1. / CONTACT_HZ;
        let steps = ((self.pending_s * CONTACT_HZ + 1e-5).floor() as usize).min(6);
        self.pending_s = (self.pending_s - steps as f32 * dt).max(0.);
        let cfg = ContactSettings {
            self_contact: self.self_contact,
            friction: self.friction.clamp(0., 1.),
            damping_per_s: self.damping.clamp(0., 30.),
        };
        // Actual visual update even when the actor is paused and a joint is
        // edited: projection only, no advancement of water/time in that case.
        for _ in 0..steps {
            let transport_start = Instant::now();
            for side in 0..2 {
                let pour = if self.wet {
                    self.wet_rate_g_s.clamp(0., 3.) * 0.5
                } else {
                    0.
                };
                if pour > 0. || self.moisture[side].diagnostics().stored_g > 1e-9 {
                    self.moisture[side].step(
                        &self.proxy_positions[side],
                        &self.proxy_active[side],
                        dt,
                        pour,
                    )?;
                }
                for c in 0..PN {
                    self.proxy[side * PN + c].water_ratio = self.moisture[side].water_ratio(c);
                }
            }
            transport_ms += transport_start.elapsed().as_secs_f32() * 1000.;
            let d = self.contact.project(&self.proxy, dt, cfg)?;
            broadphase_ms += d.broadphase_ms;
            projection_ms += d.projection_ms;
        }
        if steps == 0 {
            let d = self.contact.project(&self.proxy, 0., cfg)?;
            broadphase_ms += d.broadphase_ms;
            projection_ms += d.projection_ms;
        }
        let projection = self.contact.diagnostics();
        let dense_start = Instant::now();
        let mut summary = MountedKnitDiagnostics {
            max_self_penetration_m: projection.max_self_penetration_m,
            self_pairs: projection.self_pairs,
            contact_samples: projection.body_contacts,
            saturated_pair_budget: projection.saturated_pair_budget,
            proxy_nodes: 2 * PN,
            broken_nodes: self.broken_nodes(),
            removed_triangles: self.removed.iter().sum(),
            ..Default::default()
        };
        let mut strain_sq = 0.;
        let mut strain_n = 0;
        for side in 0..2 {
            let l = &mut self.legs[side];
            let water = &self.moisture[side];
            let offsets = &self.contact.offsets()[side * PN..(side + 1) * PN];
            // Compute each coarse ratio once (instead of dividing twice
            // for every one of ~232k dense corner lookups per frame).
            let coarse_sat: [f32; PN] = std::array::from_fn(|j| water.saturation(j));
            let coarse_mass: [f32; PN] = std::array::from_fn(|j| water.water_ratio(j));
            let has_water = coarse_sat.iter().any(|&v| v > 0.);
            let has_offsets = projection.max_offset_m > 0.;
            for i in 0..W * H {
                let mut off = Vec3::ZERO;
                let mut sat = 0.;
                let mut ratio = 0.;
                if (has_water || has_offsets) && !l.sleeve.holes()[i] {
                    for (j, w) in proxy_corners(i) {
                        off += offsets[j] * w;
                        sat += coarse_sat[j] * w;
                        ratio += coarse_mass[j] * w;
                    }
                }
                self.dense_saturation[side][i] = sat.clamp(0., 1.);
                let q = &l.samples[i];
                l.sleeve.set_water_sample(i, ratio, q.dir.y);
                l.points[i] += off;
                // Fine interpolation may move a sample inward on curved
                // support; enforce actual source-triangle tangent clearance.
                let gap = (l.points[i] - q.body).dot(q.dir);
                if gap < 0. {
                    l.points[i] -= q.dir * gap;
                }
                self.max_gap_error = self
                    .max_gap_error
                    .max((-(l.points[i] - q.body).dot(q.dir)).max(0.));
            }
            let strain = l.update_vertices(Some(&self.dense_saturation[side]));
            summary.max_tensile_strain = summary.max_tensile_strain.max(strain.max_tensile);
            summary.max_shear_strain = summary.max_shear_strain.max(strain.max_shear);
            strain_sq += strain.sum_squared;
            strain_n += strain.samples;
            let w = water.diagnostics();
            summary.water_g += w.stored_g as f32;
            summary.injected_g += w.injected_g as f32;
            summary.absorbed_g += w.absorbed_g as f32;
            summary.evaporated_g += w.evaporated_g as f32;
            summary.drained_g += w.drained_g as f32;
            summary.mass_balance_error_g += w.mass_error_g as f32;
        }
        summary.max_support_error_m = self.max_gap_error;
        summary.rms_strain = (strain_sq / (strain_n.max(1) as f32)).sqrt();
        summary.dense_apply_ms = dense_start.elapsed().as_secs_f32() * 1000.;
        summary.support_ms = support_ms;
        summary.transport_ms = transport_ms;
        summary.broadphase_ms = broadphase_ms;
        summary.projection_ms = projection_ms;
        summary.solver_ms = start.elapsed().as_secs_f32() * 1000.;
        self.diagnostics = summary;
        Ok(())
    }
    pub fn draw(&self, actor: &LocalLocalAsset) -> RenderResult<()> {
        let view = match self.diagnostic {
            MountedKnitView::Material => 0.,
            MountedKnitView::Strain => -1.,
            MountedKnitView::Moisture => -2.,
        };
        for l in &self.legs {
            l.pass.overlay(
                &actor.renderer,
                &l.vertices,
                [self.density, self.ivory as u8 as f32, 2., view],
            )?;
        }
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn tear_removes_all_incident_triangles_and_wraps() {
        let mut holes = vec![false; W * H];
        let (original, none) = restored_indices(&holes);
        assert_eq!(none, 0);
        holes[90 * W] = true;
        let (cut, count) = restored_indices(&holes);
        assert_eq!(count, 6);
        for tri in cut.chunks_exact(3).filter(|t| t.iter().any(|&i| i != 0)) {
            assert!(!tri
                .iter()
                .any(|&i| holes[(i as usize / (W + 1)) * W + (i as usize % (W + 1)) % W]));
        }
        holes.fill(false);
        assert_eq!(restored_indices(&holes).0, original);
        for i in [0, W - 1, W * 90 + 159, W * H - 1] {
            assert!((proxy_corners(i).iter().map(|(_, w)| w).sum::<f32>() - 1.).abs() < 1e-6);
            assert!(proxy_corners(i).iter().all(|(j, _)| *j < PN));
        }
    }
}

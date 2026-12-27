//! Local circumferential contact fixture. Only the neutral fitted CC0 proxy
//! is used, not the original licensed mesh or its textures.
use crate::model_binding;
use glam::{Vec2, Vec3};
use rabbit_body::elastic_band::{BandParams, BandSolver};
use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use rabbit_render::{
    BoundSurface, Camera, Dielectric, MaterialChannel, OffscreenRenderer, RenderOptions,
    RenderResult, StudioLight, VertexMaterial,
};
use serde_json::{json, Value};
use std::f32::consts::TAU;
use std::path::Path;

pub(crate) const SIDES: usize = 96;
pub(crate) const ROWS: usize = 181;
const LEG_ID: u64 = 0x454c_4153_5449_4301;
const BAND_ID: u64 = 0x454c_4153_5449_4302;
// Closed rounded cross-section, relative to its local skin surface.
const SIDE_ROWS: usize = 64;
const PROFILE: usize = 20 + 2 * SIDE_ROWS;
const THICKNESS: f32 = 0.0025;
const CLEARANCE: f32 = 0.00055;

#[derive(Clone, Debug)]
struct Slice {
    center: Vec2,
    radial: [f32; SIDES],
}
#[derive(Clone, Debug)]
pub(crate) struct Calf {
    slices: Vec<Slice>,
    pub(crate) length_m: f32,
}
fn le_u32(data: &[u8], i: usize) -> u32 {
    u32::from_le_bytes(data[i..i + 4].try_into().unwrap())
}
fn le_f32(data: &[u8], i: usize) -> f32 {
    f32::from_bits(le_u32(data, i))
}
fn cross(a: Vec2, b: Vec2) -> f32 {
    a.x * b.y - a.y * b.x
}
pub(crate) fn ray(angle: usize) -> Vec2 {
    let a = TAU * angle as f32 / SIDES as f32;
    Vec2::new(a.cos(), a.sin())
}
impl Calf {
    /// Reslice the existing neutral proxy's outer right shin into a regular
    /// radial parameterization, retaining noncircular shape and calf taper.
    /// No source vertex ID is retained: triangle/plane intersections and
    /// ray/segment intersections use the imported joint landmarks.
    pub(crate) fn load() -> RenderResult<Self> {
        let base = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../artifacts/disabled-local-asset-neutral/close");
        let mf: Value =
            serde_json::from_slice(&std::fs::read(base.join("manifest.json")).map_err(|_| {
                "neutral proxy packet missing: run scripts/prepare-local_asset-neutral.py"
            })?)?;
        if mf["neutral_derivative"].as_bool() != Some(true)
            || mf["parts"][0]["name"].as_str()
                != Some("Neutral CC0 smooth envelope fitted to broad LocalAsset geometry")
            || mf["parts"][0]["mesh_file"].as_str() != Some("mesh-00.bin")
            || mf["parts"][0]["skin"].as_bool() != Some(false)
            || !["base", "mr", "normal"]
                .iter()
                .all(|k| mf["parts"][0]["maps"][*k].is_null())
        {
            return Err("only a validated neutral CC0 envelope packet is supported".into());
        }
        let joints = model_binding::validate_local_manifest(&mf)?;
        let ankle = Vec3::from_array(joints[15]);
        let knee = Vec3::from_array(joints[14]);
        let model_origin = ankle.lerp(knee, 0.5);
        // Vertical standing section; coordinate length is the measured vertical
        // ankle-to-knee span, rather than the diagonal bone length.
        let length_m = knee.y - ankle.y;
        if !(0.25..0.65).contains(&length_m) {
            return Err("invalid neutral calf landmarks".into());
        }
        let data = std::fs::read(base.join("mesh-00.bin"))?;
        if data.len() < 8 {
            return Err("invalid neutral proxy packet".into());
        }
        let n = le_u32(&data, 0) as usize;
        let k = le_u32(&data, 4) as usize;
        if !(3..=300_000).contains(&n)
            || !(3..=2_000_000).contains(&k)
            || !k.is_multiple_of(3)
            || data.len() != 8 + n * 64 + k * 4
        {
            return Err("invalid neutral proxy mesh size".into());
        }
        let positions: Vec<Vec3> = (0..n)
            .map(|i| {
                let b = 8 + i * 64;
                Vec3::new(le_f32(&data, b), le_f32(&data, b + 4), le_f32(&data, b + 8))
            })
            .collect();
        if positions.iter().any(|p| !p.is_finite()) {
            return Err("invalid neutral proxy geometry".into());
        }
        let mut triangles = Vec::new();
        for i in (0..k).step_by(3) {
            let ids = [i, i + 1, i + 2].map(|j| le_u32(&data, 8 + n * 64 + j * 4) as usize);
            if ids.iter().any(|&v| v >= n) {
                return Err("neutral proxy index out of bounds".into());
            }
            let p = ids.map(|j| positions[j]);
            // Select the leg in the positive-x half, not mesh IDs or materials.
            if p.iter().all(|v| v.x > 0.01)
                && p.iter().any(|v| v.y >= ankle.y)
                && p.iter().any(|v| v.y <= knee.y)
            {
                triangles.push(p);
            }
        }
        let mut slices = Vec::with_capacity(ROWS);
        for row in 0..ROWS {
            let t = row as f32 / (ROWS - 1) as f32;
            let y = ankle.y + t * length_m;
            let mut segments = Vec::new();
            for tri in &triangles {
                let mut hit = [Vec2::ZERO; 3];
                let mut count = 0;
                for e in 0..3 {
                    let a = tri[e];
                    let b = tri[(e + 1) % 3];
                    if (a.y <= y && b.y > y) || (b.y <= y && a.y > y) {
                        let p = a.lerp(b, (y - a.y) / (b.y - a.y)) - model_origin;
                        hit[count] = Vec2::new(p.x, p.z);
                        count += 1;
                    }
                }
                if count == 2 && hit[0].distance_squared(hit[1]) > 1e-14 {
                    segments.push((hit[0], hit[1]));
                }
            }
            if segments.is_empty() {
                return Err("neutral calf section empty".into());
            }
            let (mut lo, mut hi) = (Vec2::splat(f32::INFINITY), Vec2::splat(f32::NEG_INFINITY));
            for &(a, b) in &segments {
                lo = lo.min(a).min(b);
                hi = hi.max(a).max(b);
            }
            let center = (lo + hi) * 0.5;
            let mut radial = [0.; SIDES];
            for (i, radius) in radial.iter_mut().enumerate() {
                let d = ray(i);
                let mut nearest = f32::INFINITY;
                for &(a, b) in &segments {
                    let s = b - a;
                    let den = cross(d, s);
                    if den.abs() < 1e-9 {
                        continue;
                    }
                    let a = a - center;
                    let r = cross(a, s) / den;
                    let h = cross(a, d) / den;
                    if r > 0. && (-1e-5..=1.00001).contains(&h) {
                        nearest = nearest.min(r);
                    }
                }
                if !(0.015..0.12).contains(&nearest) {
                    return Err(format!("invalid radial calf section {row}:{i} ({nearest})").into());
                }
                *radius = nearest;
            }
            slices.push(Slice { center, radial });
        }
        // Suppress sub-millimetre tessellation corners in the reslice, preserving
        // asymmetric silhouette. Ring and skin use this exact same base surface.
        for _ in 0..2 {
            let old = slices.clone();
            for (j, row) in slices.iter_mut().enumerate() {
                for (i, r) in row.radial.iter_mut().enumerate() {
                    let before = old[j.saturating_sub(1)].radial[i];
                    let after = old[(j + 1).min(ROWS - 1)].radial[i];
                    let left = old[j].radial[(i + SIDES - 1) % SIDES];
                    let right = old[j].radial[(i + 1) % SIDES];
                    *r = old[j].radial[i] * 0.6 + (before + after + left + right) * 0.1;
                }
            }
        }
        Ok(Self { slices, length_m })
    }
    pub(crate) fn section(&self, t: f32, side: usize) -> (Vec2, f32) {
        let f = t.clamp(0., 1.) * (ROWS - 1) as f32;
        let i = f.floor() as usize;
        let j = (i + 1).min(ROWS - 1);
        let a = f.fract();
        let first = &self.slices[i];
        let last = &self.slices[j];
        (
            first.center.lerp(last.center, a),
            first.radial[side] * (1. - a) + last.radial[side] * a,
        )
    }
    pub(crate) fn effective_radius(&self, t: f32) -> f32 {
        // Area-equivalent circular radius for the scalar pressure law, while
        // the actual render retains the asymmetric measured section.
        ((0..SIDES)
            .map(|s| self.section(t, s).1.powi(2))
            .sum::<f32>()
            / SIDES as f32)
            .sqrt()
    }
    fn point(&self, solver: &BandSolver, t: f32, side: usize, shell: f32) -> [f32; 3] {
        let (center, base) = self.section(t, side);
        let offset = solver.radial_offset_m(t);
        let scale = 1. + offset / solver.rest_radius_m(t.clamp(0., 1.));
        let r = base * scale + shell;
        let p = center + ray(side) * r;
        [p.x, (t - 0.5) * self.length_m, p.y]
    }
}
pub(crate) fn topology(rows: usize, closed: bool, id: u64) -> SurfaceTopology {
    let mut indices = Vec::with_capacity(rows * SIDES * 6);
    let links = if closed { rows } else { rows - 1 };
    for row in 0..links {
        let next = (row + 1) % rows;
        for side in 0..SIDES {
            let s = (side + 1) % SIDES;
            let (a, b, d, c) = (
                row * SIDES + side,
                row * SIDES + s,
                next * SIDES + side,
                next * SIDES + s,
            );
            indices.extend([a as u32, d as u32, b as u32, b as u32, d as u32, c as u32]);
        }
    }
    SurfaceTopology {
        mesh_id: id,
        lod: 0,
        vertex_count: (rows * SIDES) as u32,
        indices,
    }
}
pub(crate) fn frame(topology: &SurfaceTopology) -> SurfaceFrame {
    let count = topology.vertex_count as usize;
    SurfaceFrame {
        mesh_id: topology.mesh_id,
        time_s: 0.,
        positions: vec![[0.; 3]; count],
        normals: vec![[0., 1., 0.]; count],
    }
}
pub(crate) fn normals(f: &mut SurfaceFrame, rows: usize, closed: bool) {
    for row in 0..rows {
        let lo = if closed {
            (row + rows - 1) % rows
        } else {
            row.saturating_sub(1)
        };
        let hi = if closed {
            (row + 1) % rows
        } else {
            (row + 1).min(rows - 1)
        };
        for s in 0..SIDES {
            let p = |r: usize, a: usize| Vec3::from_array(f.positions[r * SIDES + a]);
            let vertical = p(hi, s) - p(lo, s);
            let across = p(row, (s + 1) % SIDES) - p(row, (s + SIDES - 1) % SIDES);
            f.normals[row * SIDES + s] = vertical
                .cross(across)
                .try_normalize()
                .unwrap_or(Vec3::new(ray(s).x, 0., ray(s).y))
                .to_array();
        }
    }
}
pub(crate) fn skin_color(compression: f32, relief: f32, heat: bool) -> VertexMaterial {
    if heat {
        let c = (compression * 130.).clamp(0., 1.);
        let b = (relief * 155.).clamp(0., 1.);
        return VertexMaterial::new(
            [0.11 + 0.82 * c, 0.18 + 0.50 * b, 0.24 + 0.66 * b],
            0.85,
            0.,
            false,
        );
    }
    // A restrained displacement-driven skin material response, not a pressure
    // stripe. Compression very slightly desaturates colour and flattens pores;
    // raised edges are subtly pink. This is illustrative, not physiology.
    let c = (compression * 85.).clamp(0., 1.);
    let b = (relief * 120.).clamp(0., 1.);
    let base = [
        0.63 - 0.018 * c + 0.025 * b,
        0.32 + 0.027 * c - 0.010 * b,
        0.225 + 0.028 * c - 0.005 * b,
    ];
    VertexMaterial::new(base, 0.49 + 0.04 * c, 0., true)
        .with_tissue_contact(c, b)
        .with_contact_lab_look()
}
fn update_skin(
    calf: &Calf,
    offset: &BandSolver,
    elapsed_s: f64,
    skin_frame: &mut SurfaceFrame,
    palette_lit: &mut [VertexMaterial],
    palette_heat: &mut [VertexMaterial],
) {
    // Update actual vertices plus finite-difference normal field. Geometry
    // remains independent from the material channel.
    for row in 0..ROWS {
        let t = row as f32 / (ROWS - 1) as f32;
        let d = offset.radial_offset_m(t);
        let lit = skin_color((-d).max(0.), d.max(0.), false);
        let heat = skin_color((-d).max(0.), d.max(0.), true);
        for s in 0..SIDES {
            let i = row * SIDES + s;
            skin_frame.positions[i] = calf.point(offset, t, s, 0.);
            palette_lit[i] = lit;
            palette_heat[i] = heat;
        }
    }
    skin_frame.time_s = elapsed_s;
    normals(skin_frame, ROWS, false);
}
fn update_ring(
    calf: &Calf,
    offset: &BandSolver,
    applied: BandParams,
    elapsed_s: f64,
    ring_frame: &mut SurfaceFrame,
) {
    // Four rounded corners in a closed textile cross-section. The inner
    // surface is evaluated on the *deformed skin* throughout the width.
    // Slack adds radial clearance; no mesh penetrates the skin by intent.
    let width = applied.width_m;
    let half = width * 0.5;
    let rounding = (THICKNESS * 0.48).min(half * 0.2);
    let extra = (1. - applied.tightness * 25.).clamp(0., 1.) * 0.0015;
    for j in 0..PROFILE {
        let (r, y) = if (10..10 + SIDE_ROWS).contains(&j) {
            let t = (j - 9) as f32 / (SIDE_ROWS + 1) as f32;
            (
                THICKNESS,
                (-half + rounding) * (1. - t) + (half - rounding) * t,
            )
        } else if j >= 20 + SIDE_ROWS {
            let t = (j - (19 + SIDE_ROWS)) as f32 / (SIDE_ROWS + 1) as f32;
            (0., (half - rounding) * (1. - t) + (-half + rounding) * t)
        } else {
            let k = if j < 10 { j } else { j - SIDE_ROWS };
            let corner = k / 5;
            let u = (k % 5) as f32 / 4.;
            let a = (-std::f32::consts::PI + corner as f32 * TAU / 4.) + u * TAU / 4.;
            let (center_r, center_y) = match corner {
                0 => (rounding, -half + rounding),
                1 => (THICKNESS - rounding, -half + rounding),
                2 => (THICKNESS - rounding, half - rounding),
                _ => (rounding, half - rounding),
            };
            (center_r + rounding * a.cos(), center_y + rounding * a.sin())
        };
        let shell = CLEARANCE + extra + r;
        let t = applied.position + y / calf.length_m;
        for s in 0..SIDES {
            ring_frame.positions[j * SIDES + s] = calf.point(offset, t, s, shell);
        }
    }
    ring_frame.time_s = elapsed_s;
    normals(ring_frame, PROFILE, true);
}
pub struct ElasticBandLab {
    pub params: BandParams,
    pub renderer: OffscreenRenderer,
    calf: Calf,
    solver: BandSolver,
    skin: BoundSurface,
    ring: BoundSurface,
    skin_frame: SurfaceFrame,
    ring_frame: SurfaceFrame,
    palette_lit: Vec<VertexMaterial>,
    palette_heat: Vec<VertexMaterial>,
    elapsed_s: f64,
    applied: BandParams,
}
impl ElasticBandLab {
    pub fn new(w: u32, h: u32) -> RenderResult<Self> {
        if !(64..=2160).contains(&w) || !(64..=2160).contains(&h) {
            return Err("dimensions: 64..2160".into());
        }
        let calf = Calf::load()?;
        let solver = BandSolver::new(calf.length_m, |t| calf.effective_radius(t))?;
        let renderer = OffscreenRenderer::new(w, h)?;
        let sk = topology(ROWS, false, LEG_ID);
        let ri = topology(PROFILE, true, BAND_ID);
        let palette_lit = vec![skin_color(0., 0., false); sk.vertex_count as usize];
        let palette_heat = vec![skin_color(0., 0., true); sk.vertex_count as usize];
        let skin = renderer.bind_materials(&sk, &palette_lit)?;
        let rubber = (0..ri.vertex_count as usize)
            .map(|i| {
                let j = i / SIDES;
                let bound = j < 10 || (10 + SIDE_ROWS..20 + SIDE_ROWS).contains(&j);
                // Folded textile edge catches light and reads as a finished seam.
                let rim = if bound { 0.024 } else { 0.0 };
                VertexMaterial::new([0.055 + rim, 0.087 + rim, 0.103 + rim], 0.64, 0., false)
                    .as_fabric()
                    .with_contact_lab_look()
            })
            .collect::<Vec<_>>();
        let ring = renderer.bind_materials(&ri, &rubber)?;
        let params = BandParams::default();
        let mut result = Self {
            params,
            renderer,
            calf,
            solver,
            skin,
            ring,
            skin_frame: frame(&sk),
            ring_frame: frame(&ri),
            palette_lit,
            palette_heat,
            elapsed_s: 0.,
            applied: params,
        };
        result.refresh();
        result
            .renderer
            .init_material_reference(&result.skin, &result.skin_frame)?;
        result
            .renderer
            .init_material_reference(&result.ring, &result.ring_frame)?;
        Ok(result)
    }
    pub fn step(&mut self, dt: f32) -> RenderResult<()> {
        self.solver.step(self.params, dt)?;
        self.applied = self.params;
        self.elapsed_s += dt as f64;
        self.refresh();
        Ok(())
    }
    pub fn radial_offset_m(&self, t: f32) -> f32 {
        self.solver.radial_offset_m(t)
    }
    pub fn rest_radius_m(&self, t: f32) -> f32 {
        self.solver.rest_radius_m(t)
    }
    pub fn reset(&mut self) -> RenderResult<()> {
        self.solver.step(self.params, 0.)?;
        self.solver.reset();
        self.applied = self.params;
        self.elapsed_s = 0.;
        self.refresh();
        Ok(())
    }
    fn refresh(&mut self) {
        update_skin(
            &self.calf,
            &self.solver,
            self.elapsed_s,
            &mut self.skin_frame,
            &mut self.palette_lit,
            &mut self.palette_heat,
        );
        update_ring(
            &self.calf,
            &self.solver,
            self.applied,
            self.elapsed_s,
            &mut self.ring_frame,
        );
    }
    pub fn draw(&self, yaw: f32, zoom: f32, heatmap: bool) -> RenderResult<()> {
        self.draw_with_band(yaw, zoom, heatmap, true)
    }
    /// Hides the ring visually for inspection only; contact mechanics are unchanged.
    pub fn draw_with_band(
        &self,
        yaw: f32,
        zoom: f32,
        heatmap: bool,
        show_band: bool,
    ) -> RenderResult<()> {
        if !yaw.is_finite() || !(0.25..=8.).contains(&zoom) {
            return Err("invalid view parameters".into());
        }
        self.renderer.update_materials(
            &self.skin,
            if heatmap {
                &self.palette_heat
            } else {
                &self.palette_lit
            },
        )?;
        let (s, c) = yaw.sin_cos();
        let surfaces = [
            (&self.skin, &self.skin_frame),
            (&self.ring, &self.ring_frame),
        ];
        self.renderer.draw_surfaces(
            if show_band { &surfaces } else { &surfaces[..1] },
            Camera {
                eye: [s * 1.5, 0., c * 1.5],
                target: [0., 0., 0.],
                up: [0., 1., 0.],
                vertical_span_m: 0.372 / zoom,
                near_m: 0.01,
                far_m: 3.,
            },
            Dielectric {
                skin_diffusion: !heatmap,
                ..Dielectric::default()
            },
            RenderOptions {
                channel: if heatmap {
                    MaterialChannel::BaseColor
                } else {
                    MaterialChannel::Lit
                },
                studio: StudioLight::Neutral,
                micro_normal: !heatmap,
                ..RenderOptions::default()
            },
        )
    }
    pub fn info(&self) -> Value {
        let m = self.solver.metrics();
        json!({
            "source": "Resliced CC0 neutral calf proxy fitted to LocalAsset; procedural PBR skin, not original LocalAsset skin",
            "model":"Standing calf slice; isolated local radial contact approximation",
            "adapter":self.renderer.adapter().name,
            "backend":format!("{:?}",self.renderer.adapter().backend),
            "length_m":self.calf.length_m,
            "time_s":self.elapsed_s,
            "skin_vertices":ROWS * SIDES,
            "ring_vertices":PROFILE * SIDES,
            "heatmap":"red=compression, blue/cyan=neighboring outward relief; linear visual stretch",
            "metrics":m.json()
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    #[ignore = "requires local neutral packet"]
    fn lifted_neutral_calf_is_finite_and_non_circular() {
        let calf = Calf::load().expect("prepared neutral proxy");
        assert!((0.39..0.42).contains(&calf.length_m));
        let a = calf.section(0.5, 0).1;
        let b = calf.section(0.5, SIDES / 4).1;
        assert!((a - b).abs() > 0.002);
        let solver = BandSolver::new(calf.length_m, |t| calf.effective_radius(t)).unwrap();
        let mut f = frame(&topology(ROWS, false, LEG_ID));
        for row in 0..ROWS {
            for s in 0..SIDES {
                f.positions[row * SIDES + s] =
                    calf.point(&solver, row as f32 / (ROWS - 1) as f32, s, 0.);
            }
        }
        normals(&mut f, ROWS, false);
        topology(ROWS, false, LEG_ID).validate_frame(&f).unwrap();
    }
    #[test]
    #[ignore = "requires local neutral packet"]
    fn loaded_skin_and_band_on_local_calf() {
        assert_clearance_and_reset(Calf::load().expect("prepared neutral proxy"));
    }
    #[test]
    fn loaded_skin_and_band_are_separated_and_release_returns_rest() {
        // Asset-free asymmetric tapered section for normal CI. Local packet
        // tests exercise the true resliced shape separately.
        let slices = (0..ROWS)
            .map(|row| {
                let t = row as f32 / (ROWS - 1) as f32;
                let r = 0.035 + 0.023 * (t * std::f32::consts::PI).sin();
                let radial = std::array::from_fn(|s| {
                    let d = ray(s);
                    r * (1. + 0.12 * (d.x * d.x - d.y * d.y))
                });
                Slice {
                    center: Vec2::new(0.005 * t, 0.01 * t),
                    radial,
                }
            })
            .collect();
        assert_clearance_and_reset(Calf {
            slices,
            length_m: 0.40,
        });
    }
    fn assert_clearance_and_reset(calf: Calf) {
        let mut solver = BandSolver::new(calf.length_m, |t| calf.effective_radius(t)).unwrap();
        let st = topology(ROWS, false, LEG_ID);
        let rt = topology(PROFILE, true, BAND_ID);
        let mut skin = frame(&st);
        let mut ring = frame(&rt);
        let mut lit = vec![skin_color(0., 0., false); ROWS * SIDES];
        let mut heat = lit.clone();
        let mut params = BandParams::default();
        update_skin(&calf, &solver, 0., &mut skin, &mut lit, &mut heat);
        let reference = skin.clone();
        params.tightness = 0.4;
        params.stiffness_n = 90.;
        for _ in 0..180 {
            solver.step(params, 1. / 120.).unwrap();
        }
        let m = solver.metrics();
        assert!(m.max_indentation_m > 0.001);
        update_skin(&calf, &solver, 1.5, &mut skin, &mut lit, &mut heat);
        update_ring(&calf, &solver, params, 1.5, &mut ring);
        st.validate_frame(&skin).unwrap();
        rt.validate_frame(&ring).unwrap();
        let mut min_clearance = f32::INFINITY;
        for row in 0..PROFILE {
            let t = ring.positions[row * SIDES][1] / calf.length_m + 0.5;
            let f = t * (ROWS - 1) as f32;
            let i = f.floor() as usize;
            let j = (i + 1).min(ROWS - 1);
            for s in 0..SIDES {
                let p = Vec3::from_array(skin.positions[i * SIDES + s])
                    .lerp(Vec3::from_array(skin.positions[j * SIDES + s]), f.fract());
                let gap = Vec3::from_array(ring.positions[row * SIDES + s]) - p;
                let d = ray(s);
                min_clearance = min_clearance.min(gap.dot(Vec3::new(d.x, 0., d.y)));
            }
        }
        assert!(
            min_clearance > 0.,
            "sampled radial clearance {min_clearance} m"
        );
        assert_ne!(skin.positions, reference.positions);
        assert_ne!(skin.normals, reference.normals);
        solver.reset();
        update_skin(&calf, &solver, 0., &mut skin, &mut lit, &mut heat);
        assert_eq!(skin.positions, reference.positions);
        assert_eq!(skin.normals, reference.normals);
    }
}

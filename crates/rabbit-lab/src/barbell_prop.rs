use glam::{Quat, Vec3};
use rabbit_body::BarbellSquatMetrics;
use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use rabbit_render::{BoundSurface, OffscreenRenderer, RenderResult, VertexMaterial};
use serde_json::{json, Value};

/// Rigid sporting equipment. Nominal simulated mass is independent of the
/// illustrative plates; no contact force or load distribution is inferred.
pub(crate) struct BarbellProp {
    pub mesh: BoundSurface,
    pub frame: SurfaceFrame,
    rest: SurfaceFrame,
    pub active: bool,
}
impl BarbellProp {
    pub fn new(renderer: &OffscreenRenderer) -> RenderResult<Self> {
        let mut positions = Vec::new();
        let mut normals = Vec::new();
        let mut indices = Vec::new();
        let mut mats = Vec::new();
        let steel = VertexMaterial::new([0.40, 0.44, 0.48], 0.30, 0.88, false);
        let plate = VertexMaterial::new([0.035, 0.048, 0.060], 0.58, 0.08, false);
        let rim = VertexMaterial::new([0.17, 0.21, 0.24], 0.42, 0.54, false);
        let mut cylinder = |lo: f32, hi: f32, r: f32, mat: VertexMaterial| {
            const N: usize = 48;
            let base = positions.len() as u32;
            for x in [lo, hi] {
                for i in 0..N {
                    let (s, c) = (i as f32 * std::f32::consts::TAU / N as f32).sin_cos();
                    positions.push([x, r * c, r * s]);
                    normals.push([0., c, s]);
                    mats.push(mat);
                }
            }
            for i in 0..N as u32 {
                let n = (i + 1) % N as u32;
                let j = N as u32;
                indices.extend([
                    base + i,
                    base + n,
                    base + i + j,
                    base + n,
                    base + n + j,
                    base + i + j,
                ]);
            }
            for (x, sign) in [(lo, -1.), (hi, 1.)] {
                let b = positions.len() as u32;
                positions.push([x, 0., 0.]);
                normals.push([sign, 0., 0.]);
                mats.push(mat);
                for i in 0..N {
                    let (s, c) = (i as f32 * std::f32::consts::TAU / N as f32).sin_cos();
                    positions.push([x, r * c, r * s]);
                    normals.push([sign, 0., 0.]);
                    mats.push(mat);
                }
                for i in 0..N as u32 {
                    let n = (i + 1) % N as u32;
                    if sign > 0. {
                        indices.extend([b, b + i + 1, b + n + 1]);
                    } else {
                        indices.extend([b, b + n + 1, b + i + 1]);
                    }
                }
            }
        };
        cylinder(-0.88, 0.88, rabbit_body::BARBELL_RADIUS_M as f32, steel);
        for sign in [-1., 1.] {
            let range = |a: f32, b: f32| {
                let a = a * sign;
                let b = b * sign;
                (a.min(b), a.max(b))
            };
            let (a, b) = range(0.61, 0.65);
            cylinder(a, b, 0.205, plate);
            let (a, b) = range(0.604, 0.609);
            cylinder(a, b, 0.095, rim);
            let (a, b) = range(0.651, 0.67);
            cylinder(a, b, 0.039, rim);
            let (a, b) = range(0.58, 0.86);
            cylinder(a, b, 0.019, steel);
        }
        let topology = SurfaceTopology {
            mesh_id: 0x5241424241524245,
            lod: 0,
            vertex_count: positions.len() as u32,
            indices,
        };
        let rest = SurfaceFrame {
            mesh_id: topology.mesh_id,
            time_s: 0.,
            positions,
            normals,
        };
        topology.validate_frame(&rest)?;
        let mesh = renderer.bind_materials(&topology, &mats)?;
        Ok(Self {
            mesh,
            frame: rest.clone(),
            rest,
            active: false,
        })
    }
    pub fn update(&mut self, metrics: Option<BarbellSquatMetrics>, time: f64) {
        self.active = metrics.is_some();
        let Some(m) = metrics else {
            return;
        };
        let a = Vec3::from_array(m.bar_axis_world.map(|v| v as f32)).normalize_or_zero();
        let rot = Quat::from_rotation_arc(Vec3::X, a);
        let center = Vec3::from_array(m.bar_center_m.map(|v| v as f32));
        for ((p, n), (&rp, &rn)) in self
            .frame
            .positions
            .iter_mut()
            .zip(&mut self.frame.normals)
            .zip(self.rest.positions.iter().zip(&self.rest.normals))
        {
            *p = (center + rot * Vec3::from_array(rp)).to_array();
            *n = (rot * Vec3::from_array(rn)).to_array();
        }
        self.frame.time_s = time;
    }
}
pub(crate) fn metrics_json(m: BarbellSquatMetrics) -> Value {
    json!({"phase":m.phase,"depth_fraction":m.depth_fraction,"bar_center_m":m.bar_center_m,"bar_axis_world":m.bar_axis_world,"grip_targets_m":m.grip_targets_m,"wrist_targets_m":m.wrist_targets_m,"virtual_grip_offset_m":m.virtual_grip_offset_m,"ankle_targets_m":m.ankle_targets_m,"hand_ik_residual_m":m.hand_ik_residual_m,"ankle_ik_residual_m":m.ankle_ik_residual_m,"bar_mass_kg":m.bar_mass_kg})
}

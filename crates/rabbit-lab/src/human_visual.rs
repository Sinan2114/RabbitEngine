//! Human visual adapter. Source data derived from MakeHuman bundled CC0 data, pinned in provenance.json.
//! A continuous garment and detailed face + hands are deformed by BodyRig joint poses and tissue state.
//! This is an external render envelope; BodyRig's closed-component volume constraints do not automatically apply here.
use glam::{Quat, Vec3};
use rabbit_body::{BodyPoseSource, Detail};
use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use rabbit_render::{RenderResult, VertexMaterial};
use std::io::{Cursor, Read};

const COUNT: usize = 16;
#[derive(Clone, Copy)]
struct Bone {
    a: usize,
    b: usize,
    origin: Vec3,
    axis: Vec3,
    len: f32,
}
#[derive(Clone, Copy)]
struct Transform {
    origin: Vec3,
    rot: Quat,
    scale: f32,
}
#[derive(Clone, Copy)]
struct Vertex {
    p: Vec3,
    bones: [usize; 4],
    weights: [f32; 4],
    soft: [f32; 11],
    material: VertexMaterial,
}
pub struct HumanVisual {
    pub topology: SurfaceTopology,
    pub frame: SurfaceFrame,
    pub palette: Vec<VertexMaterial>,
    pub max_transfer_m: f32,
    bones: [Bone; COUNT],
    vertices: Vec<Vertex>,
    normals: Vec<Vec3>,
    diagnostic: bool,
    neutral: Vec<VertexMaterial>,
}
fn u32r(r: &mut impl Read) -> RenderResult<u32> {
    let mut b = [0; 4];
    r.read_exact(&mut b)?;
    Ok(u32::from_le_bytes(b))
}
fn f32r(r: &mut impl Read) -> RenderResult<f32> {
    Ok(f32::from_bits(u32r(r)?))
}
fn vec3r(r: &mut impl Read) -> RenderResult<Vec3> {
    Ok(Vec3::new(f32r(r)?, f32r(r)?, f32r(r)?))
}
fn smooth(x: f32) -> f32 {
    let x = x.clamp(0., 1.);
    x * x * (3. - 2. * x)
}
fn soft_weights(p: Vec3, bones: &[Bone; COUNT], ids: [usize; 4], weights: [f32; 4]) -> [f32; 11] {
    let mut res = [0.; 11];
    let left = smooth((p.x + 0.05) / 0.10);
    for (i, w) in ids.into_iter().zip(weights) {
        let bone = bones[i];
        let u = ((p - bone.origin).dot(bone.axis) / bone.len).clamp(0., 1.);
        let bell = (4. * u * (1. - u)).sqrt();
        match i {
            0..=2 => {
                // Smooth, broad regional transfer on the neutral technical garment, not local anatomy detail.
                let pelvis = bones[0].origin.y;
                let top = bones[2].origin.y + bones[2].axis.y * bones[2].len;
                let y = (p.y - pelvis) / (top - pelvis).max(0.1);
                let chest = (-((y - 0.77) / 0.22).powi(2)).exp();
                let abdomen = (-((y - 0.43) / 0.24).powi(2)).exp();
                let hip = (-((y - 0.07) / 0.20).powi(2)).exp();
                let mut factor = w * (1. - 0.28 * (p.z.abs() / 0.18).clamp(0., 1.));
                if chest + abdomen + hip > 1. {
                    factor /= chest + abdomen + hip
                }
                res[0] += factor * chest * left;
                res[1] += factor * chest * (1. - left);
                res[2] += factor * abdomen;
                res[3] += factor * hip * left;
                res[4] += factor * hip * (1. - left);
            }
            4 => res[9] += w * bell,
            7 => res[10] += w * bell,
            10 => {
                res[5] += w * bell;
                res[3] += w * (1. - smooth(u * 3.)) * 0.6
            }
            13 => {
                res[6] += w * bell;
                res[4] += w * (1. - smooth(u * 3.)) * 0.6
            }
            11 => res[7] += w * bell,
            14 => res[8] += w * bell,
            _ => {}
        }
    }
    let sum: f32 = res.iter().sum();
    if sum > 1. {
        for x in &mut res {
            *x /= sum
        }
    }
    res
}
fn heat(m: f32) -> VertexMaterial {
    // Fixed scale: 0 m dark blue, 10 mm amber, 20 mm warm red. Never normalize each frame.
    let x = (m / 0.020).clamp(0., 1.);
    let lo = Vec3::new(0.015, 0.12, 0.36);
    let mid = Vec3::new(0.93, 0.46, 0.025);
    let hi = Vec3::new(0.8, 0.025, 0.01);
    let rgb = if x < 0.5 {
        lo.lerp(mid, 2. * x)
    } else {
        mid.lerp(hi, 2. * x - 1.)
    };
    VertexMaterial::new(rgb.to_array(), 0.74, 0., false)
}
/// Shared region material for both neutral CC0 envelope and safe visible LocalAsset.
pub(crate) fn technical_region_material(soft: &[f32; 11]) -> VertexMaterial {
    const COLORS: [[f32; 3]; 11] = [
        [0.77, 0.51, 0.19],
        [0.77, 0.51, 0.19],
        [0.24, 0.55, 0.40],
        [0.45, 0.31, 0.65],
        [0.45, 0.31, 0.65],
        [0.20, 0.41, 0.64],
        [0.20, 0.41, 0.64],
        [0.34, 0.51, 0.65],
        [0.34, 0.51, 0.65],
        [0.15, 0.60, 0.61],
        [0.15, 0.60, 0.61],
    ];
    let mut color = Vec3::ZERO;
    let mut sum = 0.;
    for (&w, c) in soft.iter().zip(COLORS) {
        color += w * Vec3::from_array(c);
        sum += w;
    }
    let neutral = Vec3::new(0.39, 0.44, 0.47);
    let tint = if sum > 1e-6 {
        neutral.lerp(color / sum, (sum * 1.65).clamp(0., 1.))
    } else {
        neutral
    };
    VertexMaterial::new(tint.to_array(), 0.94, 0., false)
}
impl HumanVisual {
    pub fn new(r: &impl BodyPoseSource, detail: Detail, diagnostic: bool) -> RenderResult<Self> {
        let bytes: &[u8] = if detail == Detail::Close {
            include_bytes!("../../../assets/human/close.mesh")
        } else {
            include_bytes!("../../../assets/human/far.mesh")
        };
        let mut f = Cursor::new(bytes);
        let mut magic = [0; 8];
        f.read_exact(&mut magic)?;
        if &magic != b"RABHUM01" {
            return Err("invalid human asset header".into());
        }
        let n = u32r(&mut f)?;
        let ni = u32r(&mut f)?;
        let nb = u32r(&mut f)?;
        if !(3..=200000).contains(&n) || ni > 2_000_000 || nb as usize != COUNT {
            return Err("invalid human asset dimensions".into());
        }
        let mut bs = Vec::new();
        for _ in 0..COUNT {
            let a = u32r(&mut f)? as usize;
            let b = u32r(&mut f)? as usize;
            let origin = vec3r(&mut f)?;
            let tip = vec3r(&mut f)?;
            let dir = tip - origin;
            let len = dir.length();
            if a >= 21 || b >= 21 || !len.is_finite() || len < 1e-5 {
                return Err("invalid binding joint".into());
            }
            bs.push(Bone {
                a,
                b,
                origin,
                axis: dir / len,
                len,
            });
        }
        let bones: [Bone; COUNT] = bs.try_into().map_err(|_| "bone count")?;
        let mut vertices = Vec::with_capacity(n as usize);
        let mut palette = Vec::with_capacity(n as usize);
        for _ in 0..n {
            let p = vec3r(&mut f)?;
            let ids = [
                u32r(&mut f)? as usize,
                u32r(&mut f)? as usize,
                u32r(&mut f)? as usize,
                u32r(&mut f)? as usize,
            ];
            let weights = [f32r(&mut f)?, f32r(&mut f)?, f32r(&mut f)?, f32r(&mut f)?];
            let base = vec3r(&mut f)?;
            let rough = f32r(&mut f)?;
            let metallic = f32r(&mut f)?;
            let skin = f32r(&mut f)? > 0.5;
            if !p.is_finite()
                || ids.iter().any(|&i| i >= COUNT)
                || weights.iter().any(|v| !(0.0..=1.0).contains(v))
                || (weights.iter().sum::<f32>() - 1.).abs() > 0.002
            {
                return Err("invalid vertex binding".into());
            }
            let mat = VertexMaterial::new(
                base.to_array(),
                if skin { rough.max(0.64) } else { rough },
                metallic,
                skin,
            );
            vertices.push(Vertex {
                p,
                bones: ids,
                weights,
                soft: soft_weights(p, &bones, ids, weights),
                material: mat,
            });
            palette.push(mat);
        }
        let mut indices = Vec::with_capacity(ni as usize);
        for _ in 0..ni {
            indices.push(u32r(&mut f)?)
        }
        if f.position() != bytes.len() as u64 {
            return Err("unexpected human asset suffix".into());
        }
        let id = if detail == Detail::Close {
            0x48554d414e00
        } else {
            0x48554d414e01
        };
        let topology = SurfaceTopology {
            mesh_id: id,
            lod: if detail == Detail::Close { 0 } else { 1 },
            vertex_count: n,
            indices,
        };
        topology.validate()?;
        let mut s = Self {
            topology,
            frame: SurfaceFrame {
                mesh_id: id,
                time_s: 0.,
                positions: vec![[0.; 3]; n as usize],
                normals: vec![[0., 1., 0.]; n as usize],
            },
            palette: palette.clone(),
            neutral: palette,
            normals: vec![Vec3::ZERO; n as usize],
            bones,
            vertices,
            diagnostic,
            max_transfer_m: 0.,
        };
        s.refresh(r)?;
        s.topology.validate_frame(&s.frame)?;
        Ok(s)
    }
    pub fn refresh(&mut self, r: &impl BodyPoseSource) -> RenderResult<()> {
        let joints = r.joints();
        let tx: [Transform; COUNT] = std::array::from_fn(|i| {
            let b = self.bones[i];
            let a = Vec3::from_array(joints[b.a]);
            let d = Vec3::from_array(joints[b.b]) - a;
            let len = d.length();
            let axis = d.try_normalize().unwrap_or(b.axis);
            Transform {
                origin: a,
                rot: Quat::from_rotation_arc(b.axis, axis),
                scale: (len / b.len).clamp(0.35, 2.4),
            }
        });
        let metrics = r.body_metrics();
        let soft: [Vec3; 11] = std::array::from_fn(|i| {
            Vec3::new(
                metrics.tissues[i].displacement_m[0] as f32,
                metrics.tissues[i].displacement_m[1] as f32,
                metrics.tissues[i].displacement_m[2] as f32,
            )
        });
        let mut mx = 0.0f32;
        for (i, v) in self.vertices.iter().enumerate() {
            let mut p = Vec3::ZERO;
            // Weighted imported skeletal skinning: each larger BodyRig segment retains radial size;
            // axial scale aligns the differing source bone length to the target joint positions.
            for (bi, w) in v.bones.into_iter().zip(v.weights) {
                if w <= 0. {
                    continue;
                }
                let b = self.bones[bi];
                let t = tx[bi];
                let local = v.p - b.origin;
                let fit = local + b.axis * local.dot(b.axis) * (t.scale - 1.);
                p += (t.origin + t.rot * fit) * w;
            }
            let mut delta = Vec3::ZERO;
            for (s, w) in soft.iter().zip(v.soft) {
                delta += *s * w
            }
            let mm = delta.length();
            mx = mx.max(mm);
            p += delta;
            self.frame.positions[i] = p.to_array();
            self.palette[i] = if self.diagnostic {
                heat(mm)
            } else {
                v.material
            };
        }
        // Area weighted geometric normals regenerated after the real deformation; no copied static normals.
        self.normals.fill(Vec3::ZERO);
        for t in self.topology.indices.chunks_exact(3) {
            let [a, b, c] = [t[0] as usize, t[1] as usize, t[2] as usize];
            let x = Vec3::from_array(self.frame.positions[a]);
            let y = Vec3::from_array(self.frame.positions[b]);
            let z = Vec3::from_array(self.frame.positions[c]);
            let n = (y - x).cross(z - x);
            if n.is_finite() {
                self.normals[a] += n;
                self.normals[b] += n;
                self.normals[c] += n
            }
        }
        for (n, v) in self.frame.normals.iter_mut().zip(&self.normals) {
            *n = v.try_normalize().unwrap_or(Vec3::Y).to_array()
        }
        self.max_transfer_m = mx;
        self.frame.time_s = metrics.time_s;
        Ok(())
    }
    /// Colour-coded broad transfer zones on the already sanitized CC0 envelope.
    /// No skin tones, original source textures, or point anatomy markings.
    pub(crate) fn region_palette(&self) -> Vec<VertexMaterial> {
        self.vertices
            .iter()
            .map(|v| technical_region_material(&v.soft))
            .collect()
    }
    /// Model transfer, not material strain. Assign each eligible vertex to its
    /// strongest transfer zone so counts do not overlap.
    pub(crate) fn region_metrics(&self, rig: &impl BodyPoseSource) -> serde_json::Value {
        let tissues = rig.body_metrics().tissues;
        let delta: [Vec3; 11] =
            std::array::from_fn(|i| Vec3::from_array(tissues[i].displacement_m.map(|x| x as f32)));
        let mut count = [0usize; 11];
        let mut max = [0f32; 11];
        let mut squares = [0f64; 11];
        for v in &self.vertices {
            let mut strongest = 0;
            let mut d = Vec3::ZERO;
            for (i, &w) in v.soft.iter().enumerate() {
                if w > v.soft[strongest] {
                    strongest = i;
                }
                d += delta[i] * w;
            }
            if v.soft[strongest] < 0.1 {
                continue;
            }
            let m = d.length();
            count[strongest] += 1;
            max[strongest] = max[strongest].max(m);
            squares[strongest] += f64::from(m * m);
        }
        serde_json::json!(rabbit_body::TISSUE_ZONES.iter().enumerate().map(|(i, zone)|
            serde_json::json!({"zone":format!("{zone:?}"),"mapped_vertices":count[i],
                "surface_transfer_max_m":max[i],
                "surface_transfer_rms_m":(squares[i]/count[i].max(1) as f64).sqrt(),
                "solver_displacement_m":tissues[i].displacement_m})
        ).collect::<Vec<_>>())
    }
    pub fn set_diagnostic(&mut self, d: bool) {
        self.diagnostic = d;
        if !d {
            self.palette.copy_from_slice(&self.neutral);
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use rabbit_body::{BodyDynamics, BodyEquipment, BodyMotion, BodyRig};
    #[test]
    fn same_external_visual_from_pure_dynamics_and_surface_facade() {
        let model = crate::model_binding::cc0_model().unwrap();
        let mut pure = BodyDynamics::with_anatomy(model.anatomy_profile().unwrap()).unwrap();
        let mut facade = model.rig(Detail::Far, BodyEquipment::Baseline).unwrap();
        let mut a = HumanVisual::new(&pure, Detail::Far, true).unwrap();
        let mut b = HumanVisual::new(&facade, Detail::Far, true).unwrap();
        pure.set_base_acceleration_m_s2([0., 0., 8.]).unwrap();
        facade.set_base_acceleration_m_s2([0., 0., 8.]).unwrap();
        for _ in 0..72 {
            pure.advance(1. / 120., BodyMotion::Stand).unwrap();
            facade.advance(1. / 120., BodyMotion::Stand).unwrap();
        }
        a.refresh(&pure).unwrap();
        b.refresh(&facade).unwrap();
        assert_eq!(a.frame.positions, b.frame.positions);
        assert_eq!(a.frame.normals, b.frame.normals);
        assert_eq!(a.frame.time_s, b.frame.time_s);
        assert!(!pure.body_metrics().envelope_volume_evaluated);
        assert!(facade.body_metrics().envelope_volume_evaluated);
    }
    #[test]
    fn imported_surface_bind_and_actual_soft_transfer() {
        let mut r = BodyRig::new(Detail::Close);
        r.set_equipment(BodyEquipment::Baseline);
        let mut h = HumanVisual::new(&r, Detail::Close, true).unwrap();
        assert!(h.topology.vertex_count > 30_000);
        let start = h.frame.positions.clone();
        for _ in 0..60 {
            r.advance(1. / 120., BodyMotion::Walk).unwrap();
        }
        h.refresh(&r).unwrap();
        h.topology.validate_frame(&h.frame).unwrap();
        assert_ne!(start, h.frame.positions);
        assert!(h.max_transfer_m > 0.00001);
    }
}

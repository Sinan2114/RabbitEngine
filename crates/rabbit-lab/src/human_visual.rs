//! Human visual adapter. Source data derived from MakeHuman bundled CC0 data, pinned in provenance.json.
//! A continuous garment and detailed face + hands are deformed by BodyRig joint poses and tissue state.
//! This is an external render envelope; BodyRig's closed-component volume constraints do not automatically apply here.
use crate::joint_corrective::{self, BindInfluence, CorrectionStats, CorrectiveBinding};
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
    corrective: Option<BindInfluence>,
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
    corrective_binding: Option<CorrectiveBinding>,
    corrective_mapped_vertices: usize,
    pose_correctives_enabled: bool,
    corrective_report: serde_json::Value,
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
        // This is the actual prepared CC0 source bind, independent of the
        // caller's current solver snapshot or chosen LOD.
        let corrective_binding =
            CorrectiveBinding::new(*crate::model_binding::cc0_model()?.source_joints_m()).ok();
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
                corrective: corrective_binding
                    .as_ref()
                    .and_then(|b| b.influence(p, ids, weights)),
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
        let corrective_mapped_vertices = vertices.iter().filter(|v| v.corrective.is_some()).count();
        let corrective_report = joint_corrective::report(
            false,
            corrective_mapped_vertices > 0,
            false,
            None,
            CorrectionStats::default(),
        );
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
            corrective_binding,
            corrective_mapped_vertices,
            pose_correctives_enabled: false,
            corrective_report,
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
        let corrective = if self.pose_correctives_enabled {
            self.corrective_binding
                .as_ref()
                .and_then(|b| b.pose(joints, &tx.map(|t| t.rot)).ok())
        } else {
            None
        };
        let mut corrective_stats = CorrectionStats::default();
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
            if let Some(c) = &corrective {
                let d = c.delta(v.corrective);
                if d != Vec3::ZERO {
                    p += d;
                    corrective_stats.record(d);
                }
            }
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
        self.corrective_report = joint_corrective::report(
            self.pose_correctives_enabled,
            self.pose_correctives_available(),
            false,
            corrective.as_ref(),
            corrective_stats,
        );
        self.max_transfer_m = mx;
        self.frame.time_s = metrics.time_s;
        Ok(())
    }
    pub fn pose_correctives_available(&self) -> bool {
        self.corrective_mapped_vertices > 0
    }
    pub fn pose_correctives_enabled(&self) -> bool {
        self.pose_correctives_enabled
    }
    pub fn set_pose_correctives_enabled(&mut self, enabled: bool) -> RenderResult<()> {
        if enabled && !self.pose_correctives_available() {
            return Err("no validated canonical neutral joint mapping".into());
        }
        self.pose_correctives_enabled = enabled;
        Ok(())
    }
    pub fn pose_correctives_info(&self) -> serde_json::Value {
        let mut info = self.corrective_report.clone();
        info["mapped_vertices"] = serde_json::json!(self.corrective_mapped_vertices);
        info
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
    /// A named, deliberately controlled positive bend on the actual neutral
    /// imported CC0 mesh. This is a geometry fixture, not a claim about a
    /// simulated gait, muscle loading or arbitrary-pose dynamics.
    struct ControlledPose<'a> {
        base: &'a BodyRig,
        joints: [[f32; 3]; rabbit_body::NUM_JOINTS],
        hinge_view: Vec3,
    }
    impl BodyPoseSource for ControlledPose<'_> {
        fn anatomy(&self) -> &rabbit_body::AnatomyProfile {
            self.base.anatomy()
        }
        fn joints(&self) -> &[[f32; 3]; rabbit_body::NUM_JOINTS] {
            &self.joints
        }
        fn body_metrics(&self) -> rabbit_body::BodyMetrics {
            self.base.body_metrics()
        }
        fn zone_kinematics(&self, z: rabbit_body::TissueZone) -> rabbit_body::ZoneKinematics {
            self.base.dynamics().zone_kinematics(z)
        }
    }
    fn controlled_pose<'a>(
        base: &'a BodyRig,
        rest: &[[f32; 3]; rabbit_body::NUM_JOINTS],
        joint: rabbit_body::Joint,
    ) -> ControlledPose<'a> {
        use rabbit_body::Joint::*;
        let (a, c, end) = match joint {
            LeftElbow => (LeftShoulder, LeftWrist, LeftHand),
            RightElbow => (RightShoulder, RightWrist, RightHand),
            LeftKnee => (LeftHip, LeftAnkle, LeftToe),
            RightKnee => (RightHip, RightAnkle, RightToe),
            _ => panic!("unsupported controlled joint"),
        };
        let pivot = Vec3::from_array(rest[joint as usize]);
        let proximal = (pivot - Vec3::from_array(rest[a as usize])).normalize();
        let d = Vec3::from_array(rest[c as usize]) - pivot;
        let old = d.normalize();
        let bend = (old - proximal * old.dot(proximal))
            .try_normalize()
            .unwrap_or(proximal.any_orthonormal_vector());
        let angle = old.dot(proximal).clamp(-1., 1.).acos();
        let wanted = (angle + 60f32.to_radians()).min(150f32.to_radians());
        let direction = (proximal * wanted.cos() + bend * wanted.sin()).normalize();
        let rotation = Quat::from_rotation_arc(old, direction);
        let mut joints = *rest;
        joints[c as usize] = (pivot + direction * d.length()).to_array();
        joints[end as usize] =
            (pivot + rotation * (Vec3::from_array(rest[end as usize]) - pivot)).to_array();
        ControlledPose {
            base,
            joints,
            hinge_view: proximal.cross(bend).normalize(),
        }
    }
    #[test]
    fn actual_cc0_motion_reports_authored_rest_weight_without_faking() {
        let model = crate::model_binding::cc0_model().unwrap();
        let rest = model.source_joints_m();
        let mut any_peak = 0f64;
        for motion in [BodyMotion::Walk, BodyMotion::Jump] {
            let mut r = model.rig(Detail::Far, BodyEquipment::Baseline).unwrap();
            let (mut peaks, mut ticks) = ([0f64; 4], [0usize; 4]);
            for tick in 1..=120 {
                r.advance(1. / 120., motion).unwrap();
                for (i, b) in rabbit_body::joint_bend_correctives(rest, r.joints())
                    .unwrap()
                    .iter()
                    .enumerate()
                {
                    if b.weight > peaks[i] {
                        peaks[i] = b.weight;
                        ticks[i] = tick;
                    }
                }
            }
            eprintln!("ACTUAL_CC0_RUNTIME_SCAN {motion:?} peaks={peaks:?} ticks={ticks:?}");
            let k = (0..4)
                .max_by(|&i, &j| peaks[i].total_cmp(&peaks[j]))
                .unwrap();
            if peaks[k] > 0. {
                let mut r = model.rig(Detail::Far, BodyEquipment::Baseline).unwrap();
                for _ in 0..ticks[k] {
                    r.advance(1. / 120., motion).unwrap();
                }
                let mut h = HumanVisual::new(&r, Detail::Far, false).unwrap();
                h.set_pose_correctives_enabled(true).unwrap();
                h.refresh(&r).unwrap();
                eprintln!(
                    "ACTUAL_CC0_RUNTIME {motion:?} strongest_joint={} tick={} info={}",
                    k,
                    ticks[k],
                    h.pose_correctives_info()
                );
                assert!(
                    h.pose_correctives_info()["max_displacement_m"]
                        .as_f64()
                        .unwrap()
                        > 0.
                );
                any_peak = any_peak.max(peaks[k]);
            }
        }
        eprintln!("ACTUAL_CC0_RUNTIME strongest measured eligible activation {any_peak}");
    }
    #[test]
    fn actual_cc0_correctives_measured_and_exact_off_restore() {
        use rabbit_body::{joint_bend_correctives, measure_edge_strain, Joint};
        use std::collections::BTreeSet;
        let model = crate::model_binding::cc0_model().unwrap();
        let rest = model.source_joints_m();
        let r = model.rig(Detail::Far, BodyEquipment::Baseline).unwrap();
        for joint in [Joint::LeftElbow, Joint::LeftKnee] {
            let fixture = controlled_pose(&r, rest, joint);
            let peak = joint_bend_correctives(rest, fixture.joints())
                .unwrap()
                .into_iter()
                .find(|b| b.joint == joint)
                .unwrap()
                .weight;
            assert!(peak > 0.1);
            let mut h = HumanVisual::new(&fixture, Detail::Far, false).unwrap();
            assert!(h.pose_correctives_available());
            let off = h.frame.clone();
            let top = h.topology.clone();
            let body_before = fixture.body_metrics();
            h.set_pose_correctives_enabled(true).unwrap();
            h.refresh(&fixture).unwrap();
            let on = h.frame.clone();
            let info = h.pose_correctives_info();
            assert!(info["max_displacement_m"].as_f64().unwrap() > 0.00005);
            assert_eq!(h.topology.indices, top.indices);
            h.topology.validate_frame(&on).unwrap();
            assert!(on
                .normals
                .iter()
                .all(|n| (Vec3::from_array(*n).length() - 1.).abs() < 1e-5));
            let moved: Vec<_> = off
                .positions
                .iter()
                .zip(&on.positions)
                .map(|(a, b)| Vec3::from_array(*a).distance(Vec3::from_array(*b)) > 1e-6)
                .collect();
            let mut edges = BTreeSet::new();
            for t in h.topology.indices.chunks_exact(3) {
                for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                    let (a, b) = (a as usize, b as usize);
                    if moved[a] || moved[b] {
                        edges.insert((a.min(b), a.max(b)));
                    }
                }
            }
            let (mut sum_off, mut sum_on, mut count) = (0f64, 0f64, 0usize);
            let (mut comp_off, mut comp_on) = (Vec::<f64>::new(), Vec::<f64>::new());
            for (a, b) in edges {
                let base = h.vertices[a].p.distance(h.vertices[b].p) as f64;
                let len = |f: &SurfaceFrame| {
                    Vec3::from_array(f.positions[a]).distance(Vec3::from_array(f.positions[b]))
                        as f64
                };
                let (Ok(x), Ok(y)) = (
                    measure_edge_strain(base, len(&off)),
                    measure_edge_strain(base, len(&on)),
                ) else {
                    continue;
                };
                sum_off += x.engineering_strain * x.engineering_strain;
                sum_on += y.engineering_strain * y.engineering_strain;
                comp_off.push(x.compression);
                comp_on.push(y.compression);
                count += 1;
            }
            assert!(count > 20);
            comp_off.sort_by(f64::total_cmp);
            comp_on.sort_by(f64::total_cmp);
            let p95 = (count as f64 * 0.95).floor() as usize;
            let off_rms = (sum_off / count as f64).sqrt();
            let on_rms = (sum_on / count as f64).sqrt();
            let (mut area_off, mut area_on, mut area_rest, mut patch_tri) =
                (0f64, 0f64, 0f64, 0usize);
            for t in top.indices.chunks_exact(3) {
                let [a, b, c] = [t[0] as usize, t[1] as usize, t[2] as usize];
                if !(moved[a] || moved[b] || moved[c]) {
                    continue;
                }
                let tri_area =
                    |x: Vec3, y: Vec3, z: Vec3| f64::from((y - x).cross(z - x).length()) * 0.5;
                let surface_area = |f: &SurfaceFrame| {
                    tri_area(
                        Vec3::from_array(f.positions[a]),
                        Vec3::from_array(f.positions[b]),
                        Vec3::from_array(f.positions[c]),
                    )
                };
                area_off += surface_area(&off);
                area_on += surface_area(&on);
                area_rest += tri_area(h.vertices[a].p, h.vertices[b].p, h.vertices[c].p);
                patch_tri += 1;
            }
            eprintln!("ACTUAL_CC0_CONTROLLED {joint:?} joint_weight={peak:.6} correction_max_m={} mapped_edges={count} edge_RMS_OFF={off_rms:.6} ON={on_rms:.6} comp_p95_OFF={:.6} ON={:.6} patch_tri={patch_tri} surface_area_ratio_OFF={:.6} ON={:.6}",
                info["max_displacement_m"],comp_off[p95],comp_on[p95],area_off/area_rest,area_on/area_rest);
            assert!(
                on_rms <= off_rms * 1.25 + 0.01,
                "corrective must not irreparably distort actual patch"
            );
            h.set_pose_correctives_enabled(false).unwrap();
            h.refresh(&fixture).unwrap();
            assert_eq!(h.frame.positions, off.positions);
            assert_eq!(h.frame.normals, off.normals);
            assert_eq!(fixture.body_metrics().step_count, body_before.step_count);
            assert_eq!(fixture.body_metrics().time_s, body_before.time_s);
        }
    }
    #[test]
    #[ignore = "requires offscreen GPU; actual neutral CC0 mesh controlled bend capture"]
    fn actual_cc0_controlled_bend_gpu_ab() {
        use rabbit_body::Joint;
        use rabbit_render::{Camera, Dielectric, OffscreenRenderer, RenderOptions};
        let model = crate::model_binding::cc0_model().unwrap();
        let r = model.rig(Detail::Close, BodyEquipment::Baseline).unwrap();
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../artifacts/skin-correctives-lab");
        std::fs::create_dir_all(&root).unwrap();
        let renderer = OffscreenRenderer::new(700, 700).unwrap();
        for (joint, name, span) in [
            (Joint::LeftElbow, "cc0-elbow", 0.36),
            (Joint::LeftKnee, "cc0-knee", 0.50),
        ] {
            let fixture = controlled_pose(&r, model.source_joints_m(), joint);
            let mut h = HumanVisual::new(&fixture, Detail::Close, false).unwrap();
            let mesh = renderer.bind_materials(&h.topology, &h.palette).unwrap();
            let target = Vec3::from_array(fixture.joints[joint as usize]);
            // View the exposed outside of the target limb; the opposite
            // hinge side may be occluded by the torso or the other limb.
            let pelvis = Vec3::from_array(fixture.joints[Joint::Pelvis as usize]);
            let outward = Vec3::X * (target.x - pelvis.x).signum();
            let hinge = fixture.hinge_view
                * if fixture.hinge_view.dot(outward) < 0. {
                    -1.
                } else {
                    1.
                };
            let axis = (outward + hinge * 0.65 + Vec3::Z * 0.35).normalize();
            let up = if axis.dot(Vec3::Y).abs() > 0.92 {
                axis.any_orthonormal_vector()
            } else {
                Vec3::Y
            };
            let camera = Camera {
                eye: (target + axis * 3.).to_array(),
                target: target.to_array(),
                up: up.to_array(),
                vertical_span_m: span,
                near_m: 0.01,
                far_m: 9.,
            };
            let mut before = None;
            for (enabled, suffix) in [(false, "off"), (true, "on"), (false, "restored")] {
                h.set_pose_correctives_enabled(enabled).unwrap();
                h.refresh(&fixture).unwrap();
                renderer
                    .draw_options(
                        &mesh,
                        &h.frame,
                        camera,
                        Dielectric::default(),
                        RenderOptions::default(),
                    )
                    .unwrap();
                let image = renderer.capture().unwrap();
                assert!(image.covered_pixels() > 1000);
                if suffix == "off" {
                    before = Some(image.rgba.clone());
                }
                if suffix == "on" {
                    let changed = image
                        .rgba
                        .chunks_exact(4)
                        .zip(before.as_ref().unwrap().chunks_exact(4))
                        .filter(|(a, b)| a != b)
                        .count();
                    eprintln!(
                        "ACTUAL_CC0_GPU {name} changed_pixels={changed} info={}",
                        h.pose_correctives_info()
                    );
                    assert!(changed > 0, "target limb must be visible in measurement");
                }
                if suffix == "restored" {
                    assert!(
                        image.rgba == before.as_ref().unwrap().as_slice(),
                        "OFF restore must match"
                    );
                }
                image
                    .save_png(root.join(format!("{name}-{suffix}.png")))
                    .unwrap();
            }
        }
    }
}

use super::{CachedTransform, Vertex};
use glam::{Mat3, Mat3A, Mat4, Quat, Vec3, Vec3A};
use rabbit_body::BarbellSquatMetrics;
use rabbit_render::RenderResult;
use serde_json::{json, Value};
use std::path::Path;
mod live;
use live::Drive;

#[derive(Clone, Debug)]
pub struct SourceJointPose {
    pub name: String,
    pub parent: Option<usize>,
    pub position_m: [f32; 3],
    pub rotation_xyzw: [f32; 4],
    pub linear_velocity_m_s: Option<[f32; 3]>,
    pub angular_velocity_rad_s: Option<[f32; 3]>,
    pub local_rotation_vector_rad: [f32; 3],
    pub drive_target_rad: [f32; 3],
    pub drive_velocity_rad_s: [f32; 3],
}
struct Joint {
    name: String,
    parent: Option<usize>,
    segment: usize,
    bind: Mat4,
    inv: Mat4,
}
struct PartMeta {
    file: String,
    mesh: String,
    vertices: usize,
    fnv: String,
}
pub(super) struct SourceRig {
    joints: Vec<Joint>,
    parts: Vec<PartMeta>,
    weighted_count: usize,
    pub poses: Vec<SourceJointPose>,
    hands: [usize; 2],
    feet: [usize; 2],
    drive: Box<Drive>,
}
#[derive(Clone)]
pub(super) struct GraspPose {
    pub transforms: [CachedTransform; 52],
    pub active_hand: [bool; 52],
    pub wrist_residual: [f32; 2],
    pub ankle_residual: [f32; 2],
    pub phalanx_length_residual: [f32; 2],
}
fn as_mat(t: CachedTransform) -> Mat4 {
    Mat4::from_cols(
        Vec3::from(t.position.x_axis).extend(0.),
        Vec3::from(t.position.y_axis).extend(0.),
        Vec3::from(t.position.z_axis).extend(0.),
        Vec3::from(t.offset).extend(1.),
    )
}
fn cached(m: Mat4) -> CachedTransform {
    let a = Mat3A::from_cols(
        Vec3A::from(m.x_axis.truncate()),
        Vec3A::from(m.y_axis.truncate()),
        Vec3A::from(m.z_axis.truncate()),
    );
    CachedTransform {
        position: a,
        offset: Vec3A::from(m.w_axis.truncate()),
        normal: a.inverse().transpose(),
    }
}
fn origin(m: Mat4) -> Vec3 {
    m.w_axis.truncate()
}
fn rotation(m: Mat4) -> Quat {
    m.to_scale_rotation_translation().1.normalize()
}
fn joint_mat(p: Vec3, q: Quat) -> Mat4 {
    Mat4::from_rotation_translation(q, p)
}
fn safe_file(base: &Path, name: &str) -> RenderResult<std::path::PathBuf> {
    if name.is_empty() || name.contains('/') || name.contains('\\') || name.contains("..") {
        return Err("invalid source rig filename".into());
    }
    Ok(base.join(name))
}
fn fnv64(data: &[u8]) -> String {
    let h = data.iter().fold(14695981039346656037u64, |h, &v| {
        (h ^ u64::from(v)).wrapping_mul(1099511628211)
    });
    format!("{h:016x}")
}
impl SourceRig {
    pub fn load(base: &Path, mf: &Value) -> RenderResult<Self> {
        let v: Value = serde_json::from_slice(&std::fs::read(base.join("squat-rig.json"))?)?;
        if v["source_sha256"] != mf["source_sha256"] || v["version"] != 1 {
            return Err("source rig identity/version mismatch".into());
        }
        let mut joints = Vec::new();
        for (i, j) in v["joints"]
            .as_array()
            .filter(|a| a.len() == 52)
            .ok_or("52 exact source joints required")?
            .iter()
            .enumerate()
        {
            let name = j["name"].as_str().ok_or("source name")?.to_owned();
            if joints.iter().any(|b: &Joint| b.name == name) {
                return Err("duplicate source bone".into());
            }
            let parent = j["parent"].as_u64().map(|x| x as usize);
            if parent.is_some_and(|p| p >= i) || (i != 0 && parent.is_none()) {
                return Err("invalid source hierarchy".into());
            }
            let segment = j["segment"]
                .as_u64()
                .filter(|&x| x < 16)
                .ok_or("source segment")? as usize;
            let a: [f32; 16] = serde_json::from_value(j["bind"].clone())?;
            let bind = Mat4::from_cols_array(&a);
            if !bind.is_finite() || (bind.determinant() - 1.).abs() > 0.002 {
                return Err("nonrigid source bind basis".into());
            }
            joints.push(Joint {
                name,
                parent,
                segment,
                bind,
                inv: bind.inverse(),
            });
        }
        let idx = |name: &str| {
            joints
                .iter()
                .position(|j| j.name == name)
                .ok_or("missing source articulation")
        };
        let hands = [idx("mixamorigLeftHand")?, idx("mixamorigRightHand")?];
        let feet = [idx("mixamorigLeftFoot")?, idx("mixamorigRightFoot")?];
        for side in ["Left", "Right"] {
            for finger in ["Pinky", "Ring", "Middle", "Index", "Thumb"] {
                for digit in 1..=3 {
                    idx(&format!("mixamorig{side}Hand{finger}{digit}"))?;
                }
            }
        }
        let mut parts = Vec::new();
        let mp = mf["parts"].as_array().ok_or("manifest parts")?;
        for (i, p) in v["parts"]
            .as_array()
            .filter(|x| x.len() == mp.len())
            .ok_or("source rig parts")?
            .iter()
            .enumerate()
        {
            if p["mesh_file"] != mp[i]["mesh_file"] || p["vertices"] != mp[i]["vertices"] {
                return Err("source rig part mismatch".into());
            }
            parts.push(PartMeta {
                file: p["file"].as_str().ok_or("source rig file")?.to_owned(),
                mesh: p["mesh_file"].as_str().ok_or("mesh file")?.to_owned(),
                vertices: p["vertices"].as_u64().ok_or("vertex count")? as usize,
                fnv: p["mesh_fnv64"]
                    .as_str()
                    .ok_or("source rig fingerprint")?
                    .to_owned(),
            });
        }
        let weighted_count = v["used_joint_count"]
            .as_u64()
            .filter(|&v| v == 52)
            .ok_or("not all source bones have positive visible weights")?
            as usize;
        let drive = Box::new(Drive::new(&joints)?);
        let poses = joints
            .iter()
            .map(|j| SourceJointPose {
                name: j.name.clone(),
                parent: j.parent,
                position_m: origin(j.bind).to_array(),
                rotation_xyzw: rotation(j.bind).to_array(),
                linear_velocity_m_s: None,
                angular_velocity_rad_s: None,
                local_rotation_vector_rad: [0.; 3],
                drive_target_rad: [0.; 3],
                drive_velocity_rad_s: [0.; 3],
            })
            .collect();
        Ok(Self {
            joints,
            drive,
            parts,
            weighted_count,
            poses,
            hands,
            feet,
        })
    }
    pub fn ids(
        &self,
        base: &Path,
        i: usize,
        mesh_file: &str,
        mesh: &[u8],
    ) -> RenderResult<Vec<[u8; 4]>> {
        let p = self.parts.get(i).ok_or("source rig part out of bounds")?;
        if p.mesh != mesh_file || p.fnv != fnv64(mesh) {
            return Err("source rig visible mesh changed".into());
        }
        let b = std::fs::read(safe_file(base, &p.file)?)?;
        if b.len() != 4 * p.vertices || b.iter().any(|&v| v >= 52) {
            return Err("invalid source rig influences".into());
        }
        Ok(b.chunks_exact(4)
            .map(|v| [v[0], v[1], v[2], v[3]])
            .collect())
    }
    pub fn validate_weights(&self, verts: &[Vertex], ids: &[[u8; 4]]) -> RenderResult<()> {
        if verts.len() != ids.len()
            || verts.iter().zip(ids).any(|(v, s)| {
                s.iter()
                    .zip(v.ids)
                    .zip(v.w)
                    .any(|((&id, c), w)| w > 0. && self.joints[id as usize].segment != c)
            })
        {
            return Err("source rig canonical influence mismatch".into());
        }
        Ok(())
    }
    pub(super) fn canonical_segment(&self, i: usize) -> Option<usize> {
        self.joints.get(i).map(|j| j.segment)
    }
    /// Independent scalar evaluation directly from actual source world pose
    /// and original inverse binds, not the cached renderer affine path.
    pub(super) fn reference_skin(
        &self,
        v: &Vertex,
        ids: [u8; 4],
        soft: &[Vec3; 11],
    ) -> (Vec3, Vec3) {
        let (mut p, mut n) = (Vec3::ZERO, Vec3::ZERO);
        for (id, w) in ids.into_iter().zip(v.w) {
            if w <= 0. {
                continue;
            }
            let i = id as usize;
            let j = &self.joints[i];
            let pose = &self.poses[i];
            let matrix = joint_mat(
                Vec3::from_array(pose.position_m),
                Quat::from_array(pose.rotation_xyzw),
            ) * j.inv;
            p += matrix.transform_point3(v.p) * w;
            n += matrix.transform_vector3(v.n) * w;
        }
        for (d, w) in soft.iter().zip(v.soft) {
            p += *d * w;
        }
        (p, n.normalize_or_zero())
    }
    pub fn count(&self) -> usize {
        self.joints.len()
    }
    pub fn weighted_count(&self) -> usize {
        self.weighted_count
    }
    fn idx(&self, name: &str) -> usize {
        self.joints
            .iter()
            .position(|j| j.name == name)
            .expect("validated Mixamo source")
    }
    fn child(&self, parent: usize) -> Option<usize> {
        self.joints.iter().position(|j| j.parent == Some(parent))
    }
    pub(super) fn grasp(
        &self,
        base: &[CachedTransform; 52],
        m: BarbellSquatMetrics,
    ) -> RenderResult<GraspPose> {
        let mut transforms = *base;
        let mut world: [Mat4; 52] =
            std::array::from_fn(|i| as_mat(transforms[i]) * self.joints[i].bind);
        let mut active_hand = [false; 52];
        let mut phalanx_length_residual = [0f32; 2];
        for (side, hand) in self.hands.into_iter().enumerate() {
            let prefix = if side == 0 {
                "mixamorigLeftHand"
            } else {
                "mixamorigRightHand"
            };
            let w = origin(world[hand]);
            let grip = Vec3::from_array(m.grip_targets_m[side].map(|v| v as f32));
            let axis = Vec3::from_array(m.bar_axis_world.map(|v| v as f32)).normalize_or_zero();
            let b = self.joints[hand].bind;
            let p = origin(b);
            let f1 = |name: &str| self.idx(&format!("{prefix}{name}1"));
            let knuckles =
                ["Pinky", "Ring", "Middle", "Index"].map(|n| origin(self.joints[f1(n)].bind));
            let mean = knuckles.into_iter().sum::<Vec3>() / 4.;
            let f0 = (mean - p).normalize();
            let l0 = (knuckles[3] - knuckles[0])
                .reject_from_normalized(f0)
                .normalize();
            let n0 = f0.cross(l0);
            let mid1 = f1("Middle");
            let mid2 = self.child(mid1).ok_or("missing middle phalanx")?;
            let volar = ((origin(self.joints[mid2].bind) - knuckles[2]).dot(n0)).signum();
            let d = grip - w;
            let rad = d.reject_from_normalized(axis);
            let len = rad.length();
            if len < 0.03 || !len.is_finite() {
                return Err("invalid wrist/grip geometry".into());
            }
            let palm_len = (mean - p).length();
            let clearance = (rabbit_body::BARBELL_RADIUS_M as f32) + 0.013;
            let ang = ((len * len + palm_len * palm_len - clearance * clearance)
                / (2. * len * palm_len))
                .clamp(-1., 1.)
                .acos()
                .clamp(0.10, 0.55);
            let f = Quat::from_axis_angle(axis, ang) * (rad / len);
            let mut l = axis;
            if (f.cross(l) * volar).dot(grip - (w + f * palm_len)) < 0. {
                l = -l;
            }
            let n = f.cross(l);
            let q = Quat::from_mat3(
                &(Mat3::from_cols(f, l, n) * Mat3::from_cols(f0, l0, n0).transpose()),
            )
            .normalize();
            // The true wrist remains on the body IK target. The physical palm
            // gets a rigid orientation derived from the source knuckle frame.
            let hworld = joint_mat(w, q * rotation(b));
            world[hand] = hworld;
            transforms[hand] = cached(hworld * self.joints[hand].inv);
            active_hand[hand] = true;
            for finger in ["Pinky", "Ring", "Middle", "Index", "Thumb"] {
                let i = f1(finger);
                let j = self.child(i).ok_or("missing proximal phalanx")?;
                let k = self.child(j).ok_or("missing middle phalanx")?;
                let bi = self.joints[i].bind;
                let bj = self.joints[j].bind;
                let bk = self.joints[k].bind;
                let pp = origin(bi);
                let vv = origin(bj) - pp;
                let vv2 = origin(bk) - origin(bj);
                let root = w + q * (pp - p);
                let hint = (q * vv).normalize();
                let wrap_sign =
                    if hint.dot(axis.cross((root - grip).reject_from_normalized(axis))) >= 0. {
                        1.
                    } else {
                        -1.
                    };
                let radius = rabbit_body::BARBELL_RADIUS_M as f32
                    + if finger == "Thumb" { 0.012 } else { 0.011 };
                let a = wrap_step(root, grip, axis, vv.length(), hint, wrap_sign, radius);
                let dir = (a - root).normalize();
                let qi = Quat::from_rotation_arc(hint, dir) * q;
                let h2 = (qi * vv2).normalize();
                let end = wrap_step(a, grip, axis, vv2.length(), h2, wrap_sign, radius);
                let qj = Quat::from_rotation_arc(h2, (end - a).normalize()) * qi;
                let tangent = axis
                    .cross((end - grip).reject_from_normalized(axis))
                    .normalize_or_zero()
                    * wrap_sign;
                let qk = if tangent.length_squared() > 0.5 {
                    Quat::from_rotation_arc((end - a).normalize(), tangent) * qj
                } else {
                    qj
                };
                for (idx, at, dq, bind) in [(i, root, qi, bi), (j, a, qj, bj), (k, end, qk, bk)] {
                    let posed = joint_mat(at, dq * rotation(bind));
                    world[idx] = posed;
                    transforms[idx] = cached(posed * self.joints[idx].inv);
                    active_hand[idx] = true;
                }
            }
        }
        for (side, &hand) in self.hands.iter().enumerate() {
            let segment = self.joints[hand].segment;
            for (i, j) in self.joints.iter().enumerate() {
                if j.segment != segment || i == hand {
                    continue;
                }
                let parent = j.parent.ok_or("missing source finger parent")?;
                let rest = (origin(j.bind) - origin(self.joints[parent].bind)).length();
                let current = (origin(world[i]) - origin(world[parent])).length();
                phalanx_length_residual[side] =
                    phalanx_length_residual[side].max((current - rest).abs());
            }
        }
        let wrist_residual = std::array::from_fn(|i| {
            (origin(world[self.hands[i]])
                - Vec3::from_array(m.wrist_targets_m[i].map(|v| v as f32)))
            .length()
        });
        let ankle_residual = std::array::from_fn(|i| {
            (origin(world[self.feet[i]]) - Vec3::from_array(m.ankle_targets_m[i].map(|v| v as f32)))
                .length()
        });
        if world.iter().any(|w| !w.is_finite()) {
            return Err("invalid posed source rig".into());
        }
        Ok(GraspPose {
            transforms,
            active_hand,
            wrist_residual,
            ankle_residual,
            phalanx_length_residual,
        })
    }
    /// Exact anatomical-chain rigid transforms used for source-weighted skin.
    /// All 52 matrix transforms derive from the actual source hierarchy and
    /// constrained 52-drive frame; the specialized grasp only replaces the
    /// hand/phalanx orientations with its hard kinematic shaft fit.
    pub fn side_weights(&self, ids: [u8; 4], w: [f32; 4]) -> ([f32; 2], [f32; 2]) {
        let mut palm = [0.; 2];
        let mut fingers = [0.; 2];
        for (j, w) in ids.into_iter().zip(w) {
            let j = j as usize;
            for (s, &h) in self.hands.iter().enumerate() {
                if j == h {
                    palm[s] += w;
                } else if self.joints[j].segment == self.joints[h].segment {
                    fingers[s] += w;
                }
            }
        }
        (palm, fingers)
    }
}
/// Fixed-length planar phalanx solve. Search directions deterministically,
/// penalizing centerline intersection of shaft + approximate finger radius.
/// This is geometric fitting, not contact/friction physics.
fn wrap_step(p: Vec3, g: Vec3, axis: Vec3, len: f32, hint: Vec3, sign: f32, radius: f32) -> Vec3 {
    let rad = (p - g).reject_from_normalized(axis);
    let tangent = axis.cross(rad).normalize_or_zero() * sign;
    let desired = (hint.reject_from_normalized(axis).normalize_or_zero() * 0.4 + tangent * 0.6)
        .normalize_or_zero();
    let mut best = (f32::INFINITY, p + hint * len);
    let base = rad.normalize_or_zero();
    if base.length_squared() < 0.5 {
        return best.1;
    }
    for i in 0..96 {
        let d = Quat::from_axis_angle(axis, i as f32 * std::f32::consts::TAU / 96.) * base;
        let e = p + d * len;
        let rr = (e - g).reject_from_normalized(axis);
        let t = (-rad.dot(d) / len).clamp(0., 1.);
        let closest = (rad + d * (len * t)).length();
        let penetration = (radius - closest).max(0.);
        let cost = (rr.length() - radius).powi(2)
            + penetration.powi(2) * 24.
            + 0.00010 * (1. - d.dot(desired))
            + 0.00005 * (1. - d.dot(tangent));
        if cost < best.0 {
            best = (cost, e);
        }
    }
    best.1
}
/// Bounded actual visible hand skin-shell projection for residual geometric
/// shaft intersections after articulated grip fitting. Moves only vertices
/// inside the shaft, at most 10mm; unlike an IK residual, the displacement is
/// explicitly measured. No friction, impulse, triangle CCD or pressure claim.
pub(super) fn project_shaft(p: Vec3, g: Vec3, axis: Vec3) -> (Vec3, f32) {
    let delta = p - g;
    if delta.dot(axis).abs() > 0.095 {
        return (p, 0.);
    }
    let r = delta.reject_from_normalized(axis);
    let radius = rabbit_body::BARBELL_RADIUS_M as f32 + 0.00015;
    let push = (radius - r.length()).clamp(0., 0.010);
    if push == 0. {
        return (p, 0.);
    }
    let direction = r.try_normalize().unwrap_or(axis.any_orthonormal_vector());
    (p + direction * push, push)
}
#[derive(Default)]
pub(super) struct ContactStats {
    pub samples: [usize; 2],
    pub contact: [usize; 2],
    pub penetration: [usize; 2],
    pub min: [Option<f32>; 2],
}
impl ContactStats {
    pub fn record(&mut self, s: usize, v: Vec3, g: Vec3, axis: Vec3) {
        if (v - g).dot(axis).abs() > 0.095 {
            return;
        }
        let clearance =
            (v - g).reject_from_normalized(axis).length() - rabbit_body::BARBELL_RADIUS_M as f32;
        self.samples[s] += 1;
        if clearance.abs() <= 0.003 {
            self.contact[s] += 1;
        }
        if clearance < -0.001 {
            self.penetration[s] += 1;
        }
        self.min[s] = Some(self.min[s].map_or(clearance, |old| old.min(clearance)));
    }
    pub fn json(&self) -> Value {
        json!({"sample_count":self.samples,"contact_within_3mm":self.contact,"penetration_over_1mm":self.penetration,"min_surface_clearance_m":self.min})
    }
}

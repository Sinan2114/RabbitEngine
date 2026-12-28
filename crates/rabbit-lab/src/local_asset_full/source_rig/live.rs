//! Source-space articulated drive + constraint projection. The 21-landmark
//! body is a higher-level target provider, never the source skinning palette.
use super::super::{CachedTransform, Transform};
use super::{as_mat, cached, joint_mat, origin, rotation, GraspPose, Joint, SourceRig};
use glam::{EulerRot, Quat, Vec3};
use rabbit_body::{
    ArticulatedDrive, ArticulatedJoint, BarbellSquatMetrics, BodyMotion, JointResponse,
};
use rabbit_render::RenderResult;
use serde_json::{json, Value};

const COUNT: usize = 52;
const SEGMENTS: [usize; 16] = [0, 2, 3, 5, 7, 8, 9, 26, 27, 28, 48, 49, 50, 44, 45, 46];
const CANONICAL: [usize; 21] = [
    0, 2, 3, 4, 5, 7, 8, 9, 21, 26, 27, 28, 40, 48, 49, 50, 51, 44, 45, 46, 47,
];
const DT: f64 = 1. / 120.;
#[derive(Clone)]
pub(in crate::local_asset_full) struct SourceFrame {
    pub palette: [CachedTransform; COUNT],
    pub grasp: Option<Box<GraspPose>>,
}
impl SourceFrame {
    pub fn anchors(&self) -> [CachedTransform; 16] {
        SEGMENTS.map(|i| self.palette[i])
    }
}
pub(super) struct Drive {
    rest: [Vec3; COUNT],
    rest_local_q: [Quat; COUNT],
    rest_local_p: [Vec3; COUNT],
    // Source bind/world and local flexion axes.
    flex: [Vec3; COUNT],
    flex_local: [Vec3; COUNT],
    delta: [Vec3; COUNT],
    state: ArticulatedDrive,
    curl: [f32; 2],
    cache: Option<Box<SourceFrame>>,
    last_time: Option<f64>,
    last_motion: Option<BodyMotion>,
    dirty: bool,
    steps: u64,
    velocity_valid: bool,
    targets: [[f64; 3]; COUNT],
    constraints: Value,
    max_finger_domain_rad: f32,
    meaningful_projection_joints: usize,
    max_geodesic_projection_rad: f32,
}
impl Drive {
    pub(super) fn new(j: &[Joint]) -> RenderResult<Self> {
        // This cache is tied to the checked Humanoit GLB. Reject any reordered
        // hierarchy instead of applying an index from another character.
        for (i, s) in [
            "Hips",
            "Spine",
            "Spine1",
            "Spine2",
            "Neck",
            "Head",
            "LeftShoulder",
            "LeftArm",
            "LeftForeArm",
            "LeftHand",
        ]
        .into_iter()
        .enumerate()
        .chain([
            (25, "RightShoulder"),
            (26, "RightArm"),
            (27, "RightForeArm"),
            (28, "RightHand"),
            (44, "RightUpLeg"),
            (45, "RightLeg"),
            (46, "RightFoot"),
            (47, "RightToeBase"),
            (48, "LeftUpLeg"),
            (49, "LeftLeg"),
            (50, "LeftFoot"),
            (51, "LeftToeBase"),
        ]) {
            if j[i].name.strip_prefix("mixamorig") != Some(s) {
                return Err("unexpected Humanoit joint order".into());
            }
        }
        let rest = std::array::from_fn(|i| origin(j[i].bind));
        let mut flex = [Vec3::ZERO; COUNT];
        for hand in [9, 28] {
            let find = |s: &str| {
                j.iter()
                    .position(|v| v.name == format!("{}{s}", j[hand].name))
                    .unwrap()
            };
            let knuckle = find("Middle1");
            let forward = (rest[knuckle] - rest[hand]).normalize();
            let across = (rest[find("Index1")] - rest[find("Pinky1")]).normalize();
            let mut inside = forward.cross(across).normalize();
            if inside.dot(rest[find("Middle2")] - rest[knuckle]) < 0. {
                inside = -inside;
            }
            for (i, axis) in flex.iter_mut().enumerate().take(hand + 16).skip(hand + 1) {
                let parent = j[i].parent.ok_or("finger parent missing")?;
                let digit = (i - hand - 1) % 3 + 1;
                if parent != if digit == 1 { hand } else { i - 1 }
                    || !j[i].name.starts_with(&j[hand].name)
                    || !j[i].name.ends_with(&digit.to_string())
                {
                    return Err("invalid source finger hierarchy".into());
                }
                let dir = if j[i].name.ends_with('3') {
                    rest[i] - rest[parent]
                } else {
                    rest[i + 1] - rest[i]
                };
                let toward = if j[i].name.contains("Thumb") {
                    inside * 0.65 - across * 0.75
                } else {
                    inside
                };
                *axis = dir
                    .cross(toward)
                    .try_normalize()
                    .ok_or("invalid finger frame")?;
            }
        }

        let rest_local_q = std::array::from_fn(|i| {
            let p = j[i]
                .parent
                .map(|p| rotation(j[p].bind))
                .unwrap_or(Quat::IDENTITY);
            (p.inverse() * rotation(j[i].bind)).normalize()
        });
        let rest_local_p = std::array::from_fn(|i| {
            j[i].parent
                .map(|p| rotation(j[p].bind).inverse() * (rest[i] - rest[p]))
                .unwrap_or(Vec3::ZERO)
        });
        let flex_local = std::array::from_fn(|i| rotation(j[i].bind).inverse() * flex[i]);
        // All 52 retain independent damped rotation-vector state. Hard
        // limb/grip constraints subsequently project the affected channels.
        // Broad numerical component bounds permit exact hinge IK; ordinary
        // finger flexion/splay is separately source-axis constrained below.
        let descriptors = j
            .iter()
            .enumerate()
            .map(|(i, j)| {
                let frequency = match i {
                    0 => 9.,
                    1..=5 => 6.5,
                    6 | 25 => 8.0,
                    7 | 8 | 26 | 27 | 44 | 45 | 48 | 49 => 12.,
                    9 | 28 | 46 | 50 => 10.,
                    47 | 51 => 12.,
                    _ => 7. + ((i % 3) as f64) * 0.7,
                };
                ArticulatedJoint {
                    parent: j.parent,
                    rest_offset_m: rest_local_p[i].to_array().map(f64::from),
                    response: JointResponse::Spring {
                        frequency_hz: frequency,
                        damping_ratio: 0.95,
                    },
                    min_rotation_rad: [-3.2; 3],
                    max_rotation_rad: [3.2; 3],
                    max_speed_rad_s: 22.,
                }
            })
            .collect();
        let state = ArticulatedDrive::new(descriptors)?;
        Ok(Self {
            rest,
            rest_local_q,
            rest_local_p,
            flex,
            flex_local,
            delta: [Vec3::ZERO; COUNT],
            state,
            curl: [0.18; 2],
            cache: None,
            last_time: None,
            last_motion: None,
            dirty: true,
            steps: 0,
            velocity_valid: false,
            targets: [[0.; 3]; COUNT],
            constraints: json!([]),
            max_finger_domain_rad: 0.,
            meaningful_projection_joints: 0,
            max_geodesic_projection_rad: 0.,
        })
    }
}
// Solve the knee or elbow on its two-link reach sphere, using the solver
// middle point as the pole. Only unreachable goals are clipped.
fn chain(base: Vec3, goal: Vec3, pole: Vec3, upper: Vec3, lower: Vec3) -> (Quat, Quat) {
    let (a, b) = (upper.length(), lower.length());
    let dir = (goal - base)
        .try_normalize()
        .unwrap_or_else(|| upper.normalize());
    let len = (goal - base)
        .length()
        .clamp((a - b).abs() + 1e-6, a + b - 1e-6);
    let along = (len * len + a * a - b * b) / (2. * len);
    let radial = (pole - base)
        .reject_from_normalized(dir)
        .try_normalize()
        .unwrap_or_else(|| dir.any_orthonormal_vector());
    let mid = along * dir + radial * (a * a - along * along).max(0.).sqrt();
    (
        Quat::from_rotation_arc(upper.normalize(), mid.normalize()),
        Quat::from_rotation_arc(lower.normalize(), (dir * len - mid).normalize()),
    )
}

#[derive(Clone, Copy)]
struct WorldPose {
    p: [Vec3; COUNT],
    q: [Quat; COUNT],
}
#[derive(Clone, Copy)]
struct Goal {
    name: &'static str,
    root: usize,
    end: usize,
    target: Vec3,
    pole: Vec3,
    planted: bool,
    manual: bool,
}
fn log(q: Quat) -> Vec3 {
    let q = q.normalize();
    (if q.w < 0. { -q } else { q }).to_scaled_axis()
}
fn exp(a: Vec3) -> Quat {
    Quat::from_scaled_axis(a).normalize()
}
fn fv(a: [f64; 3]) -> Vec3 {
    Vec3::from_array(a.map(|x| x as f32))
}
fn dv(a: Vec3) -> [f64; 3] {
    a.to_array().map(f64::from)
}
fn manual_chain(j: &[Joint], delta: &[Vec3; COUNT], root: usize) -> bool {
    let mut i = Some(root + 2);
    while let Some(k) = i {
        if delta[k].length_squared() > 1e-10 {
            return true;
        }
        i = j[k].parent;
    }
    false
}
fn finger_project(d: &Drive, i: usize, v: Vec3) -> Vec3 {
    let f = d.flex_local[i];
    if f.length_squared() < 0.5 {
        return v;
    }
    let vflex = v.dot(f);
    let sideways = v - f * vflex;
    // Engineering range for ordinary grip/editing; the specialized squat
    // shaft fit is an explicit kinematic projection and separately measured.
    let max_splay = if (i - (if i < 25 { 10 } else { 29 })).is_multiple_of(3) {
        0.35
    } else {
        0.22
    };
    f * vflex.clamp(-0.15, 1.8) + sideways.clamp_length_max(max_splay)
}
fn forward(
    j: &[Joint],
    d: &Drive,
    root: Vec3,
    local: &[Vec3; COUNT],
    over: &[Option<Quat>; COUNT],
) -> WorldPose {
    let mut p = [Vec3::ZERO; COUNT];
    let mut q = [Quat::IDENTITY; COUNT];
    p[0] = root;
    for i in 0..COUNT {
        let parent = j[i].parent;
        let pq = parent.map(|k| q[k]).unwrap_or(Quat::IDENTITY);
        if let Some(k) = parent {
            p[i] = p[k] + pq * d.rest_local_p[i];
        }
        q[i] = over[i].unwrap_or_else(|| (pq * d.rest_local_q[i] * exp(local[i])).normalize());
    }
    WorldPose { p, q }
}
fn locals_of(j: &[Joint], d: &Drive, world: &WorldPose) -> [[f64; 3]; COUNT] {
    std::array::from_fn(|i| {
        let parent = j[i].parent.map(|k| world.q[k]).unwrap_or(Quat::IDENTITY);
        dv(log(d.rest_local_q[i].inverse()
            * parent.inverse()
            * world.q[i]))
    })
}
/// Build bind-relative desired orientations with high-level canonical goals.
/// All links in the actual source tree retain their source lengths.
fn targets(
    j: &[Joint],
    d: &Drive,
    t: &[Transform; 16],
    planted: [bool; 2],
    squat: bool,
) -> ([[f64; 3]; COUNT], [Goal; 4]) {
    let r = &d.rest;
    let mut q = [Quat::IDENTITY; COUNT];
    let mut p = [Vec3::ZERO; COUNT];
    p[0] = t[0].o;
    q[0] = t[0].q;
    q[1] = t[0].q.slerp(t[1].q, 0.36);
    q[2] = t[1].q;
    q[3] = t[2].q;
    q[4] = q[3].slerp(t[3].q, 0.68);
    q[5] = t[3].q * Quat::from_rotation_x((-(t[2].q * Vec3::Y).z * 0.42).clamp(-0.19, 0.19));
    for i in 1..=5 {
        p[i] = p[i - 1] + q[i - 1] * (r[i] - r[i - 1]);
    }
    let mut goals = [Goal {
        name: "",
        root: 0,
        end: 0,
        target: Vec3::ZERO,
        pole: Vec3::ZERO,
        planted: false,
        manual: false,
    }; 4];
    for (side, (clav, arm, thigh, leg)) in [(6, 4, 48, 10), (25, 7, 44, 13)].into_iter().enumerate()
    {
        p[clav] = p[3] + q[3] * (r[clav] - r[3]);
        let upper = clav + 1;
        let v = r[upper] - r[clav];
        let desired = t[arm].o - p[clav];
        let aim = Quat::from_rotation_arc(
            v.normalize(),
            desired.try_normalize().unwrap_or(v.normalize()),
        );
        q[clav] = q[3].slerp(aim, 0.85);
        p[upper] = p[clav] + q[clav] * v;
        p[thigh] = p[0] + q[0] * (r[thigh] - r[0]);
        for (i, k, index, name) in [
            (
                upper,
                arm,
                side,
                if side == 0 {
                    "Left wrist"
                } else {
                    "Right wrist"
                },
            ),
            (
                thigh,
                leg,
                side + 2,
                if side == 0 {
                    "Left ankle"
                } else {
                    "Right ankle"
                },
            ),
        ] {
            let mut goal = t[k + 2].o;
            if i == upper && !squat {
                let delta = goal - p[thigh];
                let clearance = (1. - (delta.z / 0.28).powi(2)).max(0.)
                    * (1. - (delta.y / 0.28).powi(2)).max(0.);
                let sign = r[i].x.signum();
                goal.x += sign * clearance * (0.154 - sign * delta.x).clamp(0., 0.055);
            }
            let (a, b) = chain(p[i], goal, t[k + 1].o, r[i + 1] - r[i], r[i + 2] - r[i + 1]);
            q[i] = a;
            q[i + 1] = b;
            q[i + 2] = t[k + 2].q;
            goals[index] = Goal {
                name,
                root: i,
                end: i + 2,
                target: goal,
                pole: t[k + 1].o,
                planted: index >= 2 && planted[side],
                manual: !squat && manual_chain(j, &d.delta, i),
            };
        }
        let hand = upper + 2;
        let swing = (t[arm + 2].o.z - t[arm + 1].o.z).clamp(-0.24, 0.24);
        q[hand] *= Quat::from_rotation_x(-swing * 0.48);
        for i in hand + 1..=hand + 15 {
            let gain = if j[i].name.contains("Thumb") {
                0.47
            } else {
                [0.69, 0.92, 0.54][(i - hand - 1) % 3]
            };
            let angle = gain * (d.curl[side] + swing * 0.095).clamp(0., 1.);
            q[i] = q[j[i].parent.unwrap()] * Quat::from_axis_angle(d.flex[i], angle);
        }
        let toe = if planted[side] {
            0.
        } else {
            ((t[leg + 2].o.y - 0.09) * 1.6).clamp(0., 0.24)
        };
        q[thigh + 3] = q[thigh + 2] * Quat::from_rotation_x(-toe);
    }
    let desired_world: [Quat; COUNT] =
        std::array::from_fn(|i| (q[i] * rotation(j[i].bind)).normalize());
    let local = std::array::from_fn(|i| {
        let parent = j[i]
            .parent
            .map(|k| desired_world[k])
            .unwrap_or(Quat::IDENTITY);
        let mut relative = d.rest_local_q[i].inverse() * parent.inverse() * desired_world[i];
        if !squat {
            let a = d.delta[i] * (std::f32::consts::PI / 180.);
            relative *= Quat::from_euler(EulerRot::XYZ, a.x, a.y, a.z);
        }
        dv(finger_project(d, i, log(relative)))
    });
    (local, goals)
}
/// Project source-chain endpoint targets after angular springs, preserving
/// the current twist of the solved proximal and distal source links.
fn constrain(
    j: &[Joint],
    d: &Drive,
    t: &[Transform; 16],
    local: &[Vec3; COUNT],
    goals: &[Goal; 4],
) -> WorldPose {
    let initial = forward(j, d, t[0].o, local, &[None; COUNT]);
    let mut over = [None; COUNT];
    for g in goals.iter().filter(|g| !g.manual) {
        let i = g.root;
        let middle = i + 1;
        let end = g.end;
        let (a, b) = chain(
            initial.p[i],
            g.target,
            g.pole,
            d.rest[middle] - d.rest[i],
            d.rest[end] - d.rest[middle],
        );
        let dir1 = a * (d.rest[middle] - d.rest[i]).normalize();
        let dir2 = b * (d.rest[end] - d.rest[middle]).normalize();
        let old1 = (initial.p[middle] - initial.p[i]).normalize();
        let old2 = (initial.p[end] - initial.p[middle]).normalize();
        over[i] = Some((Quat::from_rotation_arc(old1, dir1) * initial.q[i]).normalize());
        over[middle] = Some((Quat::from_rotation_arc(old2, dir2) * initial.q[middle]).normalize());
        // Retain the driven world wrist/ankle frame. Planting additionally
        // holds the source shoe and toe orientation at the canonical support.
        over[end] = Some(initial.q[end]);
        if g.planted {
            let seg = j[end].segment;
            over[end] = Some((t[seg].q * rotation(j[end].bind)).normalize());
            if end + 1 < COUNT
                && j[end + 1].parent == Some(end)
                && d.delta[end].length_squared() < 1e-10
                && d.delta[end + 1].length_squared() < 1e-10
            {
                over[end + 1] = Some((over[end].unwrap() * d.rest_local_q[end + 1]).normalize());
            }
        }
    }
    forward(j, d, t[0].o, local, &over)
}

impl SourceRig {
    pub(in crate::local_asset_full) fn segment_pose(&self, segment: usize) -> (Vec3, Quat, f32) {
        let i = SEGMENTS[segment];
        let p = &self.poses[i];
        (
            Vec3::from_array(p.position_m),
            (Quat::from_array(p.rotation_xyzw) * rotation(self.joints[i].bind).inverse())
                .normalize(),
            1.,
        )
    }
    pub(in crate::local_asset_full) fn canonical_pose(&self) -> [[f32; 3]; 21] {
        CANONICAL.map(|i| self.poses[i].position_m)
    }
    pub(in crate::local_asset_full) fn set_offset(
        &mut self,
        i: usize,
        angles: [f32; 3],
    ) -> RenderResult<()> {
        if i >= COUNT || !angles.into_iter().all(|v| v.is_finite() && v.abs() <= 90.) {
            return Err("invalid joint offset".into());
        }
        self.drive.delta[i] = Vec3::from_array(angles);
        self.drive.dirty = true;
        Ok(())
    }
    pub(in crate::local_asset_full) fn offset(&self, i: usize) -> Option<[f32; 3]> {
        self.drive.delta.get(i).map(|p| p.to_array())
    }
    pub(in crate::local_asset_full) fn set_curl(
        &mut self,
        side: usize,
        value: f32,
    ) -> RenderResult<()> {
        if !(0.0..=1.0).contains(&value) || side > 1 {
            return Err("invalid hand curl".into());
        }
        self.drive.curl[side] = value;
        self.drive.dirty = true;
        Ok(())
    }
    pub(in crate::local_asset_full) fn curl(&self) -> [f32; 2] {
        self.drive.curl
    }
    pub(in crate::local_asset_full) fn settle_hands(&mut self) {
        self.drive.dirty = true;
    }
    pub(in crate::local_asset_full) fn reset_drive(&mut self) {
        let d = &mut self.drive;
        d.delta.fill(Vec3::ZERO);
        d.curl = [0.18; 2];
        d.cache = None;
        d.last_time = None;
        d.last_motion = None;
        d.dirty = true;
        d.velocity_valid = false;
        d.constraints = json!([]);
        d.targets = [[0.; 3]; COUNT];
        d.max_finger_domain_rad = 0.;
        d.meaningful_projection_joints = 0;
        d.max_geodesic_projection_rad = 0.;
        let _ = d.state.settle(&[[0.; 3]; COUNT]);
        for (p, j) in self.poses.iter_mut().zip(&self.joints) {
            p.position_m = origin(j.bind).to_array();
            p.rotation_xyzw = rotation(j.bind).to_array();
            p.linear_velocity_m_s = None;
            p.angular_velocity_rad_s = None;
            p.local_rotation_vector_rad = [0.; 3];
            p.drive_target_rad = [0.; 3];
            p.drive_velocity_rad_s = [0.; 3];
        }
    }
    /// The one actual fixed-clock source state; solve/capture simply reuses this
    /// cached palette. Manual edit and mode cut settle rather than adding speed.
    pub(in crate::local_asset_full) fn frame(
        &mut self,
        t: &[Transform; 16],
        planted: [bool; 2],
        motion: BodyMotion,
        m: Option<BarbellSquatMetrics>,
        time: f64,
        advance: bool,
    ) -> RenderResult<SourceFrame> {
        let cut = self.drive.dirty
            || self.drive.last_motion != Some(motion)
            || self.drive.last_time.is_none_or(|old| {
                if advance {
                    (time - old - DT).abs() > 1e-7
                } else {
                    (time - old).abs() > 1e-9
                }
            });
        if !advance && !cut {
            if let Some(c) = &self.drive.cache {
                return Ok((**c).clone());
            }
        }
        let (target, goals) = targets(&self.joints, &self.drive, t, planted, m.is_some());
        if cut || !advance {
            self.drive.state.settle(&target)?;
        }
        if advance {
            self.drive.state.advance(DT, &target)?;
        }
        let local: [Vec3; COUNT] = std::array::from_fn(|i| {
            let a = fv(self.drive.state.angles_rad()[i]);
            if m.is_none() {
                finger_project(&self.drive, i, a)
            } else {
                a
            }
        });
        let mut world = constrain(&self.joints, &self.drive, t, &local, &goals);
        let mut palette =
            std::array::from_fn(|i| cached(joint_mat(world.p[i], world.q[i]) * self.joints[i].inv));
        let grasp = if let Some(m) = m {
            let g = self.grasp(&palette, m)?;
            palette = g.transforms;
            for (i, &p) in palette.iter().enumerate() {
                let w = as_mat(p) * self.joints[i].bind;
                world.p[i] = origin(w);
                world.q[i] = rotation(w);
            }
            Some(Box::new(g))
        } else {
            None
        };
        let actual = locals_of(&self.joints, &self.drive, &world);
        let mut meaningful = 0usize;
        let mut max_projection = 0f32;
        for (a, old) in actual.iter().zip(self.drive.state.angles_rad()) {
            let distance = log(exp(fv(*a)) * exp(fv(*old)).inverse()).length();
            if distance > 1e-4 {
                meaningful += 1;
            }
            max_projection = max_projection.max(distance);
        }
        self.drive.meaningful_projection_joints = meaningful;
        self.drive.max_geodesic_projection_rad = max_projection;
        if advance {
            self.drive.state.commit_projected(&actual, DT)?;
            self.drive.steps += 1;
        } else {
            self.drive.state.settle(&actual)?;
        }
        let valid = advance && !cut && self.drive.last_time.is_some();
        let mut max_finger_domain = 0f32;
        for i in 0..COUNT {
            let p = &mut self.poses[i];
            let pos = world.p[i];
            let q = world.q[i];
            p.linear_velocity_m_s =
                valid.then(|| ((pos - Vec3::from_array(p.position_m)) / DT as f32).to_array());
            p.angular_velocity_rad_s = valid.then(|| {
                (log(q * Quat::from_array(p.rotation_xyzw).inverse()) / DT as f32).to_array()
            });
            p.position_m = pos.to_array();
            p.rotation_xyzw = q.to_array();
            p.local_rotation_vector_rad = fv(actual[i]).to_array();
            p.drive_target_rad = fv(target[i]).to_array();
            p.drive_velocity_rad_s = fv(self.drive.state.velocities_rad_s()[i]).to_array();
            max_finger_domain = max_finger_domain
                .max((fv(actual[i]) - finger_project(&self.drive, i, fv(actual[i]))).length());
        }
        self.drive.targets = target;
        self.drive.velocity_valid = valid;
        self.drive.max_finger_domain_rad = max_finger_domain;
        self.drive.constraints=json!(goals.iter().map(|g|json!({"name":g.name,"active":!g.manual,"target_m":g.target.to_array(),"actual_m":world.p[g.end].to_array(),"residual_m":world.p[g.end].distance(g.target),"manual_override":g.manual,"planted":g.planted})).collect::<Vec<_>>());
        self.drive.last_time = Some(time);
        self.drive.last_motion = Some(motion);
        self.drive.dirty = false;
        let out = SourceFrame { palette, grasp };
        if let Some(cache) = &mut self.drive.cache {
            **cache = out.clone();
        } else {
            self.drive.cache = Some(Box::new(out.clone()));
        }
        Ok(out)
    }
    pub(in crate::local_asset_full) fn max_link_error(&self) -> f32 {
        self.joints
            .iter()
            .enumerate()
            .filter_map(|(i, j)| {
                j.parent.map(|p| {
                    (Vec3::from_array(self.poses[i].position_m)
                        .distance(Vec3::from_array(self.poses[p].position_m))
                        - self.drive.rest[i].distance(self.drive.rest[p]))
                    .abs()
                })
            })
            .fold(0., f32::max)
    }
    pub(in crate::local_asset_full) fn info(&self, active: bool) -> Value {
        let d = &self.drive;
        let m = d.state.metrics();
        let max_speed = |angular: bool| {
            self.poses
                .iter()
                .filter_map(|p| {
                    if angular {
                        p.angular_velocity_rad_s
                    } else {
                        p.linear_velocity_m_s
                    }
                })
                .map(|v| Vec3::from_array(v).length())
                .fold(0., f32::max)
        };
        json!({"available":true,"active":active,"source_joint_count":COUNT,"weighted_joint_count":self.weighted_count,"canonical_target_count":21,"rotation_state_components":COUNT*3,
            "drive_step_count":d.steps,"drive_valid":active&&d.cache.is_some(),"world_velocity_valid":active&&d.velocity_valid,
            "max_link_error_m":self.max_link_error(),"max_linear_speed_m_s":if active&&d.velocity_valid{Some(max_speed(false))}else{None},
            "max_angular_speed_rad_s":if active&&d.velocity_valid{Some(max_speed(true))}else{None},
            "ik_constraints":if active{d.constraints.clone()}else{json!([])},
            "ordinary_finger_domain_violation_rad":if active{Some(d.max_finger_domain_rad)}else{None},"meaningful_hard_projection_joints":d.meaningful_projection_joints,"max_geodesic_projection_rad":d.max_geodesic_projection_rad,
            "grip_override":active&&d.cache.as_ref().is_some_and(|c|c.grasp.is_some()),
            "drive_metrics":{"substeps":m.substeps,"spring_joints":m.spring_joints,"kinematic_joints":m.kinematic_joints,
              "max_limit_violation_rad":m.max_limit_violation_rad,"max_target_error_rad":m.max_target_error_rad,"max_target_clamp_rad":m.max_target_clamp_rad,"max_speed_rad_s":m.max_speed_rad_s,"limit_projections":m.limit_projections,"max_external_projection_rad":m.max_external_projection_rad,"external_projection_joints":m.external_projection_joints},
            "model":"52 source-local damped angular joint states + hard source chain IK; 21 body high-level targets. No articulated masses/contact forces or 52 independent rigid bodies."})
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn two_link_ik_reaches_and_clamps_without_changing_lengths() {
        let a = Vec3::NEG_Y * 0.43;
        let b = Vec3::NEG_Y * 0.40;
        for goal in [Vec3::new(0.1, -0.64, 0.07), Vec3::NEG_Y * 1.25, Vec3::ZERO] {
            let (q1, q2) = chain(Vec3::ZERO, goal, Vec3::Z, a, b);
            let knee = q1 * a;
            let ankle = knee + q2 * b;
            assert!((knee.length() - a.length()).abs() < 1e-5);
            assert!((ankle.distance(knee) - b.length()).abs() < 1e-5);
            assert!((ankle.length() - goal.length().clamp(0.03, 0.83)).abs() < 1e-5);
            if goal.x > 0. {
                assert!(ankle.distance(goal) < 1e-5 && knee.z > 0.);
            }
        }
    }
}

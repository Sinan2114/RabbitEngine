//! Full-body kinematic skeleton plus independent, force-driven tissue modes.
//! The skeleton is prescribed. Tissue dynamics never silently move a joint.
mod envelope;
pub use crate::body_types::*;
pub(super) use crate::math::{add, cross, dot, mix, mul, norm, sub, unit, V};
use crate::{
    barbell_squat::{sample_fixed as sample_squat_fixed, SQUAT_CYCLE_STEPS},
    calibrated_gait::{pitch_vector, sole_diagnostic, target as calibrated_target, ReferenceCycle},
    muscle::Actuator,
    AnatomyProfile, BodyError, Detail, LocalTissueState, PoseDriver, TissueInput, TissueSolver,
    ZoneKinematics, TISSUE_FIXED_STEP_S,
};
use envelope::Envelope;
use rabbit_contracts::{SurfaceFrame, SurfaceSource, SurfaceTopology};
use std::f64::consts::{FRAC_PI_2, PI, TAU};
fn smooth(t: f64) -> f64 {
    let x = t.clamp(0., 1.);
    x * x * (3. - 2. * x)
}
fn frac(x: f64) -> f64 {
    x - x.floor()
}

#[derive(Clone, Copy)]
struct Controls {
    pelvis: V,
    feet: [V; 2],
    foot_pitch: [f64; 2],
    arm: [f64; 2],
    elbow: [f64; 2],
    lean: f64,
    contact: [bool; 2],
}
fn controls(
    m: BodyMotion,
    t: f64,
    armor: f64,
    gait: crate::GaitStyle,
    walk_phase: f64,
) -> Controls {
    let mut c = Controls {
        pelvis: [0., 0.895, 0.],
        feet: [[0.103, 0.064, 0.], [-0.103, 0.064, 0.]],
        foot_pitch: [0.; 2],
        arm: [0.02, 0.02],
        elbow: [0.16, 0.16],
        lean: 0.,
        contact: [true; 2],
    };
    match m {
        BodyMotion::Stand | BodyMotion::BarbellSquat => {}
        BodyMotion::Walk => {
            let p = walk_phase;
            c.pelvis[0] = 0.017 * (TAU * p).sin();
            // Pendular variant changes only the bob phase: highest at mid single
            // support, lowest near the middle of double support. No fitted values.
            let bob = match gait {
                crate::GaitStyle::Legacy => (TAU * 2. * p).cos(),
                crate::GaitStyle::Pendular | crate::GaitStyle::ReferenceCalibrated => {
                    -(TAU * 2. * (p - 0.05)).cos()
                }
            };
            c.pelvis[1] = 0.866 + 0.012 * bob;
            c.lean = 0.05 + 0.035 * armor;
            for k in 0..2 {
                let v = frac(p + k as f64 * 0.5);
                let stride = 0.16 - 0.045 * armor;
                let (z, y, contact) = if v < 0.6 {
                    (stride * (1. - 2. * v / 0.6), 0., true)
                } else {
                    let u = (v - 0.6) / 0.4;
                    (
                        -stride + 2. * stride * smooth(u),
                        0.105 * (PI * u).sin().powi(2),
                        false,
                    )
                };
                c.feet[k][1] += y;
                c.feet[k][2] = z;
                c.contact[k] = contact;
                c.arm[k] = -0.32 * (TAU * v).cos() * (1. - 0.45 * armor);
                c.elbow[k] = 0.22 + 0.18 * (TAU * v).sin().max(0.);
            }
        }
        BodyMotion::Jump => {
            let air = 0.42 - 0.06 * armor;
            let peak = 9.80665 * air * air / 8.;
            let takeoff = 0.30;
            let land = takeoff + air;
            if t < takeoff {
                c.pelvis[1] -= 0.12 * (PI * t / takeoff).sin().powi(2);
                c.arm = [-0.32 * (PI * t / takeoff).sin(); 2];
                c.lean = 0.20 * (PI * t / takeoff).sin();
            } else if t < land {
                let u = (t - takeoff) / air;
                let lift = 4. * peak * u * (1. - u);
                let tuck = 0.07 * (PI * u).sin().powi(2);
                c.pelvis[1] += lift;
                c.lean = 0.03 * (PI * u).sin();
                for k in 0..2 {
                    c.feet[k][1] += lift + tuck;
                    c.feet[k][2] += 0.025 * (PI * u).sin();
                    c.arm[k] = 0.55 * (PI * u).sin();
                    c.elbow[k] += 0.22 * (PI * u).sin();
                    c.contact[k] = false;
                }
            } else if t < land + 0.42 {
                let u = (t - land) / 0.42;
                let p = (PI * u).sin().powi(2);
                c.pelvis[1] -= (0.12 + 0.035 * armor) * p;
                c.lean = 0.22 * p;
                c.arm = [0.35 * p; 2];
            }
        }
    }
    c
}
fn interpolate(a: Controls, b: Controls, t: f64) -> Controls {
    if t >= 1.0 {
        return b;
    }
    Controls {
        pelvis: mix(a.pelvis, b.pelvis, t),
        feet: [mix(a.feet[0], b.feet[0], t), mix(a.feet[1], b.feet[1], t)],
        foot_pitch: std::array::from_fn(|i| a.foot_pitch[i] * (1. - t) + b.foot_pitch[i] * t),
        arm: [
            a.arm[0] * (1. - t) + b.arm[0] * t,
            a.arm[1] * (1. - t) + b.arm[1] * t,
        ],
        elbow: [
            a.elbow[0] * (1. - t) + b.elbow[0] * t,
            a.elbow[1] * (1. - t) + b.elbow[1] * t,
        ],
        lean: a.lean * (1. - t) + b.lean * t,
        contact: [a.contact[0] && b.contact[0], a.contact[1] && b.contact[1]],
    }
}
pub(crate) fn two_link(hip: V, mut ankle: V, l1: f64, l2: f64) -> (V, V) {
    let delta = sub(ankle, hip);
    let axis = unit(delta);
    let distance = norm(delta).clamp((l1 - l2).abs() + 1e-5, l1 + l2 - 1e-5);
    ankle = add(hip, mul(axis, distance));
    let forward = unit(sub([0., 0., 1.], mul(axis, axis[2])));
    let a = (l1 * l1 - l2 * l2 + distance * distance) / (2. * distance);
    let h = (l1 * l1 - a * a).max(0.).sqrt();
    (add(hip, add(mul(axis, a), mul(forward, h))), ankle)
}
fn skeleton(c: Controls, anatomy: &AnatomyProfile) -> [V; NUM_JOINTS] {
    let r = &anatomy.rest_joints_m;
    let scale = anatomy.body.scale();
    let mut j = *r;
    let (sn, cs) = c.lean.sin_cos();
    let rotate = |p: V| [p[0], cs * p[1] - sn * p[2], sn * p[1] + cs * p[2]];
    let pelvis = add(r[0], mul(sub(c.pelvis, [0., 0.895, 0.]), scale));
    j[0] = pelvis;
    for i in 1..5 {
        j[i] = add(pelvis, rotate(sub(r[i], r[0])));
    }
    for (k, side, sh, hi, arm, leg) in [(0, 1., 5, 13, 4, 10), (1, -1., 9, 17, 7, 13)] {
        let hip = add(pelvis, sub(r[hi], r[0]));
        let target_ankle = add(
            r[hi + 2],
            mul(sub(c.feet[k], [0.103 * side, 0.064, 0.]), scale),
        );
        let (knee, ankle) = two_link(
            hip,
            target_ankle,
            anatomy.segments[leg].length_m,
            anatomy.segments[leg + 1].length_m,
        );
        j[hi] = hip;
        j[hi + 1] = knee;
        j[hi + 2] = ankle;
        j[hi + 3] = add(
            ankle,
            pitch_vector(sub(r[hi + 3], r[hi + 2]), c.foot_pitch[k]),
        );
        let shoulder = add(pelvis, rotate(sub(r[sh], r[0])));
        j[sh] = shoulder;
        let a = c.arm[k] + c.lean * 0.35;
        let spread = 0.115_f64;
        let ud = [
            side * spread,
            -(1. - spread * spread).sqrt() * a.cos(),
            (1. - spread * spread).sqrt() * a.sin(),
        ];
        let l = c.elbow[k] + a;
        let ld = [
            side * 0.035,
            -(1. - 0.035_f64.powi(2)).sqrt() * l.cos(),
            (1. - 0.035_f64.powi(2)).sqrt() * l.sin(),
        ];
        j[sh + 1] = add(shoulder, mul(ud, anatomy.segments[arm].length_m));
        j[sh + 2] = add(j[sh + 1], mul(ld, anatomy.segments[arm + 1].length_m));
        j[sh + 3] = add(j[sh + 2], mul(ld, anatomy.segments[arm + 2].length_m));
    }
    j
}
const QUAD: Actuator = Actuator {
    moment_arm: -0.041,
    optimal_fiber: 0.16,
    max_force: 2800.,
    reference_radius: 0.038,
};
const CALF: Actuator = Actuator {
    moment_arm: 0.040,
    optimal_fiber: 0.14,
    max_force: 2000.,
    reference_radius: 0.028,
};
const ARM: Actuator = Actuator {
    moment_arm: 0.034,
    optimal_fiber: 0.135,
    max_force: 650.,
    reference_radius: 0.023,
};
const H: f64 = TISSUE_FIXED_STEP_S;
fn mass_center(anatomy: &AnatomyProfile, pose: &[V; NUM_JOINTS], armor_kg: f64) -> V {
    let mut p = mul(pose[Joint::Chest as usize], armor_kg);
    let mass = anatomy.body.mass_kg + armor_kg;
    for s in &anatomy.segments {
        p = add(
            p,
            mul(mix(pose[s.a as usize], pose[s.b as usize], 0.5), s.mass_kg),
        );
    }
    mul(p, 1. / mass)
}
fn support_distribution(
    com: V,
    pose: &[V; NUM_JOINTS],
    contact: [bool; 2],
    force: f64,
) -> [f64; 2] {
    match contact {
        [false, false] => [0.; 2],
        [true, false] => [force, 0.],
        [false, true] => [0., force],
        [true, true] => {
            let a = pose[Joint::LeftAnkle as usize];
            let b = pose[Joint::RightAnkle as usize];
            let line = [b[0] - a[0], 0., b[2] - a[2]];
            let from = [com[0] - a[0], 0., com[2] - a[2]];
            let u = if dot(line, line) > 1e-8 {
                (dot(from, line) / dot(line, line)).clamp(0., 1.)
            } else {
                0.5
            };
            [force * (1. - u), force * u]
        }
    }
}

pub struct BodyDynamics {
    profile: BodyProfile,
    equipment: BodyEquipment,
    support: f64,
    armor_load: f64,
    motion: BodyMotion,
    gait: crate::GaitStyle,
    reference_cycle: ReferenceCycle,
    walk_phase: f64,
    walk_frequency_hz: f64,
    current_walk_hz: f64,
    motion_t: f64,
    squat_steps: u64,
    from: Controls,
    control: Controls,
    acc: f64,
    ticks: u64,
    joints: [[f32; 3]; NUM_JOINTS],
    pose: [V; NUM_JOINTS],
    anatomy: AnatomyProfile,
    tissue: TissueSolver,
    driver: PoseDriver,
    metrics: BodyMetrics,
    root_velocity: V,
    com: V,
    com_velocity: V,
    external_accel: V,
    zone_loads: [crate::ZoneLoad; 11],
    regional_shape: [f64; 2],
}
impl Default for BodyDynamics {
    fn default() -> Self {
        Self::with_anatomy(AnatomyProfile::reference()).expect("valid reference dynamics")
    }
}
impl BodyDynamics {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn with_profile(profile: BodyProfile) -> Result<Self, BodyError> {
        profile.validate()?;
        Self::with_anatomy(AnatomyProfile::scaled(profile).map_err(|_| BodyError::AnatomyProfile)?)
    }
    pub fn with_anatomy(anatomy: AnatomyProfile) -> Result<Self, BodyError> {
        anatomy.validate().map_err(|_| BodyError::AnatomyProfile)?;
        let profile = anatomy.body;
        let control = controls(BodyMotion::Stand, 0., 0., crate::GaitStyle::default(), 0.);
        let reference_cycle = ReferenceCycle::new(
            &crate::GaitReference::embedded().map_err(|_| BodyError::GaitReference)?,
        );
        let pose = skeleton(control, &anatomy);
        let com = mass_center(&anatomy, &pose, 0.);
        let tissue = TissueSolver::with_reference_pose(&anatomy, &pose)
            .map_err(|_| BodyError::TissueDriver)?;
        let driver = PoseDriver::new(&anatomy, &pose).map_err(|_| BodyError::TissueDriver)?;
        let mut r = Self {
            profile,
            equipment: BodyEquipment::Baseline,
            support: 0.,
            armor_load: 0.,
            motion: BodyMotion::Stand,
            gait: crate::GaitStyle::default(),
            reference_cycle,
            walk_phase: 0.,
            walk_frequency_hz: crate::BASE_WALK_FREQUENCY_HZ,
            current_walk_hz: crate::BASE_WALK_FREQUENCY_HZ,
            motion_t: 0.,
            squat_steps: 0,
            from: control,
            control,
            acc: 0.,
            ticks: 0,
            joints: pose.map(|p| p.map(|x| x as f32)),
            pose,
            anatomy,
            tissue,
            driver,
            metrics: BodyMetrics::default(),
            root_velocity: [0.; 3],
            com,
            com_velocity: [0.; 3],
            external_accel: [0.; 3],
            zone_loads: [crate::ZoneLoad::None; 11],
            regional_shape: [1.; 2],
        };
        // Begin at a settled, loaded stand rather than silently switching from
        // zero-force geometry on the first presented frame. No elapsed user time.
        for _ in 0..240 {
            r.tick()?;
        }
        r.ticks = 0;
        r.motion_t = 0.;
        r.acc = 0.;
        r.tissue.reset_clock();
        r.refresh();
        Ok(r)
    }
    pub fn profile(&self) -> BodyProfile {
        self.profile
    }
    pub fn tissue_parameters(&self, zone: TissueZone) -> TissueParameters {
        self.tissue.parameters(zone)
    }
    pub fn set_tissue_parameters(
        &mut self,
        zone: TissueZone,
        p: TissueParameters,
    ) -> Result<(), BodyError> {
        p.validate()?;
        self.tissue
            .set_parameters(zone, p)
            .map_err(|_| BodyError::TissueParameters)
    }
    /// Immutable authored profile. Interactive parameter overrides are held in the solver.
    pub fn anatomy(&self) -> &AnatomyProfile {
        &self.anatomy
    }
    pub fn zone_anchor(&self, z: TissueZone) -> [f64; 3] {
        self.driver.frames()[z as usize].anchor_m
    }
    pub fn zone_kinematics(&self, z: TissueZone) -> ZoneKinematics {
        self.driver.frames()[z as usize]
    }
    pub fn local_tissue_state(&self, z: TissueZone) -> LocalTissueState {
        self.tissue.local_state(z)
    }
    pub fn set_tissue_attachments(
        &mut self,
        a: Option<crate::TissueAttachments>,
    ) -> Result<(), BodyError> {
        let mut a = a;
        if let Some(set) = &mut a {
            for (i, z) in set.zones.iter_mut().enumerate() {
                let s = match TISSUE_ZONES[i] {
                    TissueZone::LeftChest | TissueZone::RightChest => self.regional_shape[0],
                    TissueZone::LeftHip | TissueZone::RightHip => self.regional_shape[1],
                    _ => continue,
                };
                for r in &mut z.regions {
                    r.reference_length_m *= s;
                    r.axial_stiffness_n_m *= s;
                    r.shear_stiffness_n_m *= s;
                }
            }
        }
        self.tissue
            .set_tissue_attachments(a)
            .map_err(|_| BodyError::TissueParameters)?;
        self.refresh();
        Ok(())
    }
    pub fn attachment_metrics(&self, z: TissueZone) -> Option<crate::AttachmentMetrics> {
        self.tissue.attachment_metrics(z)
    }
    pub fn set_regional_tissue_shape(
        &mut self,
        chest_scale: f64,
        glute_scale: f64,
    ) -> Result<(), BodyError> {
        if !(0.94..=1.06).contains(&chest_scale) || !(0.94..=1.06).contains(&glute_scale) {
            return Err(BodyError::TissueParameters);
        }
        self.tissue
            .scale_regional_tissue(
                chest_scale / self.regional_shape[0],
                glute_scale / self.regional_shape[1],
            )
            .map_err(|_| BodyError::TissueParameters)?;
        self.regional_shape = [chest_scale, glute_scale];
        self.refresh();
        Ok(())
    }
    pub fn zone_load(&self, z: TissueZone) -> crate::ZoneLoad {
        self.zone_loads[z as usize]
    }
    /// Address a semantic region, not a skin-mesh vertex or collision manifold.
    pub fn set_zone_load(&mut self, z: TissueZone, load: crate::ZoneLoad) -> Result<(), BodyError> {
        self.zone_loads[z as usize] = load.validate().map_err(|_| BodyError::ZoneLoad)?;
        Ok(())
    }
    pub fn nearest_zone(&self, point_world: [f64; 3]) -> Result<TissueZone, BodyError> {
        if point_world.iter().any(|x| !x.is_finite() || x.abs() > 1e6) {
            return Err(BodyError::ZoneLoad);
        }
        Ok(TISSUE_ZONES
            .into_iter()
            .min_by(|&a, &b| {
                norm(sub(self.zone_anchor(a), point_world))
                    .total_cmp(&norm(sub(self.zone_anchor(b), point_world)))
            })
            .expect("tissue zones"))
    }
    pub fn set_couplings(&mut self, edges: Vec<crate::TissueCoupling>) -> Result<(), BodyError> {
        self.tissue
            .set_couplings(edges)
            .map_err(|_| BodyError::ZoneLoad)?;
        self.refresh();
        Ok(())
    }
    pub fn network_metrics(&self) -> crate::NetworkMetrics {
        self.tissue.network_metrics()
    }
    /// Projection diagnostics over all fixed substeps of the latest advance.
    pub fn projection_metrics(&self) -> crate::ProjectionMetrics {
        self.tissue.projection_metrics()
    }
    pub fn apply_base_velocity_jump(&mut self, delta_v: [f64; 3]) -> Result<(), BodyError> {
        self.tissue
            .apply_base_velocity_jump(delta_v)
            .map_err(|_| BodyError::TissueDriver)?;
        self.refresh();
        Ok(())
    }
    pub fn equipment(&self) -> BodyEquipment {
        self.equipment
    }
    pub fn gait_style(&self) -> crate::GaitStyle {
        self.gait
    }
    /// A deliberate gait change restarts the motion phase through the existing smooth transition.
    pub fn set_gait_style(&mut self, style: crate::GaitStyle) {
        if self.gait != style {
            self.gait = style;
            if self.motion == BodyMotion::Walk {
                self.from = self.control;
                self.motion_t = 0.;
                self.walk_phase = 0.;
            }
        }
    }
    /// Change cycle frequency without discontinuously jumping phase. In-place
    /// gait only: this does not set world root translation or m/s speed.
    pub fn set_walk_frequency_hz(&mut self, hz: f64) -> Result<(), BodyError> {
        if !(0.5..=1.8).contains(&hz) {
            return Err(BodyError::GaitFrequency);
        }
        self.walk_frequency_hz = hz;
        if self.motion != BodyMotion::Walk {
            self.current_walk_hz = hz;
        }
        Ok(())
    }
    pub fn walk_frequency_hz(&self) -> f64 {
        self.walk_frequency_hz
    }
    pub fn set_equipment(&mut self, equipment: BodyEquipment) {
        self.equipment = equipment;
    }
    /// External world-frame translational acceleration from a locomotion/physics service,
    /// expressed as a base driver, in addition to acceleration of the local joints.
    /// Does not move the treadmill skeleton and does not include gravity already in the rest state.
    pub fn set_base_acceleration_m_s2(&mut self, a: [f64; 3]) -> Result<(), BodyError> {
        if a.iter().any(|x| !x.is_finite()) || norm(a) > 60. {
            return Err(BodyError::BaseAcceleration);
        }
        self.external_accel = a;
        Ok(())
    }
    pub fn joint(&self, j: Joint) -> [f32; 3] {
        self.joints[j as usize]
    }
    pub fn joints(&self) -> &[[f32; 3]; NUM_JOINTS] {
        &self.joints
    }
    pub fn body_metrics(&self) -> BodyMetrics {
        self.metrics
    }
    /// Enter (or explicitly restart) the barbell ready scene without advancing
    /// simulation time. Validates the full fixed-step cycle before mutating
    /// state. This is a setup cut, not an animation of picking up the bar.
    pub fn prepare_barbell_squat(&mut self) -> Result<(), BodyError> {
        for k in 0..SQUAT_CYCLE_STEPS {
            sample_squat_fixed(&self.anatomy, k).map_err(|_| BodyError::SquatIk)?;
        }
        let sample = sample_squat_fixed(&self.anatomy, 0).map_err(|_| BodyError::SquatIk)?;
        let driver = PoseDriver::new(&self.anatomy, &sample.joints_m)
            .map_err(|_| BodyError::TissueDriver)?;
        self.motion = BodyMotion::BarbellSquat;
        self.motion_t = 0.;
        self.squat_steps = 0;
        self.walk_phase = 0.;
        self.control = controls(BodyMotion::Stand, 0., self.armor_load, self.gait, 0.);
        self.from = self.control;
        self.install_squat_pose(sample);
        self.driver = driver;
        self.root_velocity = [0.; 3];
        self.com_velocity = [0.; 3];
        self.metrics.root_acceleration_m_s2 = [0.; 3];
        self.metrics.center_of_mass_acceleration_m_s2 = [0.; 3];
        self.metrics.walk_phase = 0.;
        self.metrics.gait_virtual_sole_evaluated = false;
        self.metrics.foot_sole_clearance_m = [0.; 2];
        self.metrics.foot_support_point_m = [[0.; 3]; 2];
        let armor_kg = 16. * self.armor_load;
        let body_mass = self.profile.mass_kg + armor_kg;
        let body_com = mass_center(&self.anatomy, &self.pose, armor_kg);
        let total_mass = body_mass + sample.metrics.bar_mass_kg;
        self.com = mul(
            add(
                mul(body_com, body_mass),
                mul(sample.metrics.bar_center_m, sample.metrics.bar_mass_kg),
            ),
            1. / total_mass,
        );
        self.metrics.center_of_mass_m = self.com;
        self.metrics.support_force_n = total_mass * 9.80665;
        self.metrics.contact_load_n = support_distribution(
            self.com,
            &self.pose,
            [true, true],
            self.metrics.support_force_n,
        );
        self.refresh();
        Ok(())
    }
    fn install_squat_pose(&mut self, sample: crate::BarbellSquatSample) {
        self.pose = sample.joints_m;
        self.metrics.barbell_squat = Some(sample.metrics);
        self.control.contact = [true, true];
        self.control.foot_pitch = [0.; 2];
        self.control.lean = sample.torso_lean_rad;
        for (k, shoulder) in [5, 9].into_iter().enumerate() {
            let a = self.pose[shoulder];
            let b = self.pose[shoulder + 1];
            let c = self.pose[shoulder + 2];
            self.control.elbow[k] =
                PI - dot(unit(sub(a, b)), unit(sub(c, b))).clamp(-1., 1.).acos();
        }
    }
    pub fn advance(&mut self, dt_seconds: f64, motion: BodyMotion) -> Result<(), BodyError> {
        if !(dt_seconds > 0. && dt_seconds <= 0.25) {
            return Err(BodyError::TimeStep);
        }
        if self.motion != motion && motion == BodyMotion::BarbellSquat {
            self.prepare_barbell_squat()?;
        }
        self.tissue.begin_projection_window();
        if self.motion != motion {
            self.from = if self.motion == BodyMotion::BarbellSquat {
                // Selecting a non-barbell scene is a setup cut (not a bar
                // release animation). Start the ordinary pose transition safely.
                controls(BodyMotion::Stand, 0., self.armor_load, self.gait, 0.)
            } else {
                self.control
            };
            self.motion = motion;
            self.motion_t = 0.;
            self.squat_steps = 0;
            self.walk_phase = 0.;
        }
        self.acc += dt_seconds;
        let mut moved = false;
        while self.acc + 1e-12 >= H {
            self.acc = (self.acc - H).max(0.);
            self.tick()?;
            moved = true;
        }
        if moved {
            self.refresh();
        }
        Ok(())
    }
    fn tick(&mut self) -> Result<(), BodyError> {
        let squat = if self.motion == BodyMotion::BarbellSquat {
            let next = self.squat_steps + 1;
            let sample = sample_squat_fixed(&self.anatomy, next).map_err(|_| BodyError::SquatIk)?;
            self.squat_steps = next;
            Some(sample)
        } else {
            None
        };
        let setup_cut = self.metrics.barbell_squat.is_some() != squat.is_some();
        self.ticks += 1;
        self.motion_t += H;
        let support = match self.equipment {
            BodyEquipment::Baseline => 0.,
            BodyEquipment::Cloth => 0.17,
            BodyEquipment::Armor => 1.,
        };
        let load = if self.equipment == BodyEquipment::Armor {
            1.
        } else {
            0.
        };
        let transition = -(-H / 0.15).exp_m1();
        self.support += (support - self.support) * transition;
        self.armor_load += (load - self.armor_load) * transition;
        self.current_walk_hz += (self.walk_frequency_hz - self.current_walk_hz) * transition;
        let effective_hz = (self.current_walk_hz - 0.18 * self.armor_load).max(0.25);
        if self.motion == BodyMotion::Walk {
            self.walk_phase = (self.walk_phase + H * effective_hz).rem_euclid(1.);
        }
        self.metrics.walk_frequency_hz = effective_hz;
        self.metrics.walk_phase = self.walk_phase;
        let mut target = controls(
            self.motion,
            self.motion_t,
            self.armor_load,
            self.gait,
            self.walk_phase,
        );
        if self.motion == BodyMotion::Walk && self.gait == crate::GaitStyle::ReferenceCalibrated {
            let a = &self.anatomy;
            let r = &a.rest_joints_m;
            let scale = a.body.scale();
            let calibrated = calibrated_target(
                a,
                &self.reference_cycle,
                self.walk_phase,
                r[0][0] + target.pelvis[0] * scale,
                r[0][2] + target.pelvis[2] * scale,
            );
            target.pelvis[1] = 0.895 + (calibrated.pelvis_y - r[0][1]) / scale;
            for k in 0..2 {
                let side = if k == 0 { 1. } else { -1. };
                target.feet[k] = add(
                    [0.103 * side, 0.064, 0.],
                    mul(sub(calibrated.ankles[k], r[15 + 4 * k]), 1. / scale),
                );
                target.foot_pitch[k] = calibrated.pitch[k];
            }
        }
        let blend = if self.motion == BodyMotion::Jump {
            smooth(self.motion_t / 0.08)
        } else {
            smooth(self.motion_t / 0.22)
        };
        self.control = interpolate(self.from, target, blend);
        let old = self.pose;
        if let Some(sample) = squat {
            self.install_squat_pose(sample);
        } else {
            self.pose = skeleton(self.control, &self.anatomy);
            self.metrics.barbell_squat = None;
        }
        // Selecting a barbell setup or leaving it is an explicit scene cut,
        // not an instantaneously accelerated human pose or bar pickup. Keep
        // tissue state; reset only the frame differentiator at that cut.
        if setup_cut {
            self.driver =
                PoseDriver::new(&self.anatomy, &self.pose).map_err(|_| BodyError::TissueDriver)?;
        }
        self.metrics.gait_virtual_sole_evaluated =
            self.motion == BodyMotion::Walk && self.gait == crate::GaitStyle::ReferenceCalibrated;
        if self.metrics.gait_virtual_sole_evaluated {
            for k in 0..2 {
                let (d, p) = sole_diagnostic(
                    &self.anatomy,
                    k,
                    self.pose[15 + 4 * k],
                    self.control.foot_pitch[k],
                );
                self.metrics.foot_sole_clearance_m[k] = d;
                self.metrics.foot_support_point_m[k] = p;
            }
        } else {
            self.metrics.foot_sole_clearance_m = [0.; 2];
            self.metrics.foot_support_point_m = [[0.; 3]; 2];
        }
        let root_vel = if setup_cut {
            [0.; 3]
        } else {
            mul(sub(self.pose[0], old[0]), 1. / H)
        };
        self.metrics.root_acceleration_m_s2 = if setup_cut {
            [0.; 3]
        } else {
            mul(sub(root_vel, self.root_velocity), 1. / H)
        };
        self.root_velocity = root_vel;
        let armor_kg = 16. * self.armor_load;
        let body_com = mass_center(&self.anatomy, &self.pose, armor_kg);
        let body_mass = self.profile.mass_kg + armor_kg;
        let (com, total_mass) = if let Some(metrics) = self.metrics.barbell_squat {
            let total = body_mass + metrics.bar_mass_kg;
            (
                mul(
                    add(
                        mul(body_com, body_mass),
                        mul(metrics.bar_center_m, metrics.bar_mass_kg),
                    ),
                    1. / total,
                ),
                total,
            )
        } else {
            (body_com, body_mass)
        };
        let com_vel = if setup_cut {
            [0.; 3]
        } else {
            mul(sub(com, self.com), 1. / H)
        };
        let com_acc = if setup_cut {
            [0.; 3]
        } else {
            mul(sub(com_vel, self.com_velocity), 1. / H)
        };
        self.com = com;
        self.com_velocity = com_vel;
        let contacts = self.contacts();
        // Sum of estimated vertical ground reaction forces from a prescribed
        // COM acceleration: Fz=m(g+a_COM). No ground pull, and zero while
        // airborne. Bound numerical shocks from kinematic phase changes.
        let force = if contacts.iter().any(|&v| v) {
            total_mass * (9.80665 + com_acc[1]).clamp(0., 6. * 9.80665)
        } else {
            0.
        };
        let loads = support_distribution(com, &self.pose, contacts, force);
        self.metrics.center_of_mass_m = com;
        self.metrics.center_of_mass_acceleration_m_s2 = com_acc;
        self.metrics.support_force_n = force;
        self.metrics.contact_load_n = loads;
        for (i, (hip, shoulder)) in [
            (Joint::LeftHip, Joint::LeftShoulder),
            (Joint::RightHip, Joint::RightShoulder),
        ]
        .into_iter()
        .enumerate()
        {
            let h = hip as usize;
            let sh = shoulder as usize;
            let [a, b, c] = [self.pose[h], self.pose[h + 1], self.pose[h + 2]];
            let angle = dot(unit(sub(a, b)), unit(sub(c, b))).clamp(-1., 1.).acos();
            let flex = PI - angle;
            // Load-holding proxy: vertical force share times sagittal knee-to-foot lever arm,
            // not an estimated joint force or measured EMG.
            let load = loads[i];
            let torque = load * (b[2] - c[2]).abs();
            let req = (torque / 0.041 + 40.).min(QUAD.max_force);
            self.metrics.thighs[i] = QUAD.tick(self.metrics.thighs[i].activation, req, flex, H);
            self.metrics.calves[i] = CALF.tick(
                self.metrics.calves[i].activation,
                0.7 * load + 30.,
                FRAC_PI_2,
                H,
            );
            let [e, w, hand] = [self.pose[sh + 1], self.pose[sh + 2], self.pose[sh + 3]];
            let arm = if i == 0 { 4 } else { 7 };
            let forearm_mass = self.anatomy.segments[arm + 1].mass_kg;
            let hand_mass = self.anatomy.segments[arm + 2].mass_kg;
            let torque = 9.80665
                * (forearm_mass * (0.5 * (w[2] + e[2]) - e[2])
                    + (hand_mass + 0.6 * self.armor_load) * (0.5 * (w[2] + hand[2]) - e[2]))
                    .abs();
            let r = torque / 0.034;
            self.metrics.upper_arms[i] = ARM.tick(
                self.metrics.upper_arms[i].activation,
                r + 15.,
                self.control.elbow[i],
                H,
            );
        }
        let frames = self
            .driver
            .sample_fixed_unchecked(&self.pose, self.external_accel);
        let input = TissueInput {
            zones: frames,
            loads: self.zone_loads,
            support: self.support,
            activation: std::array::from_fn(|i| match i {
                5 | 6 => self.metrics.thighs[i - 5].activation,
                7 | 8 => self.metrics.calves[i - 7].activation,
                9 | 10 => self.metrics.upper_arms[i - 9].activation,
                _ => 0.,
            }),
            ..TissueInput::default()
        };
        self.tissue.step_fixed_unchecked(&input);
        Ok(())
    }
    fn contacts(&self) -> [bool; 2] {
        std::array::from_fn(|i| {
            let a = if i == 0 {
                Joint::LeftAnkle as usize
            } else {
                Joint::RightAnkle as usize
            };
            if self.metrics.gait_virtual_sole_evaluated {
                self.control.contact[i]
                    && self.metrics.foot_sole_clearance_m[i].abs() <= 0.0025 * self.profile.scale()
            } else {
                self.control.contact[i]
                    && self.pose[a][1]
                        <= self.anatomy.rest_joints_m[a][1] + 0.001 * self.profile.scale()
            }
        })
    }
    fn refresh(&mut self) {
        self.joints = self.pose.map(|p| p.map(|x| x as f32));
        self.metrics.time_s = self.ticks as f64 * H;
        self.metrics.step_count = self.ticks;
        self.metrics.external_acceleration_m_s2 = self.external_accel;
        self.metrics.equipment_mass_kg = 16. * self.armor_load;
        self.metrics.root_y_m = self.pose[0][1];
        self.metrics.floor_contact = self.contacts();
        self.metrics.tissues = self.tissue.metrics();
        self.metrics.tissue_energy_j = self.metrics.tissues.iter().map(|t| t.energy_j).sum();
        let n = self.tissue.network_metrics();
        self.metrics.coupling_enabled = n.coupling_enabled;
        self.metrics.coupling_energy_j = n.coupling_energy_j;
        self.metrics.coupling_force_max_n = n.coupling_force_max_n;
        self.metrics.network_internal_force_residual_n = n.internal_force_residual_n;
        self.metrics.network_energy_j = n.total_internal_energy_j;
        self.metrics.network_linear_residual_n_s = n.linear_residual_n_s;
        self.metrics.contact_active_set_converged = n.active_set_converged;
        self.metrics.contact_loads = n.contact_loads;
        self.metrics.max_tissue_displacement_m = self
            .metrics
            .tissues
            .iter()
            .map(|x| norm(x.displacement_m))
            .fold(0., f64::max);
    }
}
/// Read-only model-independent pose interface; render adapters can consume
/// either a pure BodyDynamics or the legacy BodyRig facade.
pub trait BodyPoseSource {
    fn anatomy(&self) -> &AnatomyProfile;
    fn joints(&self) -> &[[f32; 3]; NUM_JOINTS];
    fn body_metrics(&self) -> BodyMetrics;
    fn zone_kinematics(&self, z: TissueZone) -> ZoneKinematics;
}
impl BodyPoseSource for BodyDynamics {
    fn anatomy(&self) -> &AnatomyProfile {
        self.anatomy()
    }
    fn joints(&self) -> &[[f32; 3]; NUM_JOINTS] {
        self.joints()
    }
    fn body_metrics(&self) -> BodyMetrics {
        self.body_metrics()
    }
    fn zone_kinematics(&self, z: TissueZone) -> ZoneKinematics {
        self.zone_kinematics(z)
    }
}
/// Backwards-compatible surface facade. Physics never depends on mesh LOD.
/// Imported renderers can use BodyDynamics directly without allocating/mapping
/// this diagnostic envelope. No stale SurfaceSource frame API is exposed.
pub struct BodyRig {
    inner: BodyDynamics,
    mesh: Envelope,
    volume_error: f64,
}
impl Default for BodyRig {
    fn default() -> Self {
        Self::new(Detail::Close)
    }
}
impl BodyRig {
    pub fn new(detail: Detail) -> Self {
        Self::with_anatomy(detail, AnatomyProfile::reference()).expect("valid reference rig")
    }
    pub fn with_profile(detail: Detail, profile: BodyProfile) -> Result<Self, BodyError> {
        profile.validate()?;
        Self::with_anatomy(
            detail,
            AnatomyProfile::scaled(profile).map_err(|_| BodyError::AnatomyProfile)?,
        )
    }
    pub fn with_anatomy(detail: Detail, profile: AnatomyProfile) -> Result<Self, BodyError> {
        Self::build(if detail == Detail::Close { 0 } else { 1 }, profile)
    }
    pub fn new_high_detail() -> Self {
        Self::with_anatomy_high(AnatomyProfile::reference()).expect("valid reference high rig")
    }
    pub fn with_profile_high(profile: BodyProfile) -> Result<Self, BodyError> {
        profile.validate()?;
        Self::with_anatomy_high(
            AnatomyProfile::scaled(profile).map_err(|_| BodyError::AnatomyProfile)?,
        )
    }
    pub fn with_anatomy_high(profile: AnatomyProfile) -> Result<Self, BodyError> {
        Self::build(2, profile)
    }
    fn build(lod: u8, profile: AnatomyProfile) -> Result<Self, BodyError> {
        let inner = BodyDynamics::with_anatomy(profile)?;
        let mesh = Envelope::new(lod, inner.profile());
        let mut r = Self {
            inner,
            mesh,
            volume_error: 0.,
        };
        r.update_surface();
        Ok(r)
    }
    pub fn dynamics(&self) -> &BodyDynamics {
        &self.inner
    }
    /// Change the envelope resolution without resetting the body solver.
    pub fn set_surface_lod(&mut self, lod: u8) -> Result<(), BodyError> {
        if lod > 2 {
            return Err(BodyError::AnatomyProfile);
        }
        if self.mesh.topology.lod != lod {
            self.mesh = Envelope::new(lod, self.inner.profile());
            self.update_surface();
        }
        Ok(())
    }
    fn update_surface(&mut self) {
        self.volume_error = self.mesh.update(&self.inner.pose, &self.inner.metrics);
    }
    /// Enter the ready pose at the current simulation time and refresh the envelope.
    pub fn prepare_barbell_squat(&mut self) -> Result<(), BodyError> {
        self.inner.prepare_barbell_squat()?;
        self.update_surface();
        Ok(())
    }
    pub fn advance(&mut self, dt: f64, motion: BodyMotion) -> Result<(), BodyError> {
        let before = self.inner.ticks;
        let enter_squat = motion == BodyMotion::BarbellSquat && self.inner.motion != motion;
        self.inner.advance(dt, motion)?;
        if self.inner.ticks != before || enter_squat {
            self.update_surface();
        }
        Ok(())
    }
    pub fn profile(&self) -> BodyProfile {
        self.inner.profile()
    }
    pub fn anatomy(&self) -> &AnatomyProfile {
        self.inner.anatomy()
    }
    pub fn tissue_parameters(&self, z: TissueZone) -> TissueParameters {
        self.inner.tissue_parameters(z)
    }
    pub fn set_tissue_parameters(
        &mut self,
        z: TissueZone,
        p: TissueParameters,
    ) -> Result<(), BodyError> {
        self.inner.set_tissue_parameters(z, p)
    }
    pub fn equipment(&self) -> BodyEquipment {
        self.inner.equipment()
    }
    pub fn gait_style(&self) -> crate::GaitStyle {
        self.inner.gait_style()
    }
    pub fn set_gait_style(&mut self, style: crate::GaitStyle) {
        self.inner.set_gait_style(style);
    }
    pub fn walk_frequency_hz(&self) -> f64 {
        self.inner.walk_frequency_hz()
    }
    pub fn set_walk_frequency_hz(&mut self, hz: f64) -> Result<(), BodyError> {
        self.inner.set_walk_frequency_hz(hz)
    }
    pub fn set_equipment(&mut self, e: BodyEquipment) {
        self.inner.set_equipment(e);
    }
    pub fn set_base_acceleration_m_s2(&mut self, a: [f64; 3]) -> Result<(), BodyError> {
        self.inner.set_base_acceleration_m_s2(a)
    }
    pub fn set_zone_load(&mut self, z: TissueZone, load: crate::ZoneLoad) -> Result<(), BodyError> {
        self.inner.set_zone_load(z, load)
    }
    pub fn set_tissue_attachments(
        &mut self,
        a: Option<crate::TissueAttachments>,
    ) -> Result<(), BodyError> {
        self.inner.set_tissue_attachments(a)?;
        self.update_surface();
        Ok(())
    }
    pub fn attachment_metrics(&self, z: TissueZone) -> Option<crate::AttachmentMetrics> {
        self.inner.attachment_metrics(z)
    }
    pub fn set_regional_tissue_shape(
        &mut self,
        chest_scale: f64,
        glute_scale: f64,
    ) -> Result<(), BodyError> {
        self.inner
            .set_regional_tissue_shape(chest_scale, glute_scale)?;
        self.update_surface();
        Ok(())
    }
    pub fn zone_load(&self, z: TissueZone) -> crate::ZoneLoad {
        self.inner.zone_load(z)
    }
    pub fn nearest_zone(&self, p: [f64; 3]) -> Result<TissueZone, BodyError> {
        self.inner.nearest_zone(p)
    }
    pub fn set_couplings(&mut self, edges: Vec<crate::TissueCoupling>) -> Result<(), BodyError> {
        self.inner.set_couplings(edges)?;
        self.update_surface();
        Ok(())
    }
    pub fn network_metrics(&self) -> crate::NetworkMetrics {
        self.inner.network_metrics()
    }
    /// Projection diagnostics over all fixed substeps of the latest advance.
    pub fn projection_metrics(&self) -> crate::ProjectionMetrics {
        self.inner.projection_metrics()
    }
    pub fn apply_base_velocity_jump(&mut self, dv: [f64; 3]) -> Result<(), BodyError> {
        self.inner.apply_base_velocity_jump(dv)?;
        self.update_surface();
        Ok(())
    }
    pub fn joint(&self, j: Joint) -> [f32; 3] {
        self.inner.joint(j)
    }
    pub fn joints(&self) -> &[[f32; 3]; NUM_JOINTS] {
        self.inner.joints()
    }
    pub fn zone_anchor(&self, z: TissueZone) -> [f64; 3] {
        self.inner.zone_anchor(z)
    }
    pub fn zone_kinematics(&self, z: TissueZone) -> ZoneKinematics {
        self.inner.zone_kinematics(z)
    }
    pub fn local_tissue_state(&self, z: TissueZone) -> LocalTissueState {
        self.inner.local_tissue_state(z)
    }
    pub fn regions(&self) -> &[BodyRegion] {
        &self.mesh.regions
    }
    pub fn body_metrics(&self) -> BodyMetrics {
        let mut m = self.inner.body_metrics();
        m.max_envelope_volume_error = self.volume_error;
        m.envelope_volume_evaluated = true;
        m
    }
}
impl BodyPoseSource for BodyRig {
    fn anatomy(&self) -> &AnatomyProfile {
        self.anatomy()
    }
    fn joints(&self) -> &[[f32; 3]; NUM_JOINTS] {
        self.joints()
    }
    fn body_metrics(&self) -> BodyMetrics {
        self.body_metrics()
    }
    fn zone_kinematics(&self, z: TissueZone) -> ZoneKinematics {
        self.zone_kinematics(z)
    }
}
impl SurfaceSource for BodyRig {
    fn topology(&self) -> &SurfaceTopology {
        &self.mesh.topology
    }
    fn frame(&self) -> &SurfaceFrame {
        &self.mesh.frame
    }
}

//! Experimental geometry-constrained, periodic C2 locomotion with unilateral
//! vertical support. No measured curve is read by this model. The frozen gait
//! alternatives remain untouched. This is a reduced stance/COM construction,
//! not inverse dynamics, collision, active balance, or a full 3D force solution.
use crate::{
    full_body::two_link,
    math::{add, mul, norm, sub, V},
    AnatomyProfile, BodyMetrics, BodyPoseSource, GaitDiagnostics, GaitError, GaitSample, Joint,
    PoseDriver, TissueInput, TissueSolver, TissueZone, ZoneKinematics, ZoneLoad,
    EARTH_GRAVITY_M_S2, GAIT_PHASE_POINTS, NUM_JOINTS, TISSUE_FIXED_STEP_S,
};
use std::f64::consts::TAU;
const G: f64 = -EARTH_GRAVITY_M_S2[1];
const H: f64 = TISSUE_FIXED_STEP_S;
const STANCE: f64 = 0.60;
const DS: f64 = STANCE - 0.5;
const PHASE_GRID: usize = 2048;
const DERIVATIVE_PHASE_STEP: f64 = 1. / 4096.;
/// Engineering feasibility envelope, not fitted to a measured GRF curve.
/// Vertical acceleration ≤ .65g implies .35..1.65 body weights total support.
pub const C2_VERTICAL_ACCEL_LIMIT_M_S2: f64 = 0.65 * G;
const ACCEL_HEADROOM: f64 = 1.15;
fn err(s: impl Into<String>) -> GaitError {
    GaitError(s.into())
}
fn smooth5(x: f64) -> f64 {
    let t = x.clamp(0., 1.);
    t * t * t * (10. + t * (-15. + 6. * t))
}
fn phase(p: f64) -> f64 {
    p.rem_euclid(1.)
}
/// C2 stance/swing AP support path with constant belt slope through stance;
/// quintic return matches position, first and second phase derivatives.
fn belt_path(p: f64, half_stride: f64) -> f64 {
    let v = -2. * half_stride / STANCE;
    if p < STANCE {
        half_stride + v * p
    } else {
        let u = (p - STANCE) / (1. - STANCE);
        let tangent = v * (1. - STANCE);
        -half_stride + tangent * u + (2. * half_stride - tangent) * smooth5(u)
    }
}
/// Smooth, nonnegative swing height; position, slope and curvature vanish
/// at toe-off and initial contact (at u = 0 and 1).
fn swing_height(p: f64, peak: f64) -> f64 {
    if p < STANCE {
        0.
    } else {
        let u = (p - STANCE) / (1. - STANCE);
        peak * 64. * (u * (1. - u)).powi(3)
    }
}
/// Engineering rounded-foot pitch knots. Not measured ankle angles. Quintic
/// interpolation makes pitch C2 at every knot including heel-strike seam.
fn pitch(p: f64) -> f64 {
    let knots = [
        (0., 10_f64),
        (0.10, 0.),
        (0.45, 0.),
        (0.60, -15.),
        (0.80, 5.),
        (1., 10.),
    ];
    for pair in knots.windows(2) {
        let (a, x) = pair[0];
        let (b, y) = pair[1];
        if p <= b {
            let w = smooth5((p - a) / (b - a));
            return (x * (1. - w) + y * w).to_radians();
        }
    }
    10_f64.to_radians()
}
fn rot_pitch(v: V, p: f64) -> V {
    let (s, c) = p.sin_cos();
    [v[0], c * v[1] + s * v[2], c * v[2] - s * v[1]]
}
#[derive(Clone, Copy, Debug)]
struct Foot {
    center: V,
    radius_y: f64,
    radius_z: f64,
    ankle: V,
    toe: V,
    hip_offset: V,
    l1: f64,
    l2: f64,
}
impl Foot {
    fn new(a: &AnatomyProfile, k: usize) -> Result<Self, GaitError> {
        let r = &a.rest_joints_m;
        let i = 13 + 4 * k;
        let ix = 10 + 3 * k;
        let scale = a.body.height_m / 1.68;
        let ankle = r[i + 2];
        let toe = sub(r[i + 3], ankle);
        if !(0.03 * scale..=0.15 * scale).contains(&ankle[1])
            || !(0.05 * scale..=0.28 * scale).contains(&toe[2])
        {
            return Err(err(
                "C2 sole requires floor-normalized ankle and forward toe landmarks",
            ));
        }
        let heel = -0.42 * toe[2];
        let fore = toe[2];
        // Strictly convex elliptical sagittal rocker. The thickness is a
        // geometry prior; the lower point at neutral pitch is floor y=0.
        let ry = 0.035 * scale;
        Ok(Self {
            center: [0., -ankle[1] + ry, 0.5 * (heel + fore)],
            radius_y: ry,
            radius_z: 0.5 * (fore - heel),
            ankle,
            toe,
            hip_offset: sub(r[i], r[0]),
            l1: a.segments[ix].length_m,
            l2: a.segments[ix + 1].length_m,
        })
    }
    /// Exact analytic lower support point of a rotated ellipse, local to ankle.
    /// No soft-min switch, projection, ground penetration or finite impact.
    fn support(self, p: f64) -> V {
        let (s, c) = p.sin_cos();
        let sigma = (self.radius_y * c).hypot(self.radius_z * s);
        let lower = [
            0.,
            -self.radius_y.powi(2) * c / sigma,
            -self.radius_z.powi(2) * s / sigma,
        ];
        rot_pitch(add(self.center, lower), p)
    }
    fn target(self, p: f64, half_stride: f64, clearance: f64) -> FootTarget {
        let q = pitch(p);
        let support = self.support(q);
        let gap = swing_height(p, clearance);
        let z = self.ankle[2] + self.center[2] + belt_path(p, half_stride);
        let ankle = [self.ankle[0], -support[1] + gap, z - support[2]];
        FootTarget {
            ankle,
            toe: add(ankle, rot_pitch(self.toe, q)),
            support: add(ankle, support),
            gap,
            stance: p < STANCE,
        }
    }
}
#[derive(Clone, Copy, Debug)]
struct FootTarget {
    ankle: V,
    toe: V,
    support: V,
    gap: f64,
    stance: bool,
}
#[derive(Clone, Copy, Debug)]
struct Geometry {
    joints: [V; NUM_JOINTS],
    contacts: [bool; 2],
    support_points: [V; 2],
    gap: [f64; 2],
    reach_margin_m: f64,
}
#[derive(Clone, Copy, Debug)]
pub struct C2SupportSample {
    pub left_phase: f64,
    pub joints_m: [[f64; 3]; NUM_JOINTS],
    pub center_of_mass_m: V,
    pub com_velocity_m_s: V,
    pub com_acceleration_m_s2: V,
    pub root_velocity_m_s: V,
    pub root_acceleration_m_s2: V,
    pub floor_contact: [bool; 2],
    pub support_points_m: [V; 2],
    pub sole_clearance_m: [f64; 2],
    /// Required vertical total support, Newton's law for the prescribed centroid.
    /// This is not a measured force, horizontal force or joint force.
    pub support_force_n: f64,
    pub foot_force_n: [f64; 2],
    pub minimum_leg_reach_margin_m: f64,
}
#[derive(Clone)]
pub struct C2GaitPlan {
    anatomy: AnatomyProfile,
    feet: [Foot; 2],
    scale: f64,
    half_stride: f64,
    swing_clearance: f64,
    bob_amplitude: f64,
    mean_pelvis_y: f64,
    requested_hz: f64,
    frequency_hz: f64,
    phase_accel_envelope: f64,
}
impl C2GaitPlan {
    /// Build geometry-only C2 cycle, select physically feasible cadence without
    /// fitting measured curves, and reject inappropriate profile geometry.
    /// Effective cadence can be lower than requested: exposed explicitly.
    pub fn new(anatomy: AnatomyProfile, requested_hz: f64) -> Result<Self, GaitError> {
        anatomy.validate().map_err(|e| err(e.to_string()))?;
        if !(0.5..=1.8).contains(&requested_hz) {
            return Err(err("C2 requested cadence must be in [0.5,1.8] cycles/s"));
        }
        let feet = [Foot::new(&anatomy, 0)?, Foot::new(&anatomy, 1)?];
        let shortest = feet
            .iter()
            .map(|f| f.l1 + f.l2)
            .fold(f64::INFINITY, f64::min);
        let half_stride = 0.18 * shortest;
        let scale = anatomy.body.height_m / 1.68;
        let rise = shortest - (shortest * shortest - half_stride * half_stride).sqrt();
        let mut plan = Self {
            anatomy,
            feet,
            scale,
            half_stride,
            swing_clearance: 0.08 * shortest,
            bob_amplitude: 0.5 * rise,
            mean_pelvis_y: f64::INFINITY,
            requested_hz,
            frequency_hz: requested_hz,
            phase_accel_envelope: 0.,
        };
        // Choose highest safe periodic pelvis center from all stance/swing
        // target paths. This is feasibility, not curve fitting. A finite reach
        // margin keeps the two-link map off its straight-knee singularity.
        for i in 0..PHASE_GRID {
            let p = i as f64 / PHASE_GRID as f64;
            let root_x = plan.root_x(p);
            for k in 0..2 {
                let f = plan.feet[k];
                let t = plan.foot(k, p);
                let x = t.ankle[0] - root_x - f.hip_offset[0];
                let z = t.ankle[2] - plan.anatomy.rest_joints_m[0][2] - f.hip_offset[2];
                let max_len = 0.992 * (f.l1 + f.l2);
                let sq = max_len * max_len - x * x - z * z;
                if sq <= 0.01 {
                    return Err(err("C2 step path exceeds available leg reach"));
                }
                let y = t.ankle[1] + sq.sqrt() - f.hip_offset[1] - plan.bob(p);
                plan.mean_pelvis_y = plan.mean_pelvis_y.min(y);
            }
        }
        plan.mean_pelvis_y -= 0.002 * plan.scale;
        let r = plan.anatomy.rest_joints_m[0][1];
        if !(r - 0.30 * plan.scale..=r + 0.12 * plan.scale).contains(&plan.mean_pelvis_y) {
            return Err(err(
                "C2 feasible pelvis height outside bounded rest neighborhood",
            ));
        }
        // With y_COM(phase), a = y_COM'' * frequency^2. Enforce an
        // engineering vertical acceleration limit by reducing cadence (never
        // clipping computed force). Dense check + 15% headroom; check every
        // actual sample as well. This is a numerical bound, not a proof over
        // arbitrary continuous imported profiles.
        let mut peak = 0_f64;
        for i in 0..PHASE_GRID {
            let p = i as f64 / PHASE_GRID as f64;
            let (geo, _, a) = plan.phase_kinematics(p)?;
            if geo.reach_margin_m < 0.001 * plan.scale {
                return Err(err("C2 reach constraint lacks margin"));
            }
            peak = peak.max(a[1].abs());
        }
        plan.phase_accel_envelope = peak * ACCEL_HEADROOM;
        let cap = (C2_VERTICAL_ACCEL_LIMIT_M_S2 / plan.phase_accel_envelope.max(1e-9)).sqrt();
        plan.frequency_hz = requested_hz.min(cap);
        if plan.frequency_hz < 0.35 {
            return Err(err(
                "C2 path not feasible even at 0.35 cycles/s within vertical acceleration envelope",
            ));
        }
        // Re-evaluate the exact computed support on the full phase grid after
        // cadence selection. Failed feasibility is visible rather than clipped.
        for i in 0..PHASE_GRID {
            plan.sample(i as f64 / PHASE_GRID as f64)?;
        }
        Ok(plan)
    }
    pub fn anatomy(&self) -> &AnatomyProfile {
        &self.anatomy
    }
    pub fn requested_frequency_hz(&self) -> f64 {
        self.requested_hz
    }
    pub fn effective_frequency_hz(&self) -> f64 {
        self.frequency_hz
    }
    pub fn phase_accel_envelope_m(&self) -> f64 {
        self.phase_accel_envelope
    }
    pub fn stride_duration_s(&self) -> f64 {
        1. / self.frequency_hz
    }
    fn root_x(&self, p: f64) -> f64 {
        self.anatomy.rest_joints_m[0][0] + 0.012 * self.scale * (TAU * p).sin()
    }
    fn bob(&self, p: f64) -> f64 {
        -self.bob_amplitude * (2. * TAU * (p - 0.05)).cos()
    }
    fn foot(&self, k: usize, p: f64) -> FootTarget {
        self.feet[k].target(
            phase(p + 0.5 * k as f64),
            self.half_stride,
            self.swing_clearance,
        )
    }
    fn geometry(&self, p: f64) -> Result<Geometry, GaitError> {
        let p = phase(p);
        let a = &self.anatomy;
        let r = &a.rest_joints_m;
        let root = [self.root_x(p), self.mean_pelvis_y + self.bob(p), r[0][2]];
        let mut joints = r.map(|j| add(j, sub(root, r[0])));
        let t = [self.foot(0, p), self.foot(1, p)];
        let mut reach_margin = f64::INFINITY;
        for (k, side, sh, hi, arm) in [(0, 1., 5, 13, 4), (1, -1., 9, 17, 7)] {
            let f = self.feet[k];
            let hip = add(root, f.hip_offset);
            let d = norm(sub(t[k].ankle, hip));
            let margin = (f.l1 + f.l2 - d).min(d - (f.l1 - f.l2).abs());
            if !margin.is_finite() || margin < 1e-5 {
                return Err(err("C2 leg IK left feasible open reach interval"));
            }
            reach_margin = reach_margin.min(margin);
            let (knee, ankle) = two_link(hip, t[k].ankle, f.l1, f.l2);
            joints[hi] = hip;
            joints[hi + 1] = knee;
            joints[hi + 2] = ankle;
            joints[hi + 3] = t[k].toe;
            // Small complementary arm swing, pure sinusoid; lengths remain exact.
            let v = phase(p + 0.5 * k as f64);
            let upper = -0.18 * (TAU * v).cos();
            let lower = upper + 0.20 + 0.05 * (TAU * v).sin();
            let ud = [
                side * 0.115,
                -(1. - 0.115_f64.powi(2)).sqrt() * upper.cos(),
                (1. - 0.115_f64.powi(2)).sqrt() * upper.sin(),
            ];
            let ld = [
                side * 0.035,
                -(1. - 0.035_f64.powi(2)).sqrt() * lower.cos(),
                (1. - 0.035_f64.powi(2)).sqrt() * lower.sin(),
            ];
            joints[sh + 1] = add(joints[sh], mul(ud, a.segments[arm].length_m));
            joints[sh + 2] = add(joints[sh + 1], mul(ld, a.segments[arm + 1].length_m));
            joints[sh + 3] = add(joints[sh + 2], mul(ld, a.segments[arm + 2].length_m));
        }
        Ok(Geometry {
            joints,
            contacts: t.map(|f| f.stance),
            support_points: t.map(|f| f.support),
            gap: t.map(|f| f.gap),
            reach_margin_m: reach_margin,
        })
    }
    fn center(&self, geo: &Geometry) -> V {
        let mut m = 0.;
        let mut c = [0.; 3];
        for s in &self.anatomy.segments {
            let midpoint = mul(add(geo.joints[s.a as usize], geo.joints[s.b as usize]), 0.5);
            c = add(c, mul(midpoint, s.mass_kg));
            m += s.mass_kg;
        }
        mul(c, 1. / m)
    }
    fn phase_kinematics(&self, p: f64) -> Result<(Geometry, V, V), GaitError> {
        let h = DERIVATIVE_PHASE_STEP;
        let g = self.geometry(p)?;
        let c = self.center(&g);
        let a = self.center(&self.geometry(p - h)?);
        let b = self.center(&self.geometry(p + h)?);
        Ok((
            g,
            mul(sub(b, a), 0.5 / h),
            mul(add(sub(a, mul(c, 2.)), b), 1. / (h * h)),
        ))
    }
    pub fn sample(&self, left_phase: f64) -> Result<C2SupportSample, GaitError> {
        if !left_phase.is_finite() || left_phase.abs() > 1e6 {
            return Err(err("nonfinite or unbounded C2 gait phase"));
        }
        let p = phase(left_phase);
        let (g, phase_v, phase_a) = self.phase_kinematics(p)?;
        let hz = self.frequency_hz;
        let velocity = mul(phase_v, hz);
        let acceleration = mul(phase_a, hz * hz);
        if acceleration[1].abs() > C2_VERTICAL_ACCEL_LIMIT_M_S2 + 1e-6 {
            return Err(err(
                "C2 actual acceleration exceeds feasible support envelope",
            ));
        }
        let f = self.anatomy.body.mass_kg * (G + acceleration[1]);
        // Quintic double support handover. No tension; no force on swing foot.
        let w_left = if p < DS {
            smooth5(p / DS)
        } else if p < 0.5 {
            1.
        } else if p < STANCE {
            1. - smooth5((p - 0.5) / DS)
        } else {
            0.
        };
        let loads = [f * w_left, f * (1. - w_left)];
        for (k, &load) in loads.iter().enumerate() {
            if load < -1e-9 || (!g.contacts[k] && load > 1e-8) || g.gap[k] < -1e-9 {
                return Err(err("C2 unilateral virtual support violated"));
            }
        }
        let root_v = [
            0.012 * self.scale * TAU * (TAU * p).cos() * hz,
            self.bob_amplitude * 2. * TAU * (2. * TAU * (p - 0.05)).sin() * hz,
            0.,
        ];
        let root_a = [
            -0.012 * self.scale * TAU * TAU * (TAU * p).sin() * hz * hz,
            self.bob_amplitude * (2. * TAU).powi(2) * (2. * TAU * (p - 0.05)).cos() * hz * hz,
            0.,
        ];
        Ok(C2SupportSample {
            left_phase: p,
            joints_m: g.joints,
            center_of_mass_m: self.center(&g),
            com_velocity_m_s: velocity,
            com_acceleration_m_s2: acceleration,
            root_velocity_m_s: root_v,
            root_acceleration_m_s2: root_a,
            floor_contact: g.contacts,
            support_points_m: g.support_points,
            sole_clearance_m: g.gap,
            support_force_n: f,
            foot_force_n: loads,
            minimum_leg_reach_margin_m: g.reach_margin_m,
        })
    }
}

/// Independent experimental pose/tissue service. No geometry allocation, no
/// mutation of the existing BodyDynamics/BodyRig or frozen gait source.
pub struct C2GaitDynamics {
    plan: C2GaitPlan,
    phase: f64,
    tick: u64,
    accumulator: f64,
    joints: [[f32; 3]; NUM_JOINTS],
    sample: C2SupportSample,
    driver: PoseDriver,
    tissue: TissueSolver,
    loads: [ZoneLoad; 11],
    external_accel: V,
    metrics: BodyMetrics,
}
impl C2GaitDynamics {
    pub fn with_anatomy(anatomy: AnatomyProfile, requested_hz: f64) -> Result<Self, GaitError> {
        let plan = C2GaitPlan::new(anatomy, requested_hz)?;
        // Warm the same 240Hz tissue system for two model cycles, entering
        // left phase zero without a phase/pose teleport.
        let warm = (2. * plan.stride_duration_s() / H).ceil() as usize;
        let start = phase(-(warm as f64) * H * plan.frequency_hz);
        let sample = plan.sample(start)?;
        let profile = plan.anatomy();
        let driver = PoseDriver::new(profile, &sample.joints_m).map_err(|e| err(e.to_string()))?;
        let tissue = TissueSolver::with_reference_pose(profile, &profile.rest_joints_m)
            .map_err(|e| err(e.to_string()))?;
        let mut r = Self {
            plan,
            phase: start,
            tick: 0,
            accumulator: 0.,
            joints: sample.joints_m.map(|p| p.map(|x| x as f32)),
            sample,
            driver,
            tissue,
            loads: [ZoneLoad::None; 11],
            external_accel: [0.; 3],
            metrics: BodyMetrics::default(),
        };
        for _ in 0..warm {
            r.step()?;
        }
        r.tick = 0;
        r.tissue.reset_clock();
        r.refresh();
        Ok(r)
    }
    pub fn plan(&self) -> &C2GaitPlan {
        &self.plan
    }
    pub fn anatomy(&self) -> &AnatomyProfile {
        self.plan.anatomy()
    }
    pub fn joints(&self) -> &[[f32; 3]; NUM_JOINTS] {
        &self.joints
    }
    pub fn body_metrics(&self) -> BodyMetrics {
        self.metrics
    }
    pub fn support_sample(&self) -> C2SupportSample {
        self.sample
    }
    pub fn set_zone_load(&mut self, zone: TissueZone, load: ZoneLoad) -> Result<(), GaitError> {
        self.loads[zone as usize] = load.validate().map_err(|e| err(e.to_string()))?;
        Ok(())
    }
    pub fn set_base_acceleration_m_s2(&mut self, a: V) -> Result<(), GaitError> {
        if a.iter().any(|x| !x.is_finite()) || norm(a) > 60. {
            return Err(err(
                "external tissue acceleration must be finite and norm <= 60 m/s²",
            ));
        }
        self.external_accel = a;
        Ok(())
    }
    pub fn advance(&mut self, dt: f64) -> Result<(), GaitError> {
        if !(dt > 0. && dt <= 0.25) {
            return Err(err("dt must be finite and in (0,0.25] s"));
        }
        self.accumulator += dt;
        while self.accumulator + 1e-12 >= H {
            self.step()?;
            self.accumulator = (self.accumulator - H).max(0.);
        }
        self.refresh();
        Ok(())
    }
    fn step(&mut self) -> Result<(), GaitError> {
        let p = phase(self.phase + H * self.plan.frequency_hz);
        let sample = self.plan.sample(p)?;
        let frames = self
            .driver
            .sample_fixed(&sample.joints_m, self.external_accel)
            .map_err(|e| err(e.to_string()))?;
        // No claim of muscle-force activation in this separate reduced gait.
        // Existing local-frame tissue dynamics and optional graph/contact run
        // unchanged on actual constrained pose derivatives.
        let input = TissueInput {
            zones: frames,
            loads: self.loads,
            ..TissueInput::default()
        };
        self.tissue
            .advance(H, &input)
            .map_err(|e| err(e.to_string()))?;
        self.sample = sample;
        self.phase = p;
        self.tick += 1;
        Ok(())
    }
    fn refresh(&mut self) {
        let s = self.sample;
        let n = self.tissue.network_metrics();
        self.joints = s.joints_m.map(|p| p.map(|x| x as f32));
        let m = &mut self.metrics;
        m.time_s = self.tick as f64 * H;
        m.step_count = self.tick;
        m.root_y_m = s.joints_m[0][1];
        m.floor_contact = s.floor_contact;
        m.gait_virtual_sole_evaluated = true;
        m.foot_sole_clearance_m = s.sole_clearance_m;
        m.foot_support_point_m = s.support_points_m;
        m.walk_frequency_hz = self.plan.frequency_hz;
        m.walk_phase = self.phase;
        m.root_acceleration_m_s2 = s.root_acceleration_m_s2;
        m.external_acceleration_m_s2 = self.external_accel;
        m.center_of_mass_m = s.center_of_mass_m;
        m.center_of_mass_acceleration_m_s2 = s.com_acceleration_m_s2;
        m.support_force_n = s.support_force_n;
        m.contact_load_n = s.foot_force_n;
        m.tissues = self.tissue.metrics();
        m.tissue_energy_j = m.tissues.iter().map(|t| t.energy_j).sum();
        m.max_tissue_displacement_m = m
            .tissues
            .iter()
            .map(|t| norm(t.displacement_m))
            .fold(0., f64::max);
        m.coupling_enabled = n.coupling_enabled;
        m.coupling_energy_j = n.coupling_energy_j;
        m.coupling_force_max_n = n.coupling_force_max_n;
        m.network_internal_force_residual_n = n.internal_force_residual_n;
        m.network_energy_j = n.total_internal_energy_j;
        m.network_linear_residual_n_s = n.linear_residual_n_s;
        m.contact_active_set_converged = n.active_set_converged;
        m.contact_loads = n.contact_loads;
    }
}
impl BodyPoseSource for C2GaitDynamics {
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
        self.driver.frames()[z as usize]
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub struct C2SupportDiagnostics {
    pub min_total_support_bw: f64,
    pub max_total_support_bw: f64,
    pub min_foot_force_n: f64,
    pub max_com_vertical_accel_m_s2: f64,
    pub max_com_accel_m_s2: f64,
    pub normalized_vertical_impulse: f64,
    pub net_vertical_com_work_j: f64,
    pub max_contact_complementarity_n_m: f64,
    pub min_leg_reach_margin_m: f64,
}
#[derive(Clone, Debug)]
pub struct C2GaitCycle {
    pub profile_id: String,
    pub requested_frequency_hz: f64,
    pub effective_frequency_hz: f64,
    pub stride_duration_s: f64,
    pub samples: [GaitSample; GAIT_PHASE_POINTS],
    pub diagnostics: GaitDiagnostics,
    pub support_diagnostics: C2SupportDiagnostics,
}
/// Emit a normalized right-leg cycle from the explicit physical model clock.
/// Compare kinematics at exact phases; obtain tissue bounds from real fixed
/// 240Hz dynamics over a complete cycle. No measured curve enters this solve.
pub fn sample_c2_gait(
    anatomy: &AnatomyProfile,
    requested_hz: f64,
) -> Result<C2GaitCycle, GaitError> {
    let mut rig = C2GaitDynamics::with_anatomy(anatomy.clone(), requested_hz)?;
    let stride = rig.plan.stride_duration_s();
    let bw = anatomy.body.mass_kg * G;
    let rest = &anatomy.rest_joints_m;
    let h = Joint::RightHip as usize;
    let rest_foot = sub(rest[h + 3], rest[h + 2]);
    let mut samples = [GaitSample::default(); GAIT_PHASE_POINTS];
    for (i, out) in samples.iter_mut().enumerate() {
        let s = rig.plan.sample(0.5 + i as f64 / 100.)?;
        let p = s.joints_m;
        let a = crate::right_sagittal_angles(p[h], p[h + 1], p[h + 2], p[h + 3], rest_foot)?;
        *out = GaitSample {
            phase_percent: i as u8,
            hip_flexion_deg: a.hip_flexion_deg,
            knee_flexion_deg: a.knee_flexion_deg,
            ankle_dorsiflexion_deg: a.ankle_dorsiflexion_deg,
            pelvis_y_m: p[0][1],
            com_y_m: s.center_of_mass_m[1],
            contact: s.floor_contact,
            estimated_right_support_bw: s.foot_force_n[1] / bw,
            virtual_sole_evaluated: true,
            foot_sole_clearance_m: s.sole_clearance_m,
            foot_support_point_m: s.support_points_m,
        };
    }
    let mut d = GaitDiagnostics::default();
    let mut sd = C2SupportDiagnostics {
        min_total_support_bw: f64::INFINITY,
        min_foot_force_n: f64::INFINITY,
        min_leg_reach_margin_m: f64::INFINITY,
        ..C2SupportDiagnostics::default()
    };
    let ticks = (stride / H).ceil() as usize;
    let mut prev = rig.support_sample();
    let mut supported = 0;
    for _ in 0..ticks {
        rig.advance(H)?;
        let s = rig.support_sample();
        let m = rig.body_metrics();
        d.fixed_ticks += 1;
        supported += usize::from(s.floor_contact.iter().any(|&v| v));
        d.max_root_speed_m_s = d.max_root_speed_m_s.max(norm(s.root_velocity_m_s));
        d.max_root_accel_m_s2 = d.max_root_accel_m_s2.max(norm(s.root_acceleration_m_s2));
        for (x, y) in s.joints_m.iter().zip(prev.joints_m) {
            d.max_joint_speed_m_s = d.max_joint_speed_m_s.max(norm(sub(*x, y)) / H);
        }
        d.max_tissue_displacement_m = d.max_tissue_displacement_m.max(m.max_tissue_displacement_m);
        for k in 0..2 {
            let gap = s.sole_clearance_m[k];
            d.minimum_sole_clearance_m =
                Some(d.minimum_sole_clearance_m.map_or(gap, |x| x.min(gap)));
            if !s.floor_contact[k] {
                d.peak_swing_clearance_m =
                    Some(d.peak_swing_clearance_m.map_or(gap, |x| x.max(gap)));
            }
        }
        prev = s;
    }
    d.supported_tick_fraction = supported as f64 / ticks as f64;
    // Equal periodic quadrature over a complete exact phase loop (seam not
    // double counted); no fabricated measured physical-time integral.
    for i in 0..PHASE_GRID {
        let s = rig.plan.sample(i as f64 / PHASE_GRID as f64)?;
        sd.min_total_support_bw = sd.min_total_support_bw.min(s.support_force_n / bw);
        sd.max_total_support_bw = sd.max_total_support_bw.max(s.support_force_n / bw);
        sd.max_com_vertical_accel_m_s2 = sd
            .max_com_vertical_accel_m_s2
            .max(s.com_acceleration_m_s2[1].abs());
        sd.max_com_accel_m_s2 = sd.max_com_accel_m_s2.max(norm(s.com_acceleration_m_s2));
        sd.normalized_vertical_impulse += s.support_force_n / bw / PHASE_GRID as f64;
        sd.net_vertical_com_work_j +=
            s.support_force_n * s.com_velocity_m_s[1] * stride / PHASE_GRID as f64;
        sd.min_leg_reach_margin_m = sd.min_leg_reach_margin_m.min(s.minimum_leg_reach_margin_m);
        for k in 0..2 {
            sd.min_foot_force_n = sd.min_foot_force_n.min(s.foot_force_n[k]);
            sd.max_contact_complementarity_n_m = sd
                .max_contact_complementarity_n_m
                .max((s.foot_force_n[k] * s.sole_clearance_m[k]).abs());
        }
    }
    Ok(C2GaitCycle {
        profile_id: anatomy.id.clone(),
        requested_frequency_hz: requested_hz,
        effective_frequency_hz: rig.plan.frequency_hz,
        stride_duration_s: stride,
        samples,
        diagnostics: d,
        support_diagnostics: sd,
    })
}

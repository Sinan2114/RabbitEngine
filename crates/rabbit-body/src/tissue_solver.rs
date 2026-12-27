//! Geometry-independent, anisotropic reduced-order tissue dynamics.
//! Input kinematics and impulses are semantic channels, not mesh vertices.
mod network;
use crate::{
    anatomy_profile::*,
    body_types::*,
    contact_load::{validate_couplings, NetworkMetrics, TissueCoupling, ZoneLoad},
    math::*,
};
use std::fmt;
pub const TISSUE_FIXED_STEP_S: f64 = 1. / 240.;
pub const EARTH_GRAVITY_M_S2: [f64; 3] = [0., -9.80665, 0.];
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TissueError(pub String);
impl fmt::Display for TissueError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for TissueError {}
fn err(s: impl Into<String>) -> TissueError {
    TissueError(s.into())
}
fn cap(v: V, m: f64) -> V {
    let n = norm(v);
    if n > m {
        mul(v, m / n)
    } else {
        v
    }
}
fn finite(v: V, max: f64) -> bool {
    v.iter().all(|x| x.is_finite()) && norm(v) <= max
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Orientation {
    /// Columns are local X/Y/Z basis vectors in right-handed world axes.
    pub axes: [[f64; 3]; 3],
}
impl Default for Orientation {
    fn default() -> Self {
        Self {
            axes: IDENTITY_BASIS,
        }
    }
}
impl Orientation {
    pub fn from_axes(axes: [[f64; 3]; 3]) -> Result<Self, TissueError> {
        if !valid_basis(axes) {
            return Err(err(
                "orientation must be finite orthonormal right-handed basis",
            ));
        }
        Ok(Self { axes })
    }
    pub fn to_world(self, v: [f64; 3]) -> [f64; 3] {
        add(
            add(mul(self.axes[0], v[0]), mul(self.axes[1], v[1])),
            mul(self.axes[2], v[2]),
        )
    }
    pub fn to_local(self, v: [f64; 3]) -> [f64; 3] {
        self.axes.map(|a| dot(a, v))
    }
    fn compose(self, child: [[f64; 3]; 3]) -> Self {
        Self {
            axes: child.map(|a| self.to_world(a)),
        }
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub struct ZoneKinematics {
    pub anchor_m: [f64; 3],
    pub orientation: Orientation,
    /// All derivatives are world-frame SI quantities at the zone anchor.
    pub linear_acceleration_m_s2: [f64; 3],
    pub angular_velocity_rad_s: [f64; 3],
    pub angular_acceleration_rad_s2: [f64; 3],
}
impl ZoneKinematics {
    fn validate(self) -> bool {
        valid_basis(self.orientation.axes)
            && finite(self.anchor_m, 1e6)
            && finite(self.linear_acceleration_m_s2, 180.000001)
            && finite(self.angular_velocity_rad_s, 30.000001)
            && finite(self.angular_acceleration_rad_s2, 1200.000001)
    }
}
#[derive(Clone, Copy, Debug)]
pub struct TissueInput {
    pub zones: [ZoneKinematics; NUM_TISSUE_ZONES],
    pub gravity_m_s2: [f64; 3],
    pub support: f64,
    pub activation: [f64; NUM_TISSUE_ZONES],
    pub loads: [ZoneLoad; NUM_TISSUE_ZONES],
}
impl Default for TissueInput {
    fn default() -> Self {
        Self {
            zones: [ZoneKinematics::default(); NUM_TISSUE_ZONES],
            gravity_m_s2: EARTH_GRAVITY_M_S2,
            support: 0.,
            activation: [0.; NUM_TISSUE_ZONES],
            loads: [ZoneLoad::None; NUM_TISSUE_ZONES],
        }
    }
}
impl TissueInput {
    pub fn from_zones(zones: [ZoneKinematics; NUM_TISSUE_ZONES]) -> Self {
        Self {
            zones,
            ..Self::default()
        }
    }
    fn validate(&self) -> bool {
        self.zones.iter().all(|x| x.validate())
            && finite(self.gravity_m_s2, 30.)
            && (0. ..=1.).contains(&self.support)
            && self.activation.iter().all(|x| (0. ..=1.).contains(x))
            && self.loads.iter().all(|x| x.validate().is_ok())
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub struct LocalTissueState {
    pub displacement_m: [f64; 3],
    pub velocity_m_s: [f64; 3],
    pub spring_energy_j: f64,
    pub kinetic_energy_j: f64,
}

/// Maximum and count of positive corrections, in meters, across one advance.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ConstraintProjectionMetrics {
    pub count: u64,
    pub max_correction_m: f64,
}
impl ConstraintProjectionMetrics {
    fn record(&mut self, correction_m: f64) {
        if correction_m > 0. {
            self.count += 1;
            self.max_correction_m = self.max_correction_m.max(correction_m);
        }
    }
}

/// One zone's projection diagnostics (not a contact force or stress estimate).
/// Correction is attributed in radius-first order: the radial part takes the
/// candidate to the radial bound; attachments count only the additional part
/// of the same min-scale correction. A tick may therefore count in both.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ZoneProjectionMetrics {
    pub radial: ConstraintProjectionMetrics,
    pub attachment: ConstraintProjectionMetrics,
    pub max_total_correction_m: f64,
    /// Maximum material-local outward velocity removed by the combined projection.
    pub max_removed_outward_speed_m_s: f64,
}
impl ZoneProjectionMetrics {
    fn record(&mut self, sample: ProjectionObservation) {
        self.radial.record(sample.radial_correction_m);
        self.attachment.record(sample.attachment_correction_m);
        self.max_total_correction_m = self.max_total_correction_m.max(sample.total_correction_m);
        self.max_removed_outward_speed_m_s = self
            .max_removed_outward_speed_m_s
            .max(sample.removed_outward_speed_m_s);
    }
}

/// Counts/single-tick maxima over every completed fixed 240-Hz substep of
/// the most recent successful `advance`, in canonical `TISSUE_ZONES` order.
/// The separate energy-scale metric is for the common network correction,
/// not another radial or attachment event. Configuration changes are excluded.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ProjectionMetrics {
    pub steps: u64,
    pub zones: [ZoneProjectionMetrics; NUM_TISSUE_ZONES],
    pub energy_scale: ConstraintProjectionMetrics,
}

#[derive(Clone, Copy, Debug, Default)]
struct ProjectionObservation {
    clipped: bool,
    radial_correction_m: f64,
    attachment_correction_m: f64,
    total_correction_m: f64,
    removed_outward_speed_m_s: f64,
}

#[derive(Clone, Copy)]
struct Mode {
    q: V,
    v: V,
    params: TissueParameters,
    axis_scale: V,
    reference_gravity: V,
    last: ZoneKinematics,
    omega_squared: V,
    limit: f64,
    attachments: Option<crate::ZoneAttachments>,
}
impl Mode {
    fn new(z: ZoneDescriptor, reference: ZoneKinematics) -> Self {
        let mut m = Self {
            q: [0.; 3],
            v: [0.; 3],
            params: z.params,
            axis_scale: z.frequency_axis_scale,
            reference_gravity: reference.orientation.to_local(EARTH_GRAVITY_M_S2),
            last: reference,
            omega_squared: [0.; 3],
            limit: z.params.max_displacement_m,
            attachments: None,
        };
        m.coefficients(0., 0.);
        m
    }
    fn coefficients(&mut self, s: f64, a: f64) -> V {
        let support = s * self.params.support_sensitivity;
        let omega = self.axis_scale.map(|scale| {
            std::f64::consts::TAU
                * self.params.frequency_hz
                * scale
                * (1. + 0.65 * a + 1.25 * support)
        });
        let zeta = (self.params.damping_ratio + 0.20 * a + 0.32 * support).min(1.0);
        let added = self.attachments.map(|a| a.stiffness()).unwrap_or([0.; 3]);
        self.omega_squared =
            std::array::from_fn(|i| omega[i] * omega[i] + added[i] / self.params.effective_mass_kg);
        self.limit = self.params.max_displacement_m * (1. - 0.65 * support);
        self.omega_squared.map(|w| 2. * zeta * w.sqrt())
    }
    fn step(&mut self, k: ZoneKinematics, g: V, s: f64, a: f64) -> ProjectionObservation {
        let h = TISSUE_FIXED_STEP_S;
        let damping = self.coefficients(s, a);
        let r = k.orientation;
        let omega = r.to_local(k.angular_velocity_rad_s);
        let alpha = r.to_local(k.angular_acceleration_rad_s2);
        // Acceleration of the *anchor* already includes the transport term
        // from the segment's rotation and its local anchor offset.
        // The extra alpha/omega terms act only on the relative displacement.
        let force = sub(
            sub(
                r.to_local(sub(g, k.linear_acceleration_m_s2)),
                self.reference_gravity,
            ),
            add(cross(alpha, self.q), cross(omega, cross(omega, self.q))),
        );
        let spring = std::array::from_fn(|i| self.omega_squared[i] * self.q[i]);
        let rhs = add(self.v, mul(sub(force, spring), h));
        // Backward Euler for diagonal spring + damping, implicit skew
        // Coriolis term. This is a dissipative 3x3 solve, not a velocity
        // extrapolation. For zero forcing and rotation, energy is passive.
        let matrix: [[f64; 3]; 3] = std::array::from_fn(|i| {
            let mut u = [0.; 3];
            u[i] = 1.;
            let mut c = mul(cross(omega, u), 2. * h);
            c[i] += 1. + h * damping[i] + h * h * self.omega_squared[i];
            c
        });
        self.v = solve_columns(matrix, rhs);
        self.q = add(self.q, mul(self.v, h));
        let projection = self.project();
        self.last = k;
        projection
    }
    fn project(&mut self) -> ProjectionObservation {
        let n = norm(self.q);
        let radial_scale = if n > self.limit { self.limit / n } else { 1. };
        let scale = radial_scale.min(self.attachments.map(|a| a.scale(self.q)).unwrap_or(1.));
        if scale < 1. {
            // Exactly the previous single min-scale projection. The partition
            // below is diagnostic only; it does not apply additional impulses.
            self.q = mul(self.q, scale);
            let u = unit(self.q);
            let outward = dot(u, self.v);
            if outward > 0. {
                self.v = sub(self.v, mul(u, outward));
            }
            ProjectionObservation {
                clipped: true,
                radial_correction_m: n * (1. - radial_scale),
                attachment_correction_m: n * (radial_scale - scale),
                total_correction_m: n * (1. - scale),
                removed_outward_speed_m_s: outward.max(0.),
            }
        } else {
            ProjectionObservation::default()
        }
    }
    fn local(&self) -> LocalTissueState {
        LocalTissueState {
            displacement_m: self.q,
            velocity_m_s: self.v,
            spring_energy_j: 0.5
                * self.params.effective_mass_kg
                * (0..3)
                    .map(|i| self.omega_squared[i] * self.q[i] * self.q[i])
                    .sum::<f64>(),
            kinetic_energy_j: 0.5 * self.params.effective_mass_kg * dot(self.v, self.v),
        }
    }
    fn metric(&self) -> TissueMetrics {
        let r = self.last.orientation;
        let local = self.local();
        TissueMetrics {
            displacement_m: r.to_world(self.q),
            velocity_m_s: r.to_world(add(
                self.v,
                cross(r.to_local(self.last.angular_velocity_rad_s), self.q),
            )),
            limit_m: self.limit,
            energy_j: local.spring_energy_j + local.kinetic_energy_j,
        }
    }
}
fn solve_columns(c: [[f64; 3]; 3], rhs: V) -> V {
    let det = dot(c[0], cross(c[1], c[2]));
    // Positive diagonal plus skew matrix: determinant strictly positive.
    [
        dot(rhs, cross(c[1], c[2])) / det,
        dot(c[0], cross(rhs, c[2])) / det,
        dot(c[0], cross(c[1], rhs)) / det,
    ]
}
/// Independent service. No geometry buffers or renderer dependencies.
pub struct TissueSolver {
    modes: [Mode; NUM_TISSUE_ZONES],
    couplings: Vec<TissueCoupling>,
    network: NetworkMetrics,
    projection: ProjectionMetrics,
    accumulator_s: f64,
    steps: u64,
}
impl TissueSolver {
    pub fn new(profile: &AnatomyProfile) -> Result<Self, TissueError> {
        Self::with_reference_pose(profile, &profile.rest_joints_m)
    }
    pub fn with_reference_pose(
        profile: &AnatomyProfile,
        pose: &[[f64; 3]; NUM_JOINTS],
    ) -> Result<Self, TissueError> {
        profile.validate().map_err(|e| err(e.to_string()))?;
        let d = PoseDriver::new(profile, pose)?;
        let frames = d.frames();
        Ok(Self {
            modes: std::array::from_fn(|i| Mode::new(profile.zones[i], frames[i])),
            couplings: profile.couplings.clone(),
            network: NetworkMetrics {
                coupling_enabled: !profile.couplings.is_empty(),
                active_set_converged: true,
                ..NetworkMetrics::default()
            },
            projection: ProjectionMetrics::default(),
            accumulator_s: 0.,
            steps: 0,
        })
    }
    /// Input kinematics are held over each call; for time-varying input use
    /// sample_fixed at 240 Hz or provide analytically sampled kinematics.
    pub fn advance(&mut self, dt_s: f64, input: &TissueInput) -> Result<(), TissueError> {
        if !(dt_s > 0. && dt_s <= 0.25) || !input.validate() {
            return Err(err(
                "invalid time step, SI kinematics, orientation or activation",
            ));
        }
        self.begin_projection_window();
        self.accumulator_s += dt_s;
        while self.accumulator_s + 1e-12 >= TISSUE_FIXED_STEP_S {
            self.accumulator_s = (self.accumulator_s - TISSUE_FIXED_STEP_S).max(0.);
            self.step_fixed_unchecked(input);
        }
        Ok(())
    }
    pub(crate) fn step_fixed_unchecked(&mut self, input: &TissueInput) {
        if self.couplings.is_empty() && input.loads.iter().all(|l| *l == ZoneLoad::None) {
            for (i, m) in self.modes.iter_mut().enumerate() {
                let sample = m.step(
                    input.zones[i],
                    input.gravity_m_s2,
                    input.support,
                    input.activation[i],
                );
                self.projection.zones[i].record(sample);
            }
            self.network = NetworkMetrics {
                active_set_converged: true,
                total_internal_energy_j: network::energy(&self.modes, &[]),
                ..NetworkMetrics::default()
            };
        } else {
            self.network = network::step(
                &mut self.modes,
                &self.couplings,
                input,
                &mut self.projection,
            );
        }
        self.projection.steps += 1;
        self.steps += 1;
    }
    pub(crate) fn scale_regional_tissue(
        &mut self,
        chest_ratio: f64,
        glute_ratio: f64,
    ) -> Result<(), TissueError> {
        let mut next = self.modes;
        for (i, m) in next.iter_mut().enumerate() {
            let ratio = match TISSUE_ZONES[i] {
                TissueZone::LeftChest | TissueZone::RightChest => chest_ratio,
                TissueZone::LeftHip | TissueZone::RightHip => glute_ratio,
                _ => continue,
            };
            if !(0.85..=1.18).contains(&ratio) {
                return Err(err("invalid bounded regional scale ratio"));
            }
            m.params.effective_mass_kg *= ratio.powi(3);
            m.params.frequency_hz /= ratio;
            m.params.max_displacement_m *= ratio;
            m.params.validate().map_err(|e| err(e.to_string()))?;
            if let Some(a) = &mut m.attachments {
                for r in &mut a.regions {
                    r.reference_length_m *= ratio;
                    r.axial_stiffness_n_m *= ratio;
                    r.shear_stiffness_n_m *= ratio;
                    if !(0.01..=0.4).contains(&r.reference_length_m)
                        || !(0.0..=500.).contains(&r.axial_stiffness_n_m)
                        || !(0.0..=500.).contains(&r.shear_stiffness_n_m)
                    {
                        return Err(err("scaled attachment exceeds validated bounds"));
                    }
                }
            }
            m.coefficients(0., 0.);
            m.project();
        }
        self.modes = next;
        Ok(())
    }
    pub fn set_tissue_attachments(
        &mut self,
        attachments: Option<crate::TissueAttachments>,
    ) -> Result<(), TissueError> {
        if let Some(a) = &attachments {
            a.validate()?;
        }
        for (i, m) in self.modes.iter_mut().enumerate() {
            m.attachments = attachments.as_ref().map(|a| a.zones[i]);
            m.coefficients(0., 0.);
            m.project();
        }
        Ok(())
    }
    pub fn attachment_metrics(&self, z: TissueZone) -> Option<crate::AttachmentMetrics> {
        let m = &self.modes[z as usize];
        m.attachments.map(|a| a.metrics(m.q, m.last))
    }
    pub fn couplings(&self) -> &[TissueCoupling] {
        &self.couplings
    }
    pub fn set_couplings(&mut self, edges: Vec<TissueCoupling>) -> Result<(), TissueError> {
        validate_couplings(&edges).map_err(|e| err(e.to_string()))?;
        self.couplings = edges;
        self.network = NetworkMetrics {
            coupling_enabled: !self.couplings.is_empty(),
            active_set_converged: true,
            coupling_energy_j: network::edge_energy(&self.modes, &self.couplings),
            total_internal_energy_j: network::energy(&self.modes, &self.couplings),
            ..NetworkMetrics::default()
        };
        Ok(())
    }
    pub fn network_metrics(&self) -> NetworkMetrics {
        let mut r = self.network;
        r.coupling_enabled = !self.couplings.is_empty();
        r.coupling_energy_j = network::edge_energy(&self.modes, &self.couplings);
        r.total_internal_energy_j = network::energy(&self.modes, &self.couplings);
        r
    }
    pub(crate) fn begin_projection_window(&mut self) {
        self.projection = ProjectionMetrics::default();
    }
    /// The latest advance window, including all substeps, even if the last
    /// substep had no clipping. A successful zero-tick advance is empty.
    pub fn projection_metrics(&self) -> ProjectionMetrics {
        self.projection
    }
    pub(crate) fn reset_clock(&mut self) {
        self.steps = 0;
        self.accumulator_s = 0.;
        self.begin_projection_window();
    }
    pub fn steps(&self) -> u64 {
        self.steps
    }
    pub fn time_s(&self) -> f64 {
        self.steps as f64 * TISSUE_FIXED_STEP_S
    }
    pub fn metrics(&self) -> [TissueMetrics; NUM_TISSUE_ZONES] {
        self.modes.map(|m| m.metric())
    }
    pub fn local_state(&self, z: TissueZone) -> LocalTissueState {
        self.modes[z as usize].local()
    }
    pub fn parameters(&self, z: TissueZone) -> TissueParameters {
        self.modes[z as usize].params
    }
    pub fn set_parameters(
        &mut self,
        z: TissueZone,
        p: TissueParameters,
    ) -> Result<(), TissueError> {
        let p = p.validate().map_err(|e| err(e.to_string()))?;
        self.modes[z as usize].params = p;
        Ok(())
    }
    /// Externally measured instantaneous anchor velocity change (e.g. contact
    /// impulse from an independent rigid-body service). Apply ONCE; don't also
    /// derive the same shock from differentiated pose positions.
    pub fn apply_base_velocity_jump(
        &mut self,
        world_delta_v_m_s: [f64; 3],
    ) -> Result<(), TissueError> {
        if !finite(world_delta_v_m_s, 8.) {
            return Err(err("base velocity jump exceeds 8 m/s or is nonfinite"));
        }
        for m in &mut self.modes {
            m.v = sub(m.v, m.last.orientation.to_local(world_delta_v_m_s));
        }
        Ok(())
    }
    /// Direct applied zone impulse, not a collision detector.
    pub fn apply_zone_impulse_world(
        &mut self,
        z: TissueZone,
        impulse_n_s: [f64; 3],
    ) -> Result<(), TissueError> {
        let m = &mut self.modes[z as usize];
        let dv = mul(impulse_n_s, 1. / m.params.effective_mass_kg);
        if !finite(dv, 8.) {
            return Err(err("zone impulse exceeds 8 m/s equivalent velocity change"));
        }
        m.v = add(m.v, m.last.orientation.to_local(dv));
        Ok(())
    }
}
/// Adapter for canonical joint positions sampled at the fixed 240-Hz step.
/// A pair of points cannot recover axial twist: the canonical world guide
/// is projected onto the plane perpendicular to segment Y. The same pose
/// has the same frame; a near-singular guide uses a deterministic fallback.
/// External rig drivers can supply full orientations including axial twist.
pub struct PoseDriver {
    segments: [SegmentDescriptor; NUM_SEGMENTS],
    zones: [ZoneDescriptor; NUM_TISSUE_ZONES],
    segment_axes: [Orientation; NUM_SEGMENTS],
    frames: [ZoneKinematics; NUM_TISSUE_ZONES],
    velocity: [V; NUM_TISSUE_ZONES],
}
fn pose_valid(p: &[V; NUM_JOINTS]) -> bool {
    p.iter().all(|&p| finite(p, 1e6))
        && SEGMENT_PAIRS
            .iter()
            .all(|&(a, b)| norm(sub(p[b as usize], p[a as usize])) >= 1e-5)
}
fn segment_orientation(s: SegmentDescriptor, p: &[V; NUM_JOINTS], guide: V) -> Orientation {
    let y = unit(sub(p[s.b as usize], p[s.a as usize]));
    let mut x = sub(guide, mul(y, dot(guide, y)));
    if norm(x) < 1e-6 {
        let alternate = if y[0].abs() < 0.8 {
            [1., 0., 0.]
        } else {
            [0., 0., 1.]
        };
        x = sub(alternate, mul(y, dot(alternate, y)));
    }
    let x = unit(x);
    Orientation {
        axes: [x, y, unit(cross(x, y))],
    }
}
fn between(a: Orientation, b: Orientation) -> V {
    let s = mul(
        (0..3).fold([0.; 3], |v, i| add(v, cross(a.axes[i], b.axes[i]))),
        0.5,
    );
    let c = ((0..3).map(|i| dot(a.axes[i], b.axes[i])).sum::<f64>() - 1.) * 0.5;
    let ss = norm(s);
    // Axis-angle log away from exceptional exactly-180 degree jumps.
    if ss < 1e-9 {
        if c >= 0. {
            s
        } else {
            mul(a.axes[0], std::f64::consts::PI)
        }
    } else {
        mul(s, ss.atan2(c.clamp(-1., 1.)) / ss)
    }
}
impl PoseDriver {
    pub fn new(
        profile: &AnatomyProfile,
        pose: &[[f64; 3]; NUM_JOINTS],
    ) -> Result<Self, TissueError> {
        profile.validate().map_err(|e| err(e.to_string()))?;
        if !pose_valid(pose) {
            return Err(err("pose requires finite non-degenerate canonical joints"));
        }
        let segment_axes = profile
            .segments
            .map(|s| segment_orientation(s, pose, s.x_reference_world));
        let mut x = Self {
            segments: profile.segments,
            zones: profile.zones,
            segment_axes,
            frames: [ZoneKinematics::default(); NUM_TISSUE_ZONES],
            velocity: [[0.; 3]; NUM_TISSUE_ZONES],
        };
        x.frames = x.attachment_frames(pose);
        Ok(x)
    }
    fn attachment_frames(&self, p: &[V; NUM_JOINTS]) -> [ZoneKinematics; NUM_TISSUE_ZONES] {
        self.zones.map(|z| {
            let s = self.segments[z.segment];
            let r = self.segment_axes[z.segment];
            ZoneKinematics {
                anchor_m: add(
                    mix(p[s.a as usize], p[s.b as usize], z.anchor_fraction),
                    r.to_world(z.offset_m),
                ),
                orientation: r.compose(z.orientation_local),
                ..ZoneKinematics::default()
            }
        })
    }
    pub fn frames(&self) -> [ZoneKinematics; NUM_TISSUE_ZONES] {
        self.frames
    }
    pub fn sample_fixed(
        &mut self,
        pose: &[[f64; 3]; NUM_JOINTS],
        external_world_acceleration: [f64; 3],
    ) -> Result<[ZoneKinematics; NUM_TISSUE_ZONES], TissueError> {
        if !pose_valid(pose) || !finite(external_world_acceleration, 60.) {
            return Err(err("invalid pose or external acceleration"));
        }
        Ok(self.sample_fixed_unchecked(pose, external_world_acceleration))
    }
    pub(crate) fn sample_fixed_unchecked(
        &mut self,
        pose: &[[f64; 3]; NUM_JOINTS],
        external: V,
    ) -> [ZoneKinematics; NUM_TISSUE_ZONES] {
        let h = TISSUE_FIXED_STEP_S;
        for i in 0..NUM_SEGMENTS {
            self.segment_axes[i] =
                segment_orientation(self.segments[i], pose, self.segments[i].x_reference_world);
        }
        let mut next = self.attachment_frames(pose);
        for (i, n) in next.iter_mut().enumerate() {
            let prev = self.frames[i];
            let v = mul(sub(n.anchor_m, prev.anchor_m), 1. / h);
            n.linear_acceleration_m_s2 =
                cap(add(mul(sub(v, self.velocity[i]), 1. / h), external), 180.);
            n.angular_velocity_rad_s =
                cap(mul(between(prev.orientation, n.orientation), 1. / h), 30.);
            n.angular_acceleration_rad_s2 = cap(
                mul(
                    sub(n.angular_velocity_rad_s, prev.angular_velocity_rad_s),
                    1. / h,
                ),
                1200.,
            );
            self.velocity[i] = v;
        }
        self.frames = next;
        next
    }
}

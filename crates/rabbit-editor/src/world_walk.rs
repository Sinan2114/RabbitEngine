//! World-space placement driven solely by completed canonical Walk ticks.
//!
//! The BodyRig, rig constraints, cloth and contact solver remain actor-local.
//! This is an editor-side kinematic preview, not inverse dynamics, collision
//! avoidance or a calibrated stride/speed model.
use rabbit_body::{BodyRig, Joint};

const ROUTE_RADIUS_M: f64 = 1.6;
const MAX_TURN_RATE_RAD_S: f64 = 1.5;
const MAX_STEP_SPEED_M_S: f64 = 2.5;

type V2 = [f64; 2];

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Placement {
    pub translation_m: [f32; 3],
    pub yaw_rad: f32,
}
impl Placement {
    /// Right-handed yaw about +Y: local +Z forward becomes (sin(yaw),0,cos(yaw)).
    pub fn world_point(self, local: [f32; 3]) -> [f32; 3] {
        let q = rotate([local[0] as f64, local[2] as f64], self.yaw_rad as f64);
        [
            self.translation_m[0] + q[0] as f32,
            self.translation_m[1] + local[1],
            self.translation_m[2] + q[1] as f32,
        ]
    }
    pub fn local_point(self, world: [f32; 3]) -> [f32; 3] {
        let q = rotate(
            [
                (world[0] - self.translation_m[0]) as f64,
                (world[2] - self.translation_m[2]) as f64,
            ],
            -(self.yaw_rad as f64),
        );
        [q[0] as f32, world[1] - self.translation_m[1], q[1] as f32]
    }
}

/// A material-point surrogate on each canonical foot, sampled from the
/// actual ankle/toe midpoint. This avoids inferring contact from mesh pixels.
/// The canonical contact flags are solver estimates, not measured sole contact.
#[derive(Clone, Copy, Debug)]
pub(crate) struct SupportFrame {
    pub feet: [[f32; 3]; 2],
    pub contacts: [bool; 2],
    pub step_count: u64,
}
impl SupportFrame {
    pub fn from_rig(rig: &BodyRig) -> Self {
        let joints = rig.joints();
        let metrics = rig.body_metrics();
        Self {
            feet: [
                (Joint::LeftAnkle, Joint::LeftToe),
                (Joint::RightAnkle, Joint::RightToe),
            ]
            .map(|(ankle, toe)| {
                let (a, t) = (joints[ankle as usize], joints[toe as usize]);
                std::array::from_fn(|i| (a[i] + t[i]) * 0.5)
            }),
            contacts: metrics.floor_contact,
            step_count: metrics.step_count,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct RouteDiagnostics {
    pub ticks: u64,
    pub grounded_ticks: u64,
    pub stable_support_count: u8,
    pub speed_m_s: f32,
    pub distance_m: f32,
    /// Maximum estimated horizontal motion of a continuously planted foot
    /// after applying the placement, observed in this tick.
    pub support_slip_max_m: f32,
    pub dual_support_rms_m: f32,
    pub rejected_steps: u64,
}

#[derive(Clone, Default)]
pub(crate) struct WalkRoute {
    enabled: bool,
    position: V2,
    yaw: f64,
    distance: f64,
    last_tick: Option<u64>,
    stats: RouteDiagnostics,
}
impl WalkRoute {
    pub fn enabled(&self) -> bool {
        self.enabled
    }
    /// In-place mode freezes the current actor placement. Reset explicitly
    /// returns to the origin instead of surprising the user with a teleport.
    pub fn set_enabled(&mut self, enabled: bool) {
        self.enabled = enabled;
        if !enabled {
            self.stats.speed_m_s = 0.;
            self.stats.stable_support_count = 0;
            self.stats.support_slip_max_m = 0.;
            self.stats.dual_support_rms_m = 0.;
        }
    }
    pub fn reset(&mut self) {
        let enabled = self.enabled;
        *self = Self::default();
        self.enabled = enabled;
    }
    /// A same-model rebuild starts a new solver clock, but placement can stay.
    pub fn rebase_ticks(&mut self) {
        self.last_tick = None;
        self.stats.speed_m_s = 0.;
        self.stats.stable_support_count = 0;
        self.stats.support_slip_max_m = 0.;
        self.stats.dual_support_rms_m = 0.;
    }
    pub fn placement(&self) -> Placement {
        Placement {
            translation_m: [self.position[0] as f32, 0., self.position[1] as f32],
            yaw_rad: self.yaw as f32,
        }
    }
    pub fn diagnostics(&self) -> RouteDiagnostics {
        self.stats
    }

    /// Called once *after* a successful editor Walk tick. Recurring
    /// render frames, paused scenes and non-Walk motion never call this.
    /// No stable contact means no placement velocity, not an invented speed.
    pub fn advance(&mut self, before: SupportFrame, after: SupportFrame, dt_s: f32) {
        if !self.enabled
            || !(dt_s.is_finite() && dt_s > 0. && dt_s <= 0.05)
            || after.step_count <= before.step_count
            || self.last_tick.is_some_and(|t| after.step_count <= t)
        {
            return;
        }
        self.last_tick = Some(after.step_count);
        self.stats.ticks += 1;
        self.stats.stable_support_count = 0;
        self.stats.speed_m_s = 0.;
        self.stats.support_slip_max_m = 0.;
        self.stats.dual_support_rms_m = 0.;

        let mut old = [[0.; 2]; 2];
        let mut current = [[0.; 2]; 2];
        let mut n = 0;
        for i in 0..2 {
            if before.contacts[i] && after.contacts[i] {
                let (a, b) = (before.feet[i], after.feet[i]);
                if !a.into_iter().chain(b).all(f32::is_finite) {
                    self.stats.rejected_steps += 1;
                    return;
                }
                old[n] = [a[0] as f64, a[2] as f64];
                current[n] = [b[0] as f64, b[2] as f64];
                n += 1;
            }
        }
        if n == 0 {
            return;
        }
        self.stats.stable_support_count = n as u8;
        self.stats.grounded_ticks += 1;

        let dt = f64::from(dt_s);
        let mut local_delta = [0.; 2];
        for i in 0..n {
            local_delta = add(local_delta, sub(old[i], current[i]));
        }
        local_delta = mul(local_delta, 1. / n as f64);
        // No pivot in place: turn only when the actual foot motion advances
        // the actor. Follow a circular route with continuous radial feedback,
        // never clamp/teleport the actor to a nominal curve.
        let progress = norm(local_delta);
        let radial = sub(self.position, [ROUTE_RADIUS_M, 0.]);
        let radial_length = norm(radial);
        let desired_yaw = if radial_length > 0.01 {
            let outward = mul(radial, 1. / radial_length);
            let tangent = [outward[1], -outward[0]];
            let correction =
                ((radial_length - ROUTE_RADIUS_M) / ROUTE_RADIUS_M * 2.).clamp(-1., 1.);
            let heading = sub(tangent, mul(outward, correction));
            heading[0].atan2(heading[1])
        } else {
            self.yaw
        };
        let angular_error = wrap(desired_yaw - self.yaw);
        let max_turn = (MAX_TURN_RATE_RAD_S * dt).min(progress * 2.);
        let yaw_delta = (angular_error * (1. - (-6. * dt).exp())).clamp(-max_turn, max_turn);
        let new_yaw = wrap(self.yaw + yaw_delta);

        // Least-squares horizontal translation minimizes the displacement of
        // the same planted midpoint(s), including the continuous yaw change.
        // One support point is preserved exactly; dual support may conflict,
        // so report the actual residual instead of claiming perfect locking.
        let deltas: [V2; 2] =
            std::array::from_fn(|i| sub(rotate(old[i], self.yaw), rotate(current[i], new_yaw)));
        let mut delta = deltas[0];
        if n == 2 {
            delta = mul(add(delta, deltas[1]), 0.5);
        }
        let length = norm(delta);
        // Explicit discontinuity guard (e.g. cut to a different source pose).
        // Refuse the implausible displacement rather than conceal it by capping
        // the support error. Caller can reset placement at authored scene cuts.
        if length > MAX_STEP_SPEED_M_S * dt {
            self.stats.rejected_steps += 1;
            self.stats.support_slip_max_m = (0..n)
                .map(|i| norm(sub(rotate(old[i], self.yaw), rotate(current[i], self.yaw))))
                .fold(0., f64::max) as f32;
            return;
        }
        self.position = add(self.position, delta);
        self.yaw = new_yaw;
        self.distance += length;
        self.stats.speed_m_s = (length / dt) as f32;
        self.stats.distance_m = self.distance as f32;
        let mut sum_sq = 0.0;
        for d in deltas.into_iter().take(n) {
            let residual = norm(sub(d, delta));
            self.stats.support_slip_max_m = self.stats.support_slip_max_m.max(residual as f32);
            sum_sq += residual * residual;
        }
        if n == 2 {
            self.stats.dual_support_rms_m = (sum_sq / 2.).sqrt() as f32;
        }
    }
}

fn add(a: V2, b: V2) -> V2 {
    [a[0] + b[0], a[1] + b[1]]
}
fn sub(a: V2, b: V2) -> V2 {
    [a[0] - b[0], a[1] - b[1]]
}
fn mul(a: V2, scale: f64) -> V2 {
    [a[0] * scale, a[1] * scale]
}
fn norm(a: V2) -> f64 {
    a[0].hypot(a[1])
}
fn rotate(a: V2, yaw: f64) -> V2 {
    let (s, c) = yaw.sin_cos();
    [c * a[0] + s * a[1], -s * a[0] + c * a[1]]
}
fn wrap(a: f64) -> f64 {
    use std::f64::consts::{PI, TAU};
    (a + PI).rem_euclid(TAU) - PI
}

#[cfg(test)]
mod tests {
    use super::*;
    use rabbit_body::{BodyMotion, Detail};
    const DT: f32 = 1. / 120.;

    fn frame(step_count: u64, z: f32, contacts: [bool; 2]) -> SupportFrame {
        SupportFrame {
            feet: [[0.10, 0.08, z], [-0.10, 0.08, z]],
            contacts,
            step_count,
        }
    }
    fn enabled() -> WalkRoute {
        let mut route = WalkRoute::default();
        route.set_enabled(true);
        route
    }
    #[test]
    fn one_support_is_stationary_and_height_never_changes() {
        let mut route = enabled();
        let before = frame(2, 0.08, [true, false]);
        let after = frame(4, 0.076, [true, false]);
        let p = route.placement().world_point(before.feet[0]);
        route.advance(before, after, DT);
        let q = route.placement().world_point(after.feet[0]);
        assert!((p[0] - q[0]).abs() < 1e-6 && (p[2] - q[2]).abs() < 1e-6);
        assert_eq!(p[1], q[1]);
        assert!(route.placement().translation_m[2] > 0.);
        assert_eq!(route.placement().translation_m[1], 0.);
        assert_eq!(route.diagnostics().stable_support_count, 1);
    }
    #[test]
    fn dual_support_uses_true_least_squares_residual() {
        let mut route = enabled();
        let before = frame(2, 0.08, [true; 2]);
        let mut after = frame(4, 0.076, [true; 2]);
        after.feet[1][2] = 0.072;
        route.advance(before, after, DT);
        let d = route.diagnostics();
        assert_eq!(d.stable_support_count, 2);
        assert!((d.support_slip_max_m - 0.002).abs() < 1e-7);
        assert!((d.dual_support_rms_m - 0.002).abs() < 1e-7);
        assert!((route.placement().translation_m[2] - 0.006).abs() < 1e-7);
    }
    #[test]
    fn inactive_duplicate_airborne_and_reset_do_not_move() {
        let old = frame(2, 0.08, [true; 2]);
        let new = frame(4, 0.076, [true; 2]);
        let mut route = WalkRoute::default();
        route.advance(old, new, DT);
        assert_eq!(route.placement(), Placement::default());
        route.set_enabled(true);
        route.advance(old, new, DT);
        let p = route.placement();
        let d = route.diagnostics();
        route.advance(old, new, DT);
        assert_eq!(route.diagnostics(), d);
        route.advance(new, frame(6, 0.072, [false; 2]), DT);
        assert_eq!(route.placement(), p);
        assert_eq!(route.diagnostics().speed_m_s, 0.);
        route.set_enabled(false);
        route.advance(new, frame(8, 0.07, [true; 2]), DT);
        assert_eq!(route.placement(), p);
        route.reset();
        assert_eq!(route.placement(), Placement::default());
        assert_eq!(route.diagnostics(), RouteDiagnostics::default());
    }
    #[test]
    fn transform_roundtrip_and_long_route_remain_bounded() {
        let mut a = enabled();
        let mut b = enabled();
        for i in 0..15_000 {
            let before = frame(2 * i, 0.08, [true; 2]);
            let after = frame(2 * i + 2, 0.076, [true; 2]);
            a.advance(before, after, DT);
            b.advance(before, after, DT);
            let p = a.placement();
            assert!(
                norm([
                    p.translation_m[0] as f64 - ROUTE_RADIUS_M,
                    p.translation_m[2] as f64
                ]) < 2.1
            );
        }
        let p = a.placement();
        assert_eq!(p, b.placement());
        assert_eq!(a.diagnostics(), b.diagnostics());
        assert!(a.diagnostics().distance_m > 50.);
        let point = [0.12, 0.4, -0.07];
        let recovered = p.local_point(p.world_point(point));
        assert!(point
            .into_iter()
            .zip(recovered)
            .all(|(a, b)| (a - b).abs() < 2e-6));
    }
    #[test]
    fn actual_legacy_walk_moves_forward_and_preserves_canonical_support() {
        let mut rig = BodyRig::new(Detail::Far);
        let mut route = enabled();
        let mut max_slip = 0_f32;
        let mut max_radius = 0_f64;
        for i in 0..1_200 {
            let before = SupportFrame::from_rig(&rig);
            rig.advance(1. / 120., BodyMotion::Walk).unwrap();
            let after = SupportFrame::from_rig(&rig);
            route.advance(before, after, DT);
            let p = route.placement();
            max_radius = max_radius.max(norm([
                p.translation_m[0] as f64 - ROUTE_RADIUS_M,
                p.translation_m[2] as f64,
            ]));
            max_slip = max_slip.max(route.diagnostics().support_slip_max_m);
            if i == 119 {
                assert!(p.translation_m[2] > 0.2, "{p:?}");
            }
        }
        let d = route.diagnostics();
        assert_eq!(d.ticks, 1_200);
        assert!(d.grounded_ticks > 1_000);
        assert!(d.distance_m > 3., "{d:?}");
        assert!(max_radius < 2.1, "radius={max_radius}");
        assert!(max_slip < 0.014, "max_slip={max_slip}");
        println!(
            "actual_legacy_walk: {d:?}, max_slip={max_slip:.6} m, max_radius={max_radius:.4} m"
        );
    }
}

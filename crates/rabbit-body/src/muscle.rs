//! A scalar, quasi-static contractile element in series with a compliant tendon.
//! This is an original reduced-order bench, not an OpenSim implementation.
use std::f64::consts::FRAC_PI_2;

#[derive(Clone, Copy)]
pub(super) struct Actuator {
    pub moment_arm: f64, // signed: positive creates flexion
    pub optimal_fiber: f64,
    pub max_force: f64,
    pub reference_radius: f64,
}

pub(super) const FLEXOR: Actuator = Actuator {
    moment_arm: 0.035,
    optimal_fiber: 0.135,
    max_force: 650.,
    reference_radius: 0.029,
};
pub(super) const EXTENSOR: Actuator = Actuator {
    moment_arm: -0.024,
    optimal_fiber: 0.15,
    max_force: 520.,
    reference_radius: 0.024,
};

#[derive(Debug, Copy, Clone, Default)]
pub struct MuscleState {
    pub activation: f64,
    pub force_n: f64,
    pub fiber_length_m: f64,
    pub tendon_extension_m: f64,
    pub belly_radius_m: f64,
}

impl Actuator {
    // Smooth toe region + asymptotically linear slope in m/N.
    fn stretch(self, force: f64) -> f64 {
        force / 100_000.0 - 0.005 * (-force / 75.).exp_m1()
    }
    fn length(self, angle: f64, force: f64) -> f64 {
        self.optimal_fiber - self.moment_arm * (angle - FRAC_PI_2) - self.stretch(force)
    }
    fn capacity(self, length: f64) -> f64 {
        let deviation = (length / self.optimal_fiber - 1.) / 0.55;
        self.max_force * (-deviation * deviation).exp()
    }
    pub fn tick(self, previous: f64, requested_force: f64, angle: f64, dt: f64) -> MuscleState {
        let target =
            (requested_force / self.capacity(self.length(angle, requested_force))).clamp(0., 1.);
        let tau = if target > previous { 0.035 } else { 0.075 };
        let activation = previous + (target - previous) * (-(-dt / tau).exp_m1());
        // Fiber and tendon carry equal force. Bounded solve, independent of render FPS.
        let mut lo = 0.;
        let mut hi = activation * self.max_force;
        for _ in 0..28 {
            let f = (lo + hi) * 0.5;
            if f < activation * self.capacity(self.length(angle, f)) {
                lo = f;
            } else {
                hi = f;
            }
        }
        let force_n = (lo + hi) * 0.5;
        let fiber_length_m = self.length(angle, force_n);
        MuscleState {
            activation,
            force_n,
            fiber_length_m,
            tendon_extension_m: self.stretch(force_n),
            belly_radius_m: self.reference_radius * (self.optimal_fiber / fiber_length_m).sqrt(),
        }
    }
}

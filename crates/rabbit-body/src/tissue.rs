//! One deformation mode of a pressure-controlled Kelvin-Voigt foundation.
//! Parameters are authored engineering fixtures, NOT measured human constants.
#[derive(Default)]
pub(super) struct Patch {
    pub pressure_pa: f64,
    pub depth_m: f64,
}
impl Patch {
    pub fn advance(&mut self, dt: f64) {
        const THICKNESS_M: f64 = 0.008;
        const MODULUS_PA: f64 = 25_000.;
        const TAU_S: f64 = 0.09;
        let equilibrium = self.pressure_pa * THICKNESS_M / MODULUS_PA;
        // Exact solution of tau * d(depth)/dt + depth = pressure * h / E.
        self.depth_m += (equilibrium - self.depth_m) * (-(-dt / TAU_S).exp_m1());
    }
}

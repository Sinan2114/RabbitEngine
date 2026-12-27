//! Local, model-independent axisymmetric contact for an adjustable elastic band.
//! SI units. Authored reduced-order visual simulation, not a medical model.
//! Geometry is represented by equivalent circular cross-section radii supplied
//! by the caller; pressure is circumferential mean, not a pointwise stress map.
//! See docs/elastic-band.md for limitations and calibration references.
use serde_json::{json, Value};
use std::f32::consts::PI;

const N: usize = 257;
const FIXED_STEP_S: f64 = 1.0 / 240.0;
const COMPLIANCE_M_PER_PA: f32 = 1.8e-6;
const MAX_PRESSURE_PA: f32 = 12_000.0;
const LOADING_TIME_S: f64 = 0.12;
const RECOVERY_TIME_S: f64 = 0.28;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BandParams {
    /// Position along the material axis: zero ankle, one knee.
    pub position: f32,
    /// Full axial width, meters.
    pub width_m: f32,
    /// Rest circumference reduction relative to the unloaded center (0..=.5).
    pub tightness: f32,
    /// Hoop tension per unit engineering strain, newtons.
    pub stiffness_n: f32,
}
impl Default for BandParams {
    fn default() -> Self {
        Self {
            position: 0.5,
            width_m: 0.035,
            tightness: 0.18,
            stiffness_n: 30.0,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BandMetrics {
    pub pressure_pa: f32,
    /// Current signed compression, clamped to positive, at band center.
    pub indentation_m: f32,
    pub strain: f32,
    pub tension_n: f32,
    /// Scalar integral of nominal normal load (not vector resultant).
    pub contact_force_n: f32,
    /// Signed volume discrepancy of the sampled equivalent circular sections.
    pub volume_change_m3: f32,
    pub rest_circumference_m: f32,
    pub current_circumference_m: f32,
    pub max_indentation_m: f32,
    pub max_bulge_m: f32,
}
impl BandMetrics {
    pub fn json(self) -> Value {
        json!({
            "pressure_pa": self.pressure_pa,
            "indentation_m": self.indentation_m,
            "strain": self.strain,
            "tension_n": self.tension_n,
            "contact_force_n": self.contact_force_n,
            "volume_change_m3": self.volume_change_m3,
            "rest_circumference_m": self.rest_circumference_m,
            "current_circumference_m": self.current_circumference_m,
            "max_indentation_m": self.max_indentation_m,
            "max_bulge_m": self.max_bulge_m
        })
    }
}

/// Fixed-size material-coordinate state. Stores section area changes divided
/// by pi so that a linear, damped displacement evolution maintains the
/// volume-balanced target under sliding and release.
pub struct BandSolver {
    length_m: f32,
    radii: [f32; N],
    area_delta: [f32; N],
    carry_s: f64,
    metrics: BandMetrics,
}

fn lerp_sample(values: &[f32; N], t: f32) -> f32 {
    if !t.is_finite() {
        return 0.0;
    }
    let u = t.clamp(0.0, 1.0) * (N - 1) as f32;
    let i = (u as usize).min(N - 2);
    values[i] + (values[i + 1] - values[i]) * (u - i as f32)
}
fn smooth(x: f32) -> f32 {
    let x = x.clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}
fn max_depth(radius: f32) -> f32 {
    (0.25 * radius).min(0.018)
}
fn max_bulge(radius: f32) -> f32 {
    (0.18 * radius).min(0.012)
}
fn area_change(radius: f32, delta: f32) -> f32 {
    delta * (2.0 * radius + delta)
}
fn radial_change(radius: f32, area_delta: f32) -> f32 {
    // Algebraic form avoids subtracting nearly equal radii on recovery.
    area_delta / ((radius * radius + area_delta).max(0.0).sqrt() + radius)
}

impl BandSolver {
    pub fn new(length_m: f32, radius: impl Fn(f32) -> f32) -> Result<Self, String> {
        if !(0.10..=0.80).contains(&length_m) {
            return Err("elastic band axis length must be 0.10..=0.80 m".into());
        }
        let radii = std::array::from_fn(|i| radius(i as f32 / (N - 1) as f32));
        if !radii.iter().all(|r| (0.015..=0.15).contains(r)) {
            return Err("elastic band section radii must be 0.015..=0.15 m".into());
        }
        Ok(Self {
            length_m,
            radii,
            area_delta: [0.0; N],
            carry_s: 0.0,
            metrics: BandMetrics::default(),
        })
    }

    pub fn length_m(&self) -> f32 {
        self.length_m
    }
    pub fn rest_radius_m(&self, t: f32) -> f32 {
        lerp_sample(&self.radii, t)
    }
    pub fn radial_offset_m(&self, t: f32) -> f32 {
        if !t.is_finite() {
            return 0.0;
        }
        radial_change(self.rest_radius_m(t), lerp_sample(&self.area_delta, t))
    }
    pub fn metrics(&self) -> BandMetrics {
        self.metrics
    }
    pub fn reset(&mut self) {
        self.area_delta.fill(0.0);
        self.carry_s = 0.0;
        self.metrics = BandMetrics::default();
    }

    fn validate(&self, p: BandParams, dt: f32) -> Result<(), String> {
        if !(0.0..=1.0).contains(&p.position)
            || !(0.008..=0.12_f32.min(self.length_m * 0.5)).contains(&p.width_m)
            || !(0.0..=0.5).contains(&p.tightness)
            || !(0.0..=120.0).contains(&p.stiffness_n)
            || !(0.0..=0.25).contains(&dt)
        {
            return Err(
                "elastic band position/tightness/width/stiffness or timestep out of bounds".into(),
            );
        }
        Ok(())
    }

    /// Hoop strain relative to the prescribed rest circumference at this
    /// position. Fit changes with movement along the anatomical axis when
    /// the editor changes the rest circumference reduction control.
    fn hoop(p: BandParams, unloaded_r: f32, r: f32) -> (f32, f32, f32) {
        let rest_r = unloaded_r * (1.0 - p.tightness);
        // Zero tightness explicitly releases the grip even when tissue is
        // still recovering or locally bulged from an earlier contact.
        if p.tightness == 0.0 || p.stiffness_n == 0.0 {
            return (0.0, 0.0, 0.0);
        }
        let strain = ((r - rest_r) / rest_r).max(0.0);
        // A capped visual tension law; retain exact tension/pressure relation
        // even at the numerical safety limit.
        let tension = (p.stiffness_n * strain).min(MAX_PRESSURE_PA * p.width_m * r);
        (strain, tension, tension / (p.width_m * r))
    }

    /// Solve the scalar series-compliance equilibrium: hoop pressure equals
    /// bounded skin indentation divided by an authored compliance. At the
    /// displacement limit the remaining load is resisted by a rigid support.
    fn center_depth(p: BandParams, radius: f32) -> f32 {
        let mut lo = 0.0;
        let mut hi = max_depth(radius);
        for _ in 0..24 {
            let d = 0.5 * (lo + hi);
            let (_, _, pressure) = Self::hoop(p, radius, radius - d);
            if d < (pressure * COMPLIANCE_M_PER_PA).min(max_depth(radius)) {
                lo = d;
            } else {
                hi = d;
            }
        }
        (lo + hi) * 0.5
    }

    fn target(&self, p: BandParams) -> [f32; N] {
        let mut a = [0.0; N];
        if p.tightness == 0.0 || p.stiffness_n == 0.0 {
            return a;
        }
        let d = Self::center_depth(p, self.rest_radius_m(p.position));
        let half = p.width_m * 0.5;
        let feather = (p.width_m * 0.24).clamp(0.002, 0.008);
        // The band comprises a flat core and smooth tapered edges. Two
        // broad, smoothly vanishing flank lobes receive displaced volume.
        let flank = (p.width_m * 1.35).clamp(0.018, 0.12);
        let mut weights = [0.0; N];
        let mut negative = 0.0;
        let mut capacity = 0.0;
        for i in 0..N {
            let t = i as f32 / (N - 1) as f32;
            let dist = ((t - p.position) * self.length_m).abs();
            let contact = smooth((half + feather - dist) / (2.0 * feather));
            let x = ((dist - half - feather) / flank).clamp(0.0, 1.0);
            let shoulder = (4.0 * x * (1.0 - x)).powi(2);
            let radius = self.radii[i];
            a[i] = area_change(radius, -d.min(max_depth(radius)) * contact);
            // Quadrature (trapezoidal endpoints), preserving the same
            // discrete integral in the correction and reported metric.
            let q = Self::quad_weight(i);
            negative -= q * a[i];
            weights[i] = shoulder * area_change(radius, max_bulge(radius));
            capacity += q * weights[i];
        }
        // If a flank lies outside the segment or cannot hold enough volume,
        // report the residual honestly rather than forcing large bulges.
        if capacity > 0.0 {
            let scale = (negative / capacity).min(1.0);
            for (target, weight) in a.iter_mut().zip(weights) {
                *target += scale * weight;
            }
        }
        a
    }

    fn quad_weight(i: usize) -> f32 {
        if i == 0 || i == N - 1 {
            0.5
        } else {
            1.0
        }
    }

    /// Prescribed ring moves through material coordinates. Existing local
    /// shape relaxes toward the new balanced target rather than teleporting.
    /// No allocations, stable exponential integration at 240 Hz.
    pub fn step(&mut self, p: BandParams, dt_s: f32) -> Result<(), String> {
        self.validate(p, dt_s)?;
        self.carry_s += f64::from(dt_s);
        // The tiny epsilon accommodates f32 representations of 1/240 s.
        let steps = ((self.carry_s + 1e-9) / FIXED_STEP_S).floor();
        if steps >= 1.0 {
            self.carry_s = (self.carry_s - steps * FIXED_STEP_S).max(0.0);
            let target = self.target(p);
            let tau = if p.tightness == 0.0 || p.stiffness_n == 0.0 {
                RECOVERY_TIME_S
            } else {
                LOADING_TIME_S
            };
            // Exact repeated step for the same target. This retains a fixed
            // material-state clock without wasteful per-substep recalculation.
            let alpha = (1.0 - (-steps * FIXED_STEP_S / tau).exp()) as f32;
            for (current, goal) in self.area_delta.iter_mut().zip(target) {
                *current += alpha * (goal - *current);
            }
            if p.tightness == 0.0 || p.stiffness_n == 0.0 {
                // Very small residuals become exact zero (sub-micrometer).
                for (i, a) in self.area_delta.iter_mut().enumerate() {
                    if a.abs() < self.radii[i] * 1e-8 {
                        *a = 0.0;
                    }
                }
            }
        }
        let unloaded_r = self.rest_radius_m(p.position);
        let delta = self.radial_offset_m(p.position);
        let r = unloaded_r + delta;
        let (strain, tension, pressure) = Self::hoop(p, unloaded_r, r);
        let mut volume = 0.0;
        let mut max_indentation: f32 = 0.0;
        let mut max_bulge_: f32 = 0.0;
        for i in 0..N {
            let a = self.area_delta[i];
            volume += a * Self::quad_weight(i);
            let q = radial_change(self.radii[i], a);
            max_indentation = max_indentation.max(-q);
            max_bulge_ = max_bulge_.max(q);
        }
        self.metrics = BandMetrics {
            pressure_pa: pressure,
            indentation_m: (-delta).max(0.0),
            strain,
            tension_n: tension,
            contact_force_n: pressure * 2.0 * PI * r * p.width_m,
            volume_change_m3: volume * PI * self.length_m / (N - 1) as f32,
            rest_circumference_m: 2.0 * PI * unloaded_r * (1.0 - p.tightness),
            current_circumference_m: 2.0 * PI * r,
            max_indentation_m: max_indentation,
            max_bulge_m: max_bulge_,
        };
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn solver() -> BandSolver {
        BandSolver::new(0.36, |t| 0.035 + 0.025 * (t * PI / 2.0).sin()).unwrap()
    }
    fn settle(s: &mut BandSolver, p: BandParams) {
        for _ in 0..120 {
            s.step(p, 1.0 / 60.0).unwrap();
        }
    }
    #[test]
    fn unloaded_exact_parity_and_reset() {
        let mut s = solver();
        settle(
            &mut s,
            BandParams {
                tightness: 0.0,
                ..Default::default()
            },
        );
        assert!(s.area_delta.iter().all(|a| *a == 0.0));
        assert_eq!(s.metrics().pressure_pa, 0.0);
        settle(&mut s, BandParams::default());
        s.reset();
        assert_eq!(s.radial_offset_m(0.5), 0.0);
        assert!(s.area_delta.iter().all(|a| *a == 0.0));
    }
    #[test]
    fn tighter_band_increases_pressure_and_indentation() {
        let mut last = BandMetrics::default();
        for tightness in [0.05, 0.10, 0.18, 0.30] {
            let mut s = solver();
            let p = BandParams {
                tightness,
                ..Default::default()
            };
            settle(&mut s, p);
            let m = s.metrics();
            assert!(m.pressure_pa > last.pressure_pa);
            assert!(m.indentation_m > last.indentation_m);
            let r = m.current_circumference_m / (2.0 * PI);
            assert!((m.tension_n / (r * p.width_m) - m.pressure_pa).abs() < 0.001);
            assert!((m.indentation_m - COMPLIANCE_M_PER_PA * m.pressure_pa).abs() < 2e-6);
            assert!(m.max_bulge_m > 0.0);
            assert!(m.volume_change_m3.abs() < 5e-9);
            last = m;
        }
    }
    #[test]
    fn sliding_leaves_recovering_old_contact() {
        let mut s = solver();
        let mut p = BandParams {
            position: 0.25,
            ..Default::default()
        };
        settle(&mut s, p);
        let before = s.radial_offset_m(0.25);
        p.position = 0.8;
        s.step(p, 1.0 / 60.0).unwrap();
        let moved = s.radial_offset_m(0.25);
        assert!(moved < 0.0 && moved > before);
        assert!(s.radial_offset_m(0.8) < 0.0);
        settle(&mut s, p);
        assert!(s.radial_offset_m(0.25).abs() < 1e-8);
        p.tightness = 0.0;
        s.step(p, 1.0 / 60.0).unwrap();
        assert_eq!(s.metrics().pressure_pa, 0.0);
        assert!(s.radial_offset_m(0.8) < 0.0);
        for _ in 0..36 {
            s.step(p, 0.25).unwrap();
        }
        assert!(s.area_delta.iter().all(|a| *a == 0.0));
    }
    #[test]
    fn fixed_clock_matches_30_60_120_hz() {
        let mut states = Vec::new();
        for hz in [30, 60, 120] {
            let mut s = solver();
            let mut p = BandParams::default();
            for sec in 0..3 {
                p.position = [0.4, 0.7, 0.7][sec];
                if sec == 2 {
                    p.tightness = 0.0;
                }
                for _ in 0..hz {
                    s.step(p, 1.0 / hz as f32).unwrap();
                }
            }
            states.push(s.area_delta);
        }
        for state in &states[1..] {
            for (a, b) in state.iter().zip(states[0]) {
                assert!((*a - b).abs() < 2e-9);
            }
        }
    }
    #[test]
    fn bounded_under_extreme_motion_and_invalid_inputs() {
        let mut s = solver();
        assert!(s
            .step(
                BandParams {
                    position: f32::NAN,
                    ..Default::default()
                },
                0.02
            )
            .is_err());
        assert!(s.step(BandParams::default(), -0.02).is_err());
        assert!(s.area_delta.iter().all(|a| *a == 0.0));
        for i in 0..200 {
            let p = BandParams {
                position: (i as f32 * 0.14).sin() * 0.5 + 0.5,
                width_m: 0.12,
                tightness: 0.5,
                stiffness_n: 120.0,
            };
            s.step(p, 0.03).unwrap();
            let m = s.metrics();
            assert!((0.0..=MAX_PRESSURE_PA + 0.01).contains(&m.pressure_pa));
            assert!(m.volume_change_m3.is_finite());
            for n in 0..N {
                let r = s.radii[n];
                let d = radial_change(r, s.area_delta[n]);
                assert!(d >= -max_depth(r) - 1e-6);
                assert!(d <= max_bulge(r) + 1e-6);
                assert!(r + d > 0.0);
            }
        }
    }
}

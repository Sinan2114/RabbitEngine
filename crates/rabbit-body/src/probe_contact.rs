//! Isolated material-coordinate contact fixture for neutral tissue inspection.
//! A bounded engineering approximation, not the modal full-body solver and not a clinical model.
use serde_json::{json, Value};
use std::f32::consts::{PI, TAU};
const R: usize = 121;
const A: usize = 96;
const N: usize = R * A;
const H: f64 = 1. / 240.;
const MAX_RADIAL: f32 = 0.012;
const MAX_AXIAL: f32 = 0.004;
const K_SKIN: f32 = 1600.; // authored local effective N/m, not calibrated tissue modulus
const K_PAD: f32 = 3200.;
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ProbeAction {
    Press,
    Pull,
    Pinch,
    Tap,
    #[default]
    Release,
}
impl ProbeAction {
    pub fn name(self) -> &'static str {
        match self {
            Self::Press => "press",
            Self::Pull => "pull",
            Self::Pinch => "pinch",
            Self::Tap => "tap",
            Self::Release => "release",
        }
    }
    pub fn parse(s: &str) -> Result<Self, String> {
        match s {
            "press" => Ok(Self::Press),
            "pull" => Ok(Self::Pull),
            "pinch" => Ok(Self::Pinch),
            "tap" => Ok(Self::Tap),
            "release" => Ok(Self::Release),
            _ => Err("unknown probe action".into()),
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProbeParams {
    pub position: f32,
    pub angle_rad: f32,
    pub action: ProbeAction,
    pub depth_m: f32,
    pub radius_m: f32,
    pub duration_s: f32,
    pub spacing_m: f32,
    pub strength_n: f32,
}
impl Default for ProbeParams {
    fn default() -> Self {
        Self {
            position: 0.52,
            angle_rad: PI / 2.,
            action: ProbeAction::Release,
            depth_m: 0.008,
            radius_m: 0.018,
            duration_s: 1.6,
            spacing_m: 0.053,
            strength_n: 14.,
        }
    }
}
impl ProbeParams {
    pub fn validate(self) -> Result<(), String> {
        if !(0.15..=0.85).contains(&self.position)
            || !(-PI..=PI).contains(&self.angle_rad)
            || !(0.0..=0.012).contains(&self.depth_m)
            || !(0.009..=0.025).contains(&self.radius_m)
            || !(0.08..=3.).contains(&self.duration_s)
            || !(0.025..=0.075).contains(&self.spacing_m)
            || !(0.0..=20.).contains(&self.strength_n)
        {
            return Err("probe parameters out of range".into());
        }
        Ok(())
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub struct Offset {
    pub radial_m: f32,
    pub axial_m: f32,
}
#[derive(Clone, Copy, Debug)]
pub struct Tip {
    pub t: f32,
    pub angle_rad: f32,
    pub radius_m: f32,
    pub approach_m: f32,
    pub normal_n: f32,
    pub traction_n: f32,
    pub shear_n: f32,
}
impl Default for Tip {
    fn default() -> Self {
        Self {
            t: 0.5,
            angle_rad: PI / 2.,
            radius_m: 0.018,
            approach_m: -0.02,
            normal_n: 0.,
            traction_n: 0.,
            shear_n: 0.,
        }
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub struct ProbeMetrics {
    pub normal_force_n: f32,
    pub traction_force_n: f32,
    pub contact_area_m2: f32,
    pub min_gap_m: f32,
    pub max_indentation_m: f32,
    pub max_lift_m: f32,
    pub max_shear_m: f32,
    pub near_limit: bool,
    pub active_tips: u32,
    pub action_elapsed_s: f32,
    pub active: bool,
    pub impulse_ns: f32,
    pub opposed_shear_residual_n: f32,
}
impl ProbeMetrics {
    pub fn json(self) -> Value {
        json!({"normal_force_n":self.normal_force_n,"traction_force_n":self.traction_force_n,
"contact_area_m2":self.contact_area_m2,"min_gap_m":self.min_gap_m,"max_indentation_m":self.max_indentation_m,
"max_lift_m":self.max_lift_m,"max_shear_m":self.max_shear_m,"near_limit":self.near_limit,"active_tips":self.active_tips,
"action_elapsed_s":self.action_elapsed_s,"active":self.active,"impulse_ns":self.impulse_ns,"opposed_shear_residual_n":self.opposed_shear_residual_n})
    }
}
fn blend(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}
fn smooth01(x: f32) -> f32 {
    let x = x.clamp(0., 1.);
    x * x * (3. - 2. * x)
}
fn kernel(d: f32, r: f32) -> f32 {
    let q = (d / r).powi(2);
    (1. - q).max(0.).powi(3)
}
pub struct ProbeSolver {
    length: f32,
    radii: [f32; R],
    field: Vec<Offset>,
    weights: Vec<[f32; 5]>,
    carry: f64,
    ticks: u32,
    params: ProbeParams,
    tips: [Tip; 2],
    count: usize,
    metrics: ProbeMetrics,
    latched: bool,
}
impl ProbeSolver {
    pub fn new(length_m: f32, radius: impl Fn(f32) -> f32) -> Result<Self, String> {
        let radii = std::array::from_fn(|i| radius(i as f32 / (R - 1) as f32));
        if !(0.14..=0.65).contains(&length_m) || !radii.iter().all(|r| (0.015..=0.15).contains(r)) {
            return Err("invalid probe substrate".into());
        }
        let mut s = Self {
            length: length_m,
            radii,
            field: vec![Offset::default(); N],
            weights: vec![[0.; 5]; N],
            carry: 0.,
            ticks: 0,
            params: Default::default(),
            tips: [Tip::default(); 2],
            count: 1,
            metrics: Default::default(),
            latched: false,
        };
        s.trigger(ProbeParams::default())?;
        Ok(s)
    }
    pub fn trigger(&mut self, p: ProbeParams) -> Result<(), String> {
        p.validate()?;
        self.params = p;
        self.ticks = 0;
        self.latched = false;
        self.count = if p.action == ProbeAction::Pinch { 2 } else { 1 };
        self.metrics.action_elapsed_s = 0.;
        self.metrics.active = p.action != ProbeAction::Release;
        self.metrics.impulse_ns = 0.;
        self.update_tips();
        if p.action != ProbeAction::Release {
            self.cache_weights();
        }
        Ok(())
    }
    pub fn reset(&mut self) {
        self.field.fill(Offset::default());
        self.carry = 0.;
        self.ticks = 0;
        self.latched = false;
        self.params.action = ProbeAction::Release;
        self.count = 1;
        self.metrics = Default::default();
        self.update_tips();
    }
    pub fn tips(&self) -> &[Tip] {
        &self.tips[..self.count]
    }
    pub fn metrics(&self) -> ProbeMetrics {
        self.metrics
    }
    pub fn params(&self) -> ProbeParams {
        self.params
    }
    pub fn offset(&self, t: f32, angle: f32) -> Offset {
        if !t.is_finite() || !angle.is_finite() {
            return Offset::default();
        }
        let y = t.clamp(0., 1.) * (R - 1) as f32;
        let x = angle.rem_euclid(TAU) / TAU * A as f32;
        let y0 = (y.floor() as usize).min(R - 1);
        let x0 = x.floor() as usize % A;
        let y1 = (y0 + 1).min(R - 1);
        let x1 = (x0 + 1) % A;
        let [a, b, c, d] = [
            self.field[y0 * A + x0],
            self.field[y0 * A + x1],
            self.field[y1 * A + x0],
            self.field[y1 * A + x1],
        ];
        let bil = |a, b, c, d| blend(blend(a, b, x.fract()), blend(c, d, x.fract()), y.fract());
        Offset {
            radial_m: bil(a.radial_m, b.radial_m, c.radial_m, d.radial_m),
            axial_m: bil(a.axial_m, b.axial_m, c.axial_m, d.axial_m),
        }
    }
    fn update_tips(&mut self) {
        let p = self.params;
        let duration = if p.action == ProbeAction::Tap {
            p.duration_s.min(0.20)
        } else {
            p.duration_s
        };
        let now = self.ticks as f32 * H as f32;
        let active = p.action != ProbeAction::Release
            && now < duration
            && p.depth_m > 0.
            && p.strength_n > 0.;
        let ramp = (duration * 0.22).clamp(0.018, 0.16);
        let rise = smooth01(now / ramp);
        let mut overlap = -0.018;
        let mut pull = 0.;
        let mut inward = 0.;
        if active {
            match p.action {
                ProbeAction::Press => overlap = blend(-0.006, p.depth_m, rise),
                ProbeAction::Tap => {
                    overlap = (PI * (now / duration)).sin().max(0.) * p.depth_m - 0.002
                }
                ProbeAction::Pull => {
                    // Only retain a temporary virtual non-slip grip after actual preload.
                    let preload = (duration * 0.35).max(ramp);
                    if now <= preload {
                        overlap = blend(-0.004, p.depth_m * 0.40, rise);
                    } else if self.latched {
                        pull = p.depth_m
                            * 0.8
                            * smooth01((now - preload) / (duration - preload).max(0.02));
                        overlap = -pull;
                    }
                }
                ProbeAction::Pinch => {
                    overlap = blend(-0.004, p.depth_m * 0.65, rise);
                    inward =
                        (p.spacing_m * 0.12).min(MAX_AXIAL) * smooth01((now - ramp) / (ramp * 1.1));
                }
                ProbeAction::Release => {}
            }
        }
        let mut sum = (0., 0., 0., f32::INFINITY, 0u32, 0.);
        for i in 0..self.count {
            let sign = if i == 0 { 1. } else { -1. };
            let t = if self.count == 2 {
                p.position - sign * p.spacing_m / (2. * self.length)
            } else {
                p.position
            };
            let d = self.offset(t, p.angle_rad);
            let radius = if self.count == 2 {
                p.radius_m.min(p.spacing_m * 0.44)
            } else {
                p.radius_m
            };
            let area_scale = (radius / 0.018).powi(2);
            let k_pad = K_PAD * area_scale;
            let k_skin = K_SKIN * area_scale;
            let cap = p.strength_n / self.count as f32;
            let gap = -overlap - d.radial_m;
            let f = if active && pull <= 0. {
                (-gap * k_pad).max(0.).min(cap)
            } else {
                0.
            };
            if p.action == ProbeAction::Pull && f > 0.05 {
                self.latched = true;
            }
            let tf = if active && self.latched && pull > 0. {
                ((pull - d.radial_m) * k_pad).clamp(0., cap.min(k_skin * MAX_RADIAL))
            } else {
                0.
            };
            // Identical/opposed tangential load in the two-tip fixture. A press preload is required.
            let shear = if self.count == 2 && f > 0. {
                sign * (inward * k_skin)
                    .min((cap - f).max(0.))
                    .min(cap * 0.35)
                    .min(f * 0.55)
            } else {
                0.
            };
            let contact = (f > 0.0001 || tf > 0.0001) as u32;
            sum.0 += f;
            sum.1 += tf + shear.abs();
            sum.2 += PI * radius * radius * contact as f32;
            sum.3 = sum.3.min(gap.max(0.));
            sum.4 += contact;
            sum.5 += shear;
            self.tips[i] = Tip {
                t,
                angle_rad: p.angle_rad,
                radius_m: radius,
                approach_m: overlap,
                normal_n: f,
                traction_n: tf,
                shear_n: shear,
            };
        }
        // Match opposed tangential forces exactly, even if prior history changes the two normal loads.
        if self.count == 2 {
            let s = self.tips[0].shear_n.abs().min(self.tips[1].shear_n.abs());
            sum.1 = 2. * s;
            sum.5 = 0.;
            self.tips[0].shear_n = s;
            self.tips[1].shear_n = -s;
        }
        self.metrics.normal_force_n = sum.0;
        self.metrics.traction_force_n = sum.1;
        self.metrics.contact_area_m2 = sum.2;
        self.metrics.min_gap_m = sum.3;
        self.metrics.active_tips = sum.4;
        self.metrics.action_elapsed_s = now.min(duration);
        self.metrics.active = active;
        self.metrics.opposed_shear_residual_n = sum.5;
        self.metrics.near_limit = active && (sum.0 + sum.1 >= p.strength_n * 0.96);
    }
    // Geometry and footprint remain fixed in material coordinates for one
    // action. Cache the exact same compact kernels, not a decimated surrogate.
    fn cache_weights(&mut self) {
        let p = self.params;
        for row in 0..R {
            let t = row as f32 / (R - 1) as f32;
            for a in 0..A {
                let angle = TAU * a as f32 / A as f32;
                let v = &mut self.weights[row * A + a];
                *v = [0.; 5];
                for (i, tip) in self.tips[..self.count].iter().enumerate() {
                    let dy = (t - tip.t) * self.length;
                    if dy.abs() > tip.radius_m * 2.7 {
                        continue;
                    }
                    let arc = (angle - tip.angle_rad + PI).rem_euclid(TAU) - PI;
                    let d = (dy * dy + (arc * self.radii[row]).powi(2)).sqrt();
                    let w = kernel(d, tip.radius_m * 2.);
                    v[2 * i] = w;
                    v[2 * i + 1] = (kernel(d, tip.radius_m * 2.7) - w).max(0.);
                }
                if self.count == 2 {
                    let dy = (t - p.position) * self.length;
                    let arc = (angle - p.angle_rad + PI).rem_euclid(TAU) - PI;
                    let d = (dy * dy + (arc * self.radii[row]).powi(2)).sqrt();
                    v[4] = kernel(d, p.radius_m * 1.4);
                }
            }
        }
    }
    fn tick(&mut self) {
        self.ticks = self.ticks.saturating_add(1);
        self.update_tips();
        self.metrics.impulse_ns += self.metrics.normal_force_n * H as f32;
        let mut max_i: f32 = 0.;
        let mut max_l: f32 = 0.;
        let mut max_s: f32 = 0.;
        // Bounded material-coordinate reduced-order target. No force is applied outside a compact neighborhood.
        let alpha = 1. - (-H / if self.metrics.active { 0.085 } else { 0.25 }).exp() as f32;
        let mut force = [[0.; 3]; 2];
        for (i, tip) in self.tips[..self.count].iter().enumerate() {
            let k = K_SKIN * (tip.radius_m / 0.018).powi(2);
            let press = tip.normal_n / k;
            let traction = tip.traction_n / k;
            force[i] = [-press + traction, press * 0.20, tip.shear_n / k];
        }
        let midpoint = self.tips[0].shear_n.abs() / K_SKIN * 0.9;
        for row in 0..R {
            for a in 0..A {
                let mut target = Offset::default();
                if self.metrics.active_tips > 0 {
                    let v = self.weights[row * A + a];
                    for (i, coeff) in force[..self.count].iter().enumerate() {
                        target.radial_m += coeff[0] * v[i * 2] + coeff[1] * v[i * 2 + 1];
                        target.axial_m += coeff[2] * v[i * 2];
                    }
                    if self.count == 2 {
                        target.radial_m += midpoint * v[4];
                    }
                }
                let old = &mut self.field[row * A + a];
                let limit = MAX_RADIAL.min(self.radii[row] * 0.22);
                old.radial_m = blend(old.radial_m, target.radial_m.clamp(-limit, limit), alpha);
                old.axial_m = blend(
                    old.axial_m,
                    target.axial_m.clamp(-MAX_AXIAL, MAX_AXIAL),
                    alpha,
                );
                if old.radial_m.abs() < 1e-8 {
                    old.radial_m = 0.;
                }
                if old.axial_m.abs() < 1e-8 {
                    old.axial_m = 0.;
                }
                max_i = max_i.max(-old.radial_m);
                max_l = max_l.max(old.radial_m);
                max_s = max_s.max(old.axial_m.abs());
            }
        }
        self.metrics.max_indentation_m = max_i;
        self.metrics.max_lift_m = max_l;
        self.metrics.max_shear_m = max_s;
        self.metrics.near_limit |=
            max_i >= MAX_RADIAL * 0.95 || max_l >= MAX_RADIAL * 0.95 || max_s >= MAX_AXIAL * 0.95;
        let limited = self.metrics.near_limit;
        self.update_tips();
        self.metrics.near_limit |= limited;
    }
    pub fn step(&mut self, dt: f32) -> Result<(), String> {
        if !(0.0..=0.25).contains(&dt) {
            return Err("probe dt: 0..=.25".into());
        }
        self.carry += dt as f64;
        while self.carry + 1e-9 >= H {
            self.carry = (self.carry - H).max(0.);
            self.tick();
        }
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn s() -> ProbeSolver {
        ProbeSolver::new(0.4, |_| 0.055).unwrap()
    }
    fn run(s: &mut ProbeSolver, n: u32, hz: f32) {
        for _ in 0..n {
            s.step(1. / hz).unwrap()
        }
    }
    fn p(a: ProbeAction) -> ProbeParams {
        ProbeParams {
            action: a,
            ..Default::default()
        }
    }
    #[test]
    fn no_contact_exact_and_reset() {
        let mut s = s();
        run(&mut s, 60, 60.);
        assert_eq!(s.metrics().max_indentation_m, 0.);
        s.trigger(ProbeParams {
            depth_m: 0.,
            ..p(ProbeAction::Press)
        })
        .unwrap();
        run(&mut s, 60, 60.);
        assert_eq!(s.metrics().normal_force_n, 0.);
        assert_eq!(s.metrics().max_indentation_m, 0.);
    }
    #[test]
    fn press_hold_release() {
        let mut s = s();
        s.trigger(p(ProbeAction::Press)).unwrap();
        run(&mut s, 48, 60.);
        let m = s.metrics();
        assert!(m.normal_force_n > 0.1 && m.max_indentation_m > 0.001 && m.contact_area_m2 > 0.);
        s.trigger(p(ProbeAction::Release)).unwrap();
        run(&mut s, 1, 60.);
        assert_eq!(s.metrics().normal_force_n, 0.);
        assert!(s.metrics().max_indentation_m > 0.);
        run(&mut s, 240, 60.);
        assert!(s.metrics().max_indentation_m < 1e-6);
    }
    #[test]
    fn pull_and_opposed_pinch() {
        let mut s = s();
        s.trigger(p(ProbeAction::Pull)).unwrap();
        run(&mut s, 80, 60.);
        assert!(s.metrics().traction_force_n > 0. && s.metrics().max_lift_m > 0.0005);
        s.reset();
        s.trigger(p(ProbeAction::Pinch)).unwrap();
        run(&mut s, 60, 60.);
        let m = s.metrics();
        assert_eq!(m.active_tips, 2);
        assert!(m.max_shear_m > 0.0001);
        assert!(m.opposed_shear_residual_n.abs() < 1e-8);
    }
    #[test]
    fn fixed_tick_tap_repeatability() {
        let mut ms = Vec::new();
        for hz in [30., 60., 120.] {
            let mut s = s();
            s.trigger(ProbeParams {
                duration_s: 0.18,
                ..p(ProbeAction::Tap)
            })
            .unwrap();
            run(&mut s, hz as u32, hz);
            ms.push(s.metrics());
        }
        assert!(ms[0].impulse_ns > 0.);
        for m in &ms[1..] {
            assert!((m.impulse_ns - ms[0].impulse_ns).abs() < 2e-6);
            assert!((m.max_indentation_m - ms[0].max_indentation_m).abs() < 2e-7);
        }
    }
    #[test]
    fn finite_caps() {
        let mut s = s();
        for a in [
            ProbeAction::Press,
            ProbeAction::Pull,
            ProbeAction::Pinch,
            ProbeAction::Tap,
        ] {
            s.trigger(ProbeParams {
                action: a,
                position: 0.15,
                angle_rad: PI,
                radius_m: 0.009,
                depth_m: 0.012,
                strength_n: 20.,
                spacing_m: 0.075,
                ..Default::default()
            })
            .unwrap();
            for _ in 0..100 {
                s.step(0.02).unwrap();
                let m = s.metrics();
                assert!(
                    m.normal_force_n <= 20.
                        && m.traction_force_n <= 20.
                        && m.max_lift_m <= MAX_RADIAL
                        && m.max_indentation_m <= MAX_RADIAL
                        && m.max_shear_m <= MAX_AXIAL
                )
            }
        }
    }
}

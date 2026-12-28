//! Reduced membrane over a sampled support. One unilateral normal
//! degree of freedom per sample, periodic in angle and pinned at both hems.
//! Tuned for a roughly 2 mm grid. This is separate from the free XPBD shell.
pub const COLUMNS: usize = 160;
pub const ROWS: usize = 181;
pub const HZ: f32 = 120.;
pub const LIMIT_M: f32 = 0.07;

pub struct Sleeve {
    lift: Vec<f32>,
    velocity: Vec<f32>,
    grab: Option<(usize, usize, f32)>,
    holes: Vec<bool>,
    broken: usize,
    wet_mass_ratio: Vec<f32>,
    support_normal_y: Vec<f32>,
}
impl Default for Sleeve {
    fn default() -> Self {
        Self {
            lift: vec![0.; ROWS * COLUMNS],
            velocity: vec![0.; ROWS * COLUMNS],
            grab: None,
            holes: vec![false; ROWS * COLUMNS],
            broken: 0,
            wet_mass_ratio: vec![0.; ROWS * COLUMNS],
            support_normal_y: vec![0.; ROWS * COLUMNS],
        }
    }
}
impl Sleeve {
    pub fn heights(&self) -> &[f32] {
        &self.lift
    }
    pub fn release(&mut self) {
        self.grab = None;
    }
    pub fn broken_nodes(&self) -> usize {
        self.broken
    }
    pub fn holes(&self) -> &[bool] {
        &self.holes
    }
    /// Stylized run in the knit under overextension. Broken samples lose
    /// both their incident edges and their ability to accept new grips.
    pub fn rupture(&mut self) -> bool {
        let Some((c, r, _)) = self.grab else {
            return false;
        };
        if self.lift[r * COLUMNS + c] < 0.062 {
            return false;
        }
        for y in r.saturating_sub(11).max(2)..=(r + 11).min(ROWS - 3) {
            let dy = y.abs_diff(r);
            let width = if dy > 6 {
                1
            } else if dy > 3 {
                3
            } else {
                4
            };
            for dx in COLUMNS - width..=COLUMNS + width {
                let i = y * COLUMNS + (c + dx) % COLUMNS;
                if !self.holes[i] {
                    self.holes[i] = true;
                    self.broken += 1;
                    self.lift[i] = 0.;
                    self.velocity[i] = 0.;
                }
            }
        }
        self.release();
        true
    }
    pub fn pull(&mut self, column: usize, row: usize, m: f32) -> Result<(), &'static str> {
        if column >= COLUMNS || !(4..ROWS - 4).contains(&row) || !m.is_finite() {
            return Err("invalid sleeve grip");
        }
        if self.holes[row * COLUMNS + column] {
            return Err("grip is inside a tear");
        }
        self.grab = Some((column, row, m.clamp(0., LIMIT_M)));
        Ok(())
    }
    /// Wet mass in addition to the pre-balanced dry supported membrane.
    /// The actual support normal converts extra water weight into a bounded
    /// unilateral normal load; dry input preserves the original exact path.
    pub fn set_water_sample(&mut self, i: usize, ratio: f32, normal_y: f32) {
        if i < self.lift.len() && ratio.is_finite() && normal_y.is_finite() {
            self.wet_mass_ratio[i] = ratio.clamp(0., 5.);
            self.support_normal_y[i] = normal_y.clamp(-1., 1.);
        }
    }
    /// Four semi-implicit steps per tick. The five-point stencil has
    /// spectral radius <= 8; dt^2 * (8 * 35000 + 125) < 1.22.
    pub fn tick(&mut self) {
        const DT: f32 = 1. / (4. * HZ);
        const W: usize = COLUMNS;
        for _ in 0..4 {
            let h = &self.lift;
            for r in 1..ROWS - 1 {
                for c in 0..W {
                    let i = r * W + c;
                    let left = r * W + (c + W - 1) % W;
                    let right = r * W + (c + 1) % W;
                    let lap = if self.broken == 0 {
                        h[left] + h[right] + h[i - W] + h[i + W] - 4. * h[i]
                    } else {
                        if self.holes[i] {
                            continue;
                        }
                        [left, right, i - W, i + W]
                            .into_iter()
                            .filter(|&j| !self.holes[j])
                            .map(|j| h[j] - h[i])
                            .sum()
                    };
                    let dry_force = 35000. * lap - 125. * h[i];
                    let ratio = self.wet_mass_ratio[i];
                    let acceleration = if ratio > 0. {
                        (dry_force - 9.81 * self.support_normal_y[i] * ratio) / (1. + ratio)
                    } else {
                        dry_force
                    };
                    self.velocity[i] = (self.velocity[i] + DT * acceleration) * 0.932;
                }
            }
            for (p, v) in self.lift.iter_mut().zip(&mut self.velocity) {
                let next = *p + DT * *v;
                *p = next.clamp(0., LIMIT_M);
                if *p != next {
                    *v = 0.;
                }
            }
            if let Some((c, r, target)) = self.grab {
                for y in r - 3..=r + 3 {
                    for x in c + W - 3..=c + W + 3 {
                        let d2 = x.abs_diff(c + W).pow(2) + y.abs_diff(r).pow(2);
                        if d2 <= 9 {
                            let i = y * W + x % W;
                            if self.holes[i] {
                                continue;
                            }
                            let weight = (10. - d2 as f32) * 0.1;
                            self.lift[i] += (target - self.lift[i]) * weight;
                            self.velocity[i] *= 1. - weight;
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn tear_crosses_periodic_seam_and_breaks_constraints() {
        let mut s = Sleeve::default();
        s.pull(0, 90, 0.055).unwrap();
        s.tick();
        assert!(!s.rupture());
        s.pull(0, 90, 0.069).unwrap();
        s.tick();
        assert!(s.rupture());
        assert!(s.pull(COLUMNS - 1, 90, 0.01).is_err());
        s.pull(5, 90, 0.04).unwrap();
        for _ in 0..15 {
            s.tick();
        }
        assert!(s
            .holes
            .iter()
            .zip(s.heights())
            .all(|(&hole, &h)| !hole || h == 0.));
        assert_eq!(s.heights()[90 * COLUMNS + 5], 0.04);
    }
    #[test]
    fn bounded_symmetric_across_seam_and_returns_to_support() {
        let mut s = Sleeve::default();
        assert!(s.pull(0, 0, 0.1).is_err());
        assert!(s.pull(1, 70, f32::NAN).is_err());
        s.pull(0, 90, 0.06).unwrap();
        for _ in 0..60 {
            s.tick();
        }
        let i = 90 * COLUMNS;
        assert!(s.heights()[i + 12] > 0.002);
        assert!((s.heights()[i + 12] - s.heights()[i + COLUMNS - 12]).abs() < 1e-6);
        assert_eq!(s.heights()[i], 0.06);
        assert!(s.heights().iter().all(|h| (0.0..=LIMIT_M).contains(h)));
        assert!(s.heights()[..COLUMNS].iter().all(|h| *h == 0.));
        s.release();
        for _ in 0..180 {
            s.tick();
        }
        assert!(s.heights().iter().all(|h| (0.0..0.0001).contains(h)));
    }
}

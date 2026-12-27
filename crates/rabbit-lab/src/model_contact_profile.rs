//! Material-space radial approximation for a sampled limb. No skeleton,
//! GPU or asset dependency; caller must preselect connected surface samples.
use glam::Vec3;
use std::f32::consts::TAU;
const R: usize = 33;
const A: usize = 48;
#[derive(Clone, Debug)]
pub struct LimbRadialProfile {
    pub origin: Vec3,
    pub axis: Vec3,
    pub x: Vec3,
    pub z: Vec3,
    length: f32,
    radii: [[f32; A]; R],
    coverage: [f32; R],
}
impl LimbRadialProfile {
    pub fn new(distal: Vec3, proximal: Vec3, samples: &[Vec3]) -> Result<Self, String> {
        Self::new_with_reference(distal, proximal, Vec3::X, samples)
    }
    pub fn new_with_reference(
        distal: Vec3,
        proximal: Vec3,
        reference_x: Vec3,
        samples: &[Vec3],
    ) -> Result<Self, String> {
        let d = proximal - distal;
        let length = d.length();
        if !distal.is_finite() || !(0.10..=0.80).contains(&length) || !reference_x.is_finite() {
            return Err("invalid limb axis".into());
        }
        let axis = d / length;
        let mut x = reference_x - axis * reference_x.dot(axis);
        if x.length_squared() < 1e-8 {
            let r = if axis.dot(Vec3::Z).abs() < 0.9 {
                Vec3::Z
            } else {
                Vec3::Y
            };
            x = r - axis * r.dot(axis);
        }
        let x = x.normalize();
        let z = x.cross(axis).normalize();
        let mut p = Self {
            origin: distal,
            axis,
            x,
            z,
            length,
            radii: [[0.; A]; R],
            coverage: [0.; R],
        };
        let mut count = 0usize;
        for &v in samples {
            if !v.is_finite() {
                continue;
            }
            let (t, a, r) = p.coordinates(v);
            if !(0.0..=1.0).contains(&t) || !(0.008..=0.20).contains(&r) {
                continue;
            }
            let y = t * (R - 1) as f32;
            let w = a.rem_euclid(TAU) / TAU * A as f32;
            let i = (y.floor() as usize).min(R - 1);
            let j = (w.floor() as usize) % A;
            for row in [i, (i + 1).min(R - 1)] {
                for col in [j, (j + 1) % A] {
                    p.radii[row][col] = p.radii[row][col].max(r);
                }
            }
            count += 1;
        }
        if count < 48 {
            return Err("insufficient limb surface samples".into());
        }
        for i in 0..R {
            p.coverage[i] = p.radii[i].iter().filter(|v| **v > 0.).count() as f32 / A as f32;
        }
        if p.coverage[R / 4..=3 * R / 4]
            .iter()
            .filter(|c| **c >= 0.25)
            .count()
            < 8
        {
            return Err("insufficient circumferential or axial limb coverage".into());
        }
        // Recover holes conservatively by nearest populated angular bins, then
        // axial neighbors. Keep coverage telemetry from actual splat, not filled bins.
        let mut filled = p.radii;
        for _ in 0..(R + A) {
            let mut changed = false;
            let mut next = filled;
            for i in 0..R {
                for j in 0..A {
                    if filled[i][j] > 0. {
                        continue;
                    }
                    let value = filled[i][(j + A - 1) % A]
                        .max(filled[i][(j + 1) % A])
                        .max(filled[i.saturating_sub(1)][j])
                        .max(filled[(i + 1).min(R - 1)][j]);
                    if value > 0. {
                        next[i][j] = value;
                        changed = true;
                    }
                }
            }
            filled = next;
            if !changed {
                break;
            }
        }
        p.radii = filled;
        if p.radii.iter().flatten().any(|r| !r.is_finite() || *r <= 0.) {
            return Err("radial fit has gaps".into());
        }
        Ok(p)
    }
    pub fn length_m(&self) -> f32 {
        self.length
    }
    pub fn coordinates(&self, p: Vec3) -> (f32, f32, f32) {
        let v = p - self.origin;
        let along = v.dot(self.axis);
        let a = v.dot(self.x);
        let b = v.dot(self.z);
        (along / self.length, b.atan2(a), a.hypot(b))
    }
    pub fn point(&self, t: f32, angle: f32, radius: f32) -> Vec3 {
        self.origin
            + self.axis * (t * self.length)
            + (self.x * angle.cos() + self.z * angle.sin()) * radius
    }
    fn axial(&self, t: f32) -> (usize, usize, f32) {
        let u = t.clamp(0., 1.) * (R - 1) as f32;
        let i = (u.floor() as usize).min(R - 2);
        (i, i + 1, u - i as f32)
    }
    pub fn radius(&self, t: f32, angle: f32) -> f32 {
        if !t.is_finite() || !angle.is_finite() {
            return 0.;
        }
        let (i, k, v) = self.axial(t);
        let u = angle.rem_euclid(TAU) / TAU * A as f32;
        let j = u.floor() as usize % A;
        let q = u - u.floor();
        let a = self.radii[i][j] * (1. - q) + self.radii[i][(j + 1) % A] * q;
        let b = self.radii[k][j] * (1. - q) + self.radii[k][(j + 1) % A] * q;
        a * (1. - v) + b * v
    }
    pub fn effective_radius(&self, t: f32) -> f32 {
        let sum = (0..A)
            .map(|j| self.radius(t, j as f32 * TAU / A as f32).powi(2))
            .sum::<f32>();
        (sum / A as f32).sqrt()
    }
    pub fn conservative_radius(&self, t: f32) -> f32 {
        (0..A)
            .map(|j| self.radius(t, j as f32 * TAU / A as f32))
            .fold(0., f32::max)
    }
    pub fn coverage(&self, t: f32) -> f32 {
        if !t.is_finite() {
            return 0.;
        }
        let (i, k, v) = self.axial(t);
        self.coverage[i] * (1. - v) + self.coverage[k] * v
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn roundtrip_and_conservative_sample_envelope() {
        let o = Vec3::new(1., 2., 3.);
        let end = o + Vec3::new(0.1, 0.3, 0.04);
        let axis = (end - o).normalize();
        let x = (Vec3::X - axis * axis.dot(Vec3::X)).normalize();
        let z = x.cross(axis);
        let mut samples = Vec::new();
        for i in 0..65 {
            for j in 0..96 {
                let t = i as f32 / 64.;
                let a = j as f32 * TAU / 96.;
                let r = 0.025 + 0.006 * a.cos() + 0.004 * t;
                samples.push(o + (end - o) * t + (x * a.cos() + z * a.sin()) * r);
            }
        }
        let p = LimbRadialProfile::new(o, end, &samples).unwrap();
        for &s in &samples {
            let (t, a, r) = p.coordinates(s);
            assert!(p.point(t, a, r).distance(s) < 1e-5);
            if (0.001..=0.999).contains(&t) {
                assert!(p.radius(t, a) + 1e-5 >= r);
            }
        }
        assert!(p.coverage(0.5) > 0.9);
        assert!(p.conservative_radius(0.5) > p.effective_radius(0.5));
    }
}

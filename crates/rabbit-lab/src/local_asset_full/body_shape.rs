//! Non-destructive visible shell controls for LocalAsset bind-space geometry.
//! These are art-directed cross-section scale factors, not clinical measurements.
use glam::Vec3;
use rabbit_render::RenderResult;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyShape {
    pub waist_scale: f32,
    pub hip_scale: f32,
    pub chest_scale: f32,
    pub glute_scale: f32,
}
impl Default for BodyShape {
    fn default() -> Self {
        Self {
            waist_scale: 1.0,
            hip_scale: 1.0,
            chest_scale: 1.0,
            glute_scale: 1.0,
        }
    }
}
/// Piecewise cubic with compact support, and its spatial derivative.
fn falloff(x: f32, radius: f32) -> (f32, f32) {
    let a = x.abs() / radius;
    if a >= 1.0 {
        return (0., 0.);
    }
    (
        1. - a * a * (3. - 2. * a),
        -6. * a * (1. - a) * x.signum() / radius,
    )
}
fn gate(x: f32) -> (f32, f32) {
    let u = x.clamp(0., 1.);
    (u * u * (3. - 2. * u), 6. * u * (1. - u))
}
impl BodyShape {
    pub fn validate(self) -> RenderResult<Self> {
        if [
            self.waist_scale,
            self.hip_scale,
            self.chest_scale,
            self.glute_scale,
        ]
        .into_iter()
        .all(|v| (0.94..=1.06).contains(&v))
        {
            Ok(self)
        } else {
            Err("body shape scales must be finite within [0.94,1.06]".into())
        }
    }
    pub(super) fn deform(self, p: Vec3, n: Vec3) -> (Vec3, Vec3) {
        if self == Self::default() || p.y < 0.745 || p.y > 1.423 || p.x.abs() >= 0.28 {
            return (p, n);
        }
        let (w, wy) = falloff(p.y - 1.071, 0.144);
        let (h, hy) = falloff(p.y - 0.912, 0.166);
        let distance = (p.x.abs() - 0.195).max(0.);
        let (arm, arm_dx) = falloff(distance, 0.085);
        let arm_dx = arm_dx * p.x.signum();
        let field = (self.waist_scale - 1.) * w + (self.hip_scale - 1.) * h;
        let s = 1. + field * arm;
        let sx = field * arm_dx;
        let sy = arm * ((self.waist_scale - 1.) * wy + (self.hip_scale - 1.) * hy);
        let z = p.z - 0.020;
        // Front/back projected cross-section adjustments (not new anatomy).
        // Both clothing and observable skin share the same C1 map; axial support
        // does not extend into shoulder, arm or upper-leg joints.
        let (ch, chy) = falloff(p.y - 1.266, 0.145);
        let (gl, gly) = falloff(p.y - 0.892, 0.132);
        let (front, fz) = gate((p.z - 0.017) / 0.105);
        let (back, bz) = gate((0.020 - p.z) / 0.102);
        let cv = (self.chest_scale - 1.) * 0.095;
        let gv = (self.glute_scale - 1.) * 0.095;
        let depth = cv * ch * front - gv * gl * back;
        let dx = arm_dx * depth;
        let dy = arm * (cv * chy * front - gv * gly * back);
        let dz = arm * (cv * ch * fz / 0.105 + gv * gl * bz / 0.102);
        // Inverse transpose of the complete triangular local Jacobian.
        let nz = n.z / (s + dz);
        let nx = (n.x - (z * sx + dx) * nz) / (s + p.x * sx);
        let ny = n.y - p.x * sy * nx - (z * sy + dy) * nz;
        (
            Vec3::new(p.x * s, p.y, 0.020 + z * s + arm * depth),
            Vec3::new(nx, ny, nz).normalize_or_zero(),
        )
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rejects_nonfinite_and_out_of_range() {
        for v in [f32::NAN, f32::INFINITY, 1.061, 0.939] {
            assert!(BodyShape {
                waist_scale: v,
                ..Default::default()
            }
            .validate()
            .is_err());
        }
    }
    #[test]
    fn identity_is_bit_exact_and_outside_controls_is_fixed() {
        let p = Vec3::new(0.1, 1.1, 0.04);
        let n = Vec3::Z;
        assert_eq!(BodyShape::default().deform(p, n), (p, n));
        let s = BodyShape {
            waist_scale: 1.06,
            hip_scale: 0.94,
            chest_scale: 1.06,
            glute_scale: 0.94,
        };
        for p in [
            Vec3::new(0.34, 1.055, 0.1),
            Vec3::new(0.02, 1.5, 0.1),
            Vec3::new(0.05, 0.4, 0.1),
        ] {
            assert_eq!(s.deform(p, n), (p, n));
        }
    }
    #[test]
    fn differential_normals_are_orthogonal_to_deformed_tangents() {
        let s = BodyShape {
            waist_scale: 1.06,
            hip_scale: 0.94,
            chest_scale: 1.06,
            glute_scale: 0.94,
        };
        let p = Vec3::new(0.21, 1.025, 0.095);
        let n = Vec3::new(0.7, 0.3, 0.6).normalize();
        let expected = s.deform(p, n).1;
        for t in [
            n.cross(Vec3::Y).normalize(),
            n.cross(n.cross(Vec3::Y)).normalize(),
        ] {
            let d = s.deform(p + t * 0.0001, n).0 - s.deform(p - t * 0.0001, n).0;
            assert!(expected.dot(d.normalize()).abs() < 0.0012);
        }
    }
    #[test]
    fn regional_shape_has_positive_jacobian_and_consistent_normals() {
        for scale in [0.94, 1.06] {
            let shape = BodyShape {
                waist_scale: scale,
                hip_scale: scale,
                chest_scale: scale,
                glute_scale: scale,
            };
            for x in [-0.24, -0.16, 0., 0.16, 0.24] {
                for y in [0.80, 0.89, 0.98, 1.06, 1.18, 1.266, 1.36] {
                    for z in [-0.12, -0.07, 0.025, 0.09, 0.15] {
                        let p = Vec3::new(x, y, z);
                        let n = Vec3::new(0.6, 0.2, 0.7).normalize();
                        let (p0, nn) = shape.deform(p, n);
                        let d = 0.00015;
                        let jac = glam::Mat3::from_cols(
                            (shape.deform(p + Vec3::X * d, n).0 - p0) / d,
                            (shape.deform(p + Vec3::Y * d, n).0 - p0) / d,
                            (shape.deform(p + Vec3::Z * d, n).0 - p0) / d,
                        );
                        assert!(jac.determinant() > 0.5);
                        assert!((jac.inverse().transpose() * n).normalize().dot(nn) > 0.9998);
                    }
                }
            }
        }
        let a = BodyShape {
            chest_scale: 1.06,
            glute_scale: 1.06,
            ..Default::default()
        };
        let front = Vec3::new(0.10, 1.266, 0.12);
        let back = Vec3::new(0.11, 0.892, -0.09);
        assert!(a.deform(front, Vec3::Z).0.z > front.z && a.deform(back, -Vec3::Z).0.z < back.z);
    }
}

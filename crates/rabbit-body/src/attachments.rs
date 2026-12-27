//! Opt-in regional attachment surrogate. Six axis-aligned material-local
//! support regions per modal center, not individual anatomical ligaments.
use crate::{math::*, AnatomyProfile, TissueError, TissueZone, ZoneKinematics, NUM_TISSUE_ZONES};
#[derive(Clone, Copy, Debug)]
pub struct AttachmentRegion {
    pub reference_length_m: f64,
    pub axial_stiffness_n_m: f64,
    pub shear_stiffness_n_m: f64,
    pub extension_limit: f64,
    pub shear_limit: f64,
}
#[derive(Clone, Copy, Debug)]
pub struct ZoneAttachments {
    /// Ordering +/- X, +/- Y, +/- Z. Axes are zone-material axes.
    pub regions: [AttachmentRegion; 6],
}
#[derive(Clone, Debug)]
pub struct TissueAttachments {
    pub zones: [ZoneAttachments; NUM_TISSUE_ZONES],
}
#[derive(Clone, Copy, Debug)]
pub struct AttachmentMetrics {
    pub anchor_world_m: [[f64; 3]; 6],
    pub extension_strain: [f64; 6],
    pub shear_strain: [f64; 6],
    pub extension_limit: [f64; 6],
    pub shear_limit: [f64; 6],
    pub usage: f64,
    pub restoring_force_local_n: [f64; 3],
}
impl TissueAttachments {
    pub fn for_profile(p: &AnatomyProfile) -> Self {
        use TissueZone::*;
        Self {
            zones: std::array::from_fn(|i| {
                let z = p.zones[i];
                let seg = p.segments[z.segment].length_m;
                let (fractions, stiffness, ext, shear) = match z.zone {
                    LeftChest | RightChest => ([0.37, 0.44, 0.30], [34., 48., 55.], 0.30, 0.36),
                    LeftHip | RightHip => ([0.39, 0.44, 0.36], [52., 75., 62.], 0.25, 0.30),
                    Abdomen => ([0.42, 0.42, 0.34], [36., 40., 38.], 0.30, 0.36),
                    _ => ([0.22, 0.32, 0.20], [55., 76., 55.], 0.23, 0.28),
                };
                ZoneAttachments {
                    regions: std::array::from_fn(|j| AttachmentRegion {
                        reference_length_m: (seg * fractions[j / 2]).clamp(0.018, 0.24),
                        axial_stiffness_n_m: stiffness[j / 2],
                        shear_stiffness_n_m: stiffness[j / 2] * 0.22,
                        extension_limit: ext,
                        shear_limit: shear,
                    }),
                }
            }),
        }
    }
    pub fn validate(&self) -> Result<(), TissueError> {
        for z in &self.zones {
            for a in &z.regions {
                if !(0.01..=0.4).contains(&a.reference_length_m)
                    || !(0.0..=500.).contains(&a.axial_stiffness_n_m)
                    || !(0.0..=500.).contains(&a.shear_stiffness_n_m)
                    || !(0.05..=0.60).contains(&a.extension_limit)
                    || !(0.05..=0.60).contains(&a.shear_limit)
                {
                    return Err(TissueError("invalid bounded SI attachment region".into()));
                }
            }
        }
        Ok(())
    }
}
impl ZoneAttachments {
    pub(crate) fn stiffness(self) -> V {
        std::array::from_fn(|axis| {
            self.regions
                .iter()
                .enumerate()
                .map(|(i, a)| {
                    if i / 2 == axis {
                        a.axial_stiffness_n_m
                    } else {
                        a.shear_stiffness_n_m
                    }
                })
                .sum()
        })
    }
    fn axis(i: usize) -> V {
        let mut a = [0.; 3];
        a[i / 2] = if i.is_multiple_of(2) { 1. } else { -1. };
        a
    }
    /// Exact distance tether extension and transverse displacement/rest length.
    pub(crate) fn scale(self, q: V) -> f64 {
        let qq = dot(q, q);
        if qq < 1e-24 {
            return 1.;
        }
        let mut scale: f64 = 1.;
        for (i, a) in self.regions.iter().enumerate() {
            let axis = Self::axis(i);
            let axial = dot(q, axis);
            let perpendicular = (qq - axial * axial).max(0.).sqrt();
            if perpendicular > 0. {
                scale = scale.min(a.reference_length_m * a.shear_limit / perpendicular);
            }
            let l = a.reference_length_m;
            // |l*axis - x*q| <= l*(1+extension_limit); positive root.
            let c = l * l * (2. * a.extension_limit + a.extension_limit * a.extension_limit);
            let b = l * axial;
            let root = (b * b + qq * c).sqrt();
            let x = if b >= 0. {
                (b + root) / qq
            } else {
                c / (root - b)
            };
            scale = scale.min(x);
        }
        scale
    }
    pub(crate) fn metrics(self, q: V, k: ZoneKinematics) -> AttachmentMetrics {
        let mut m = AttachmentMetrics {
            anchor_world_m: [[0.; 3]; 6],
            extension_strain: [0.; 6],
            shear_strain: [0.; 6],
            extension_limit: [0.; 6],
            shear_limit: [0.; 6],
            usage: 0.,
            restoring_force_local_n: std::array::from_fn(|i| -self.stiffness()[i] * q[i]),
        };
        for (i, a) in self.regions.iter().enumerate() {
            let axis = Self::axis(i);
            let anchor = mul(axis, a.reference_length_m);
            m.anchor_world_m[i] = add(k.anchor_m, k.orientation.to_world(anchor));
            m.extension_strain[i] = norm(sub(anchor, q)) / a.reference_length_m - 1.;
            m.shear_strain[i] = norm(sub(q, mul(axis, dot(q, axis)))) / a.reference_length_m;
            m.extension_limit[i] = a.extension_limit;
            m.shear_limit[i] = a.shear_limit;
            m.usage = m.usage.max(
                (m.extension_strain[i] / a.extension_limit).max(m.shear_strain[i] / a.shear_limit),
            );
        }
        m
    }
}

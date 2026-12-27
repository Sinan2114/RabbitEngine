//! A deliberately synthetic, fully clothed knight visualization. Rigid armour follows joint frames.
//! Cloth/skin under the armour is the original deforming simulation mesh, not a second solver.
use glam::Vec3;
use rabbit_body::{BodyEquipment, BodyPart, BodyRig, Joint};
use rabbit_contracts::{SurfaceFrame, SurfaceSource, SurfaceTopology};
use rabbit_render::{RenderResult, VertexMaterial};
use std::ops::Range;

fn steel() -> VertexMaterial {
    VertexMaterial::new([0.38, 0.44, 0.50], 0.30, 1., false)
}
fn darksteel() -> VertexMaterial {
    VertexMaterial::new([0.13, 0.19, 0.24], 0.41, 1., false)
}
fn gold() -> VertexMaterial {
    VertexMaterial::new([0.70, 0.42, 0.13], 0.34, 1., false)
}
fn cloth() -> VertexMaterial {
    VertexMaterial::new([0.026, 0.07, 0.09], 0.87, 0., false)
}
fn leather() -> VertexMaterial {
    VertexMaterial::new([0.05, 0.025, 0.012], 0.72, 0., false)
}
fn red() -> VertexMaterial {
    VertexMaterial::new([0.25, 0.027, 0.04], 0.78, 0., false)
}
fn dark() -> VertexMaterial {
    VertexMaterial::new([0.004, 0.008, 0.011], 0.32, 0., false)
}
fn skin() -> VertexMaterial {
    VertexMaterial::new([0.59, 0.279, 0.184], 0.53, 0., true)
}
fn v(j: [f32; 3]) -> Vec3 {
    Vec3::from_array(j)
}

#[derive(Clone, Copy)]
enum Anchor {
    Fixed,
    Joint(Joint, Joint, f32),
}
impl Anchor {
    fn frame(self, r: &BodyRig) -> (Vec3, Vec3, Vec3, Vec3) {
        match self {
            Self::Fixed => (Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z),
            Self::Joint(a, b, t) => {
                let a = v(r.joint(a));
                let b = v(r.joint(b));
                let y = (b - a).try_normalize().unwrap_or(Vec3::Y);
                let ref_z = if y.dot(Vec3::Z).abs() > 0.96 {
                    Vec3::X
                } else {
                    Vec3::Z
                };
                let x = y.cross(ref_z).normalize();
                let z = x.cross(y).normalize();
                (a.lerp(b, t), x, y, z)
            }
        }
    }
}
struct Piece {
    range: Range<usize>,
    anchor: Anchor,
    local: Vec<[f32; 3]>,
    normal: Vec<[f32; 3]>,
}
pub struct KnightVisual {
    pub topology: SurfaceTopology,
    pub frame: SurfaceFrame,
    pub palette: Vec<VertexMaterial>,
    body_n: usize,
    pieces: Vec<Piece>,
}
impl KnightVisual {
    pub fn new(
        r: &BodyRig,
        equipment: BodyEquipment,
        detail_close: bool,
        diagnostic: bool,
    ) -> RenderResult<Self> {
        let b = r.topology();
        b.validate()?;
        b.validate_frame(r.frame())?;
        let n = b.vertex_count as usize;
        let mut palette = vec![cloth(); n];
        for reg in r.regions() {
            let end = reg
                .first_index
                .checked_add(reg.index_count)
                .ok_or("region overflow")? as usize;
            let ids = b
                .indices
                .get(reg.first_index as usize..end)
                .ok_or("region index range out of bounds")?;
            let material = if diagnostic {
                VertexMaterial::new(
                    match reg.part {
                        BodyPart::Head | BodyPart::Neck => [0.24, 0.27, 0.30],
                        BodyPart::Torso => [0.08, 0.34, 0.39],
                        BodyPart::UpperArm | BodyPart::Thigh => [0.38, 0.20, 0.065],
                        BodyPart::Forearm | BodyPart::Shin => [0.07, 0.23, 0.38],
                        BodyPart::Hand | BodyPart::Foot => [0.14, 0.16, 0.17],
                    },
                    0.78,
                    0.,
                    false,
                )
            } else {
                match reg.part {
                    BodyPart::Head => {
                        if equipment == BodyEquipment::Armor {
                            dark()
                        } else {
                            skin()
                        }
                    }
                    BodyPart::Neck => {
                        if equipment == BodyEquipment::Armor {
                            cloth()
                        } else {
                            skin()
                        }
                    }
                    BodyPart::Torso => {
                        if equipment == BodyEquipment::Armor {
                            red()
                        } else {
                            cloth()
                        }
                    }
                    BodyPart::Hand | BodyPart::Foot => leather(),
                    _ => cloth(),
                }
            };
            for &i in ids {
                palette[i as usize] = material;
            }
        }
        let mut s = Self {
            topology: b.clone(),
            frame: r.frame().clone(),
            palette,
            body_n: n,
            pieces: Vec::new(),
        };
        s.topology.mesh_id ^= if equipment == BodyEquipment::Armor {
            0x4b4e49474854
        } else {
            0x434c4f5448
        };
        if diagnostic {
            s.topology.mesh_id ^= 0x444941474e;
        }
        s.frame.mesh_id = s.topology.mesh_id;
        let k = if detail_close { 24 } else { 12 };
        // Simple display stand and trim. Ground is a visual reference only; physics ground stays Y=0.
        s.rings(
            Anchor::Fixed,
            Vec3::ZERO,
            &[
                [-0.085, 0.72, 0.72],
                [-0.076, 0.78, 0.78],
                [-0.012, 0.78, 0.78],
                [-0.004, 0.74, 0.74],
            ],
            40,
            darksteel(),
        );
        s.rings(
            Anchor::Fixed,
            Vec3::ZERO,
            &[[-0.055, 0.781, 0.781], [-0.040, 0.781, 0.781]],
            40,
            gold(),
        );
        if equipment == BodyEquipment::Armor && !diagnostic {
            s.armor(r, k);
        }
        s.refresh(r)?;
        s.topology.validate()?;
        s.topology.validate_frame(&s.frame)?;
        Ok(s)
    }
    fn armor(&mut self, r: &BodyRig, k: u32) {
        use Joint::*;
        let anchor = Anchor::Joint;
        // The chest is a one-piece cuirass, not two exaggerated separate shells.
        let shoulder = v(r.joint(LeftShoulder)).distance(v(r.joint(RightShoulder)));
        let torso_width = (shoulder * 0.51).clamp(0.135, 0.235);
        let chest_len = v(r.joint(Lumbar)).distance(v(r.joint(Chest)));
        let torso = anchor(Lumbar, Chest, 0.65);
        self.rings(
            torso,
            Vec3::ZERO,
            &[
                [-chest_len * 0.70, torso_width * 0.68, 0.115],
                [-chest_len * 0.45, torso_width * 0.74, 0.125],
                [chest_len * 0.16, torso_width * 0.93, 0.143],
                [chest_len * 0.50, torso_width, 0.137],
                [chest_len * 0.75, torso_width * 0.80, 0.121],
            ],
            k,
            steel(),
        );
        self.rings(
            torso,
            Vec3::ZERO,
            &[
                [-chest_len * 0.72, torso_width * 0.70, 0.116],
                [-chest_len * 0.62, torso_width * 0.72, 0.118],
            ],
            k,
            gold(),
        );
        self.rings(
            torso,
            Vec3::ZERO,
            &[
                [chest_len * 0.49, torso_width * 1.004, 0.142],
                [chest_len * 0.56, torso_width * 0.92, 0.139],
            ],
            k,
            gold(),
        );
        // Narrow raised centre ridge and clasp as bevelled rigid pieces.
        self.ellipsoid(
            torso,
            Vec3::new(0., 0.015, 0.145),
            Vec3::new(0.022, chest_len * 0.44, 0.013),
            k,
            gold(),
        );
        self.ellipsoid(
            torso,
            Vec3::new(0., chest_len * 0.25, 0.151),
            Vec3::new(0.032, 0.032, 0.012),
            k,
            darksteel(),
        );
        let hips = anchor(Pelvis, Lumbar, 0.10);
        self.rings(
            hips,
            Vec3::ZERO,
            &[
                [-0.028, torso_width * 0.92, 0.105],
                [0.017, torso_width * 0.90, 0.108],
            ],
            k,
            leather(),
        );
        self.ellipsoid(
            hips,
            Vec3::new(0., -0.007, 0.109),
            Vec3::new(0.032, 0.023, 0.010),
            k,
            gold(),
        );
        // Hip fauld: covers the torso-to-leg segmentation, without altering simulation.
        self.rings(
            hips,
            Vec3::ZERO,
            &[
                [-0.105, torso_width * 1.05, 0.125],
                [-0.075, torso_width * 1.00, 0.12],
                [-0.032, torso_width * 0.94, 0.113],
            ],
            k,
            darksteel(),
        );
        self.rings(
            hips,
            Vec3::ZERO,
            &[
                [-0.097, torso_width * 1.05, 0.126],
                [-0.087, torso_width * 1.026, 0.124],
            ],
            k,
            gold(),
        );
        // Close helmet: visor is a dark recessed-looking band, no facial/anatomical details assumed.
        let head = anchor(Neck, Head, 1.);
        self.rings(
            head,
            Vec3::new(0., 0.012, 0.),
            &[
                [-0.100, 0.066, 0.071],
                [-0.071, 0.091, 0.099],
                [-0.027, 0.105, 0.110],
                [0.040, 0.103, 0.112],
                [0.086, 0.088, 0.092],
                [0.132, 0.044, 0.055],
                [0.145, 0.009, 0.014],
            ],
            k,
            steel(),
        );
        self.rings(
            head,
            Vec3::new(0., 0.012, 0.),
            &[[-0.011, 0.107, 0.114], [0.010, 0.107, 0.115]],
            k,
            dark(),
        );
        self.rings(
            head,
            Vec3::new(0., 0.012, 0.),
            &[[0.010, 0.108, 0.116], [0.017, 0.108, 0.116]],
            k,
            gold(),
        );
        self.ellipsoid(
            head,
            Vec3::new(0., -0.045, 0.107),
            Vec3::new(0.067, 0.040, 0.020),
            k,
            darksteel(),
        );
        let left = [
            LeftShoulder,
            LeftElbow,
            LeftWrist,
            LeftHip,
            LeftKnee,
            LeftAnkle,
        ];
        let right = [
            RightShoulder,
            RightElbow,
            RightWrist,
            RightHip,
            RightKnee,
            RightAnkle,
        ];
        for j in [left, right] {
            let [sh, el, wr, hip, knee, ank] = j;
            // Each rigid part shares the segment orientation but retains its manufactured size.
            let shoulder = anchor(sh, el, 0.10);
            self.ellipsoid(
                shoulder,
                Vec3::ZERO,
                Vec3::new(0.089, 0.087, 0.089),
                k,
                steel(),
            );
            self.rings(
                shoulder,
                Vec3::ZERO,
                &[[0.041, 0.082, 0.082], [0.050, 0.078, 0.078]],
                k,
                gold(),
            );
            let upper = anchor(sh, el, 0.50);
            self.rings(
                upper,
                Vec3::ZERO,
                &[[-0.071, 0.060, 0.065], [0.040, 0.056, 0.059]],
                k,
                darksteel(),
            );
            self.ellipsoid(
                anchor(el, wr, 0.),
                Vec3::new(0., 0., 0.019),
                Vec3::new(0.051, 0.047, 0.051),
                k,
                steel(),
            );
            let fore = anchor(el, wr, 0.52);
            self.rings(
                fore,
                Vec3::ZERO,
                &[
                    [-0.092, 0.058, 0.061],
                    [-0.072, 0.059, 0.062],
                    [0.072, 0.040, 0.045],
                    [0.090, 0.039, 0.044],
                ],
                k,
                steel(),
            );
            self.rings(
                fore,
                Vec3::ZERO,
                &[[0.068, 0.042, 0.047], [0.080, 0.041, 0.046]],
                k,
                gold(),
            );
            let thigh = anchor(hip, knee, 0.23);
            self.rings(
                thigh,
                Vec3::ZERO,
                &[
                    [-0.062, 0.104, 0.105],
                    [-0.018, 0.110, 0.110],
                    [0.060, 0.101, 0.100],
                    [0.110, 0.087, 0.090],
                ],
                k,
                darksteel(),
            );
            self.ellipsoid(
                anchor(knee, ank, 0.),
                Vec3::new(0., 0., 0.036),
                Vec3::new(0.055, 0.062, 0.043),
                k,
                steel(),
            );
            let shin = anchor(knee, ank, 0.50);
            self.rings(
                shin,
                Vec3::ZERO,
                &[
                    [-0.135, 0.060, 0.083],
                    [-0.078, 0.070, 0.073],
                    [0.068, 0.044, 0.053],
                    [0.135, 0.042, 0.048],
                ],
                k,
                steel(),
            );
            self.rings(
                shin,
                Vec3::ZERO,
                &[[-0.112, 0.065, 0.082], [-0.097, 0.066, 0.080]],
                k,
                gold(),
            );
        }
    }
    /// Rings are [Y, X radius, Z radius]. Closed, outward facing CCW. Ends capped.
    fn rings(
        &mut self,
        anchor: Anchor,
        offset: Vec3,
        rings: &[[f32; 3]],
        segments: u32,
        mat: VertexMaterial,
    ) {
        let start = self.frame.positions.len();
        let mut local = Vec::new();
        let mut normal = Vec::new();
        let mut indices = Vec::new();
        for (i, &[y, rx, rz]) in rings.iter().enumerate() {
            let lo = rings[i.saturating_sub(1)];
            let hi = rings[(i + 1).min(rings.len() - 1)];
            let dy = (hi[0] - lo[0]).max(1e-5);
            let drx = (hi[1] - lo[1]) / dy;
            let drz = (hi[2] - lo[2]) / dy;
            for k in 0..segments {
                let a = std::f32::consts::TAU * k as f32 / segments as f32;
                let (sn, cs) = a.sin_cos();
                local.push((offset + Vec3::new(rx * cs, y, rz * sn)).to_array());
                let dtheta = Vec3::new(-rx * sn, 0., rz * cs);
                let dy = Vec3::new(drx * cs, 1., drz * sn);
                normal.push(dy.cross(dtheta).normalize().to_array());
            }
        }
        for y in 0..rings.len() as u32 - 1 {
            for x in 0..segments {
                let a = y * segments + x;
                let b = y * segments + (x + 1) % segments;
                let c = a + segments;
                let d = b + segments;
                indices.extend([a, c, b, b, c, d]);
            }
        }
        // Duplicate boundary vertices to keep flat end normals.
        for top in [false, true] {
            let ri = if top { rings.len() - 1 } else { 0 };
            let ir = ri * segments as usize;
            let cap_base = local.len() as u32;
            for k in 0..segments as usize {
                local.push(local[ir + k]);
                normal.push(if top { [0., 1., 0.] } else { [0., -1., 0.] });
            }
            let center = local.len() as u32;
            local.push((offset + Vec3::Y * rings[ri][0]).to_array());
            normal.push(if top { [0., 1., 0.] } else { [0., -1., 0.] });
            for n in 0..segments {
                let a = cap_base + n;
                let b = cap_base + (n + 1) % segments;
                if top {
                    indices.extend([center, b, a])
                } else {
                    indices.extend([center, a, b])
                }
            }
        }
        self.topology
            .indices
            .extend(indices.into_iter().map(|i| i + start as u32));
        self.frame.positions.extend_from_slice(&local);
        self.frame.normals.extend_from_slice(&normal);
        self.palette.extend(std::iter::repeat_n(mat, local.len()));
        self.pieces.push(Piece {
            range: start..start + local.len(),
            anchor,
            local,
            normal,
        });
        self.topology.vertex_count = self.frame.positions.len() as u32;
    }
    fn ellipsoid(
        &mut self,
        anchor: Anchor,
        offset: Vec3,
        size: Vec3,
        segments: u32,
        mat: VertexMaterial,
    ) {
        let slices = 8;
        let rings: Vec<_> = (0..=slices)
            .map(|i| {
                let a = -1.52 + 3.04 * i as f32 / slices as f32;
                let (s, c) = a.sin_cos();
                [s * size.y, c * size.x, c * size.z]
            })
            .collect();
        self.rings(anchor, offset, &rings, segments, mat);
    }
    pub fn refresh(&mut self, r: &BodyRig) -> RenderResult<()> {
        if r.frame().positions.len() != self.body_n {
            return Err("body topology changed: rebind knight visual".into());
        }
        self.frame.positions[..self.body_n].copy_from_slice(&r.frame().positions);
        self.frame.normals[..self.body_n].copy_from_slice(&r.frame().normals);
        self.frame.time_s = r.frame().time_s;
        for p in &self.pieces {
            let (o, x, y, z) = p.anchor.frame(r);
            for (i, (&local, &n)) in p.local.iter().zip(&p.normal).enumerate() {
                let pos = o + x * local[0] + y * local[1] + z * local[2];
                let nor = x * n[0] + y * n[1] + z * n[2];
                self.frame.positions[p.range.start + i] = pos.to_array();
                self.frame.normals[p.range.start + i] = nor.normalize().to_array();
            }
        }
        Ok(())
    }
}

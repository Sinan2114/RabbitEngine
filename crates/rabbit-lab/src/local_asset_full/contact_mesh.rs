//! Visible-surface interaction. Never inspects hidden source geometry.
use super::{LocalLocalAsset, Part};
use glam::{Quat, Vec3};
use rabbit_render::RenderResult;
#[derive(Clone, Copy, Debug)]
pub struct ContactVertex {
    pub part: usize,
    pub vertex: usize,
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub bind: [f32; 3],
    pub segment: usize,
    pub segment_weight: f32,
    pub is_skin: bool,
}
#[derive(Clone, Copy, Debug)]
pub struct ContactSegment {
    pub bind_proximal: [f32; 3],
    pub bind_distal: [f32; 3],
    pub world_proximal: [f32; 3],
    pub world_distal: [f32; 3],
    pub world_from_bind: [f32; 4],
}
#[derive(Clone, Copy, Debug)]
pub struct ContactHit {
    pub is_skin: bool,
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub bind: [f32; 3],
    pub segment: usize,
}
fn is_limb(s: usize) -> bool {
    matches!(s, 5 | 8 | 11 | 14)
}
fn cv(part: &Part, i: usize, j: usize) -> Option<ContactVertex> {
    if !part.skin && !part.sleeve_contact {
        return None;
    }
    let v = part.verts.get(j)?;
    // Several original Mixamo joints can collapse to one canonical segment.
    // Aggregate duplicate weights before choosing the dominant segment.
    let mut segment = v.ids[0];
    let mut segment_weight = 0.;
    for id in v.ids {
        let w: f32 = v
            .ids
            .iter()
            .zip(v.w)
            .filter(|(s, _)| **s == id)
            .map(|(_, w)| w)
            .sum();
        if w > segment_weight {
            segment = id;
            segment_weight = w;
        }
    }
    if !is_limb(segment) || segment_weight < 0.6 || (!part.skin && !matches!(segment, 5 | 8)) {
        return None;
    }
    Some(ContactVertex {
        part: i,
        vertex: j,
        position: part.frame.positions[j],
        normal: part.frame.normals[j],
        bind: v.p.to_array(),
        segment,
        segment_weight,
        is_skin: part.skin,
    })
}
// Möller-Trumbore, two-sided; geometry outside eligible outer surfaces still occludes.
fn hit_triangle(o: Vec3, d: Vec3, a: Vec3, b: Vec3, c: Vec3) -> Option<(f32, f32, f32)> {
    let e = b - a;
    let f = c - a;
    let p = d.cross(f);
    let det = e.dot(p);
    if det.abs() < 1e-10 {
        return None;
    }
    let v = o - a;
    let u = v.dot(p) / det;
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = v.cross(e);
    let w = d.dot(q) / det;
    if w < 0. || u + w > 1. {
        return None;
    }
    let t = f.dot(q) / det;
    (t >= 0.0).then_some((t, u, w))
}
impl LocalLocalAsset {
    pub fn contact_vertices(&self) -> impl Iterator<Item = ContactVertex> + '_ {
        self.parts
            .iter()
            .enumerate()
            .filter(|(_, p)| p.skin || p.sleeve_contact)
            .flat_map(|(i, p)| (0..p.verts.len()).filter_map(move |j| cv(p, i, j)))
    }
    pub fn contact_segment(&self, segment: usize) -> Option<ContactSegment> {
        if !is_limb(segment) {
            return None;
        }
        let b = *self.bones.get(segment)?;
        let (p, q, s) = if self.source_pose {
            (b.o, Quat::IDENTITY, 1.)
        } else if let Some(r) = self
            .source_rig
            .as_ref()
            .filter(|_| self.motion != rabbit_body::BodyMotion::BarbellSquat)
        {
            r.segment_pose(segment)
        } else {
            let (tf, _, _) = super::pose_inputs(&self.bones, self.rig.dynamics());
            let t = tf[segment];
            (t.o, t.q, t.s)
        };
        Some(ContactSegment {
            bind_proximal: b.o.to_array(),
            bind_distal: (b.o + b.d * b.len).to_array(),
            world_proximal: p.to_array(),
            world_distal: (p + q * (b.d * b.len * s)).to_array(),
            world_from_bind: q.to_array(),
        })
    }
    pub fn raycast_visible(&self, origin: [f32; 3], direction: [f32; 3]) -> Option<[f32; 3]> {
        self.cast(origin, direction).map(|x| x.0)
    }
    pub fn raycast_contact(&self, origin: [f32; 3], direction: [f32; 3]) -> Option<ContactHit> {
        self.cast(origin, direction).and_then(|x| x.1)
    }
    fn cast(
        &self,
        origin: [f32; 3],
        direction: [f32; 3],
    ) -> Option<([f32; 3], Option<ContactHit>)> {
        let o = Vec3::from_array(origin);
        let d = Vec3::from_array(direction).try_normalize()?;
        if !o.is_finite() {
            return None;
        }
        let mut nearest = f32::INFINITY;
        let mut result = None;
        for (i, p) in self.parts.iter().enumerate() {
            for tri in p.indices.chunks_exact(3) {
                let [j, k, l] = [tri[0] as usize, tri[1] as usize, tri[2] as usize];
                let [a, b, c] = [j, k, l].map(|idx| Vec3::from_array(p.frame.positions[idx]));
                if let Some((t, u, v)) = hit_triangle(o, d, a, b, c) {
                    if t >= nearest {
                        continue;
                    }
                    nearest = t;
                    result = (|| {
                        let [a, b, c] = [cv(p, i, j)?, cv(p, i, k)?, cv(p, i, l)?];
                        if a.segment != b.segment || a.segment != c.segment {
                            return None;
                        }
                        let blend = |a: [f32; 3], b: [f32; 3], c: [f32; 3]| {
                            Vec3::from_array(a) * (1. - u - v)
                                + Vec3::from_array(b) * u
                                + Vec3::from_array(c) * v
                        };
                        Some(ContactHit {
                            is_skin: p.skin,
                            position: (o + t * d).to_array(),
                            normal: blend(a.normal, b.normal, c.normal)
                                .try_normalize()?
                                .to_array(),
                            bind: blend(a.bind, b.bind, c.bind).to_array(),
                            segment: a.segment,
                        })
                    })();
                }
            }
        }
        nearest
            .is_finite()
            .then_some(((o + nearest * d).to_array(), result))
    }
    /// Non-accumulating caller contract: rebuild the source or retargeted pose,
    /// then apply one field. Validate all changes before mutation.
    pub fn apply_contact(
        &mut self,
        mut deform: impl FnMut(ContactVertex) -> Option<([f32; 3], [f32; 3])>,
    ) -> RenderResult<()> {
        let mut updates = Vec::new();
        for v in self.contact_vertices() {
            if let Some((d, n)) = deform(v) {
                let d = Vec3::from_array(d);
                let n = Vec3::from_array(n);
                if !d.is_finite()
                    || d.length() > 0.05
                    || !n.is_finite()
                    || n.length_squared() < 0.5
                    || n.length_squared() > 1.5
                {
                    return Err("invalid or out-of-range actual surface contact".into());
                }
                updates.push((v, d, n.normalize()));
            }
        }
        let motion = self.rig.dynamics().body_metrics().tissues;
        for (v, d, n) in updates {
            let p = &mut self.parts[v.part];
            p.frame.positions[v.vertex] = (Vec3::from_array(v.position) + d).to_array();
            p.frame.normals[v.vertex] = n.to_array();
            let mut net = d;
            if !self.source_pose {
                for (i, &w) in p.verts[v.vertex].soft.iter().enumerate() {
                    net += Vec3::from_array(motion[i].displacement_m.map(|v| v as f32)) * w;
                }
            }
            p.transfer_m[v.vertex] = net.length();
        }
        self.max_transfer_m = self
            .parts
            .iter()
            .flat_map(|p| p.transfer_m.iter().copied())
            .fold(0., f32::max);
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn ray_barycentric_triangle() {
        let a = Vec3::ZERO;
        let b = Vec3::X;
        let c = Vec3::Y;
        let (t, u, v) = hit_triangle(Vec3::new(0.25, 0.25, 1.), -Vec3::Z, a, b, c).unwrap();
        assert_eq!((t, u, v), (1., 0.25, 0.25));
        assert!(hit_triangle(Vec3::new(0.8, 0.8, 1.), -Vec3::Z, a, b, c).is_none());
    }
}

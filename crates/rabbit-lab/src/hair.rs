//! Original procedural guide/ribbon groom for the authorized local LocalAsset scalp.
//! No cap mesh, borrowed textures, hidden body geometry or external hair asset.
//! Rigid head attachment by default. Optional coarse guide-chain dynamics is independent.
use crate::hair_motion::{MotionGeometry, RowBinding, N};
use crate::local_asset::HeadGeometry;
use glam::{Vec3, Vec3A};
use rabbit_body::Detail;
use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use rabbit_render::{ImageRgba8, PbrAtlas, PbrVertex, RenderResult, VertexMaterial, WrapMode};
use serde_json::{json, Value};
use std::f32::consts::{PI, TAU};
const CENTER: Vec3 = Vec3::new(0., 1.595, 0.014);
const RADII: Vec3 = Vec3::new(0.078, 0.096, 0.096);
const T_BINS: usize = 48;
const P_BINS: usize = 96;
pub struct HairGeometry {
    pub topology: SurfaceTopology,
    pub frame: SurfaceFrame,
    pub palette: Vec<VertexMaterial>,
    pub uv: Vec<PbrVertex>,
    pub atlas: PbrAtlas,
    pub stats: Value,
    pub motion: MotionGeometry,
}
fn smooth(x: f32) -> f32 {
    let x = x.clamp(0., 1.);
    x * x * (3. - 2. * x)
}
fn random(i: u32, salt: u32) -> f32 {
    let mut x = i
        .wrapping_mul(0x9e3779b9)
        .wrapping_add(salt.wrapping_mul(0x85ebca6b));
    x ^= x >> 16;
    x = x.wrapping_mul(0x7feb352d);
    x ^= x >> 15;
    x = x.wrapping_mul(0x846ca68b);
    x ^= x >> 16;
    (x >> 8) as f32 / 16_777_216.
}
fn spherical(v: Vec3) -> (f32, f32) {
    let d = v.try_normalize().unwrap_or(Vec3::Y);
    (d.y.clamp(-1., 1.).acos(), d.x.atan2(d.z))
}
fn direction(theta: f32, phi: f32) -> Vec3 {
    Vec3::new(
        theta.sin() * phi.sin(),
        theta.cos(),
        theta.sin() * phi.cos(),
    )
}
fn radial(p: Vec3) -> Vec3 {
    ((p - CENTER) / (RADII * RADII))
        .try_normalize()
        .unwrap_or(Vec3::Y)
}
fn density(p: Vec3) -> f32 {
    // Weighted root density transitions over a few millimetres instead of
    // accepting/rejecting entire triangles at an abrupt forehead edge.
    let front = smooth((p.z + 0.004) / 0.102);
    let temple = (p.x.abs() / 0.076).clamp(0., 1.);
    let line = 1.557 + 0.075 * front + 0.010 * front * temple;
    if p.x.abs() >= 0.075 && p.y <= 1.615 {
        return 0.;
    }
    smooth((p.y - line + 0.0035) / 0.008)
}
struct ScalpEnvelope {
    bins: Vec<f32>,
}
impl ScalpEnvelope {
    fn new(head: &HeadGeometry) -> Self {
        let mut bins = vec![0f32; T_BINS * P_BINS];
        for &p in &head.frame.positions[..head.source_vertices as usize] {
            let v = (Vec3::from_array(p) - CENTER) / RADII;
            let (theta, phi) = spherical(v);
            let ti = ((theta / PI * T_BINS as f32) as usize).min(T_BINS - 1);
            let pi = (((phi + PI).rem_euclid(TAU) / TAU * P_BINS as f32) as usize).min(P_BINS - 1);
            let idx = ti * P_BINS + pi;
            bins[idx] = bins[idx].max(v.length());
        }
        // Fill holes with a conservative neighbour envelope, then smooth the
        // angular field to remove discrete radial jumps along a guide.
        let mut expanded = vec![0.98f32; bins.len()];
        for t in 0..T_BINS {
            for p in 0..P_BINS {
                let mut r = 0.98f32;
                for dt in -1..=1 {
                    for dp in -1..=1 {
                        let ti = (t as i32 + dt).clamp(0, T_BINS as i32 - 1) as usize;
                        let pi = (p as i32 + dp).rem_euclid(P_BINS as i32) as usize;
                        r = r.max(bins[ti * P_BINS + pi]);
                    }
                }
                expanded[t * P_BINS + p] = r;
            }
        }
        for t in 0..T_BINS {
            for p in 0..P_BINS {
                let mut total = 0.;
                let mut sum = 0.;
                for dt in -1i32..=1 {
                    for dp in -1i32..=1 {
                        let ti = (t as i32 + dt).clamp(0, T_BINS as i32 - 1) as usize;
                        let pi = (p as i32 + dp).rem_euclid(P_BINS as i32) as usize;
                        let w = ((2 - dt.abs()) * (2 - dp.abs())) as f32;
                        sum += w * expanded[ti * P_BINS + pi];
                        total += w;
                    }
                }
                bins[t * P_BINS + p] = sum / total + 0.006;
            }
        }
        Self { bins }
    }
    // Bilinear sampling of coarse angular silhouette (not a collision solver).
    fn radius(&self, theta: f32, phi: f32) -> f32 {
        let y = (theta / PI * T_BINS as f32 - 0.5).clamp(0., (T_BINS - 1) as f32);
        let x = ((phi + PI).rem_euclid(TAU) / TAU * P_BINS as f32 - 0.5).rem_euclid(P_BINS as f32);
        let (t, p) = (y.floor() as usize, x.floor() as usize);
        let (t1, p1) = ((t + 1).min(T_BINS - 1), (p + 1) % P_BINS);
        let (fy, fx) = (y.fract(), x.fract());
        let a = self.bins[t * P_BINS + p] * (1. - fx) + self.bins[t * P_BINS + p1] * fx;
        let b = self.bins[t1 * P_BINS + p] * (1. - fx) + self.bins[t1 * P_BINS + p1] * fx;
        a * (1. - fy) + b * fy
    }
}
#[derive(Clone, Copy)]
struct Root {
    p: Vec3,
    n: Vec3,
}
fn roots(head: &HeadGeometry, count: usize) -> RenderResult<(Vec<Root>, f32)> {
    let mut triangles = Vec::new();
    let mut area = 0f32;
    for t in head.topology.indices[..head.source_triangles as usize * 3].chunks_exact(3) {
        let ps = [t[0], t[1], t[2]].map(|i| Vec3::from_array(head.frame.positions[i as usize]));
        let weight = ps.iter().copied().map(density).sum::<f32>() / 3.;
        if weight <= 0. {
            continue;
        }
        let a = 0.5 * (ps[1] - ps[0]).cross(ps[2] - ps[0]).length() * weight;
        if a.is_finite() && a > 1e-10 {
            area += a;
            triangles.push(([t[0], t[1], t[2]], area));
        }
    }
    if triangles.len() < 32 || area < 0.01 {
        return Err("insufficient actual scalp triangles for guides".into());
    }
    let mut out = Vec::with_capacity(count);
    for i in 0..count {
        let u = (i as f32 + 0.12 + 0.76 * random(i as u32, 17)) / count as f32 * area;
        let t = triangles[triangles
            .partition_point(|(_, sum)| *sum < u)
            .min(triangles.len() - 1)]
        .0;
        let r = random(i as u32, 53).sqrt();
        let s = random(i as u32, 99);
        let weights = [1. - r, r * (1. - s), r * s];
        let mut p = Vec3::ZERO;
        let mut n = Vec3::ZERO;
        for (j, w) in t.into_iter().zip(weights) {
            p += Vec3::from_array(head.frame.positions[j as usize]) * w;
            n += Vec3::from_array(head.frame.normals[j as usize]) * w;
        }
        out.push(Root {
            p,
            n: n.try_normalize().unwrap_or_else(|| radial(p)),
        });
    }
    Ok((out, area))
}
fn curve(root: Root, env: &ScalpEnvelope, i: u32, steps: usize) -> Vec<Vec3> {
    let s0 = (root.p - CENTER) / RADII;
    let (t0, p0) = spherical(s0);
    // Off-centre part and coherent side/back sweep. Front guides sweep across the
    // scalp before falling toward cheeks/jaw; rear guides descend toward nape.
    // Interleaved wisps at the part; outside its narrow band the sweep is coherent.
    let side = if random(i, 111) < smooth((root.p.x + 0.018 + 0.0035) / 0.007) {
        1.
    } else {
        -1.
    };
    let front = smooth((root.p.z + 0.008) / 0.09);
    let target_phi = if front > 0.10 {
        side * (p0.abs() + (1.15 - p0.abs()).max(0.) * front + 0.16 + 0.12 * random(i, 3))
    } else {
        p0 + side * (0.10 + 0.24 * random(i, 3))
    };
    let delta_phi = (target_phi - p0 + PI).rem_euclid(TAU) - PI;
    let end_theta = (t0 + 0.32 + 0.20 * random(i, 6))
        .max(1.52 + 0.22 * random(i, 11))
        .min(1.93);
    let drop = 0.024 + 0.025 * random(i, 29);
    let lift = 0.003 + 0.0065 * random(i, 31) + if i.is_multiple_of(23) { 0.004 } else { 0. };
    let mut points = Vec::with_capacity(steps + 1);
    for k in 0..=steps {
        let q = k as f32 / steps as f32;
        if k == 0 {
            // Slightly buried root prevents visible floating cut edges.
            points.push(root.p - root.n * 0.00025);
            continue;
        }
        let theta = t0 + (end_theta - t0) * q.powf(1.12);
        let phi = p0
            + delta_phi * smooth((q * 1.52).min(1.))
            + (q * PI).sin() * 0.045 * (2. * random(i, 7) - 1.);
        let dir = direction(theta, phi);
        let throat = env.radius(theta, phi);
        let radius = s0
            .length()
            .lerp(throat, smooth(q * 5.))
            .max(throat * smooth(q * 5.));
        let p = CENTER + dir * RADII * radius;
        let radial_n = radial(p);
        let mut p = p + radial_n * (0.00035 + lift * (PI * q).sin() + 0.0018 * q);
        // Static authored layered bob tips, not a simulated gravity displacement.
        p.y -= drop * smooth((q - 0.58) / 0.42);
        p += Vec3::new(side, 0., 0.) * (0.0025 * (q * TAU).sin() * (random(i, 19) - 0.25));
        points.push(p)
    }
    points
}
trait Lerp {
    fn lerp(self, to: Self, t: f32) -> Self;
}
impl Lerp for f32 {
    fn lerp(self, to: f32, t: f32) -> f32 {
        self + (to - self) * t
    }
}
fn lookup(points: &[Vec3], q: f32) -> Vec3 {
    let t = q.clamp(0., 1.) * (points.len() - 1) as f32;
    let i = (t as usize).min(points.len() - 2);
    points[i].lerp(points[i + 1], t - i as f32)
}
fn alpha_atlas() -> RenderResult<PbrAtlas> {
    let (w, h) = (96, 192);
    let mut data = Vec::with_capacity((w * h * 4) as usize);
    for y in 0..h {
        let v = y as f32 / (h - 1) as f32;
        for x in 0..w {
            let u = x as f32 / (w - 1) as f32;
            let mut weight = 0f32;
            let mut shade = 0.86;
            // Each card is a cluster of six fine filament alpha strips, not
            // an opaque flat cap, with tapered uneven tips and subtle variation.
            for k in 0..6 {
                let f = k as f32;
                let center = 0.10
                    + f * 0.16
                    + 0.014 * (v * 7. + f * 1.7).sin()
                    + 0.008 * (v * 19. + f).sin();
                let width = 0.050 + 0.010 * random(k, 13);
                let end = 0.83 + 0.17 * random(k, 21);
                let a = (-((u - center) / width).powi(2)).exp()
                    * (1. - smooth((v - (end - 0.08)) / 0.08));
                if a > weight {
                    weight = a;
                    shade = 0.67 + 0.30 * random(k, 45) + 0.025 * (v * 40. + f).sin();
                }
            }
            let edge = smooth(u / 0.045) * smooth((1. - u) / 0.045);
            let rootfill = (1. - smooth(v / 0.045)) * 0.70 * edge;
            let alpha = weight.max(rootfill) * edge;
            let c = (shade.clamp(0., 1.) * 255.) as u8;
            data.extend([c, c, c, (alpha.clamp(0., 1.) * 255.) as u8]);
        }
    }
    Ok(PbrAtlas {
        base_color: Some(ImageRgba8::new(w, h, data)?),
        wrap_u: WrapMode::Clamp,
        wrap_v: WrapMode::Clamp,
        ..Default::default()
    })
}
pub fn generate(detail: Detail) -> RenderResult<HairGeometry> {
    let h = crate::local_asset::local_head(false, false)?;
    build(&h, detail)
}
fn build(head: &HeadGeometry, detail: Detail) -> RenderResult<HairGeometry> {
    let (guides, cards_per, segments) = if detail == Detail::Close {
        (3000usize, 3usize, 12usize)
    } else {
        (1400, 2, 8)
    };
    let env = ScalpEnvelope::new(head);
    let (roots, area) = roots(head, guides)?;
    let count = guides * cards_per;
    // Deterministic stratified selection of actual authored guide curves.
    // The full ribbons remain visually identical in the rigid/default mode.
    let all_curves: Vec<_> = roots
        .iter()
        .enumerate()
        .map(|(i, &r)| curve(r, &env, i as u32, segments))
        .collect();
    let physics_count = if detail == Detail::Close { 240 } else { 120 };
    let physics_chains: Vec<[Vec3A; N]> = (0..physics_count)
        .map(|i| {
            let c = &all_curves[(i * guides + guides / 2) / physics_count];
            std::array::from_fn(|k| Vec3A::from(lookup(c, k as f32 / (N - 1) as f32)))
        })
        .collect();
    let guide_binding: Vec<_> = all_curves
        .iter()
        .map(|c| {
            let root = Vec3A::from(c[0]);
            let tip = Vec3A::from(c[segments]);
            // Root proximity dominates; terminal direction prevents neighboring
            // roots across the part from following a physically unrelated lock.
            physics_chains
                .iter()
                .enumerate()
                .min_by(|(_, a), (_, b)| {
                    let score = |x: &&[Vec3A; N]| {
                        root.distance_squared(x[0]) + 0.18 * tip.distance_squared(x[N - 1])
                    };
                    score(a).total_cmp(&score(b))
                })
                .map(|(i, _)| i)
                .unwrap_or(0)
        })
        .collect();
    let mut rows = Vec::with_capacity(count * (segments + 1));
    let mut positions = Vec::with_capacity(count * (segments + 1) * 2);
    let mut normals = Vec::with_capacity(positions.capacity());
    let mut palette = Vec::with_capacity(positions.capacity());
    let mut uv = Vec::with_capacity(positions.capacity());
    let mut indices = Vec::with_capacity(count * segments * 6);
    let atlas = alpha_atlas()?;
    let (mut min_len, mut max_len) = (f32::INFINITY, 0f32);
    for (i, &root) in roots.iter().enumerate() {
        let points = &all_curves[i];
        let length: f32 = points.windows(2).map(|p| p[0].distance(p[1])).sum();
        min_len = min_len.min(length);
        max_len = max_len.max(length);
        for j in 0..cards_per {
            let seed = (i * cards_per + j) as u32;
            let offset =
                (j as f32 - (cards_per - 1) as f32 * 0.5) * (0.00085 + 0.00045 * random(seed, 23));
            // Dense short under-fibers cover roots with actual ribbons, not a cap.
            let end = if j == 0 {
                0.27 + 0.19 * random(seed, 55)
            } else if root.p.z > 0.055 && root.p.y > 1.62 {
                0.62 + 0.27 * random(seed, 55)
            } else {
                0.80 + 0.20 * random(seed, 55)
            };
            let width = 0.00065 + 0.0006 * random(seed, 67);
            let layer = (random(seed, 71) - 0.4) * 0.0018;
            let shade = 0.60 + 0.80 * random(seed, 81);
            let start = positions.len() as u32;
            for k in 0..=segments {
                let q = k as f32 / segments as f32;
                let s = q * end;
                let sample = s * (N - 1) as f32;
                let segment = (sample as usize).min(N - 2);
                rows.push(RowBinding {
                    chain: guide_binding[i],
                    segment,
                    t: sample - segment as f32,
                });
                let center = lookup(points, s);
                let tangent = (lookup(points, (s + 0.025).min(1.))
                    - lookup(points, (s - 0.025).max(0.)))
                .try_normalize()
                .unwrap_or(Vec3::NEG_Y);
                let outward = radial(center);
                let base_side = tangent.cross(outward).try_normalize().unwrap_or(Vec3::X);
                let base_n = base_side.cross(tangent).try_normalize().unwrap_or(outward);
                // Vary ribbon facing around the longitudinal direction to give
                // the side/back locks real volume instead of edge-on sheet gaps.
                let twist = (random(seed, 97) - 0.5) * 1.28 * smooth(q * 3.5);
                let side = (base_side * twist.cos() + base_n * twist.sin()).normalize();
                let n = side.cross(tangent).try_normalize().unwrap_or(outward);
                let authored_wave = (q * TAU * (1.4 + random(seed, 84)) + random(seed, 87) * TAU)
                    .sin()
                    * (PI * q).sin()
                    * (0.0007 + 0.0007 * random(seed, 93));
                let p = center
                    + side * (offset * (1. + q * 0.65) + authored_wave)
                    + n * layer * smooth(q * 5.);
                let half = width * (1. - 0.62 * q) * (0.75 + 0.25 * (q * PI).sin());
                let tint = (0.82 + 0.26 * q) * shade;
                // Chestnut brown variation, linear RGB (atlas introduces filament-scale modulation).
                let mat = VertexMaterial::hair(
                    [0.048 * tint, 0.023 * tint, 0.0105 * tint],
                    0.52 + 0.15 * random(seed, 91),
                );
                for (u, x) in [(0., p - side * half), (1., p + side * half)] {
                    positions.push(x.to_array());
                    normals.push(n.to_array());
                    palette.push(mat);
                    uv.push(
                        PbrVertex::new([u, q], 0.)
                            .with_alpha_cutoff(0.36)
                            .with_double_sided(true),
                    );
                }
            }
            for k in 0..segments as u32 {
                let a = start + 2 * k;
                let b = a + 1;
                let c = a + 2;
                let d = c + 1;
                // Correct outward CCW; two-sided material handles the reverse face.
                indices.extend([a, b, c, b, d, c]);
            }
        }
    }
    let id = if detail == Detail::Close {
        0x4c4f434d48410100
    } else {
        0x4c4f434d48410101
    };
    let topology = SurfaceTopology {
        mesh_id: id,
        lod: if detail == Detail::Close { 0 } else { 1 },
        vertex_count: positions.len() as u32,
        indices,
    };
    let frame = SurfaceFrame {
        mesh_id: id,
        time_s: 0.,
        positions,
        normals,
    };
    topology.validate()?;
    topology.validate_frame(&frame)?;
    let stats = json!({"style":"layered side-swept chestnut bob","procedural":true,
        "actual_scalp_guides":guides,"ribbons":count,"segments_per_ribbon":segments,
        "render_vertices":topology.vertex_count,"render_triangles":topology.indices.len()/3,
        "weighted_scalp_sampling_area_m2":area,"guide_length_min_m":min_len,"guide_length_max_m":max_len,
        "guide_root_offset_m":-0.00025,"alpha_mask_cutoff":0.36,"solid_cap_triangles":0,
        "strand_clusters_per_card":6,"motion":"rigid head attachment by default; optional true coarse guide dynamics"});
    Ok(HairGeometry {
        topology,
        frame,
        palette,
        uv,
        atlas,
        stats,
        motion: MotionGeometry {
            chains: physics_chains,
            rows,
        },
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn procedural_cluster_atlas_has_opaque_filaments_and_transparent_gaps() {
        let a = alpha_atlas().unwrap().base_color.unwrap();
        assert_eq!((a.width, a.height), (96, 192));
        assert!(a.rgba.chunks_exact(4).any(|p| p[3] > 230));
        assert!(a.rgba.chunks_exact(4).any(|p| p[3] < 30));
    }
    #[test]
    fn deterministic_ribbon_groom_on_ellipsoid_has_no_cap() {
        let mut p = vec![];
        let mut n = vec![];
        let mut ix = vec![];
        let (rings, cols) = (36u32, 64u32);
        for i in 0..=rings {
            for j in 0..=cols {
                let d = direction(PI * i as f32 / rings as f32, TAU * j as f32 / cols as f32);
                let x = CENTER + d * RADII;
                p.push(x.to_array());
                n.push(radial(x).to_array());
            }
        }
        for i in 0..rings {
            for j in 0..cols {
                let a = i * (cols + 1) + j;
                let b = a + 1;
                let c = a + cols + 1;
                ix.extend([a, b, c, b, c + 1, c]);
            }
        }
        let id = 3;
        let h = HeadGeometry {
            source_vertices: p.len() as u32,
            source_triangles: (ix.len() / 3) as u32,
            palette: vec![],
            topology: SurfaceTopology {
                mesh_id: id,
                lod: 0,
                vertex_count: p.len() as u32,
                indices: ix,
            },
            frame: SurfaceFrame {
                mesh_id: id,
                time_s: 0.,
                positions: p,
                normals: n,
            },
        };
        let a = build(&h, Detail::Far).unwrap();
        let b = build(&h, Detail::Far).unwrap();
        assert_eq!(a.frame.positions, b.frame.positions);
        assert_eq!(a.topology.indices, b.topology.indices);
        assert_eq!(a.stats["solid_cap_triangles"], 0);
        assert_eq!(a.stats["ribbons"].as_u64().unwrap(), 2800);
        assert_eq!(a.topology.vertex_count as usize, a.palette.len());
        assert_eq!(a.uv.len(), a.palette.len());
        assert_eq!(a.topology.indices.len() / 3, 2800 * 8 * 2);
        assert_eq!(a.motion.chains, b.motion.chains);
        assert_eq!(a.motion.chains.len(), 120);
        assert_eq!(a.motion.rows.len() * 2, a.frame.positions.len());
        assert!(a
            .motion
            .rows
            .iter()
            .all(|r| r.chain < 120 && r.segment < N - 1 && (0. ..=1.).contains(&r.t)));
    }
}

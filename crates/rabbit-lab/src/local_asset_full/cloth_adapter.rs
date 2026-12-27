//! Mount an independent XPBD cloth proxy on the actual local clothed mesh.
//! The private packet contains coarse garment topology and numerical body
//! surface samples, not a second render body. All distances are metres.
use super::{number, skin_cached, tissue, vec3, Bone, CachedTransform, Part, Vertex};
use glam::{Vec3, Vec3A};
use rabbit_cloth::{Cloth, ContactPlane, Material, ShellOptions};
use rabbit_render::RenderResult;
use serde_json::{json, Value};
use std::path::Path;
use std::time::Instant;

#[derive(Clone, Copy)]
struct Blend {
    ids: [usize; 8],
    weights: [f32; 8],
    contact: Option<([usize; 3], [f32; 3])>,
}
struct PartMap {
    part: usize,
    link: Vec<Blend>,
    original: Vec<Vec3A>,
    deformed: Vec<Vec3A>,
    before_n: Vec<Vec3A>,
    after_n: Vec<Vec3A>,
}

pub(super) struct ClothAdapter {
    solver: Cloth,
    binding: Vec<Vertex>,
    contact_binding: Vec<Vertex>,
    fine_binding: Vec<Vertex>,
    enabled_contact: Vec<bool>,
    maps: Vec<PartMap>,
    targets: Vec<Vec3>,
    planes: Vec<Option<ContactPlane>>,
    fine_planes: Vec<ContactPlane>,
    offsets: Vec<Vec3A>,
    version: String,
    fine_parallel: bool,
    initialized: bool,
    last_time: f64,
    pub step_ms: f64,
    pub apply_ms: f64,
    fine_before_m: f32,
    fine_after_m: f32,
    fine_max_offset_m: f32,
    peak_strain: f32,
    peak_tensile: f32,
    peak_compression: f32,
    peak_over20: usize,
    peak_proxy_pen_m: f32,
    peak_fine_residual_m: f32,
}
fn array(v: &Value, n: usize) -> RenderResult<&[Value]> {
    v.as_array()
        .filter(|a| a.len() == n)
        .map(Vec::as_slice)
        .ok_or("cloth packet vector length mismatch".into())
}
fn blend_ids<const N: usize>(v: &Value, max: usize) -> RenderResult<[usize; N]> {
    let mut ids = [0; N];
    for (i, x) in array(v, N)?.iter().enumerate() {
        ids[i] = x
            .as_u64()
            .and_then(|u| usize::try_from(u).ok())
            .filter(|&u| u < max)
            .ok_or("cloth packet index out of bounds")?;
    }
    Ok(ids)
}
fn blend_weights<const N: usize>(v: &Value) -> RenderResult<[f32; N]> {
    let mut w = [0.; N];
    for (i, x) in array(v, N)?.iter().enumerate() {
        w[i] = number(x)?;
    }
    if w.iter().any(|v| !(0.0..=1.0).contains(v)) || (w.iter().sum::<f32>() - 1.).abs() > 0.005 {
        return Err("cloth packet invalid blend weights".into());
    }
    Ok(w)
}
fn bindings(
    v: &Value,
    keys: [&str; 4],
    bones: &[Bone; 16],
    max: usize,
) -> RenderResult<Vec<Vertex>> {
    let p = v[keys[0]]
        .as_array()
        .filter(|a| !a.is_empty() && a.len() <= max)
        .ok_or("cloth sample count")?;
    let n = array(&v[keys[1]], p.len())?;
    let ids = array(&v[keys[2]], p.len())?;
    let weights = array(&v[keys[3]], p.len())?;
    p.iter()
        .enumerate()
        .map(|(i, x)| {
            let p = vec3(x)?;
            let normal = vec3(&n[i])?.try_normalize().ok_or("cloth sample normal")?;
            let ids = blend_ids(&ids[i], 16)?;
            let w = blend_weights(&weights[i])?;
            Ok(Vertex::new(p, normal, ids, w, tissue(p, bones, ids, w)))
        })
        .collect()
}
fn indices<const N: usize>(v: &Value, n: usize, max: usize) -> RenderResult<Vec<[usize; N]>> {
    v.as_array()
        .filter(|a| a.len() <= max)
        .ok_or("cloth index list size")?
        .iter()
        .map(|v| {
            let mut out = [0; N];
            for (i, k) in array(v, N)?.iter().enumerate() {
                out[i] = k
                    .as_u64()
                    .and_then(|u| usize::try_from(u).ok())
                    .filter(|x| *x < n)
                    .ok_or("cloth index out of bounds")?;
            }
            Ok(out)
        })
        .collect()
}
fn zero_plane() -> ContactPlane {
    ContactPlane {
        point: Vec3::ZERO,
        normal: Vec3::Y,
        velocity: Vec3::ZERO,
    }
}
#[derive(Default, Copy, Clone)]
struct FineStats {
    before_m: f32,
    after_m: f32,
    max_offset_m: f32,
}
impl FineStats {
    fn merge(&mut self, other: Self) {
        self.before_m = self.before_m.max(other.before_m);
        self.after_m = self.after_m.max(other.after_m);
        self.max_offset_m = self.max_offset_m.max(other.max_offset_m);
    }
}
struct FineInputs<'a> {
    offsets: &'a [Vec3A],
    fine_planes: &'a [ContactPlane],
    thickness: f32,
}
fn apply_fine_part(
    map: &mut PartMap,
    frame: &mut rabbit_contracts::SurfaceFrame,
    indices: &[u32],
    cloth_offset_m: &mut [f32],
    input: &FineInputs<'_>,
) -> FineStats {
    let FineInputs {
        offsets,
        fine_planes,
        thickness,
    } = *input;
    let mut stats = FineStats::default();
    map.before_n.fill(Vec3A::ZERO);
    map.after_n.fill(Vec3A::ZERO);
    for (i, b) in map.link.iter().enumerate() {
        let original = Vec3A::from_array(frame.positions[i]);
        let mut d = Vec3A::ZERO;
        for (id, w) in b.ids.into_iter().zip(b.weights) {
            d += offsets[id] * w;
        }
        let mut target = original + d;
        if let Some((ids, weights)) = b.contact {
            // V3: interpolate the actual posed source triangle,
            // retaining locally continuous geometric contact.
            // V2 falls back to one exact old sample, same result.
            let mut point = Vec3A::ZERO;
            let mut normal = Vec3A::ZERO;
            for (id, w) in ids.into_iter().zip(weights) {
                if w > 0. {
                    point += Vec3A::from(fine_planes[id].point) * w;
                    normal += Vec3A::from(fine_planes[id].normal) * w;
                }
            }
            let normal = normal.try_normalize().unwrap_or(Vec3A::Y);
            let gap = (target - point).dot(normal);
            let penetration = (thickness - gap).max(0.);
            stats.before_m = stats.before_m.max(penetration);
            target += normal * penetration.min(0.012);
            stats.after_m = stats.after_m.max((penetration - 0.012).max(0.));
        }
        let moved = (target - original).length();
        map.original[i] = original;
        map.deformed[i] = target;
        frame.positions[i] = target.to_array();
        cloth_offset_m[i] = moved;
        stats.max_offset_m = stats.max_offset_m.max(moved);
    }
    // Measure actual fine triangle normal changes, not a coarse
    // voxel proxy's irregular triangulation. Preserve the authored
    // high-resolution vertex normal in the corresponding rotation.
    for tri in indices.chunks_exact(3) {
        let [a, b, c] = [tri[0] as usize, tri[1] as usize, tri[2] as usize];
        let normal_before =
            (map.original[b] - map.original[a]).cross(map.original[c] - map.original[a]);
        let [pa, pb, pc] = [a, b, c].map(|i| map.deformed[i]);
        let normal_after = (pb - pa).cross(pc - pa);
        for i in [a, b, c] {
            map.before_n[i] += normal_before;
            map.after_n[i] += normal_after;
        }
    }
    for i in 0..map.link.len() {
        if let (Some(a), Some(b)) = (
            map.before_n[i].try_normalize(),
            map.after_n[i].try_normalize(),
        ) {
            let n = Vec3A::from_array(frame.normals[i]);
            let cos = a.dot(b);
            // Exact shortest-arc rotation in vector form, with a
            // robust fallback only for the antiparallel case.
            let n = if cos > -0.9999 {
                let v = a.cross(b);
                let u = v.cross(n);
                n + u + v.cross(u) / (1. + cos)
            } else {
                Vec3A::from(
                    glam::Quat::from_rotation_arc(Vec3::from(a), Vec3::from(b)) * Vec3::from(n),
                )
            };
            frame.normals[i] = n.normalize_or_zero().to_array();
        }
    }
    stats
}
impl ClothAdapter {
    pub fn from_packet(base: &Path, parts: &[Part], bones: &[Bone; 16]) -> RenderResult<Self> {
        let version =
            std::env::var("RABBIT_DISABLED_CLOTH_PACKET").unwrap_or_else(|_| "v3-15".to_owned());
        let file = match version.as_str() {
            "v2" => "disabled-local-cloth.json",
            "v3-12" => "disabled-local-cloth-v3-12.json",
            "v3-15" => "disabled-local-cloth-v3-15.json",
            _ => return Err("unknown RABBIT_DISABLED_CLOTH_PACKET (v2|v3-12|v3-15)".into()),
        };
        let advanced = version != "v2";
        let data = std::fs::read(base.join(file))
            .map_err(|_| "LocalSample cloth packet missing; run matching local prepare script")?;
        if data.len() > 48 * 1024 * 1024 {
            return Err("cloth packet too large".into());
        }
        let v: Value = serde_json::from_slice(&data)?;
        let schema = if advanced {
            "rabbit.local_sample-cloth-v3"
        } else {
            "rabbit.local_sample-cloth-v2"
        };
        if v["schema"] != schema
            || v["source_sha256"] != crate::model_binding::LOCAL_LOCAL_SAMPLE_HASH
        {
            return Err("cloth source identity mismatch".into());
        }
        let binding = bindings(
            &v,
            ["positions", "normals", "ids", "weights"],
            bones,
            20_000,
        )?;
        let n = binding.len();
        let contact_binding = bindings(
            &v,
            [
                "contact_positions",
                "contact_normals",
                "contact_ids",
                "contact_weights",
            ],
            bones,
            n,
        )?;
        let fine_binding = bindings(
            &v,
            [
                "fine_contact_positions",
                "fine_contact_normals",
                "fine_contact_ids",
                "fine_contact_weights",
            ],
            bones,
            70_000,
        )?;
        if contact_binding.len() != n {
            return Err("cloth surface sample count mismatch".into());
        }
        let flags = |key: &str| -> RenderResult<Vec<bool>> {
            array(&v[key], n)?
                .iter()
                .map(|x| x.as_bool().ok_or("cloth flag".into()))
                .collect()
        };
        let enabled_contact = flags("contact_enabled")?;
        let pinned = flags("pinned")?;
        let rest = binding.iter().map(|b| b.p).collect();
        let triangles = indices::<3>(&v["triangles"], n, 100_000)?;
        let seams = indices::<2>(&v["seams"], n, 50_000)?;
        let solver = if advanced {
            let anchors = array(&v["anchor_weights"], n)?
                .iter()
                .map(number)
                .collect::<RenderResult<Vec<_>>>()?;
            Cloth::new_advanced(
                rest,
                triangles,
                &seams,
                &pinned,
                &anchors,
                Material::default(),
                ShellOptions::default(),
            )?
        } else {
            Cloth::new(rest, triangles, &seams, &pinned, Material::default())?
        };
        let mut maps = Vec::new();
        for m in v["maps"]
            .as_array()
            .filter(|x| x.len() <= 16)
            .ok_or("cloth part map")?
        {
            let source_id = m["part"]
                .as_u64()
                .and_then(|u| usize::try_from(u).ok())
                .ok_or("cloth part id")?;
            let part = parts
                .iter()
                .position(|p| p.source_index == Some(source_id))
                .ok_or("missing cloth render part")?;
            if !parts[part].cloth_part || maps.iter().any(|x: &PartMap| x.part == part) {
                return Err("duplicate/unexpected cloth part".into());
            }
            let count = parts[part].verts.len();
            let ids = array(&m["particle_ids"], count)?;
            let w = array(&m["particle_weights"], count)?;
            let c = array(
                &m[if advanced {
                    "contact_triangles"
                } else {
                    "contact"
                }],
                count,
            )?;
            let bary = if advanced {
                Some(array(&m["contact_barycentric"], count)?)
            } else {
                None
            };
            let mut link = Vec::with_capacity(count);
            for i in 0..count {
                let contact = if let Some(bary) = bary {
                    let ids = array(&c[i], 3)?;
                    if ids.iter().all(|v| v.as_i64() == Some(-1)) {
                        None
                    } else {
                        Some((
                            blend_ids(&c[i], fine_binding.len())?,
                            blend_weights(&bary[i])?,
                        ))
                    }
                } else {
                    let sample = c[i].as_i64().ok_or("cloth fine collision index")?;
                    if sample < 0 {
                        None
                    } else {
                        let j = usize::try_from(sample)
                            .ok()
                            .filter(|&j| j < fine_binding.len())
                            .ok_or("cloth fine collision index out of bounds")?;
                        Some(([j, j, j], [1., 0., 0.]))
                    }
                };
                link.push(Blend {
                    ids: blend_ids(&ids[i], n)?,
                    weights: blend_weights(&w[i])?,
                    contact,
                });
            }
            maps.push(PartMap {
                part,
                link,
                original: vec![Vec3A::ZERO; count],
                deformed: vec![Vec3A::ZERO; count],
                before_n: vec![Vec3A::ZERO; count],
                after_n: vec![Vec3A::ZERO; count],
            });
        }
        maps.sort_by_key(|m| m.part);
        let fine_count = fine_binding.len();
        if maps.is_empty() {
            return Err("cloth proxy has no render mapping".into());
        }
        Ok(Self {
            solver,
            binding,
            contact_binding,
            fine_binding,
            enabled_contact,
            maps,
            targets: vec![Vec3::ZERO; n],
            planes: vec![None; n],
            fine_planes: vec![zero_plane(); fine_count],
            offsets: vec![Vec3A::ZERO; n],
            version,
            fine_parallel: std::thread::available_parallelism().is_ok_and(|n| n.get() >= 4)
                && std::env::var("RABBIT_DISABLED_CLOTH_FINE_SERIAL")
                    .ok()
                    .as_deref()
                    != Some("1"),
            initialized: false,
            last_time: 0.,
            step_ms: 0.,
            apply_ms: 0.,
            fine_before_m: 0.,
            fine_after_m: 0.,
            fine_max_offset_m: 0.,
            peak_strain: 0.,
            peak_tensile: 0.,
            peak_compression: 0.,
            peak_over20: 0,
            peak_proxy_pen_m: 0.,
            peak_fine_residual_m: 0.,
        })
    }
    fn clear_episode(&mut self) {
        self.peak_strain = 0.;
        self.peak_tensile = 0.;
        self.peak_compression = 0.;
        self.peak_over20 = 0;
        self.peak_proxy_pen_m = 0.;
        self.peak_fine_residual_m = 0.;
    }
    pub fn invalidate(&mut self) {
        self.clear_episode();
        self.initialized = false;
        self.step_ms = 0.;
        self.apply_ms = 0.;
        self.fine_before_m = 0.;
        self.fine_after_m = 0.;
        self.fine_max_offset_m = 0.;
    }
    fn targets(
        &mut self,
        cached: &[CachedTransform; 16],
        soft: &[Vec3A; 11],
        time: f64,
    ) -> RenderResult<()> {
        let reset = !self.initialized || time < self.last_time || time - self.last_time > 0.05;
        for i in 0..self.binding.len() {
            let (p, _, _) = skin_cached(&self.binding[i], cached, soft);
            self.targets[i] = Vec3::from_array(p);
            if self.enabled_contact[i] {
                let (p, n, _) = skin_cached(&self.contact_binding[i], cached, soft);
                let point = Vec3::from_array(p);
                let normal = Vec3::from_array(n);
                let velocity = if reset {
                    Vec3::ZERO
                } else {
                    self.planes[i]
                        .map(|old| (point - old.point) * 120.)
                        .unwrap_or(Vec3::ZERO)
                };
                self.planes[i] = Some(ContactPlane {
                    point,
                    normal,
                    velocity,
                });
            }
        }
        if reset {
            self.solver.reset(&self.targets)?;
            self.clear_episode();
        }
        self.initialized = true;
        self.last_time = time;
        Ok(())
    }
    pub fn tick(
        &mut self,
        cached: &[CachedTransform; 16],
        soft: &[Vec3A; 11],
        time: f64,
    ) -> RenderResult<()> {
        let t = Instant::now();
        self.targets(cached, soft, time)?;
        let m = self.solver.step(
            1. / 120.,
            &self.targets,
            &self.planes,
            &[],
            Vec3::NEG_Y * 9.81,
        )?;
        self.peak_strain = self.peak_strain.max(m.max_edge_strain);
        self.peak_tensile = self.peak_tensile.max(m.max_tensile_strain);
        self.peak_compression = self.peak_compression.max(m.max_compressive_strain);
        self.peak_over20 = self.peak_over20.max(m.edge_strain_above_20_pct);
        self.peak_proxy_pen_m = self.peak_proxy_pen_m.max(m.max_penetration_m);
        self.step_ms = t.elapsed().as_secs_f64() * 1000.;
        Ok(())
    }
    pub fn apply(
        &mut self,
        parts: &mut [Part],
        cached: &[CachedTransform; 16],
        soft: &[Vec3A; 11],
        time: f64,
    ) -> RenderResult<()> {
        let t = Instant::now();
        if !self.initialized || (self.last_time - time).abs() > 1e-5 {
            self.initialized = false;
            self.targets(cached, soft, time)?;
        }
        let pos = self.solver.positions();
        for ((out, &p), &target) in self.offsets.iter_mut().zip(pos).zip(&self.targets) {
            *out = Vec3A::from(p - target);
        }
        for (c, v) in self.fine_planes.iter_mut().zip(&self.fine_binding) {
            let (p, n, _) = skin_cached(v, cached, soft);
            c.point = Vec3::from_array(p);
            c.normal = Vec3::from_array(n);
        }
        self.fine_before_m = 0.;
        self.fine_after_m = 0.;
        self.fine_max_offset_m = 0.;
        let thickness = self.solver.material().thickness_m;
        let input = FineInputs {
            offsets: &self.offsets,
            fine_planes: &self.fine_planes,
            thickness,
        };
        let parallel = self.version != "v2" && self.fine_parallel;
        let stats = std::thread::scope(|scope| -> RenderResult<FineStats> {
            let mut stats = FineStats::default();
            let mut workers = Vec::with_capacity(2);
            let mut maps = self.maps.iter_mut().peekable();
            for (part_index, part) in parts.iter_mut().enumerate() {
                if maps.peek().is_some_and(|m| m.part == part_index) {
                    let map = maps.next().expect("checked map");
                    let indices = &part.indices;
                    let frame = &mut part.frame;
                    let cloth_offset_m = &mut part.cloth_offset_m;
                    // Large jersey and sleeve primitives are independent.
                    // Main thread handles the smaller trim. At most two
                    // scoped CPU workers, same ordered per-vertex operations.
                    if parallel && map.link.len() >= 12_000 && workers.len() < 2 {
                        let input = &input;
                        workers.push(scope.spawn(move || {
                            apply_fine_part(map, frame, indices, cloth_offset_m, input)
                        }));
                    } else {
                        stats.merge(apply_fine_part(map, frame, indices, cloth_offset_m, &input));
                    }
                }
            }
            if maps.peek().is_some() {
                return Err("cloth mapped part missing".into());
            }
            for worker in workers {
                stats.merge(
                    worker
                        .join()
                        .map_err(|_| "cloth fine transfer worker panicked")?,
                );
            }
            Ok(stats)
        })?;
        self.fine_before_m = stats.before_m;
        self.fine_after_m = stats.after_m;
        self.fine_max_offset_m = stats.max_offset_m;
        self.peak_fine_residual_m = self.peak_fine_residual_m.max(self.fine_after_m);
        self.apply_ms = t.elapsed().as_secs_f64() * 1000.;
        Ok(())
    }
    pub fn info(&self) -> Value {
        let m = self.solver.metrics();
        let mut info = json!({"packet_version":self.version,"initialized":self.initialized,"particles":self.binding.len(),"triangles":self.solver.triangles().len(),"mapped_vertices":self.maps.iter().map(|m|m.link.len()).sum::<usize>(),
            "steps":if self.initialized{m.steps}else{0},"step_ms":self.step_ms,"render_apply_ms":self.apply_ms,
            "edge_constraints":m.edge_constraints,"area_constraints":m.area_constraints,"bend_constraints":m.bend_constraints,"seams":m.seam_constraints,"pinned":m.pinned,
            "active_contacts":m.active_contacts,"self_pairs":m.self_pairs,
            "rms_edge_strain":m.rms_edge_strain,"max_edge_strain":m.max_edge_strain,"max_tensile_strain":m.max_tensile_strain,"max_compressive_strain":m.max_compressive_strain,"soft_anchors":m.soft_anchors,"edge_strain_above_20_pct":m.edge_strain_above_20_pct,
            "max_proxy_penetration_m":m.max_penetration_m,"max_pinned_penetration_m":m.max_pinned_penetration_m,
            "max_proxy_displacement_m":m.max_travel_m,"rms_proxy_displacement_m":m.rms_travel_m,
            "fine_penetration_before_m":self.fine_before_m,"fine_penetration_after_m":self.fine_after_m,"visible_cloth_displacement_max_m":self.fine_max_offset_m,
            "collision_model":if self.version=="v2"{"local moving tangent planes sampled from original body skin; limited sliding, no triangle CCD"}else{"closest source triangle barycentric moving tangent contacts; limited sliding, no triangle CCD"},
            "material":{"density_kg_m2":self.solver.material().density_kg_m2,"thickness_m":self.solver.material().thickness_m,"stretch_compliance":self.solver.material().stretch_compliance,"bend_compliance":self.solver.material().bend_compliance,"friction":self.solver.material().friction,"iterations":self.solver.material().iterations}});
        info["fine_parallel"] = json!(self.version != "v2" && self.fine_parallel);
        info["episode_peak_strain"] = json!(self.peak_strain);
        info["episode_peak_tensile"] = json!(self.peak_tensile);
        info["episode_peak_compression"] = json!(self.peak_compression);
        info["episode_peak_edges_over20"] = json!(self.peak_over20);
        info["episode_peak_proxy_penetration_m"] = json!(self.peak_proxy_pen_m);
        info["episode_peak_fine_residual_m"] = json!(self.peak_fine_residual_m);
        info
    }
}

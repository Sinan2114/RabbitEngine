use super::super::source_rig::SourceRig;
use super::*;
use std::collections::BTreeMap;

struct Term {
    id: usize,
    w: f32,
    p: Vec3A,
}
struct Proxy {
    terms: Vec<Term>,
    soft: [f32; 11],
}
/// Source weighted first moments for garment proxy targets, and true
/// barycentric coarse/fine contact samples from the same authorized GLB.
pub(super) struct SourceSampling {
    proxy: Vec<Proxy>,
    coarse: Vec<([usize; 3], [f32; 3])>,
    coarse_vertices: Vec<Vertex>,
    coarse_frame: Vec<(Vec3, Vec3)>,
    fine: Vec<Vertex>,
}
fn fingerprint(b: &[u8]) -> String {
    format!(
        "{:016x}",
        b.iter()
            .fold(14695981039346656037u64, |h, &v| (h ^ u64::from(v))
                .wrapping_mul(1099511628211))
    )
}
fn cell(p: [f64; 3], s: f64) -> [i32; 3] {
    p.map(|v| (v / s).floor() as i32)
}
impl SourceSampling {
    #[allow(clippy::too_many_arguments)]
    pub(super) fn load(
        base: &Path,
        version: &str,
        packet: &[u8],
        v: &Value,
        parts: &[Part],
        bones: &[Bone; 16],
        bind: &[Vertex],
        coarse_bind: &[Vertex],
        fine_bind: &[Vertex],
        corrective_binding: Option<&CorrectiveBinding>,
        rig: &SourceRig,
    ) -> RenderResult<Self> {
        if version == "v2" {
            return Err("V2 packet has no exact 52-source contact provenance".into());
        }
        let data = std::fs::read(base.join(format!("cloth-source-rig-{version}.json")))?;
        if data.len() > 48 * 1024 * 1024 {
            return Err("source cloth cache too large".into());
        }
        let s: Value = serde_json::from_slice(&data)?;
        if s["schema"] != "rabbit.local_sample-cloth-source-rig-v1"
            || s["source_sha256"] != crate::model_binding::LOCAL_LOCAL_SAMPLE_HASH
            || s["packet_fnv64"] != fingerprint(packet)
            || s["cell_m"] != v["cell_m"]
        {
            return Err("source cloth packet fingerprint mismatch".into());
        }
        let n = bind.len();
        let size = v["cell_m"]
            .as_f64()
            .filter(|x| *x >= 0.005 && *x <= 0.05)
            .ok_or("source cloth cell size")?;
        let mut cell_indices = BTreeMap::new();
        for (i, p) in array(&v["positions"], n)?.iter().enumerate() {
            let a: [f64; 3] = serde_json::from_value(p.clone())?;
            if cell_indices.insert(cell(a, size), i).is_some() {
                return Err("duplicate source cloth voxel".into());
            }
        }
        let manifest: Value = serde_json::from_slice(&std::fs::read(base.join("manifest.json"))?)?;
        let mut counts = vec![0usize; n];
        let mut avg_soft = vec![[0f64; 11]; n];
        for part in parts {
            let Some(i) = part.source_index else { continue };
            let name = manifest["parts"][i]["name"]
                .as_str()
                .ok_or("source cloth part name")?;
            if !name.starts_with("Local garment /")
                || !(name.ends_with("/ jersey") || name.ends_with("/ sleeves"))
            {
                continue;
            }
            if part.source_rig_ids.is_none() {
                return Err("missing actual source fabric influences".into());
            }
            for vert in &part.verts {
                let c = cell(vert.p.to_array().map(f64::from), size);
                let idx = *cell_indices
                    .get(&c)
                    .ok_or("source cloth voxel membership mismatch")?;
                counts[idx] += 1;
                for (a, w) in avg_soft[idx].iter_mut().zip(vert.soft) {
                    *a += f64::from(w);
                }
            }
        }
        let mut proxy = Vec::with_capacity(n);
        for (i, row) in array(&s["proxy_terms"], n)?.iter().enumerate() {
            if counts[i] == 0 || s["proxy_cell_counts"][i].as_u64() != Some(counts[i] as u64) {
                return Err("source cloth voxel counts differ".into());
            }
            let mut terms = Vec::new();
            let mut center = Vec3A::ZERO;
            let mut sum = 0.;
            for t in row
                .as_array()
                .filter(|t| !t.is_empty() && t.len() <= 52)
                .ok_or("proxy source term count")?
            {
                let t = array(t, 3)?;
                let id = t[0].as_u64().filter(|&i| i < 52).ok_or("source term ID")? as usize;
                let w = number(&t[1])?;
                if !(0.0..=1.0).contains(&w) {
                    return Err("invalid source term weight".into());
                }
                let p = Vec3A::from(vec3(&t[2])?);
                center += p * w;
                sum += w;
                terms.push(Term { id, w, p });
            }
            if (sum - 1.).abs() > 0.005 || (center - Vec3A::from(bind[i].p)).length() > 1e-5 {
                return Err("source proxy first moment mismatch".into());
            }
            proxy.push(Proxy {
                terms,
                soft: avg_soft[i].map(|x| (x / counts[i] as f64) as f32),
            });
        }
        let mut bank = bindings(
            &s,
            [
                "contact_bank_positions",
                "contact_bank_normals",
                "contact_bank_canonical_ids",
                "contact_bank_weights",
            ],
            bones,
            70_000,
            corrective_binding,
        )?;
        let bank_count = bank.len();
        for (b, ids) in bank
            .iter_mut()
            .zip(array(&s["contact_bank_source_ids"], bank_count)?)
        {
            let full = blend_ids::<4>(ids, 52)?;
            for ((f, c), w) in full.into_iter().zip(b.ids).zip(b.w) {
                if w > 0. && rig.canonical_segment(f) != Some(c) {
                    return Err("source contact weights mismatch".into());
                }
            }
            b.ids = full;
        }
        let raw_coarse = indices::<3>(&s["coarse_triangles"], bank.len(), n)?;
        if raw_coarse.len() != n {
            return Err("coarse source contact length".into());
        }
        let bars = array(&s["coarse_barycentric"], n)?;
        // Skin each unique coarse sample once on each physics tick.
        let mut unique = BTreeMap::new();
        let mut coarse_vertices = Vec::new();
        let mut coarse = Vec::with_capacity(n);
        for (i, tri) in raw_coarse.into_iter().enumerate() {
            let w = blend_weights::<3>(&bars[i])?;
            let rest = (0..3).map(|k| bank[tri[k]].p * w[k]).sum::<Vec3>();
            if rest.distance(coarse_bind[i].p) > 1e-5 {
                return Err("coarse source triangle rest point mismatch".into());
            }
            let remapped = tri.map(|k| {
                *unique.entry(k).or_insert_with(|| {
                    let k0 = coarse_vertices.len();
                    coarse_vertices.push(bank[k]);
                    k0
                })
            });
            coarse.push((remapped, w));
        }
        let map = array(&s["fine_map"], fine_bind.len())?;
        let mut fine = Vec::with_capacity(map.len());
        for (i, m) in map.iter().enumerate() {
            let j = m
                .as_u64()
                .filter(|&v| (v as usize) < bank.len())
                .ok_or("fine source vertex ID")? as usize;
            if bank[j].p.distance(fine_bind[i].p) > 1e-6 || bank[j].n.dot(fine_bind[i].n) < 0.9999 {
                return Err("source fine triangle vertex mismatch".into());
            }
            fine.push(bank[j]);
        }
        let coarse_frame = vec![(Vec3::ZERO, Vec3::Y); coarse_vertices.len()];
        Ok(Self {
            proxy,
            coarse,
            coarse_vertices,
            coarse_frame,
            fine,
        })
    }
    pub(super) fn prepare_coarse(
        &mut self,
        palette: &[CachedTransform; 52],
        soft: &[Vec3A; 11],
        corrective: Option<&CorrectivePose>,
    ) {
        for (out, v) in self.coarse_frame.iter_mut().zip(&self.coarse_vertices) {
            let (p, n, _, _) = skin_cached_corrected(v, palette, soft, corrective);
            *out = (Vec3::from_array(p), Vec3::from_array(n));
        }
    }
    pub(super) fn coarse(&self, i: usize) -> (Vec3, Vec3) {
        let (tri, w) = self.coarse[i];
        let p = (0..3).map(|k| self.coarse_frame[tri[k]].0 * w[k]).sum();
        let n = (0..3)
            .map(|k| self.coarse_frame[tri[k]].1 * w[k])
            .sum::<Vec3>()
            .try_normalize()
            .unwrap_or(Vec3::Y);
        (p, n)
    }
    pub(super) fn target(
        &self,
        i: usize,
        b: &Vertex,
        palette: &[CachedTransform; 52],
        soft: &[Vec3A; 11],
        corrective: Option<&CorrectivePose>,
    ) -> Vec3 {
        let p = &self.proxy[i];
        let mut out = Vec3A::ZERO;
        for t in &p.terms {
            let m = palette[t.id];
            out += (m.position * t.p + m.offset) * t.w;
        }
        for (d, w) in soft.iter().zip(p.soft) {
            out += *d * w;
        }
        // Pose-space correction is nonlinear across a cell; retain the
        // existing compact proxy-centroid approximation only for that opt-in.
        if let Some(c) = corrective {
            out += Vec3A::from(c.delta(b.corrective));
        }
        Vec3::from(out)
    }
    pub(super) fn fine(
        &self,
        i: usize,
        palette: &[CachedTransform; 52],
        soft: &[Vec3A; 11],
        corrective: Option<&CorrectivePose>,
    ) -> (Vec3, Vec3) {
        let (p, n, _, _) = skin_cached_corrected(&self.fine[i], palette, soft, corrective);
        (Vec3::from_array(p), Vec3::from_array(n))
    }
    pub(super) fn info(&self) -> Value {
        json!({"proxy_centers":self.proxy.len(),"coarse_triangles":self.coarse.len(),"unique_coarse_source_vertices":self.coarse_vertices.len(),"fine_source_vertices":self.fine.len(),"mapping":"exact source joint first moments + original source triangle barycentrics; optional pose corrective approximated at proxy centroid"})
    }
}

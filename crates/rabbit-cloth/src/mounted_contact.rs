//! Bounded coarse contact projection and conservative material-coordinate
//! moisture transport for a *supported* periodic garment. No renderer/body
//! dependency and no claim of triangle CCD or free cloth-fluid coupling.
use glam::Vec3;
use std::{
    collections::HashMap,
    hash::{BuildHasherDefault, Hasher},
};

pub const CONTACT_DISTANCE_M: f32 = 0.006;
const SUPPORT_RADIUS_M: f32 = 0.012;
const CONTACT_ITERATIONS: usize = 3;
const MAX_PAIRS_PER_SAMPLE: usize = 12;
const MAX_BUCKET_OCCUPANCY: usize = 96;

#[derive(Clone, Copy, Debug)]
pub struct ContactSample {
    pub target: Vec3,
    /// Real deformed skin sample plus the desired cloth clearance.
    pub support: Vec3,
    pub normal: Vec3,
    pub active: bool,
    pub pinned: bool,
    /// Stored water/dry fabric mass ratio.
    pub water_ratio: f32,
}
impl Default for ContactSample {
    fn default() -> Self {
        Self {
            target: Vec3::ZERO,
            support: Vec3::ZERO,
            normal: Vec3::Y,
            active: true,
            pinned: false,
            water_ratio: 0.,
        }
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub struct ContactDiagnostics {
    pub self_pairs: usize,
    pub body_contacts: usize,
    pub max_self_penetration_m: f32,
    pub max_support_penetration_m: f32,
    pub friction_correction_m: f32,
    pub max_offset_m: f32,
    pub saturated_pair_budget: bool,
    pub broadphase_ms: f32,
    pub projection_ms: f32,
}
#[derive(Clone, Copy, Debug)]
pub struct ContactSettings {
    pub self_contact: bool,
    pub friction: f32,
    pub damping_per_s: f32,
}
impl Default for ContactSettings {
    fn default() -> Self {
        Self {
            self_contact: true,
            friction: 0.35,
            damping_per_s: 9.,
        }
    }
}

// Internal trusted integer cells, not adversarial user keys. A packed
// 21-bit-per-axis cell key is exact in the validated <=100m world, and
// SplitMix64 finalization removes low-bit regular-grid clustering.
#[derive(Default)]
struct CellHasher(u64);
impl Hasher for CellHasher {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        let mut h = 0xcbf29ce484222325u64;
        for b in bytes {
            h = (h ^ *b as u64).wrapping_mul(0x100000001b3);
        }
        self.write_u64(h);
    }
    fn write_u64(&mut self, x: u64) {
        let mut z = x.wrapping_add(0x9e3779b97f4a7c15);
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
        self.0 = z ^ (z >> 31);
    }
}
#[derive(Default)]
struct HashGrid {
    heads: HashMap<u64, usize, BuildHasherDefault<CellHasher>>,
    occupied: Vec<[i32; 3]>,
    next: Vec<usize>,
}
impl HashGrid {
    fn key(p: Vec3, edge: f32) -> [i32; 3] {
        let q = (p / edge).floor();
        [q.x as i32, q.y as i32, q.z as i32]
    }
    fn packed([x, y, z]: [i32; 3]) -> u64 {
        const MASK: u64 = (1 << 21) - 1;
        (x as u64 & MASK) | ((y as u64 & MASK) << 21) | ((z as u64 & MASK) << 42)
    }
    fn head(&self, key: [i32; 3]) -> usize {
        self.heads
            .get(&Self::packed(key))
            .copied()
            .unwrap_or(usize::MAX)
    }
    fn fill(&mut self, pos: &[Vec3], samples: &[ContactSample], edge: f32) {
        self.heads.clear();
        self.occupied.clear();
        self.heads.reserve(pos.len());
        self.occupied.reserve(pos.len());
        self.next.resize(pos.len(), usize::MAX);
        for (i, p) in pos.iter().enumerate() {
            if samples[i].active {
                let key = Self::key(*p, edge);
                let old = self.heads.insert(Self::packed(key), i);
                if old.is_none() {
                    self.occupied.push(key);
                }
                self.next[i] = old.unwrap_or(usize::MAX);
            } else {
                self.next[i] = usize::MAX;
            }
        }
    }
    /// Exact same neighboring-cell candidate set as the per-particle query,
    /// but traverse each occupied-cell pair only once. Cap pathological
    /// bucket occupancy to prevent an unbounded folded-pile scan.
    fn visit_pairs(&self, mut f: impl FnMut(usize, usize)) -> bool {
        let mut truncated = false;
        for &[x, y, z] in &self.occupied {
            let head = self.head([x, y, z]);
            let mut a = head;
            let mut ac = 0;
            while a != usize::MAX && ac < MAX_BUCKET_OCCUPANCY {
                let mut b = self.next[a];
                let mut bc = ac + 1;
                while b != usize::MAX && bc < MAX_BUCKET_OCCUPANCY {
                    f(a, b);
                    b = self.next[b];
                    bc += 1;
                }
                truncated |= b != usize::MAX;
                a = self.next[a];
                ac += 1;
            }
            truncated |= a != usize::MAX;
            // Thirteen lexicographically forward neighbors, never duplicate
            // cell pairs. Neighbor order and linked lists are deterministic.
            for dz in -1..=1 {
                for dy in -1..=1 {
                    for dx in -1..=1 {
                        if dz < 0 || (dz == 0 && dy < 0) || (dz == 0 && dy == 0 && dx <= 0) {
                            continue;
                        }
                        let other = self.head([x + dx, y + dy, z + dz]);
                        if other == usize::MAX {
                            continue;
                        }
                        let mut a = head;
                        let mut ac = 0;
                        while a != usize::MAX && ac < MAX_BUCKET_OCCUPANCY {
                            let mut b = other;
                            let mut bc = 0;
                            while b != usize::MAX && bc < MAX_BUCKET_OCCUPANCY {
                                f(a, b);
                                b = self.next[b];
                                bc += 1;
                            }
                            truncated |= b != usize::MAX;
                            a = self.next[a];
                            ac += 1;
                        }
                        truncated |= a != usize::MAX;
                    }
                }
            }
        }
        truncated
    }
    fn visit(&self, p: Vec3, edge: f32, mut f: impl FnMut(usize)) {
        let [x, y, z] = Self::key(p, edge);
        // Only used for closest nearby opposite real support.
        for dz in -1..=1 {
            for dy in -1..=1 {
                for dx in -1..=1 {
                    let mut q = self.head([x + dx, y + dy, z + dz]);
                    let mut n = 0;
                    while q != usize::MAX && n < MAX_BUCKET_OCCUPANCY {
                        f(q);
                        q = self.next[q];
                        n += 1;
                    }
                }
            }
        }
    }
}
#[derive(Clone, Copy)]
struct Pair {
    a: usize,
    b: usize,
    lambda: f32,
}

pub struct MountedContact {
    cols: usize,
    rows: usize,
    groups: usize,
    positions: Vec<Vec3>,
    offsets: Vec<Vec3>,
    supports: Vec<Vec3>,
    inverse_mass: Vec<f32>,
    grid: HashGrid,
    support_grid: HashGrid,
    pairs: Vec<Pair>,
    pair_counts: Vec<u8>,
    last: ContactDiagnostics,
}
impl MountedContact {
    pub fn new(cols: usize, rows: usize, groups: usize) -> crate::Result<Self> {
        if !(4..=160).contains(&cols) || !(3..=181).contains(&rows) || !(1..=4).contains(&groups) {
            return Err("invalid mounted contact grid");
        }
        let count = cols * rows * groups;
        Ok(Self {
            cols,
            rows,
            groups,
            positions: vec![Vec3::ZERO; count],
            offsets: vec![Vec3::ZERO; count],
            supports: vec![Vec3::ZERO; count],
            inverse_mass: vec![0.; count],
            grid: HashGrid::default(),
            support_grid: HashGrid::default(),
            pairs: Vec::with_capacity(count * 2),
            pair_counts: vec![0; count],
            last: ContactDiagnostics::default(),
        })
    }
    pub fn reset(&mut self) {
        self.offsets.fill(Vec3::ZERO);
        self.last = ContactDiagnostics::default();
    }
    pub fn offsets(&self) -> &[Vec3] {
        &self.offsets
    }
    pub fn diagnostics(&self) -> ContactDiagnostics {
        self.last
    }
    fn group(&self, i: usize) -> usize {
        i / (self.cols * self.rows)
    }
    fn local_adjacent(cols: usize, rows: usize, a: usize, b: usize) -> bool {
        let stride = cols * rows;
        if a / stride != b / stride {
            return false;
        }
        let (a, b) = (a % stride, b % stride);
        let dx = (a % cols).abs_diff(b % cols);
        dx.min(cols - dx) <= 1 && (a / cols).abs_diff(b / cols) <= 1
    }
    /// Project the actual posed membrane prediction. Position-only contact
    /// lambdas are reset per fixed step; the attachment correction is damped.
    /// No time is advanced when dt=0 (e.g. inspection after a pose edit).
    pub fn project(
        &mut self,
        samples: &[ContactSample],
        dt: f32,
        cfg: ContactSettings,
    ) -> crate::Result<ContactDiagnostics> {
        if samples.len() != self.positions.len()
            || !dt.is_finite()
            || !(0.0..=0.1).contains(&dt)
            || !(0.0..=1.).contains(&cfg.friction)
            || !(0.0..=30.).contains(&cfg.damping_per_s)
            || samples.iter().any(|s| {
                !s.target.is_finite()
                    || !s.support.is_finite()
                    || s.target.abs().max_element() > 100.
                    || s.support.abs().max_element() > 100.
                    || !s.normal.is_finite()
                    || !(0.98..=1.02).contains(&s.normal.length_squared())
                    || !(0.0..=5.).contains(&s.water_ratio)
            })
        {
            return Err("invalid mounted contact input");
        }
        let mut d = ContactDiagnostics::default();
        let decay = if dt > 0. {
            (-cfg.damping_per_s * dt).exp()
        } else {
            0.
        };
        for (i, s) in samples.iter().enumerate() {
            self.supports[i] = s.support;
            let w = if s.active && !s.pinned {
                1. / (1. + s.water_ratio)
            } else {
                0.
            };
            self.inverse_mass[i] = w;
            let lag = if w > 0. {
                self.offsets[i] * decay
            } else {
                Vec3::ZERO
            };
            self.positions[i] = s.target + lag.clamp_length_max(0.012);
        }
        let broadphase_start = std::time::Instant::now();
        self.pairs.clear();
        if cfg.self_contact {
            self.grid.fill(&self.positions, samples, CONTACT_DISTANCE_M);
            let r2 = CONTACT_DISTANCE_M.powi(2);
            let (cols, rows) = (self.cols, self.rows);
            let weights = &self.inverse_mass;
            let positions = &self.positions;
            let pairs = &mut self.pairs;
            let counts = &mut self.pair_counts;
            counts.fill(0);
            let truncated = self.grid.visit_pairs(|a, b| {
                let (i, j) = (a.min(b), a.max(b));
                if Self::local_adjacent(cols, rows, i, j)
                    || weights[i] + weights[j] <= 0.
                    || positions[i].distance_squared(positions[j]) >= r2
                {
                    return;
                }
                if counts[i] as usize >= MAX_PAIRS_PER_SAMPLE
                    || counts[j] as usize >= MAX_PAIRS_PER_SAMPLE
                {
                    d.saturated_pair_budget = true;
                    return;
                }
                counts[i] += 1;
                counts[j] += 1;
                pairs.push(Pair {
                    a: i,
                    b: j,
                    lambda: 0.,
                });
            });
            d.saturated_pair_budget |= truncated;
            self.pairs.sort_unstable_by_key(|p| (p.a, p.b));
        }
        d.self_pairs = self.pairs.len();
        let mut support_lo = [Vec3::splat(f32::INFINITY); 4];
        let mut support_hi = [Vec3::splat(f32::NEG_INFINITY); 4];
        if self.groups > 1 {
            self.support_grid
                .fill(&self.supports, samples, SUPPORT_RADIUS_M);
            for (i, s) in samples.iter().enumerate().filter(|(_, s)| s.active) {
                let g = self.group(i);
                support_lo[g] = support_lo[g].min(s.support);
                support_hi[g] = support_hi[g].max(s.support);
            }
            for g in 0..self.groups {
                support_lo[g] -= Vec3::splat(SUPPORT_RADIUS_M);
                support_hi[g] += Vec3::splat(SUPPORT_RADIUS_M);
            }
        }
        d.broadphase_ms = broadphase_start.elapsed().as_secs_f32() * 1000.;
        let projection_start = std::time::Instant::now();
        // XPBD unilateral contact C >= 0. The normalized inverse-mass ratio
        // changes with water uptake; small alpha keeps hard contact bounded.
        let alpha = 2.0e-8 / (dt.max(1. / 60.).powi(2));
        for _ in 0..CONTACT_ITERATIONS {
            for pair in &mut self.pairs {
                let (i, j) = (pair.a, pair.b);
                let delta = self.positions[i] - self.positions[j];
                let len = delta.length();
                let n = delta.try_normalize().unwrap_or_else(|| {
                    (samples[i].normal - samples[j].normal)
                        .try_normalize()
                        .unwrap_or(Vec3::X)
                });
                let (wi, wj) = (self.inverse_mass[i], self.inverse_mass[j]);
                let dl = (-(len - CONTACT_DISTANCE_M) - alpha * pair.lambda) / (wi + wj + alpha);
                let next = (pair.lambda + dl).max(0.);
                let applied = next - pair.lambda;
                pair.lambda = next;
                self.positions[i] += n * (applied * wi);
                self.positions[j] -= n * (applied * wj);
                if applied > 0. && cfg.friction > 0. {
                    let rel = (self.positions[i] - samples[i].target)
                        - (self.positions[j] - samples[j].target);
                    let tangent = rel - n * rel.dot(n);
                    let slip = tangent.clamp_length_max(cfg.friction * applied * (wi + wj));
                    self.positions[i] -= slip * (wi / (wi + wj));
                    self.positions[j] += slip * (wj / (wi + wj));
                    d.friction_correction_m += slip.length();
                }
            }
            // Source-following local tangent planes are an explicit
            // unilateral attachment boundary, not a global body SDF.
            for (i, s) in samples.iter().enumerate() {
                if self.inverse_mass[i] == 0. {
                    continue;
                }
                // Additional *nearby* support from the other garment side.
                // Reject distant planes; nearest only, conservatively bounded.
                if self.groups > 1 {
                    let p = self.positions[i];
                    let gi = self.group(i);
                    let mut best = None;
                    let mut min = SUPPORT_RADIUS_M.powi(2);
                    // Avoid the 27-cell lookup when the opposite source
                    // surface AABB is not within the search radius.
                    if (0..self.groups).any(|g| {
                        g != gi && p.cmpge(support_lo[g]).all() && p.cmple(support_hi[g]).all()
                    }) {
                        self.support_grid.visit(p, SUPPORT_RADIUS_M, |j| {
                            if self.group(j) == gi {
                                return;
                            }
                            let dist = p.distance_squared(self.supports[j]);
                            if dist < min {
                                min = dist;
                                best = Some(j);
                            }
                        });
                    }
                    if let Some(j) = best {
                        let n = samples[j].normal;
                        let gap = (self.positions[i] - samples[j].support).dot(n);
                        if gap < 0. {
                            self.positions[i] += n * (-gap).min(SUPPORT_RADIUS_M);
                            d.body_contacts += 1;
                        }
                    }
                }
                let gap = (self.positions[i] - s.support).dot(s.normal);
                if gap < 0. {
                    self.positions[i] -= s.normal * gap;
                    let off = self.positions[i] - s.target;
                    let tang = off - s.normal * off.dot(s.normal);
                    let slip = tang.clamp_length_max(-gap * cfg.friction);
                    self.positions[i] -= slip;
                    d.friction_correction_m += slip.length();
                    d.body_contacts += 1;
                }
            }
        }
        for (i, s) in samples.iter().enumerate() {
            if !s.active {
                self.offsets[i] = Vec3::ZERO;
                continue;
            }
            let mut off = self.positions[i] - s.target;
            // Attachment leash, then enforce the own real support plane again.
            off = off.clamp_length_max(0.016);
            let gap = (s.target + off - s.support).dot(s.normal);
            if gap < 0. && self.inverse_mass[i] > 0. {
                off -= s.normal * gap;
            }
            d.max_support_penetration_m = d
                .max_support_penetration_m
                .max((-(s.target + off - s.support).dot(s.normal)).max(0.));
            d.max_offset_m = d.max_offset_m.max(off.length());
            self.offsets[i] = off;
        }
        for pair in &self.pairs {
            let a = samples[pair.a].target + self.offsets[pair.a];
            let b = samples[pair.b].target + self.offsets[pair.b];
            d.max_self_penetration_m = d
                .max_self_penetration_m
                .max((CONTACT_DISTANCE_M - a.distance(b)).max(0.));
        }
        d.projection_ms = projection_start.elapsed().as_secs_f32() * 1000.;
        self.last = d;
        Ok(d)
    }
}

/// A finite-volume water budget in *grams*. Flux transfers are conservative
/// and explicitly limited by the donor inventory and recipient capacity.
#[derive(Clone, Copy, Debug, Default)]
pub struct MoistureDiagnostics {
    pub stored_g: f64,
    pub injected_g: f64,
    pub absorbed_g: f64,
    pub evaporated_g: f64,
    pub drained_g: f64,
    pub mass_error_g: f64,
}
pub struct MoistureGrid {
    cols: usize,
    rows: usize,
    capacity_g: Vec<f32>,
    water_g: Vec<f64>,
    dry_g: Vec<f32>,
    injected_g: f64,
    absorbed_g: f64,
    evaporated_g: f64,
    drained_g: f64,
}
impl MoistureGrid {
    pub fn new(cols: usize, rows: usize, area_m2: &[f32]) -> crate::Result<Self> {
        if !(4..=160).contains(&cols)
            || !(3..=181).contains(&rows)
            || area_m2.len() != cols * rows
            || area_m2
                .iter()
                .any(|a| !a.is_finite() || *a <= 0. || *a > 0.02)
        {
            return Err("invalid moisture grid");
        }
        Ok(Self {
            cols,
            rows,
            capacity_g: area_m2.iter().map(|a| a * 110.).collect(),
            water_g: vec![0.; cols * rows],
            dry_g: area_m2.iter().map(|a| a * 65.).collect(),
            injected_g: 0.,
            absorbed_g: 0.,
            evaporated_g: 0.,
            drained_g: 0.,
        })
    }
    pub fn reset(&mut self) {
        self.water_g.fill(0.);
        self.injected_g = 0.;
        self.absorbed_g = 0.;
        self.evaporated_g = 0.;
        self.drained_g = 0.;
    }
    pub fn saturation(&self, i: usize) -> f32 {
        (self.water_g[i] / self.capacity_g[i] as f64).clamp(0., 1.) as f32
    }
    pub fn water_ratio(&self, i: usize) -> f32 {
        (self.water_g[i] / self.dry_g[i] as f64).clamp(0., 5.) as f32
    }
    pub fn diagnostics(&self) -> MoistureDiagnostics {
        let stored = self.water_g.iter().sum::<f64>();
        MoistureDiagnostics {
            stored_g: stored,
            injected_g: self.injected_g,
            absorbed_g: self.absorbed_g,
            evaporated_g: self.evaporated_g,
            drained_g: self.drained_g,
            mass_error_g: self.injected_g - stored - self.evaporated_g - self.drained_g,
        }
    }
    fn transfer(&mut self, a: usize, b: usize, amount: f64) {
        if amount < 0. {
            self.transfer(b, a, -amount);
            return;
        }
        let q = amount
            .min(self.water_g[a])
            .min((self.capacity_g[b] as f64 - self.water_g[b]).max(0.));
        self.water_g[a] -= q;
        self.water_g[b] += q;
    }
    fn flux(&mut self, a: usize, b: usize, positions: &[Vec3], dt: f64) {
        let s1 = self.saturation(a) as f64;
        let s2 = self.saturation(b) as f64;
        let d = positions[a] - positions[b];
        let grade = if d.length_squared() > 1e-10 {
            (d.y / d.length()).clamp(-1., 1.) as f64
        } else {
            0.
        };
        let donor = if grade >= 0. { s1 } else { s2 };
        let cap = self.capacity_g[a].min(self.capacity_g[b]) as f64;
        // Material-coordinate diffusion plus downhill advection,
        // capped transfer (no pressure or free water particles).
        self.transfer(a, b, cap * dt * (1.55 * (s1 - s2) + 0.85 * grade * donor));
    }
    pub fn step(
        &mut self,
        positions: &[Vec3],
        active: &[bool],
        dt: f32,
        pour_g_s: f32,
    ) -> crate::Result<MoistureDiagnostics> {
        let n = self.water_g.len();
        if positions.len() != n
            || active.len() != n
            || !dt.is_finite()
            || !(0.0..=0.1).contains(&dt)
            || !(0.0..=5.).contains(&pour_g_s)
            || positions.iter().any(|p| !p.is_finite())
        {
            return Err("invalid moisture step");
        }
        let dt = dt as f64;
        for (i, on) in active.iter().copied().enumerate() {
            if !on {
                self.drained_g += self.water_g[i];
                self.water_g[i] = 0.;
            }
        }
        let input = pour_g_s as f64 * dt;
        self.injected_g += input;
        // A small fixed material-space inlet near the upper front. Five
        // adjacent columns and three rows keep the patch spatially local.
        let row = (self.rows * 3 / 4).clamp(1, self.rows - 2);
        let col = self.cols / 2;
        for r in row - 1..=row + 1 {
            for c in col + self.cols - 2..=col + self.cols + 2 {
                let i = r * self.cols + c % self.cols;
                let q = input / 15.;
                let accepted = if active[i] {
                    q.min((self.capacity_g[i] as f64 - self.water_g[i]).max(0.))
                } else {
                    0.
                };
                self.water_g[i] += accepted;
                self.absorbed_g += accepted;
                self.drained_g += q - accepted;
            }
        }
        for r in 0..self.rows {
            for c in 0..self.cols {
                let i = r * self.cols + c;
                if !active[i] {
                    continue;
                }
                let j = r * self.cols + (c + 1) % self.cols;
                if active[j] {
                    self.flux(i, j, positions, dt);
                }
                if r + 1 < self.rows && active[i + self.cols] {
                    self.flux(i, i + self.cols, positions, dt);
                }
            }
        }
        let evaporation_factor = 1. - (-0.027 * dt).exp();
        for (i, on) in active.iter().copied().enumerate() {
            if !on {
                continue;
            }
            let evap = self.water_g[i] * evaporation_factor;
            self.water_g[i] -= evap;
            self.evaporated_g += evap;
            if i / self.cols == 0 || i / self.cols == self.rows - 1 {
                let excess = (self.saturation(i) as f64 - 0.64).max(0.);
                let drain = (self.capacity_g[i] as f64 * excess * 1.6 * dt).min(self.water_g[i]);
                self.water_g[i] -= drain;
                self.drained_g += drain;
            }
        }
        Ok(self.diagnostics())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn crossing_nonlocal_folds_separate_without_adjacent_push() {
        let mut c = MountedContact::new(4, 3, 2).unwrap();
        let mut s = vec![ContactSample::default(); 24];
        for (i, q) in s.iter_mut().enumerate() {
            q.target = Vec3::new(i as f32 * 0.03, 0., 0.);
            q.support = q.target - Vec3::Y * 0.05;
        }
        s[17].target = s[1].target + Vec3::Z * 0.001;
        s[17].support = s[17].target - Vec3::Y * 0.05;
        let d = c.project(&s, 1. / 60., ContactSettings::default()).unwrap();
        assert_eq!(d.self_pairs, 1);
        assert!(d.max_self_penetration_m < 0.00015);
        assert!((s[1].target + c.offsets()[1]).distance(s[17].target + c.offsets()[17]) > 0.0058);
        assert_eq!(c.offsets()[0], Vec3::ZERO);
        s[17].active = false;
        c.reset();
        assert_eq!(
            c.project(&s, 1. / 60., ContactSettings::default())
                .unwrap()
                .self_pairs,
            0
        );
    }
    #[test]
    fn actual_support_unilateral_and_moisture_mass() {
        let mut c = MountedContact::new(4, 3, 1).unwrap();
        let mut s = vec![ContactSample::default(); 12];
        for (i, q) in s.iter_mut().enumerate() {
            q.support = Vec3::X * i as f32 * 0.04;
            q.target = q.support - Vec3::Y * 0.002;
        }
        let d = c
            .project(
                &s,
                1. / 60.,
                ContactSettings {
                    self_contact: false,
                    ..Default::default()
                },
            )
            .unwrap();
        assert!(d.body_contacts >= 12 && d.max_support_penetration_m < 1e-6);
        let mut m = MoistureGrid::new(8, 6, &[0.0001; 48]).unwrap();
        let p = (0..48)
            .map(|i| Vec3::new((i % 8) as f32 * 0.01, (i / 8) as f32 * 0.01, 0.))
            .collect::<Vec<_>>();
        let mut active = vec![true; 48];
        for _ in 0..250 {
            m.step(&p, &active, 1. / 60., 0.4).unwrap();
        }
        assert!(m.diagnostics().stored_g > 0. && m.diagnostics().drained_g > 0.);
        assert!(m.diagnostics().mass_error_g.abs() < 1e-9);
        let idx = 4 * 8 + 4;
        active[idx] = false;
        for _ in 0..60 {
            m.step(&p, &active, 1. / 60., 0.).unwrap();
        }
        assert_eq!(m.saturation(idx), 0.);
        assert!(m.diagnostics().mass_error_g.abs() < 1e-9);
        m.reset();
        assert_eq!(m.diagnostics().stored_g, 0.);
    }
    #[test]
    fn spatial_cell_pairs_match_brute_force_oracle() {
        let mut seed = 0x932a41u32;
        let mut rand = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            ((seed >> 8) as f32) / 16777216.
        };
        for _ in 0..32 {
            let mut s = vec![ContactSample::default(); 48];
            let mut p: Vec<Vec3> = (0..48)
                .map(|_| Vec3::new(rand() - 0.5, rand() - 0.5, rand() - 0.5) * 0.07)
                .collect();
            p[23] = p[1] + Vec3::X * 0.003;
            s[9].active = false;
            let mut g = HashGrid::default();
            g.fill(&p, &s, CONTACT_DISTANCE_M);
            let mut broad = vec![];
            assert!(!g.visit_pairs(|a, b| {
                let (i, j) = (a.min(b), a.max(b));
                if p[i].distance(p[j]) < CONTACT_DISTANCE_M {
                    broad.push((i, j));
                }
            }));
            broad.sort_unstable();
            let mut truth = vec![];
            for a in 0..48 {
                for b in a + 1..48 {
                    if s[a].active && s[b].active && p[a].distance(p[b]) < CONTACT_DISTANCE_M {
                        truth.push((a, b));
                    }
                }
            }
            assert_eq!(broad, truth);
        }
    }
    #[test]
    fn seeded_mass_bounds_and_deterministic_contact() {
        // Deterministic generated cases exercise varying capacity, geometry,
        // tear timing, input and fixed step rates without a new dependency.
        let mut seed = 0x9e3779b9u32;
        let mut rand = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            ((seed >> 8) as f32) / 16777216.
        };
        for case in 0..18 {
            let area = (0..48)
                .map(|_| 0.00005 + rand() * 0.0002)
                .collect::<Vec<_>>();
            let mut m = MoistureGrid::new(8, 6, &area).unwrap();
            let positions = (0..48)
                .map(|i| Vec3::new(i as f32 * 0.004, (i / 8) as f32 * 0.004, rand() * 0.01))
                .collect::<Vec<_>>();
            let mut active = vec![true; 48];
            let dt = [1. / 30., 1. / 60., 1. / 120.][case % 3];
            for t in 0..90 {
                if t % 11 == 0 {
                    active[(rand() * 48.) as usize] = false;
                }
                let rate = if t < 55 { rand() * 3. } else { 0. };
                let d = m.step(&positions, &active, dt, rate).unwrap();
                assert!(d.mass_error_g.abs() < 1e-8);
                assert!(d.stored_g >= 0. && d.drained_g >= 0. && d.evaporated_g >= 0.);
                for (i, a) in active.iter().enumerate() {
                    assert!((0.0..=1.).contains(&m.saturation(i)));
                    if !a {
                        assert_eq!(m.saturation(i), 0.);
                    }
                }
            }
        }
        let mut samples = vec![ContactSample::default(); 24];
        for (i, s) in samples.iter_mut().enumerate() {
            s.target = Vec3::new(i as f32 * 0.025, 0., 0.);
            s.support = s.target - Vec3::Y * 0.04;
        }
        samples[17].target = samples[1].target + Vec3::Z * 0.002;
        samples[17].support = samples[17].target - Vec3::Y * 0.04;
        let mut a = MountedContact::new(4, 3, 2).unwrap();
        let mut b = MountedContact::new(4, 3, 2).unwrap();
        for _ in 0..8 {
            a.project(&samples, 1. / 60., ContactSettings::default())
                .unwrap();
            b.project(&samples, 1. / 60., ContactSettings::default())
                .unwrap();
            assert_eq!(a.offsets(), b.offsets());
        }
    }
}

//! Independent SI-space XPBD shell solver. No renderer, body or asset dependency.
pub mod mounted_contact;
pub mod sleeve;
use glam::Vec3;
use std::collections::{BTreeMap, BTreeSet};
pub type Result<T> = std::result::Result<T, &'static str>;

#[derive(Debug, Clone, Copy)]
pub struct Material {
    pub density_kg_m2: f32,
    pub stretch_compliance: f32,
    pub area_compliance: f32,
    pub bend_compliance: f32,
    pub seam_compliance: f32,
    pub thickness_m: f32,
    pub friction: f32,
    pub damping_per_s: f32,
    pub follow_hz: f32,
    pub max_travel_m: f32,
    pub iterations: u32,
    pub self_collision: bool,
}
impl Default for Material {
    fn default() -> Self {
        Self {
            density_kg_m2: 0.18,
            stretch_compliance: 2e-7,
            area_compliance: 5e-7,
            bend_compliance: 0.0002,
            seam_compliance: 2e-8,
            thickness_m: 0.0015,
            friction: 0.35,
            damping_per_s: 4.0,
            follow_hz: 5.0,
            max_travel_m: 0.035,
            iterations: 4,
            self_collision: true,
        }
    }
}
impl Material {
    pub fn validate(self) -> Result<Self> {
        if !(0.02..=2.).contains(&self.density_kg_m2)
            || [
                self.stretch_compliance,
                self.area_compliance,
                self.bend_compliance,
                self.seam_compliance,
            ]
            .iter()
            .any(|v| !(0.0..=0.1).contains(v))
            || !(0.0002..=0.02).contains(&self.thickness_m)
            || !(0.0..=1.0).contains(&self.friction)
            || !(0.0..=50.0).contains(&self.damping_per_s)
            || !(0.0..=30.0).contains(&self.follow_hz)
            || !(0.005..=0.5).contains(&self.max_travel_m)
            || !(1..=16).contains(&self.iterations)
        {
            return Err("invalid XPBD fabric parameters");
        }
        Ok(self)
    }
}
/// A body-surface sample or arbitrary plane. Current and previous origin
/// define the local collider's measured translational velocity.
#[derive(Clone, Copy, Debug)]
pub struct ContactPlane {
    pub point: Vec3,
    pub normal: Vec3,
    pub velocity: Vec3,
}
impl ContactPlane {
    fn valid(self) -> bool {
        self.point.is_finite()
            && self.normal.is_finite()
            && self.velocity.is_finite()
            && (0.99..=1.01).contains(&self.normal.length_squared())
    }
    fn gap(self, p: Vec3) -> f32 {
        (p - self.point).dot(self.normal)
    }
}
#[derive(Clone, Copy, Debug)]
pub struct Capsule {
    pub a: Vec3,
    pub b: Vec3,
    pub radius_m: f32,
    pub velocity: Vec3,
}
impl Capsule {
    fn valid(self) -> bool {
        self.a.is_finite()
            && self.b.is_finite()
            && self.velocity.is_finite()
            && (0.001..=5.).contains(&self.radius_m)
    }
    fn contact(self, p: Vec3) -> (f32, Vec3) {
        let ab = self.b - self.a;
        let s = if ab.length_squared() > 1e-12 {
            ((p - self.a).dot(ab) / ab.length_squared()).clamp(0., 1.)
        } else {
            0.
        };
        let d = p - (self.a + ab * s);
        let len = d.length();
        let fallback = if ab.length_squared() > 1e-12 {
            ab.normalize().any_orthonormal_vector()
        } else {
            Vec3::Y
        };
        (len - self.radius_m, d.try_normalize().unwrap_or(fallback))
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub struct Metrics {
    pub particles: usize,
    pub triangles: usize,
    pub edge_constraints: usize,
    pub area_constraints: usize,
    pub bend_constraints: usize,
    pub seam_constraints: usize,
    pub pinned: usize,
    pub active_contacts: usize,
    pub self_pairs: usize,
    pub rms_edge_strain: f32,
    pub max_edge_strain: f32,
    pub max_tensile_strain: f32,
    pub max_compressive_strain: f32,
    pub soft_anchors: usize,
    pub edge_strain_above_20_pct: usize,
    pub max_penetration_m: f32,
    pub max_pinned_penetration_m: f32,
    pub max_travel_m: f32,
    pub rms_travel_m: f32,
    pub steps: u64,
}
#[derive(Clone, Copy)]
struct Distance {
    a: usize,
    b: usize,
    rest: f32,
    lambda: f32,
}
impl Distance {
    fn new(a: usize, b: usize, p: &[Vec3]) -> Option<Self> {
        let rest = p[a].distance(p[b]);
        (a != b && rest > 1e-5).then_some(Self {
            a,
            b,
            rest,
            lambda: 0.,
        })
    }
    fn project(&mut self, pos: &mut [Vec3], w: &[f32], alpha: f32) {
        let delta = pos[self.a] - pos[self.b];
        let len = delta.length();
        if len <= 1e-8 {
            return;
        }
        let denom = w[self.a] + w[self.b] + alpha;
        if denom <= 1e-20 {
            return;
        }
        let dl = (-(len - self.rest) - alpha * self.lambda) / denom;
        let correction = (delta / len) * dl;
        self.lambda += dl;
        pos[self.a] += correction * w[self.a];
        pos[self.b] -= correction * w[self.b];
    }
}
#[derive(Clone, Copy)]
struct Area {
    ids: [usize; 3],
    rest: f32,
    lambda: f32,
}
impl Area {
    fn project(&mut self, pos: &mut [Vec3], w: &[f32], alpha: f32) {
        let [a, b, c] = self.ids;
        let [pa, pb, pc] = [pos[a], pos[b], pos[c]];
        let cross = (pb - pa).cross(pc - pa);
        let magnitude = cross.length();
        if magnitude <= 1e-10 {
            return;
        }
        let n = cross / magnitude;
        let grad = [
            (pb - pc).cross(n) * 0.5,
            (pc - pa).cross(n) * 0.5,
            (pa - pb).cross(n) * 0.5,
        ];
        let denom = alpha
            + (w[a] * grad[0].length_squared()
                + w[b] * grad[1].length_squared()
                + w[c] * grad[2].length_squared());
        if denom <= 1e-20 {
            return;
        }
        let dl = (-(magnitude * 0.5 - self.rest) - alpha * self.lambda) / denom;
        self.lambda += dl;
        for (i, g) in self.ids.into_iter().zip(grad) {
            pos[i] += g * (w[i] * dl);
        }
    }
}
/// A true signed dihedral hinge. Opposite vertices are c/d around edge a/b.
/// The gradient is the angle derivative in Cartesian position, independent
/// of triangle edge stretching. Degenerate triangles are skipped explicitly.
#[derive(Clone, Copy)]
struct Hinge {
    ids: [usize; 4],
    rest_sin: f32,
    rest_cos: f32,
    scale: f32,
    lambda: f32,
}
impl Hinge {
    fn geometry(p: [Vec3; 4]) -> Option<(f32, f32, [Vec3; 4])> {
        let [a, b, c, d] = p;
        let e = b - a;
        let len = e.length();
        if len < 1e-5 {
            return None;
        }
        let n1 = (c - a).cross(e);
        let n2 = e.cross(d - a);
        let q1 = n1.length_squared();
        let q2 = n2.length_squared();
        if q1 < 1e-14 || q2 < 1e-14 {
            return None;
        }
        let sin = e.dot(n1.cross(n2)) / len;
        let cos = n1.dot(n2);
        let g2 = n1 * (len / q1);
        let g3 = n2 * (len / q2);
        let t2 = (c - a).dot(e) / (len * len);
        let t3 = (d - a).dot(e) / (len * len);
        let g0 = -g2 * (1. - t2) - g3 * (1. - t3);
        let g1 = -g2 * t2 - g3 * t3;
        Some((sin, cos, [g0, g1, g2, g3]))
    }
    #[cfg(test)]
    fn angle_gradient(p: [Vec3; 4]) -> Option<(f32, [Vec3; 4])> {
        let (s, c, g) = Self::geometry(p)?;
        Some((s.atan2(c), g))
    }
    fn new(ids: [usize; 4], rest: &[Vec3]) -> Option<Self> {
        let p = ids.map(|i| rest[i]);
        let (sin, cos, grad) = Self::geometry(p)?;
        let (rest_sin, rest_cos) = sin.atan2(cos).sin_cos();
        let edge = p[1].distance(p[0]);
        // Avoid ill-conditioned thin slivers: neither adjacent rest altitude
        // may be below 0.5 mm. Dimensionless hinge energy scale uses edge /
        // average face altitude (standard discrete shell consistency).
        let h1 = 1. / grad[2].length();
        let h2 = 1. / grad[3].length();
        if h1.min(h2) < 0.0005 {
            return None;
        }
        Some(Self {
            ids,
            rest_sin,
            rest_cos,
            scale: ((h1 + h2) * 0.5 / edge).clamp(0.1, 10.),
            lambda: 0.,
        })
    }
    fn project(&mut self, pos: &mut [Vec3], w: &[f32], alpha: f32) {
        let Some((sin, cos, g)) = Self::geometry(self.ids.map(|i| pos[i])) else {
            return;
        };
        let alpha = alpha * self.scale;
        let (sin, cos) = (
            sin * self.rest_cos - cos * self.rest_sin,
            cos * self.rest_cos + sin * self.rest_sin,
        );
        let c = if cos > 0. && sin.abs() < 0.35 * cos {
            let r = sin / cos;
            let q = r * r;
            r * (1. + q * (-1. / 3. + q * (1. / 5. + q * (-1. / 7. + q / 9.))))
        } else {
            sin.atan2(cos)
        };
        let denom = alpha
            + self
                .ids
                .into_iter()
                .zip(g)
                .map(|(i, g)| w[i] * g.length_squared())
                .sum::<f32>();
        if denom <= 1e-20 {
            return;
        }
        let dl = (-c - alpha * self.lambda) / denom;
        self.lambda += dl;
        for (i, g) in self.ids.into_iter().zip(g) {
            pos[i] += g * (w[i] * dl);
        }
    }
}
/// V3 options are separate from legacy material parameters. Angular
/// compliance has inverse N·m units, unlike the old distance-bend proxy.
#[derive(Debug, Clone, Copy)]
pub struct ShellOptions {
    pub angular_compliance: f32,
    pub stretch_limit: f32,
    pub compression_limit: f32,
    pub anchor_leash_m: f32,
    pub hinge_passes: u32,
    pub area_passes: u32,
    pub shear_lock_cos: f32,
}
impl Default for ShellOptions {
    fn default() -> Self {
        Self {
            angular_compliance: 2500.,
            stretch_limit: 0.15,
            compression_limit: 0.25,
            anchor_leash_m: 0.006,
            hinge_passes: 1,
            area_passes: 2,
            shear_lock_cos: 0.5,
        }
    }
}
/// Rotation-invariant membrane shear locking in an orthonormal rest
/// triangle frame. This prevents excessive fabric shear independently of
/// edge orientation; it is not measured material warp/weft anisotropy.
#[derive(Clone, Copy)]
struct Shear {
    ids: [usize; 3],
    u: [f32; 3],
    v: [f32; 3],
}
impl Shear {
    fn new(ids: [usize; 3], rest: &[Vec3]) -> Option<Self> {
        let [a, b, c] = ids.map(|i| rest[i]);
        let x = b - a;
        let y = c - a;
        let l = x.length();
        if l < 0.0005 {
            return None;
        }
        let d = y.dot(x) / l;
        let h = (y - x * (d / l)).length();
        if h < 0.0005 {
            return None;
        }
        let u = [-1. / l, 1. / l, 0.];
        let v = [(d / l - 1.) / h, -d / (l * h), 1. / h];
        Some(Self { ids, u, v })
    }
    fn project(&self, pos: &mut [Vec3], w: &[f32], limit: f32) {
        let p = self.ids.map(|i| pos[i]);
        let fu = (p[1] - p[0]) * self.u[1] + (p[2] - p[0]) * self.u[2];
        let fv = (p[1] - p[0]) * self.v[1] + (p[2] - p[0]) * self.v[2];
        let lu = fu.length_squared();
        let lv = fv.length_squared();
        if lu < 1e-8 || lv < 1e-8 {
            return;
        }
        let inv = (lu * lv).sqrt().recip();
        let cos = fu.dot(fv) * inv;
        if cos.abs() <= limit {
            return;
        }
        let c = cos - cos.signum() * limit;
        let gu = fv * inv - fu * (cos / lu);
        let gv = fu * inv - fv * (cos / lv);
        let g = std::array::from_fn::<_, 3, _>(|i| gu * self.u[i] + gv * self.v[i]);
        let denom = self
            .ids
            .into_iter()
            .zip(g)
            .map(|(i, g)| w[i] * g.length_squared())
            .sum::<f32>();
        if denom > 1e-20 {
            let dl = -c / denom;
            for (i, g) in self.ids.into_iter().zip(g) {
                pos[i] += g * (w[i] * dl);
            }
        }
    }
}
struct AdvancedShell {
    options: ShellOptions,
    hinges: Vec<Hinge>,
    shear: Vec<Shear>,
    anchors: Vec<(usize, f32)>,
}
pub struct Cloth {
    material: Material,
    rest: Vec<Vec3>,
    triangles: Vec<[usize; 3]>,
    inv_mass: Vec<f32>,
    positions: Vec<Vec3>,
    velocities: Vec<Vec3>,
    previous: Vec<Vec3>,
    edges: Vec<Distance>,
    bend: Vec<Distance>,
    seams: Vec<Distance>,
    areas: Vec<Area>,
    neighbours: BTreeSet<(usize, usize)>,
    broadphase_order: Vec<usize>,
    broadphase_positions: Vec<Vec3>,
    contacted: Vec<bool>,
    metrics: Metrics,
    advanced: Option<AdvancedShell>,
}
fn ordered(a: usize, b: usize) -> (usize, usize) {
    if a < b {
        (a, b)
    } else {
        (b, a)
    }
}
impl Cloth {
    pub fn new(
        rest: Vec<Vec3>,
        triangles: Vec<[usize; 3]>,
        seams: &[[usize; 2]],
        pinned: &[bool],
        material: Material,
    ) -> Result<Self> {
        let material = material.validate()?;
        let n = rest.len();
        if !(3..=40_000).contains(&n)
            || triangles.is_empty()
            || triangles.len() > 150_000
            || pinned.len() != n
            || rest.iter().any(|p| !p.is_finite())
        {
            return Err("invalid cloth topology");
        }
        let mut edges = BTreeMap::<(usize, usize), Vec<usize>>::new();
        let mut mass = vec![0.; n];
        let mut areas = Vec::new();
        for &ids in &triangles {
            let [a, b, c] = ids;
            if a >= n || b >= n || c >= n || a == b || b == c || a == c {
                return Err("invalid cloth triangle");
            }
            let area = (rest[b] - rest[a]).cross(rest[c] - rest[a]).length() * 0.5;
            if area <= 1e-9 {
                continue;
            }
            areas.push(Area {
                ids,
                rest: area,
                lambda: 0.,
            });
            for i in ids {
                mass[i] += area * material.density_kg_m2 / 3.;
            }
            for (i, j, k) in [(a, b, c), (b, c, a), (c, a, b)] {
                edges.entry(ordered(i, j)).or_default().push(k);
            }
        }
        let edge_list = edges
            .keys()
            .filter_map(|&(a, b)| Distance::new(a, b, &rest))
            .collect();
        let mut neighbors: BTreeSet<_> = edges.keys().copied().collect();
        let mut bend_keys = BTreeSet::new();
        // Distance bending across adjacent triangles is an approximate hinge,
        // not an exact shell curvature energy. It tolerates a coarse, irregular
        // welded proxy; non-manifold edges intentionally have no hinge.
        for adjacent in edges.values() {
            if adjacent.len() == 2 && adjacent[0] != adjacent[1] {
                let key = ordered(adjacent[0], adjacent[1]);
                if !neighbors.contains(&key) {
                    bend_keys.insert(key);
                }
            }
        }
        let bend = bend_keys
            .into_iter()
            .filter_map(|(a, b)| Distance::new(a, b, &rest))
            .collect();
        let mut seam_keys = BTreeSet::new();
        for &[a, b] in seams {
            if a >= n || b >= n {
                return Err("invalid stitch index");
            }
            if a != b && seam_keys.insert(ordered(a, b)) {
                neighbors.insert(ordered(a, b));
            }
        }
        let seam_list = seam_keys
            .into_iter()
            .filter_map(|(a, b)| Distance::new(a, b, &rest))
            .collect();
        let inv_mass = mass
            .into_iter()
            .zip(pinned)
            .map(|(m, &pin)| if pin { 0. } else { 1. / m.max(0.00005) })
            .collect();
        Ok(Self {
            material,
            rest: rest.clone(),
            triangles,
            inv_mass,
            positions: rest.clone(),
            velocities: vec![Vec3::ZERO; n],
            previous: rest,
            edges: edge_list,
            bend,
            seams: seam_list,
            areas,
            neighbours: neighbors,
            broadphase_order: (0..n).collect(),
            broadphase_positions: vec![Vec3::ZERO; n],
            contacted: vec![false; n],
            metrics: Metrics::default(),
            advanced: None,
        })
    }
    pub fn new_advanced(
        rest: Vec<Vec3>,
        triangles: Vec<[usize; 3]>,
        seams: &[[usize; 2]],
        pinned: &[bool],
        anchor_weights: &[f32],
        material: Material,
        options: ShellOptions,
    ) -> Result<Self> {
        if anchor_weights.len() != rest.len()
            || anchor_weights.iter().any(|w| !(0.0..=1.0).contains(w))
            || !(10.0..=1e6).contains(&options.angular_compliance)
            || !(0.03..=0.5).contains(&options.stretch_limit)
            || !(0.05..=0.7).contains(&options.compression_limit)
            || !(0.001..=0.03).contains(&options.anchor_leash_m)
            || options.hinge_passes == 0
            || options.hinge_passes > material.iterations
            || options.area_passes == 0
            || options.area_passes > material.iterations
            || !(0.1..=0.8).contains(&options.shear_lock_cos)
        {
            return Err("invalid advanced shell options");
        }
        let mut cloth = Self::new(rest, triangles, seams, pinned, material)?;
        let mut edges = BTreeMap::<(usize, usize), Vec<usize>>::new();
        for &[a, b, c] in &cloth.triangles {
            for (i, j, k) in [(a, b, c), (b, c, a), (c, a, b)] {
                edges.entry(ordered(i, j)).or_default().push(k);
            }
        }
        let hinges = edges
            .into_iter()
            .filter_map(|((a, b), v)| {
                if v.len() != 2 || v[0] == v[1] {
                    return None;
                }
                Hinge::new([a, b, v[0], v[1]], &cloth.rest)
            })
            .collect();
        let anchors = anchor_weights
            .iter()
            .enumerate()
            .filter_map(|(i, &weight)| (weight > 0. && !pinned[i]).then_some((i, weight)))
            .collect();
        let shear = cloth
            .triangles
            .iter()
            .filter_map(|&t| Shear::new(t, &cloth.rest))
            .collect();
        cloth.bend.clear();
        cloth.advanced = Some(AdvancedShell {
            options,
            hinges,
            shear,
            anchors,
        });
        Ok(cloth)
    }
    pub fn positions(&self) -> &[Vec3] {
        &self.positions
    }
    pub fn triangles(&self) -> &[[usize; 3]] {
        &self.triangles
    }
    pub fn material(&self) -> Material {
        self.material
    }
    pub fn metrics(&self) -> Metrics {
        self.metrics
    }
    pub fn reset(&mut self, targets: &[Vec3]) -> Result<()> {
        if targets.len() != self.positions.len() || targets.iter().any(|p| !p.is_finite()) {
            return Err("invalid cloth reset targets");
        }
        self.positions.copy_from_slice(targets);
        self.previous.copy_from_slice(targets);
        self.velocities.fill(Vec3::ZERO);
        self.metrics = Metrics::default();
        Ok(())
    }
    fn project_contact(
        p: &mut Vec3,
        old: Vec3,
        velocity: Vec3,
        n: Vec3,
        gap: f32,
        dt: f32,
        material: Material,
    ) -> bool {
        let penetration = material.thickness_m - gap;
        if penetration <= 0. {
            return false;
        }
        *p += n * penetration;
        // Coulomb-style bounded tangential displacement opposing motion
        // relative to the moving collider. No artificial inward adhesion.
        let rel = *p - old - velocity * dt;
        let tangent = rel - n * rel.dot(n);
        let len = tangent.length();
        if len > 1e-8 {
            *p -= tangent * (material.friction * penetration / len).min(1.);
        }
        true
    }
    fn project_collisions(
        &mut self,
        planes: &[Option<ContactPlane>],
        capsules: &[Capsule],
        dt: f32,
    ) {
        for (i, p) in self.positions.iter_mut().enumerate() {
            if self.inv_mass[i] == 0. {
                continue;
            }
            if let Some(c) = planes[i] {
                let gap = c.gap(*p);
                self.contacted[i] |= Self::project_contact(
                    p,
                    self.previous[i],
                    c.velocity,
                    c.normal,
                    gap,
                    dt,
                    self.material,
                );
            }
            for c in capsules {
                let (gap, n) = c.contact(*p);
                self.contacted[i] |= Self::project_contact(
                    p,
                    self.previous[i],
                    c.velocity,
                    n,
                    gap,
                    dt,
                    self.material,
                );
            }
        }
    }
    fn limit_travel(&mut self, targets: &[Vec3]) {
        for (p, t) in self.positions.iter_mut().zip(targets) {
            let d = *p - *t;
            let len = d.length();
            if len > self.material.max_travel_m {
                *p = *t + d * (self.material.max_travel_m / len);
            }
        }
    }
    fn self_contacts(&mut self) -> usize {
        let radius = self.material.thickness_m * 2.;
        let radius2 = radius * radius;
        // Sweep along the longest predicted extent. Unlike visiting 27 hash
        // cells for every sparse cloth vertex, the coherent sorted order
        // discards all but a small axial window without allocating per step.
        // Snapshot coordinates prevent the in-place projection order from
        // moving the broadphase window; narrow phase uses current positions.
        self.broadphase_positions.copy_from_slice(&self.positions);
        let (lo, hi) = self.positions.iter().fold(
            (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)),
            |(lo, hi), &p| (lo.min(p), hi.max(p)),
        );
        let extent = hi - lo;
        let axis = if extent.x >= extent.y && extent.x >= extent.z {
            0
        } else if extent.y >= extent.z {
            1
        } else {
            2
        };
        let points = &self.broadphase_positions;
        self.broadphase_order
            .sort_by(|&a, &b| points[a][axis].total_cmp(&points[b][axis]).then(a.cmp(&b)));
        let mut count = 0;
        for (k, &i) in self.broadphase_order.iter().enumerate() {
            for &j in &self.broadphase_order[k + 1..] {
                if points[j][axis] - points[i][axis] >= radius {
                    break;
                }
                if points[i].distance_squared(points[j]) >= radius2 {
                    continue;
                }
                let d = self.positions[i] - self.positions[j];
                let len2 = d.length_squared();
                if !(1e-16..radius2).contains(&len2)
                    || self.neighbours.contains(&ordered(i, j))
                    || self.rest[i].distance_squared(self.rest[j]) < radius2
                {
                    continue;
                }
                let w = self.inv_mass[i] + self.inv_mass[j];
                if w > 0. {
                    let len = len2.sqrt();
                    let c = d * ((radius - len) / (len * w));
                    self.positions[i] += c * self.inv_mass[i];
                    self.positions[j] -= c * self.inv_mass[j];
                    count += 1;
                }
            }
        }
        count
    }
    /// One deterministic fixed (typically 120 Hz) XPBD substep. Pins follow
    /// provided animated targets, all free particles have SI mass and gravity.
    pub fn step(
        &mut self,
        dt: f32,
        targets: &[Vec3],
        planes: &[Option<ContactPlane>],
        capsules: &[Capsule],
        gravity: Vec3,
    ) -> Result<Metrics> {
        let n = self.positions.len();
        if !(0.001..=0.0334).contains(&dt)
            || targets.len() != n
            || planes.len() != n
            || capsules.len() > 64
            || !gravity.is_finite()
            || gravity.length() > 100.
            || targets.iter().any(|p| !p.is_finite())
            || planes.iter().flatten().any(|p| !p.valid())
            || capsules.iter().any(|c| !c.valid())
        {
            return Err("invalid cloth step inputs");
        }
        self.previous.copy_from_slice(&self.positions);
        self.contacted.fill(false);
        let k = (std::f32::consts::TAU * self.material.follow_hz).powi(2);
        let damping = (-self.material.damping_per_s * dt).exp();
        for (i, &target) in targets.iter().enumerate() {
            if self.inv_mass[i] == 0. {
                self.positions[i] = target;
                continue;
            }
            self.velocities[i] =
                (self.velocities[i] + (gravity + (target - self.positions[i]) * k) * dt) * damping;
            self.positions[i] += self.velocities[i] * dt;
        }
        for e in self
            .edges
            .iter_mut()
            .chain(&mut self.bend)
            .chain(&mut self.seams)
        {
            e.lambda = 0.;
        }
        for a in &mut self.areas {
            a.lambda = 0.;
        }
        if let Some(shell) = self.advanced.as_mut() {
            for h in &mut shell.hinges {
                h.lambda = 0.;
            }
        }
        let inv_dt2 = 1. / (dt * dt);
        let m = self.material;
        for iteration in 0..m.iterations {
            for e in &mut self.edges {
                e.project(
                    &mut self.positions,
                    &self.inv_mass,
                    m.stretch_compliance * inv_dt2,
                );
            }
            let area_pass = self.advanced.as_ref().is_none_or(|s| {
                iteration * s.options.area_passes % m.iterations < s.options.area_passes
            });
            if area_pass {
                for a in &mut self.areas {
                    a.project(
                        &mut self.positions,
                        &self.inv_mass,
                        m.area_compliance * inv_dt2,
                    );
                }
            }
            for e in &mut self.bend {
                e.project(
                    &mut self.positions,
                    &self.inv_mass,
                    m.bend_compliance * inv_dt2,
                );
            }
            for e in &mut self.seams {
                e.project(
                    &mut self.positions,
                    &self.inv_mass,
                    m.seam_compliance * inv_dt2,
                );
            }
            if let Some(shell) = self.advanced.as_mut() {
                if iteration * shell.options.hinge_passes % m.iterations
                    < shell.options.hinge_passes
                {
                    let alpha = shell.options.angular_compliance * inv_dt2;
                    for h in &mut shell.hinges {
                        h.project(&mut self.positions, &self.inv_mass, alpha);
                    }
                }
                if iteration + 1 == m.iterations {
                    for shear in &shell.shear {
                        shear.project(
                            &mut self.positions,
                            &self.inv_mass,
                            shell.options.shear_lock_cos,
                        );
                    }
                }
                // A fitted seam/cuff remains attached but allows tangential
                // repositioning. Geometrical in-plane limits are independent
                // of the animated targets; no per-frame rest-length edits.
                for &(i, weight) in &shell.anchors {
                    let radius =
                        m.max_travel_m * (1. - weight) + shell.options.anchor_leash_m * weight;
                    let delta = self.positions[i] - targets[i];
                    let len = delta.length();
                    if len > radius {
                        self.positions[i] = targets[i] + delta * (radius / len);
                    }
                }
                // Unilateral in-plane tensile and compression strain bounds
                // on actual rest edges. Cloth bends/buckles instead of
                // numerically crushing an edge into a tiny zero-area sliver.
                // Contact still takes precedence, so report any residual.
                for e in &self.edges {
                    let delta = self.positions[e.a] - self.positions[e.b];
                    let len2 = delta.length_squared();
                    let max = e.rest * (1. + shell.options.stretch_limit);
                    let min = e.rest * (1. - shell.options.compression_limit);
                    let w = self.inv_mass[e.a] + self.inv_mass[e.b];
                    if (len2 > max * max || len2 < min * min) && len2 > 1e-14 && w > 0. {
                        let len = len2.sqrt();
                        let c = delta * ((len - len.clamp(min, max)) / (len * w));
                        self.positions[e.a] -= c * self.inv_mass[e.a];
                        self.positions[e.b] += c * self.inv_mass[e.b];
                    }
                }
            }
            self.limit_travel(targets);
            self.project_collisions(planes, capsules, dt);
        }
        let self_pairs = if m.self_collision {
            self.self_contacts()
        } else {
            0
        };
        self.project_collisions(planes, capsules, dt);
        if self.positions.iter().any(|p| !p.is_finite()) {
            self.reset(targets)?;
            return Err("cloth numerical instability");
        }
        let mut metrics = Metrics {
            particles: n,
            triangles: self.triangles.len(),
            edge_constraints: self.edges.len(),
            area_constraints: self.areas.len(),
            bend_constraints: self
                .advanced
                .as_ref()
                .map_or(self.bend.len(), |s| s.hinges.len()),
            soft_anchors: self.advanced.as_ref().map_or(0, |s| s.anchors.len()),
            seam_constraints: self.seams.len(),
            pinned: self.inv_mass.iter().filter(|&&w| w == 0.).count(),
            active_contacts: self.contacted.iter().filter(|&&v| v).count(),
            self_pairs,
            steps: self.metrics.steps + 1,
            ..Metrics::default()
        };
        let mut sq = 0.;
        for e in &self.edges {
            let signed = self.positions[e.a].distance(self.positions[e.b]) / e.rest - 1.;
            let strain = signed.abs();
            metrics.max_tensile_strain = metrics.max_tensile_strain.max(signed);
            metrics.max_compressive_strain = metrics.max_compressive_strain.max(-signed);
            metrics.max_edge_strain = metrics.max_edge_strain.max(strain);
            metrics.edge_strain_above_20_pct += usize::from(strain > 0.2);
            sq += strain * strain;
        }
        metrics.rms_edge_strain = (sq / self.edges.len().max(1) as f32).sqrt();
        let mut travel_sq = 0.;
        for i in 0..n {
            self.velocities[i] = (self.positions[i] - self.previous[i]) / dt;
            let travel = self.positions[i].distance(targets[i]);
            travel_sq += travel * travel;
            metrics.max_travel_m = metrics.max_travel_m.max(travel);
            let mut penetration = 0f32;
            if let Some(c) = planes[i] {
                penetration = penetration.max(m.thickness_m - c.gap(self.positions[i]));
            }
            for c in capsules {
                penetration = penetration.max(m.thickness_m - c.contact(self.positions[i]).0);
            }
            if self.inv_mass[i] == 0. {
                metrics.max_pinned_penetration_m =
                    metrics.max_pinned_penetration_m.max(penetration);
            } else {
                metrics.max_penetration_m = metrics.max_penetration_m.max(penetration);
            }
        }
        metrics.rms_travel_m = (travel_sq / n as f32).sqrt();
        self.metrics = metrics;
        Ok(metrics)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sheet() -> (Vec<Vec3>, Vec<[usize; 3]>, Vec<bool>) {
        let n = 9;
        let mut p = Vec::new();
        let mut t = Vec::new();
        let mut pin = Vec::new();
        for y in 0..n {
            for x in 0..n {
                p.push(Vec3::new(x as f32 * 0.03, 0.12, y as f32 * 0.03));
                pin.push(y == 0 && x % 2 == 0);
                if x + 1 < n && y + 1 < n {
                    let i = y * n + x;
                    t.push([i, i + 1, i + n]);
                    t.push([i + 1, i + n + 1, i + n]);
                }
            }
        }
        (p, t, pin)
    }
    #[test]
    fn dihedral_gradient_matches_finite_difference() {
        let p = [
            Vec3::new(0.1, 0., 0.02),
            Vec3::new(0.22, 0.01, 0.03),
            Vec3::new(0.13, 0.09, 0.07),
            Vec3::new(0.17, -0.06, 0.015),
        ];
        let (_, g) = Hinge::angle_gradient(p).unwrap();
        let eps = 1e-5;
        for i in 0..4 {
            for k in 0..3 {
                let mut a = p;
                let mut b = p;
                a[i][k] += eps;
                b[i][k] -= eps;
                let x = (Hinge::angle_gradient(a).unwrap().0 - Hinge::angle_gradient(b).unwrap().0)
                    / (2. * eps);
                assert!(
                    (x - g[i][k]).abs() < 0.03,
                    "{i}/{k} fd {x} grad {}",
                    g[i][k]
                );
            }
        }
        assert!((g[0] + g[1] + g[2] + g[3]).length() < 1e-4);
    }
    #[test]
    fn small_angle_polynomial_is_accurate() {
        for i in -350..=350 {
            let r = i as f32 / 1000.;
            let q = r * r;
            let a = r * (1. + q * (-1. / 3. + q * (1. / 5. + q * (-1. / 7. + q / 9.))));
            assert!((a - r.atan()).abs() < 2e-6);
        }
    }
    #[test]
    fn advanced_sheet_finite_under_moving_soft_anchor() {
        let (p, t, pin) = sheet();
        let anchors: Vec<_> = pin.iter().map(|&v| if v { 1. } else { 0. }).collect();
        let material = Material {
            follow_hz: 0.,
            max_travel_m: 0.25,
            ..Default::default()
        };
        let mut cloth = Cloth::new_advanced(
            p.clone(),
            t,
            &[],
            &vec![false; p.len()],
            &anchors,
            material,
            ShellOptions::default(),
        )
        .unwrap();
        let planes = vec![
            Some(ContactPlane {
                point: Vec3::ZERO,
                normal: Vec3::Y,
                velocity: Vec3::ZERO
            });
            p.len()
        ];
        for frame in 0..240 {
            let tx = 0.015 * (frame as f32 / 50.).sin();
            let targets: Vec<_> = p.iter().map(|x| *x + Vec3::X * tx).collect();
            let m = cloth
                .step(1. / 120., &targets, &planes, &[], Vec3::NEG_Y * 9.81)
                .unwrap();
            assert!(m.max_penetration_m < 0.0001);
            assert!(m.max_tensile_strain < 0.25);
        }
        assert!(cloth.metrics().bend_constraints > 0 && cloth.metrics().soft_anchors > 0);
        assert!(cloth.positions().iter().all(|p| p.is_finite()));
    }
    #[test]
    fn stable_gravity_and_moving_colliders() {
        let (p, t, pin) = sheet();
        let m = Material {
            follow_hz: 0.,
            max_travel_m: 0.5,
            ..Default::default()
        };
        let mut cloth = Cloth::new(p.clone(), t, &[], &pin, m).unwrap();
        let cap = Capsule {
            a: Vec3::new(0.12, 0.04, 0.10),
            b: Vec3::new(0.12, 0.04, 0.20),
            radius_m: 0.045,
            velocity: Vec3::ZERO,
        };
        let planes = vec![
            Some(ContactPlane {
                point: Vec3::ZERO,
                normal: Vec3::Y,
                velocity: Vec3::ZERO
            });
            p.len()
        ];
        for _ in 0..300 {
            cloth
                .step(1. / 120., &p, &planes, &[cap], Vec3::NEG_Y * 9.81)
                .unwrap();
        }
        let q = cloth.metrics();
        assert!(q.max_penetration_m < 0.0001);
        assert!(q.rms_edge_strain < 0.08);
        assert!(q.max_travel_m > 0.04);
        assert!(q.bend_constraints > 0);
        for (i, &is_pin) in pin.iter().enumerate() {
            if is_pin {
                assert_eq!(cloth.positions()[i], p[i]);
            }
        }
        assert!(cloth.positions().iter().any(|v| v.y < 0.1));
    }
    #[test]
    fn moving_plane_has_bounded_contact_and_friction() {
        let (p, t, pin) = sheet();
        let mut cloth = Cloth::new(p.clone(), t, &[], &pin, Material::default()).unwrap();
        let mut contacts = 0;
        for frame in 0..180 {
            let phase = frame as f32 / 120.;
            let plane = ContactPlane {
                point: Vec3::Y * (0.102 + 0.009 * (phase * 4.).sin()),
                normal: Vec3::Y,
                velocity: Vec3::Y * (0.036 * (phase * 4.).cos()) + Vec3::X * 0.03,
            };
            let planes = vec![Some(plane); p.len()];
            let m = cloth
                .step(1. / 120., &p, &planes, &[], Vec3::NEG_Y * 9.81)
                .unwrap();
            contacts += m.active_contacts;
            assert!(m.max_penetration_m < 0.0001);
            assert!(m.max_travel_m <= 0.0351);
            assert!(cloth.positions().iter().all(|v| v.is_finite()));
        }
        assert_eq!(cloth.metrics().steps, 180);
        assert!(contacts > 0);
    }
    #[test]
    fn deterministic_pins_stitches_and_validation() {
        let (p, t, pin) = sheet();
        let m = Material::default();
        let mut a = Cloth::new(p.clone(), t.clone(), &[[0, 9]], &pin, m).unwrap();
        let mut b = Cloth::new(p.clone(), t, &[[0, 9]], &pin, m).unwrap();
        let planes = vec![None; p.len()];
        for i in 0..120 {
            let target: Vec<_> = p
                .iter()
                .map(|p| *p + Vec3::new(0.03 * (i as f32 * 0.05).sin(), 0., 0.))
                .collect();
            a.step(1. / 120., &target, &planes, &[], Vec3::NEG_Y * 9.81)
                .unwrap();
            b.step(1. / 120., &target, &planes, &[], Vec3::NEG_Y * 9.81)
                .unwrap();
        }
        assert_eq!(a.positions(), b.positions());
        assert_eq!(a.metrics().seam_constraints, 1);
        assert!(a.step(f32::NAN, &p, &planes, &[], Vec3::ZERO).is_err());
    }
}

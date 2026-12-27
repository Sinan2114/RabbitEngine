//! Implicit sparse-in-meaning/dense-small solve for 11 coupled 3-D modes.
//! The coupling potential lives in world-relative displacement; equal/opposite
//! edge forces transfer deformation between independent material-local frames.
use super::{Mode, ProjectionMetrics, TissueInput, TISSUE_FIXED_STEP_S};
use crate::{anatomy_profile::NUM_TISSUE_ZONES as NZ, contact_load::*, math::*};
const N: usize = NZ * 3;
type Matrix = [[f64; N]; N];
type Vector = [f64; N];
#[derive(Clone, Copy, Debug, PartialEq)]
enum ContactState {
    Off,
    Compliant,
    Capped,
    Fixed(f64),
}
#[derive(Clone, Copy)]
struct Plane {
    p: ZoneIndenter,
    gap: f64,
    transport: f64,
    eligible: bool,
}
impl Plane {
    fn k(self) -> f64 {
        self.p.stiffness_pa_per_m * self.p.area_m2
    }
    fn c(self) -> f64 {
        self.p.damping_pa_s_per_m * self.p.area_m2
    }
    fn cap(self) -> f64 {
        self.p.max_pressure_pa * self.p.area_m2
    }
    fn raw(self, u: V, h: f64) -> f64 {
        let vn = dot(u, self.p.direction_world);
        self.k() * (self.gap - h * vn) + self.c() * (self.p.speed_m_s - self.transport - vn)
    }
    fn classify(self, u: V, h: f64) -> ContactState {
        if !self.eligible {
            return ContactState::Off;
        }
        let f = self.raw(u, h);
        if f <= 0. {
            ContactState::Off
        } else if f >= self.cap() {
            ContactState::Capped
        } else {
            ContactState::Compliant
        }
    }
    fn actual(self, state: ContactState, u: V, h: f64) -> f64 {
        match state {
            ContactState::Off => 0.,
            ContactState::Compliant => self.raw(u, h).clamp(0., self.cap()),
            ContactState::Capped => self.cap(),
            ContactState::Fixed(f) => f,
        }
    }
}
fn vec_at(v: &Vector, i: usize) -> V {
    [v[3 * i], v[3 * i + 1], v[3 * i + 2]]
}
fn plus(v: &mut Vector, i: usize, x: V) {
    for (j, q) in x.into_iter().enumerate() {
        v[3 * i + j] += q;
    }
}
fn diag(a: &mut Matrix, i: usize, b: f64) {
    for k in 0..3 {
        a[3 * i + k][3 * i + k] += b;
    }
}
fn couple(a: &mut Matrix, i: usize, j: usize, b: f64) {
    diag(a, i, b);
    diag(a, j, b);
    for k in 0..3 {
        a[3 * i + k][3 * j + k] -= b;
        a[3 * j + k][3 * i + k] -= b;
    }
}
fn add_contact(a: &mut Matrix, b: &mut Vector, i: usize, p: Plane, state: ContactState, h: f64) {
    let n = p.p.direction_world;
    match state {
        ContactState::Off => {}
        ContactState::Capped => plus(b, i, mul(n, h * p.cap())),
        ContactState::Fixed(f) => plus(b, i, mul(n, h * f)),
        ContactState::Compliant => {
            let beta = h * p.c() + h * h * p.k();
            for row in 0..3 {
                for col in 0..3 {
                    a[3 * i + row][3 * i + col] += beta * n[row] * n[col];
                }
            }
            plus(
                b,
                i,
                mul(
                    n,
                    h * (p.k() * p.gap + p.c() * (p.p.speed_m_s - p.transport)),
                ),
            );
        }
    }
}
/// Gaussian elimination, deterministic partial pivoting on a 33x33 system.
/// Positive mass/implicit stiffness/damping and skew Coriolis imply nonsingular
/// full-rank system for the bounded inputs; no heap or external solver.
fn solve(mut a: Matrix, mut b: Vector) -> Vector {
    for i in 0..N {
        let mut p = i;
        for j in i + 1..N {
            if a[j][i].abs() > a[p][i].abs() {
                p = j;
            }
        }
        if p != i {
            a.swap(i, p);
            b.swap(i, p);
        }
        let pivot = a[i][i];
        let row = a[i];
        let val = b[i];
        for j in i + 1..N {
            let f = a[j][i] / pivot;
            if f != 0. {
                a[j][i] = 0.;
                for k in i + 1..N {
                    a[j][k] -= f * row[k];
                }
                b[j] -= f * val;
            }
        }
    }
    let mut x = [0.; N];
    for i in (0..N).rev() {
        let rhs = b[i] - (i + 1..N).map(|j| a[i][j] * x[j]).sum::<f64>();
        x[i] = rhs / a[i][i];
    }
    x
}
fn residual(a: &Matrix, b: &Vector, x: &Vector) -> f64 {
    a.iter()
        .zip(b)
        .map(|(r, y)| (r.iter().zip(x).map(|(a, x)| a * x).sum::<f64>() - y).abs())
        .fold(0., f64::max)
}
fn world_pos(m: &Mode) -> V {
    m.last.orientation.to_world(m.q)
}
fn world_vel(m: &Mode) -> V {
    add(
        m.last.orientation.to_world(m.v),
        cross(m.last.angular_velocity_rad_s, world_pos(m)),
    )
}
pub(super) fn edge_energy(m: &[Mode; NZ], edges: &[TissueCoupling]) -> f64 {
    edges
        .iter()
        .map(|e| {
            let v = sub(world_pos(&m[e.a as usize]), world_pos(&m[e.b as usize]));
            0.5 * e.stiffness_n_m * dot(v, v)
        })
        .sum()
}
pub(super) fn energy(m: &[Mode; NZ], edges: &[TissueCoupling]) -> f64 {
    m.iter()
        .map(|m| {
            let e = m.local();
            e.spring_energy_j + e.kinetic_energy_j
        })
        .sum::<f64>()
        + edge_energy(m, edges)
}
pub(super) fn step(
    m: &mut [Mode; NZ],
    edges: &[TissueCoupling],
    i: &TissueInput,
    projection: &mut ProjectionMetrics,
) -> NetworkMetrics {
    let h = TISSUE_FIXED_STEP_S;
    let mut a = [[0.; N]; N];
    let mut b = [0.; N];
    let mut disp = [[0.; 3]; NZ];
    let mut transport = [[0.; 3]; NZ];
    let mut planes = [None; NZ];
    let mut states = [ContactState::Off; NZ];
    // Unknowns are R*v_new (world-frame relative velocity without transport).
    for z in 0..NZ {
        let k = i.zones[z];
        let r = k.orientation;
        let mass = m[z].params.effective_mass_kg;
        let damping = m[z].coefficients(i.support, i.activation[z]);
        let stiffness = m[z].omega_squared;
        let omega = r.to_local(k.angular_velocity_rad_s);
        let alpha = r.to_local(k.angular_acceleration_rad_s2);
        let q = m[z].q;
        let v = m[z].v;
        let force = sub(
            sub(
                r.to_local(sub(i.gravity_m_s2, k.linear_acceleration_m_s2)),
                m[z].reference_gravity,
            ),
            add(cross(alpha, q), cross(omega, cross(omega, q))),
        );
        let spring: V = std::array::from_fn(|j| stiffness[j] * q[j]);
        plus(
            &mut b,
            z,
            mul(r.to_world(add(v, mul(sub(force, spring), h))), mass),
        );
        for col in 0..3 {
            let mut u = [0.; 3];
            u[col] = 1.;
            let local = r.to_local(u);
            let stiffness_damping: V =
                std::array::from_fn(|j| local[j] * (h * damping[j] + h * h * stiffness[j]));
            let column = mul(
                add(
                    add(u, r.to_world(stiffness_damping)),
                    mul(cross(k.angular_velocity_rad_s, u), 2. * h),
                ),
                mass,
            );
            for row in 0..3 {
                a[3 * z + row][3 * z + col] += column[row];
            }
        }
        disp[z] = r.to_world(q);
        transport[z] = cross(k.angular_velocity_rad_s, disp[z]);
        match i.loads[z] {
            ZoneLoad::None => {}
            ZoneLoad::Traction(p) => plus(&mut b, z, mul(p.direction_world, h * p.force_n)),
            ZoneLoad::Pressure(p) => plus(
                &mut b,
                z,
                mul(p.direction_world, h * p.pressure_pa * p.area_m2),
            ),
            ZoneLoad::Indenter(p) => {
                let gap = p.depth_m - dot(disp[z], p.direction_world);
                let transport_v = dot(transport[z], p.direction_world);
                // Current overlap or a predicted crossing within this step.
                // This is a compliant modal plane eligibility test, not mesh collision.
                let current_v = dot(add(r.to_world(v), transport[z]), p.direction_world);
                let eligible = gap > 0. || gap + h * (p.speed_m_s - current_v) > 0.;
                planes[z] = Some(Plane {
                    p,
                    gap,
                    transport: transport_v,
                    eligible,
                });
                if eligible {
                    states[z] = ContactState::Compliant;
                }
            }
        }
        m[z].last = k;
    }
    for e in edges {
        let u = e.a as usize;
        let v = e.b as usize;
        couple(&mut a, u, v, h * e.damping_n_s_m + h * h * e.stiffness_n_m);
        let force = add(
            mul(sub(disp[v], disp[u]), e.stiffness_n_m),
            mul(sub(transport[v], transport[u]), e.damping_n_s_m),
        );
        plus(&mut b, u, mul(force, h));
        plus(&mut b, v, mul(force, -h));
    }
    let assemble = |states: &[ContactState; NZ]| {
        let mut matrix = a;
        let mut rhs = b;
        for (z, p) in planes.iter().enumerate() {
            if let Some(p) = p {
                add_contact(&mut matrix, &mut rhs, z, *p, states[z], h);
            }
        }
        (matrix, rhs)
    };
    let mut solution = [0.; N];
    let mut res = 0.;
    let mut converged = false;
    // At most eight active set changes; pressure cap and unilateral no-pull
    // are explicit. If a pathological crossing doesn't converge, re-solve
    // once with bounded fixed loads, report nonconvergence (never overpressure).
    for _ in 0..8 {
        let (mat, rhs) = assemble(&states);
        solution = solve(mat, rhs);
        res = residual(&mat, &rhs, &solution);
        let mut next = states;
        for (z, p) in planes.iter().enumerate() {
            if let Some(p) = p {
                next[z] = p.classify(vec_at(&solution, z), h);
            }
        }
        if next == states {
            converged = true;
            break;
        }
        states = next;
    }
    if !converged {
        for (z, p) in planes.iter().enumerate() {
            if let Some(p) = p {
                states[z] = ContactState::Fixed(if p.eligible {
                    p.raw(vec_at(&solution, z), h).clamp(0., p.cap())
                } else {
                    0.
                });
            }
        }
        let (mat, rhs) = assemble(&states);
        solution = solve(mat, rhs);
        res = residual(&mat, &rhs, &solution);
    }
    let mut applied = [0.; NZ];
    for z in 0..NZ {
        let u = vec_at(&solution, z);
        let r = i.zones[z].orientation;
        m[z].v = r.to_local(u);
        m[z].q = add(m[z].q, mul(m[z].v, h));
        applied[z] = match i.loads[z] {
            ZoneLoad::None => 0.,
            ZoneLoad::Traction(p) => p.force_n,
            ZoneLoad::Pressure(p) => p.pressure_pa * p.area_m2,
            ZoneLoad::Indenter(_) => planes[z].expect("indenter plane").actual(states[z], u, h),
        };
    }
    let before = energy(m, edges);
    // Per-zone position/velocity projection. If individual radial clipping
    // would inject energy into an edge, remove that surplus by a conservative
    // common modal scale. This correction is deliberately dissipative and
    // can affect remote modes only in that exceptional clamp case.
    let mut clipped = false;
    for (i, z) in m.iter_mut().enumerate() {
        let sample = z.project();
        clipped |= sample.clipped;
        projection.zones[i].record(sample);
    }
    if clipped {
        let after = energy(m, edges);
        if after > before && after > 1e-20 {
            let f = (before / after).max(0.).sqrt();
            let mut max_correction_m: f64 = 0.;
            for z in m.iter_mut() {
                max_correction_m = max_correction_m.max(norm(z.q) * (1. - f));
                z.q = mul(z.q, f);
                z.v = mul(z.v, f);
            }
            projection.energy_scale.record(max_correction_m);
        }
    }
    let mut out = NetworkMetrics {
        coupling_enabled: !edges.is_empty(),
        coupling_energy_j: edge_energy(m, edges),
        total_internal_energy_j: energy(m, edges),
        linear_residual_n_s: res,
        active_set_converged: converged,
        ..NetworkMetrics::default()
    };
    let mut sum = [0.; 3];
    let mut internal = [[0.; 3]; NZ];
    for e in edges {
        let u = e.a as usize;
        let v = e.b as usize;
        let force = add(
            mul(sub(world_pos(&m[v]), world_pos(&m[u])), e.stiffness_n_m),
            mul(sub(world_vel(&m[v]), world_vel(&m[u])), e.damping_n_s_m),
        );
        out.coupling_force_max_n = out.coupling_force_max_n.max(norm(force));
        internal[u] = add(internal[u], force);
        internal[v] = sub(internal[v], force);
    }
    for f in internal {
        sum = add(sum, f);
    }
    out.internal_force_residual_n = norm(sum);
    for z in 0..NZ {
        let (direction, area, depth, cap) = match i.loads[z] {
            ZoneLoad::None => continue,
            ZoneLoad::Traction(p) => (p.direction_world, p.area_m2, None, None),
            ZoneLoad::Pressure(p) => (p.direction_world, p.area_m2, None, None),
            ZoneLoad::Indenter(p) => (
                p.direction_world,
                p.area_m2,
                Some(p.depth_m),
                Some(p.max_pressure_pa * p.area_m2),
            ),
        };
        let indentation = dot(world_pos(&m[z]), direction);
        let f = applied[z];
        out.contact_loads[z] = ZoneContactMetrics {
            force_world_n: mul(direction, f),
            force_n: f,
            pressure_pa: f / area,
            indentation_m: indentation,
            penetration_m: depth.map(|p| (p - indentation).max(0.)).unwrap_or(0.),
            active: f > 0.,
            saturated: cap.is_some_and(|c| f >= c - 1e-10),
        };
    }
    out
}

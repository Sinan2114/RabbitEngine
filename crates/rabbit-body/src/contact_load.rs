//! Semantic local loads and optional conservative relative-mode coupling.
//! No mesh ray, surface collision or clinical tissue parameter is implied.
use crate::{body_types::TissueZone, math::norm};
use std::fmt;
pub const MAX_COUPLINGS: usize = 24;
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ContactError(pub String);
impl fmt::Display for ContactError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for ContactError {}
fn err(s: &str) -> ContactError {
    ContactError(s.to_owned())
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TissueCoupling {
    pub a: TissueZone,
    pub b: TissueZone,
    pub stiffness_n_m: f64,
    pub damping_n_s_m: f64,
}
impl TissueCoupling {
    pub fn validate(self) -> Result<Self, ContactError> {
        if self.a == self.b
            || !(0. ..=2000.).contains(&self.stiffness_n_m)
            || !(0. ..=50.).contains(&self.damping_n_s_m)
            || (self.stiffness_n_m == 0. && self.damping_n_s_m == 0.)
        {
            return Err(err(
                "coupling requires distinct zones, k=0..2000 N/m, c=0..50 N*s/m and nonzero k or c",
            ));
        }
        Ok(self)
    }
}
pub fn validate_couplings(edges: &[TissueCoupling]) -> Result<(), ContactError> {
    if edges.len() > MAX_COUPLINGS {
        return Err(err("at most 24 coupling links"));
    }
    for (i, &e) in edges.iter().enumerate() {
        e.validate()?;
        if edges[..i]
            .iter()
            .any(|other| (e.a == other.a && e.b == other.b) || (e.a == other.b && e.b == other.a))
        {
            return Err(err("duplicate undirected coupling edge"));
        }
    }
    Ok(())
}
/// Authored regional connectivity, not a medical atlas or anatomical mesh.
pub fn reference_couplings() -> Vec<TissueCoupling> {
    use TissueZone::*;
    [
        (LeftChest, Abdomen, 105., 3.0),
        (RightChest, Abdomen, 105., 3.0),
        (LeftChest, RightChest, 45., 1.4),
        (Abdomen, LeftHip, 95., 3.4),
        (Abdomen, RightHip, 95., 3.4),
        (LeftHip, RightHip, 65., 2.2),
        (LeftHip, LeftThigh, 135., 4.0),
        (RightHip, RightThigh, 135., 4.0),
        (LeftThigh, LeftCalf, 95., 3.0),
        (RightThigh, RightCalf, 95., 3.0),
        (LeftChest, LeftUpperArm, 45., 1.6),
        (RightChest, RightUpperArm, 45., 1.6),
    ]
    .into_iter()
    .map(|(a, b, stiffness_n_m, damping_n_s_m)| TissueCoupling {
        a,
        b,
        stiffness_n_m,
        damping_n_s_m,
    })
    .collect()
}
fn unit_direction(n: [f64; 3]) -> bool {
    n.iter().all(|v| v.is_finite()) && (norm(n) - 1.).abs() < 1e-5
}
fn area(a: f64) -> bool {
    (0.0001..=0.020).contains(&a)
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ZonePressure {
    /// Unit world vector pointing inward, in the direction of applied force.
    pub direction_world: [f64; 3],
    pub pressure_pa: f64,
    pub area_m2: f64,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ZoneIndenter {
    /// Inward normal direction (unit, world coordinates).
    pub direction_world: [f64; 3],
    /// Prescribed local indentation plane displacement, positive inward (m).
    pub depth_m: f64,
    /// Velocity of the same plane, positive inward (m/s).
    pub speed_m_s: f64,
    pub area_m2: f64,
    /// Contact spring/damper per area (Pa/m; Pa*s/m).
    pub stiffness_pa_per_m: f64,
    pub damping_pa_s_per_m: f64,
    pub max_pressure_pa: f64,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ZoneTraction {
    pub direction_world: [f64; 3],
    pub force_n: f64,
    pub area_m2: f64,
}
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum ZoneLoad {
    #[default]
    None,
    /// Neumann boundary: applied force = pressure times area, not penetration.
    Pressure(ZonePressure),
    /// Prescribed signed-direction traction; separate from unilateral pressure.
    Traction(ZoneTraction),
    /// Compliant unilateral plane command in modal displacement coordinates.
    Indenter(ZoneIndenter),
}
impl ZoneLoad {
    pub fn validate(self) -> Result<Self, ContactError> {
        match self {
            Self::None => {}
            Self::Traction(p) => {
                if !unit_direction(p.direction_world)
                    || !(0. ..=60.).contains(&p.force_n)
                    || !area(p.area_m2)
                    || p.force_n / p.area_m2 > 12000.
                {
                    return Err(err(
                        "traction must have unit direction, bounded force and area stress",
                    ));
                }
            }
            Self::Pressure(p) => {
                if !unit_direction(p.direction_world)
                    || !(0. ..=12_000.).contains(&p.pressure_pa)
                    || !area(p.area_m2)
                {
                    return Err(err(
                        "pressure requires unit direction, 0..12000 Pa, area 0.0001..0.020 m²",
                    ));
                }
            }
            Self::Indenter(p) => {
                if !unit_direction(p.direction_world)
                    || !(0. ..=0.030).contains(&p.depth_m)
                    || !(-1.0..=1.0).contains(&p.speed_m_s)
                    || !area(p.area_m2)
                    || !(10_000. ..=20_000_000.).contains(&p.stiffness_pa_per_m)
                    || !(0. ..=20_000.).contains(&p.damping_pa_s_per_m)
                    || !(100. ..=12_000.).contains(&p.max_pressure_pa)
                {
                    return Err(err("invalid indenter: SI unit normal, depth 0..0.030 m, |speed|<=1 m/s, area 0.0001..0.020 m², k_p=1e4..2e7 Pa/m, c_p=0..2e4 Pa*s/m, max pressure 100..12000 Pa"));
                }
            }
        }
        Ok(self)
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub struct ZoneContactMetrics {
    /// Actual bounded load applied during latest integration step.
    pub force_world_n: [f64; 3],
    pub force_n: f64,
    pub pressure_pa: f64,
    /// Current modal displacement projected onto inward direction, not skin-mesh contact.
    pub indentation_m: f64,
    pub penetration_m: f64,
    pub active: bool,
    pub saturated: bool,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct NetworkMetrics {
    pub coupling_enabled: bool,
    pub coupling_energy_j: f64,
    pub coupling_force_max_n: f64,
    pub internal_force_residual_n: f64,
    pub total_internal_energy_j: f64,
    pub linear_residual_n_s: f64,
    pub active_set_converged: bool,
    pub contact_loads: [ZoneContactMetrics; 11],
}

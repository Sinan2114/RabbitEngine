//! Versioned, mesh-independent anatomic input. The public JSON payload carries
//! canonical semantic joints, metric segment geometry and explicitly authored
//! material parameters, never a mesh vertex or skin weight.
use crate::{
    body_types::*,
    contact_load::{reference_couplings, validate_couplings, TissueCoupling, MAX_COUPLINGS},
    math::*,
};
use serde_json::{json, Value};
use std::fmt;
pub const ANATOMY_SCHEMA_VERSION: u32 = 1;
pub const ANATOMY_UNITS: &str = "SI_m_kg_s_rad";
pub const ANATOMY_COORDINATES: &str = "RH_Y_UP_Z_FRONT_X_LEFT";
pub const NUM_SEGMENTS: usize = 16;
pub const NUM_TISSUE_ZONES: usize = 11;
pub const SEGMENT_PAIRS: [(Joint, Joint); NUM_SEGMENTS] = {
    use Joint::*;
    [
        (Pelvis, Lumbar),
        (Lumbar, Chest),
        (Chest, Neck),
        (Neck, Head),
        (LeftShoulder, LeftElbow),
        (LeftElbow, LeftWrist),
        (LeftWrist, LeftHand),
        (RightShoulder, RightElbow),
        (RightElbow, RightWrist),
        (RightWrist, RightHand),
        (LeftHip, LeftKnee),
        (LeftKnee, LeftAnkle),
        (LeftAnkle, LeftToe),
        (RightHip, RightKnee),
        (RightKnee, RightAnkle),
        (RightAnkle, RightToe),
    ]
};
const MASS_FRACTIONS: [f64; 16] = [
    0.15, 0.17, 0.13, 0.07, 0.025, 0.014, 0.006, 0.025, 0.014, 0.006, 0.14, 0.043, 0.012, 0.14,
    0.043, 0.012,
];
pub const IDENTITY_BASIS: [[f64; 3]; 3] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]];
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AnatomyError(pub String);
impl fmt::Display for AnatomyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for AnatomyError {}
fn error(s: impl Into<String>) -> AnatomyError {
    AnatomyError(s.into())
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SegmentDescriptor {
    pub a: Joint,
    pub b: Joint,
    pub length_m: f64,
    pub mass_kg: f64,
    /// Principal moments along the local X,Y,Z axes; Y follows the segment.
    pub principal_inertia_kg_m2: [f64; 3],
    /// Guide for choosing the local X orientation, expressed in world rest axes.
    pub x_reference_world: [f64; 3],
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ZoneDescriptor {
    pub zone: TissueZone,
    pub segment: usize,
    pub anchor_fraction: f64,
    pub offset_m: [f64; 3],
    /// The three local tissue basis columns in the segment basis.
    pub orientation_local: [[f64; 3]; 3],
    /// Directional multipliers of the reference oscillation frequency.
    pub frequency_axis_scale: [f64; 3],
    pub params: TissueParameters,
}
#[derive(Clone, Debug)]
pub struct AnatomyProfile {
    pub schema_version: u32,
    pub id: String,
    pub body: BodyProfile,
    pub rest_joints_m: [[f64; 3]; NUM_JOINTS],
    pub segments: [SegmentDescriptor; NUM_SEGMENTS],
    pub zones: [ZoneDescriptor; NUM_TISSUE_ZONES],
    /// Optional schema-v1 extension; absent means the original uncoupled modes.
    pub couplings: Vec<TissueCoupling>,
}
pub(crate) fn valid_basis(b: [[f64; 3]; 3]) -> bool {
    b.iter().flatten().all(|v| v.is_finite())
        && (0..3).all(|i| (dot(b[i], b[i]) - 1.).abs() < 1e-5)
        && dot(b[0], b[1]).abs() < 1e-5
        && dot(b[0], b[2]).abs() < 1e-5
        && dot(b[1], b[2]).abs() < 1e-5
        && dot(cross(b[0], b[1]), b[2]) > 0.99999
}
fn number(v: &Value, key: &str) -> Result<f64, AnatomyError> {
    v.get(key)
        .and_then(Value::as_f64)
        .filter(|x| x.is_finite())
        .ok_or_else(|| error(format!("missing or nonfinite number: {key}")))
}
fn integer(v: &Value, key: &str) -> Result<usize, AnatomyError> {
    v.get(key)
        .and_then(Value::as_u64)
        .and_then(|x| usize::try_from(x).ok())
        .ok_or_else(|| error(format!("missing integer: {key}")))
}
fn string<'a>(v: &'a Value, key: &str) -> Result<&'a str, AnatomyError> {
    v.get(key)
        .and_then(Value::as_str)
        .ok_or_else(|| error(format!("missing string: {key}")))
}
fn array<'a>(v: &'a Value, key: &str, n: usize) -> Result<&'a [Value], AnatomyError> {
    v.get(key)
        .and_then(Value::as_array)
        .filter(|x| x.len() == n)
        .map(Vec::as_slice)
        .ok_or_else(|| error(format!("{key} must have exactly {n} entries")))
}
fn fields(v: &Value, keys: &[&str]) -> Result<(), AnatomyError> {
    let obj = v.as_object().ok_or_else(|| error("expected JSON object"))?;
    if obj.len() != keys.len() || obj.keys().any(|k| !keys.contains(&k.as_str())) {
        return Err(error(format!(
            "unexpected or missing fields, expected {keys:?}"
        )));
    }
    Ok(())
}
fn vec3(v: &Value) -> Result<V, AnatomyError> {
    let a = v
        .as_array()
        .filter(|a| a.len() == 3)
        .ok_or_else(|| error("expected 3-vector"))?;
    let mut r = [0.; 3];
    for i in 0..3 {
        r[i] = a[i]
            .as_f64()
            .filter(|x| x.is_finite())
            .ok_or_else(|| error("nonfinite vector"))?;
    }
    Ok(r)
}
fn basis(v: &Value) -> Result<[[f64; 3]; 3], AnatomyError> {
    let a = v
        .as_array()
        .filter(|a| a.len() == 3)
        .ok_or_else(|| error("expected 3 basis columns"))?;
    Ok([vec3(&a[0])?, vec3(&a[1])?, vec3(&a[2])?])
}
fn joint_name(v: &str) -> Result<Joint, AnatomyError> {
    JOINTS
        .into_iter()
        .find(|j| format!("{j:?}") == v)
        .ok_or_else(|| error(format!("invalid joint {v}")))
}
fn zone_name(v: &str) -> Result<TissueZone, AnatomyError> {
    TISSUE_ZONES
        .into_iter()
        .find(|j| format!("{j:?}") == v)
        .ok_or_else(|| error(format!("invalid tissue zone {v}")))
}
fn read_params(v: &Value) -> Result<TissueParameters, AnatomyError> {
    fields(
        v,
        &[
            "frequency_hz",
            "damping_ratio",
            "max_displacement_m",
            "effective_mass_kg",
            "support_sensitivity",
        ],
    )?;
    Ok(TissueParameters {
        frequency_hz: number(v, "frequency_hz")?,
        damping_ratio: number(v, "damping_ratio")?,
        max_displacement_m: number(v, "max_displacement_m")?,
        effective_mass_kg: number(v, "effective_mass_kg")?,
        support_sensitivity: number(v, "support_sensitivity")?,
    })
}
impl AnatomyProfile {
    pub fn reference() -> Self {
        Self::from_json(include_str!("../profiles/reference-adult-v1.json"))
            .expect("validated built-in reference")
    }
    pub fn compact_adult() -> Self {
        Self::from_json(include_str!("../profiles/compact-adult-v1.json"))
            .expect("validated built-in compact")
    }
    pub fn reference_coupled() -> Self {
        Self::from_json(include_str!("../profiles/reference-adult-coupled-v1.json"))
            .expect("valid coupled reference")
    }
    pub fn with_default_couplings(mut self) -> Result<Self, AnatomyError> {
        let scale = self.body.mass_kg / 64.;
        self.couplings = reference_couplings()
            .into_iter()
            .map(|mut e| {
                e.stiffness_n_m *= scale;
                e.damping_n_s_m *= scale;
                e
            })
            .collect();
        if !self.id.ends_with("-coupled") {
            self.id.push_str("-coupled");
        }
        self.validate()?;
        Ok(self)
    }
    pub fn from_json(s: &str) -> Result<Self, AnatomyError> {
        if s.len() > 256 * 1024 {
            return Err(error("anatomy JSON exceeds 256 KiB"));
        }
        let mut v: Value =
            serde_json::from_str(s).map_err(|e| error(format!("anatomy JSON: {e}")))?;
        let coupling = v
            .as_object_mut()
            .ok_or_else(|| error("expected anatomy object"))?
            .remove("couplings");
        let mut couplings = Vec::new();
        if let Some(raw) = coupling {
            let a = raw
                .as_array()
                .filter(|a| a.len() <= MAX_COUPLINGS)
                .ok_or_else(|| error("couplings must be array with at most 24 links"))?;
            for e in a {
                fields(e, &["a", "b", "stiffness_n_m", "damping_n_s_m"])?;
                couplings.push(TissueCoupling {
                    a: zone_name(string(e, "a")?)?,
                    b: zone_name(string(e, "b")?)?,
                    stiffness_n_m: number(e, "stiffness_n_m")?,
                    damping_n_s_m: number(e, "damping_n_s_m")?,
                });
            }
        }
        fields(
            &v,
            &[
                "schema_version",
                "id",
                "units",
                "coordinate_system",
                "body",
                "joint_order",
                "rest_joints_m",
                "segments",
                "zones",
            ],
        )?;
        if integer(&v, "schema_version")? != ANATOMY_SCHEMA_VERSION as usize
            || string(&v, "units")? != ANATOMY_UNITS
            || string(&v, "coordinate_system")? != ANATOMY_COORDINATES
        {
            return Err(error("unsupported anatomy version/units/coordinates"));
        }
        let b = &v["body"];
        fields(b, &["height_m", "mass_kg"])?;
        let body = BodyProfile {
            height_m: number(b, "height_m")?,
            mass_kg: number(b, "mass_kg")?,
        };
        let order = array(&v, "joint_order", NUM_JOINTS)?;
        for (i, j) in order.iter().enumerate() {
            if j.as_str().map(joint_name).transpose()? != Some(JOINTS[i]) {
                return Err(error("canonical joint order mismatch"));
            }
        }
        let rest = array(&v, "rest_joints_m", NUM_JOINTS)?
            .iter()
            .map(vec3)
            .collect::<Result<Vec<_>, _>>()?
            .try_into()
            .map_err(|_| error("joint count"))?;
        let mut segments = Vec::new();
        for d in array(&v, "segments", NUM_SEGMENTS)? {
            fields(
                d,
                &[
                    "a",
                    "b",
                    "length_m",
                    "mass_kg",
                    "principal_inertia_kg_m2",
                    "x_reference_world",
                ],
            )?;
            segments.push(SegmentDescriptor {
                a: joint_name(string(d, "a")?)?,
                b: joint_name(string(d, "b")?)?,
                length_m: number(d, "length_m")?,
                mass_kg: number(d, "mass_kg")?,
                principal_inertia_kg_m2: vec3(&d["principal_inertia_kg_m2"])?,
                x_reference_world: vec3(&d["x_reference_world"])?,
            });
        }
        let mut zones = Vec::new();
        for d in array(&v, "zones", NUM_TISSUE_ZONES)? {
            fields(
                d,
                &[
                    "zone",
                    "segment",
                    "anchor_fraction",
                    "offset_m",
                    "orientation_local",
                    "frequency_axis_scale",
                    "params",
                ],
            )?;
            zones.push(ZoneDescriptor {
                zone: zone_name(string(d, "zone")?)?,
                segment: integer(d, "segment")?,
                anchor_fraction: number(d, "anchor_fraction")?,
                offset_m: vec3(&d["offset_m"])?,
                orientation_local: basis(&d["orientation_local"])?,
                frequency_axis_scale: vec3(&d["frequency_axis_scale"])?,
                params: read_params(&d["params"])?,
            });
        }
        let p = Self {
            schema_version: ANATOMY_SCHEMA_VERSION,
            id: string(&v, "id")?.to_owned(),
            body,
            rest_joints_m: rest,
            segments: segments.try_into().map_err(|_| error("segment count"))?,
            zones: zones.try_into().map_err(|_| error("zone count"))?,
            couplings,
        };
        p.validate()?;
        Ok(p)
    }
    pub fn to_json(&self) -> Result<String, AnatomyError> {
        self.validate()?;
        let mut v = json!({"schema_version":self.schema_version,"id":self.id,"units":ANATOMY_UNITS,"coordinate_system":ANATOMY_COORDINATES,
            "body":{"height_m":self.body.height_m,"mass_kg":self.body.mass_kg},"joint_order":JOINTS.map(|j|format!("{j:?}")),"rest_joints_m":self.rest_joints_m,
            "segments":self.segments.map(|s|json!({"a":format!("{:?}",s.a),"b":format!("{:?}",s.b),"length_m":s.length_m,"mass_kg":s.mass_kg,"principal_inertia_kg_m2":s.principal_inertia_kg_m2,"x_reference_world":s.x_reference_world})),
            "zones":self.zones.map(|z|json!({"zone":format!("{:?}",z.zone),"segment":z.segment,"anchor_fraction":z.anchor_fraction,"offset_m":z.offset_m,"orientation_local":z.orientation_local,"frequency_axis_scale":z.frequency_axis_scale,
                "params":{"frequency_hz":z.params.frequency_hz,"damping_ratio":z.params.damping_ratio,"max_displacement_m":z.params.max_displacement_m,"effective_mass_kg":z.params.effective_mass_kg,"support_sensitivity":z.params.support_sensitivity}}))});
        if !self.couplings.is_empty() {
            v["couplings"]=json!(self.couplings.iter().map(|e|json!({"a":format!("{:?}",e.a),"b":format!("{:?}",e.b),"stiffness_n_m":e.stiffness_n_m,"damping_n_s_m":e.damping_n_s_m})).collect::<Vec<_>>());
        }
        serde_json::to_string_pretty(&v).map_err(|e| error(e.to_string()))
    }
    pub fn validate(&self) -> Result<(), AnatomyError> {
        validate_couplings(&self.couplings).map_err(|e| error(e.to_string()))?;
        if self.schema_version != ANATOMY_SCHEMA_VERSION {
            return Err(error("unsupported anatomy schema version"));
        }
        if self.id.is_empty()
            || self.id.len() > 80
            || !self
                .id
                .bytes()
                .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'-' | b'_' | b'.'))
        {
            return Err(error("invalid profile id"));
        }
        self.body.validate().map_err(|e| error(e.to_string()))?;
        if self
            .rest_joints_m
            .iter()
            .any(|&p| p.iter().any(|x| !x.is_finite() || x.abs() > 3.))
        {
            return Err(error("invalid SI rest joint coordinate"));
        }
        let j = &self.rest_joints_m;
        // The procedural BodyRig wrapper expects anatomical vertical order and
        // left/right convention. The segments of an imported pose can be
        // oriented freely (T-pose/A-pose), but inverse sides are rejected.
        if !(j[0][1] < j[1][1]
            && j[1][1] < j[2][1]
            && j[2][1] < j[3][1]
            && j[3][1] < j[4][1]
            && j[13][1] > j[14][1]
            && j[14][1] > j[15][1]
            && j[17][1] > j[18][1]
            && j[18][1] > j[19][1]
            && j[13][0] > j[17][0]
            && j[5][0] > j[9][0])
        {
            return Err(error("canonical rest joint orientation/order mismatch"));
        }
        let mut m = 0.;
        for (i, s) in self.segments.iter().enumerate() {
            if (s.a, s.b) != SEGMENT_PAIRS[i] {
                return Err(error(format!("segment {i}: pair order mismatch")));
            }
            let d = sub(j[s.b as usize], j[s.a as usize]);
            let l = norm(d);
            if !(0.025..=0.85).contains(&s.length_m)
                || (s.length_m - l).abs() > 1e-5
                || !(0.02..=40.).contains(&s.mass_kg)
            {
                return Err(error(format!(
                    "segment {i}: invalid length/mass or inconsistent landmarks"
                )));
            }
            let r = s.x_reference_world;
            if (norm(r) - 1.).abs() > 1e-5
                || !r.iter().all(|x| x.is_finite())
                || dot(unit(d), r).abs() > 0.98
            {
                return Err(error(format!("segment {i}: invalid frame reference")));
            }
            let t = s.principal_inertia_kg_m2;
            if t.iter().any(|x| !(0.000001..=5.).contains(x))
                || (0..3).any(|k| t[k] > t[(k + 1) % 3] + t[(k + 2) % 3] + 1e-10)
            {
                return Err(error(format!("segment {i}: invalid principal inertia")));
            }
            m += s.mass_kg;
        }
        if (m - self.body.mass_kg).abs() > self.body.mass_kg * 0.005 {
            return Err(error("segment masses must sum to body mass within 0.5%"));
        }
        let mut zone_mass = [0.; NUM_SEGMENTS];
        for (i, z) in self.zones.iter().enumerate() {
            if z.zone != TISSUE_ZONES[i]
                || z.segment >= NUM_SEGMENTS
                || !(0. ..=1.).contains(&z.anchor_fraction)
                || !valid_basis(z.orientation_local)
                || z.offset_m.iter().any(|x| !x.is_finite() || x.abs() > 0.25)
                || z.frequency_axis_scale
                    .iter()
                    .any(|x| !(0.7..=1.5).contains(x))
            {
                return Err(error(format!(
                    "zone {i}: invalid id, attachment, frame or axis stiffness"
                )));
            }
            z.params
                .validate()
                .map_err(|e| error(format!("zone {i}: {e}")))?;
            zone_mass[z.segment] += z.params.effective_mass_kg;
        }
        for (i, m) in zone_mass.into_iter().enumerate() {
            if m > self.segments[i].mass_kg + 1e-10 {
                return Err(error(format!(
                    "segment {i}: tissue effective masses exceed segment mass"
                )));
            }
        }
        Ok(())
    }
    /// Generate an authored physical starting profile from mapped canonical
    /// model landmarks in SI. It does NOT estimate actual tissue from a mesh.
    pub fn from_canonical_joints(
        id: impl Into<String>,
        body: BodyProfile,
        rest_joints: [[f32; 3]; NUM_JOINTS],
    ) -> Result<Self, AnatomyError> {
        Self::from_joints(id.into(), body, rest_joints.map(|p| p.map(f64::from)))
    }
    fn from_joints(
        id: String,
        body: BodyProfile,
        j: [[f64; 3]; NUM_JOINTS],
    ) -> Result<Self, AnatomyError> {
        body.validate().map_err(|e| error(e.to_string()))?;
        let segments = std::array::from_fn(|i| {
            let (a, b) = SEGMENT_PAIRS[i];
            let delta = sub(j[b as usize], j[a as usize]);
            let length_m = norm(delta);
            let mass_kg = body.mass_kg * MASS_FRACTIONS[i];
            let radius = length_m * if i < 4 { 0.42 } else { 0.20 };
            let transverse = mass_kg * (3. * radius * radius + length_m * length_m) / 12.;
            let x_reference_world = if unit(delta)[0].abs() < 0.90 {
                [1., 0., 0.]
            } else {
                [0., 0., 1.]
            };
            SegmentDescriptor {
                a,
                b,
                length_m,
                mass_kg,
                principal_inertia_kg_m2: [transverse, 0.5 * mass_kg * radius * radius, transverse],
                x_reference_world,
            }
        });
        let mut zones = Self::reference().zones;
        let scale = body.scale();
        let width = body.width();
        let shoulder_ratio = ((j[5][0] - j[9][0]) / 0.348).clamp(0.65, 1.5);
        let hip_ratio = ((j[13][0] - j[17][0]) / 0.206).clamp(0.65, 1.5);
        for z in &mut zones {
            z.offset_m[0] *= match z.zone {
                TissueZone::LeftChest | TissueZone::RightChest => shoulder_ratio,
                TissueZone::LeftHip | TissueZone::RightHip => hip_ratio,
                _ => width * scale,
            };
            z.offset_m[1] *= scale;
            z.offset_m[2] *= scale * width;
            z.params.max_displacement_m = (z.params.max_displacement_m * scale).clamp(0.001, 0.030);
            z.params.effective_mass_kg =
                (z.params.effective_mass_kg * body.mass_kg / 64.).clamp(0.1, 5.);
        }
        let p = Self {
            schema_version: ANATOMY_SCHEMA_VERSION,
            id,
            body,
            rest_joints_m: j,
            segments,
            zones,
            couplings: Vec::new(),
        };
        p.validate()?;
        Ok(p)
    }
    pub(crate) fn scaled(body: BodyProfile) -> Result<Self, AnatomyError> {
        body.validate().map_err(|e| error(e.to_string()))?;
        if (body.height_m - 1.68).abs() < 1e-12 && (body.mass_kg - 64.).abs() < 1e-12 {
            return Ok(Self::reference());
        }
        let mut j = Self::reference().rest_joints_m;
        for p in &mut j {
            *p = mul(*p, body.scale());
        }
        let width = body.width().clamp(0.90, 1.15);
        for i in [5, 9, 13, 17] {
            let shift = j[i][0] * (width - 1.);
            for p in &mut j[i..i + 4] {
                p[0] += shift;
            }
        }
        Self::from_joints("scaled-adult-v1".to_owned(), body, j)
    }
    pub fn segment(&self, i: usize) -> Option<&SegmentDescriptor> {
        self.segments.get(i)
    }
    pub fn zone(&self, z: TissueZone) -> &ZoneDescriptor {
        &self.zones[z as usize]
    }
}

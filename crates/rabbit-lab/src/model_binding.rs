//! Canonical import boundary for model-specific solver configuration.
//! Only landmarks, dimensions and an explicit mass assumption cross into body.
//! Mesh positions/UV/indices never enter the anatomy solver or its hot path.
use rabbit_body::{AnatomyProfile, BodyEquipment, BodyProfile, BodyRig, Detail};
use rabbit_render::RenderResult;
use serde_json::Value;
use std::path::Path;

/// The body component owns canonical segment semantics; skinning packet indices
/// are explicitly derived from that public schema, not a second hand-written order.
pub const SEGMENT_PAIRS: [[usize; 2]; 16] = {
    let mut out = [[0; 2]; 16];
    let mut i = 0;
    while i < 16 {
        let (a, b) = rabbit_body::SEGMENT_PAIRS[i];
        out[i] = [a as usize, b as usize];
        i += 1;
    }
    out
};
pub const LOCAL_LOCAL_ASSET_HASH: &str =
    "0000000000000000000000000000000000000000000000000000000000000000";

// New local character is pinned independently. The final hash is filled from
// the verified owner-provided export, never inherited from LocalAsset.
pub const LOCAL_LOCAL_SAMPLE_HASH: &str =
    "0000000000000000000000000000000000000000000000000000000000000000";
pub const LOCAL_LOCAL_SAMPLE_ID: &str = "local_sample-v1-local";
#[derive(Clone, Debug)]
pub struct ModelBinding {
    id: String,
    raw_joints_m: [[f32; 3]; 21],
    canonical_joints_m: [[f32; 3]; 21],
    body: BodyProfile,
    floor_y_m: f32,
}
impl ModelBinding {
    /// Importer supplies ordered, named canonical landmarks in SI coordinates,
    /// original model ground plane, explicit physical mass assumption, and stature.
    /// Source segment pairs must match the stable renderer skin weight convention.
    pub fn from_canonical(
        id: impl Into<String>,
        joints_m: [[f32; 3]; 21],
        pairs: [[usize; 2]; 16],
        height_m: f64,
        mass_kg: f64,
        floor_y_m: f32,
    ) -> RenderResult<Self> {
        let id = id.into();
        if id.is_empty()
            || id.len() > 128
            || !id
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.'))
        {
            return Err("invalid model binding id".into());
        }
        let body = BodyProfile { height_m, mass_kg }.validate()?;
        if pairs != SEGMENT_PAIRS
            || !floor_y_m.is_finite()
            || joints_m.iter().flatten().any(|v| !v.is_finite())
        {
            return Err("invalid canonical source binding".into());
        }
        let center_x = joints_m[0][0];
        let center_z = joints_m[0][2];
        let canonical_joints_m =
            joints_m.map(|[x, y, z]| [x - center_x, y - floor_y_m, z - center_z]);
        let out = Self {
            id,
            raw_joints_m: joints_m,
            canonical_joints_m,
            body,
            floor_y_m,
        };
        // Explicit validation at import, not an implicit fallback to a default body.
        out.anatomy_profile()?;
        Ok(out)
    }
    /// Future importer boundary: model ID, named canonical source landmarks,
    /// explicit units/axes/stature/mass. Array ordering in the input is irrelevant.
    pub fn from_named_descriptor(desc: &Value) -> RenderResult<Self> {
        let obj = desc
            .as_object()
            .ok_or("model descriptor must be an object")?;
        const KEYS: [&str; 8] = [
            "schema_version",
            "id",
            "units",
            "coordinate_system",
            "height_m",
            "mass_kg_assumed",
            "floor_y_m",
            "source_joints_m",
        ];
        if obj.len() != KEYS.len()
            || !obj.keys().all(|k| KEYS.contains(&k.as_str()))
            || desc["schema_version"].as_u64()
                != Some(u64::from(rabbit_body::ANATOMY_SCHEMA_VERSION))
            || desc["units"] != rabbit_body::ANATOMY_UNITS
            || desc["coordinate_system"] != rabbit_body::ANATOMY_COORDINATES
        {
            return Err("unsupported model descriptor schema/units/axes".into());
        }
        let joints = desc["source_joints_m"]
            .as_object()
            .filter(|j| j.len() == 21)
            .ok_or("21 named source joints required")?;
        let ordered = Value::Array(
            rabbit_body::JOINTS
                .iter()
                .map(|j| {
                    joints
                        .get(&format!("{j:?}"))
                        .cloned()
                        .unwrap_or(Value::Null)
                })
                .collect(),
        );
        let points = read_json_joints(&ordered)?;
        Self::from_canonical(
            desc["id"].as_str().ok_or("model ID")?,
            points,
            SEGMENT_PAIRS,
            desc["height_m"].as_f64().ok_or("height_m")?,
            desc["mass_kg_assumed"].as_f64().ok_or("mass_kg_assumed")?,
            desc["floor_y_m"].as_f64().ok_or("floor_y_m")? as f32,
        )
    }
    pub fn descriptor(&self) -> Value {
        let joints = rabbit_body::JOINTS
            .iter()
            .zip(&self.raw_joints_m)
            .map(|(j, p)| (format!("{j:?}"), serde_json::json!(p)))
            .collect::<serde_json::Map<String, Value>>();
        serde_json::json!({"schema_version":rabbit_body::ANATOMY_SCHEMA_VERSION,"id":self.id,
            "units":rabbit_body::ANATOMY_UNITS,"coordinate_system":rabbit_body::ANATOMY_COORDINATES,
            "height_m":self.body.height_m,"mass_kg_assumed":self.body.mass_kg,
            "floor_y_m":self.floor_y_m,"source_joints_m":joints})
    }
    pub fn anatomy_profile(&self) -> RenderResult<AnatomyProfile> {
        Ok(AnatomyProfile::from_canonical_joints(
            self.id.clone(),
            self.body,
            self.canonical_joints_m,
        )?)
    }
    pub fn rig(&self, detail: Detail, equipment: BodyEquipment) -> RenderResult<BodyRig> {
        let mut r = BodyRig::with_anatomy(detail, self.anatomy_profile()?)?;
        r.set_equipment(equipment);
        Ok(r)
    }
    pub fn id(&self) -> &str {
        &self.id
    }
    pub fn source_joints_m(&self) -> &[[f32; 3]; 21] {
        &self.raw_joints_m
    }
    pub fn canonical_joints_m(&self) -> &[[f32; 3]; 21] {
        &self.canonical_joints_m
    }
    pub fn body(&self) -> BodyProfile {
        self.body
    }
    pub fn floor_y_m(&self) -> f32 {
        self.floor_y_m
    }
}

fn read_u32(b: &[u8], i: usize) -> RenderResult<u32> {
    Ok(u32::from_le_bytes(
        b.get(i..i + 4)
            .ok_or("truncated source binding")?
            .try_into()?,
    ))
}
fn read_f32(b: &[u8], i: usize) -> RenderResult<f32> {
    Ok(f32::from_bits(read_u32(b, i)?))
}
fn rest_from_cc0(bytes: &[u8]) -> RenderResult<[[f32; 3]; 21]> {
    if bytes.get(..8) != Some(b"RABHUM01") || read_u32(bytes, 16)? != 16 {
        return Err("invalid CC0 binding header".into());
    }
    let mut joints = [None; 21];
    for (i, pair) in SEGMENT_PAIRS.iter().enumerate() {
        let offset = 20 + 32 * i;
        let a = read_u32(bytes, offset)? as usize;
        let b = read_u32(bytes, offset + 4)? as usize;
        if [a, b] != *pair {
            return Err("CC0 segment order mismatch".into());
        }
        for (k, j) in [a, b].into_iter().enumerate() {
            let o = offset + 8 + 12 * k;
            let xyz = [
                read_f32(bytes, o)?,
                read_f32(bytes, o + 4)?,
                read_f32(bytes, o + 8)?,
            ];
            if xyz.iter().any(|v| !v.is_finite()) || joints[j].is_some_and(|prior| prior != xyz) {
                return Err("CC0 rest landmark mismatch".into());
            }
            joints[j] = Some(xyz);
        }
    }
    joints
        .into_iter()
        .map(|j| j.ok_or("missing canonical joint".into()))
        .collect::<RenderResult<Vec<_>>>()?
        .try_into()
        .map_err(|_| "invalid CC0 joint count".into())
}
pub fn cc0_model() -> RenderResult<ModelBinding> {
    let close = rest_from_cc0(include_bytes!("../../../assets/human/close.mesh"))?;
    let far = rest_from_cc0(include_bytes!("../../../assets/human/far.mesh"))?;
    if close != far {
        return Err("CC0 LOD rest bindings differ".into());
    }
    // Authored stature; 64 kg is an engineering assumption, not measured mass.
    ModelBinding::from_canonical(
        "cc0-neutral-envelope-v1",
        close,
        SEGMENT_PAIRS,
        1.68,
        64.,
        0.,
    )
}

fn safe_filename(name: &str) -> RenderResult<&str> {
    if name.is_empty() || name.contains('/') || name.contains('\\') || name.contains("..") {
        Err("invalid local model packet filename".into())
    } else {
        Ok(name)
    }
}
fn read_json_joints(v: &Value) -> RenderResult<[[f32; 3]; 21]> {
    let a = v
        .as_array()
        .filter(|x| x.len() == 21)
        .ok_or("21 source joint positions required")?;
    let mut out = [[0.; 3]; 21];
    for (i, j) in a.iter().enumerate() {
        let xyz = j
            .as_array()
            .filter(|x| x.len() == 3)
            .ok_or("3D source landmark required")?;
        for (k, n) in xyz.iter().enumerate() {
            out[i][k] = n
                .as_f64()
                .filter(|f| f.is_finite())
                .ok_or("nonfinite source landmark")? as f32;
            if !out[i][k].is_finite() {
                return Err("source landmark out of f32 range".into());
            }
        }
    }
    Ok(out)
}
pub(crate) fn validate_local_manifest(meta: &Value) -> RenderResult<[[f32; 3]; 21]> {
    validate_manifest_hash(meta, LOCAL_LOCAL_ASSET_HASH)
}
fn validate_manifest_hash(meta: &Value, expected: &str) -> RenderResult<[[f32; 3]; 21]> {
    if expected == "0".repeat(64) {
        return Err("Private-asset adapter disabled in this public-source candidate".into());
    }
    if expected.len() != 64 || meta["source_sha256"] != expected {
        return Err("local manifest source identity mismatch".into());
    }
    let pairs = meta["pairs"]
        .as_array()
        .filter(|x| x.len() == 16)
        .ok_or("16 mapped segments required")?;
    for (expected, raw) in SEGMENT_PAIRS.iter().zip(pairs) {
        let p = raw
            .as_array()
            .filter(|x| x.len() == 2)
            .ok_or("canonical pair required")?;
        if p[0].as_u64() != Some(expected[0] as u64) || p[1].as_u64() != Some(expected[1] as u64) {
            return Err("local source segment order mismatch".into());
        }
    }
    read_json_joints(&meta["source_joints"])
}
pub fn local_asset_model() -> RenderResult<ModelBinding> {
    let base =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../artifacts/disabled-local-asset-local");
    let meta: Value =
        serde_json::from_slice(&std::fs::read(base.join("manifest.json")).map_err(|_| {
            "Local LocalAsset packets missing; run python scripts/prepare-local-local_asset.py first"
        })?)?;
    let joints = validate_local_manifest(&meta)?;
    // Existing safely filtered body packet contains visible head/feet, enough for
    // global floor and stature. No hidden geometry or maps read. One-time importer
    // metadata calculation, never part of a simulation, and no mesh arrays retained.
    let part = &meta["parts"][0];
    if part["skin"] != true {
        return Err("missing original visible body packet".into());
    }
    let path = base.join(safe_filename(
        part["mesh_file"].as_str().ok_or("mesh file")?,
    )?);
    let bytes = std::fs::read(path)?;
    let n = read_u32(&bytes, 0)? as usize;
    let k = read_u32(&bytes, 4)? as usize;
    if !(3..=1_000_000).contains(&n) || k > 3_000_000 || bytes.len() != 8 + 64 * n + 4 * k {
        return Err("invalid visible-body packet dimensions".into());
    }
    let mut floor = f32::INFINITY;
    let mut top = f32::NEG_INFINITY;
    for i in 0..n {
        let y = read_f32(&bytes, 8 + 64 * i + 4)?;
        if !y.is_finite() {
            return Err("nonfinite stature sample".into());
        }
        floor = floor.min(y);
        top = top.max(y);
    }
    ModelBinding::from_canonical(
        "local_asset-01-local-v1",
        joints,
        SEGMENT_PAIRS,
        f64::from(top - floor),
        64.,
        floor,
    )
}

pub(crate) fn validate_local_sample_manifest(meta: &Value) -> RenderResult<[[f32; 3]; 21]> {
    if meta["asset_id"] != LOCAL_LOCAL_SAMPLE_ID
        || meta["neutral_derivative"].as_bool().unwrap_or(false)
    {
        return Err("wrong local LocalSample manifest kind".into());
    }
    validate_manifest_hash(meta, LOCAL_LOCAL_SAMPLE_HASH)
}
pub fn local_sample_model() -> RenderResult<ModelBinding> {
    let base =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../artifacts/disabled-local-sample-local");
    let meta: Value =
        serde_json::from_slice(&std::fs::read(base.join("manifest.json")).map_err(|_| {
            "Local LocalSample packet missing; prepare verified export before loading"
        })?)?;
    let joints = validate_local_sample_manifest(&meta)?;
    let height = meta["height_m"]
        .as_f64()
        .filter(|x| x.is_finite())
        .ok_or("missing LocalSample height")?;
    let floor = meta["floor_y_m"]
        .as_f64()
        .filter(|x| x.is_finite())
        .ok_or("missing LocalSample floor")? as f32;
    ModelBinding::from_canonical(
        LOCAL_LOCAL_SAMPLE_ID,
        joints,
        SEGMENT_PAIRS,
        height,
        64.,
        floor,
    )
}
pub fn local_sample_ready() -> bool {
    let r = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    r.join("assets/disabled-local-import/optional-model-v1.glb")
        .is_file()
        && std::fs::read(r.join("artifacts/disabled-local-sample-local/manifest.json"))
            .ok()
            .and_then(|b| serde_json::from_slice::<Value>(&b).ok())
            .is_some_and(|v| validate_local_sample_manifest(&v).is_ok())
}

/// Explicit, local-only CLI inspection of validated model profile metadata.
pub fn cli(mut args: impl Iterator<Item = String>) -> RenderResult<()> {
    let include_local = match args.next() {
        None => false,
        Some(a) if a == "--include-local" => true,
        _ => return Err("model-profiles [--include-local]".into()),
    };
    if args.next().is_some() {
        return Err("model-profiles [--include-local]".into());
    }
    let mut models = vec![cc0_model()?];
    if include_local {
        models.push(local_asset_model()?);
        if local_sample_ready() {
            models.push(local_sample_model()?);
        }
    }
    let mut profiles = Vec::new();
    for m in models {
        let anatomy: Value = serde_json::from_str(&m.anatomy_profile()?.to_json()?)?;
        profiles.push(serde_json::json!({"binding":m.descriptor(),"solver_profile":anatomy}));
    }
    println!(
        "{}",
        serde_json::to_string_pretty(&serde_json::json!({"profiles":profiles}))?
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn embedded_cc0_binding_is_valid_and_lod_invariant() {
        let m = cc0_model().unwrap();
        let p = m.anatomy_profile().unwrap();
        assert_eq!(p.id, m.id());
        let r = m.rig(Detail::Far, BodyEquipment::Baseline).unwrap();
        assert_eq!(r.anatomy().id, m.id());
        assert_eq!(p.segments.len(), 16);
    }
    #[test]
    fn named_import_descriptor_round_trip_and_unit_guard() {
        let src = cc0_model().unwrap();
        let mut d = src.descriptor();
        let rebuilt = ModelBinding::from_named_descriptor(&d).unwrap();
        assert_eq!(rebuilt.source_joints_m(), src.source_joints_m());
        assert_eq!(rebuilt.anatomy_profile().unwrap().id, src.id());
        d["units"] = serde_json::json!("centimeters");
        assert!(ModelBinding::from_named_descriptor(&d).is_err());
    }
    #[test]
    fn importer_rejects_bad_pair_and_nonfinite_landmark() {
        let src = cc0_model().unwrap();
        let mut bad = SEGMENT_PAIRS;
        bad[0] = [0, 2];
        assert!(
            ModelBinding::from_canonical("bad", *src.source_joints_m(), bad, 1.68, 64., 0.)
                .is_err()
        );
        let mut j = *src.source_joints_m();
        j[3][0] = f32::NAN;
        assert!(ModelBinding::from_canonical("bad", j, SEGMENT_PAIRS, 1.68, 64., 0.).is_err())
    }
}

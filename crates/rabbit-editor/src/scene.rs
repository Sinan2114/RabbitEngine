//! Editor-local scene adapter: no duplication of simulation or GPU implementation.
use rabbit_body::{BodyEquipment, BodyMotion, BodyRig, Detail};
use rabbit_lab::{
    anatomy::AnatomyLab,
    full::{FullLab, FullParams},
    local_asset_full::{self, LocalLocalAsset},
};
use rabbit_render::{Camera, OffscreenRenderer, RenderOptions, RenderResult};
use serde_json::{json, Value};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Asset {
    Cc0,
    LocalSample,
    LegacyModel,
    LegacyModelNeutral,
    Anatomy,
}
impl Asset {
    pub fn is_local_asset(self) -> bool {
        matches!(self, Self::LegacyModel | Self::LegacyModelNeutral)
    }
    /// The geometry mapper is calibrated only for the two LocalAsset bindings.
    /// Keep CLI smoke, scene commands and UI availability on one contract.
    pub fn body_shape_support(self) -> Result<(), &'static str> {
        match self {
            Self::LegacyModel | Self::LegacyModelNeutral => Ok(()),
            Self::LocalSample => {
                Err("LocalSample shape edits need separately calibrated bind-space controls")
            }
            Self::Cc0 | Self::Anatomy => {
                Err("Body shape presets require Local LocalAsset or its neutral derivative")
            }
        }
    }

    pub fn body_shape_files(self, root: &std::path::Path, detail: Detail) -> RenderResult<()> {
        self.body_shape_support()?;
        validate_local_asset(root)?;
        if self == Self::LegacyModelNeutral {
            let lod = if detail == Detail::Close {
                "close"
            } else {
                "far"
            };
            if !root
                .join(format!(
                    "artifacts/disabled-local-asset-neutral/{lod}/manifest.json"
                ))
                .is_file()
            {
                return Err("LocalAsset-aligned derivative packets missing; prepare the neutral local model first".into());
            }
        }
        Ok(())
    }

    pub fn is_local(self) -> bool {
        self.is_local_asset() || self == Self::LocalSample
    }
    pub fn label(self) -> &'static str {
        match self {
            Self::Cc0 => "CC0 Human",
            Self::LocalSample => "LocalSample v1 · local",
            Self::LegacyModel => "Local LocalAsset-01",
            Self::LegacyModelNeutral => "LocalAsset-aligned neutral proxy",
            Self::Anatomy => "Anatomical envelope (CC0)",
        }
    }
}
enum Model {
    Cc0(Box<FullLab>),
    LocalAsset(Box<LocalLocalAsset>),
    Anatomy(Box<AnatomyLab>),
}
pub(crate) struct Scene {
    model: Model,
    visual_revision: u64,
    pub p: FullParams,
    pub asset: Asset,
    pub retarget: bool,
    pub head_view: bool,
    pub bound_profile_id: String,
    bound_profile_json: String,
    floor_visible: bool,
    pub(crate) model_contact: Option<rabbit_lab::model_contact::ModelContact>,
}
impl Scene {
    pub fn new(asset: Asset, p: FullParams, retarget: bool) -> RenderResult<Self> {
        let model = match asset {
            Asset::Cc0 => Model::Cc0(Box::new(FullLab::new(p.clone())?)),
            Asset::Anatomy => {
                let mut a = AnatomyLab::new(p.width, p.height, p.detail)?;
                a.motion = p.motion;
                a.rig.set_equipment(p.equipment);
                a.rig.set_base_acceleration_m_s2(p.external_accel_m_s2)?;
                Model::Anatomy(Box::new(a))
            }
            Asset::LocalSample => {
                let mut local = LocalLocalAsset::new_local_sample(p.width, p.height, p.detail)?;
                // Experimental cloth remains user-selectable; don't impose
                // its frame cost or approximation on the ordinary launch.
                local.set_cloth_enabled(false)?;
                if let Err(e) = local.set_procedural_hair(true) {
                    eprintln!("LocalSample groom unavailable: {e}");
                    local.hair_stats = json!({"error":e.to_string()});
                }
                local.set_floor_visible(true)?;
                local.motion = p.motion;
                local.rig.set_equipment(p.equipment);
                local
                    .rig
                    .set_base_acceleration_m_s2(p.external_accel_m_s2)?;
                Model::LocalAsset(Box::new(local))
            }
            Asset::LegacyModel | Asset::LegacyModelNeutral => {
                let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
                asset.body_shape_files(&root, p.detail)?;
                let mut local = if asset == Asset::LegacyModelNeutral {
                    LocalLocalAsset::new_neutral(p.width, p.height, p.detail)?
                } else {
                    LocalLocalAsset::new(p.width, p.height, p.detail)?
                };
                local.set_floor_visible(true)?;
                local.motion = p.motion;
                local.rig.set_equipment(p.equipment);
                local
                    .rig
                    .set_base_acceleration_m_s2(p.external_accel_m_s2)?;
                Model::LocalAsset(Box::new(local))
            }
        };
        let profile = match &model {
            Model::Cc0(x) => x.rig.anatomy(),
            Model::LocalAsset(x) => x.rig.anatomy(),
            Model::Anatomy(x) => x.rig.anatomy(),
        };
        let bound_profile_id = profile.id.clone();
        let bound_profile_json = profile.to_json()?;
        let mut scene = Self {
            model,
            visual_revision: 0,
            p,
            asset,
            retarget: !asset.is_local() || retarget,
            head_view: false,
            bound_profile_id,
            bound_profile_json,
            floor_visible: asset.is_local(),
            model_contact: None,
        };
        if scene.retarget && asset != Asset::Cc0 {
            scene.tick()?;
            scene.update_visual()?;
        }
        Ok(scene)
    }
    pub(crate) fn visual_revision(&self) -> u64 {
        self.visual_revision
    }
    fn dirty(&mut self) {
        self.visual_revision = self.visual_revision.wrapping_add(1);
    }
    pub fn validate_binding(&self) -> RenderResult<()> {
        let p = self.rig().anatomy();
        if p.id != self.bound_profile_id || p.to_json()? != self.bound_profile_json {
            return Err("Retarget profile mismatch: current solver profile differs from validated model binding".into());
        }
        Ok(())
    }
    pub fn body_shape(&self) -> local_asset_full::BodyShape {
        match &self.model {
            Model::LocalAsset(x) => x.body_shape(),
            _ => Default::default(),
        }
    }
    pub fn set_body_shape(&mut self, shape: local_asset_full::BodyShape) -> RenderResult<()> {
        self.dirty();
        self.asset.body_shape_support()?;
        match &mut self.model {
            Model::LocalAsset(x) => x.set_body_shape(shape),
            _ => Err(
                "Shape presets only supported on Local LocalAsset or its neutral derivative".into(),
            ),
        }
    }
    pub fn source_pose(&mut self) {
        self.dirty();
        if let Model::LocalAsset(x) = &mut self.model {
            if let Some(contact) = &mut self.model_contact {
                contact.reset();
            }
            x.reset_source_pose();
            self.retarget = false;
        }
    }
    pub fn rig(&self) -> &BodyRig {
        match &self.model {
            Model::Cc0(x) => &x.rig,
            Model::LocalAsset(x) => &x.rig,
            Model::Anatomy(x) => &x.rig,
        }
    }
    pub fn rig_mut(&mut self) -> &mut BodyRig {
        self.dirty();
        match &mut self.model {
            Model::Cc0(x) => &mut x.rig,
            Model::LocalAsset(x) => &mut x.rig,
            Model::Anatomy(x) => &mut x.rig,
        }
    }
    pub fn renderer(&self) -> &OffscreenRenderer {
        match &self.model {
            Model::Cc0(x) => &x.renderer,
            Model::LocalAsset(x) => &x.renderer,
            Model::Anatomy(x) => &x.renderer,
        }
    }
    pub fn tick(&mut self) -> RenderResult<()> {
        self.dirty();
        if !self.retarget {
            return Ok(());
        }
        match &mut self.model {
            Model::Cc0(x) => {
                x.p = self.p.clone();
                x.tick()
            }
            Model::Anatomy(x) => {
                x.motion = self.p.motion;
                x.rig
                    .set_base_acceleration_m_s2(self.p.external_accel_m_s2)?;
                x.tick()
            }
            Model::LocalAsset(x) => {
                x.motion = self.p.motion;
                x.skin_diffusion = self.p.skin_diffusion;
                x.rig
                    .set_base_acceleration_m_s2(self.p.external_accel_m_s2)?;
                x.tick()?;
                if let Some(contact) = &mut self.model_contact {
                    contact.step(1. / 120.)?;
                }
                Ok(())
            }
        }
    }
    pub fn update_visual(&mut self) -> RenderResult<()> {
        match &mut self.model {
            Model::Cc0(x) => {
                x.p = self.p.clone();
                x.update_visual()
            }
            Model::Anatomy(x) => x.update_pose(),
            Model::LocalAsset(x) => {
                x.skin_diffusion = self.p.skin_diffusion;
                let active = self.model_contact.as_ref().is_some_and(|c| {
                    c.tool != rabbit_lab::model_contact::ContactTool::None && c.has_target()
                });
                if self.retarget {
                    x.update_pose()?;
                } else if active {
                    x.reset_source_pose();
                }
                if active {
                    self.model_contact
                        .as_mut()
                        .expect("checked contact")
                        .apply(x)?;
                }
                Ok(())
            }
        }
    }
    pub fn cloth_enabled(&self) -> bool {
        matches!(&self.model,Model::LocalAsset(x) if x.cloth_enabled())
    }
    pub fn cloth_available(&self) -> bool {
        matches!(&self.model,Model::LocalAsset(x) if x.cloth_available())
    }
    pub fn cloth_info(&self) -> Value {
        match &self.model {
            Model::LocalAsset(x) => x.cloth_info(),
            _ => json!({"enabled":false}),
        }
    }
    pub fn set_cloth_enabled(&mut self, enabled: bool) -> RenderResult<()> {
        self.dirty();
        match &mut self.model {
            Model::LocalAsset(x) => x.set_cloth_enabled(enabled),
            _ if !enabled => Ok(()),
            _ => Err("this asset has no prepared garment cloth".into()),
        }
    }
    pub fn floor_visible(&self) -> bool {
        self.floor_visible
    }
    pub fn set_floor_visible(&mut self, visible: bool) -> RenderResult<()> {
        self.dirty();
        if let Model::LocalAsset(x) = &mut self.model {
            x.set_floor_visible(visible)?;
            self.floor_visible = visible;
        } else if visible {
            return Err(
                "Ground plane is currently implemented on Local LocalAsset and its neutral derivative"
                    .into(),
            );
        }
        Ok(())
    }
    pub fn draw_camera(&self, cam: Camera, options: RenderOptions) -> RenderResult<()> {
        match &self.model {
            Model::Cc0(x) => x.draw_camera(cam, options),
            Model::LocalAsset(x) => {
                if let Some(contact) = &self.model_contact {
                    if contact.tool != rabbit_lab::model_contact::ContactTool::None
                        && contact.has_target()
                    {
                        return contact.draw(x, cam, options);
                    }
                }
                x.draw(cam, options)
            }
            Model::Anatomy(x) => x.draw(cam, options),
        }
    }
    pub fn pick_world(&self, cam: Camera, u: f32, v: f32) -> Option<[f32; 3]> {
        match &self.model {
            Model::LocalAsset(x) => rabbit_lab::model_contact::pick_world(x, cam, u, v),
            _ => None,
        }
    }
    pub fn enter_contact(
        &mut self,
        tool: rabbit_lab::model_contact::ContactTool,
    ) -> RenderResult<()> {
        use rabbit_lab::model_contact::{ContactTool, ModelContact};
        self.dirty();
        if tool != ContactTool::None && self.asset != Asset::LegacyModel {
            return Err("Mounted contact is validated on original Local LocalAsset only".into());
        }
        let Model::LocalAsset(x) = &mut self.model else {
            return Err(
                "Integrated contact tools require Local LocalAsset or neutral derivative".into(),
            );
        };
        if tool == ContactTool::None {
            if let Some(c) = &mut self.model_contact {
                c.reset();
                c.tool = tool;
            }
            if self.retarget {
                x.update_pose()?;
            } else {
                x.reset_source_pose();
            }
            return Ok(());
        }
        let c = if let Some(c) = &mut self.model_contact {
            c.reset();
            c
        } else {
            self.model_contact.insert(ModelContact::new(x)?)
        };
        c.tool = tool;
        if !c.has_target() {
            c.select_default(x)?;
        }
        Ok(())
    }
    pub fn contact_pick(&mut self, cam: Camera, u: f32, v: f32) -> RenderResult<bool> {
        self.dirty();
        if let (Model::LocalAsset(x), Some(contact)) = (&self.model, &mut self.model_contact) {
            contact.pick(x, cam, u, v)
        } else {
            Ok(false)
        }
    }
    pub fn hair_enabled(&self) -> bool {
        match &self.model {
            Model::LocalAsset(x) => x.procedural_hair,
            _ => false,
        }
    }
    pub fn hair_stats(&self) -> Option<&Value> {
        match &self.model {
            Model::LocalAsset(x) if x.procedural_hair => Some(&x.hair_stats),
            _ => None,
        }
    }
    pub fn hair_dynamics_enabled(&self) -> bool {
        matches!(&self.model,Model::LocalAsset(x) if x.hair_dynamics_enabled())
    }
    pub fn set_hair_dynamics(&mut self, enabled: bool) -> RenderResult<()> {
        self.dirty();
        match &mut self.model {
            Model::LocalAsset(x)
                if matches!(self.asset, Asset::LegacyModel | Asset::LocalSample) || !enabled =>
            {
                x.set_hair_dynamics(enabled)
            }
            _ if !enabled => Ok(()),
            _ => Err(
                "Dynamic groom only available on original local LocalAsset or LocalSample".into(),
            ),
        }
    }
    pub fn hair_motion_info(&self) -> Option<Value> {
        if self.hair_dynamics_enabled() {
            Some(self.info()["hair_dynamics"].clone())
        } else {
            None
        }
    }
    pub fn set_hair(&mut self, enabled: bool) -> RenderResult<()> {
        self.dirty();
        match &mut self.model {
            Model::LocalAsset(x) => x.set_procedural_hair(enabled),
            _ if !enabled => Ok(()),
            _ => Err("Procedural groom only supported for LocalAsset assets".into()),
        }
    }
    pub fn set_equipment(&mut self, equipment: BodyEquipment) -> RenderResult<()> {
        self.dirty();
        match &mut self.model {
            Model::Cc0(x) => x.set_equipment(equipment)?,
            Model::LocalAsset(x) => x.rig.set_equipment(equipment),
            Model::Anatomy(x) => x.rig.set_equipment(equipment),
        };
        self.p.equipment = equipment;
        Ok(())
    }
    pub fn toggle_diagnostic(&mut self) -> RenderResult<()> {
        self.dirty();
        match &mut self.model {
            Model::Cc0(x) => {
                x.toggle_diagnostic()?;
                self.p.diagnostic = x.p.diagnostic;
                Ok(())
            }
            Model::LocalAsset(_) | Model::Anatomy(_) => {
                Err("Use Tissue transfer material channel for this model".into())
            }
        }
    }
    pub fn info(&self) -> Value {
        let mut result = match &self.model {
            Model::Cc0(x) => {
                let mut v = x.info();
                v["asset"] = json!("cc0");
                v
            }
            Model::Anatomy(x) => {
                let mut v = x.info();
                v["asset"] = json!("anatomical-envelope-cc0");
                if v["render_vertices"].is_null() {
                    v["render_vertices"] = v["vertices"].clone();
                }
                v
            }
            Model::LocalAsset(x) => {
                let mut v = x.info();
                v["render_vertices"] = json!(x.vertices);
                v["asset"] = json!(if self.asset == Asset::LocalSample {
                    "local-local_sample-v1"
                } else if self.asset == Asset::LegacyModelNeutral {
                    "local_asset-aligned-neutral-proxy"
                } else {
                    "local-local_asset"
                });
                v["retarget_active"] = json!(self.retarget);
                v
            }
        };
        let p = self.rig().anatomy();
        result["profile_id"] = json!(p.id);
        result["profile_schema"] = json!(p.schema_version);
        result["expected_binding_profile_id"] = json!(self.bound_profile_id);
        result
    }
    pub fn adapter(&self) -> Value {
        let a = self.renderer().adapter();
        json!({"name":a.name,"backend":format!("{:?}",a.backend),"driver":a.driver,"driver_info":a.driver_info})
    }
    pub fn params_for_asset(asset: Asset, mut p: FullParams) -> FullParams {
        p.diagnostic = false;
        p.equipment = BodyEquipment::Baseline;
        p.external_accel_m_s2 = [0.; 3];
        p.motion = BodyMotion::Walk;
        if asset.is_local() {
            p.detail = Detail::Far;
            p.width = 960;
            p.height = 800;
        } else {
            p.detail = Detail::Close;
            p.width = 720;
            p.height = 900;
        }
        p
    }
}

fn validate_local_asset(root: &std::path::Path) -> RenderResult<()> {
    if !root
        .join("assets/disabled-local-import/optional-model-legacy.glb")
        .is_file()
    {
        return Err(
            "Local LocalAsset GLB is missing; restore your local asset and run preparation".into(),
        );
    }
    if !root
        .join("artifacts/disabled-local-asset-local/manifest.json")
        .is_file()
    {
        return Err(
            "Local LocalAsset packets missing; run python scripts/prepare-local-local_asset.py"
                .into(),
        );
    }
    Ok(())
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn missing_asset_has_explicit_error() {
        let path = std::env::temp_dir().join(format!(
            "rabbit-test-missing-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        assert!(validate_local_asset(&path)
            .unwrap_err()
            .to_string()
            .contains("GLB is missing"));
    }
    #[test]
    fn shape_support_matches_all_five_assets_without_gpu() {
        for asset in [Asset::LegacyModel, Asset::LegacyModelNeutral] {
            assert!(asset.body_shape_support().is_ok());
        }
        for asset in [Asset::LocalSample, Asset::Cc0, Asset::Anatomy] {
            assert!(asset.body_shape_support().is_err());
        }
        assert!(Asset::LocalSample
            .body_shape_support()
            .unwrap_err()
            .contains("calibrated"));
    }

    #[test]
    fn asset_defaults_choose_budget_lod() {
        let p = Scene::params_for_asset(Asset::LegacyModel, FullParams::default());
        assert_eq!(p.detail, Detail::Far);
        assert_eq!((p.width, p.height), (960, 800));
    }
}

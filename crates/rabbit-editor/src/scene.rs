//! Editor-local scene adapter: no duplication of simulation or GPU implementation.
use crate::world_walk::{Placement, SupportFrame, WalkRoute};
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
    pub(crate) walk_route: WalkRoute,
    pub(crate) model_contact: Option<rabbit_lab::model_contact::ModelContact>,
    pub(crate) stockings: Option<local_asset_full::knit::MountedKnit>,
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
            walk_route: Default::default(),
            model_contact: None,
            stockings: None,
        };
        // A same-model rebuild can carry the configured visual correction;
        // fresh asset selection explicitly clears this flag in params_for_asset.
        if scene.p.pose_correctives {
            scene.set_pose_correctives_enabled(true)?;
        }
        if scene.retarget && scene.p.motion == BodyMotion::BarbellSquat {
            scene.prepare_barbell_squat()?;
        } else if scene.retarget && asset != Asset::Cc0 {
            scene.tick()?;
            scene.update_visual()?;
        }
        Ok(scene)
    }
    pub(crate) fn visual_revision(&self) -> u64 {
        self.visual_revision
    }
    pub(crate) fn dirty(&mut self) {
        self.visual_revision = self.visual_revision.wrapping_add(1);
    }
    pub fn validate_binding(&self) -> RenderResult<()> {
        let p = self.rig().anatomy();
        if p.id != self.bound_profile_id || p.to_json()? != self.bound_profile_json {
            return Err("Retarget profile mismatch: current solver profile differs from validated model binding".into());
        }
        Ok(())
    }
    pub fn squat_support(&self) -> Result<(), &'static str> {
        match &self.model {
            Model::LocalAsset(x) if x.squat_available()=>Ok(()),
            Model::LocalAsset(_)=>Err("Barbell squat requires a verified full imported source rig for this local model."),
            Model::Cc0(x) if x.squat_available()=>Ok(()),
            Model::Cc0(_)=>Err("Barbell squat requires the canonical human binding, not this proxy."),
            Model::Anatomy(_)=>Err("Barbell squat is unavailable on the anatomical envelope (no validated bar/grip binding)."),
        }
    }
    pub fn prepare_barbell_squat(&mut self) -> RenderResult<()> {
        self.squat_support()?;
        self.dirty();
        match &mut self.model {
            Model::LocalAsset(x) => x.prepare_barbell_squat()?,
            Model::Cc0(x) => x.prepare_barbell_squat()?,
            Model::Anatomy(_) => return Err("Barbell squat unavailable on this model".into()),
        }
        self.p.motion = BodyMotion::BarbellSquat;
        self.retarget = true;
        Ok(())
    }
    pub fn squat_info(&self) -> Value {
        match &self.model {
            Model::LocalAsset(x) => x.squat_info(),
            Model::Cc0(x) => x.squat_info(),
            Model::Anatomy(_) => {
                json!({"available":false,"active":false,"bar_visible":false,"source_joint_count":0})
            }
        }
    }
    pub fn squat_rig_joints(&self) -> Option<&[local_asset_full::SourceJointPose]> {
        match &self.model {
            Model::LocalAsset(x) => x.squat_rig_joints(),
            _ => None,
        }
    }

    pub fn pose_correctives_available(&self) -> bool {
        match &self.model {
            Model::Cc0(x) => x.pose_correctives_available(),
            Model::LocalAsset(x) => x.pose_correctives_available(),
            Model::Anatomy(x) => x.pose_correctives_available(),
        }
    }
    pub fn pose_correctives_enabled(&self) -> bool {
        match &self.model {
            Model::Cc0(x) => x.pose_correctives_enabled(),
            Model::LocalAsset(x) => x.pose_correctives_enabled(),
            Model::Anatomy(x) => x.pose_correctives_enabled(),
        }
    }
    pub fn pose_correctives_info(&self) -> Value {
        match &self.model {
            Model::Cc0(x) => x.pose_correctives_info(),
            Model::LocalAsset(x) => x.pose_correctives_info(),
            Model::Anatomy(x) => x.pose_correctives_info(),
        }
    }
    pub fn set_pose_correctives_enabled(&mut self, enabled: bool) -> RenderResult<()> {
        if enabled && !self.pose_correctives_available() {
            return Err("No validated canonical elbow/knee mapping for this model".into());
        }
        if self.pose_correctives_enabled() != enabled {
            self.dirty();
            match &mut self.model {
                Model::Cc0(x) => x.set_pose_correctives_enabled(enabled)?,
                Model::LocalAsset(x) => x.set_pose_correctives_enabled(enabled)?,
                Model::Anatomy(x) => x.set_pose_correctives_enabled(enabled)?,
            }
        }
        // FullLab receives Scene.p at every tick; keep its actual opt-in in
        // the shared parameter projection, not a disconnected UI switch.
        self.p.pose_correctives = self.pose_correctives_enabled();
        Ok(())
    }
    pub fn regional_skin_detail_available(&self) -> bool {
        matches!(&self.model,Model::LocalAsset(x) if x.regional_skin_detail_available())
    }
    pub fn regional_skin_detail_enabled(&self) -> bool {
        matches!(&self.model,Model::LocalAsset(x) if x.regional_skin_detail_enabled())
    }
    pub fn set_regional_skin_detail_enabled(&mut self, enabled: bool) -> RenderResult<()> {
        if enabled && !self.regional_skin_detail_available() {
            return Err(
                "Regional skin detail requires a prepared local visible skin reference".into(),
            );
        }
        if self.regional_skin_detail_enabled() == enabled {
            return Ok(());
        }
        self.dirty();
        match &mut self.model {
            Model::LocalAsset(x) => x.set_regional_skin_detail_enabled(enabled),
            _ => Err("Regional skin detail is unavailable on this model".into()),
        }
    }

    pub fn skin_scattering_profile_available(&self) -> bool {
        matches!(&self.model,Model::LocalAsset(x) if x.skin_scattering_profile_available())
    }
    pub fn skin_scattering_profile_enabled(&self) -> bool {
        matches!(&self.model,Model::LocalAsset(x) if x.skin_scattering_profile_enabled())
    }
    pub fn set_skin_scattering_profile_enabled(&mut self, enabled: bool) -> RenderResult<()> {
        if enabled && !self.skin_scattering_profile_available() {
            return Err("No validated Body skin material profile on this binding".into());
        }
        if enabled == self.skin_scattering_profile_enabled() {
            return Ok(());
        }
        self.dirty();
        match &mut self.model {
            Model::LocalAsset(x) => x.set_skin_scattering_profile_enabled(enabled),
            _ => Err("Body skin profile unavailable".into()),
        }
    }
    pub fn directional_fabric_available(&self) -> bool {
        matches!(&self.model,Model::LocalAsset(x) if x.directional_fabric_available())
    }
    pub fn directional_fabric_strength(&self) -> f32 {
        match &self.model {
            Model::LocalAsset(x) => x.directional_fabric_strength(),
            _ => 0.,
        }
    }
    pub fn set_directional_fabric_strength(&mut self, value: f32) -> RenderResult<()> {
        if !(0. ..=1.).contains(&value) {
            return Err("Textile directionality must be finite and in 0..1".into());
        }
        if value > 0. && !self.directional_fabric_available() {
            return Err("No verified directional clothing UV material on this binding".into());
        }
        if value == self.directional_fabric_strength() {
            return Ok(());
        }
        self.dirty();
        match &mut self.model {
            Model::LocalAsset(x) => x.set_directional_fabric_strength(value),
            _ => Err("Directional fabric unavailable".into()),
        }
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
    pub fn actor(&self) -> Option<&LocalLocalAsset> {
        match &self.model {
            Model::LocalAsset(x) => Some(x),
            _ => None,
        }
    }
    pub fn edit_joint(&mut self, id: usize, angles: [f32; 3], curl: [f32; 2]) -> RenderResult<()> {
        let Model::LocalAsset(x) = &mut self.model else {
            return Err("no source actor".into());
        };
        x.edit_source_joint(id, angles, curl)?;
        self.retarget = true;
        self.dirty();
        Ok(())
    }
    pub fn reset_joints(&mut self) -> RenderResult<()> {
        if let Model::LocalAsset(x) = &mut self.model {
            x.clear_source_edits()?;
        }
        self.dirty();
        Ok(())
    }
    pub fn mounted_fabric_support(&self) -> Result<(), &'static str> {
        match &self.model {
            Model::LocalAsset(x) if self.asset!=Asset::LegacyModelNeutral && x.source_joints().is_some()=>Ok(()),
            Model::LocalAsset(_)=>Err("Mounted knit requires an original verified local source rig and visible calf surface."),
            _=>Err("Mounted knit is unavailable on the canonical fallback or anatomy envelope."),
        }
    }
    pub fn step_mounted_fabric(&mut self) -> RenderResult<()> {
        let Some(k) = &mut self.stockings else {
            return Err("No mounted fabric in this scene".into());
        };
        k.step(1. / 120., true)?;
        self.dirty();
        Ok(())
    }
    pub fn enable_stockings(&mut self, enabled: bool) -> RenderResult<()> {
        if enabled {
            self.mounted_fabric_support()?;
        }

        let Model::LocalAsset(x) = &mut self.model else {
            return Err("no source actor".into());
        };
        if enabled && self.stockings.is_none() {
            self.stockings = Some(local_asset_full::knit::MountedKnit::new(x)?);
        }
        if !enabled {
            self.stockings = None;
        }
        self.dirty();
        Ok(())
    }
    pub fn source_pose(&mut self) {
        self.dirty();
        if let Model::LocalAsset(x) = &mut self.model {
            if let Some(contact) = &mut self.model_contact {
                contact.reset();
            }
            x.reset_source_pose();
            if let Some(k) = &mut self.stockings {
                k.reset();
            }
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
    pub fn set_walk_route(&mut self, enabled: bool) -> RenderResult<()> {
        if enabled && !self.asset.is_local() {
            return Err(
                "World walking requires a local character with scene placement support".into(),
            );
        }
        self.walk_route.set_enabled(enabled);
        Ok(())
    }
    pub fn placement(&self) -> Placement {
        self.walk_route.placement()
    }
    pub fn set_render_placement(&mut self, p: Placement) -> RenderResult<()> {
        let q = rabbit_render::ScenePlacement::new(
            [p.translation_m[0], p.translation_m[2]],
            p.yaw_rad,
        )?;
        if let Model::LocalAsset(x) = &mut self.model {
            if x.scene_placement() != q {
                x.set_scene_placement(q);
                self.dirty();
            }
        } else if q != rabbit_render::ScenePlacement::default() {
            return Err("Scene placement unsupported on this binding".into());
        }
        Ok(())
    }
    pub fn retain_world_route(&mut self, previous: &WalkRoute) -> RenderResult<()> {
        if self.asset.is_local() {
            self.walk_route = previous.clone();
            self.walk_route.rebase_ticks();
            self.set_render_placement(self.walk_route.placement())?;
        }
        Ok(())
    }
    pub fn reset_walk_position(&mut self) -> RenderResult<()> {
        self.walk_route.reset();
        self.set_render_placement(self.walk_route.placement())
    }
    pub fn advance_walk_placement(
        &mut self,
        before: SupportFrame,
    ) -> RenderResult<(Placement, Placement)> {
        let old = self.walk_route.placement();
        let after = SupportFrame::from_rig(self.rig());
        self.walk_route.advance(before, after, 1. / 120.);
        let new = self.walk_route.placement();
        if old != new {
            self.set_render_placement(new)?;
        }
        Ok((old, new))
    }
    pub fn world_point(&self, p: [f32; 3]) -> [f32; 3] {
        self.actor()
            .map_or(p, |a| a.scene_placement().world_point(p))
    }
    pub fn local_camera(&self, c: Camera) -> Camera {
        self.actor()
            .map_or(c, |a| a.scene_placement().camera_to_local(c))
    }
    pub fn resize_render(&mut self, w: u32, h: u32) -> RenderResult<bool> {
        let changed = match &mut self.model {
            Model::Cc0(x) => x.renderer.resize(w, h)?,
            Model::LocalAsset(x) => x.renderer.resize(w, h)?,
            Model::Anatomy(x) => x.renderer.resize(w, h)?,
        };
        if changed {
            self.dirty();
        }
        Ok(changed)
    }
    pub fn walk_info(&self) -> Value {
        let p = self.placement();
        let d = self.walk_route.diagnostics();
        json!({"enabled":self.walk_route.enabled(),"world_translation_m":p.translation_m,"world_yaw_rad":p.yaw_rad,
            "completed_walk_ticks":d.ticks,"grounded_ticks":d.grounded_ticks,"support_count":d.stable_support_count,
            "speed_m_s":d.speed_m_s,"distance_m":d.distance_m,"support_proxy_slip_max_m":d.support_slip_max_m,
            "dual_support_proxy_rms_m":d.dual_support_rms_m,"rejected_steps":d.rejected_steps,
            "world_pelvis_m":self.world_point(self.rig().joints()[0]),
            "model":"Source-local motion + real XZ/yaw world placement from planted foot proxies; not full dynamics or collision avoidance"})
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
                if let Some(k) = &mut self.stockings {
                    k.step(1. / 120., true)?;
                }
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
                // Visual mode changes are real even when no fixed tick was
                // due: hide the squat prop when the user leaves that motion.
                x.motion = self.p.motion;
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
                if let Some(k) = &mut self.stockings {
                    k.follow(x)?;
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
                if let Some(contact) = self.model_contact.as_ref().filter(|c| {
                    c.tool != rabbit_lab::model_contact::ContactTool::None && c.has_target()
                }) {
                    contact.draw(x, cam, options)?;
                } else {
                    x.draw(cam, options)?;
                }
                if let Some(k) = self
                    .stockings
                    .as_ref()
                    .filter(|_| options.channel == rabbit_render::MaterialChannel::Lit)
                {
                    k.draw(x)?;
                }
                Ok(())
            }
            Model::Anatomy(x) => x.draw(cam, options),
        }
    }
    pub fn pick_world(&self, cam: Camera, u: f32, v: f32) -> Option<[f32; 3]> {
        match &self.model {
            Model::LocalAsset(x) => rabbit_lab::model_contact::pick_world(
                x,
                x.scene_placement().camera_to_local(cam),
                u,
                v,
            )
            .map(|p| x.scene_placement().world_point(p)),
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
            contact.pick(x, x.scene_placement().camera_to_local(cam), u, v)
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
        self.p.pose_correctives = self.pose_correctives_enabled();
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
        result["walk_placement"] = self.walk_info();
        result["world_canonical_joints_m"] =
            json!(self.rig().joints().map(|p| self.world_point(p)));
        result["world_tissue_anchors_m"] = json!(rabbit_body::TISSUE_ZONES
            .map(|z| self.world_point(self.rig().zone_anchor(z).map(|p| p as f32))));
        result["solver_coordinate_frame"]=json!("Actor-local fixed solver frame; use explicit scene placement and world_* outputs for stage positions.");
        result["render_framebuffer"] = json!(self.renderer().dimensions());
        result
    }
    pub fn adapter(&self) -> Value {
        let a = self.renderer().adapter();
        json!({"name":a.name,"backend":format!("{:?}",a.backend),"driver":a.driver,"driver_info":a.driver_info})
    }
    pub fn params_for_asset(asset: Asset, mut p: FullParams) -> FullParams {
        p.diagnostic = false;
        p.pose_correctives = false;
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
    fn new_asset_does_not_inherit_opt_in_pose_shaping() {
        for asset in [
            Asset::Cc0,
            Asset::LegacyModel,
            Asset::LocalSample,
            Asset::LegacyModelNeutral,
            Asset::Anatomy,
        ] {
            let previous = FullParams {
                pose_correctives: true,
                ..Default::default()
            };
            assert!(!Scene::params_for_asset(asset, previous).pose_correctives);
        }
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

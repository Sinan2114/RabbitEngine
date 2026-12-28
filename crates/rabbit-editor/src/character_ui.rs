//! Non-destructive shape authoring against a validated local model binding.
//! Presets contain only small, versioned parameter records; never mesh/asset paths.
use super::{
    scene::{Asset, Scene},
    Editor,
};
use eframe::egui::{self, Color32, Stroke};
use rabbit_lab::local_asset_full::BodyShape;
use rabbit_render::RenderResult;
use serde_json::{json, Value};
use std::io::{Read, Write};
use std::path::PathBuf;

#[derive(Default)]
pub(crate) struct CharacterPanel {
    pub(crate) draft: BodyShape,
    history: Vec<BodyShape>,
    history_cursor: usize,
    binding: Option<(Asset, String)>,
    pub(crate) reference: Option<Scene>,
    pub(crate) reference_key: Option<ReferenceKey>,
    pub(crate) filename: String,
    pub(crate) message: Option<(bool, String)>,
}
impl CharacterPanel {
    const HISTORY_LIMIT: usize = 33; // one baseline + 32 committed edits
    pub(crate) fn reset_binding(&mut self, asset: Asset, profile: &str, applied: BodyShape) {
        self.binding = Some((asset, profile.to_owned()));
        self.history = vec![applied];
        self.history_cursor = 0;
        self.draft = applied;
        self.message = None;
    }

    fn ensure_binding(&mut self, asset: Asset, profile: &str, applied: BodyShape) {
        let same_binding = self
            .binding
            .as_ref()
            .is_some_and(|(a, p)| *a == asset && p == profile);
        if !same_binding || self.history.get(self.history_cursor) != Some(&applied) {
            self.reset_binding(asset, profile, applied);
        }
    }

    fn record_applied(&mut self, old: BodyShape, shape: BodyShape) {
        // Only successful scene mutations reach this method; equal values do
        // not create a command or discard a Redo branch.
        if self.history.get(self.history_cursor) != Some(&old) {
            self.history = vec![old];
            self.history_cursor = 0;
        }
        if old != shape {
            self.history.truncate(self.history_cursor + 1);
            self.history.push(shape);
            if self.history.len() > Self::HISTORY_LIMIT {
                self.history.remove(0);
            }
            self.history_cursor = self.history.len() - 1;
        }
        self.draft = shape;
    }

    fn undo_target(&self) -> Option<BodyShape> {
        self.history_cursor
            .checked_sub(1)
            .and_then(|i| self.history.get(i))
            .copied()
    }
    fn redo_target(&self) -> Option<BodyShape> {
        self.history.get(self.history_cursor + 1).copied()
    }
    fn accept_undo(&mut self, shape: BodyShape) {
        assert_eq!(self.undo_target(), Some(shape));
        self.history_cursor -= 1;
        self.draft = shape;
    }
    fn accept_redo(&mut self, shape: BodyShape) {
        assert_eq!(self.redo_target(), Some(shape));
        self.history_cursor += 1;
        self.draft = shape;
    }
}
/// Stock A/B is static geometry. Reuse identical pixels until camera or material changes.
#[derive(Clone, Copy, PartialEq)]
pub(crate) struct ReferenceKey {
    pose: super::camera_rig::CameraPose,
    floor: bool,
    channel: rabbit_render::MaterialChannel,
    studio: rabbit_render::StudioLight,
    studio_ibl: bool,
    exposure_bits: u32,
    micro_normal: bool,
    shadows: bool,
    wet: rabbit_render::WetSurface,
    placement: crate::world_walk::Placement,
    dimensions: (u32, u32),
}
impl ReferenceKey {
    pub(crate) fn new(
        pose: super::camera_rig::CameraPose,
        floor: bool,
        opt: rabbit_render::RenderOptions,
        placement: crate::world_walk::Placement,
        dimensions: (u32, u32),
    ) -> Self {
        Self {
            pose,
            floor,
            channel: opt.channel,
            studio: opt.studio,
            studio_ibl: opt.display.studio_ibl,
            exposure_bits: opt.display.exposure_ev.to_bits(),
            micro_normal: opt.micro_normal,
            shadows: opt.shadows,
            wet: opt.wet,
            placement,
            dimensions,
        }
    }
}
fn source_id(asset: Asset) -> Option<&'static str> {
    match asset {
        Asset::LegacyModel => Some("local_asset"),
        Asset::LegacyModelNeutral => Some("local_asset-neutral"),
        _ => None,
    }
}
fn validate(s: BodyShape) -> RenderResult<BodyShape> {
    if [s.waist_scale, s.hip_scale, s.chest_scale, s.glute_scale]
        .into_iter()
        .any(|v| !(0.94..=1.06).contains(&v))
    {
        return Err("Shape scales must be finite values between 0.94 and 1.06".into());
    }
    Ok(s)
}
fn encode(shape: BodyShape, asset: Asset, profile: &str) -> RenderResult<Value> {
    let s = validate(shape)?;
    Ok(
        json!({"schema":"rabbit.character-shape","version":2,"asset":source_id(asset).ok_or("Unsupported shape source")?,"bound_profile":profile,"shape":{"waist_scale":s.waist_scale,"hip_scale":s.hip_scale,"chest_scale":s.chest_scale,"glute_scale":s.glute_scale}}),
    )
}
fn decode(value: &Value, asset: Asset, profile: &str) -> RenderResult<BodyShape> {
    if value["schema"] != "rabbit.character-shape"
        || !matches!(value["version"].as_u64(), Some(1 | 2))
        || value["asset"].as_str() != source_id(asset)
        || source_id(asset).is_none()
        || value["bound_profile"].as_str() != Some(profile)
    {
        return Err(
            "Preset version, asset or profile binding does not match the current character".into(),
        );
    }
    let num = |key: &str| -> RenderResult<f32> {
        let v = value["shape"][key]
            .as_f64()
            .ok_or("Missing numeric shape parameter")?;
        if !(f64::from(0.94_f32)..=f64::from(1.06_f32)).contains(&v) {
            return Err("Out-of-range shape parameter".into());
        }
        Ok(v as f32)
    };
    validate(BodyShape {
        waist_scale: num("waist_scale")?,
        hip_scale: num("hip_scale")?,
        chest_scale: if value["version"].as_u64() == Some(1) {
            1.
        } else {
            num("chest_scale")?
        },
        glute_scale: if value["version"].as_u64() == Some(1) {
            1.
        } else {
            num("glute_scale")?
        },
    })
}
fn preset_path(name: &str) -> RenderResult<PathBuf> {
    let name = name.trim();
    if name.is_empty()
        || name.len() > 48
        || !name
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || c == b'-' || c == b'_')
    {
        return Err("Use 1–48 letters, digits, hyphens or underscores for a preset name".into());
    }
    Ok(PathBuf::from("artifacts/editor/characters").join(format!("{name}.json")))
}
fn save(name: &str, data: &Value) -> RenderResult<PathBuf> {
    let p = preset_path(name)?;
    std::fs::create_dir_all(p.parent().ok_or("No preset directory")?)?;
    let mut f = std::fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&p)?;
    f.write_all(serde_json::to_string_pretty(data)?.as_bytes())?;
    Ok(p)
}
fn load(name: &str) -> RenderResult<Value> {
    let p = preset_path(name)?;
    let mut f = std::fs::File::open(p)?.take(16385);
    let mut bytes = Vec::new();
    f.read_to_end(&mut bytes)?;
    if bytes.len() > 16384 {
        return Err("Preset exceeds 16 KiB".into());
    }
    Ok(serde_json::from_slice(&bytes)?)
}
impl Editor {
    pub(crate) fn open_body(&mut self) {
        if self.scene.asset.body_shape_support().is_ok() {
            self.body_editor.ensure_binding(
                self.scene.asset,
                &self.scene.bound_profile_id,
                self.scene.body_shape(),
            );
        }
        self.panels.inspector = true;
        self.panels.inspector_tab = 4;
        if self.panels.debug_tab == 3 {
            self.panels.debug = false;
            self.panels.debug_tab = 0;
        }
    }
    pub(crate) fn clear_body_reference(&mut self) {
        if self.body_editor.reference.take().is_some() {
            self.body_editor.reference_key = None;
            self.compare = false;
            self.compare_texture = None;
        }
    }
    pub(crate) fn body_reference(&mut self) {
        if self.body_editor.reference.is_some() {
            self.clear_body_reference();
            return;
        }
        if self.scene.asset.body_shape_support().is_err() {
            return;
        }
        self.cancel_lab();
        if self.contact_tool() != rabbit_lab::model_contact::ContactTool::None {
            if let Err(e) = self
                .scene
                .enter_contact(rabbit_lab::model_contact::ContactTool::None)
            {
                self.body_message(true, e.to_string());
                return;
            }
        }
        self.scene.source_pose();
        self.set_playback_running(false);
        self.discard_clock_carry();
        let mut p = self.scene.p.clone();
        p.motion = rabbit_body::BodyMotion::Stand;
        let result = Scene::new(self.scene.asset, p, false).and_then(|mut s| {
            s.set_hair(self.scene.hair_enabled())?;
            s.set_pose_correctives_enabled(self.scene.pose_correctives_enabled())?;
            s.set_regional_skin_detail_enabled(self.scene.regional_skin_detail_enabled())?;
            s.set_skin_scattering_profile_enabled(self.scene.skin_scattering_profile_enabled())?;
            s.set_directional_fabric_strength(self.scene.directional_fabric_strength())?;
            s.head_view = self.scene.head_view;
            Ok(s)
        });
        match result {
            Ok(s) => {
                self.body_editor.reference = Some(s);
                self.body_editor.reference_key = None;
                self.compare = true;
                self.render_options.channel = rabbit_render::MaterialChannel::Lit;
                self.compare_channel = rabbit_render::MaterialChannel::Lit;
                self.body_editor.message = None;
            }
            Err(e) => self.body_message(true, e.to_string()),
        }
    }
    fn body_message(&mut self, error: bool, text: String) {
        self.body_editor.message = Some((error, text.clone()));
        self.log(error, text);
    }
    fn apply_body_to_scene(&mut self, shape: BodyShape) -> RenderResult<()> {
        self.scene.asset.body_shape_support()?;
        if self.lab.active() {
            return Err("Finish or cancel the physics experiment before editing shape".into());
        }
        let shape = validate(shape)?;
        let old = self.scene.body_shape();
        if shape == old {
            return Ok(());
        }
        if self.contact_tool() != rabbit_lab::model_contact::ContactTool::None {
            self.scene
                .enter_contact(rabbit_lab::model_contact::ContactTool::None)?;
        }
        self.scene.set_body_shape(shape)?;
        self.log(
            false,
            format!(
                "Applied visual shape: waist {:.3}, hip {:.3}",
                shape.waist_scale, shape.hip_scale
            ),
        );
        Ok(())
    }
    pub(crate) fn apply_body(&mut self, shape: BodyShape) -> RenderResult<()> {
        let old = self.scene.body_shape();
        self.apply_body_to_scene(shape)?;
        self.body_editor.record_applied(old, shape);
        Ok(())
    }

    fn undo_body(&mut self) -> RenderResult<()> {
        let shape = self
            .body_editor
            .undo_target()
            .ok_or("No previous applied shape")?;
        self.apply_body_to_scene(shape)?;
        self.body_editor.accept_undo(shape);
        Ok(())
    }

    fn redo_body(&mut self) -> RenderResult<()> {
        let shape = self
            .body_editor
            .redo_target()
            .ok_or("No later applied shape")?;
        self.apply_body_to_scene(shape)?;
        self.body_editor.accept_redo(shape);
        Ok(())
    }

    pub(super) fn body_inspector(&mut self, ui: &mut egui::Ui) {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let choices = [
            (
                Asset::LegacyModel,
                "Local LocalAsset",
                "body:open-local_asset",
            ),
            (
                Asset::LegacyModelNeutral,
                "Neutral proxy",
                "body:open-neutral",
            ),
        ];
        if let Err(reason) = self.scene.asset.body_shape_support() {
            ui.strong("Shape editing unavailable");
            ui.label(reason);
            ui.small("Your current model stays open. Choose a prepared compatible model only if you want to edit proportions.");
            ui.separator();
            ui.strong("Compatible models");
            for (asset, label, key) in choices {
                let ready = asset.body_shape_files(&root, rabbit_body::Detail::Far);
                let mut response = crate::ux_smoke::tag(
                    ui.add_enabled(ready.is_ok(), egui::Button::new(format!("Open {label}"))),
                    key,
                );
                if let Err(e) = ready {
                    response = response.on_disabled_hover_text(e.to_string());
                    ui.small(e.to_string());
                }
                if response.clicked() {
                    self.switch_asset(asset);
                    return;
                }
            }
            ui.add_space(6.);
            if crate::ux_smoke::tag(ui.button("Back to Scene"), "body:back").clicked() {
                self.open_scene_page();
            }
            if let Some(error) = &self.asset_error {
                ui.colored_label(Color32::LIGHT_RED, error);
            }
            return;
        }

        ui.weak("Edit the visible shape of a bound character.");
        ui.horizontal_wrapped(|ui| {
            for (asset, label, _) in choices {
                let ready = asset.body_shape_files(&root, rabbit_body::Detail::Far);
                let response = ui
                    .add_enabled_ui(ready.is_ok(), |ui| {
                        ui.selectable_label(self.scene.asset == asset, label)
                    })
                    .inner;
                let response = if let Err(e) = ready {
                    response.on_disabled_hover_text(e.to_string())
                } else {
                    response
                };
                if response.clicked() {
                    self.switch_asset(asset);
                }
            }
        });
        self.body_editor.ensure_binding(
            self.scene.asset,
            &self.scene.bound_profile_id,
            self.scene.body_shape(),
        );
        let profile = self.scene.rig().anatomy();
        ui.horizontal_wrapped(|ui| {
            ui.label("Source");
            ui.strong(self.scene.asset.label());
        });
        egui::Grid::new("character.profile")
            .num_columns(2)
            .show(ui, |ui| {
                ui.weak("Profile height");
                ui.monospace(format!("{:.1} cm", profile.body.height_m * 100.));
                ui.end_row();
                ui.weak("Profile mass");
                ui.monospace(format!("{:.2} kg", profile.body.mass_kg));
                ui.end_row();
            });
        ui.separator();
        ui.strong("Body proportions");
        ui.add_enabled_ui(!self.lab.active(),|ui|{
            scale_control(ui,"Waist width",&mut self.body_editor.draft.waist_scale);
            scale_control(ui,"Hip width",&mut self.body_editor.draft.hip_scale);
            scale_control(ui,"Chest tissue scale",&mut self.body_editor.draft.chest_scale);
            scale_control(ui,"Gluteal tissue scale",&mut self.body_editor.draft.glute_scale);
            let current=self.scene.body_shape();
            let dirty=self.body_editor.draft!=current;
            ui.horizontal_wrapped(|ui|{
                if ui.add_enabled(dirty,egui::Button::new("Apply preview")).clicked(){
                    let result=self.apply_body(self.body_editor.draft);
                    if let Err(e)=result{self.body_message(true,e.to_string());}else{self.body_message(false,"Shape applied to scene".into());}
                }
                if ui.add_enabled(dirty,egui::Button::new("Cancel")).clicked(){self.body_editor.draft=current;}
                if ui.add_enabled(self.body_editor.undo_target().is_some(),egui::Button::new("Undo")).clicked(){
                    if let Err(e)=self.undo_body(){self.body_message(true,e.to_string());}
                }
                if ui.add_enabled(self.body_editor.redo_target().is_some(),egui::Button::new("Redo")).clicked(){
                    if let Err(e)=self.redo_body(){self.body_message(true,e.to_string());}
                }
                if ui.add_enabled(current!=BodyShape::default()||dirty,egui::Button::new("Reset")).clicked(){
                    if let Err(e)=self.apply_body(BodyShape::default()){self.body_message(true,e.to_string());}
                }
            });
            if dirty{ui.colored_label(super::workspace::WARN,"Draft not applied");}
            ui.toggle_value(&mut self.panels.body_reference_toggle,"Compare stock source")
                .on_hover_text("Same camera and static source pose, current derivative vs unchanged stock geometry.");
            if self.panels.body_reference_toggle!=self.body_editor.reference.is_some(){
                self.body_reference();self.panels.body_reference_toggle=self.body_editor.reference.is_some();
            }
        });
        ui.separator();
        egui::CollapsingHeader::new("Profile and limits").show(ui,|ui|{
            ui.label("Height, mass, limb lengths and tissue constitutive parameters remain tied to the verified original solver profile. They cannot be freely morphed here.");
            ui.label("Waist/hip width edits affect geometry only. Chest and gluteal scales adjust the corresponding effective regional tissue parameters via the bound solver. This is a reduced-order approximation, not calibrated physiology.");
            ui.label("For hands-on softness and contact testing use Tissue / Experiments / Tool Probe.");
            if ui.button("Open live zone readings").clicked(){self.panels.debug=true;self.panels.debug_tab=2;}
            ui.add_enabled(self.scene.retarget,egui::Checkbox::new(&mut self.panels.skeleton,"Show solver skeleton")).on_hover_text("Available during solver retarget; not stock bind geometry.");
            self.attachment_controls(ui);
        });
        ui.separator();
        ui.strong("Shape presets");
        ui.add(
            egui::TextEdit::singleline(&mut self.body_editor.filename)
                .hint_text("Preset filename")
                .desired_width(f32::INFINITY)
                .char_limit(48),
        );
        ui.horizontal(|ui| {
            if ui
                .button("Export applied")
                .on_hover_text(
                    "Create a new JSON preset in artifacts/editor/characters, never overwrite.",
                )
                .clicked()
            {
                let r = encode(
                    self.scene.body_shape(),
                    self.scene.asset,
                    &self.scene.bound_profile_id,
                )
                .and_then(|d| save(&self.body_editor.filename, &d));
                match r {
                    Ok(p) => self.body_message(false, format!("Saved {}", p.display())),
                    Err(e) => self.body_message(true, e.to_string()),
                }
            }
            if ui
                .button("Load draft")
                .on_hover_text("Load and validate matching model/profile. Apply preview to commit.")
                .clicked()
            {
                let r = load(&self.body_editor.filename)
                    .and_then(|v| decode(&v, self.scene.asset, &self.scene.bound_profile_id));
                match r {
                    Ok(s) => {
                        self.body_editor.draft = s;
                        self.body_message(false, "Preset loaded as draft".into());
                    }
                    Err(e) => self.body_message(true, e.to_string()),
                }
            }
        });
        if let Some((error, text)) = &self.body_editor.message {
            ui.colored_label(
                if *error {
                    Color32::LIGHT_RED
                } else {
                    super::workspace::GOOD
                },
                text,
            );
        }
        ui.weak("Safe parameter JSON only. The original source asset is never modified.");
    }
    pub(crate) fn attachment_controls(&mut self, ui: &mut egui::Ui) {
        let enabled = self.scene.rig().attachment_metrics(self.zone).is_some();
        let mut next = enabled;
        ui.add_enabled(!self.lab.active(),egui::Checkbox::new(&mut next,"Regional attachments"))
            .on_hover_text("Opt-in six directional support regions for each tissue zone. Engineering surrogate, not individual anatomical ligaments. Changing this changes live solver stiffness and extension/shear limits. Reproducible experiments construct their own baseline rig and reset this opt-in.");
        if next != enabled {
            let model = next
                .then(|| rabbit_body::TissueAttachments::for_profile(self.scene.rig().anatomy()));
            match self.scene.rig_mut().set_tissue_attachments(model) {
                Ok(()) => self.log(false, format!("Regional attachments {next}")),
                Err(e) => self.log(true, e.to_string()),
            }
        }
        if let Some(m) = self.scene.rig().attachment_metrics(self.zone) {
            ui.add_enabled(
                self.scene.retarget,
                egui::Checkbox::new(
                    &mut self.panels.attachment_overlay,
                    "Show selected zone anchors",
                ),
            );
            ui.small(format!(
                "{}% of strain limit · {:?}",
                (m.usage * 100.).round(),
                self.zone
            ));
            egui::Grid::new("attachment.strain")
                .num_columns(3)
                .show(ui, |ui| {
                    ui.weak("Axis");
                    ui.weak("Extension");
                    ui.weak("Shear");
                    ui.end_row();
                    for (i, axis) in ["+X", "-X", "+Y", "-Y", "+Z", "-Z"].into_iter().enumerate() {
                        ui.label(axis);
                        ui.monospace(format!(
                            "{:.1}/{:.0}%",
                            m.extension_strain[i] * 100.,
                            m.extension_limit[i] * 100.
                        ));
                        ui.monospace(format!(
                            "{:.1}/{:.0}%",
                            m.shear_strain[i] * 100.,
                            m.shear_limit[i] * 100.
                        ));
                        ui.end_row();
                    }
                });
            ui.weak("Current strain / configured bound. Not a medical injury threshold.");
        }
    }
    pub(crate) fn body_smoke_tick(&mut self, ctx: &egui::Context) {
        let test = BodyShape {
            waist_scale: 0.94,
            hip_scale: 1.06,
            chest_scale: 1.04,
            glute_scale: 0.97,
        };
        let c = BodyShape {
            waist_scale: 0.98,
            hip_scale: 1.02,
            ..Default::default()
        };
        let d = BodyShape {
            waist_scale: 1.02,
            hip_scale: 0.99,
            ..Default::default()
        };
        match self.frames {
            2 => {
                self.apply_body(test).expect("apply valid shape");
                assert_eq!(self.scene.body_shape(), test);
            }
            4 => {
                let v = encode(test, self.scene.asset, &self.scene.bound_profile_id)
                    .expect("encode profile");
                let name = format!(
                    "body-smoke-{}",
                    std::time::SystemTime::now()
                        .duration_since(std::time::UNIX_EPOCH)
                        .unwrap()
                        .as_millis()
                );
                save(&name, &v).expect("save new preset");
                self.body_editor.filename = name;
            }
            6 => {
                self.apply_body(BodyShape::default()).expect("reset shape");
                assert_eq!(self.scene.body_shape(), BodyShape::default());
            }
            8 => {
                let v = load(&self.body_editor.filename).expect("reload preset");
                let p = decode(&v, self.scene.asset, &self.scene.bound_profile_id)
                    .expect("validate import");
                assert_eq!(p, test);
                self.apply_body(p).expect("apply reloaded shape");
            }
            10 => {
                self.body_reference();
                assert!(self.body_editor.reference.is_some());
                self.panels.body_reference_toggle = true;
            }
            12 => self.apply_body(c).expect("second committed edit"),
            14 => {
                self.undo_body().expect("undo C");
                assert_eq!(self.scene.body_shape(), test);
            }
            16 => {
                self.undo_body().expect("undo B");
                assert_eq!(self.scene.body_shape(), BodyShape::default());
            }
            18 => {
                self.redo_body().expect("redo B");
                assert_eq!(self.scene.body_shape(), test);
            }
            20 => {
                self.apply_body(d).expect("new history branch");
                assert!(self.body_editor.redo_target().is_none());
            }
            22 => {
                self.body_editor.draft = c;
                let cursor = self.body_editor.history_cursor;
                let invalid = BodyShape {
                    waist_scale: f32::NAN,
                    ..c
                };
                assert!(self.apply_body(invalid).is_err());
                assert_eq!(self.body_editor.history_cursor, cursor);
                assert_eq!(self.scene.body_shape(), d);
                assert_eq!(self.body_editor.draft, c);
            }
            24 => self.open_scene_page(),
            26 => {
                self.open_body();
                assert_eq!(self.body_editor.draft, c);
                assert_eq!(self.scene.body_shape(), d);
            }
            28 => {
                let v = load(&self.body_editor.filename).expect("reload prior saved shape");
                let p = decode(&v, self.scene.asset, &self.scene.bound_profile_id)
                    .expect("valid preset");
                self.apply_body(p).expect("restore saved shape");
                if self.body_editor.reference.is_none() {
                    self.body_reference();
                    self.panels.body_reference_toggle = true;
                }
            }
            40 => {
                if let Some(path) = self.screenshot.take() {
                    self.capture_ui(ctx, path);
                }
            }
            70 => {
                assert_eq!(self.scene.body_shape(), test);
                assert_eq!(
                    self.body_editor.reference.as_ref().map(Scene::body_shape),
                    Some(BodyShape::default())
                );
                assert!(self.compare_texture.is_some());
                println!(
                    "body_workflows=pass shape apply save reset reload undo redo branch_reject draft_page_roundtrip stock_compare"
                );
            }
            _ => {}
        }
    }
}
fn scale_control(ui: &mut egui::Ui, title: &str, value: &mut f32) {
    let current = *value;
    ui.horizontal(|ui|{
        ui.label(title);
        ui.add(egui::Button::new("?").min_size(egui::vec2(23.,23.)).frame_when_inactive(false)).accessible_name(format!("Help: {title}")).on_hover_ui(|ui|{
            ui.set_max_width(235.);ui.strong(title);
            ui.label(if title.contains("tissue"){"Bound regional shape and effective solver parameter scale. Stock = 100%; supported range 94–106%. Local reduced-order approximation, not calibrated physiology."}else{"Scale along the local lateral axis around the selected band. Stock = 100%; supported range 94–106%. Mesh preview only."});
            let(r,_)=ui.allocate_exact_size(egui::vec2(228.,44.),egui::Sense::hover());let p=ui.painter();
            p.rect_filled(r,2.,Color32::from_rgb(25,30,34));
            let x=r.center().x;let y=r.center().y;let ref_w=72.;
            p.line_segment([egui::pos2(x-ref_w,y-9.),egui::pos2(x+ref_w,y-9.)],Stroke::new(1.5,super::workspace::MUTED));
            p.line_segment([egui::pos2(x-ref_w*current,y+9.),egui::pos2(x+ref_w*current,y+9.)],Stroke::new(2.,super::workspace::ACCENT));
            ui.small(format!("Stock 100% / draft {:.1}%",current*100.));
        });
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center),|ui|{if ui.add_enabled((current-1.).abs()>0.0001,egui::Button::new("Reset").frame(false)).clicked(){*value=1.;}});
    });
    let mut pct = *value * 100.;
    if ui
        .scope(|ui| {
            ui.spacing_mut().slider_width = (ui.available_width() - 90.).clamp(70., 170.);
            ui.add(
                egui::Slider::new(&mut pct, 94.0..=106.0)
                    .suffix("%")
                    .max_decimals(1),
            )
        })
        .inner
        .changed()
    {
        *value = pct * 0.01;
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn two_consecutive_undos_return_original_shape() {
        let a = BodyShape::default();
        let b = BodyShape {
            waist_scale: 0.96,
            ..a
        };
        let c = BodyShape {
            hip_scale: 1.04,
            ..b
        };
        let mut panel = CharacterPanel::default();
        panel.record_applied(a, b);
        panel.record_applied(b, c);
        let first = panel.undo_target().unwrap();
        assert_eq!(first, b);
        panel.accept_undo(first);
        let second = panel.undo_target().unwrap();
        assert_eq!(second, a);
        panel.accept_undo(second);
        assert!(panel.undo_target().is_none());
        assert_eq!(panel.draft, a);
        panel.accept_redo(panel.redo_target().unwrap());
        assert_eq!(panel.draft, b);
        let d = BodyShape {
            hip_scale: 0.98,
            ..b
        };
        panel.record_applied(b, d);
        assert!(panel.redo_target().is_none());
        panel.record_applied(d, d);
        assert_eq!(panel.undo_target(), Some(b));
    }

    #[test]
    fn draft_survives_page_sync_and_history_is_bounded_to_instance() {
        let a = BodyShape::default();
        let b = BodyShape {
            waist_scale: 1.04,
            ..a
        };
        let draft = BodyShape {
            hip_scale: 0.96,
            ..b
        };
        let mut panel = CharacterPanel::default();
        panel.reset_binding(Asset::LegacyModel, "p", a);
        panel.record_applied(a, b);
        panel.draft = draft;
        panel.ensure_binding(Asset::LegacyModel, "p", b);
        assert_eq!(panel.draft, draft);
        assert_eq!(panel.undo_target(), Some(a));
        let mut old = b;
        for i in 0..80 {
            let shape = if i % 2 == 0 { a } else { b };
            panel.record_applied(old, shape);
            old = shape;
        }
        assert_eq!(panel.history.len(), CharacterPanel::HISTORY_LIMIT);
        panel.reset_binding(Asset::LegacyModelNeutral, "p", a);
        assert_eq!(panel.draft, a);
        assert!(panel.undo_target().is_none());
        assert!(panel.redo_target().is_none());
    }

    #[test]
    fn v1_presets_preserve_legacy_format() {
        let a = json!({"schema":"rabbit.character-shape","version":1,"asset":"local_asset","bound_profile":"p","shape":{"waist_scale":0.95,"hip_scale":1.05}});
        let s = decode(&a, Asset::LegacyModel, "p").unwrap();
        assert_eq!(s.chest_scale, 1.);
        assert_eq!(s.glute_scale, 1.);
        assert_eq!(s.waist_scale, 0.95);
    }

    #[test]
    fn safe_profile_round_trip() {
        let s = BodyShape {
            waist_scale: 0.97,
            hip_scale: 1.04,
            chest_scale: 0.99,
            glute_scale: 1.02,
        };
        let v = encode(s, Asset::LegacyModel, "p").unwrap();
        assert_eq!(decode(&v, Asset::LegacyModel, "p").unwrap(), s);
        assert!(decode(&v, Asset::LegacyModelNeutral, "p").is_err());
        assert!(decode(&v, Asset::LegacyModel, "q").is_err());
    }
    #[test]
    fn rejects_paths_and_invalid_shape() {
        assert!(preset_path("../material").is_err());
        assert!(preset_path("anything.json").is_err());
        assert!(validate(BodyShape {
            waist_scale: f32::NAN,
            ..Default::default()
        })
        .is_err());
        let mut v = encode(BodyShape::default(), Asset::LegacyModel, "p").unwrap();
        v["shape"]["hip_scale"] = json!(2.0);
        assert!(decode(&v, Asset::LegacyModel, "p").is_err());
    }
}

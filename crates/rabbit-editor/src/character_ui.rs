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
    pub(crate) undo: Option<BodyShape>,
    pub(crate) reference: Option<Scene>,
    pub(crate) reference_key: Option<ReferenceKey>,
    pub(crate) filename: String,
    pub(crate) message: Option<(bool, String)>,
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
}
impl ReferenceKey {
    pub(crate) fn new(
        pose: super::camera_rig::CameraPose,
        floor: bool,
        opt: rabbit_render::RenderOptions,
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
        if self.panels.inspector_tab != 4 {
            self.body_editor.draft = self.scene.body_shape();
            self.body_editor.undo = None;
            self.body_editor.message = None;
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
        if !self.scene.asset.is_local_asset() {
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
        self.running = false;
        self.carry = 0.;
        let mut p = self.scene.p.clone();
        p.motion = rabbit_body::BodyMotion::Stand;
        let result = Scene::new(self.scene.asset, p, false).and_then(|mut s| {
            s.set_hair(self.scene.hair_enabled())?;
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
    pub(crate) fn apply_body(&mut self, shape: BodyShape) -> RenderResult<()> {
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
        self.body_editor.undo = Some(old);
        self.body_editor.draft = shape;
        self.log(
            false,
            format!(
                "Applied visual shape: waist {:.3}, hip {:.3}",
                shape.waist_scale, shape.hip_scale
            ),
        );
        Ok(())
    }
    pub(super) fn body_inspector(&mut self, ui: &mut egui::Ui) {
        if self.scene.asset == Asset::LocalSample {
            ui.strong("LocalSample v1 · imported character");
            ui.label("The original authored body and outfit are preserved. Proportion sliders require a separate LocalSample-specific calibration.");
            ui.small("Source pose and experimental retarget are available in the viewport. LocalAsset remains a legacy recovery asset.");
            return;
        }

        ui.weak("Edit the visible shape of a bound character.");
        ui.horizontal_wrapped(|ui| {
            if ui
                .selectable_label(self.scene.asset == Asset::LegacyModel, "Local LocalAsset")
                .clicked()
            {
                self.switch_asset(Asset::LegacyModel);
            }
            if ui
                .selectable_label(
                    self.scene.asset == Asset::LegacyModelNeutral,
                    "Neutral proxy",
                )
                .clicked()
            {
                self.switch_asset(Asset::LegacyModelNeutral);
            }
        });
        if !self.scene.asset.is_local_asset() {
            ui.separator();
            ui.label("Body shape presets require Local LocalAsset or its neutral derivative.");
            if ui.button("Open Local LocalAsset").clicked() {
                self.switch_asset(Asset::LegacyModel);
            }
            return;
        }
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
                if ui.add_enabled(self.body_editor.undo.is_some(),egui::Button::new("Undo")).clicked(){
                    if let Some(s)=self.body_editor.undo{let r=self.apply_body(s);if let Err(e)=r{self.body_message(true,e.to_string());}}
                }
                if ui.add_enabled(current!=BodyShape::default()||dirty,egui::Button::new("Reset")).clicked(){
                    let result=self.apply_body(BodyShape::default());self.body_editor.draft=BodyShape::default();if let Err(e)=result{self.body_message(true,e.to_string());}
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
                println!("body_workflows=pass shape apply save reset reload stock_compare");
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

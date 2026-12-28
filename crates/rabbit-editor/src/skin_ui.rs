//! Presentation policy for opt-in pose-dependent visual enhancements.
//! A stored switch is not evidence that a wrinkle or correction is active.
use serde_json::Value;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum FeatureState {
    Unavailable,
    Off,
    SourcePose,
    MasterOff,
    Enabled,
}
impl FeatureState {
    fn new(available: bool, enabled: bool, source_pose: bool, master_off: bool) -> Self {
        if !available {
            Self::Unavailable
        } else if !enabled {
            Self::Off
        } else if source_pose {
            Self::SourcePose
        } else if master_off {
            Self::MasterOff
        } else {
            Self::Enabled
        }
    }

    fn label(self) -> &'static str {
        match self {
            Self::Unavailable => "Unavailable",
            Self::Off => "Off",
            Self::SourcePose => "On · source pose",
            Self::MasterOff => "On · master off",
            Self::Enabled => "On",
        }
    }
}

/// Display only finite, nonnegative metrics for a valid current pose. Do not
/// misrepresent zeros from an inactive/unavailable path as a measured result.
#[derive(Clone, Copy, Debug, PartialEq)]
struct CorrectionReading {
    max_mm: f64,
    rms_mm: f64,
    affected_vertices: u64,
}
impl CorrectionReading {
    fn from_info(info: &Value) -> Option<Self> {
        if info["available"].as_bool() != Some(true)
            || info["enabled"].as_bool() != Some(true)
            || info["source_pose"].as_bool() != Some(false)
            || info["pose_valid"].as_bool() != Some(true)
        {
            return None;
        }
        let max_mm = info["max_displacement_m"].as_f64()? * 1000.;
        let rms_mm = info["rms_displacement_m"].as_f64()? * 1000.;
        if !max_mm.is_finite() || !rms_mm.is_finite() || max_mm < 0. || rms_mm < 0. {
            return None;
        }
        Some(Self {
            max_mm,
            rms_mm,
            affected_vertices: info["affected_vertices"].as_u64()?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn stored_opt_in_is_not_the_same_as_effective_output() {
        for source in [false, true] {
            for master_off in [false, true] {
                assert_eq!(
                    FeatureState::new(false, true, source, master_off),
                    FeatureState::Unavailable
                );
                assert_eq!(
                    FeatureState::new(true, false, source, master_off),
                    FeatureState::Off
                );
            }
        }
        assert_eq!(
            FeatureState::new(true, true, true, false).label(),
            "On · source pose"
        );
        assert_eq!(
            FeatureState::new(true, true, false, true).label(),
            "On · master off"
        );
        assert_eq!(
            FeatureState::new(true, true, false, false),
            FeatureState::Enabled
        );
    }

    #[test]
    fn actual_correction_metrics_require_valid_current_pose() {
        let v = json!({
            "available":true,"enabled":true,"source_pose":false,"pose_valid":true,
            "max_displacement_m":0.0025,"rms_displacement_m":0.001,"affected_vertices":42
        });
        assert_eq!(
            CorrectionReading::from_info(&v),
            Some(CorrectionReading {
                max_mm: 2.5,
                rms_mm: 1.,
                affected_vertices: 42
            })
        );
        for field in ["available", "enabled", "pose_valid"] {
            let mut bad = v.clone();
            bad[field] = json!(false);
            assert!(CorrectionReading::from_info(&bad).is_none());
        }
        let mut source = v.clone();
        source["source_pose"] = json!(true);
        assert!(CorrectionReading::from_info(&source).is_none());
        let mut missing = v.clone();
        missing["max_displacement_m"] = Value::Null;
        assert!(CorrectionReading::from_info(&missing).is_none());
        let mut bad = v.clone();
        bad["rms_displacement_m"] = json!(-1.);
        assert!(CorrectionReading::from_info(&bad).is_none());
    }
}
use crate::Editor;
use eframe::egui;
use rabbit_render::MaterialChannel;

fn feature_help(ui: &mut egui::Ui, name: &'static str, text: &'static str) {
    let key = egui::Id::unique(("skin.feature.help", name));
    let response = ui
        .add(egui::Button::new("?").frame_when_inactive(false))
        .accessible_name(format!("Help: {name}"))
        .on_hover_ui(|ui| {
            ui.set_max_width(260.);
            ui.strong(name);
            ui.label(text);
        });
    let mut open = ui.ctx().data(|d| d.get_temp::<bool>(key)).unwrap_or(false);
    if response.clicked() {
        open = !open;
    }
    if open {
        egui::Window::new(name)
            .id(key.with("window"))
            .open(&mut open)
            .default_width(282.)
            .resizable(false)
            .collapsible(false)
            .show(ui.ctx(), |ui| {
                ui.label(text);
            });
    }
    ui.ctx().data_mut(|d| d.insert_temp(key, open));
}
impl Editor {
    pub(crate) fn regional_skin_controls(&mut self, ui: &mut egui::Ui) {
        let available = self.scene.regional_skin_detail_available();
        let enabled = self.scene.regional_skin_detail_enabled();
        let state = FeatureState::new(
            available,
            enabled,
            !self.scene.retarget,
            !self.render_options.micro_normal,
        );
        egui::CollapsingHeader::new(format!("Regional skin detail · {}", state.label()))
            .id_salt("regional_skin_controls")
            .default_open(self.skin_smoke.is_some())
            .show(ui, |ui| {
                let mut selected = enabled;
                ui.horizontal(|ui| {
                    let response = ui
                        .add_enabled(available || enabled, egui::Checkbox::new(&mut selected, "Pose-driven microdetail"))
                        .on_disabled_hover_text("This model has no verified local visible skin reference.");
                    if crate::ux_smoke::tag(response, "skin:regional").changed() {
                        let r = self.scene.set_regional_skin_detail_enabled(selected);
                        self.handle(r, "Regional skin detail changed");
                    }
                    feature_help(ui, "Pose-driven microdetail",
                        "Adds region-mapped skin normal detail from the current surface deformation relative to its source reference. It changes shading, not mesh shape, physical stress, or pressure. The Micro normals switch controls both the existing and regional micro-normal layers.");
                });
                match state {
                    FeatureState::Unavailable => ui.weak("Requires a prepared Local LocalAsset or LocalSample skin reference."),
                    FeatureState::SourcePose => ui.weak("Stored preference; no pose detail in the original source pose."),
                    FeatureState::MasterOff => ui.weak("Micro normals are off. The retained regional setting is not rendered."),
                    FeatureState::Off => ui.weak("Off preserves original skin shading."),
                    FeatureState::Enabled => ui.weak("Visual normal layer only · no additional simulation."),
                };
                if available {
                    self.skin_compare_controls(ui);
                }
            });
    }
    pub(crate) fn pose_corrective_controls(&mut self, ui: &mut egui::Ui) {
        let available = self.scene.pose_correctives_available();
        let enabled = self.scene.pose_correctives_enabled();
        let state = FeatureState::new(available, enabled, !self.scene.retarget, false);
        egui::CollapsingHeader::new(format!("Pose joint correctives · {}", state.label()))
            .id_salt("pose_corrective_controls")
            .default_open(self.skin_smoke.is_some())
            .show(ui, |ui| {
                let mut selected = enabled;
                ui.horizontal(|ui| {
                    let response = ui
                        .add_enabled(available || enabled, egui::Checkbox::new(&mut selected, "Procedural joint shaping"))
                        .on_disabled_hover_text("No validated canonical elbow/knee mapping for this model.");
                    if crate::ux_smoke::tag(response, "skin:correctives").changed() {
                        let r = self.scene.set_pose_correctives_enabled(selected);
                        self.handle(r, "Pose joint correctives changed");
                    }
                    feature_help(ui, "Procedural joint shaping",
                        "Adds bounded geometric offsets to existing skinning around bent elbows and knees. It does not change rigid joints, muscle/fat dynamics, loads or tissue forces. Correction lengths below describe actual mesh offsets, not tissue strain or clinical calibration.");
                });
                match state {
                    FeatureState::Unavailable => ui.weak("Requires a supported human joint mapping."),
                    FeatureState::SourcePose => ui.weak("Stored preference; source geometry remains unchanged."),
                    FeatureState::Off => ui.weak("Off uses original skinning."),
                    _ => ui.weak("Procedural geometry · body solver unchanged."),
                };
                if self.scene.cloth_enabled() {
                    ui.weak("Changing this option restarts the experimental garment episode.");
                }
                if let Some(reading) = CorrectionReading::from_info(&self.scene.pose_correctives_info()) {
                    ui.weak("All mapped elbows and knees · current pose");
                    egui::Grid::new("pose_corrective_telemetry").num_columns(2).show(ui, |ui| {
                        ui.label("Max correction");
                        ui.monospace(format!("{:.2} mm", reading.max_mm));
                        ui.end_row();
                        ui.label("RMS correction");
                        ui.monospace(format!("{:.2} mm", reading.rms_mm));
                        ui.end_row();
                        ui.label("Affected vertices");
                        ui.monospace(reading.affected_vertices.to_string());
                        ui.end_row();
                    });
                } else if available && enabled && self.scene.retarget {
                    ui.weak("Waiting for a valid current pose.");
                }
                if available {
                    self.skin_compare_controls(ui);
                }
            });
    }
    fn skin_compare_controls(&mut self, ui: &mut egui::Ui) {
        if ui.button("Compare · Lit / normals")
            .on_hover_text("Two real channels of the same camera and current pose. Toggle the feature in a paused pose to assess on/off changes; these panes are not two different feature states.")
            .clicked()
        {
            self.clear_body_reference();
            self.panels.body_reference_toggle = false;
            self.compare = true;
            self.render_options.channel = MaterialChannel::Lit;
            self.compare_channel = MaterialChannel::WorldNormal;
        }
    }
}
use crate::profiling::RenderCounts;
use rabbit_body::{BodyMotion, Detail};
use rabbit_lab::full::FullParams;

fn smoke_ticks(asset: crate::scene::Asset) -> u32 {
    // Measured on the actual local binding by the lab regression scan.
    if asset == crate::scene::Asset::LocalSample {
        40
    } else {
        18
    }
}

/// Bounded integration probe of actual controls, actual GPU readbacks and
/// pose metrics. It never advances the solver while comparing feature states.
#[derive(Default)]
pub(crate) struct Smoke {
    baseline_hash: u64,
    detail_hash: u64,
    gated_hash: u64,
    corrective_hash: u64,
    source_hash: u64,
    macro_on_hash: u64,
    macro_scene: u64,
    ticks: u64,
    previous: RenderCounts,
}
impl Editor {
    pub(crate) fn seed_skin_smoke_pose(&mut self) -> rabbit_render::RenderResult<()> {
        self.activate_retarget();
        self.scene.p.motion = if self.scene.asset == crate::scene::Asset::LocalSample {
            BodyMotion::Walk
        } else {
            BodyMotion::Jump
        };
        self.set_playback_running(false);
        for _ in 0..smoke_ticks(self.scene.asset) {
            self.tick_scene()?;
        }
        Ok(())
    }

    pub(crate) fn skin_smoke_focus_knee(&mut self) {
        let right = self.scene.asset == crate::scene::Asset::LocalSample;
        let joints = self.scene.rig().joints();
        let knee = joints[if right { 18 } else { 14 }];
        let outward = (knee[0] - joints[0][0]).signum();
        self.camera.focus_actor(
            self.scene.world_point(knee),
            if right { "Right knee" } else { "Left knee" },
        );
        self.camera.pose.span = 0.48;
        self.camera.pose.yaw = outward.atan2(0.7);
        self.camera.pose.pitch = 0.12_f32.atan2((outward * outward + 0.49).sqrt());
    }

    pub(crate) fn prepare_skin_smoke_frame(&mut self) {
        if self.skin_smoke.is_none() {
            return;
        }
        match self.frames {
            4 => {
                self.panels.inspector_tab = 2;
                self.panels.material_tab = 0;
            }
            11 => self.render_options.micro_normal = false,
            16 => self.render_options.micro_normal = true,
            20 => self.panels.inspector_tab = 1,
            28 => self.scene.set_regional_skin_detail_enabled(true).unwrap(),
            30 => {
                self.scene.set_pose_correctives_enabled(false).unwrap();
                self.scene.set_regional_skin_detail_enabled(false).unwrap();
                self.scene.source_pose();
                self.set_playback_running(false);
                self.discard_clock_carry();
            }
            32 => {
                self.scene.set_pose_correctives_enabled(true).unwrap();
                self.scene.set_regional_skin_detail_enabled(true).unwrap();
            }
            34 => {
                let detail = if self.scene.p.detail == Detail::Close {
                    Detail::Far
                } else {
                    Detail::Close
                };
                self.reset(FullParams {
                    detail,
                    ..self.scene.p.clone()
                });
                assert_eq!(self.scene.p.detail, detail, "skin smoke LOD reload");
                assert!(
                    self.scene.pose_correctives_enabled()
                        && self.scene.regional_skin_detail_enabled(),
                    "opt-ins retained on same-model LOD"
                );
            }
            36 => {
                self.seed_skin_smoke_pose()
                    .expect("retarget after LOD reload");
                self.render_options.channel = MaterialChannel::Lit;
                self.compare = true;
                self.compare_channel = MaterialChannel::WorldNormal;
                self.skin_smoke_focus_knee();
            }
            41 => {
                self.scene.set_pose_correctives_enabled(false).unwrap();
                self.scene.set_regional_skin_detail_enabled(false).unwrap();
            }
            46 => {
                self.scene.set_pose_correctives_enabled(true).unwrap();
                self.scene.set_regional_skin_detail_enabled(true).unwrap();
            }
            _ => {}
        }
    }

    fn skin_smoke_capture_sibling(&mut self, ctx: &egui::Context, suffix: &str) {
        if let Some(path) = self.screenshot.as_ref() {
            let name = path.file_stem().and_then(|x| x.to_str()).unwrap_or("skin");
            let sibling = path.with_file_name(format!("{name}-{suffix}.png"));
            self.capture_ui(ctx, sibling);
        }
    }

    pub(crate) fn verify_skin_smoke(&mut self, ctx: &egui::Context) {
        let Some(mut smoke) = self.skin_smoke.take() else {
            return;
        };
        let f = self.frames;
        let delta = self.primary_counts.since(smoke.previous);
        let draws = if matches!(
            f,
            0 | 3 | 6 | 9 | 11 | 14 | 16 | 19 | 23 | 27 | 28 | 30 | 32 | 34 | 36 | 41 | 46
        ) {
            1
        } else {
            0
        };
        if matches!(f, 1 | 35) {
            // The first visible Tissue inspector may normalize a previously
            // untouched property or camera state. Complete this warm-up
            // before freezing the reference pixels; still require balanced
            // real draw/capture/upload counts and no simulation tick.
            assert!(delta.draws <= 1);
            assert_eq!(delta.draws, delta.captures);
            assert_eq!(delta.captures, delta.uploads);
            println!("skin_smoke_warmup_frame={f} draws={}", delta.draws);
        } else {
            assert_eq!(
                (delta.draws, delta.captures, delta.uploads),
                (draws, draws, draws),
                "skin smoke primary invalidation frame {f}"
            );
        }
        if f == 0 {
            smoke.ticks = self.completed_ticks;
        }
        if f == 36 {
            smoke.ticks += u64::from(smoke_ticks(self.scene.asset));
        }
        assert_eq!(
            self.completed_ticks, smoke.ticks,
            "skin visual option unexpectedly advanced simulation at frame {f}"
        );
        let hash = self.primary_smoke_hash;
        match f {
            0=>{
                assert!(!self.scene.pose_correctives_enabled() && !self.scene.regional_skin_detail_enabled(),
                    "both visual features default off");
                smoke.baseline_hash=hash;
            }
            1=>{ smoke.baseline_hash=hash; self.skin_smoke_capture_sibling(ctx,"initial"); }
            2=>assert!(self.scene.pose_correctives_enabled(),"real GUI joint corrective toggle on"),
            3=>{
                assert_ne!(hash,smoke.baseline_hash,"pose correctives changed no pixels at measured knee");
                smoke.corrective_hash=hash;
                let info=self.scene.pose_correctives_info();
                let reading=CorrectionReading::from_info(&info).expect("actual current pose corrective telemetry");
                assert!(reading.max_mm>0. && reading.affected_vertices>0);
                println!("skin_corrective_reading={info}");
            }
            5=>assert!(self.scene.regional_skin_detail_enabled(),"real GUI regional toggle on"),
            6=>{
                assert_ne!(hash,smoke.corrective_hash,"regional detail changed no pixels on measured corrected knee");
                smoke.detail_hash=hash;
            }
            8=>assert!(!self.scene.regional_skin_detail_enabled(),"real GUI regional toggle off"),
            9=>assert_eq!(hash,smoke.corrective_hash,"disabling detail restores correction-only pixels"),
            11=>smoke.gated_hash=hash,
            13=>assert!(self.scene.regional_skin_detail_enabled()),
            14=>assert_eq!(hash,smoke.gated_hash,"Micro normals master off must preserve correction-only pixels"),
            16=>assert_eq!(hash,smoke.detail_hash,"re-enabling master restores same detail"),
            18=>assert!(!self.scene.regional_skin_detail_enabled()),
            19=>assert_eq!(hash,smoke.corrective_hash,"regional detail restored correction-only baseline"),
            22=>assert!(!self.scene.pose_correctives_enabled(),"real GUI joint corrective toggle off"),
            23=>assert_eq!(hash,smoke.baseline_hash,"disabling both restores original pixels"),
            26=>assert!(self.scene.pose_correctives_enabled()),
            27=>assert_eq!(hash,smoke.corrective_hash,"corrective re-enable is deterministic"),
            30=>smoke.source_hash=hash,
            32=>{
                assert_eq!(hash,smoke.source_hash,"opt-ins must not alter source pose pixels");
                let info=self.scene.pose_correctives_info();
                assert_eq!(info["source_pose"],true);
                assert!(CorrectionReading::from_info(&info).is_none());
            }
            34=>assert!(self.scene.pose_correctives_enabled() && self.scene.regional_skin_detail_enabled()),
            36=>{
                assert!(self.scene.pose_correctives_enabled() && self.scene.regional_skin_detail_enabled());
                assert!(self.texture.is_some() && self.compare_texture.is_some());
                let info=self.scene.pose_correctives_info();
                let reading=CorrectionReading::from_info(&info).expect("retarget after LOD valid");
                assert!(reading.max_mm>0. && reading.affected_vertices>0);
            }
            37=>{
                smoke.macro_scene=self.scene_generation;
                smoke.macro_on_hash=hash;
                self.skin_smoke_capture_sibling(ctx,"enabled");
            }
            42=>{
                assert_eq!(self.scene_generation,smoke.macro_scene,"same macro scene");
                assert_ne!(hash,smoke.macro_on_hash,"same frozen macro pixels unchanged with both features OFF");
                self.skin_smoke_capture_sibling(ctx,"disabled");
            }
            46=>{
                assert_eq!(self.scene_generation,smoke.macro_scene,"same macro scene");
                assert_eq!(hash,smoke.macro_on_hash,"same frozen macro restore");
            }
            50 => println!("skin_workflows=pass default_off actual_ui_toggle regional_off_parity master_gate corrective_off_parity source_pose_parity same_model_lod paused_cache compare same_scene_macro_ab"),
            _=>{}
        }
        smoke.previous = self.primary_counts;
        self.skin_smoke = Some(smoke);
    }
}

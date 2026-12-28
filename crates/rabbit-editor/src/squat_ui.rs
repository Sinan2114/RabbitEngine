//! Actual barbell-squat IK presentation, separated from the solver and model
//! adapter. Never synthesize measurements from the wall clock or mesh labels.
fn phase_label(phase: f64) -> Option<&'static str> {
    if !(0. ..=1.).contains(&phase) {
        return None;
    }
    Some(if phase < 0.1 {
        "Top hold"
    } else if phase < 0.4 {
        "Lowering"
    } else if phase < 0.55 {
        "Bottom hold"
    } else if phase < 0.85 {
        "Rising"
    } else {
        "Top hold"
    })
}
fn mm(value_m: f64) -> Option<f64> {
    let value = value_m * 1000.;
    (value.is_finite() && value >= 0.).then_some(value)
}
fn mm_text(value_m: f64) -> String {
    mm(value_m).map_or_else(|| "Unavailable".into(), |v| format!("{v:.3} mm"))
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn actual_phase_label_uses_motion_contract() {
        assert_eq!(phase_label(0.0), Some("Top hold"));
        assert_eq!(phase_label(0.1), Some("Lowering"));
        assert_eq!(phase_label(0.4), Some("Bottom hold"));
        assert_eq!(phase_label(0.55), Some("Rising"));
        assert_eq!(phase_label(0.85), Some("Top hold"));
        assert_eq!(phase_label(f64::NAN), None);
        assert_eq!(phase_label(-0.2), None);
    }
    #[test]
    fn invalid_error_is_not_a_measured_zero() {
        assert_eq!(mm_text(0.00042), "0.420 mm");
        assert_eq!(mm_text(0.), "0.000 mm");
        assert_eq!(mm_text(f64::NAN), "Unavailable");
        assert_eq!(mm_text(-0.001), "Unavailable");
    }
}
use crate::{camera_rig::project, Editor};
use eframe::egui;
use rabbit_body::{BarbellSquatMetrics, BodyMotion, Joint, BARBELL_SQUAT_PERIOD_S};
use rabbit_render::{Camera, RenderResult};

fn virtual_grip(wrist: [f32; 3], hand: [f32; 3], offset_m: f64) -> Option<[f32; 3]> {
    let w = wrist.map(f64::from);
    let d: [f64; 3] = std::array::from_fn(|i| f64::from(hand[i]) - w[i]);
    let len = d.iter().map(|x| x * x).sum::<f64>().sqrt();
    if !len.is_finite()
        || len < 1e-8
        || !offset_m.is_finite()
        || offset_m < 0.
        || offset_m > len + 1e-5
    {
        return None;
    }
    let p = std::array::from_fn(|i| (w[i] + d[i] * offset_m / len) as f32);
    p.iter().all(|v| v.is_finite()).then_some(p)
}

impl Editor {
    pub(crate) fn motion_support(&self, motion: BodyMotion) -> Result<(), &'static str> {
        if motion != BodyMotion::BarbellSquat {
            return Ok(());
        }
        if self.lab.active() {
            return Err("Finish or cancel the current physics trial before starting squat IK.");
        }
        if self.contact_tool() != rabbit_lab::model_contact::ContactTool::None {
            return Err("Clear the mounted contact instrument before starting squat IK.");
        }
        self.scene.squat_support()
    }
    pub(crate) fn choose_motion(&mut self, motion: BodyMotion, label: &str) -> RenderResult<()> {
        self.motion_support(motion)?;
        if motion == BodyMotion::BarbellSquat {
            self.scene.prepare_barbell_squat()?;
            self.clear_body_reference();
            self.panels.body_reference_toggle = false;
        } else {
            self.activate_retarget();
            self.scene.p.motion = motion;
        }
        self.set_playback_running(true);
        if motion == BodyMotion::Walk
            && self.scene.walk_route.enabled()
            && self.camera.focus_label == "Character"
            && !self.camera.follow_actor
            && self.scene.walk_route.diagnostics().ticks == 0
            && self.camera.pose.span >= 1.5
        {
            self.camera.frame_route();
        }
        if motion == BodyMotion::BarbellSquat {
            // The ready-pose cut starts a new cycle. Do not replay carry
            // from the previous motion or wall time spent preparing the rig.
            self.restart_playback_clock();
        }
        self.log(false, format!("Motion: {label}"));
        Ok(())
    }
    pub(crate) fn squat_metrics(&self) -> Option<BarbellSquatMetrics> {
        if !self.scene.retarget || self.scene.p.motion != BodyMotion::BarbellSquat {
            return None;
        }
        self.scene.rig().body_metrics().barbell_squat
    }

    pub(crate) fn squat_controls(&mut self, ui: &mut egui::Ui) {
        if self.scene.p.motion != BodyMotion::BarbellSquat {
            return;
        }
        let Some(m) = self.squat_metrics() else {
            ui.weak("Squat selected. Play or Step to compute a current IK pose.");
            return;
        };
        let period = BARBELL_SQUAT_PERIOD_S;
        ui.horizontal_wrapped(|ui|{
            ui.strong("Barbell squat · IK");
            ui.add(egui::Button::new("?").frame_when_inactive(false))
                .accessible_name("Help: barbell squat IK")
                .on_hover_ui(|ui|{
                    ui.set_max_width(260.);
                    ui.label("Prescribed repeated 4 s pose cycle with planted ankle targets and anatomical arm/leg IK. Selecting the motion cuts to the ready pose. Speed × changes playback timing. The 20 kg nominal mass contributes to the existing support estimate; this is not an inverse-dynamics, strength, bar collision, or clinical lifting model.");
                });
        });
        ui.weak(format!(
            "{period:.1} s cycle at ×1 · {:.1} kg nominal",
            m.bar_mass_kg
        ));
        if let Some(phase) = phase_label(m.phase) {
            ui.add(
                egui::ProgressBar::new(m.phase as f32)
                    .text(format!("{phase}   {:.2}/{period:.1} s", m.phase * period)),
            );
        } else {
            ui.weak("Cycle unavailable");
        }
        if (0. ..=1.).contains(&m.depth_fraction) {
            ui.weak(format!("Authored depth {:.0}%", 100. * m.depth_fraction));
        } else {
            ui.weak("Depth unavailable");
        }
        let info = self.scene.squat_info();
        self.squat_rig_summary(ui, &info);
        if self.scene.cloth_enabled() || self.scene.hair_dynamics_enabled() {
            ui.weak("Entering/leaving squat rebases the experimental cloth/groom episode.");
        }
        egui::CollapsingHeader::new("IK readings").id_salt("squat_ik_readings").default_open(true).show(ui,|ui|{
            egui::Grid::new("squat_canonical_ik").num_columns(3).striped(true).show(ui,|ui|{
                ui.weak("Canonical"); ui.weak("Left"); ui.weak("Right"); ui.end_row();
                for (label,v) in [("Ankle plant",m.ankle_ik_residual_m),("Virtual grip",m.hand_ik_residual_m)] {
                    ui.label(label); ui.monospace(mm_text(v[0])); ui.monospace(mm_text(v[1])); ui.end_row();
                }
            });
            ui.weak("Position/chain residuals, not skin contact. Displayed to 0.001 mm.");
            self.squat_retarget_readings(ui,&info);
            ui.checkbox(&mut self.squat_targets,"Show IK targets")
                .on_hover_text("Actual world-space ankle and virtual grip targets; connecting lines show the corresponding canonical pose endpoint. The bar is actual rendered scene geometry.");
            self.squat_source_rig_control(ui);
        });
    }

    pub(crate) fn squat_target_overlay(
        &self,
        painter: &egui::Painter,
        rect: egui::Rect,
        cam: Camera,
    ) {
        if !self.squat_targets {
            return;
        }
        let Some(m) = self.squat_metrics() else {
            return;
        };
        let j = self.scene.rig().joints();
        for (i, (side, ankle, wrist, hand)) in [
            ("L", Joint::LeftAnkle, Joint::LeftWrist, Joint::LeftHand),
            ("R", Joint::RightAnkle, Joint::RightWrist, Joint::RightHand),
        ]
        .into_iter()
        .enumerate()
        {
            let marker = |target: [f64; 3], actual: [f32; 3], label: &str| {
                if !target.iter().all(|v| v.is_finite()) || !actual.iter().all(|v| v.is_finite()) {
                    return;
                }
                let a = project(actual, rect, cam);
                let b = project(target.map(|v| v as f32), rect, cam);
                painter.line_segment([a, b], egui::Stroke::new(1.5, crate::workspace::WARN));
                painter.circle_stroke(a, 2.2, egui::Stroke::new(1.5, crate::workspace::GOOD));
                painter.circle_stroke(b, 5., egui::Stroke::new(1.5, crate::workspace::ACCENT));
                painter.line_segment(
                    [b - egui::vec2(4., 0.), b + egui::vec2(4., 0.)],
                    egui::Stroke::new(1., crate::workspace::ACCENT),
                );
                painter.line_segment(
                    [b - egui::vec2(0., 4.), b + egui::vec2(0., 4.)],
                    egui::Stroke::new(1., crate::workspace::ACCENT),
                );
                painter.text(
                    b + egui::vec2(8., -6.),
                    egui::Align2::LEFT_CENTER,
                    label,
                    egui::FontId::proportional(11.),
                    crate::workspace::TEXT,
                );
            };
            marker(
                m.ankle_targets_m[i],
                j[ankle as usize],
                &format!("{side} ankle"),
            );
            if let Some(palm) = virtual_grip(
                j[wrist as usize],
                j[hand as usize],
                m.virtual_grip_offset_m[i],
            ) {
                marker(m.grip_targets_m[i], palm, &format!("{side} virtual grip"));
            }
        }
    }
}

#[cfg(test)]
mod virtual_grip_tests {
    use super::*;
    #[test]
    fn overlay_uses_palm_not_distal_hand_endpoint() {
        let p = virtual_grip([1., 0., 0.], [1., 0., 0.2], 0.1).unwrap();
        assert!((p[2] - 0.1).abs() < 1e-6);
        assert!(virtual_grip([0.; 3], [0.; 3], 0.01).is_none());
        assert!(virtual_grip([0.; 3], [0., 0., 0.1], 0.2).is_none());
    }
}
use crate::camera_rig::CameraPose;

#[derive(Default)]
pub(crate) struct Smoke {
    top: Option<BarbellSquatMetrics>,
    bottom: Option<BarbellSquatMetrics>,
    generation: u64,
    frozen_ticks: u64,
    front: Option<CameraPose>,
}
impl Editor {
    /// Advance the very same external fixed tick used by the Step button,
    /// selecting an actual authored phase, never scrubbing a wall-time pose.
    fn squat_smoke_seek(&mut self, bottom: bool) -> RenderResult<()> {
        self.set_playback_running(false);
        self.discard_clock_carry();
        // One 4 s cycle is 480 external ticks. Allow one extra cycle in case
        // the ordinary motion transition starts near the requested phase.
        for _ in 0..960 {
            self.advance_tick()?;
            if let Some(m) = self.squat_metrics() {
                let reached = if bottom {
                    (0.42..=0.5).contains(&m.phase) && m.depth_fraction >= 0.98
                } else {
                    (0.035..=0.075).contains(&m.phase) && m.depth_fraction <= 0.02
                };
                if reached {
                    return Ok(());
                }
            }
        }
        Err("Squat did not reach requested measured phase".into())
    }
    fn squat_smoke_camera(&mut self, side: bool) {
        let smoke = self.squat_smoke.as_ref().expect("squat smoke");
        if let Some(front) = smoke.front {
            self.camera.pose = front;
        } else {
            self.reset_camera();
            self.camera.pose.span = self.camera.pose.span.max(2.25);
            self.camera.pose.yaw = 0.;
            self.camera.pose.pitch = 0.045;
        }
        if side {
            self.camera.pose.yaw = std::f32::consts::FRAC_PI_2;
        }
    }
    pub(crate) fn prepare_squat_smoke_frame(&mut self) {
        if self.squat_smoke.is_none() {
            return;
        }
        match self.frames {
            3 => {
                assert_eq!(self.scene.p.motion, BodyMotion::BarbellSquat);
                self.squat_smoke_seek(false).expect("seek actual squat top");
                self.squat_smoke_camera(false);
                let pose = self.camera.pose;
                let s = self.squat_smoke.as_mut().unwrap();
                s.front = Some(pose);
                s.generation = self.scene_generation;
                s.frozen_ticks = self.completed_ticks;
            }
            9 => self.squat_smoke_camera(true),
            15 => {
                self.squat_smoke_seek(true)
                    .expect("seek actual squat bottom");
                self.squat_smoke_camera(false);
                self.squat_smoke.as_mut().unwrap().frozen_ticks = self.completed_ticks;
            }
            21 => self.squat_smoke_camera(true),
            27 => {
                self.squat_targets = true;
                self.squat_show_rig = true;
            }
            33 => {
                self.squat_targets = false;
                self.squat_show_rig = false;
            }
            34 => {
                self.set_playback_running(false);
                self.discard_clock_carry();
                self.advance_tick()
                    .expect("ordinary stand step after squat");
            }
            37 => {
                assert_eq!(self.scene.p.motion, BodyMotion::BarbellSquat);
                self.squat_smoke_seek(true).expect("re-enter actual squat");
                self.squat_smoke_camera(true);
                self.squat_smoke.as_mut().unwrap().frozen_ticks = self.completed_ticks;
            }
            _ => {}
        }
    }
    fn squat_smoke_capture_sibling(&mut self, ctx: &egui::Context, suffix: &str) {
        if let Some(path) = self.screenshot.as_ref() {
            let name = path.file_stem().and_then(|x| x.to_str()).unwrap_or("squat");
            let sibling = path.with_file_name(format!("{name}-{suffix}.png"));
            self.capture_ui(ctx, sibling);
        }
    }
    fn squat_smoke_reading(&self) -> BarbellSquatMetrics {
        let m = self.squat_metrics().expect("actual current squat metrics");
        assert!((0. ..=1.).contains(&m.phase));
        assert!((0. ..=1.).contains(&m.depth_fraction));
        assert_eq!(m.bar_mass_kg, rabbit_body::BARBELL_MASS_KG);
        assert!(
            m.hand_ik_residual_m
                .into_iter()
                .chain(m.ankle_ik_residual_m)
                .all(|v| v.is_finite() && (0. ..1e-7).contains(&v)),
            "canonical analytic IK error above contract"
        );
        m
    }
    pub(crate) fn verify_squat_smoke(&mut self, ctx: &egui::Context) {
        let Some(mut smoke) = self.squat_smoke.take() else {
            return;
        };
        let f = self.frames;
        match f {
            2 => {
                assert_eq!(
                    self.scene.p.motion,
                    BodyMotion::BarbellSquat,
                    "actual Motion button selected squat"
                );
                assert!(self.scene.retarget && self.running);
            }
            4 => {
                let m = self.squat_smoke_reading();
                assert!(m.depth_fraction <= 0.02);
                self.squat_smoke_verify_model();
                println!("squat_top={}", self.squat_diagnostic_json());
                smoke.top = Some(m);
                self.squat_smoke_capture_sibling(ctx, "top-front");
            }
            10 => {
                assert_eq!(self.completed_ticks, smoke.frozen_ticks);
                assert_eq!(self.squat_smoke_reading(), smoke.top.unwrap());
                self.squat_smoke_capture_sibling(ctx, "top-side");
            }
            16 => {
                let m = self.squat_smoke_reading();
                let top = smoke.top.unwrap();
                assert!(m.depth_fraction >= 0.98);
                assert!(
                    top.bar_center_m[1] - m.bar_center_m[1] > 0.1,
                    "actual bar descends"
                );
                assert_eq!(
                    m.ankle_targets_m, top.ankle_targets_m,
                    "planted world ankle targets"
                );
                assert_eq!(self.scene_generation, smoke.generation);
                self.squat_smoke_verify_model();
                println!("squat_bottom={}", self.squat_diagnostic_json());
                smoke.bottom = Some(m);
                self.squat_smoke_capture_sibling(ctx, "bottom-front");
            }
            22 => {
                assert_eq!(self.completed_ticks, smoke.frozen_ticks);
                assert_eq!(self.squat_smoke_reading(), smoke.bottom.unwrap());
                self.squat_smoke_capture_sibling(ctx, "bottom-side");
            }
            28 => {
                assert_eq!(self.completed_ticks, smoke.frozen_ticks);
                self.squat_smoke_capture_sibling(ctx, "ik-debug");
            }
            33 => assert_eq!(
                self.scene.p.motion,
                BodyMotion::Stand,
                "actual Stand button leaves squat"
            ),
            34 => {
                assert!(self.scene.rig().body_metrics().barbell_squat.is_none());
                self.squat_smoke_verify_bar_hidden();
            }
            36 => assert_eq!(self.scene.p.motion, BodyMotion::BarbellSquat),
            38 => {
                self.squat_smoke_verify_model();
                assert!(self.squat_smoke_reading().depth_fraction >= 0.98);
            }
            40 => {
                assert_eq!(self.completed_ticks, smoke.frozen_ticks);
                println!("squat_workflows=pass actual_motion_select fixed_step_top_bottom front_side pose_ik planted_feet imported_rig debug_overlay exit_reenter");
            }
            _ => {}
        }
        self.squat_smoke = Some(smoke);
    }
}
use serde_json::{json, Value};

fn pair(v: &Value) -> Option<[f64; 2]> {
    let a = v.as_array()?;
    if a.len() != 2 {
        return None;
    }
    let p = [a[0].as_f64()?, a[1].as_f64()?];
    p.iter().all(|v| v.is_finite()).then_some(p)
}
fn signed_mm_text(v: Option<f64>) -> String {
    v.filter(|x| x.is_finite())
        .map_or_else(|| "—".into(), |x| format!("{:.2} mm", 1000. * x))
}
fn count_pair(v: &Value) -> Option<[u64; 2]> {
    let a = v.as_array()?;
    if a.len() != 2 {
        return None;
    }
    Some([a[0].as_u64()?, a[1].as_u64()?])
}
impl Editor {
    fn squat_rig_summary(&self, ui: &mut egui::Ui, info: &Value) {
        let source = info["source_joint_count"].as_u64().unwrap_or(0);
        if source > 0 {
            let weighted = info["weighted_joint_count"]
                .as_u64()
                .map_or_else(|| "—".into(), |n| n.to_string());
            let retargeted = info["retargeted_joint_count"]
                .as_u64()
                .map_or_else(|| "—".into(), |n| n.to_string());
            ui.strong(format!("Imported rig · {source} joints"));
            ui.small(format!("{weighted} weighted · {retargeted} retargeted"));
            if let Some(hands) = info["articulated_hand_joint_count"].as_u64() {
                ui.small(format!("{hands} articulated hand joints"));
            }
            ui.weak("21 canonical driver joints; not independent IK for every finger.");
        } else {
            let n = info["canonical_joint_count"]
                .as_u64()
                .unwrap_or(rabbit_body::NUM_JOINTS as u64);
            ui.weak(format!(
                "Canonical fallback · {n} driver joints, no imported source hierarchy."
            ));
        }
        if info["bar_visible"].as_bool() == Some(false) {
            ui.colored_label(crate::workspace::WARN, "Bar not visible in current pose");
        }
    }

    fn squat_retarget_readings(&self, ui: &mut egui::Ui, info: &Value) {
        if info["source_joint_count"].as_u64().unwrap_or(0) == 0 {
            return;
        }
        egui::Grid::new("squat_imported_ik")
            .num_columns(3)
            .striped(true)
            .show(ui, |ui| {
                ui.weak("Imported");
                ui.weak("Left");
                ui.weak("Right");
                ui.end_row();
                for (label, key) in [("Wrist", "wrist_residual_m"), ("Ankle", "ankle_residual_m")] {
                    let v = pair(&info[key]);
                    ui.label(label);
                    for i in 0..2 {
                        ui.monospace(v.map_or_else(|| "—".into(), |a| mm_text(a[i])));
                    }
                    ui.end_row();
                }
            });
        egui::CollapsingHeader::new("Grip surface samples").id_salt("squat_surface_samples").show(ui,|ui|{
            ui.weak("Geometric samples only. Negative gap = penetration; no force or pressure solve.");
            egui::Grid::new("squat_surface_measurements").num_columns(3).striped(true).show(ui,|ui|{
                ui.weak("Surface");ui.weak("Left");ui.weak("Right");ui.end_row();
                for (name,key) in [("Palm","palm_contact"),("Finger","finger_contact")] {
                    let v=&info[key];
                    let total=count_pair(&v["sample_count"]);
                    let contacts=count_pair(&v["contact_within_3mm"]);
                    let penetration=count_pair(&v["penetration_over_1mm"]);
                    let clearance=pair(&v["min_surface_clearance_m"]);
                    ui.label(format!("{name} ≤3 mm"));
                    for i in 0..2{
                        ui.monospace(contacts.zip(total).map_or_else(||"—".into(),|(a,b)|format!("{}/{}",a[i],b[i])));
                    }
                    ui.end_row();
                    ui.label(format!("{name} >1 mm pen."));
                    for i in 0..2 {ui.monospace(penetration.map_or_else(||"—".into(),|a|a[i].to_string()));}
                    ui.end_row();
                    ui.label(format!("{name} min gap"));
                    for i in 0..2 {ui.monospace(signed_mm_text(clearance.map(|a|a[i])));}
                    ui.end_row();
                }
                let shoe=info["shoe_min_y_m"].as_array();
                ui.label("Shoe min world Y");
                for i in 0..2 {
                    ui.monospace(signed_mm_text(shoe.and_then(|a|a.get(i)).and_then(Value::as_f64)));
                }
                ui.end_row();
            });
        });
    }

    fn squat_source_rig_control(&mut self, ui: &mut egui::Ui) {
        let available = self.scene.squat_rig_joints().is_some();
        ui.add_enabled(available,egui::Checkbox::new(&mut self.squat_show_rig,"Show imported rig"))
            .on_hover_text("Actual current imported hierarchy, including mapped hand/finger bones; no additional solver constraints are implied.")
            .on_disabled_hover_text("No verified current imported joint hierarchy on this fallback.");
    }

    pub(crate) fn squat_source_rig_overlay(
        &self,
        painter: &egui::Painter,
        rect: egui::Rect,
        cam: Camera,
    ) {
        if !self.squat_show_rig || self.squat_metrics().is_none() {
            return;
        }
        let Some(joints) = self.scene.squat_rig_joints() else {
            return;
        };
        let color = egui::Color32::from_rgb(125, 190, 224);
        for j in joints {
            if !j.position_m.iter().all(|v| v.is_finite()) {
                continue;
            }
            let point = project(j.position_m, rect, cam);
            if let Some(parent) = j.parent.and_then(|i| joints.get(i)) {
                if parent.position_m.iter().all(|v| v.is_finite()) {
                    painter.line_segment(
                        [project(parent.position_m, rect, cam), point],
                        egui::Stroke::new(1.2, color),
                    );
                }
            }
            painter.circle_filled(point, 2., color);
        }
    }

    pub(crate) fn squat_diagnostic_json(&self) -> Value {
        let body=self.squat_metrics().map(|m|json!({
            "phase":m.phase,"depth_fraction":m.depth_fraction,"bar_center_m":m.bar_center_m,
            "bar_axis_world":m.bar_axis_world,"bar_mass_kg":m.bar_mass_kg,
            "ankle_targets_m":m.ankle_targets_m,"grip_targets_m":m.grip_targets_m,
            "wrist_targets_m":m.wrist_targets_m,"virtual_grip_offset_m":m.virtual_grip_offset_m,
            "hand_ik_residual_m":m.hand_ik_residual_m,"ankle_ik_residual_m":m.ankle_ik_residual_m
        }));
        json!({"motion":"barbell_squat","canonical":body,"render":self.scene.squat_info()})
    }
    fn squat_smoke_verify_model(&self) {
        let info = self.scene.squat_info();
        assert_eq!(info["available"].as_bool(), Some(true));
        assert_eq!(info["active"].as_bool(), Some(true));
        assert_eq!(info["bar_visible"].as_bool(), Some(true));
        let source = info["source_joint_count"]
            .as_u64()
            .expect("actual imported joint count");
        assert!(source >= 50, "not the actual full source rig");
        assert!(info["weighted_joint_count"].as_u64().unwrap_or(0) >= 50);
        assert!(info["retargeted_joint_count"].as_u64().unwrap_or(0) >= 50);
        assert_eq!(
            self.scene.squat_rig_joints().map(|j| j.len() as u64),
            Some(source)
        );
        for key in ["wrist_residual_m", "ankle_residual_m"] {
            assert!(
                pair(&info[key]).is_some_and(|p| p.iter().all(|v| *v >= 0.)),
                "actual imported residual {key}"
            );
        }
    }
    fn squat_smoke_verify_bar_hidden(&self) {
        let info = self.scene.squat_info();
        assert_eq!(info["active"].as_bool(), Some(false));
        assert_eq!(info["bar_visible"].as_bool(), Some(false));
    }
}

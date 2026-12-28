use super::{camera_rig::project, Editor};
use eframe::egui::{self, Color32, Stroke};
use rabbit_body::BodyMotion;
use rabbit_render::{Camera, MaterialChannel};
use std::collections::BTreeSet;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum RigMode {
    #[default]
    Review,
    Pose,
    Ik,
}

#[derive(Clone)]
struct JointRow {
    name: String,
    parent: Option<usize>,
    position: [f32; 3],
}

/// Keep actual hierarchy order and filter ancestry. Collapsing a branch
/// never changes selected joint identity or any solver state.
fn tree_rows(
    joints: &[JointRow],
    filter: &str,
    collapsed: &BTreeSet<usize>,
) -> Vec<(usize, usize, bool)> {
    let n = joints.len();
    let mut children = vec![Vec::<usize>::new(); n];
    let mut roots = Vec::new();
    for (i, j) in joints.iter().enumerate() {
        match j.parent.filter(|p| *p < n && *p != i) {
            Some(p) => children[p].push(i),
            None => roots.push(i),
        }
    }
    let needle = filter.trim().to_ascii_lowercase();
    let filtering = !needle.is_empty();
    let mut included = vec![!filtering; n];
    if filtering {
        for (i, j) in joints.iter().enumerate() {
            if j.name.to_ascii_lowercase().contains(&needle) {
                let mut at = Some(i);
                for _ in 0..n {
                    let Some(k) = at.filter(|k| *k < n) else {
                        break;
                    };
                    included[k] = true;
                    at = joints[k].parent;
                }
            }
        }
    }
    let mut seen = vec![false; n];
    let mut rows = Vec::with_capacity(n);
    let mut stack: Vec<_> = roots.into_iter().rev().map(|i| (i, 0usize)).collect();
    while let Some((i, depth)) = stack.pop() {
        if seen[i] {
            continue;
        }
        seen[i] = true;
        if !included[i] {
            continue;
        }
        let has_children = !children[i].is_empty();
        rows.push((i, depth, has_children));
        if filtering || !collapsed.contains(&i) {
            stack.extend(children[i].iter().rev().map(|c| (*c, depth + 1)));
        }
    }
    rows
}

#[derive(Default)]
pub(crate) struct RigUi {
    selected: usize,
    mode: RigMode,
    filter: String,
    collapsed: BTreeSet<usize>,
    last_asset: Option<crate::scene::Asset>,
    pub(crate) source_overlay: bool,
    pub(crate) ik_overlay: bool,
    drag: Option<egui::Pos2>,
    pub(crate) smoke: Option<std::rc::Rc<std::cell::Cell<f32>>>,
    pub(crate) workflow_smoke: bool,
    pub(crate) verification_body_ticks: Option<u64>,
    viewport: Option<egui::Rect>,
}
impl RigUi {
    pub(crate) fn pointer_test(&self, frame: u32, input: &mut egui::RawInput) {
        let Some(rect) = self.viewport else {
            return;
        };
        if !(4..=94).contains(&frame) {
            return;
        }
        let t = ((frame as f32 - 5.) / 18.).clamp(0., 1.);
        let pos = rect.center() + egui::vec2(rect.height() * (0.076 + 0.12 * t), 0.);
        input.events.push(egui::Event::PointerMoved(pos));
        if frame == 5 || frame == 94 {
            input.events.push(egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed: frame == 5,
                modifiers: Default::default(),
            });
        }
    }
}
impl Editor {
    fn inspect_joint(&mut self, point: [f32; 3], span: f32, label: &'static str) {
        self.scene.head_view = false;
        self.camera.end_portrait();
        self.camera.focus_actor(point, label);
        self.camera.pose.span = span;
        self.camera.pose.yaw = 0.16;
        self.camera.pose.pitch = 0.03;
    }
    pub(crate) fn focus_calf(&mut self) {
        if let Some(k) = &self.scene.stockings {
            let p = self.scene.world_point(k.point(0));
            self.inspect_joint(p, 0.46, "Stocking");
            self.render_options.channel = MaterialChannel::Lit;
        }
    }
    pub(crate) fn rig_inspector(&mut self, ui: &mut egui::Ui) {
        let source = self.scene.actor().and_then(|a| a.source_joints());
        let imported = source.is_some();
        let joints: Vec<JointRow> = if let Some(source) = source {
            source
                .iter()
                .map(|j| JointRow {
                    name: j
                        .name
                        .trim_start_matches("mixamorig")
                        .trim_start_matches(':')
                        .to_owned(),
                    parent: j.parent,
                    position: self.scene.world_point(j.position_m),
                })
                .collect()
        } else {
            let positions = self.scene.rig().joints();
            rabbit_body::JOINTS
                .iter()
                .enumerate()
                .map(|(i, j)| JointRow {
                    name: format!("{j:?}"),
                    parent: rabbit_body::JOINT_PARENTS[i].map(|p| p as usize),
                    position: self.scene.world_point(positions[i]),
                })
                .collect()
        };
        if joints.is_empty() {
            ui.weak("No current joint binding.");
            return;
        }
        if self.rig_ui.last_asset != Some(self.scene.asset) {
            self.rig_ui.last_asset = Some(self.scene.asset);
            self.rig_ui.selected = 0;
            self.rig_ui.filter.clear();
            self.rig_ui.collapsed = joints
                .iter()
                .enumerate()
                .filter(|(_, j)| j.name.ends_with("Hand"))
                .map(|(i, _)| i)
                .collect();
        }
        self.rig_ui.selected = self.rig_ui.selected.min(joints.len() - 1);
        let info = self
            .scene
            .actor()
            .map(|a| a.source_rig_info())
            .unwrap_or_default();
        if imported {
            ui.strong(format!("{} imported joints", joints.len()));
            ui.small(format!(
                "{} canonical pose targets · {} weighted source joints",
                info["canonical_target_count"]
                    .as_u64()
                    .unwrap_or(rabbit_body::NUM_JOINTS as u64),
                info["weighted_joint_count"]
                    .as_u64()
                    .map_or_else(|| "—".into(), |v| v.to_string())
            ));
        } else {
            ui.strong(format!(
                "{} canonical solver joints",
                rabbit_body::NUM_JOINTS
            ));
            ui.weak("No verified imported hierarchy on this model. Source joint editing is unavailable; canonical playback and supported IK remain real.");
        }
        ui.horizontal_wrapped(|ui| {
            ui.add_enabled(
                imported,
                egui::Checkbox::new(&mut self.rig_ui.source_overlay, "Imported bones"),
            )
            .on_disabled_hover_text("Requires a verified source hierarchy.");
            ui.checkbox(&mut self.panels.skeleton, "Canonical")
                .on_hover_text("21 solver joint landmarks, distinct from imported skinning bones.");
            ui.checkbox(&mut self.panels.joint_labels, "Names");
        });
        let locked = self.scene.p.motion == BodyMotion::BarbellSquat && self.scene.retarget;
        ui.separator();
        ui.horizontal_wrapped(|ui|{
            crate::ux_smoke::tag(ui.selectable_value(&mut self.rig_ui.mode,RigMode::Review,"Review"),"rig-review");
            ui.add_enabled_ui(imported,|ui|{
                crate::ux_smoke::tag(ui.selectable_value(&mut self.rig_ui.mode,RigMode::Pose,"Pose edit"),"rig-pose")
                    .on_hover_text("Edit actual requested local rotation offsets and finger curl on the selected source joint.");
            }).response.on_disabled_hover_text("Source rig editing requires a validated imported hierarchy.");
            crate::ux_smoke::tag(ui.selectable_value(&mut self.rig_ui.mode,RigMode::Ik,"IK"),"rig-ik");
        });
        if !imported && self.rig_ui.mode == RigMode::Pose {
            self.rig_ui.mode = RigMode::Review;
        }
        if self.rig_ui.mode == RigMode::Ik {
            if locked {
                self.squat_controls(ui);
                ui.weak("The active barbell constraints own the current grip and ankle targets. Pose offsets are locked.");
                if ui.button("Leave IK · Stand").clicked() {
                    let result = self.choose_motion(BodyMotion::Stand, "Stand");
                    self.handle(result, "Left squat IK");
                }
            } else {
                ui.weak("Review the current source IK targets and residuals. Start the dedicated planted-foot/barbell exercise to inspect grip constraints.");
                let support = self.motion_support(BodyMotion::BarbellSquat);
                let mut r = ui.add_enabled(support.is_ok(), egui::Button::new("Start squat IK"));
                if let Err(reason) = support {
                    r = r.on_disabled_hover_text(reason);
                }
                if r.clicked() {
                    let result = self.choose_motion(BodyMotion::BarbellSquat, "Barbell squat");
                    self.handle(result, "Squat IK");
                }
            }
            self.ik_readings(ui, &info);
            self.rig_diagnostics(ui, &info);
            return;
        }

        ui.horizontal(|ui| {
            ui.strong("Joint tree");
            if ui.small_button("Expand all").clicked() {
                self.rig_ui.collapsed.clear();
            }
        });
        crate::ux_smoke::tag(
            ui.add(
                egui::TextEdit::singleline(&mut self.rig_ui.filter)
                    .hint_text("Find joint…")
                    .desired_width(f32::INFINITY),
            ),
            "rig-filter",
        );
        let rows = tree_rows(&joints, &self.rig_ui.filter, &self.rig_ui.collapsed);
        if rows.is_empty() {
            ui.weak("No matching joints. Clear the search to show the hierarchy.");
        }
        egui::ScrollArea::vertical()
            .id_salt("source_joint_tree")
            .max_height(225.)
            .show(ui, |ui| {
                for (index, depth, has_children) in rows {
                    let joint = &joints[index];
                    ui.horizontal(|ui| {
                        ui.add_space((depth as f32 * 9.).min(65.));
                        if has_children {
                            let collapsed = self.rig_ui.collapsed.contains(&index);
                            if ui
                                .small_button(if collapsed { "+" } else { "−" })
                                .accessible_name(format!(
                                    "{} {}",
                                    if collapsed { "Expand" } else { "Collapse" },
                                    joint.name
                                ))
                                .clicked()
                                && !self.rig_ui.collapsed.remove(&index)
                            {
                                self.rig_ui.collapsed.insert(index);
                            }
                        } else {
                            ui.add_space(19.);
                        }
                        let label = ui
                            .selectable_label(self.rig_ui.selected == index, &joint.name)
                            .on_hover_text(format!(
                                "Joint {} · parent {}",
                                index,
                                joint
                                    .parent
                                    .and_then(|p| joints.get(p))
                                    .map_or("Root", |p| p.name.as_str())
                            ));
                        if crate::ux_smoke::tag(label, &format!("rig-joint:{}", joint.name))
                            .clicked()
                        {
                            self.rig_ui.selected = index;
                        }
                    });
                }
            });
        let selected = self.rig_ui.selected;
        let joint = &joints[selected];
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            ui.strong(&joint.name);
            if crate::ux_smoke::tag(ui.button("Focus"), "rig-focus").clicked() {
                self.inspect_joint(joint.position, 0.32, "Selected joint");
            }
            if ui.button("Frame").clicked() {
                self.reset_camera();
            }
        });
        ui.small(format!(
            "World position [{:.3}, {:.3}, {:.3}] m",
            joint.position[0], joint.position[1], joint.position[2]
        ));
        if let Some(pose) = self
            .scene
            .actor()
            .and_then(|a| a.source_joints())
            .and_then(|j| j.get(selected))
        {
            let vec3 = |a: [f32; 3], unit: &str, scale: f32| {
                format!(
                    "[{:.2}, {:.2}, {:.2}] {unit}",
                    a[0] * scale,
                    a[1] * scale,
                    a[2] * scale
                )
            };
            let degrees = 180. / std::f32::consts::PI;
            egui::CollapsingHeader::new("Selected joint readings").show(ui,|ui|{
                if info["drive_valid"].as_bool()==Some(true){
                    ui.label(format!("Local state {}",vec3(pose.local_rotation_vector_rad,"°",degrees)));
                    ui.label(format!("Drive target {}",vec3(pose.drive_target_rad,"°",degrees)));
                    ui.label(format!("Drive rate {}",vec3(pose.drive_velocity_rad_s,"°/s",degrees)));
                    ui.weak("Rotation vectors are axis-angle components, distinct from requested Euler offsets below.");
                }else{ui.weak("No valid live angular state in source pose.");}
                ui.label(format!("Actor-local velocity {}",pose.linear_velocity_m_s.map_or_else(||"—".into(),|v|vec3(v,"m/s",1.))));
                ui.label(format!("Actor-local angular {}",pose.angular_velocity_rad_s.map_or_else(||"—".into(),|v|vec3(v,"°/s",degrees))));
            });
        }
        if self.rig_ui.mode == RigMode::Pose {
            if locked {
                ui.colored_label(
                    crate::workspace::WARN,
                    "Barbell IK owns this pose. Leave IK before editing joint offsets.",
                );
            } else if !self.scene.retarget {
                ui.weak("Original source pose is frozen. Enter the live retarget pose before changing requested offsets.");
                if ui.button("Enter pose edit").clicked() {
                    self.activate_retarget();
                    self.set_playback_running(false);
                }
            } else {
                let actor = self.scene.actor();
                let mut angles = actor
                    .and_then(|a| a.source_joint_offset(selected))
                    .unwrap_or([0.; 3]);
                let mut curl = actor.and_then(|a| a.source_curl()).unwrap_or([0.; 2]);
                let valid = actor
                    .and_then(|a| a.source_joint_offset(selected))
                    .is_some()
                    && actor.and_then(|a| a.source_curl()).is_some();
                let mut changed = false;
                let mut reset = false;
                ui.weak("Requested local offset · degrees; Play/Step advances the actual angular drive.");
                ui.add_enabled_ui(valid, |ui| {
                    for (axis, value) in angles.iter_mut().enumerate() {
                        let label = ["X", "Y", "Z"][axis];
                        changed |= crate::ux_smoke::tag(
                            ui.add(
                                egui::Slider::new(value, -90.0..=90.0)
                                    .text(label)
                                    .suffix("°"),
                            ),
                            &format!("rig-angle-{label}"),
                        )
                        .changed();
                    }
                    egui::CollapsingHeader::new("Hand curl").show(ui, |ui| {
                        for (value, label) in curl.iter_mut().zip(["Left fingers", "Right fingers"])
                        {
                            changed |= ui
                                .add(egui::Slider::new(value, 0.0..=1.0).text(label))
                                .changed();
                        }
                    });
                    ui.horizontal_wrapped(|ui| {
                        if crate::ux_smoke::tag(ui.button("Zero joint"), "rig-zero").clicked() {
                            angles = [0.; 3];
                            changed = true;
                        }
                        reset = crate::ux_smoke::tag(ui.button("Reset rig"), "rig-reset").clicked();
                    });
                });
                if !valid {
                    ui.weak("Requested joint controls are unavailable for this binding.");
                }
                if reset {
                    let result = self.scene.reset_joints();
                    self.handle(result, "Rig reset");
                } else if changed {
                    self.activate_retarget();
                    let result = self.scene.edit_joint(selected, angles, curl);
                    if let Err(e) = result {
                        self.log(true, format!("Joint target rejected: {e}"));
                    }
                }
            }
        } else {
            ui.weak("Review mode is read-only. Choose Pose edit for local offsets or IK for constraint exercises.");
        }
        self.rig_diagnostics(ui, &info);
    }

    fn ik_readings(&mut self, ui: &mut egui::Ui, info: &serde_json::Value) {
        let active = info["ik_constraints"].as_array();
        let has =
            active.is_some_and(|rows| rows.iter().any(|v| v["active"].as_bool() == Some(true)));
        ui.add_enabled(has,egui::Checkbox::new(&mut self.rig_ui.ik_overlay,"Source IK targets"))
            .on_hover_text("Hollow circles mark actual constraint goals, filled circles current source joint positions.");
        if let Some(rows) = active {
            egui::Grid::new("source_ik_residuals")
                .num_columns(2)
                .striped(true)
                .show(ui, |ui| {
                    for v in rows {
                        ui.label(v["name"].as_str().unwrap_or("Constraint"));
                        ui.monospace(if v["active"].as_bool() == Some(true) {
                            v["residual_m"]
                                .as_f64()
                                .filter(|x| x.is_finite() && *x >= 0.)
                                .map_or_else(|| "—".into(), |x| format!("{:.3} mm", 1000. * x))
                        } else {
                            "Inactive".into()
                        });
                        ui.end_row();
                    }
                });
        }
        if !has {
            ui.weak("No active source IK target readings in this pose.");
        }
        ui.weak("Residuals measure the positional mismatch, not contact force. The source constraints are driven by the current procedural motion.");
    }

    fn rig_diagnostics(&self, ui: &mut egui::Ui, info: &serde_json::Value) {
        egui::CollapsingHeader::new("Live drive readings").default_open(true).show(ui,|ui|{
            if info["available"].as_bool()!=Some(true){
                ui.weak("No imported angular drive metrics on the canonical fallback.");
                return;
            }
            let valid=info["drive_valid"].as_bool()==Some(true);
            let world=info["world_velocity_valid"].as_bool()==Some(true);
            if !valid{ui.weak("Drive readings pending or source pose frozen.");}
            let dm=&info["drive_metrics"];
            let count=|v:&serde_json::Value| v.as_u64().map_or_else(||"—".into(),|x|x.to_string());
            let scaled=|ok:bool,v:&serde_json::Value,scale:f64,unit:&str| if ok{v.as_f64().filter(|x|x.is_finite()).map_or_else(||"—".into(),|x|format!("{:.3} {unit}",x*scale))}else{"—".into()};
            egui::Grid::new("rig_drive_readings").num_columns(2).striped(true).show(ui,|ui|{
                let mut field=|label:&str,value:String|{ui.label(label);ui.monospace(value);ui.end_row();};
                field("Angular components",count(&info["rotation_state_components"]));
                field("Drive steps",count(&info["drive_step_count"]));
                field("Max link error",scaled(valid,&info["max_link_error_m"],1000.,"mm"));
                field("Peak local speed",scaled(world,&info["max_linear_speed_m_s"],1.,"m/s"));
                field("Peak actor-local angular speed",scaled(world,&info["max_angular_speed_rad_s"],180./std::f64::consts::PI,"°/s"));
                if valid {
                    field("Spring joints",count(&dm["spring_joints"]));
                    field("Kinematic joints",count(&dm["kinematic_joints"]));
                    field("Target error",scaled(true,&dm["max_target_error_rad"],180./std::f64::consts::PI,"°"));
                    field("Limit violation",scaled(true,&dm["max_limit_violation_rad"],180./std::f64::consts::PI,"°"));
                    field("Limit projections",count(&dm["limit_projections"]));
                    field("External IK correction",scaled(true,&dm["max_external_projection_rad"],180./std::f64::consts::PI,"°"));
                }
            });
            ui.weak("Imported angular drive state is constrained by its hierarchy; not independent unconstrained rigid-body physics.");
        });
    }

    pub(crate) fn draw_rig_constraints(
        &self,
        painter: &egui::Painter,
        img: egui::Rect,
        cam: Camera,
    ) {
        if !self.rig_ui.ik_overlay {
            return;
        }
        let Some(actor) = self.scene.actor() else {
            return;
        };
        let info = actor.source_rig_info();
        let Some(rows) = info["ik_constraints"].as_array() else {
            return;
        };
        fn position(v: &serde_json::Value) -> Option<[f32; 3]> {
            let a = v.as_array()?;
            if a.len() != 3 {
                return None;
            }
            let p = [
                a[0].as_f64()? as f32,
                a[1].as_f64()? as f32,
                a[2].as_f64()? as f32,
            ];
            p.iter().all(|x| x.is_finite()).then_some(p)
        }
        let color = Color32::from_rgb(156, 223, 236);
        for v in rows {
            if v["active"].as_bool() != Some(true) {
                continue;
            }
            if let (Some(t), Some(a)) = (position(&v["target_m"]), position(&v["actual_m"])) {
                let (t, a) = (project(t, img, cam), project(a, img, cam));
                painter.circle_stroke(t, 6., Stroke::new(1.7, color));
                painter.line_segment([t, a], Stroke::new(1.4, color));
                painter.circle_filled(a, 2.4, color);
                painter.text(
                    t + egui::vec2(8., -6.),
                    egui::Align2::LEFT_BOTTOM,
                    v["name"].as_str().unwrap_or("IK"),
                    egui::FontId::proportional(11.),
                    color,
                );
            }
        }
    }

    pub(crate) fn draw_live_rig(&self, painter: &egui::Painter, img: egui::Rect, cam: Camera) {
        let Some(joints) = self.scene.actor().and_then(|x| x.source_joints()) else {
            return;
        };
        for (i, j) in joints.iter().enumerate() {
            let pt = project(j.position_m, img, cam);
            let selected = i == self.rig_ui.selected;
            let finger = j.name.contains("Hand") && !j.name.ends_with("Hand");
            let color = if selected {
                Color32::WHITE
            } else if finger {
                Color32::from_rgb(125, 232, 220)
            } else {
                Color32::from_rgb(125, 190, 224)
            };
            if let Some(parent) = j.parent.and_then(|p| joints.get(p)) {
                let b = project(parent.position_m, img, cam);
                painter.line_segment([pt, b], Stroke::new(if finger { 1. } else { 1.8 }, color));
            }
            painter.circle_filled(
                pt,
                if selected {
                    4.
                } else if finger {
                    1.65
                } else {
                    2.8
                },
                color,
            );
            if self.panels.joint_labels && (selected || !finger) {
                painter.text(
                    pt + egui::vec2(4., -5.),
                    egui::Align2::LEFT_BOTTOM,
                    j.name.trim_start_matches("mixamorig"),
                    egui::FontId::proportional(11.),
                    color,
                );
            }
        }
    }
    pub(crate) fn verify_rig_workflow(&mut self) {
        if !self.rig_ui.workflow_smoke {
            return;
        }
        match self.frames {
            3 => assert_eq!(self.panels.inspector_tab, 6, "Rig page"),
            7 => assert_eq!(self.rig_ui.filter, "LeftForeArm", "joint search"),
            9 => {
                let name = &self.scene.actor().unwrap().source_joints().unwrap()
                    [self.rig_ui.selected]
                    .name;
                assert!(
                    name.to_ascii_lowercase().contains("leftforearm"),
                    "selected imported joint"
                );
            }
            11 => assert!(self.camera.pose.span < 0.4, "focus source joint"),
            13 => assert_eq!(self.rig_ui.mode, RigMode::Pose, "Pose mode"),
            17 => {
                let a = self.scene.actor().unwrap();
                assert!(
                    a.source_joint_offset(self.rig_ui.selected).unwrap()[0].abs() > 1.,
                    "joint UI changes real target"
                );
            }
            19 => {
                let a = self.scene.actor().unwrap();
                assert_eq!(
                    a.source_joint_offset(self.rig_ui.selected),
                    Some([0.; 3]),
                    "actual reset"
                );
            }
            22 => assert_eq!(self.rig_ui.mode, RigMode::Ik, "IK mode"),
            26 => assert_eq!(self.panels.inspector_tab, 7, "Cloth page"),
            29 => assert!(self.scene.stockings.is_some(), "mount actual garment"),
            32 => {
                assert!(!self.running);
                assert!(
                    (self.camera.pose.span - 0.46).abs() < 0.01,
                    "focus actual mounted calf"
                );
                self.rig_ui.verification_body_ticks = Some(self.completed_ticks);
            }
            60 => {
                assert!(
                    self.scene.stockings.as_ref().unwrap().wet,
                    "water inlet checkbox actually enabled"
                );
            }
            78 => {
                assert!(
                    self.cloth_ui.fabric_only_ticks > 0,
                    "cloth-only clock advances"
                );
                assert_eq!(
                    self.rig_ui.verification_body_ticks,
                    Some(self.completed_ticks),
                    "fabric-only never steps body"
                );
                let k = self.scene.stockings.as_ref().unwrap();
                let d = k.diagnostics();
                assert!(d.proxy_nodes > 0);
                assert!(
                    k.wet && d.injected_g > 0. && d.water_g > 0.,
                    "native water inlet advances actual membrane: wet={} injected={} stored={}",
                    k.wet,
                    d.injected_g,
                    d.water_g
                );
                assert_eq!(
                    k.diagnostic,
                    rabbit_lab::local_asset_full::knit::MountedKnitView::Moisture
                );
                assert!(d.mass_balance_error_g.abs() < 0.0001);
            }
            84 => {
                assert!(!self.cloth_ui.fabric_running);
                println!("main_scene_ui=pass rig_tree_search real_joint_edit_reset IK_page mount_fabric independent_clock water_inlet diagnostic");
            }
            _ => {}
        }
    }

    pub(crate) fn release_fabric_grip(&mut self) {
        if self.rig_ui.drag.take().is_some() {
            if let Some(k) = self.scene.stockings.as_mut() {
                k.release();
            }
            self.scene.dirty();
        }
    }

    pub(crate) fn stocking_input(
        &mut self,
        ui: &egui::Ui,
        res: &egui::Response,
        img: egui::Rect,
        cam: Camera,
        alt: bool,
    ) -> bool {
        self.rig_ui.viewport = Some(img);
        if alt
            || !(self.rig_ui.smoke.is_some()
                || self.panels.inspector_tab == 7 && self.cloth_ui.pull_armed)
            || self.lab.active()
            || self.render_options.channel != MaterialChannel::Lit
        {
            self.release_fabric_grip();
            return false;
        }
        let Some(k) = &mut self.scene.stockings else {
            self.rig_ui.drag = None;
            return false;
        };
        if let Some(max) = &self.rig_ui.smoke {
            max.set(max.get().max(k.lift_mm()));
        }
        if res.drag_started_by(egui::PointerButton::Primary)
            && !alt
            && !self.tool_ui.picking
            && self.render_options.channel == MaterialChannel::Lit
        {
            if let Some(start) = ui
                .input(|i| i.pointer.press_origin())
                .filter(|p| img.contains(*p))
            {
                let uv = (start - img.min) / img.size();
                if k.grab(cam, img.aspect_ratio(), [uv.x, uv.y]) {
                    self.rig_ui.drag = Some(start);
                    if !self.running {
                        self.cloth_ui.start();
                    }
                }
            }
        }
        let Some(start) = self.rig_ui.drag else {
            return false;
        };
        if let Some(p) = res.interact_pointer_pos() {
            let movement = (p - start) * cam.vertical_span_m / img.height();
            if k.drag_screen(cam, [movement.x, -movement.y]).is_err() {
                k.release();
                self.rig_ui.drag = None;
            }
        }
        if let Some(p) = k.grip() {
            let point = project(p, img, cam);
            ui.painter()
                .circle_stroke(point, 6., Stroke::new(1.7, Color32::WHITE));
        }
        if !ui.input(|i| i.pointer.primary_down()) {
            self.rig_ui.drag = None;
            k.release();
        }
        self.scene.dirty();
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn row(name: &str, parent: Option<usize>) -> JointRow {
        JointRow {
            name: name.into(),
            parent,
            position: [0.; 3],
        }
    }
    #[test]
    fn hierarchy_selection_identity_survives_search_and_collapse() {
        let j = [
            row("Hips", None),
            row("Arm", Some(0)),
            row("Hand", Some(1)),
            row("Index1", Some(2)),
            row("Leg", Some(0)),
        ];
        let collapsed = BTreeSet::from([2]);
        let ids = |f: &str| {
            tree_rows(&j, f, &collapsed)
                .iter()
                .map(|r| r.0)
                .collect::<Vec<_>>()
        };
        assert_eq!(ids(""), vec![0, 1, 2, 4]);
        assert_eq!(ids("INDEX"), vec![0, 1, 2, 3]);
        assert!(ids("Missing").is_empty());
    }
    #[test]
    fn malformed_parent_falls_back_to_root_and_never_panics() {
        let j = [
            row("Root", None),
            row("Detached", Some(9)),
            row("Self", Some(2)),
        ];
        assert_eq!(tree_rows(&j, "", &BTreeSet::new()).len(), 3);
    }
}

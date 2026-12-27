//! Contextual reference, drawn entirely by egui on demand. No simulation or GPU readback.
use eframe::egui::{self, Color32, RichText, Stroke};

#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Field {
    Damping,
    Frequency,
    Travel,
    Water,
    Drying,
    Pressure,
    Width,
    Stiffness,
}
use Field::*;
const SIGNAL: Color32 = Color32::from_rgb(229, 178, 119);
const QUIET: Color32 = Color32::from_rgb(157, 171, 182);
impl Field {
    pub fn title(self) -> &'static str {
        match self {
            Damping => "Damping ratio",
            Frequency => "Natural frequency",
            Travel => "Displacement limit",
            Water => "Water load",
            Drying => "Drying half-life",
            Pressure => "Contact pressure",
            Width => "Band width",
            Stiffness => "Band stiffness",
        }
    }
    fn info(self) -> (&'static str, &'static str, &'static str) {
        match self {
        Damping=>("Dissipates motion after the input stops. Higher damping means less overshoot.", "0.25–0.95 · unitless", "Normalized oscillator at 4 Hz · 0 to 0.6 s"),
        Frequency=>("Raises or lowers the zone’s natural oscillation rate. Higher values cycle faster.", "2–8.5 Hz", "One second of ideal, undamped motion"),
        Travel=>("Limits local deformation of this zone. It does not change the mesh scale.", "1–30 mm", "Allowed excursion around rest · ±30 mm scale"),
        Water=>("Adds surface water. Skin reflects a film; absorbent cloth also darkens. This is not a fluid or contact-transfer solver.", "0–1 · dry to saturated", "Supplied load · dry to saturated"),
        Drying=>("Halves the remaining surface load after each interval. At zero, drying is off.", "0–120 s · 0 disables drying", "Remaining fraction · 0 to 120 s"),
        Pressure=>("Sets the inward load per unit area. Doubling pressure at a fixed area doubles prescribed contact force.", "0–12,000 Pa", "Applied pressure · 0 to 12 kPa"),
        Width=>("Sets the axial width of the cuff. A wider band spreads contact over more of the calf.", "8–55 mm", "Band footprint · width to scale on a 90 mm section"),
        Stiffness=>("Tension is stiffness times elastic strain. Increasing stiffness raises tension at the same stretch.", "5–100 N per unit strain", "Tension versus strain · 0 to 50%, 0 to 50 N")
    }
    }
    fn format(self, x: f64) -> String {
        match self {
            Travel => format!("{:.1} mm", 1000. * x),
            Width => format!("{x:.0} mm"),
            Frequency => format!("{x:.2} Hz"),
            Drying => format!("{x:.1} s"),
            Pressure => format!("{x:.0} Pa"),
            Stiffness => format!("{x:.0} N"),
            _ => format!("{x:.2}"),
        }
    }
    fn detail(self) -> &'static str {
        match self{
        Damping|Frequency|Travel=>"Tissue solver · changes apply to the selected zone. The oscillator diagram is illustrative, not a measured tissue trace. For a real trace, run a pulse in Experiments.",
        Water|Drying=>"Materials / Water · select Wet field to inspect the shader’s film, uptake and bead channels; return to Lit for the final material.",
        Pressure=>"Experiments / Contact pressure · choose a target zone and area, then Run. Export the recorded response from the results pane.",
        Width|Stiffness=>"Elastic Band Lab · tighten, move the band, then release. Hide the mesh to inspect the residual groove without removing its load."
    }
    }
}
#[derive(Clone, Copy)]
pub(crate) struct Reading {
    pub field: Field,
    pub value: f64,
    pub default: f64,
}
fn pin_id() -> egui::Id {
    egui::Id::unique("rabbit.field-guide.pin")
}
fn draw(ui: &mut egui::Ui, r: Reading, expanded: bool) {
    let (what, range, scale) = r.field.info();
    ui.set_max_width(264.);
    ui.label(RichText::new(r.field.title()).strong().size(16.));
    ui.label(what);
    let (rect, _) = ui.allocate_exact_size(
        egui::vec2(ui.available_width().min(260.), 52.),
        egui::Sense::hover(),
    );
    let p = ui.painter().with_clip_rect(rect);
    let bg = Color32::from_rgb(26, 31, 34);
    let base = Stroke::new(1., Color32::from_rgb(75, 84, 89));
    p.rect_filled(rect, 1., bg);
    let area = rect.shrink(5.);
    let pt = |x: f32, y: f32| {
        egui::pos2(
            area.left() + area.width() * x,
            area.bottom() - area.height() * y,
        )
    };
    let signal = Stroke::new(1.7, SIGNAL);
    let v = r.value as f32;
    match r.field {
        Damping | Frequency | Drying | Stiffness => {
            let y = |x: f32| match r.field {
                Damping => {
                    let z = v.clamp(0.01, 0.99);
                    let wt = std::f32::consts::TAU * 4. * x * 0.6;
                    let d = (1. - z * z).sqrt();
                    0.5 + 0.46 * (-z * wt).exp() * ((wt * d).cos() + z / d * (wt * d).sin())
                }
                Frequency => 0.5 + 0.45 * (std::f32::consts::TAU * v * x).cos(),
                Drying => {
                    if v > 0. {
                        (-120. * x / v).exp2()
                    } else {
                        1.
                    }
                }
                _ => v * x / 100.,
            };
            p.line_segment([pt(0., 0.), pt(1., 0.)], base);
            if matches!(r.field, Damping | Frequency) {
                p.line_segment([pt(0., 0.5), pt(1., 0.5)], base);
            }
            p.add(egui::Shape::line(
                (0..=96)
                    .map(|i| {
                        let x = i as f32 / 96.;
                        pt(x, y(x))
                    })
                    .collect(),
                signal,
            ));
        }
        Travel | Width => {
            let w = if r.field == Travel { v / 0.03 } else { v / 90. };
            p.line_segment([pt(0., 0.5), pt(1., 0.5)], base);
            let l = 0.5 - w * 0.5;
            let h = 0.5 + w * 0.5;
            p.rect_filled(
                egui::Rect::from_two_pos(pt(l, 0.21), pt(h, 0.79)),
                0.,
                Color32::from_rgb(86, 70, 53),
            );
            for x in [l, h] {
                p.line_segment([pt(x, 0.17), pt(x, 0.83)], signal);
            }
            p.line_segment([pt(0.5, 0.06), pt(0.5, 0.94)], base);
        }
        Water | Pressure => {
            let f = if r.field == Pressure { v / 12000. } else { v };
            p.line_segment([pt(0., 0.5), pt(1., 0.5)], base);
            p.line_segment([pt(0., 0.5), pt(f, 0.5)], Stroke::new(4., SIGNAL));
            for i in 0..=4 {
                let x = i as f32 / 4.;
                p.line_segment([pt(x, 0.26), pt(x, 0.39)], base);
            }
            p.circle_filled(pt(f, 0.5), 3.7, SIGNAL);
        }
    }
    ui.label(RichText::new(scale).small().color(QUIET));
    ui.horizontal_wrapped(|ui| {
        ui.strong(r.field.format(r.value));
        ui.weak(format!("Default {}", r.field.format(r.default)));
    });
    ui.label(RichText::new(range).small());
    if expanded {
        ui.separator();
        ui.label(r.field.detail());
        let doc = match r.field {
            Width | Stiffness => "elastic-band.md",
            Water | Drying => "surface-water.md",
            _ => "anatomical-diagnostics.md",
        };
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../docs")
            .join(doc);
        if ui
            .button("Copy reference file path")
            .on_hover_text(doc)
            .clicked()
        {
            ui.ctx().copy_text(root.display().to_string());
        }
    } else {
        ui.weak("Click ? to keep this guide open");
    }
}
pub(crate) fn hint(ui: &mut egui::Ui, field: Field, value: f64, default: f64) {
    let r = Reading {
        field,
        value,
        default,
    };
    let response = ui
        .add(
            egui::Button::new(RichText::new("?").color(QUIET).strong())
                .min_size(egui::vec2(23., 23.))
                .frame_when_inactive(false),
        )
        .accessible_name(format!("Help: {}", field.title()));
    let response = if field == Field::Damping {
        crate::ux_smoke::tag(response, "help:damping")
    } else {
        response
    };
    // A deliberate question affordance should respond immediately. Ordinary controls
    // retain egui's delayed tooltips. Do not fetch a texture or poll the solver here.
    let pinned = ui.ctx().data(|d| {
        d.get_temp::<Reading>(pin_id())
            .is_some_and(|p| p.field == field)
    });
    if response.hovered() && !response.clicked() && !pinned {
        egui::Tooltip::for_widget(&response).show(|ui| {
            if field == Field::Damping {
                crate::ux_smoke::mark(ui.ctx(), "hovered");
            }
            draw(ui, r, false);
        });
    }
    let open = response.clicked();
    ui.ctx().data_mut(|d| {
        if open
            || d.get_temp::<Reading>(pin_id())
                .is_some_and(|p| p.field == field)
        {
            d.insert_temp(pin_id(), r);
        }
    });
}
pub(crate) fn pinned(ctx: &egui::Context) {
    let Some(r) = ctx.data(|d| d.get_temp::<Reading>(pin_id())) else {
        return;
    };
    let mut open = true;
    crate::ux_smoke::mark(ctx, "pinned");
    egui::Window::new("Field guide")
        .id(pin_id().with("window"))
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .default_width(264.)
        .default_pos(egui::pos2(330., 108.))
        .show(ctx, |ui| draw(ui, r, true));
    if !open {
        ctx.data_mut(|d| d.remove::<Reading>(pin_id()));
    }
}

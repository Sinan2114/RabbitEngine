//! Compact viewport mode selector and legends for the actual render outputs.
use crate::scene::Asset;
use eframe::egui::{self, Color32, RichText, Stroke};
use rabbit_render::MaterialChannel::{self, *};

const RENDER: [MaterialChannel; 11] = [
    Lit,
    BaseColor,
    Diffuse,
    Specular,
    Roughness,
    Metallic,
    WorldNormal,
    SkinMask,
    ShadowVisibility,
    WetField,
    HairTangent,
];
const SIMULATION: [MaterialChannel; 3] = [TissueTransfer, AnatomyGrid, ClothDisplacement];

pub(super) fn available(ch: MaterialChannel, asset: Asset, hair: bool) -> bool {
    match ch {
        TissueTransfer | AnatomyGrid => asset != Asset::Cc0,
        ClothDisplacement => asset == Asset::LocalSample,
        HairTangent => hair,
        _ => true,
    }
}

pub(super) fn label(ch: MaterialChannel) -> &'static str {
    match ch {
        Lit => "Lit",
        BaseColor => "Material color",
        Diffuse => "Diffuse light",
        Specular => "Specular light",
        Roughness => "Surface roughness",
        Metallic => "Metallic mask",
        WorldNormal => "World normals",
        SkinMask => "Skin mask",
        ShadowVisibility => "Key shadow",
        WetField => "Water field",
        HairTangent => "Hair direction",
        TissueTransfer => "Tissue displacement",
        ClothDisplacement => "Cloth displacement",
        AnatomyGrid => "Body zone grid",
    }
}

const fn description(ch: MaterialChannel) -> &'static str {
    match ch {
        Lit => {
            "Combined shaded material: color, lights, shadow, surface highlights and skin diffusion when enabled. Use this to judge appearance, not to measure tissue mechanics."
        }
        BaseColor => {
            "Surface pigment after texture sampling and wetness darkening, before the studio lights. This is not a map of fat, blood flow or muscle."
        }
        Diffuse => {
            "Diffuse lighting contribution before screen-space skin diffusion; includes tint and key shadows. Bounded by x/(1+x), so brightness is relative rather than calibrated radiance."
        }
        Specular => {
            "Reflected lighting and material highlights, including the procedural water layer. Bounded by x/(1+x); a bright highlight is not a wetness, pressure or tissue measurement."
        }
        Roughness => {
            "Effective surface microfacet roughness from the material and water. Zero is smooth and reflective; one produces broad highlights. It is not a stiffness or skin friction coefficient."
        }
        Metallic => {
            "Material metallic factor, from zero (dielectric) to one (metal). Skin, ordinary fat and cloth are dielectrics; this is not physical tissue density."
        }
        WorldNormal => {
            "Shading normal in world space, including normal maps and enabled microdetail. RGB encode X/Y/Z from -1 to +1. Excellent for seams and artifacts, not tissue strain."
        }
        SkinMask => {
            "White marks material tagged as skin; black marks other materials. A shader classification, not a medical segmentation or layer thickness measurement."
        }
        ShadowVisibility => {
            "Fraction of key-light visibility from the actual shadow map; black means occluded and white means visible. Fill and rim illumination may still illuminate dark areas. Shadows off means fully visible."
        }
        WetField => {
            "Red = exposed water-film coverage, green = absorbed textile water, blue = bead/run height (clamped at 1.4 mm). Procedural water appearance, not measured sweat volume or a contact-transfer solver."
        }
        HairTangent => {
            "Hair-ribbon longitudinal direction in world space; RGB encode X/Y/Z from -1 to +1. Other materials are dark. This tests hair orientation, not force, stretch or density."
        }
        TissueTransfer => {
            "Magnitude of the weighted tissue displacement vector transferred onto the visible surface after skinning. Fixed scale 0–20 mm; values beyond 20 mm clip. No sign or strain information. Pressure and load are separate experiment results."
        }
        ClothDisplacement=>"Actual LocalSample top displacement from the skeletal base pose: 0–20+ mm. Not tissue motion; neutral dark marks other materials. Measured local cloth collision residuals in Model inspector.",
        AnatomyGrid => {
            "Broad solver transfer-weight zones on the visible surface with a 5 cm reference-coordinate grid. Colors blend with shared weights and lighting. This is not a map of internal muscles or fat; private-model clothing topology is retained."
        }
    }
}

pub(super) fn picker(
    ui: &mut egui::Ui,
    id: &'static str,
    channel: &mut MaterialChannel,
    asset: Asset,
    hair: bool,
) {
    if !available(*channel, asset, hair) {
        *channel = Lit;
    }
    let selected = *channel;
    let combo = egui::ComboBox::from_id_salt((id, "channel"))
        .selected_text(label(selected))
        .width(138.)
        .height(545.)
        .show_ui(ui, |ui| {
            ui.spacing_mut().interact_size.y = 18.;
            ui.spacing_mut().button_padding.y = 2.;
            ui.spacing_mut().item_spacing.y = 2.;
            for (name, list) in [
                ("Render channels", RENDER.as_slice()),
                ("Simulation diagnostics", SIMULATION.as_slice()),
            ] {
                ui.label(RichText::new(name).small().strong());
                for &ch in list {
                    let supported = available(ch, asset, hair);
                    ui.add_enabled_ui(supported, |ui| {
                        ui.selectable_value(channel, ch, label(ch))
                            .on_hover_text(description(ch));
                    })
                    .response
                    .on_disabled_hover_text(if ch == HairTangent {
                        "Enable the procedural groom first"
                    } else {
                        "Use the anatomy model or a LocalAsset model for this channel"
                    });
                }
                if name == "Render channels" {
                    ui.separator();
                }
            }
            ui.separator();
            ui.weak("Pressure: see Experiments. No strain image.");
        });
    crate::ux_smoke::tag(
        combo.response,
        if id == "view.B" {
            "selector B"
        } else {
            "selector A"
        },
    );
    let key = egui::Id::unique((id, "channel help"));
    let response = ui
        .add(egui::Button::new("?").frame_when_inactive(false))
        .accessible_name(format!("Help: {}", label(*channel)))
        .on_hover_ui(|ui| help(ui, *channel));
    let mut open = ui.ctx().data(|d| d.get_temp::<bool>(key)).unwrap_or(false);
    if response.clicked() {
        open = !open;
    }
    if open {
        egui::Window::new("Viewport channel")
            .id(key.with("window"))
            .open(&mut open)
            .default_width(282.)
            .resizable(false)
            .collapsible(false)
            .show(ui.ctx(), |ui| help(ui, *channel));
    }
    ui.ctx().data_mut(|d| d.insert_temp(key, open));
}

fn help(ui: &mut egui::Ui, ch: MaterialChannel) {
    ui.set_max_width(282.);
    ui.label(RichText::new(label(ch)).strong());
    legend(ui, ch);
    ui.separator();
    ui.label(description(ch));
}

fn swatch(ui: &mut egui::Ui, linear: [f32; 3], text: &str) {
    let rgb = linear.map(|v| {
        ((if v <= 0.0031308 {
            12.92 * v
        } else {
            1.055 * v.powf(1. / 2.4) - 0.055
        }) * 255.)
            .round() as u8
    });
    let (r, _) = ui.allocate_exact_size(egui::vec2(11., 11.), egui::Sense::hover());
    ui.painter()
        .rect_filled(r, 1., Color32::from_rgb(rgb[0], rgb[1], rgb[2]));
    ui.painter().rect_stroke(
        r,
        1.,
        Stroke::new(0.7, ui.visuals().widgets.noninteractive.bg_stroke.color),
        egui::StrokeKind::Inside,
    );
    ui.label(RichText::new(text).small());
}

pub(super) fn legend(ui: &mut egui::Ui, ch: MaterialChannel) {
    match ch {
        TissueTransfer | ClothDisplacement => {
            ui.horizontal_wrapped(|ui| {
                swatch(ui, [0.015, 0.12, 0.36], "0 mm");
                swatch(ui, [0.93, 0.46, 0.025], "10 mm");
                swatch(ui, [0.8, 0.025, 0.01], "20+ mm");
            })
            .response
        }
        AnatomyGrid => {
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("5 cm reference grid").small());
                swatch(ui, [0.77, 0.51, 0.19], "Torso");
                swatch(ui, [0.24, 0.55, 0.40], "Abdomen");
                swatch(ui, [0.45, 0.31, 0.65], "Hip");
                swatch(ui, [0.20, 0.41, 0.64], "Leg");
                swatch(ui, [0.15, 0.60, 0.61], "Arm");
            })
            .response
        }
        WetField => {
            ui.horizontal_wrapped(|ui| {
                swatch(ui, [1., 0., 0.], "Film 0–1");
                swatch(ui, [0., 1., 0.], "Uptake 0–1");
                swatch(ui, [0., 0., 1.], "Height 0–1.4 mm");
            })
            .response
        }
        Roughness | Metallic | SkinMask | ShadowVisibility => {
            ui.horizontal_wrapped(|ui| {
                let (lo, hi) = match ch {
                    Roughness => ("0 Smooth", "1 Rough"),
                    Metallic => ("0 Dielectric", "1 Metal"),
                    SkinMask => ("0 Other", "1 Skin"),
                    _ => ("0 Shadow", "1 Visible"),
                };
                swatch(ui, [0.; 3], lo);
                swatch(ui, [1.; 3], hi);
            })
            .response
        }
        WorldNormal | HairTangent => {
            ui.horizontal_wrapped(|ui| {
                swatch(ui, [1., 0., 0.], "R → X");
                swatch(ui, [0., 1., 0.], "G → Y");
                swatch(ui, [0., 0., 1.], "B → Z");
                ui.label(RichText::new("−1 to +1").small());
            })
            .response
        }
        Lit => ui.label(RichText::new("Final shading").small().weak()),
        BaseColor => ui.label(RichText::new("Unlit surface pigment").small().weak()),
        Diffuse => ui.label(
            RichText::new("Diffuse contribution · relative light")
                .small()
                .weak(),
        ),
        Specular => ui.label(RichText::new("Highlights · relative light").small().weak()),
    };
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn mode_groups_cover_each_channel_once() {
        let modes: Vec<_> = RENDER.into_iter().chain(SIMULATION).collect();
        assert_eq!(modes.len(), ClothDisplacement as usize + 1);
        for (i, &mode) in modes.iter().enumerate() {
            assert!(!modes[..i].contains(&mode));
            assert!(!label(mode).is_empty());
            assert!(!description(mode).is_empty());
        }
    }
    #[test]
    fn unavailable_diagnostic_modes_are_excluded() {
        assert!(!available(TissueTransfer, Asset::Cc0, false));
        assert!(available(TissueTransfer, Asset::Anatomy, false));
        assert!(!available(HairTangent, Asset::LegacyModel, false));
        assert!(available(HairTangent, Asset::LegacyModel, true));
        assert!(!available(ClothDisplacement, Asset::LegacyModel, false));
        assert!(available(ClothDisplacement, Asset::LocalSample, false));
    }
}

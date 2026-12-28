//! Local GPU render service. No simulation/game dependency, IPC or per-frame index upload.
use glam::{Mat4, Vec3};
use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use std::{error::Error, fs::File, io::BufWriter, path::Path, sync::mpsc};
use wgpu::util::DeviceExt;

pub type RenderResult<T> = Result<T, Box<dyn Error + Send + Sync>>;
const COLOR: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8UnormSrgb;
const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
#[derive(Clone, Copy, Debug)]
pub struct Camera {
    pub eye: [f32; 3],
    pub target: [f32; 3],
    pub up: [f32; 3],
    pub vertical_span_m: f32,
    pub near_m: f32,
    pub far_m: f32,
}
/// Rigid actor placement in a stationary world. Physical/retargeted mesh data
/// remains actor-local; GPU placement applies only when explicitly requested.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ScenePlacement {
    translation_m: [f32; 2],
    yaw_rad: f32,
}
impl ScenePlacement {
    pub fn new(translation_m: [f32; 2], yaw_rad: f32) -> RenderResult<Self> {
        if translation_m
            .iter()
            .any(|v| !v.is_finite() || v.abs() > 64.)
            || !yaw_rad.is_finite()
        {
            return Err("invalid scene placement (finite XZ within ±64 m)".into());
        }
        // Keep an exact zero yaw for the default/identity rendering path.
        let yaw_rad = if yaw_rad.abs() <= std::f32::consts::PI {
            yaw_rad
        } else {
            (yaw_rad + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU)
                - std::f32::consts::PI
        };
        Ok(Self {
            translation_m,
            yaw_rad,
        })
    }
    pub fn translation_m(self) -> [f32; 2] {
        self.translation_m
    }
    pub fn yaw_rad(self) -> f32 {
        self.yaw_rad
    }
    pub fn is_identity(self) -> bool {
        self == Self::default()
    }
    pub fn world_vector(self, p: [f32; 3]) -> [f32; 3] {
        let (s, c) = self.yaw_rad.sin_cos();
        [c * p[0] + s * p[2], p[1], -s * p[0] + c * p[2]]
    }
    pub fn local_vector(self, p: [f32; 3]) -> [f32; 3] {
        let (s, c) = self.yaw_rad.sin_cos();
        [c * p[0] - s * p[2], p[1], s * p[0] + c * p[2]]
    }
    pub fn world_point(self, p: [f32; 3]) -> [f32; 3] {
        let [x, y, z] = self.world_vector(p);
        [x + self.translation_m[0], y, z + self.translation_m[1]]
    }
    pub fn local_point(self, p: [f32; 3]) -> [f32; 3] {
        self.local_vector([
            p[0] - self.translation_m[0],
            p[1],
            p[2] - self.translation_m[1],
        ])
    }
    /// Raycast or mounted instrument against actor-local geometry using a
    /// world camera. Unlike rendering, picking must enter the local frame.
    pub fn camera_to_local(self, c: Camera) -> Camera {
        if self.is_identity() {
            return c;
        }
        Camera {
            eye: self.local_point(c.eye),
            target: self.local_point(c.target),
            up: self.local_vector(c.up),
            ..c
        }
    }
    fn uniform(self) -> [f32; 4] {
        let (s, c) = self.yaw_rad.sin_cos();
        [self.translation_m[0], self.translation_m[1], s, c]
    }
}
#[derive(Clone, Copy, Debug)]
pub struct Dielectric {
    pub linear_albedo: [f32; 3],
    pub perceptual_roughness: f32,
    pub f0: f32,
    pub skin_diffusion: bool,
}
impl Default for Dielectric {
    fn default() -> Self {
        Self {
            linear_albedo: [0.59, 0.279, 0.184],
            perceptual_roughness: 0.53,
            f0: 0.028,
            skin_diffusion: true,
        }
    }
}
#[derive(Clone, Copy, bytemuck::Pod, bytemuck::Zeroable)]
#[repr(C)]
struct Uniforms {
    vp: [[f32; 4]; 4],
    eye_roughness: [f32; 4],
    base_reflectance: [f32; 4],
    scatter: [f32; 4],
    light_vp: [[f32; 4]; 4],
    shadow: [f32; 4],
    wet: [f32; 4],
    wet_spot: [f32; 4],
    display: [f32; 4],
    // Parallel orthographic rays share one world-space direction towards the eye.
    ortho_to_eye: [f32; 4],
    // Actor translation XZ, sine/cosine of world yaw; ground is never transformed.
    actor_placement: [f32; 4],
}
impl Camera {
    fn uniforms(self, aspect: f32, m: Dielectric) -> RenderResult<Uniforms> {
        let eye = Vec3::from_array(self.eye);
        let target = Vec3::from_array(self.target);
        let up = Vec3::from_array(self.up);
        if !eye.is_finite()
            || !target.is_finite()
            || !up.is_finite()
            || (target - eye).cross(up).length_squared() < 1e-10
            || !self.vertical_span_m.is_finite()
            || self.vertical_span_m <= 0.0
            || !(self.near_m > 0.0 && self.far_m > self.near_m && self.far_m.is_finite())
            || !m.linear_albedo.iter().all(|x| (0.0..=1.0).contains(x))
            || !(0.02..=1.0).contains(&m.perceptual_roughness)
            || !(0.0..=1.0).contains(&m.f0)
        {
            return Err("invalid camera or material".into());
        }
        let h = self.vertical_span_m * 0.5;
        let w = h * aspect;
        let vp = Mat4::orthographic_rh(-w, w, -h, h, self.near_m, self.far_m)
            * Mat4::look_at_rh(eye, target, up.normalize());
        let to_eye = (eye - target).normalize();
        Ok(Uniforms {
            vp: vp.to_cols_array_2d(),
            eye_roughness: [eye.x, eye.y, eye.z, m.perceptual_roughness],
            base_reflectance: [
                m.linear_albedo[0],
                m.linear_albedo[1],
                m.linear_albedo[2],
                m.f0,
            ],
            scatter: [0.; 4],
            light_vp: Mat4::IDENTITY.to_cols_array_2d(),
            shadow: [0.; 4],
            wet: [0.; 4],
            wet_spot: [0.; 4],
            display: [0.; 4],
            ortho_to_eye: [to_eye.x, to_eye.y, to_eye.z, 0.],
            actor_placement: ScenePlacement::default().uniform(),
        })
    }
}
/// Opt-in regional shader profiles for a neutral, unclothed skin surface.
/// These are appearance presets, not anatomical labels, pressures or tissue data.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SkinRegion {
    General,
    Flexion,
    Forearm,
}

/// Smooth per-vertex masks for the three original regional skin profiles.
/// Each weight must be finite in 0..=1 and their sum must not exceed one.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SkinRegionWeights {
    pub general: f32,
    pub forearm: f32,
    pub flexion: f32,
}
impl SkinRegionWeights {
    pub const NONE: Self = Self {
        general: 0.,
        forearm: 0.,
        flexion: 0.,
    };
    pub const GENERAL: Self = Self {
        general: 1.,
        ..Self::NONE
    };
    pub const FOREARM: Self = Self {
        forearm: 1.,
        ..Self::NONE
    };
    pub const FLEXION: Self = Self {
        flexion: 1.,
        ..Self::NONE
    };

    fn array(self) -> [f32; 3] {
        [self.general, self.forearm, self.flexion]
    }
}
impl From<SkinRegion> for SkinRegionWeights {
    fn from(value: SkinRegion) -> Self {
        match value {
            SkinRegion::General => Self::GENERAL,
            SkinRegion::Forearm => Self::FOREARM,
            SkinRegion::Flexion => Self::FLEXION,
        }
    }
}

/// Artistic lateral diffusion profiles, not measured skin thickness or anatomy.
/// Importers must opt in on validated skin and explicitly choose the region.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SkinScatteringProfile {
    Body,
    Face,
    Ear,
}

/// Smooth masks of profile strength. Finite [0,1] values sum to at most one.
/// Zero retains the current legacy shader. These are not measured coefficients.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SkinScatteringWeights {
    pub body: f32,
    pub face: f32,
    pub ear: f32,
}
impl SkinScatteringWeights {
    pub const NONE: Self = Self {
        body: 0.,
        face: 0.,
        ear: 0.,
    };
    pub const BODY: Self = Self {
        body: 1.,
        ..Self::NONE
    };
    pub const FACE: Self = Self {
        face: 1.,
        ..Self::NONE
    };
    pub const EAR: Self = Self {
        ear: 1.,
        ..Self::NONE
    };
    fn array(self) -> [f32; 3] {
        [self.body, self.face, self.ear]
    }
}
impl From<SkinScatteringProfile> for SkinScatteringWeights {
    fn from(value: SkinScatteringProfile) -> Self {
        match value {
            SkinScatteringProfile::Body => Self::BODY,
            SkinScatteringProfile::Face => Self::FACE,
            SkinScatteringProfile::Ear => Self::EAR,
        }
    }
}

/// Frozen per-vertex palette for multiple surface materials in a single draw.
#[derive(Clone, Copy, Debug, bytemuck::Pod, bytemuck::Zeroable)]
#[repr(C)]
pub struct VertexMaterial {
    base_roughness: [f32; 4],
    props: [f32; 4],
    regional_skin: [f32; 3],
    // Body/face/ear lateral-scatter masks and independent fabric strength.
    optical_quality: [f32; 4],
}
impl VertexMaterial {
    pub fn new(base: [f32; 3], roughness: f32, metallic: f32, skin: bool) -> Self {
        Self {
            base_roughness: [base[0], base[1], base[2], roughness],
            props: [0.028, metallic, if skin { 1. } else { 0. }, 1.],
            regional_skin: [0.; 3],
            optical_quality: [0.; 4],
        }
    }
    /// glTF metallic-roughness factors; texture channels are multiplied in the shader. glTF core dielectric F0=0.04.
    pub fn gltf(base: [f32; 3], roughness_factor: f32, metallic_factor: f32, skin: bool) -> Self {
        Self {
            base_roughness: [base[0], base[1], base[2], roughness_factor],
            props: [0.04, metallic_factor, if skin { 1. } else { 0. }, 1.],
            regional_skin: [0.; 3],
            optical_quality: [0.; 4],
        }
    }
    /// Fiber ribbon material: tangent-aligned dual highlight lobes. This is
    /// a distinct material kind from skin and ordinary dielectric surfaces.
    pub fn hair(base: [f32; 3], roughness: f32) -> Self {
        Self {
            base_roughness: [base[0], base[1], base[2], roughness],
            props: [0.046, 0., 2., 1.],
            regional_skin: [0.; 3],
            optical_quality: [0.; 4],
        }
    }
    /// Opt-in refined long-hair look; legacy card hair keeps its exact lobes.
    pub fn with_fine_hair_look(mut self) -> Self {
        if self.props[2] == 2.0 {
            self.props[2] = 2.2;
        }
        self
    }
    /// Mark a nonmetallic absorbent textile explicitly. Eyes, enamel, hardware
    /// and hair must never inherit the fabric wet response by accident.
    pub fn as_fabric(mut self) -> Self {
        self.props[2] = 3.;
        self.regional_skin = [0.; 3];
        self.optical_quality = [0.; 4];
        self
    }
    /// Contact-conditioned skin: signed normalized compression/outward relief
    /// share the continuous skin-kind interval, never altering other kinds.
    /// This modifies appearance only; the geometry comes from the solver.
    pub fn with_tissue_contact(mut self, compression: f32, relief: f32) -> Self {
        if self.props[2] == 1. {
            self.props[2] = 1. + 0.4 * compression.clamp(0., 1.) - 0.35 * relief.clamp(0., 1.);
            if self.props[2] != 1. {
                self.regional_skin = [0.; 3];
                self.optical_quality = [0.; 4];
            }
        }
        self
    }
    /// Opt-in close-up fixture look. The signed skin-contact kind remains
    /// available, while existing skin and textile materials stay unchanged.
    pub fn with_contact_lab_look(mut self) -> Self {
        if (0.65..=1.4).contains(&self.props[2]) {
            self.props[2] += 4.;
            self.regional_skin = [0.; 3];
            self.optical_quality = [0.; 4];
        } else if self.props[2] == 3. {
            self.props[2] = 6.;
            self.optical_quality = [0.; 4];
        }
        self
    }
    /// Original textile/skin backing maps are retained. The character detail
    /// layer is resolved in bind/UV space; all other material classes opt out.
    pub fn with_character_detail(mut self) -> Self {
        self.props[2] = if self.props[2] == 1. {
            7.
        } else if self.props[2] == 3. {
            8.
        } else {
            self.props[2]
        };
        self
    }
    /// Explicit opt-in; the supplied eye atlas is a disc projection with a known iris center.
    /// No generic eyelet, metal or enamel part is treated as cornea.
    pub fn as_disc_eye(mut self, right: bool) -> Self {
        self.props[2] = if right { 9. } else { 10. };
        self.regional_skin = [0.; 3];
        self.optical_quality = [0.; 4];
        self
    }
    /// Opt in to one regional microtexture/strain-driven wrinkle profile.
    /// The renderer uses the same fixed material reference as the base maps.
    /// RenderOptions::micro_normal is the master switch; changing this palette
    /// does not modify the source texture, material kind or surface geometry.
    pub fn with_regional_skin_wrinkles(self, region: SkinRegion) -> Self {
        self.with_regional_skin_weights(region.into())
    }

    /// Blend profiles without changing/repacking material tags. Unsupported
    /// classes, including signed contact-fixture materials, remain unchanged.
    pub fn with_regional_skin_weights(mut self, weights: SkinRegionWeights) -> Self {
        if self.supports_regional_skin() {
            self.regional_skin = weights.array();
        }
        self
    }

    /// Opt in to normalized depth-aware skin diffusion on an explicit skin
    /// material. The existing Dielectric::skin_diffusion remains the master.
    pub fn with_skin_scattering_profile(self, profile: SkinScatteringProfile) -> Self {
        self.with_skin_scattering_weights(profile.into())
    }

    /// Mask blend with independently validated [0,1] component weights.
    /// No texture, skinning, tissue simulation or contact tag changes.
    pub fn with_skin_scattering_weights(mut self, weights: SkinScatteringWeights) -> Self {
        if self.supports_regional_skin() {
            self.optical_quality[..3].copy_from_slice(&weights.array());
        }
        self
    }

    /// Opt-in UV-aligned artistic directional textile roughness/BRDF.
    /// Strength must be finite in 0..=1; zero keeps the original response.
    /// Only regular textile and character knit support the new lobe; UV
    /// charts with no tangent will fall back to the original isotropic response.
    pub fn with_directional_fabric(mut self, strength: f32) -> Self {
        if self.supports_directional_fabric() {
            self.optical_quality[3] = strength;
        }
        self
    }

    fn supports_directional_fabric(&self) -> bool {
        self.props[3] == 1. && matches!(self.props[2], 3. | 8.)
    }

    fn supports_regional_skin(&self) -> bool {
        self.props[3] == 1. && matches!(self.props[2], 1. | 7.)
    }

    pub fn inherited() -> Self {
        Self {
            base_roughness: [0.; 4],
            props: [0.; 4],
            regional_skin: [0.; 3],
            optical_quality: [0.; 4],
        }
    }
    fn valid(&self) -> bool {
        let weights_valid = self.regional_skin.iter().all(|w| (0.0..=1.0).contains(w))
            && self.regional_skin.iter().sum::<f32>() <= 1.000_001
            && (self.supports_regional_skin() || self.regional_skin == [0.; 3]);
        let optical_valid = self.optical_quality.iter().all(|w| (0.0..=1.0).contains(w))
            && self.optical_quality[..3].iter().sum::<f32>() <= 1.000_001
            && (self.supports_regional_skin() || self.optical_quality[..3] == [0.; 3])
            && (self.supports_directional_fabric() || self.optical_quality[3] == 0.);
        optical_valid
            && weights_valid
            && (self.props[3] == 0.
                || (self.base_roughness[..3]
                    .iter()
                    .all(|v| (0.0..=1.0).contains(v))
                    && (0.0..=1.).contains(&self.base_roughness[3])
                    && self.props[..2].iter().all(|v| (0.0..=1.0).contains(v))
                    && ([0., 2., 2.2, 3., 6., 7., 8., 9., 10.].contains(&self.props[2])
                        || (0.65..=1.4).contains(&self.props[2])
                        || (4.64..=5.41).contains(&self.props[2]))
                    && self.props[3] == 1.))
    }
}
/// Source geometry is copied once. Buffers for positions and normals persist between snapshots.
pub struct BoundSurface {
    topology: SurfaceTopology,
    indices: wgpu::Buffer,
    positions: wgpu::Buffer,
    normals: wgpu::Buffer,
    reference: wgpu::Buffer,
    palette: wgpu::Buffer,
    uv: wgpu::Buffer,
    maps: std::sync::Arc<wgpu::BindGroup>,
    reference_init: std::sync::Once,
}
struct GpuTimer {
    queries: wgpu::QuerySet,
    resolve: wgpu::Buffer,
    read: wgpu::Buffer,
}
pub struct OffscreenRenderer {
    device: wgpu::Device,
    queue: wgpu::Queue,
    pipeline: wgpu::RenderPipeline,
    uniform: wgpu::Buffer,
    view_binding: wgpu::BindGroup,
    studio_binding: wgpu::BindGroup,
    default_maps: std::sync::Arc<wgpu::BindGroup>,
    image: wgpu::Texture,
    color_view: wgpu::TextureView,
    retain_depth: bool,
    depth_view: wgpu::TextureView,
    skin: skin::SkinPass,
    shadow: shadow::ShadowPass,
    timer: Option<GpuTimer>,
    width: u32,
    height: u32,
    adapter: wgpu::AdapterInfo,
    instance: wgpu::Instance,
    adapter_handle: wgpu::Adapter,
}
mod gpu;
pub mod knit;
mod pbr;
pub use pbr::{
    linear_to_srgb, next_mip, srgb_to_linear, ImageRgba8, MapSemantic, MaterialChannel, PbrAtlas,
    PbrVertex, RenderOptions, StudioLight, UvTransform, WetSurface, WrapMode,
};
mod present;
mod resize;
mod shadow;
mod studio;
pub use studio::DisplayLook;
mod skin;
pub use present::Presenter;
fn map_bytes(device: &wgpu::Device, buffer: &wgpu::Buffer) -> RenderResult<Vec<u8>> {
    let slice = buffer.slice(..);
    let (tx, rx) = mpsc::sync_channel(1);
    slice.map_async(wgpu::MapMode::Read, move |r| {
        let _ = tx.send(r);
    });
    device.poll(wgpu::Maintain::Wait);
    rx.recv()??;
    let bytes = slice.get_mapped_range().to_vec();
    buffer.unmap();
    Ok(bytes)
}
pub struct RgbaImage {
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
}
impl RgbaImage {
    /// Alpha is coverage. Export an opaque copy over the neutral clear colour.
    pub fn save_png(&self, path: impl AsRef<Path>) -> RenderResult<()> {
        let mut data = self.rgba.clone();
        for p in data.chunks_exact_mut(4) {
            p[3] = 255;
        }
        let mut enc =
            png::Encoder::new(BufWriter::new(File::create(path)?), self.width, self.height);
        enc.set_color(png::ColorType::Rgba);
        enc.set_depth(png::BitDepth::Eight);
        enc.set_source_srgb(png::SrgbRenderingIntent::RelativeColorimetric);
        let mut writer = enc.write_header()?;
        writer.write_image_data(&data)?;
        writer.finish()?;
        Ok(())
    }
    pub fn covered_pixels(&self) -> usize {
        self.rgba.chunks_exact(4).filter(|p| p[3] != 0).count()
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rigid_scene_placement_roundtrip_and_camera() {
        let p = ScenePlacement::new([2.4, -1.7], 1.2).unwrap();
        let q = [-0.25, 1.3, 0.42];
        let w = p.world_point(q);
        let back = p.local_point(w);
        assert!(q.into_iter().zip(back).all(|(a, b)| (a - b).abs() < 2e-6));
        let c = Camera {
            eye: p.world_point([1., 2., 3.]),
            target: p.world_point([0., 0.9, 0.]),
            up: [0., 1., 0.],
            vertical_span_m: 2.,
            near_m: 0.002,
            far_m: 40.,
        };
        let local = p.camera_to_local(c);
        assert!(local
            .eye
            .into_iter()
            .zip([1., 2., 3.])
            .all(|(a, b)| (a - b).abs() < 2e-6));
        assert_eq!(local.up, [0., 1., 0.]);
        assert_eq!(local.vertical_span_m, c.vertical_span_m);
        assert!(ScenePlacement::new([f32::NAN, 0.], 0.).is_err());
        assert!(ScenePlacement::new([65., 0.], 0.).is_err());
        assert!(ScenePlacement::new([0., 0.], f32::INFINITY).is_err());
    }
    #[test]
    fn orthographic_view_direction_is_normalized_and_distance_independent() {
        let c = Camera {
            eye: [3., 0., 4.],
            target: [0.; 3],
            up: [0., 1., 0.],
            vertical_span_m: 1.,
            near_m: 0.01,
            far_m: 30.,
        };
        let far = Camera {
            eye: [6., 0., 8.],
            ..c
        };
        let material = Dielectric::default();
        let a = c.uniforms(1., material).unwrap();
        let b = far.uniforms(1., material).unwrap();
        assert_eq!(a.ortho_to_eye, b.ortho_to_eye);
        assert!(
            Vec3::from_array([a.ortho_to_eye[0], a.ortho_to_eye[1], a.ortho_to_eye[2]])
                .abs_diff_eq(Vec3::new(0.6, 0., 0.8), 1e-6)
        );
        assert_eq!(a.eye_roughness, [3., 0., 4., material.perceptual_roughness]);
        assert_eq!(b.eye_roughness, [6., 0., 8., material.perceptual_roughness]);
    }

    #[test]
    fn uniform_layout_matches_wgsl_view_and_shadow_prefix() {
        use std::mem::{offset_of, size_of};
        let offsets = [
            ("vp", offset_of!(Uniforms, vp)),
            ("eye_roughness", offset_of!(Uniforms, eye_roughness)),
            ("base_reflectance", offset_of!(Uniforms, base_reflectance)),
            ("scatter", offset_of!(Uniforms, scatter)),
            ("light_vp", offset_of!(Uniforms, light_vp)),
            ("shadow", offset_of!(Uniforms, shadow)),
            ("wet", offset_of!(Uniforms, wet)),
            ("wet_spot", offset_of!(Uniforms, wet_spot)),
            ("display", offset_of!(Uniforms, display)),
            ("ortho_to_eye", offset_of!(Uniforms, ortho_to_eye)),
            ("actor_placement", offset_of!(Uniforms, actor_placement)),
        ];
        for (src, prefix_len, bytes) in [
            (
                include_str!("surface.wgsl"),
                offsets.len(),
                size_of::<Uniforms>(),
            ),
            (
                include_str!("diffusion.wgsl"),
                offsets.len(),
                size_of::<Uniforms>(),
            ),
            (
                include_str!("shadow.wgsl"),
                offsets.len(),
                size_of::<Uniforms>(),
            ),
            (
                include_str!("knit.wgsl"),
                offsets.len(),
                size_of::<Uniforms>(),
            ),
        ] {
            let module = naga::front::wgsl::parse_str(src).unwrap();
            let (_, view) = module
                .types
                .iter()
                .find(|(_, ty)| ty.name.as_deref() == Some("View"))
                .unwrap();
            let naga::TypeInner::Struct { members, span } = &view.inner else {
                panic!("expected WGSL View struct");
            };
            assert_eq!(members.len(), prefix_len);
            assert_eq!(*span as usize, bytes);
            for (member, (name, offset)) in members.iter().zip(offsets.iter()) {
                assert_eq!(member.name.as_deref(), Some(*name));
                assert_eq!(member.offset as usize, *offset, "{name}");
            }
        }
    }

    #[test]
    fn regional_skin_masks_validate_and_preserve_existing_material_kinds() {
        let skin = VertexMaterial::gltf([0.3; 3], 0.45, 0., true);
        let blend = SkinRegionWeights {
            general: 0.25,
            forearm: 0.5,
            flexion: 0.25,
        };
        let regional = skin.with_regional_skin_weights(blend);
        assert!(regional.valid());
        assert_eq!(regional.regional_skin, [0.25, 0.5, 0.25]);
        assert_eq!(regional.base_roughness, skin.base_roughness);
        assert_eq!(regional.props, skin.props);
        assert_eq!(
            regional.with_character_detail().regional_skin,
            regional.regional_skin
        );
        assert_eq!(skin.regional_skin, [0.; 3]);
        for invalid in [
            SkinRegionWeights {
                general: f32::NAN,
                ..SkinRegionWeights::NONE
            },
            SkinRegionWeights {
                flexion: f32::INFINITY,
                ..SkinRegionWeights::NONE
            },
            SkinRegionWeights {
                forearm: -0.01,
                ..SkinRegionWeights::NONE
            },
            SkinRegionWeights {
                general: 1.01,
                ..SkinRegionWeights::NONE
            },
            SkinRegionWeights {
                general: 0.7,
                flexion: 0.7,
                forearm: 0.,
            },
        ] {
            assert!(!skin.with_regional_skin_weights(invalid).valid());
        }
        let other_classes = [
            VertexMaterial::inherited(),
            VertexMaterial::new([0.3; 3], 0.45, 0., false),
            VertexMaterial::hair([0.3; 3], 0.45).with_fine_hair_look(),
            skin.as_fabric().with_character_detail(),
            skin.as_disc_eye(true),
            skin.with_tissue_contact(0.25, 0.),
            skin.with_contact_lab_look(),
        ];
        for material in other_classes {
            let attempted = material.with_regional_skin_wrinkles(SkinRegion::Flexion);
            assert_eq!(
                bytemuck::bytes_of(&attempted),
                bytemuck::bytes_of(&material)
            );
            assert!(attempted.valid());
        }
        for converted in [
            regional.as_fabric(),
            regional.as_disc_eye(false),
            regional.with_tissue_contact(0.1, 0.),
            regional.with_contact_lab_look(),
        ] {
            assert_eq!(converted.regional_skin, [0.; 3]);
            assert!(converted.valid());
        }
        assert_eq!(
            skin.with_regional_skin_wrinkles(SkinRegion::General)
                .regional_skin,
            [1., 0., 0.]
        );
        assert_eq!(
            skin.with_regional_skin_wrinkles(SkinRegion::Forearm)
                .regional_skin,
            [0., 1., 0.]
        );
        assert_eq!(
            skin.with_regional_skin_wrinkles(SkinRegion::Flexion)
                .regional_skin,
            [0., 0., 1.]
        );
    }

    #[test]
    fn optical_quality_validates_masks_and_material_class() {
        let skin = VertexMaterial::gltf([0.3; 3], 0.4, 0., true);
        let fabric = skin.as_fabric().with_character_detail();
        let body = skin.with_skin_scattering_profile(SkinScatteringProfile::Body);
        assert!(body.valid());
        assert_eq!(body.optical_quality, [1., 0., 0., 0.]);
        assert_eq!(
            body.with_character_detail().optical_quality,
            body.optical_quality
        );
        assert_eq!(skin.optical_quality, [0.; 4]);
        let blend = skin.with_skin_scattering_weights(SkinScatteringWeights {
            body: 0.25,
            face: 0.5,
            ear: 0.25,
        });
        assert!(blend.valid());
        assert_eq!(blend.optical_quality, [0.25, 0.5, 0.25, 0.]);
        for invalid in [
            SkinScatteringWeights {
                body: f32::NAN,
                ..SkinScatteringWeights::NONE
            },
            SkinScatteringWeights {
                ear: -0.01,
                ..SkinScatteringWeights::NONE
            },
            SkinScatteringWeights {
                face: f32::INFINITY,
                ..SkinScatteringWeights::NONE
            },
            SkinScatteringWeights {
                body: 0.7,
                face: 0.7,
                ear: 0.,
            },
        ] {
            assert!(!skin.with_skin_scattering_weights(invalid).valid());
        }
        let cloth = fabric.with_directional_fabric(0.7);
        assert!(cloth.valid());
        assert_eq!(cloth.optical_quality, [0., 0., 0., 0.7]);
        for value in [-0.1, 1.1, f32::NAN, f32::INFINITY] {
            assert!(!fabric.with_directional_fabric(value).valid());
        }
        let untouched = [
            VertexMaterial::inherited(),
            VertexMaterial::new([0.3; 3], 0.4, 0., false),
            VertexMaterial::hair([0.3; 3], 0.4),
            skin.as_disc_eye(false),
            skin.with_tissue_contact(0.5, 0.),
            skin.with_contact_lab_look(),
            skin.as_fabric().with_contact_lab_look(),
        ];
        for m in untouched {
            let attempted = m
                .with_skin_scattering_profile(SkinScatteringProfile::Body)
                .with_directional_fabric(1.);
            assert_eq!(bytemuck::bytes_of(&m), bytemuck::bytes_of(&attempted));
        }
        assert_eq!(
            body.with_directional_fabric(1.).optical_quality,
            body.optical_quality
        );
        assert_eq!(
            cloth
                .with_skin_scattering_profile(SkinScatteringProfile::Body)
                .optical_quality,
            cloth.optical_quality
        );
        for converted in [
            body.as_disc_eye(true),
            body.as_fabric(),
            body.with_contact_lab_look(),
            body.with_tissue_contact(0.2, 0.),
        ] {
            assert_eq!(converted.optical_quality, [0.; 4]);
            assert!(converted.valid());
        }
        let c = skin
            .as_fabric()
            .with_directional_fabric(1.)
            .with_contact_lab_look();
        assert_eq!(c.optical_quality, [0.; 4]);
        assert!(c.valid());
    }

    #[test]
    fn rejects_parallel_camera() {
        let c = Camera {
            eye: [0., 0., 1.],
            target: [0.; 3],
            up: [0., 0., 1.],
            vertical_span_m: 1.,
            near_m: 0.01,
            far_m: 10.,
        };
        assert!(c.uniforms(1., Dielectric::default()).is_err());
    }
}

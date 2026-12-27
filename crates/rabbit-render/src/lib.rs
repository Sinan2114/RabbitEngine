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
        })
    }
}
/// Frozen per-vertex palette for multiple surface materials in a single draw.
#[derive(Clone, Copy, Debug, bytemuck::Pod, bytemuck::Zeroable)]
#[repr(C)]
pub struct VertexMaterial {
    base_roughness: [f32; 4],
    props: [f32; 4],
}
impl VertexMaterial {
    pub fn new(base: [f32; 3], roughness: f32, metallic: f32, skin: bool) -> Self {
        Self {
            base_roughness: [base[0], base[1], base[2], roughness],
            props: [0.028, metallic, if skin { 1. } else { 0. }, 1.],
        }
    }
    /// glTF metallic-roughness factors; texture channels are multiplied in the shader. glTF core dielectric F0=0.04.
    pub fn gltf(base: [f32; 3], roughness_factor: f32, metallic_factor: f32, skin: bool) -> Self {
        Self {
            base_roughness: [base[0], base[1], base[2], roughness_factor],
            props: [0.04, metallic_factor, if skin { 1. } else { 0. }, 1.],
        }
    }
    /// Fiber ribbon material: tangent-aligned dual highlight lobes. This is
    /// a distinct material kind from skin and ordinary dielectric surfaces.
    pub fn hair(base: [f32; 3], roughness: f32) -> Self {
        Self {
            base_roughness: [base[0], base[1], base[2], roughness],
            props: [0.046, 0., 2., 1.],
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
        self
    }
    /// Contact-conditioned skin: signed normalized compression/outward relief
    /// share the continuous skin-kind interval, never altering other kinds.
    /// This modifies appearance only; the geometry comes from the solver.
    pub fn with_tissue_contact(mut self, compression: f32, relief: f32) -> Self {
        if self.props[2] == 1. {
            self.props[2] = 1. + 0.4 * compression.clamp(0., 1.) - 0.35 * relief.clamp(0., 1.);
        }
        self
    }
    /// Opt-in close-up fixture look. The signed skin-contact kind remains
    /// available, while existing skin and textile materials stay unchanged.
    pub fn with_contact_lab_look(mut self) -> Self {
        if (0.65..=1.4).contains(&self.props[2]) {
            self.props[2] += 4.;
        } else if self.props[2] == 3. {
            self.props[2] = 6.;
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
        self
    }
    pub fn inherited() -> Self {
        Self {
            base_roughness: [0.; 4],
            props: [0.; 4],
        }
    }
    fn valid(&self) -> bool {
        self.props[3] == 0.
            || (self.base_roughness[..3]
                .iter()
                .all(|v| (0.0..=1.0).contains(v))
                && (0.0..=1.).contains(&self.base_roughness[3])
                && self.props[..2].iter().all(|v| (0.0..=1.0).contains(v))
                && ([0., 2., 2.2, 3., 6., 7., 8., 9., 10.].contains(&self.props[2])
                    || (0.65..=1.4).contains(&self.props[2])
                    || (4.64..=5.41).contains(&self.props[2]))
                && self.props[3] == 1.)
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
mod pbr;
pub use pbr::{
    linear_to_srgb, next_mip, srgb_to_linear, ImageRgba8, MapSemantic, MaterialChannel, PbrAtlas,
    PbrVertex, RenderOptions, StudioLight, UvTransform, WetSurface, WrapMode,
};
mod present;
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
            (include_str!("shadow.wgsl"), 6, offset_of!(Uniforms, wet)),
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

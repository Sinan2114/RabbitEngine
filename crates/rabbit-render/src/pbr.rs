//! Safe owned texture inputs. Colour is sRGB; MR and normals are linear data.
//! One atlas triplet per bound surface. Materials with different transform/sampler sets
//! must be pre-atlased with padding or bound as separate surfaces by their importer.
use super::*;
use std::io::{BufReader, Read};
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MapSemantic {
    BaseColor,
    MetallicRoughness,
    Normal,
}
#[derive(Clone, Debug)]
pub struct ImageRgba8 {
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
}
impl ImageRgba8 {
    pub fn new(width: u32, height: u32, rgba: Vec<u8>) -> RenderResult<Self> {
        let s = Self {
            width,
            height,
            rgba,
        };
        s.validate(8192)?;
        Ok(s)
    }
    pub fn solid(rgba: [u8; 4]) -> Self {
        Self {
            width: 1,
            height: 1,
            rgba: rgba.to_vec(),
        }
    }
    fn validate(&self, max: u32) -> RenderResult<()> {
        if self.width == 0
            || self.height == 0
            || self.width > max
            || self.height > max
            || u64::from(self.width) * u64::from(self.height) > 33_554_432
            || self.rgba.len() != self.width as usize * self.height as usize * 4
        {
            return Err("invalid or oversized RGBA8 texture".into());
        }
        Ok(())
    }
    /// Decodes only caller-provided PNG bytes/path. Does not access network or asset registries.
    pub fn from_png(reader: impl Read) -> RenderResult<Self> {
        let mut d = png::Decoder::new(reader);
        d.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
        let mut r = d.read_info()?;
        let (w, h) = (r.info().width, r.info().height);
        if w == 0 || h == 0 || w > 8192 || h > 8192 || u64::from(w) * u64::from(h) > 33_554_432 {
            return Err("PNG dimensions exceed 8192 or 32M texels".into());
        }
        let mut data = vec![0; r.output_buffer_size()];
        let info = r.next_frame(&mut data)?;
        let mut rgba = Vec::with_capacity(w as usize * h as usize * 4);
        let bytes = &data[..info.buffer_size()];
        match info.color_type {
            png::ColorType::Rgba => rgba.extend_from_slice(bytes),
            png::ColorType::Rgb => {
                for p in bytes.chunks_exact(3) {
                    rgba.extend([p[0], p[1], p[2], 255]);
                }
            }
            png::ColorType::Grayscale => {
                for &x in bytes {
                    rgba.extend([x, x, x, 255]);
                }
            }
            png::ColorType::GrayscaleAlpha => {
                for p in bytes.chunks_exact(2) {
                    rgba.extend([p[0], p[0], p[0], p[1]]);
                }
            }
            _ => return Err("indexed PNG must be expanded to RGB(A)".into()),
        }
        Self::new(w, h, rgba)
    }
    pub fn open_png(path: impl AsRef<Path>) -> RenderResult<Self> {
        Self::from_png(BufReader::new(File::open(path)?))
    }
}
pub fn srgb_to_linear(v: f32) -> f32 {
    if v <= 0.04045 {
        v / 12.92
    } else {
        ((v + 0.055) / 1.055).powf(2.4)
    }
}
pub fn linear_to_srgb(v: f32) -> f32 {
    if v <= 0.0031308 {
        12.92 * v
    } else {
        1.055 * v.powf(1. / 2.4) - 0.055
    }
}
fn quantize(x: f32) -> u8 {
    (255. * x.clamp(0., 1.)).round() as u8
}
/// Downsample every pixel, including odd image edges. Colour filters in linear light;
/// normal mips average decoded directions then normalize, not gamma-corrected RGB.
pub fn next_mip(src: &ImageRgba8, semantic: MapSemantic) -> ImageRgba8 {
    let w = (src.width / 2).max(1);
    let h = (src.height / 2).max(1);
    let mut data = Vec::with_capacity(w as usize * h as usize * 4);
    for y in 0..h {
        for x in 0..w {
            let mut v = [0.; 4];
            let mut count = 0.;
            let x0 = x * src.width / w;
            let x1 = (x + 1) * src.width / w;
            let y0 = y * src.height / h;
            let y1 = (y + 1) * src.height / h;
            for sy in y0..y1 {
                for sx in x0..x1 {
                    let i = (sy * src.width + sx) as usize * 4;
                    for (k, component) in v.iter_mut().enumerate() {
                        let value = src.rgba[i + k] as f32 / 255.;
                        *component += if k < 3 {
                            match semantic {
                                MapSemantic::BaseColor => srgb_to_linear(value),
                                MapSemantic::Normal => 2. * value - 1.,
                                _ => value,
                            }
                        } else {
                            value
                        };
                    }
                    count += 1.;
                }
            }
            for a in &mut v {
                *a /= count;
            }
            if semantic == MapSemantic::Normal {
                let n = Vec3::new(v[0], v[1], v[2])
                    .try_normalize()
                    .unwrap_or(Vec3::Z);
                let n = n * 0.5 + Vec3::splat(0.5);
                v[..3].copy_from_slice(&n.to_array())
            }
            for (i, &c) in v.iter().enumerate() {
                data.push(quantize(if i < 3 && semantic == MapSemantic::BaseColor {
                    linear_to_srgb(c)
                } else {
                    c
                }));
            }
        }
    }
    ImageRgba8 {
        width: w,
        height: h,
        rgba: data,
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub enum WrapMode {
    Clamp,
    #[default]
    Repeat,
    Mirror,
}
impl WrapMode {
    fn wgpu(self) -> wgpu::AddressMode {
        match self {
            Self::Clamp => wgpu::AddressMode::ClampToEdge,
            Self::Repeat => wgpu::AddressMode::Repeat,
            Self::Mirror => wgpu::AddressMode::MirrorRepeat,
        }
    }
}
#[derive(Clone, Debug, Default)]
pub struct PbrAtlas {
    pub base_color: Option<ImageRgba8>,
    pub metallic_roughness: Option<ImageRgba8>,
    pub normal: Option<ImageRgba8>,
    pub wrap_u: WrapMode,
    pub wrap_v: WrapMode,
}
/// UV0 after KHR_texture_transform. Normal scale follows glTF (linear tangent XY).
#[derive(Clone, Copy, Debug, bytemuck::Pod, bytemuck::Zeroable)]
#[repr(C)]
pub struct PbrVertex {
    uv: [f32; 2],
    enabled: f32,
    normal_scale: f32,
}
impl PbrVertex {
    pub fn new(uv: [f32; 2], normal_scale: f32) -> Self {
        Self {
            uv,
            enabled: 1.,
            normal_scale,
        }
    }
    pub fn with_double_sided(mut self, double: bool) -> Self {
        if double {
            self.enabled += 4.;
        }
        self
    }
    pub fn with_alpha_cutoff(mut self, cutoff: f32) -> Self {
        self.enabled = 2. + cutoff.clamp(0., 1.);
        self
    }
    pub fn disabled() -> Self {
        Self {
            uv: [0.; 2],
            enabled: 0.,
            normal_scale: 0.,
        }
    }
    pub(super) fn valid(&self) -> bool {
        self.uv.iter().all(|v| v.is_finite() && v.abs() < 1e6)
            && self.normal_scale.is_finite()
            && self.normal_scale.abs() <= 8.
            && (self.enabled == 0.
                || self.enabled == 1.
                || (2.0..=3.0).contains(&self.enabled)
                || self.enabled == 5.
                || (6.0..=7.0).contains(&self.enabled))
    }
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct UvTransform {
    pub offset: [f32; 2],
    pub rotation_rad: f32,
    pub scale: [f32; 2],
}
impl UvTransform {
    pub fn apply(self, uv: [f32; 2]) -> [f32; 2] {
        let (s, c) = self.rotation_rad.sin_cos();
        let (x, y) = (uv[0] * self.scale[0], uv[1] * self.scale[1]);
        [
            self.offset[0] + c * x - s * y,
            self.offset[1] + s * x + c * y,
        ]
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u32)]
pub enum MaterialChannel {
    #[default]
    Lit,
    BaseColor,
    Roughness,
    Metallic,
    WorldNormal,
    Diffuse,
    Specular,
    SkinMask,
    TissueTransfer,
    /// Technical region palette shaded with a 5 cm material-space coordinate grid.
    AnatomyGrid,
    /// Real percentage-closer key-light visibility, white=lit, black=occluded.
    ShadowVisibility,
    /// Interpolated strand direction (UV longitudinal axis) on hair ribbons.
    HairTangent,
    /// R: exposed film coverage, G: absorbed textile water, B: resolved bead/run height.
    WetField,
    /// Visible cloth displacement from skeletal base (metres, separate from tissue).
    ClothDisplacement,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u32)]
pub enum StudioLight {
    #[default]
    Neutral,
    Side,
    Rim,
}
/// Procedural source for a thin layer on a tagged substrate; not litres or a fluid solve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WetSurface {
    /// Optional bind-space authoring brush: center XYZ in metres, radius in metres. Radius 0 = full surface.
    pub spot: [f32; 4],
    pub load: f32,           // initial supply (0=dry, 1=soaked)
    pub elapsed_s: f32,      // independent from camera/pose
    pub half_life_s: f32,    // zero = no evaporation
    pub absorbency: f32,     // cloth uptake (unitless)
    pub film_roughness: f32, // perceptual roughness of exposed water
}
impl Default for WetSurface {
    fn default() -> Self {
        Self {
            spot: [0., 1.30, 0.12, 0.],
            load: 0.,
            elapsed_s: 0.,
            half_life_s: 0.,
            absorbency: 0.85,
            film_roughness: 0.115,
        }
    }
}
impl WetSurface {
    pub fn uniform(self) -> RenderResult<[f32; 4]> {
        if !self.spot[..3].iter().all(|v| (-1000.0..=1000.).contains(v))
            || !(0.0..=10.).contains(&self.spot[3])
            || !(0.0..=1.).contains(&self.load)
            || !(0.0..=86400.).contains(&self.elapsed_s)
            || !(0.0..=86400.).contains(&self.half_life_s)
            || !(0.0..=1.).contains(&self.absorbency)
            || !(0.04..=0.6).contains(&self.film_roughness)
        {
            return Err("invalid wet material: load/uptake 0..1, time/half-life 0..86400 s, film roughness 0.04..0.6".into());
        }
        let retained = if self.half_life_s > 0. {
            (-self.elapsed_s / self.half_life_s).exp2()
        } else {
            1.
        };
        Ok([
            self.load * retained,
            self.elapsed_s,
            self.absorbency,
            self.film_roughness,
        ])
    }
}
#[derive(Clone, Copy, Debug)]
pub struct RenderOptions {
    pub channel: MaterialChannel,
    pub studio: StudioLight,
    pub display: DisplayLook,
    pub micro_normal: bool,
    /// Enable one current-frame directional shadow map for Lit/Diffuse/Specular.
    pub shadows: bool,
    pub wet: WetSurface,
}
impl RenderOptions {
    pub fn key_shadows_enabled(self) -> bool {
        self.shadows
            && matches!(
                self.channel,
                MaterialChannel::Lit
                    | MaterialChannel::Diffuse
                    | MaterialChannel::Specular
                    | MaterialChannel::ShadowVisibility
            )
    }
}
impl Default for RenderOptions {
    fn default() -> Self {
        Self {
            channel: MaterialChannel::Lit,
            studio: StudioLight::Neutral,
            display: DisplayLook::default(),
            micro_normal: true,
            shadows: true,
            wet: WetSurface::default(),
        }
    }
}
pub(super) fn create_maps(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    layout: &wgpu::BindGroupLayout,
    atlas: &PbrAtlas,
) -> RenderResult<wgpu::BindGroup> {
    let white = ImageRgba8::solid([255; 4]);
    let flat = ImageRgba8::solid([128, 128, 255, 255]);
    let maps = [
        (
            atlas.base_color.as_ref().unwrap_or(&white),
            MapSemantic::BaseColor,
        ),
        (
            atlas.metallic_roughness.as_ref().unwrap_or(&white),
            MapSemantic::MetallicRoughness,
        ),
        (atlas.normal.as_ref().unwrap_or(&flat), MapSemantic::Normal),
    ];
    let mut views = Vec::new();
    for (input, semantic) in maps {
        input.validate(device.limits().max_texture_dimension_2d.min(8192))?;
        let fmt = if semantic == MapSemantic::BaseColor {
            wgpu::TextureFormat::Rgba8UnormSrgb
        } else {
            wgpu::TextureFormat::Rgba8Unorm
        };
        let mips = 32 - (input.width.max(input.height)).leading_zeros();
        let texture = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("PBR atlas"),
            size: wgpu::Extent3d {
                width: input.width,
                height: input.height,
                depth_or_array_layers: 1,
            },
            mip_level_count: mips,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: fmt,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });
        let mut mip = input.clone();
        for level in 0..mips {
            queue.write_texture(
                wgpu::ImageCopyTexture {
                    texture: &texture,
                    mip_level: level,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                &mip.rgba,
                wgpu::ImageDataLayout {
                    offset: 0,
                    bytes_per_row: Some(mip.width * 4),
                    rows_per_image: Some(mip.height),
                },
                wgpu::Extent3d {
                    width: mip.width,
                    height: mip.height,
                    depth_or_array_layers: 1,
                },
            );
            if level + 1 < mips {
                mip = next_mip(&mip, semantic)
            }
        }
        views.push(texture.create_view(&Default::default()));
    }
    let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
        address_mode_u: atlas.wrap_u.wgpu(),
        address_mode_v: atlas.wrap_v.wgpu(),
        mag_filter: wgpu::FilterMode::Linear,
        min_filter: wgpu::FilterMode::Linear,
        mipmap_filter: wgpu::FilterMode::Linear,
        ..Default::default()
    });
    Ok(device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("surface PBR textures"),
        layout,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::TextureView(&views[0]),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::TextureView(&views[1]),
            },
            wgpu::BindGroupEntry {
                binding: 2,
                resource: wgpu::BindingResource::TextureView(&views[2]),
            },
            wgpu::BindGroupEntry {
                binding: 3,
                resource: wgpu::BindingResource::Sampler(&sampler),
            },
        ],
    }))
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn wet_controls_reject_invalid_values_and_half_life_is_exact() {
        let w = WetSurface {
            load: 0.8,
            elapsed_s: 15.,
            half_life_s: 15.,
            ..Default::default()
        };
        assert_eq!(w.uniform().unwrap()[0], 0.4);
        assert_eq!(WetSurface { load: 0., ..w }.uniform().unwrap()[0], 0.);
        for bad in [f32::NAN, f32::INFINITY, -1., 1.001] {
            assert!(WetSurface { load: bad, ..w }.uniform().is_err());
            assert!(WetSurface {
                absorbency: bad,
                ..w
            }
            .uniform()
            .is_err());
        }
        assert!(WetSurface {
            film_roughness: 0.,
            ..w
        }
        .uniform()
        .is_err());
        assert!(WetSurface {
            elapsed_s: -1.,
            ..w
        }
        .uniform()
        .is_err());
    }
    #[test]
    fn colour_mips_are_linear_and_data_mips_are_not_gamma() {
        let a = ImageRgba8::new(2, 1, vec![0, 0, 0, 255, 255, 255, 255, 255]).unwrap();
        assert_eq!(next_mip(&a, MapSemantic::BaseColor).rgba[0], 188);
        assert_eq!(next_mip(&a, MapSemantic::MetallicRoughness).rgba[1], 128);
    }
    #[test]
    fn normal_mips_are_renormalized() {
        let a = ImageRgba8::new(2, 1, vec![255, 128, 128, 255, 128, 128, 255, 255]).unwrap();
        let m = next_mip(&a, MapSemantic::Normal);
        let f = Vec3::new(m.rgba[0] as f32, m.rgba[1] as f32, m.rgba[2] as f32) / 127.5 - Vec3::ONE;
        assert!((f.length() - 1.).abs() < 0.015);
        assert!(f.x > 0.6 && f.z > 0.6);
    }
    #[test]
    fn uv_gltf_transform() {
        let t = UvTransform {
            offset: [0.1, 0.2],
            rotation_rad: std::f32::consts::FRAC_PI_2,
            scale: [2., 3.],
        };
        let v = t.apply([1., 0.]);
        assert!((v[0] - 0.1).abs() < 1e-5 && (v[1] - 2.2).abs() < 1e-5);
    }
}

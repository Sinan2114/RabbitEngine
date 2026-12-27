//! Original linear HDR studio measurement fixture. Tiny pre-integrated half-float
//! light fields, independent of subject and material. See scripts/bake-studio-probe.py.
use super::*;
const CUBE: u32 = 128;
const IRR: u32 = 16;
const LUT: u32 = 64;
const ROOM: &[u8] = include_bytes!("../assets/studio/room-radiance.bin");
const KEY: &[u8] = include_bytes!("../assets/studio/key-radiance.bin");
const ROOM_IRR: &[u8] = include_bytes!("../assets/studio/room-irradiance.bin");
const KEY_IRR: &[u8] = include_bytes!("../assets/studio/key-irradiance.bin");
const DFG: &[u8] = include_bytes!("../assets/studio/dfg.bin");

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DisplayLook {
    pub studio_ibl: bool,
    /// Relative exposure compensation; EV 0 is the calibrated studio preset.
    pub exposure_ev: f32,
}
impl Default for DisplayLook {
    fn default() -> Self {
        Self {
            studio_ibl: true,
            exposure_ev: 0.,
        }
    }
}
impl DisplayLook {
    pub(crate) fn uniform(self) -> RenderResult<[f32; 4]> {
        if !(-6.0..=6.0).contains(&self.exposure_ev) {
            return Err("exposure EV must be finite and in -6..6".into());
        }
        Ok([
            self.studio_ibl as u8 as f32,
            // EV 0: a neutral front-facing matte 18%-grey calibration card.
            // Baked key+room irradiance/pi Y=1.4312757 in the neutral portrait rig.
            if self.studio_ibl { 0.698_677_4 } else { 1.0 } * 2.0_f32.powf(self.exposure_ev),
            0.,
            0.,
        ])
    }
}
pub(super) fn fixtures(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
) -> (wgpu::BindGroupLayout, wgpu::BindGroup) {
    let face = |dim, binding| wgpu::BindGroupLayoutEntry {
        binding,
        visibility: wgpu::ShaderStages::FRAGMENT,
        ty: wgpu::BindingType::Texture {
            sample_type: wgpu::TextureSampleType::Float { filterable: true },
            view_dimension: dim,
            multisampled: false,
        },
        count: None,
    };
    use wgpu::TextureViewDimension::{Cube, D2};
    let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("studio split sum fixture"),
        entries: &[
            face(Cube, 0),
            face(Cube, 1),
            face(Cube, 2),
            face(Cube, 3),
            face(D2, 4),
            wgpu::BindGroupLayoutEntry {
                binding: 5,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                count: None,
            },
        ],
    });
    let upload = |label, s: u32, mips: u32, layers: u32, bytes: &[u8]| {
        let t = device.create_texture(&wgpu::TextureDescriptor {
            label: Some(label),
            size: wgpu::Extent3d {
                width: s,
                height: s,
                depth_or_array_layers: layers,
            },
            mip_level_count: mips,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba16Float,
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
            view_formats: &[],
        });
        let mut offset = 0;
        for m in 0..mips {
            let n = s >> m;
            let count = (n * n * layers * 8) as usize;
            queue.write_texture(
                wgpu::ImageCopyTexture {
                    texture: &t,
                    mip_level: m,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                &bytes[offset..offset + count],
                wgpu::ImageDataLayout {
                    offset: 0,
                    bytes_per_row: Some(n * 8),
                    rows_per_image: Some(n),
                },
                wgpu::Extent3d {
                    width: n,
                    height: n,
                    depth_or_array_layers: layers,
                },
            );
            offset += count;
        }
        assert_eq!(offset, bytes.len());
        t.create_view(&wgpu::TextureViewDescriptor {
            dimension: Some(if layers == 6 { Cube } else { D2 }),
            ..Default::default()
        })
    };
    let views = [
        upload("studio room GGX", CUBE, 8, 6, ROOM),
        upload("studio softbox GGX", CUBE, 8, 6, KEY),
        upload("room cosine", IRR, 1, 6, ROOM_IRR),
        upload("softbox cosine", IRR, 1, 6, KEY_IRR),
        upload("GGX DFG", LUT, 1, 1, DFG),
    ];
    let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
        mag_filter: wgpu::FilterMode::Linear,
        min_filter: wgpu::FilterMode::Linear,
        mipmap_filter: wgpu::FilterMode::Linear,
        ..Default::default()
    });
    let mut entries: Vec<_> = views
        .iter()
        .enumerate()
        .map(|(i, v)| wgpu::BindGroupEntry {
            binding: i as u32,
            resource: wgpu::BindingResource::TextureView(v),
        })
        .collect();
    entries.push(wgpu::BindGroupEntry {
        binding: 5,
        resource: wgpu::BindingResource::Sampler(&sampler),
    });
    let group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("studio light field"),
        layout: &layout,
        entries: &entries,
    });
    (layout, group)
}
#[cfg(test)]
mod tests {
    use super::*;
    fn half(v: &[u8]) -> f32 {
        let b = u16::from_le_bytes([v[0], v[1]]);
        let e = (b >> 10) & 31;
        let f = (b & 1023) as f32 / 1024.;
        assert!(b >> 15 == 0 && e != 31);
        if e == 0 {
            f * 2.0_f32.powi(-14)
        } else {
            (1. + f) * 2.0_f32.powi(e as i32 - 15)
        }
    }
    #[test]
    fn prefilter_payload_and_hemispherical_white_furnace() {
        assert_eq!(
            ROOM.len(),
            (0..8)
                .map(|m| (128usize >> m).pow(2) * 6 * 8)
                .sum::<usize>()
        );
        assert_eq!(KEY.len(), ROOM.len());
        assert_eq!(ROOM_IRR.len(), 16 * 16 * 6 * 8);
        assert_eq!(KEY_IRR.len(), ROOM_IRR.len());
        assert_eq!(DFG.len(), 64 * 64 * 8);
        for texel in DFG.chunks_exact(8) {
            let a = half(texel);
            let b = half(&texel[2..]);
            assert!(a + b <= 1.035 && a + b > 0.0);
        }
    }
    #[test]
    fn linear_hdr_range_and_source_independence() {
        assert!(KEY.chunks_exact(8).any(|p| half(p) > 5.));
        assert!(KEY.chunks_exact(8).any(|p| half(p) == 0.));
        assert!(ROOM_IRR.chunks_exact(8).all(|p| half(p) > 0.));
        assert!(DisplayLook {
            exposure_ev: f32::NAN,
            ..Default::default()
        }
        .uniform()
        .is_err());
        assert_eq!(
            DisplayLook {
                exposure_ev: 1.,
                ..Default::default()
            }
            .uniform()
            .unwrap()[1],
            2. * DisplayLook::default().uniform().unwrap()[1]
        );
    }
}

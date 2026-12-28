//! One real directional key-light depth map. No screen-space painted AO or
//! hidden baked textures; actual current bound surfaces are rasterized from the light.
use super::*;
const SIZE: u32 = 2048;
const SHADOW_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
const POS: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![0=>Float32x3];
const UV: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![5=>Float32x4];

pub(super) fn sampling_layout(device: &wgpu::Device) -> wgpu::BindGroupLayout {
    device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("key shadow depth + compare sampler"),
        entries: &[
            wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Depth,
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 1,
                visibility: wgpu::ShaderStages::FRAGMENT,
                ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Comparison),
                count: None,
            },
        ],
    })
}
pub(super) fn key_direction(studio: StudioLight, studio_ibl: bool) -> Vec3 {
    match studio {
        StudioLight::Neutral if studio_ibl => Vec3::new(-0.64, 0.40, 0.85),
        StudioLight::Neutral => Vec3::new(-0.45, 0.70, 0.83),
        StudioLight::Side => Vec3::new(-0.97, 0.19, 0.32),
        StudioLight::Rim => Vec3::new(-0.32, 0.66, -0.65),
    }
    .normalize()
}
/// Camera-targeted bounded orthographic volume, snapped onto light-space texels.
/// No per-frame CPU vertex scan; outside the volume is explicitly unshadowed.
pub(super) fn camera_parameters(
    camera: Camera,
    studio: StudioLight,
    enabled: bool,
    studio_ibl: bool,
) -> ([[f32; 4]; 4], [f32; 4]) {
    let r = (camera.vertical_span_m * 0.80).clamp(0.35, 6.);
    let direction = key_direction(studio, studio_ibl);
    let right = Vec3::Y.cross(direction).normalize();
    let up = direction.cross(right).normalize();
    let focus = Vec3::from_array(camera.target);
    let texel = 2. * r / SIZE as f32;
    let dx = (focus.dot(right) / texel).round() * texel - focus.dot(right);
    let dy = (focus.dot(up) / texel).round() * texel - focus.dot(up);
    let snapped = focus + right * dx + up * dy;
    let near = 0.01;
    let far = r * 7.;
    let view = Mat4::look_at_rh(snapped + direction * r * 3., snapped, up);
    let vp = Mat4::orthographic_rh(-r, r, -r, r, near, far) * view;
    (
        vp.to_cols_array_2d(),
        [
            if enabled { 1. } else { 0. },
            texel * 0.65,
            texel * 0.25 / (far - near),
            1. / SIZE as f32,
        ],
    )
}
pub(super) struct ShadowPass {
    view: wgpu::TextureView,
    pub(super) binding: wgpu::BindGroup,
    pipeline: wgpu::RenderPipeline,
}
impl ShadowPass {
    pub(super) fn new(
        device: &wgpu::Device,
        view_layout: &wgpu::BindGroupLayout,
        material_layout: &wgpu::BindGroupLayout,
        shading_layout: &wgpu::BindGroupLayout,
    ) -> Self {
        let depth = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("directional key shadow depth"),
            size: wgpu::Extent3d {
                width: SIZE,
                height: SIZE,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: SHADOW_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
        });
        let view = depth.create_view(&Default::default());
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("shadow compare (hardware bilinear PCF)"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            compare: Some(wgpu::CompareFunction::LessEqual),
            ..Default::default()
        });
        let binding = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("key shadow shading inputs"),
            layout: shading_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&sampler),
                },
            ],
        });
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("shadow caster layout"),
            bind_group_layouts: &[view_layout, material_layout],
            push_constant_ranges: &[],
        });
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("key shadow caster"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shadow.wgsl").into()),
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("key shadow depth raster"),
            layout: Some(&layout),
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: "vs_main",
                compilation_options: Default::default(),
                buffers: &[
                    wgpu::VertexBufferLayout {
                        array_stride: 12,
                        step_mode: wgpu::VertexStepMode::Vertex,
                        attributes: &POS,
                    },
                    wgpu::VertexBufferLayout {
                        array_stride: 16,
                        step_mode: wgpu::VertexStepMode::Vertex,
                        attributes: &UV,
                    },
                ],
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: "fs_main",
                compilation_options: Default::default(),
                targets: &[],
            }),
            primitive: wgpu::PrimitiveState {
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: SHADOW_FORMAT,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::Less,
                stencil: Default::default(),
                bias: wgpu::DepthBiasState {
                    constant: 1,
                    slope_scale: 1.0,
                    clamp: 0.,
                },
            }),
            multisample: Default::default(),
            multiview: None,
        });
        Self {
            view,
            binding,
            pipeline,
        }
    }
    pub(super) fn draw<'a>(
        &self,
        cmd: &mut wgpu::CommandEncoder,
        view_binding: &wgpu::BindGroup,
        surfaces: impl Iterator<Item = (&'a BoundSurface, &'a SurfaceFrame, u32)>,
        timer: Option<&GpuTimer>,
    ) {
        let mut p = cmd.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("directional key shadow depth"),
            color_attachments: &[],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &self.view,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(1.),
                    store: wgpu::StoreOp::Store,
                }),
                stencil_ops: None,
            }),
            timestamp_writes: timer.map(|t| wgpu::RenderPassTimestampWrites {
                query_set: &t.queries,
                beginning_of_pass_write_index: Some(0),
                end_of_pass_write_index: None,
            }),
            occlusion_query_set: None,
        });
        p.set_pipeline(&self.pipeline);
        p.set_bind_group(0, view_binding, &[]);
        for (mesh, _, instance) in surfaces {
            p.set_bind_group(1, &mesh.maps, &[]);
            p.set_vertex_buffer(0, mesh.positions.slice(..));
            p.set_vertex_buffer(1, mesh.uv.slice(..));
            p.set_index_buffer(mesh.indices.slice(..), wgpu::IndexFormat::Uint32);
            p.draw_indexed(
                0..mesh.topology.indices.len() as u32,
                0,
                instance..instance + 1,
            )
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bounded_light_projection_is_finite_and_centered() {
        let c = Camera {
            eye: [0., 1., 3.],
            target: [0., 0.9, 0.],
            up: [0., 1., 0.],
            vertical_span_m: 2.,
            near_m: 0.01,
            far_m: 9.,
        };
        for studio in [StudioLight::Neutral, StudioLight::Side, StudioLight::Rim] {
            let (m, p) = camera_parameters(c, studio, true, true);
            let x = Mat4::from_cols_array_2d(&m).transform_point3(Vec3::from_array(c.target));
            assert!(
                x.is_finite()
                    && x.x.abs() < 0.002
                    && x.y.abs() < 0.002
                    && (0.0..1.0).contains(&x.z)
            );
            assert_eq!(p[0], 1.);
            assert_eq!(p[3], 1. / SIZE as f32);
        }
    }
}

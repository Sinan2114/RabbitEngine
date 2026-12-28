use super::*;
pub(super) const HDR: wgpu::TextureFormat = wgpu::TextureFormat::Rgba16Float;
pub(super) struct SkinPass {
    pub(super) diffuse: wgpu::TextureView,
    pub(super) spec: wgpu::TextureView,
    pipeline: wgpu::RenderPipeline,
    group: wgpu::BindGroup,
}
impl SkinPass {
    pub(super) fn new(
        device: &wgpu::Device,
        width: u32,
        height: u32,
        uniform: &wgpu::Buffer,
    ) -> Self {
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("skin diffusion"),
            source: wgpu::ShaderSource::Wgsl(include_str!("diffusion.wgsl").into()),
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("skin diffusion + composite"),
            layout: None,
            vertex: wgpu::VertexState {
                module: &shader,
                entry_point: "vs",
                compilation_options: Default::default(),
                buffers: &[],
            },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: "fs",
                compilation_options: Default::default(),
                targets: &[Some(COLOR.into())],
            }),
            primitive: Default::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview: None,
        });
        let (diffuse, spec, group) = Self::targets(device, width, height, uniform, &pipeline);
        Self {
            diffuse,
            spec,
            pipeline,
            group,
        }
    }

    // Only the attachments and their bind group depend on render dimensions.
    // The existing pipeline (and its implicit bind group layout) stays bound.
    fn targets(
        device: &wgpu::Device,
        width: u32,
        height: u32,
        uniform: &wgpu::Buffer,
        pipeline: &wgpu::RenderPipeline,
    ) -> (wgpu::TextureView, wgpu::TextureView, wgpu::BindGroup) {
        let make = |label| {
            device
                .create_texture(&wgpu::TextureDescriptor {
                    label: Some(label),
                    size: wgpu::Extent3d {
                        width,
                        height,
                        depth_or_array_layers: 1,
                    },
                    mip_level_count: 1,
                    sample_count: 1,
                    dimension: wgpu::TextureDimension::D2,
                    format: HDR,
                    usage: wgpu::TextureUsages::RENDER_ATTACHMENT
                        | wgpu::TextureUsages::TEXTURE_BINDING,
                    view_formats: &[],
                })
                .create_view(&Default::default())
        };
        let diffuse = make("linear diffuse + coverage");
        let spec = make("specular + surface distance");
        let group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("HDR diffuse, specular, camera"),
            layout: &pipeline.get_bind_group_layout(0),
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&diffuse),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::TextureView(&spec),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: uniform.as_entire_binding(),
                },
            ],
        });
        (diffuse, spec, group)
    }

    pub(super) fn resize(
        &mut self,
        device: &wgpu::Device,
        width: u32,
        height: u32,
        uniform: &wgpu::Buffer,
    ) {
        let (diffuse, spec, group) = Self::targets(device, width, height, uniform, &self.pipeline);
        self.diffuse = diffuse;
        self.spec = spec;
        self.group = group;
    }
    pub(super) fn compose(
        &self,
        cmd: &mut wgpu::CommandEncoder,
        color: &wgpu::TextureView,
        timer: Option<&GpuTimer>,
    ) {
        let mut p = cmd.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("depth-gated skin diffusion"),
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: color,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: None,
            occlusion_query_set: None,
            timestamp_writes: timer.map(|t| wgpu::RenderPassTimestampWrites {
                query_set: &t.queries,
                beginning_of_pass_write_index: None,
                end_of_pass_write_index: Some(1),
            }),
        });
        p.set_pipeline(&self.pipeline);
        p.set_bind_group(0, &self.group, &[]);
        p.draw(0..3, 0..1);
    }
}

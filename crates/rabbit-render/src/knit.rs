//! Transparent, two-sided textile composited over a static opaque scene.
//! The caller redraws the opaque pass only on camera/scene changes.
use super::{OffscreenRenderer, RenderResult, COLOR, DEPTH};
use wgpu::{util::DeviceExt, *};

#[derive(Clone, Copy, Default, bytemuck::Pod, bytemuck::Zeroable)]
#[repr(C)]
pub struct KnitVertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    /// Rest circumference fraction, rest height (m), area ratio, garment length (m).
    pub material: [f32; 4],
    /// Distance from a broken yarn cluster in units of its radius.
    pub run: f32,
    /// Actual conservative material-coordinate water saturation, 0..1.
    pub saturation: f32,
    /// Measured local membrane strain magnitude relative to the rest mesh.
    pub strain: f32,
}
pub struct KnitPass {
    back: RenderPipeline,
    front: RenderPipeline,
    bind: BindGroup,
    vertices: Buffer,
    indices: Buffer,
    params: Buffer,
    count: u32,
    base: Texture,
}
impl KnitPass {
    pub fn new(r: &mut OffscreenRenderer, n: usize, indices: &[u32]) -> RenderResult<Self> {
        if n == 0 || indices.is_empty() || indices.iter().any(|&i| i as usize >= n) {
            return Err("invalid knit topology".into());
        }
        let d = &r.device;
        let shader = d.create_shader_module(include_wgsl!("knit.wgsl"));
        let layout = d.create_bind_group_layout(&BindGroupLayoutDescriptor {
            label: None,
            entries: &[0, 1].map(|binding| BindGroupLayoutEntry {
                binding,
                visibility: ShaderStages::VERTEX_FRAGMENT,
                ty: BindingType::Buffer {
                    ty: BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            }),
        });
        let pipeline_layout = d.create_pipeline_layout(&PipelineLayoutDescriptor {
            label: None,
            bind_group_layouts: &[&layout],
            push_constant_ranges: &[],
        });
        let make = |side| {
            d.create_render_pipeline(&RenderPipelineDescriptor {
                label: Some("sheer knit"),
                layout: Some(&pipeline_layout),
                vertex: VertexState {
                    module: &shader,
                    entry_point: "vs",
                    compilation_options: Default::default(),
                    buffers: &[VertexBufferLayout {
                        array_stride: std::mem::size_of::<KnitVertex>() as u64,
                        step_mode: VertexStepMode::Vertex,
                        attributes: &vertex_attr_array![0=>Float32x3,1=>Float32x3,2=>Float32x4,3=>Float32,4=>Float32,5=>Float32],
                    }],
                },
                primitive: PrimitiveState {
                    cull_mode: Some(side),
                    ..Default::default()
                },
                depth_stencil: Some(DepthStencilState {
                    format: DEPTH,
                    depth_write_enabled: false,
                    depth_compare: CompareFunction::LessEqual,
                    stencil: Default::default(),
                    bias: Default::default(),
                }),
                multisample: Default::default(),
                fragment: Some(FragmentState {
                    module: &shader,
                    entry_point: "fs",
                    compilation_options: Default::default(),
                    targets: &[Some(ColorTargetState {
                        format: COLOR,
                        blend: Some(BlendState::ALPHA_BLENDING),
                        write_mask: ColorWrites::ALL,
                    })],
                }),
                multiview: None,
            })
        };
        let dynamic = |size, usage| {
            d.create_buffer(&BufferDescriptor {
                label: None,
                size,
                usage: usage | BufferUsages::COPY_DST,
                mapped_at_creation: false,
            })
        };
        let params = dynamic(16, BufferUsages::UNIFORM);
        let bind = d.create_bind_group(&BindGroupDescriptor {
            label: None,
            layout: &layout,
            entries: &[
                BindGroupEntry {
                    binding: 0,
                    resource: r.uniform.as_entire_binding(),
                },
                BindGroupEntry {
                    binding: 1,
                    resource: params.as_entire_binding(),
                },
            ],
        });
        let base = d.create_texture(&TextureDescriptor {
            label: Some("knit opaque snapshot"),
            size: r.image.size(),
            mip_level_count: 1,
            sample_count: 1,
            dimension: TextureDimension::D2,
            format: COLOR,
            usage: TextureUsages::COPY_DST | TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        r.retain_depth = true;
        Ok(Self {
            back: make(Face::Front),
            front: make(Face::Back),
            bind,
            params,
            base,
            vertices: dynamic(
                (n * std::mem::size_of::<KnitVertex>()) as u64,
                BufferUsages::VERTEX,
            ),
            indices: d.create_buffer_init(&util::BufferInitDescriptor {
                label: None,
                contents: bytemuck::cast_slice(indices),
                usage: BufferUsages::INDEX | BufferUsages::COPY_DST,
            }),
            count: indices.len() as u32,
        })
    }
    /// Only topology changes (a run or a repair) require an index upload.
    pub fn replace_indices(&self, r: &OffscreenRenderer, indices: &[u32]) -> RenderResult<()> {
        let n = self.vertices.size() as usize / std::mem::size_of::<KnitVertex>();
        if indices.len() != self.count as usize || indices.iter().any(|&i| i as usize >= n) {
            return Err("invalid replacement knit topology".into());
        }
        r.queue
            .write_buffer(&self.indices, 0, bytemuck::cast_slice(indices));
        Ok(())
    }
    /// Supply the original renderer and set fresh after each opaque draw.
    pub fn draw(
        &self,
        r: &OffscreenRenderer,
        vertices: &[KnitVertex],
        params: [f32; 4],
        fresh: bool,
    ) -> RenderResult<()> {
        self.submit(r, vertices, params, Some(fresh))
    }
    /// Blend over the just-drawn actor without saving a static color cache.
    pub fn overlay(
        &self,
        r: &OffscreenRenderer,
        vertices: &[KnitVertex],
        params: [f32; 4],
    ) -> RenderResult<()> {
        self.submit(r, vertices, params, None)
    }
    fn submit(
        &self,
        r: &OffscreenRenderer,
        vertices: &[KnitVertex],
        params: [f32; 4],
        cache: Option<bool>,
    ) -> RenderResult<()> {
        if std::mem::size_of_val(vertices) as u64 != self.vertices.size()
            || !params.iter().all(|v| v.is_finite())
        {
            return Err("invalid knit frame".into());
        }
        let mut cmd = r.device.create_command_encoder(&Default::default());
        if let Some(fresh) = cache {
            let (src, dst) = if fresh {
                (&r.image, &self.base)
            } else {
                (&self.base, &r.image)
            };
            cmd.copy_texture_to_texture(src.as_image_copy(), dst.as_image_copy(), src.size());
        }
        if params[0] > 0. {
            r.queue
                .write_buffer(&self.vertices, 0, bytemuck::cast_slice(vertices));
            r.queue
                .write_buffer(&self.params, 0, bytemuck::bytes_of(&params));
            let mut pass = cmd.begin_render_pass(&RenderPassDescriptor {
                label: Some("knit overlay"),
                color_attachments: &[Some(RenderPassColorAttachment {
                    view: &r.color_view,
                    resolve_target: None,
                    ops: Operations {
                        load: LoadOp::Load,
                        store: StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: Some(RenderPassDepthStencilAttachment {
                    view: &r.depth_view,
                    depth_ops: Some(Operations {
                        load: LoadOp::Load,
                        store: StoreOp::Store,
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes: None,
                occlusion_query_set: None,
            });
            pass.set_bind_group(0, &self.bind, &[]);
            pass.set_vertex_buffer(0, self.vertices.slice(..));
            pass.set_index_buffer(self.indices.slice(..), IndexFormat::Uint32);
            for p in [&self.back, &self.front] {
                pass.set_pipeline(p);
                pass.draw_indexed(0..self.count, 0, 0..1);
            }
        }
        r.queue.submit(Some(cmd.finish()));
        Ok(())
    }
}

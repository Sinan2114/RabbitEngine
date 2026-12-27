use super::*;

/// Optional window swap chain. No CPU readback; fixed internal render resolution.
pub struct Presenter {
    surface: wgpu::Surface<'static>,
    config: wgpu::SurfaceConfiguration,
    pipeline: wgpu::RenderPipeline,
    binding: wgpu::BindGroup,
    render_aspect: f32,
}
impl OffscreenRenderer {
    pub fn presenter<W: wgpu::WindowHandle + 'static>(
        &self,
        window: W,
        w: u32,
        h: u32,
    ) -> RenderResult<Presenter> {
        let surface = self.instance.create_surface(window)?;
        let mut config = surface
            .get_default_config(&self.adapter_handle, w.max(1), h.max(1))
            .ok_or("adapter cannot present to this window")?;
        config.format = surface
            .get_capabilities(&self.adapter_handle)
            .formats
            .into_iter()
            .find(|f| f.is_srgb())
            .ok_or("no sRGB presentation format")?;
        config.present_mode = wgpu::PresentMode::Fifo;
        surface.configure(&self.device, &config);
        let shader=self.device.create_shader_module(wgpu::ShaderModuleDescriptor{label:Some("present"),source:wgpu::ShaderSource::Wgsl(r#"
@group(0) @binding(0) var img:texture_2d<f32>;
@group(0) @binding(1) var smp:sampler;
struct V { @builtin(position) pos:vec4<f32>, @location(0) uv:vec2<f32> };
@vertex fn v(@builtin(vertex_index) idx:u32)->V {
    var p=array<vec2<f32>,3>(vec2<f32>(-1.,-1.),vec2<f32>(3.,-1.),vec2<f32>(-1.,3.));
    var o:V; o.pos=vec4<f32>(p[idx],0.,1.); o.uv=p[idx]*vec2<f32>(0.5,-0.5)+vec2<f32>(0.5); return o;
}
@fragment fn f(v:V)->@location(0) vec4<f32>{return vec4<f32>(textureSample(img,smp,v.uv).rgb,1.);}
"#.into())});
        let pipeline = self
            .device
            .create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("present blit"),
                layout: None,
                vertex: wgpu::VertexState {
                    module: &shader,
                    entry_point: "v",
                    compilation_options: Default::default(),
                    buffers: &[],
                },
                fragment: Some(wgpu::FragmentState {
                    module: &shader,
                    entry_point: "f",
                    compilation_options: Default::default(),
                    targets: &[Some(config.format.into())],
                }),
                primitive: Default::default(),
                depth_stencil: None,
                multisample: Default::default(),
                multiview: None,
            });
        let sampler = self.device.create_sampler(&wgpu::SamplerDescriptor {
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let binding = self.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("colour blit"),
            layout: &pipeline.get_bind_group_layout(0),
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&self.color_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&sampler),
                },
            ],
        });
        Ok(Presenter {
            surface,
            config,
            pipeline,
            binding,
            render_aspect: self.width as f32 / self.height as f32,
        })
    }
}
impl Presenter {
    pub fn resize(&mut self, renderer: &OffscreenRenderer, width: u32, height: u32) {
        self.config.width = width;
        self.config.height = height;
        if width > 0 && height > 0 {
            self.surface.configure(&renderer.device, &self.config);
        }
    }
    pub fn present(&mut self, renderer: &OffscreenRenderer) -> RenderResult<bool> {
        if self.config.width == 0 || self.config.height == 0 {
            return Ok(false);
        }
        let swap = match self.surface.get_current_texture() {
            Ok(s) => s,
            Err(wgpu::SurfaceError::Timeout) => return Ok(false),
            Err(wgpu::SurfaceError::Lost | wgpu::SurfaceError::Outdated) => {
                self.surface.configure(&renderer.device, &self.config);
                return Ok(false);
            }
            Err(e) => return Err(e.into()),
        };
        let view = swap.texture.create_view(&Default::default());
        let mut enc = renderer.device.create_command_encoder(&Default::default());
        {
            let mut p = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("present"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &view,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: None,
                timestamp_writes: None,
                occlusion_query_set: None,
            });
            let w = self.config.width as f32;
            let h = self.config.height as f32;
            let fit_w = w.min(h * self.render_aspect);
            let fit_h = (fit_w / self.render_aspect).min(h);
            p.set_viewport((w - fit_w) * 0.5, (h - fit_h) * 0.5, fit_w, fit_h, 0., 1.);
            p.set_pipeline(&self.pipeline);
            p.set_bind_group(0, &self.binding, &[]);
            p.draw(0..3, 0..1);
        }
        renderer.queue.submit(Some(enc.finish()));
        swap.present();
        Ok(true)
    }
}

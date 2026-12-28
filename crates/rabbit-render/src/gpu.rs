use super::*;
const POS: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![0=>Float32x3];
const REF: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![2=>Float32x3];
const NOR: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![1=>Float32x3];
const MAT: [wgpu::VertexAttribute; 4] =
    wgpu::vertex_attr_array![3=>Float32x4,4=>Float32x4,6=>Float32x3,7=>Float32x4];
const UV: [wgpu::VertexAttribute; 1] = wgpu::vertex_attr_array![5=>Float32x4];

impl OffscreenRenderer {
    pub fn dimensions(&self) -> (u32, u32) {
        (self.width, self.height)
    }
    pub fn new(width: u32, height: u32) -> RenderResult<Self> {
        if width == 0 || height == 0 || width > 4096 || height > 4096 {
            return Err("dimensions must be in 1..=4096".into());
        }
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
            backends: wgpu::Backends::PRIMARY,
            ..Default::default()
        });
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            compatible_surface: None,
            force_fallback_adapter: false,
        }))
        .ok_or("no compatible GPU adapter")?;
        let info = adapter.get_info();
        let features = adapter.features() & wgpu::Features::TIMESTAMP_QUERY;
        let (device, queue) = pollster::block_on(adapter.request_device(
            &wgpu::DeviceDescriptor {
                label: Some("rabbit-render"),
                required_features: features,
                required_limits: wgpu::Limits::default(),
            },
            None,
        ))?;
        let buffer = |label, usage, size| {
            device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(label),
                size,
                usage,
                mapped_at_creation: false,
            })
        };
        let timer = if features.contains(wgpu::Features::TIMESTAMP_QUERY) {
            Some(GpuTimer {
                queries: device.create_query_set(&wgpu::QuerySetDescriptor {
                    label: Some("surface draw pass"),
                    ty: wgpu::QueryType::Timestamp,
                    count: 2,
                }),
                resolve: buffer(
                    "resolve timestamps",
                    wgpu::BufferUsages::QUERY_RESOLVE | wgpu::BufferUsages::COPY_SRC,
                    16,
                ),
                read: buffer(
                    "read timestamps",
                    wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                    16,
                ),
            })
        } else {
            None
        };
        let make_tex = |label, format, usage| {
            device.create_texture(&wgpu::TextureDescriptor {
                label: Some(label),
                size: wgpu::Extent3d {
                    width,
                    height,
                    depth_or_array_layers: 1,
                },
                mip_level_count: 1,
                sample_count: 1,
                dimension: wgpu::TextureDimension::D2,
                format,
                usage,
                view_formats: &[],
            })
        };
        let image = make_tex(
            "linear shading / sRGB encode",
            COLOR,
            wgpu::TextureUsages::RENDER_ATTACHMENT
                | wgpu::TextureUsages::COPY_DST
                | wgpu::TextureUsages::COPY_SRC
                | wgpu::TextureUsages::TEXTURE_BINDING,
        );
        let color_view = image.create_view(&Default::default());
        let depth_view = make_tex("depth", DEPTH, wgpu::TextureUsages::RENDER_ATTACHMENT)
            .create_view(&Default::default());
        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("rabbit GGX dielectric"),
            source: wgpu::ShaderSource::Wgsl(include_str!("surface.wgsl").into()),
        });
        // Explicit layouts shared by the caster and receiver pipelines.
        let view_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("view material and light"),
            entries: &[wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: std::num::NonZeroU64::new(
                        std::mem::size_of::<Uniforms>() as u64
                    ),
                },
                count: None,
            }],
        });
        let tex_entry = |binding| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Texture {
                sample_type: wgpu::TextureSampleType::Float { filterable: true },
                view_dimension: wgpu::TextureViewDimension::D2,
                multisampled: false,
            },
            count: None,
        };
        let material_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("PBR material maps"),
            entries: &[
                tex_entry(0),
                tex_entry(1),
                tex_entry(2),
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
            ],
        });
        let shadow_layout = shadow::sampling_layout(&device);
        let (studio_layout, studio_binding) = studio::fixtures(&device, &queue);
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("key-lit surface layout"),
            bind_group_layouts: &[
                &view_layout,
                &material_layout,
                &shadow_layout,
                &studio_layout,
            ],
            push_constant_ranges: &[],
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("surface"),
            layout: Some(&pipeline_layout),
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
                        array_stride: 12,
                        step_mode: wgpu::VertexStepMode::Vertex,
                        attributes: &NOR,
                    },
                    wgpu::VertexBufferLayout {
                        array_stride: 12,
                        step_mode: wgpu::VertexStepMode::Vertex,
                        attributes: &REF,
                    },
                    wgpu::VertexBufferLayout {
                        array_stride: std::mem::size_of::<VertexMaterial>() as u64,
                        step_mode: wgpu::VertexStepMode::Vertex,
                        attributes: &MAT,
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
                targets: &[Some(skin::HDR.into()), Some(skin::HDR.into())],
            }),
            primitive: wgpu::PrimitiveState {
                cull_mode: None,
                ..Default::default()
            },
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH,
                depth_write_enabled: true,
                depth_compare: wgpu::CompareFunction::Less,
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: Default::default(),
            multiview: None,
        });
        let uniform = buffer(
            "camera material",
            wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            std::mem::size_of::<Uniforms>() as u64,
        );
        let view_binding = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("scene"),
            layout: &view_layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: uniform.as_entire_binding(),
            }],
        });
        let default_maps = std::sync::Arc::new(pbr::create_maps(
            &device,
            &queue,
            &material_layout,
            &PbrAtlas::default(),
        )?);
        let skin = skin::SkinPass::new(&device, width, height, &uniform);
        let shadow =
            shadow::ShadowPass::new(&device, &view_layout, &material_layout, &shadow_layout);
        Ok(Self {
            skin,
            shadow,
            device,
            queue,
            pipeline,
            uniform,
            view_binding,
            studio_binding,
            default_maps,
            image,
            color_view,
            retain_depth: false,
            depth_view,
            timer,
            width,
            height,
            adapter: info,
            instance,
            adapter_handle: adapter,
        })
    }
    pub fn adapter(&self) -> &wgpu::AdapterInfo {
        &self.adapter
    }
    pub fn bind(&self, topology: &SurfaceTopology) -> RenderResult<BoundSurface> {
        topology.validate()?;
        if u64::from(topology.vertex_count) * std::mem::size_of::<VertexMaterial>() as u64
            > self.device.limits().max_buffer_size
        {
            return Err("mesh exceeds adapter buffer limit".into());
        }
        self.bind_materials(
            topology,
            &vec![VertexMaterial::inherited(); topology.vertex_count as usize],
        )
    }
    pub fn bind_materials(
        &self,
        topology: &SurfaceTopology,
        materials: &[VertexMaterial],
    ) -> RenderResult<BoundSurface> {
        self.bind_impl(
            topology,
            materials,
            None,
            std::sync::Arc::clone(&self.default_maps),
        )
    }
    pub fn bind_pbr(
        &self,
        topology: &SurfaceTopology,
        materials: &[VertexMaterial],
        uv: &[PbrVertex],
        maps: &PbrAtlas,
    ) -> RenderResult<BoundSurface> {
        topology.validate()?;
        let bind = std::sync::Arc::new(pbr::create_maps(
            &self.device,
            &self.queue,
            &self.pipeline.get_bind_group_layout(1),
            maps,
        )?);
        self.bind_impl(topology, materials, Some(uv), bind)
    }
    fn bind_impl(
        &self,
        topology: &SurfaceTopology,
        materials: &[VertexMaterial],
        uv: Option<&[PbrVertex]>,
        maps: std::sync::Arc<wgpu::BindGroup>,
    ) -> RenderResult<BoundSurface> {
        topology.validate()?;
        if materials.len() != topology.vertex_count as usize
            || !materials.iter().all(VertexMaterial::valid)
        {
            return Err("invalid surface material palette".into());
        }
        let bytes = u64::from(topology.vertex_count) * 12;
        if bytes > self.device.limits().max_buffer_size
            || u64::from(topology.vertex_count) * std::mem::size_of::<VertexMaterial>() as u64
                > self.device.limits().max_buffer_size
            || topology.indices.len() as u64 * 4 > self.device.limits().max_buffer_size
        {
            return Err("mesh exceeds adapter buffer limit".into());
        }
        let generated_uv;
        let uv = match uv {
            Some(v) => v,
            None => {
                generated_uv = vec![PbrVertex::disabled(); topology.vertex_count as usize];
                &generated_uv
            }
        };
        if uv.len() != topology.vertex_count as usize || !uv.iter().all(PbrVertex::valid) {
            return Err("invalid PBR UV stream".into());
        }
        let dyn_buf = |label| {
            self.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some(label),
                size: bytes,
                usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            })
        };
        let indices = self
            .device
            .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                label: Some("immutable topology"),
                contents: bytemuck::cast_slice(&topology.indices),
                usage: wgpu::BufferUsages::INDEX,
            });
        Ok(BoundSurface {
            topology: topology.clone(),
            indices,
            positions: dyn_buf("positions (m)"),
            normals: dyn_buf("normals"),
            reference: dyn_buf("material reference coordinates"),
            palette: self
                .device
                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("immutable vertex palette"),
                    contents: bytemuck::cast_slice(materials),
                    usage: wgpu::BufferUsages::VERTEX | wgpu::BufferUsages::COPY_DST,
                }),
            uv: self
                .device
                .create_buffer_init(&wgpu::util::BufferInitDescriptor {
                    label: Some("immutable UV0 + map flags"),
                    contents: bytemuck::cast_slice(uv),
                    usage: wgpu::BufferUsages::VERTEX,
                }),
            maps,
            reference_init: std::sync::Once::new(),
        })
    }
    /// Explicit palette update for measured diagnostics. Normal mode does not upload this buffer per frame.
    pub fn update_materials(
        &self,
        mesh: &BoundSurface,
        materials: &[VertexMaterial],
    ) -> RenderResult<()> {
        if materials.len() != mesh.topology.vertex_count as usize
            || !materials.iter().all(VertexMaterial::valid)
        {
            return Err("invalid surface material update".into());
        }
        self.queue
            .write_buffer(&mesh.palette, 0, bytemuck::cast_slice(materials));
        Ok(())
    }
    /// Freeze material-space coordinates in an explicitly supplied reference snapshot.
    /// Existing clients may instead let the first draw establish the reference.
    pub fn init_material_reference(
        &self,
        mesh: &BoundSurface,
        frame: &SurfaceFrame,
    ) -> RenderResult<()> {
        mesh.topology.validate_frame(frame)?;
        mesh.reference_init.call_once(|| {
            self.queue
                .write_buffer(&mesh.reference, 0, bytemuck::cast_slice(&frame.positions))
        });
        Ok(())
    }
    /// Submit (non-blocking). Use wait() or pass_ms() to include actual GPU completion in measurements.
    pub fn draw(
        &self,
        mesh: &BoundSurface,
        frame: &SurfaceFrame,
        camera: Camera,
        material: Dielectric,
    ) -> RenderResult<()> {
        self.draw_options(mesh, frame, camera, material, RenderOptions::default())
    }
    pub fn draw_options(
        &self,
        mesh: &BoundSurface,
        frame: &SurfaceFrame,
        camera: Camera,
        material: Dielectric,
        options: RenderOptions,
    ) -> RenderResult<()> {
        self.draw_surfaces(&[(mesh, frame)], camera, material, options)
    }
    /// Multiple material-bound surfaces share one depth/lighting pass and one final composition.
    pub fn draw_surfaces(
        &self,
        surfaces: &[(&BoundSurface, &SurfaceFrame)],
        camera: Camera,
        material: Dielectric,
        options: RenderOptions,
    ) -> RenderResult<()> {
        self.draw_surfaces_placed(
            surfaces,
            None,
            ScenePlacement::default(),
            camera,
            material,
            options,
        )
    }

    /// The actor mesh and all attached instruments share exactly one rigid
    /// transform; stationary floor has a distinct instance index. No extra
    /// CPU vertex arrays, uploads or simulation ticks are introduced.
    pub fn draw_surfaces_placed(
        &self,
        surfaces: &[(&BoundSurface, &SurfaceFrame)],
        ground: Option<(&BoundSurface, &SurfaceFrame)>,
        placement: ScenePlacement,
        camera: Camera,
        material: Dielectric,
        options: RenderOptions,
    ) -> RenderResult<()> {
        if surfaces.is_empty() {
            return Err("no surfaces to draw".into());
        }
        let actor_instance = u32::from(!placement.is_identity());
        let draws = surfaces
            .iter()
            .copied()
            .map(|(m, f)| (m, f, actor_instance))
            .chain(ground.map(|(m, f)| (m, f, 2)));
        for (mesh, frame, _) in draws.clone() {
            mesh.topology.validate_frame(frame)?;
        }
        let mut uniforms = camera.uniforms(self.width as f32 / self.height as f32, material)?;
        uniforms.scatter[0] = if material.skin_diffusion {
            self.height as f32 * 0.001 / camera.vertical_span_m
        } else {
            0.0
        };
        uniforms.actor_placement = placement.uniform();
        uniforms.display = options.display.uniform()?;
        uniforms.wet = options.wet.uniform()?;
        uniforms.wet_spot = options.wet.spot;
        uniforms.scatter[1] = options.channel as u32 as f32;
        uniforms.scatter[2] = options.studio as u32 as f32;
        uniforms.scatter[3] = if options.micro_normal { 1. } else { 0. };
        let shadow_enabled = options.key_shadows_enabled();
        (uniforms.light_vp, uniforms.shadow) = shadow::camera_parameters(
            camera,
            options.studio,
            shadow_enabled,
            options.display.studio_ibl,
        );
        self.queue
            .write_buffer(&self.uniform, 0, bytemuck::bytes_of(&uniforms));
        for (mesh, frame, _) in draws.clone() {
            mesh.reference_init.call_once(|| {
                self.queue
                    .write_buffer(&mesh.reference, 0, bytemuck::cast_slice(&frame.positions))
            });
            self.queue
                .write_buffer(&mesh.positions, 0, bytemuck::cast_slice(&frame.positions));
            self.queue
                .write_buffer(&mesh.normals, 0, bytemuck::cast_slice(&frame.normals));
        }
        let mut cmd = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("surface frame"),
            });
        if shadow_enabled {
            self.shadow.draw(
                &mut cmd,
                &self.view_binding,
                draws.clone(),
                self.timer.as_ref(),
            );
        }
        {
            let timestamp_writes = if shadow_enabled {
                None
            } else {
                self.timer
                    .as_ref()
                    .map(|t| wgpu::RenderPassTimestampWrites {
                        query_set: &t.queries,
                        beginning_of_pass_write_index: Some(0),
                        end_of_pass_write_index: None,
                    })
            };
            let mut pass = cmd.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("dielectric surface"),
                color_attachments: &[
                    Some(wgpu::RenderPassColorAttachment {
                        view: &self.skin.diffuse,
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                            store: wgpu::StoreOp::Store,
                        },
                    }),
                    Some(wgpu::RenderPassColorAttachment {
                        view: &self.skin.spec,
                        resolve_target: None,
                        ops: wgpu::Operations {
                            load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT),
                            store: wgpu::StoreOp::Store,
                        },
                    }),
                ],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.depth_view,
                    depth_ops: Some(wgpu::Operations {
                        load: wgpu::LoadOp::Clear(1.0),
                        store: if self.retain_depth {
                            wgpu::StoreOp::Store
                        } else {
                            wgpu::StoreOp::Discard
                        },
                    }),
                    stencil_ops: None,
                }),
                timestamp_writes,
                occlusion_query_set: None,
            });
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(0, &self.view_binding, &[]);
            pass.set_bind_group(2, &self.shadow.binding, &[]);
            pass.set_bind_group(3, &self.studio_binding, &[]);
            for (mesh, _, instance) in draws {
                pass.set_bind_group(1, &mesh.maps, &[]);
                pass.set_vertex_buffer(0, mesh.positions.slice(..));
                pass.set_vertex_buffer(1, mesh.normals.slice(..));
                pass.set_vertex_buffer(2, mesh.reference.slice(..));
                pass.set_vertex_buffer(3, mesh.palette.slice(..));
                pass.set_vertex_buffer(4, mesh.uv.slice(..));
                pass.set_index_buffer(mesh.indices.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(
                    0..mesh.topology.indices.len() as u32,
                    0,
                    instance..instance + 1,
                );
            }
        }
        self.skin
            .compose(&mut cmd, &self.color_view, self.timer.as_ref());
        if let Some(t) = &self.timer {
            cmd.resolve_query_set(&t.queries, 0..2, &t.resolve, 0);
            cmd.copy_buffer_to_buffer(&t.resolve, 0, &t.read, 0, 16);
        }
        self.queue.submit(Some(cmd.finish()));
        Ok(())
    }
    pub fn wait(&self) {
        self.device.poll(wgpu::Maintain::Wait);
    }
    /// Wait for last submitted frame; return render-pass time excluding uploads and readbacks.
    pub fn pass_ms(&self) -> RenderResult<Option<f64>> {
        let Some(t) = &self.timer else {
            self.wait();
            return Ok(None);
        };
        let bytes = map_bytes(&self.device, &t.read)?;
        let start = u64::from_ne_bytes(bytes[0..8].try_into()?);
        let end = u64::from_ne_bytes(bytes[8..16].try_into()?);
        Ok(end
            .checked_sub(start)
            .map(|d| d as f64 * f64::from(self.queue.get_timestamp_period()) / 1e6))
    }
    pub fn capture(&self) -> RenderResult<RgbaImage> {
        let row = self.width * 4;
        let padded =
            row.div_ceil(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT) * wgpu::COPY_BYTES_PER_ROW_ALIGNMENT;
        let staging = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("colour readback"),
            size: u64::from(padded) * u64::from(self.height),
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        let mut cmd = self.device.create_command_encoder(&Default::default());
        cmd.copy_texture_to_buffer(
            wgpu::ImageCopyTexture {
                texture: &self.image,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::ImageCopyBuffer {
                buffer: &staging,
                layout: wgpu::ImageDataLayout {
                    offset: 0,
                    bytes_per_row: Some(padded),
                    rows_per_image: Some(self.height),
                },
            },
            wgpu::Extent3d {
                width: self.width,
                height: self.height,
                depth_or_array_layers: 1,
            },
        );
        self.queue.submit(Some(cmd.finish()));
        let raw = map_bytes(&self.device, &staging)?;
        let mut rgba = Vec::with_capacity((row * self.height) as usize);
        for r in raw.chunks_exact(padded as usize) {
            rgba.extend_from_slice(&r[..row as usize]);
        }
        Ok(RgbaImage {
            width: self.width,
            height: self.height,
            rgba,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn regional_mask_attribute_matches_static_palette_layout() {
        use std::mem::{offset_of, size_of};
        assert_eq!(size_of::<VertexMaterial>(), 60);
        assert_eq!(
            MAT[0].offset as usize,
            offset_of!(VertexMaterial, base_roughness)
        );
        assert_eq!(MAT[1].offset as usize, offset_of!(VertexMaterial, props));
        assert_eq!(
            MAT[2].offset as usize,
            offset_of!(VertexMaterial, regional_skin)
        );
        assert_eq!(MAT[2].shader_location, 6);
        assert_eq!(MAT[2].format, wgpu::VertexFormat::Float32x3);
        assert_eq!(
            MAT[3].offset as usize,
            offset_of!(VertexMaterial, optical_quality)
        );
        assert_eq!(MAT[3].shader_location, 7);
        assert_eq!(MAT[3].format, wgpu::VertexFormat::Float32x4);
        let module = naga::front::wgsl::parse_str(include_str!("surface.wgsl")).unwrap();
        let vs = module
            .entry_points
            .iter()
            .find(|e| e.name == "vs_main")
            .unwrap();
        let optical = vs
            .function
            .arguments
            .iter()
            .find(|a| a.name.as_deref() == Some("optical_quality"))
            .unwrap();
        assert!(matches!(
            optical.binding,
            Some(naga::Binding::Location { location: 7, .. })
        ));
        assert!(matches!(
            module.types[optical.ty].inner,
            naga::TypeInner::Vector {
                size: naga::VectorSize::Quad,
                scalar: naga::Scalar {
                    kind: naga::ScalarKind::Float,
                    width: 4
                }
            }
        ));
        let regional = vs
            .function
            .arguments
            .iter()
            .find(|a| a.name.as_deref() == Some("regional_skin"))
            .unwrap();
        assert!(matches!(
            regional.binding,
            Some(naga::Binding::Location { location: 6, .. })
        ));
        assert!(matches!(
            module.types[regional.ty].inner,
            naga::TypeInner::Vector {
                size: naga::VectorSize::Tri,
                scalar: naga::Scalar {
                    kind: naga::ScalarKind::Float,
                    width: 4
                }
            }
        ));
    }
}

//! Offscreen target resizing. All mesh, material, shadow, and pipeline
//! resources stay on the original device; only size-dependent attachments change.
use super::*;

fn valid_dimensions(width: u32, height: u32, device_limit: u32) -> bool {
    let max = 4096_u32.min(device_limit);
    (1..=max).contains(&width) && (1..=max).contains(&height)
}

impl OffscreenRenderer {
    /// Resize the offscreen target without rebinding geometry or compiling
    /// any pipeline. Returns true only when the dimensions actually changed.
    ///
    /// Call before drawing a new frame; old color/depth/SSS contents are not
    /// preserved. In particular, capture or overlay draws must follow a new
    /// primary draw. Invalid dimensions return Err without changing anything.
    /// The offscreen target is independent of window presentation; a legacy
    /// Presenter referencing the previous color view must be recreated first.
    pub fn resize(&mut self, width: u32, height: u32) -> RenderResult<bool> {
        if !valid_dimensions(width, height, self.device.limits().max_texture_dimension_2d) {
            return Err("invalid offscreen dimensions (1..=4096, device-limited)".into());
        }
        if (width, height) == (self.width, self.height) {
            return Ok(false);
        }
        let make_tex = |label, format, usage| {
            self.device.create_texture(&wgpu::TextureDescriptor {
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
        self.skin.resize(&self.device, width, height, &self.uniform);
        self.image = image;
        self.color_view = color_view;
        self.depth_view = depth_view;
        self.width = width;
        self.height = height;
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dimension_policy_includes_device_limit_and_is_bounded() {
        assert!(valid_dimensions(1, 4096, 8192));
        assert!(valid_dimensions(2048, 1, 2048));
        assert!(!valid_dimensions(0, 100, 4096));
        assert!(!valid_dimensions(100, 0, 4096));
        assert!(!valid_dimensions(4097, 100, 8192));
        assert!(!valid_dimensions(2049, 100, 2048));
        assert!(!valid_dimensions(u32::MAX, u32::MAX, u32::MAX));
    }

    fn coverage_box(image: &RgbaImage) -> (u32, u32) {
        let mut min = [image.width, image.height];
        let mut max = [0; 2];
        for (i, p) in image.rgba.chunks_exact(4).enumerate() {
            if p[3] < 128 {
                continue;
            }
            let at = [i as u32 % image.width, i as u32 / image.width];
            for k in 0..2 {
                min[k] = min[k].min(at[k]);
                max[k] = max[k].max(at[k]);
            }
        }
        assert!(min[0] <= max[0] && min[1] <= max[1], "quad not visible");
        (max[0] - min[0] + 1, max[1] - min[1] + 1)
    }

    /// Real GPU regression: draw the exact same bound mesh through the
    /// SSS/compose pipeline with successive wide, tall and square targets.
    #[test]
    #[ignore = "requires a compatible GPU adapter"]
    fn resizing_preserves_geometry_and_projection() {
        let mut renderer = OffscreenRenderer::new(96, 96).unwrap();
        println!("adapter: {:?}", renderer.adapter());
        let topology = SurfaceTopology {
            mesh_id: 1,
            lod: 0,
            vertex_count: 4,
            indices: vec![0, 1, 2, 0, 2, 3],
        };
        let mesh = renderer.bind(&topology).unwrap();
        let frame = SurfaceFrame {
            mesh_id: 1,
            time_s: 0.,
            positions: vec![
                [-0.2, -0.2, 0.],
                [0.2, -0.2, 0.],
                [0.2, 0.2, 0.],
                [-0.2, 0.2, 0.],
            ],
            normals: vec![[0., 0., 1.]; 4],
        };
        let camera = Camera {
            eye: [0., 0., 2.],
            target: [0.; 3],
            up: [0., 1., 0.],
            vertical_span_m: 0.8,
            near_m: 0.01,
            far_m: 10.,
        };
        let draw = |r: &OffscreenRenderer| {
            r.draw(&mesh, &frame, camera, Dielectric::default())
                .unwrap();
            let image = r.capture().unwrap();
            assert_eq!(r.dimensions(), (image.width, image.height));
            assert_eq!(image.rgba.len(), (image.width * image.height * 4) as usize);
            let (w, h) = coverage_box(&image);
            // The orthographic vertical span stays fixed. A square remains
            // square in screen pixels at all target aspect ratios.
            assert!(w.abs_diff(h) <= 1, "stretched quad: {w}x{h}");
            assert!(h.abs_diff(image.height / 2) <= 2, "wrong scale: {h}");
            println!("{}x{} -> coverage {w}x{h}", image.width, image.height);
            image
        };
        let original = draw(&renderer);
        assert!(!renderer.resize(96, 96).unwrap());
        assert_eq!(renderer.capture().unwrap().rgba, original.rgba);
        for (w, h) in [(0, 96), (96, 0), (4097, 96), (u32::MAX, 1)] {
            assert!(renderer.resize(w, h).is_err());
            assert_eq!(renderer.dimensions(), (96, 96));
            assert_eq!(renderer.capture().unwrap().rgba, original.rgba);
        }
        assert!(renderer.resize(192, 96).unwrap());
        draw(&renderer);
        assert!(renderer.resize(96, 192).unwrap());
        draw(&renderer);
        assert!(renderer.resize(96, 96).unwrap());
        assert_eq!(
            draw(&renderer).rgba,
            original.rgba,
            "roundtrip changed pixels"
        );
    }
}

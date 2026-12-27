//! Opaque neutral ground and world-aligned metric grid. True rasterized geometry.
use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use rabbit_render::{BoundSurface, OffscreenRenderer, RenderResult, VertexMaterial};
pub(super) struct Ground {
    pub mesh: BoundSurface,
    pub frame: SurfaceFrame,
}
impl Ground {
    pub fn new(renderer: &OffscreenRenderer) -> RenderResult<Self> {
        let mut p = Vec::new();
        let mut ix = Vec::new();
        let mut mat = Vec::new();
        let mut quad = |x: f32, z: f32, w: f32, h: f32, y: f32, c: [f32; 3]| {
            let i = p.len() as u32;
            p.extend([[x, y, z], [x, y, z + h], [x + w, y, z + h], [x + w, y, z]]);
            ix.extend([i, i + 1, i + 2, i, i + 2, i + 3]);
            mat.extend([VertexMaterial::new(c, 0.82, 0., false); 4]);
        };
        quad(-3., -3., 6., 6., -0.004, [0.095, 0.112, 0.12]);
        for i in -12..=12 {
            let x = i as f32 * 0.25;
            let (w, color) = if i % 4 == 0 {
                (0.005, [0.17, 0.193, 0.20])
            } else {
                (0.0025, [0.125, 0.146, 0.15])
            };
            quad(x - w * 0.5, -3., w, 6., -0.003, color);
            quad(-3., x - w * 0.5, 6., w, -0.002, color);
        }
        let topology = SurfaceTopology {
            mesh_id: 0x524142424954464c,
            lod: 0,
            vertex_count: p.len() as u32,
            indices: ix,
        };
        let frame = SurfaceFrame {
            mesh_id: topology.mesh_id,
            time_s: 0.,
            normals: vec![[0., 1., 0.]; p.len()],
            positions: p,
        };
        let mesh = renderer.bind_materials(&topology, &mat)?;
        renderer.init_material_reference(&mesh, &frame)?;
        Ok(Self { mesh, frame })
    }
}

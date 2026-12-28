//! Stationary matte world plane; metric grid rendered analytically by the
//! ground-specific surface instance. No coplanar grid triangle strips.
use rabbit_contracts::{SurfaceFrame, SurfaceTopology};
use rabbit_render::{BoundSurface, OffscreenRenderer, RenderResult, VertexMaterial};
pub(super) struct Ground {
    pub mesh: BoundSurface,
    pub frame: SurfaceFrame,
}
impl Ground {
    pub fn new(renderer: &OffscreenRenderer) -> RenderResult<Self> {
        // Extent exceeds the supported ±64m placement and inspection volume.
        // True horizon comes from camera rays/clip planes, not a 6m board.
        let h = 128.;
        let y = -0.004;
        let p = vec![[-h, y, -h], [-h, y, h], [h, y, h], [h, y, -h]];
        let topology = SurfaceTopology {
            mesh_id: 0x524142424954464c,
            lod: 0,
            vertex_count: p.len() as u32,
            indices: vec![0, 1, 2, 0, 2, 3],
        };
        let frame = SurfaceFrame {
            mesh_id: topology.mesh_id,
            time_s: 0.,
            normals: vec![[0., 1., 0.]; p.len()],
            positions: p,
        };
        let mat = [VertexMaterial::new([0.095, 0.112, 0.12], 0.82, 0., false); 4];
        let mesh = renderer.bind_materials(&topology, &mat)?;
        renderer.init_material_reference(&mesh, &frame)?;
        Ok(Self { mesh, frame })
    }
}

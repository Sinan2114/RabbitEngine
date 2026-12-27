//! Local surface-service ABI: SI metres, right-handed, +Y up, CCW outside.
//! Topology is persistent. Reuse snapshot arrays; changing topology changes mesh_id.
#[derive(Clone, Debug)]
pub struct SurfaceTopology {
    pub mesh_id: u64,
    pub lod: u8,
    pub vertex_count: u32,
    pub indices: Vec<u32>,
}
#[derive(Clone, Debug)]
pub struct SurfaceFrame {
    pub mesh_id: u64,
    pub time_s: f64,
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
}
pub trait SurfaceSource {
    fn topology(&self) -> &SurfaceTopology;
    fn frame(&self) -> &SurfaceFrame;
}
impl SurfaceTopology {
    pub fn validate(&self) -> Result<(), &'static str> {
        if self.vertex_count < 3
            || self.indices.is_empty()
            || !self.indices.chunks_exact(3).remainder().is_empty()
        {
            return Err("expected non-empty indexed triangle surface");
        }
        if self.indices.len() > u32::MAX as usize
            || self.indices.iter().any(|&i| i >= self.vertex_count)
        {
            return Err("index count or index out of bounds");
        }
        if self
            .indices
            .chunks_exact(3)
            .any(|t| t[0] == t[1] || t[0] == t[2] || t[1] == t[2])
        {
            return Err("repeated vertex index within a triangle");
        }
        Ok(())
    }
    pub fn validate_frame(&self, frame: &SurfaceFrame) -> Result<(), &'static str> {
        if self.mesh_id != frame.mesh_id {
            return Err("snapshot/topology ID mismatch");
        }
        let count = self.vertex_count as usize;
        if frame.positions.len() != count || frame.normals.len() != count {
            return Err("snapshot vertex count mismatch");
        }
        if !frame.time_s.is_finite() || frame.time_s < 0.0 {
            return Err("invalid snapshot time");
        }
        if frame.positions.iter().flatten().any(|v| !v.is_finite()) {
            return Err("non-finite vertex");
        }
        if frame.normals.iter().any(|n| {
            let n2 = n.iter().map(|x| x * x).sum::<f32>();
            !(0.98..=1.02).contains(&n2)
        }) {
            return Err("expected finite unit normals");
        }
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn mesh() -> SurfaceTopology {
        SurfaceTopology {
            mesh_id: 3,
            lod: 0,
            vertex_count: 3,
            indices: vec![0, 1, 2],
        }
    }
    fn frame() -> SurfaceFrame {
        SurfaceFrame {
            mesh_id: 3,
            time_s: 0.,
            positions: vec![[0.; 3]; 3],
            normals: vec![[0., 1., 0.]; 3],
        }
    }
    #[test]
    fn checks_mesh_indices() {
        let mut m = mesh();
        assert!(m.validate().is_ok());
        m.indices[2] = 3;
        assert!(m.validate().is_err());
    }
    #[test]
    fn checks_identity_and_normals() {
        let m = mesh();
        let mut f = frame();
        assert!(m.validate_frame(&f).is_ok());
        f.mesh_id = 2;
        assert!(m.validate_frame(&f).is_err());
        f.mesh_id = 3;
        f.normals[1][0] = f32::NAN;
        assert!(m.validate_frame(&f).is_err());
    }
    #[test]
    fn invalid_length_or_time_rejected() {
        let mut f = frame();
        f.time_s = -1.;
        assert!(mesh().validate_frame(&f).is_err());
        f.time_s = 0.;
        f.positions.pop();
        assert!(mesh().validate_frame(&f).is_err());
    }
}

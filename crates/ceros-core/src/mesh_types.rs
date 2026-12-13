/// Polyline vertices stored as flat `[x0, y0, z0, x1, y1, z1, ...]`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct PolylineData {
    pub positions: Vec<f32>,
}

/// Indexed triangle mesh with per-vertex normals and normalized `[0, 1]` `(u, v)` coordinates.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MeshData {
    pub positions: Vec<f32>,
    pub normals: Vec<f32>,
    pub uvs: Vec<f32>,
    pub indices: Vec<u32>,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct TessellateOptions {
    pub tolerance: Option<f64>,
    pub max_divisions: Option<usize>,
}

impl MeshData {
    pub fn vertex_count(&self) -> usize {
        self.positions.len() / 3
    }

    pub fn triangle_count(&self) -> usize {
        self.indices.len() / 3
    }

    pub fn merge(meshes: &[MeshData]) -> MeshData {
        let nv: usize = meshes.iter().map(|m| m.vertex_count()).sum();
        let ni: usize = meshes.iter().map(|m| m.indices.len()).sum();
        let mut out = MeshData {
            positions: Vec::with_capacity(nv * 3),
            normals: Vec::with_capacity(nv * 3),
            uvs: Vec::with_capacity(nv * 2),
            indices: Vec::with_capacity(ni),
        };
        let mut base = 0u32;
        for m in meshes {
            out.positions.extend_from_slice(&m.positions);
            out.normals.extend_from_slice(&m.normals);
            out.uvs.extend_from_slice(&m.uvs);
            out.indices.extend(m.indices.iter().map(|&idx| idx + base));
            base += m.vertex_count() as u32;
        }
        out
    }
}

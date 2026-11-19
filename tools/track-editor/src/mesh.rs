//! The built track's render mesh for the browser's 3D view (APE-412):
//! `GET /api/track/{id}/mesh?build=`, binary little-endian:
//!
//! ```text
//! u32 vertex count V, u32 index count I,
//! f32 x 3V positions (track frame [m], z up from the frame's z0),
//! f32 x 3V normals, f32 x 3V colours (linear RGB),
//! u32 x I indices (triangles, counter-clockwise from above)
//! ```
//!
//! `Track::render_mesh()`: the track surface (asphalt, lines, kerbs,
//! verge, run-off, pit lane) and the terrain lattice that is not flat, as
//! the sim's renderer draws them.

use crate::api::{Entry, Server};
use crate::workspace::Build;

/// The mesh's bytes (see the module's header).
pub fn encode(positions: &[[f32; 3]], normals: &[[f32; 3]], colours: &[[f32; 3]], indices: &[u32]) -> Vec<u8> {
    let v = positions.len();
    let mut out = Vec::with_capacity(8 + 36 * v + 4 * indices.len());
    out.extend_from_slice(&(v as u32).to_le_bytes());
    out.extend_from_slice(&(indices.len() as u32).to_le_bytes());
    for list in [positions, normals, colours] {
        for p in list.iter().take(v) {
            for c in p {
                out.extend_from_slice(&c.to_le_bytes());
            }
        }
    }
    for i in indices {
        out.extend_from_slice(&i.to_le_bytes());
    }
    out
}

/// A build's render mesh, encoded.
pub fn mesh(server: &Server, e: &Entry, build: Build) -> Result<Vec<u8>, String> {
    let b = crate::section::built(&server.ws, &e.info, build)?;
    let (vertices, indices) = b.track.render_mesh();
    let f3 = |v: apex_core::math::Vec3| [v.x as f32, v.y as f32, v.z as f32];
    let positions: Vec<[f32; 3]> = vertices.iter().map(|v| f3(v.position)).collect();
    let normals: Vec<[f32; 3]> = vertices.iter().map(|v| f3(v.normal)).collect();
    let colours: Vec<[f32; 3]> = vertices.iter().map(|v| v.color).collect();
    Ok(encode(&positions, &normals, &colours, &indices))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Counts, then the three arrays and the indices, little-endian.
    #[test]
    fn encodes_counts_arrays_and_indices() {
        let b = encode(&[[1.0, 2.0, 3.0], [4.0, 5.0, 6.5]], &[[0.0, 0.0, 1.0]; 2], &[[0.5, 0.25, 0.125]; 2], &[0, 1, 1]);
        assert_eq!(b.len(), 8 + 2 * 36 + 12);
        let u32_at = |k: usize| u32::from_le_bytes(b[k..k + 4].try_into().unwrap());
        let f32_at = |k: usize| f32::from_le_bytes(b[k..k + 4].try_into().unwrap());
        assert_eq!((u32_at(0), u32_at(4)), (2, 3));
        assert_eq!(f32_at(8 + 5 * 4), 6.5);
        assert_eq!(f32_at(8 + 24 + 2 * 4), 1.0);
        assert_eq!(f32_at(8 + 48 + 4), 0.25);
        assert_eq!((u32_at(80), u32_at(84), u32_at(88)), (0, 1, 1));
    }
}

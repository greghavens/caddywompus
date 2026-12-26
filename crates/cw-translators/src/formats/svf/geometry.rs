//! OpenCTM geometry, local bounds and face picking data.

use super::{Stream, pack::PackWriter};
use crate::atf::model::AtfMesh;
use crate::error::{Result, TranslatorError};
use serde_json::{Value, json};
use std::collections::BTreeMap;

#[derive(Clone, Copy)]
pub(super) struct Bounds {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

impl Bounds {
    pub fn empty() -> Self {
        Self {
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
        }
    }
    pub fn add(&mut self, p: [f64; 3]) {
        for (i, x) in p.into_iter().enumerate() {
            self.min[i] = self.min[i].min(x);
            self.max[i] = self.max[i].max(x);
        }
    }
    pub fn center(&self) -> [f64; 3] {
        std::array::from_fn(|i| (self.min[i] + self.max[i]) * 0.5)
    }
    pub fn write(&self, w: &mut PackWriter) {
        w.vec3f(self.min.map(|v| v as f32));
        w.vec3f(self.max.map(|v| v as f32));
    }
}

// Face indices address the same vertices as the mesh. Suppress internal
// diagonals between triangles of a single source face.
fn topology(mesh: &AtfMesh) -> Value {
    let mut faces = BTreeMap::<u32, Vec<u32>>::new();
    let mut edges = BTreeMap::new();
    for (i, &triangle) in mesh.triangles.iter().enumerate() {
        let face = mesh.face_segments.get(i).copied().unwrap_or(i as u32);
        faces.entry(face).or_default().extend(triangle);
        for j in 0..3 {
            let a = triangle[j];
            let b = triangle[(j + 1) % 3];
            let edge = edges
                .entry([a.min(b), a.max(b)])
                .or_insert((face, 0, false));
            edge.1 += 1;
            edge.2 |= edge.0 != face;
        }
    }
    let faces: Vec<_> = faces
        .into_iter()
        .map(|(id, index)| json!({"id":id.to_string(),"indexList":index}))
        .collect();
    let edges: Vec<_> = edges
        .into_iter()
        .filter(|(_, (_, count, seam))| *count == 1 || *seam)
        .map(|(pair, _)| json!({"id":"","indexList":pair}))
        .collect();
    json!({"faces":faces,"edges":edges,"vertices":[]})
}

pub(super) struct Geometry {
    pub bounds: Bounds,
    pub translation: [f64; 3],
    pub topology: Value,
}

pub(super) fn write(
    mesh: &AtfMesh,
    pack: &mut PackWriter,
    metadata: &mut PackWriter,
) -> Result<Geometry> {
    let invalid = || TranslatorError::invalid("invalid SVF mesh");
    if mesh.is_empty()
        || mesh
            .triangles
            .iter()
            .flatten()
            .any(|&i| i as usize >= mesh.positions.len())
    {
        return Err(invalid());
    }
    let mut world = Bounds::empty();
    for p in &mesh.positions {
        let xyz = [p.x, p.y, p.z];
        if !xyz.iter().all(|x| (*x as f32).is_finite()) {
            return Err(invalid());
        }
        world.add(xyz);
    }
    let center = world.center();
    let count = u32::try_from(mesh.triangles.len()).map_err(|_| invalid())?;
    let index = u32::try_from(pack.entry_count()).map_err(|_| invalid())?;
    let textured = mesh.uvs.len() == mesh.positions.len();
    Stream::Geometry.begin(pack);
    pack.bytes(b"OCTM");
    pack.u32(5);
    pack.bytes(b"RAW\0");
    pack.u32(u32::try_from(mesh.positions.len()).map_err(|_| invalid())?);
    pack.u32(count);
    pack.u32(u32::from(textured));
    pack.u32(0);
    pack.u32(1);
    pack.u32(0);
    pack.bytes(b"INDX");
    for &i in mesh.triangles.iter().flatten() {
        pack.u32(i)
    }
    pack.bytes(b"VERT");
    let mut bounds = Bounds::empty();
    for p in &mesh.positions {
        let local = [p.x - center[0], p.y - center[1], p.z - center[2]].map(|x| x as f32);
        bounds.add(local.map(f64::from));
        pack.vec3f(local);
    }
    pack.bytes(b"NORM");
    let computed;
    let normals = if mesh.normals.len() == mesh.positions.len() {
        &mesh.normals
    } else {
        computed = mesh.computed_normals();
        &computed
    };
    for n in normals {
        pack.vec3f([n.x as f32, n.y as f32, n.z as f32]);
    }
    if textured {
        pack.bytes(b"TEXC");
        pack.u32(0);
        pack.u32(0);
        for &uv in &mesh.uvs {
            for x in uv {
                pack.f32(x as f32)
            }
        }
    }
    Stream::Metadata.begin(metadata);
    metadata.u8(0);
    bounds.write(metadata);
    metadata.u16(count.min(u16::MAX.into()) as u16);
    metadata.pack_reference("0.pf", index);
    metadata.u32(index);
    Ok(Geometry {
        bounds,
        translation: center.map(|x| x * 10.),
        topology: topology(mesh),
    })
}

//! Extract face subsets without losing face handles, edge metadata or loop trims.
use crate::BRepBody;
use cw_topology::{EdgeId, FaceId, FaceSides, LumpId, ShellId, Topology, TopologyParts, VertexId};

/// A body holding the faces `keep` of `body` (face handles of `body`), in
/// their shells and lumps. With `open` every kept shell becomes an open
/// sheet (its faces material on neither side). Unused edges and vertices,
/// and shells and lumps left without faces, are dropped.
#[must_use]
pub fn keep_faces(body: &BRepBody, keep: &[FaceId], open: bool) -> BRepBody {
    let mut out = body.clone();
    let remove: Vec<FaceId> = body
        .faces()
        .into_iter()
        .filter(|f| !keep.contains(f))
        .collect();
    if !remove.is_empty() {
        out.remove_faces(&remove);
    }
    if open {
        let parts = out.topology_mut().parts_mut();
        for shell in &mut parts.shells {
            shell.closed = false;
            shell.void = false;
        }
        for face in &mut parts.faces {
            face.sides = FaceSides::Sheet;
        }
    }
    compact(out)
}

/// Drops the edges and vertices no co-edge uses, and the shells and lumps
/// without faces or wires, keeping the face slots (and so the face handles)
/// of `body`.
#[must_use]
pub fn compact(body: BRepBody) -> BRepBody {
    let old = body.topology().parts();
    // Shells and lumps that still hold something.
    let shell_live: Vec<bool> = old
        .shells
        .iter()
        .map(|s| !s.faces.is_empty() || !s.wires.is_empty())
        .collect();
    let mut shell_map = vec![None; old.shells.len()];
    let mut lump_map = vec![None; old.lumps.len()];
    let mut parts = TopologyParts::default();
    for (li, lump) in old.lumps.iter().enumerate() {
        let shells: Vec<usize> = lump
            .shells
            .iter()
            .map(|s| s.index() as usize)
            .filter(|s| shell_live.get(*s).copied().unwrap_or(false))
            .collect();
        if shells.is_empty() {
            continue;
        }
        let new_lump = LumpId::new(parts.lumps.len() as u32);
        lump_map[li] = Some(new_lump);
        let mut kept = lump.clone();
        kept.shells = Vec::new();
        for s in shells {
            let new_shell = ShellId::new(parts.shells.len() as u32);
            shell_map[s] = Some(new_shell);
            kept.shells.push(new_shell);
            let mut shell = old.shells[s].clone();
            shell.lump = new_lump;
            parts.shells.push(shell);
        }
        parts.lumps.push(kept);
    }
    for body_entity in &old.bodies {
        let mut kept = body_entity.clone();
        kept.lumps = body_entity
            .lumps
            .iter()
            .filter_map(|l| lump_map.get(l.index() as usize).copied().flatten())
            .collect();
        parts.bodies.push(kept);
    }
    // Faces keep their slots; their shells are renumbered.
    parts.faces = old.faces.clone();
    for face in &mut parts.faces {
        if let Some(Some(s)) = shell_map.get(face.shell.index() as usize) {
            face.shell = *s;
        }
    }
    parts.loops = old.loops.clone();
    parts.coedges = old.coedges.clone();
    parts.wires = old.wires.clone();
    // Edges used by a co-edge, and vertices used by a kept edge.
    let mut edge_used = vec![false; old.edges.len()];
    for c in &old.coedges {
        if let Some(u) = edge_used.get_mut(c.edge.index() as usize) {
            *u = true;
        }
    }
    let mut edge_map = vec![None; old.edges.len()];
    let mut vertex_map = vec![None; old.vertices.len()];
    for (ei, edge) in old.edges.iter().enumerate() {
        if !edge_used[ei] {
            continue;
        }
        edge_map[ei] = Some(EdgeId::new(parts.edges.len() as u32));
        for v in [edge.start, edge.end] {
            let vi = v.index() as usize;
            if vertex_map[vi].is_none() {
                vertex_map[vi] = Some(VertexId::new(parts.vertices.len() as u32));
                parts.vertices.push(old.vertices[vi].clone());
            }
        }
        let mut kept = edge.clone();
        kept.start = vertex_map[edge.start.index() as usize].unwrap_or(edge.start);
        kept.end = vertex_map[edge.end.index() as usize].unwrap_or(edge.end);
        parts.edges.push(kept);
    }
    for c in &mut parts.coedges {
        if let Some(Some(e)) = edge_map.get(c.edge.index() as usize) {
            c.edge = *e;
        }
    }
    for v in &mut parts.vertices {
        v.edges = v
            .edges
            .iter()
            .filter_map(|e| edge_map.get(e.index() as usize).copied().flatten())
            .collect();
    }
    for wire in &mut parts.wires {
        if let cw_topology::WireOwner::Shell(s) = wire.owner
            && let Some(Some(n)) = shell_map.get(s.index() as usize)
        {
            wire.owner = cw_topology::WireOwner::Shell(*n);
        }
    }
    // Rebuild the cached extent and face senses together with the adjacency
    // indices. A sheet subset need not span the original solid's bounds.
    body.with_edited_topology(Topology::from_parts(parts))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_math::{Point3, Vector3};

    #[test]
    fn extracting_a_sheet_keeps_face_identity_and_refreshes_its_bounds() {
        let bounds =
            OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 2., 4., 6.)
                .unwrap();
        let mut original = TemporaryBRepManager::get().create_box(&bounds).unwrap();
        let faces = original.faces();
        let keep = faces[4];
        for edge in &mut original.topology_mut().parts_mut().edges {
            edge.tolerance = Some(0.0002);
            edge.stored_parameters = Some((0., 1.));
        }
        for vertex in &mut original.topology_mut().parts_mut().vertices {
            vertex.tolerance = Some(0.0003);
        }
        let sheet = keep_faces(&original, &[keep], true);
        assert_eq!(sheet.faces(), [keep]);
        assert!(sheet.face(faces[0]).is_none());
        assert!(sheet.is_double_sided(keep));
        assert_eq!(sheet.vertices().len(), 4);
        assert_eq!(sheet.edges().len(), 4);
        assert!(
            sheet
                .topology()
                .parts()
                .edges
                .iter()
                .all(|e| e.tolerance == Some(0.0002) && e.stored_parameters == Some((0., 1.)))
        );
        assert!(
            sheet
                .topology()
                .parts()
                .vertices
                .iter()
                .all(|v| v.tolerance == Some(0.0003))
        );
        let bb = sheet.bounding_box();
        let size = bb.max - bb.min;
        assert!(size.x.min(size.y).min(size.z).abs() < 1e-9);
        assert_eq!(original.faces(), faces);
        assert!(!original.is_double_sided(keep));
        let again = keep_faces(&sheet, &[keep], true);
        assert_eq!(again.faces(), [keep]);
        assert_eq!(again.bounding_box(), bb);
    }
}

//! Building a body from a subset of another body's faces: the shared step of unstitch,
//! surface delete face and the healing operations, which all hand back bodies made of
//! faces taken, in order, from their inputs.

use std::collections::HashMap;

use cw_topology::{EdgeId, FaceId, Topology, VertexId};

use crate::body::BRepBody;
use crate::error::BRepError;

/// The source→copy maps of one extraction.
#[derive(Default)]
pub(crate) struct ExtractMap {
    /// Source vertex slot → copied vertex.
    pub(crate) vertices: HashMap<VertexId, VertexId>,
    /// Source edge slot → copied edge.
    pub(crate) edges: HashMap<EdgeId, EdgeId>,
    /// Source face slot → copied face.
    pub(crate) faces: HashMap<FaceId, FaceId>,
}

/// One shell of an extracted body: its faces (topology slots of the source body) and
/// whether it is marked closed.
pub(crate) struct ShellSpec {
    /// The faces, in the order they go into the shell.
    pub(crate) faces: Vec<FaceId>,
    /// The stored closed flag of the shell.
    pub(crate) closed: bool,
}

/// Builds a new temporary body with one lump per entry of `lumps`, each holding its
/// shells in order. Faces keep their surfaces, loops, co-edge order and directions, their
/// double-sided and reversed marks; edges and vertices are copied in the order the faces
/// first reach them, an edge or vertex reached twice copied once. Faces are topology
/// slots of `body`.
///
/// # Errors
/// An internal error (code 2) when a face, loop, co-edge, edge or vertex does not
/// resolve in the source.
pub(crate) fn extract(
    body: &BRepBody,
    lumps: &[Vec<ShellSpec>],
) -> Result<(BRepBody, ExtractMap), BRepError> {
    let src = body.topology();
    let mut out = Topology::new();
    let out_body = out.add_body();
    let mut map = ExtractMap::default();
    let fail = || BRepError::internal("the faces to copy do not resolve");
    let mut reversed = Vec::new();
    let mut double_sided = Vec::new();
    for shells in lumps {
        let lump = out.add_lump(out_body).map_err(|_| fail())?;
        for spec in shells {
            let shell = out.add_shell(lump, spec.closed).map_err(|_| fail())?;
            for &face in &spec.faces {
                let rec = src.face(face).ok_or_else(fail)?;
                let new_face = out
                    .add_face(rec.surface.clone(), shell)
                    .map_err(|_| fail())?;
                map.faces.insert(face, new_face);
                if body.slot_is_param_reversed(face) {
                    reversed.push(new_face);
                }
                if body.slot_is_double_sided(face) {
                    double_sided.push(new_face);
                }
                for &loop_id in &rec.loops {
                    let loop_rec = src.loop_(loop_id).ok_or_else(fail)?;
                    let new_loop = out.add_loop(new_face).map_err(|_| fail())?;
                    for &coedge in &loop_rec.coedges {
                        let c = src.coedge(coedge).ok_or_else(fail)?;
                        let edge = copy_edge(src, c.edge, &mut out, &mut map).ok_or_else(fail)?;
                        out.add_coedge(edge, new_loop, c.forward)
                            .map_err(|_| fail())?;
                    }
                }
            }
        }
    }
    let extent =
        crate::extent::topology_extent(&out, &|f: FaceId| reversed.contains(&f));
    let mut result = BRepBody::from_topology(out, extent);
    for face in reversed {
        result.mark_param_reversed(face);
    }
    for face in double_sided {
        result.mark_double_sided(face);
    }
    result.set_assembly_transform(body.assembly_transform());
    Ok((result, map))
}

/// Copies `edge` (and its vertices) from `src` into `out` once.
pub(crate) fn copy_edge(
    src: &Topology,
    edge: EdgeId,
    out: &mut Topology,
    map: &mut ExtractMap,
) -> Option<EdgeId> {
    if let Some(&id) = map.edges.get(&edge) {
        return Some(id);
    }
    let rec = src.edge(edge)?;
    let start = copy_vertex(src, rec.start, out, map)?;
    let end = copy_vertex(src, rec.end, out, map)?;
    let id = out.add_edge(rec.curve.clone(), start, end).ok()?;
    map.edges.insert(edge, id);
    Some(id)
}

/// Copies `vertex` from `src` into `out` once.
pub(crate) fn copy_vertex(
    src: &Topology,
    vertex: VertexId,
    out: &mut Topology,
    map: &mut ExtractMap,
) -> Option<VertexId> {
    if let Some(&id) = map.vertices.get(&vertex) {
        return Some(id);
    }
    let point = src.vertex(vertex)?.point;
    let id = out.add_vertex(point);
    map.vertices.insert(vertex, id);
    Some(id)
}

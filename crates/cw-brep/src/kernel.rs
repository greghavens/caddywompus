//! The kernel boundary (§8): the operations `TemporaryBRepManager` delegates to, read
//! from the decompiled `Ns::ASMInterface` / `SMI_*` call sets. Every function here works
//! on whole topologies (the kernel's own bodies) and never mutates its inputs: the
//! manager copies first (`copyBody`) exactly as the implementation does.
//!
//! A wire body — the result of copying a loop or an edge, and of the wire-building
//! operations — is represented as a body whose edges are free entities (no faces, loops
//! or co-edges reference them); the body exposes them through [`BRepBody::edges`]. The
//! builder's wire definitions are inert (§7.1), so this is the only wire channel in the
//! crate's topology model.

use std::collections::HashMap;

use cw_geom::{Curve3D, Line3D, Plane, Surface};
use cw_math::{BoundingBox3, Matrix4, OrientedBoundingBox3, Point3, Vector3};
use cw_topology::{EdgeId, FaceId, LoopId, LumpId, Topology, VertexId};

use crate::body::BRepBody;
use crate::error::BRepError;

/// `ASMInterface::copyBody`: the full copy of a body (§8 `copy`). The copy is a new
/// temporary body; the input is never touched. The transient flags are forced on (a
/// copied body is temporary whatever the source was), the assembly-context transform
/// and the extent ride along.
#[must_use]
pub fn copy_body(body: &BRepBody) -> BRepBody {
    let mut copy = body.clone();
    copy.set_is_transient(true);
    copy.set_is_temporary(true);
    copy
}

/// `copy` of one face: a single-face sheet body (§8). The face keeps its surface and
/// its loops (with their co-edge directions); the edges and vertices it references are
/// copied with it. The input body is never touched.
///
/// # Errors
/// A validation failure for `bRepEntity` when the face id does not resolve in the body;
/// a copy failure (`Body copy failed`) when the face carries a dangling loop or
/// co-edge (the kernel copy fails on incomplete topology).
pub fn copy_face(body: &BRepBody, face: FaceId) -> Result<BRepBody, BRepError> {
    let src = body.topology();
    let Some(face_rec) = src.face(face) else {
        return Err(BRepError::validation("bRepEntity"));
    };
    let loops = face_rec.loops.clone();
    let surface = face_rec.surface.clone();

    let mut out = Topology::new();
    let out_body = out.add_body();
    let Ok(lump) = out.add_lump(out_body) else {
        return Err(copy_failed());
    };
    let Ok(shell) = out.add_shell(lump, false) else {
        return Err(copy_failed());
    };
    let Ok(out_face) = out.add_face(surface, shell) else {
        return Err(copy_failed());
    };

    let mut map = CopyMap::default();
    if !copy_loop_chain(src, &loops, &mut out, out_face, &mut map) {
        return Err(copy_failed());
    }
    Ok(finish(out))
}

/// `copy` of one loop: a wire body with one edge per loop edge (§8). The loop's
/// co-edge order is kept; an edge referenced twice by the loop (a seam) appears once.
/// The input body is never touched.
///
/// # Errors
/// A validation failure for `bRepEntity` when the loop id does not resolve; a copy
/// failure (`Body copy failed`) on a dangling loop or co-edge.
pub fn copy_loop(body: &BRepBody, loop_id: LoopId) -> Result<BRepBody, BRepError> {
    let src = body.topology();
    let Some(loop_rec) = src.loop_(loop_id) else {
        return Err(BRepError::validation("bRepEntity"));
    };
    let coedges = loop_rec.coedges.clone();

    let mut out = Topology::new();
    let out_body = out.add_body();
    // A wire body has no faces: the co-edges are dropped and their edges copied as
    // free entities, in loop order.
    let mut map = CopyMap::default();
    for coedge in &coedges {
        let Some(coedge_rec) = src.coedge(*coedge) else {
            return Err(copy_failed());
        };
        copy_one_edge(src, coedge_rec.edge, &mut out, &mut map);
    }
    if map.edges.is_empty() {
        return Err(copy_failed());
    }
    let _ = out_body;
    Ok(finish(out))
}

/// `copy` of one edge: a wire body with that one edge (§8). The edge's curve and its
/// two vertices are copied; the input body is never touched.
///
/// # Errors
/// A validation failure for `bRepEntity` when the edge id does not resolve; a copy
/// failure (`Body copy failed`) on a dangling edge.
pub fn copy_edge_entity(body: &BRepBody, edge: EdgeId) -> Result<BRepBody, BRepError> {
    let src = body.topology();
    let Some(edge_rec) = src.edge(edge) else {
        return Err(BRepError::validation("bRepEntity"));
    };
    let curve = edge_rec.curve.clone();
    let start = edge_rec.start;
    let end = edge_rec.end;

    let mut out = Topology::new();
    let out_body = out.add_body();
    let mut map = CopyMap::default();
    let start_vid = copy_vertex(src, start, &mut out, &mut map);
    let end_vid = copy_vertex(src, end, &mut out, &mut map);
    if out.add_edge(curve, start_vid, end_vid).is_err() {
        return Err(copy_failed());
    }
    let _ = out_body;
    Ok(finish(out))
}

/// `ASMInterface::transformBody`: applies the 4×4 homogeneous `matrix` to every vertex,
/// edge curve and face surface of the body, in place (§8 `transform`). The identity matrix
/// is skipped (the interface layer skips it before the kernel call). Scale, reflection and
/// shear are all accepted — the layer makes no rigidity check. The body is left unchanged
/// when any geometry rejects the matrix (the kernel transform is all-or-nothing here: the
/// parts are transformed on a clone and committed only when every piece accepts).
///
/// # Errors
/// The geometry kernel's rejection of the matrix (a NURBS curve or surface rejects a
/// non-finite one, mapped through the geometry error); the body is then untouched.
pub fn transform_body(body: &mut BRepBody, matrix: &Matrix4) -> Result<(), BRepError> {
    if *matrix == Matrix4::IDENTITY {
        return Ok(());
    }
    let mut parts = body.topology().parts().clone();
    for vertex in &mut parts.vertices {
        vertex.point = vertex.point.transformed(matrix);
    }
    for edge in &mut parts.edges {
        edge.curve.transform_by(matrix)?;
    }
    for face in &mut parts.faces {
        face.surface.transform_by(matrix)?;
    }
    // The extent follows the transformed vertices (the crate's sampling rule; see
    // `UNCERTAIN.md`).
    let points: Vec<Point3> = parts.vertices.iter().map(|v| v.point).collect();
    let extent = BoundingBox3::from_points(&points).unwrap_or(BoundingBox3::EMPTY);
    *body.topology_mut().parts_mut() = parts;
    body.set_bounding_box(extent);
    Ok(())
}

/// `ASMInterface::createBlock` (then transform, which here is the oriented box itself):
/// the temporary solid box of §8 `createBox`. The faces are added in the recorded order
/// (+height, −height, −width, −length, +width, +length) and every edge is referenced by
/// exactly the two faces it bounds, so the single shell is closed and the body is a
/// solid. A zero height collapses the box to its mid-plane rectangle: one planar face,
/// four edges, four vertices, one open shell (only "zero volume" is recorded; the
/// topology is pinned in `UNCERTAIN.md`).
///
/// The recorded entity numbering is flat — faces 0–5, then edges 6–17, then vertices
/// 18–25 under one counter — which per-array ids do not reproduce; the per-array order
/// and the relative orders are kept (a divergence, not an open question).
///
/// The extent is the box's own axis-aligned extent: the construction knows it exactly,
/// so the vertex-sampling rule does not apply.
///
/// # Errors
/// A geometry rejection of an edge curve when a dimension is below the global point
/// tolerance: such an edge has coincident ends under it, which the crate's
/// edge-validity rule rejects (the same rule the builder's curve check applies; the
/// recorded behaviour for sub-tolerance dimensions is open, `UNCERTAIN.md`). Recorded
/// inputs (dimensions above the tolerance) never fail: the oriented box validated its
/// sizes and directions at creation, the manager rejects a zero length or width before
/// calling in, and the topology references are created in order.
pub fn build_box(obb: &OrientedBoundingBox3) -> Result<BRepBody, BRepError> {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).expect("the body was just added");
    if obb.height() > 0.0 {
        add_box_solid(&mut topo, lump, obb)?;
    } else {
        add_box_sheet(&mut topo, lump, obb)?;
    }
    Ok(BRepBody::from_topology(topo, obb.axis_aligned()))
}

/// The eight vertices, twelve edges and six faces of the closed box solid. The corner
/// indices follow `OrientedBoundingBox3::corners`: bit 0 selects +length, bit 1 +width,
/// bit 2 +height.
fn add_box_solid(
    topo: &mut Topology,
    lump: LumpId,
    obb: &OrientedBoundingBox3,
) -> Result<(), BRepError> {
    let corners = obb.corners();
    let verts: Vec<VertexId> = corners.iter().map(|c| topo.add_vertex(*c)).collect();

    // The twelve edges, stored from the lower to the higher corner index.
    let pairs: [(usize, usize); 12] = [
        (0, 1),
        (0, 2),
        (0, 4),
        (1, 3),
        (1, 5),
        (2, 3),
        (2, 6),
        (3, 7),
        (4, 5),
        (4, 6),
        (5, 7),
        (6, 7),
    ];
    let mut edges: Vec<EdgeId> = Vec::with_capacity(12);
    for &(a, b) in &pairs {
        let curve = Curve3D::Line(Line3D::create(corners[a], corners[b])?);
        edges.push(
            topo.add_edge(curve, verts[a], verts[b])
                .expect("vertices added"),
        );
    }
    // The edge between two corners and whether a walk from `a` to `b` follows it.
    let edge_at = |a: usize, b: usize| -> (EdgeId, bool) {
        let (lo, hi) = (a.min(b), a.max(b));
        let i = pairs
            .iter()
            .position(|&(x, y)| x == lo && y == hi)
            .expect("a box edge");
        (edges[i], lo == a)
    };

    let shell = topo.add_shell(lump, true).expect("the lump was just added");
    let center = obb.center_point();
    let (l, w, h) = (
        obb.length_direction(),
        obb.width_direction(),
        obb.height_direction(),
    );
    // (corner winding, outward normal, plane origin), in the recorded face order.
    let faces: [([usize; 4], Vector3, Point3); 6] = [
        ([4, 5, 7, 6], h, center + h * (0.5 * obb.height())),
        ([0, 2, 3, 1], -h, center + h * (-0.5 * obb.height())),
        ([0, 1, 5, 4], -w, center + w * (-0.5 * obb.width())),
        ([0, 4, 6, 2], -l, center + l * (-0.5 * obb.length())),
        ([2, 6, 7, 3], w, center + w * (0.5 * obb.width())),
        ([1, 3, 7, 5], l, center + l * (0.5 * obb.length())),
    ];
    for (winding, normal, origin) in faces {
        let plane = Plane::create(origin, normal).expect("a unit normal");
        let face = topo
            .add_face(Surface::Plane(plane), shell)
            .expect("the shell exists");
        let loop_id = topo.add_loop(face).expect("the face exists");
        for i in 0..4 {
            let (edge, forward) = edge_at(winding[i], winding[(i + 1) % 4]);
            topo.add_coedge(edge, loop_id, forward)
                .expect("the edge and loop exist");
        }
    }
    Ok(())
}

/// The zero-height collapse (§8 `createBox`): the box becomes its mid-plane rectangle —
/// one planar face (normal +height), four edges, four vertices. Only "zero volume" is
/// recorded; the topology is pinned in `UNCERTAIN.md`.
fn add_box_sheet(
    topo: &mut Topology,
    lump: LumpId,
    obb: &OrientedBoundingBox3,
) -> Result<(), BRepError> {
    let corners = obb.corners();
    // With zero height the eight corners pair up; the rectangle keeps the −height
    // half's winding (0, 1, 3, 2).
    let winding = [0usize, 1, 3, 2];
    let verts: Vec<VertexId> = winding
        .iter()
        .map(|&i| topo.add_vertex(corners[i]))
        .collect();
    let mut edges: Vec<EdgeId> = Vec::with_capacity(4);
    for i in 0..4 {
        let a = winding[i];
        let b = winding[(i + 1) % 4];
        let curve = Curve3D::Line(Line3D::create(corners[a], corners[b])?);
        edges.push(
            topo.add_edge(curve, verts[i], verts[(i + 1) % 4])
                .expect("vertices added"),
        );
    }
    // A sheet is an open shell (§7.2: a sheet body has one lump with one open shell).
    let shell = topo
        .add_shell(lump, false)
        .expect("the lump was just added");
    let plane = Plane::create(obb.center_point(), obb.height_direction()).expect("a unit normal");
    let face = topo
        .add_face(Surface::Plane(plane), shell)
        .expect("the shell exists");
    let loop_id = topo.add_loop(face).expect("the face exists");
    for edge in edges {
        topo.add_coedge(edge, loop_id, true)
            .expect("the edge and loop exist");
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// helpers

/// The source→copy maps of one kernel copy: vertices and edges keyed by their source
/// index, so a vertex or edge referenced twice (a seam) is copied once.
#[derive(Default)]
struct CopyMap {
    vertices: HashMap<usize, VertexId>,
    edges: HashMap<usize, EdgeId>,
}

/// The copy-failure message (§15.2, `Body copy failed`). The code the layer raises it
/// with is not recorded (§17 #1); the crate uses `OperationFailed`.
fn copy_failed() -> BRepError {
    BRepError::operation_failed("Body copy failed")
}

/// Copies the vertex `vertex` into `out` under `map`, returning the new id. A dangling
/// source vertex copies as the origin (the kernel copy fails later on the chain check).
fn copy_vertex(
    src: &Topology,
    vertex: VertexId,
    out: &mut Topology,
    map: &mut CopyMap,
) -> VertexId {
    if let Some(&id) = map.vertices.get(&(vertex.index() as usize)) {
        return id;
    }
    let point = src
        .vertex(vertex)
        .map(|v| v.point)
        .unwrap_or(Point3::ORIGIN);
    let id = out.add_vertex(point);
    map.vertices.insert(vertex.index() as usize, id);
    id
}

/// Copies the edge `edge` (curve + both end vertices, reusing `map`) into `out`. A
/// dangling source edge copies nothing; the caller decides when that fails.
fn copy_one_edge(
    src: &Topology,
    edge: EdgeId,
    out: &mut Topology,
    map: &mut CopyMap,
) -> Option<EdgeId> {
    if let Some(&id) = map.edges.get(&(edge.index() as usize)) {
        return Some(id);
    }
    let edge_rec = src.edge(edge)?;
    let start = copy_vertex(src, edge_rec.start, out, map);
    let end = copy_vertex(src, edge_rec.end, out, map);
    let new_edge = out.add_edge(edge_rec.curve.clone(), start, end).ok()?;
    map.edges.insert(edge.index() as usize, new_edge);
    Some(new_edge)
}

/// Copies the co-edge chains of `loops` into `out` under `face`, keeping the co-edge
/// order and directions. Returns false when any loop or co-edge dangles.
fn copy_loop_chain(
    src: &Topology,
    loops: &[LoopId],
    out: &mut Topology,
    face: FaceId,
    map: &mut CopyMap,
) -> bool {
    for loop_id in loops {
        let Some(loop_rec) = src.loop_(*loop_id) else {
            return false;
        };
        let coedges = loop_rec.coedges.clone();
        let Ok(new_loop) = out.add_loop(face) else {
            return false;
        };
        for coedge in &coedges {
            let Some(coedge_rec) = src.coedge(*coedge) else {
                return false;
            };
            let Some(new_edge) = copy_one_edge(src, coedge_rec.edge, out, map) else {
                return false;
            };
            if out
                .add_coedge(new_edge, new_loop, coedge_rec.forward)
                .is_err()
            {
                return false;
            }
        }
    }
    true
}

/// Wraps a finished topology into a temporary body. The extent follows the crate's
/// sampling rule (from the vertices; curved geometry is not sampled, `UNCERTAIN.md`).
fn finish(topo: Topology) -> BRepBody {
    let points: Vec<Point3> = topo.parts().vertices.iter().map(|v| v.point).collect();
    let extent = BoundingBox3::from_points(&points).unwrap_or(BoundingBox3::EMPTY);
    BRepBody::from_topology(topo, extent)
}

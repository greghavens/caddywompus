//! The topology entities: vertex, edge, co-edge, loop, face, shell, lump, body.
//!
//! The fields mirror the B-Rep construction spec (section 6): a co-edge is one
//! face's directed use of an edge (`BRepCoEdge`), a loop is an ordered list of
//! co-edges bounding a face (`BRepLoop`), a face carries its untrimmed surface
//! (`BRepFace.geometry`) and its shell, a shell carries its faces and its
//! closed/void flags (`BRepShell`), a lump carries its shells (`BRepLump`) and
//! a body carries its lumps (`BRepBody`).

use cw_geom::{Curve3D, Surface};
use cw_math::eval::CurveEvaluator;
use cw_math::Point3;

use crate::ids::{BodyId, CoEdgeId, EdgeId, FaceId, LoopId, LumpId, ShellId, VertexId};

/// A topological vertex: a point in centimetres (`BRepVertex`, `geometry`).
#[derive(Clone, Debug, PartialEq)]
pub struct Vertex {
    /// The vertex point.
    pub point: Point3,
}

/// A topological edge: a bounded piece of 3D curve between two vertices
/// (`BRepEdge`).
///
/// The geometry binding is the underlying [`Curve3D`]; the two end vertices are
/// the vertices at the low and high ends of the edge's parameter range. A
/// closed edge (a full circle or ellipse) has the same vertex at both ends.
#[derive(Clone, Debug, PartialEq)]
pub struct Edge {
    /// The underlying curve.
    pub curve: Curve3D,
    /// The vertex at the low end of the edge's parameter range.
    pub start: VertexId,
    /// The vertex at the high end of the edge's parameter range.
    pub end: VertexId,
}

impl Edge {
    /// True for a closed edge: the same vertex at both ends and a closed
    /// bounded curve — periodic (a full circle, ellipse or closed spline) or
    /// with parameter-range ends agreeing under the global point tolerance.
    /// Closure is determined from the curve itself, so a closed NURBS edge
    /// with one shared endpoint is closed, not a collapsed pole.
    #[must_use]
    pub fn is_closed(&self) -> bool {
        self.start == self.end && self.curve.is_closed()
    }

    /// True for a zero-length edge (a pole, e.g. the apex "edge" of a cone):
    /// the same vertex at both ends and a curve that is not closed. The
    /// curve is a stand-in — the geometry factories reject coincident points
    /// — and pole validity is governed by the surface singularity rules, not
    /// by curve-versus-vertex agreement (outcome code 37 skips poles).
    #[must_use]
    pub fn is_degenerate(&self) -> bool {
        self.start == self.end && !self.is_closed()
    }
}

/// A co-edge: one face's directed use of an edge (`BRepCoEdge`).
#[derive(Clone, Debug, PartialEq)]
pub struct CoEdge {
    /// The edge used.
    pub edge: EdgeId,
    /// The loop this co-edge belongs to.
    pub in_loop: LoopId,
    /// True when the co-edge runs along its edge (start vertex to end
    /// vertex); false when opposed to the edge (`BRepCoEdge.isOpposedToEdge`).
    pub forward: bool,
}

/// A loop: an ordered, cyclic list of co-edges bounding a face (`BRepLoop`).
#[derive(Clone, Debug, PartialEq)]
pub struct Loop {
    /// The face this loop bounds.
    pub face: FaceId,
    /// The co-edges in loop order (`BRepLoop.coEdges`).
    pub coedges: Vec<CoEdgeId>,
}

/// A face: a bounded piece of surface (`BRepFace`).
#[derive(Clone, Debug, PartialEq)]
pub struct Face {
    /// The underlying untrimmed surface (`BRepFace.geometry`): a copy of the
    /// geometry, one of the `cw-geom` surface types.
    pub surface: Surface,
    /// The shell owning the face.
    pub shell: ShellId,
    /// The loops of the face in kernel order. The first loop is the outer loop
    /// (`BRepLoop.isOuter`); the rest are the inner (hole) loops. A face on a
    /// closed periodic surface can have two loops and no inner loop; which one
    /// reports outer there is unconfirmed (see `UNCERTAIN.md`).
    pub loops: Vec<LoopId>,
}

/// A shell: a connected set of faces (`BRepShell`).
#[derive(Clone, Debug, PartialEq)]
pub struct Shell {
    /// The faces of the shell, in kernel order.
    pub faces: Vec<FaceId>,
    /// The lump owning the shell.
    pub lump: LumpId,
    /// True for a closed shell (bounds a volume).
    pub closed: bool,
    /// True for an inner shell bounding a cavity (`BRepShell.isVoid`).
    pub void: bool,
}

/// A lump: a maximal connected set of entities (`BRepLump`).
#[derive(Clone, Debug, PartialEq)]
pub struct Lump {
    /// The shells of the lump, in kernel order.
    pub shells: Vec<ShellId>,
    /// The body owning the lump.
    pub body: BodyId,
}

/// A body: the top-level entity, owning lumps (`BRepBody`).
#[derive(Clone, Debug, PartialEq)]
pub struct Body {
    /// The lumps of the body, in kernel order.
    pub lumps: Vec<LumpId>,
}

/// The eight entity collections of a topology, as stored.
///
/// This is the storage shape the SAB/SMB reader fills and [`crate::Topology`]
/// validates; [`crate::Topology::from_parts`] takes one and rebuilds the
/// derived back-references.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TopologyParts {
    /// The bodies.
    pub bodies: Vec<Body>,
    /// The lumps.
    pub lumps: Vec<Lump>,
    /// The shells.
    pub shells: Vec<Shell>,
    /// The faces.
    pub faces: Vec<Face>,
    /// The loops.
    pub loops: Vec<Loop>,
    /// The co-edges.
    pub coedges: Vec<CoEdge>,
    /// The edges.
    pub edges: Vec<Edge>,
    /// The vertices.
    pub vertices: Vec<Vertex>,
}

//! The topology entities: vertex, edge, co-edge, loop, wire, face, shell,
//! lump, body.
//!
//! The fields follow the public B-Rep object model: a co-edge is one
//! directed use of an edge (`BRepCoEdge`), owned either by a face loop
//! (`BRepLoop`) or by a wire (`BRepWire`); a face carries its untrimmed
//! surface, its sense relative to that surface and its sidedness
//! (`BRepFace`); a shell carries its faces, its wires and its closed/void
//! flags (`BRepShell`); a lump carries its shells (`BRepLump`) and a body
//! carries its lumps and its free wires (`BRepBody`).

use cw_geom::{Curve2D, Curve3D, Surface};
use cw_math::eval::CurveEvaluator;
use cw_math::{Interval, Point3, Tolerance};

use crate::convexity::EdgeConvexity;
use crate::ids::{BodyId, CoEdgeId, EdgeId, FaceId, LoopId, LumpId, ShellId, VertexId, WireId};

/// A topological vertex: a point in centimetres (`BRepVertex`, `geometry`).
#[derive(Clone, Debug, PartialEq)]
pub struct Vertex {
    /// The vertex point.
    pub point: Point3,
    /// The edges the vertex stores, one per fan of edges meeting there: the
    /// first edge built at the vertex unless an operation set or added
    /// others ([`Topology::set_vertex_edge`](crate::Topology::set_vertex_edge),
    /// [`Topology::add_vertex_edge`](crate::Topology::add_vertex_edge)).
    /// Empty in parts built by hand; the topology then takes the first edge
    /// in arena order.
    pub edges: Vec<EdgeId>,
    /// The tolerance the vertex stores: the radius of the ball around its
    /// point inside which the ends of its edges and its faces' surfaces are
    /// taken to meet it. `None` for an exact vertex, whose working tolerance
    /// is the modelling resolution.
    pub tolerance: Option<f64>,
}

impl Vertex {
    /// A vertex at `point` storing no edge yet.
    #[must_use]
    pub fn new(point: Point3) -> Self {
        Self {
            point,
            edges: Vec::new(),
            tolerance: None,
        }
    }
}

/// A topological edge: a bounded piece of 3D curve between two vertices
/// (`BRepEdge`).
///
/// The geometry binding is the underlying [`Curve3D`], bounded to
/// [`Edge::range`] (the curve's whole parameter range when `None`). The edge
/// runs along the curve's parameter direction unless [`Edge::reversed`] is
/// set: a forward edge starts at the low end of its range and ends at the high
/// end, a reversed edge starts at the high end. A closed edge (a full circle
/// or ellipse) has the same vertex at both ends.
///
/// An edge without a curve is a degenerate (zero-length) edge, such as the
/// apex of a cone: both its ends are one vertex, and it has no geometry and
/// no evaluator.
#[derive(Clone, Debug, PartialEq)]
pub struct Edge {
    /// The underlying curve; `None` for a degenerate edge.
    pub curve: Option<Curve3D>,
    /// The vertex the edge starts at.
    pub start: VertexId,
    /// The vertex the edge ends at.
    pub end: VertexId,
    /// True when the edge runs against its curve's parameter direction
    /// (`BRepEdge.isParamReversed`).
    pub reversed: bool,
    /// The bounded sub-range of the curve's parameters the edge uses, low to
    /// high; `None` for the curve's whole range.
    pub range: Option<Interval>,
    /// The co-edge the edge stores, where its ring of co-edges starts: the
    /// first co-edge attached. `None` before any is attached (and in parts
    /// built by hand, where the topology takes the first in arena order).
    pub coedge: Option<CoEdgeId>,
    /// The convexity class the edge stores; [`EdgeConvexity::Unknown`]
    /// until one is set, when queries compute it from the faces.
    pub convexity: EdgeConvexity,
    /// The tolerance the edge stores: the radius of the tube around its
    /// curve inside which the curve and its faces' surfaces are taken to agree.
    /// `None` for an exact edge, whose working tolerance is the modelling
    /// resolution.
    pub tolerance: Option<f64>,
    /// The parameters a stored body gives the edge's start and end vertex, when it was
    /// read from one: the faceter numbers points along a straight edge by these (a line
    /// may run over its length or over 0 to 1). `None` otherwise.
    pub stored_parameters: Option<(f64, f64)>,
    /// The discontinuities a stored body records for the edge's curve (parameter and
    /// order, 1 to 3), when it was read from one: an intersection curve keeps its own,
    /// which the fitted spline standing for it need not show, and the faceter splits the
    /// edge at these. `None` otherwise, when they follow from the curve itself.
    pub stored_discontinuities: Option<Vec<(f64, u8)>>,
}

impl Edge {
    /// An edge over the whole of `curve`, running along its parameter
    /// direction from `start` to `end`.
    #[must_use]
    pub fn new(curve: Curve3D, start: VertexId, end: VertexId) -> Self {
        Self {
            curve: Some(curve),
            start,
            end,
            reversed: false,
            range: None,
            coedge: None,
            convexity: EdgeConvexity::Unknown,
            tolerance: None,
            stored_parameters: None,
            stored_discontinuities: None,
        }
    }

    /// A degenerate edge: no curve, `vertex` at both ends.
    #[must_use]
    pub fn degenerate(vertex: VertexId) -> Self {
        Self {
            curve: None,
            start: vertex,
            end: vertex,
            reversed: false,
            range: None,
            coedge: None,
            convexity: EdgeConvexity::Unknown,
            tolerance: None,
            stored_parameters: None,
            stored_discontinuities: None,
        }
    }

    /// The edge's curve (`BRepEdge.geometry`): `None` for a degenerate edge.
    #[must_use]
    pub fn geometry(&self) -> Option<&Curve3D> {
        self.curve.as_ref()
    }

    /// The curve parameter range the edge uses, low to high: the stored
    /// sub-range, or the curve's whole range. `None` for a degenerate edge.
    #[must_use]
    pub fn parameter_range(&self) -> Option<Interval> {
        let curve = self.curve.as_ref()?;
        Some(self.range.unwrap_or_else(|| curve.parameter_range()))
    }

    /// The curve parameters of the edge's start and end vertex, in edge
    /// direction: `(low, high)` for a forward edge, `(high, low)` for a
    /// reversed one. `None` for a degenerate edge.
    #[must_use]
    pub fn vertex_parameters(&self) -> Option<(f64, f64)> {
        let range = self.parameter_range()?;
        Some(if self.reversed {
            (range.end, range.start)
        } else {
            (range.start, range.end)
        })
    }

    /// True for a closed edge: the same vertex at both ends and a curve whose
    /// range ends meet under the global point tolerance (a full circle,
    /// ellipse or closed spline). Closure is determined from the curve, so a
    /// closed NURBS edge with one shared endpoint is closed; a sub-range of a
    /// circle is not.
    #[must_use]
    pub fn is_closed(&self) -> bool {
        if self.start != self.end {
            return false;
        }
        let (Some(curve), Some(range)) = (self.curve.as_ref(), self.parameter_range()) else {
            return false;
        };
        if !range.is_bounded() || range.length() <= 0.0 {
            return false;
        }
        match (curve.point_at(range.start), curve.point_at(range.end)) {
            (Ok(a), Ok(b)) => {
                let tol = Tolerance::GLOBAL.equal_point;
                a.distance_squared_to(b) <= tol * tol
            }
            _ => false,
        }
    }

    /// True for a degenerate (zero-length) edge: an edge without a curve
    /// (`BRepEdge.isDegenerate`), such as the apex of a cone.
    #[must_use]
    pub fn is_degenerate(&self) -> bool {
        self.curve.is_none()
    }
}

/// The owner of a co-edge: a face loop or a wire.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CoEdgeOwner {
    /// The co-edge bounds a face as part of this loop.
    Loop(LoopId),
    /// The co-edge is one use of an edge in this wire.
    Wire(WireId),
}

/// A co-edge: one directed use of an edge (`BRepCoEdge`), owned by a face
/// loop or by a wire.
#[derive(Clone, Debug, PartialEq)]
pub struct CoEdge {
    /// The edge used.
    pub edge: EdgeId,
    /// The loop or wire owning this co-edge.
    pub owner: CoEdgeOwner,
    /// True when the co-edge runs along its edge (start vertex to end
    /// vertex); false when opposed to the edge.
    pub forward: bool,
    /// The co-edge's curve in the face's (u, v) parameter space, running in
    /// the co-edge's direction over its own parameter range. `None` when no
    /// parameter-space curve is stored; the loop classification then maps the
    /// edge's 3D curve onto the face surface.
    pub pcurve: Option<Curve2D>,
    /// For a point co-edge at an isolated singularity (the centre of a
    /// torus whose tube reaches its axis), the side of the singularity the
    /// face lies on. `None` elsewhere.
    pub singular_side: Option<SingularSide>,
}

/// The side of an isolated surface singularity a point co-edge's face lies
/// on, along the direction around the surface's axis.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SingularSide {
    /// Toward increasing parameter.
    Increasing,
    /// Toward decreasing parameter.
    Decreasing,
}

impl CoEdge {
    /// A loop co-edge without a stored parameter-space curve.
    #[must_use]
    pub fn in_loop_of(edge: EdgeId, in_loop: LoopId, forward: bool) -> Self {
        Self {
            edge,
            owner: CoEdgeOwner::Loop(in_loop),
            forward,
            pcurve: None,
            singular_side: None,
        }
    }

    /// A wire co-edge.
    #[must_use]
    pub fn in_wire_of(edge: EdgeId, wire: WireId, forward: bool) -> Self {
        Self {
            edge,
            owner: CoEdgeOwner::Wire(wire),
            forward,
            pcurve: None,
            singular_side: None,
        }
    }

    /// The owning loop, or `None` for a wire co-edge.
    #[must_use]
    pub fn in_loop(&self) -> Option<LoopId> {
        match self.owner {
            CoEdgeOwner::Loop(id) => Some(id),
            CoEdgeOwner::Wire(_) => None,
        }
    }

    /// The owning wire, or `None` for a loop co-edge.
    #[must_use]
    pub fn in_wire(&self) -> Option<WireId> {
        match self.owner {
            CoEdgeOwner::Wire(id) => Some(id),
            CoEdgeOwner::Loop(_) => None,
        }
    }

    /// True when the co-edge runs against its edge
    /// (`BRepCoEdge.isOpposedToEdge`).
    #[must_use]
    pub fn is_opposed_to_edge(&self) -> bool {
        !self.forward
    }
}

/// A loop: an ordered, cyclic list of co-edges bounding a face (`BRepLoop`).
///
/// A loop stores no role: whether it is an outer loop, a hole or a loop
/// separating a periodic face is computed from its geometry by
/// [`loops::loop_type`](crate::loops::loop_type).
#[derive(Clone, Debug, PartialEq)]
pub struct Loop {
    /// The face this loop bounds.
    pub face: FaceId,
    /// The co-edges in loop order.
    pub coedges: Vec<CoEdgeId>,
}

/// The owner of a wire: a shell or, for a free wire, the body itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum WireOwner {
    /// The wire belongs to this shell.
    Shell(ShellId),
    /// The wire belongs directly to this body.
    Body(BodyId),
}

/// A wire: a connected set of edges that bound no face (`BRepWire`).
///
/// The co-edges are stored in chain order from the wire's first co-edge;
/// [`traversal::wire_coedges`](crate::traversal::wire_coedges) gives the
/// public walk order.
#[derive(Clone, Debug, PartialEq)]
pub struct Wire {
    /// The co-edges of the wire, first co-edge first.
    pub coedges: Vec<CoEdgeId>,
    /// The shell or body owning the wire.
    pub owner: WireOwner,
}

/// A face: a bounded piece of surface (`BRepFace`).
#[derive(Clone, Debug, PartialEq)]
pub struct Face {
    /// The underlying untrimmed surface: a copy of the geometry, one of
    /// the `cw-geom` surface types.
    pub surface: Surface,
    /// The shell owning the face.
    pub shell: ShellId,
    /// The loops of the face in insertion order. The order carries no role:
    /// a loop's role comes from [`loops::loop_type`](crate::loops::loop_type).
    /// A face on a closed periodic surface such as a full cylinder side has
    /// two loops, both outer; a full sphere or torus face has none.
    pub loops: Vec<LoopId>,
    /// The order a stored body listed the loops in, as positions in `loops`,
    /// when it differs from `loops`: the order the faceter walks them, as the
    /// body's own kernel does. Empty when the loops are walked as they stand.
    pub stored_loop_order: Vec<u32>,
    /// The exact parameterization of a rolling-ball blend whose surface is its fitted
    /// spline, when the face was read from a stored body that records one: the faceter
    /// gives boundary points their true parameters from it, as the kernel that wrote
    /// the body does. `None` otherwise.
    pub stored_blend: Option<Box<cw_geom::blend::RollingBall>>,
    /// True when the face's normal is opposite to its surface's normal
    /// (`BRepFace.isParamReversed`).
    pub reversed: bool,
    /// Which sides of the face hold material.
    pub sides: FaceSides,
}

/// Which sides of a face hold material.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
pub enum FaceSides {
    /// Material on one side only, behind the face normal: the face bounds a
    /// solid.
    #[default]
    Single,
    /// Double-sided with material on neither side: a sheet face, free in
    /// space.
    Sheet,
    /// Double-sided with material on both sides: a face embedded in a solid.
    Embedded,
}

impl FaceSides {
    /// True for a double-sided face (a sheet face or an embedded one).
    #[must_use]
    pub fn is_double_sided(self) -> bool {
        self != Self::Single
    }
}

impl Face {
    /// The face's loops in the order the faceter walks them: the stored
    /// body's order when one is recorded, else as they stand.
    #[must_use]
    pub fn facet_loops(&self) -> Vec<LoopId> {
        if self.stored_loop_order.len() == self.loops.len() {
            self.stored_loop_order
                .iter()
                .map(|&k| self.loops[k as usize])
                .collect()
        } else {
            self.loops.clone()
        }
    }

    /// True when the face's normal runs against its surface's parameter
    /// normal (`BRepFace.isParamReversed`): the face's own sense, turned
    /// over again when the surface is a cylinder or cone stored with its
    /// normals toward its axis.
    #[must_use]
    pub fn is_param_reversed(&self) -> bool {
        let inward = match &self.surface {
            cw_geom::Surface::Cylinder(s) => s.is_inward(),
            cw_geom::Surface::Cone(s) => s.is_inward(),
            cw_geom::Surface::EllipticalCylinder(s) => s.is_inward(),
            cw_geom::Surface::EllipticalCone(s) => s.is_inward(),
            _ => false,
        };
        self.reversed != inward
    }
}

/// A shell: a connected set of faces and wires (`BRepShell`).
#[derive(Clone, Debug, PartialEq)]
pub struct Shell {
    /// The faces of the shell, in insertion order.
    pub faces: Vec<FaceId>,
    /// The wires of the shell, in insertion order.
    pub wires: Vec<WireId>,
    /// The lump owning the shell.
    pub lump: LumpId,
    /// True for a closed shell (bounds a volume).
    pub closed: bool,
    /// True for an inner shell bounding a cavity.
    pub void: bool,
}

/// A lump: a maximal connected set of entities (`BRepLump`).
#[derive(Clone, Debug, PartialEq)]
pub struct Lump {
    /// The shells of the lump, in insertion order.
    pub shells: Vec<ShellId>,
    /// The body owning the lump.
    pub body: BodyId,
}

/// A body: the top-level entity, owning lumps and free wires (`BRepBody`).
#[derive(Clone, Debug, PartialEq)]
pub struct Body {
    /// The lumps of the body, in insertion order.
    pub lumps: Vec<LumpId>,
    /// The wires owned directly by the body, in insertion order.
    pub wires: Vec<WireId>,
}

/// The nine entity collections of a topology, as stored.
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
    /// The wires.
    pub wires: Vec<Wire>,
    /// The co-edges.
    pub coedges: Vec<CoEdge>,
    /// The edges.
    pub edges: Vec<Edge>,
    /// The vertices.
    pub vertices: Vec<Vertex>,
}

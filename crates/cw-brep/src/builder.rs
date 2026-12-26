//! The B-Rep builder (§7): the definition tree a client fills in and then asks
//! [`BRepBodyDefinition::create_body`] to turn into a temporary [`BRepBody`].
//!
//! The tree mirrors the Fusion object tree (§7.1): body definition → lump
//! definitions → shell definitions (each with its single wire definition) →
//! face definitions → loop definitions → co-edge definitions, plus the vertex
//! and edge definitions owned by the body definition. Every definition object
//! is an in-memory handle; editing one after it was handed out is seen by the
//! next `create_body` call (the handles share the underlying definition).
//!
//! `create_body` (§7.2) builds the topology in definition
//! order, runs the recorded validation sequences of §16.1a, and records the
//! problems it finds as `outcomeInfo` entries: JSON objects with the keys
//! `description`, `entityID` (a JSON string, `"unknown"` for an untagged
//! entity or the decimal digits of the entity's `associativeID`) and `code`
//! (a JSON number), in that order, printed without whitespace. The previous
//! `outcomeInfo` is replaced on every call. Every failed build starts with
//! the body-identifier entry (code 4, `"body ID"`); only a build with no
//! entries produces a body — every code this layer can emit is an error code
//! (the converter's warning codes are never emitted).
//!
//! The converter repairs what it is given — vertex gaps up to 0.05 cm, edges whose
//! curves overrun or fall short of their vertices, collinear edge chains, loops given
//! in the wrong order or direction — whether or not `doFullHealing` is set: the flag is
//! stored, but the settings it fills never reach the converter. A shell's wire edges
//! become free edges of the body after the loop edges.

use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::rc::Rc;

use cw_geom::{Curve3D, Line3D, Surface};
use cw_math::{BoundingBox3, Matrix4, Point3, Vector3};
use cw_topology::{EdgeId, FaceId, Topology, VertexId};

use crate::body::BRepBody;
use crate::conventions::KERNEL_POINT_TOL;

/// cJSON's string escaping, as `cJSON_PrintUnformatted` applies it (§7.2
/// outcomeInfo): the five short escapes plus `\u00XX` for other control
/// characters. Quotes and backslashes are the only ones our messages contain,
/// but the full set keeps the serializer honest.
fn json_escape(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    for ch in text.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\u{8}' => out.push_str("\\b"),
            '\u{c}' => out.push_str("\\f"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if u32::from(c) < 0x20 => {
                out.push_str(&format!("\\u00{:04x}", u32::from(c)));
            }
            c => out.push(c),
        }
    }
    out
}

/// One `outcomeInfo` record (§7.2): `description`, `entityID` and `code` in
/// that order, no whitespace. `entityID` is always a JSON string: the
/// converter's unknown-ID marker `"unknown"` for an untagged entity, or the
/// decimal digits of the entity's `associativeID` when it carries one (§16.1a:
/// face ids 133 appear as `"133"`, never as a JSON number).
fn outcome_json(description: &str, entity_id: &str, code: u8) -> String {
    format!(
        "{{\"description\":\"{}\",\"entityID\":\"{}\",\"code\":{code}}}",
        json_escape(description),
        json_escape(entity_id)
    )
}

/// The entity-ID string for a definition carrying `associativeID`: any id other
/// than the −1 default (zero and other negatives included) is reported as its
/// decimal digits; −1 reports the unknown marker.
fn entity_id_for(associative_id: i32) -> String {
    if associative_id != -1 {
        associative_id.to_string()
    } else {
        "unknown".to_string()
    }
}

// ---------------------------------------------------------------------------
// Vertex definition
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct VertexDef {
    position: Point3,
}

/// A vertex definition (§7.1 `createVertexDefinition`): one position, owned by
/// the body definition that created it. The position is copied in.
#[derive(Clone, Debug)]
pub struct BRepVertexDefinition(Rc<RefCell<VertexDef>>);

impl BRepVertexDefinition {
    /// The position (a copy).
    #[must_use]
    pub fn position(&self) -> Point3 {
        self.0.borrow().position
    }

    /// Replaces the position. There is no invalid position in this layer
    /// (§16.1a: non-finite values reach geometry creation), so this always
    /// returns `true`.
    pub fn set_position(&self, value: Point3) -> bool {
        self.0.borrow_mut().position = value;
        true
    }
}

// ---------------------------------------------------------------------------
// Edge definition
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct EdgeDef {
    start: BRepVertexDefinition,
    end: BRepVertexDefinition,
    curve: Curve3D,
    associative_id: i32,
    is_mergeable: bool,
}

/// An edge definition (§7.1 `createEdgeDefinitionByCurve`): two vertex
/// definitions, a model-space curve, an `associativeID` (default −1) and
/// `isMergeable` (default true). For a closed curve the same vertex definition
/// is passed as start and end.
#[derive(Clone, Debug)]
pub struct BRepEdgeDefinition(Rc<RefCell<EdgeDef>>);

impl BRepEdgeDefinition {
    /// The associative id; −1 until set (§7.2).
    #[must_use]
    pub fn associative_id(&self) -> i32 {
        self.0.borrow().associative_id
    }

    /// Sets the associative id. The setter stores the signed int and returns
    /// `true` without a uniqueness check (§7.2).
    pub fn set_associative_id(&self, value: i32) -> bool {
        self.0.borrow_mut().associative_id = value;
        true
    }

    /// The start vertex (the shared definition).
    #[must_use]
    pub fn start_vertex(&self) -> BRepVertexDefinition {
        self.0.borrow().start.clone()
    }

    /// Replaces the start vertex.
    pub fn set_start_vertex(&self, value: BRepVertexDefinition) -> bool {
        self.0.borrow_mut().start = value;
        true
    }

    /// The end vertex (the shared definition).
    #[must_use]
    pub fn end_vertex(&self) -> BRepVertexDefinition {
        self.0.borrow().end.clone()
    }

    /// Replaces the end vertex.
    pub fn set_end_vertex(&self, value: BRepVertexDefinition) -> bool {
        self.0.borrow_mut().end = value;
        true
    }

    /// The model-space curve (a copy).
    #[must_use]
    pub fn model_space_curve(&self) -> Curve3D {
        self.0.borrow().curve.clone()
    }

    /// Replaces the curve with a copy of `value`. Every curve kind is accepted
    /// (an infinite line or a polyline too), so this always returns `true`.
    pub fn set_model_space_curve(&self, value: Curve3D) -> bool {
        self.0.borrow_mut().curve = value;
        true
    }

    /// Whether the build may fuse this edge with a neighbour on the same curve
    /// (§7.2); default true. Only edges merge — never faces.
    #[must_use]
    pub fn is_mergeable(&self) -> bool {
        self.0.borrow().is_mergeable
    }

    /// Sets `isMergeable`.
    pub fn set_is_mergeable(&self, value: bool) -> bool {
        self.0.borrow_mut().is_mergeable = value;
        true
    }
}

// ---------------------------------------------------------------------------
// Co-edge definition
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct CoEdgeDef {
    edge: BRepEdgeDefinition,
    is_opposed_to_edge: bool,
}

/// A co-edge definition: an edge together with the direction it runs in its
/// loop (§7.1 `add(edgeDefinition, isOpposedToEdge)`).
#[derive(Clone, Debug)]
pub struct BRepCoEdgeDefinition(Rc<RefCell<CoEdgeDef>>);

impl BRepCoEdgeDefinition {
    /// The edge this co-edge follows.
    #[must_use]
    pub fn edge_definition(&self) -> BRepEdgeDefinition {
        self.0.borrow().edge.clone()
    }

    /// Replaces the edge.
    pub fn set_edge_definition(&self, value: BRepEdgeDefinition) -> bool {
        self.0.borrow_mut().edge = value;
        true
    }

    /// Whether the co-edge runs opposite to its edge's direction.
    #[must_use]
    pub fn is_opposed_to_edge(&self) -> bool {
        self.0.borrow().is_opposed_to_edge
    }

    /// Sets the opposed flag.
    pub fn set_is_opposed_to_edge(&self, value: bool) -> bool {
        self.0.borrow_mut().is_opposed_to_edge = value;
        true
    }
}

/// The co-edge definitions of one loop (§7.1 `bRepCoEdgeDefinitions`). Co-edges
/// must be added in loop order; the builder keeps them in that order.
#[derive(Clone, Debug, Default)]
pub struct BRepCoEdgeDefinitions(Rc<RefCell<Vec<BRepCoEdgeDefinition>>>);

impl BRepCoEdgeDefinitions {
    /// The number of co-edges.
    #[must_use]
    pub fn count(&self) -> usize {
        self.0.borrow().len()
    }

    /// The co-edge at `index`, or `None` when out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<BRepCoEdgeDefinition> {
        self.0.borrow().get(index).cloned()
    }

    /// Adds a co-edge for `edge_definition`, running `is_opposed_to_edge` when
    /// set. The edge is not ownership-checked here (the type system stands in
    /// for the null check Fusion applies).
    pub fn add(
        &self,
        edge_definition: BRepEdgeDefinition,
        is_opposed_to_edge: bool,
    ) -> BRepCoEdgeDefinition {
        let coedge = BRepCoEdgeDefinition(Rc::new(RefCell::new(CoEdgeDef {
            edge: edge_definition,
            is_opposed_to_edge,
        })));
        self.0.borrow_mut().push(coedge.clone());
        coedge
    }
}

// ---------------------------------------------------------------------------
// Loop definition
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct LoopDef {
    coedges: BRepCoEdgeDefinitions,
}

/// A loop definition (§7.1): the co-edges of one loop of a face. Which loop is
/// outer is decided by the converter, not by order: see
/// [`BRepBodyDefinition::create_body`].
#[derive(Clone, Debug)]
pub struct BRepLoopDefinition(Rc<RefCell<LoopDef>>);

impl BRepLoopDefinition {
    /// The co-edge definitions of this loop.
    #[must_use]
    pub fn b_rep_co_edge_definitions(&self) -> BRepCoEdgeDefinitions {
        self.0.borrow().coedges.clone()
    }
}

/// The loop definitions of one face (§7.1 `loopDefinitions`).
#[derive(Clone, Debug, Default)]
pub struct BRepLoopDefinitions(Rc<RefCell<Vec<BRepLoopDefinition>>>);

impl BRepLoopDefinitions {
    /// The number of loops.
    #[must_use]
    pub fn count(&self) -> usize {
        self.0.borrow().len()
    }

    /// The loop at `index`, or `None` when out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<BRepLoopDefinition> {
        self.0.borrow().get(index).cloned()
    }

    /// Adds an empty loop.
    pub fn add(&self) -> BRepLoopDefinition {
        let loop_def = BRepLoopDefinition(Rc::new(RefCell::new(LoopDef {
            coedges: BRepCoEdgeDefinitions::default(),
        })));
        self.0.borrow_mut().push(loop_def.clone());
        loop_def
    }
}

// ---------------------------------------------------------------------------
// Face definition
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct FaceDef {
    surface: Surface,
    is_param_reversed: bool,
    associative_id: i32,
    loops: BRepLoopDefinitions,
}

/// A face definition (§7.1 `add(surfaceGeometry, isParamReversed)`): the
/// surface, whether the face normal is opposite the surface normal, an
/// `associativeID` (default −1) and the loops. Every `cw-geom` surface kind is
/// a valid face surface (§7.2: NurbsSurface, Cone, Cylinder, EllipticalCone,
/// EllipticalCylinder, Plane, Sphere, Torus), so the surface is never rejected.
#[derive(Clone, Debug)]
pub struct BRepFaceDefinition(Rc<RefCell<FaceDef>>);

impl BRepFaceDefinition {
    /// The associative id; −1 until set (§7.2).
    #[must_use]
    pub fn associative_id(&self) -> i32 {
        self.0.borrow().associative_id
    }

    /// Sets the associative id (no uniqueness check, §7.2).
    pub fn set_associative_id(&self, value: i32) -> bool {
        self.0.borrow_mut().associative_id = value;
        true
    }

    /// The loop definitions of this face.
    #[must_use]
    pub fn loop_definitions(&self) -> BRepLoopDefinitions {
        self.0.borrow().loops.clone()
    }

    /// The surface (a copy).
    #[must_use]
    pub fn surface_geometry(&self) -> Surface {
        self.0.borrow().surface.clone()
    }

    /// Replaces the surface.
    pub fn set_surface_geometry(&self, value: Surface) -> bool {
        self.0.borrow_mut().surface = value;
        true
    }

    /// Whether the face normal is opposite the surface normal.
    #[must_use]
    pub fn is_param_reversed(&self) -> bool {
        self.0.borrow().is_param_reversed
    }

    /// Sets the reversed flag.
    pub fn set_is_param_reversed(&self, value: bool) -> bool {
        self.0.borrow_mut().is_param_reversed = value;
        true
    }
}

/// The face definitions of one shell (§7.1 `faceDefinitions`).
#[derive(Clone, Debug, Default)]
pub struct BRepFaceDefinitions(Rc<RefCell<Vec<BRepFaceDefinition>>>);

impl BRepFaceDefinitions {
    /// The number of faces.
    #[must_use]
    pub fn count(&self) -> usize {
        self.0.borrow().len()
    }

    /// The face at `index`, or `None` when out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<BRepFaceDefinition> {
        self.0.borrow().get(index).cloned()
    }

    /// Adds a face with the given surface and reversed flag. The surface is
    /// copied; every surface kind is valid, so this never fails.
    pub fn add(&self, surface_geometry: Surface, is_param_reversed: bool) -> BRepFaceDefinition {
        let face = BRepFaceDefinition(Rc::new(RefCell::new(FaceDef {
            surface: surface_geometry,
            is_param_reversed,
            associative_id: -1,
            loops: BRepLoopDefinitions::default(),
        })));
        self.0.borrow_mut().push(face.clone());
        face
    }
}

// ---------------------------------------------------------------------------
// Wire definitions (owned by the shell)
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct WireEdgeDef {
    start: BRepVertexDefinition,
    end: BRepVertexDefinition,
    curve: Curve3D,
    associative_id: i32,
}

/// A wire edge definition (§7.1 `wireEdgeDefinitions.add`): same rules as an
/// edge definition.
#[derive(Clone, Debug)]
pub struct BRepWireEdgeDefinition(Rc<RefCell<WireEdgeDef>>);

impl BRepWireEdgeDefinition {
    /// The associative id; −1 until set.
    #[must_use]
    pub fn associative_id(&self) -> i32 {
        self.0.borrow().associative_id
    }

    /// Sets the associative id.
    pub fn set_associative_id(&self, value: i32) -> bool {
        self.0.borrow_mut().associative_id = value;
        true
    }

    /// The start vertex.
    #[must_use]
    pub fn start_vertex(&self) -> BRepVertexDefinition {
        self.0.borrow().start.clone()
    }

    /// Replaces the start vertex.
    pub fn set_start_vertex(&self, value: BRepVertexDefinition) -> bool {
        self.0.borrow_mut().start = value;
        true
    }

    /// The end vertex.
    #[must_use]
    pub fn end_vertex(&self) -> BRepVertexDefinition {
        self.0.borrow().end.clone()
    }

    /// Replaces the end vertex.
    pub fn set_end_vertex(&self, value: BRepVertexDefinition) -> bool {
        self.0.borrow_mut().end = value;
        true
    }

    /// The model-space curve (a copy).
    #[must_use]
    pub fn model_space_curve(&self) -> Curve3D {
        self.0.borrow().curve.clone()
    }

    /// Replaces the curve with a copy of `value`; every curve kind is accepted, so
    /// this always returns `true`.
    pub fn set_model_space_curve(&self, value: Curve3D) -> bool {
        self.0.borrow_mut().curve = value;
        true
    }
}

/// The wire edge definitions of one wire (§7.1).
#[derive(Clone, Debug, Default)]
pub struct BRepWireEdgeDefinitions(Rc<RefCell<Vec<BRepWireEdgeDefinition>>>);

impl BRepWireEdgeDefinitions {
    /// The number of wire edges.
    #[must_use]
    pub fn count(&self) -> usize {
        self.0.borrow().len()
    }

    /// The wire edge at `index`, or `None` when out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<BRepWireEdgeDefinition> {
        self.0.borrow().get(index).cloned()
    }

    /// Adds a wire edge; every curve kind is accepted.
    pub fn add(
        &self,
        start_vertex: BRepVertexDefinition,
        end_vertex: BRepVertexDefinition,
        model_space_curve: Curve3D,
    ) -> BRepWireEdgeDefinition {
        let wire_edge = BRepWireEdgeDefinition(Rc::new(RefCell::new(WireEdgeDef {
            start: start_vertex,
            end: end_vertex,
            curve: model_space_curve,
            associative_id: -1,
        })));
        self.0.borrow_mut().push(wire_edge.clone());
        wire_edge
    }
}

#[derive(Debug)]
struct WireDef {
    edges: BRepWireEdgeDefinitions,
}

/// The wire definition of a shell (§7.1): exactly one per shell, created with
/// the shell and always the same object. Its edges become free edges of the
/// built body; a shell holding only wire edges builds a wire body.
#[derive(Clone, Debug)]
pub struct BRepWireDefinition(Rc<RefCell<WireDef>>);

impl BRepWireDefinition {
    /// The wire edge definitions of this wire.
    #[must_use]
    pub fn wire_edge_definitions(&self) -> BRepWireEdgeDefinitions {
        self.0.borrow().edges.clone()
    }
}

// ---------------------------------------------------------------------------
// Shell definition
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct ShellDef {
    faces: BRepFaceDefinitions,
    wire: BRepWireDefinition,
}

/// A shell definition (§7.1): its faces and its single wire definition.
#[derive(Clone, Debug)]
pub struct BRepShellDefinition(Rc<RefCell<ShellDef>>);

impl BRepShellDefinition {
    /// The face definitions of this shell.
    #[must_use]
    pub fn face_definitions(&self) -> BRepFaceDefinitions {
        self.0.borrow().faces.clone()
    }

    /// The shell's wire definition — always the same single object (§7.2).
    #[must_use]
    pub fn wire_definition(&self) -> BRepWireDefinition {
        self.0.borrow().wire.clone()
    }
}

/// The shell definitions of one lump (§7.1 `shellDefinitions`).
#[derive(Clone, Debug, Default)]
pub struct BRepShellDefinitions(Rc<RefCell<Vec<BRepShellDefinition>>>);

impl BRepShellDefinitions {
    /// The number of shells.
    #[must_use]
    pub fn count(&self) -> usize {
        self.0.borrow().len()
    }

    /// The shell at `index`, or `None` when out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<BRepShellDefinition> {
        self.0.borrow().get(index).cloned()
    }

    /// Adds an empty shell definition, with its empty wire definition (§7.2).
    pub fn add(&self) -> BRepShellDefinition {
        let shell = BRepShellDefinition(Rc::new(RefCell::new(ShellDef {
            faces: BRepFaceDefinitions::default(),
            wire: BRepWireDefinition(Rc::new(RefCell::new(WireDef {
                edges: BRepWireEdgeDefinitions::default(),
            }))),
        })));
        self.0.borrow_mut().push(shell.clone());
        shell
    }
}

// ---------------------------------------------------------------------------
// Lump definition
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct LumpDef {
    shells: BRepShellDefinitions,
}

/// A lump definition (§7.1): its shells. A solid body has one lump with one
/// closed shell; a sheet body has one lump with one open shell.
#[derive(Clone, Debug)]
pub struct BRepLumpDefinition(Rc<RefCell<LumpDef>>);

impl BRepLumpDefinition {
    /// The shell definitions of this lump.
    #[must_use]
    pub fn shell_definitions(&self) -> BRepShellDefinitions {
        self.0.borrow().shells.clone()
    }
}

/// The lump definitions of a body (§7.1 `lumpDefinitions`).
#[derive(Clone, Debug, Default)]
pub struct BRepLumpDefinitions(Rc<RefCell<Vec<BRepLumpDefinition>>>);

impl BRepLumpDefinitions {
    /// The number of lumps.
    #[must_use]
    pub fn count(&self) -> usize {
        self.0.borrow().len()
    }

    /// The lump at `index`, or `None` when out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<BRepLumpDefinition> {
        self.0.borrow().get(index).cloned()
    }

    /// Adds an empty lump definition.
    pub fn add(&self) -> BRepLumpDefinition {
        let lump = BRepLumpDefinition(Rc::new(RefCell::new(LumpDef {
            shells: BRepShellDefinitions::default(),
        })));
        self.0.borrow_mut().push(lump.clone());
        lump
    }
}

// ---------------------------------------------------------------------------
// Body definition
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct BodyDef {
    do_full_healing: bool,
    outcome_info: Vec<String>,
    lumps: BRepLumpDefinitions,
}

/// The root of the definition tree (§7.1). Created by [`BRepBodyDefinition::create`];
/// fill it through `lump_definitions`, then call [`create_body`](Self::create_body).
#[derive(Clone, Debug)]
pub struct BRepBodyDefinition(Rc<RefCell<BodyDef>>);

impl BRepBodyDefinition {
    /// A new empty definition (§7.2): `doFullHealing` is true.
    #[must_use]
    pub fn create() -> Self {
        Self(Rc::new(RefCell::new(BodyDef {
            do_full_healing: true,
            outcome_info: Vec::new(),
            lumps: BRepLumpDefinitions::default(),
        })))
    }

    /// A vertex definition at `position` (§7.2: the point is copied; validation
    /// applies to `position`, and no position is invalid in this layer).
    #[must_use]
    pub fn create_vertex_definition(&self, position: Point3) -> BRepVertexDefinition {
        BRepVertexDefinition(Rc::new(RefCell::new(VertexDef { position })))
    }

    /// An edge definition between `start_vertex` and `end_vertex` along
    /// `model_space_curve` (§7.2). The curve is copied; every curve kind is
    /// accepted. For a closed curve pass the same vertex as start and end.
    #[must_use]
    pub fn create_edge_definition_by_curve(
        &self,
        start_vertex: BRepVertexDefinition,
        end_vertex: BRepVertexDefinition,
        model_space_curve: Curve3D,
    ) -> BRepEdgeDefinition {
        BRepEdgeDefinition(Rc::new(RefCell::new(EdgeDef {
            start: start_vertex,
            end: end_vertex,
            curve: model_space_curve,
            associative_id: -1,
            is_mergeable: true,
        })))
    }

    /// The lump definitions of the body (§7.1). The same collection object on
    /// every call.
    #[must_use]
    pub fn lump_definitions(&self) -> BRepLumpDefinitions {
        self.0.borrow().lumps.clone()
    }

    /// Whether full healing runs (§7.2); default true. Stored, but it does not
    /// change the build: the settings it fills never reach the converter, which
    /// runs its repairs either way.
    #[must_use]
    pub fn do_full_healing(&self) -> bool {
        self.0.borrow().do_full_healing
    }

    /// Sets `doFullHealing`. The setter always returns true (§7.2).
    pub fn set_do_full_healing(&self, value: bool) -> bool {
        self.0.borrow_mut().do_full_healing = value;
        true
    }

    /// The results of the last [`create_body`](Self::create_body) (§7.2): one
    /// JSON object per converter error-list entry, with the keys `description`,
    /// `entityID` and `code` in that order, printed without whitespace. May
    /// contain entries even when the build succeeded (warnings).
    #[must_use]
    pub fn outcome_info(&self) -> Vec<String> {
        self.0.borrow().outcome_info.clone()
    }

    /// Builds a temporary body from the definition (§7.2), or `None` when the
    /// converter produces none. The previous `outcomeInfo` is replaced.
    ///
    /// The checks run first, each failure listing the body-identifier entry (code 4)
    /// then its own entries:
    /// - no lumps: code 4 alone;
    /// - a face without loops: codes 33 (on the face) and 46; an empty loop: code 43;
    /// - a shell with neither faces nor wire edges (or no shell at all): code 40;
    /// - a loop of a single co-edge whose two different vertex definitions lie more than
    ///   0.05 cm apart (an open loop): code 13 on the face, then 40.
    ///
    /// Then the converter's repairs run, whatever `doFullHealing` says:
    /// - each edge is bounded by its vertices projected onto its curve: a line runs
    ///   between the projections, an arc or elliptical arc whose vertices fall outside
    ///   it extends along its full circle or ellipse, and an edge whose start vertex
    ///   projects after its end vertex on an open curve is turned round;
    /// - vertices within 0.05 cm of each other merge (never the two ends of one edge);
    /// - at a vertex shared by exactly two mergeable edges on the same line, circle or
    ///   ellipse, the two edges fuse into one; faces never merge;
    /// - on every face whose loops close in its parameter plane, the loop of largest
    ///   area becomes the outer loop and comes first (the loops before it move to the
    ///   end in order), the outer loop is turned to run counter-clockwise about the face
    ///   normal and every other loop clockwise. Faces with a loop around a periodic
    ///   direction keep their definition order.
    ///
    /// A closed edge whose open curve is shorter than the point tolerance gives the
    /// warning code 37 on the edge; the body is still built. A shell holding only wire
    /// edges builds a wire body; wire edges follow the loop edges in the body.
    pub fn create_body(&self) -> Option<BRepBody> {
        let mut inner = self.0.borrow_mut();
        inner.outcome_info.clear();
        let body_entry = || outcome_json("body ID", "unknown", 4);
        if inner.lumps.count() == 0 {
            inner.outcome_info.push(body_entry());
            return None;
        }

        let mut model = Model::default();
        let mut entries: Vec<String> = Vec::new();
        let mut abort = false;
        let mut empty_shell = false;
        let mut any_shell = false;
        for lump_index in 0..inner.lumps.count() {
            let Some(lump_def) = inner.lumps.item(lump_index) else {
                continue;
            };
            let mut lump = MLump::default();
            let lump_shells = lump_def.0.borrow().shells.clone();
            for shell_index in 0..lump_shells.count() {
                let Some(shell_def) = lump_shells.item(shell_index) else {
                    continue;
                };
                any_shell = true;
                let mut shell = MShell::default();
                let faces = shell_def.0.borrow().faces.clone();
                let wire_edges = shell_def.0.borrow().wire.0.borrow().edges.clone();
                if faces.count() == 0 && wire_edges.count() == 0 {
                    empty_shell = true;
                }
                for face_index in 0..faces.count() {
                    let Some(face_def) = faces.item(face_index) else {
                        continue;
                    };
                    let (surface, reversed, associative_id, loops) = {
                        let f = face_def.0.borrow();
                        (
                            f.surface.clone(),
                            f.is_param_reversed,
                            f.associative_id,
                            f.loops.clone(),
                        )
                    };
                    if loops.count() == 0 {
                        let entity = entity_id_for(associative_id);
                        entries.push(outcome_json("face has no loops", &entity, 33));
                        entries.push(outcome_json("face is unbounded", "unknown", 46));
                        abort = true;
                        continue;
                    }
                    let mut face = MFace {
                        surface,
                        reversed,
                        associative_id,
                        loops: Vec::new(),
                    };
                    for loop_index in 0..loops.count() {
                        let Some(loop_def) = loops.item(loop_index) else {
                            continue;
                        };
                        let coedges = loop_def.0.borrow().coedges.clone();
                        if coedges.count() == 0 {
                            entries.push(outcome_json("loop has no edges", "unknown", 43));
                            abort = true;
                            continue;
                        }
                        let mut lp = Vec::with_capacity(coedges.count());
                        for coedge_index in 0..coedges.count() {
                            let Some(coedge_def) = coedges.item(coedge_index) else {
                                continue;
                            };
                            let (edge_def, opposed) = {
                                let c = coedge_def.0.borrow();
                                (c.edge.clone(), c.is_opposed_to_edge)
                            };
                            let edge = model.edge_for(&edge_def);
                            lp.push(MCoEdge {
                                edge,
                                forward: !opposed,
                            });
                        }
                        face.loops.push(lp);
                    }
                    shell.faces.push(face);
                }
                for wire_index in 0..wire_edges.count() {
                    if let Some(wire_edge) = wire_edges.item(wire_index) {
                        let e = model.wire_edge_for(&wire_edge);
                        shell.wire_edges.push(e);
                    }
                }
                lump.shells.push(shell);
            }
            model.lumps.push(lump);
        }

        if abort {
            inner.outcome_info.push(body_entry());
            inner.outcome_info.extend(entries);
            return None;
        }
        if empty_shell || !any_shell {
            inner.outcome_info.push(body_entry());
            inner
                .outcome_info
                .push(outcome_json("failed to import body", "unknown", 40));
            return None;
        }

        // An open single-co-edge loop: its edge's two vertices are different
        // definitions farther apart than the converter's gap tolerance.
        let mut open = false;
        for lump in &model.lumps {
            for shell in &lump.shells {
                for face in &shell.faces {
                    let bad = face.loops.iter().any(|lp| {
                        lp.len() == 1 && {
                            let e = &model.edges[lp[0].edge];
                            e.start != e.end
                                && model.vertices[e.start].distance_to(model.vertices[e.end])
                                    > CONVERTER_GAP_TOL
                        }
                    });
                    if bad {
                        let entity = entity_id_for(face.associative_id);
                        entries.push(outcome_json("error in face data", &entity, 13));
                        open = true;
                    }
                }
            }
        }
        if open {
            inner.outcome_info.push(body_entry());
            inner.outcome_info.extend(entries);
            inner
                .outcome_info
                .push(outcome_json("failed to import body", "unknown", 40));
            return None;
        }

        model.bound_edges();
        let warnings = model.short_closed_edge_warnings();
        model.merge_vertices();
        model.merge_edges();
        model.orient_loops();
        let body = model.into_body();
        inner.outcome_info = warnings;
        Some(body)
    }
}

/// The gap the converter closes: vertices this close merge, and a single-co-edge loop
/// open by more than this fails.
const CONVERTER_GAP_TOL: f64 = 0.05;

/// The parameter tolerance below which a projection counts as the curve's own end.
const END_PARAM_TOL: f64 = 1e-12;

/// The working copy of the definition tree the converter repairs.
#[derive(Default)]
struct Model {
    vertices: Vec<Point3>,
    vertex_keys: HashMap<usize, usize>,
    edges: Vec<MEdge>,
    edge_keys: HashMap<usize, usize>,
    lumps: Vec<MLump>,
}

struct MEdge {
    curve: Curve3D,
    start: usize,
    end: usize,
    mergeable: bool,
    associative_id: i32,
    alive: bool,
}

#[derive(Clone, Copy)]
struct MCoEdge {
    edge: usize,
    forward: bool,
}

struct MFace {
    surface: Surface,
    reversed: bool,
    associative_id: i32,
    loops: Vec<Vec<MCoEdge>>,
}

#[derive(Default)]
struct MShell {
    faces: Vec<MFace>,
    wire_edges: Vec<usize>,
}

#[derive(Default)]
struct MLump {
    shells: Vec<MShell>,
}

impl Model {
    fn vertex_for(&mut self, handle: &BRepVertexDefinition) -> usize {
        let key = Rc::as_ptr(&handle.0) as usize;
        if let Some(&i) = self.vertex_keys.get(&key) {
            return i;
        }
        self.vertices.push(handle.0.borrow().position);
        let i = self.vertices.len() - 1;
        self.vertex_keys.insert(key, i);
        i
    }

    /// The model edge of an edge definition: one per definition object.
    fn edge_for(&mut self, handle: &BRepEdgeDefinition) -> usize {
        let key = Rc::as_ptr(&handle.0) as usize;
        if let Some(&i) = self.edge_keys.get(&key) {
            return i;
        }
        let (start, end, curve, mergeable, associative_id) = {
            let e = handle.0.borrow();
            (
                e.start.clone(),
                e.end.clone(),
                e.curve.clone(),
                e.is_mergeable,
                e.associative_id,
            )
        };
        let start = self.vertex_for(&start);
        let end = self.vertex_for(&end);
        self.edges.push(MEdge {
            curve,
            start,
            end,
            mergeable,
            associative_id,
            alive: true,
        });
        let i = self.edges.len() - 1;
        self.edge_keys.insert(key, i);
        i
    }

    /// A wire edge: its start vertex, end vertex and curve; wire edges carry no id and
    /// never merge.
    fn wire_edge_for(&mut self, handle: &BRepWireEdgeDefinition) -> usize {
        let (start, end, curve) = {
            let w = handle.0.borrow();
            (w.start.clone(), w.end.clone(), w.curve.clone())
        };
        let start = self.vertex_for(&start);
        let end = self.vertex_for(&end);
        self.edges.push(MEdge {
            curve,
            start,
            end,
            mergeable: false,
            associative_id: -1,
            alive: true,
        });
        self.edges.len() - 1
    }

    fn coedges_mut(&mut self) -> impl Iterator<Item = &mut MCoEdge> {
        self.lumps
            .iter_mut()
            .flat_map(|l| l.shells.iter_mut())
            .flat_map(|s| s.faces.iter_mut())
            .flat_map(|f| f.loops.iter_mut())
            .flat_map(|l| l.iter_mut())
    }

    /// Bounds every edge by its vertices projected onto its curve, turning round an
    /// edge whose start projects after its end on an open curve.
    fn bound_edges(&mut self) {
        let mut flipped = vec![false; self.edges.len()];
        for (i, edge) in self.edges.iter_mut().enumerate() {
            let (ps, pe) = (self.vertices[edge.start], self.vertices[edge.end]);
            let same = edge.start == edge.end;
            if let Some((curve, flip)) = bound_curve(&edge.curve, ps, pe, same) {
                edge.curve = curve;
                if flip {
                    std::mem::swap(&mut edge.start, &mut edge.end);
                    flipped[i] = true;
                }
            }
        }
        for coedge in self.coedges_mut() {
            if flipped[coedge.edge] {
                coedge.forward = !coedge.forward;
            }
        }
    }

    /// The code-37 warnings: an edge whose start and end are one vertex on an open
    /// curve shorter than the point tolerance.
    fn short_closed_edge_warnings(&self) -> Vec<String> {
        use cw_math::eval::CurveEvaluator;
        let mut out = Vec::new();
        for edge in &self.edges {
            if edge.start != edge.end || edge.curve.is_closed() {
                continue;
            }
            let r = edge.curve.parameter_range();
            let short = edge
                .curve
                .length_between(r.start, r.end)
                .is_ok_and(|len| len < KERNEL_POINT_TOL);
            if short {
                out.push(outcome_json(
                    "edge curve shorter than the tolerance was removed",
                    &entity_id_for(edge.associative_id),
                    37,
                ));
            }
        }
        out
    }

    /// Merges vertices within the gap tolerance of each other, nearest pairs first,
    /// never joining the two ends of one edge.
    fn merge_vertices(&mut self) {
        let n = self.vertices.len();
        let mut order: Vec<usize> = (0..n).collect();
        order.sort_by(|&a, &b| self.vertices[a].x.total_cmp(&self.vertices[b].x));
        let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
        for (k, &a) in order.iter().enumerate() {
            for &b in &order[k + 1..] {
                if self.vertices[b].x - self.vertices[a].x > CONVERTER_GAP_TOL {
                    break;
                }
                let d = self.vertices[a].distance_to(self.vertices[b]);
                if d <= CONVERTER_GAP_TOL {
                    pairs.push((d, a.min(b), a.max(b)));
                }
            }
        }
        if pairs.is_empty() {
            return;
        }
        pairs.sort_by(|x, y| x.0.total_cmp(&y.0).then(x.1.cmp(&y.1)).then(x.2.cmp(&y.2)));
        let mut parent: Vec<usize> = (0..n).collect();
        fn root(parent: &mut [usize], mut x: usize) -> usize {
            while parent[x] != x {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            x
        }
        // The vertex clusters an edge joins: two clusters joined by an edge never merge.
        let mut neighbours: Vec<HashSet<usize>> = vec![HashSet::new(); n];
        for e in self.edges.iter().filter(|e| e.alive && e.start != e.end) {
            neighbours[e.start].insert(e.end);
            neighbours[e.end].insert(e.start);
        }
        for (_, a, b) in pairs {
            let (ra, rb) = (root(&mut parent, a), root(&mut parent, b));
            if ra == rb || neighbours[ra].contains(&rb) {
                continue;
            }
            let (keep, gone) = (ra.min(rb), ra.max(rb));
            parent[gone] = keep;
            let moved: Vec<usize> = neighbours[gone].drain().collect();
            for m in moved {
                let rm = root(&mut parent, m);
                neighbours[keep].insert(rm);
                neighbours[rm].remove(&gone);
                neighbours[rm].insert(keep);
            }
        }
        for e in &mut self.edges {
            e.start = root(&mut parent, e.start);
            e.end = root(&mut parent, e.end);
        }
    }

    /// Fuses the two edges at a vertex shared by exactly two mergeable edges lying on
    /// the same line, circle or ellipse and used by the same loops, until no such
    /// vertex is left.
    fn merge_edges(&mut self) {
        loop {
            let mut incident: Vec<Vec<usize>> = vec![Vec::new(); self.vertices.len()];
            for (i, e) in self.edges.iter().enumerate() {
                if !e.alive {
                    continue;
                }
                incident[e.start].push(i);
                if e.end != e.start {
                    incident[e.end].push(i);
                }
            }
            let mut merged = false;
            for (v, edges) in incident.iter().enumerate() {
                let [a, b] = edges[..] else { continue };
                if self.try_merge(v, a, b) {
                    merged = true;
                    break;
                }
            }
            if !merged {
                return;
            }
        }
    }

    fn try_merge(&mut self, v: usize, a: usize, b: usize) -> bool {
        let (ea, eb) = (&self.edges[a], &self.edges[b]);
        if !(ea.mergeable && eb.mergeable) || ea.start == ea.end || eb.start == eb.end {
            return false;
        }
        let other = |e: &MEdge| if e.start == v { e.end } else { e.start };
        let (oa, ob) = (other(ea), other(eb));
        let (pa, pv, pb) = (self.vertices[oa], self.vertices[v], self.vertices[ob]);
        let Some(curve) = fused_curve(&ea.curve, &eb.curve, pa, pv, pb, oa == ob) else {
            return false;
        };
        // Every loop using one edge uses the other right next to it.
        let mut places: Vec<(usize, usize, usize, usize, usize)> = Vec::new();
        for (li, lump) in self.lumps.iter().enumerate() {
            for (si, shell) in lump.shells.iter().enumerate() {
                if shell.wire_edges.contains(&a) || shell.wire_edges.contains(&b) {
                    return false;
                }
                for (fi, face) in shell.faces.iter().enumerate() {
                    for (ki, lp) in face.loops.iter().enumerate() {
                        let ia: Vec<usize> = (0..lp.len()).filter(|&k| lp[k].edge == a).collect();
                        let ib: Vec<usize> = (0..lp.len()).filter(|&k| lp[k].edge == b).collect();
                        match (ia.len(), ib.len()) {
                            (0, 0) => {}
                            (1, 1) => {
                                let n = lp.len();
                                let (x, y) = (ia[0], ib[0]);
                                let first = if (x + 1) % n == y {
                                    x
                                } else if (y + 1) % n == x {
                                    y
                                } else {
                                    return false;
                                };
                                places.push((li, si, fi, ki, first));
                            }
                            _ => return false,
                        }
                    }
                }
            }
        }
        let associative_id = if ea.associative_id != -1 {
            ea.associative_id
        } else {
            eb.associative_id
        };
        self.edges[a].alive = false;
        self.edges[b].alive = false;
        self.edges.push(MEdge {
            curve,
            start: oa,
            end: ob,
            mergeable: true,
            associative_id,
            alive: true,
        });
        let new_edge = self.edges.len() - 1;
        for (li, si, fi, ki, first) in places {
            let lp = &mut self.lumps[li].shells[si].faces[fi].loops[ki];
            let n = lp.len();
            let c = lp[first];
            let e = &self.edges[c.edge];
            // The pair runs from the first co-edge's far end through `v`.
            let entry = if c.forward { e.start } else { e.end };
            let forward = entry == oa;
            let second = (first + 1) % n;
            if second == 0 {
                lp.remove(first);
                lp.remove(0);
                lp.push(MCoEdge {
                    edge: new_edge,
                    forward,
                });
            } else {
                lp.remove(second);
                lp[first] = MCoEdge {
                    edge: new_edge,
                    forward,
                };
            }
        }
        true
    }

    /// Puts each face's outer loop first, counter-clockwise about the face normal, and
    /// its holes clockwise.
    fn orient_loops(&mut self) {
        let edges = &self.edges;
        let vertices = &self.vertices;
        for face in self
            .lumps
            .iter_mut()
            .flat_map(|l| l.shells.iter_mut())
            .flat_map(|s| s.faces.iter_mut())
        {
            let Some(areas) = loop_areas(face, edges, vertices) else {
                continue;
            };
            let mut outer = 0;
            for (i, a) in areas.iter().enumerate() {
                if a.abs() > areas[outer].abs() {
                    outer = i;
                }
            }
            // The tie rule: within 0.1 %, a counter-clockwise loop beats a clockwise one.
            if areas[outer] < 0.0 {
                let rival = (0..areas.len())
                    .filter(|&i| i != outer && areas[i] > 0.0)
                    .max_by(|&i, &j| areas[i].abs().total_cmp(&areas[j].abs()));
                if let Some(r) = rival
                    && (areas[outer].abs() - areas[r].abs()) <= 1e-3 * areas[outer].abs()
                {
                    outer = r;
                }
            }
            face.loops.rotate_left(outer);
            let mut areas = areas;
            areas.rotate_left(outer);
            for (i, lp) in face.loops.iter_mut().enumerate() {
                let wrong = if i == 0 {
                    areas[i] < 0.0
                } else {
                    areas[i] > 0.0
                };
                if wrong {
                    lp.reverse();
                    for c in lp.iter_mut() {
                        c.forward = !c.forward;
                    }
                }
            }
        }
    }

    /// The topology: lumps, shells, faces, loops and co-edges in order, each edge and
    /// vertex created where first used, the wire edges after the loop edges.
    fn into_body(self) -> BRepBody {
        let mut topo = Topology::new();
        let body = topo.add_body();
        let mut vmap: HashMap<usize, VertexId> = HashMap::new();
        let mut emap: HashMap<usize, EdgeId> = HashMap::new();
        let mut reversed: Vec<FaceId> = Vec::new();
        let edge_id = |topo: &mut Topology,
                       vmap: &mut HashMap<usize, VertexId>,
                       emap: &mut HashMap<usize, EdgeId>,
                       e: usize|
         -> Option<EdgeId> {
            if let Some(&id) = emap.get(&e) {
                return Some(id);
            }
            let edge = &self.edges[e];
            let mut vid = |i: usize| {
                *vmap
                    .entry(i)
                    .or_insert_with(|| topo.add_vertex(self.vertices[i]))
            };
            let (s, t) = (vid(edge.start), vid(edge.end));
            let id = topo.add_edge(edge.curve.clone(), s, t).ok()?;
            emap.insert(e, id);
            Some(id)
        };
        let mut wires: Vec<usize> = Vec::new();
        for lump in &self.lumps {
            let Ok(lump_id) = topo.add_lump(body) else {
                continue;
            };
            for shell in &lump.shells {
                let mut usage: HashMap<usize, u32> = HashMap::new();
                for c in shell.faces.iter().flat_map(|f| f.loops.iter().flatten()) {
                    *usage.entry(c.edge).or_insert(0) += 1;
                }
                let closed = !shell.faces.is_empty() && usage.values().all(|&n| n == 2);
                let Ok(shell_id) = topo.add_shell(lump_id, closed) else {
                    continue;
                };
                for face in &shell.faces {
                    let Ok(face_id) = topo.add_face(face.surface.clone(), shell_id) else {
                        continue;
                    };
                    if face.reversed {
                        reversed.push(face_id);
                    }
                    for lp in &face.loops {
                        let Ok(loop_id) = topo.add_loop(face_id) else {
                            continue;
                        };
                        for c in lp {
                            if let Some(e) = edge_id(&mut topo, &mut vmap, &mut emap, c.edge) {
                                let _ = topo.add_coedge(e, loop_id, c.forward);
                            }
                        }
                    }
                }
                wires.extend(shell.wire_edges.iter().copied());
            }
        }
        for e in wires {
            let _ = edge_id(&mut topo, &mut vmap, &mut emap, e);
        }
        let mut out = BRepBody::from_topology(topo, BoundingBox3::EMPTY);
        for f in reversed {
            out.mark_param_reversed(f);
        }
        out.set_bounding_box(crate::extent::body_extent(&out));
        out
    }
}

/// The signed parameter-plane areas of a face's loops, positive for a loop running
/// counter-clockwise about the face normal; `None` when a loop wraps a periodic
/// direction of the surface (the face then keeps its definition order).
fn loop_areas(face: &MFace, edges: &[MEdge], vertices: &[Point3]) -> Option<Vec<f64>> {
    use cw_math::Point2;
    use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
    let surface = &face.surface;
    let (pu, pv) = (surface.period_u(), surface.period_v());
    let unwrap = |value: f64, reference: f64, period: Option<f64>| match period {
        Some(p) if p > 0.0 => value + ((reference - value) / p).round() * p,
        _ => value,
    };
    let mut out = Vec::with_capacity(face.loops.len());
    for lp in &face.loops {
        let mut pts: Vec<Point2> = Vec::new();
        for c in lp {
            let e = &edges[c.edge];
            let mut samples: Vec<Point3> = Vec::new();
            if e.start == e.end && !e.curve.is_closed() {
                samples.push(vertices[e.start]);
            } else {
                let r = e.curve.parameter_range();
                for k in 0..32 {
                    let f = f64::from(k) / 32.0;
                    let f = if c.forward { f } else { 1.0 - f };
                    if let Ok(d) = e.curve.evaluate(r.start + (r.end - r.start) * f, 0) {
                        samples.push(d.point);
                    }
                }
            }
            for p in samples {
                let Ok(mut q) = surface.parameter_at_point(p) else {
                    continue;
                };
                if let Some(prev) = pts.last() {
                    q = Point2::new(unwrap(q.x, prev.x, pu), unwrap(q.y, prev.y, pv));
                }
                pts.push(q);
            }
        }
        if pts.len() < 3 {
            return None;
        }
        let (first, last) = (pts[0], pts[pts.len() - 1]);
        let wraps = |a: f64, b: f64, p: Option<f64>| {
            p.is_some_and(|p| (unwrap(a, b, Some(p)) - a).abs() > 0.5 * p)
        };
        if wraps(first.x, last.x, pu) || wraps(first.y, last.y, pv) {
            return None;
        }
        let n = pts.len();
        let mut twice = 0.0;
        for k in 0..n {
            let (a, b) = (pts[k], pts[(k + 1) % n]);
            twice += a.x * b.y - b.x * a.y;
        }
        out.push(0.5 * twice);
    }
    // The parameter plane's orientation against the face normal.
    let ur = surface.u_range();
    let vr = surface.v_range();
    let mid = cw_math::Point2::new(
        if ur.start.is_finite() && ur.end.is_finite() {
            0.5 * (ur.start + ur.end)
        } else {
            0.0
        },
        if vr.start.is_finite() && vr.end.is_finite() {
            0.5 * (vr.start + vr.end)
        } else {
            0.0
        },
    );
    let mut sign = match (surface.evaluate(mid, 1), surface.normal_at_parameter(mid)) {
        (Ok(d), Ok(n)) if d.du.cross(d.dv).dot(n) < 0.0 => -1.0,
        _ => 1.0,
    };
    if face.reversed {
        sign = -sign;
    }
    Some(out.into_iter().map(|a| a * sign).collect())
}

/// A circle about `center` with `normal` and `radius` whose parameter origin lies
/// in the direction of `at`.
fn seat_circle(
    center: Point3,
    normal: Vector3,
    radius: f64,
    at: Point3,
) -> Option<cw_geom::Circle3D> {
    let n = normal.normalized();
    let mut circle = cw_geom::Circle3D::create_proper(center, n, radius).ok()?;
    let x = circle.reference_vector().normalized();
    let turn = frame_angle(at, center, x, n.cross(x), 1.0, 1.0);
    if turn.abs() > END_PARAM_TOL {
        let m = Matrix4::rotation(turn, n, center);
        circle.transform_by(&m).ok()?;
    }
    Some(circle)
}

/// The angle of `p` about a frame: `atan2(p·y, p·x)` scaled per axis by the radii.
fn frame_angle(p: Point3, center: Point3, x: Vector3, y: Vector3, a: f64, b: f64) -> f64 {
    let d = p - center;
    (d.dot(y) / b).atan2(d.dot(x) / a)
}

/// `angle` moved by whole turns into `[from, from + 2π)`.
fn angle_from(angle: f64, from: f64) -> f64 {
    let tau = std::f64::consts::TAU;
    from + (angle - from).rem_euclid(tau)
}

/// The curve of an edge bounded by its vertices `ps` and `pe` projected onto it, and
/// whether the edge turns round; `None` to keep the curve as it is.
fn bound_curve(curve: &Curve3D, ps: Point3, pe: Point3, same: bool) -> Option<(Curve3D, bool)> {
    use cw_geom::{Arc3D, EllipticalArc3D};
    use cw_math::eval::CurveEvaluator;
    let tau = std::f64::consts::TAU;
    let segment = |a: Point3, d: Vector3| -> Option<(Curve3D, bool)> {
        if same {
            return None;
        }
        let len2 = d.length_squared();
        if len2 == 0.0 {
            return None;
        }
        let (ts, te) = ((ps - a).dot(d) / len2, (pe - a).dot(d) / len2);
        let (qs, qe) = (a + d * ts, a + d * te);
        let (lo, hi, flip) = if ts <= te {
            (qs, qe, false)
        } else {
            (qe, qs, true)
        };
        Line3D::create_proper(lo, hi)
            .ok()
            .map(|l| (Curve3D::Line(l), flip))
    };
    match curve {
        Curve3D::Line(l) => segment(l.start_point(), l.end_point() - l.start_point()),
        Curve3D::InfiniteLine(l) => {
            let (o, d) = l.get_data();
            segment(o, d)
        }
        Curve3D::Circle(c) => {
            let (center, normal, radius) = c.get_data();
            let x = c.reference_vector().normalized();
            let y = normal.normalized().cross(x);
            let ts = frame_angle(ps, center, x, y, 1.0, 1.0);
            if same {
                if ts.abs() <= END_PARAM_TOL {
                    return None;
                }
                return seat_circle(center, normal, radius, ps)
                    .map(|c| (Curve3D::Circle(c), false));
            }
            let te = angle_from(frame_angle(pe, center, x, y, 1.0, 1.0), ts);
            let te = if te <= ts { te + tau } else { te };
            Arc3D::create_proper(center, normal, x, radius, ts, te)
                .ok()
                .map(|a| (Curve3D::Arc(a), false))
        }
        Curve3D::Arc(arc) => {
            let (center, normal, reference, radius, s, e) = arc.get_data();
            let x = reference.normalized();
            let y = normal.normalized().cross(x);
            let ts = angle_from(frame_angle(ps, center, x, y, 1.0, 1.0), s);
            let te = angle_from(frame_angle(pe, center, x, y, 1.0, 1.0), s);
            if same {
                return seat_circle(center, normal, radius, ps)
                    .map(|c| (Curve3D::Circle(c), false));
            }
            let inside = |t: f64| t <= e + 1e-9;
            if inside(ts) && inside(te) {
                if (ts - s).abs() <= END_PARAM_TOL && (te - e).abs() <= END_PARAM_TOL {
                    return None;
                }
                let (lo, hi, flip) = if ts <= te {
                    (ts, te, false)
                } else {
                    (te, ts, true)
                };
                return Arc3D::create_proper(center, normal, reference, radius, lo, hi)
                    .ok()
                    .map(|a| (Curve3D::Arc(a), flip));
            }
            // A vertex outside the arc: the edge runs on the full circle.
            let te = if te <= ts { te + tau } else { te };
            Arc3D::create_proper(center, normal, reference, radius, ts, te)
                .ok()
                .map(|a| (Curve3D::Arc(a), false))
        }
        Curve3D::Ellipse(el) => {
            let (center, normal, major, a, b) = el.get_data();
            let x = major.normalized();
            let y = normal.normalized().cross(x);
            let ts = frame_angle(ps, center, x, y, a, b);
            if same {
                if ts.abs() <= END_PARAM_TOL {
                    return None;
                }
                return EllipticalArc3D::create_proper(center, normal, major, a, b, ts, ts + tau)
                    .ok()
                    .map(|arc| (Curve3D::EllipticalArc(arc), false));
            }
            let te = angle_from(frame_angle(pe, center, x, y, a, b), ts);
            let te = if te <= ts { te + tau } else { te };
            EllipticalArc3D::create_proper(center, normal, major, a, b, ts, te)
                .ok()
                .map(|arc| (Curve3D::EllipticalArc(arc), false))
        }
        Curve3D::EllipticalArc(el) => {
            let (center, normal, major, a, b, s, e) = el.get_data();
            let x = major.normalized();
            let y = normal.normalized().cross(x);
            let ts = angle_from(frame_angle(ps, center, x, y, a, b), s);
            let te = angle_from(frame_angle(pe, center, x, y, a, b), s);
            if same {
                return EllipticalArc3D::create_proper(center, normal, major, a, b, ts, ts + tau)
                    .ok()
                    .map(|arc| (Curve3D::EllipticalArc(arc), false));
            }
            let inside = |t: f64| t <= e + 1e-9;
            if inside(ts) && inside(te) {
                if (ts - s).abs() <= END_PARAM_TOL && (te - e).abs() <= END_PARAM_TOL {
                    return None;
                }
                let (lo, hi, flip) = if ts <= te {
                    (ts, te, false)
                } else {
                    (te, ts, true)
                };
                return EllipticalArc3D::create_proper(center, normal, major, a, b, lo, hi)
                    .ok()
                    .map(|arc| (Curve3D::EllipticalArc(arc), flip));
            }
            let te = if te <= ts { te + tau } else { te };
            EllipticalArc3D::create_proper(center, normal, major, a, b, ts, te)
                .ok()
                .map(|arc| (Curve3D::EllipticalArc(arc), false))
        }
        Curve3D::Nurbs(n) => {
            if same || curve.is_closed() {
                return None;
            }
            let r = curve.parameter_range();
            let ts = curve.parameter_at_point(ps).ok()?;
            let te = curve.parameter_at_point(pe).ok()?;
            let (lo, hi, flip) = if ts <= te {
                (ts, te, false)
            } else {
                (te, ts, true)
            };
            if (lo - r.start).abs() <= END_PARAM_TOL && (hi - r.end).abs() <= END_PARAM_TOL {
                return flip.then(|| (curve.clone(), true));
            }
            n.extract(lo, hi).ok().map(|c| (Curve3D::Nurbs(c), flip))
        }
        Curve3D::Polyline(p) => {
            if same {
                return None;
            }
            let ts = curve.parameter_at_point(ps).ok()?;
            let te = curve.parameter_at_point(pe).ok()?;
            if ts <= te {
                return None;
            }
            let _ = p;
            Some((curve.clone(), true))
        }
        _ => None,
    }
}

/// The one curve two edges on the same line, circle or ellipse fuse into, running
/// from `pa` through `pv` to `pb` (the whole closed curve, starting at `pa`, when the
/// far ends are one vertex); `None` when the edges do not share their carrier.
fn fused_curve(
    a: &Curve3D,
    b: &Curve3D,
    pa: Point3,
    pv: Point3,
    pb: Point3,
    closes: bool,
) -> Option<Curve3D> {
    use cw_geom::{Arc3D, EllipticalArc3D};
    let tau = std::f64::consts::TAU;
    let on_line = |c: &Curve3D| -> Option<(Point3, Vector3)> {
        match c {
            Curve3D::Line(l) => Some((l.start_point(), l.end_point() - l.start_point())),
            _ => None,
        }
    };
    // Centre, unit normal, unit major direction and the two radii of a circular or
    // elliptical carrier.
    let on_conic = |c: &Curve3D| -> Option<(Point3, Vector3, Vector3, f64, f64)> {
        match c {
            Curve3D::Arc(x) => {
                let (center, normal, reference, radius, _, _) = x.get_data();
                Some((
                    center,
                    normal.normalized(),
                    reference.normalized(),
                    radius,
                    radius,
                ))
            }
            Curve3D::Circle(x) => {
                let (center, normal, radius) = x.get_data();
                Some((
                    center,
                    normal.normalized(),
                    x.reference_vector().normalized(),
                    radius,
                    radius,
                ))
            }
            Curve3D::Ellipse(x) => {
                let (center, normal, major, ra, rb) = x.get_data();
                Some((center, normal.normalized(), major.normalized(), ra, rb))
            }
            Curve3D::EllipticalArc(x) => {
                let (center, normal, major, ra, rb, _, _) = x.get_data();
                Some((center, normal.normalized(), major.normalized(), ra, rb))
            }
            _ => None,
        }
    };
    if let (Some((p, d)), Some((q, e))) = (on_line(a), on_line(b)) {
        let du = d.normalized();
        let parallel = du.cross(e.normalized()).length() <= 1e-9;
        let off = (q - p) - du * (q - p).dot(du);
        if parallel && off.length() <= KERNEL_POINT_TOL && !closes {
            return Line3D::create_proper(pa, pb).ok().map(Curve3D::Line);
        }
        return None;
    }
    let (Some((c1, n1, m1, a1, b1)), Some((c2, n2, m2, a2, b2))) = (on_conic(a), on_conic(b))
    else {
        return None;
    };
    let tol = KERNEL_POINT_TOL;
    if c1.distance_to(c2) > tol || n1.cross(n2).length() > 1e-9 {
        return None;
    }
    let circular = (a1 - b1).abs() <= tol;
    if circular {
        if (a2 - b2).abs() > tol || (a1 - a2).abs() > tol {
            return None;
        }
        if !closes {
            return Arc3D::create_by_three_points(pa, pv, pb)
                .ok()
                .map(Curve3D::Arc);
        }
        // The full circle, running from `pa` through `pv`.
        let x = (pa - c1).normalized();
        let ahead = frame_angle(pv, c1, x, n1.cross(x), 1.0, 1.0).rem_euclid(tau);
        let normal = if ahead < std::f64::consts::PI {
            n1
        } else {
            -n1
        };
        return seat_circle(c1, normal, a1, pa).map(Curve3D::Circle);
    }
    // Ellipses: the same axes and radii (the major direction up to its sign).
    let same_axes =
        m1.cross(m2).length() <= 1e-9 && (a1 - a2).abs() <= tol && (b1 - b2).abs() <= tol;
    if !same_axes {
        return None;
    }
    let y = n1.cross(m1);
    let angle = |p: Point3| frame_angle(p, c1, m1, y, a1, b1);
    let (ta, tv, tb) = (angle(pa), angle(pv), angle(pb));
    // Counter-clockwise from `pa`: through `pv` before reaching `pb`?
    let ccw_v = (tv - ta).rem_euclid(tau);
    let ccw_b = if closes {
        tau
    } else {
        (tb - ta).rem_euclid(tau)
    };
    if ccw_v <= ccw_b {
        return EllipticalArc3D::create_proper(c1, n1, m1, a1, b1, ta, ta + ccw_b)
            .ok()
            .map(Curve3D::EllipticalArc);
    }
    // Clockwise: the opposite normal turns the frame's second axis, negating angles.
    let cw_b = if closes {
        tau
    } else {
        (ta - tb).rem_euclid(tau)
    };
    EllipticalArc3D::create_proper(c1, -n1, m1, a1, b1, -ta, -ta + cw_b)
        .ok()
        .map(Curve3D::EllipticalArc)
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_geom::{Circle3D, InfiniteLine3D, Line3D, Plane};
    use cw_math::Point3;

    fn unit_plane() -> Surface {
        Plane::create(
            Point3::new(0.0, 0.0, 0.0),
            cw_math::Vector3::new(0.0, 0.0, 1.0),
        )
        .map(Surface::Plane)
        .expect("valid plane")
    }

    fn line(start: Point3, end: Point3) -> Curve3D {
        Curve3D::Line(Line3D::create_proper(start, end).expect("valid line"))
    }

    /// A square sheet on the XY plane: four vertices, four line edges, one
    /// planar face with one loop of four co-edges.
    fn square_sheet(def: &BRepBodyDefinition) -> BRepBody {
        let v00 = def.create_vertex_definition(Point3::new(0.0, 0.0, 0.0));
        let v10 = def.create_vertex_definition(Point3::new(1.0, 0.0, 0.0));
        let v11 = def.create_vertex_definition(Point3::new(1.0, 1.0, 0.0));
        let v01 = def.create_vertex_definition(Point3::new(0.0, 1.0, 0.0));
        let e00 = def.create_edge_definition_by_curve(
            v00.clone(),
            v10.clone(),
            line(v00.position(), v10.position()),
        );
        let e10 = def.create_edge_definition_by_curve(
            v10.clone(),
            v11.clone(),
            line(v10.position(), v11.position()),
        );
        let e11 = def.create_edge_definition_by_curve(
            v11.clone(),
            v01.clone(),
            line(v11.position(), v01.position()),
        );
        let e01 = def.create_edge_definition_by_curve(
            v01.clone(),
            v00.clone(),
            line(v01.position(), v00.position()),
        );
        let lump = def.lump_definitions().add();
        let shell = lump.shell_definitions().add();
        let face = shell.face_definitions().add(unit_plane(), false);
        let loop_def = face.loop_definitions().add();
        loop_def.b_rep_co_edge_definitions().add(e00, false);
        loop_def.b_rep_co_edge_definitions().add(e10, false);
        loop_def.b_rep_co_edge_definitions().add(e11, false);
        loop_def.b_rep_co_edge_definitions().add(e01, false);
        def.create_body().expect("square sheet builds")
    }

    #[test]
    fn create_body_builds_the_square_sheet() {
        let def = BRepBodyDefinition::create();
        let body = square_sheet(&def);
        assert_eq!(body.faces().len(), 1);
        assert_eq!(body.edges().len(), 4);
        assert_eq!(body.vertices().len(), 4);
        assert_eq!(body.loops().len(), 1);
        assert_eq!(body.shells().len(), 1);
        assert!(body.validate().is_empty());
        assert!(def.outcome_info().is_empty());
    }

    #[test]
    fn defaults_match_the_recorded_values() {
        let def = BRepBodyDefinition::create();
        assert!(def.do_full_healing());
        assert!(def.set_do_full_healing(false));
        assert!(!def.do_full_healing());

        let v = def.create_vertex_definition(Point3::new(1.0, 2.0, 3.0));
        assert_eq!(v.position(), Point3::new(1.0, 2.0, 3.0));
        assert!(v.set_position(Point3::ORIGIN));
        assert_eq!(v.position(), Point3::ORIGIN);

        let e = def.create_edge_definition_by_curve(
            v.clone(),
            v.clone(),
            line(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0)),
        );
        assert_eq!(e.associative_id(), -1);
        assert!(e.is_mergeable());
        // Every curve kind is accepted, an infinite line too.
        assert!(
            e.set_model_space_curve(Curve3D::InfiniteLine(
                InfiniteLine3D::create(Point3::ORIGIN, cw_math::Vector3::new(1.0, 0.0, 0.0))
                    .expect("valid")
            ))
        );
        assert!(matches!(e.model_space_curve(), Curve3D::InfiniteLine(_)));

        let lump = def.lump_definitions().add();
        let shell = lump.shell_definitions().add();
        let f = shell.face_definitions().add(unit_plane(), false);
        assert_eq!(f.associative_id(), -1);
        assert!(!f.is_param_reversed());
        // The setter stores without a uniqueness check (§7.2).
        assert!(f.set_associative_id(7));
        assert_eq!(f.associative_id(), 7);
        let f2 = shell.face_definitions().add(unit_plane(), true);
        assert!(f2.set_associative_id(7));
        assert_eq!(f2.associative_id(), 7);
    }

    #[test]
    fn outcome_info_for_empty_definition_is_code_4_json() {
        let def = BRepBodyDefinition::create();
        assert!(def.create_body().is_none());
        let info = def.outcome_info();
        assert_eq!(info.len(), 1);
        // Keys in order, entityID a JSON string, code a JSON number, no whitespace.
        assert_eq!(
            info[0],
            r#"{"description":"body ID","entityID":"unknown","code":4}"#
        );
    }

    /// The recorded builder failure sequences of §16.1a, compared byte for
    /// byte: empty, then +lump+shell, +XY face with associativeID 133,
    /// +empty loop, +one non-opposed edge whose vertices sit at X coordinates
    /// 0 and 2 while its curve ends at X 0 and 1. Each fresh build returns no
    /// body; codes 33 and 13 carry the face's associativeID as entityID, all
    /// other entries use the unknown marker.
    #[test]
    fn recorded_builder_failure_sequences() {
        let def = BRepBodyDefinition::create();

        // Stage 1: empty definition.
        assert!(def.create_body().is_none());
        assert_eq!(
            def.outcome_info(),
            vec![r#"{"description":"body ID","entityID":"unknown","code":4}"#]
        );

        // Stage 2: a lump and an empty shell.
        let lump = def.lump_definitions().add();
        let shell = lump.shell_definitions().add();
        assert!(def.create_body().is_none());
        assert_eq!(
            def.outcome_info(),
            vec![
                r#"{"description":"body ID","entityID":"unknown","code":4}"#,
                r#"{"description":"failed to import body","entityID":"unknown","code":40}"#,
            ]
        );

        // Stage 3: an XY planar face with associativeID 133.
        let face = shell.face_definitions().add(unit_plane(), false);
        assert!(face.set_associative_id(133));
        assert!(def.create_body().is_none());
        assert_eq!(
            def.outcome_info(),
            vec![
                r#"{"description":"body ID","entityID":"unknown","code":4}"#,
                r#"{"description":"face has no loops","entityID":"133","code":33}"#,
                r#"{"description":"face is unbounded","entityID":"unknown","code":46}"#,
            ]
        );

        // Stage 4: an empty loop on the face.
        let loop_def = face.loop_definitions().add();
        assert!(def.create_body().is_none());
        assert_eq!(
            def.outcome_info(),
            vec![
                r#"{"description":"body ID","entityID":"unknown","code":4}"#,
                r#"{"description":"loop has no edges","entityID":"unknown","code":43}"#,
            ]
        );

        // Stage 5: one non-opposed edge whose vertices sit at X coordinates 0
        // and 2 while its curve ends at X 0 and 1. The mismatched edge is
        // accepted at creation (§7.2) and fails the build here.
        let v0 = def.create_vertex_definition(Point3::new(0.0, 0.0, 0.0));
        let v2 = def.create_vertex_definition(Point3::new(2.0, 0.0, 0.0));
        let edge = def.create_edge_definition_by_curve(
            v0,
            v2,
            line(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0)),
        );
        loop_def.b_rep_co_edge_definitions().add(edge, false);
        assert!(def.create_body().is_none());
        assert_eq!(
            def.outcome_info(),
            vec![
                r#"{"description":"body ID","entityID":"unknown","code":4}"#,
                r#"{"description":"error in face data","entityID":"133","code":13}"#,
                r#"{"description":"failed to import body","entityID":"unknown","code":40}"#,
            ]
        );
    }

    #[test]
    fn outcome_info_is_replaced_each_call() {
        let def = BRepBodyDefinition::create();
        assert!(def.create_body().is_none());
        assert_eq!(def.outcome_info().len(), 1);
        // Now a valid definition: the next call replaces the outcome info.
        let _ = square_sheet(&def);
        assert!(def.outcome_info().is_empty());
        assert!(def.create_body().is_some());
        assert!(def.outcome_info().is_empty());
    }

    #[test]
    fn closed_curve_uses_one_vertex_for_start_and_end() {
        let def = BRepBodyDefinition::create();
        let v = def.create_vertex_definition(Point3::new(1.0, 0.0, 0.0));
        let circle = Curve3D::Circle(
            Circle3D::create_proper(
                Point3::new(0.0, 0.0, 0.0),
                cw_math::Vector3::new(0.0, 0.0, 1.0),
                1.0,
            )
            .expect("valid circle"),
        );
        // Same vertex as start and end (§7.2: closed curve rule).
        let edge = def.create_edge_definition_by_curve(v.clone(), v.clone(), circle);
        let lump = def.lump_definitions().add();
        let shell = lump.shell_definitions().add();
        let face = shell.face_definitions().add(unit_plane(), false);
        let loop_def = face.loop_definitions().add();
        loop_def.b_rep_co_edge_definitions().add(edge, false);
        let body = def.create_body().expect("circle face builds");
        assert_eq!(body.vertices().len(), 1);
        let edge_id = body.edges()[0];
        let edge = body.edge(edge_id).expect("edge exists");
        assert_eq!(edge.start, edge.end);
    }

    #[test]
    fn shell_wire_definition_is_one_object() {
        let def = BRepBodyDefinition::create();
        let lump = def.lump_definitions().add();
        let shell = lump.shell_definitions().add();
        let w1 = shell.wire_definition();
        let w2 = shell.wire_definition();
        let v = def.create_vertex_definition(Point3::ORIGIN);
        let _ = w1.wire_edge_definitions().add(
            v.clone(),
            v.clone(),
            line(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0)),
        );
        // The same object: the second handle sees the added wire edge.
        assert_eq!(w2.wire_edge_definitions().count(), 1);
    }

    #[test]
    fn shared_edge_between_two_faces_is_one_topology_edge() {
        // Two unit squares side by side sharing the edge x = 1: one topology edge
        // with two co-edges, two faces that never merge.
        let def = BRepBodyDefinition::create();
        let v = |x: f64, y: f64| def.create_vertex_definition(Point3::new(x, y, 0.0));
        let (a, b, c, d, e, f) = (
            v(0.0, 0.0),
            v(1.0, 0.0),
            v(2.0, 0.0),
            v(2.0, 1.0),
            v(1.0, 1.0),
            v(0.0, 1.0),
        );
        let edge = |p: &BRepVertexDefinition, q: &BRepVertexDefinition| {
            def.create_edge_definition_by_curve(
                p.clone(),
                q.clone(),
                line(p.position(), q.position()),
            )
        };
        let shared = edge(&b, &e);
        let lump = def.lump_definitions().add();
        let shell = lump.shell_definitions().add();
        let left = shell
            .face_definitions()
            .add(unit_plane(), false)
            .loop_definitions()
            .add();
        for (edge, opposed) in [
            (edge(&a, &b), false),
            (shared.clone(), false),
            (edge(&e, &f), false),
            (edge(&f, &a), false),
        ] {
            left.b_rep_co_edge_definitions().add(edge, opposed);
        }
        let right = shell
            .face_definitions()
            .add(unit_plane(), false)
            .loop_definitions()
            .add();
        for (edge, opposed) in [
            (edge(&b, &c), false),
            (edge(&c, &d), false),
            (edge(&d, &e), false),
            (shared, true),
        ] {
            right.b_rep_co_edge_definitions().add(edge, opposed);
        }
        let body = def.create_body().expect("builds");
        assert!(def.outcome_info().is_empty());
        assert_eq!(body.faces().len(), 2);
        assert_eq!(body.edges().len(), 7);
        assert_eq!(body.coedges().len(), 8);
        assert!(body.validate().is_empty());
    }
}

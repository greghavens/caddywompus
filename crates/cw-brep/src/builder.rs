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
//! `create_body` (§7.2, round-3 decompiled) builds the topology in definition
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
//! Settled simplifications, each pinned in `UNCERTAIN.md`:
//! - loop outer/inner classification keeps definition order (the kernel
//!   classifies it itself; `cw-topology` treats the first loop as outer);
//! - `isMergeable` is stored but no edge merging happens;
//! - `doFullHealing` is stored but does not change the build (the configured
//!   settings object never reaches the converter);
//! - wire definitions do not influence the built topology;
//! - `associativeID` is stored on the definitions; there is no entity-tagging
//!   channel in this layer to tag.

use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;

use cw_geom::{Curve3D, Surface};
use cw_math::{BoundingBox3, Point3};
use cw_topology::{EdgeId, Topology, VertexId};

use crate::body::BRepBody;
use crate::error::BRepError;

/// The edge curve kinds `createEdgeDefinitionByCurve` accepts (§7.2): Arc3D,
/// NurbsCurve3D, Circle3D, Ellipse3D, EllipticalArc3D, Line3D. InfiniteLine3D
/// is rejected; cw-geom has no Polyline3D, so there is nothing else to reject.
fn is_valid_edge_curve(curve: &Curve3D) -> bool {
    matches!(
        curve,
        Curve3D::Line(_)
            | Curve3D::Arc(_)
            | Curve3D::Circle(_)
            | Curve3D::Ellipse(_)
            | Curve3D::EllipticalArc(_)
            | Curve3D::Nurbs(_)
    )
}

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

/// The entity-ID string for a definition carrying `associativeID`: an id of
/// zero or more is tagged and reported as its decimal digits; an id below
/// zero is the untagged default and reports the unknown marker (§7.2:
/// `createBody` tags the entities whose data-extension id is present; a
/// negative id means it was never set — the −1 default is pinned in
/// `UNCERTAIN.md`).
fn entity_id_for(associative_id: i32) -> String {
    if associative_id >= 0 {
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

    /// Replaces the curve; `false` when it is not one of the valid edge curve
    /// kinds (§7.2: not InfiniteLine3D, not Polyline3D).
    pub fn set_model_space_curve(&self, value: Curve3D) -> bool {
        if !is_valid_edge_curve(&value) {
            return false;
        }
        self.0.borrow_mut().curve = value;
        true
    }

    /// Whether the build may fuse this edge away (§7.2); default true. No
    /// merging happens in this reimplementation (pinned in `UNCERTAIN.md`).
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
/// outer is decided by the kernel, not by order (§7.2); this layer keeps
/// definition order and lets `cw-topology` treat the first loop as outer
/// (pinned in `UNCERTAIN.md`).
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

    /// Replaces the curve; `false` for an invalid edge curve kind.
    pub fn set_model_space_curve(&self, value: Curve3D) -> bool {
        if !is_valid_edge_curve(&value) {
            return false;
        }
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

    /// Adds a wire edge. Same curve rules as [`BRepBodyDefinition::create_edge_definition_by_curve`].
    pub fn add(
        &self,
        start_vertex: BRepVertexDefinition,
        end_vertex: BRepVertexDefinition,
        model_space_curve: Curve3D,
    ) -> Result<BRepWireEdgeDefinition, BRepError> {
        if !is_valid_edge_curve(&model_space_curve) {
            return Err(BRepError::validation("modelSpaceCurve"));
        }
        let wire_edge = BRepWireEdgeDefinition(Rc::new(RefCell::new(WireEdgeDef {
            start: start_vertex,
            end: end_vertex,
            curve: model_space_curve,
            associative_id: -1,
        })));
        self.0.borrow_mut().push(wire_edge.clone());
        Ok(wire_edge)
    }
}

#[derive(Debug)]
struct WireDef {
    edges: BRepWireEdgeDefinitions,
}

/// The wire definition of a shell (§7.1): exactly one per shell, created with
/// the shell and always the same object. In this reimplementation the wire
/// does not influence the built topology (pinned in `UNCERTAIN.md`).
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

/// Whether a shell is closed: every edge its co-edges reference is referenced
/// exactly twice (the standard closed-shell test). An empty shell is vacuously
/// closed. A sphere or torus face (no boundary edges) is closed; a single
/// open sheet is not.
fn shell_is_closed(shell: &BRepShellDefinition) -> bool {
    let mut usage: HashMap<usize, u32> = HashMap::new();
    let shell_def = shell.0.borrow();
    for index in 0..shell_def.faces.count() {
        let Some(face) = shell_def.faces.item(index) else {
            continue;
        };
        let face_def = face.0.borrow();
        for loop_index in 0..face_def.loops.count() {
            let Some(loop_def) = face_def.loops.item(loop_index) else {
                continue;
            };
            let loop_def = loop_def.0.borrow();
            for coedge_index in 0..loop_def.coedges.count() {
                let Some(coedge) = loop_def.coedges.item(coedge_index) else {
                    continue;
                };
                let key = Rc::as_ptr(&coedge.0.borrow().edge.0) as usize;
                *usage.entry(key).or_insert(0) += 1;
            }
        }
    }
    usage.values().all(|count| *count == 2)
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
    /// `model_space_curve` (§7.2). The curve is copied; it must be one of the
    /// valid edge curve kinds (Arc3D, NurbsCurve3D, Circle3D, Ellipse3D,
    /// EllipticalArc3D, Line3D — not InfiniteLine3D, not Polyline3D). For a
    /// closed curve pass the same vertex as start and end.
    pub fn create_edge_definition_by_curve(
        &self,
        start_vertex: BRepVertexDefinition,
        end_vertex: BRepVertexDefinition,
        model_space_curve: Curve3D,
    ) -> Result<BRepEdgeDefinition, BRepError> {
        if !is_valid_edge_curve(&model_space_curve) {
            return Err(BRepError::validation("modelSpaceCurve"));
        }
        Ok(BRepEdgeDefinition(Rc::new(RefCell::new(EdgeDef {
            start: start_vertex,
            end: end_vertex,
            curve: model_space_curve,
            associative_id: -1,
            is_mergeable: true,
        }))))
    }

    /// The lump definitions of the body (§7.1). The same collection object on
    /// every call.
    #[must_use]
    pub fn lump_definitions(&self) -> BRepLumpDefinitions {
        self.0.borrow().lumps.clone()
    }

    /// Whether full healing runs (§7.2); default true. Stored, but it does not
    /// change the build: the configured settings object never reaches the
    /// converter (pinned in `UNCERTAIN.md`).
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
    /// converter produces none. The previous `outcomeInfo` is replaced. The
    /// topology is built in definition order: lumps, shells, faces, loops and
    /// co-edges in the order they were added.
    ///
    /// The outcome recording follows the recorded sequences of §16.1a: every
    /// failed build starts with the body-identifier entry (code 4,
    /// `"body ID"`, entityID `"unknown"`); a definition without lumps stops
    /// there. A face without loops adds codes 33 and 46, an empty loop code
    /// 43, and either stops the build before the body import. The import
    /// phase checks that every referenced edge agrees with its vertex
    /// definitions at the curve ends (a mismatch adds code 13 on the face)
    /// and fails with code 40 when there are no faces or any edge is
    /// inconsistent. Only a build with no entries produces a body; every code
    /// this layer can emit is an error code, so no entry accompanies a body
    /// here (the converter's warning codes are never emitted).
    pub fn create_body(&self) -> Option<BRepBody> {
        let mut inner = self.0.borrow_mut();
        inner.outcome_info.clear();
        if inner.lumps.count() == 0 {
            // An empty definition gives no body and one record: the
            // body-identifier entry, code 4 (§16.1a, either healing flag).
            inner
                .outcome_info
                .push(outcome_json("body ID", "unknown", 4));
            return None;
        }

        let mut topo = Topology::new();
        let body = topo.add_body();
        // One topology vertex per vertex definition, one topology edge per
        // edge definition, keyed by the definition object's identity.
        let mut vertices: HashMap<usize, VertexId> = HashMap::new();
        let mut edges: HashMap<usize, EdgeId> = HashMap::new();
        let mut face_defs: Vec<BRepFaceDefinition> = Vec::new();
        let mut entries: Vec<String> = Vec::new();
        let mut abort = false;

        // Phase 1: build the topology and run the face validation pass.
        for lump_index in 0..inner.lumps.count() {
            let Some(lump_def) = inner.lumps.item(lump_index) else {
                continue;
            };
            let Ok(lump_id) = topo.add_lump(body) else {
                continue;
            };
            let lump_shells = lump_def.0.borrow().shells.clone();
            for shell_index in 0..lump_shells.count() {
                let Some(shell_def) = lump_shells.item(shell_index) else {
                    continue;
                };
                let closed = shell_is_closed(&shell_def);
                let Ok(shell_id) = topo.add_shell(lump_id, closed) else {
                    continue;
                };
                let faces = shell_def.0.borrow().faces.clone();
                for face_index in 0..faces.count() {
                    let Some(face_def) = faces.item(face_index) else {
                        continue;
                    };
                    face_defs.push(face_def.clone());
                    let loops = face_def.0.borrow().loops.clone();
                    if loops.count() == 0 {
                        // A face without loops: codes 33 and 46 (§16.1a
                        // stage 3). The entity id is the face's
                        // associativeID when it carries one.
                        let entity = entity_id_for(face_def.0.borrow().associative_id);
                        entries.push(outcome_json("face has no loops", &entity, 33));
                        entries.push(outcome_json("face is unbounded", "unknown", 46));
                        abort = true;
                        continue;
                    }
                    let surface = face_def.0.borrow().surface.clone();
                    let Ok(face_id) = topo.add_face(surface, shell_id) else {
                        continue;
                    };
                    for loop_index in 0..loops.count() {
                        let Some(loop_def) = loops.item(loop_index) else {
                            continue;
                        };
                        let coedges = loop_def.0.borrow().coedges.clone();
                        if coedges.count() == 0 {
                            // An empty loop: code 43 (§16.1a stage 4). Loops
                            // carry no entity id channel: the unknown marker.
                            entries.push(outcome_json("loop has no edges", "unknown", 43));
                            abort = true;
                            continue;
                        }
                        let Ok(loop_id) = topo.add_loop(face_id) else {
                            continue;
                        };
                        for coedge_index in 0..coedges.count() {
                            let Some(coedge_def) = coedges.item(coedge_index) else {
                                continue;
                            };
                            let edge = coedge_def.0.borrow().edge.clone();
                            let key = Rc::as_ptr(&edge.0) as usize;
                            let edge_id = if let Some(id) = edges.get(&key) {
                                *id
                            } else {
                                let start_vid =
                                    vertex_id_for(&mut vertices, &mut topo, &edge.0.borrow().start);
                                let end_vid =
                                    vertex_id_for(&mut vertices, &mut topo, &edge.0.borrow().end);
                                let Ok(id) = topo.add_edge(
                                    edge.0.borrow().curve.clone(),
                                    start_vid,
                                    end_vid,
                                ) else {
                                    continue;
                                };
                                edges.insert(key, id);
                                id
                            };
                            let opposed = coedge_def.0.borrow().is_opposed_to_edge;
                            let _ = topo.add_coedge(edge_id, loop_id, !opposed);
                        }
                    }
                }
            }
        }

        if abort {
            // The validation pass failed: the body import never runs, so no
            // code-40 entry follows (§16.1a stages 3 and 4).
            inner
                .outcome_info
                .push(outcome_json("body ID", "unknown", 4));
            inner.outcome_info.extend(entries);
            return None;
        }

        // Phase 2: the body import. Every edge a loop references must run
        // along its curve between its vertex definitions (§16.1a stage 5:
        // vertex X coordinates 0 and 2 with curve endpoints 0 and 1). One
        // code-13 entry per face with an inconsistent edge; the import then
        // fails with code 40. A definition without faces fails the import
        // too (§16.1a stage 2).
        let mut checked: HashMap<usize, bool> = HashMap::new();
        let mut edge_error = false;
        for face_def in &face_defs {
            let mut face_bad = false;
            let loops = face_def.0.borrow().loops.clone();
            for loop_index in 0..loops.count() {
                let Some(loop_def) = loops.item(loop_index) else {
                    continue;
                };
                let coedges = loop_def.0.borrow().coedges.clone();
                for coedge_index in 0..coedges.count() {
                    let Some(coedge_def) = coedges.item(coedge_index) else {
                        continue;
                    };
                    let edge = coedge_def.0.borrow().edge.clone();
                    let key = Rc::as_ptr(&edge.0) as usize;
                    let consistent = *checked
                        .entry(key)
                        .or_insert_with(|| edge_data_is_consistent(&edge));
                    if !consistent {
                        face_bad = true;
                    }
                }
            }
            if face_bad {
                let entity = entity_id_for(face_def.0.borrow().associative_id);
                entries.push(outcome_json("error in face data", &entity, 13));
                edge_error = true;
            }
        }
        if face_defs.is_empty() || edge_error {
            inner
                .outcome_info
                .push(outcome_json("body ID", "unknown", 4));
            entries.push(outcome_json("failed to import body", "unknown", 40));
            inner.outcome_info.extend(entries);
            return None;
        }

        // The extent is sampled from the vertices (curved geometry is not
        // sampled; pinned in `UNCERTAIN.md`).
        let points: Vec<Point3> = topo.parts().vertices.iter().map(|v| v.point).collect();
        let extent = BoundingBox3::from_points(&points).unwrap_or(BoundingBox3::EMPTY);
        Some(BRepBody::from_topology(topo, extent))
    }
}

/// Whether an edge definition's curve runs between its vertex definitions
/// (§16.1a: an edge whose vertices sit at X coordinates 0 and 2 while its
/// curve ends at 0 and 1 is inconsistent). The curve is evaluated at both
/// ends of its parameter range and compared with the vertex positions under
/// the point tolerance (the converter's own tolerance is not settled; the
/// choice is pinned in `UNCERTAIN.md`).
fn edge_data_is_consistent(edge: &BRepEdgeDefinition) -> bool {
    use cw_math::eval::CurveEvaluator;
    let (curve, start, end) = {
        let inner = edge.0.borrow();
        (
            inner.curve.clone(),
            inner.start.0.borrow().position,
            inner.end.0.borrow().position,
        )
    };
    let range = curve.parameter_range();
    let start_point = curve.evaluate(range.start, 0).map(|d| d.point);
    let end_point = curve.evaluate(range.end, 0).map(|d| d.point);
    match (start_point, end_point) {
        (Ok(sp), Ok(ep)) => {
            crate::conventions::points_equal(start, sp) && crate::conventions::points_equal(end, ep)
        }
        _ => false,
    }
}

/// Looks up the topology vertex for a vertex definition, creating it on first
/// use (one topology vertex per vertex definition; the same definition used as
/// start and end of a closed edge maps to one vertex).
fn vertex_id_for(
    vertices: &mut HashMap<usize, VertexId>,
    topo: &mut Topology,
    handle: &BRepVertexDefinition,
) -> VertexId {
    let key = Rc::as_ptr(&handle.0) as usize;
    if let Some(id) = vertices.get(&key) {
        return *id;
    }
    let point = handle.0.borrow().position;
    let id = topo.add_vertex(point);
    vertices.insert(key, id);
    id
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
        Curve3D::Line(Line3D::create(start, end).expect("valid line"))
    }

    /// A square sheet on the XY plane: four vertices, four line edges, one
    /// planar face with one loop of four co-edges.
    fn square_sheet(def: &BRepBodyDefinition) -> BRepBody {
        let v00 = def.create_vertex_definition(Point3::new(0.0, 0.0, 0.0));
        let v10 = def.create_vertex_definition(Point3::new(1.0, 0.0, 0.0));
        let v11 = def.create_vertex_definition(Point3::new(1.0, 1.0, 0.0));
        let v01 = def.create_vertex_definition(Point3::new(0.0, 1.0, 0.0));
        let e00 = def
            .create_edge_definition_by_curve(
                v00.clone(),
                v10.clone(),
                line(v00.position(), v10.position()),
            )
            .expect("valid edge");
        let e10 = def
            .create_edge_definition_by_curve(
                v10.clone(),
                v11.clone(),
                line(v10.position(), v11.position()),
            )
            .expect("valid edge");
        let e11 = def
            .create_edge_definition_by_curve(
                v11.clone(),
                v01.clone(),
                line(v11.position(), v01.position()),
            )
            .expect("valid edge");
        let e01 = def
            .create_edge_definition_by_curve(
                v01.clone(),
                v00.clone(),
                line(v01.position(), v00.position()),
            )
            .expect("valid edge");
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
    fn defaults_are_pinned() {
        let def = BRepBodyDefinition::create();
        assert!(def.do_full_healing());
        assert!(def.set_do_full_healing(false));
        assert!(!def.do_full_healing());

        let v = def.create_vertex_definition(Point3::new(1.0, 2.0, 3.0));
        assert_eq!(v.position(), Point3::new(1.0, 2.0, 3.0));
        assert!(v.set_position(Point3::ORIGIN));
        assert_eq!(v.position(), Point3::ORIGIN);

        let e = def
            .create_edge_definition_by_curve(
                v.clone(),
                v.clone(),
                line(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0)),
            )
            .expect("valid edge");
        assert_eq!(e.associative_id(), -1);
        assert!(e.is_mergeable());
        assert!(
            !e.set_model_space_curve(Curve3D::InfiniteLine(
                InfiniteLine3D::create(Point3::ORIGIN, cw_math::Vector3::new(1.0, 0.0, 0.0))
                    .expect("valid")
            ))
        );
        assert!(matches!(e.model_space_curve(), Curve3D::Line(_)));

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
    fn infinite_line_curve_is_rejected() {
        let def = BRepBodyDefinition::create();
        let v = def.create_vertex_definition(Point3::ORIGIN);
        let infinite = Curve3D::InfiniteLine(
            InfiniteLine3D::create(Point3::ORIGIN, cw_math::Vector3::new(1.0, 0.0, 0.0))
                .expect("valid"),
        );
        let err = def
            .create_edge_definition_by_curve(v.clone(), v.clone(), infinite)
            .expect_err("InfiniteLine is not a valid edge curve");
        assert_eq!(err.code(), crate::error::GenericErrorCode::BadApiCallError);
        assert_eq!(err.message(), "a validation failure for `modelSpaceCurve`");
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
        let edge = def
            .create_edge_definition_by_curve(
                v0,
                v2,
                line(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0)),
            )
            .expect("the mismatched edge is accepted at creation (§7.2)");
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
            Circle3D::create_by_center(
                Point3::new(0.0, 0.0, 0.0),
                cw_math::Vector3::new(0.0, 0.0, 1.0),
                1.0,
            )
            .expect("valid circle"),
        );
        // Same vertex as start and end (§7.2: closed curve rule).
        let edge = def
            .create_edge_definition_by_curve(v.clone(), v.clone(), circle)
            .expect("valid edge");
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
        let _ = w1
            .wire_edge_definitions()
            .add(
                v.clone(),
                v.clone(),
                line(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0)),
            )
            .expect("valid wire edge");
        // The same object: the second handle sees the added wire edge.
        assert_eq!(w2.wire_edge_definitions().count(), 1);
    }

    #[test]
    fn shared_edge_between_two_faces_is_one_topology_edge() {
        // Two faces sharing one edge: the build must produce one topology edge
        // with two co-edges (the box-wall pattern).
        let def = BRepBodyDefinition::create();
        let v0 = def.create_vertex_definition(Point3::new(0.0, 0.0, 0.0));
        let v1 = def.create_vertex_definition(Point3::new(1.0, 0.0, 0.0));
        let shared = def
            .create_edge_definition_by_curve(
                v0.clone(),
                v1.clone(),
                line(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0)),
            )
            .expect("valid edge");
        let lump = def.lump_definitions().add();
        let shell = lump.shell_definitions().add();
        // Two open faces, each with its own loop using the shared edge.
        for _ in 0..2 {
            let face = shell.face_definitions().add(unit_plane(), false);
            let loop_def = face.loop_definitions().add();
            loop_def
                .b_rep_co_edge_definitions()
                .add(shared.clone(), false);
        }
        let body = def.create_body().expect("builds");
        assert_eq!(body.faces().len(), 2);
        assert_eq!(body.edges().len(), 1);
        assert_eq!(body.coedges().len(), 2);
    }
}

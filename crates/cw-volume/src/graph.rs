//! `graph`: the evaluated node graph — `Graph`, `GraphNodes`, `GraphNode`, `GraphNodePin`,
//! `GraphConnector` and the `canEvaluateGraph` recursive input check.
//!
//! A graph holds nodes (instances of the registry node types) and connectors (links between
//! pins). Each model has two graphs: the primary graph (eight channel nodes: output node
//! types 0–5 plus the surface-pattern suppression and cell-mapping channels) and the cell
//! graph (three: types 6–7 plus the surface-pattern cell shape). The channel nodes are
//! instances of the hidden channel node types (scalar, vector or colour by the channel's value
//! type); they have no `name` property, so their name is empty and cannot be set, and they
//! have no properties. They are listed with the other nodes and can be deleted like them.
//!
//! The primary graph derives the model type from its density channels; the level-set terms a
//! model evaluates are stored and follow that type after each successful edit (see
//! [`Graph::derived_model_type`]).
//!
//! Edit flow: every mutating method checks the shared edit preconditions (code 3) and the
//! argument checks, then runs an undoable request (modelled in `requests`).
//! A new connector is refused when a source or destination node is missing (outcome 6), on a
//! self-join or a closed cycle (24), a pin index out of range (9), differing value types (10),
//! an already connected destination input (11) or an already present connector (8); outcomes
//! 6/9/10/11/8 are reported as code 3 carrying the request's status text.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU64, Ordering};

use crate::error::VolumeError;
use crate::eval::{self, FalloffShape, SmoothKind};
use crate::formula;
use crate::properties::{GeometrySlot, NodeProperties, NodePropertyInstance, NodePropertyValue};
use crate::refstore::{GeometryNeed, ReferenceEnv};
use crate::registry::NodeRegistry;
use crate::requests::{GraphRequest, RequestLog};
use crate::timeline::EditContext;
use crate::types::{
    GraphOutputNodeTypes, GraphTypes, NodePinTypes, PinKind, PinValueType, Vector3D,
    VolFieldModelType,
};

/// The stable identity of a node within its graph.
pub type NodeId = u64;

/// The identity of a volumetric model. Every node and pin carries the identity of the model
/// it was created in, so an object of another model is told apart from one of this model
/// even when the node ids coincide.
pub type ModelId = u64;

/// The source of fresh model identities.
static NEXT_MODEL_ID: AtomicU64 = AtomicU64::new(1);

/// A model identity not used by any other model.
pub(crate) fn fresh_model_id() -> ModelId {
    NEXT_MODEL_ID.fetch_add(1, Ordering::Relaxed)
}

/// A pin handle: the model and graph type it belongs to, the owning node, its direction and
/// its zero-based index within that direction. This is what the API passes between
/// `connect`/`disconnect` and what [`GraphConnector`] stores.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct PinRef {
    /// The model the pin was created in.
    pub model: ModelId,
    /// The graph type of the owning graph.
    pub graph: GraphTypes,
    /// The owning node.
    pub node: NodeId,
    /// Whether the pin is an input pin.
    pub is_input: bool,
    /// Zero-based index within the pin's direction.
    pub index: usize,
}

/// A read-only connection between two pins (`GraphConnector`): the source pin is an output
/// pin, the target pin an input pin.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GraphConnector {
    /// The source (output) pin.
    pub source: PinRef,
    /// The target (input) pin.
    pub target: PinRef,
}

/// A pin of a graph node (`GraphNodePin`).
#[derive(Clone, Debug)]
pub struct GraphNodePin {
    model: ModelId,
    node: NodeId,
    name: &'static str,
    value_type: PinValueType,
    kind: PinKind,
    default: f64,
    is_input: bool,
    index: usize,
}

impl GraphNodePin {
    /// Builds a pin from its registry declaration (used at node creation).
    fn from_decl(
        model: ModelId,
        node: NodeId,
        decl: &crate::registry::PinDecl,
        is_input: bool,
        index: usize,
    ) -> Self {
        Self {
            model,
            node,
            name: decl.name,
            value_type: decl.value_type,
            kind: decl.kind,
            default: decl.default,
            is_input,
            index,
        }
    }

    /// `name`: the pin name (identifies the pin's role).
    #[must_use]
    pub fn name(&self) -> &'static str {
        self.name
    }

    /// `pinType`: the registry value type mapped to the API pin type.
    #[must_use]
    pub fn pin_type(&self) -> NodePinTypes {
        self.value_type.node_pin_type()
    }

    /// The registry value type behind [`Self::pin_type`].
    #[must_use]
    pub fn value_type(&self) -> PinValueType {
        self.value_type
    }

    /// The registry input kind (output pins carry [`PinKind::Output`]).
    #[must_use]
    pub fn kind(&self) -> PinKind {
        self.kind
    }

    /// The value an unconnected optional input reads (0 unless the registry declares one).
    #[must_use]
    pub fn default_value(&self) -> f64 {
        self.default
    }

    /// `isInput`.
    #[must_use]
    pub fn is_input(&self) -> bool {
        self.is_input
    }

    /// `index`: zero-based within the pin's direction.
    #[must_use]
    pub fn index(&self) -> usize {
        self.index
    }

    /// `isOptional`: may be true only on an input pin; every output pin reports false.
    #[must_use]
    pub fn is_optional(&self) -> bool {
        self.is_input && self.kind.is_optional()
    }

    /// The owning node's id.
    #[must_use]
    pub fn node_id(&self) -> NodeId {
        self.node
    }

    /// This pin's handle within its graph.
    #[must_use]
    pub fn pin_ref(&self, graph: GraphTypes) -> PinRef {
        PinRef {
            model: self.model,
            graph,
            node: self.node,
            is_input: self.is_input,
            index: self.index,
        }
    }
}

/// A node of the graph (`GraphNode`).
#[derive(Clone, Debug)]
pub struct GraphNode {
    model: ModelId,
    alive: Arc<AtomicBool>,
    id: NodeId,
    node_type: String,
    uuid: [u8; 16],
    inputs: Vec<GraphNodePin>,
    outputs: Vec<GraphNodePin>,
    properties: NodeProperties,
    channel: Option<Channel>,
    node_uuid: u128,
    graph_type: GraphTypes,
}

impl GraphNode {
    /// Builds a node from its registry description (or a channel description for the
    /// built-in output nodes) of the graph type given.
    fn new(
        model: ModelId,
        id: NodeId,
        name: &str,
        desc: &crate::registry::NodeDescription,
        channel: Option<Channel>,
        graph_type: GraphTypes,
    ) -> Self {
        let inputs = desc
            .inputs
            .iter()
            .enumerate()
            .map(|(i, d)| GraphNodePin::from_decl(model, id, d, true, i))
            .collect();
        let outputs = desc
            .outputs
            .iter()
            .enumerate()
            .map(|(i, d)| GraphNodePin::from_decl(model, id, d, false, i))
            .collect();
        // The declared properties plus the hidden `name` property every node but the channel
        // nodes carries, listed in ascending byte order of the property names.
        let mut items: Vec<NodePropertyInstance> = desc
            .properties
            .iter()
            .map(|decl| NodePropertyInstance {
                name: decl.name.to_owned(),
                description: String::new(),
                value: decl.default_value(),
            })
            .collect();
        if !is_channel_type(desc.name) {
            items.push(NodePropertyInstance {
                name: "name".to_owned(),
                description: String::new(),
                value: NodePropertyValue::Str(name.to_owned()),
            });
        }
        items.sort_by(|a, b| a.name.as_bytes().cmp(b.name.as_bytes()));
        let mut properties = NodeProperties::new();
        for item in items {
            properties.push(item);
        }
        Self {
            model,
            alive: Arc::new(AtomicBool::new(true)),
            id,
            node_type: desc.name.to_owned(),
            uuid: desc.uuid,
            inputs,
            outputs,
            properties,
            channel,
            node_uuid: random_node_uuid(),
            graph_type,
        }
    }

    /// The graph type the node belongs to: the node ids restart at 1 in each graph, so the
    /// sampler needs this to map a node argument back to its graph.
    #[must_use]
    pub fn graph_type(&self) -> GraphTypes {
        self.graph_type
    }

    /// The node's stable id.
    #[must_use]
    pub fn id(&self) -> NodeId {
        self.id
    }

    /// The model the node was created in.
    #[must_use]
    pub fn model_id(&self) -> ModelId {
        self.model
    }

    /// Whether the node still exists in its graph: false once the node is deleted or its
    /// model deleted. A copy of a node object shares this state.
    #[must_use]
    pub fn is_alive(&self) -> bool {
        self.alive.load(Ordering::Relaxed)
    }

    /// Marks the node as no longer existing.
    fn kill(&self) {
        self.alive.store(false, Ordering::Relaxed);
    }

    /// `name` (get): the node's hidden `name` property; empty for a channel node, which has
    /// none.
    #[must_use]
    pub fn name(&self) -> &str {
        match self.properties.item_by_name("name").map(|p| &p.value) {
            Some(NodePropertyValue::Str(name)) => name,
            _ => "",
        }
    }

    /// `name` (set): writes the node's `name` property with no duplicate-name check, no
    /// edit-precondition check and no undoable request. Names are not required to be unique,
    /// so after a rename two nodes can share a name; `GraphNodes.add` then refuses that name
    /// and `itemByName` returns the first in node order. A channel node has no `name`
    /// property: the setter returns false (with no error code) and changes nothing.
    pub fn set_name(&mut self, name: &str) -> bool {
        match self.properties.value_mut("name") {
            Some(NodePropertyValue::Str(stored)) => {
                name.clone_into(stored);
                true
            }
            _ => false,
        }
    }

    /// `nodeType`: the type id the node was created with.
    #[must_use]
    pub fn node_type(&self) -> &str {
        &self.node_type
    }

    /// The node's fixed type UUID (not exposed by the API; documents store it).
    #[must_use]
    pub fn uuid(&self) -> [u8; 16] {
        self.uuid
    }

    /// `description`: the node type's fixed description text, empty for every type but
    /// `FalloffMapping`, `SineWaveVectorScalar` and `ShellSDF`.
    #[must_use]
    pub fn description(&self) -> &'static str {
        NodeRegistry::standard()
            .get(&self.node_type)
            .map_or("", |d| d.description)
    }

    /// `inputPins`, in registry order.
    #[must_use]
    pub fn input_pins(&self) -> &[GraphNodePin] {
        &self.inputs
    }

    /// `outputPins`, in registry order.
    #[must_use]
    pub fn output_pins(&self) -> &[GraphNodePin] {
        &self.outputs
    }

    /// `properties` (`GraphNodeProperties`).
    #[must_use]
    pub fn properties(&self) -> &NodeProperties {
        &self.properties
    }

    /// `properties` mutable, for the gated property setters.
    pub fn properties_mut(&mut self) -> &mut NodeProperties {
        &mut self.properties
    }

    /// Whether this node is one of the graph's built-in channel nodes (the surface-pattern
    /// channels included).
    #[must_use]
    pub fn is_output_node(&self) -> bool {
        self.channel.is_some()
    }

    /// The `outputNode` type of this node, if it is a built-in channel node an ordinal
    /// reaches (none for the surface-pattern channels).
    #[must_use]
    pub fn output_type(&self) -> Option<GraphOutputNodeTypes> {
        self.channel.and_then(Channel::output_type)
    }

    /// The stored value of a property, by name.
    fn prop(&self, name: &str) -> Option<&NodePropertyValue> {
        self.properties.item_by_name(name).map(|p| &p.value)
    }

    /// `hasValidProperties`: whether the node's own properties are usable; a node whose
    /// properties are not usable fails the input walk with outcome 22. The rules per type:
    ///
    /// - `SineWaveVectorScalar`: a wavelength of 0 or a direction of zero squared length.
    /// - `SmoothMinimum`: a tolerance below 0 or NaN, or a `type` other than the six kinds.
    /// - `FalloffMapping`: a `shape` other than the fourteen shape names.
    /// - the `Function*` nodes: any formula that does not compile.
    /// - `TransformCoords`: a NaN entry in the final (possibly inverted) matrix.
    /// - the control-point map nodes: fewer than two control points.
    /// - `ReferencedGeometrySDF`: geometry that is unset, does not resolve or has no distance
    ///   field (a custom SDF id with no entry in the reference store included).
    /// - `ReferencedCurveLength`, `ReferencedCurveUVW`: `curve` not resolving to a curve;
    ///   `ReferencedSurfaceUVW` / `ReferencedBoundedSurfaceUVW`: `surface` not resolving to a
    ///   (bounded) surface; `ReferencedAxialDistance`: `geometry` not resolving to geometry
    ///   with an axis, or an `axis` other than 0, 1 and 2.
    /// - the texture nodes: a `texture` that is unset or does not resolve.
    ///
    /// Every other node type is always usable.
    #[must_use]
    pub fn has_valid_properties(&self, env: &ReferenceEnv<'_>) -> bool {
        let scalar = |name: &str| match self.prop(name) {
            Some(NodePropertyValue::Scalar(v)) => Some(*v),
            _ => None,
        };
        let vector = |name: &str| match self.prop(name) {
            Some(NodePropertyValue::Vector(v)) => Some(*v),
            _ => None,
        };
        let string = |name: &str| match self.prop(name) {
            Some(NodePropertyValue::Str(v)) => Some(v.as_str()),
            _ => None,
        };
        let compiles = |names: &[&str]| {
            names
                .iter()
                .all(|n| string(n).is_some_and(formula::compiles))
        };
        let geometry = |name: &str, need: GeometryNeed| match self.prop(name) {
            Some(NodePropertyValue::Geometry(g)) => match g.slot() {
                GeometrySlot::Empty => false,
                GeometrySlot::CustomCallback { id } => {
                    need == GeometryNeed::DistanceField && env.store.contains(id)
                }
                GeometrySlot::Beam(_) => need == GeometryNeed::DistanceField,
                GeometrySlot::GeometryGroup { paths } => {
                    env.geometry.is_some_and(|r| r.resolves(paths, need))
                }
            },
            _ => false,
        };
        match self.node_type.as_str() {
            "SineWaveVectorScalar" => {
                let wavelength = scalar("wavelength").unwrap_or(1.0);
                let d = vector("direction").unwrap_or(Vector3D::X);
                wavelength != 0.0 && d.x * d.x + d.y * d.y + d.z * d.z != 0.0
            }
            "SmoothMinimum" => {
                let tolerance = scalar("tolerance").unwrap_or(0.1);
                tolerance >= 0.0 && string("type").and_then(SmoothKind::from_name).is_some()
            }
            "FalloffMapping" => string("shape").and_then(FalloffShape::from_name).is_some(),
            "FunctionScalarToScalar" | "FunctionBinaryScalar" | "FunctionVectorToScalar" => {
                compiles(&["function"])
            }
            "FunctionVectorToVector" | "FunctionBinaryVectorScalar" => compiles(&["x", "y", "z"]),
            "FunctionVectorToColor" => compiles(&["r", "g", "b", "a"]),
            "TransformCoords" => {
                let inverse = matches!(self.prop("inverse"), Some(NodePropertyValue::Bool(true)));
                let m = eval::transform_coords_matrix(
                    vector("translation").unwrap_or(Vector3D::ZERO),
                    vector("rotation").unwrap_or(Vector3D::ZERO),
                    vector("scaling").unwrap_or(Vector3D::new(1.0, 1.0, 1.0)),
                    inverse,
                );
                !eval::matrix_has_nan(&m)
            }
            "ControlPointMapScalarToScalar" => matches!(
                self.prop("control point map"),
                Some(NodePropertyValue::ScalarMap(m)) if m.count() >= 2
            ),
            "ControlPointMapScalarToColor" => matches!(
                self.prop("control point map"),
                Some(NodePropertyValue::ColorMap(m)) if m.count() >= 2
            ),
            "ReferencedGeometrySDF" => geometry("geometry", GeometryNeed::DistanceField),
            "ReferencedCurveLength" | "ReferencedCurveUVW" => {
                geometry("curve", GeometryNeed::Curve)
            }
            "ReferencedSurfaceUVW" => geometry("surface", GeometryNeed::Surface),
            "ReferencedBoundedSurfaceUVW" => geometry("surface", GeometryNeed::BoundedSurface),
            "ReferencedAxialDistance" => {
                let axis_ok = matches!(self.prop("axis"), Some(NodePropertyValue::Int(0..=2)));
                axis_ok && geometry("geometry", GeometryNeed::Axis)
            }
            "Texture2dScalar" | "Texture2dVector" | "Texture2dColor" | "Texture3dScalar"
            | "Texture3dVector" | "Texture3dColor" => match self.prop("texture") {
                Some(NodePropertyValue::Reference(Some(id))) => {
                    env.geometry.is_some_and(|r| r.texture_resolves(id))
                }
                _ => false,
            },
            _ => true,
        }
    }
}

/// The channel a built-in channel node carries. Besides the eight channels reachable through
/// `outputNode`, the primary graph carries a surface-pattern suppression channel and a
/// surface-pattern cell-mapping channel and the cell graph a surface-pattern cell-shape
/// channel; no ordinal reaches those three.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Channel {
    /// One of the channels `outputNode` reaches.
    Output(GraphOutputNodeTypes),
    /// The surface-pattern suppression channel (scalar, primary graph).
    SurfacePatternSuppression,
    /// The surface-pattern cell-mapping channel (vector, primary graph).
    SurfacePatternCellMapping,
    /// The surface-pattern cell-shape channel (scalar, cell graph).
    SurfacePatternCellShape,
}

impl Channel {
    /// The channels of a graph, in creation order.
    fn of_graph(graph_type: GraphTypes) -> &'static [Channel] {
        use GraphOutputNodeTypes as O;
        match graph_type {
            GraphTypes::Primary => &[
                Channel::Output(O::BoundarySdf),
                Channel::Output(O::Color),
                Channel::Output(O::LatticeDensity),
                Channel::Output(O::LatticeCoordinates),
                Channel::Output(O::TextureDensity),
                Channel::Output(O::TextureCoordinates),
                Channel::SurfacePatternSuppression,
                Channel::SurfacePatternCellMapping,
            ],
            GraphTypes::Cell => &[
                Channel::Output(O::CellLatticeShape),
                Channel::Output(O::CellTextureShape),
                Channel::SurfacePatternCellShape,
            ],
        }
    }

    /// The hidden channel node type the channel node is an instance of: density, shape,
    /// suppression and SDF channels are scalar, colour is colour, mapping channels are vector.
    fn node_type(self) -> &'static str {
        let value_type = match self {
            Channel::Output(o) => o.value_type(),
            Channel::SurfacePatternSuppression | Channel::SurfacePatternCellShape => {
                PinValueType::Scalar
            }
            Channel::SurfacePatternCellMapping => PinValueType::Vector,
        };
        match value_type {
            PinValueType::Scalar => "ScalarChannel",
            PinValueType::Vector => "VectorChannel",
            PinValueType::Color => "ColorChannel",
        }
    }

    /// The `outputNode` type of the channel, if an ordinal reaches it.
    fn output_type(self) -> Option<GraphOutputNodeTypes> {
        match self {
            Channel::Output(o) => Some(o),
            _ => None,
        }
    }
}

/// The level-set terms a model evaluates and the model type its primary graph currently
/// derives, shared by the two graphs of one model. The terms are stored: after each successful
/// `deleteMe`, `connect` and `disconnect` in either graph they follow the derived type (type 1
/// lattice only, type 2 texture only, type 3 both) and type 0 leaves them unchanged.
#[derive(Debug, Default)]
pub(crate) struct LevelSetTerms {
    lattice: AtomicBool,
    texture: AtomicBool,
    primary_type: AtomicU8,
}

impl LevelSetTerms {
    /// Terms set directly (by the model feature's compute, or a test model).
    pub(crate) fn set(&self, lattice: bool, texture: bool) {
        self.lattice.store(lattice, Ordering::Relaxed);
        self.texture.store(texture, Ordering::Relaxed);
    }

    /// The (lattice, texture) terms.
    pub(crate) fn get(&self) -> (bool, bool) {
        (
            self.lattice.load(Ordering::Relaxed),
            self.texture.load(Ordering::Relaxed),
        )
    }

    /// The terms follow the primary graph's derived type unless it is type 0.
    fn sync(&self) {
        match self.primary_type.load(Ordering::Relaxed) {
            1 => self.set(true, false),
            2 => self.set(false, true),
            3 => self.set(true, true),
            _ => {}
        }
    }
}

/// A fresh random node UUID. Nodes are kept in UUID order, so the order `GraphNodes` lists
/// them in is unpredictable and differs per model.
fn random_node_uuid() -> u128 {
    use std::hash::{BuildHasher, Hasher};
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let state = std::collections::hash_map::RandomState::new();
    let mut words = [0u64; 2];
    for word in &mut words {
        let mut hasher = state.build_hasher();
        hasher.write_u64(COUNTER.fetch_add(1, Ordering::Relaxed));
        *word = hasher.finish();
    }
    (u128::from(words[0]) << 64) | u128::from(words[1])
}

/// An evaluated node graph (`Graph`): the primary or cell graph of a volumetric model.
#[derive(Clone, Debug)]
pub struct Graph {
    model: ModelId,
    graph_type: GraphTypes,
    nodes: Vec<GraphNode>,
    connectors: Vec<GraphConnector>,
    next_id: NodeId,
    log: RequestLog,
    terms: Arc<LevelSetTerms>,
}

impl Graph {
    /// Builds a graph with its built-in channel nodes: the primary graph has eight (the six
    /// `outputNode` ordinals 0–5 reach plus the two surface-pattern channels), the cell graph
    /// three (lattice and texture cell shape plus the surface-pattern cell shape). Channel
    /// nodes can be deleted like any other node.
    #[cfg(test)]
    pub(crate) fn new(graph_type: GraphTypes) -> Self {
        Self::for_model(fresh_model_id(), graph_type, Arc::default())
    }

    /// Builds one of the graphs of the model `model`, sharing the model's level-set terms.
    pub(crate) fn for_model(
        model: ModelId,
        graph_type: GraphTypes,
        terms: Arc<LevelSetTerms>,
    ) -> Self {
        let mut graph = Self {
            model,
            graph_type,
            nodes: Vec::new(),
            connectors: Vec::new(),
            next_id: 1,
            log: RequestLog::new(),
            terms,
        };
        let registry = NodeRegistry::standard();
        for &channel in Channel::of_graph(graph_type) {
            let desc = registry
                .get(channel.node_type())
                .expect("the channel node types are in the registry");
            let node = GraphNode::new(model, graph.next_id, "", desc, Some(channel), graph_type);
            graph.next_id += 1;
            graph.insert_node(node);
        }
        graph.publish_type();
        graph
    }

    /// Inserts a node at its place in UUID order.
    fn insert_node(&mut self, node: GraphNode) {
        let pos = self.nodes.partition_point(|n| n.node_uuid < node.node_uuid);
        self.nodes.insert(pos, node);
    }

    /// The model type the primary graph derives: whether the lattice density channel node
    /// and the texture density channel node exist with an incoming connector (type 1 lattice
    /// only, 2 texture only, 3 both, 0 neither). A cell graph derives type 0.
    #[must_use]
    pub fn derived_model_type(&self) -> VolFieldModelType {
        let fed = |output: GraphOutputNodeTypes| {
            self.output_node(output)
                .is_some_and(|n| self.connectors.iter().any(|c| c.target.node == n.id))
        };
        match (
            fed(GraphOutputNodeTypes::LatticeDensity),
            fed(GraphOutputNodeTypes::TextureDensity),
        ) {
            (true, false) => VolFieldModelType::Lattice,
            (false, true) => VolFieldModelType::Textured,
            (true, true) => VolFieldModelType::TexturedLattice,
            (false, false) => VolFieldModelType::Empty,
        }
    }

    /// Records the primary graph's derived type in the shared terms.
    fn publish_type(&self) {
        if self.graph_type == GraphTypes::Primary {
            self.terms
                .primary_type
                .store(self.derived_model_type() as u8, Ordering::Relaxed);
        }
    }

    /// After a successful `deleteMe`, `connect` or `disconnect`: the derived type is
    /// published and the level-set terms follow it.
    fn after_edit(&self) {
        self.publish_type();
        self.terms.sync();
    }

    /// `graphType`.
    #[must_use]
    pub fn graph_type(&self) -> GraphTypes {
        self.graph_type
    }

    /// The model the graph belongs to.
    #[must_use]
    pub fn model_id(&self) -> ModelId {
        self.model
    }

    /// Marks every node of the graph as no longer existing (the model was deleted).
    pub(crate) fn kill_all(&self) {
        for node in &self.nodes {
            node.kill();
        }
    }

    /// A handle to one of this graph's pins.
    pub(crate) fn pin_handle(&self, node: NodeId, is_input: bool, index: usize) -> PinRef {
        PinRef {
            model: self.model,
            graph: self.graph_type,
            node,
            is_input,
            index,
        }
    }

    /// `GraphNodes.count` (built-in output nodes included).
    #[must_use]
    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// `GraphNodes.item(index)`: indexes are unordered and unstable — any graph change may
    /// re-index. Nodes are listed in the order of their random node UUIDs, so channel and
    /// added nodes interleave unpredictably and the order differs per model.
    #[must_use]
    pub fn node_at(&self, index: usize) -> Option<&GraphNode> {
        self.nodes.get(index)
    }

    /// `GraphNodes.asArray()`: every node, output nodes included.
    #[must_use]
    pub fn nodes(&self) -> &[GraphNode] {
        &self.nodes
    }

    /// The node with the given stable id.
    #[must_use]
    pub fn node_by_id(&self, id: NodeId) -> Option<&GraphNode> {
        self.nodes.iter().find(|n| n.id == id)
    }

    /// The node with the given stable id (mutable).
    pub fn node_by_id_mut(&mut self, id: NodeId) -> Option<&mut GraphNode> {
        self.nodes.iter_mut().find(|n| n.id == id)
    }

    /// `GraphNodes.itemByName(name)`: null if not found. When two nodes share a name after
    /// a rename, the first in node order is returned.
    #[must_use]
    pub fn node_by_name(&self, name: &str) -> Option<&GraphNode> {
        self.nodes.iter().find(|n| n.name() == name)
    }

    /// The built-in channel node of an output type, or null if this graph does not have it
    /// (it belongs to the other graph, or it was deleted).
    #[must_use]
    pub fn output_node(&self, output_type: GraphOutputNodeTypes) -> Option<&GraphNode> {
        self.nodes
            .iter()
            .find(|n| n.channel == Some(Channel::Output(output_type)))
    }

    /// `outputNode(ordinal)`: the primary graph maps 0–5 to its six channels; the cell graph
    /// maps 1 and 6 to the lattice cell shape and 4 and 7 to the texture cell shape. Any other
    /// ordinal gives null with no error; an ordinal whose channel node was deleted fails with
    /// code 2.
    pub fn output_node_by_ordinal(&self, ordinal: i64) -> Result<Option<&GraphNode>, VolumeError> {
        let output_type = match (self.graph_type, ordinal) {
            (GraphTypes::Primary, 0..=5) => {
                GraphOutputNodeTypes::from_u8(ordinal as u8).expect("ordinals 0-5 are output types")
            }
            (GraphTypes::Cell, 1 | 6) => GraphOutputNodeTypes::CellLatticeShape,
            (GraphTypes::Cell, 4 | 7) => GraphOutputNodeTypes::CellTextureShape,
            _ => return Ok(None),
        };
        self.output_node(output_type)
            .map(Some)
            .ok_or(VolumeError::Internal("the channel node no longer exists"))
    }

    /// `allPossibleNodeTypes`: the type ids offered for `GraphNodes.add`, in name-table order
    /// minus the nine hidden ids (see [`NodeRegistry::all_possible_node_types`]). The same
    /// list for the primary and cell graphs.
    #[must_use]
    pub fn all_possible_node_types(&self) -> Vec<&'static str> {
        NodeRegistry::standard().all_possible_node_types()
    }

    /// `connectors`: one per connection, in no particular order (insertion order locally).
    #[must_use]
    pub fn connectors(&self) -> &[GraphConnector] {
        &self.connectors
    }

    /// `GraphNodePin.connectors`: the input pin's upstream link (an array of length 0 or
    /// one) or the output pin's downstream links (possibly empty). Output order is
    /// insertion order in this crate.
    #[must_use]
    pub fn pin_connectors(&self, pin: PinRef) -> Vec<GraphConnector> {
        self.connectors
            .iter()
            .filter(|c| {
                if pin.is_input {
                    c.target == pin
                } else {
                    c.source == pin
                }
            })
            .copied()
            .collect()
    }

    /// The request log: the graph edit requests this graph has run, in order.
    #[cfg(test)]
    pub(crate) fn request_log(&self) -> &RequestLog {
        &self.log
    }

    /// Resolves a pin handle to its pin: `None` when the handle names a node or index that
    /// does not exist (the pin is not a pin of this implementation). The graph field is
    /// not checked here — a handle of another graph type still resolves here and is
    /// refused later by the different-graphs check.
    fn resolve_pin(&self, pin: PinRef) -> Option<&GraphNodePin> {
        let node = self.node_by_id(pin.node)?;
        let pins = if pin.is_input {
            &node.inputs
        } else {
            &node.outputs
        };
        pins.get(pin.index)
    }

    /// `GraphNodes.add(name, nodeType)`. Each failure gives the null result: a null name or
    /// null type (code 3); failed edit preconditions (code 3); an existing node with the same
    /// name in this graph (exact comparison, code 3); an unknown type (code 3). The nine
    /// hidden ids are accepted;
    /// the returned node is a snapshot — mutate the graph and re-fetch by id.
    pub fn add_node(
        &mut self,
        name: Option<&str>,
        node_type: Option<&str>,
        ctx: &EditContext,
    ) -> Result<GraphNode, VolumeError> {
        let Some(name) = name else {
            return Err(VolumeError::InvalidParameter("name"));
        };
        let Some(node_type) = node_type else {
            return Err(VolumeError::InvalidParameter("nodeType"));
        };
        ctx.check()?;
        if self.node_by_name(name).is_some() {
            return Err(VolumeError::DuplicateNodeName(name.to_owned()));
        }
        // Duplicate names and unknown types are refused (code 3).
        self.log.push(GraphRequest::AddNode {
            name: name.to_owned(),
            node_type: node_type.to_owned(),
        });
        if self.node_by_name(name).is_some() {
            return Err(VolumeError::DuplicateNodeName(name.to_owned()));
        }
        let registry = NodeRegistry::standard();
        let desc = registry
            .get(node_type)
            .ok_or_else(|| VolumeError::UnknownNodeType(node_type.to_owned()))?;
        let node = GraphNode::new(self.model, self.next_id, name, desc, None, self.graph_type);
        self.next_id += 1;
        self.insert_node(node.clone());
        Ok(node)
    }

    /// `GraphNode.deleteMe()`: removes the node **and all its connections**; every
    /// property object of the node becomes invalid. Channel (output) nodes are deleted like
    /// any other node. Check order: the edit preconditions (code 3), then a node that no
    /// longer exists in the graph (code 2); then an undoable delete request runs.
    pub fn delete_node(&mut self, id: NodeId, ctx: &EditContext) -> Result<(), VolumeError> {
        ctx.check()?;
        if self.node_by_id(id).is_none() {
            return Err(VolumeError::StaleNode);
        }
        self.log.push(GraphRequest::DeleteNode { node: id });
        self.remove_node_internal(id);
        self.after_edit();
        Ok(())
    }

    /// Removes a node and every connector attached to it, as part of a model update (no
    /// edit preconditions, no request). True when the node existed.
    pub(crate) fn remove_node_internal(&mut self, id: NodeId) -> bool {
        let Some(pos) = self.nodes.iter().position(|n| n.id == id) else {
            return false;
        };
        self.connectors
            .retain(|c| c.source.node != id && c.target.node != id);
        self.nodes.remove(pos).kill();
        self.publish_type();
        true
    }

    /// Adds a node as part of a model update (no edit preconditions, no request, no name
    /// check). `None` for a type the registry does not have.
    pub(crate) fn add_node_internal(&mut self, name: &str, node_type: &str) -> Option<NodeId> {
        let registry = NodeRegistry::standard();
        let desc = registry.get(node_type)?;
        let id = self.next_id;
        let node = GraphNode::new(self.model, id, name, desc, None, self.graph_type);
        self.next_id += 1;
        self.insert_node(node);
        Some(id)
    }

    /// Connects output 0 of `source` to input 0 of `target` as part of a model update,
    /// replacing the input's existing connector.
    pub(crate) fn connect_internal(&mut self, source: NodeId, target: NodeId) {
        let source = self.pin_handle(source, false, 0);
        let target = self.pin_handle(target, true, 0);
        self.connectors.retain(|c| c.target != target);
        self.connectors.push(GraphConnector { source, target });
        self.publish_type();
    }

    /// Removes, as part of a model update, every node upstream of the given channel node
    /// (the channel node itself stays). Nothing happens when the channel node is missing.
    pub(crate) fn clear_upstream(&mut self, output_type: GraphOutputNodeTypes) {
        let Some(start) = self.output_node(output_type).map(|n| n.id) else {
            return;
        };
        let mut upstream = Vec::new();
        let mut stack = vec![start];
        while let Some(current) = stack.pop() {
            for c in &self.connectors {
                if c.target.node == current && !upstream.contains(&c.source.node) {
                    upstream.push(c.source.node);
                    stack.push(c.source.node);
                }
            }
        }
        for id in upstream {
            self.remove_node_internal(id);
        }
    }

    /// The checks `connect` and `disconnect` share, in order after the edit preconditions:
    /// both pins of the same direction (code 3); pins of another model than this graph's, or
    /// of another graph type (code 3); the output-side node, then the input-side node, no
    /// longer in the graph (code 2). Returns the (source, target) pair.
    fn connector_pins(&self, a: PinRef, b: PinRef) -> Result<(PinRef, PinRef), VolumeError> {
        if a.is_input == b.is_input {
            return Err(VolumeError::SamePinDirection);
        }
        if a.model != self.model
            || b.model != self.model
            || a.graph != self.graph_type
            || b.graph != self.graph_type
        {
            return Err(VolumeError::DifferentGraphs);
        }
        let (source, target) = if a.is_input { (b, a) } else { (a, b) };
        for pin in [source, target] {
            if self.node_by_id(pin.node).is_none() {
                return Err(VolumeError::StaleNode);
            }
        }
        Ok((source, target))
    }

    /// `GraphNodePin.connect(otherPin)`: the edit preconditions (code 3), the shared pin
    /// checks of `connector_pins`, then an undoable connect request; a connector it
    /// refuses (see `check_new_connector`) is code 3. A connection to an input pin
    /// that is already connected replaces its existing connector; if the new connector is
    /// refused, the earlier connector stays.
    pub fn connect(&mut self, a: PinRef, b: PinRef, ctx: &EditContext) -> Result<(), VolumeError> {
        ctx.check()?;
        let (source, target) = self.connector_pins(a, b)?;
        self.log.push(GraphRequest::Connect { source, target });
        // The request replaces the input pin's existing connector.
        let removed = match self.connectors.iter().position(|c| c.target == target) {
            Some(pos) => Some(self.connectors.remove(pos)),
            None => None,
        };
        if let Err(err) = self.check_new_connector(source, target) {
            if let Some(connector) = removed {
                self.connectors.push(connector);
            }
            return Err(err);
        }
        self.connectors.push(GraphConnector { source, target });
        self.after_edit();
        Ok(())
    }

    /// `GraphNodePin.disconnect(otherPin)`: the same checks as [`Self::connect`]; then an
    /// undoable disconnect request; it succeeds only if a connector currently joins the two
    /// pins (either argument order), otherwise code 3.
    pub fn disconnect(
        &mut self,
        a: PinRef,
        b: PinRef,
        ctx: &EditContext,
    ) -> Result<(), VolumeError> {
        ctx.check()?;
        let (source, target) = self.connector_pins(a, b)?;
        self.log.push(GraphRequest::Disconnect { source, target });
        match self
            .connectors
            .iter()
            .position(|c| c.source == source && c.target == target)
        {
            Some(pos) => {
                self.connectors.remove(pos);
                self.after_edit();
                Ok(())
            }
            None => Err(VolumeError::NoConnector),
        }
    }

    /// The connector rejection conditions: missing source or destination node → outcome 6;
    /// self-join or closed cycle → outcome 24; pin index out of range → outcome 9; value types
    /// differ — there is no implicit conversion → outcome 10; destination input already
    /// connected → outcome 11; connector already present → outcome 8.
    fn check_new_connector(&self, source: PinRef, target: PinRef) -> Result<(), VolumeError> {
        // Outcome 6: both nodes present.
        if self.node_by_id(source.node).is_none() || self.node_by_id(target.node).is_none() {
            return Err(VolumeError::NodeNotPresent);
        }
        // Outcome 24: no self-join, and no cycle — a path target ⇝ source already running
        // means the new source → target edge closes a cycle.
        if source.node == target.node || self.upstream_reaches(source.node, target.node) {
            return Err(VolumeError::CycleBlocked);
        }
        // Outcome 9: both pin indexes in range.
        let (Some(src_pin), Some(dst_pin)) = (self.resolve_pin(source), self.resolve_pin(target))
        else {
            return Err(VolumeError::PinIndexOutOfRange);
        };
        // Outcome 10: the same value type (no implicit scalar/vector/colour conversion).
        if src_pin.value_type != dst_pin.value_type {
            return Err(VolumeError::PinTypeMismatch);
        }
        // Outcome 11: the destination input has no connector yet (`connect` replaces an
        // existing connector first, so this does not occur through the API).
        if self.connectors.iter().any(|c| c.target == target) {
            return Err(VolumeError::TargetAlreadyConnected);
        }
        // Outcome 8: the connector is not already present.
        if self
            .connectors
            .iter()
            .any(|c| c.source == source && c.target == target)
        {
            return Err(VolumeError::DuplicateConnector);
        }
        Ok(())
    }

    /// Whether `start` is reachable from `node` walking upstream (backwards along
    /// connectors), i.e. whether a path `node ⇝ start` already exists.
    fn upstream_reaches(&self, node: NodeId, start: NodeId) -> bool {
        let mut visited = vec![node];
        let mut stack = vec![node];
        while let Some(current) = stack.pop() {
            for connector in &self.connectors {
                if connector.target.node != current {
                    continue;
                }
                if connector.source.node == start {
                    return true;
                }
                if !visited.contains(&connector.source.node) {
                    visited.push(connector.source.node);
                    stack.push(connector.source.node);
                }
            }
        }
        false
    }

    /// The recursive upstream input check for one node, behind `canEvaluateGraph` and channel
    /// evaluation. Per node, in order: a node that is not in the graph fails (outcome 1); a
    /// node whose own properties are not usable fails (outcome 22, see
    /// [`GraphNode::has_valid_properties`]); a node already on the current path fails
    /// (outcome 24); then each input pin in order — a connected pin recurses into its source
    /// node, an unconnected **required** pin fails (outcome 20) and unconnected optional and
    /// position pins are fine.
    pub fn node_has_good_inputs(
        &self,
        node: NodeId,
        env: &ReferenceEnv<'_>,
    ) -> Result<(), VolumeError> {
        self.walk_good_inputs(node, env, &mut Vec::new())
    }

    fn walk_good_inputs(
        &self,
        node: NodeId,
        env: &ReferenceEnv<'_>,
        path: &mut Vec<NodeId>,
    ) -> Result<(), VolumeError> {
        let gnode = self
            .node_by_id(node)
            .ok_or(VolumeError::Unexpected("the node is not in the graph"))?;
        if !gnode.has_valid_properties(env) {
            return Err(VolumeError::BadProperty);
        }
        if path.contains(&node) {
            return Err(VolumeError::CycleBlocked);
        }
        path.push(node);
        for input in &gnode.inputs {
            let connector = self
                .connectors
                .iter()
                .find(|c| c.target.node == node && c.target.index == input.index);
            match connector {
                Some(c) => self.walk_good_inputs(c.source.node, env, path)?,
                None if input.kind() == PinKind::Required => {
                    return Err(VolumeError::MissingRequiredInput);
                }
                None => {}
            }
        }
        path.pop();
        Ok(())
    }

    /// `canEvaluateGraph`: walks this graph's channel nodes in node order and is true when
    /// every checked channel passes [`Self::node_has_good_inputs`]; it stops at the first
    /// failure and returns false. It never reports an error. Which channels are checked
    /// depends on the model type: for a lattice model (type 1) only the lattice density,
    /// lattice cell-mapping and lattice cell-shape channels, for a textured model (type 2)
    /// only the texture density, cell-mapping and cell-shape channels, and for a textured
    /// lattice model (type 3) every channel node, the surface-pattern channels included. For
    /// type 0 it is false as soon as the graph has a channel node. No check requires a channel
    /// to be present,
    /// so a graph with no checked channel node is true.
    #[must_use]
    pub fn can_evaluate_graph(
        &self,
        model_type: VolFieldModelType,
        env: &ReferenceEnv<'_>,
    ) -> bool {
        use GraphOutputNodeTypes as O;
        if model_type == VolFieldModelType::Empty {
            return !self.nodes.iter().any(is_channel_node);
        }
        let checked = |node: &GraphNode| match model_type {
            VolFieldModelType::Lattice => matches!(
                node.output_type(),
                Some(O::LatticeDensity | O::LatticeCoordinates | O::CellLatticeShape)
            ),
            VolFieldModelType::Textured => matches!(
                node.output_type(),
                Some(O::TextureDensity | O::TextureCoordinates | O::CellTextureShape)
            ),
            VolFieldModelType::TexturedLattice | VolFieldModelType::Empty => true,
        };
        self.nodes
            .iter()
            .filter(|n| is_channel_node(n) && checked(n))
            .all(|n| self.node_has_good_inputs(n.id, env).is_ok())
    }
}

/// Whether a node is a channel node (an instance of one of the three hidden channel node
/// types — the built-in output nodes and any node added with a channel type).
fn is_channel_node(node: &GraphNode) -> bool {
    is_channel_type(&node.node_type)
}

/// Whether a node type is one of the three hidden channel node types.
fn is_channel_type(node_type: &str) -> bool {
    matches!(
        node_type,
        "ScalarChannel" | "VectorChannel" | "ColorChannel"
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::timeline::EditContext;

    fn primary() -> Graph {
        Graph::new(GraphTypes::Primary)
    }

    fn cell() -> Graph {
        Graph::new(GraphTypes::Cell)
    }

    /// An output pin handle of a node, captured by value.
    fn out(id: NodeId, graph: &Graph) -> PinRef {
        graph.node_by_id(id).unwrap().output_pins()[0].pin_ref(graph.graph_type())
    }

    /// An input pin handle of a node, captured by value.
    fn inp(id: NodeId, graph: &Graph) -> PinRef {
        inp_at(id, 0, graph)
    }

    /// An input pin handle at a given index, captured by value.
    fn inp_at(id: NodeId, index: usize, graph: &Graph) -> PinRef {
        graph.node_by_id(id).unwrap().input_pins()[index].pin_ref(graph.graph_type())
    }

    #[test]
    fn built_in_output_nodes_per_graph() {
        let primary = primary();
        // The primary graph has output types 0–5 plus the two surface-pattern channels, the
        // cell graph types 6–7 plus the surface-pattern cell shape.
        assert_eq!(primary.node_count(), 8);
        assert_eq!(cell().node_count(), 3);
        let unreachable = |g: &Graph| {
            g.nodes()
                .iter()
                .filter(|n| n.is_output_node() && n.output_type().is_none())
                .map(|n| n.node_type().to_owned())
                .collect::<Vec<_>>()
        };
        let mut surface = unreachable(&primary);
        surface.sort_unstable();
        assert_eq!(surface, ["ScalarChannel", "VectorChannel"]);
        assert_eq!(unreachable(&cell()), ["ScalarChannel"]);
        for ty in 0..=5u8 {
            let ty = GraphOutputNodeTypes::from_u8(ty).unwrap();
            assert!(primary.output_node(ty).is_some());
            assert!(cell().output_node(ty).is_none());
        }
        for ty in 6..=7u8 {
            let ty = GraphOutputNodeTypes::from_u8(ty).unwrap();
            assert!(primary.output_node(ty).is_none());
            assert!(cell().output_node(ty).is_some());
        }
        // Output nodes are instances of the hidden channel node types, have no name, and are
        // counted and listed like any node.
        let density = primary
            .output_node(GraphOutputNodeTypes::LatticeDensity)
            .unwrap();
        assert_eq!(density.name(), "");
        assert_eq!(density.node_type(), "ScalarChannel");
        assert!(density.is_output_node());
        assert_eq!(
            density.output_type(),
            Some(GraphOutputNodeTypes::LatticeDensity)
        );
        let colour = primary.output_node(GraphOutputNodeTypes::Color).unwrap();
        assert_eq!(colour.node_type(), "ColorChannel");
        let coords = primary
            .output_node(GraphOutputNodeTypes::LatticeCoordinates)
            .unwrap();
        assert_eq!(coords.node_type(), "VectorChannel");
        // Output nodes carry the channel node's input pin and no output pins.
        assert_eq!(density.input_pins().len(), 1);
        assert_eq!(density.input_pins()[0].name(), "channel_value");
        assert!(density.output_pins().is_empty());
        // asArray() lists every node, output nodes included.
        assert_eq!(primary.nodes().len(), 8);
    }

    #[test]
    fn add_node_creates_registry_node() {
        let mut graph = primary();
        let ctx = EditContext::editable();
        let node = graph
            .add_node(Some("sphere"), Some("SphereSDF"), &ctx)
            .unwrap();
        assert_eq!(node.name(), "sphere");
        assert_eq!(node.node_type(), "SphereSDF");
        assert_eq!(graph.node_count(), 9); // eight channel nodes plus the new one
        assert!(graph.node_by_name("sphere").is_some());
        // The request ran and is logged.
        assert_eq!(graph.request_log().count(), 1);
        assert_eq!(
            graph.request_log().entries()[0],
            GraphRequest::AddNode {
                name: "sphere".to_owned(),
                node_type: "SphereSDF".to_owned(),
            }
        );
    }

    #[test]
    fn add_node_check_order() {
        let mut graph = primary();
        // Null checks come before the edit preconditions.
        let err = graph
            .add_node(None, Some("SphereSDF"), &EditContext::blocked())
            .unwrap_err();
        assert_eq!(err, VolumeError::InvalidParameter("name"));
        let err = graph
            .add_node(Some("n"), None, &EditContext::blocked())
            .unwrap_err();
        assert_eq!(err, VolumeError::InvalidParameter("nodeType"));
        // Preconditions before duplicate/unknown.
        let err = graph
            .add_node(Some("sphere"), Some("SphereSDF"), &EditContext::blocked())
            .unwrap_err();
        assert_eq!(err, VolumeError::EditPrecondition);
        // Duplicate name (exact comparison).
        let ctx = EditContext::editable();
        graph
            .add_node(Some("sphere"), Some("SphereSDF"), &ctx)
            .unwrap();
        let err = graph
            .add_node(Some("sphere"), Some("BoxSDF"), &ctx)
            .unwrap_err();
        assert_eq!(err, VolumeError::DuplicateNodeName("sphere".to_owned()));
        // Unknown type (case-sensitive registry lookup).
        let err = graph
            .add_node(Some("other"), Some("spheresdf"), &ctx)
            .unwrap_err();
        assert_eq!(err, VolumeError::UnknownNodeType("spheresdf".to_owned()));
        // The graph is unchanged by the refusals.
        assert_eq!(graph.node_count(), 9);
    }

    #[test]
    fn add_node_accepts_hidden_ids() {
        let mut graph = primary();
        let ctx = EditContext::editable();
        // All nine hidden ids are in the registry and `add` accepts them.
        for hidden in crate::registry::HIDDEN_IDS {
            let name = format!("h-{hidden}");
            assert!(graph.add_node(Some(&name), Some(hidden), &ctx).is_ok());
        }
    }

    #[test]
    fn all_possible_node_types_excludes_hidden() {
        let graph = primary();
        let types = graph.all_possible_node_types();
        assert_eq!(types.len(), 44);
        for hidden in crate::registry::HIDDEN_IDS {
            assert!(!types.contains(&hidden));
        }
        // The same list for the cell graph (the method does not depend on the graph).
        assert_eq!(cell().all_possible_node_types(), types);
    }

    #[test]
    fn rename_has_no_checks_and_allows_duplicates() {
        let mut graph = primary();
        let ctx = EditContext::editable();
        let a = graph
            .add_node(Some("first"), Some("SphereSDF"), &ctx)
            .unwrap();
        graph
            .add_node(Some("second"), Some("BoxSDF"), &ctx)
            .unwrap();
        // The setter performs no duplicate-name check, no precondition check and opens no
        // request: renaming onto an existing name succeeds even with a blocked context.
        assert!(graph.node_by_id_mut(a.id()).unwrap().set_name("second"));
        assert_eq!(graph.node_count(), 10);
        assert_eq!(graph.request_log().count(), 2); // no request for the rename
        // itemByName returns the first in node order (the order of the random node UUIDs).
        let first = graph
            .nodes()
            .iter()
            .find(|n| n.name() == "second")
            .unwrap()
            .id();
        assert_eq!(graph.node_by_name("second").unwrap().id(), first);
    }

    #[test]
    fn delete_removes_node_and_connections() {
        let mut graph = primary();
        let ctx = EditContext::editable();
        let sphere = graph
            .add_node(Some("sphere"), Some("SphereSDF"), &ctx)
            .unwrap();
        let box_node = graph.add_node(Some("box"), Some("BoxSDF"), &ctx).unwrap();
        let density_id = graph
            .output_node(GraphOutputNodeTypes::LatticeDensity)
            .unwrap()
            .id();
        let sphere_out = out(sphere.id(), &graph);
        let density_in = inp(density_id, &graph);
        graph.connect(sphere_out, density_in, &ctx).unwrap();
        assert_eq!(graph.connectors().len(), 1);
        // Deleting the sphere removes its connections too.
        graph.delete_node(sphere.id(), &ctx).unwrap();
        assert_eq!(graph.node_count(), 9);
        assert!(graph.connectors().is_empty());
        // Channel (output) nodes are deleted like any other node.
        graph.delete_node(density_id, &ctx).unwrap();
        assert_eq!(graph.node_count(), 8);
        assert!(
            graph
                .output_node(GraphOutputNodeTypes::LatticeDensity)
                .is_none()
        );
        // A node that no longer exists is code 2.
        let err = graph.delete_node(density_id, &ctx).unwrap_err();
        assert_eq!(err, VolumeError::StaleNode);
        assert_eq!(
            err.code(),
            crate::error::VolumeErrorCode::InternalValidationError
        );
        // The delete requests are logged; a blocked context refuses before anything runs.
        assert_eq!(graph.request_log().count(), 5);
        let err = graph
            .delete_node(box_node.id(), &EditContext::blocked())
            .unwrap_err();
        assert_eq!(err, VolumeError::EditPrecondition);
        assert!(graph.node_by_id(box_node.id()).is_some());
    }

    #[test]
    fn connect_replaces_and_rolls_back() {
        let mut graph = primary();
        let ctx = EditContext::editable();
        let a = graph
            .add_node(Some("a"), Some("ConstantScalar"), &ctx)
            .unwrap();
        let b = graph
            .add_node(Some("b"), Some("ConstantScalar"), &ctx)
            .unwrap();
        let density_id = graph
            .output_node(GraphOutputNodeTypes::LatticeDensity)
            .unwrap()
            .id();
        let color_id = graph.output_node(GraphOutputNodeTypes::Color).unwrap().id();
        let a_out = out(a.id(), &graph);
        let b_out = out(b.id(), &graph);
        let density_in = inp(density_id, &graph);
        let color_in = inp(color_id, &graph);
        // First connection.
        graph.connect(a_out, density_in, &ctx).unwrap();
        assert_eq!(graph.connectors().len(), 1);
        // The input pin's existing connector is replaced by the new one.
        graph.connect(b_out, density_in, &ctx).unwrap();
        assert_eq!(graph.connectors().len(), 1);
        assert_eq!(graph.connectors()[0].source.node, b.id());
        // Argument order does not matter: connect(input, output) works too.
        graph.connect(density_in, b_out, &ctx).unwrap();
        assert_eq!(graph.connectors().len(), 1);
        // A refused replacement keeps the earlier connector — here a type mismatch against
        // the colour channel.
        let err = graph.connect(b_out, color_in, &ctx).unwrap_err();
        assert_eq!(err, VolumeError::PinTypeMismatch);
        assert_eq!(graph.connectors().len(), 1);
        assert_eq!(graph.connectors()[0].source.node, b.id());
    }

    #[test]
    fn connect_refuses_cycles_self_joins_and_direction_mismatches() {
        let mut graph = primary();
        let ctx = EditContext::editable();
        // FunctionScalarToScalar has one scalar input and one scalar output, so both
        // directions exist on each node.
        let a = graph
            .add_node(Some("a"), Some("FunctionScalarToScalar"), &ctx)
            .unwrap();
        let b = graph
            .add_node(Some("b"), Some("FunctionScalarToScalar"), &ctx)
            .unwrap();
        let a_out = out(a.id(), &graph);
        let a_in = inp(a.id(), &graph);
        let b_out = out(b.id(), &graph);
        let b_in = inp(b.id(), &graph);
        // Self-join: outcome 24.
        let err = graph.connect(a_out, a_in, &ctx).unwrap_err();
        assert_eq!(err, VolumeError::CycleBlocked);
        // Two-node cycle: a → b then b → a.
        graph.connect(a_out, b_in, &ctx).unwrap();
        let err = graph.connect(b_out, a_in, &ctx).unwrap_err();
        assert_eq!(err, VolumeError::CycleBlocked);
        // Same direction: code 3.
        let err = graph.connect(a_out, b_out, &ctx).unwrap_err();
        assert_eq!(err, VolumeError::SamePinDirection);
        let err = graph.connect(a_in, b_in, &ctx).unwrap_err();
        assert_eq!(err, VolumeError::SamePinDirection);
        // Another graph, or another model whose node ids coincide with this graph's: code 3.
        let cell_graph = cell();
        let foreign = inp(cell_graph.nodes()[0].id(), &cell_graph);
        let err = graph.connect(a_out, foreign, &ctx).unwrap_err();
        assert_eq!(err, VolumeError::DifferentGraphs);
        let other_model = primary();
        let same_ids = PinRef {
            model: other_model.model_id(),
            ..b_in
        };
        let before = graph.connectors().len();
        let err = graph.connect(a_out, same_ids, &ctx).unwrap_err();
        assert_eq!(err, VolumeError::DifferentGraphs);
        assert_eq!(graph.connectors().len(), before);
        // A pin index the node does not have is refused by the request: code 3.
        let bad = PinRef { index: 99, ..b_in };
        let err = graph.connect(a_out, bad, &ctx).unwrap_err();
        assert_eq!(err, VolumeError::PinIndexOutOfRange);
        // Preconditions gate everything.
        let err = graph
            .connect(a_out, b_in, &EditContext::blocked())
            .unwrap_err();
        assert_eq!(err, VolumeError::EditPrecondition);
        assert_eq!(graph.connectors().len(), 1);
    }

    #[test]
    fn disconnect_requires_an_existing_connector() {
        let mut graph = primary();
        let ctx = EditContext::editable();
        // The source has only an output, the sink only an input.
        let a = graph
            .add_node(Some("a"), Some("ConstantScalar"), &ctx)
            .unwrap();
        let b = graph
            .add_node(Some("b"), Some("FunctionScalarToScalar"), &ctx)
            .unwrap();
        let a_out = out(a.id(), &graph);
        let b_in = inp(b.id(), &graph);
        graph.connect(a_out, b_in, &ctx).unwrap();
        // Succeeds only if a connector currently joins the two pins.
        graph.disconnect(a_out, b_in, &ctx).unwrap();
        assert!(graph.connectors().is_empty());
        // The disconnect ran and is logged, the request naming both pins.
        assert_eq!(graph.request_log().count(), 4); // two adds, the connect, the disconnect
        assert_eq!(
            graph.request_log().entries()[3],
            GraphRequest::Disconnect {
                source: a_out,
                target: b_in,
            }
        );
        let err = graph.disconnect(a_out, b_in, &ctx).unwrap_err();
        assert_eq!(err, VolumeError::NoConnector);
        // The refused request ran too — like a refused connect it is logged.
        assert_eq!(graph.request_log().count(), 5);
        // Same checks as connect.
        graph.connect(a_out, b_in, &ctx).unwrap();
        let err = graph
            .disconnect(a_out, b_in, &EditContext::blocked())
            .unwrap_err();
        assert_eq!(err, VolumeError::EditPrecondition);
        // The blocked context refuses before anything runs.
        assert_eq!(graph.request_log().count(), 6); // two adds, two connects
    }

    #[test]
    fn pin_connectors_by_direction() {
        let mut graph = primary();
        let ctx = EditContext::editable();
        let a = graph
            .add_node(Some("a"), Some("ConstantScalar"), &ctx)
            .unwrap();
        let density_id = graph
            .output_node(GraphOutputNodeTypes::LatticeDensity)
            .unwrap()
            .id();
        let a_out = out(a.id(), &graph);
        let density_in = inp(density_id, &graph);
        // Input pin: length 0 or 1.
        assert!(graph.pin_connectors(density_in).is_empty());
        graph.connect(a_out, density_in, &ctx).unwrap();
        assert_eq!(graph.pin_connectors(density_in).len(), 1);
        // Output pin: all of its downstream links.
        assert_eq!(graph.pin_connectors(a_out).len(), 1);
        assert_eq!(graph.pin_connectors(a_out)[0].target.node, density_id);
    }

    #[test]
    fn pin_metadata_from_the_registry() {
        let mut graph = primary();
        let ctx = EditContext::editable();
        let sphere = graph.add_node(Some("s"), Some("SphereSDF"), &ctx).unwrap();
        let sphere = graph.node_by_id(sphere.id()).unwrap();
        // The position input is an ordinary listed input pin named "xyz", optional (kind 2).
        let xyz = sphere
            .input_pins()
            .iter()
            .find(|p| p.name() == "xyz")
            .expect("SphereSDF has an xyz position pin");
        assert!(xyz.is_input());
        assert!(xyz.is_optional());
        assert_eq!(xyz.pin_type(), NodePinTypes::Vector);
        assert_eq!(xyz.kind(), PinKind::Position);
        // A required input reports isOptional false; output pins carry `PinKind::Output` and report
        // isOptional false too.
        let chan = graph
            .add_node(Some("chan"), Some("ScalarChannel"), &ctx)
            .unwrap();
        let chan = graph.node_by_id(chan.id()).unwrap();
        assert!(!chan.input_pins()[0].is_optional());
        assert_eq!(chan.input_pins()[0].kind(), PinKind::Required);
        assert!(chan.output_pins().is_empty());
        // A regular node's output pin reports isOptional false.
        let constant = graph
            .add_node(Some("c"), Some("ConstantScalar"), &ctx)
            .unwrap();
        let constant = graph.node_by_id(constant.id()).unwrap();
        assert!(!constant.output_pins()[0].is_optional());
        assert_eq!(constant.output_pins()[0].kind(), PinKind::Output);
        assert!(constant.input_pins().is_empty());
    }

    fn env() -> ReferenceEnv<'static> {
        ReferenceEnv::empty()
    }

    fn set(graph: &mut Graph, id: NodeId, name: &str, value: NodePropertyValue) {
        graph
            .node_by_id_mut(id)
            .unwrap()
            .properties_mut()
            .set_value(name, value, &EditContext::editable())
            .unwrap();
    }

    fn channel_in(graph: &Graph, output: GraphOutputNodeTypes) -> PinRef {
        inp(graph.output_node(output).unwrap().id(), graph)
    }

    #[test]
    fn can_evaluate_graph_checks_the_model_type_channels() {
        let mut p = primary();
        let mut c = cell();
        let ctx = EditContext::editable();
        // Fresh graphs: the checked channels' required inputs are unconnected.
        for ty in [
            VolFieldModelType::Lattice,
            VolFieldModelType::Textured,
            VolFieldModelType::TexturedLattice,
        ] {
            assert!(!p.can_evaluate_graph(ty, &env()));
        }
        let d = p
            .add_node(Some("d"), Some("ConstantScalar"), &ctx)
            .unwrap()
            .id();
        let m = p
            .add_node(Some("m"), Some("ConstantVector"), &ctx)
            .unwrap()
            .id();
        let density_in = channel_in(&p, GraphOutputNodeTypes::LatticeDensity);
        let mapping_in = channel_in(&p, GraphOutputNodeTypes::LatticeCoordinates);
        p.connect(out(d, &p), density_in, &ctx).unwrap();
        p.connect(out(m, &p), mapping_in, &ctx).unwrap();
        // The lattice channels are wired; boundary_sdf and color are not.
        assert!(p.can_evaluate_graph(VolFieldModelType::Lattice, &env()));
        assert!(!p.can_evaluate_graph(VolFieldModelType::TexturedLattice, &env()));
        assert!(!p.can_evaluate_graph(VolFieldModelType::Textured, &env()));
        // The cell graph with only the lattice cell shape wired.
        let s = c
            .add_node(Some("s"), Some("ConstantScalar"), &ctx)
            .unwrap()
            .id();
        let shape_in = channel_in(&c, GraphOutputNodeTypes::CellLatticeShape);
        c.connect(out(s, &c), shape_in, &ctx).unwrap();
        assert!(c.can_evaluate_graph(VolFieldModelType::Lattice, &env()));
        assert!(!c.can_evaluate_graph(VolFieldModelType::Textured, &env()));
        // A bad property upstream fails the check without an error.
        let f = p
            .add_node(Some("f"), Some("FunctionScalarToScalar"), &ctx)
            .unwrap()
            .id();
        p.connect(out(d, &p), inp(f, &p), &ctx).unwrap();
        p.connect(out(f, &p), density_in, &ctx).unwrap();
        assert!(!p.can_evaluate_graph(VolFieldModelType::Lattice, &env()));
        set(
            &mut p,
            f,
            "function",
            NodePropertyValue::Str("x".to_owned()),
        );
        assert!(p.can_evaluate_graph(VolFieldModelType::Lattice, &env()));
    }

    #[test]
    fn can_evaluate_graph_without_channel_nodes_is_true() {
        let mut g = primary();
        g.nodes.clear();
        for ty in [
            VolFieldModelType::Lattice,
            VolFieldModelType::Textured,
            VolFieldModelType::TexturedLattice,
        ] {
            assert!(g.can_evaluate_graph(ty, &env()));
        }
    }

    #[test]
    fn has_good_inputs_walks_diamonds_without_false_cycles() {
        let mut graph = primary();
        let ctx = EditContext::editable();
        // base → mid1, base → mid2, mid1 + mid2 → top (a diamond, not a cycle). The mids
        // are FunctionScalarToScalar (one scalar input, one scalar output) and top is
        // MultiplyScalar (two required scalar inputs), so every required input is fed.
        let base = graph
            .add_node(Some("base"), Some("ConstantScalar"), &ctx)
            .unwrap();
        let mid1 = graph
            .add_node(Some("mid1"), Some("FunctionScalarToScalar"), &ctx)
            .unwrap();
        let mid2 = graph
            .add_node(Some("mid2"), Some("FunctionScalarToScalar"), &ctx)
            .unwrap();
        let top = graph
            .add_node(Some("top"), Some("MultiplyScalar"), &ctx)
            .unwrap();
        let (base_id, mid1_id, mid2_id, top_id) = (base.id(), mid1.id(), mid2.id(), top.id());
        for mid in [mid1_id, mid2_id] {
            set(
                &mut graph,
                mid,
                "function",
                NodePropertyValue::Str("x".to_owned()),
            );
        }
        graph
            .connect(out(base_id, &graph), inp(mid1_id, &graph), &ctx)
            .unwrap();
        graph
            .connect(out(base_id, &graph), inp(mid2_id, &graph), &ctx)
            .unwrap();
        graph
            .connect(out(mid1_id, &graph), inp_at(top_id, 0, &graph), &ctx)
            .unwrap();
        graph
            .connect(out(mid2_id, &graph), inp_at(top_id, 1, &graph), &ctx)
            .unwrap();
        // base reaches top through two paths but is never twice on one path.
        assert!(graph.node_has_good_inputs(top_id, &env()).is_ok());
        // A missing node is outcome 1.
        let err = graph.node_has_good_inputs(999, &env()).unwrap_err();
        assert_eq!(err.code(), crate::error::VolumeErrorCode::UnexpectedError);
        // Unusable properties are found before the inputs.
        set(
            &mut graph,
            mid1_id,
            "function",
            NodePropertyValue::Str("sin(".to_owned()),
        );
        let err = graph.node_has_good_inputs(top_id, &env()).unwrap_err();
        assert_eq!(err, VolumeError::BadProperty);
    }

    /// Whether a fresh node of `ty` with `edits` applied is usable.
    fn usable(ty: &str, edits: &[(&str, NodePropertyValue)]) -> bool {
        let mut graph = primary();
        let id = graph
            .add_node(Some("n"), Some(ty), &EditContext::editable())
            .unwrap()
            .id();
        for (name, value) in edits {
            set(&mut graph, id, name, value.clone());
        }
        graph.node_by_id(id).unwrap().has_valid_properties(&env())
    }

    fn v(x: f64, y: f64, z: f64) -> NodePropertyValue {
        NodePropertyValue::Vector(Vector3D::new(x, y, z))
    }

    fn num(x: f64) -> NodePropertyValue {
        NodePropertyValue::Scalar(x)
    }

    fn text(x: &str) -> NodePropertyValue {
        NodePropertyValue::Str(x.to_owned())
    }

    #[test]
    fn property_usability_per_node_type() {
        use NodePropertyValue::{Bool, Int};
        // Fresh nodes.
        assert!(usable("SphereSDF", &[]));
        assert!(usable("SineWaveVectorScalar", &[]));
        assert!(usable("SmoothMinimum", &[]));
        assert!(usable("FalloffMapping", &[]));
        assert!(usable("TransformCoords", &[]));
        assert!(!usable("FunctionScalarToScalar", &[]));
        assert!(!usable("ControlPointMapScalarToScalar", &[]));
        assert!(!usable("ReferencedGeometrySDF", &[]));
        assert!(!usable("Texture2dScalar", &[]));
        // SineWaveVectorScalar.
        assert!(!usable(
            "SineWaveVectorScalar",
            &[("direction", v(0.0, 0.0, 0.0))]
        ));
        assert!(!usable("SineWaveVectorScalar", &[("wavelength", num(0.0))]));
        assert!(!usable(
            "SineWaveVectorScalar",
            &[("wavelength", num(-0.0))]
        ));
        assert!(!usable(
            "SineWaveVectorScalar",
            &[("direction", v(1e-200, 0.0, 0.0))]
        ));
        assert!(usable(
            "SineWaveVectorScalar",
            &[("wavelength", num(f64::NAN))]
        ));
        // SmoothMinimum.
        assert!(usable("SmoothMinimum", &[("tolerance", num(0.0))]));
        assert!(usable("SmoothMinimum", &[("tolerance", num(-0.0))]));
        assert!(!usable("SmoothMinimum", &[("tolerance", num(-0.01))]));
        assert!(!usable("SmoothMinimum", &[("tolerance", num(f64::NAN))]));
        assert!(!usable("SmoothMinimum", &[("type", text("Root"))]));
        assert!(!usable("SmoothMinimum", &[("type", text(""))]));
        assert!(usable("SmoothMinimum", &[("type", text("sigmoid"))]));
        // FalloffMapping.
        assert!(!usable("FalloffMapping", &[("shape", text("Quadric"))]));
        assert!(!usable("FalloffMapping", &[("shape", text("foo"))]));
        assert!(usable(
            "FalloffMapping",
            &[("shape", text("inverse square"))]
        ));
        // Function nodes.
        for bad in [
            "",
            "  ",
            "+",
            "()",
            "sin()",
            "sin(x",
            "sin x",
            "atan2(x)",
            "clamp(x,1)",
            "select(1,2,3)",
            "sin(x,1)",
            "pow(2,3,4)",
        ] {
            assert!(
                !usable("FunctionScalarToScalar", &[("function", text(bad))]),
                "{bad:?}"
            );
        }
        for good in [
            "x", "x+1", "1 +", "(1", "x)", "foo", "y", "X", "sign(x)", "x y", "x,y", "2^3^2",
            "1/0", "rnd()", "min()", "-x", "x--1", "1e3", "pi",
        ] {
            assert!(
                usable("FunctionScalarToScalar", &[("function", text(good))]),
                "{good:?}"
            );
        }
        assert!(!usable(
            "FunctionVectorToVector",
            &[("x", text("x")), ("y", text("y"))]
        ));
        assert!(usable(
            "FunctionVectorToVector",
            &[("x", text("x")), ("y", text("y")), ("z", text("z"))]
        ));
        // TransformCoords.
        assert!(!usable("TransformCoords", &[("scaling", v(0.0, 1.0, 1.0))]));
        assert!(!usable("TransformCoords", &[("scaling", v(0.0, 0.0, 0.0))]));
        assert!(!usable(
            "TransformCoords",
            &[("scaling", v(1e-200, 1e-200, 1e-200))]
        ));
        assert!(usable(
            "TransformCoords",
            &[("scaling", v(1e-300, 1.0, 1.0))]
        ));
        assert!(usable(
            "TransformCoords",
            &[("inverse", Bool(false)), ("scaling", v(0.0, 1.0, 1.0))]
        ));
        assert!(!usable(
            "TransformCoords",
            &[("translation", v(f64::NAN, 0.0, 0.0))]
        ));
        assert!(usable(
            "TransformCoords",
            &[
                ("inverse", Bool(false)),
                ("translation", v(f64::INFINITY, 0.0, 0.0))
            ]
        ));
        assert!(!usable(
            "TransformCoords",
            &[("translation", v(f64::INFINITY, 0.0, 0.0))]
        ));
        assert!(!usable(
            "TransformCoords",
            &[("rotation", v(f64::INFINITY, 0.0, 0.0))]
        ));
        // Referenced axial distance: the axis must be 0, 1 or 2 (and the geometry resolve).
        assert!(!usable("ReferencedAxialDistance", &[("axis", Int(3))]));
        // Never 22, whatever the values.
        assert!(usable("CylinderSDF", &[("cap style", Int(7))]));
        assert!(usable("PlaneSDF", &[("normal", v(0.0, 0.0, 0.0))]));
        assert!(usable(
            "VoronoiNoise",
            &[("FNumber", Int(100)), ("Stride", v(0.0, 0.0, 0.0))]
        ));
        assert!(usable(
            "PerlinNoiseCell",
            &[("CountX", Int(0)), ("FractalDepth", Int(-1))]
        ));
    }

    #[test]
    fn control_point_maps_need_two_points() {
        let mut graph = primary();
        let ctx = EditContext::editable();
        let id = graph
            .add_node(Some("m"), Some("ControlPointMapScalarToColor"), &ctx)
            .unwrap()
            .id();
        let mut map = crate::properties::ControlPointMap::new();
        map.add_point(0.0, crate::types::Color::ZERO, 0, &ctx)
            .unwrap();
        set(
            &mut graph,
            id,
            "control point map",
            NodePropertyValue::ColorMap(map.clone()),
        );
        assert!(!graph.node_by_id(id).unwrap().has_valid_properties(&env()));
        map.add_point(1.0, crate::types::Color::ZERO, 0, &ctx)
            .unwrap();
        set(
            &mut graph,
            id,
            "control point map",
            NodePropertyValue::ColorMap(map),
        );
        assert!(graph.node_by_id(id).unwrap().has_valid_properties(&env()));
    }

    #[test]
    fn custom_sdf_usability_follows_the_store() {
        let mut graph = primary();
        let ctx = EditContext::editable();
        let id = graph
            .add_node(Some("r"), Some("ReferencedGeometrySDF"), &ctx)
            .unwrap()
            .id();
        if let Some(NodePropertyValue::Geometry(g)) = graph
            .node_by_id_mut(id)
            .unwrap()
            .properties_mut()
            .value_mut("geometry")
        {
            g.set_custom_sdf_callback_id(Some("cb"), &ctx).unwrap();
        }
        let mut store = crate::refstore::ReferenceStore::new();
        let with = |store: &crate::refstore::ReferenceStore| {
            graph
                .node_by_id(id)
                .unwrap()
                .has_valid_properties(&ReferenceEnv {
                    store,
                    geometry: None,
                })
        };
        assert!(!with(&store));
        // A blank entry restored from a saved model counts as present.
        store.restore_blank("cb");
        assert!(with(&store));
        store.unregister_callback("cb");
        assert!(!with(&store));
    }

    #[test]
    fn output_nodes_are_nameless_channels() {
        let mut graph = primary();
        let density = graph
            .output_node(GraphOutputNodeTypes::LatticeDensity)
            .unwrap();
        assert_eq!(density.name(), "");
        assert_eq!(density.node_type(), "ScalarChannel");
        assert_eq!(density.properties().count(), 0);
        let id = density.id();
        // Setting the name is refused without an error.
        assert!(!graph.node_by_id_mut(id).unwrap().set_name("x"));
        assert_eq!(graph.node_by_id(id).unwrap().name(), "");
        assert_eq!(
            graph
                .output_node(GraphOutputNodeTypes::Color)
                .unwrap()
                .node_type(),
            "ColorChannel"
        );
        assert_eq!(
            graph
                .output_node(GraphOutputNodeTypes::LatticeCoordinates)
                .unwrap()
                .node_type(),
            "VectorChannel"
        );
        // The primary ordinals 0–5 map to the six channels; others give null.
        for ordinal in 0..=5 {
            assert!(graph.output_node_by_ordinal(ordinal).unwrap().is_some());
        }
        assert!(graph.output_node_by_ordinal(6).unwrap().is_none());
        assert!(graph.output_node_by_ordinal(-1).unwrap().is_none());
        // The cell graph also accepts 1 and 4.
        let cell = cell();
        let lattice_shape = cell
            .output_node(GraphOutputNodeTypes::CellLatticeShape)
            .unwrap()
            .id();
        let texture_shape = cell
            .output_node(GraphOutputNodeTypes::CellTextureShape)
            .unwrap()
            .id();
        for (ordinal, want) in [
            (1, lattice_shape),
            (6, lattice_shape),
            (4, texture_shape),
            (7, texture_shape),
        ] {
            assert_eq!(
                cell.output_node_by_ordinal(ordinal).unwrap().unwrap().id(),
                want
            );
        }
        for ordinal in [0, 2, 3, 5, 8] {
            assert!(cell.output_node_by_ordinal(ordinal).unwrap().is_none());
        }
        // A channel node added by hand has no name either; regular nodes start with their
        // declared property defaults.
        let ctx = EditContext::editable();
        let chan = graph
            .add_node(Some("chan"), Some("VectorChannel"), &ctx)
            .unwrap();
        assert_eq!(chan.name(), "");
        let sphere = graph.add_node(Some("s"), Some("SphereSDF"), &ctx).unwrap();
        // The hidden `name` property is listed too, in byte order of the names.
        assert_eq!(sphere.properties().count(), 3);
        let names: Vec<&str> = (0..3)
            .map(|i| sphere.properties().item(i).unwrap().name.as_str())
            .collect();
        assert_eq!(names, ["center", "name", "radius"]);
        assert_eq!(sphere.name(), "s");
        let op = graph
            .add_node(Some("op"), Some("BinaryOperatorScalar"), &ctx)
            .unwrap();
        let names: Vec<&str> = (0..op.properties().count())
            .map(|i| op.properties().item(i).unwrap().name.as_str())
            .collect();
        assert_eq!(names, ["name", "op", "strengthA", "strengthB"]);
        let noise = graph
            .add_node(Some("pn"), Some("PerlinNoise"), &ctx)
            .unwrap();
        let names: Vec<&str> = (0..noise.properties().count())
            .map(|i| noise.properties().item(i).unwrap().name.as_str())
            .collect();
        assert_eq!(
            names,
            [
                "AmplitudeScalar",
                "FractalDepth",
                "Persistence",
                "Seed",
                "Stride",
                "name"
            ]
        );
        assert_eq!(
            sphere.properties().item_by_name("radius").unwrap().value,
            NodePropertyValue::Scalar(1.0)
        );
    }
}

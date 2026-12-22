//! `model`: `VolFieldModel` — the document model of one volumetric model.
//!
//! A model is created by a `VolumetricModelFeature` (see [`crate::feature`]); it belongs to
//! that feature's component and holds a **primary graph** and a **cell graph**; both always
//! exist. The model type (`getModelType`) is derived from the primary graph; the level-set
//! terms are stored and follow it after each edit. The model carries the custom-feature
//! association and the design whose marker the edit preconditions read, the light bulb and the effective
//! visibility, the boundary body handle, the [`ReferenceStore`] reference store behind
//! `registerCustomSDFCallback`/`unregisterCustomSDFCallback`, the host's geometry resolver,
//! and the registry of the document's occurrence transforms.
//!
//! A transform-reference property stores a copy of the occurrence's transform taken when the
//! reference is set; evaluation reads only that copy. [`VolFieldModel::recompute`] refreshes
//! the copies from the registry, so an occurrence move is picked up at the next recompute,
//! not by an evaluation made before it, and a deleted occurrence keeps its last copy.
//!
//! `registerCustomSDFCallback` with an id that is already registered succeeds and returns
//! true; the new handler replaces the old one. The call has **no
//! timeline-marker precondition** and only fails through internal errors (code 2), which
//! the local model does not produce. `unregisterCustomSDFCallback` returns false for an
//! unknown id — not an error.
//!
//! The boundary body and the parent component are geometry objects outside this crate's
//! dependency set; the body is described by its object path, kind, box and occurrence
//! ([`BoundaryBody`]) and the component is an opaque handle. Setting the boundary body sets
//! the volume bounds; it never creates or connects a node (see
//! [`VolFieldModel::set_boundary_body`]).
//!
//! `createSampler` returns the sampler a client still holds, otherwise a fresh one with no
//! points (rank 0) over this model — see
//! [`sampler`](crate::sampler) for the point set and the evaluation methods.

use std::sync::{Arc, Mutex, RwLock, Weak};

use cw_math::{BoundingBox3, Matrix4};

use crate::error::VolumeError;
use crate::feature::{Design, FeatureId};
use crate::graph::{Graph, LevelSetTerms, ModelId, NodeId, fresh_model_id};
use crate::properties::{GeometryKind, GeometrySlot, NodePropertyValue};
use crate::refstore::{
    CustomSDFCallbackEventHandler, GeometryResolver, ReferenceEnv, ReferenceStore,
};
use crate::sampler::VolumetricSampler;
use crate::timeline::{EditContext, FeatureOwner, TimelineMarkerState};
use crate::types::{GraphOutputNodeTypes, GraphTypes, VolFieldModelType};

/// One occurrence's entry in the transform registry: the occurrence id and its current
/// transform.
#[derive(Clone, Debug, PartialEq)]
struct OccurrenceEntry {
    id: String,
    transform: Matrix4,
}

/// The boundary body handed to [`VolFieldModel::set_boundary_body`]: a B-Rep or mesh body.
#[derive(Clone, Debug, PartialEq)]
pub struct BoundaryBody {
    /// The body's object path (what a geometry property stores for it).
    pub object_path: String,
    /// The body's kind; only [`GeometryKind::BRepBody`] and [`GeometryKind::MeshBody`] are
    /// boundary bodies.
    pub kind: GeometryKind,
    /// The body's bounding box in its own space (cm).
    pub bounds: BoundingBox3,
    /// The occurrence the body sits in, if any; its transform places the body.
    pub occurrence: Option<String>,
}

/// Each entry rounded to six significant digits: the precision at which a recompute
/// notices a changed occurrence transform.
fn rounded(m: &Matrix4) -> [[f64; 4]; 4] {
    m.m.map(|row| {
        row.map(|v| {
            if v == 0.0 || !v.is_finite() {
                v
            } else {
                let scale = 10f64.powi(5 - v.abs().log10().floor() as i32);
                (v * scale).round() / scale
            }
        })
    })
}

/// A volumetric model shared between the document, the API objects reached through it and
/// its samplers. A sampler keeps its model object alive after the document deletes the model;
/// the model then reports code 4.
pub type SharedModel = Arc<RwLock<VolFieldModel>>;

/// A sampler shared between the clients that obtained it through `createSampler`.
pub type SharedSampler = Arc<Mutex<VolumetricSampler>>;

/// `VolFieldModel`: the document model of one volumetric model.
pub struct VolFieldModel {
    id: ModelId,
    deleted: bool,
    sampler: Weak<Mutex<VolumetricSampler>>,
    terms: Arc<LevelSetTerms>,
    primary: Graph,
    cell: Graph,
    design: Design,
    custom_feature: Option<FeatureId>,
    light_bulb_on: bool,
    boundary_body: Option<String>,
    bounds: Option<BoundingBox3>,
    parent_component: Option<String>,
    ref_store: ReferenceStore,
    geometry: Option<Arc<dyn GeometryResolver>>,
    occurrences: Vec<OccurrenceEntry>,
}

impl std::fmt::Debug for VolFieldModel {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("VolFieldModel")
            .field("terms", &self.terms.get())
            .field("primary", &self.primary)
            .field("cell", &self.cell)
            .field("boundary_body", &self.boundary_body)
            .field("ref_store", &self.ref_store)
            .field("geometry", &self.geometry.is_some())
            .finish_non_exhaustive()
    }
}

impl VolFieldModel {
    /// The model a `VolumetricModelFeature` creates in a component: both graphs with only
    /// their channel nodes, no custom-feature association, the light bulb on. The feature's
    /// compute fills it.
    pub(crate) fn for_feature(design: &Design, component: &str) -> Self {
        let mut model = Self::bare(design.clone());
        model.parent_component = Some(component.to_owned());
        model
    }

    fn bare(design: Design) -> Self {
        let id = fresh_model_id();
        let terms = Arc::new(LevelSetTerms::default());
        Self {
            id,
            deleted: false,
            sampler: Weak::new(),
            primary: Graph::for_model(id, GraphTypes::Primary, Arc::clone(&terms)),
            cell: Graph::for_model(id, GraphTypes::Cell, Arc::clone(&terms)),
            terms,
            design,
            custom_feature: None,
            light_bulb_on: true,
            boundary_body: None,
            bounds: None,
            parent_component: None,
            ref_store: ReferenceStore::new(),
            geometry: None,
            occurrences: Vec::new(),
        }
    }

    /// A model with only its channel nodes and the level-set terms of the given type, in a
    /// design of its own whose one custom feature it is associated with, the marker
    /// immediately after it (the editable state).
    #[cfg(test)]
    pub(crate) fn new(model_type: VolFieldModelType) -> Self {
        let design = Design::new();
        let feature = design.add_feature();
        let mut model = Self::bare(design);
        model.custom_feature = Some(feature);
        let (lattice, texture) = match model_type {
            VolFieldModelType::Empty => (false, false),
            VolFieldModelType::Lattice => (true, false),
            VolFieldModelType::Textured => (false, true),
            VolFieldModelType::TexturedLattice => (true, true),
        };
        model.terms.set(lattice, texture);
        model
    }

    /// The stored level-set terms (lattice, texture) `evaluateLevelSet` combines.
    #[must_use]
    pub fn level_set_terms(&self) -> (bool, bool) {
        self.terms.get()
    }

    /// Sets the stored level-set terms (the model feature's compute).
    pub(crate) fn set_level_set_terms(&mut self, lattice: bool, texture: bool) {
        self.terms.set(lattice, texture);
    }

    /// One graph, for the model feature's compute (no liveness check).
    pub(crate) fn graph_internal(&mut self, graph_type: GraphTypes) -> &mut Graph {
        match graph_type {
            GraphTypes::Primary => &mut self.primary,
            GraphTypes::Cell => &mut self.cell,
        }
    }

    /// Associates the model with a custom feature (reading the model through that feature).
    pub(crate) fn associate_custom_feature(&mut self, feature: FeatureId) {
        self.custom_feature = Some(feature);
    }

    /// Wraps the model for sharing with its API objects and samplers.
    #[must_use]
    pub(crate) fn shared(self) -> SharedModel {
        Arc::new(RwLock::new(self))
    }

    /// The model's identity: the nodes and pins of its graphs carry it.
    #[must_use]
    pub fn id(&self) -> ModelId {
        self.id
    }

    /// `isValid`: false once the document deleted the model.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        !self.deleted
    }

    /// The document deletes the model: every member of the model then fails with code 4, and
    /// every node of its graphs no longer exists (code 2 for node and pin objects).
    pub fn delete(&mut self) {
        self.deleted = true;
        self.primary.kill_all();
        self.cell.kill_all();
    }

    /// Code 4 once the model is deleted.
    fn live(&self) -> Result<(), VolumeError> {
        if self.deleted {
            Err(VolumeError::ObjectDeleted)
        } else {
            Ok(())
        }
    }

    /// `getModelType`: derived from the primary graph on every call (see
    /// [`Graph::derived_model_type`]), so it follows every connect, disconnect and delete.
    pub fn model_type(&self) -> Result<VolFieldModelType, VolumeError> {
        self.live()?;
        Ok(self.primary.derived_model_type())
    }

    /// `getGraph(graphType)`: the primary or cell graph. Both always exist.
    pub fn get_graph(&self, graph_type: GraphTypes) -> Result<&Graph, VolumeError> {
        self.live()?;
        Ok(match graph_type {
            GraphTypes::Primary => &self.primary,
            GraphTypes::Cell => &self.cell,
        })
    }

    /// Mutable access to one graph, for the edit flow (every mutator takes an
    /// [`EditContext`]).
    pub fn get_graph_mut(&mut self, graph_type: GraphTypes) -> Result<&mut Graph, VolumeError> {
        self.live()?;
        Ok(match graph_type {
            GraphTypes::Primary => &mut self.primary,
            GraphTypes::Cell => &mut self.cell,
        })
    }

    /// The two graphs.
    #[must_use]
    pub fn graphs(&self) -> [&Graph; 2] {
        [&self.primary, &self.cell]
    }

    /// Installs (or removes) the host's geometry resolver, which answers the queries of the
    /// referenced-geometry and texture nodes. Without one no geometry path resolves.
    pub fn set_geometry_resolver(&mut self, resolver: Option<Arc<dyn GeometryResolver>>) {
        self.geometry = resolver;
    }

    /// The references evaluation resolves against: the reference store and the geometry
    /// resolver.
    #[must_use]
    pub fn reference_env(&self) -> ReferenceEnv<'_> {
        ReferenceEnv {
            store: &self.ref_store,
            geometry: self.geometry.as_deref(),
        }
    }

    /// The feature the model object is associated with: a `VolumetricCustomFeature` once the
    /// model was read through one (editable), otherwise only its `VolumetricModelFeature`
    /// (never editable).
    #[must_use]
    pub fn owner(&self) -> FeatureOwner {
        if self.custom_feature.is_some() {
            FeatureOwner::VolumetricCustomFeature
        } else {
            FeatureOwner::VolumetricModelFeature
        }
    }

    /// Test scaffold: associates the model with a custom feature of its design (adding one
    /// when it has none), or drops the association.
    #[cfg(test)]
    pub(crate) fn set_owner(&mut self, owner: FeatureOwner) {
        match owner {
            FeatureOwner::VolumetricModelFeature => self.custom_feature = None,
            FeatureOwner::VolumetricCustomFeature => {
                if self.custom_feature.is_none() {
                    self.custom_feature = Some(self.design.add_feature());
                }
            }
        }
    }

    /// Where the design's timeline marker sits relative to the associated custom feature.
    #[must_use]
    pub fn marker(&self) -> TimelineMarkerState {
        match self.custom_feature {
            Some(f) if self.design.is_marker_immediately_after(f) => {
                TimelineMarkerState::ImmediatelyAfterCustomFeature
            }
            _ => TimelineMarkerState::Elsewhere,
        }
    }

    /// Test scaffold: moves the design's marker immediately after the associated custom
    /// feature, or to the start of the timeline.
    #[cfg(test)]
    pub(crate) fn set_marker(&mut self, marker: TimelineMarkerState) {
        match (marker, self.custom_feature) {
            (TimelineMarkerState::ImmediatelyAfterCustomFeature, Some(f)) => {
                self.design.set_marker_after(f);
            }
            _ => self.design.set_marker(0),
        }
    }

    /// The design the model was created in.
    #[must_use]
    pub fn design(&self) -> &Design {
        &self.design
    }

    /// The edit-precondition inputs bundled: the model's feature association and where the
    /// marker sits. Every gated operation the host runs on this model takes the result.
    #[must_use]
    pub fn edit_context(&self) -> EditContext {
        EditContext {
            owner: self.owner(),
            marker: self.marker(),
        }
    }

    /// `isLightBulbOn`.
    pub fn is_light_bulb_on(&self) -> Result<bool, VolumeError> {
        self.live()?;
        Ok(self.light_bulb_on)
    }

    /// The `isLightBulbOn` setter: an undoable visibility request with no edit
    /// preconditions.
    pub fn set_light_bulb_on(&mut self, on: bool) -> Result<(), VolumeError> {
        self.live()?;
        self.light_bulb_on = on;
        Ok(())
    }

    /// `isVisible`: effective visibility combines the model's bulb with the Bodies-folder
    /// and component bulbs — the model is visible only when all three are on.
    #[must_use]
    pub fn is_visible(&self, bodies_folder_bulb: bool, component_bulb: bool) -> bool {
        self.light_bulb_on && bodies_folder_bulb && component_bulb
    }

    /// `boundaryBody`: the object path of the boundary body, if one is set.
    pub fn boundary_body(&self) -> Result<Option<&str>, VolumeError> {
        self.live()?;
        Ok(self.boundary_body.as_deref())
    }

    /// The volume bounds: the boundary body's box placed by its occurrence transform. Rendering
    /// is limited to it.
    #[must_use]
    pub fn bounds(&self) -> Option<&BoundingBox3> {
        self.bounds.as_ref()
    }

    /// Sets the boundary body. No body (null) is refused with code 2 and a body that is not a
    /// B-Rep or mesh body with code 3, changing nothing. Otherwise the volume bounds become the
    /// body's box placed by its occurrence transform (the axis-aligned box of the eight placed
    /// corners), and then, depending on the `boundary_sdf` channel:
    ///
    /// - unconnected: nothing else changes — nothing fills the channel from the body;
    /// - connected, with primary-graph nodes whose `geometry` property references exactly
    ///   this body: each such node, in node order, has its `source tfm ref` set to the body's
    ///   occurrence (an identity placement, or no occurrence, leaves the reference empty);
    /// - connected, with no such node: every node directly feeding the channel is deleted with
    ///   all its connectors (nodes further upstream stay), which leaves the channel
    ///   unconnected.
    pub(crate) fn set_boundary_body(
        &mut self,
        body: Option<&BoundaryBody>,
    ) -> Result<(), VolumeError> {
        let Some(body) = body else {
            return Err(VolumeError::Internal("no boundary body"));
        };
        if !matches!(body.kind, GeometryKind::BRepBody | GeometryKind::MeshBody) {
            return Err(VolumeError::InvalidGeometryKind);
        }
        let placement = body
            .occurrence
            .as_deref()
            .and_then(|o| self.occurrence_transform(o))
            .copied()
            .unwrap_or(Matrix4::IDENTITY);
        let (lo, hi) = (body.bounds.min, body.bounds.max);
        let corners: Vec<_> = (0..8)
            .map(|i| {
                placement.transform_point(cw_math::Point3::new(
                    if i & 4 == 0 { lo.x } else { hi.x },
                    if i & 2 == 0 { lo.y } else { hi.y },
                    if i & 1 == 0 { lo.z } else { hi.z },
                ))
            })
            .collect();
        self.bounds = BoundingBox3::from_points(&corners);
        self.boundary_body = Some(body.object_path.clone());
        let Ok(_) = self.boundary_sdf_source() else {
            return Ok(());
        };
        let references_body = |slot: &GeometrySlot| {
            matches!(slot, GeometrySlot::GeometryGroup { paths }
                if paths.len() == 1 && paths[0].object_path == body.object_path)
        };
        let matching: Vec<NodeId> = self
            .primary
            .nodes()
            .iter()
            .filter(|n| {
                matches!(
                    n.properties().item_by_name("geometry").map(|p| &p.value),
                    Some(NodePropertyValue::Geometry(g)) if references_body(g.slot())
                )
            })
            .map(|n| n.id())
            .collect();
        if matching.is_empty() {
            let boundary = self
                .primary
                .output_node(GraphOutputNodeTypes::BoundarySdf)
                .and_then(|n| n.input_pins().first())
                .map(|p| p.pin_ref(GraphTypes::Primary));
            let feeding: Vec<NodeId> = boundary
                .map(|pin| {
                    self.primary
                        .pin_connectors(pin)
                        .iter()
                        .map(|c| c.source.node)
                        .collect()
                })
                .unwrap_or_default();
            for id in feeding {
                self.primary.remove_node_internal(id);
            }
            return Ok(());
        }
        let reference = body
            .occurrence
            .as_deref()
            .filter(|_| placement != Matrix4::IDENTITY)
            .map(|o| (o, placement));
        let ctx = crate::timeline::EditContext::editable();
        for id in matching {
            if let Some(NodePropertyValue::TransformRef(t)) = self
                .primary
                .node_by_id_mut(id)
                .and_then(|n| n.properties_mut().value_mut("source tfm ref"))
            {
                t.set_value(reference, &ctx)?;
            }
        }
        Ok(())
    }

    /// The opaque handle of the parent component, if any.
    pub fn parent_component(&self) -> Result<Option<&str>, VolumeError> {
        self.live()?;
        Ok(self.parent_component.as_deref())
    }

    /// Sets the parent-component handle (null clears it).
    #[cfg(test)]
    pub(crate) fn set_parent_component(&mut self, handle: Option<&str>) {
        self.parent_component = handle.map(str::to_owned);
    }

    /// The model's reference store.
    #[must_use]
    pub fn ref_store(&self) -> &ReferenceStore {
        &self.ref_store
    }

    /// Mutable access to the reference store.
    pub fn ref_store_mut(&mut self) -> &mut ReferenceStore {
        &mut self.ref_store
    }

    /// `registerCustomSDFCallback(id, callback)`: registers a client-implemented SDF
    /// provider under the id. Registering an id that is already registered **succeeds**: the
    /// new handler replaces the old one and the call returns true. The client must keep the
    /// handler alive until it is unregistered (modelled by the `'static` handler bound).
    /// Registration is per model, not global, and this method
    /// has **no timeline-marker precondition**; it only fails through internal errors
    /// (code 2), which the local model does not produce.
    pub fn register_custom_sdf_callback(
        &mut self,
        id: &str,
        handler: Arc<dyn CustomSDFCallbackEventHandler>,
    ) -> Result<bool, VolumeError> {
        self.live()?;
        self.ref_store.register_callback(id, handler)
    }

    /// `unregisterCustomSDFCallback(id)`: true when an entry with that id existed and was
    /// removed, **false for an unknown id** (not an error).
    pub fn unregister_custom_sdf_callback(&mut self, id: &str) -> Result<bool, VolumeError> {
        self.live()?;
        Ok(self.ref_store.unregister_callback(id))
    }

    /// `canEvaluateGraph` on one of the model's graphs with this model's type (see
    /// [`Graph::can_evaluate_graph`]); never an error.
    #[must_use]
    pub fn can_evaluate(&self, graph_type: GraphTypes) -> bool {
        let graph = match graph_type {
            GraphTypes::Primary => &self.primary,
            GraphTypes::Cell => &self.cell,
        };
        graph.can_evaluate_graph(self.primary.derived_model_type(), &self.reference_env())
    }

    /// The structural source of the boundary SDF channel: the node whose output feeds the
    /// BoundarySDF output node's required `channel_value` input. Nothing fills the channel
    /// from the boundary body: with nothing connected the channel cannot be resolved
    /// (code 3).
    pub fn boundary_sdf_source(&self) -> Result<NodeId, VolumeError> {
        let node = self
            .primary
            .output_node(GraphOutputNodeTypes::BoundarySdf)
            .ok_or(VolumeError::Internal(
                "boundary_sdf_source: the primary graph has no BoundarySDF output node",
            ))?;
        let input = node.input_pins().first().ok_or(VolumeError::Internal(
            "boundary_sdf_source: the output node has no input pin",
        ))?;
        let pin = input.pin_ref(GraphTypes::Primary);
        match self.primary.connectors().iter().find(|c| c.target == pin) {
            Some(connector) => Ok(connector.source.node),
            None => Err(VolumeError::MissingRequiredInput),
        }
    }

    /// Sets (or replaces) an occurrence's current transform in the document. Transform
    /// references pick the new value up at the next [`Self::recompute`].
    pub fn set_occurrence_transform(&mut self, occurrence: &str, transform: Matrix4) {
        match self.occurrences.iter_mut().find(|e| e.id == occurrence) {
            Some(entry) => entry.transform = transform,
            None => self.occurrences.push(OccurrenceEntry {
                id: occurrence.to_owned(),
                transform,
            }),
        }
    }

    /// The occurrence's current transform in the document, if the occurrence exists.
    #[must_use]
    pub fn occurrence_transform(&self, occurrence: &str) -> Option<&Matrix4> {
        self.occurrences
            .iter()
            .find(|e| e.id == occurrence)
            .map(|e| &e.transform)
    }

    /// Deletes an occurrence from the document. True when it existed. Transform references
    /// to it keep their last copy.
    pub fn remove_occurrence(&mut self, occurrence: &str) -> bool {
        let before = self.occurrences.len();
        self.occurrences.retain(|e| e.id != occurrence);
        self.occurrences.len() != before
    }

    /// The `value` setter of a transform-reference property: stores the occurrence with a
    /// copy of its current transform. Null, or an argument that is not an occurrence of the
    /// document, clears the reference. Fails with code 3 when the edit preconditions fail or
    /// the node or property does not exist.
    pub fn set_transform_reference(
        &mut self,
        graph_type: GraphTypes,
        node: NodeId,
        property: &str,
        occurrence: Option<&str>,
    ) -> Result<(), VolumeError> {
        let ctx = self.edit_context();
        ctx.check()?;
        let value = occurrence.and_then(|id| self.occurrence_transform(id).map(|m| (id, *m)));
        let graph = match graph_type {
            GraphTypes::Primary => &mut self.primary,
            GraphTypes::Cell => &mut self.cell,
        };
        let Some(NodePropertyValue::TransformRef(t)) = graph
            .node_by_id_mut(node)
            .and_then(|n| n.properties_mut().value_mut(property))
        else {
            return Err(VolumeError::InvalidParameter("property"));
        };
        t.set_value(value, &ctx)
    }

    /// Recomputes the feature: every transform reference whose occurrence still exists takes
    /// the occurrence's current transform when it differs from the stored copy at six
    /// significant digits; a reference to a deleted occurrence keeps its copy.
    pub fn recompute(&mut self) {
        let occurrences = &self.occurrences;
        for graph in [&mut self.primary, &mut self.cell] {
            for id in graph.nodes().iter().map(|n| n.id()).collect::<Vec<_>>() {
                let node = graph.node_by_id_mut(id).expect("listed node");
                let names: Vec<String> = (0..node.properties().count())
                    .filter_map(|i| node.properties().item(i))
                    .filter(|p| matches!(p.value, NodePropertyValue::TransformRef(_)))
                    .map(|p| p.name.clone())
                    .collect();
                for name in names {
                    let Some(NodePropertyValue::TransformRef(t)) =
                        node.properties_mut().value_mut(&name)
                    else {
                        continue;
                    };
                    let Some(entry) = t
                        .occurrence()
                        .and_then(|o| occurrences.iter().find(|e| e.id == o))
                    else {
                        continue;
                    };
                    if t.transform().map(rounded) != Some(rounded(&entry.transform)) {
                        t.refresh(entry.transform);
                    }
                }
            }
        }
    }

    /// `createSampler`: while a client still holds the sampler this returns, the same
    /// sampler (with its points) is returned again; once every client released it, a fresh
    /// sampler with no points (rank 0). Code 4 once the model is deleted.
    pub fn create_sampler(model: &SharedModel) -> Result<SharedSampler, VolumeError> {
        let mut guard = model
            .write()
            .map_err(|_| VolumeError::Unexpected("the model lock is poisoned"))?;
        guard.live()?;
        if let Some(sampler) = guard.sampler.upgrade() {
            return Ok(sampler);
        }
        let sampler = Arc::new(Mutex::new(VolumetricSampler::new(model)));
        guard.sampler = Arc::downgrade(&sampler);
        Ok(sampler)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::VolumeErrorCode;
    use crate::refstore::BoundingBoxOut;
    use crate::timeline::EditContext;
    use cw_math::Vector3;

    /// The test handler: a minimal custom-SDF-callback implementation.
    struct NullHandler;

    impl CustomSDFCallbackEventHandler for NullHandler {
        fn bounding_box(&self, _bbox_out: &mut BoundingBoxOut) -> bool {
            false
        }

        fn signed_distance_at(&self, _x: f64, _y: f64, _z: f64) -> f64 {
            0.0
        }
    }

    #[test]
    fn both_graphs_always_exist() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        // Neither density channel is fed: the derived type is 0 whatever the stored terms.
        assert_eq!(model.model_type().unwrap(), VolFieldModelType::Empty);
        assert_eq!(model.level_set_terms(), (true, false));
        // Both graphs exist with their channel nodes (eight primary, three cell).
        assert_eq!(
            model.get_graph(GraphTypes::Primary).unwrap().node_count(),
            8
        );
        assert_eq!(model.get_graph(GraphTypes::Cell).unwrap().node_count(), 3);
        assert!(
            model
                .get_graph(GraphTypes::Primary)
                .unwrap()
                .output_node(GraphOutputNodeTypes::BoundarySdf)
                .is_some()
        );
        assert!(
            model
                .get_graph(GraphTypes::Cell)
                .unwrap()
                .output_node(GraphOutputNodeTypes::CellLatticeShape)
                .is_some()
        );
    }

    #[test]
    fn register_duplicate_id_silently_rebinds_and_returns_true() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let first: Arc<dyn CustomSDFCallbackEventHandler> = Arc::new(NullHandler);
        let second: Arc<dyn CustomSDFCallbackEventHandler> = Arc::new(NullHandler);
        // The call returns true and only fails through internal errors (code 2).
        assert!(
            model
                .register_custom_sdf_callback("cb", first.clone())
                .unwrap()
        );
        // Crate behaviour: re-registering an id succeeds and one id stays registered.
        assert!(
            model
                .register_custom_sdf_callback("cb", second.clone())
                .unwrap()
        );
        assert_eq!(model.ref_store().len(), 1);
        assert_eq!(model.ref_store().ids(), vec!["cb"]);
        // Crate behaviour: the new handler replaced the old one.
        let found = model.ref_store().get("cb").unwrap();
        assert!(Arc::ptr_eq(found, &second));
    }

    #[test]
    fn register_has_no_timeline_precondition() {
        // Registration is per model and has no timeline-marker precondition: a blocked
        // marker (marker elsewhere, or a model-feature owner) does not refuse it.
        let mut model = VolFieldModel::new(VolFieldModelType::Textured);
        model.set_marker(TimelineMarkerState::Elsewhere);
        assert!(
            model
                .register_custom_sdf_callback("cb", Arc::new(NullHandler))
                .unwrap()
        );
        model.set_owner(FeatureOwner::VolumetricModelFeature);
        assert!(
            model
                .register_custom_sdf_callback("cb2", Arc::new(NullHandler))
                .unwrap()
        );
        assert_eq!(model.ref_store().len(), 2);
    }

    #[test]
    fn unregister_unknown_id_is_false_not_an_error() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        model
            .register_custom_sdf_callback("cb", Arc::new(NullHandler))
            .unwrap();
        // True when an entry existed and was removed.
        assert!(model.unregister_custom_sdf_callback("cb").unwrap());
        assert!(model.ref_store().is_empty());
        // False for an unknown id — not an error.
        assert!(!model.unregister_custom_sdf_callback("cb").unwrap());
        assert!(!model.unregister_custom_sdf_callback("never").unwrap());
    }

    #[test]
    fn effective_visibility_combines_the_three_bulbs() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        // Visible only when the model's bulb, the Bodies-folder bulb and the component
        // bulb are all on.
        assert!(model.is_visible(true, true));
        assert!(!model.is_visible(false, true));
        assert!(!model.is_visible(true, false));
        model.set_light_bulb_on(false).unwrap();
        assert!(!model.is_light_bulb_on().unwrap());
        assert!(!model.is_visible(true, true));
        model.set_light_bulb_on(true).unwrap();
        assert!(model.is_light_bulb_on().unwrap());
        assert!(model.is_visible(true, true));
    }

    fn body(occurrence: Option<&str>) -> BoundaryBody {
        BoundaryBody {
            object_path: "body-1".to_owned(),
            kind: GeometryKind::BRepBody,
            bounds: BoundingBox3::new(
                cw_math::Point3::new(0.0, 0.0, 0.0),
                cw_math::Point3::new(1.0, 2.0, 3.0),
            ),
            occurrence: occurrence.map(str::to_owned),
        }
    }

    #[test]
    fn boundary_body_and_component_handles_roundtrip() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        assert_eq!(model.boundary_body().unwrap(), None);
        assert_eq!(model.parent_component().unwrap(), None);
        // No body is code 2; a body of another kind is code 3; neither changes anything.
        let err = model.set_boundary_body(None).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::InternalValidationError);
        let face = BoundaryBody {
            kind: GeometryKind::BRepFace,
            ..body(None)
        };
        let err = model.set_boundary_body(Some(&face)).unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        assert_eq!(model.boundary_body().unwrap(), None);
        assert!(model.bounds().is_none());
        model.set_boundary_body(Some(&body(None))).unwrap();
        model.set_parent_component(Some("comp-1"));
        assert_eq!(model.boundary_body().unwrap(), Some("body-1"));
        assert_eq!(model.parent_component().unwrap(), Some("comp-1"));
        model.set_parent_component(None);
        assert_eq!(model.parent_component().unwrap(), None);
    }

    #[test]
    fn boundary_body_with_the_channel_unconnected_sets_only_the_bounds() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        model.set_occurrence_transform(
            "o1",
            Matrix4::from_translation(Vector3::new(10.0, 0.0, 0.0)),
        );
        model.set_boundary_body(Some(&body(Some("o1")))).unwrap();
        let b = model.bounds().unwrap();
        assert_eq!(b.min, cw_math::Point3::new(10.0, 0.0, 0.0));
        assert_eq!(b.max, cw_math::Point3::new(11.0, 2.0, 3.0));
        // Nothing fills the channel.
        assert_eq!(
            model.boundary_sdf_source().unwrap_err(),
            VolumeError::MissingRequiredInput
        );
        assert_eq!(
            model.get_graph(GraphTypes::Primary).unwrap().node_count(),
            8
        );
    }

    /// Connects a node's output 0 to the boundary_sdf channel.
    fn feed_boundary(model: &mut VolFieldModel, id: NodeId) {
        let ctx = EditContext::editable();
        let g = model.get_graph_mut(GraphTypes::Primary).unwrap();
        let target = g
            .output_node(GraphOutputNodeTypes::BoundarySdf)
            .unwrap()
            .input_pins()[0]
            .pin_ref(GraphTypes::Primary);
        let source = g.node_by_id(id).unwrap().output_pins()[0].pin_ref(GraphTypes::Primary);
        g.connect(source, target, &ctx).unwrap();
    }

    #[test]
    fn boundary_body_repoints_nodes_that_reference_it() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let ctx = EditContext::editable();
        let r = model
            .get_graph_mut(GraphTypes::Primary)
            .unwrap()
            .add_node(Some("r"), Some("ReferencedGeometrySDF"), &ctx)
            .unwrap()
            .id();
        if let Some(NodePropertyValue::Geometry(g)) = model
            .get_graph_mut(GraphTypes::Primary)
            .unwrap()
            .node_by_id_mut(r)
            .unwrap()
            .properties_mut()
            .value_mut("geometry")
        {
            g.set_value(
                &[crate::properties::GeometryEntity {
                    kind: 0,
                    object_path: "body-1".to_owned(),
                    context_resolves: true,
                }],
                &ctx,
            )
            .unwrap();
        }
        feed_boundary(&mut model, r);
        let placement = Matrix4::from_translation(Vector3::new(0.0, 0.0, 5.0));
        model.set_occurrence_transform("o1", placement);
        model.set_boundary_body(Some(&body(Some("o1")))).unwrap();
        // The same node still feeds the channel; its source reference is the occurrence.
        assert_eq!(model.boundary_sdf_source().unwrap(), r);
        let source_ref = |model: &VolFieldModel| match &model
            .get_graph(GraphTypes::Primary)
            .unwrap()
            .node_by_id(r)
            .unwrap()
            .properties()
            .item_by_name("source tfm ref")
            .unwrap()
            .value
        {
            NodePropertyValue::TransformRef(t) => {
                (t.occurrence().map(str::to_owned), t.transform().copied())
            }
            _ => unreachable!(),
        };
        assert_eq!(source_ref(&model), (Some("o1".to_owned()), Some(placement)));
        // An identity placement leaves the reference empty.
        model.set_occurrence_transform("o1", Matrix4::IDENTITY);
        model.set_boundary_body(Some(&body(Some("o1")))).unwrap();
        assert_eq!(source_ref(&model), (None, None));
    }

    #[test]
    fn boundary_body_deletes_other_sources_of_the_channel() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let ctx = EditContext::editable();
        let (upstream, c) = {
            let g = model.get_graph_mut(GraphTypes::Primary).unwrap();
            let upstream = g
                .add_node(Some("u"), Some("ConstantScalar"), &ctx)
                .unwrap()
                .id();
            let c = g
                .add_node(Some("c"), Some("FunctionScalarToScalar"), &ctx)
                .unwrap()
                .id();
            let src = g.node_by_id(upstream).unwrap().output_pins()[0].pin_ref(GraphTypes::Primary);
            let dst = g.node_by_id(c).unwrap().input_pins()[0].pin_ref(GraphTypes::Primary);
            g.connect(src, dst, &ctx).unwrap();
            (upstream, c)
        };
        feed_boundary(&mut model, c);
        model.set_boundary_body(Some(&body(None))).unwrap();
        let g = model.get_graph(GraphTypes::Primary).unwrap();
        // The direct source is deleted with its connectors; the node above it stays.
        assert!(g.node_by_id(c).is_none());
        assert!(g.node_by_id(upstream).is_some());
        assert!(g.connectors().is_empty());
        assert_eq!(
            model.boundary_sdf_source().unwrap_err(),
            VolumeError::MissingRequiredInput
        );
    }

    #[test]
    fn edit_context_tracks_owner_and_marker() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        // The fresh model is in the editable state.
        assert_eq!(model.edit_context(), EditContext::editable());
        // The owner and marker follow the custom-feature association and the design's marker.
        model.set_marker(TimelineMarkerState::Elsewhere);
        assert_eq!(model.edit_context(), EditContext::blocked());
        model.set_marker(TimelineMarkerState::ImmediatelyAfterCustomFeature);
        assert_eq!(model.edit_context(), EditContext::editable());
        // Without a custom feature the marker cannot sit after it; the feature check fails
        // first.
        model.set_owner(FeatureOwner::VolumetricModelFeature);
        assert!(!model.owner().is_editable_owner());
        assert_eq!(model.marker(), TimelineMarkerState::Elsewhere);
        assert_eq!(
            model.edit_context().check().unwrap_err(),
            VolumeError::NoCustomFeature
        );
    }

    #[test]
    fn can_evaluate_checks_one_graph() {
        // A fresh lattice model: the lattice channels' required inputs are unconnected.
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        assert!(!model.can_evaluate(GraphTypes::Primary));
        assert!(!model.can_evaluate(GraphTypes::Cell));
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let ctx = EditContext::editable();
        {
            let primary = model.get_graph_mut(GraphTypes::Primary).unwrap();
            let density_src = primary
                .add_node(Some("d"), Some("ConstantScalar"), &ctx)
                .unwrap();
            let coords_src = primary
                .add_node(Some("c"), Some("ConstantVector"), &ctx)
                .unwrap();
            let density_out = primary
                .output_node(GraphOutputNodeTypes::LatticeDensity)
                .unwrap()
                .input_pins()[0]
                .pin_ref(GraphTypes::Primary);
            let coords_out = primary
                .output_node(GraphOutputNodeTypes::LatticeCoordinates)
                .unwrap()
                .input_pins()[0]
                .pin_ref(GraphTypes::Primary);
            primary
                .connect(
                    density_src.output_pins()[0].pin_ref(GraphTypes::Primary),
                    density_out,
                    &ctx,
                )
                .unwrap();
            primary
                .connect(
                    coords_src.output_pins()[0].pin_ref(GraphTypes::Primary),
                    coords_out,
                    &ctx,
                )
                .unwrap();
        }
        assert!(model.can_evaluate(GraphTypes::Primary));
        assert!(!model.can_evaluate(GraphTypes::Cell));
        {
            let cell = model.get_graph_mut(GraphTypes::Cell).unwrap();
            let shape_src = cell
                .add_node(Some("s"), Some("ConstantScalar"), &ctx)
                .unwrap();
            let shape_out = cell
                .output_node(GraphOutputNodeTypes::CellLatticeShape)
                .unwrap()
                .input_pins()[0]
                .pin_ref(GraphTypes::Cell);
            cell.connect(
                shape_src.output_pins()[0].pin_ref(GraphTypes::Cell),
                shape_out,
                &ctx,
            )
            .unwrap();
        }
        assert!(model.can_evaluate(GraphTypes::Cell));
    }

    #[test]
    fn boundary_sdf_source_without_a_source_fails_code_3() {
        // Nothing fills the boundary channel from the boundary body.
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        let err = model.boundary_sdf_source().unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
    }

    #[test]
    fn boundary_sdf_source_resolves_the_feeding_node() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let ctx = EditContext::editable();
        let src = model
            .get_graph_mut(GraphTypes::Primary)
            .unwrap()
            .add_node(Some("sphere"), Some("SphereSDF"), &ctx)
            .unwrap()
            .id();
        let src_out = model
            .get_graph(GraphTypes::Primary)
            .unwrap()
            .node_by_id(src)
            .unwrap()
            .output_pins()[0]
            .pin_ref(GraphTypes::Primary);
        let boundary_in = model
            .get_graph(GraphTypes::Primary)
            .unwrap()
            .output_node(GraphOutputNodeTypes::BoundarySdf)
            .unwrap()
            .input_pins()[0]
            .pin_ref(GraphTypes::Primary);
        model
            .get_graph_mut(GraphTypes::Primary)
            .unwrap()
            .connect(src_out, boundary_in, &ctx)
            .unwrap();
        assert_eq!(model.boundary_sdf_source().unwrap(), src);
    }

    /// `d = x + 10·y`.
    struct XHandler;

    impl CustomSDFCallbackEventHandler for XHandler {
        fn bounding_box(&self, _bbox_out: &mut BoundingBoxOut) -> bool {
            false
        }

        fn signed_distance_at(&self, x: f64, y: f64, _z: f64) -> f64 {
            x + 10.0 * y
        }
    }

    /// A lattice model with a ReferencedGeometrySDF on the custom SDF `d = x + 10·y`;
    /// returns the model and the node.
    fn referenced_model() -> (VolFieldModel, NodeId) {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        model
            .register_custom_sdf_callback("cb", Arc::new(XHandler))
            .unwrap();
        let ctx = EditContext::editable();
        let r = model
            .get_graph_mut(GraphTypes::Primary)
            .unwrap()
            .add_node(Some("r"), Some("ReferencedGeometrySDF"), &ctx)
            .unwrap()
            .id();
        if let Some(NodePropertyValue::Geometry(g)) = model
            .get_graph_mut(GraphTypes::Primary)
            .unwrap()
            .node_by_id_mut(r)
            .unwrap()
            .properties_mut()
            .value_mut("geometry")
        {
            g.set_custom_sdf_callback_id(Some("cb"), &ctx).unwrap();
        }
        (model, r)
    }

    fn sdf_at_origin(model: &VolFieldModel, r: NodeId) -> f64 {
        let graph = model.get_graph(GraphTypes::Primary).unwrap();
        let pin = graph.pin_handle(r, false, 0);
        crate::evaluator::evaluate_pin(
            graph,
            pin,
            crate::types::Vector3D::ZERO,
            &model.reference_env(),
        )
        .unwrap()
        .as_scalar()
        .unwrap()
    }

    #[test]
    fn transform_references_pick_up_moves_at_recompute() {
        let (mut model, r) = referenced_model();
        model
            .set_occurrence_transform("o1", Matrix4::from_translation(Vector3::new(1.0, 0.0, 0.0)));
        model
            .set_transform_reference(GraphTypes::Primary, r, "source tfm ref", Some("o1"))
            .unwrap();
        assert_eq!(sdf_at_origin(&model, r), 1.0);
        // A move is not seen before the next recompute.
        model
            .set_occurrence_transform("o1", Matrix4::from_translation(Vector3::new(5.0, 0.0, 0.0)));
        assert_eq!(sdf_at_origin(&model, r), 1.0);
        model.recompute();
        assert_eq!(sdf_at_origin(&model, r), 5.0);
        // A deleted occurrence keeps the last copy.
        assert!(model.remove_occurrence("o1"));
        assert!(!model.remove_occurrence("o1"));
        model.recompute();
        assert_eq!(sdf_at_origin(&model, r), 5.0);
        // A move below six significant digits is not picked up.
        model
            .set_occurrence_transform("o2", Matrix4::from_translation(Vector3::new(1.0, 0.0, 0.0)));
        model
            .set_transform_reference(GraphTypes::Primary, r, "source tfm ref", Some("o2"))
            .unwrap();
        model.set_occurrence_transform(
            "o2",
            Matrix4::from_translation(Vector3::new(1.000_000_1, 0.0, 0.0)),
        );
        model.recompute();
        assert_eq!(sdf_at_origin(&model, r), 1.0);
        // An argument that is not an occurrence clears the reference, as null does.
        model
            .set_transform_reference(GraphTypes::Primary, r, "source tfm ref", Some("nope"))
            .unwrap();
        assert_eq!(sdf_at_origin(&model, r), 0.0);
        model
            .set_transform_reference(GraphTypes::Primary, r, "source tfm ref", Some("o2"))
            .unwrap();
        // Setting the reference again copies the occurrence's current transform.
        assert_eq!(sdf_at_origin(&model, r), 1.000_000_1);
        model
            .set_transform_reference(GraphTypes::Primary, r, "source tfm ref", None)
            .unwrap();
        assert_eq!(sdf_at_origin(&model, r), 0.0);
        // A blocked marker refuses the clear too.
        model
            .set_occurrence_transform("o2", Matrix4::from_translation(Vector3::new(1.0, 0.0, 0.0)));
        model
            .set_transform_reference(GraphTypes::Primary, r, "source tfm ref", Some("o2"))
            .unwrap();
        model.set_marker(TimelineMarkerState::Elsewhere);
        let err = model
            .set_transform_reference(GraphTypes::Primary, r, "source tfm ref", None)
            .unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        model.set_marker(TimelineMarkerState::ImmediatelyAfterCustomFeature);
        assert_eq!(sdf_at_origin(&model, r), 1.0);
    }

    #[test]
    fn target_reference_maps_back_by_its_inverse() {
        let (mut model, r) = referenced_model();
        model.set_occurrence_transform("s", Matrix4::from_translation(Vector3::new(1.0, 0.0, 0.0)));
        // A 90° rotation about z.
        let rz = Matrix4::from_rows([
            [0.0, -1.0, 0.0, 0.0],
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        model.set_occurrence_transform("t", rz);
        model
            .set_transform_reference(GraphTypes::Primary, r, "source tfm ref", Some("s"))
            .unwrap();
        model
            .set_transform_reference(GraphTypes::Primary, r, "target tfm ref", Some("t"))
            .unwrap();
        // q = Rz(−90°)·(1, 0, 0) = (0, −1, 0), so d = −10.
        assert!((sdf_at_origin(&model, r) + 10.0).abs() < 1e-14);
    }
}

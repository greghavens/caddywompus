//! `model`: `NaVF::VolFieldModel` — the document model of one volumetric model
//! (section 10.1).
//!
//! The model belongs to one component and holds a **primary graph** and a **cell graph**;
//! both always exist. It carries the model type (`getModelType`), the feature owner and
//! timeline-marker position the edit preconditions read, the light bulb and the effective
//! visibility, the boundary body handle, the [`AvkRefStore`] reference store behind
//! `registerCustomSDFCallback`/`unregisterCustomSDFCallback`, and the occurrence-transform
//! registry the transform-reference property reads at evaluation time (U-81, pinned).
//!
//! `registerCustomSDFCallback` delegates to the reference store: the id is hashed and
//! looked up, an existing entry is reused and the new handler replaces the old one, so a
//! duplicate id silently rebinds and the call returns true. The call has **no
//! timeline-marker precondition** and only fails through internal errors (code 2), which
//! the local model does not produce. `unregisterCustomSDFCallback` returns false for an
//! unknown id — not an error.
//!
//! The boundary body and the parent component are Fusion geometry objects outside this
//! crate's dependency set (cw-math only); they are modelled as opaque handles. The
//! boundary body's axis-aligned bounding box limits rendering, but the sampler takes an
//! explicit bounding box for sampling, so the model never needs to compute it.
//!
//! `createSampler` returns a fresh sampler with no points (rank 0) over this model — see
//! [`sampler`](crate::sampler) for the point set and the evaluation methods.

use std::sync::Arc;

use cw_math::Matrix4;

use crate::error::VolumeError;
use crate::graph::{Graph, NodeId};
use crate::refstore::{AvkRefStore, CustomSDFCallbackEventHandler};
use crate::timeline::{EditContext, FeatureOwner, TimelineMarkerState};
use crate::types::{GraphOutputNodeTypes, GraphTypes, VolFieldModelType};

/// One occurrence's entry in the transform registry: the occurrence id and its current
/// transform.
#[derive(Clone, Debug, PartialEq)]
struct OccurrenceEntry {
    id: String,
    transform: Matrix4,
}

/// `NaVF::VolFieldModel`: the document model of one volumetric model.
#[derive(Clone, Debug)]
pub struct VolFieldModel {
    model_type: VolFieldModelType,
    primary: Graph,
    cell: Graph,
    owner: FeatureOwner,
    marker: TimelineMarkerState,
    light_bulb_on: bool,
    boundary_body: Option<String>,
    parent_component: Option<String>,
    ref_store: AvkRefStore,
    occurrences: Vec<OccurrenceEntry>,
}

impl VolFieldModel {
    /// A fresh model of the given type. Both graphs exist with their built-in output
    /// nodes. The crate's defaults: the light bulb is on, no boundary body, no parent
    /// component, no registered occurrences, and the model belongs to a
    /// `VolumetricCustomFeature` with the timeline marker immediately after it (the
    /// editable state; the original's defaults are not settled).
    #[must_use]
    pub fn new(model_type: VolFieldModelType) -> Self {
        Self {
            model_type,
            primary: Graph::new(GraphTypes::Primary),
            cell: Graph::new(GraphTypes::Cell),
            owner: FeatureOwner::VolumetricCustomFeature,
            marker: TimelineMarkerState::ImmediatelyAfterCustomFeature,
            light_bulb_on: true,
            boundary_body: None,
            parent_component: None,
            ref_store: AvkRefStore::new(),
            occurrences: Vec::new(),
        }
    }

    /// `getModelType`.
    #[must_use]
    pub fn model_type(&self) -> VolFieldModelType {
        self.model_type
    }

    /// `getGraph(graphType)`: the primary or cell graph. Both always exist.
    #[must_use]
    pub fn get_graph(&self, graph_type: GraphTypes) -> &Graph {
        match graph_type {
            GraphTypes::Primary => &self.primary,
            GraphTypes::Cell => &self.cell,
        }
    }

    /// Mutable access to one graph, for the edit flow (every mutator takes an
    /// [`EditContext`]).
    pub fn get_graph_mut(&mut self, graph_type: GraphTypes) -> &mut Graph {
        match graph_type {
            GraphTypes::Primary => &mut self.primary,
            GraphTypes::Cell => &mut self.cell,
        }
    }

    /// The two graphs as a slice, for [`crate::graph::can_evaluate_graph`].
    #[must_use]
    pub fn graphs(&self) -> [&Graph; 2] {
        [&self.primary, &self.cell]
    }

    /// The feature the model belongs to: a `VolumetricCustomFeature` (editable through the
    /// API) or a `VolumetricModelFeature` (never editable).
    #[must_use]
    pub fn owner(&self) -> FeatureOwner {
        self.owner
    }

    /// Sets the feature owner (the host keeps this in sync with the document).
    pub fn set_owner(&mut self, owner: FeatureOwner) {
        self.owner = owner;
    }

    /// Where the timeline marker sits relative to the owning feature.
    #[must_use]
    pub fn marker(&self) -> TimelineMarkerState {
        self.marker
    }

    /// Sets the timeline-marker position (the host keeps this in sync).
    pub fn set_marker(&mut self, marker: TimelineMarkerState) {
        self.marker = marker;
    }

    /// The edit-precondition inputs bundled: the model's owner and marker. Every gated
    /// operation the host runs on this model takes the result.
    #[must_use]
    pub fn edit_context(&self) -> EditContext {
        EditContext {
            owner: self.owner,
            marker: self.marker,
        }
    }

    /// `isLightBulbOn`.
    #[must_use]
    pub fn is_light_bulb_on(&self) -> bool {
        self.light_bulb_on
    }

    /// The `isLightBulbOn` setter.
    pub fn set_light_bulb_on(&mut self, on: bool) {
        self.light_bulb_on = on;
    }

    /// `isVisible`: effective visibility combines the model's bulb with the Bodies-folder
    /// and component bulbs — the model is visible only when all three are on.
    #[must_use]
    pub fn is_visible(&self, bodies_folder_bulb: bool, component_bulb: bool) -> bool {
        self.light_bulb_on && bodies_folder_bulb && component_bulb
    }

    /// The opaque handle of the main boundary body (B-Rep or mesh), if any. Rendering is
    /// limited to the axis-aligned bounding box of this body; the crate stores the handle
    /// without resolving it.
    #[must_use]
    pub fn boundary_body(&self) -> Option<&str> {
        self.boundary_body.as_deref()
    }

    /// Sets the boundary-body handle (null clears it).
    pub fn set_boundary_body(&mut self, handle: Option<&str>) {
        self.boundary_body = handle.map(str::to_owned);
    }

    /// The opaque handle of the parent component, if any.
    #[must_use]
    pub fn parent_component(&self) -> Option<&str> {
        self.parent_component.as_deref()
    }

    /// Sets the parent-component handle (null clears it).
    pub fn set_parent_component(&mut self, handle: Option<&str>) {
        self.parent_component = handle.map(str::to_owned);
    }

    /// The model's reference store.
    #[must_use]
    pub fn ref_store(&self) -> &AvkRefStore {
        &self.ref_store
    }

    /// Mutable access to the reference store.
    pub fn ref_store_mut(&mut self) -> &mut AvkRefStore {
        &mut self.ref_store
    }

    /// `registerCustomSDFCallback(id, callback)`: registers a client-implemented SDF
    /// provider under the id in the model's reference store. A duplicate id **silently
    /// rebinds** — the existing entry is reused and the new handler replaces the old one —
    /// and the call returns true. The raw API stores a non-owning raw pointer, so the
    /// client must keep the handler alive until it is unregistered (modelled by the
    /// `'static` handler bound). Registration is per model, not global, and this method
    /// has **no timeline-marker precondition**; it only fails through internal errors
    /// (code 2), which the local model does not produce.
    pub fn register_custom_sdf_callback(
        &mut self,
        id: &str,
        handler: Arc<dyn CustomSDFCallbackEventHandler>,
    ) -> Result<bool, VolumeError> {
        self.ref_store.ensure_ref_from_custom_callback(id, handler)
    }

    /// `unregisterCustomSDFCallback(id)`: true when an entry with that id existed and was
    /// removed, **false for an unknown id** (not an error).
    pub fn unregister_custom_sdf_callback(&mut self, id: &str) -> bool {
        self.ref_store.remove_ref_from_custom_callback(id)
    }

    /// `canEvaluateGraph`: runs the recursive input check of section 10.3 over both graphs
    /// with this model's type. The required channels can span both graphs.
    pub fn can_evaluate(&self) -> Result<bool, VolumeError> {
        Graph::can_evaluate_graph(&self.graphs(), self.model_type)
    }

    /// The structural source of the boundary SDF channel: the node whose output feeds the
    /// BoundarySDF output node's required `channel_value` input.
    ///
    /// Settled in the crate (UNCERTAIN item 16): **nothing synthesizes the boundary from
    /// the boundary body** — when nothing is connected to the BoundarySDF output node, the
    /// evaluation fails with code 3 ([`VolumeError::MissingRequiredInput`], the required
    /// input is unconnected). Open (pinned): whether Fusion fills `boundary_sdf` from the
    /// boundary body's own SDF in that case.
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

    /// Sets (or replaces) an occurrence's current transform. The host calls this when an
    /// occurrence moves; the registry stores the transform as the occurrence's current
    /// value, which transform-reference nodes read at evaluation time.
    pub fn set_occurrence_transform(&mut self, occurrence: &str, transform: Matrix4) {
        match self.occurrences.iter_mut().find(|e| e.id == occurrence) {
            Some(entry) => entry.transform = transform,
            None => self.occurrences.push(OccurrenceEntry {
                id: occurrence.to_owned(),
                transform,
            }),
        }
    }

    /// The occurrence's current transform — what a transform-reference node reads at
    /// evaluation time (U-81: the crate reads the occurrence's current transform at
    /// evaluation time; when an evaluation picks up an occurrence move and what happens
    /// if the occurrence is deleted are open, pinned). `None` for an unknown or removed
    /// occurrence.
    #[must_use]
    pub fn occurrence_transform(&self, occurrence: &str) -> Option<&Matrix4> {
        self.occurrences
            .iter()
            .find(|e| e.id == occurrence)
            .map(|e| &e.transform)
    }

    /// Removes an occurrence from the registry (the crate's model of deletion: the
    /// occurrence is unknown afterwards). True when an entry existed and was removed,
    /// false for an unknown id.
    pub fn remove_occurrence(&mut self, occurrence: &str) -> bool {
        let before = self.occurrences.len();
        self.occurrences.retain(|e| e.id != occurrence);
        self.occurrences.len() != before
    }

    /// `createSampler`: a fresh sampler over this model — no points, rank 0. The sampler
    /// borrows the model, so it can never be created without one (the original's missing-
    /// model failure, code 2, is unrepresentable in Rust).
    #[must_use]
    pub fn create_sampler(&self) -> crate::sampler::VolumetricSampler<'_> {
        crate::sampler::VolumetricSampler::new(self)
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
        assert_eq!(model.model_type(), VolFieldModelType::Lattice);
        // Both graphs exist with their built-in output nodes (six primary, two cell).
        assert_eq!(model.get_graph(GraphTypes::Primary).node_count(), 6);
        assert_eq!(model.get_graph(GraphTypes::Cell).node_count(), 2);
        assert!(
            model
                .get_graph(GraphTypes::Primary)
                .output_node(GraphOutputNodeTypes::BoundarySdf)
                .is_some()
        );
        assert!(
            model
                .get_graph(GraphTypes::Cell)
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
        // A duplicate id silently rebinds: the entry is reused, one id stays registered.
        assert!(
            model
                .register_custom_sdf_callback("cb", second.clone())
                .unwrap()
        );
        assert_eq!(model.ref_store().len(), 1);
        assert_eq!(model.ref_store().ids(), vec!["cb"]);
        // The new handler replaced the old one on the entry.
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
        assert!(model.unregister_custom_sdf_callback("cb"));
        assert!(model.ref_store().is_empty());
        // False for an unknown id — not an error.
        assert!(!model.unregister_custom_sdf_callback("cb"));
        assert!(!model.unregister_custom_sdf_callback("never"));
    }

    #[test]
    fn effective_visibility_combines_the_three_bulbs() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        // Visible only when the model's bulb, the Bodies-folder bulb and the component
        // bulb are all on.
        assert!(model.is_visible(true, true));
        assert!(!model.is_visible(false, true));
        assert!(!model.is_visible(true, false));
        model.set_light_bulb_on(false);
        assert!(!model.is_light_bulb_on());
        assert!(!model.is_visible(true, true));
        model.set_light_bulb_on(true);
        assert!(model.is_light_bulb_on());
        assert!(model.is_visible(true, true));
    }

    #[test]
    fn boundary_body_and_component_handles_roundtrip() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        assert_eq!(model.boundary_body(), None);
        assert_eq!(model.parent_component(), None);
        model.set_boundary_body(Some("body-1"));
        model.set_parent_component(Some("comp-1"));
        assert_eq!(model.boundary_body(), Some("body-1"));
        assert_eq!(model.parent_component(), Some("comp-1"));
        // Null clears the handles.
        model.set_boundary_body(None);
        assert_eq!(model.boundary_body(), None);
    }

    #[test]
    fn edit_context_tracks_owner_and_marker() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        // The fresh model is in the editable state.
        assert_eq!(model.edit_context(), EditContext::editable());
        // The host keeps the owner and marker in sync; the gate reads them.
        model.set_marker(TimelineMarkerState::Elsewhere);
        assert_eq!(model.edit_context(), EditContext::blocked());
        model.set_marker(TimelineMarkerState::ImmediatelyAfterCustomFeature);
        model.set_owner(FeatureOwner::VolumetricModelFeature);
        assert_eq!(model.edit_context(), EditContext::model_feature());
        assert!(!model.owner().is_editable_owner());
    }

    #[test]
    fn can_evaluate_delegates_to_the_graph_check() {
        // A lattice model needs the lattice density, lattice coordinates and cell lattice
        // shape channels; an empty graph fails the required-input walk with code 3.
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        let err = model.can_evaluate().unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        assert_eq!(err, VolumeError::MissingRequiredInput);
        // Wire the three required channels and the check passes.
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let ctx = EditContext::editable();
        {
            let primary = model.get_graph_mut(GraphTypes::Primary);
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
        {
            let cell = model.get_graph_mut(GraphTypes::Cell);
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
        assert!(model.can_evaluate().unwrap());
    }

    #[test]
    fn boundary_sdf_source_without_a_source_fails_code_3() {
        // Settled (item 16): nothing synthesizes the boundary from the boundary body —
        // with nothing connected to the BoundarySDF output node, evaluation fails with
        // code 3 (the required input is unconnected).
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        let err = model.boundary_sdf_source().unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        assert_eq!(err, VolumeError::MissingRequiredInput);
    }

    #[test]
    fn boundary_sdf_source_resolves_the_feeding_node() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        let ctx = EditContext::editable();
        let src = model
            .get_graph_mut(GraphTypes::Primary)
            .add_node(Some("sphere"), Some("SphereSDF"), &ctx)
            .unwrap()
            .id();
        let src_out = model
            .get_graph(GraphTypes::Primary)
            .node_by_id(src)
            .unwrap()
            .output_pins()[0]
            .pin_ref(GraphTypes::Primary);
        let boundary_in = model
            .get_graph(GraphTypes::Primary)
            .output_node(GraphOutputNodeTypes::BoundarySdf)
            .unwrap()
            .input_pins()[0]
            .pin_ref(GraphTypes::Primary);
        model
            .get_graph_mut(GraphTypes::Primary)
            .connect(src_out, boundary_in, &ctx)
            .unwrap();
        assert_eq!(model.boundary_sdf_source().unwrap(), src);
    }

    #[test]
    fn occurrence_transform_is_read_at_evaluation_time() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        // An unknown occurrence has no transform.
        assert!(model.occurrence_transform("o1").is_none());
        // Register an occurrence's transform.
        let t1 = Matrix4::from_translation(Vector3::new(1.0, 2.0, 3.0));
        model.set_occurrence_transform("o1", t1);
        assert_eq!(model.occurrence_transform("o1"), Some(&t1));
        // An occurrence move updates the registry; evaluation reads the current value.
        let t2 = Matrix4::from_translation(Vector3::new(4.0, 5.0, 6.0));
        model.set_occurrence_transform("o1", t2);
        assert_eq!(model.occurrence_transform("o1"), Some(&t2));
        // Removing the occurrence leaves it unknown afterwards.
        assert!(model.remove_occurrence("o1"));
        assert!(!model.remove_occurrence("o1"));
        assert!(model.occurrence_transform("o1").is_none());
    }

    // --- UNCERTAIN pins (ignored; differential confirmation) -------------------------------

    /// U-81 (item 9): the pickup mechanism is settled; the eval-time behaviour stands.
    /// Settled (2026-12-21, decompiled): occurrence transforms are not read live at
    /// evaluation. `DcVolFieldCustomModel::compute` (0x1800_7ab10) revalidates the
    /// transform-ref list (field 0x2b0) via `updateTransformRef` (0x1800_7d030) — an
    /// FNV-1a map lookup of the stored old UUID (offsets 0xc8/0xd0), empty path → false —
    /// then `AvkRefStore::ensureRefFromObjectPath` (0x1800_54820), which requires the path
    /// leaf to be a live `Ns::Entity` (vtable +0x10 and `PassiveRefBase::isNull`, else a
    /// nil UUID), revalidated via `AvkRefWrapper::isAvkRefUpToDate`; geometry refs (field
    /// 0x270) go through `updateGeometryRef`, then `VolFieldModel::onGraphChanged(true,
    /// false)`. Without a volumetric model: "No volumetric model found. A
    /// VolumetricModelFeature must precede this feature." Moves are therefore picked up at
    /// the design-capture recompute boundary, and a deleted occurrence fails the liveness
    /// check (`getTransformRefForAvkUuid` 0x1800_7b990 yields an empty ObjectPath). The
    /// transaction path (`setTransformReference` 0x1800_ea550, `onExecute` 0x1800_e8cc0)
    /// fails a null model ref with "Custom model is not available for transform reference
    /// update." and throws code 3 on a request error. Open: what evaluation does with a
    /// nil/stale ref, and the exact timing of a move pickup relative to a given evaluation.
    /// The crate reads the occurrence's current transform at evaluation time and a removed
    /// occurrence is unknown. Compare against Fusion: move an occurrence between two
    /// evaluations and check when the new transform is picked up, then delete the
    /// occurrence and check what evaluation does.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn uncertain_transform_reference() {
        let mut model = VolFieldModel::new(VolFieldModelType::Lattice);
        // Settled part: the registry stores the current transform and evaluation reads it.
        let t1 = Matrix4::from_translation(Vector3::new(1.0, 0.0, 0.0));
        model.set_occurrence_transform("o1", t1);
        assert_eq!(model.occurrence_transform("o1"), Some(&t1));
        // The crate's answer for a removed occurrence: unknown (None).
        assert!(model.remove_occurrence("o1"));
        assert!(model.occurrence_transform("o1").is_none());
        // Open part: when the original picks up a move and what a deleted occurrence does
        // at evaluation time.
    }

    /// Item 16 (structural half): what fills `boundary_sdf` when nothing is connected to
    /// the BoundarySDF output node. Settled in the crate: evaluation fails with code 3
    /// (no synthesis from the boundary body, which would need the geometry crates).
    /// Settled (2026-12-21, decompiled; UNCERTAIN.md item 16): Fusion does wire a
    /// geometry reference into the channel — `setBoundaryBodyDesc` (0x1800_621c0/
    /// 0x1800_66ab0) stores the boundary body as a `GeomRefDesc`, then FUN_18003aed0
    /// validates the reference, checks the `boundary_sdf` channel descriptor, sets the
    /// object path and connects it via `FieldGraph::get_channel`; the body is also fed as
    /// an AvkRef by `updateBoundaryBodyAvkRef` (0x1800_e0d50). Open: the three callers of
    /// FUN_18003aed0 are model-update helpers whose exact trigger is untraced, and the
    /// body's own SDF is computed in the geometry kernel. Compare against Fusion with a
    /// boundary body and an unconnected BoundarySDF output node: evaluate the level set
    /// and check whether the body's SDF fills the channel.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn uncertain_boundary_sdf_source() {
        let model = VolFieldModel::new(VolFieldModelType::Lattice);
        // Settled part: with no source, the crate fails with code 3.
        let err = model.boundary_sdf_source().unwrap_err();
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        // Open part: what the original fills boundary_sdf with in this case.
    }
}

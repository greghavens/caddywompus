//! `feature`: the features a volumetric model is reached through and the design timeline
//! they sit in.
//!
//! A model is created by a **`VolumetricModelFeature`** for a boundary body
//! ([`VolumetricModelFeatures::add`]); no call creates a model outside a feature. A
//! **`VolumetricCustomFeature`** on the same body ([`VolumetricCustomFeatures::add`]) adds no
//! model and changes nothing in the graphs: it is what makes the model editable. Reading the
//! model through the custom feature's [`VolumetricCustomFeature::volumetric_model`] associates
//! that custom feature with the model, replacing any earlier association; reading it through
//! the model feature leaves the association alone. Graph edits then pass the edit
//! preconditions (see [`crate::timeline`]) while the timeline marker sits immediately after the
//! associated custom feature. Both features return the same shared model object.
//!
//! The [`Design`] holds the timeline: features in creation order, each on a timeline entry
//! (features of one group share an entry), and the marker, given as the number of entries
//! before it. A feature is rolled back when the marker sits before its entry; the marker sits
//! immediately after it when it is on the next entry.

use std::sync::{Arc, Mutex, MutexGuard};

use crate::error::VolumeError;
use crate::graph::Graph;
use crate::model::{BoundaryBody, SharedModel, VolFieldModel};
use crate::properties::{GeometryEntity, GeometryKind, NodePropertyValue};
use crate::timeline::EditContext;
use crate::types::{GraphOutputNodeTypes, GraphTypes};

/// The identity of a feature in its design.
pub type FeatureId = u64;

/// One feature of the timeline.
#[derive(Clone, Debug)]
struct FeatureEntry {
    id: FeatureId,
    entry: usize,
}

/// A model created in the design (the document owns it): its boundary body and the model.
#[derive(Debug)]
struct ModelEntry {
    body: String,
    model: SharedModel,
}

#[derive(Debug)]
struct DesignState {
    direct_modelling: bool,
    features: Vec<FeatureEntry>,
    entries: usize,
    marker: usize,
    models: Vec<ModelEntry>,
    custom_bodies: Vec<String>,
    next_id: FeatureId,
}

/// A design: its timeline of features with the marker, and the volumetric models created in
/// it. Cloning shares the design.
#[derive(Clone, Debug)]
pub struct Design(Arc<Mutex<DesignState>>);

impl Design {
    /// A parametric design with an empty timeline.
    #[must_use]
    pub fn new() -> Self {
        Self::with_mode(false)
    }

    /// A direct-modelling design (no timeline is kept for its edits): custom features cannot
    /// be added to it.
    #[must_use]
    pub fn direct_modelling() -> Self {
        Self::with_mode(true)
    }

    fn with_mode(direct_modelling: bool) -> Self {
        Self(Arc::new(Mutex::new(DesignState {
            direct_modelling,
            features: Vec::new(),
            entries: 0,
            marker: 0,
            models: Vec::new(),
            custom_bodies: Vec::new(),
            next_id: 1,
        })))
    }

    fn state(&self) -> MutexGuard<'_, DesignState> {
        self.0
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    /// Adds a feature on a new timeline entry at the end of the timeline; a marker at the end
    /// stays at the end.
    pub fn add_feature(&self) -> FeatureId {
        let mut s = self.state();
        let at_end = s.marker == s.entries;
        let id = s.next_id;
        s.next_id += 1;
        let entry = s.entries;
        s.entries += 1;
        s.features.push(FeatureEntry { id, entry });
        if at_end {
            s.marker = s.entries;
        }
        id
    }

    /// Adds a feature to the timeline entry of `group_of` (a group): it counts as the same
    /// timeline position. `None` when `group_of` is not a feature of this design.
    pub fn add_grouped_feature(&self, group_of: FeatureId) -> Option<FeatureId> {
        let mut s = self.state();
        let entry = s.features.iter().find(|f| f.id == group_of)?.entry;
        let id = s.next_id;
        s.next_id += 1;
        s.features.push(FeatureEntry { id, entry });
        Some(id)
    }

    /// The number of timeline entries.
    #[must_use]
    pub fn entry_count(&self) -> usize {
        self.state().entries
    }

    /// The marker: the number of timeline entries before it.
    #[must_use]
    pub fn marker(&self) -> usize {
        self.state().marker
    }

    /// Moves the marker; positions past the end are clamped to the end.
    pub fn set_marker(&self, position: usize) {
        let mut s = self.state();
        s.marker = position.min(s.entries);
    }

    /// Moves the marker to just after a feature's entry. False when the feature is not in
    /// this design.
    pub fn set_marker_after(&self, feature: FeatureId) -> bool {
        let mut s = self.state();
        let Some(entry) = s.features.iter().find(|f| f.id == feature).map(|f| f.entry) else {
            return false;
        };
        s.marker = entry + 1;
        true
    }

    fn entry_of(&self, feature: FeatureId) -> Option<usize> {
        self.state()
            .features
            .iter()
            .find(|f| f.id == feature)
            .map(|f| f.entry)
    }

    /// Whether the marker sits before the feature's entry.
    #[must_use]
    pub fn is_rolled_back(&self, feature: FeatureId) -> bool {
        self.entry_of(feature)
            .is_none_or(|entry| self.marker() <= entry)
    }

    /// Whether the marker sits immediately after the feature's entry.
    #[must_use]
    pub fn is_marker_immediately_after(&self, feature: FeatureId) -> bool {
        self.entry_of(feature)
            .is_some_and(|entry| self.marker() == entry + 1)
    }

    /// The live model created for a boundary body, if any.
    fn model_of(&self, body: &str) -> Option<SharedModel> {
        self.state()
            .models
            .iter()
            .filter(|m| m.body == body)
            .map(|m| Arc::clone(&m.model))
            .find(|m| m.read().is_ok_and(|g| g.is_valid()))
    }
}

impl Default for Design {
    fn default() -> Self {
        Self::new()
    }
}

/// The input of [`VolumetricModelFeatures::add`]: the boundary body.
#[derive(Clone, Debug)]
pub struct VolumetricModelFeatureInput {
    boundary_body: BoundaryBody,
}

impl VolumetricModelFeatureInput {
    /// `boundaryBody`.
    #[must_use]
    pub fn boundary_body(&self) -> &BoundaryBody {
        &self.boundary_body
    }

    /// The `boundaryBody` setter: null is refused with code 2 and a body that is not a B-Rep
    /// or mesh body with code 3; both leave the input unchanged.
    pub fn set_boundary_body(&mut self, body: Option<&BoundaryBody>) -> Result<(), VolumeError> {
        let Some(body) = body else {
            return Err(VolumeError::Internal("no boundary body"));
        };
        check_body_kind(body)?;
        self.boundary_body = body.clone();
        Ok(())
    }
}

fn check_body_kind(body: &BoundaryBody) -> Result<(), VolumeError> {
    if matches!(body.kind, GeometryKind::BRepBody | GeometryKind::MeshBody) {
        Ok(())
    } else {
        Err(VolumeError::InvalidGeometryKind)
    }
}

/// `VolumetricModelFeatures`: the model features of one component.
#[derive(Clone, Debug)]
pub struct VolumetricModelFeatures {
    design: Design,
    component: String,
}

impl VolumetricModelFeatures {
    /// The model features of a component of the design (the component is an opaque handle).
    #[must_use]
    pub fn new(design: &Design, component: &str) -> Self {
        Self {
            design: design.clone(),
            component: component.to_owned(),
        }
    }

    /// `createInput(boundaryBody)`: a body that is not a B-Rep or mesh body is refused with
    /// code 3.
    pub fn create_input(
        &self,
        boundary_body: &BoundaryBody,
    ) -> Result<VolumetricModelFeatureInput, VolumeError> {
        check_body_kind(boundary_body)?;
        Ok(VolumetricModelFeatureInput {
            boundary_body: boundary_body.clone(),
        })
    }

    /// `add(input)`: a null input is refused with code 3, and so is a body that already has a
    /// model. Otherwise the feature is added at the end of the timeline, with a new model
    /// whose parent component is this component, and computed (see
    /// [`VolumetricModelFeature::compute`]).
    pub fn add(
        &self,
        input: Option<&VolumetricModelFeatureInput>,
    ) -> Result<VolumetricModelFeature, VolumeError> {
        let Some(input) = input else {
            return Err(VolumeError::InvalidParameter("input"));
        };
        let body = &input.boundary_body;
        if self.design.model_of(&body.object_path).is_some() {
            return Err(VolumeError::BodyHasModel);
        }
        let id = self.design.add_feature();
        let model = VolFieldModel::for_feature(&self.design, &self.component).shared();
        self.design.state().models.push(ModelEntry {
            body: body.object_path.clone(),
            model: Arc::clone(&model),
        });
        let feature = VolumetricModelFeature {
            design: self.design.clone(),
            id,
            body: body.clone(),
            model,
        };
        feature.compute()?;
        Ok(feature)
    }
}

/// `VolumetricModelFeature`: the feature that creates and computes a volumetric model.
#[derive(Clone, Debug)]
pub struct VolumetricModelFeature {
    design: Design,
    id: FeatureId,
    body: BoundaryBody,
    model: SharedModel,
}

impl VolumetricModelFeature {
    /// The feature's identity in its design.
    #[must_use]
    pub fn id(&self) -> FeatureId {
        self.id
    }

    /// `volumetricModel`: the model, without changing its custom-feature association.
    /// Refused with code 3 while the feature is rolled back; code 2 when the model no longer
    /// exists.
    pub fn volumetric_model(&self) -> Result<SharedModel, VolumeError> {
        if self.design.is_rolled_back(self.id) {
            return Err(VolumeError::FeatureRolledBack);
        }
        let valid = self
            .model
            .read()
            .map_err(|_| VolumeError::Unexpected("the model lock is poisoned"))?
            .is_valid();
        if !valid {
            return Err(VolumeError::Internal("the model no longer exists"));
        }
        Ok(Arc::clone(&self.model))
    }

    /// Computes the feature (at `add` and at each recompute of the feature):
    ///
    /// 1. the boundary body is set on the model (the volume bounds, see
    ///    [`VolFieldModel::set_boundary_body`]) and the level-set terms become lattice on,
    ///    texture off;
    /// 2. when the boundary SDF channel has no input, a `ReferencedGeometrySDF` named
    ///    `BoundaryBody` is added with `geometry` the boundary body and `thin band limit` a
    ///    twentieth of the diagonal of the volume bounds, and wired to the channel; otherwise
    ///    the `geometry` of the node feeding the channel is set to the body;
    /// 3. when the lattice density channel has an input, every node upstream of the lattice
    ///    density, lattice cell-mapping and lattice cell-shape channels is removed;
    /// 4. a `ConstantScalar` named `ConstantDensity` with `value` 1 is wired to the lattice
    ///    density channel;
    /// 5. a `TransformCoords` named `CoordinateTransform` (scaling (1, 1, 1), rotation and
    ///    translation zero) is wired to the lattice cell-mapping channel;
    /// 6. in the cell graph, a `ConstantScalar` named `ConstantDensity` with `value` 1 is wired
    ///    to the lattice cell-shape channel.
    pub fn compute(&self) -> Result<(), VolumeError> {
        let mut model = self
            .model
            .write()
            .map_err(|_| VolumeError::Unexpected("the model lock is poisoned"))?;
        if !model.is_valid() {
            return Err(VolumeError::Internal("the model no longer exists"));
        }
        model.set_boundary_body(Some(&self.body))?;
        model.set_level_set_terms(true, false);
        let band = model.bounds().map_or(0.0, |b| {
            let d = b.max - b.min;
            (d.x * d.x + d.y * d.y + d.z * d.z).sqrt() / 20.0
        });
        let entity = GeometryEntity {
            kind: self.body.kind as u8,
            object_path: self.body.object_path.clone(),
            context_resolves: true,
        };
        let primary = model.graph_internal(GraphTypes::Primary);
        let boundary_source = channel_source(primary, GraphOutputNodeTypes::BoundarySdf);
        let boundary_node = match boundary_source {
            Some(node) => node,
            None => {
                let node = primary
                    .add_node_internal("BoundaryBody", "ReferencedGeometrySDF")
                    .expect("the registry has ReferencedGeometrySDF");
                set_scalar(primary, node, "thin band limit", band);
                if let Some(channel) = channel_id(primary, GraphOutputNodeTypes::BoundarySdf) {
                    primary.connect_internal(node, channel);
                }
                node
            }
        };
        if let Some(NodePropertyValue::Geometry(g)) = primary
            .node_by_id_mut(boundary_node)
            .and_then(|n| n.properties_mut().value_mut("geometry"))
        {
            g.set_value(std::slice::from_ref(&entity), &EditContext::editable())?;
        }
        let lattice_fed = channel_source(primary, GraphOutputNodeTypes::LatticeDensity).is_some();
        if lattice_fed {
            primary.clear_upstream(GraphOutputNodeTypes::LatticeDensity);
            primary.clear_upstream(GraphOutputNodeTypes::LatticeCoordinates);
        }
        let density = primary
            .add_node_internal("ConstantDensity", "ConstantScalar")
            .expect("the registry has ConstantScalar");
        set_scalar(primary, density, "value", 1.0);
        if let Some(channel) = channel_id(primary, GraphOutputNodeTypes::LatticeDensity) {
            primary.connect_internal(density, channel);
        }
        let transform = primary
            .add_node_internal("CoordinateTransform", "TransformCoords")
            .expect("the registry has TransformCoords");
        if let Some(channel) = channel_id(primary, GraphOutputNodeTypes::LatticeCoordinates) {
            primary.connect_internal(transform, channel);
        }
        let cell = model.graph_internal(GraphTypes::Cell);
        if lattice_fed {
            cell.clear_upstream(GraphOutputNodeTypes::CellLatticeShape);
        }
        let shape = cell
            .add_node_internal("ConstantDensity", "ConstantScalar")
            .expect("the registry has ConstantScalar");
        set_scalar(cell, shape, "value", 1.0);
        if let Some(channel) = channel_id(cell, GraphOutputNodeTypes::CellLatticeShape) {
            cell.connect_internal(shape, channel);
        }
        Ok(())
    }
}

/// The id of a channel node.
fn channel_id(graph: &Graph, output: GraphOutputNodeTypes) -> Option<u64> {
    graph.output_node(output).map(crate::graph::GraphNode::id)
}

/// The node feeding a channel node's input, if any.
fn channel_source(graph: &Graph, output: GraphOutputNodeTypes) -> Option<u64> {
    let channel = channel_id(graph, output)?;
    graph
        .connectors()
        .iter()
        .find(|c| c.target.node == channel)
        .map(|c| c.source.node)
}

/// Writes a scalar property as part of the feature's compute.
fn set_scalar(graph: &mut Graph, node: u64, name: &str, value: f64) {
    if let Some(n) = graph.node_by_id_mut(node) {
        // The compute writes declared properties of the right kind, so this cannot fail.
        let _ = n.properties_mut().set_value(
            name,
            NodePropertyValue::Scalar(value),
            &EditContext::editable(),
        );
    }
}

/// What a custom feature is created for.
#[derive(Clone, Debug)]
pub enum CustomFeatureEntity {
    /// A volumetric model.
    Model(SharedModel),
    /// A B-Rep or mesh body.
    Body(BoundaryBody),
    /// Any other entity: refused with code 3.
    Other,
}

/// The input of [`VolumetricCustomFeatures::add`]: the boundary body the feature is for.
#[derive(Clone, Debug)]
pub struct VolumetricCustomFeatureInput {
    boundary_body: Option<String>,
}

impl VolumetricCustomFeatureInput {
    /// The object path of the boundary body the feature is for, if one is set.
    #[must_use]
    pub fn boundary_body(&self) -> Option<&str> {
        self.boundary_body.as_deref()
    }
}

/// `VolumetricCustomFeatures`: the custom features of one component.
#[derive(Clone, Debug)]
pub struct VolumetricCustomFeatures {
    design: Design,
    component: String,
}

impl VolumetricCustomFeatures {
    /// The custom features of a component of the design (the component is an opaque handle).
    #[must_use]
    pub fn new(design: &Design, component: &str) -> Self {
        Self {
            design: design.clone(),
            component: component.to_owned(),
        }
    }

    /// `createInput(entity)`: a null entity, an entity that is not a volumetric model, a
    /// B-Rep body or a mesh body, are refused with code 3. A model gives its boundary body.
    pub fn create_input(
        &self,
        entity: Option<&CustomFeatureEntity>,
    ) -> Result<VolumetricCustomFeatureInput, VolumeError> {
        let boundary_body = match entity {
            None => return Err(VolumeError::InvalidParameter("entity")),
            Some(CustomFeatureEntity::Other) => {
                return Err(VolumeError::InvalidParameter("entity"));
            }
            Some(CustomFeatureEntity::Body(body)) => {
                check_body_kind(body).map_err(|_| VolumeError::InvalidParameter("entity"))?;
                Some(body.object_path.clone())
            }
            Some(CustomFeatureEntity::Model(model)) => model
                .read()
                .map_err(|_| VolumeError::Unexpected("the model lock is poisoned"))?
                .boundary_body()?
                .map(str::to_owned),
        };
        Ok(VolumetricCustomFeatureInput { boundary_body })
    }

    /// `add(input)`, refused with code 3, in order, for: a null input; no boundary body set;
    /// a body with no volumetric model; a direct-modelling design; a body in another
    /// component than this one; a body that already has a custom feature. Otherwise the
    /// feature is added at the end of the timeline; the graphs do not change.
    pub fn add(
        &self,
        input: Option<&VolumetricCustomFeatureInput>,
    ) -> Result<VolumetricCustomFeature, VolumeError> {
        let Some(input) = input else {
            return Err(VolumeError::InvalidParameter("input"));
        };
        let Some(body) = input.boundary_body.as_deref() else {
            return Err(VolumeError::InvalidParameter("boundaryBody"));
        };
        let Some(model) = self.design.model_of(body) else {
            return Err(VolumeError::InvalidParameter("boundaryBody"));
        };
        if self.design.state().direct_modelling {
            return Err(VolumeError::DirectModellingDesign);
        }
        let component = model
            .read()
            .map_err(|_| VolumeError::Unexpected("the model lock is poisoned"))?
            .parent_component()?
            .map(str::to_owned);
        if component.as_deref() != Some(self.component.as_str()) {
            return Err(VolumeError::BodyInOtherComponent);
        }
        if self.design.state().custom_bodies.iter().any(|b| b == body) {
            return Err(VolumeError::CustomFeatureExists);
        }
        self.design.state().custom_bodies.push(body.to_owned());
        let id = self.design.add_feature();
        Ok(VolumetricCustomFeature {
            design: self.design.clone(),
            id,
            model,
        })
    }
}

/// `VolumetricCustomFeature`: the feature through which a volumetric model is edited.
#[derive(Clone, Debug)]
pub struct VolumetricCustomFeature {
    design: Design,
    id: FeatureId,
    model: SharedModel,
}

impl VolumetricCustomFeature {
    /// The feature's identity in its design.
    #[must_use]
    pub fn id(&self) -> FeatureId {
        self.id
    }

    /// `volumetricModel`: the model, now associated with this custom feature (replacing any
    /// earlier association). Refused with code 3 while the feature is rolled back; code 2
    /// when the model no longer exists.
    pub fn volumetric_model(&self) -> Result<SharedModel, VolumeError> {
        if self.design.is_rolled_back(self.id) {
            return Err(VolumeError::FeatureRolledBack);
        }
        let mut model = self
            .model
            .write()
            .map_err(|_| VolumeError::Unexpected("the model lock is poisoned"))?;
        if !model.is_valid() {
            return Err(VolumeError::Internal("the model no longer exists"));
        }
        model.associate_custom_feature(self.id);
        drop(model);
        Ok(Arc::clone(&self.model))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::VolumeErrorCode;
    use crate::sampler::VolumetricSampler;
    use crate::timeline::TimelineMarkerState;
    use crate::types::{Point3D, VolFieldModelType};
    use cw_math::{BoundingBox3, Point3};

    fn body(path: &str) -> BoundaryBody {
        BoundaryBody {
            object_path: path.to_owned(),
            kind: GeometryKind::BRepBody,
            bounds: BoundingBox3::new(Point3::new(0.0, 0.0, 0.0), Point3::new(2.0, 3.0, 6.0)),
            occurrence: None,
        }
    }

    /// A design with one model feature for `body-1` in component `comp`.
    fn model_feature(design: &Design) -> VolumetricModelFeature {
        let features = VolumetricModelFeatures::new(design, "comp");
        let input = features.create_input(&body("body-1")).unwrap();
        features.add(Some(&input)).unwrap()
    }

    fn custom_feature(design: &Design) -> VolumetricCustomFeature {
        let features = VolumetricCustomFeatures::new(design, "comp");
        let input = features
            .create_input(Some(&CustomFeatureEntity::Body(body("body-1"))))
            .unwrap();
        features.add(Some(&input)).unwrap()
    }

    #[test]
    fn a_fresh_model_has_its_default_content() {
        let design = Design::new();
        let feature = model_feature(&design);
        let shared = feature.volumetric_model().unwrap();
        let model = shared.read().unwrap();
        let primary = model.get_graph(GraphTypes::Primary).unwrap();
        let cell = model.get_graph(GraphTypes::Cell).unwrap();
        assert_eq!(primary.node_count(), 11);
        assert_eq!(cell.node_count(), 4);
        assert_eq!(primary.connectors().len(), 3);
        assert_eq!(cell.connectors().len(), 1);
        assert_eq!(model.model_type().unwrap(), VolFieldModelType::Lattice);
        assert_eq!(model.level_set_terms(), (true, false));
        assert!(model.is_light_bulb_on().unwrap());
        assert_eq!(model.parent_component().unwrap(), Some("comp"));
        assert_eq!(model.boundary_body().unwrap(), Some("body-1"));
        for ordinal in 0..=5 {
            assert!(primary.output_node_by_ordinal(ordinal).unwrap().is_some());
        }
        assert!(primary.output_node_by_ordinal(6).unwrap().is_none());
        for ordinal in [6, 7, 1, 4] {
            assert!(cell.output_node_by_ordinal(ordinal).unwrap().is_some());
        }
        // The default nodes and their values.
        let density = primary.node_by_name("ConstantDensity").unwrap();
        assert_eq!(density.node_type(), "ConstantScalar");
        assert_eq!(
            density.properties().item_by_name("value").unwrap().value,
            NodePropertyValue::Scalar(1.0)
        );
        let transform = primary.node_by_name("CoordinateTransform").unwrap();
        assert_eq!(transform.node_type(), "TransformCoords");
        let boundary = primary.node_by_name("BoundaryBody").unwrap();
        assert_eq!(boundary.node_type(), "ReferencedGeometrySDF");
        // A twentieth of the diagonal of the (2, 3, 6) box: 7 / 20.
        assert_eq!(
            boundary
                .properties()
                .item_by_name("thin band limit")
                .unwrap()
                .value,
            NodePropertyValue::Scalar(0.35)
        );
        assert_eq!(
            model.boundary_sdf_source().unwrap(),
            boundary.id(),
            "BoundaryBody feeds the boundary channel"
        );
        let shape = cell.node_by_name("ConstantDensity").unwrap();
        assert_eq!(shape.node_type(), "ConstantScalar");
        // The fresh model passes canEvaluateGraph for both graphs.
        assert!(model.can_evaluate(GraphTypes::Primary));
        assert!(model.can_evaluate(GraphTypes::Cell));
    }

    #[test]
    fn a_model_read_only_through_its_model_feature_is_not_editable() {
        let design = Design::new();
        let feature = model_feature(&design);
        let shared = feature.volumetric_model().unwrap();
        let ctx = shared.read().unwrap().edit_context();
        assert_eq!(ctx.check().unwrap_err(), VolumeError::NoCustomFeature);
        // Reading it through a custom feature associates the feature; the model feature's
        // getter later leaves the association alone.
        let custom = custom_feature(&design);
        assert!(Arc::ptr_eq(&custom.volumetric_model().unwrap(), &shared));
        assert!(Arc::ptr_eq(&feature.volumetric_model().unwrap(), &shared));
        assert_eq!(shared.read().unwrap().edit_context().check(), Ok(()));
        // The marker moved back before the custom feature blocks edits and rolls it back.
        design.set_marker_after(feature.id());
        assert_eq!(
            shared.read().unwrap().marker(),
            TimelineMarkerState::Elsewhere
        );
        let err = custom.volumetric_model().unwrap_err();
        assert_eq!(err, VolumeError::FeatureRolledBack);
        assert_eq!(err.code(), VolumeErrorCode::BadApiCallError);
        // Rolled back before the model feature too: code 3 there as well.
        design.set_marker(0);
        assert_eq!(
            feature.volumetric_model().unwrap_err(),
            VolumeError::FeatureRolledBack
        );
    }

    #[test]
    fn a_grouped_feature_shares_its_timeline_position() {
        let design = Design::new();
        let feature = model_feature(&design);
        let custom = custom_feature(&design);
        let grouped = design.add_grouped_feature(custom.id()).unwrap();
        assert_eq!(design.entry_count(), 2);
        assert!(design.is_marker_immediately_after(grouped));
        assert!(design.is_marker_immediately_after(custom.id()));
        assert!(!design.is_marker_immediately_after(feature.id()));
    }

    #[test]
    fn feature_creation_checks() {
        let design = Design::new();
        let models = VolumetricModelFeatures::new(&design, "comp");
        let mut face = body("face-1");
        face.kind = GeometryKind::BRepFace;
        assert_eq!(
            models.create_input(&face).unwrap_err(),
            VolumeError::InvalidGeometryKind
        );
        assert_eq!(
            models.add(None).unwrap_err().code(),
            VolumeErrorCode::BadApiCallError
        );
        let mut input = models.create_input(&body("body-1")).unwrap();
        assert_eq!(
            input.set_boundary_body(None).unwrap_err().code(),
            VolumeErrorCode::InternalValidationError
        );
        assert_eq!(
            input.set_boundary_body(Some(&face)).unwrap_err(),
            VolumeError::InvalidGeometryKind
        );
        assert_eq!(input.boundary_body().object_path, "body-1");
        models.add(Some(&input)).unwrap();
        assert_eq!(
            models.add(Some(&input)).unwrap_err(),
            VolumeError::BodyHasModel
        );

        let customs = VolumetricCustomFeatures::new(&design, "comp");
        assert_eq!(
            customs.create_input(None).unwrap_err().code(),
            VolumeErrorCode::BadApiCallError
        );
        assert_eq!(
            customs
                .create_input(Some(&CustomFeatureEntity::Other))
                .unwrap_err()
                .code(),
            VolumeErrorCode::BadApiCallError
        );
        assert_eq!(
            customs.add(None).unwrap_err().code(),
            VolumeErrorCode::BadApiCallError
        );
        // A body with no model.
        let other = customs
            .create_input(Some(&CustomFeatureEntity::Body(body("body-2"))))
            .unwrap();
        assert_eq!(
            customs.add(Some(&other)).unwrap_err().code(),
            VolumeErrorCode::BadApiCallError
        );
        // Another component.
        let elsewhere = VolumetricCustomFeatures::new(&design, "other");
        let input = elsewhere
            .create_input(Some(&CustomFeatureEntity::Body(body("body-1"))))
            .unwrap();
        assert_eq!(
            elsewhere.add(Some(&input)).unwrap_err(),
            VolumeError::BodyInOtherComponent
        );
        // From the model, then a second custom feature on the same body.
        let model = models.add(Some(&models.create_input(&body("body-3")).unwrap()));
        let model = model.unwrap().volumetric_model().unwrap();
        let input = customs
            .create_input(Some(&CustomFeatureEntity::Model(model)))
            .unwrap();
        assert_eq!(input.boundary_body(), Some("body-3"));
        customs.add(Some(&input)).unwrap();
        assert_eq!(
            customs.add(Some(&input)).unwrap_err(),
            VolumeError::CustomFeatureExists
        );
        // A direct-modelling design refuses custom features.
        let direct = Design::direct_modelling();
        let models = VolumetricModelFeatures::new(&direct, "comp");
        models
            .add(Some(&models.create_input(&body("body-1")).unwrap()))
            .unwrap();
        let customs = VolumetricCustomFeatures::new(&direct, "comp");
        let input = customs
            .create_input(Some(&CustomFeatureEntity::Body(body("body-1"))))
            .unwrap();
        assert_eq!(
            customs.add(Some(&input)).unwrap_err(),
            VolumeError::DirectModellingDesign
        );
    }

    #[test]
    fn the_model_type_follows_the_density_channels() {
        let design = Design::new();
        model_feature(&design);
        let shared = custom_feature(&design).volumetric_model().unwrap();
        let mut model = shared.write().unwrap();
        let ctx = model.edit_context();
        let graph = model.get_graph_mut(GraphTypes::Primary).unwrap();
        let density = graph.node_by_name("ConstantDensity").unwrap().id();
        let channel = graph
            .output_node(GraphOutputNodeTypes::LatticeDensity)
            .unwrap()
            .id();
        let out = graph.pin_handle(density, false, 0);
        let input = graph.pin_handle(channel, true, 0);
        graph.disconnect(out, input, &ctx).unwrap();
        // Type 0: the stored terms keep their last value.
        assert_eq!(model.model_type().unwrap(), VolFieldModelType::Empty);
        assert_eq!(model.level_set_terms(), (true, false));
        assert!(!model.can_evaluate(GraphTypes::Primary));
        assert!(!model.can_evaluate(GraphTypes::Cell));
        // Feeding the texture density channel makes it type 2 and switches the terms.
        let graph = model.get_graph_mut(GraphTypes::Primary).unwrap();
        let texture = graph
            .output_node(GraphOutputNodeTypes::TextureDensity)
            .unwrap()
            .id();
        let input = graph.pin_handle(texture, true, 0);
        graph.connect(out, input, &ctx).unwrap();
        assert_eq!(model.model_type().unwrap(), VolFieldModelType::Textured);
        assert_eq!(model.level_set_terms(), (false, true));
        // Both fed: type 3, both terms; canEvaluateGraph then needs every channel fed.
        let graph = model.get_graph_mut(GraphTypes::Primary).unwrap();
        let input = graph.pin_handle(channel, true, 0);
        graph.connect(out, input, &ctx).unwrap();
        assert_eq!(
            model.model_type().unwrap(),
            VolFieldModelType::TexturedLattice
        );
        assert_eq!(model.level_set_terms(), (true, true));
        assert!(!model.can_evaluate(GraphTypes::Primary));
        // Deleting the lattice density channel counts as unfed.
        let graph = model.get_graph_mut(GraphTypes::Primary).unwrap();
        graph.delete_node(channel, &ctx).unwrap();
        assert_eq!(model.model_type().unwrap(), VolFieldModelType::Textured);
        assert_eq!(model.level_set_terms(), (false, true));
    }

    #[test]
    fn a_type_0_model_still_evaluates_with_its_last_terms() {
        let design = Design::new();
        model_feature(&design);
        let shared = custom_feature(&design).volumetric_model().unwrap();
        {
            let mut model = shared.write().unwrap();
            let ctx = model.edit_context();
            let graph = model.get_graph_mut(GraphTypes::Primary).unwrap();
            let density = graph.node_by_name("ConstantDensity").unwrap().id();
            graph.delete_node(density, &ctx).unwrap();
            assert_eq!(model.model_type().unwrap(), VolFieldModelType::Empty);
        }
        let mut sampler = VolumetricSampler::new(&shared);
        sampler
            .set_sample_points(Some(&[Some(Point3D::new(0.0, 0.0, 0.0))]))
            .unwrap();
        // The lattice term is still on and its density channel is unfed: code 3.
        assert_eq!(
            sampler.evaluate_level_set().unwrap_err().code(),
            VolumeErrorCode::BadApiCallError
        );
        assert_eq!(
            sampler.evaluate_density().unwrap_err().code(),
            VolumeErrorCode::BadApiCallError
        );
    }

    #[test]
    fn a_deleted_channel_node_is_code_2_through_its_ordinal() {
        let design = Design::new();
        model_feature(&design);
        let shared = custom_feature(&design).volumetric_model().unwrap();
        let mut model = shared.write().unwrap();
        let ctx = model.edit_context();
        let graph = model.get_graph_mut(GraphTypes::Primary).unwrap();
        let mapping = graph.output_node_by_ordinal(3).unwrap().unwrap().id();
        graph.delete_node(mapping, &ctx).unwrap();
        assert_eq!(graph.node_count(), 10);
        assert_eq!(
            graph.output_node_by_ordinal(3).unwrap_err().code(),
            VolumeErrorCode::InternalValidationError
        );
        assert!(graph.output_node_by_ordinal(1).unwrap().is_some());
        // The lattice cell mapping is no longer examined: the lattice model still passes.
        assert!(model.can_evaluate(GraphTypes::Primary));
    }

    #[test]
    fn recompute_resets_the_lattice_content() {
        let design = Design::new();
        let feature = model_feature(&design);
        feature.compute().unwrap();
        let shared = feature.volumetric_model().unwrap();
        let model = shared.read().unwrap();
        let primary = model.get_graph(GraphTypes::Primary).unwrap();
        // The old lattice nodes were removed and new ones added; the boundary node stays.
        assert_eq!(primary.node_count(), 11);
        assert_eq!(primary.connectors().len(), 3);
        assert_eq!(model.get_graph(GraphTypes::Cell).unwrap().node_count(), 4);
    }
}

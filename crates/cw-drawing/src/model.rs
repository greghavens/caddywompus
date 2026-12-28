//! The integration seam between a drawing and the design it documents.
//!
//! A drawing references one design (the *active model reference*, drawing spec §22): the
//! design the drawing was created from, with the chosen configuration. The design layer
//! (`cw-design`, built separately) implements [`ModelSource`]; this crate depends only on the
//! trait. [`StaticModel`] is a plain in-memory implementation for callers that already hold
//! the bodies (tests, imports, tools that have no live design).
//!
//! Model geometry is in centimetres; transforms place each body in the design's root space.

use std::collections::BTreeMap;
use std::fmt;
use std::sync::Arc;

use cw_brep::BRepBody;
use cw_math::Matrix4;

/// A storyboard placement at the instant a drawing was created.
/// Apply the offset in world coordinates after the design placement.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize, PartialEq)]
pub struct PresentationPose {
    /// Occurrence identifiers from the root down.
    pub path: Vec<u64>,
    /// Row-major offset with translations in cm.
    pub offset: [f64; 16],
    /// Visibility recorded at the playhead.
    pub visible: bool,
}

/// One body of the design as a drawing sees it.
#[derive(Clone, Debug, PartialEq)]
pub struct ModelBody {
    /// The body geometry (centimetres, body space).
    pub body: BRepBody,
    /// Body space to design root space.
    pub transform: Matrix4,
    /// The display name of the body.
    pub name: String,
    /// The name of the component that owns the body.
    pub component: String,
    /// Whether the body is visible in the design.
    pub visible: bool,
    /// The body's display colour (linear RGB) in shaded views; `None` draws it grey.
    pub color: Option<[f32; 3]>,
}

impl ModelBody {
    /// A visible body with the identity transform.
    #[must_use]
    pub fn new(name: impl Into<String>, component: impl Into<String>, body: BRepBody) -> Self {
        Self {
            body,
            transform: Matrix4::IDENTITY,
            name: name.into(),
            component: component.into(),
            visible: true,
            color: None,
        }
    }
}

/// One component row of the design's structure (parts lists).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ModelComponent {
    /// The component name.
    pub name: String,
    /// The occurrence name shown in the design browser (for example `Bracket:1`); empty
    /// means the component name.
    pub occurrence: String,
    /// The part number property.
    pub part_number: String,
    /// The description property.
    pub description: String,
    /// The material name.
    pub material: String,
    /// The number of occurrences.
    pub quantity: u32,
    /// The nesting level of the component (1 = first level under the root).
    pub level: u32,
    /// Whether the component is visible.
    pub visible: bool,
    /// Whether the component is linked in from another design file.
    pub external: bool,
    /// Whether the component holds only mesh bodies.
    pub mesh_only: bool,
}

impl ModelComponent {
    /// The occurrence name, or the component name when no occurrence name is known.
    #[must_use]
    pub fn occurrence_name(&self) -> &str {
        if self.occurrence.is_empty() {
            &self.name
        } else {
            &self.occurrence
        }
    }
}

/// One bend of a flat pattern (bend tables, §15.2). Angles in radians, radii in centimetres.
#[derive(Clone, Debug, PartialEq)]
pub struct ModelBend {
    /// The bend identifier shown in the table.
    pub id: String,
    /// `true` for an upward bend.
    pub up: bool,
    /// The bend angle in radians.
    pub angle: f64,
    /// The inner bend radius in centimetres.
    pub radius: f64,
}

/// The flat pattern of a sheet-metal design.
#[derive(Clone, Debug, PartialEq)]
pub struct ModelFlatPattern {
    /// The flattened body.
    pub body: ModelBody,
    /// The bends in pattern order.
    pub bends: Vec<ModelBend>,
}

/// The design a drawing documents. Implemented by the design layer.
pub trait ModelSource: fmt::Debug + Send + Sync {
    /// The design name.
    fn name(&self) -> String;

    /// The file extension of the design file (`f3d` for a design).
    fn file_extension(&self) -> String {
        "f3d".to_string()
    }

    /// Whether the design file can be read locally. A design that is not available fails
    /// creation with the download error.
    fn is_available(&self) -> bool {
        true
    }

    /// A number that changes whenever the design changes (drives reference updates).
    fn revision(&self) -> u64;

    /// The configuration names; empty for a design without configurations.
    fn configurations(&self) -> Vec<String> {
        Vec::new()
    }

    /// The active configuration of a configured design.
    fn active_configuration(&self) -> Option<String> {
        None
    }

    /// The bodies of the design in the given configuration (`None`: the design itself).
    fn bodies(&self, configuration: Option<&str>) -> Vec<ModelBody>;

    /// Whether the design has at least one sketch (a design with neither bodies nor sketches
    /// cannot be drawn).
    fn has_sketches(&self) -> bool {
        false
    }

    /// The value of a named design property (text fields of §16.5), `None` when unknown.
    fn property(&self, name: &str) -> Option<String>;

    /// The component rows of the design structure.
    fn components(&self, _configuration: Option<&str>) -> Vec<ModelComponent> {
        Vec::new()
    }

    /// The flat pattern of a sheet-metal design.
    fn flat_pattern(&self) -> Option<ModelFlatPattern> {
        None
    }

    /// The flat pattern of a sheet-metal component of the design (`None`: the component is
    /// not sheet metal).
    fn component_flat_pattern(&self, _component: &str) -> Option<ModelFlatPattern> {
        None
    }
}

/// A shared design reference.
pub type ModelRef = Arc<dyn ModelSource>;

/// An in-memory design: fixed bodies, properties, components and configurations.
#[derive(Clone, Debug, Default)]
pub struct StaticModel {
    name: String,
    extension: String,
    available: bool,
    revision: u64,
    bodies: Vec<ModelBody>,
    configuration_bodies: BTreeMap<String, Vec<ModelBody>>,
    configurations: Vec<String>,
    active_configuration: Option<String>,
    properties: BTreeMap<String, String>,
    components: Vec<ModelComponent>,
    flat_pattern: Option<ModelFlatPattern>,
    component_flat_patterns: BTreeMap<String, ModelFlatPattern>,
    has_sketches: bool,
}

impl StaticModel {
    /// An empty design file with the `f3d` extension.
    #[must_use]
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            extension: "f3d".into(),
            available: true,
            ..Self::default()
        }
    }

    /// Adds a body.
    #[must_use]
    pub fn with_body(mut self, body: ModelBody) -> Self {
        self.bodies.push(body);
        self
    }

    /// Sets the file extension (for exercising the extension check).
    #[must_use]
    pub fn with_extension(mut self, ext: impl Into<String>) -> Self {
        self.extension = ext.into();
        self
    }

    /// Marks the design file as not readable locally.
    #[must_use]
    pub fn unavailable(mut self) -> Self {
        self.available = false;
        self
    }

    /// Adds a configuration whose bodies replace the design's bodies.
    #[must_use]
    pub fn with_configuration(mut self, name: impl Into<String>, bodies: Vec<ModelBody>) -> Self {
        let name = name.into();
        self.configurations.push(name.clone());
        self.configuration_bodies.insert(name, bodies);
        self
    }

    /// Sets the active configuration.
    #[must_use]
    pub fn with_active_configuration(mut self, name: impl Into<String>) -> Self {
        self.active_configuration = Some(name.into());
        self
    }

    /// Sets a property.
    #[must_use]
    pub fn with_property(mut self, key: impl Into<String>, value: impl Into<String>) -> Self {
        self.properties.insert(key.into(), value.into());
        self
    }

    /// Adds a component row.
    #[must_use]
    pub fn with_component(mut self, component: ModelComponent) -> Self {
        self.components.push(component);
        self
    }

    /// Sets the flat pattern.
    #[must_use]
    pub fn with_flat_pattern(mut self, flat: ModelFlatPattern) -> Self {
        self.flat_pattern = Some(flat);
        self
    }

    /// Makes a component sheet metal with the given flat pattern.
    #[must_use]
    pub fn with_component_flat_pattern(
        mut self,
        component: impl Into<String>,
        flat: ModelFlatPattern,
    ) -> Self {
        self.component_flat_patterns.insert(component.into(), flat);
        self
    }

    /// Records that the design has sketches.
    #[must_use]
    pub fn with_sketches(mut self) -> Self {
        self.has_sketches = true;
        self
    }

    /// Stamp a snapshot with the revision of the source design.
    #[must_use]
    pub fn with_revision(mut self, revision: u64) -> Self {
        self.revision = revision;
        self
    }

    /// Replaces the bodies and advances the revision (a design edit).
    pub fn edit_bodies(&mut self, bodies: Vec<ModelBody>) {
        self.bodies = bodies;
        self.revision += 1;
    }

    /// Wraps the design as a shared reference.
    #[must_use]
    pub fn into_ref(self) -> ModelRef {
        Arc::new(self)
    }
}

impl ModelSource for StaticModel {
    fn name(&self) -> String {
        self.name.clone()
    }

    fn file_extension(&self) -> String {
        self.extension.clone()
    }

    fn is_available(&self) -> bool {
        self.available
    }

    fn revision(&self) -> u64 {
        self.revision
    }

    fn configurations(&self) -> Vec<String> {
        self.configurations.clone()
    }

    fn active_configuration(&self) -> Option<String> {
        self.active_configuration.clone()
    }

    fn bodies(&self, configuration: Option<&str>) -> Vec<ModelBody> {
        match configuration.and_then(|c| self.configuration_bodies.get(c)) {
            Some(b) => b.clone(),
            None => self.bodies.clone(),
        }
    }

    fn has_sketches(&self) -> bool {
        self.has_sketches
    }

    fn property(&self, name: &str) -> Option<String> {
        self.properties.get(name).cloned()
    }

    fn components(&self, _configuration: Option<&str>) -> Vec<ModelComponent> {
        self.components.clone()
    }

    fn flat_pattern(&self) -> Option<ModelFlatPattern> {
        self.flat_pattern.clone()
    }

    fn component_flat_pattern(&self, component: &str) -> Option<ModelFlatPattern> {
        self.component_flat_patterns.get(component).cloned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn static_model_answers_its_data() {
        let m = StaticModel::new("Plate")
            .with_property("PartNumber", "P-1")
            .with_configuration(
                "Long",
                vec![ModelBody::new("b", "c", BRepBody::new_empty())],
            )
            .with_active_configuration("Long");
        assert_eq!(m.name(), "Plate");
        assert_eq!(m.file_extension(), "f3d");
        assert!(m.is_available());
        assert_eq!(m.property("PartNumber").as_deref(), Some("P-1"));
        assert_eq!(m.property("Missing"), None);
        assert_eq!(m.configurations(), vec!["Long".to_string()]);
        assert_eq!(m.bodies(Some("Long")).len(), 1);
        assert_eq!(m.bodies(None).len(), 0);
        let flat = ModelFlatPattern {
            body: ModelBody::new("f", "Panel", BRepBody::new_empty()),
            bends: Vec::new(),
        };
        let sm = StaticModel::new("Asm").with_component_flat_pattern("Panel", flat.clone());
        assert_eq!(sm.component_flat_pattern("Panel"), Some(flat));
        assert_eq!(sm.component_flat_pattern("Other"), None);
        assert_eq!(sm.flat_pattern(), None);
        let mut c = ModelComponent {
            name: "Bracket".into(),
            ..ModelComponent::default()
        };
        assert_eq!(c.occurrence_name(), "Bracket");
        c.occurrence = "Bracket:1".into();
        assert_eq!(c.occurrence_name(), "Bracket:1");
        let mut e = StaticModel::new("x");
        e.edit_bodies(Vec::new());
        assert_eq!(e.revision(), 1);
    }
}

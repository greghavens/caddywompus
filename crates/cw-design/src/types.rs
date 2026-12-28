//! Handles and value types shared by the design layer.
//!
//! Handles are qualified by the design that issued them: every [`EntryKey`], [`ParamKey`]
//! and [`OccurrenceKey`] carries its design's process-wide id, and a design rejects
//! handles another design issued. Within one design the indices are allocated from one
//! monotonic counter that is part of the design's history, so undo, redo and reload
//! reproduce the same indices.

use std::sync::atomic::{AtomicU64, Ordering};

use serde::{Deserialize, Serialize};

use cw_features::FeatureClass;

pub use cw_features::FeatureHealthState as HealthState;

static NEXT_DESIGN_UID: AtomicU64 = AtomicU64::new(1);

/// Allocates a process-wide design id.
pub(crate) fn next_design_uid() -> u64 {
    NEXT_DESIGN_UID.fetch_add(1, Ordering::Relaxed)
}

macro_rules! key_type {
    ($(#[$doc:meta])* $name:ident) => {
        $(#[$doc])*
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
        pub struct $name {
            pub(crate) design: u64,
            pub(crate) index: u64,
        }

        impl $name {
            /// The index within the issuing design (stable across undo, redo and reload).
            #[must_use]
            pub const fn index(self) -> u64 {
                self.index
            }
        }
    };
}

key_type!(
    /// A timeline entry: a feature, sketch, occurrence creation, snapshot or group.
    EntryKey
);
key_type!(
    /// A design parameter (a model parameter or a user parameter).
    ParamKey
);
key_type!(
    /// A native occurrence: an occurrence in the context of the component that holds it
    /// (for a top-level occurrence, the root component).
    OccurrenceKey
);
key_type!(
    /// A component of the design, the root component included.
    ComponentKey
);
key_type!(
    /// A browser group: a body, sketch or construction group of a component.
    GroupKey
);

/// A B-Rep body: the `ordinal`-th body (from 0) produced by a timeline entry or by a
/// feature of a direct design.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct BodyKey {
    pub(crate) design: u64,
    pub(crate) source: u64,
    pub(crate) ordinal: u32,
}

impl BodyKey {
    /// The index of the entry or direct feature that produced the body.
    #[must_use]
    pub const fn source(self) -> u64 {
        self.source
    }

    /// The body's position among the bodies its source produced.
    #[must_use]
    pub const fn ordinal(self) -> u32 {
        self.ordinal
    }
}

/// An occurrence seen through an occurrence path (design-structure.md §2.3, §8.1).
///
/// A path of one occurrence is the native occurrence, in the context of the component
/// that holds it. A longer path is a proxy: the last occurrence seen through the
/// occurrences before it, whose first occurrence is held by the context component. The
/// proxy's `assemblyContext` is the path without its last occurrence, and its
/// `nativeObject` is the last occurrence alone.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct OccurrencePath {
    pub(crate) design: u64,
    pub(crate) path: Vec<u64>,
}

impl OccurrencePath {
    /// The occurrence indices along the path, outermost first.
    #[must_use]
    pub fn indices(&self) -> &[u64] {
        &self.path
    }

    /// The number of occurrences on the path.
    #[must_use]
    pub fn depth(&self) -> usize {
        self.path.len()
    }

    /// Whether the path is a proxy (longer than one occurrence).
    #[must_use]
    pub fn is_proxy(&self) -> bool {
        self.path.len() > 1
    }

    /// The last occurrence as a native occurrence.
    #[must_use]
    pub fn leaf(&self) -> OccurrenceKey {
        OccurrenceKey {
            design: self.design,
            index: self.path.last().copied().unwrap_or(0),
        }
    }

    /// `nativeObject`: the native occurrence of a proxy, `None` for a native occurrence.
    #[must_use]
    pub fn native_object(&self) -> Option<Self> {
        self.is_proxy().then(|| Self::from(self.leaf()))
    }

    /// `assemblyContext`: the occurrence a proxy is seen through, `None` for a native
    /// occurrence.
    #[must_use]
    pub fn assembly_context(&self) -> Option<Self> {
        self.is_proxy().then(|| Self {
            design: self.design,
            path: self.path[..self.path.len() - 1].to_vec(),
        })
    }

    /// The path extended by one occurrence.
    #[must_use]
    pub(crate) fn child(&self, index: u64) -> Self {
        let mut path = self.path.clone();
        path.push(index);
        Self {
            design: self.design,
            path,
        }
    }
}

impl From<OccurrenceKey> for OccurrencePath {
    fn from(key: OccurrenceKey) -> Self {
        Self {
            design: key.design,
            path: vec![key.index],
        }
    }
}

impl From<&OccurrencePath> for OccurrencePath {
    fn from(path: &OccurrencePath) -> Self {
        path.clone()
    }
}

/// A colour (`core::Color`): red, green, blue and opacity, 0–255 each.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Color {
    /// Red.
    pub red: u8,
    /// Green.
    pub green: u8,
    /// Blue.
    pub blue: u8,
    /// Opacity (255 is opaque).
    pub opacity: u8,
}

impl Color {
    /// An opaque colour.
    #[must_use]
    pub const fn rgb(red: u8, green: u8, blue: u8) -> Self {
        Self {
            red,
            green,
            blue,
            opacity: 255,
        }
    }
}

/// A browser folder of a component with its own light bulb (design-structure.md §7.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum ComponentFolder {
    /// The origin folder.
    Origin,
    /// The construction folder.
    Construction,
    /// The sketches folder.
    Sketches,
    /// The joints folder.
    Joints,
    /// The joint origins folder.
    JointOrigins,
    /// The bodies folder (solid, surface and mesh bodies).
    Bodies,
    /// The canvases folder.
    Canvases,
    /// The decals folder.
    Decals,
}

impl ComponentFolder {
    /// Every folder, in the API's member order.
    pub const ALL: [Self; 8] = [
        Self::Origin,
        Self::Construction,
        Self::Sketches,
        Self::Joints,
        Self::JointOrigins,
        Self::Bodies,
        Self::Canvases,
        Self::Decals,
    ];

    /// The dense index of the folder.
    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }
}

/// The three families of browser groups (design-structure.md §9).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum GroupFamily {
    /// Body groups: B-Rep and mesh bodies.
    Body,
    /// Sketch groups: sketches.
    Sketch,
    /// Construction groups: construction planes, axes and points.
    Construction,
}

impl GroupFamily {
    /// Every family.
    pub const ALL: [Self; 3] = [Self::Body, Self::Sketch, Self::Construction];

    /// The dense index of the family.
    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }
}

/// Something a browser group can hold.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum GroupItem {
    /// A B-Rep body (body groups).
    Body(BodyKey),
    /// A sketch, by its timeline entry (sketch groups).
    Sketch(EntryKey),
    /// A construction plane, axis or point, by its timeline entry (construction groups).
    Construction(EntryKey),
    /// A nested group of the same family.
    Group(GroupKey),
}

/// `Design.designType` (`DesignTypes`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[repr(i32)]
pub enum DesignType {
    /// No history is captured.
    Direct = 0,
    /// Operations are captured in the timeline.
    Parametric = 1,
}

impl DesignType {
    /// The API value.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// The type for an API value.
    #[must_use]
    pub const fn from_api(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Direct),
            1 => Some(Self::Parametric),
            _ => None,
        }
    }
}

/// `Design.designIntent` (`DesignIntentTypes`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[repr(i32)]
pub enum DesignIntent {
    /// A single part.
    Part = 0,
    /// An assembly of components.
    Assembly = 1,
    /// Parts and components mixed.
    Hybrid = 2,
}

impl DesignIntent {
    /// The API value.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// The intent for an API value.
    #[must_use]
    pub const fn from_api(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Part),
            1 => Some(Self::Assembly),
            2 => Some(Self::Hybrid),
            _ => None,
        }
    }

    /// The undo label of a change to this intent.
    pub(crate) const fn label(self) -> &'static str {
        match self {
            Self::Part => "change design to part",
            Self::Assembly => "change design to assembly",
            Self::Hybrid => "change design to hybrid",
        }
    }
}

/// The kind of a sketch dimension. A dimension's model parameter has the role
/// `<kind name>-<n>`, where `n` is one more than the number of dimensions of the same kind
/// in the sketch counting the new one (so the first of a kind is `-2`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum SketchDimensionKind {
    /// A linear (distance) dimension.
    #[default]
    Linear,
    /// An angular dimension.
    Angular,
    /// A diameter dimension.
    Diameter,
    /// A radial dimension.
    Radial,
    /// A tangent-distance dimension.
    Tangent,
}

impl SketchDimensionKind {
    /// The kind name the parameter role starts with.
    #[must_use]
    pub const fn kind_name(self) -> &'static str {
        match self {
            Self::Linear => "Linear Dimension",
            Self::Angular => "Angular Dimension",
            Self::Diameter => "Diameter Dimension",
            Self::Radial => "Radial Dimension",
            Self::Tangent => "Tangent Dimension",
        }
    }

    /// Whether the dimension measures an angle (otherwise a length).
    #[must_use]
    pub const fn is_angle(self) -> bool {
        matches!(self, Self::Angular)
    }

    /// The kind whose role a parameter role names, if any.
    #[must_use]
    pub fn of_role(role: &str) -> Option<Self> {
        let (name, n) = role.rsplit_once('-')?;
        n.parse::<u64>().ok()?;
        [
            Self::Linear,
            Self::Angular,
            Self::Diameter,
            Self::Radial,
            Self::Tangent,
        ]
        .into_iter()
        .find(|k| k.kind_name() == name)
    }
}

/// `Parameter.valueType` (`ParameterValueTypes`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ParameterValueType {
    /// A number with a unit (or unitless).
    Numeric = 0,
    /// Text.
    Text = 1,
}

/// A value passed to a parameter API (`ValueInput`).
#[derive(Clone, Debug, PartialEq)]
pub enum ValueInput {
    /// A real value in internal units.
    Real(f64),
    /// An expression string, read like interactive editing.
    Expression(String),
    /// A boolean; parameter APIs refuse it.
    Boolean(bool),
}

impl ValueInput {
    /// A real value in internal units.
    #[must_use]
    pub const fn real(value: f64) -> Self {
        Self::Real(value)
    }

    /// An expression.
    #[must_use]
    pub fn expression(text: impl Into<String>) -> Self {
        Self::Expression(text.into())
    }
}

/// A 4x4 placement matrix, row-major, translation in the last column (cm).
pub type Transform = [f64; 16];

/// The identity placement.
pub const IDENTITY: Transform = [
    1.0, 0.0, 0.0, 0.0, //
    0.0, 1.0, 0.0, 0.0, //
    0.0, 0.0, 1.0, 0.0, //
    0.0, 0.0, 0.0, 1.0,
];

/// A placement translating by `(x, y, z)` cm.
#[must_use]
pub const fn translation(x: f64, y: f64, z: f64) -> Transform {
    [
        1.0, 0.0, 0.0, x, //
        0.0, 1.0, 0.0, y, //
        0.0, 0.0, 1.0, z, //
        0.0, 0.0, 0.0, 1.0,
    ]
}

/// What a timeline entry is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum EntryKind {
    /// A feature of the feature layer, with its class.
    Feature(FeatureClass),
    /// A sketch.
    Sketch,
    /// The creation of an occurrence (a new child component).
    Occurrence,
    /// A position snapshot.
    Snapshot,
    /// A timeline group.
    Group,
    /// The grounding or ungrounding of an occurrence.
    Ground,
    /// A construction plane, axis or point feature.
    Construction(crate::construction::ConstructionKind),
    /// A user coordinate system feature.
    UserCoordinateSystem,
    /// A joint origin, joint, as-built joint, rigid group, motion link, tangent
    /// relationship or assembly constraint set.
    Assembly(crate::assemblies::store::AssemblyKind),
}

/// An entity passed to the bulk members (`setLightBulbOn`, `setSuppressed`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Entity {
    /// A timeline object (any entry, groups included).
    TimelineObject(EntryKey),
    /// The API entity behind an entry: a feature, sketch, occurrence creation or snapshot.
    Feature(EntryKey),
    /// An occurrence.
    Occurrence(OccurrenceKey),
    /// A parameter.
    Parameter(ParamKey),
    /// A B-Rep body.
    Body(BodyKey),
    /// A browser group.
    BrowserGroup(GroupKey),
}

/// The design-wide object-visibility filters (`ObjectVisibility`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum VisibilityFlag {
    /// Origin planes.
    OriginPlanes,
    /// Origin axes.
    OriginAxes,
    /// Origin points.
    OriginPoints,
    /// User construction planes.
    UserWorkPlanes,
    /// User construction axes.
    UserWorkAxes,
    /// User construction points.
    UserWorkPoints,
    /// Sketches.
    Sketches,
    /// Joint origins.
    JointOrigins,
    /// Joint origin axes.
    JointOriginAxes,
    /// Joints.
    Joints,
}

impl VisibilityFlag {
    /// Every flag, in the API's member order.
    pub const ALL: [Self; 10] = [
        Self::OriginPlanes,
        Self::OriginAxes,
        Self::OriginPoints,
        Self::UserWorkPlanes,
        Self::UserWorkAxes,
        Self::UserWorkPoints,
        Self::Sketches,
        Self::JointOrigins,
        Self::JointOriginAxes,
        Self::Joints,
    ];

    /// The dense index of the flag.
    #[must_use]
    pub const fn index(self) -> usize {
        self as usize
    }
}

/// Every feature class of the feature layer, indexed by [`FeatureClass::index`] (the
/// persisted form of a class).
pub(crate) const FEATURE_CLASSES: [FeatureClass; FeatureClass::COUNT] = [
    FeatureClass::Extrude,
    FeatureClass::Hole,
    FeatureClass::Fillet,
    FeatureClass::Chamfer,
    FeatureClass::CircularPattern,
    FeatureClass::Combine,
    FeatureClass::Draft,
    FeatureClass::Emboss,
    FeatureClass::Extend,
    FeatureClass::Loft,
    FeatureClass::BoundaryFill,
    FeatureClass::BaseFeature,
    FeatureClass::Form,
    FeatureClass::CopyPasteBodies,
    FeatureClass::CutPasteBodies,
    FeatureClass::DeleteFace,
    FeatureClass::Box,
    FeatureClass::Cylinder,
    FeatureClass::Coil,
    FeatureClass::Thread,
    FeatureClass::Revolve,
    FeatureClass::Custom,
    FeatureClass::Derive,
    FeatureClass::Sweep,
    FeatureClass::Pipe,
    FeatureClass::SplitBody,
    FeatureClass::SplitFace,
    FeatureClass::Mirror,
    FeatureClass::PathPattern,
    FeatureClass::RectangularPattern,
    FeatureClass::Move,
    FeatureClass::Offset,
    FeatureClass::Patch,
    FeatureClass::Stitch,
    FeatureClass::SurfaceDeleteFace,
    FeatureClass::Thicken,
    FeatureClass::Trim,
    FeatureClass::Unstitch,
    FeatureClass::Untrim,
    FeatureClass::Web,
    FeatureClass::VolumetricModel,
    FeatureClass::VolumetricCustom,
    FeatureClass::VolumetricModelToMesh,
    FeatureClass::OffsetFaces,
    FeatureClass::ReplaceFace,
    FeatureClass::ReverseNormal,
    FeatureClass::Remove,
    FeatureClass::Sphere,
    FeatureClass::Torus,
    FeatureClass::RuledSurface,
    FeatureClass::Scale,
    FeatureClass::Rib,
    FeatureClass::Shell,
    FeatureClass::Flange,
    FeatureClass::Hem,
    FeatureClass::Fold,
    FeatureClass::Jog,
    FeatureClass::Unfold,
    FeatureClass::Refold,
    FeatureClass::SheetMetalFillet,
    FeatureClass::SheetMetalChamfer,
    FeatureClass::CornerClosure,
    FeatureClass::LoftedFlange,
    FeatureClass::Rip,
    FeatureClass::JoinBend,
    FeatureClass::Boss,
    FeatureClass::Rest,
    FeatureClass::Lip,
    FeatureClass::SnapFit,
];

/// The class persisted under `index`, when the index names one.
pub(crate) fn feature_class_from_index(index: usize) -> Option<FeatureClass> {
    FEATURE_CLASSES.get(index).copied()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn feature_class_table_matches_the_feature_layer_indices() {
        for (i, class) in FEATURE_CLASSES.iter().enumerate() {
            assert_eq!(class.index(), i, "{class:?}");
        }
        assert!(feature_class_from_index(FeatureClass::COUNT).is_none());
    }

    #[test]
    fn enum_api_values_round_trip() {
        for v in 0..2 {
            assert_eq!(DesignType::from_api(v).unwrap().api_value(), v);
        }
        for v in 0..3 {
            assert_eq!(DesignIntent::from_api(v).unwrap().api_value(), v);
        }
        assert!(DesignType::from_api(2).is_none());
        assert!(DesignIntent::from_api(3).is_none());
        assert!(DesignIntent::from_api(-1).is_none());
    }
}

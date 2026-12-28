//! The API classes the host registers in the binding type registry, wired from the product
//! crates.
//!
//! The core namespace carries the classes the host itself implements (the application,
//! script management, collections and the event family). Product namespaces register the
//! classes their crates define, each with its settled `classType` string; the feature
//! classes come straight from the feature layer, so a class added there reaches the binding
//! through this table. The construction entities and their definitions come from the design
//! layer the same way: every definition class takes its `classType` from the design crate,
//! and its base is the abstract definition class of its entity kind.

use cw_design::construction::ConstructionKind;
use cw_design::construction::defs::DefinitionClass;
use cw_features::FeatureClass;

use crate::binding::{BASE_CLASS, BindingResult, NAMESPACES, TypeRegistry};

/// Every feature class of the feature layer, in its counter order.
pub const FEATURE_CLASSES: [FeatureClass; FeatureClass::COUNT] = [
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

/// The core classes the host implements: (class, base, settable properties).
pub const CORE_CLASSES: [(&str, &str, &[&str]); 14] = [
    ("cw::core::Application", BASE_CLASS, &[]),
    ("cw::core::Scripts", BASE_CLASS, &[]),
    (
        "cw::core::Script",
        BASE_CLASS,
        &["isRunOnStartup", "isVisible", "isFavorite"],
    ),
    (
        "cw::core::ScriptInput",
        BASE_CLASS,
        &[
            "isAddIn",
            "programmingLanguage",
            "name",
            "description",
            "author",
            "version",
            "targetOperatingSystem",
            "targetFolder",
            "runOnStartup",
        ],
    ),
    (
        "cw::core::APIPreferences",
        BASE_CLASS,
        &[
            "defaultScriptLanguage",
            "defaultAddInLanguage",
            "defaultPathForScriptsAndAddIns",
            "debuggingPort",
            "isDeveloperToolsEnabled",
        ],
    ),
    ("cw::core::ObjectCollection", BASE_CLASS, &[]),
    ("cw::core::Event", BASE_CLASS, &[]),
    ("cw::core::CustomEvent", "cw::core::Event", &[]),
    ("cw::core::ApplicationEvent", "cw::core::Event", &[]),
    ("cw::core::EventArgs", BASE_CLASS, &[]),
    ("cw::core::CustomEventArgs", "cw::core::EventArgs", &[]),
    ("cw::core::ApplicationEventArgs", "cw::core::EventArgs", &[]),
    ("cw::core::EventHandler", BASE_CLASS, &[]),
    (
        "cw::core::CustomEventHandler",
        "cw::core::EventHandler",
        &[],
    ),
];

/// The base class of every feature.
pub const FEATURE_BASE: &str = "cw::fusion::Feature";

/// Every construction definition class of the design layer.
pub const DEFINITION_CLASSES: [DefinitionClass; 25] = [
    DefinitionClass::PlaneByPlane,
    DefinitionClass::PlaneOffset,
    DefinitionClass::PlaneAtAngle,
    DefinitionClass::PlaneAtAngleOnCurvedFace,
    DefinitionClass::PlaneTangent,
    DefinitionClass::PlaneMidplane,
    DefinitionClass::PlaneTwoEdges,
    DefinitionClass::PlaneThreePoints,
    DefinitionClass::PlaneTangentAtPoint,
    DefinitionClass::PlanePath,
    DefinitionClass::PlaneOffsetThroughPoint,
    DefinitionClass::PlanePerpendicular,
    DefinitionClass::AxisByLine,
    DefinitionClass::AxisCircularFace,
    DefinitionClass::AxisPerpendicularAtPoint,
    DefinitionClass::AxisTwoPlane,
    DefinitionClass::AxisTwoPoint,
    DefinitionClass::AxisEdge,
    DefinitionClass::AxisNormalToFaceAtPoint,
    DefinitionClass::PointPoint,
    DefinitionClass::PointTwoEdges,
    DefinitionClass::PointThreePlanes,
    DefinitionClass::PointEdgePlane,
    DefinitionClass::PointCenter,
    DefinitionClass::PointPath,
];

/// The construction entity kinds.
pub const CONSTRUCTION_KINDS: [ConstructionKind; 3] = [
    ConstructionKind::Plane,
    ConstructionKind::Axis,
    ConstructionKind::Point,
];

/// The entity kind a definition class defines. The match has no catch-all arm, so a
/// definition class added to the design layer stops this crate compiling until it is
/// listed here and in [`DEFINITION_CLASSES`].
#[must_use]
pub const fn definition_kind(class: DefinitionClass) -> ConstructionKind {
    match class {
        DefinitionClass::PlaneByPlane
        | DefinitionClass::PlaneOffset
        | DefinitionClass::PlaneAtAngle
        | DefinitionClass::PlaneAtAngleOnCurvedFace
        | DefinitionClass::PlaneTangent
        | DefinitionClass::PlaneMidplane
        | DefinitionClass::PlaneTwoEdges
        | DefinitionClass::PlaneThreePoints
        | DefinitionClass::PlaneTangentAtPoint
        | DefinitionClass::PlanePath
        | DefinitionClass::PlaneOffsetThroughPoint
        | DefinitionClass::PlanePerpendicular => ConstructionKind::Plane,
        DefinitionClass::AxisByLine
        | DefinitionClass::AxisCircularFace
        | DefinitionClass::AxisPerpendicularAtPoint
        | DefinitionClass::AxisTwoPlane
        | DefinitionClass::AxisTwoPoint
        | DefinitionClass::AxisEdge
        | DefinitionClass::AxisNormalToFaceAtPoint => ConstructionKind::Axis,
        DefinitionClass::PointPoint
        | DefinitionClass::PointTwoEdges
        | DefinitionClass::PointThreePlanes
        | DefinitionClass::PointEdgePlane
        | DefinitionClass::PointCenter
        | DefinitionClass::PointPath => ConstructionKind::Point,
    }
}

/// The construction entity class of a kind and its settable properties. Planes and axes
/// carry `isExtended`; points do not have it.
#[must_use]
pub const fn construction_class(kind: ConstructionKind) -> (&'static str, &'static [&'static str]) {
    match kind {
        ConstructionKind::Plane => (
            "cw::fusion::ConstructionPlane",
            &[
                "name",
                "isLightBulbOn",
                "transform",
                "displayBounds",
                "isExtended",
            ],
        ),
        ConstructionKind::Axis => (
            "cw::fusion::ConstructionAxis",
            &["name", "isLightBulbOn", "isExtended"],
        ),
        ConstructionKind::Point => ("cw::fusion::ConstructionPoint", &["name", "isLightBulbOn"]),
    }
}

/// The abstract definition class every definition of a kind derives from.
#[must_use]
pub const fn definition_base(kind: ConstructionKind) -> &'static str {
    match kind {
        ConstructionKind::Plane => "cw::fusion::ConstructionPlaneDefinition",
        ConstructionKind::Axis => "cw::fusion::ConstructionAxisDefinition",
        ConstructionKind::Point => "cw::fusion::ConstructionPointDefinition",
    }
}

/// The API class type for a class type a product crate reports: its namespace path
/// (`fusion::ExtrudeFeature`) under the API's root namespace `cw`, whatever root the
/// product crate uses.
#[must_use]
pub fn api_class_type(product_class_type: &str) -> String {
    let path = product_class_type
        .split_once("::")
        .map_or(product_class_type, |(_, path)| path);
    format!("cw::{path}")
}

/// A registry with every namespace loaded (core first) and every class the host and the
/// product crates provide.
pub fn api_registry() -> BindingResult<TypeRegistry> {
    let mut registry = TypeRegistry::new();
    for namespace in NAMESPACES {
        registry.load_namespace(namespace)?;
    }
    for (class_type, base, properties) in CORE_CLASSES {
        registry.register(class_type, base, properties)?;
    }
    registry.register(FEATURE_BASE, BASE_CLASS, &["name", "isSuppressed"])?;
    for class in FEATURE_CLASSES {
        registry.register(
            &api_class_type(class.class_type()),
            FEATURE_BASE,
            &["name", "isSuppressed"],
        )?;
    }
    for kind in CONSTRUCTION_KINDS {
        let (class_type, properties) = construction_class(kind);
        registry.register(class_type, BASE_CLASS, properties)?;
        registry.register(definition_base(kind), BASE_CLASS, &[])?;
    }
    for class in DEFINITION_CLASSES {
        registry.register(
            &api_class_type(class.class_type()),
            definition_base(definition_kind(class)),
            &[],
        )?;
    }
    Ok(registry)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::binding::Handle;

    #[test]
    fn feature_table_covers_every_class_once() {
        let mut seen = [false; FeatureClass::COUNT];
        for class in FEATURE_CLASSES {
            assert!(!seen[class.index()], "{class:?} listed twice");
            seen[class.index()] = true;
        }
        assert!(seen.iter().all(|&listed| listed));
    }

    #[test]
    fn registry_wraps_features_and_host_classes() {
        let registry = api_registry().unwrap();
        let construction = 2 * CONSTRUCTION_KINDS.len() + DEFINITION_CLASSES.len();
        assert_eq!(
            registry.len(),
            1 + CORE_CLASSES.len() + 1 + FeatureClass::COUNT + construction
        );
        let extrude = registry
            .wrap(
                Some(&Handle::new(
                    1,
                    api_class_type(FeatureClass::Extrude.class_type()),
                )),
                FEATURE_BASE,
            )
            .unwrap();
        assert_eq!(extrude.class_type, "cw::fusion::ExtrudeFeature");
        assert!(registry.cast(FEATURE_BASE, Some(&extrude)).is_some());
        assert!(registry.cast(BASE_CLASS, Some(&extrude)).is_some());
        assert!(registry.cast("cw::core::Script", Some(&extrude)).is_none());
        assert!(registry.is_subclass("cw::core::CustomEvent", "cw::core::Event"));
        let script = registry
            .wrap(Some(&Handle::new(2, "cw::core::Script")), BASE_CLASS)
            .unwrap();
        assert!(registry.set_attribute(&script, "isFavorite").is_ok());
        assert!(registry.set_attribute(&script, "name").is_err());
        assert_eq!(
            registry.classes_in("fusion").count(),
            1 + FeatureClass::COUNT + construction
        );
    }

    #[test]
    fn construction_definitions_wrap_and_cast_through_their_kind_base() {
        let mut seen = std::collections::BTreeSet::new();
        for class in DEFINITION_CLASSES {
            assert!(
                seen.insert(api_class_type(class.class_type())),
                "{class:?} listed twice"
            );
        }
        let registry = api_registry().unwrap();
        let offset = registry
            .wrap(
                Some(&Handle::new(
                    3,
                    api_class_type(DefinitionClass::PlaneOffset.class_type()),
                )),
                BASE_CLASS,
            )
            .unwrap();
        assert_eq!(
            offset.class_type,
            "cw::fusion::ConstructionPlaneOffsetDefinition"
        );
        let plane_base = definition_base(ConstructionKind::Plane);
        assert!(registry.cast(plane_base, Some(&offset)).is_some());
        assert!(
            registry
                .cast(definition_base(ConstructionKind::Axis), Some(&offset))
                .is_none()
        );
        assert!(registry.is_subclass(
            &api_class_type(DefinitionClass::PointCenter.class_type()),
            definition_base(ConstructionKind::Point)
        ));
        assert!(registry.is_subclass(
            &api_class_type(DefinitionClass::AxisEdge.class_type()),
            definition_base(ConstructionKind::Axis)
        ));
    }

    #[test]
    fn construction_entities_expose_their_settable_properties() {
        let registry = api_registry().unwrap();
        let wrap = |kind| {
            registry
                .wrap(
                    Some(&Handle::new(4, construction_class(kind).0)),
                    BASE_CLASS,
                )
                .unwrap()
        };
        let plane = wrap(ConstructionKind::Plane);
        for property in [
            "name",
            "isLightBulbOn",
            "transform",
            "displayBounds",
            "isExtended",
        ] {
            assert!(
                registry.set_attribute(&plane, property).is_ok(),
                "{property}"
            );
        }
        let axis = wrap(ConstructionKind::Axis);
        assert!(registry.set_attribute(&axis, "isExtended").is_ok());
        assert!(registry.set_attribute(&axis, "transform").is_err());
        let point = wrap(ConstructionKind::Point);
        assert!(registry.set_attribute(&point, "isLightBulbOn").is_ok());
        assert!(registry.set_attribute(&point, "isExtended").is_err());
        assert!(
            registry
                .cast(definition_base(ConstructionKind::Point), Some(&point))
                .is_none()
        );
    }
}

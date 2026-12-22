//! The Delete tool (§6): deletion by name (`featureNames`) or by type (`deleteAll` +
//! `featureType`, 57 values).
//!
//! Names are case-sensitive and may be timeline features, sketches or user parameters;
//! names not found go to `notFound` and the operation continues. Deletion order:
//! timeline items from the latest to the earliest, then the objects without a timeline
//! object (user parameters). Each deletion is attempted separately; partial success is
//! possible. Scope: the root component of the active design (§6).

use serde_json::{Value, json};

use cw_design::{Design, EntryKey, EntryKind, ParamKey};
use cw_features::FeatureClass;

use crate::server::failure_object;

/// The 57-value `featureType` enum, in schema order (§6). The three pattern names are
/// lower case, unlike the Create/Update spelling.
pub const DELETE_FEATURE_TYPES: [&str; 57] = [
    "extrude",
    "revolve",
    "sweep",
    "loft",
    "fillet",
    "chamfer",
    "shell",
    "rectangularpattern",
    "circularpattern",
    "pathpattern",
    "mirror",
    "hole",
    "thread",
    "combine",
    "splitBody",
    "splitFace",
    "thicken",
    "move",
    "scale",
    "box",
    "cylinder",
    "sphere",
    "torus",
    "coil",
    "draft",
    "replaceFace",
    "offset",
    "extend",
    "stitch",
    "unstitch",
    "boundaryFill",
    "trim",
    "rib",
    "web",
    "patch",
    "pipe",
    "deleteFace",
    "offsetFaces",
    "ruledSurface",
    "reverseNormal",
    "emboss",
    "silhouetteSplit",
    "remove",
    "baseFeature",
    "form",
    "surfaceDeleteFace",
    "copyPaste",
    "cutPaste",
    "untrim",
    "boss",
    "derive",
    "custom",
    "sketch",
    "userParameter",
    "constructionPlane",
    "constructionAxis",
    "constructionPoint",
];

/// The feature class a type maps to for `deleteAll` (§6). `None` covers `sketch` and
/// `userParameter` (handled as their own kinds) and the types with no cw-features
/// class (`shell`, `scale`, `rib`, `boss`, `silhouetteSplit`, `ruledSurface`,
/// `constructionPlane`, `constructionAxis`, `constructionPoint` — pins: such features
/// cannot exist in a design created through the design layer, so `deleteAll` finds
/// nothing for them).
#[must_use]
pub fn delete_class(feature_type: &str) -> Option<FeatureClass> {
    match feature_type {
        "extrude" => Some(FeatureClass::Extrude),
        "revolve" => Some(FeatureClass::Revolve),
        "sweep" => Some(FeatureClass::Sweep),
        "loft" => Some(FeatureClass::Loft),
        "fillet" => Some(FeatureClass::Fillet),
        "chamfer" => Some(FeatureClass::Chamfer),
        "rectangularpattern" => Some(FeatureClass::RectangularPattern),
        "circularpattern" => Some(FeatureClass::CircularPattern),
        "pathpattern" => Some(FeatureClass::PathPattern),
        "mirror" => Some(FeatureClass::Mirror),
        "hole" => Some(FeatureClass::Hole),
        "thread" => Some(FeatureClass::Thread),
        "combine" => Some(FeatureClass::Combine),
        "splitBody" => Some(FeatureClass::SplitBody),
        "splitFace" => Some(FeatureClass::SplitFace),
        "thicken" => Some(FeatureClass::Thicken),
        "move" => Some(FeatureClass::Move),
        "box" => Some(FeatureClass::Box),
        "cylinder" => Some(FeatureClass::Cylinder),
        "sphere" => Some(FeatureClass::Sphere),
        "torus" => Some(FeatureClass::Torus),
        "coil" => Some(FeatureClass::Coil),
        "draft" => Some(FeatureClass::Draft),
        "replaceFace" => Some(FeatureClass::ReplaceFace),
        "offset" => Some(FeatureClass::Offset),
        "extend" => Some(FeatureClass::Extend),
        "stitch" => Some(FeatureClass::Stitch),
        "unstitch" => Some(FeatureClass::Unstitch),
        "boundaryFill" => Some(FeatureClass::BoundaryFill),
        "trim" => Some(FeatureClass::Trim),
        "web" => Some(FeatureClass::Web),
        "patch" => Some(FeatureClass::Patch),
        "pipe" => Some(FeatureClass::Pipe),
        "deleteFace" => Some(FeatureClass::DeleteFace),
        "offsetFaces" => Some(FeatureClass::OffsetFaces),
        "reverseNormal" => Some(FeatureClass::ReverseNormal),
        "emboss" => Some(FeatureClass::Emboss),
        "remove" => Some(FeatureClass::Remove),
        "baseFeature" => Some(FeatureClass::BaseFeature),
        "form" => Some(FeatureClass::Form),
        "surfaceDeleteFace" => Some(FeatureClass::SurfaceDeleteFace),
        "copyPaste" => Some(FeatureClass::CopyPasteBodies),
        "cutPaste" => Some(FeatureClass::CutPasteBodies),
        "untrim" => Some(FeatureClass::Untrim),
        "derive" => Some(FeatureClass::Derive),
        "custom" => Some(FeatureClass::Custom),
        _ => None,
    }
}

/// A resolved deletion target: a timeline entry or a user parameter (§6).
enum Target {
    /// A timeline entry (feature or sketch), with its item index for the ordering.
    Timeline { key: EntryKey, index: i64 },
    /// A user parameter, in request order.
    Parameter(ParamKey),
}

/// Runs one Delete call (§6).
pub fn run(design: &mut Design, args: &Value) -> Value {
    // The enum check runs first: an invalid type is an error in either mode.
    if let Some(feature_type) = args.get("featureType").and_then(Value::as_str)
        && !DELETE_FEATURE_TYPES.contains(&feature_type)
    {
        return failure_object(format!("unknown featureType {feature_type}"));
    }
    let delete_all = args
        .get("deleteAll")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    if delete_all {
        // Mode 2 (§6): deleteAll true with featureType; the schema marks featureNames
        // required but mode 2 does not send it (U-18: the handler accepts it).
        let Some(feature_type) = args.get("featureType").and_then(Value::as_str) else {
            return failure_object("missing required property featureType");
        };
        return delete_by_type(design, feature_type);
    }
    // Mode 1 (§6): by name. An error when deleteAll is not true and featureNames is
    // missing.
    let Some(names) = args.get("featureNames").and_then(Value::as_array) else {
        return failure_object("missing required property featureNames");
    };
    delete_by_name(design, names)
}

/// Mode 1 (§6): resolve the names (case-sensitive), order timeline targets latest to
/// earliest, then delete each separately.
fn delete_by_name(design: &mut Design, names: &[Value]) -> Value {
    let mut targets: Vec<Target> = Vec::new();
    let mut not_found: Vec<Value> = Vec::new();
    let mut errors: Vec<Value> = Vec::new();
    for name in names {
        let Some(name) = name.as_str() else {
            not_found.push(name.clone());
            continue;
        };
        // A timeline feature or sketch, by name (case-sensitive).
        let mut found: Option<(EntryKey, i64)> = None;
        for key in design.entries() {
            if design.entry_name(key).ok().as_deref() == Some(name) {
                let index = design.entry_item_index(key).unwrap_or(0);
                found = Some((key, index));
                break;
            }
        }
        if let Some((key, index)) = found {
            targets.push(Target::Timeline { key, index });
            continue;
        }
        // A user parameter (§6: names may be timeline features, sketches or user
        // parameters).
        match design.user_parameter_by_name(Some(name)) {
            Ok(Some(key)) => targets.push(Target::Parameter(key)),
            _ => not_found.push(json!(name)),
        }
    }
    // Order: timeline items latest to earliest; the parameters keep their request order
    // and follow (§6; the sketch/parameter relative order is U-42, pinned: parameters
    // after every timeline item).
    targets.sort_by(|a, b| match (a, b) {
        (Target::Timeline { index: ia, .. }, Target::Timeline { index: ib, .. }) => ib.cmp(ia),
        (Target::Timeline { .. }, Target::Parameter(_)) => std::cmp::Ordering::Less,
        (Target::Parameter(_), Target::Timeline { .. }) => std::cmp::Ordering::Greater,
        (Target::Parameter(_), Target::Parameter(_)) => std::cmp::Ordering::Equal,
    });
    let matched = !targets.is_empty();
    let mut deleted = 0;
    for target in targets {
        match target {
            Target::Timeline { key, .. } => {
                let word = entry_word(design, key);
                let name = design.entry_name(key).unwrap_or_default();
                if matches!(design.delete_object(key), Ok(true)) {
                    deleted += 1;
                } else {
                    errors.push(delete_error(word, &name));
                }
            }
            Target::Parameter(key) => {
                let name = design.parameter_name(key).unwrap_or_default();
                if matches!(design.delete_parameter(key), Ok(true)) {
                    deleted += 1;
                } else {
                    errors.push(delete_error("userParameter", &name));
                }
            }
        }
    }
    let mut value = result(deleted, errors);
    // `notFound` is always present when nothing matched, otherwise only when non-empty.
    if !matched || !not_found.is_empty() {
        value["notFound"] = Value::Array(not_found);
    }
    value
}

/// The type word of a timeline entry, for the per-item error text.
fn entry_word(design: &Design, key: EntryKey) -> &'static str {
    match design.entry_kind(key) {
        Some(EntryKind::Sketch) => "sketch",
        _ => "feature",
    }
}

/// One per-item error: plain text naming the type and the item.
fn delete_error(word: &str, name: &str) -> Value {
    json!(format!("Could not delete {word} '{name}'"))
}

/// Mode 2 (§6): every entry of one type, timeline latest to earliest, then the user
/// parameters.
fn delete_by_type(design: &mut Design, feature_type: &str) -> Value {
    let mut timeline: Vec<(EntryKey, i64)> = Vec::new();
    let mut parameters: Vec<ParamKey> = Vec::new();
    match feature_type {
        "sketch" => {
            for key in design.entries() {
                if matches!(design.entry_kind(key), Some(EntryKind::Sketch)) {
                    let index = design.entry_item_index(key).unwrap_or(0);
                    timeline.push((key, index));
                }
            }
        }
        "userParameter" => {
            // Every user parameter of the design (§6 scope: root component).
            parameters.extend(design.user_parameters());
        }
        _ => {
            if let Some(class) = delete_class(feature_type) {
                for key in design.entries() {
                    if design.entry_kind(key) == Some(EntryKind::Feature(class)) {
                        let index = design.entry_item_index(key).unwrap_or(0);
                        timeline.push((key, index));
                    }
                }
            }
            // A type with no cw-features class finds nothing (pin above).
        }
    }
    // Timeline latest to earliest (§6).
    timeline.sort_by_key(|a| std::cmp::Reverse(a.1));
    let mut deleted = 0;
    let mut errors: Vec<Value> = Vec::new();
    for (key, _) in timeline {
        let name = design.entry_name(key).unwrap_or_default();
        if matches!(design.delete_object(key), Ok(true)) {
            deleted += 1;
        } else {
            errors.push(delete_error(feature_type, &name));
        }
    }
    for key in parameters {
        let name = design.parameter_name(key).unwrap_or_default();
        if matches!(design.delete_parameter(key), Ok(true)) {
            deleted += 1;
        } else {
            errors.push(delete_error(feature_type, &name));
        }
    }
    let mut value = result(deleted, errors);
    value["featureType"] = json!(feature_type);
    value
}

/// The result shape (§6): `success` is true even when some or all deletions failed;
/// `errors` (plain strings) appears only when non-empty.
fn result(deleted: usize, errors: Vec<Value>) -> Value {
    let mut object = serde_json::Map::new();
    object.insert("success".to_owned(), json!(true));
    object.insert(
        "message".to_owned(),
        json!(if deleted == 1 {
            "Deleted 1 item.".to_owned()
        } else {
            format!("Deleted {deleted} items.")
        }),
    );
    object.insert("deletedCount".to_owned(), json!(deleted));
    if !errors.is_empty() {
        object.insert("errors".to_owned(), Value::Array(errors));
    }
    Value::Object(object)
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_design::{NewDesignOptions, ValueInput};

    fn design() -> Design {
        Design::new(NewDesignOptions::default())
    }

    #[test]
    fn type_list_has_57_values_with_lowercase_patterns() {
        assert_eq!(DELETE_FEATURE_TYPES.len(), 57);
        assert!(DELETE_FEATURE_TYPES.contains(&"rectangularpattern"));
        assert!(DELETE_FEATURE_TYPES.contains(&"circularpattern"));
        assert!(DELETE_FEATURE_TYPES.contains(&"pathpattern"));
        // The Create/Update spelling is absent here (§6).
        assert!(!DELETE_FEATURE_TYPES.contains(&"rectangularPattern"));
    }

    #[test]
    fn missing_names_errors() {
        // Mode 2 sends no featureNames; mode 1 without names is an error (§6).
        let value = run(&mut design(), &json!({}));
        assert_eq!(value["error"], "missing required property featureNames");
    }

    #[test]
    fn delete_all_without_type_errors() {
        let value = run(&mut design(), &json!({"deleteAll": true}));
        assert_eq!(value["error"], "missing required property featureType");
    }

    #[test]
    fn unknown_type_errors() {
        let value = run(
            &mut design(),
            &json!({"deleteAll": true, "featureType": "nope"}),
        );
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("unknown featureType")
        );
    }

    #[test]
    fn delete_by_name_removes_a_feature() {
        let mut design = design();
        design.add_feature(FeatureClass::Box, &[]).unwrap();
        let value = run(&mut design, &json!({"featureNames": ["Box1"]}));
        assert_eq!(value["success"], true);
        assert_eq!(value["deletedCount"], 1);
        assert!(design.entries().is_empty());
    }

    #[test]
    fn delete_by_name_reports_not_found_and_continues() {
        let mut design = design();
        design.add_feature(FeatureClass::Box, &[]).unwrap();
        let value = run(
            &mut design,
            &json!({"featureNames": ["Nope", "Box1", "AlsoNope"]}),
        );
        assert_eq!(value["success"], true);
        assert_eq!(value["deletedCount"], 1);
        assert_eq!(value["notFound"], json!(["Nope", "AlsoNope"]));
        // Names are case-sensitive (§6).
        let value = run(&mut design, &json!({"featureNames": ["box1"]}));
        assert_eq!(value["deletedCount"], 0);
        assert_eq!(value["notFound"], json!(["box1"]));
        // Nothing matched: `notFound` is present even when empty.
        let value = run(&mut design, &json!({"featureNames": []}));
        assert_eq!(value["notFound"], json!([]));
        // Everything matched: no `notFound`, no `errors`.
        design.add_feature(FeatureClass::Box, &[]).unwrap();
        let name = design.entry_name(design.entries()[0]).unwrap();
        let value = run(&mut design, &json!({"featureNames": [name]}));
        assert!(value.get("notFound").is_none());
        assert!(value.get("errors").is_none());
    }

    #[test]
    fn delete_order_is_latest_first() {
        let mut design = design();
        design.add_feature(FeatureClass::Box, &[]).unwrap();
        design.add_feature(FeatureClass::Cylinder, &[]).unwrap();
        design.add_feature(FeatureClass::Sphere, &[]).unwrap();
        // Delete the two outer features by name; the middle one survives.
        let value = run(&mut design, &json!({"featureNames": ["Box1", "Sphere1"]}));
        assert_eq!(value["deletedCount"], 2);
        assert_eq!(design.entries().len(), 1);
        assert_eq!(design.entry_name(design.entries()[0]).unwrap(), "Cylinder1");
    }

    #[test]
    fn delete_by_type_removes_every_feature_of_one_class() {
        let mut design = design();
        design.add_feature(FeatureClass::Box, &[]).unwrap();
        design.add_feature(FeatureClass::Box, &[]).unwrap();
        design.add_feature(FeatureClass::Cylinder, &[]).unwrap();
        let value = run(
            &mut design,
            &json!({"deleteAll": true, "featureType": "box"}),
        );
        assert_eq!(value["success"], true);
        assert_eq!(value["deletedCount"], 2);
        assert_eq!(value["featureType"], "box");
        assert!(value.get("notFound").is_none());
        assert_eq!(design.entries().len(), 1);
    }

    #[test]
    fn delete_all_user_parameters() {
        let mut design = design();
        design
            .add_user_parameter("d1", &ValueInput::Real(1.0), "cm", "")
            .unwrap();
        design
            .add_user_parameter("d2", &ValueInput::Real(2.0), "cm", "")
            .unwrap();
        let value = run(
            &mut design,
            &json!({"deleteAll": true, "featureType": "userParameter"}),
        );
        assert_eq!(value["deletedCount"], 2);
    }

    #[test]
    fn delete_all_sketches() {
        let mut design = design();
        design.add_sketch(Some("Sketch1")).unwrap();
        let value = run(
            &mut design,
            &json!({"deleteAll": true, "featureType": "sketch"}),
        );
        assert_eq!(value["deletedCount"], 1);
    }

    #[test]
    fn delete_all_of_a_class_with_no_design_class_finds_nothing() {
        // shell, scale, rib, boss, silhouetteSplit, ruledSurface and the construction
        // types have no cw-features class (pin): deleteAll finds nothing.
        let mut design = design();
        design.add_feature(FeatureClass::Box, &[]).unwrap();
        let value = run(
            &mut design,
            &json!({"deleteAll": true, "featureType": "shell"}),
        );
        assert_eq!(value["success"], true);
        assert_eq!(value["deletedCount"], 0);
        assert_eq!(design.entries().len(), 1);
        for qt in ["scale", "rib", "boss", "silhouetteSplit", "ruledSurface"] {
            assert!(delete_class(qt).is_none(), "{qt}");
        }
    }

    #[test]
    fn class_mapping_covers_the_documented_types() {
        assert_eq!(
            delete_class("copyPaste"),
            Some(FeatureClass::CopyPasteBodies)
        );
        assert_eq!(delete_class("cutPaste"), Some(FeatureClass::CutPasteBodies));
        assert_eq!(delete_class("pathpattern"), Some(FeatureClass::PathPattern));
        assert_eq!(delete_class("custom"), Some(FeatureClass::Custom));
    }
}

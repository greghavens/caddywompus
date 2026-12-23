//! Differential pins for the open questions in `UNCERTAIN.md`.
//!
//! Each ignored test encodes the behavior the crate **models** today for one registered
//! question. When the oracle (real Fusion) confirms or refutes an item, unpin the test,
//! fix the model if refuted, and move the item to the settled record.
//!
//! The geometry questions (SM-1..SM-6) and the tolerance window (SM-7) landed with the
//! §9 resolution pass of 2026-12-21; SM-2 is settled and runs active, the rest stay ignored.

use cw_features::extrude::{ProfileGeometry, ProfileShape};
use cw_features::{Component, ExtentEntity, FeatureErrorCode, ValueInput};
use cw_math::{Point3, Vector3};
use cw_sheetmetal::enums::{
    BendReliefShapes, CornerClosureTypes, ThreeBendReliefShapes, TwoBendCornerOverridePlacements,
    TwoBendReliefShapes,
};
use cw_sheetmetal::flanges::{FlangeFeatureInput, FlangeFeatures};
use cw_sheetmetal::overrides::{
    BendRadiusOverride, BendReliefOverride, ThreeBendCornerOverride, TwoBendCornerOverride,
    corner_gate_kind, corner_override_access, corner_undefined_code,
};
use cw_sheetmetal::rules::{SheetMetalRule, SheetMetalRules};
use cw_topology::EdgeId;

#[test]
fn rule_value_expression_checks() {
    // SM-8 settled 2026-12-21: the Thickness self-reference guard lives in the
    // Thickness-kind branch of the shared set routine only — text longer than eight
    // characters containing `Thickness` is rejected pre-evaluation with the verified
    // literal (code 3); other kinds evaluate Thickness expressions freely.
    // Lower-case `thickness` skips the guard (the check is case-sensitive) and fails at
    // evaluation with "Invalid expression" (0xb5).
    let library = SheetMetalRules::library();
    let rule = library.item(0).expect("BuiltInRule1");
    let err = rule
        .thickness()
        .set_expression("Thickness / 2")
        .expect_err("guard rejects");
    assert_eq!(
        err.message(),
        "\"Thickness\" cannot be used in Thickness param"
    );
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = rule
        .thickness()
        .set_expression("thickness / 2")
        .expect_err("evaluation fails");
    assert_eq!(err.message(), "Invalid expression");
    // The old value survives both rejections.
    assert_eq!(rule.thickness().expression(), "2.50 mm");
}

#[test]
#[ignore = "needs differential confirmation"]
fn override_values_survive_shape_change() {
    // SM-9 (map U-21): the modeled reading — values given to `setOverride` survive a later
    // shape change; switching to a shape that does not use the value makes the accessors
    // read null, and switching back makes the stored values readable again.
    let mut relief = BendReliefOverride::input();
    assert!(relief.set_override(
        BendReliefShapes::Straight,
        Some(ValueInput::Real(0.1)),
        Some(ValueInput::Real(0.05)),
        Some(ValueInput::Real(0.2)),
    ));
    assert!(relief.set_shape(BendReliefShapes::Tear));
    assert!(relief.width_value().is_none());
    assert!(relief.set_shape(BendReliefShapes::Straight));
    assert_eq!(relief.width_value(), Some(&ValueInput::Real(0.1)));

    let mut two = TwoBendCornerOverride::input();
    assert!(two.set_override(
        TwoBendReliefShapes::Round,
        Some(ValueInput::Real(0.2)),
        TwoBendCornerOverridePlacements::Vertex,
    ));
    assert!(two.set_shape(TwoBendReliefShapes::Tear));
    assert!(two.size_value().is_none());
    assert!(two.set_shape(TwoBendReliefShapes::Round));
    assert_eq!(two.size_value(), Some(&ValueInput::Real(0.2)));

    let mut three = ThreeBendCornerOverride::input();
    assert!(three.set_override(
        ThreeBendReliefShapes::RoundWithRadius,
        Some(ValueInput::Real(0.15)),
    ));
    assert!(three.set_shape(ThreeBendReliefShapes::FullRound));
    assert!(three.radius_value().is_none());
    assert!(three.set_shape(ThreeBendReliefShapes::RoundWithRadius));
    assert_eq!(three.radius_value(), Some(&ValueInput::Real(0.15)));
}

#[test]
#[ignore = "needs differential confirmation"]
fn no_parameter_allocation_model() {
    // SM-10 (map U-4): the modeled reading — the crate stores raw value expressions and
    // allocates no parameter names (no `d1`/`d2`/... registry on rules). A set stores the
    // given text verbatim and the expression getter reads it back unchanged.
    let library = SheetMetalRules::library();
    let rule = library.item(0).expect("BuiltInRule1");
    rule.thickness().set_expression("3.5 mm").expect("stores");
    assert_eq!(rule.thickness().expression(), "3.5 mm");
    rule.bend_radius().set_expression("1.5 mm").expect("stores");
    assert_eq!(rule.bend_radius().expression(), "1.5 mm");
}

#[test]
fn thickness_refresh_report_text() {
    // SM-11 settled 2026-12-21: the refresh `updateSMRuleParametersForThicknessChangeWithChecks`
    // re-checks every dependent expression against the new thickness — strict `<`
    // bounds, short-circuit at the first violation — and its dynamic report
    // "<name> %1% < %2% min" is appended to "Thickness set failed: " by the XLayer caller
    // (code 3, throw line 0xaf). The refresh runs before the whole-rule Round relief check.
    let library = SheetMetalRules::library();
    let rule = library.item(0).expect("BuiltInRule1");
    // Set-time Thickness minimum: below 1e-6 cm fails with the set-time message.
    let err = rule.thickness().set_value(-1.0).expect_err("below minimum");
    assert!(err.message().starts_with("Thickness set failed: "));
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    // Reachable refresh failure: at thickness 0.0015 cm the expression "Thickness / 2"
    // evaluates to 0.00075 cm — below the 0.001 bend-radius refresh bound. The miter-gap
    // check runs first and passes (0.0015 >= 1e-5), so the report names Bend Radius.
    rule.bend_radius()
        .set_expression("Thickness / 2")
        .expect("valid expression");
    let err = rule
        .thickness()
        .set_value(0.0015)
        .expect_err("refresh bound violation");
    assert_eq!(
        err.message(),
        "Thickness set failed: Bend Radius 0.00075 < 0.001 min"
    );
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    // The failed set changes nothing: thickness keeps its prior expression.
    assert_eq!(rule.thickness().expression(), "2.50 mm");

    // Successful set: the refresh passes and dependents evaluate against the new thickness.
    rule.thickness().set_value(0.5).expect("thickness set");
    assert!((rule.bend_radius().value().expect("evaluates") - 0.25).abs() < 1e-12);
}

#[test]
fn empty_rename_succeeds() {
    // SM-12 settled 2026-12-22: the rename setter's only name rejection is the NULL
    // pointer gate ("Invalid name", code 3). An empty string is a valid non-NULL pointer
    // on every bridge (C++ wrapper c_str(), JS binding buffer, JSON asHString fills a
    // std::string), so "" passes the gate, the by-name lookup finds no empty-named rule,
    // and the rename succeeds — the rule takes the empty name. §22.1's "empty rename
    // fails code 3" is not reproducible from the dumped bodies.
    let library = SheetMetalRules::library();
    let design = SheetMetalRules::design("TestDesign");
    let rule = design
        .add_by_copy(&library.item(0).expect("BuiltInRule1"), "R")
        .expect("added");
    rule.set_name("").expect("empty rename accepted");
    assert_eq!(rule.name(), "");
}

#[test]
fn rename_keeps_default_preference() {
    // SM-13 settled 2026-12-21: the active-rule preference is stored by **name** —
    // getActiveRule is getRuleByName(getActiveRuleName()) and setActiveRule takes a name;
    // renaming never updates the stored name. After renaming the active rule the
    // preference still names the old name, so defaultRule reads None.
    let library = SheetMetalRules::library();
    assert_eq!(
        library.default_rule().expect("default").name(),
        "BuiltInRule1"
    );
    let rule = library.item(0).expect("BuiltInRule1");
    rule.set_name("Renamed").expect("rename allowed");
    assert_eq!(library.active_rule_name().as_deref(), Some("BuiltInRule1"));
    assert!(library.default_rule().is_none());
}

#[test]
fn rename_to_self_fails() {
    // SM-14 settled 2026-12-21: the duplicate check is the collection's name lookup — a
    // pure name match with no self-exclusion — so renaming a rule to its own current name
    // fails with "Invalid name, rule already exists" (code 3).
    let library = SheetMetalRules::library();
    let design = SheetMetalRules::design("TestDesign");
    let rule = design
        .add_by_copy(&library.item(0).expect("BuiltInRule1"), "R")
        .expect("added");
    let err = rule.set_name("R").expect_err("rename-to-self fails");
    assert_eq!(err.message(), "Invalid name, rule already exists");
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    // The failed rename changes nothing.
    assert_eq!(rule.name(), "R");
}

#[test]
#[ignore = "needs differential confirmation"]
fn built_in_names_are_locid_keys() {
    // SM-15: the modeled reading — the built-in display names are LOCID keys (the English
    // literals are the keys themselves); no localization table exists in the crate, so a
    // non-English locale would still read these names here.
    let library = SheetMetalRules::library();
    for index in 0..6 {
        let rule = library.item(index).expect("built-in rule");
        assert!(rule.name().starts_with("BuiltInRule"));
        assert!(rule.guid().is_some());
    }
}

#[test]
fn rule_value_internal_literal() {
    // SM-16 settled 2026-12-22: the product's read path never evaluates — the set routine
    // stores the evaluated `ParameterValue<double>` (value plus expression) and `value()`
    // returns the stored parameter, so no read-time evaluation-failure literal exists
    // ("ruleValue" is refuted: no dumped throw site carries it). The read path's only
    // internal-validation literals are `rule_` (value object without a rule) and `0`
    // (unknown kind), both unrepresentable in this model. The reachable sibling pins the
    // detached shape it rides on: a detached rule's setter fails with the verified
    // collection literal (code 2).
    let detached = SheetMetalRule::fail_safe();
    let err = detached.set_name("X").expect_err("detached rule");
    assert_eq!(
        err.message(),
        "InternalValidationError : parentRuleCollection_"
    );
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);

    // Reads return the stored evaluated value: BuiltInRule1 thickness 2.50 mm = 0.25 cm,
    // and its Thickness-referencing bend radius reads the same stored 0.25 cm.
    let library = SheetMetalRules::library();
    let rule = library.item(0).expect("BuiltInRule1");
    assert!((rule.thickness().value().expect("stored value") - 0.25).abs() < 1e-12);
    assert!((rule.bend_radius().value().expect("stored value") - 0.25).abs() < 1e-12);
}

#[test]
fn corner_undefined_message() {
    // SM-17 settled 2026-12-22: the Undefined (0) closure type fails the raw kind
    // comparison (`kind != 1` / `kind != 2`) before any override retrieval, so it throws
    // the same verified kind-gate literals as any wrong kind ("Not a two-bend corner
    // closure" / "Not a three-bend corner closure", code 3; `0x13b`/`0x14b` input,
    // `0x1dd`/`0x1f1` feature) — the modeled "corner relief override is not available..."
    // literal is refuted (absent from every string table).
    let err =
        corner_override_access(CornerClosureTypes::Undefined, false).expect_err("undefined type");
    assert_eq!(err.message(), "Not a two-bend corner closure");
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err =
        corner_override_access(CornerClosureTypes::Undefined, true).expect_err("undefined type");
    assert_eq!(err.message(), "Not a three-bend corner closure");
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(corner_undefined_code(), FeatureErrorCode::BadApiCallError);
    // The gate numbers match the raw kind comparisons (two-bend 1, three-bend 2).
    assert_eq!(corner_gate_kind(CornerClosureTypes::TwoBend), 1);
    assert_eq!(corner_gate_kind(CornerClosureTypes::ThreeBend), 2);
}

#[test]
fn value_setter_activates() {
    // SM-18 settled 2026-12-22: the decompiled *Value setter stores the value and then
    // writes the overridden flag (`field_0x40 = 1`), which `isOverridden` reads in the input
    // context — so setting an *Value on an inactive input override turns the override on and
    // the value accessor reads it back. The modeled "stores without activating" reading is
    // refuted. (The shape-gated relief setters behave differently — `widthValue` does not set
    // the flag — but this pin is the bend-radius case.)
    let mut radius = BendRadiusOverride::input();
    assert!(
        radius
            .set_bend_radius_value(ValueInput::Real(0.5))
            .expect("input context")
    );
    assert!(radius.is_overridden());
    assert_eq!(radius.bend_radius_value(), Some(&ValueInput::Real(0.5)));
    assert!(radius.set_override(Some(ValueInput::Real(0.25))));
    assert!(radius.is_overridden());
    assert_eq!(radius.bend_radius_value(), Some(&ValueInput::Real(0.25)));
}

#[test]
fn override_placeholders_and_placement_return() {
    // SM-19 settled 2026-12-22 (decompiled): the never-activated placeholders are the
    // constructor defaults, not the first enum value — BendRelief shape = Tear, TwoBend
    // shape = Tear and placement = Intersection, ThreeBend shape = NoReplacement. The
    // placement setter stores unconditionally in the input context (no override or shape
    // gate) and returns true; only the feature context with the override off does nothing.
    let relief = BendReliefOverride::input();
    assert!(!relief.is_overridden());
    assert_eq!(relief.shape(), BendReliefShapes::Tear);

    let mut two = TwoBendCornerOverride::input();
    assert_eq!(two.shape(), TwoBendReliefShapes::Tear);
    assert_eq!(
        two.placement(),
        TwoBendCornerOverridePlacements::Intersection
    );
    // Input context: the setter stores even while the override is off, and returns true.
    assert!(two.set_placement(TwoBendCornerOverridePlacements::Vertex));
    assert_eq!(two.placement(), TwoBendCornerOverridePlacements::Vertex);
    // ... and even when the shape does not use placement (Tear).
    assert!(two.set_override(
        TwoBendReliefShapes::Tear,
        None,
        TwoBendCornerOverridePlacements::Tangent,
    ));
    assert!(two.set_placement(TwoBendCornerOverridePlacements::Vertex));
    assert_eq!(two.placement(), TwoBendCornerOverridePlacements::Vertex);
    // Effective: active and Round — the setter still stores.
    assert!(two.set_override(
        TwoBendReliefShapes::Round,
        Some(ValueInput::Real(0.2)),
        TwoBendCornerOverridePlacements::Tangent,
    ));
    assert!(two.set_placement(TwoBendCornerOverridePlacements::Vertex));
    assert_eq!(two.placement(), TwoBendCornerOverridePlacements::Vertex);

    // Feature context with the override off: the setter does nothing and returns true.
    let mut feature = TwoBendCornerOverride::feature();
    assert!(!feature.is_overridden());
    assert_eq!(
        feature.placement(),
        TwoBendCornerOverridePlacements::Intersection
    );
    assert!(feature.set_placement(TwoBendCornerOverridePlacements::Vertex));
    assert_eq!(
        feature.placement(),
        TwoBendCornerOverridePlacements::Intersection,
        "feature context, override off: the setter does nothing"
    );

    let three = ThreeBendCornerOverride::input();
    assert_eq!(three.shape(), ThreeBendReliefShapes::NoReplacement);
}

/// SM-20: the modeled to-object extent behavior — the kind gate at set time, the negative
/// offset stored as given, the single-edge check at add.
#[test]
#[ignore = "needs differential confirmation"]
fn flange_to_object_extent_questions() {
    let features = FlangeFeatures::new();
    let mut input = features.create_edge_flange_input(vec![EdgeId::new(0)], None);
    // Wrong kind at set time: code 3 with the verified literal.
    let err = input
        .set_to_object_extent(ExtentEntity::BRepBody, ValueInput::Real(-1.0))
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(
        err.message(),
        "setToObjectExtent: toEntity must be a planar BRepFace, a ConstructionPlane, \
         a BRepVertex or a ConstructionPoint"
    );
    // Measured: the XY construction plane with offset −1 succeeds at set time; the
    // modeled BRepFace acceptance stands in for the planarity check (not checkable here).
    assert!(
        input
            .set_to_object_extent(ExtentEntity::ConstructionPlane, ValueInput::Real(-1.0))
            .is_ok()
    );
    let mut face_input = features.create_edge_flange_input(vec![EdgeId::new(0)], None);
    assert!(
        face_input
            .set_to_object_extent(ExtentEntity::BRepFace, ValueInput::Real(-1.0))
            .is_ok()
    );
    // Measured: a two-edge input accepts plane and −1 at set time; the modeled rejection
    // is at add.
    let mut two = face_input.clone();
    let _ = two.add_full_length_edge(EdgeId::new(1));
    let mut two_features = features.clone();
    let err = two_features.add(FlangeFeatureInput::Edge(two)).unwrap_err();
    assert_eq!(
        err.message(),
        "a to-object extent supports only a single edge definition"
    );
}

/// SM-21: the modeled changeFlangeType behavior — identity kept, per-kind naming counter,
/// parameters not modeled. Measured: edge→base returns true, type reads 2, name becomes
/// `BaseFlange2`, the old distance/angle parameters are gone.
#[test]
#[ignore = "needs differential confirmation"]
fn change_flange_type_renames() {
    let mut features = FlangeFeatures::new();
    let mut component = Component::new();
    let profile = component.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Circle {
            center: Point3::ORIGIN,
            radius: 1.0,
        },
    });
    let edge = features
        .add(FlangeFeatureInput::Edge(features.create_edge_flange_input(
            vec![EdgeId::new(0)],
            Some(ValueInput::Real(2.0)),
        )))
        .unwrap();
    assert_eq!(edge.name(), "EdgeFlange");
    // The modeled counter gives the first base the plain name; the measured BaseFlange2
    // implies a prior base (or different counter semantics) — unsettled.
    let base_input = features.create_base_flange_input(vec![profile]).unwrap();
    assert!(
        features
            .change_flange_type(edge.id(), FlangeFeatureInput::Base(base_input))
            .unwrap()
    );
    let changed = features.item(edge.id().index() as usize).unwrap();
    assert_eq!(changed.definition_type() as i32, 2);
    // Modeled: "BaseFlange" (first base); measured in the fixture: "BaseFlange2".
    assert_eq!(changed.name(), "BaseFlange");
}

/// SM-22: the modeled distanceTwo messages — the verified fragment for the wrong mode and
/// the definition-side literal for the null rejection.
#[test]
fn contour_distance_two_messages() {
    // SM-22 settled 2026-12-22: both message texts are verified verbatim from the
    // input-side distanceTwo(value) body. The wrong-mode literal is the full string
    // (the string-dump tool split it on the em dash, leaving only the tail fragment
    // " call setTwoSidesDirection() first" in the dumped table); the null-rejection
    // literal is the input body's own inline string, not borrowed from the definition.
    let features = FlangeFeatures::new();
    let mut input = features.create_contour_flange_input(vec![], ValueInput::Real(1.0));
    let err = input
        .set_distance_two(Some(ValueInput::Real(2.0)))
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(
        err.message(),
        "distanceTwo only applies to a two-sided direction — call setTwoSidesDirection() first"
    );
    input.set_two_sides_direction(ValueInput::Real(1.0), ValueInput::Real(2.0));
    let err = input.set_distance_two(None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(err.message(), "distanceTwo must not be null");
}

/// SM-23: the geometry-dependent edge checks are unmodeled — add succeeds with any
/// EdgeId (the feature-context setter literals are exercised in the crate's unit tests
/// with the modeled override-shape texts).
#[test]
#[ignore = "needs differential confirmation"]
fn edge_definition_geometry_checks_unmodeled() {
    let mut features = FlangeFeatures::new();
    // No linearity, outside-boundary or body checks: any EdgeId passes add.
    let feature = features
        .add(FlangeFeatureInput::Edge(features.create_edge_flange_input(
            vec![EdgeId::new(999)],
            Some(ValueInput::Real(2.0)),
        )))
        .unwrap();
    assert_eq!(feature.definition_type() as i32, 1);
    // The two-offsets end-vertex resolution and the width-vs-edge-length literals are
    // likewise unmodeled (UNCERTAIN SM-23).
    let mut input = features.create_edge_flange_input(vec![], Some(ValueInput::Real(2.0)));
    let _ = input.add_two_offsets_edge(
        EdgeId::new(0),
        ValueInput::Real(-1.0),
        ValueInput::Real(1.0),
    );
    assert!(features.add(FlangeFeatureInput::Edge(input)).is_ok());
}

/// SM-24: the unrepresentable factory/setter paths — the reachable ones carry their
/// verified literals; the null/range paths cannot be exercised.
#[test]
#[ignore = "needs differential confirmation"]
fn unrepresentable_factory_literals() {
    let features = FlangeFeatures::new();
    // Reachable: the empty-profile base factory literal.
    let err = features.create_base_flange_input(vec![]).unwrap_err();
    assert_eq!(err.message(), "profiles must contain at least one profile");
    // Unrepresentable: a null profile element ("profile must not be null") — ProfileId
    // has no null. The contour factory is infallible on the modeled surface
    // ("distance must not be null" cannot fire).
    let mut component = Component::new();
    let profile = component.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Circle {
            center: Point3::ORIGIN,
            radius: 1.0,
        },
    });
    let contour = features.create_contour_flange_input(vec![profile], ValueInput::Real(1.0));
    assert_eq!(
        contour.direction(),
        cw_sheetmetal::enums::FlangeDirections::OneSide
    );
    // Unrepresentable: "invalid flange orientation" (out-of-range i32) and the bend
    // position raw range rejection — the enums cover exactly the accepted values.
    let mut base = features.create_base_flange_input(vec![profile]).unwrap();
    for orientation in [
        cw_sheetmetal::enums::FlangeOrientations::SideOne,
        cw_sheetmetal::enums::FlangeOrientations::SideTwo,
        cw_sheetmetal::enums::FlangeOrientations::Centered,
    ] {
        assert!(base.set_orientation(orientation));
    }
}

/// SM-25: the lofted-flange pair check — the collection cannot inspect `ProfileId`
/// geometry, so the both-open/both-closed check is modeled as a pure helper and the
/// setter itself accepts any non-null pair (the kernel rejects a mixed pair at set time
/// with the verified literal).
#[test]
#[ignore = "needs differential confirmation"]
fn lofted_pair_check_deferred_to_geometry() {
    use cw_sheetmetal::lofted::{LoftedFlangeFeatures, lofted_pair_check};
    let mut component = Component::new();
    let closed = component.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Circle {
            center: Point3::ORIGIN,
            radius: 1.0,
        },
    });
    let open = component.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Polygon {
            points: vec![
                Point3::ORIGIN,
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(1.0, 1.0, 0.0),
            ],
            closed: false,
        },
    });
    // The helper rejects the mixed pair with the verified literal.
    assert_eq!(
        lofted_pair_check(true, false),
        Some("All profiles must be of the same type: either both open or both closed")
    );
    // The setter cannot resolve closedness: it accepts the mixed pair.
    let mut features = LoftedFlangeFeatures::new();
    let mut input = features.create_input(closed, closed);
    assert!(
        input
            .set_profiles(Some(vec![Some(closed), Some(open)]))
            .unwrap()
    );
    // And add succeeds with the mixed pair (geometry is never inspected at add).
    input.set_facet_control_by_facet_number(Some(ValueInput::Real(8.0)));
    assert!(features.add(input).is_ok());
}

/// SM-26: the input-side facet setters' null path returns false and stores nothing
/// (no visible literal was captured for their throw site); a facet-number expression is
/// stored untruncated — whether the kernel truncates after evaluating it is unverified.
#[test]
#[ignore = "needs differential confirmation"]
fn lofted_input_facet_null_and_expression() {
    use cw_sheetmetal::lofted::LoftedFlangeFeatures;
    let mut component = Component::new();
    let start = component.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Circle {
            center: Point3::ORIGIN,
            radius: 1.0,
        },
    });
    let end = component.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Circle {
            center: Point3::ORIGIN,
            radius: 1.0,
        },
    });
    let mut features = LoftedFlangeFeatures::new();
    let mut input = features.create_input(start, end);
    assert!(input.set_facet_control_by_facet_number(Some(ValueInput::Real(8.0))));
    // Null → false, the previous value survives (the logged literal is unverified).
    assert!(!input.set_facet_control_by_facet_number(None));
    assert_eq!(input.facet_value(), Some(&ValueInput::Real(8.0)));
    // An expression is stored as-is; add's gate checks presence only.
    let expression = ValueInput::Expression("2 * 3".to_owned());
    assert!(input.set_facet_control_by_facet_number(Some(expression.clone())));
    assert_eq!(input.facet_value(), Some(&expression));
    assert!(features.add(input).is_ok());
}

/// SM-27: the `facetControlParameter` ModelParameter integration and the U-69 residue —
/// modeled as a lightweight value+units struct (null for DieForm and for expression
/// values); the feature-side facet setters accept DieForm unconditionally (the
/// edit-request/roll-back semantics of a live feature are not modeled).
#[test]
#[ignore = "needs differential confirmation"]
fn lofted_facet_parameter_modeling() {
    use cw_sheetmetal::enums::{LoftedFlangeFacetControlTypes, LoftedFlangeFormingTypes};
    use cw_sheetmetal::lofted::LoftedFlangeFeatures;
    let mut component = Component::new();
    let start = component.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Circle {
            center: Point3::ORIGIN,
            radius: 1.0,
        },
    });
    let end = component.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Circle {
            center: Point3::ORIGIN,
            radius: 1.0,
        },
    });
    let mut features = LoftedFlangeFeatures::new();
    let mut input = features.create_input(start, end);
    input.set_facet_control_by_facet_number(Some(ValueInput::Real(8.0)));
    let mut feature = features.add(input).unwrap();
    // A real value reads back as value + role units; the real ModelParameter's `d<N>`
    // name and registry ownership are not modeled.
    let parameter = feature.facet_control_parameter().unwrap();
    assert_eq!(parameter.value(), 8.0);
    assert_eq!(parameter.units(), "");
    // DieForm → null (§7.3).
    feature.set_forming_type(LoftedFlangeFormingTypes::DieForm);
    assert!(feature.facet_control_parameter().is_none());
    // U-69 residue: the facet setters on a DieForm feature are accepted unconditionally
    // (no verified gate); the stored type reads back unchanged.
    assert!(
        feature
            .set_facet_control_by_chord_tolerance(Some(ValueInput::Real(0.1)))
            .unwrap()
    );
    assert_eq!(
        feature.facet_control(),
        LoftedFlangeFacetControlTypes::ChordTolerance
    );
    // An expression facet value has no standalone value here → null.
    feature.set_forming_type(LoftedFlangeFormingTypes::BrakeForm);
    let _ =
        feature.set_facet_control_by_facet_number(Some(ValueInput::Expression("2 * 4".to_owned())));
    assert!(feature.facet_control_parameter().is_none());
}

/// SM-28 settled: the Undefined-type add rejection throws the verified literal
/// "Unsupported Hem Feature Definition Type" (code 3) — the input-side type
/// dispatch rejects any definition type outside 1..6. The hem base name is
/// "Hem" (verified from the flange-type name resolver's hem-flagged case); the
/// first instance is plain, later instances compose the base name with the
/// per-type counter ("Hem2", …).
#[test]
fn hem_undefined_type_literal_and_naming() {
    use cw_sheetmetal::enums::BendPositionTypes;
    use cw_sheetmetal::hem::{HemFeatureInput, HemFeatures};

    // Undefined type → add fails with the verified literal (code 3).
    let mut features = HemFeatures::new();
    let err = features
        .add(features.create_hem_feature_input())
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(err.message(), "Unsupported Hem Feature Definition Type");

    // Verified base name "Hem": first plain, nth "Hem{n}" per the counter.
    let mut input = HemFeatureInput::new();
    assert!(
        input
            .set_flat_hem(
                Some(EdgeId::new(7)),
                Some(ValueInput::Real(2.0)),
                false,
                BendPositionTypes::StartEdge
            )
            .unwrap()
    );
    let first = features.add(input).unwrap();
    assert_eq!(first.name(), "Hem");
    let mut second = HemFeatureInput::new();
    assert!(
        second
            .set_flat_hem(
                Some(EdgeId::new(7)),
                Some(ValueInput::Real(2.0)),
                false,
                BendPositionTypes::StartEdge
            )
            .unwrap()
    );
    let second = features.add(second).unwrap();
    assert_eq!(second.name(), "Hem2");
}

/// SM-29 settled: all six `set*Hem` vfunctions throw the verified "Invalid …
/// argument" family (each setter checked against its decompiled body), and
/// `redefineAs*Hem` delegates to the setters, so it throws the same literals.
/// The double-hem setback reuses the length literal; teardrop is checked in
/// product order edge→length→gap→radius.
#[test]
fn hem_null_value_literal_attribution() {
    use cw_sheetmetal::enums::BendPositionTypes;
    use cw_sheetmetal::hem::HemFeatureInput;

    let mut input = HemFeatureInput::new();
    // Flat null length → "Invalid length argument" (flat setter body).
    let err = input
        .set_flat_hem(
            Some(EdgeId::new(7)),
            None,
            false,
            BendPositionTypes::StartEdge,
        )
        .unwrap_err();
    assert_eq!(err.message(), "Invalid length argument");

    // Null edge → "Invalid edge argument" (verified on every setter).
    let err = input
        .set_flat_hem(
            None,
            Some(ValueInput::Real(2.0)),
            false,
            BendPositionTypes::StartEdge,
        )
        .unwrap_err();
    assert_eq!(err.message(), "Invalid edge argument");

    // Rolled null radius: the verified setter literal is "Invalid radius argument".
    let err = input
        .set_rolled_hem(
            Some(EdgeId::new(7)),
            None,
            Some(ValueInput::Real(1.0)),
            false,
            BendPositionTypes::StartEdge,
        )
        .unwrap_err();
    assert_eq!(err.message(), "Invalid radius argument");

    // Double null setback reuses the length literal — no "Invalid setback
    // argument" literal exists in the product's string region.
    let err = input
        .set_double_hem(
            Some(EdgeId::new(7)),
            Some(ValueInput::Real(0.2)),
            Some(ValueInput::Real(2.0)),
            None,
            false,
            BendPositionTypes::StartEdge,
        )
        .unwrap_err();
    assert_eq!(err.message(), "Invalid length argument");

    // Teardrop null length and gap: the product checks length before gap
    // (source lines 0x218/0x219), so the length literal wins.
    let err = input
        .set_teardrop_hem(
            Some(EdgeId::new(7)),
            None,
            None,
            Some(ValueInput::Real(0.5)),
            false,
            BendPositionTypes::StartEdge,
        )
        .unwrap_err();
    assert_eq!(err.message(), "Invalid length argument");
    let err = input
        .set_teardrop_hem(
            Some(EdgeId::new(7)),
            None,
            Some(ValueInput::Real(2.0)),
            None,
            false,
            BendPositionTypes::StartEdge,
        )
        .unwrap_err();
    assert_eq!(err.message(), "Invalid gap argument");

    // The verified flat bend-position literal.
    let err = input
        .set_flat_hem(
            Some(EdgeId::new(7)),
            Some(ValueInput::Real(2.0)),
            false,
            cw_sheetmetal::enums::BendPositionTypes::Outside,
        )
        .unwrap_err();
    assert_eq!(err.message(), "Invalid bendPositionType argument");
}

/// SM-30: the per-type hem definition members are read-only ModelParameters (`d<N>`,
/// registry-owned) in Fusion; this crate models them as typed getters throwing the
/// verified "This hem feature is not a … hem" guard. The raw `hemEdge` internal-error
/// path (code 2) is unrepresentable.
#[test]
#[ignore = "needs differential confirmation"]
fn hem_definition_member_modeling() {
    use cw_sheetmetal::enums::{BendPositionTypes, HemFeatureDefinitionTypes};
    use cw_sheetmetal::hem::{HemFeatureInput, HemFeatures};

    let mut features = HemFeatures::new();
    let mut input = HemFeatureInput::new();
    assert!(
        input
            .set_flat_hem(
                Some(EdgeId::new(7)),
                Some(ValueInput::Real(2.0)),
                false,
                BendPositionTypes::StartEdge
            )
            .unwrap()
    );
    let mut feature = features.add(input).unwrap();

    // The typed getters throw the verified guard literals on another type.
    let definition = feature.definition_mut();
    assert_eq!(definition.flat_length().unwrap(), &ValueInput::Real(2.0));
    assert_eq!(
        definition.open_gap().unwrap_err().message(),
        "This hem feature is not an open hem"
    );

    // The members are stored values, not ModelParameters: no d<N> name exists.
    // hemEdge get/set applies immediately (no timeline roll-back, no internal-error path).
    assert!(definition.set_hem_edge(EdgeId::new(3)));
    assert_eq!(definition.hem_edge(), EdgeId::new(3));

    // A redefine replaces the members (kept: hemEdge).
    assert!(
        feature
            .redefine_as_double_hem(
                Some(ValueInput::Real(0.2)),
                Some(ValueInput::Real(3.0)),
                Some(ValueInput::Real(0.5)),
                false,
                BendPositionTypes::StartEdge
            )
            .unwrap()
    );
    assert_eq!(feature.definition_type(), HemFeatureDefinitionTypes::Double);
    assert_eq!(feature.definition().hem_edge(), EdgeId::new(3));
}

/// SM-31 (map U-70): the hem redefine members apply immediately in this standalone
/// model (no timeline roll-back). Whether a failed redefine leaves the old type and
/// parameters unchanged, and whether the redefine path retains the input's parameter
/// names, are unverified.
#[test]
#[ignore = "needs differential confirmation"]
fn hem_redefine_residue_u70() {
    use cw_sheetmetal::enums::{BendPositionTypes, HemFeatureDefinitionTypes};
    use cw_sheetmetal::hem::{HemFeatureInput, HemFeatures};

    let mut features = HemFeatures::new();
    let mut input = HemFeatureInput::new();
    assert!(
        input
            .set_flat_hem(
                Some(EdgeId::new(7)),
                Some(ValueInput::Real(2.0)),
                false,
                BendPositionTypes::StartEdge
            )
            .unwrap()
    );
    let mut feature = features.add(input).unwrap();

    // Modeled: a failed call changes nothing (checks run before storing).
    let err = feature
        .redefine_as_open_hem(
            None,
            Some(ValueInput::Real(0.2)),
            false,
            BendPositionTypes::StartEdge,
        )
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(feature.definition_type(), HemFeatureDefinitionTypes::Flat);
    assert_eq!(
        feature.definition().flat_length().unwrap(),
        &ValueInput::Real(2.0)
    );

    // A successful redefine replaces type, parameters, flip and bend position, and
    // keeps hemEdge.
    assert!(
        feature
            .redefine_as_rolled_hem(
                Some(ValueInput::Real(0.5)),
                Some(ValueInput::Real(1.0)),
                true,
                BendPositionTypes::TangentToSide
            )
            .unwrap()
    );
    assert_eq!(feature.definition_type(), HemFeatureDefinitionTypes::Rolled);
    assert_eq!(feature.definition().hem_edge(), EdgeId::new(7));
    assert!(feature.definition().is_flipped());
}

/// SM-32 settled: the rip base name is "Rip" — verified from the rip feature
/// constructor (immediate in the `DcRipFeature` constructor, string-table key
/// "FeatureSheetMetalRip", stored in the same name member as the flange names).
/// The per-metatype counter composition yields "Rip2", … for later instances;
/// the first instance is plain, matching the flange/hem convention.
#[test]
fn rip_default_naming() {
    use cw_sheetmetal::rip::RipFeatures;

    let mut features = RipFeatures::new();
    let mut first = features.create_rip_feature_input();
    assert!(
        first
            .set_along_edge(Some(EdgeId::new(3)), Some(ValueInput::Real(0.2)))
            .unwrap()
    );
    let first = features.add(first).unwrap();
    assert_eq!(first.name(), "Rip");
    let mut second = features.create_rip_feature_input();
    assert!(
        second
            .set_along_edge(Some(EdgeId::new(3)), Some(ValueInput::Real(0.2)))
            .unwrap()
    );
    let second = features.add(second).unwrap();
    assert_eq!(second.name(), "Rip2");
}

/// SM-33 settled: the raw `setBetweenPoints` has no null check for point two —
/// it dereferences the pointer directly (no "Invalid pointTwoEntity argument"
/// string exists), so a null crashes the raw host; the scripted binding's
/// entity unwrap throws "could not get Object Argument." first. The modeled
/// rejection carries the verified second type literal — what the raw type check
/// would throw for a pointer that is neither vertex nor edge.
#[test]
fn rip_null_point_two_rejection() {
    use cw_sheetmetal::rip::{RipFeatureInput, RipPointEntity};
    use cw_topology::VertexId;

    let mut input = RipFeatureInput::new();
    let err = input
        .set_between_points(
            Some(RipPointEntity::Vertex(VertexId::new(1))),
            None,
            Some(ValueInput::Real(0.2)),
            None,
            None,
        )
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(err.message(), "Invalid pointTwoEntity type");
}

/// SM-34 (map U-38): the between-points offset parameter lifecycle across
/// endpoint-kind switches. Modeled: the resolver reading prefers the edge slot
/// when both are set (the raw resolver), the offset getter is null
/// precisely for a vertex endpoint (§22.1), and the stored offset value is
/// never clamped (the §9.2 snap happens at compute). Whether a definition edit
/// switching vertex→edge creates the offset parameter, or edge→vertex deletes
/// it, is unverified.
#[test]
#[ignore = "needs differential confirmation"]
fn rip_u38_offset_lifecycle() {
    use cw_sheetmetal::rip::{RipFeatureInput, RipFeatures, RipPointEntity};
    use cw_topology::VertexId;

    // Vertex endpoints: both offset getters null (§22.1).
    let mut features = RipFeatures::new();
    let mut input = RipFeatureInput::new();
    assert!(
        input
            .set_between_points(
                Some(RipPointEntity::Vertex(VertexId::new(1))),
                Some(RipPointEntity::Vertex(VertexId::new(2))),
                Some(ValueInput::Real(0.2)),
                None,
                None
            )
            .unwrap()
    );
    let mut feature = features.add(input).unwrap();
    assert_eq!(feature.definition().point_one_offset(), None);

    // Switch point one to an edge: the modeled edit writes the edge slot only;
    // the resolver then prefers the edge and the offset getter reads the stored
    // value. An out-of-range offset (99 on a 10 cm edge) is stored unclamped.
    assert!(
        feature
            .redefine_to_between_points(
                Some(RipPointEntity::Edge(EdgeId::new(5))),
                Some(RipPointEntity::Vertex(VertexId::new(2))),
                Some(ValueInput::Real(0.2)),
                Some(ValueInput::Real(99.0)),
                None
            )
            .unwrap()
    );
    assert_eq!(
        feature.definition().point_one_entity().unwrap(),
        RipPointEntity::Edge(EdgeId::new(5))
    );
    assert_eq!(
        feature.definition().point_one_offset(),
        Some(&ValueInput::Real(99.0))
    );

    // Switch back to a vertex: the modeled edit writes the vertex slot only;
    // the edge slot survives, so the resolver still prefers the edge.
    assert!(
        feature
            .redefine_to_between_points(
                Some(RipPointEntity::Vertex(VertexId::new(8))),
                Some(RipPointEntity::Vertex(VertexId::new(2))),
                Some(ValueInput::Real(0.2)),
                None,
                None
            )
            .unwrap()
    );
    assert_eq!(
        feature.definition().point_one_entity().unwrap(),
        RipPointEntity::Edge(EdgeId::new(5))
    );
    assert_eq!(
        feature.definition().point_one_offset(),
        Some(&ValueInput::Real(99.0))
    );
}

/// SM-35: the rip geometric checks are unmodeled — the set-time validation
/// (top faces, two faces per edge, same body, same top face, not the same edge)
/// and the add-path path/body checks (shared-face path, differing point bodies)
/// need real geometry, so arbitrary ids succeed at set time and at add.
#[test]
#[ignore = "needs differential confirmation"]
fn rip_geometry_checks_unmodeled() {
    use cw_sheetmetal::rip::{RipFeatureInput, RipFeatures, RipPointEntity};
    use cw_topology::{FaceId, VertexId};

    // setBetweenPoints accepts arbitrary, unrelated ids.
    let mut input = RipFeatureInput::new();
    assert!(
        input
            .set_between_points(
                Some(RipPointEntity::Vertex(VertexId::new(1))),
                Some(RipPointEntity::Vertex(VertexId::new(2))),
                Some(ValueInput::Real(0.2)),
                None,
                None
            )
            .unwrap()
    );
    // add succeeds with the same arbitrary ids (no shared-face check).
    let mut features = RipFeatures::new();
    assert!(features.add(input).is_ok());

    // setByFace accepts an arbitrary face; the top-face check is unmodeled.
    let mut input = RipFeatureInput::new();
    assert!(input.set_by_face(Some(FaceId::new(77))).unwrap());
    let mut features = RipFeatures::new();
    assert!(features.add(input).is_ok());
}

/// SM-36: corner closure default naming — base name `Corner Closure` verified
/// (the `DcCornerFeature::make` factory resolves the string-table key
/// `CornerFeature` with the built-in fallback `Corner Closure`); first plain,
/// nth `Corner Closure{n}` per the inherited per-metatype counter.
#[test]
fn corner_default_naming() {
    use cw_sheetmetal::corner::CornerClosureFeatures;
    use cw_sheetmetal::enums::CornerClosureTypes;
    use cw_topology::EdgeId;

    let mut features = CornerClosureFeatures::new();
    let input = features
        .create_corner_closure_feature_input(Some(EdgeId::new(1)), Some(EdgeId::new(2)))
        .unwrap();
    let mut input = input;
    input.set_closure_type(CornerClosureTypes::TwoBend);
    let first = features.add(input).unwrap();
    assert_eq!(first.name(), "Corner Closure");

    let mut input = features
        .create_corner_closure_feature_input(Some(EdgeId::new(1)), Some(EdgeId::new(2)))
        .unwrap();
    input.set_closure_type(CornerClosureTypes::TwoBend);
    let second = features.add(input).unwrap();
    assert_eq!(second.name(), "Corner Closure2");
}

/// SM-37: the corner geometry checks and the kind recompute are unmodeled —
/// the edge-path resolution at `add` and the feature-side re-execute trace
/// need real geometry, so arbitrary edge ids pass and the edge setters
/// leave the stored closure kind untouched.
#[test]
#[ignore = "needs differential confirmation"]
fn corner_geometry_checks_unmodeled() {
    use cw_sheetmetal::corner::{CornerClosureFeature, CornerClosureFeatures};
    use cw_sheetmetal::enums::CornerClosureTypes;
    use cw_topology::EdgeId;

    // add succeeds with arbitrary, unrelated edge ids (no path resolution).
    let features = CornerClosureFeatures::new();
    let mut input = features
        .create_corner_closure_feature_input(Some(EdgeId::new(1)), Some(EdgeId::new(2)))
        .unwrap();
    input.set_closure_type(CornerClosureTypes::TwoBend);
    let mut feature: CornerClosureFeature = CornerClosureFeatures::new().add(input).unwrap();
    assert_eq!(feature.closure_type(), CornerClosureTypes::TwoBend);

    // The edge setters apply immediately but leave the stored kind untouched
    // (the recompute's classification is geometric and unmodeled).
    assert!(feature.set_dominant_edge(Some(EdgeId::new(9))).unwrap());
    assert!(feature.set_submissive_edge(Some(EdgeId::new(8))).unwrap());
    assert_eq!(feature.closure_type(), CornerClosureTypes::TwoBend);
}

/// SM-38: the alignment switchers run unconditionally — no state consultation
/// (§10.3 expects one); the factory-default SymmetricGap input switches to
/// Overlap with the given overlap stored as-is, and the feature-side
/// switchers apply immediately.
#[test]
fn corner_alignment_state_machine() {
    use cw_features::ValueInput;
    use cw_sheetmetal::corner::CornerClosureFeatures;
    use cw_sheetmetal::enums::{CornerClosureAlignmentTypes, CornerClosureTypes};
    use cw_topology::EdgeId;

    let features = CornerClosureFeatures::new();
    let mut input = features
        .create_corner_closure_feature_input(Some(EdgeId::new(1)), Some(EdgeId::new(2)))
        .unwrap();
    assert_eq!(
        input.alignment_type(),
        CornerClosureAlignmentTypes::SymmetricGap
    );
    // A stale overlap stored under SymmetricGap survives; the switcher does
    // not consult the prior state.
    assert!(input.set_overlap(Some(ValueInput::Real(0.75))));
    input.set_closure_type(CornerClosureTypes::TwoBend);
    assert!(
        input
            .set_to_overlap_alignment_type(Some(ValueInput::Real(0.25)), false)
            .unwrap()
    );
    assert_eq!(input.alignment_type(), CornerClosureAlignmentTypes::Overlap);
    assert_eq!(input.overlap(), Some(&ValueInput::Real(0.25)));

    // The feature-side switcher applies the same way (immediate, unconditional).
    let mut feature = CornerClosureFeatures::new().add(input).unwrap();
    assert!(feature.set_to_symmetric_gap_alignment_type().unwrap());
    assert_eq!(
        feature.alignment_type(),
        CornerClosureAlignmentTypes::SymmetricGap
    );
}

/// SM-39: the join geometry, body resolution and compute context are unmodeled —
/// the same-body check, the parent-body resolution and the body union need real
/// bodies, so arbitrary edge ids pass the factory and `add`.
#[test]
#[ignore = "needs differential confirmation"]
fn join_geometry_checks_unmodeled() {
    use cw_sheetmetal::enums::BendReliefShapes;
    use cw_sheetmetal::join::{
        JoinBendComputeValues, JoinByBendFeatures, join_bend_compute_check,
        join_toolkit_relief_check, join_toolkit_relief_depth,
    };
    use cw_topology::EdgeId;

    // createInput accepts arbitrary, unrelated edge ids (no same-body check).
    let features = JoinByBendFeatures::new();
    let input = features
        .create_join_by_bend_feature_input(Some(EdgeId::new(1)), Some(EdgeId::new(2)))
        .unwrap();
    // add succeeds with the same arbitrary ids (no parent-body resolution).
    let mut features = JoinByBendFeatures::new();
    assert!(features.add(input).is_ok());

    // The modelable compute passes: the radius floor and the Tear depth
    // substitution; the toolkit check takes the kind explicitly.
    let values = JoinBendComputeValues {
        bend_radius: 0.0,
        ..Default::default()
    };
    assert_eq!(
        join_bend_compute_check(&values),
        Some("JoinByBendComputeUtil.InvalidBendRadius")
    );
    assert_eq!(
        join_toolkit_relief_depth(BendReliefShapes::Tear, 5.0),
        0.001
    );
    assert!(join_toolkit_relief_check(1, 1.0, 0.001, 0.0));
}

/// SM-40 settled 2026-12-22 (decompiled): the shape value passes through as the
/// relief kind — Straight → 0, Tear → 1, Round → 2. The join compute replaces the
/// depth for shape value 1 (Tear), matching the toolkit check's kind-1 "depth ≠ 0"
/// requirement, and no shape → kind conversion appears in the compute.
#[test]
fn join_toolkit_kind_mapping() {
    use cw_sheetmetal::enums::BendReliefShapes;
    use cw_sheetmetal::join::join_shape_toolkit_kind;

    assert_eq!(join_shape_toolkit_kind(BendReliefShapes::Straight), 0);
    assert_eq!(join_shape_toolkit_kind(BendReliefShapes::Tear), 1);
    assert_eq!(join_shape_toolkit_kind(BendReliefShapes::Round), 2);
}

/// SM-41: join default naming — base name `Join by bend` verified (the
/// `DcJoinByBendFeature::make` factory resolves the string-table key
/// `JoinByBendFeature` with the built-in fallback `Join by bend`); first plain,
/// nth `Join by bend{n}` per the inherited per-metatype counter.
#[test]
fn join_default_naming() {
    use cw_sheetmetal::join::JoinByBendFeatures;
    use cw_topology::EdgeId;

    let mut features = JoinByBendFeatures::new();
    let input = features
        .create_join_by_bend_feature_input(Some(EdgeId::new(1)), Some(EdgeId::new(2)))
        .unwrap();
    let first = features.add(input).unwrap();
    assert_eq!(first.name(), "Join by bend");
    let input = features
        .create_join_by_bend_feature_input(Some(EdgeId::new(1)), Some(EdgeId::new(2)))
        .unwrap();
    let second = features.add(input).unwrap();
    assert_eq!(second.name(), "Join by bend2");
}

/// SM-42: fold default naming — base name `Fold` verified (the
/// `DcSheetMetalFoldFeature::make` factory resolves the string-table key
/// `FeatureSheetmetalSheetMetalFold` with the built-in fallback `Fold`); first
/// plain, nth `Fold{n}` per the inherited per-metatype counter.
#[test]
fn fold_default_naming() {
    use cw_sheetmetal::enums::FoldBendLinePositionTypes;
    use cw_sheetmetal::fold::{FoldFeatures, FoldSketchLineId};
    use cw_topology::FaceId;

    let mut features = FoldFeatures::new();
    let mut input = features
        .create_fold_feature_input(Some(FaceId::new(1)))
        .unwrap();
    input
        .bend_lines_mut()
        .add(
            Some(FoldSketchLineId::new(7)),
            Some(ValueInput::Real(-std::f64::consts::FRAC_PI_2)),
            FoldBendLinePositionTypes::Start,
            true,
        )
        .unwrap();
    let first = features.add(input).unwrap();
    assert_eq!(first.name(), "Fold");
    let mut input = features
        .create_fold_feature_input(Some(FaceId::new(1)))
        .unwrap();
    input
        .bend_lines_mut()
        .add(
            Some(FoldSketchLineId::new(7)),
            Some(ValueInput::Real(-std::f64::consts::FRAC_PI_2)),
            FoldBendLinePositionTypes::Start,
            true,
        )
        .unwrap();
    let second = features.add(input).unwrap();
    assert_eq!(second.name(), "Fold2");
}

/// SM-43: the fold's geometric half is unmodeled — arbitrary face/line ids pass
/// the factory, setters and `add`; the modelable §12.6 compute steps (angles with
/// the resabs floor, K factor, radius, relief bounds, corner-relief size) are the
/// free functions.
#[test]
#[ignore = "needs differential confirmation"]
fn fold_geometry_checks_unmodeled() {
    use cw_sheetmetal::enums::{BendReliefShapes, TwoBendReliefShapes};
    use cw_sheetmetal::fold::{
        DEFAULT_RESABS, FoldComputeValues, FoldFeatures, FoldSketchLineId, fold_angle_check,
        fold_compute_version, fold_validate_inputs,
    };
    use cw_topology::FaceId;

    // Arbitrary ids pass everywhere (the geometric checks need real bodies).
    let mut features = FoldFeatures::new();
    let mut input = features
        .create_fold_feature_input(Some(FaceId::new(999)))
        .unwrap();
    input
        .bend_lines_mut()
        .add(
            Some(FoldSketchLineId::new(4242)),
            Some(ValueInput::Real(-1.0)),
            cw_sheetmetal::enums::FoldBendLinePositionTypes::Start,
            true,
        )
        .unwrap();
    assert!(features.add(input).is_ok());
    // The stationary-face setter accepts any face id.
    let mut input = features
        .create_fold_feature_input(Some(FaceId::new(1)))
        .unwrap();
    assert!(input.set_stationary_face(Some(FaceId::new(2))).unwrap());

    // The modelable compute steps behave as modeled.
    assert_eq!(fold_compute_version(100), 4);
    assert_eq!(
        fold_angle_check(-std::f64::consts::FRAC_PI_2, false, DEFAULT_RESABS),
        None
    );
    assert_eq!(
        fold_angle_check(0.0, false, DEFAULT_RESABS),
        Some("FOLD_INVALID_ANGLE")
    );
    let values = FoldComputeValues {
        bend_angles: vec![-std::f64::consts::FRAC_PI_2],
        k_factor: 0.44,
        bend_radius: 0.25,
        relief_shape: BendReliefShapes::Tear,
        two_bend_shape: TwoBendReliefShapes::Tear,
        ..Default::default()
    };
    assert_eq!(fold_validate_inputs(&values), None);
}

#[test]
#[ignore = "needs differential confirmation"]
fn unfold_refold_naming_and_grouping() {
    // SM-44: naming and grouping. The modeled convention is the flange/hem one
    // (first plain, nth name+count) for both unfolds and refolds; the timeline
    // group name a user sees (`UnfoldRefoldGroupModeName` is the
    // internal grouping mode) is not established by it (U-45, U-73 residue).
    // The pairing is modeled with an explicit link standing in for the group
    // mechanism (§13.4: the two features are created together in a group).
    use cw_sheetmetal::unfold::{RefoldFeatures, UnfoldFeatures};
    use cw_topology::FaceId;

    let mut unfolds = UnfoldFeatures::new();
    let mut input = unfolds.create_input(Some(FaceId::new(7))).unwrap();
    input.set_bend_faces(vec![FaceId::new(1)]);
    let first = unfolds.add(input).unwrap();
    assert_eq!(first.name(), "Unfold");
    let mut input = unfolds.create_input(Some(FaceId::new(8))).unwrap();
    input.set_bend_faces(vec![FaceId::new(2)]);
    let second = unfolds.add(input).unwrap();
    assert_eq!(second.name(), "Unfold2");

    let mut refolds = RefoldFeatures::new();
    let rinput = refolds.create_input(Some(&first)).unwrap();
    let refold = refolds.add(rinput).unwrap();
    assert_eq!(refold.name(), "Refold");
    // RefoldFeature.unfoldFeature is never null (§13.4).
    assert_eq!(refold.unfold_feature_id(), first.id());
    // The pairing link stands in for the group mechanism.
    assert!(unfolds.link_refold(0, refold.id()));
    assert_eq!(
        unfolds.item(0).unwrap().refold_feature_id(),
        Some(refold.id())
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn unfold_geometry_checks_unmodeled() {
    // SM-45: the geometric half is unmodeled — the stationary-face planarity
    // and body checks, the per-face cylindrical/bend-wall/body/context checks
    // of the bendFaces setter, `setUnfoldBends` and the add path, and the
    // compute failures (`UNFOLD_*`, `NoStationaryEntity`, `RefoldComputeError`)
    // need real bodies. Arbitrary face ids pass everywhere; the modelable
    // §13.5 steps behave as modeled.
    use cw_sheetmetal::unfold::{
        UnfoldFeatures, refold_unfold_birthday, refold_validate_inputs,
        unfold_effective_bend_faces, unfold_split_candidates,
    };
    use cw_topology::FaceId;

    let mut features = UnfoldFeatures::new();
    let mut input = features.create_input(Some(FaceId::new(999))).unwrap();
    // The input's setters accept arbitrary ids (geometric checks unmodeled).
    assert!(input.set_stationary_face(Some(FaceId::new(1))).unwrap());
    assert!(input.set_bend_faces(vec![FaceId::new(2), FaceId::new(3)]));
    let feature = features.add(input).unwrap();
    assert_eq!(feature.bend_faces(), &[FaceId::new(2), FaceId::new(3)]);

    // setUnfoldBends: empty + all-off fails with the verified literal before
    // anything changes (U-72); all=true clears the selection.
    let err = feature
        .clone()
        .set_unfold_bends(false, vec![])
        .expect_err("empty list fails");
    assert_eq!(
        err.message(),
        "When isUnfoldAllBends is false, at least one bend face must be provided"
    );
    let mut feature = feature;
    assert!(
        feature
            .set_unfold_bends(true, vec![FaceId::new(5)])
            .unwrap()
    );
    assert!(feature.is_unfold_all_bends());
    assert!(feature.bend_faces().is_empty());

    // The add path refuses an empty selection with all-off (U-44).
    let input = features.create_input(Some(FaceId::new(1))).unwrap();
    let err = features.add(input).expect_err("empty selection fails");
    assert_eq!(
        err.message(),
        "At least one bend face must be specified, or isUnfoldAllBends must be set to true"
    );

    // §13.5: the split is plain membership (order/duplicates irrelevant,
    // non-candidates silently ignored), the all-on discard, and the refold
    // birthday/validation facts.
    let candidates = [FaceId::new(1), FaceId::new(2), FaceId::new(3)];
    let selection = [FaceId::new(3), FaceId::new(9)];
    assert_eq!(
        unfold_split_candidates(&candidates, &selection, false),
        vec![FaceId::new(1), FaceId::new(2)]
    );
    assert!(unfold_split_candidates(&candidates, &selection, true).is_empty());
    assert!(unfold_effective_bend_faces(&candidates, true).is_empty());
    assert_eq!(unfold_effective_bend_faces(&candidates, false).len(), 3);
    assert_eq!(refold_unfold_birthday(None), 0);
    assert_eq!(refold_unfold_birthday(Some(42)), 42);
    assert_eq!(
        refold_validate_inputs(true, false),
        Some("REFOLD_NO_BODY_INPUT")
    );
    assert_eq!(
        refold_validate_inputs(false, true),
        Some("REFOLD_NO_TARGET_COMPONENT")
    );
    assert_eq!(refold_validate_inputs(false, false), None);
}

#[test]
#[ignore = "needs differential confirmation"]
fn flat_pattern_layout_is_per_bend() {
    // SM-1 (map U-75): the flat layout is computed per bend independently
    // (no global ordering claim); bendAngle is the swept angle, always
    // positive in the layout model. §22.1 measures the cylindrical allowance
    // against θ × (R + K × T): straight 7 plus π/2 × (0.25 + 0.44 × 0.25)
    // = 7.565486677646163 for R = T = 0.25, K = 0.44.
    use cw_sheetmetal::flatpattern::flat_pattern_bend_allowance;
    use std::f64::consts::{FRAC_PI_2, PI};

    // The measured single bend.
    let allowance = flat_pattern_bend_allowance(FRAC_PI_2, 0.25, 0.44, 0.25);
    assert!((allowance - 0.5654866776461628).abs() < 1e-12);
    assert!((7.0 + allowance - 7.565486677646163).abs() < 1e-12);

    // Per-bend independence: each bend's allowance depends only on its own
    // (θ, R, K, T), and is positive for a positive swept angle.
    let first = flat_pattern_bend_allowance(PI, 0.25, 0.44, 0.25);
    let second = flat_pattern_bend_allowance(FRAC_PI_2, 0.5, 0.44, 0.1);
    assert!(first > 0.0 && second > 0.0);
    assert!((first - PI * 0.36).abs() < 1e-12);
    assert!((second - FRAC_PI_2 * (0.5 + 0.44 * 0.1)).abs() < 1e-12);
}

#[test]
#[ignore = "needs differential confirmation"]
fn flat_pattern_creation_and_lifecycle() {
    // SM-46: creation and lifecycle. The factory's verified order (null →
    // already-exists) is modeled; the one-per-component rule, the product's
    // deleteMe, the FlatPatternComponent rejection and the default name
    // ("FlatPattern", unmeasured) are modeled; the automatic update
    // (ComputeRequest::onPostExecute, UpdateFlatPatternRequest, the
    // FlatPatternUpdateNULL* failures), the save recompute and
    // the timeline behavior (U-49) are unmodeled.
    use cw_sheetmetal::flatpattern::{
        FlatPatternProduct, create_flat_pattern, create_flat_pattern_on_flat_pattern_component,
    };
    use cw_topology::FaceId;

    // Null stationary face.
    let err = create_flat_pattern(None, None).expect_err("null face fails");
    assert_eq!(err.message(), "Invalid argument stationaryFace");

    // One per component.
    let existing = create_flat_pattern(Some(FaceId::new(1)), None).unwrap();
    let err =
        create_flat_pattern(Some(FaceId::new(2)), Some(&existing)).expect_err("duplicate fails");
    assert_eq!(
        err.message(),
        "Flat pattern already exists for component, you may want to use flatPattern instead of createFlatPattern"
    );

    // The default name is unmeasured (SM-46).
    assert_eq!(existing.name(), "FlatPattern");

    // FlatPatternComponent refuses the call outright.
    assert_eq!(
        create_flat_pattern_on_flat_pattern_component().message(),
        "createFlatPattern not allowed for FlatPatternComponent"
    );

    // The product holds the pattern; deleteMe drops it.
    let mut product = FlatPatternProduct::new(existing);
    assert!(product.flat_pattern().is_some());
    assert!(product.delete_me());
    assert!(product.flat_pattern().is_none());
    assert!(product.is_deleted());
}

#[test]
#[ignore = "needs differential confirmation"]
fn flat_pattern_geometry_unmodeled() {
    // SM-47: the geometry is unmodeled — bodies/faces stay empty in the
    // standalone model, the getBendInfo tag read is geometric (§22.1
    // cosmetic-bend measurements: direction flag returned as supplied,
    // PressBrake angle = input, Crease = π/2; single-fixture sideFaces order
    // x min, y min, x max, y max), and the getter code-2 resolutions are
    // unrepresentable. The verified validation order and the §16 math are
    // free functions.
    use cw_sheetmetal::flatpattern::{
        bend_allowance_from_compensation, convert_to_k_factor, create_flat_pattern,
        flat_pattern_get_bend_info, k_factor_from_bend_allowance, linear_unfold_k_factor,
    };
    use cw_topology::{EdgeId, FaceId};
    use std::f64::consts::PI;

    // getBendInfo order: no bend-lines body, then edge ownership, then the
    // tag lookup (None = the raw false return).
    let err = flat_pattern_get_bend_info(false, &[], &[], EdgeId::new(1)).expect_err("no body");
    assert_eq!(err.message(), "No bends found in flatpattern");
    let err = flat_pattern_get_bend_info(
        true,
        &[EdgeId::new(1)],
        &[(EdgeId::new(1), true, PI / 2.0)],
        EdgeId::new(2),
    )
    .expect_err("foreign edge");
    assert_eq!(
        err.message(),
        "bendEdge must be from flat pattern bendLinesBody"
    );
    assert_eq!(
        flat_pattern_get_bend_info(
            true,
            &[EdgeId::new(1)],
            &[(EdgeId::new(1), true, PI / 2.0)],
            EdgeId::new(1),
        ),
        Ok(Some((true, PI / 2.0)))
    );
    // An untagged bend-lines-body edge returns None (the expected false).
    assert_eq!(
        flat_pattern_get_bend_info(true, &[EdgeId::new(1)], &[], EdgeId::new(1)),
        Ok(None)
    );

    // The record methods fill both lists.
    let mut pattern = create_flat_pattern(Some(FaceId::new(1)), None).unwrap();
    pattern.record_bend_line(EdgeId::new(7), false, 1.2);
    assert_eq!(
        pattern.get_bend_info(EdgeId::new(7)).unwrap(),
        Some((false, 1.2))
    );
    pattern.add_bend_line_edge(EdgeId::new(8));
    assert_eq!(pattern.get_bend_info(EdgeId::new(8)).unwrap(), None);

    // The K supply: both hooks receive the same K and return it unchanged.
    assert_eq!(linear_unfold_k_factor(0.44), 0.44);
    assert_eq!(linear_unfold_k_factor(0.7), 0.7);

    // The compensation branches (S = 2(R + T); C applied a second time
    // above π).
    let c = 0.1;
    let r = 0.25;
    let t = 0.25;
    let s = 2.0 * (r + t);
    let low = bend_allowance_from_compensation(c, r, t, PI / 4.0, true);
    assert!((low - ((PI / 8.0).tan() * s + c)).abs() < 1e-12);
    let mid = bend_allowance_from_compensation(c, r, t, PI, false);
    assert!((mid - (s - c)).abs() < 1e-12);
    let high = bend_allowance_from_compensation(c, r, t, 3.0 * PI / 2.0, true);
    // tan((3π/2 − π)/2) = tan(π/4) = 1.
    assert!((high - (s + c + s + c)).abs() < 1e-12);

    // The convention fix: K = (BA/θ − R)/T.
    let k = k_factor_from_bend_allowance(0.5654866776461628, PI / 2.0, 0.25, 0.25);
    assert!((k - 0.44).abs() < 1e-12);

    // convertToKFactor kinds: 1/2 compensation ±, 3 allowance direct, 4 K
    // direct, other → 0.44; θ or T below 1e-10 → 0.44.
    let ba = bend_allowance_from_compensation(c, r, t, PI / 4.0, true);
    assert!((convert_to_k_factor(1, c, r, t, PI / 4.0) - (ba / (PI / 4.0) - r) / t).abs() < 1e-12);
    let ba_minus = bend_allowance_from_compensation(c, r, t, PI / 4.0, false);
    assert!(
        (convert_to_k_factor(2, c, r, t, PI / 4.0) - (ba_minus / (PI / 4.0) - r) / t).abs() < 1e-12
    );
    assert!((convert_to_k_factor(3, ba, r, t, PI / 4.0) - (ba / (PI / 4.0) - r) / t).abs() < 1e-12);
    assert_eq!(convert_to_k_factor(4, 0.62, r, t, PI / 4.0), 0.62);
    assert_eq!(convert_to_k_factor(0, 0.62, r, t, PI / 4.0), 0.44);
    assert_eq!(convert_to_k_factor(1, c, r, t, 1e-11), 0.44);
    assert_eq!(convert_to_k_factor(1, c, r, 1e-11, PI / 4.0), 0.44);
}

#[test]
#[ignore = "needs differential confirmation"]
fn sheet_metal_tol_window_values() {
    // SM-7: the SMTK SheetMetalTol window, ctor and dtor:
    // the constructor saves the current global pair, then sets BOTH fields to
    // a fresh resabs read (one ASM::get_resabs call per field); the dtor
    // writes the saved pair back. cw-math has no runtime store for the global
    // (Tolerance::GLOBAL is a compile-time constant), so the guard models the
    // window as a value pair. The member-initializer constants the ctor stores
    // first (0x3ddb7cdfd9d7bdbb = 1e-10, 0x3d719799812dea11 = 1e-12) match the
    // global pair's values and are unobservable through the constructor.
    use cw_math::tolerance::{Tolerance, kernel};
    use cw_sheetmetal::tolerance::SheetMetalTol;

    let guard = SheetMetalTol::new();
    // Installed window: point = vector = the current resabs.
    let r = kernel::resabs();
    assert_eq!(guard.installed(), Tolerance::new(r, r));
    // Saved restore pair: the compile-time global (1e-10 point, 1e-12 vector).
    assert_eq!(guard.saved(), Tolerance::GLOBAL);
    assert_eq!(guard.saved().equal_point, 1e-10);
    assert_eq!(guard.saved().equal_vector, 1e-12);

    // operator= is a plain copy of the saved pair: Clone keeps
    // both the window and the restore pair.
    let copy = guard;
    assert_eq!(copy.installed(), guard.installed());
    assert_eq!(copy.saved(), guard.saved());

    // The window follows the thread's resabs at construction.
    let _g = kernel::ResabsGuard::new(1e-4);
    let guard2 = SheetMetalTol::new();
    assert_eq!(guard2.installed(), Tolerance::new(1e-4, 1e-4));
    assert_eq!(guard2.saved(), Tolerance::GLOBAL);
}

#[test]
fn linear_method_only() {
    // SM-2: settled by the decompiled surface (2026-12-21). The Na-side
    // unfold-method surface is LinearUnfoldMethodData only — kDefaultKFactor
    // kDefaultSplineFactor, kFactor, splineFactor; createFromJson accepts only
    // type 0 or 1 and returns null for anything else, and toJson
    // writes the linear record. The toolkit's bend-table and custom-equation
    // paths exist in SMTK only (BendTableComputeCache::computeKFactor
    // computeKFactorFromParams, createBendTableData,
    // createBendTableDataFromCsv, CustomEquationData::computeKFactor,
    // LinearUnfoldData::computeKFactor) and no rule-API path reaches them. The
    // model: the linear K-factor method only — rule K, default 0.44, spline
    // factor 0.5 stored but unused on the compute path.
    use cw_sheetmetal::flatpattern::linear_unfold_k_factor;
    use cw_sheetmetal::rules::{
        DEFAULT_K_FACTOR, DEFAULT_SPLINE_FACTOR, LINEAR_UNFOLD_METHOD, SheetMetalRules,
    };

    // A built-in rule carries the linear method record.
    let library = SheetMetalRules::library();
    let rule = library.item(0).expect("BuiltInRule1");
    let method = rule.unfold_method().expect("linear method record");
    assert_eq!(method.method_type, LINEAR_UNFOLD_METHOD);
    assert_eq!(method.k_factor, DEFAULT_K_FACTOR);
    assert_eq!(method.spline_factor, DEFAULT_SPLINE_FACTOR);
    assert_eq!(rule.k_factor(), DEFAULT_K_FACTOR);

    // The compute path receives only the K: both hooks are the identity and
    // the spline factor never enters.
    assert_eq!(linear_unfold_k_factor(rule.k_factor()), DEFAULT_K_FACTOR);
    assert_eq!(linear_unfold_k_factor(0.7), 0.7);

    // The setter stays on the linear method: K changes, type and spline
    // factor do not.
    rule.set_k_factor(0.6).expect("in range");
    let method = rule.unfold_method().expect("linear method record");
    assert_eq!(method.method_type, LINEAR_UNFOLD_METHOD);
    assert_eq!(method.k_factor, 0.6);
    assert_eq!(method.spline_factor, DEFAULT_SPLINE_FACTOR);
    assert_eq!(rule.k_factor(), 0.6);
}

#[test]
#[ignore = "needs differential confirmation"]
fn relief_geometry_unmodeled() {
    // SM-3: the relief shape validation bounds are settled (§4.3, §6.10,
    // §10.4, §12.6) but the corner relief geometry — where reliefs of
    // adjacent bends interact and the remnant behavior at three bends — is
    // not modeled. Checked against the decompiled code (2026-12-21): the
    // corner/relief failure surface is the SM_CORNER_* and SM_UNFOLDER_*
    // codes of Na::SMTKErrorCodes::convertToString with the user messages
    // in getErrorMessage — SM_CORNER_INVALID_RELIEF_
    // GEOMETRY, SM_CORNER_MISSING_FLANGE, SM_CORNER_EDGES_DONT_MEET,
    // SM_CORNER_DISCONNECTED_FACES and SM_UNFOLDER_REPLACEMENT_WARNING
    // (code 86) among them. The corner relief implementation is
    // ST::CornerReliefReplaceImpl (initialize, compute_corner_relief_location,
    // calculate_influence_radius, relief_was_modeled,
    // adjust_center_pos_for_two_bend_relief) alongside
    // ST::JacobiCornerReliefReplaceImpl. The exact geometric predicates
    // still need the measured corner fixtures (map §23 items 6, 18).
    use cw_sheetmetal::enums::{BendReliefShapes, ThreeBendReliefShapes};
    use cw_sheetmetal::error::failure;
    use cw_sheetmetal::flanges::{EffectiveRuleValues, validate_rule_overrides};

    // Validation only: the values pass or fail as values; no relief geometry
    // exists in the model.
    let mut values = EffectiveRuleValues {
        bend_radius: 0.002,
        relief_shape: BendReliefShapes::Tear,
        ..Default::default()
    };
    assert_eq!(validate_rule_overrides(&values), None);
    // Tear ignores width/depth; Round enforces depth >= width/2.
    values.relief_shape = BendReliefShapes::Round;
    values.relief_width = 0.001;
    values.relief_depth = 0.0;
    assert_eq!(
        validate_rule_overrides(&values),
        Some(failure::INVALID_ROUND_BENDRELIEF_DEPTH)
    );
    values.relief_depth = 0.0005;
    assert_eq!(validate_rule_overrides(&values), None);
    // Three-bend RoundWithRadius: radius >= 1e-5, no geometry modeled.
    values.three_bend_shape = ThreeBendReliefShapes::RoundWithRadius;
    values.three_bend_radius = 0.0;
    assert_eq!(
        validate_rule_overrides(&values),
        Some(failure::INVALID_3BENDCORNERRELIEF_RADIUS)
    );
    values.three_bend_radius = 1e-4;
    assert_eq!(validate_rule_overrides(&values), None);
}

#[test]
#[ignore = "needs differential confirmation"]
fn unfold_layout_order() {
    // SM-4: the seam choice (which edge of a bend wall the unfold starts
    // from) is not settled. Checked against the decompiled code (2026-12-21):
    // the alignment and seam logic sits in the unfold kernel — NaUnfold::
    // set_alignment delegates to ST::Unfold::set_alignment, and
    // ST::Unfold::get_align_face delegates to SMI_UNFOLD in ASMUFLD232
    // (set_alignment, get_align_face plus three further overloads) — the
    // ACIS kernel's choice,
    // not a Fusion-layer rule. The model places bends in input order and
    // makes no seam claim.
    use cw_sheetmetal::flatpattern::{create_flat_pattern, flat_pattern_bend_allowance};
    use cw_topology::{EdgeId, FaceId};
    use std::f64::consts::PI;

    // The layout records each bend's own (direction, angle) and looks them
    // up per edge; no global ordering or seam state participates.
    let mut pattern = create_flat_pattern(Some(FaceId::new(1)), None).unwrap();
    pattern.record_bend_line(EdgeId::new(1), true, PI / 2.0);
    pattern.record_bend_line(EdgeId::new(2), false, PI / 4.0);
    assert_eq!(
        pattern.get_bend_info(EdgeId::new(2)).unwrap(),
        Some((false, PI / 4.0))
    );
    assert_eq!(
        pattern.get_bend_info(EdgeId::new(1)).unwrap(),
        Some((true, PI / 2.0))
    );

    // Each bend's allowance depends only on its own values: the recording
    // order and the seam choice change nothing.
    let allowance = flat_pattern_bend_allowance(PI / 2.0, 0.25, 0.44, 0.25);
    assert!((allowance - 0.5654866776461628).abs() < 1e-12);
}

#[test]
#[ignore = "needs differential confirmation"]
fn hem_toolkit_tests_only() {
    // SM-5: which values the geometry builders reject beyond the toolkit
    // tests, whether `radius` measures to the inside or outside of the curl,
    // and how `length`/`setback` are measured on the body are not settled.
    // Checked against the decompiled code (2026-12-21): the builders fail
    // with the SM_HEM_*_INVALID_INPUTS codes (0x7e flat .. 0x83 rolled) of
    // Na::SMTKErrorCodes::convertToString, whose user messages
    // name the fields each kind adjusts (getErrorMessage: open —
    // "length or gap", teardrop — "length, gap, or radius", double —
    // "length, gap, or setback", rolled — "radius or angle"); the wire
    // builders are NaTagMgrFlangeProfile::tagHemWireBody and
    // tag_{double,open,rolled,rope}_hem_wire, and the SMTK option builders
    // run on ManipulatorInfo (e.g. OpenHemOptionsImpl::vfunction3). The
    // numeric thresholds and measurement conventions still need the §8.5
    // boundary fixtures.
    use cw_math::tolerance::application_point_tolerance;
    use cw_sheetmetal::enums::{BendPositionTypes, HemFeatureDefinitionTypes};
    use cw_sheetmetal::hem::{HemComputeValues, hem_compute_check};

    let eps = application_point_tolerance();

    // The modeled toolkit boundary: no lower bound on the open-hem gap —
    // gap 0 passes (whether the geometry builder still rejects it is the
    // open question).
    let open = HemComputeValues {
        length: 1.0,
        gap: 0.0,
        radius: 0.0,
        angle: 0.0,
        setback: 0.0,
    };
    assert_eq!(
        hem_compute_check(
            HemFeatureDefinitionTypes::Open,
            &open,
            0.25,
            BendPositionTypes::StartEdge,
            eps
        ),
        None
    );

    // No upper bound on the rolled-hem angle: an angle above 2π passes.
    let rolled = HemComputeValues {
        length: 0.0,
        gap: 0.0,
        radius: 0.25,
        angle: 2.0 * std::f64::consts::PI + 0.5,
        setback: 0.0,
    };
    assert_eq!(
        hem_compute_check(
            HemFeatureDefinitionTypes::Rolled,
            &rolled,
            0.25,
            BendPositionTypes::StartEdge,
            eps
        ),
        None
    );

    // The base test overwrites a failing Open with code 125; Rope skips it.
    let bad_position = HemComputeValues {
        length: 1.0,
        gap: 0.1,
        radius: 0.25,
        angle: 1.0,
        setback: 0.0,
    };
    assert_eq!(
        hem_compute_check(
            HemFeatureDefinitionTypes::Open,
            &bad_position,
            0.25,
            BendPositionTypes::Legacy,
            eps
        ),
        Some("SM_COMPUTE_FLANGE_PROFILE")
    );
    // Rope skips the base test: the same values that pass the rope per-type
    // test (gap 0.5 ≤ 2r, T + r < length, curl clears the sheet) return None
    // even at a non-{3,4} bend position.
    let rope_vals = HemComputeValues {
        length: 2.0,
        gap: 0.5,
        radius: 0.25,
        angle: 0.0,
        setback: 0.0,
    };
    assert_eq!(
        hem_compute_check(
            HemFeatureDefinitionTypes::Rope,
            &rope_vals,
            0.25,
            BendPositionTypes::Legacy,
            eps
        ),
        None
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn flange_angle_toolkit_test_only() {
    // SM-6: which angles the geometry builder rejects as too small or invalid
    // beyond the toolkit test is not settled. Checked against the decompiled
    // code (2026-12-21): the builder failure surface is SM_FLANGE_ANGLE_TOO_
    // SMALL (SMRESULT 0x1a) and SM_FLANGE_ANGLE_INVALID (0x19) of
    // Na::SMTKErrorCodes::convertToString, with the user messages
    // in getErrorMessage — "Can't create Flange. Bend angle is
    // too small. Adjust parameters, then try again." and "Can't create Flange
    // because of a problem with the bend angle. Adjust parameters, then try
    // again."; the trim/extend path also reports "Cannot create flange because
    // the angle is too sharp.". The numeric thresholds
    // still need the angle sweep against NaSheetmetal10.
    use cw_sheetmetal::flanges::{FlangeAngleOutcome, flange_angle_outcome};

    // The toolkit test accepts every angle whose magnitude differs from π by
    // at least ε — including the tiny angles the builder may still reject as
    // too small (the open question).
    assert_eq!(
        flange_angle_outcome(0.0, 1, 0, 0.5),
        FlangeAngleOutcome::Accepted
    );
    assert_eq!(
        flange_angle_outcome(0.001, 1, 0, 0.5),
        FlangeAngleOutcome::Accepted
    );

    // Full fold-back: only toolkit datum 3 with bend position 3 or 4, then
    // the open-hem check with gap = 2 × bend radius.
    assert_eq!(
        flange_angle_outcome(std::f64::consts::PI, 3, 3, 0.5),
        FlangeAngleOutcome::FoldBackOpenHem { gap: 1.0 }
    );
    assert_eq!(
        flange_angle_outcome(std::f64::consts::PI, 1, 0, 0.5),
        FlangeAngleOutcome::Rejected
    );
}

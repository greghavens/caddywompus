//! Ignored differential pins for the open items in `UNCERTAIN.md`.
//!
//! Each pin encodes the behavior the crate models **today** for one open question, with
//! `#[ignore = "needs differential confirmation"]`. When the oracle confirms or refutes
//! an item: unpin the test, fix the model if refuted, update `UNCERTAIN.md`.

use cw_features::clearance::ClearanceHoleFits;
use cw_features::hole::{
    HoleFeatureInput, HoleFeatures, HolePositionDefinition, HoleState, HoleTypes, SketchPoint,
    SketchRef, redefine_hole_clearance_info,
};
use cw_features::{
    BaseMember, Component, ExtentDefinition, ExtentDirection, ExtentEntity, ExtentOwner,
    FeatureClass, FeatureError, FeatureErrorCode, FeatureId, ModelParameter, ParamId,
    ParameterRegistry, ValueInput, clear_last_error, get_last_error, record_feature_error,
    role_units, unique_name,
};

/// CF-1: the modeled message shapes (codes settled; exact texts are the capture item),
/// exercised through the last-error sink.
#[test]
#[ignore = "needs differential confirmation"]
fn last_error_message_shapes() {
    // The modeled code-2 shape: "InternalValidationError : <cond>".
    let err = FeatureError::InternalValidation("cond");
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert!(err.message().starts_with("InternalValidationError"));
    // Code-3 errors.
    let err3 = FeatureError::BadIndex;
    assert_eq!(err3.code(), FeatureErrorCode::BadApiCallError);
    let err_expr = FeatureError::Expression("parse error".to_owned());
    assert_eq!(err_expr.code(), FeatureErrorCode::ExpressionError);
    // Through the sink (finding 16): recording stores the message as the description.
    clear_last_error();
    record_feature_error(&err);
    assert_eq!(
        get_last_error().message(),
        err.message(),
        "the description is the message alone"
    );
    // The read does not clear: a second read returns the same record.
    assert_eq!(get_last_error().message(), err.message());
    // The settled retention rule: a non-3 record after a code-3 record keeps the
    // code-3 record.
    record_feature_error(&err3);
    record_feature_error(&err);
    assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
}

/// CF-2: a later feature with different options (thin wall) continues the component-wide
/// high-water mark; the allocation order beyond the confirmed switches is the modeled
/// choice. The foundation settles options at add time (no in-place option-change path),
/// so this is the closest fixture to the registered question (finding 16).
#[test]
#[ignore = "needs differential confirmation"]
fn param_allocation_beyond_fixtures() {
    let mut c = Component::new();
    // Plain extrude: the confirmed shape (d1 AlongDistance, d2 TaperAngle).
    let profile = c.add_profile(circle_geometry());
    let plain_input = distance_input(&c, profile);
    let plain = ExtrudeFeatures::add(&mut c, &plain_input).unwrap();
    let plain_params = c.feature(plain).unwrap().parameters().to_vec();
    assert_eq!(c.param(plain_params[0]).unwrap().name(), "d1");
    assert_eq!(c.param(plain_params[1]).unwrap().name(), "d2");
    // Thin extrude in the same component: Side1WallThickness first (U-EX5), and the
    // allocation continues the high-water mark (the modeled choice).
    let thin_profile = c.add_profile(circle_geometry());
    let mut thin_input = distance_input(&c, thin_profile);
    thin_input
        .set_thin_extrude(
            ThinExtrudeWallLocation::Side1,
            Some(ValueInput::Real(0.2)),
            ThinExtrudeWallLocation::Side1,
            None,
        )
        .unwrap();
    let thin = ExtrudeFeatures::add(&mut c, &thin_input).unwrap();
    let thin_params = c.feature(thin).unwrap().parameters().to_vec();
    assert_eq!(thin_params.len(), 3);
    assert_eq!(c.param(thin_params[0]).unwrap().name(), "d3");
    assert_eq!(c.param(thin_params[1]).unwrap().name(), "d4");
    assert_eq!(c.param(thin_params[2]).unwrap().name(), "d5");
    assert_eq!(
        c.param(thin_params[0]).unwrap().role(),
        "Side1WallThickness"
    );
}

/// CF-3: linked-feature list iterates in list order. The foundation models one
/// component, so the multi-component case the entry registers cannot be exercised here
/// (finding 16); the self-link and the item accessors are the modeled edges.
#[test]
#[ignore = "needs differential confirmation"]
fn feature_list_iteration_order() {
    let mut c = Component::new();
    let a = c.add_feature(FeatureClass::Extrude);
    let b = c.add_feature(FeatureClass::Hole);
    c.link_features(a, vec![b, a]);
    let list = c.feature(a).unwrap().linked_feature_list();
    assert_eq!(list.count(), 2);
    assert_eq!(list.item(0), Some(b));
    assert_eq!(list.item(1), Some(a));
    assert_eq!(list.item(2), None);
    let order: Vec<FeatureId> = list.iter().copied().collect();
    assert_eq!(order, vec![b, a]);
}

/// CF-4: the inferred role→units mapping (roles §24.6 does not pin are inferred).
#[test]
#[ignore = "needs differential confirmation"]
fn role_units_mapping() {
    assert_eq!(role_units("AlongDistance"), "cm");
    assert_eq!(role_units("TaperAngle"), "rad");
    assert_eq!(role_units("countU"), "");
    assert_eq!(role_units("Rotate Angle"), "rad");
    // Inferred (not pinned by §24.6); a mid point position is a number from 0 to 1:
    assert_eq!(role_units("MidParams"), "");
    assert_eq!(role_units("Revolutions"), "cm");
}

/// CF-5: standalone distance getter follows the §1.7 Base pattern, with the −2 → null
/// fixture exception.
#[test]
#[ignore = "needs differential confirmation"]
fn distance_extent_standalone_getter() {
    let def = ExtentDefinition::create_distance(Some(ValueInput::Real(5.0))).unwrap();
    assert_eq!(
        def.distance(None).unwrap(),
        BaseMember::Standalone(ValueInput::Real(5.0))
    );
    // Fixture G (U-GEN4): standalone created with −2 reads null.
    let def = ExtentDefinition::create_distance(Some(ValueInput::Real(-2.0))).unwrap();
    assert_eq!(def.distance(None).unwrap(), BaseMember::Null);
}

/// CF-6: the getter on a direct design returns the stored flag (no error modeled).
#[test]
#[ignore = "needs differential confirmation"]
fn is_suppressed_on_direct_design() {
    let mut c = Component::new_direct();
    let f = c.add_feature(FeatureClass::Extrude);
    assert_eq!(c.is_suppressed(f), Some(false));
}

/// CF-7: deleting an already-deleted feature fails with code 2 (the modeled choice).
#[test]
#[ignore = "needs differential confirmation"]
fn delete_me_already_deleted() {
    let mut c = Component::new();
    let f = c.add_feature(FeatureClass::Extrude);
    c.delete_me(f).unwrap();
    let err = c.delete_me(f).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
}

/// CF-8: the attached getter on a non-extrude owner falls back to the stored flag.
#[test]
#[ignore = "needs differential confirmation"]
fn through_all_attached_non_extrude() {
    struct HoleOwner {
        fid: FeatureId,
    }
    impl ExtentOwner for HoleOwner {
        fn feature_class(&self) -> FeatureClass {
            FeatureClass::Hole
        }
        fn feature_id(&self) -> FeatureId {
            self.fid
        }
        fn extrude_flip(&self) -> bool {
            false
        }
        fn set_extrude_flip(&mut self, _flip: bool) -> Result<(), FeatureError> {
            Ok(())
        }
        fn mark_recompute_pending(&mut self) {}
        fn param_by_role(&self, _role: &str) -> Option<ParamId> {
            None
        }
    }
    let mut c = Component::new();
    let f = c.add_feature(FeatureClass::Hole);
    let e = c.add_extent(ExtentDefinition::create_through_all());
    c.set_extent_parent(e, f).unwrap();
    let def = c.extent(e).unwrap();
    let owner = HoleOwner { fid: f };
    // Modeled fallback: the stored flag (true), NOT the extrude's inversion.
    assert!(def.through_all_is_positive(Some(&owner)).unwrap());
    let _ = ExtentEntity::Profile;
}

/// CF-9: the setter is modeled as not roll-back gated; a direct feature fails with code 2.
#[test]
#[ignore = "needs differential confirmation"]
fn is_suppressed_setter_gating() {
    let mut c = Component::new();
    let f = c.add_feature(FeatureClass::Extrude);
    c.roll_to(f).unwrap(); // the feature is rolled back now
    // Modeled: suppression is not gated, so it succeeds while rolled back.
    assert!(c.set_suppressed(f, true).is_ok());
    // Direct design: code 2 (modeled).
    let mut d = Component::new_direct();
    let g = d.add_feature(FeatureClass::Extrude);
    let err = d.set_suppressed(g, true).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
}

/// CF-10: `Extrude1` confirmed; the other display values are provisional strings.
#[test]
#[ignore = "needs differential confirmation"]
fn default_name_display_values() {
    let mut c = Component::new();
    let a = c.add_feature(FeatureClass::Extrude);
    assert_eq!(c.name(a).unwrap(), "Extrude1"); // confirmed (U-NM2)
    let b = c.add_feature(FeatureClass::Extrude);
    assert_eq!(c.name(b).unwrap(), "Extrude2"); // provisional display value
    // Provisional display values (capture items):
    assert_eq!(FeatureClass::Hole.default_name(), "Hole");
    assert_eq!(FeatureClass::Fillet.default_name(), "Fillet");
    assert_eq!(
        FeatureClass::CircularPattern.default_name(),
        "Circular Pattern"
    );
    assert_eq!(FeatureClass::BoundaryFill.default_name(), "Sculpt");
    let h = c.add_feature(FeatureClass::Hole);
    assert_eq!(c.name(h).unwrap(), "Hole1");
}

/// CF-11: past the 8,192-counter exhaustion the modeled suffix is opaque ("uuid").
#[test]
#[ignore = "needs differential confirmation"]
fn unique_name_uuid_fallback_shape() {
    let mut taken = std::collections::HashSet::new();
    taken.insert("Extrude1".to_owned());
    for i in 1..=8_192u32 {
        taken.insert(format!("Extrude1 ({i})"));
    }
    let name = unique_name("Extrude1", &taken);
    assert!(name.contains("uuid"));
}

/// CF-12: fresh parameters carry the placeholder expression "0".
#[test]
#[ignore = "needs differential confirmation"]
fn initial_param_expression_placeholder() {
    let mut c = Component::new();
    let f = c.add_feature(FeatureClass::Extrude);
    let ctx = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    for pid in c.feature(f).unwrap().parameters() {
        let p: &ModelParameter = c.param(*pid).unwrap();
        assert_eq!(p.expression(), "0");
        assert_eq!(p.value(&ctx).unwrap(), 0.0);
    }
}

/// CF-14: the modeled side-flag → side mapping (flag true → Side1Offset, false → Side2Offset;
/// a fresh definition has the flag false).
#[test]
#[ignore = "needs differential confirmation"]
fn to_entity_side_flag_mapping() {
    struct ExtrudeOwner {
        fid: FeatureId,
        params: Vec<(&'static str, ParamId)>,
    }
    impl ExtentOwner for ExtrudeOwner {
        fn feature_class(&self) -> FeatureClass {
            FeatureClass::Extrude
        }
        fn feature_id(&self) -> FeatureId {
            self.fid
        }
        fn extrude_flip(&self) -> bool {
            false
        }
        fn set_extrude_flip(&mut self, _flip: bool) -> Result<(), FeatureError> {
            Ok(())
        }
        fn mark_recompute_pending(&mut self) {}
        fn param_by_role(&self, role: &str) -> Option<ParamId> {
            self.params
                .iter()
                .find(|(r, _)| *r == role)
                .map(|(_, id)| *id)
        }
    }
    let mut c = Component::new();
    let mut reg = ParameterRegistry::new(c.id());
    let side1 = reg.allocate("Side1Offset", "1");
    let side2 = reg.allocate("Side2Offset", "2");
    let f = c.add_feature(FeatureClass::Extrude);
    let e = c.add_extent(
        ExtentDefinition::create_to_entity(Some(ExtentEntity::BRepFace), true, None).unwrap(),
    );
    c.set_extent_parent(e, f).unwrap();
    let owner = ExtrudeOwner {
        fid: f,
        params: vec![("Side1Offset", side1), ("Side2Offset", side2)],
    };
    // Modeled: the fresh (false) flag reads the side-two parameter through the
    // attachment.
    assert_eq!(
        c.extent(e).unwrap().to_entity_offset(Some(&owner)).unwrap(),
        BaseMember::Attached(side2)
    );
    // Both sides through actual attachment (finding 17): the stored-state setter flips
    // the flag, and the same attachment now reads the side-one parameter.
    c.extent_mut(e)
        .unwrap()
        .set_to_entity_side_one(true)
        .unwrap();
    assert_eq!(
        c.extent(e).unwrap().to_entity_offset(Some(&owner)).unwrap(),
        BaseMember::Attached(side1)
    );
}

/// CF-13: the rename request is modeled as always succeeding; the nearest failure
/// inducements (taken name, deleted feature, empty name) resolve by replacement or fail
/// before execution (finding 16).
#[test]
#[ignore = "needs differential confirmation"]
fn rename_execution_always_succeeds() {
    let mut c = Component::new();
    let f = c.add_feature(FeatureClass::Extrude);
    assert!(c.rename(f, "Whatever").unwrap());
    assert_eq!(c.name(f).unwrap(), "Whatever");
    assert_eq!(c.undo_log().len(), 1);
    assert_eq!(c.undo_log()[0], "rename Extrude1 to Whatever");
    // A taken name: the rename-target path replaces it with the unique name; execution
    // does not fail.
    let g = c.add_feature(FeatureClass::Hole);
    assert!(c.rename(g, "Whatever").unwrap());
    assert_ne!(c.name(g).unwrap(), "Whatever");
    // The pre-execution gates fail before execution: a deleted feature fails code 2, an
    // empty name fails code 3.
    c.delete_me(f).unwrap();
    let err = c.rename(f, "Late").unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    let err = c.rename(g, "").unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    // A direct design: nothing happens, false, no error — no execution, no failure.
    let mut d = Component::new_direct();
    let h = d.add_feature(FeatureClass::Extrude);
    assert!(!d.rename(h, "Nope").unwrap());
    assert_eq!(d.name(h).unwrap(), "Extrude1");
}

// ---------------------------------------------------------------------------
// Extrude-family pins (CF-15..CF-20)
// ---------------------------------------------------------------------------

use cw_features::extrude::{
    ExtrudeFeatures, FeatureOperations, ProfileGeometry, ProfileShape, ThinExtrudeWallLocation,
};
use cw_math::{Point3, Vector3};

/// A unit circle profile at the origin (the U-EX5 fixture profile).
fn circle_geometry() -> ProfileGeometry {
    ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Circle {
            center: Point3::ORIGIN,
            radius: 1.0,
        },
    }
}

/// An input with a side-one distance extent and taper 0 (the plain-extrude shape).
fn distance_input(
    comp: &Component,
    profile: cw_features::extrude::ProfileId,
) -> cw_features::extrude::ExtrudeFeatureInput {
    let mut input = ExtrudeFeatures::new(comp)
        .create_input(Some(profile), FeatureOperations::NewBodyFeatureOperation)
        .unwrap();
    input
        .set_one_side_extent(
            Some(ExtentDefinition::create_distance(Some(ValueInput::Real(3.0))).unwrap()),
            ExtentDirection::Positive,
            Some(ValueInput::Real(0.0)),
        )
        .unwrap();
    input
}

/// CF-15: a through-all side with no other non-through-all side fails with code 3 and the
/// modeled "no body found" message; the search internals are the capture item.
#[test]
#[ignore = "needs differential confirmation"]
fn through_all_without_other_side_fails_code_3() {
    let mut comp = Component::new();
    let profile = comp.add_profile(circle_geometry());
    let mut input = distance_input(&comp, profile);
    input
        .set_one_side_extent(
            Some(ExtentDefinition::create_through_all()),
            ExtentDirection::Positive,
            Some(ValueInput::Real(0.0)),
        )
        .unwrap();
    let err = ExtrudeFeatures::add(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert!(err.message().contains("no body found"));
}

/// CF-16: the compute layer applies the wall thickness inward regardless of the wall
/// location; Side2 and Side1 give the same volume today.
#[test]
#[ignore = "needs differential confirmation"]
fn thin_wall_location_does_not_change_geometry() {
    let volume = |location: ThinExtrudeWallLocation| {
        let mut comp = Component::new();
        let profile = comp.add_profile(circle_geometry());
        let mut input = distance_input(&comp, profile);
        input
            .set_thin_extrude(
                location,
                Some(ValueInput::Real(0.2)),
                ThinExtrudeWallLocation::Side1,
                None,
            )
            .unwrap();
        let id = ExtrudeFeatures::add(&mut comp, &input).unwrap();
        comp.compute_extrude(id).unwrap().volume
    };
    // The settled fixture volume: r=1, t=0.2, h=3 → 1.08π.
    assert!((volume(ThinExtrudeWallLocation::Side1) - 1.08 * std::f64::consts::PI).abs() < 1e-9);
    assert_eq!(
        volume(ThinExtrudeWallLocation::Side2),
        volume(ThinExtrudeWallLocation::Side1)
    );
}

/// CF-17: a two-sided extrude is created, but the compute layer does not settle it: the
/// compute fails with code 2.
#[test]
#[ignore = "needs differential confirmation"]
fn two_sided_compute_not_settled() {
    let mut comp = Component::new();
    let profile = comp.add_profile(circle_geometry());
    let mut input = ExtrudeFeatures::new(&comp)
        .create_input(Some(profile), FeatureOperations::NewBodyFeatureOperation)
        .unwrap();
    input
        .set_two_sides_extent(
            Some(ExtentDefinition::create_distance(Some(ValueInput::Real(2.0))).unwrap()),
            Some(ExtentDefinition::create_distance(Some(ValueInput::Real(1.0))).unwrap()),
            Some(ValueInput::Real(0.0)),
            Some(ValueInput::Real(0.0)),
        )
        .unwrap();
    let id = ExtrudeFeatures::add(&mut comp, &input).unwrap();
    let err = comp.compute_extrude(id).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert!(err.message().contains("two-sided"));
}

/// CF-18: the modeled health message is the bare ASM_* key (RequestFailed passes the text
/// through verbatim; the exact captured shape is the open part).
#[test]
#[ignore = "needs differential confirmation"]
fn asm_health_message_is_the_bare_key() {
    let add_with_thickness = |thickness: f64| {
        let mut comp = Component::new();
        let profile = comp.add_profile(circle_geometry());
        let mut input = distance_input(&comp, profile);
        input
            .set_thin_extrude(
                ThinExtrudeWallLocation::Side1,
                Some(ValueInput::Real(thickness)),
                ThinExtrudeWallLocation::Side1,
                None,
            )
            .unwrap();
        ExtrudeFeatures::add(&mut comp, &input)
            .unwrap_err()
            .message()
    };
    assert_eq!(add_with_thickness(0.0), "ASM_API_FAILED");
    assert_eq!(add_with_thickness(-0.2), "ASM_API_FAILED");
    assert_eq!(add_with_thickness(3.0), "ASM_LOP_OFF_BAD_OFFSET");
}

/// CF-19: the coil class carries no class-level parameter roles (the per-type coil role
/// table is not modeled); Box carries the five §21.1 roles.
#[test]
#[ignore = "needs differential confirmation"]
fn coil_class_has_no_initial_parameter_roles() {
    let mut comp = Component::new();
    let coil = comp.add_feature(FeatureClass::Coil);
    assert!(comp.feature(coil).unwrap().parameters().is_empty());
    let b = comp.add_feature(FeatureClass::Box);
    assert_eq!(comp.feature(b).unwrap().parameters().len(), 5);
}

/// CF-20: the edit state is not modeled; a live base-feature target is accepted and any
/// other target fails with code 3.
#[test]
#[ignore = "needs differential confirmation"]
fn target_base_feature_edit_state_unmodelled() {
    let mut comp = Component::new();
    let base = comp.add_feature(FeatureClass::BaseFeature);
    let profile = comp.add_profile(circle_geometry());

    let mut input = distance_input(&comp, profile);
    input.target_base_feature = Some(base);
    assert!(ExtrudeFeatures::add(&mut comp, &input).is_ok());

    // A non-base target (a box feature) fails with code 3.
    let box_feature = comp.add_feature(FeatureClass::Box);
    let mut input2 = distance_input(&comp, profile);
    input2.target_base_feature = Some(box_feature);
    assert_eq!(
        ExtrudeFeatures::add(&mut comp, &input2).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
}

/// CF-21: the modeled closed boundary at exact equality — the circle (radius − thickness
/// ≤ 0) reports ASM_LOP_OFF_BAD_OFFSET, while the square's collapsed offset still clips
/// to ≥ 3 coincident points and the add succeeds. The exact-equality behaviour is the
/// open part.
#[test]
#[ignore = "needs differential confirmation"]
fn thin_thickness_boundary_at_inradius() {
    // Circle r = 1: thickness exactly 1.0.
    let mut comp = Component::new();
    let profile = comp.add_profile(circle_geometry());
    let mut input = distance_input(&comp, profile);
    input
        .set_thin_extrude(
            ThinExtrudeWallLocation::Side1,
            Some(ValueInput::Real(1.0)),
            ThinExtrudeWallLocation::Side1,
            None,
        )
        .unwrap();
    let err = ExtrudeFeatures::add(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(err.message(), "ASM_LOP_OFF_BAD_OFFSET");

    // Square 4 × 4 (inradius 2): thickness exactly 2.0 — the collapsed inward offset
    // still clips to three or more coincident points, so the check passes and the add
    // succeeds. The asymmetry with the circle is the open part.
    let mut comp = Component::new();
    let square = ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::new(-2.0, -2.0, 0.0),
        shape: ProfileShape::Polygon {
            points: vec![
                Point3::new(-2.0, -2.0, 0.0),
                Point3::new(2.0, -2.0, 0.0),
                Point3::new(2.0, 2.0, 0.0),
                Point3::new(-2.0, 2.0, 0.0),
            ],
            closed: true,
        },
    };
    let profile = comp.add_profile(square);
    let mut input = distance_input(&comp, profile);
    input
        .set_thin_extrude(
            ThinExtrudeWallLocation::Side1,
            Some(ValueInput::Real(2.0)),
            ThinExtrudeWallLocation::Side1,
            None,
        )
        .unwrap();
    assert!(ExtrudeFeatures::add(&mut comp, &input).is_ok());
}

/// CF-22: circular results carry no face topology, so sideFaces reads None; the U-EX9
/// fixtures (one cone face tapered, two cylinder faces thin Side1) are the divergence.
/// A polygon profile does build its walls: the square prism has four side faces.
#[test]
#[ignore = "needs differential confirmation"]
fn side_faces_none_for_circular_profiles() {
    let mut comp = Component::new();
    let profile = comp.add_profile(circle_geometry());
    let input = distance_input(&comp, profile);
    let id = ExtrudeFeatures::add(&mut comp, &input).unwrap();
    comp.compute_extrude(id).unwrap();
    let view = ExtrudeFeatures::new(&comp).item(0).unwrap();
    assert!(view.side_faces().is_none());

    // The polygon contrast: the square prism's four side walls are grouped.
    let mut comp = Component::new();
    let square = ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::new(-2.0, -2.0, 0.0),
        shape: ProfileShape::Polygon {
            points: vec![
                Point3::new(-2.0, -2.0, 0.0),
                Point3::new(2.0, -2.0, 0.0),
                Point3::new(2.0, 2.0, 0.0),
                Point3::new(-2.0, 2.0, 0.0),
            ],
            closed: true,
        },
    };
    let profile = comp.add_profile(square);
    let input = distance_input(&comp, profile);
    let id = ExtrudeFeatures::add(&mut comp, &input).unwrap();
    comp.compute_extrude(id).unwrap();
    let view = ExtrudeFeatures::new(&comp).item(0).unwrap();
    assert_eq!(view.side_faces().map(<[cw_topology::FaceId]>::len), Some(4));
}

/// CF-23: the modeled undo label of the hole-owned clearance redefine; the exact
/// text is the capture item.
#[test]
#[ignore = "needs differential confirmation"]
fn hole_redefine_undo_label() {
    let mut comp = Component::new();
    let hole = comp.add_feature(FeatureClass::Hole);
    comp.set_hole_state(hole, HoleState::new());
    comp.roll_to(hole).unwrap();
    redefine_hole_clearance_info(
        &mut comp,
        hole,
        Some("ANSI Unified Screw Threads"),
        Some("Flat Head Machine Screw (82)"),
        Some("#4"),
        ClearanceHoleFits::Normal,
    )
    .unwrap();
    // The modeled label: one undo-log entry for the edit, geometry unchanged.
    assert_eq!(comp.undo_log().len(), 1);
    assert_eq!(comp.undo_log()[0], "redefine hole clearance info");
}

/// CF-25: the face-target extent stores its entity class and the match-shape flag as
/// an `OneSideToExtentDefinition`; the cut itself is the UNCERTAIN seam (cw-topology
/// has no boolean ops yet), and sketch-point orientation / vertex resolution ride with
/// the geometry layer.
#[test]
#[ignore = "needs differential confirmation"]
fn hole_face_target_extent_stored_uncomputed() {
    let mut comp = Component::new();
    let mut input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
    input
        .set_position(HolePositionDefinition::SketchPoint {
            sketch_point: SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
        })
        .unwrap();
    input
        .set_one_side_to_extent(
            cw_features::extent::GeometryIdentity::Face(cw_topology::FaceId::new(0)),
            true,
        )
        .unwrap();
    HoleFeatures::add(&mut comp, &input).unwrap();
    let view = HoleFeatures::new(&comp).item(0).unwrap();
    let def = view.extent_definition().expect("extent definition");
    assert_eq!(
        def.one_side_to(),
        Some((Some(ExtentEntity::BRepFace), true)),
        "the entity class and the match-shape flag round-trip"
    );
    // The model stops here: there is no hole-cut API yet (cw-topology has no
    // boolean operations), so the face-target edit is stored, not computed.
}

/// CF-26: the two U-HO2 combinations the fixtures do not cover — multi-point +
/// positive through, and single point + negative through — are modelled as succeeding;
/// only the fixture pair (multi-point + negative) fails with code 2.
#[test]
#[ignore = "needs differential confirmation"]
fn the_uncovered_u_ho2_combinations_succeed() {
    // Multi-point + positive through.
    let mut comp = Component::new();
    let mut input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
    input
        .set_position(HolePositionDefinition::SketchPoints {
            points: vec![
                SketchPoint::new(Point3::new(-1.0, 0.0, 2.0), SketchRef::new(0)),
                SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
                SketchPoint::new(Point3::new(1.0, 0.0, 2.0), SketchRef::new(0)),
            ],
        })
        .unwrap();
    input
        .set_all_extent(cw_features::ExtentDirection::Positive)
        .unwrap();
    assert!(HoleFeatures::add(&mut comp, &input).is_ok());

    // Single point + negative through.
    let mut comp = Component::new();
    let mut input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
    input
        .set_position(HolePositionDefinition::SketchPoint {
            sketch_point: SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
        })
        .unwrap();
    input
        .set_all_extent(cw_features::ExtentDirection::Negative)
        .unwrap();
    assert!(HoleFeatures::add(&mut comp, &input).is_ok());
}

/// CF-27: the counterbore/countersink factories carry only the hole diameter — the
/// feature keeps the three base roles (HoleDepth, HoleDiameter, TipAngle) and the
/// counterbore/countersink parameters are on-demand roles that allocate at the type
/// conversion (§6.3, U-GEN4/B), not at creation.
#[test]
#[ignore = "needs differential confirmation"]
fn counterbore_countersink_factories_carry_only_the_diameter() {
    let mut comp = Component::new();
    let mut input =
        HoleFeatureInput::create_counterbore_input(ValueInput::Real(1.0), true).unwrap();
    assert_eq!(input.hole_type(), HoleTypes::CounterboreHoleType);
    assert_eq!(input.diameter(), Some(&ValueInput::Real(1.0)));
    input
        .set_position(HolePositionDefinition::SketchPoint {
            sketch_point: SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
        })
        .unwrap();
    let id = HoleFeatures::add(&mut comp, &input).unwrap();
    let roles: Vec<&str> = comp
        .feature(id)
        .unwrap()
        .parameters()
        .iter()
        .map(|pid| comp.param(*pid).unwrap().role())
        .collect();
    assert_eq!(roles, vec!["HoleDepth", "HoleDiameter", "TipAngle"]);

    // The countersink factory: same shape, CountersinkHoleType.
    let input = HoleFeatureInput::create_countersink_input(ValueInput::Real(1.0), true).unwrap();
    assert_eq!(input.hole_type(), HoleTypes::CountersinkHoleType);
}

/// CF-39: the settled head frusta (`buildToolBody` unions them with the bore
/// frustum) compute from the landed on-demand parameters; while no API path has
/// landed them (the current model state: the factories carry only the diameter,
/// CF-27) the compute skips the head frustum. The health gates apply to landed
/// dimensions only.
#[test]
#[ignore = "needs differential confirmation"]
fn hole_compute_heads_need_landed_dimensions() {
    let mut comp = Component::new();
    let mut input =
        HoleFeatureInput::create_counterbore_input(ValueInput::Real(1.0), true).unwrap();
    input
        .set_position(HolePositionDefinition::SketchPoint {
            sketch_point: SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
        })
        .unwrap();
    input
        .set_all_extent(cw_features::ExtentDirection::Negative)
        .unwrap();
    let id = HoleFeatures::add(&mut comp, &input).unwrap();

    // The base roles settle: depth 3 cm, diameter 1 cm (radius 0.5), tip angle
    // 2 rad (the tip cone: height 0.5 / tan(1)).
    let pids: Vec<ParamId> = comp.feature(id).unwrap().parameters().to_vec();
    comp.param_mut(pids[0]).unwrap().set_expression("3");
    comp.param_mut(pids[1]).unwrap().set_expression("1");
    comp.param_mut(pids[2]).unwrap().set_expression("2");
    let bore_tip = std::f64::consts::PI * 0.5 * 0.5 * 3.0
        + std::f64::consts::PI * 0.5 * 0.5 * (0.5 / (2.0_f64 / 2.0).tan()) / 3.0;

    // No head dimensions landed: the head frustum is skipped (bore + tip only),
    // the topology stays None (the CF-25 seam).
    let computed = comp.compute_hole(id).unwrap();
    assert!(computed.topology.is_none());
    assert!((computed.volume - bore_tip).abs() < 1e-9);

    // The dimensions land (the conversion path's allocation, U-GEN4/B):
    // CBDiameter 2 cm (radius 1 > the bore radius), CBDepth 1 cm → the
    // counterbore cylinder unions in.
    let cb_depth = comp.allocate_param("CBDepth", "1");
    let cb_diameter = comp.allocate_param("CBDiameter", "2");
    let state = comp.hole_state_mut(id).unwrap();
    state.cb_depth = Some(cb_depth);
    state.cb_diameter = Some(cb_diameter);
    let cb_cylinder = std::f64::consts::PI * 1.0 * 1.0 * 1.0;
    let computed = comp.compute_hole(id).unwrap();
    assert!((computed.volume - (bore_tip + cb_cylinder)).abs() < 1e-9);

    // A zero counterbore depth skips the frustum (no error).
    comp.param_mut(cb_depth).unwrap().set_expression("0");
    let computed = comp.compute_hole(id).unwrap();
    assert!((computed.volume - bore_tip).abs() < 1e-9);

    // HOLE_CBORE_DEPTH_ERROR: the counterbore diameter must exceed the bore
    // diameter (code 2).
    comp.param_mut(cb_depth).unwrap().set_expression("1");
    comp.param_mut(cb_diameter).unwrap().set_expression("1");
    let err = comp.compute_hole(id).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);

    // The countersink hole: CSDiameter 2 cm (radius 1 > 0.5), CSAngle 1 rad →
    // the cone frustum tapers from the CS radius to the bore radius, height
    // (1 - 0.5) / tan(0.5).
    let mut input =
        HoleFeatureInput::create_countersink_input(ValueInput::Real(1.0), true).unwrap();
    input
        .set_position(HolePositionDefinition::SketchPoint {
            sketch_point: SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
        })
        .unwrap();
    input
        .set_all_extent(cw_features::ExtentDirection::Negative)
        .unwrap();
    let cs_id = HoleFeatures::add(&mut comp, &input).unwrap();
    let pids: Vec<ParamId> = comp.feature(cs_id).unwrap().parameters().to_vec();
    comp.param_mut(pids[0]).unwrap().set_expression("3");
    comp.param_mut(pids[1]).unwrap().set_expression("1");
    comp.param_mut(pids[2]).unwrap().set_expression("2");
    let cs_diameter = comp.allocate_param("CSDiameter", "2");
    let cs_angle = comp.allocate_param("CSAngle", "1");
    let state = comp.hole_state_mut(cs_id).unwrap();
    state.cs_diameter = Some(cs_diameter);
    state.cs_angle = Some(cs_angle);
    let cs_h = (1.0 - 0.5) / (1.0_f64 / 2.0).tan();
    let cs_frustum = std::f64::consts::PI * cs_h / 3.0 * (1.0 * 1.0 + 1.0 * 0.5 + 0.5 * 0.5);
    let computed = comp.compute_hole(cs_id).unwrap();
    assert!((computed.volume - (bore_tip + cs_frustum)).abs() < 1e-9);

    // A countersink angle outside (0, π) skips the frustum (no error).
    comp.param_mut(cs_angle).unwrap().set_expression("0");
    let computed = comp.compute_hole(cs_id).unwrap();
    assert!((computed.volume - bore_tip).abs() < 1e-9);

    // HOLE_CSUNK_DEPTH_ERROR: the countersink diameter must exceed the bore
    // diameter (code 2).
    comp.param_mut(cs_diameter).unwrap().set_expression("1");
    let err = comp.compute_hole(cs_id).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
}

// Thread pins (CF-28..CF-38)

use cw_features::thread::{
    ThreadDataQuery, ThreadFace, ThreadFeatureInput, ThreadInfo, tapped_thread, tapped_thread_info,
};

/// CF-28: the face representation is a three-fact placeholder
/// (cylindrical, outside sense, axial length); the settled uniformity checks
/// consume those facts, while the sense-vs-gender and length-bound checks are
/// not modelled.
#[test]
#[ignore = "needs differential confirmation"]
fn thread_face_is_a_topology_placeholder() {
    let face = ThreadFace::new(true, false, 2.5);
    assert!(face.is_cylindrical());
    assert!(!face.outside_sense());
    assert!((face.axial_length_cm() - 2.5).abs() < f64::EPSILON);

    let info = ThreadInfo::create(false, true, "ISO Metric profile", "M6x1", "6H", true).unwrap();
    // A non-cylindrical face fails with code 3.
    let flat = ThreadFace::new(false, false, 2.5);
    let err = ThreadFeatureInput::new(vec![flat], info.clone()).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    // A mixed hole/cylinder collection fails with code 3.
    let inside = ThreadFace::new(true, false, 2.5);
    let outside = ThreadFace::new(true, true, 2.5);
    let err = ThreadFeatureInput::new(vec![inside, outside], info).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// CF-29: the header "returns null" divergence — an unresolvable key fails
/// with code 3 instead of yielding a null object.
#[test]
#[ignore = "needs differential confirmation"]
fn thread_info_lookup_fails_with_code3() {
    let err = ThreadInfo::create(false, true, "No Such Family", "6.0", "6H", true).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = ThreadInfo::create(
        false,
        true,
        "ISO Metric profile",
        "No Such Designation",
        "6H",
        true,
    )
    .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// CF-30: the fixture-backed model echoes the designation into the class for
/// tapered recommendations (the spec text would fail an empty class with code 2).
#[test]
#[ignore = "needs differential confirmation"]
fn recommend_tapered_echoes_designation_as_class() {
    let query = ThreadDataQuery::create(true);
    let (designation, class) = query
        .recommend_thread_data(1.0, true, "NPT")
        .expect("tapered recommendation succeeds");
    assert!(!designation.is_empty());
    assert_eq!(designation, class);
}

/// CF-31: a null class becomes the empty string at the boundary (the model
/// cannot pass null at all); the empty class then resolves via the fallback.
#[test]
#[ignore = "needs differential confirmation"]
fn null_class_becomes_the_empty_string() {
    let info = ThreadInfo::create(false, true, "ISO Metric profile", "M10x1.5", "", true).unwrap();
    // The resolved entry's class reads back, not the empty input.
    assert_eq!(info.thread_class(), "6H");
    assert!((info.major_diameter() - 1.0198).abs() < 1e-9);
}

/// CF-32: a size-name input defaults to the coarse-series designation — the
/// largest effective pitch among the non-obsolete designations of that size.
#[test]
#[ignore = "needs differential confirmation"]
fn size_name_defaults_to_coarse_designation() {
    let m10 = ThreadInfo::create(false, true, "ISO Metric profile", "10.0", "6H", true).unwrap();
    assert_eq!(m10.thread_designation(), "M10x1.5");
    let m6 = ThreadInfo::create(false, true, "ISO Metric profile", "6.0", "6H", true).unwrap();
    assert_eq!(m6.thread_designation(), "M6x1");
}

/// CF-33: redefine replaces the resolution on success (the standalone form
/// returns false); an unresolvable key fails with code 3 leaving the previous
/// resolution intact.
#[test]
#[ignore = "needs differential confirmation"]
fn redefine_failure_keeps_previous_resolution() {
    let mut info =
        ThreadInfo::create(false, true, "ISO Metric profile", "M10x1.5", "6H", true).unwrap();
    let mut comp = Component::new();
    assert!(
        !info
            .redefine(&mut comp, "ISO Metric profile", "M6x1", "6H")
            .unwrap()
    );
    // M6x1 internal 6H: major 6.147 mm → 0.6147 cm.
    assert!((info.major_diameter() - 0.6147).abs() < 1e-9);
    let err = info
        .redefine(&mut comp, "ISO Metric profile", "No Such Designation", "6H")
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert!((info.major_diameter() - 0.6147).abs() < 1e-9);
}

/// CF-34: a designation duplicated across two sizes of one family resolves to
/// the first size in storage order — even when that first occurrence is
/// obsolete ('1 9/16-6 UN' under '1.5' (obsolete) and '1.5625' in ANSI Unified).
#[test]
#[ignore = "needs differential confirmation"]
fn duplicate_designation_first_size_wins() {
    let info = ThreadInfo::create(
        false,
        true,
        "ANSI Unified Screw Threads",
        "1 9/16-6 UN",
        "2B",
        true,
    )
    .unwrap();
    assert_eq!(info.thread_size(), "1.5");
}

/// CF-35: the empty face list fails with code 3 (the real behaviour — null,
/// empty thread, or the uniformity error — is unsettled).
#[test]
#[ignore = "needs differential confirmation"]
fn empty_face_list_fails_code3() {
    let info = ThreadInfo::create(false, true, "ISO Metric profile", "M6x1", "6H", true).unwrap();
    let err = ThreadFeatureInput::new(vec![], info).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// CF-36: a class matching no entry falls back to the first gender-matching
/// entry in table order (M10x1.5 internal: the entries are 6g, 6H, 4g6g; the
/// first internal entry is 6H).
#[test]
#[ignore = "needs differential confirmation"]
fn class_mismatch_falls_back_to_first_gender_match() {
    let info =
        ThreadInfo::create(false, true, "ISO Metric profile", "M10x1.5", "9H", true).unwrap();
    assert_eq!(info.thread_class(), "6H");
}

/// CF-37: the tapped record carries no family key; the hidden-thread path
/// resolves the family by table order — 'M6x1' lives in ANSI Metric M Profile,
/// GB Metric profile and ISO Metric profile, and the first wins.
#[test]
#[ignore = "needs differential confirmation"]
fn tapped_designation_resolves_to_first_family() {
    let mut comp = Component::new();
    let mut input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
    input
        .set_position(HolePositionDefinition::SketchPoint {
            sketch_point: SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
        })
        .unwrap();
    input.set_to_tapped_hole("M6", "M6x1").unwrap();
    let id = HoleFeatures::add(&mut comp, &input).unwrap();
    let thread = tapped_thread(&comp, id).expect("the tapped hole owns its hidden thread");
    assert_eq!(thread.thread_info().thread_type(), "ANSI Metric M Profile");
}

/// CF-38: an unresolvable tapped designation leaves the hole threadless — the
/// hole addition still succeeds, and the compute seam fails with code 2. The
/// hole.rs doc example's "M6x1.0" form is exactly such a designation (the
/// tables carry "M6x1", not "M6x1.0").
#[test]
#[ignore = "needs differential confirmation"]
fn unresolvable_tapped_designation_leaves_hole_threadless() {
    let mut comp = Component::new();
    let mut input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
    input
        .set_position(HolePositionDefinition::SketchPoint {
            sketch_point: SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
        })
        .unwrap();
    input.set_to_tapped_hole("M6", "M6x1.0").unwrap();
    let id = HoleFeatures::add(&mut comp, &input).expect("the hole addition succeeds");
    assert!(tapped_thread(&comp, id).is_none());
    let err = tapped_thread_info(&comp, id).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
}

/// CF-40: the cosmetic straight readback is settled for NPT (M–Z §22.1);
/// whether it generalizes to the other tapered families (BSP and friends)
/// is unsettled. The modelled behaviour: the flag applies to every cosmetic
/// tapered add.
#[test]
#[ignore = "needs differential confirmation"]
fn cosmetic_tapered_readback_straight() {
    let info = ThreadInfo::create(true, true, "BSP Taper Internal", "Rc 1/4", "", true).unwrap();
    let input =
        ThreadFeatureInput::new(vec![ThreadFace::new(true, false, 2.0)], info).expect("uniform");
    let mut comp = Component::new();
    cw_features::thread::ThreadFeatures::add(&mut comp, &input).expect("cosmetic add");
    let thread = cw_features::thread::ThreadFeatures::new(&comp)
        .item(0)
        .unwrap();
    assert!(!thread.is_tapered());
    assert!(!thread.thread_info().is_tapered());
}

/// CF-41: the empty hub library id yields the public-library display name —
/// the fixture confirms the shape but not the string; the model returns the
/// empty string as a placeholder. An unknown id fails with code 3
/// (fixture-confirmed).
#[test]
#[ignore = "needs differential confirmation"]
fn empty_hub_id_display_name() {
    let q = ThreadDataQuery::create(false);
    assert_eq!(q.get_hub_library_display_name("").unwrap(), "");
    let err = q
        .get_hub_library_display_name("no-such-library")
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

use cw_features::fillet::{
    FilletConvertInput, FilletEdgeSet, FilletFeature, FilletFeatureTypes, FilletFeatures,
};

/// CF-42: the full-round face-set add stores the automatic flag as given and
/// never fails on the side-face conditions; the model performs no other check,
/// so the empty full-round input is still created.
#[test]
#[ignore = "needs differential confirmation"]
fn full_round_face_set_add_stores_flag() {
    let mut input = FilletFeatures::create_full_round_fillet_input();
    let set = input
        .face_sets_mut()
        .add(
            Some(cw_topology::FaceId::new(0)),
            Vec::new(),
            Vec::new(),
            Some(true),
        )
        .expect("a null center face is the modelled failure");
    assert!(set.are_automatic_side_faces());
    let mut comp = Component::new();
    FilletFeatures::add_full_round_fillet(&mut comp, &input).expect("no other check");
    let feature = FilletFeatures::new(&comp).item(0).unwrap();
    assert_eq!(
        feature.fillet_feature_type(),
        Some(FilletFeatureTypes::FullRoundFilletFeatureType)
    );
}

/// CF-43: the settled fixture covers deleting the only set (code 3); the
/// model generalizes it — a multi-set delete removes the set at the index and
/// frees its parameters with it (U-GEN4 names stay burned).
#[test]
#[ignore = "needs differential confirmation"]
fn delete_me_multi_set_removes_and_frees_params() {
    let mut comp = Component::new();
    let mut input = FilletFeatures::create_input();
    input.add_constant_radius_edge_set(Vec::new(), ValueInput::Real(1.0), true);
    input.add_constant_radius_edge_set(Vec::new(), ValueInput::Real(2.0), true);
    let id = FilletFeatures::add(&mut comp, &input).unwrap();
    // Each constant-radius set owns TangencyWeight + Radius (m-z §24.6).
    assert_eq!(comp.params().len(), 4);
    comp.roll_to(id).unwrap();
    FilletEdgeSet::delete_me(&mut comp, id, 0).expect("a multi-set delete succeeds");
    assert_eq!(comp.params().len(), 2);
    let feature = FilletFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.edge_sets().unwrap().count(), 1);
}

/// CF-44: the rule fillet allocates no parameters — the §24.6 fillet row
/// settles none for the rule fillet, so the radius stays a ValueInput and the
/// `ModelParameter` view is the registered gap.
#[test]
#[ignore = "needs differential confirmation"]
fn rule_fillet_allocates_no_parameters() {
    let mut comp = Component::new();
    let mut input = FilletFeatures::create_rule_fillet_input();
    input.set_radius(Some(ValueInput::Real(1.0))).unwrap();
    let id = FilletFeatures::add_rule_fillet(&mut comp, &input).unwrap();
    assert!(comp.params().is_empty());
    let feature = FilletFeatures::new(&comp)
        .item(id.index() as usize)
        .unwrap();
    assert_eq!(
        feature.fillet_feature_type(),
        Some(FilletFeatureTypes::RuleFilletFeatureType)
    );
    assert!(feature.rule_fillet_settings().is_some());
    assert_eq!(feature.is_rolling_ball_corner(), Some(false));
}

/// CF-45: adding a mid position to an existing feature-side variable-radius
/// set allocates the point's MidRadius/MidParams parameters at edit time.
#[test]
#[ignore = "needs differential confirmation"]
fn add_mid_position_allocates_two_params() {
    let mut comp = Component::new();
    let mut input = FilletFeatures::create_input();
    input.edge_set_inputs_mut().add_variable_radius_edge_set(
        Vec::new(),
        ValueInput::Real(1.0),
        ValueInput::Real(2.0),
        true,
    );
    let id = FilletFeatures::add(&mut comp, &input).unwrap();
    // TangencyWeight + StartRadius + EndRadius, no mid points yet.
    assert_eq!(comp.params().len(), 3);
    comp.roll_to(id).unwrap();
    FilletEdgeSet::add_mid_position(
        &mut comp,
        id,
        0,
        Some(ValueInput::Real(0.5)),
        Some(ValueInput::Real(1.5)),
    )
    .expect("the edit succeeds");
    assert_eq!(comp.params().len(), 5);
}

/// CF-46(a): the full-round input exposes no isRollingBallCorner flag; the
/// model keeps the family default (true, U-FI3) across a full-round convert.
#[test]
#[ignore = "needs differential confirmation"]
fn convert_full_round_keeps_default_flag() {
    let mut comp = Component::new();
    let mut input = FilletFeatures::create_input();
    input.add_constant_radius_edge_set(Vec::new(), ValueInput::Real(1.0), true);
    let id = FilletFeatures::add(&mut comp, &input).unwrap();
    let full_round = FilletFeatures::create_full_round_fillet_input();
    comp.roll_to(id).unwrap();
    FilletFeature::convert(&mut comp, id, FilletConvertInput::FullRound(&full_round))
        .expect("the convert succeeds");
    let feature = FilletFeatures::new(&comp).item(0).unwrap();
    assert_eq!(
        feature.fillet_feature_type(),
        Some(FilletFeatureTypes::FullRoundFilletFeatureType)
    );
    assert_eq!(feature.is_rolling_ball_corner(), Some(true));
}

/// CF-46(b)/(c): convert never rejects an input without edge sets, and the
/// previous sets' parameters stay registered on the feature.
#[test]
#[ignore = "needs differential confirmation"]
fn convert_without_edge_sets_succeeds() {
    let mut comp = Component::new();
    let mut input = FilletFeatures::create_input();
    input.add_constant_radius_edge_set(Vec::new(), ValueInput::Real(1.0), true);
    let id = FilletFeatures::add(&mut comp, &input).unwrap();
    let empty = FilletFeatures::create_input();
    comp.roll_to(id).unwrap();
    FilletFeature::convert(&mut comp, id, FilletConvertInput::Fillet(&empty))
        .expect("the §7.1 no-sets check is an `add` observation only");
    let feature = FilletFeatures::new(&comp).item(0).unwrap();
    assert_eq!(
        feature.fillet_feature_type(),
        Some(FilletFeatureTypes::FilletFeatureType)
    );
    assert_eq!(feature.edge_sets().unwrap().count(), 0);
    // CF-46(c): the old set's parameters are still registered.
    assert_eq!(comp.params().len(), 2);
}

use cw_features::chamfer::{
    ChamferCornerTypes, ChamferEdgeSet, ChamferEdgeSets, ChamferFeature, ChamferFeatures,
    ChamferTypes,
};

/// CF-47: the compute seam registers the fillet/chamfer gap — neither blend
/// family computes geometry; the stored state is the settled observable.
#[test]
#[ignore = "needs differential confirmation"]
fn fillet_and_chamfer_have_no_compute() {
    let mut comp = Component::new();
    // Chamfer: creation stores the state; no compute result exists.
    let mut input = ChamferFeatures::create_input2();
    input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        Vec::new(),
        ValueInput::Real(1.0),
        true,
    );
    let chamfer_id = ChamferFeatures::add(&mut comp, &input).unwrap();
    comp.roll_to(chamfer_id).unwrap();
    assert!(
        comp.computed(chamfer_id).is_none(),
        "the compute layer models no chamfer"
    );
    // Fillet: the same gap (the fillet lane's state is the settled observable).
    let mut finput = FilletFeatures::create_input();
    finput.add_constant_radius_edge_set(Vec::new(), ValueInput::Real(1.0), true);
    let fillet_id = FilletFeatures::add(&mut comp, &finput).unwrap();
    assert!(
        comp.computed(fillet_id).is_none(),
        "the compute layer models no fillet"
    );
}

/// CF-48: the model creates the chamfer even with zero edge sets — §8.1
/// settles no "no edge sets → code 3" condition for chamfers.
#[test]
#[ignore = "needs differential confirmation"]
fn chamfer_add_without_edge_sets_succeeds() {
    let mut comp = Component::new();
    let input = ChamferFeatures::create_input2();
    let id = ChamferFeatures::add(&mut comp, &input).expect("no settled failure");
    let state = comp.chamfer_state(id).expect("the state is stored");
    assert_eq!(state.edge_sets().len(), 0);
    assert_eq!(comp.params().len(), 0);
}

/// CF-49: the mixed-set retired-member codes as observed (type getters and
/// `setEqualDistance`/`edges` setter code 2; the other two setters code 3).
#[test]
#[ignore = "needs differential confirmation"]
fn mixed_set_retired_member_codes() {
    let mut comp = Component::new();
    let mut input = ChamferFeatures::create_input2();
    input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        Vec::new(),
        ValueInput::Real(1.0),
        true,
    );
    input.chamfer_edge_sets_mut().add_two_distances_edge_set(
        Vec::new(),
        ValueInput::Real(0.1),
        ValueInput::Real(0.3),
        false,
        true,
    );
    let id = ChamferFeatures::add(&mut comp, &input).unwrap();
    comp.roll_to(id).unwrap();
    let feature = ChamferFeatures::new(&comp).item(0).unwrap();
    assert_eq!(
        feature.chamfer_type().unwrap_err().code(),
        FeatureErrorCode::InternalValidationError
    );
    assert_eq!(
        feature.chamfer_type_definition().unwrap_err().code(),
        FeatureErrorCode::InternalValidationError
    );
    assert_eq!(
        ChamferFeature::set_equal_distance(&mut comp, id, Some(ValueInput::Real(2.0)))
            .unwrap_err()
            .code(),
        FeatureErrorCode::InternalValidationError
    );
    assert_eq!(
        ChamferFeature::set_two_distances(
            &mut comp,
            id,
            Some(ValueInput::Real(0.1)),
            Some(ValueInput::Real(0.3))
        )
        .unwrap_err()
        .code(),
        FeatureErrorCode::BadApiCallError
    );
    assert_eq!(
        ChamferFeature::set_distance_and_angle(
            &mut comp,
            id,
            Some(ValueInput::Real(0.2)),
            Some(ValueInput::Real(0.6))
        )
        .unwrap_err()
        .code(),
        FeatureErrorCode::BadApiCallError
    );
    assert_eq!(
        ChamferFeature::set_edges(&mut comp, id, Vec::new())
            .unwrap_err()
            .code(),
        FeatureErrorCode::InternalValidationError
    );
}

/// CF-50: the legacy `setTo*` setting is stored but ignored at `add` (the edge
/// sets win), and `setEqualDistance` converts a non-equal-distance chamfer:
/// one equal-distance set survives with the previous entities, the old
/// parameters are freed.
#[test]
#[ignore = "needs differential confirmation"]
fn legacy_setting_and_equal_distance_conversion() {
    let mut comp = Component::new();
    let mut input = ChamferFeatures::create_input2();
    input
        .set_to_two_distances(Some(ValueInput::Real(0.1)), Some(ValueInput::Real(0.3)))
        .unwrap();
    input
        .chamfer_edge_sets_mut()
        .add_equal_distance_edge_set(vec![], ValueInput::Real(1.0), true);
    let id = ChamferFeatures::add(&mut comp, &input).unwrap();
    // The legacy setting left no trace; the edge set alone is stored.
    assert_eq!(comp.chamfer_state(id).unwrap().edge_sets().len(), 1);
    assert_eq!(comp.params().len(), 1);

    // The conversion: a two-distances chamfer converts to one equal-distance set.
    let mut comp2 = Component::new();
    let mut input2 = ChamferFeatures::create_input2();
    input2.chamfer_edge_sets_mut().add_two_distances_edge_set(
        Vec::new(),
        ValueInput::Real(0.1),
        ValueInput::Real(0.3),
        false,
        true,
    );
    let id2 = ChamferFeatures::add(&mut comp2, &input2).unwrap();
    comp2.roll_to(id2).unwrap();
    assert!(
        ChamferFeature::set_equal_distance(&mut comp2, id2, Some(ValueInput::Real(1.5))).unwrap()
    );
    let state = comp2.chamfer_state(id2).unwrap();
    assert_eq!(state.edge_sets().len(), 1);
    assert_eq!(
        state.edge_sets()[0].entities().len(),
        0,
        "the surviving entities are the previous single set's"
    );
    assert_eq!(comp2.params().len(), 1, "the old parameters are freed");
    let pid = state.edge_sets()[0].distance_param().unwrap();
    assert_eq!(comp2.param(pid).unwrap().role(), "Distance");
    assert_eq!(comp2.param(pid).unwrap().expression(), "1.5");
}

/// CF-51: the per-kind §24.6 role lists as modelled (the inference the RE
/// capture of the data-layer make function supports).
#[test]
#[ignore = "needs differential confirmation"]
fn edge_set_role_lists_per_kind() {
    let mut comp = Component::new();
    let mut input = ChamferFeatures::create_input2();
    input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        Vec::new(),
        ValueInput::Real(1.0),
        true,
    );
    input.chamfer_edge_sets_mut().add_two_distances_edge_set(
        Vec::new(),
        ValueInput::Real(0.1),
        ValueInput::Real(0.3),
        false,
        true,
    );
    input
        .chamfer_edge_sets_mut()
        .add_distance_and_angle_edge_set(
            Vec::new(),
            ValueInput::Real(0.2),
            ValueInput::Real(0.6),
            false,
            true,
        );
    let id = ChamferFeatures::add(&mut comp, &input).unwrap();
    let state = comp.chamfer_state(id).unwrap();
    assert_eq!(comp.params().len(), 5, "1 + 2 + 2 parameters");

    let equal = &state.edge_sets()[0];
    assert_eq!(
        comp.param(equal.distance_param().unwrap()).unwrap().role(),
        "Distance"
    );

    let two = &state.edge_sets()[1];
    assert_eq!(
        comp.param(two.distance_one_param().unwrap())
            .unwrap()
            .role(),
        "Distance 1"
    );
    assert_eq!(
        comp.param(two.distance_two_param().unwrap())
            .unwrap()
            .role(),
        "Distance 2"
    );

    let angle = &state.edge_sets()[2];
    assert_eq!(
        comp.param(angle.distance_param().unwrap()).unwrap().role(),
        "Distance"
    );
    assert_eq!(
        comp.param(angle.angle_param().unwrap()).unwrap().role(),
        "Rotate Angle"
    );
}

/// CF-52: the model removes the last chamfer edge set (the fillet
/// keep-at-least-one-set guard is a fillet fixture); the set's parameters are
/// freed with it.
#[test]
#[ignore = "needs differential confirmation"]
fn last_chamfer_set_delete_me() {
    let mut comp = Component::new();
    let mut input = ChamferFeatures::create_input2();
    input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        Vec::new(),
        ValueInput::Real(1.0),
        true,
    );
    let id = ChamferFeatures::add(&mut comp, &input).unwrap();
    comp.roll_to(id).unwrap();
    assert!(ChamferEdgeSet::delete_me(&mut comp, id, 0).unwrap());
    assert_eq!(comp.chamfer_state(id).unwrap().edge_sets().len(), 0);
    assert_eq!(
        comp.params().len(),
        0,
        "the parameter is freed with the set"
    );
}

/// CF-53: the typed setter round-trips the three settled corner values; the
/// raw-value range path is not modelled (cornerType is not among §24.7's
/// range-checked enums).
#[test]
#[ignore = "needs differential confirmation"]
fn corner_type_raw_value_range() {
    let mut comp = Component::new();
    let mut input = ChamferFeatures::create_input2();
    input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        Vec::new(),
        ValueInput::Real(1.0),
        true,
    );
    let id = ChamferFeatures::add(&mut comp, &input).unwrap();
    comp.roll_to(id).unwrap();
    for value in [
        ChamferCornerTypes::ChamferCornerType,
        ChamferCornerTypes::MiterCornerType,
        ChamferCornerTypes::BlendCornertype,
    ] {
        ChamferFeature::set_corner_type(&mut comp, id, value).unwrap();
        assert_eq!(
            ChamferFeatures::new(&comp).item(0).unwrap().corner_type(),
            Some(value)
        );
    }
    // The raw-value path (an out-of-range integer) is unrepresentable here;
    // the oracle decides whether it fails code 3.
    assert_eq!(ChamferCornerTypes::from_api_value(3), None);
}

/// CF-54: the model stores no state for a chamfer on a direct component:
/// `edges` and the type definition report null; `chamfer_type()` and
/// `is_tangent_chain()` fail code 2 (U-CH4 observed 1 and false).
#[test]
#[ignore = "needs differential confirmation"]
fn non_parametric_chamfer_readbacks() {
    let mut comp = Component::new_direct();
    let mut input = ChamferFeatures::create_input2();
    input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        Vec::new(),
        ValueInput::Real(1.0),
        true,
    );
    let _id = ChamferFeatures::add(&mut comp, &input).unwrap();
    let feature = ChamferFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.edges().unwrap(), None);
    assert!(feature.chamfer_type_definition().unwrap().is_none());
    assert_eq!(
        feature.chamfer_type().unwrap_err().code(),
        FeatureErrorCode::InternalValidationError
    );
    assert_eq!(
        feature.is_tangent_chain().unwrap_err().code(),
        FeatureErrorCode::InternalValidationError
    );
}

/// CF-55: the single-set retired reads as modelled (the `edges` getter reports
/// the set's entities, `chamfer_type()` the kind's discriminant) and the
/// getters are ungated (the legacy chain flag reads the stored input flag).
#[test]
#[ignore = "needs differential confirmation"]
fn retired_single_set_reads() {
    let mut comp = Component::new();
    let mut input = ChamferFeatures::create_input2();
    input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        Vec::new(),
        ValueInput::Real(1.0),
        true,
    );
    let id = ChamferFeatures::add(&mut comp, &input).unwrap();
    // The getters are ungated: the reads succeed before the roll-back.
    let feature = ChamferFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.edges().unwrap(), Some(&[][..]));
    assert_eq!(
        feature.chamfer_type().unwrap(),
        ChamferTypes::EqualDistanceChamferType
    );
    // The legacy chain flag reads the stored input flag (U-CH2: true).
    assert!(feature.is_tangent_chain().unwrap());
    // The feature-side edge-set adders are gated (§8.3 **[RB]**): code 3
    // before the roll-back, true after.
    assert_eq!(
        ChamferEdgeSets::add_equal_distance_edge_set(
            &mut comp,
            id,
            Vec::new(),
            &ValueInput::Real(2.0),
            true
        )
        .unwrap_err()
        .code(),
        FeatureErrorCode::BadApiCallError
    );
    comp.roll_to(id).unwrap();
    assert!(
        ChamferEdgeSets::add_equal_distance_edge_set(
            &mut comp,
            id,
            Vec::new(),
            &ValueInput::Real(2.0),
            true
        )
        .unwrap()
    );
}

/// CF-56: a Profile collection is accepted unconditionally — the model stores
/// the collection and runs no geometric adjacency test at add.
#[test]
#[ignore = "needs differential confirmation"]
fn loft_profile_collection_contiguity() {
    use cw_features::loft::{LoftFeatures, LoftSectionEntity};

    let mut comp = Component::new();
    // Two profiles that the oracle would know do NOT touch: the model still
    // accepts the collection (no geometric check at this layer).
    let first = comp.add_profile(circle_geometry());
    let second = comp.add_profile(circle_geometry());
    let third = comp.add_profile(circle_geometry());
    let mut input = LoftFeatures::create_input(FeatureOperations::NewBodyFeatureOperation);
    input
        .loft_sections_mut()
        .add(LoftSectionEntity::ProfileCollection(vec![first, second]))
        .unwrap();
    input
        .loft_sections_mut()
        .add(LoftSectionEntity::Profile(third))
        .unwrap();
    let _id = LoftFeatures::add(&mut comp, &input).unwrap();
    let feature = LoftFeatures::new(&comp).item(0).unwrap();
    assert!(feature.state().is_some());
    assert_eq!(feature.loft_sections().unwrap().count(), 2);
    assert_eq!(
        feature
            .loft_sections()
            .unwrap()
            .item(0)
            .unwrap()
            .entity()
            .map(|e| e.kind()),
        Some("ProfileCollection")
    );
}

/// CF-57: the four §24.6 loft role parameters keep the "0" placeholder
/// expressions after `add` (the map settles the roles, not the values).
#[test]
#[ignore = "needs differential confirmation"]
fn loft_role_parameter_expressions() {
    use cw_features::loft::{LoftFeatures, LoftSectionEntity};

    let mut comp = Component::new();
    let first = comp.add_profile(circle_geometry());
    let second = comp.add_profile(circle_geometry());
    let mut input = LoftFeatures::create_input(FeatureOperations::NewBodyFeatureOperation);
    input
        .loft_sections_mut()
        .add(LoftSectionEntity::Profile(first))
        .unwrap();
    input
        .loft_sections_mut()
        .add(LoftSectionEntity::Profile(second))
        .unwrap();
    let _id = LoftFeatures::add(&mut comp, &input).unwrap();
    let state = LoftFeatures::new(&comp).item(0).unwrap().state().unwrap();
    let roles: Vec<String> = state
        .param_ids()
        .iter()
        .map(|pid| comp.param(*pid).unwrap().role().to_owned())
        .collect();
    assert_eq!(
        roles,
        vec![
            "Start Weight",
            "Start TakeOff Angle",
            "End Weight",
            "End TakeOff Angle"
        ]
    );
    for pid in state.param_ids() {
        assert_eq!(comp.param(*pid).unwrap().expression(), "0");
    }
}

/// CF-58: the `endCondition` getter is ungated (the crate models gates on
/// setters only) — it reads the stored state, applying only the settled
/// first/last-of-open-loft null rule.
#[test]
#[ignore = "needs differential confirmation"]
fn loft_end_condition_getter_gating() {
    use cw_features::loft::{LoftFeatures, LoftSectionEntity, LoftSections};

    let mut comp = Component::new();
    let first = comp.add_profile(circle_geometry());
    let second = comp.add_profile(circle_geometry());
    let mut input = LoftFeatures::create_input(FeatureOperations::NewBodyFeatureOperation);
    input
        .loft_sections_mut()
        .add(LoftSectionEntity::Profile(first))
        .unwrap();
    input
        .loft_sections_mut()
        .add(LoftSectionEntity::Profile(second))
        .unwrap();
    let id = LoftFeatures::add(&mut comp, &input).unwrap();
    // The design is NOT rolled back to the loft: the setter gate fails code 3,
    // but the read path still returns the stored state (ungated).
    assert!(LoftSections::set_free_end_condition(&mut comp, id, 0).is_err());
    let feature = LoftFeatures::new(&comp).item(0).unwrap();
    assert!(feature.loft_sections().is_some());
    assert!(
        feature
            .loft_sections()
            .unwrap()
            .item(0)
            .unwrap()
            .end_condition()
            .is_some()
    );
}

/// CF-59: the cell generation is a placeholder — one cell per tool, no cell
/// bodies; `add` triggers generation when the input never enumerated cells.
#[test]
#[ignore = "needs differential confirmation"]
fn boundary_fill_cell_generation_placeholder() {
    use cw_features::boundary_fill::{BoundaryFillFeatures, BoundaryFillTool};
    use cw_features::extrude::FeatureOperations;
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let tools = vec![
        BoundaryFillTool::BRepBody(BodyId::new(0)),
        BoundaryFillTool::BRepBody(BodyId::new(1)),
    ];
    let mut input =
        BoundaryFillFeatures::create_input(tools, FeatureOperations::NewBodyFeatureOperation);
    // Lazy generation: counting the cells rebuilds the list (one cell per tool).
    assert_eq!(input.b_rep_cells().count().unwrap(), 2);
    let cell = input.b_rep_cells().item(0).unwrap();
    assert_eq!(cell.source_tools().len(), 1);
    assert_eq!(cell.cell_body(), None);
    // `add` without a prior enumeration also generates (unsettled).
    let mut fresh = BoundaryFillFeatures::create_input(
        vec![BoundaryFillTool::BRepBody(BodyId::new(2))],
        FeatureOperations::NewBodyFeatureOperation,
    );
    assert!(fresh.cells().is_none());
    let id = cw_features::add_boundary_fill(&mut comp, &mut fresh).unwrap();
    assert_eq!(comp.boundary_fill_state(id).unwrap().cells().len(), 1);
}

/// CF-60: freshly generated cells default to unselected (the silent path).
#[test]
#[ignore = "needs differential confirmation"]
fn boundary_fill_default_cell_selection() {
    use cw_features::boundary_fill::{BoundaryFillFeatures, BoundaryFillTool};
    use cw_features::extrude::FeatureOperations;
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let mut input = BoundaryFillFeatures::create_input(
        vec![BoundaryFillTool::BRepBody(BodyId::new(0))],
        FeatureOperations::NewBodyFeatureOperation,
    );
    assert_eq!(input.b_rep_cells().count().unwrap(), 1);
    assert!(!input.b_rep_cells().item(0).unwrap().is_selected());
    let id = cw_features::add_boundary_fill(&mut comp, &mut input).unwrap();
    assert!(!comp.boundary_fill_state(id).unwrap().cells()[0].is_selected());
}

/// CF-61: `applyCellChanges` with nothing pending throws code 3 (the modeled
/// code for the settled failure site).
#[test]
#[ignore = "needs differential confirmation"]
fn apply_cell_changes_nothing_pending() {
    use cw_features::boundary_fill::{BoundaryFillFeature, BoundaryFillFeatures, BoundaryFillTool};
    use cw_features::extrude::FeatureOperations;
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let mut input = BoundaryFillFeatures::create_input(
        vec![BoundaryFillTool::BRepBody(BodyId::new(0))],
        FeatureOperations::NewBodyFeatureOperation,
    );
    input.b_rep_cells().count().unwrap();
    let id = cw_features::add_boundary_fill(&mut comp, &mut input).unwrap();
    comp.roll_to(id).unwrap();
    let err = BoundaryFillFeature::apply_cell_changes(&mut comp, id).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// CF-62: the pipe's `sectionType` reads back Circular on a fresh pipe (the
/// constructor zero-inits the field the getter reads).
#[test]
#[ignore = "needs differential confirmation"]
fn pipe_section_type_default() {
    use cw_features::pipe::{PipeFeatureInput, PipeFeatures, PipeSectionTypes};
    use cw_features::{Component, add_pipe};

    let mut comp = Component::new();
    let mut input = PipeFeatureInput::new();
    let id = add_pipe(&mut comp, &mut input).unwrap();
    let pipe = PipeFeatures::new(&comp).item(0).unwrap();
    assert_eq!(pipe.id(), id);
    assert_eq!(pipe.section_type(), Some(PipeSectionTypes::Circular));
}

/// CF-63: the open-path pipe's `distanceTwo` getter reads back null
/// (header-stated, not traced); the constructor's stored 0.0 stays in the
/// state.
#[test]
#[ignore = "needs differential confirmation"]
fn pipe_distance_two_open_path_null() {
    use cw_features::pipe::{PipeFeatureInput, PipeFeatures};
    use cw_features::{Component, add_pipe};

    let mut comp = Component::new();
    let mut input = PipeFeatureInput::new();
    let id = add_pipe(&mut comp, &mut input).unwrap();
    let pipe = PipeFeatures::new(&comp).item(0).unwrap();
    assert_eq!(pipe.id(), id);
    // The default path is open: distanceTwo reads back null.
    assert!(pipe.distance_two().is_none());
    // distanceOne keeps its 1.0 default.
    assert_eq!(pipe.distance_one().unwrap().expression(), "1");
}

/// CF-64: unset and empty participantBodies are alike (zero participants,
/// identical cuts, §22.1 items 42/51); the model stores a plain vector.
#[test]
#[ignore = "needs differential confirmation"]
fn pipe_participant_bodies_null_trigger() {
    use cw_features::pipe::{PipeFeatureInput, PipeFeatures};
    use cw_features::{Component, add_pipe};

    let mut comp = Component::new();
    let mut unset = PipeFeatureInput::new();
    let id1 = add_pipe(&mut comp, &mut unset).unwrap();
    let mut empty = PipeFeatureInput::new();
    empty.set_participant_bodies(vec![]);
    let id2 = add_pipe(&mut comp, &mut empty).unwrap();
    // Both read back the empty vector; the null trigger is unsettled.
    comp.roll_to(id1).unwrap();
    let b1 = PipeFeatures::new(&comp)
        .item(0)
        .unwrap()
        .participant_bodies()
        .unwrap()
        .to_vec();
    comp.roll_to(id2).unwrap();
    let b2 = PipeFeatures::new(&comp)
        .item(1)
        .unwrap()
        .participant_bodies()
        .unwrap()
        .to_vec();
    assert!(b1.is_empty());
    assert!(b2.is_empty());
}

/// CF-65: Pipe's default-name key is provisional ("FeaturePipe", the Revolve
/// precedent); the display name is "Pipe" plus a per-class running number.
#[test]
#[ignore = "needs differential confirmation"]
fn pipe_default_name_key() {
    use cw_features::pipe::PipeFeatureInput;
    use cw_features::{Component, FeatureClass, add_pipe};

    assert_eq!(FeatureClass::Pipe.default_name_key(), "FeaturePipe");
    let mut comp = Component::new();
    let mut input = PipeFeatureInput::new();
    let id = add_pipe(&mut comp, &mut input).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "Pipe1");
}

/// CF-66: §12.1's header states distanceTwo is "0 if the path is closed", but
/// the constructor stores 1.0 and the §22.1 fixtures retained 1; the model
/// stores 1.0 on the constructor evidence.
#[test]
#[ignore = "needs differential confirmation"]
fn sweep_distance_two_header_conflict() {
    use cw_features::sweep::{SweepFeatureInput, SweepFeatures};
    use cw_features::{Component, add_sweep};

    let mut comp = Component::new();
    let mut input = SweepFeatureInput::new();
    let id = add_sweep(&mut comp, &mut input).unwrap();
    let sweep = SweepFeatures::new(&comp).item(0).unwrap();
    assert_eq!(sweep.id(), id);
    // The stored default is 1.0 (the constructor evidence), not the header's 0.
    // (The differential test exercises a closed path; the crate has no public
    // SketchCurveId constructor yet, so this pin uses the default empty path.)
    assert_eq!(sweep.distance_two().unwrap().expression(), "1");
}

/// CF-67: the constructor writes 1 to the isDirectionFlipped byte (round 1
/// guessed false); the model stores true on the constructor evidence.
#[test]
#[ignore = "needs differential confirmation"]
fn sweep_direction_flipped_default() {
    use cw_features::sweep::{SweepFeatureInput, SweepFeatures};
    use cw_features::{Component, add_sweep};

    let mut comp = Component::new();
    let mut input = SweepFeatureInput::new();
    let id = add_sweep(&mut comp, &mut input).unwrap();
    // The reader is gated: roll to the feature first.
    comp.roll_to(id).unwrap();
    let sweep = SweepFeatures::new(&comp).item(0).unwrap();
    assert_eq!(sweep.id(), id);
    assert!(sweep.is_direction_flipped().unwrap());
}

/// CF-68: Sweep's default-name key is provisional ("FeatureSweep", the Revolve
/// precedent); the display name is "Sweep" plus a per-class running number.
#[test]
#[ignore = "needs differential confirmation"]
fn sweep_default_name_key() {
    use cw_features::sweep::SweepFeatureInput;
    use cw_features::{Component, FeatureClass, add_sweep};

    assert_eq!(FeatureClass::Sweep.default_name_key(), "FeatureSweep");
    let mut comp = Component::new();
    let mut input = SweepFeatureInput::new();
    let id = add_sweep(&mut comp, &mut input).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "Sweep1");
}

/// CF-69: the Pipe and Sweep feature-side ModelParameter role names are
/// provisional (neither section states them); the model uses the
/// member-index-order placeholders.
#[test]
#[ignore = "needs differential confirmation"]
fn pipe_sweep_parameter_roles_provisional() {
    use cw_features::pipe::{PipeFeatureInput, PipeFeatures};
    use cw_features::sweep::SweepFeatureInput;
    use cw_features::{Component, add_pipe, add_sweep};

    let mut comp = Component::new();
    let mut pipe_input = PipeFeatureInput::new();
    let pipe_id = add_pipe(&mut comp, &mut pipe_input).unwrap();
    let mut sweep_input = SweepFeatureInput::new();
    let sweep_id = add_sweep(&mut comp, &mut sweep_input).unwrap();
    assert_eq!(PipeFeatures::new(&comp).count(), 1);
    assert_eq!(comp.feature(pipe_id).unwrap().name(), "Pipe1");
    assert_eq!(comp.feature(sweep_id).unwrap().name(), "Sweep1");
    // The provisional roles, in member-index order.
    let pipe_state = comp.pipe_state(pipe_id).unwrap();
    let roles: Vec<&str> = [
        pipe_state.distance_one(),
        pipe_state.distance_two(),
        pipe_state.section_size(),
        pipe_state.section_thickness(),
    ]
    .iter()
    .map(|pid| comp.param(*pid).unwrap().role())
    .collect();
    assert_eq!(
        roles,
        vec![
            "DistanceOne",
            "DistanceTwo",
            "SectionSize",
            "SectionThickness"
        ]
    );
    let sweep_state = comp.sweep_state(sweep_id).unwrap();
    let roles: Vec<&str> = [
        sweep_state.distance_one(),
        sweep_state.distance_two(),
        sweep_state.taper_angle(),
        sweep_state.twist_angle(),
    ]
    .iter()
    .map(|pid| comp.param(*pid).unwrap().role())
    .collect();
    assert_eq!(
        roles,
        vec!["DistanceOne", "DistanceTwo", "TaperAngle", "TwistAngle"]
    );
}

/// CF-70: SplitBody and SplitFace are not in the §23.3 name-key table; the
/// model follows the Revolve precedent with the provisional keys
/// "FeatureSplitBody"/"FeatureSplitFace" and the provisional display names
/// "Split Body"/"Split Face" with the per-class running numbers.
#[test]
#[ignore = "needs differential confirmation"]
fn split_default_name_keys() {
    use cw_features::split::{SplitBodyFeatures, SplitFaceFeatures, SplitTool, SplitToolSource};
    use cw_features::{Component, FeatureClass, add_split_body, add_split_face};
    use cw_topology::{BodyId, FaceId};

    assert_eq!(
        FeatureClass::SplitBody.default_name_key(),
        "FeatureSplitBody"
    );
    assert_eq!(
        FeatureClass::SplitFace.default_name_key(),
        "FeatureSplitFace"
    );
    let mut comp = Component::new();
    let tool = SplitToolSource::Entity(SplitTool::BRepBody(BodyId::new(1)));
    let mut body_input = SplitBodyFeatures::create_input(vec![BodyId::new(0)], tool.clone(), false);
    let body_id = add_split_body(&mut comp, &mut body_input).unwrap();
    assert_eq!(comp.feature(body_id).unwrap().name(), "Split Body1");
    let mut face_input = SplitFaceFeatures::create_input(vec![FaceId::new(0)], tool, false);
    let face_id = add_split_face(&mut comp, &mut face_input).unwrap();
    assert_eq!(comp.feature(face_id).unwrap().name(), "Split Face1");
}

/// CF-71: §10.2/§10.3 attach "needs rollTo" to the `splittingTool` getters,
/// but the §21.1d gate list omits them; the model gates them (code 3 outside
/// the roll-back).
#[test]
#[ignore = "needs differential confirmation"]
fn split_splitting_tool_getter_gating() {
    use cw_features::split::{SplitBodyFeatures, SplitFaceFeatures, SplitTool, SplitToolSource};
    use cw_features::{Component, add_split_body, add_split_face};
    use cw_topology::{BodyId, FaceId};

    let mut comp = Component::new();
    let tool = SplitToolSource::Entity(SplitTool::BRepBody(BodyId::new(1)));
    let mut body_input = SplitBodyFeatures::create_input(vec![BodyId::new(0)], tool.clone(), false);
    let body_id = add_split_body(&mut comp, &mut body_input).unwrap();
    // Without roll-back: the model gates the getter (code 3).
    assert!(
        SplitBodyFeatures::new(&comp)
            .item(0)
            .unwrap()
            .splitting_tool()
            .is_err()
    );
    // With the marker immediately before the feature: the getter reads
    // through.
    comp.roll_to(body_id).unwrap();
    assert!(
        SplitBodyFeatures::new(&comp)
            .item(0)
            .unwrap()
            .splitting_tool()
            .is_ok()
    );

    let mut face_comp = Component::new();
    let mut face_input = SplitFaceFeatures::create_input(vec![FaceId::new(0)], tool, false);
    let face_id = add_split_face(&mut face_comp, &mut face_input).unwrap();
    assert!(
        SplitFaceFeatures::new(&face_comp)
            .item(0)
            .unwrap()
            .splitting_tool()
            .is_err()
    );
    face_comp.roll_to(face_id).unwrap();
    assert!(
        SplitFaceFeatures::new(&face_comp)
            .item(0)
            .unwrap()
            .splitting_tool()
            .is_ok()
    );
}

/// CF-72: an empty ObjectCollection splitting tool at SplitFace `add` is
/// unsettled (the ground truth is silent); the model rejects it with code 3.
#[test]
#[ignore = "needs differential confirmation"]
fn split_empty_collection_tool_code_3() {
    use cw_features::split::{SplitFaceFeatures, SplitToolSource};
    use cw_features::{Component, FeatureErrorCode, add_split_face};
    use cw_topology::{BodyId, FaceId};

    let mut comp = Component::new();
    let tool = SplitToolSource::Collection(Vec::new());
    let mut input = SplitFaceFeatures::create_input(vec![FaceId::new(0)], tool, false);
    let err = add_split_face(&mut comp, &mut input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(SplitFaceFeatures::new(&comp).count(), 0);
    // The single-entity form is unaffected by the empty-collection rule.
    let mut input = SplitFaceFeatures::create_input(
        vec![FaceId::new(0)],
        SplitToolSource::Entity(cw_features::split::SplitTool::BRepBody(BodyId::new(1))),
        false,
    );
    add_split_face(&mut comp, &mut input).unwrap();
}

/// CF-73: §22.1 records that a circular edge and a cylinder face failed
/// SplitFace `add` with code 3 (the alongVector direction must be straight
/// or flat); the check needs the geometry kernel, so the model layer stores
/// the typed direction and runs no geometry check.
#[test]
#[ignore = "needs differential confirmation"]
fn split_direction_geometry_check_unmodelled() {
    use cw_features::split::{
        SplitFaceDirection, SplitFaceFeatures, SplitFaceSplitTypes, SplitTool, SplitToolSource,
    };
    use cw_features::{Component, add_split_face};
    use cw_topology::{BodyId, EdgeId, FaceId};

    let mut comp = Component::new();
    // A direction entity the geometry kernel would reject (a circular edge,
    // §22.1) is stored without a geometry check at the model layer.
    let mut input = SplitFaceFeatures::create_input(
        vec![FaceId::new(0)],
        SplitToolSource::Entity(SplitTool::BRepBody(BodyId::new(1))),
        false,
    );
    input
        .set_along_vector_split_type(SplitFaceDirection::BRepEdge(EdgeId::new(0)))
        .unwrap();
    let id = add_split_face(&mut comp, &mut input).unwrap();
    comp.roll_to(id).unwrap();
    let feature = SplitFaceFeatures::new(&comp).item(0).unwrap();
    assert_eq!(
        feature.split_type(),
        Some(SplitFaceSplitTypes::AlongVectorSplitType)
    );
    assert_eq!(
        feature.direction_entity(),
        Some(&SplitFaceDirection::BRepEdge(EdgeId::new(0)))
    );
}

/// CF-74: §10's prose says "one or more tool bodies" but the settled list
/// fixes only the null checks; the ground truth is silent on an empty
/// (non-null) collection, and the model accepts it.
#[test]
#[ignore = "needs differential confirmation"]
fn combine_empty_tool_collection_accepted() {
    use cw_features::combine::CombineFeatures;
    use cw_features::{Component, add_combine};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let mut input = CombineFeatures::create_input(BodyId::new(0), Vec::new());
    // createInput accepts the empty collection (the null checks are the only
    // settled failures).
    let id = add_combine(&mut comp, &mut input).unwrap().unwrap();
    assert_eq!(CombineFeatures::new(&comp).count(), 1);
    comp.roll_to(id).unwrap();
    let feature = CombineFeatures::new(&comp).item(0).unwrap().unwrap();
    assert_eq!(feature.id(), id);
    assert!(feature.tool_bodies().unwrap().is_empty());
}

/// CF-75: §10 marks `isNewComponent` "Not supported inside a base feature",
/// but the base-feature edit state (§1.4) has no model at this layer (the
/// CF-20 precedent) and §10 records no check at add: the flag is copied into
/// the request unchecked.
#[test]
#[ignore = "needs differential confirmation"]
fn combine_is_new_component_base_feature_unmodelled() {
    use cw_features::combine::CombineFeatures;
    use cw_features::{Component, add_combine};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let mut input = CombineFeatures::create_input(BodyId::new(0), vec![BodyId::new(1)]);
    input.set_is_new_component(true);
    // The model accepts the flag; the base-feature-edit constraint has no
    // surface to run on at this layer.
    let id = add_combine(&mut comp, &mut input).unwrap().unwrap();
    let feature = CombineFeatures::new(&comp).item(0).unwrap().unwrap();
    assert_eq!(feature.is_new_component(), Some(true));
    assert_eq!(feature.id(), id);
}

/// CF-76: the loft family has no compute seam — `LoftFeatures::add` records
/// the settled state but the compute layer models no loft (the CF-47
/// fillet/chamfer precedent); the handle-only state cannot resolve the
/// sections to geometry.
#[test]
#[ignore = "needs differential confirmation"]
fn loft_has_no_compute() {
    use cw_features::loft::{LoftFeatures, LoftSectionEntity};

    let mut comp = Component::new();
    let first = comp.add_profile(circle_geometry());
    let second = comp.add_profile(circle_geometry());
    let mut input = LoftFeatures::create_input(FeatureOperations::NewBodyFeatureOperation);
    input
        .loft_sections_mut()
        .add(LoftSectionEntity::Profile(first))
        .unwrap();
    input
        .loft_sections_mut()
        .add(LoftSectionEntity::Profile(second))
        .unwrap();
    let id = LoftFeatures::add(&mut comp, &input).unwrap();
    comp.roll_to(id).unwrap();
    assert!(
        comp.computed(id).is_none(),
        "the compute layer models no loft"
    );
}

/// CF-77: sweep and pipe have no compute seam — creation records the path and
/// profile state but the compute layer models neither family (the CF-47
/// precedent); the handle-only path carries no geometry.
#[test]
#[ignore = "needs differential confirmation"]
fn sweep_and_pipe_have_no_compute() {
    use cw_features::loft::{Path, PathEntity};
    use cw_features::pipe::PipeFeatures;
    use cw_features::sweep::SweepFeatureInput;
    use cw_features::{add_pipe, add_sweep};
    use cw_topology::EdgeId;

    let mut comp = Component::new();
    let path = Path::from_entities(vec![PathEntity::BRepEdge(EdgeId::new(0))]);
    // Sweep: the default input plus the path (the creation runs no profile
    // geometry check at this layer).
    let mut sweep_input = SweepFeatureInput::new();
    sweep_input.set_path(path.clone());
    let sweep_id = add_sweep(&mut comp, &mut sweep_input).unwrap();
    comp.roll_to(sweep_id).unwrap();
    assert!(
        comp.computed(sweep_id).is_none(),
        "the compute layer models no sweep"
    );
    // Pipe: the path-only input.
    let mut pipe_input =
        PipeFeatures::create_input(path, FeatureOperations::NewBodyFeatureOperation);
    let pipe_id = add_pipe(&mut comp, &mut pipe_input).unwrap();
    comp.roll_to(pipe_id).unwrap();
    assert!(
        comp.computed(pipe_id).is_none(),
        "the compute layer models no pipe"
    );
}

/// CF-78: boundary fill has no compute seam — the creation records the tools
/// and the placeholder cells but the compute layer models no cell-based fill
/// (the CF-47 precedent); the handle-only tools carry no geometry.
#[test]
#[ignore = "needs differential confirmation"]
fn boundary_fill_has_no_compute() {
    use cw_features::add_boundary_fill;
    use cw_features::boundary_fill::{BoundaryFillFeatures, BoundaryFillTool};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let mut input = BoundaryFillFeatures::create_input(
        vec![BoundaryFillTool::BRepBody(BodyId::new(0))],
        FeatureOperations::NewBodyFeatureOperation,
    );
    let id = add_boundary_fill(&mut comp, &mut input).unwrap();
    comp.roll_to(id).unwrap();
    assert!(
        comp.computed(id).is_none(),
        "the compute layer models no boundary fill"
    );
}

/// CF-79: split and combine have no compute seam — creation records the
/// target/tool body handles but the compute layer models neither family (the
/// CF-47 precedent); the kernel boolean operations resolve full BRep bodies
/// that the handle-only state cannot supply.
#[test]
#[ignore = "needs differential confirmation"]
fn split_and_combine_have_no_compute() {
    use cw_features::combine::CombineFeatures;
    use cw_features::split::{SplitBodyFeatures, SplitTool, SplitToolSource};
    use cw_features::{add_combine, add_split_body};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let tool = SplitToolSource::Entity(SplitTool::BRepBody(BodyId::new(1)));
    let mut split_input = SplitBodyFeatures::create_input(vec![BodyId::new(0)], tool, false);
    let split_id = add_split_body(&mut comp, &mut split_input).unwrap();
    comp.roll_to(split_id).unwrap();
    assert!(
        comp.computed(split_id).is_none(),
        "the compute layer models no split"
    );
    let mut combine_input = CombineFeatures::create_input(BodyId::new(0), vec![BodyId::new(1)]);
    let combine_id = add_combine(&mut comp, &mut combine_input).unwrap().unwrap();
    comp.roll_to(combine_id).unwrap();
    assert!(
        comp.computed(combine_id).is_none(),
        "the compute layer models no combine"
    );
}

/// CF-80: combine `itemByName` was not read in §10; the model applies the
/// §24.7 general rule — the first exact case-sensitive match in creation
/// order, an unknown name `None` without an error.
#[test]
#[ignore = "needs differential confirmation"]
fn combine_item_by_name_unread() {
    use cw_features::combine::CombineFeatures;
    use cw_features::{Component, add_combine};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let mut input = CombineFeatures::create_input(BodyId::new(0), vec![BodyId::new(1)]);
    let id = add_combine(&mut comp, &mut input).unwrap().unwrap();
    // The settled §23.3 key "FeatureCombine" gives the display name "Combine1".
    assert_eq!(comp.feature(id).unwrap().name(), "Combine1");
    // The model's itemByName: an exact match finds it; an unknown name and an
    // empty name are None without an error (the §24.7 general rule; §10 "was
    // not read").
    let combines = CombineFeatures::new(&comp);
    assert_eq!(combines.item_by_name("Combine1").map(|f| f.id()), Some(id));
    assert!(combines.item_by_name("Combine2").is_none());
    assert!(combines.item_by_name("").is_none());
}

/// CF-81: the circular-pattern role-parameter order is unsettled; the model
/// allocates `countU` (the shared pattern base data) first, then `TotalAngle`
/// (the circular-pattern data).
#[test]
#[ignore = "needs differential confirmation"]
fn circular_pattern_role_order() {
    use cw_features::circular_pattern::{
        CircularPatternEntity, CircularPatternFeatures, PatternAxis,
    };
    use cw_features::{Component, add_circular_pattern};
    use cw_topology::{BodyId, EdgeId};

    let mut comp = Component::new();
    let mut input = CircularPatternFeatures::create_input(
        vec![CircularPatternEntity::BRepBody(BodyId::new(0))],
        PatternAxis::BRepEdge(EdgeId::new(1)),
    )
    .unwrap();
    input.set_quantity(ValueInput::Real(3.0)).unwrap();
    let id = add_circular_pattern(&mut comp, &input).unwrap();
    let roles: Vec<&str> = comp
        .feature(id)
        .unwrap()
        .parameters()
        .iter()
        .filter_map(|pid| comp.param(*pid))
        .map(ModelParameter::role)
        .collect();
    // The modeled order: countU, then TotalAngle.
    assert_eq!(roles, vec!["countU", "TotalAngle"]);
}

/// CF-82: the expression-to-integer rounding for the circular-pattern quantity
/// is unsettled; the model evaluates the expression through the shared units
/// evaluator and applies the same integer cast as the real path (truncation).
#[test]
#[ignore = "needs differential confirmation"]
fn circular_pattern_expression_rounding() {
    use cw_features::circular_pattern::{
        CircularPatternEntity, CircularPatternFeatures, PatternAxis,
    };
    use cw_features::{Component, add_circular_pattern};
    use cw_topology::{BodyId, EdgeId};

    let mut comp = Component::new();
    let mut input = CircularPatternFeatures::create_input(
        vec![CircularPatternEntity::BRepBody(BodyId::new(0))],
        PatternAxis::BRepEdge(EdgeId::new(1)),
    )
    .unwrap();
    input
        .set_quantity(ValueInput::Expression("3.7".to_owned()))
        .unwrap();
    let id = add_circular_pattern(&mut comp, &input).unwrap();
    // The modelled state: "3.7" evaluates through the shared evaluator and the
    // integer cast truncates it to 3 — the same settled reading as a real
    // quantity.
    let state = comp.circular_pattern_state(id).unwrap();
    assert_eq!(state.quantity(), 3);

    // The open question (differential confirmation): whether the original's
    // evaluateValueToInt truncates, rounds to nearest, or rejects a
    // non-integer expression result for the circular-pattern quantity.
}

/// CF-83: count 0 and 1 are not rejected by the compute routine (§9.2); what
/// the kernel then produces is unsettled — the model produces no element
/// angles.
#[test]
#[ignore = "needs differential confirmation"]
fn circular_pattern_count_zero_one_kernel() {
    use cw_features::circular_pattern::{
        CircularPatternEntity, CircularPatternFeatures, PatternAxis, compute_circular_pattern,
    };
    use cw_features::{Component, ValueInput, add_circular_pattern};
    use cw_topology::{BodyId, EdgeId};

    let mut comp = Component::new();
    let mut input = CircularPatternFeatures::create_input(
        vec![CircularPatternEntity::BRepBody(BodyId::new(0))],
        PatternAxis::BRepEdge(EdgeId::new(1)),
    )
    .unwrap();
    input.set_quantity(ValueInput::Real(1.0)).unwrap();
    let id = add_circular_pattern(&mut comp, &input).unwrap();
    let compute = compute_circular_pattern(&comp, id, 300).unwrap();
    assert_eq!(compute.quantity, 1);
    assert!(compute.element_angles.is_empty());
}

/// CF-84: the direct-modeling `resultFeatures` sub-feature collection
/// (every sub-feature of the pattern) is kernel output and not modelled at
/// this layer — a direct design reads `None` here.
#[test]
#[ignore = "needs differential confirmation"]
fn direct_result_features_unmodelled() {
    use cw_features::circular_pattern::{
        CircularPatternEntity, CircularPatternFeatures, PatternAxis,
    };
    use cw_features::{Component, add_circular_pattern};
    use cw_topology::{BodyId, EdgeId};

    let mut comp = Component::new_direct();
    let input = CircularPatternFeatures::create_input(
        vec![CircularPatternEntity::BRepBody(BodyId::new(0))],
        PatternAxis::BRepEdge(EdgeId::new(1)),
    )
    .unwrap();
    add_circular_pattern(&mut comp, &input).unwrap();
    let features = CircularPatternFeatures::new(&comp);
    assert!(features.item(0).unwrap().result_features().is_none());
}

/// CF-85: §9.1 settles the null entity collection failing with code 3; the
/// behaviour for an empty (non-null) collection was not read — the model
/// rejects it with code 3 as an invalid argument.
#[test]
#[ignore = "needs differential confirmation"]
fn circular_pattern_empty_entity_collection() {
    use cw_features::FeatureErrorCode;
    use cw_features::circular_pattern::{CircularPatternFeatures, PatternAxis};
    use cw_topology::EdgeId;

    let axis = PatternAxis::BRepEdge(EdgeId::new(0));
    let err = CircularPatternFeatures::create_input(Vec::new(), axis).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// CF-86: §11.2 declares `setSingleAngle`/`setTwoAngles` with a `-> bool`
/// return, but the success value was not read — the model returns `true` on
/// success.
#[test]
#[ignore = "needs differential confirmation"]
fn draft_angle_setter_success_return() {
    use cw_features::draft::{DraftFeature, DraftFeatures, DraftPlane};
    use cw_features::{Component, ValueInput, add_draft};
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let mut input = DraftFeatures::create_input(
        vec![FaceId::new(0)],
        DraftPlane::BRepFace(FaceId::new(1)),
        true,
    );
    // The model returns true on a successful setSingleAngle.
    assert!(
        input
            .set_single_angle(false, Some(ValueInput::Real(5.0)))
            .unwrap()
    );
    // The model returns true on a successful setTwoAngles.
    assert!(
        input
            .set_two_angles(Some(ValueInput::Real(3.0)), Some(ValueInput::Real(7.0)))
            .unwrap()
    );
    let id = add_draft(&mut comp, &input).unwrap();
    comp.roll_to(id).unwrap();
    // The feature-side setters follow the same `-> bool` shape.
    assert!(
        DraftFeature::set_single_angle(&mut comp, id, false, Some(ValueInput::Real(5.0))).unwrap()
    );
}

/// CF-87: §24.6 settles the draft role order `Angle1`, `Angle2`, but whether
/// the two role parameters exist for a draft created **without any angle** was
/// not read — the model allocates both for every draft.
#[test]
#[ignore = "needs differential confirmation"]
fn draft_role_params_without_angle() {
    use cw_features::draft::{DraftFeatures, DraftPlane};
    use cw_features::{Component, add_draft};
    use cw_topology::FaceId;

    let mut comp = Component::new();
    // An input with no angle set at all (§11.2: add does not fail).
    let input = DraftFeatures::create_input(
        vec![FaceId::new(0)],
        DraftPlane::BRepFace(FaceId::new(1)),
        true,
    );
    let id = add_draft(&mut comp, &input).unwrap();
    let feature = DraftFeatures::new(&comp).item(0).unwrap();
    // The model allocates both role parameters (Angle1, Angle2) for every
    // draft, including the angle-less one.
    assert_eq!(feature.feature().unwrap().parameters().len(), 2);
    assert_eq!(id, feature.id());
}

/// CF-88: §11.2 settles that `add` without any angle does not fail and that
/// both request angles start at 0.0, but what the compute reports for the
/// angle-less draft is a harness item — the model settles the request side
/// (one side) and the unset angles only.
#[test]
#[ignore = "needs differential confirmation"]
fn draft_add_without_angle() {
    use cw_features::draft::{DraftFeatures, DraftPlane, DraftRequestSides};
    use cw_features::{Component, add_draft};
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let input = DraftFeatures::create_input(
        vec![FaceId::new(0)],
        DraftPlane::BRepFace(FaceId::new(1)),
        true,
    );
    let id = add_draft(&mut comp, &input).unwrap();
    let feature = DraftFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.id(), id);
    // The request side is one side (no two-angles flag, not symmetric).
    assert_eq!(feature.request_sides(), Some(DraftRequestSides::OneSide));
    // The draftDefinition is an Angle extent (single angle, not symmetric).
    use cw_features::ExtentKindData;
    match feature.draft_definition().unwrap().kind() {
        ExtentKindData::Angle { symmetric, .. } => assert!(!symmetric),
        other => panic!("expected Angle, got {other:?}"),
    }
}

/// CF-89: §11.1 accepts a BRepFace as the pull plane only when planar, but
/// planarity is a kernel property this layer cannot read — the model accepts
/// any face at the type check.
#[test]
#[ignore = "needs differential confirmation"]
fn draft_face_planarity_unmodelled() {
    use cw_features::draft::{DraftFeatures, DraftPlane};
    use cw_topology::FaceId;

    // Any face passes the plane type check at this layer; planarity is not
    // modelled.
    let input = DraftFeatures::create_input(
        vec![FaceId::new(0)],
        DraftPlane::BRepFace(FaceId::new(1)),
        true,
    );
    assert_eq!(input.input_faces(), &[FaceId::new(0)][..]);
    assert_eq!(input.plane(), Some(DraftPlane::BRepFace(FaceId::new(1))));
}

/// CF-90: §12.1 requires the emboss profiles to be all co-planar, but
/// co-planarity is a kernel property this layer cannot read — the model
/// accepts any profile reference at the type check.
#[test]
#[ignore = "needs differential confirmation"]
fn emboss_profiles_coplanarity_unmodelled() {
    use cw_features::extrude::{ProfileGeometry, ProfileShape};
    use cw_features::{Component, EmbossFeatures};
    use cw_math::{Point3, Vector3};

    let mut comp = Component::new();
    let geometry = ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Circle {
            center: Point3::ORIGIN,
            radius: 1.0,
        },
    };
    let p1 = comp.add_profile(geometry.clone());
    let p2 = comp.add_profile(geometry);
    // Any two profiles pass the type check; co-planarity is not modelled.
    let input = EmbossFeatures::create_input(
        vec![p1, p2],
        Vec::new(),
        cw_features::extent::ValueInput::Real(0.2),
    );
    assert_eq!(input.profiles(), &[p1, p2][..]);
}

/// CF-91: §12.2 requires the emboss input faces to be all on the same body and
/// §24.7 lists "input faces that are not connected" as a failure, but both are
/// kernel properties this layer cannot read — the model accepts any face
/// reference.
#[test]
#[ignore = "needs differential confirmation"]
fn emboss_input_faces_same_body_unmodelled() {
    use cw_features::extrude::{ProfileGeometry, ProfileShape};
    use cw_features::{Component, EmbossFeatures};
    use cw_math::{Point3, Vector3};
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let geometry = ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Circle {
            center: Point3::ORIGIN,
            radius: 1.0,
        },
    };
    let p = comp.add_profile(geometry);
    // Any faces pass; the same-body/connected rules are not modelled.
    let input = EmbossFeatures::create_input(
        vec![p],
        vec![FaceId::new(0), FaceId::new(1)],
        cw_features::extent::ValueInput::Real(0.2),
    );
    assert_eq!(input.input_faces(), &[FaceId::new(0), FaceId::new(1)][..]);
}

/// CF-92: §24.7's emboss row says `add` reports "a failed creation" as code 3,
/// but what makes the creation fail (the request execution and the geometry
/// kernel) is a harness item: the model's `add` checks only the missing depth.
#[test]
#[ignore = "needs differential confirmation"]
fn emboss_add_creation_failure() {
    use cw_features::extrude::{ProfileGeometry, ProfileShape};
    use cw_features::{Component, EmbossFeatures, add_emboss};
    use cw_math::{Point3, Vector3};

    let mut comp = Component::new();
    let geometry = ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Circle {
            center: Point3::ORIGIN,
            radius: 1.0,
        },
    };
    let p = comp.add_profile(geometry);
    let input = EmbossFeatures::create_input(
        vec![p],
        Vec::new(),
        cw_features::extent::ValueInput::Real(0.2),
    );
    // The model's add succeeds for a structurally valid input; whether the real
    // add fails (and how) is unsettled.
    assert!(add_emboss(&mut comp, &input).is_ok());
}

/// CF-93: §24.7's extend row lists no `add` failure, but the model's `add`
/// rejects a missing distance with code 3 (distance has no default).
#[test]
#[ignore = "needs differential confirmation"]
fn extend_add_without_distance() {
    use cw_features::extend::ExtendFeatureInput;
    use cw_features::{Component, add_extend};
    use cw_topology::EdgeId;

    let mut comp = Component::new();
    // A fresh input carries no distance (it comes from createInput); the
    // model's add then fails with code 3.
    let mut input = ExtendFeatureInput::new();
    input.set_edges(Some(vec![EdgeId::new(0)])).unwrap();
    assert!(add_extend(&mut comp, &input).is_err());
}

/// CF-94: §13 does not give the per-member check order for the extend setters;
/// the model runs the argument checks first, then the gate.
#[test]
#[ignore = "needs differential confirmation"]
fn extend_setter_check_order() {
    use cw_features::extend::{ExtendFeatures, SurfaceExtendTypes};
    use cw_features::{Component, add_extend};
    use cw_topology::EdgeId;

    let mut comp = Component::new();
    let input = ExtendFeatures::create_input(
        vec![EdgeId::new(0)],
        cw_features::extent::ValueInput::Real(0.3),
        SurfaceExtendTypes::NaturalSurfaceExtendType,
    );
    let id = add_extend(&mut comp, &input).unwrap();
    // The marker is at the end. An out-of-range value fails with EnumOutOfRange
    // BEFORE the gate would fail (the modelled order).
    let err =
        cw_features::extend::ExtendFeature::set_extend_type_raw(&mut comp, id, 3).unwrap_err();
    assert!(matches!(
        err,
        cw_features::error::FeatureError::EnumOutOfRange("extendType")
    ));
    // A null edge list fails with NullArgument BEFORE the gate (the modelled
    // order).
    let err = cw_features::extend::ExtendFeature::set_input_entities(&mut comp, id, None, true)
        .unwrap_err();
    assert!(matches!(
        err,
        cw_features::error::FeatureError::NullArgument("edges")
    ));
}

/// CF-95: §13.3's `setInputEntities -> bool` success value is not settled; the
/// model returns true.
#[test]
#[ignore = "needs differential confirmation"]
fn extend_set_input_entities_bool_return() {
    use cw_features::extend::{ExtendFeatures, SurfaceExtendTypes};
    use cw_features::{Component, add_extend};
    use cw_topology::EdgeId;

    let mut comp = Component::new();
    let input = ExtendFeatures::create_input(
        vec![EdgeId::new(0)],
        cw_features::extent::ValueInput::Real(0.3),
        SurfaceExtendTypes::NaturalSurfaceExtendType,
    );
    let id = add_extend(&mut comp, &input).unwrap();
    comp.roll_to(id).unwrap();
    let ok = cw_features::extend::ExtendFeature::set_input_entities(
        &mut comp,
        id,
        Some(vec![EdgeId::new(0), EdgeId::new(1)]),
        true,
    )
    .unwrap();
    // The model returns true; the real success value is unsettled.
    assert!(ok);
}

/// CF-96: §13.1's edge rules (open body, single body, end-point connection,
/// chaining continuity, positive distance for Natural/Tangent) are kernel
/// properties this layer cannot read — the model accepts any edge references
/// and any distance sign.
#[test]
#[ignore = "needs differential confirmation"]
fn extend_edge_rules_unmodelled() {
    use cw_features::extend::{ExtendFeatures, SurfaceExtendTypes};
    use cw_topology::EdgeId;

    // A negative distance on a Natural type passes the model's type check; the
    // positive-distance rule is not modelled.
    let input = ExtendFeatures::create_input(
        vec![EdgeId::new(0)],
        cw_features::extent::ValueInput::Real(-0.3),
        SurfaceExtendTypes::NaturalSurfaceExtendType,
    );
    assert_eq!(input.edges(), &[EdgeId::new(0)][..]);
    assert_eq!(
        input.distance(),
        Some(&cw_features::extent::ValueInput::Real(-0.3))
    );
}

/// CF-97: the mirror stitch-tolerance parameter is allocated with the
/// provisional role `mirrorStitchTolerance`, whether or not `isCombine` is true.
#[test]
#[ignore = "needs differential confirmation"]
fn mirror_stitch_tolerance_role() {
    use cw_features::Component;
    use cw_features::mirror::{MirrorEntity, MirrorFeatures, MirrorPlane};
    use cw_topology::{BodyId, FaceId};

    let mut comp = Component::new();
    let input = MirrorFeatures::create_input(
        vec![MirrorEntity::BRepFace(FaceId::new(0))],
        MirrorPlane::BRepFace(FaceId::new(7)),
    );
    let id = cw_features::add_mirror(&mut comp, &input).unwrap();
    let feature = MirrorFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.id(), id);
    // The parameter exists even though isCombine is false (the default).
    assert!(!input.is_combine());
    assert!(
        feature
            .stitch_tolerance()
            .is_some_and(|p| p.role() == "mirrorStitchTolerance")
    );
    // And a combine mirror carries the same role (no second allocation).
    let mut comp2 = Component::new();
    let mut input2 = MirrorFeatures::create_input(
        vec![MirrorEntity::BRepBody(BodyId::new(0))],
        MirrorPlane::BRepFace(FaceId::new(7)),
    );
    input2.set_is_combine(true);
    let _ = cw_features::add_mirror(&mut comp2, &input2).unwrap();
    let feature2 = MirrorFeatures::new(&comp2).item(0).unwrap();
    assert_eq!(feature2.feature().unwrap().parameters().len(), 1);
}

/// CF-98: the mirror default-name key `FeatureMirror` is provisional (§23.3 has
/// no Mirror key; the Revolve/Split precedent applies) and the display string
/// `Mirror` is the model's guess at the localized value.
#[test]
#[ignore = "needs differential confirmation"]
fn mirror_default_name_key() {
    use cw_features::FeatureClass;

    assert_eq!(FeatureClass::Mirror.default_name_key(), "FeatureMirror");
    assert_eq!(
        FeatureClass::Mirror.class_type(),
        "adsk::fusion::MirrorFeature"
    );
    assert_eq!(FeatureClass::Mirror.default_name(), "Mirror");
    assert!(FeatureClass::Mirror.is_proxyable());
}

/// CF-99: the model accepts any BRepFace as `mirrorPlane` — planarity is a
/// kernel property this layer cannot read.
#[test]
#[ignore = "needs differential confirmation"]
fn mirror_plane_planarity_unmodelled() {
    use cw_features::mirror::{MirrorEntity, MirrorFeatures, MirrorPlane};
    use cw_topology::FaceId;

    // A face reference passes createInput unconditionally.
    let input = MirrorFeatures::create_input(
        vec![MirrorEntity::BRepFace(FaceId::new(0))],
        MirrorPlane::BRepFace(FaceId::new(7)),
    );
    assert_eq!(input.mirror_plane(), &MirrorPlane::BRepFace(FaceId::new(7)));
}

/// CF-100: `resultFeatures` reads null for a parametric mirror (resolved round
/// 3: the shared pattern implementation returns null for every
/// parametric pattern). For a direct-modeling mirror the header says a new
/// collection of every sub-feature is returned; the sub-features are kernel
/// output and are not modelled, so the model also reads null here.
#[test]
#[ignore = "needs differential confirmation"]
fn mirror_result_features_direct() {
    use cw_features::Component;
    use cw_features::mirror::{MirrorEntity, MirrorFeatures, MirrorPlane};
    use cw_topology::FaceId;

    // Parametric: null.
    let mut comp = Component::new();
    let input = MirrorFeatures::create_input(
        vec![MirrorEntity::BRepFace(FaceId::new(0))],
        MirrorPlane::BRepFace(FaceId::new(7)),
    );
    cw_features::add_mirror(&mut comp, &input).unwrap();
    assert!(
        MirrorFeatures::new(&comp)
            .item(0)
            .unwrap()
            .result_features()
            .is_none()
    );

    // Direct: the modeled readback is also null (sub-features unmodelled).
    let mut direct = Component::new_direct();
    cw_features::add_mirror(&mut direct, &input).unwrap();
    assert!(
        MirrorFeatures::new(&direct)
            .item(0)
            .unwrap()
            .result_features()
            .is_none()
    );
}

/// CF-101: an empty entity collection is treated as a rejected argument (code
/// 3) — the settled ground truth covers null and mixed-kind lists only.
#[test]
#[ignore = "needs differential confirmation"]
fn mirror_empty_entity_collection() {
    use cw_features::mirror::{MirrorFeatures, MirrorPlane};
    use cw_features::{Component, FeatureError};
    use cw_topology::FaceId;

    // create_input_raw rejects the empty list with code 3.
    let err =
        MirrorFeatures::create_input_raw(Some(vec![]), Some(MirrorPlane::BRepFace(FaceId::new(7))))
            .unwrap_err();
    assert!(matches!(err, FeatureError::InvalidArgument(_)));
    // add with an empty entity list fails with code 3 too.
    let mut comp = Component::new();
    let input = MirrorFeatures::create_input(vec![], MirrorPlane::BRepFace(FaceId::new(7)));
    let err = cw_features::add_mirror(&mut comp, &input).unwrap_err();
    assert!(matches!(err, FeatureError::InvalidArgument(_)));
    assert_eq!(MirrorFeatures::new(&comp).count(), 0);
}

/// CF-102: §4.4 lists no default for `quantity`/`distance`; the model fails
/// `add` with code 3 while either is unset (the circular request-builder
/// fallbacks are circular-only and are not copied).
#[test]
#[ignore = "needs differential confirmation"]
fn path_pattern_unset_quantity_distance() {
    use cw_features::{
        Component, Path, PathEntity, PathPatternEntity, PathPatternFeatureInput,
        PathPatternFeatures, ValueInput, add_path_pattern,
    };
    use cw_topology::{EdgeId, FaceId};

    // Everything settled except quantity/distance.
    let mut input = PathPatternFeatureInput::new();
    input
        .set_input_entities(Some(vec![PathPatternEntity::BRepFace(FaceId::new(0))]))
        .unwrap();
    input
        .set_path(Some(Path::from_entities(vec![PathEntity::BRepEdge(
            EdgeId::new(0),
        )])))
        .unwrap();
    let mut comp = Component::new();
    // Both unset: code 3, no feature created.
    let err = add_path_pattern(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(PathPatternFeatures::new(&comp).count(), 0);
    // Distance set, quantity still unset: same failure.
    input.set_distance(ValueInput::Real(2.0)).unwrap();
    let err = add_path_pattern(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(PathPatternFeatures::new(&comp).count(), 0);
}

/// CF-103: the model evaluates a real `quantity` straight to an integer
/// (`as i64` truncation: 3.7 → 3) and a real `distance` straight to a real
/// (cm); an expression member fails at this layer with code 6. The units-layer
/// evaluation is unsettled.
#[test]
#[ignore = "needs differential confirmation"]
fn path_pattern_value_evaluation() {
    use cw_features::{
        Component, Path, PathEntity, PathPatternEntity, PathPatternFeatureInput,
        PathPatternFeatures, PatternDistanceType, ValueInput, add_path_pattern,
    };
    use cw_topology::{EdgeId, FaceId};

    // A real quantity truncates to the settled count.
    let mut comp = Component::new();
    let input = PathPatternFeatures::create_input(
        vec![PathPatternEntity::BRepFace(FaceId::new(0))],
        Path::from_entities(vec![PathEntity::BRepEdge(EdgeId::new(0))]),
        ValueInput::Real(3.7),
        ValueInput::Real(2.0),
        PatternDistanceType::ExtentPatternDistanceType,
    )
    .unwrap();
    add_path_pattern(&mut comp, &input).unwrap();
    let feature = PathPatternFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.pattern_elements().unwrap().count(), 3);

    // An expression quantity fails at this layer with code 6.
    let mut comp2 = Component::new();
    let mut input2 = PathPatternFeatureInput::new();
    input2
        .set_input_entities(Some(vec![PathPatternEntity::BRepFace(FaceId::new(0))]))
        .unwrap();
    input2
        .set_path(Some(Path::from_entities(vec![PathEntity::BRepEdge(
            EdgeId::new(0),
        )])))
        .unwrap();
    input2
        .set_quantity(ValueInput::Expression("3 + 1".to_owned()))
        .unwrap();
    input2.set_distance(ValueInput::Real(2.0)).unwrap();
    let err = add_path_pattern(&mut comp2, &input2).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::ExpressionError);
    assert_eq!(PathPatternFeatures::new(&comp2).count(), 0);
}

/// CF-104: the distance parameter is allocated with the provisional role
/// `Distance` (§24.6 silent; the persisted path-pattern `rDistance` field is the
/// best evidence §4.1 gives). The `countU` role is confirmed by the shared
/// pattern base.
#[test]
#[ignore = "needs differential confirmation"]
fn path_pattern_distance_role() {
    use cw_features::{
        Component, Path, PathEntity, PathPatternEntity, PathPatternFeatures, PatternDistanceType,
        ValueInput, add_path_pattern,
    };
    use cw_topology::{EdgeId, FaceId};

    let mut comp = Component::new();
    let input = PathPatternFeatures::create_input(
        vec![PathPatternEntity::BRepFace(FaceId::new(0))],
        Path::from_entities(vec![PathEntity::BRepEdge(EdgeId::new(0))]),
        ValueInput::Real(3.0),
        ValueInput::Real(2.0),
        PatternDistanceType::ExtentPatternDistanceType,
    )
    .unwrap();
    add_path_pattern(&mut comp, &input).unwrap();
    let feature = PathPatternFeatures::new(&comp).item(0).unwrap();
    assert!(
        feature
            .distance_param()
            .is_some_and(|p| p.role() == "Distance")
    );
    assert!(
        feature
            .quantity_param()
            .is_some_and(|p| p.role() == "countU")
    );
}

/// CF-105: the default-name key `FeaturePathPattern` is provisional (§23.3
/// has no PathPattern key; the Revolve/Split/Mirror precedent applies) and
/// the display string `Path Pattern` is the model's guess at the localized
/// value.
#[test]
#[ignore = "needs differential confirmation"]
fn path_pattern_default_name_key() {
    assert_eq!(
        FeatureClass::PathPattern.default_name_key(),
        "FeaturePathPattern"
    );
    assert_eq!(
        FeatureClass::PathPattern.class_type(),
        "adsk::fusion::PathPatternFeature"
    );
    assert_eq!(FeatureClass::PathPattern.default_name(), "Path Pattern");
    assert!(FeatureClass::PathPattern.is_proxyable());
}

/// CF-106: the model allocates `countU` first, then `Distance` (the
/// circular-pattern order precedent, CF-81); §24.6 settles neither order.
#[test]
#[ignore = "needs differential confirmation"]
fn path_pattern_role_order() {
    use cw_features::{
        Component, Path, PathEntity, PathPatternEntity, PathPatternFeatures, PatternDistanceType,
        ValueInput, add_path_pattern,
    };
    use cw_topology::{EdgeId, FaceId};

    let mut comp = Component::new();
    let input = PathPatternFeatures::create_input(
        vec![PathPatternEntity::BRepFace(FaceId::new(0))],
        Path::from_entities(vec![PathEntity::BRepEdge(EdgeId::new(0))]),
        ValueInput::Real(3.0),
        ValueInput::Real(2.0),
        PatternDistanceType::ExtentPatternDistanceType,
    )
    .unwrap();
    add_path_pattern(&mut comp, &input).unwrap();
    let feature = PathPatternFeatures::new(&comp).item(0).unwrap();
    let roles: Vec<&str> = feature
        .feature()
        .unwrap()
        .parameters()
        .iter()
        .filter_map(|pid| comp.param(*pid))
        .map(|p| p.role())
        .collect();
    assert_eq!(roles, vec!["countU", "Distance"]);
}

/// CF-107: `resultFeatures` reads null for a parametric path pattern
/// (resolved: the shared pattern implementation returns null
/// for every parametric pattern). For a direct-modeling path pattern the
/// sub-feature collection is kernel output and is not modelled, so the model
/// also reads null here.
#[test]
#[ignore = "needs differential confirmation"]
fn path_pattern_result_features_direct() {
    use cw_features::{
        Component, Path, PathEntity, PathPatternEntity, PathPatternFeatures, PatternDistanceType,
        ValueInput, add_path_pattern,
    };
    use cw_topology::{EdgeId, FaceId};

    let input = PathPatternFeatures::create_input(
        vec![PathPatternEntity::BRepFace(FaceId::new(0))],
        Path::from_entities(vec![PathEntity::BRepEdge(EdgeId::new(0))]),
        ValueInput::Real(3.0),
        ValueInput::Real(2.0),
        PatternDistanceType::ExtentPatternDistanceType,
    )
    .unwrap();

    // Parametric: null (resolved round 3).
    let mut comp = Component::new();
    add_path_pattern(&mut comp, &input).unwrap();
    assert!(
        PathPatternFeatures::new(&comp)
            .item(0)
            .unwrap()
            .result_features()
            .is_none()
    );

    // Direct: the modeled readback is also null (sub-features unmodelled).
    let mut direct = Component::new_direct();
    add_path_pattern(&mut direct, &input).unwrap();
    assert!(
        PathPatternFeatures::new(&direct)
            .item(0)
            .unwrap()
            .result_features()
            .is_none()
    );
}

/// CF-108: an empty entity collection is treated as a rejected argument (code
/// 3) — the settled ground truth covers null and mixed-kind lists only.
#[test]
#[ignore = "needs differential confirmation"]
fn path_pattern_empty_entity_collection() {
    use cw_features::{
        Component, Path, PathEntity, PathPatternFeatureInput, PathPatternFeatures,
        PatternDistanceType, ValueInput, add_path_pattern,
    };
    use cw_topology::EdgeId;

    let path = Path::from_entities(vec![PathEntity::BRepEdge(EdgeId::new(0))]);
    // create_input_raw rejects the empty list with code 3.
    let err = PathPatternFeatures::create_input_raw(
        Some(vec![]),
        Some(path.clone()),
        Some(ValueInput::Real(3.0)),
        Some(ValueInput::Real(2.0)),
        PatternDistanceType::ExtentPatternDistanceType.api_value(),
    )
    .unwrap_err();
    assert!(matches!(err, FeatureError::InvalidArgument(_)));
    // add with an empty entity list fails with code 3 too.
    let mut comp = Component::new();
    let mut input = PathPatternFeatureInput::new();
    input.set_path(Some(path)).unwrap();
    input.set_quantity(ValueInput::Real(3.0)).unwrap();
    input.set_distance(ValueInput::Real(2.0)).unwrap();
    let err = add_path_pattern(&mut comp, &input).unwrap_err();
    assert!(matches!(err, FeatureError::InvalidArgument(_)));
    assert_eq!(PathPatternFeatures::new(&comp).count(), 0);
}

/// CF-109: the model accepts any `Path` (including an empty one) — §4.4
/// settles no validation rule for the path beyond the createInput null check;
/// connectivity and non-emptiness are kernel properties this layer cannot
/// read.
#[test]
#[ignore = "needs differential confirmation"]
fn path_pattern_path_validation_unmodelled() {
    use cw_features::{
        Component, Path, PathPatternEntity, PathPatternFeatureInput, PathPatternFeatures,
        ValueInput, add_path_pattern,
    };
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let mut input = PathPatternFeatureInput::new();
    input
        .set_input_entities(Some(vec![PathPatternEntity::BRepFace(FaceId::new(0))]))
        .unwrap();
    // An empty path passes createInput's null check and add unconditionally.
    input.set_path(Some(Path::new())).unwrap();
    input.set_quantity(ValueInput::Real(3.0)).unwrap();
    input.set_distance(ValueInput::Real(2.0)).unwrap();
    add_path_pattern(&mut comp, &input).unwrap();
    let feature = PathPatternFeatures::new(&comp).item(0).unwrap();
    assert!(feature.path().is_some_and(|p| p.is_empty()));
}

// ---------------------------------------------------------------------------
// Item 3c — rectangular pattern (M-Z §4.5): CF-110..CF-119
// ---------------------------------------------------------------------------

/// CF-110: the model stores the direction entities as id handles
/// (`RectangularDirectionEntity`) without confirming the kernel mapping — in
/// particular which construction-axis id type a `ConstructionAxis` direction
/// entity carries. The kind discriminators and the §4.5 pattern-feature rule
/// (both direction-entity getters report the same pattern feature) are what
/// the model settles today.
#[test]
#[ignore = "needs differential confirmation"]
fn rectangular_direction_entity_mapping() {
    use cw_features::{
        Component, RectangularDirectionEntity, RectangularPatternEntity,
        RectangularPatternFeatureInput, RectangularPatternFeatures, ValueInput,
        add_rectangular_pattern,
    };
    use cw_topology::{EdgeId, FaceId};

    let mut comp = Component::new();
    let seed = add_rectangular_pattern(&mut comp, &RectangularPatternFeatureInput::default_input())
        .unwrap();
    // The kind discriminators (§4.5): edge and pattern are constructible
    // externally; the axis/sketch-line kinds follow the same shape.
    assert_eq!(
        RectangularDirectionEntity::BRepEdge(EdgeId::new(0)).kind(),
        "edge"
    );
    assert_eq!(
        RectangularDirectionEntity::ExistingPattern(seed).kind(),
        "pattern"
    );
    // §4.5: when a pattern feature is direction one, both direction-entity
    // getters return that same feature — input side and stored state.
    let input = RectangularPatternFeatures::create_input(
        vec![RectangularPatternEntity::BRepFace(FaceId::new(0))],
        RectangularDirectionEntity::ExistingPattern(seed),
        ValueInput::Real(3.0),
        ValueInput::Real(2.0),
        cw_features::PatternDistanceType::ExtentPatternDistanceType,
    )
    .unwrap();
    assert_eq!(
        input.direction_two_entity(),
        Some(RectangularDirectionEntity::ExistingPattern(seed))
    );
    add_rectangular_pattern(&mut comp, &input).unwrap();
    let feature = RectangularPatternFeatures::new(&comp).item(1).unwrap();
    assert_eq!(
        feature.direction_one_entity(),
        Some(RectangularDirectionEntity::ExistingPattern(seed))
    );
    assert_eq!(
        feature.direction_two_entity(),
        Some(RectangularDirectionEntity::ExistingPattern(seed))
    );
}

/// CF-111: `directionOne`/`directionTwo` resolve from the direction entities
/// in world space at the compute layer (the default direction-two rule
/// included). The state carries `Option<Vector3D>` slots the
/// compute layer fills; the readbacks return null until resolved.
#[test]
#[ignore = "needs differential confirmation"]
fn rectangular_direction_vectors_unmodelled() {
    use cw_features::{
        Component, RectangularPatternEntity, RectangularPatternFeatures, ValueInput,
        add_rectangular_pattern,
    };
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let input = RectangularPatternFeatures::create_input(
        vec![RectangularPatternEntity::BRepFace(FaceId::new(0))],
        cw_features::RectangularDirectionEntity::BRepEdge(cw_topology::EdgeId::new(0)),
        ValueInput::Real(3.0),
        ValueInput::Real(2.0),
        cw_features::PatternDistanceType::ExtentPatternDistanceType,
    )
    .unwrap();
    add_rectangular_pattern(&mut comp, &input).unwrap();
    let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
    assert!(feature.direction_one().is_none());
    assert!(feature.direction_two().is_none());
}

/// CF-112: `countU`/`countV` are confirmed roles; the two spacing parameters
/// carry the provisional roles `distanceU`/`distanceV` (§24.6 silent; §22.1
/// confirms the positions d3–d6 = U count, V count, U spacing, V spacing but
/// not the names).
#[test]
#[ignore = "needs differential confirmation"]
fn rectangular_spacing_roles_provisional() {
    use cw_features::{
        Component, RectangularPatternEntity, RectangularPatternFeatureInput,
        RectangularPatternFeatures, add_rectangular_pattern, role_units,
    };
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let mut input = RectangularPatternFeatureInput::default_input();
    input
        .set_input_entities(Some(vec![RectangularPatternEntity::BRepFace(FaceId::new(
            0,
        ))]))
        .unwrap();
    add_rectangular_pattern(&mut comp, &input).unwrap();
    let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
    let roles: Vec<&str> = feature
        .feature()
        .unwrap()
        .parameters()
        .iter()
        .filter_map(|pid| comp.param(*pid))
        .map(|p| p.role())
        .collect();
    assert_eq!(roles, vec!["countU", "countV", "distanceU", "distanceV"]);
    assert_eq!(role_units("countU"), "");
    assert_eq!(role_units("countV"), "");
    assert_eq!(role_units("distanceU"), "cm");
    assert_eq!(role_units("distanceV"), "cm");
}

/// CF-113: the §23.3 table has no key for the rectangular pattern; the model
/// reads `FeatureRectangularPattern` (the Revolve precedent) and the
/// provisional display string `Rectangular Pattern`.
#[test]
#[ignore = "needs differential confirmation"]
fn rectangular_default_name_key() {
    assert_eq!(
        FeatureClass::RectangularPattern.default_name_key(),
        "FeatureRectangularPattern"
    );
    assert_eq!(
        FeatureClass::RectangularPattern.class_type(),
        "adsk::fusion::RectangularPatternFeature"
    );
    assert_eq!(
        FeatureClass::RectangularPattern.default_name(),
        "Rectangular Pattern"
    );
    assert!(FeatureClass::RectangularPattern.is_proxyable());
}

/// CF-114: §4.5 `setDirectionTwo` returns bool; the false path is unsettled.
/// The model stores the members and returns true; a null entity resets
/// direction two to the default second direction.
#[test]
#[ignore = "needs differential confirmation"]
fn rectangular_set_direction_two_bool() {
    use cw_features::{
        Component, RectangularDirectionEntity, RectangularPatternEntity,
        RectangularPatternFeatureInput, RectangularPatternFeatures, ValueInput,
        add_rectangular_pattern,
    };
    use cw_topology::{EdgeId, FaceId};

    let mut input = RectangularPatternFeatureInput::new();
    assert!(input.set_direction_two(
        Some(RectangularDirectionEntity::BRepEdge(EdgeId::new(0))),
        ValueInput::Real(2.0),
        ValueInput::Real(1.0),
    ));
    assert_eq!(input.quantity_two(), Some(ValueInput::Real(2.0)));
    assert_eq!(input.distance_two(), Some(ValueInput::Real(1.0)));
    // A null entity resets direction two to the default (§4.5).
    assert!(input.set_direction_two(None, ValueInput::Real(2.0), ValueInput::Real(1.0)));
    assert!(input.direction_two_entity().is_none());
    // The full add path with the default direction two: count 3, distance 0.
    let mut comp = Component::new();
    let mut input = RectangularPatternFeatureInput::new();
    input
        .set_input_entities(Some(vec![RectangularPatternEntity::BRepFace(FaceId::new(
            0,
        ))]))
        .unwrap();
    input
        .set_direction_one_entity(Some(RectangularDirectionEntity::BRepEdge(EdgeId::new(0))))
        .unwrap();
    input.set_quantity_one(ValueInput::Real(3.0));
    input.set_distance_one(ValueInput::Real(2.0));
    // quantity_two/distance_two stay unset → the request receives count 3 and
    // distance 0 (§4.5).
    add_rectangular_pattern(&mut comp, &input).unwrap();
    let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
    let state = comp.rectangular_pattern_state(feature.id()).unwrap();
    assert_eq!(state.quantity_two(), 3);
    assert_eq!(state.distance_two(), 0.0);
}

/// CF-115: `resultFeatures` is null when parametric (resolved: the shared
/// implementation returns null for every parametric pattern). For a
/// direct-modeling rectangular pattern the sub-feature collection is kernel
/// output and is not modelled, so the model also reads null here.
#[test]
#[ignore = "needs differential confirmation"]
fn rectangular_result_features_direct() {
    use cw_features::{
        Component, RectangularPatternFeatureInput, RectangularPatternFeatures,
        add_rectangular_pattern,
    };

    let input = RectangularPatternFeatureInput::default_input();

    // Parametric: null (resolved round 3).
    let mut comp = Component::new();
    add_rectangular_pattern(&mut comp, &input).unwrap();
    assert!(
        RectangularPatternFeatures::new(&comp)
            .item(0)
            .unwrap()
            .result_features()
            .is_none()
    );

    // Direct: the modeled readback is also null (sub-features unmodelled).
    let mut direct = Component::new_direct();
    add_rectangular_pattern(&mut direct, &input).unwrap();
    assert!(
        RectangularPatternFeatures::new(&direct)
            .item(0)
            .unwrap()
            .result_features()
            .is_none()
    );
}

/// CF-116: an empty entity collection is treated as a rejected argument (code
/// 3) — the settled ground truth covers null and mixed-kind lists only.
#[test]
#[ignore = "needs differential confirmation"]
fn rectangular_empty_entity_collection() {
    use cw_features::{
        Component, FeatureError, RectangularDirectionEntity, RectangularPatternFeatureInput,
        RectangularPatternFeatures, ValueInput, add_rectangular_pattern,
    };
    use cw_topology::EdgeId;

    // create_input_raw rejects the empty list with code 3.
    let err = RectangularPatternFeatures::create_input_raw(
        Some(vec![]),
        Some(RectangularDirectionEntity::BRepEdge(EdgeId::new(0))),
        Some(ValueInput::Real(3.0)),
        Some(ValueInput::Real(2.0)),
        0,
    )
    .unwrap_err();
    assert!(matches!(err, FeatureError::InvalidArgument(_)));
    // add with an empty entity list fails with code 3 too (the setter
    // rejects the empty list as well, so the input stays at the constructor's
    // empty collection).
    let mut comp = Component::new();
    let mut input = RectangularPatternFeatureInput::new();
    input
        .set_direction_one_entity(Some(RectangularDirectionEntity::BRepEdge(EdgeId::new(0))))
        .unwrap();
    input.set_quantity_one(ValueInput::Real(3.0));
    input.set_distance_one(ValueInput::Real(2.0));
    let err = add_rectangular_pattern(&mut comp, &input).unwrap_err();
    assert!(matches!(err, FeatureError::InvalidArgument(_)));
    assert_eq!(RectangularPatternFeatures::new(&comp).count(), 0);
}

/// CF-117: construction-geometry input with more than one entity fails with
/// code 3 and the pattern geometry validator runs **first**; the validator's
/// own text is not settled, so the model fails with the modeled message below.
/// (The construction-entity variants are pub(crate)-constructible only; the
/// branch is exercised through the error contract and the public kind/entity
/// mappings.)
#[test]
#[ignore = "needs differential confirmation"]
fn rectangular_construction_validator_text() {
    use cw_features::{
        FeatureError, FeatureErrorCode, PatternEntityTypes, RectangularPatternEntity,
    };
    use cw_topology::FaceId;

    // The modeled failure text for the construction-geometry branch.
    let err = FeatureError::InvalidArgument(
        "construction-geometry input accepts at most one entity (§4.5)",
    );
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    // The construction rule runs before the same-kind rule: the two branches
    // produce distinct messages, so the validator-first ordering is observable.
    let kind_err = FeatureError::InvalidArgument("the input entities must all be one kind (§4.1)");
    assert_eq!(kind_err.code(), FeatureErrorCode::BadApiCallError);
    // The entity-type mapping the validator keys on (public variants).
    assert_eq!(
        RectangularPatternEntity::BRepFace(FaceId::new(0)).entity_type(),
        PatternEntityTypes::FacesPatternType
    );
    assert_eq!(
        RectangularPatternEntity::BRepFace(FaceId::new(0)).kind(),
        "face"
    );
}

/// CF-118: fresh rectangular patterns enumerate zero-based ids along the first
/// direction first; the unset-direction-two case is a 3 × 3 grid (nine
/// coincident bodies, §22.1). The model enumerates `quantityOne × quantityTwo`
/// zero-based ids; element name suffixes are not modelled.
#[test]
#[ignore = "needs differential confirmation"]
fn rectangular_pattern_elements_rule() {
    use cw_features::{
        Component, RectangularDirectionEntity, RectangularPatternEntity,
        RectangularPatternFeatureInput, RectangularPatternFeatures, ValueInput,
        add_rectangular_pattern,
    };
    use cw_topology::{EdgeId, FaceId};

    let mut comp = Component::new();
    // quantityTwo/distanceTwo never set → count 3, distance 0 (§4.5).
    let mut input = RectangularPatternFeatureInput::new();
    input
        .set_input_entities(Some(vec![RectangularPatternEntity::BRepFace(FaceId::new(
            0,
        ))]))
        .unwrap();
    input
        .set_direction_one_entity(Some(RectangularDirectionEntity::BRepEdge(EdgeId::new(0))))
        .unwrap();
    input.set_quantity_one(ValueInput::Real(3.0));
    input.set_distance_one(ValueInput::Real(2.0));
    add_rectangular_pattern(&mut comp, &input).unwrap();
    let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
    let elements = feature.pattern_elements().unwrap();
    // quantityOne 3 × quantityTwo 3 = 9 elements, ids 0..8.
    assert_eq!(elements.count(), 9);
    for id in 0..9 {
        assert_eq!(elements.item(id).unwrap().id(), id as u64);
    }
}

/// CF-119: the §4.5 null order for `createInput` is not settled; the model
/// follows the §4.4 path-pattern order precedent: `inputEntities`,
/// `directionOneEntity`, `quantityOne`, `distanceOne` (code 3 each), then the
/// `patternDistanceType` range check, then the same-kind validation.
#[test]
#[ignore = "needs differential confirmation"]
fn rectangular_create_input_null_order() {
    use cw_features::{
        FeatureError, RectangularDirectionEntity, RectangularPatternEntity,
        RectangularPatternFeatures, ValueInput,
    };
    use cw_topology::{EdgeId, FaceId};

    let entities = Some(vec![RectangularPatternEntity::BRepFace(FaceId::new(0))]);
    let direction = Some(RectangularDirectionEntity::BRepEdge(EdgeId::new(0)));
    let err = RectangularPatternFeatures::create_input_raw(None, None, None, None, 0).unwrap_err();
    assert!(matches!(err, FeatureError::NullArgument("inputEntities")));
    let err = RectangularPatternFeatures::create_input_raw(entities.clone(), None, None, None, 0)
        .unwrap_err();
    assert!(matches!(
        err,
        FeatureError::NullArgument("directionOneEntity")
    ));
    let err =
        RectangularPatternFeatures::create_input_raw(entities.clone(), direction, None, None, 0)
            .unwrap_err();
    assert!(matches!(err, FeatureError::NullArgument("quantityOne")));
    let err = RectangularPatternFeatures::create_input_raw(
        entities,
        Some(RectangularDirectionEntity::BRepEdge(EdgeId::new(0))),
        Some(ValueInput::Real(3.0)),
        None,
        0,
    )
    .unwrap_err();
    assert!(matches!(err, FeatureError::NullArgument("distanceOne")));
}

// ---------------------------------------------------------------------------
// Item 3d — move (M-Z §4.2): CF-120..CF-130
// ---------------------------------------------------------------------------

/// CF-120: the §23.3 table has no key for the move family; the model reads
/// `FeatureMove` (Revolve/PathPattern/RectangularPattern precedent) and the
/// provisional display string `Move`.
#[test]
#[ignore = "needs differential confirmation"]
fn move_default_name_key() {
    use cw_features::FeatureClass;
    assert_eq!(FeatureClass::Move.default_name_key(), "FeatureMove");
    assert_eq!(FeatureClass::Move.default_name(), "Move");
}

/// CF-121: §24.6 is silent on the move roles; the model allocates
/// `XDistance`/`YDistance`/`ZDistance` (XYZ-style types), `Distance`
/// (TranslateAlongEntity) and reuses `Rotate Angle` for Rotate. FreeMove and
/// PointToPoint carry no parameter.
#[test]
#[ignore = "needs differential confirmation"]
fn move_roles_provisional() {
    use cw_features::{
        Component, MoveEntity, MoveFeatureInput, MoveFeatures, MoveLinearEntity, ValueInput,
        add_move,
    };
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let mut input = MoveFeatures::create_input2(vec![MoveEntity::BRepBody(BodyId::new(0))]);
    input.define_as_translate_xyz(
        ValueInput::Real(1.0),
        ValueInput::Real(2.0),
        ValueInput::Real(3.0),
        false,
    );
    add_move(&mut comp, &input).unwrap();
    let feature = MoveFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.x_distance().unwrap().role(), "XDistance");
    assert_eq!(feature.y_distance().unwrap().role(), "YDistance");
    assert_eq!(feature.z_distance().unwrap().role(), "ZDistance");
    // The order is X, Y, Z within the XYZ-style types (also unconfirmed).
    let mut comp = Component::new();
    let mut input = MoveFeatures::create_input2(vec![MoveEntity::BRepBody(BodyId::new(0))]);
    input.define_as_translate_along_entity(
        MoveLinearEntity::BRepEdge(cw_topology::EdgeId::new(0)),
        ValueInput::Real(5.0),
    );
    add_move(&mut comp, &input).unwrap();
    let feature = MoveFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.distance().unwrap().role(), "Distance");
    let _ = MoveFeatureInput::new();
}

/// CF-122: no matrix type exists in the workspace; the model stores row-major
/// 3×4 affine rows and checks orthogonality (unit columns, pairwise
/// orthogonality, det = +1) at 1e-9.
#[test]
#[ignore = "needs differential confirmation"]
fn move_transform_layout() {
    use cw_features::MoveTransform;
    let t = MoveTransform::from_rows([
        [0.0, -1.0, 0.0, 5.0],
        [1.0, 0.0, 0.0, 6.0],
        [0.0, 0.0, 1.0, 7.0],
    ]);
    assert_eq!(t.rows()[0], [0.0, -1.0, 0.0, 5.0]);
    assert!(t.is_orthogonal());
    assert!(MoveTransform::identity().is_orthogonal());
    // A mirror (det −1) and a scale both fail.
    let mirrored = MoveTransform::from_rows([
        [-1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
    ]);
    assert!(!mirrored.is_orthogonal());
}

/// CF-123: §4.2 settles that `add` returns null in a non-parametric design;
/// the model returns the feature view on both design kinds.
#[test]
#[ignore = "needs differential confirmation"]
fn move_add_null_direct() {
    use cw_features::{
        Component, MoveEntity, MoveFeatureInput, MoveFeatures, MoveTransform, add_move,
    };
    use cw_topology::BodyId;

    let mut comp = Component::new_direct();
    let mut input = MoveFeatures::create_input2(vec![MoveEntity::BRepBody(BodyId::new(0))]);
    input.define_as_free_move(MoveTransform::translation(1.0, 0.0, 0.0));
    let id = add_move(&mut comp, &input).unwrap();
    // The model hands back a view; the API discards it (null).
    assert!(comp.feature(id).is_some());
    let _ = MoveFeatureInput::new();
}

/// CF-124: the request's initial moveMethodType is FreeMove (5); the model
/// fails `add` with code 3 when no `defineAs*` call has run.
#[test]
#[ignore = "needs differential confirmation"]
fn move_initial_method_type() {
    use cw_features::{Component, FeatureError, MoveEntity, MoveFeatures, add_move};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let input = MoveFeatures::create_input2(vec![MoveEntity::BRepBody(BodyId::new(0))]);
    let err = add_move(&mut comp, &input).unwrap_err();
    assert!(matches!(err, FeatureError::InvalidArgument(_)));
    assert_eq!(
        err.code(),
        cw_features::error::FeatureErrorCode::BadApiCallError
    );
}

/// CF-125: the retired `createInput` null order is not settled; the model
/// follows the argument order: entities, then transform.
#[test]
#[ignore = "needs differential confirmation"]
fn move_create_input_null_order() {
    use cw_features::{FeatureError, MoveEntity, MoveFeatures, MoveTransform};
    use cw_topology::BodyId;

    let bodies = Some(vec![MoveEntity::BRepBody(BodyId::new(0))]);
    let err = MoveFeatures::create_input_raw(None, Some(MoveTransform::identity())).unwrap_err();
    assert!(matches!(err, FeatureError::NullArgument("inputEntities")));
    let err = MoveFeatures::create_input_raw(bodies, None).unwrap_err();
    assert!(matches!(err, FeatureError::NullArgument("transform")));
}

/// CF-126: the non-parametric docs allow a mix of bodies and features in the
/// retired `createInput`; the static path has no design kind, so the model
/// uses the parametric (bodies-only) rule.
#[test]
#[ignore = "needs differential confirmation"]
fn move_create_input_entity_set() {
    use cw_features::{FeatureError, MoveEntity, MoveFeatures, MoveTransform};
    use cw_topology::{BodyId, FaceId};

    let faces = Some(vec![MoveEntity::BRepFace(FaceId::new(0))]);
    let err = MoveFeatures::create_input_raw(faces, Some(MoveTransform::identity())).unwrap_err();
    assert!(matches!(err, FeatureError::InvalidArgument(_)));
    let bodies = Some(vec![MoveEntity::BRepBody(BodyId::new(0))]);
    assert!(MoveFeatures::create_input_raw(bodies, Some(MoveTransform::identity())).is_ok());
}

/// CF-127: §4.2 does not settle whether `redefineAs*` re-allocates the role
/// parameters; the model keeps the parameters allocated at `add`.
#[test]
#[ignore = "needs differential confirmation"]
fn move_redefine_no_reallocation() {
    use cw_features::{
        Component, FeatureId, MoveEntity, MoveFeature, MoveFeatures, MoveLinearEntity,
        MoveTransform, ValueInput, add_move,
    };
    use cw_topology::{BodyId, EdgeId};

    let mut comp = Component::new();
    let mut input = MoveFeatures::create_input2(vec![MoveEntity::BRepBody(BodyId::new(0))]);
    input.define_as_translate_xyz(
        ValueInput::Real(1.0),
        ValueInput::Real(2.0),
        ValueInput::Real(3.0),
        false,
    );
    let id: FeatureId = add_move(&mut comp, &input).unwrap();
    comp.roll_to(id).unwrap();
    assert_eq!(
        MoveFeature::redefine_as_rotate(
            &mut comp,
            id,
            MoveLinearEntity::BRepEdge(EdgeId::new(0)),
            ValueInput::Real(0.25),
        ),
        Ok(true)
    );
    let feature = MoveFeatures::new(&comp).item(0).unwrap();
    // The XYZ parameters remain, the rotate role is absent.
    assert!(feature.x_distance().is_some());
    assert!(feature.angle().is_none());
    let _ = MoveTransform::identity();
}

/// CF-128: the headers do not list the accepted point classes for
/// point-to-point; §22.1 settles only that BRepEdge and BRepFace failed in
/// both slots. The model follows the point-to-position set
/// (SketchPoint, ConstructionPoint, BRepVertex).
#[test]
#[ignore = "needs differential confirmation"]
fn move_point_to_point_point_set() {
    use cw_features::{MoveFeatureInput, MovePointEntity};
    use cw_topology::VertexId;

    let mut input = MoveFeatureInput::new();
    // BRepVertex is constructible externally; the sketch/construction point
    // variants carry the same shape (in-crate ids).
    assert!(input.define_as_point_to_point(
        MovePointEntity::BRepVertex(VertexId::new(0)),
        MovePointEntity::BRepVertex(VertexId::new(1)),
    ));
}

/// CF-129: the direct-design helper's face-sort and tweak-faces request
/// path is compute layer; the model skips it (the feature record and its
/// parameters are the same on both design kinds).
#[test]
#[ignore = "needs differential confirmation"]
fn move_direct_tweak_faces_unmodelled() {
    use cw_features::{Component, MoveEntity, MoveFeatures, MoveTransform, ValueInput, add_move};
    use cw_topology::FaceId;

    let mut comp = Component::new_direct();
    let mut input = MoveFeatures::create_input2(vec![MoveEntity::BRepFace(FaceId::new(0))]);
    input.define_as_translate_xyz(
        ValueInput::Real(1.0),
        ValueInput::Real(0.0),
        ValueInput::Real(0.0),
        false,
    );
    // Faces succeed on both design kinds in the model (the tweak is skipped).
    add_move(&mut comp, &input).unwrap();
    let _ = MoveTransform::identity();
}

/// CF-130: §4.2 settles the empty-collection failure for `add` (code 3) but
/// not for `createInput2`; the model accepts an empty list there (the same
/// kind passes vacuously) and fails at `add`.
#[test]
#[ignore = "needs differential confirmation"]
fn move_create_input2_empty() {
    use cw_features::{Component, FeatureError, MoveEntity, MoveFeatures, MoveTransform, add_move};

    let empty: Vec<MoveEntity> = Vec::new();
    let input = MoveFeatures::create_input2_raw(Some(empty)).unwrap();
    assert!(input.input_entities().is_empty());
    let mut comp = Component::new();
    let mut input = input;
    input.define_as_free_move(MoveTransform::identity());
    let err = add_move(&mut comp, &input).unwrap_err();
    assert!(matches!(err, FeatureError::InvalidArgument(_)));
    assert_eq!(
        err.code(),
        cw_features::error::FeatureErrorCode::BadApiCallError
    );
}

/// CF-131: Offset is not in the §23.3 name-key table; the model follows the
/// Revolve precedent (provisional key and display name).
#[test]
#[ignore = "needs differential confirmation"]
fn offset_default_name_key() {
    use cw_topology::FaceId;

    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, FeatureClass, OffsetFeatures, ValueInput, add_offset};

    assert_eq!(FeatureClass::Offset.default_name_key(), "FeatureOffset");
    let mut comp = Component::new();
    let input = OffsetFeatures::create_input(
        vec![FaceId::new(0)],
        ValueInput::Real(0.25),
        FeatureOperations::NewBodyFeatureOperation,
        true,
    );
    let id = add_offset(&mut comp, &input).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "Offset1");
}

/// CF-132: §24.6 does not mention the offset family; the model allocates the
/// single distance parameter with the provisional role "OffsetDistance".
#[test]
#[ignore = "needs differential confirmation"]
fn offset_parameter_roles_provisional() {
    use cw_topology::FaceId;

    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, OffsetFeatures, ValueInput, add_offset};

    let mut comp = Component::new();
    let input = OffsetFeatures::create_input(
        vec![FaceId::new(0)],
        ValueInput::Real(0.25),
        FeatureOperations::NewBodyFeatureOperation,
        true,
    );
    add_offset(&mut comp, &input).unwrap();
    // The role resolves on both design kinds (the shared add body allocates it).
    let param = OffsetFeatures::new(&comp)
        .item(0)
        .unwrap()
        .distance()
        .expect("distance parameter");
    assert_eq!(param.role(), "OffsetDistance");
    assert_eq!(param.units(), "cm");
    let mut comp = Component::new_direct();
    let input = OffsetFeatures::create_input(
        vec![FaceId::new(0)],
        ValueInput::Real(0.25),
        FeatureOperations::NewBodyFeatureOperation,
        true,
    );
    add_offset(&mut comp, &input).unwrap();
    assert!(
        OffsetFeatures::new(&comp)
            .item(0)
            .unwrap()
            .distance()
            .is_some()
    );
}

/// CF-133: §5.1 states no empty-entity rule for the offset family; the model
/// accepts an empty entity list at `createInput` and at `add`.
#[test]
#[ignore = "needs differential confirmation"]
fn offset_add_empty_entities() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, FeatureError, OffsetFeatures, ValueInput, add_offset};

    let mut comp = Component::new();
    let input = OffsetFeatures::create_input(
        Vec::new(),
        ValueInput::Real(0.25),
        FeatureOperations::NewBodyFeatureOperation,
        true,
    );
    // The empty list passes createInput and add in the model.
    add_offset(&mut comp, &input).unwrap();
    assert_eq!(
        OffsetFeatures::new(&comp).item(0).unwrap().entities(),
        Some(&[][..])
    );
    let _ = FeatureError::NullArgument("entities");
}

/// CF-134: §5.1 settles that the creation helper rejects NewComponent (4) in
/// edit mode but not which value the §1.6 rebuild passes; the model passes the
/// stored operation, so a NewComponent feature fails its own gated setters.
#[test]
#[ignore = "needs differential confirmation"]
fn offset_edit_mode_operation_rebuild() {
    use cw_topology::FaceId;

    use cw_features::extrude::FeatureOperations;
    use cw_features::{
        Component, FeatureError, OffsetFeature, OffsetFeatures, ValueInput, add_offset,
    };

    let mut comp = Component::new();
    let input = OffsetFeatures::create_input(
        vec![FaceId::new(0)],
        ValueInput::Real(0.25),
        FeatureOperations::NewComponentFeatureOperation,
        true,
    );
    let id = add_offset(&mut comp, &input).unwrap();
    comp.roll_to(id).unwrap();
    // The rebuild carries the stored NewComponent value, which edit mode
    // rejects: the gated setter fails even after the roll.
    let err =
        OffsetFeature::set_offset_type(&mut comp, id, cw_features::OffsetTypes::RoundedOffsetType)
            .unwrap_err();
    assert!(matches!(err, FeatureError::InvalidArgument("operation")));
    assert_eq!(
        err.code(),
        cw_features::error::FeatureErrorCode::BadApiCallError
    );
}

/// CF-135: the Patch default-name key is provisional ("FeaturePatch",
/// display "Patch1"); the original's localized value is unconfirmed.
#[test]
#[ignore = "needs differential confirmation"]
fn patch_default_name_key() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, PatchBoundaryCurve, PatchFeatures, add_patch};
    use cw_topology::EdgeId;

    let mut comp = Component::new();
    let input = PatchFeatures::create_input(
        PatchBoundaryCurve::BRepEdge(EdgeId::new(0)),
        FeatureOperations::NewBodyFeatureOperation,
    )
    .unwrap();
    add_patch(&mut comp, &input).unwrap();
    // The model's provisional name: the display string plus the running number.
    assert_eq!(
        PatchFeatures::new(&comp)
            .item(0)
            .unwrap()
            .feature()
            .unwrap()
            .name(),
        "Patch1"
    );
}

/// CF-136: §5.2 names no ModelParameter property and §24.6 has no patch row;
/// the model allocates no role parameters on either design kind.
#[test]
#[ignore = "needs differential confirmation"]
fn patch_no_role_parameters() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, PatchBoundaryCurve, PatchFeatures, add_patch};
    use cw_topology::EdgeId;

    for mut comp in [Component::new(), Component::new_direct()] {
        let input = PatchFeatures::create_input(
            PatchBoundaryCurve::BRepEdge(EdgeId::new(0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
        let id = add_patch(&mut comp, &input).unwrap();
        assert!(comp.feature(id).unwrap().parameters().is_empty());
    }
}

/// CF-137: the original's `boundaryCurve` getter returns the resolved
/// ObjectCollection of edges/curves; the model returns the stored source form.
#[test]
#[ignore = "needs differential confirmation"]
fn patch_boundary_curve_readback_shape() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, PatchBoundaryCurve, PatchFeatures, add_patch};
    use cw_topology::EdgeId;

    let mut comp = Component::new();
    let input = PatchFeatures::create_input(
        PatchBoundaryCurve::BRepEdge(EdgeId::new(7)),
        FeatureOperations::NewBodyFeatureOperation,
    )
    .unwrap();
    add_patch(&mut comp, &input).unwrap();
    // The model reports the source form verbatim (not a resolved collection).
    assert_eq!(
        PatchFeatures::new(&comp).item(0).unwrap().boundary_curve(),
        Some(&PatchBoundaryCurve::BRepEdge(EdgeId::new(7)))
    );
}

/// CF-138: `add` with continuity arrays whose length differs from the
/// boundary edge count — the model accepts any lengths (the length against
/// the edge count is settled only for `setContinuity` agreement, not at add).
#[test]
#[ignore = "needs differential confirmation"]
fn patch_continuity_length_at_add() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, PatchBoundaryCurve, PatchFeatures, add_patch};
    use cw_topology::EdgeId;

    let mut comp = Component::new();
    let mut input = PatchFeatures::create_input(
        PatchBoundaryCurve::BRepEdge(EdgeId::new(0)),
        FeatureOperations::NewBodyFeatureOperation,
    )
    .unwrap();
    // One boundary edge, three continuity entries: the model accepts at add.
    assert!(
        input
            .set_continuity(
                Some(vec![1, 2, 0]),
                Some(vec![0.5; 3]),
                Some(vec![false; 3])
            )
            .unwrap()
    );
    let id = add_patch(&mut comp, &input).unwrap();
    comp.roll_to(id).unwrap();
    assert_eq!(
        PatchFeatures::new(&comp)
            .item(0)
            .unwrap()
            .continuity_values(),
        Some(&[1, 2, 0][..])
    );
}

/// CF-139: the closedness rules (an open curve/edge gets connected entities
/// found to close the loop; a collection or Path must be closed) are BRep
/// properties; the model applies no closedness check.
#[test]
#[ignore = "needs differential confirmation"]
fn patch_boundary_closedness_rules() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, PatchBoundaryCurve, PatchFeatures, add_patch};
    use cw_topology::EdgeId;

    let mut comp = Component::new();
    // A single open BRep edge: §5.2 says Fusion would find connected edges to
    // close the loop; the model accepts the source unchanged.
    let input = PatchFeatures::create_input(
        PatchBoundaryCurve::BRepEdge(EdgeId::new(0)),
        FeatureOperations::NewBodyFeatureOperation,
    )
    .unwrap();
    assert!(add_patch(&mut comp, &input).is_ok());
}

/// CF-140: the feature `setContinuity` commits as one named undo step (a
/// failed commit is code 2); the model stores the arrays directly with no
/// undo machinery.
#[test]
#[ignore = "needs differential confirmation"]
fn patch_set_continuity_undo_commit() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, PatchBoundaryCurve, PatchFeature, PatchFeatures, add_patch};
    use cw_topology::EdgeId;

    let mut comp = Component::new();
    let input = PatchFeatures::create_input(
        PatchBoundaryCurve::BRepEdge(EdgeId::new(0)),
        FeatureOperations::NewBodyFeatureOperation,
    )
    .unwrap();
    let id = add_patch(&mut comp, &input).unwrap();
    comp.roll_to(id).unwrap();
    // The model commits by direct store (no named undo step exists here).
    assert!(
        PatchFeature::set_continuity(
            &mut comp,
            id,
            Some(vec![1]),
            Some(vec![0.5]),
            Some(vec![true])
        )
        .unwrap()
    );
    let feature = PatchFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.continuity_values(), Some(&[1][..]));
    assert_eq!(feature.continuity_weights(), Some(&[0.5][..]));
    assert_eq!(feature.continuity_flipped(), Some(&[true][..]));
    // A successful setContinuity cleared the grouping (§22.1 fixtures).
    assert!(!feature.is_group_edges().unwrap());
}

/// CF-141: §5.2 settles no rule for `add` on an input built without
/// `createInput` (no boundary curve); the model accepts it.
#[test]
#[ignore = "needs differential confirmation"]
fn patch_add_without_boundary_curve() {
    use cw_features::{Component, PatchFeatureInput, PatchFeatures, add_patch};

    let mut comp = Component::new();
    // The constructor default (operation 3) with no boundary curve: the model
    // accepts the add.
    let input = PatchFeatureInput::new();
    assert_eq!(PatchFeatures::new(&comp).count(), 0);
    let id = add_patch(&mut comp, &input);
    assert!(id.is_ok());
}

/// CF-142: §6.1 states that a single-curve input with a chaining option
/// gathers connected/tangent neighbours (searching only inside the same
/// sketch or among open edges of the same open body). The model stores the
/// input entities alone. The externally constructible edge case: option 2
/// on a BRep edge returns the edge alone. (The sketch-curve rule — options
/// 1/2 store the curve alone — is covered by the module test
/// `create_sketch_curve_options`.)
#[test]
#[ignore = "needs differential confirmation"]
fn path_chained_neighbour_results() {
    use cw_features::{ChainedCurveOptions, ChainedCurveSource, PathEntity, create_path};
    use cw_topology::EdgeId;

    // The original gathers tangent-connected edges; the model returns the
    // input edge alone.
    let path = create_path(
        ChainedCurveSource::BRepEdge(EdgeId::new(3)),
        ChainedCurveOptions::TangentChainedCurves,
    )
    .unwrap();
    assert_eq!(path.entities(), &[PathEntity::BRepEdge(EdgeId::new(3))]);
}

/// CF-143: §6.1 states that a BRep edge whose curve is closed ignores the
/// option (the edge alone is used, never a failure); option 1 otherwise
/// fails with code 3. The model settles the exception from the registered
/// curve geometry; the pin's edge is unregistered, so the settled
/// handle-layer assumption (non-closed) applies and option 1 fails with
/// code 3 unconditionally there.
#[test]
#[ignore = "needs differential confirmation"]
fn path_closed_edge_option_one() {
    use cw_features::error::FeatureErrorCode;
    use cw_features::{ChainedCurveOptions, ChainedCurveSource, create_path};
    use cw_topology::EdgeId;

    let err = create_path(
        ChainedCurveSource::BRepEdge(EdgeId::new(0)),
        ChainedCurveOptions::ConnectedChainedCurves,
    )
    .unwrap_err();
    assert!(matches!(
        err,
        cw_features::error::FeatureError::InvalidArgument("chainOptions")
    ));
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    // The original's closed-curve exception needs the registered curve
    // geometry; the pin's unregistered edge keeps the settled assumption.
}

/// CF-144: §6.1 states that options 3/4 require the edge to be a free
/// (boundary) edge of an open BRepBody, otherwise code 3. The model settles
/// the precondition from the registered geometry's free-edge flag; the pin's
/// edge is unregistered, so the settled assumption (accepted) applies.
#[test]
#[ignore = "needs differential confirmation"]
fn path_free_edge_precondition() {
    use cw_features::{ChainedCurveOptions, ChainedCurveSource, PathEntity, create_path};
    use cw_topology::EdgeId;

    // The original would reject a non-free edge with code 3; the model
    // accepts it for both options (the precondition needs the registered
    // geometry, which the pin's edge lacks).
    for options in [
        ChainedCurveOptions::OpenEdgesChainedCurves,
        ChainedCurveOptions::TangentAndOpenEdgesChainedCurves,
    ] {
        let path = create_path(ChainedCurveSource::BRepEdge(EdgeId::new(1)), options).unwrap();
        assert_eq!(path.entities(), &[PathEntity::BRepEdge(EdgeId::new(1))]);
    }
}

/// CF-145: §6.1 states that an ObjectCollection input uses exactly the given
/// curves, which must meet end to end. The model settles the endpoint
/// agreement from the registered geometry; the pin's edges are unregistered,
/// so the settled assumption (accepted verbatim) applies.
#[test]
#[ignore = "needs differential confirmation"]
fn path_collection_end_to_end() {
    use cw_features::{ChainedCurveOptions, ChainedCurveSource, PathEntity, create_path};
    use cw_topology::EdgeId;

    // Two edges that the original would reject unless they meet end to end;
    // the model stores them verbatim (the end-to-end check needs the
    // registered geometry, which the pin's edges lack).
    let entities = vec![
        PathEntity::BRepEdge(EdgeId::new(0)),
        PathEntity::BRepEdge(EdgeId::new(1)),
    ];
    let path = create_path(
        ChainedCurveSource::Collection(entities.clone()),
        ChainedCurveOptions::NoChainedCurves,
    )
    .unwrap();
    assert_eq!(path.entities(), entities.as_slice());
}

/// CF-146: Stitch is not in the §23.3 name-key table; the model follows the
/// Revolve precedent (provisional key and display name).
#[test]
#[ignore = "needs differential confirmation"]
fn stitch_default_name_key() {
    use cw_features::FeatureClass;

    assert_eq!(FeatureClass::Stitch.default_name_key(), "FeatureStitch");
    assert_eq!(
        FeatureClass::Stitch.class_type(),
        "adsk::fusion::StitchFeature"
    );
    assert_eq!(FeatureClass::Stitch.default_name(), "Stitch");
    assert!(FeatureClass::Stitch.is_proxyable());
}

/// CF-147: §24.6 has no stitch row; the model allocates the tolerance
/// ModelParameter with the provisional role "stitchingTol" (the §21.2
/// persisted field name of the stitch feature).
#[test]
#[ignore = "needs differential confirmation"]
fn stitch_tolerance_role_provisional() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, StitchFeatures, ValueInput, add_stitch};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let input = StitchFeatures::create_input(
        vec![BodyId::new(0)],
        ValueInput::Real(0.01),
        FeatureOperations::NewBodyFeatureOperation,
    );
    add_stitch(&mut comp, &input).unwrap();
    let feature = StitchFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.tolerance().unwrap().role(), "stitchingTol");
}

/// CF-148: §11.1 documents no value filter for the stitch operation (unlike
/// the §5.1 offset rule); the model stores any raw integer and defaults the
/// bare input to 0.
#[test]
#[ignore = "needs differential confirmation"]
fn stitch_operation_filter_unconfirmed() {
    use cw_features::{Component, StitchFeatureInput, StitchFeatures, ValueInput, add_stitch};
    use cw_topology::BodyId;

    // The bare input carries the constructor default 0 through add.
    let mut comp = Component::new();
    let mut input = StitchFeatureInput::new();
    input
        .set_stitch_surfaces(Some(vec![BodyId::new(0)]))
        .unwrap();
    input.set_tolerance(Some(ValueInput::Real(0.01))).unwrap();
    add_stitch(&mut comp, &input).unwrap();
    assert_eq!(
        StitchFeatures::new(&comp).item(0).unwrap().operation(),
        Some(0)
    );

    // An out-of-range operation passes the raw createInput and add untouched.
    let mut comp = Component::new();
    let input = StitchFeatures::create_input_raw(
        Some(vec![BodyId::new(0)]),
        Some(ValueInput::Real(0.01)),
        9,
    )
    .unwrap();
    add_stitch(&mut comp, &input).unwrap();
    assert_eq!(
        StitchFeatures::new(&comp).item(0).unwrap().operation(),
        Some(9)
    );
}

/// CF-149: §11.1 states no empty-list rule for the stitch family; the model
/// accepts an empty surface list at createInput and add.
#[test]
#[ignore = "needs differential confirmation"]
fn stitch_add_empty_surfaces() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, StitchFeatures, ValueInput, add_stitch};

    let mut comp = Component::new();
    let input = StitchFeatures::create_input(
        Vec::new(),
        ValueInput::Real(0.01),
        FeatureOperations::NewBodyFeatureOperation,
    );
    add_stitch(&mut comp, &input).unwrap();
    assert_eq!(
        StitchFeatures::new(&comp)
            .item(0)
            .unwrap()
            .stitch_surfaces(),
        Some(&[][..])
    );
}

/// CF-150: Thicken is not in the §23.3 name-key table; the model follows the
/// Revolve precedent (provisional key and display name).
#[test]
#[ignore = "needs differential confirmation"]
fn thicken_default_name_key() {
    use cw_features::FeatureClass;

    assert_eq!(FeatureClass::Thicken.default_name_key(), "FeatureThicken");
    assert_eq!(
        FeatureClass::Thicken.class_type(),
        "adsk::fusion::ThickenFeature"
    );
    assert_eq!(FeatureClass::Thicken.default_name(), "Thicken");
    assert!(FeatureClass::Thicken.is_proxyable());
}

/// CF-151: §24.6 has no thicken row; the model allocates the thickness
/// ModelParameter with the provisional role "rThickness" (the §21.2 persisted
/// field name of the thicken feature).
#[test]
#[ignore = "needs differential confirmation"]
fn thicken_thickness_role_provisional() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, ThickenFeatures, ValueInput, add_thicken};
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let input = ThickenFeatures::create_input(
        vec![FaceId::new(0)],
        ValueInput::Real(0.25),
        false,
        FeatureOperations::NewBodyFeatureOperation,
        true,
    );
    add_thicken(&mut comp, &input).unwrap();
    let feature = ThickenFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.thickness().unwrap().role(), "rThickness");
}

/// CF-152: §11.3 documents no value filter for the thicken operation (unlike
/// the §5.1 offset rule); the model stores any raw integer and defaults the
/// bare input to 0.
#[test]
#[ignore = "needs differential confirmation"]
fn thicken_operation_filter_unconfirmed() {
    use cw_features::{Component, ThickenFeatureInput, ThickenFeatures, ValueInput, add_thicken};
    use cw_topology::FaceId;

    // The bare input carries the constructor default 0 through add.
    let mut comp = Component::new();
    let mut input = ThickenFeatureInput::new();
    input.set_input_faces(Some(vec![FaceId::new(0)])).unwrap();
    input.set_thickness(Some(ValueInput::Real(0.25))).unwrap();
    add_thicken(&mut comp, &input).unwrap();
    assert_eq!(
        ThickenFeatures::new(&comp).item(0).unwrap().operation(),
        Some(0)
    );

    // An out-of-range operation passes the raw createInput and add untouched.
    let mut comp = Component::new();
    let input = ThickenFeatures::create_input_raw(
        Some(vec![FaceId::new(0)]),
        Some(ValueInput::Real(0.25)),
        false,
        9,
        true,
    )
    .unwrap();
    add_thicken(&mut comp, &input).unwrap();
    assert_eq!(
        ThickenFeatures::new(&comp).item(0).unwrap().operation(),
        Some(9)
    );
}

/// CF-153: §11.3 states no empty-list rule for the thicken family; the model
/// accepts an empty face list at createInput and add.
#[test]
#[ignore = "needs differential confirmation"]
fn thicken_add_empty_faces() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, ThickenFeatures, ValueInput, add_thicken};

    let mut comp = Component::new();
    let input = ThickenFeatures::create_input(
        Vec::new(),
        ValueInput::Real(0.25),
        false,
        FeatureOperations::NewBodyFeatureOperation,
        true,
    );
    add_thicken(&mut comp, &input).unwrap();
    assert_eq!(
        ThickenFeatures::new(&comp).item(0).unwrap().input_faces(),
        Some(&[][..])
    );
}

/// CF-154: the §21.1c member listing for ThickenFeatureInput names no
/// targetBaseFeature member, but the §21.1 property table lists
/// it RW; the model stores the field.
#[test]
#[ignore = "needs differential confirmation"]
fn thicken_input_target_base_feature_gap() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, ThickenFeatureInput, ThickenFeatures, ValueInput, add_thicken};
    use cw_topology::FaceId;

    // The id comes from a live feature (FeatureId has no public constructor).
    let mut comp = Component::new();
    let first = ThickenFeatures::create_input(
        vec![FaceId::new(0)],
        ValueInput::Real(0.25),
        false,
        FeatureOperations::NewBodyFeatureOperation,
        true,
    );
    add_thicken(&mut comp, &first).unwrap();
    let base = ThickenFeatures::new(&comp).item(0).unwrap().id();

    let mut input = ThickenFeatureInput::new();
    assert!(input.set_target_base_feature(Some(base)));
    assert_eq!(input.target_base_feature(), Some(base));
    input.set_target_base_feature(None);
    assert!(input.target_base_feature().is_none());
}

/// CF-155: §22.1 observed the persisted rThickness doubling for a symmetric
/// thicken (input 0.25 stored 0.5); the model stores the input verbatim in
/// the state and allocates the ModelParameter with the shared add body's
/// expression "0".
#[test]
#[ignore = "needs differential confirmation"]
fn thicken_symmetric_thickness_doubling() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, ThickenFeatures, ValueInput, add_thicken};
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let input = ThickenFeatures::create_input(
        vec![FaceId::new(0)],
        ValueInput::Real(0.25),
        true,
        FeatureOperations::NewBodyFeatureOperation,
        true,
    );
    add_thicken(&mut comp, &input).unwrap();
    // The state carries the input value 0.25 verbatim; the original persisted
    // 0.5 (the total span) for the symmetric case. The ModelParameter carries
    // the shared add body's expression "0" either way.
    let feature = ThickenFeatures::new(&comp).item(0).unwrap();
    let param = feature.thickness().expect("the thickness parameter");
    assert_eq!(param.expression(), "0");
}

/// CF-156: the §23.3 table has no surface delete face row; the model follows
/// the Revolve precedent with the provisional key `FeatureSurfaceDeleteFace`
/// and the provisional display name `Surface Delete Face`.
#[test]
#[ignore = "needs differential confirmation"]
fn surface_delete_face_default_name_key() {
    use cw_features::FeatureClass;
    use cw_features::{Component, SurfaceDeleteFaceFeatures, add_surface_delete_face};

    let mut comp = Component::new();
    add_surface_delete_face(&mut comp, vec![cw_topology::FaceId::new(0)]).unwrap();
    assert_eq!(
        FeatureClass::SurfaceDeleteFace.default_name_key(),
        "FeatureSurfaceDeleteFace"
    );
    let feature = SurfaceDeleteFaceFeatures::new(&comp).item(0).unwrap();
    // The model's provisional name: the display string plus the running number.
    assert_eq!(feature.feature().unwrap().name(), "Surface Delete Face1");
}

/// CF-157: the §11.2 header says `deletedFaces` "needs rollTo", but §21.1d
/// does not list the class and its preamble settles that an unlisted member
/// runs no roll-back check at the API layer. The model's setter stores
/// without the gate.
#[test]
#[ignore = "needs differential confirmation"]
fn surface_delete_face_setter_runs_no_rollback_gate() {
    use cw_features::{
        Component, SurfaceDeleteFaceFeature, SurfaceDeleteFaceFeatures, add_surface_delete_face,
    };
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let id = add_surface_delete_face(&mut comp, vec![FaceId::new(0)]).unwrap();
    // The marker sits at the end — the feature is not rolled back — and the
    // ungated setter still succeeds.
    comp.rollback_state(id)
        .check()
        .expect_err("the gate itself fails for the marker position");
    SurfaceDeleteFaceFeature::set_deleted_faces(&mut comp, id, vec![FaceId::new(5)]).unwrap();
    assert_eq!(
        SurfaceDeleteFaceFeatures::new(&comp)
            .item(0)
            .unwrap()
            .deleted_faces(),
        Some(&[FaceId::new(5)][..])
    );
}

/// CF-158: §11.2 states no empty-list rule for the family; the model accepts
/// an empty face list at `add`.
#[test]
#[ignore = "needs differential confirmation"]
fn surface_delete_face_add_empty_faces() {
    use cw_features::{Component, SurfaceDeleteFaceFeatures, add_surface_delete_face};

    let mut comp = Component::new();
    add_surface_delete_face(&mut comp, Vec::new()).unwrap();
    assert_eq!(
        SurfaceDeleteFaceFeatures::new(&comp)
            .item(0)
            .unwrap()
            .deleted_faces(),
        Some(&[][..])
    );
}

/// CF-159: §23.3 settles the key as `FeatureCopyPasteBodies`, but the
/// alternate `FeatureCopyPaste` belongs to the paste-instance class — which
/// of the two modeling classes names the API feature's timeline node is not
/// settled. The model names the feature from the `*Bodies` class.
#[test]
#[ignore = "needs differential confirmation"]
fn paste_timeline_name_source() {
    use cw_features::{
        Component, CopyPasteBodies, CutPasteBodies, add_copy_paste_bodies, add_cut_paste_bodies,
    };
    use cw_topology::BodyId;

    let mut comp = Component::new();
    add_copy_paste_bodies(&mut comp, vec![BodyId::new(0)]).unwrap();
    add_cut_paste_bodies(&mut comp, vec![BodyId::new(1)]).unwrap();
    let copy = CopyPasteBodies::new(&comp).item(0).unwrap();
    let cut = CutPasteBodies::new(&comp).item(0).unwrap();
    // The model's provisional names: the display string plus the running
    // number. Which Dc class actually owns the timeline name is the open
    // question.
    assert_eq!(copy.feature().unwrap().name(), "Paste Bodies1");
    assert_eq!(cut.feature().unwrap().name(), "Cut Bodies1");
}

/// CF-160: §19 states no empty-list rule for either paste family; the model
/// accepts an empty source list at `add`.
#[test]
#[ignore = "needs differential confirmation"]
fn paste_add_empty_source_bodies() {
    use cw_features::{
        Component, CopyPasteBodies, CutPasteBodies, add_copy_paste_bodies, add_cut_paste_bodies,
    };

    let mut comp = Component::new();
    add_copy_paste_bodies(&mut comp, Vec::new()).unwrap();
    add_cut_paste_bodies(&mut comp, Vec::new()).unwrap();
    // The copy readback is ungated (§1.6): the empty list reads directly.
    assert_eq!(
        CopyPasteBodies::new(&comp)
            .item(0)
            .unwrap()
            .source_body()
            .unwrap(),
        &[][..]
    );
    // The cut readback is gated (§1.6/§24.7): roll back first.
    let id = CutPasteBodies::new(&comp).item(0).unwrap().id();
    comp.roll_to(id).unwrap();
    assert_eq!(
        CutPasteBodies::new(&comp)
            .item(0)
            .unwrap()
            .source_body()
            .unwrap(),
        &[][..]
    );
}

/// CF-161: §20 states no empty-list rule for the family; the model accepts
/// an empty face list at `add` (the surface delete face precedent, CF-158).
#[test]
#[ignore = "needs differential confirmation"]
fn delete_face_add_empty_faces() {
    use cw_features::{Component, DeleteFaceFeatures, add_delete_face};

    let mut comp = Component::new();
    add_delete_face(&mut comp, Vec::new()).unwrap();
    let id = DeleteFaceFeatures::new(&comp).item(0).unwrap().id();
    // The getter is gated (§1.6): roll back first.
    comp.roll_to(id).unwrap();
    assert_eq!(
        DeleteFaceFeatures::new(&comp)
            .item(0)
            .unwrap()
            .deleted_faces()
            .unwrap(),
        &[][..]
    );
}

/// CF-162: §20 states that `add` returns null when healing fails and that
/// the setter can fail if the result cannot be healed. Healing is geometry:
/// the API-layer model always succeeds at both paths.
#[test]
#[ignore = "needs differential confirmation"]
fn delete_face_heal_failure_unmodelled() {
    use cw_features::{Component, DeleteFaceFeature, DeleteFaceFeatures, add_delete_face};
    use cw_topology::FaceId;

    let mut comp = Component::new();
    // Any face list — including one a heal could plausibly fail on — is
    // accepted by the model.
    add_delete_face(&mut comp, vec![FaceId::new(0), FaceId::new(1)]).unwrap();
    let id = DeleteFaceFeatures::new(&comp).item(0).unwrap().id();
    comp.roll_to(id).unwrap();
    // The setter succeeds whenever the gate passes; whether a failed heal
    // keeps the old face set is unsettled (CF-162).
    DeleteFaceFeature::set_deleted_faces(&mut comp, id, vec![FaceId::new(5)]).unwrap();
    assert_eq!(
        DeleteFaceFeatures::new(&comp)
            .item(0)
            .unwrap()
            .deleted_faces()
            .unwrap(),
        &[FaceId::new(5)][..]
    );
}

/// CF-163: §1.6's gated-getter list includes `CutPasteBody.sourceBody` but
/// not `CopyPasteBody.sourceBody`, and §24.7 agrees. The model gates the cut
/// readback and leaves the copy readback ungated.
#[test]
#[ignore = "needs differential confirmation"]
fn paste_source_body_gate_asymmetry() {
    use cw_features::{
        Component, CopyPasteBodies, CutPasteBodies, add_copy_paste_bodies, add_cut_paste_bodies,
    };
    use cw_topology::BodyId;

    let mut comp = Component::new();
    add_copy_paste_bodies(&mut comp, vec![BodyId::new(0)]).unwrap();
    let cut_id = { add_cut_paste_bodies(&mut comp, vec![BodyId::new(1)]).unwrap() };

    // The marker sits at the end — neither feature is rolled back.
    // The copy read succeeds ungated.
    assert_eq!(
        CopyPasteBodies::new(&comp)
            .item(0)
            .unwrap()
            .source_body()
            .unwrap(),
        &[BodyId::new(0)][..]
    );
    // The cut read fails with code 3.
    let err = CutPasteBodies::new(&comp)
        .item(0)
        .unwrap()
        .source_body()
        .unwrap_err();
    assert_eq!(err.code(), cw_features::FeatureErrorCode::BadApiCallError);

    // After rollTo the cut read succeeds.
    comp.roll_to(cut_id).unwrap();
    assert_eq!(
        CutPasteBodies::new(&comp)
            .item(0)
            .unwrap()
            .source_body()
            .unwrap(),
        &[BodyId::new(1)][..]
    );
}

/// CF-164: §18 `createInput` needs a design identity to compare the source
/// against (a design cannot derive from itself). The crate has no `Design`
/// type; the model gives each component one design identity
/// (`Component::design_id`, process-wide allocator starting at 1) and
/// compares against it (flat scope model).
#[test]
#[ignore = "needs differential confirmation"]
fn derive_design_identity_flat_scope() {
    use cw_features::{Component, DeriveFeatures};

    let comp = Component::new();
    // A foreign design is accepted.
    let other = Component::new();
    assert!(DeriveFeatures::create_input(&comp, other.design_id()).is_ok());
    // The same design is rejected with code 3.
    let err = DeriveFeatures::create_input(&comp, comp.design_id()).unwrap_err();
    assert_eq!(err.code(), cw_features::FeatureErrorCode::BadApiCallError);
}

/// CF-165: §18 lists the entity kinds a derive can include or exclude but
/// does not settle the raw `Base[]` representation. The model carries the
/// four kinds with crate id types (BRepBody, ConstructionPlane, Occurrence,
/// Component) as their ids and the rest as raw `u64` handles, with
/// `Other(u64)` for the open set.
#[test]
#[ignore = "needs differential confirmation"]
fn derive_entity_raw_representation() {
    use cw_features::{DeriveEntity, DeriveFeatures};
    use cw_topology::BodyId;

    let comp = Component::new();
    let other = Component::new();
    let mut input = DeriveFeatures::create_input(&comp, other.design_id()).unwrap();
    let entities = vec![
        DeriveEntity::BRepBody(BodyId::new(0)),
        DeriveEntity::MeshBody(7),
        DeriveEntity::Sketch(8),
        DeriveEntity::ConstructionPlane(cw_features::PlaneId::new(1)),
        DeriveEntity::Occurrence(cw_features::OccurrenceId::new(
            cw_features::ComponentId::NULL,
            2,
        )),
        DeriveEntity::Component(cw_features::ComponentId::NULL),
        DeriveEntity::FlatPattern(9),
        DeriveEntity::Canvas(10),
        DeriveEntity::Other(11),
    ];
    input.set_source_entities(Some(entities.clone())).unwrap();
    assert_eq!(input.source_entities(), &entities[..]);
}

/// CF-166: §18/D-B4: `breakLink()` severs the source link; the derived
/// content becomes base features that appear in the timeline. The model
/// materializes the conversion as one base feature per included source
/// entity and leaves the source design and the entity lists stored —
/// the exact node count and placement are unsettled (U-DV2).
#[test]
#[ignore = "needs differential confirmation"]
fn derive_break_link_aftermath() {
    use cw_features::{Component, DeriveEntity, DeriveFeature, DeriveFeatures, add_derive};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let other = Component::new();
    let mut input = DeriveFeatures::create_input(&comp, other.design_id()).unwrap();
    input
        .set_source_entities(Some(vec![DeriveEntity::BRepBody(BodyId::new(0))]))
        .unwrap();
    let id = add_derive(&mut comp, Some(&input)).unwrap();
    comp.roll_to(id).unwrap();

    assert!(DeriveFeature::break_link(&mut comp, id).unwrap());
    let state = comp.derive_state(id).unwrap();
    assert!(state.link_broken());
    // The source design and the entity lists stay stored (CF-166).
    assert!(state.source_design().is_some());
    assert_eq!(state.source_entities().len(), 1);
}

/// CF-167: §18: `documentReference -> core::DocumentReference` persists
/// (§1.9); the model stores no document reference at the state layer.
/// The two entity mapping calls are modelled per D-B1 (the id maps the
/// compute records; `getSourceEntity`/`getDerivedEntity` resolve through
/// them and fail with null) — only the document reference stays open.
#[test]
#[ignore = "needs differential confirmation"]
fn derive_document_reference_unmodelled() {
    use cw_features::{Component, DeriveEntity, DeriveFeatures, add_derive};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let other = Component::new();
    let mut input = DeriveFeatures::create_input(&comp, other.design_id()).unwrap();
    input
        .set_source_entities(Some(vec![DeriveEntity::BRepBody(BodyId::new(0))]))
        .unwrap();
    let id = add_derive(&mut comp, Some(&input)).unwrap();
    comp.roll_to(id).unwrap();

    // The state layer stores no document reference.
    let state = comp.derive_state(id).unwrap();
    assert!(state.source_design().is_some());
    assert_eq!(state.source_entities().len(), 1);
    // The mapping calls are modelled (D-B1): the id maps the compute
    // records and the two resolution calls fail with null on an unmapped
    // entity (forward and reverse id maps).
}

/// CF-168: §18 states no empty-list rule for the family (§24.7 lists only
/// the null input at `add`). The model accepts an empty source list at
/// `add`.
#[test]
#[ignore = "needs differential confirmation"]
fn derive_add_empty_source_entities() {
    use cw_features::{Component, DeriveFeatures, add_derive};

    let mut comp = Component::new();
    let other = Component::new();
    let input = DeriveFeatures::create_input(&comp, other.design_id()).unwrap();
    let id = add_derive(&mut comp, Some(&input)).unwrap();
    comp.roll_to(id).unwrap();
    let feature = DeriveFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.source_entities().unwrap(), &[][..]);
}

/// CF-169: §18: the `Derive` class name key is `ExternalDeriveFeatureName_Short`
/// (the name comes from the add-in or the source design). The `sourceAsset`
/// label and the stored name are unsettled as to which lands on the timeline
/// node. The model names the feature from the class default (§23.3 house
/// pattern): "Derive1".
#[test]
#[ignore = "needs differential confirmation"]
fn derive_timeline_name() {
    use cw_features::{Component, DeriveFeatures, add_derive};

    let mut comp = Component::new();
    let other = Component::new();
    let input = DeriveFeatures::create_input(&comp, other.design_id()).unwrap();
    let id = add_derive(&mut comp, Some(&input)).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "Derive1");
}

/// CF-170: §24.7's input row lists only the null `sourceEntities` as a throw
/// site; the null `excludedEntities` follows the general null-object rule
/// (the model rejects it with code 3).
#[test]
#[ignore = "needs differential confirmation"]
fn derive_input_null_excluded_entities() {
    use cw_features::{Component, DeriveFeatures};

    let comp = Component::new();
    let other = Component::new();
    let mut input = DeriveFeatures::create_input(&comp, other.design_id()).unwrap();
    let err = input.set_excluded_entities(None).unwrap_err();
    assert_eq!(err.code(), cw_features::FeatureErrorCode::BadApiCallError);
}

/// CF-171: §24.7 lists "the source document cannot be loaded" as a
/// feature-getter failure site. The load condition is compute-layer; the state
/// layer returns the stored value unconditionally (ungated readers, §1.6).
#[test]
#[ignore = "needs differential confirmation"]
fn derive_load_failure_getters() {
    use cw_features::{Component, DeriveEntity, DeriveFeatures, add_derive};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let other = Component::new();
    let mut input = DeriveFeatures::create_input(&comp, other.design_id()).unwrap();
    input
        .set_source_entities(Some(vec![DeriveEntity::BRepBody(BodyId::new(0))]))
        .unwrap();
    let id = add_derive(&mut comp, Some(&input)).unwrap();
    comp.roll_to(id).unwrap();

    // The state layer returns the stored value unconditionally; the
    // load-failure sites are compute-layer.
    let feature = DeriveFeatures::new(&comp).item(0).unwrap();
    assert!(feature.source_design().is_some());
    assert_eq!(feature.source_entities().unwrap().len(), 1);
}

/// CF-172: §18: `setSourceEntities(entities, excludedEntities) -> bool`
/// replaces both lists together. The model returns true whenever the
/// roll-back gate passes; what makes the original return false is
/// unsettled.
#[test]
#[ignore = "needs differential confirmation"]
fn derive_set_source_entities_bool() {
    use cw_features::{Component, DeriveEntity, DeriveFeature, DeriveFeatures, add_derive};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let other = Component::new();
    let mut input = DeriveFeatures::create_input(&comp, other.design_id()).unwrap();
    input
        .set_source_entities(Some(vec![DeriveEntity::BRepBody(BodyId::new(0))]))
        .unwrap();
    let id = add_derive(&mut comp, Some(&input)).unwrap();
    comp.roll_to(id).unwrap();

    // The model returns true whenever the gate passes.
    assert!(
        DeriveFeature::set_source_entities(
            &mut comp,
            id,
            vec![DeriveEntity::BRepBody(BodyId::new(1))],
            vec![DeriveEntity::BRepBody(BodyId::new(2))],
        )
        .unwrap()
    );
    let state = comp.derive_state(id).unwrap();
    assert_eq!(state.source_entities().len(), 1);
    assert_eq!(state.excluded_entities().len(), 1);
}

/// CF-173: the base feature's owned construction/sketch/mesh items are stored
/// as opaque u64 handles (the DeriveEntity opaque-payload precedent); this
/// layer models no typed owned-item handles.
#[test]
#[ignore = "needs differential confirmation"]
fn base_owned_items_opaque_handles() {
    use cw_features::{BaseFeatureFeatures, add_base_feature};

    let mut comp = Component::new();
    let id = add_base_feature(&mut comp).unwrap();
    comp.roll_to(id).unwrap();

    let feature = BaseFeatureFeatures::new(&comp).item(0).unwrap();
    // The getters hand back opaque handles, not typed entities.
    assert!(feature.construction_planes().unwrap().is_empty());
    assert!(feature.construction_axes().unwrap().is_empty());
    assert!(feature.construction_points().unwrap().is_empty());
    assert!(feature.sketches().unwrap().is_empty());
    assert!(feature.mesh_bodies().unwrap().is_empty());
    let state = comp.base_feature_state(id).unwrap();
    let _: &[u64] = state.construction_planes();
}

/// CF-174: the finishEdit source→result body copy and the updateBody geometry
/// copy are compute-layer operations; the state layer stores the source-body
/// list and the edit mode only, and updateBody validates membership.
#[test]
#[ignore = "needs differential confirmation"]
fn base_body_copies_compute_layer() {
    use cw_features::{BaseFeature, BaseFeatureFeatures, add_base_feature};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let id = add_base_feature(&mut comp).unwrap();
    let mut state = cw_features::BaseFeatureState::new();
    state.set_source_bodies(vec![BodyId::new(0)]);
    comp.set_base_feature_state(id, state);

    // finishEdit always returns true (finding A) — before the view borrows comp.
    assert!(BaseFeature::finish_edit(&mut comp, id));

    let feature = BaseFeatureFeatures::new(&comp).item(0).unwrap();
    // The source-body list survives the edit toggle.
    assert_eq!(feature.source_bodies().unwrap(), &[BodyId::new(0)][..]);
    // The membership check passes for a stored source body; the geometry copy
    // itself is the compute layer.
    assert!(feature.update_body(BodyId::new(0), BodyId::new(1)));
    // Unknown handles fail.
    assert!(!feature.update_body(BodyId::new(7), BodyId::new(1)));
}

/// CF-175: §17's `tSplineBodies` (TSplineBodies collection) and PREVIEW
/// `tSplineManager` are the T-Spline map's scope (tspline-mesh-volume.md;
/// cw-tspline models the collection with `BodiesOwner::FormFeature`). The
/// state layer stores the form edit mode only; the bridge is a later
/// integration step.
#[test]
#[ignore = "needs differential confirmation"]
fn form_tspline_members_unmodelled() {
    use cw_features::{Component, FormFeature, FormFeatures, add_form};

    let mut comp = Component::new();
    let id = add_form(&mut comp).unwrap();
    comp.roll_to(id).unwrap();

    // The state layer stores the edit mode only — no T-Spline bodies and no
    // manipulation manager (the persisted T-Spline feature carries
    // subDSurfaces/rTSplineToolBody; the kernel is tspline-mesh-volume.md).
    let state = comp.form_state(id).unwrap();
    assert!(!state.is_editing());
    FormFeature::start_edit(&mut comp, id);
    assert!(comp.form_state(id).unwrap().is_editing());
    let feature = FormFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.feature().unwrap().name(), "Form1");
}

/// CF-176: §17 finding B settles the finishEdit behaviour (code 3 outside
/// edit mode) but not the status text; the model reports
/// RequestFailed("no form in edit mode").
#[test]
#[ignore = "needs differential confirmation"]
fn form_finish_edit_outside_edit_mode() {
    use cw_features::error::FeatureError;
    use cw_features::{Component, FormFeature, add_form};

    let mut comp = Component::new();
    let id = add_form(&mut comp).unwrap();
    comp.roll_to(id).unwrap();

    // Both attempts on the new form fail with code 3 (finding B).
    let err = FormFeature::finish_edit(&mut comp, id).unwrap_err();
    assert_eq!(
        err.code(),
        cw_features::error::FeatureErrorCode::BadApiCallError
    );
    assert!(matches!(err, FeatureError::RequestFailed(_)));
    let err = FormFeature::finish_edit(&mut comp, id).unwrap_err();
    assert_eq!(
        err.code(),
        cw_features::error::FeatureErrorCode::BadApiCallError
    );
}

/// CF-177: §22.2's `iconFolder` get/set row documents no behaviour and
/// §24.7 lists no failure site for the setter, while `create` requires a
/// non-empty folder on a new registration (finding B). The model stores
/// `Option<String>` and treats a null setter value as clearing the folder.
#[test]
#[ignore = "needs differential confirmation"]
fn custom_definition_icon_folder_setter_null_unsettled() {
    use cw_features::CustomFeatureDefinition;

    let def = CustomFeatureDefinition::create("acme.CF177", "Gear", "/icons").unwrap();
    assert_eq!(def.icon_folder().as_deref(), Some("/icons"));

    // The modelled null semantics: a null setter value clears the folder.
    assert!(def.set_icon_folder(None));
    assert_eq!(def.icon_folder(), None);

    // An empty setter value stores as given (create's empty check does not
    // apply to the setter — it is a separate, undocumented site).
    assert!(def.set_icon_folder(Some("")));
    assert_eq!(def.icon_folder().as_deref(), Some(""));
}

/// CF-178: §22.2 documents `editCommandId` only as the add-in command id run
/// when the user edits the feature — no default, no setter failure mode, and
/// the original's signature returns a string. The model reports the unset
/// state as the empty string.
#[test]
#[ignore = "needs differential confirmation"]
fn custom_definition_edit_command_id_unsettled() {
    use cw_features::CustomFeatureDefinition;

    let def = CustomFeatureDefinition::create("acme.CF178", "Gear", "/icons").unwrap();

    // The unset state reads back as the empty string (the original's
    // `-> string` signature).
    assert_eq!(def.edit_command_id(), "");

    // The setter accepts a value and a null (storing the unset state).
    assert!(def.set_edit_command_id(Some("acme.GearEdit")));
    assert_eq!(def.edit_command_id(), "acme.GearEdit");
    assert!(def.set_edit_command_id(None));
    assert_eq!(def.edit_command_id(), "");
}

/// CF-179: §22.4/§22.5 document both-null and both-non-null start/end pairs;
/// a start-only or end-only pair is not described (§24.7 lists only the
/// order site). The model rejects a mixed pair with code 3.
#[test]
#[ignore = "needs differential confirmation"]
fn custom_set_start_and_end_mixed_null_unsettled() {
    use cw_features::{CustomFeature, CustomFeatureDefinition, CustomFeatures, add_custom};

    let mut comp = Component::new();
    let a = comp.add_feature(FeatureClass::Extrude);
    let def = CustomFeatureDefinition::create("acme.CF179", "Gear", "/icons").unwrap();
    let input = CustomFeatures::create_input(def);
    let id = add_custom(&mut comp, Some(&input)).unwrap();

    // The modelled behaviour: a start-only or end-only pair fails code 3 on
    // both the feature setter and (at add) the input setter.
    let err = CustomFeature::set_start_and_end_features(&mut comp, id, Some(a), None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = CustomFeature::set_start_and_end_features(&mut comp, id, None, Some(a)).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// CF-180: §22.2 names each new instance `defaultName` plus a running number.
/// The model keys the counter by definition id — each definition counts its
/// own instances, a rename mid-series continues the counter, and two
/// definitions sharing a default name get independent counters.
#[test]
#[ignore = "needs differential confirmation"]
fn custom_instance_name_counter_scope() {
    use cw_features::{CustomFeatureDefinition, CustomFeatures, add_custom};

    let mut comp = Component::new();
    let gear = CustomFeatureDefinition::create("acme.CF180a", "Gear", "/icons").unwrap();
    let input = CustomFeatures::create_input(gear.clone());
    let id1 = add_custom(&mut comp, Some(&input)).unwrap();
    let id2 = add_custom(&mut comp, Some(&input)).unwrap();
    // The counter runs per definition: Gear1, Gear2.
    assert_eq!(comp.feature(id1).unwrap().name(), "Gear1");
    assert_eq!(comp.feature(id2).unwrap().name(), "Gear2");

    // A rename mid-series continues the counter (not reset): Cog3.
    gear.set_default_name(Some("Cog")).unwrap();
    let id3 = add_custom(&mut comp, Some(&input)).unwrap();
    assert_eq!(comp.feature(id3).unwrap().name(), "Cog3");

    // Two definitions sharing a default name get independent counters: the
    // second definition's series restarts at 1 (its first-instance base is
    // "Gear1", deduped against the first series by unique_name — so the name
    // still starts with "Gear1", not a continued number like "Gear4").
    let gear3 = CustomFeatureDefinition::create("acme.CF180c", "Gear", "/icons").unwrap();
    let input3 = CustomFeatures::create_input(gear3);
    let b1 = add_custom(&mut comp, Some(&input3)).unwrap();
    assert!(comp.feature(b1).unwrap().name().starts_with("Gear1"));
}

/// CF-181: §22.6 `add(id, entity)` with the id unique among the feature's
/// dependencies (§22.4); the header documents the assert-on-failure shape and
/// §24.7 lists no duplicate site. The model rejects the duplicate with code 3
/// — the input side rejects duplicates and the non-null return cannot signal
/// false.
#[test]
#[ignore = "needs differential confirmation"]
fn custom_dependency_add_duplicate_id() {
    use cw_features::{
        Component, CustomDependencyEntity, CustomFeatureDefinition, CustomFeatureDependencies,
        CustomFeatures, add_custom,
    };

    let mut comp = Component::new();
    let def = CustomFeatureDefinition::create("acme.CF181", "Gear", "/icons").unwrap();
    let mut input = CustomFeatures::create_input(def);
    input
        .add_dependency(Some("dep1"), Some(CustomDependencyEntity::Sketch(1)))
        .unwrap();
    let id = add_custom(&mut comp, Some(&input)).unwrap();

    // The modelled behaviour: a duplicate id fails code 3.
    let err = CustomFeatureDependencies::add(
        &mut comp,
        id,
        Some("dep1"),
        Some(CustomDependencyEntity::Sketch(2)),
    )
    .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    // A distinct id is accepted.
    assert!(
        CustomFeatureDependencies::add(
            &mut comp,
            id,
            Some("dep2"),
            Some(CustomDependencyEntity::Sketch(2))
        )
        .is_ok()
    );
    assert_eq!(
        CustomFeatures::new(&comp)
            .item(0)
            .unwrap()
            .dependencies()
            .count(),
        2
    );
}

/// CF-182: §24.7 lists request-failure (status text) sites for the custom
/// row's members. The status values are compute-layer scope and not modelled:
/// the state-layer mutators report success — they fail only at the listed
/// null sites — and the recompute effect is the `recompute_pending` flag.
#[test]
#[ignore = "needs differential confirmation"]
fn custom_surface_request_failures_unmodelled() {
    use cw_features::{
        Component, CustomDependencyEntity, CustomFeature, CustomFeatureDefinition,
        CustomFeatureDependencies, CustomFeatureDependency, CustomFeatures, add_custom,
    };

    let mut comp = Component::new();
    let def = CustomFeatureDefinition::create("acme.CF182", "Gear", "/icons").unwrap();
    let input = CustomFeatures::create_input(def);
    let id = add_custom(&mut comp, Some(&input)).unwrap();
    CustomFeatureDependencies::add(
        &mut comp,
        id,
        Some("dep1"),
        Some(CustomDependencyEntity::Sketch(1)),
    )
    .unwrap();

    // The modelled behaviour: the dependency mutators report success (the
    // recompute effect is the flag, not a failure). Finding 12 moved the
    // mutators to stable-id resolution; the id is unchanged.
    assert!(
        CustomFeatureDependency::set_entity(
            &mut comp,
            id,
            "dep1",
            Some(CustomDependencyEntity::Sketch(2))
        )
        .unwrap()
    );
    assert!(CustomFeatureDependency::delete_me(&mut comp, id, "dep1"));
    assert!(comp.feature(id).unwrap().recompute_pending());

    // The ungated regrouping member reports success too.
    let a = comp.add_feature(FeatureClass::Extrude);
    assert!(CustomFeature::set_start_and_end_features(&mut comp, id, Some(a), Some(a)).unwrap());
}

/// CF-183: §22.7 derives CustomFeatureParameter from ModelParameter with
/// every ModelParameter member; §22.4 states the add creates a ModelParameter
/// the custom feature owns. The owned allocation is deferred: the view carries
/// the members §22.7 adds — id, isVisible (default true) — and the recorded
/// label, value and units read through the stored spec.
#[test]
#[ignore = "needs differential confirmation"]
fn custom_parameter_model_parameter_inheritance_deferred() {
    use cw_features::{
        Component, CustomFeatureDefinition, CustomFeatureParameter, CustomFeatures, ValueInput,
        add_custom,
    };

    let mut comp = Component::new();
    let def = CustomFeatureDefinition::create("acme.CF183", "Gear", "/icons").unwrap();
    let mut input = CustomFeatures::create_input(def);
    input
        .add_custom_parameter(
            Some("p1"),
            Some("Length"),
            Some(ValueInput::Real(5.0)),
            Some("cm"),
            false,
        )
        .unwrap();
    let id = add_custom(&mut comp, Some(&input)).unwrap();

    // The modelled behaviour: the view carries the §22.7 added members; the
    // visibility flag is the stored spec's flag (isVisible=false recorded on
    // the input reads back false).
    let param = CustomFeatures::new(&comp)
        .item(0)
        .unwrap()
        .parameters()
        .item(0)
        .unwrap();
    assert_eq!(param.id(), Some("p1"));
    assert!(!param.is_visible());
    // The setter round-trips.
    assert!(CustomFeatureParameter::set_is_visible(
        &mut comp, id, 0, true
    ));
    assert!(
        CustomFeatures::new(&comp)
            .item(0)
            .unwrap()
            .parameters()
            .item(0)
            .unwrap()
            .is_visible()
    );
}

/// CF-184: the provisional default-name key (`FeatureTrim` / "Trim", Revolve
/// precedent) — the instantiated name is "Trim1" and `itemByName` finds it.
#[test]
#[ignore = "needs differential confirmation"]
fn trim_default_name_key_provisional() {
    let mut comp = Component::new();
    let mut input = cw_features::trim::TrimFeatures::create_input(
        cw_features::trim::TrimTool::ConstructionPlane(cw_features::PlaneId::new(1)),
    );
    input.b_rep_cells().set_selected(0, true).unwrap();
    let id = cw_features::trim::TrimFeatures::add(&mut comp, &mut input).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "Trim1");
    assert!(
        cw_features::trim::TrimFeatures::new(&comp)
            .item_by_name("Trim1")
            .is_some()
    );
    assert!(
        cw_features::trim::TrimFeatures::new(&comp)
            .item_by_name("Trim2")
            .is_none()
    );
}

/// CF-185: the candidate-cell placeholder — `createInput` computes one cell
/// bounded by the tool, unselected; a tool change re-runs the computation and
/// resets the selection.
#[test]
#[ignore = "needs differential confirmation"]
fn trim_candidate_cell_placeholder() {
    let tool = cw_features::trim::TrimTool::BRepFace(cw_topology::FaceId::new(7));
    let mut input = cw_features::trim::TrimFeatures::create_input(tool);
    assert_eq!(input.request(), cw_features::trim::TrimRequest::Open);
    let mut cells = input.b_rep_cells();
    assert_eq!(cells.count(), 1);
    let cell = cells.item(0).unwrap();
    assert_eq!(cell.source_tools(), &[tool][..]);
    assert!(!cell.is_selected());
    // A tool change re-runs the computation: fresh unselected cells.
    cells.set_selected(0, true).unwrap();
    let new_tool = cw_features::trim::TrimTool::ConstructionPlane(cw_features::PlaneId::new(2));
    input.set_trim_tool(Some(new_tool)).unwrap();
    let mut cells = input.b_rep_cells();
    assert_eq!(cells.count(), 1);
    assert!(!cells.item(0).unwrap().is_selected());
}

/// CF-186: `applyCellChanges` with nothing pending commits and returns true
/// (not a throw — the boundary-fill CF-61 analog has no trim counterpart).
#[test]
#[ignore = "needs differential confirmation"]
fn trim_apply_cell_changes_nothing_pending() {
    let mut comp = Component::new();
    let mut input = cw_features::trim::TrimFeatures::create_input(
        cw_features::trim::TrimTool::ConstructionPlane(cw_features::PlaneId::new(1)),
    );
    input.b_rep_cells().set_selected(0, true).unwrap();
    let id = cw_features::trim::TrimFeatures::add(&mut comp, &mut input).unwrap();
    // No selection edits since the commit: nothing pending.
    assert!(!comp.trim_state(id).unwrap().selections_pending());
    comp.roll_to(id).unwrap();
    assert!(cw_features::trim::TrimFeature::apply_cell_changes(&mut comp, id).unwrap());
    assert!(!comp.trim_state(id).unwrap().selections_pending());
}

/// CF-187: `cancel()` discards the open transaction — the return is true even
/// without a live transaction, the cell readback reports zero cells afterwards,
/// and a selection edit on the discarded preview fails with code 3.
#[test]
#[ignore = "needs differential confirmation"]
fn trim_cancel_transaction_aftermath() {
    let mut input = cw_features::trim::TrimFeatures::create_input(
        cw_features::trim::TrimTool::ConstructionPlane(cw_features::PlaneId::new(1)),
    );
    assert!(input.cancel());
    assert_eq!(input.request(), cw_features::trim::TrimRequest::None);
    assert!(input.cells().is_none());
    assert_eq!(input.b_rep_cells().count(), 0);
    // A second cancel still returns true (§22.1: two successive cancels).
    assert!(input.cancel());
    // Editing the discarded preview fails with code 3 (no live preview).
    let err = input.b_rep_cells().set_selected(0, true).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// CF-188: the chain expansion is plain adjacency — a kernel property; the
/// model stores the faces as given and the flag reads back.
#[test]
#[ignore = "needs differential confirmation"]
fn unstitch_chain_expansion_plain_adjacency() {
    let mut comp = Component::new();
    let faces = vec![
        cw_features::unstitch::UnstitchEntity::Face(cw_topology::FaceId::new(1)),
        cw_features::unstitch::UnstitchEntity::Face(cw_topology::FaceId::new(2)),
    ];
    let id = cw_features::unstitch::add_unstitch(&mut comp, faces.clone(), true).unwrap();
    let feature = cw_features::unstitch::UnstitchFeatures::new(&comp)
        .item(0)
        .unwrap();
    assert_eq!(feature.id(), id);
    // The faces stay as given — the expansion is the compute layer's.
    assert_eq!(feature.input_faces(), Some(&faces[..]));
    assert_eq!(feature.is_chain_selection(), Some(true));
}

/// CF-189: the provisional default-name key (`FeatureUntrim` / "Untrim",
/// Revolve precedent) — the instantiated name is "Untrim1".
#[test]
#[ignore = "needs differential confirmation"]
fn untrim_default_name_key_provisional() {
    let mut comp = Component::new();
    let input = cw_features::untrim::UntrimFeatures::create_input_from_faces(
        vec![cw_topology::FaceId::new(1)],
        cw_features::untrim::UntrimLoopTypes::AllLoops,
        None,
    );
    let id = cw_features::untrim::add_untrim(&mut comp, &input).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "Untrim1");
    assert!(
        cw_features::untrim::UntrimFeatures::new(&comp)
            .item_by_name("Untrim1")
            .is_some()
    );
}

/// CF-190: the feature-side `extensionDistance` ModelParameter is unmodelled
/// (§24.6 silent); the state stores the value the input carried at creation,
/// and the factory default is null.
#[test]
#[ignore = "needs differential confirmation"]
fn untrim_extension_distance_model_parameter_unmodelled() {
    let mut comp = Component::new();
    // The factory default is null.
    let input = cw_features::untrim::UntrimFeatures::create_input_from_faces(
        vec![cw_topology::FaceId::new(1)],
        cw_features::untrim::UntrimLoopTypes::AllLoops,
        None,
    );
    assert_eq!(input.extension_distance(), None);
    let id = cw_features::untrim::add_untrim(&mut comp, &input).unwrap();
    assert_eq!(comp.untrim_state(id).unwrap().extension_distance(), None);
    // The value the input carries lands in the state for the compute layer;
    // no ModelParameter is allocated for the family (no §24.6 role).
    let input = cw_features::untrim::UntrimFeatures::create_input_from_faces(
        vec![cw_topology::FaceId::new(2)],
        cw_features::untrim::UntrimLoopTypes::ExternalLoops,
        Some(ValueInput::Real(0.25)),
    );
    let id2 = cw_features::untrim::add_untrim(&mut comp, &input).unwrap();
    assert_eq!(
        comp.untrim_state(id2).unwrap().extension_distance(),
        Some(&ValueInput::Real(0.25))
    );
}

/// CF-191: the untrim target-base-feature check is not modelled
/// at `add` — an untrim with no target and no BaseFeature in the component
/// is created without a check.
#[test]
#[ignore = "needs differential confirmation"]
fn untrim_target_base_feature_member_gap() {
    let mut comp = Component::new();
    // No BaseFeature exists and no target is set: add still succeeds.
    let input = cw_features::untrim::UntrimFeatures::create_input_from_faces(
        vec![cw_topology::FaceId::new(1)],
        cw_features::untrim::UntrimLoopTypes::AllLoops,
        None,
    );
    let id = cw_features::untrim::add_untrim(&mut comp, &input).unwrap();
    assert_eq!(comp.feature(id).unwrap().class(), FeatureClass::Untrim);
}

/// CF-192: the surface constraints (surface bodies, free-boundary loops,
/// extension-application rules) are kernel properties — the model accepts
/// the inputs as given, including an empty face list.
#[test]
#[ignore = "needs differential confirmation"]
fn untrim_surface_constraints_kernel() {
    let mut comp = Component::new();
    let input = cw_features::untrim::UntrimFeatures::create_input_from_faces(
        vec![],
        cw_features::untrim::UntrimLoopTypes::AllLoops,
        None,
    );
    let id = cw_features::untrim::add_untrim(&mut comp, &input).unwrap();
    assert_eq!(
        cw_features::untrim::UntrimFeatures::new(&comp)
            .item(0)
            .unwrap()
            .faces_to_untrim(),
        Some(&[][..])
    );
    assert!(comp.untrim_state(id).is_some());
}

/// CF-193: the faces-to-loop-edges reduction (§21.2, "reduced ... at
/// creation") is left to the compute layer — the state keeps the faces as
/// given and `loopsToUntrim` stays null for a face-based definition.
#[test]
#[ignore = "needs differential confirmation"]
fn untrim_faces_to_loops_reduction_at_creation() {
    let mut comp = Component::new();
    let faces = vec![cw_topology::FaceId::new(1), cw_topology::FaceId::new(2)];
    let input = cw_features::untrim::UntrimFeatures::create_input_from_faces(
        faces.clone(),
        cw_features::untrim::UntrimLoopTypes::ExternalLoops,
        None,
    );
    let id = cw_features::untrim::add_untrim(&mut comp, &input).unwrap();
    let state = comp.untrim_state(id).unwrap();
    assert_eq!(state.faces(), Some(&faces[..]));
    assert_eq!(state.loops(), None);
    assert_eq!(
        state.untrim_loop_type(),
        cw_features::untrim::UntrimLoopTypes::ExternalLoops
    );
}

/// CF-194: the provisional default-name key (`FeatureUnstitch` / "Unstitch",
/// Revolve precedent) — the instantiated name is "Unstitch1".
#[test]
#[ignore = "needs differential confirmation"]
fn unstitch_default_name_key_provisional() {
    let mut comp = Component::new();
    let id = cw_features::unstitch::add_unstitch(
        &mut comp,
        vec![cw_features::unstitch::UnstitchEntity::Face(
            cw_topology::FaceId::new(1),
        )],
        false,
    )
    .unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "Unstitch1");
    assert!(
        cw_features::unstitch::UnstitchFeatures::new(&comp)
            .item_by_name("Unstitch1")
            .is_some()
    );
}

/// CF-195: the provisional default-name key (Revolve precedent) — the
/// instantiated timeline name carries the per-class running number.
#[test]
#[ignore = "needs differential confirmation"]
fn web_default_name_key_provisional() {
    let mut comp = Component::new();
    let id = cw_features::web::add_web(
        &mut comp,
        &cw_features::web::WebFeatures::create_input(
            Vec::new(),
            ValueInput::Real(0.5),
            cw_topology::BodyId::new(1),
        ),
    )
    .unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "Web1");
    assert!(
        cw_features::web::WebFeatures::new(&comp)
            .item_by_name("Web1")
            .is_some()
    );
}

/// CF-196: the provisional roles — the add path allocates the four
/// rib-feature-derived role parameters (thicken `rThickness`/CF-151
/// precedent), and `initial_parameter_roles` has no Web arm.
#[test]
#[ignore = "needs differential confirmation"]
fn web_parameter_roles_provisional() {
    let mut comp = Component::new();
    let id = cw_features::web::add_web(
        &mut comp,
        &cw_features::web::WebFeatures::create_input(
            Vec::new(),
            ValueInput::Real(0.5),
            cw_topology::BodyId::new(1),
        ),
    )
    .unwrap();
    assert!(FeatureClass::Web.initial_parameter_roles().is_empty());
    let view = cw_features::web::WebFeatures::new(&comp).item(0).unwrap();
    let param = view.thickness().expect("the rThickness parameter");
    assert_eq!(param.role(), "rThickness");
    // The four provisional roles in the persisted rib-feature field order (§21.3
    // lines 1883-1884): rThickness, rDepth, rDraftAngle, rFilletRadius.
    let roles: Vec<String> = comp
        .feature(id)
        .unwrap()
        .parameters()
        .iter()
        .filter_map(|pid| comp.param(*pid).map(|p| p.role().to_owned()))
        .collect();
    assert_eq!(
        roles,
        vec![
            "rThickness".to_owned(),
            "rDepth".to_owned(),
            "rDraftAngle".to_owned(),
            "rFilletRadius".to_owned()
        ]
    );
}

/// CF-197: the chain grouping is a kernel property — the model stores the
/// curve array as given (the unstitch CF-188 precedent), no filtering or
/// grouping at set or add. (SketchCurveId has no public constructor, so the
/// pin exercises the empty path — the line-1840 precedent.)
#[test]
#[ignore = "needs differential confirmation"]
fn web_chain_grouping_kernel_property() {
    let mut comp = Component::new();
    let input = cw_features::web::WebFeatures::create_input(
        Vec::new(),
        ValueInput::Real(0.5),
        cw_topology::BodyId::new(1),
    );
    // An empty curve list is accepted: no value filter at set or add.
    let id = cw_features::web::add_web(&mut comp, &input).unwrap();
    let view = cw_features::web::WebFeatures::new(&comp).item(0).unwrap();
    assert_eq!(view.curves(), Some(&[][..]));
    // A non-null array replaces it as given (the setter runs no grouping).
    comp.roll_to(id).unwrap();
    cw_features::web::WebFeature::set_curves(&mut comp, id, Some(Vec::new())).unwrap();
    assert_eq!(
        cw_features::web::WebFeatures::new(&comp)
            .item(0)
            .unwrap()
            .curves(),
        Some(&[][..])
    );
}

/// CF-198: the targetBaseFeature member gap (as on RibFeatureInput) — a
/// plain stored field with a public input getter/setter; the
/// target-base-feature check is not modelled at add (CF-20 store-only
/// precedent), so the add succeeds with the reference set.
#[test]
#[ignore = "needs differential confirmation"]
fn web_target_base_feature_member_gap() {
    let mut comp = Component::new();
    let mut input = cw_features::web::WebFeatures::create_input(
        Vec::new(),
        ValueInput::Real(0.5),
        cw_topology::BodyId::new(1),
    );
    // Null is the default read-back; the setter stores the reference.
    assert!(input.target_base_feature().is_none());
    let first = cw_features::web::add_web(&mut comp, &input).unwrap();
    input.set_target_base_feature(Some(first));
    assert_eq!(input.target_base_feature(), Some(first));
    // The add succeeds with the reference set: no check at add.
    let second = cw_features::web::add_web(&mut comp, &input).unwrap();
    assert_ne!(first, second);
}

/// CF-199: the §22.1 line-2130 zero-to-null rule — a missing value or
/// |value| < 1e-8 reads null; a nonzero value reads back. Exactly 1e-8 is
/// **not** zero (the essentially-zero threshold). The code-2 wrapper path
/// is unreachable in the model.
#[test]
#[ignore = "needs differential confirmation"]
fn web_draft_fillet_zero_to_null() {
    let mut comp = Component::new();
    let mut input = cw_features::web::WebFeatures::create_input(
        Vec::new(),
        ValueInput::Real(0.5),
        cw_topology::BodyId::new(1),
    );
    input.set_draft_angle(Some(ValueInput::Real(0.0))).unwrap();
    input
        .set_fillet_radius(Some(ValueInput::Real(1e-9)))
        .unwrap();
    cw_features::web::add_web(&mut comp, &input).unwrap();
    let view = cw_features::web::WebFeatures::new(&comp).item(0).unwrap();
    assert_eq!(view.draft_angle(), None);
    assert_eq!(view.fillet_radius(), None);

    let mut comp2 = Component::new();
    let mut input2 = cw_features::web::WebFeatures::create_input(
        Vec::new(),
        ValueInput::Real(0.5),
        cw_topology::BodyId::new(1),
    );
    input2.set_draft_angle(Some(ValueInput::Real(5.0))).unwrap();
    input2
        .set_fillet_radius(Some(ValueInput::Real(1e-8)))
        .unwrap();
    cw_features::web::add_web(&mut comp2, &input2).unwrap();
    let view2 = cw_features::web::WebFeatures::new(&comp2).item(0).unwrap();
    assert_eq!(view2.draft_angle(), Some(ValueInput::Real(5.0)));
    assert_eq!(view2.fillet_radius(), Some(ValueInput::Real(1e-8)));
}

/// CF-200: the modelled readings — `createInput` null-checks in argument
/// order (curves, thickness, targetBody, code 3 each), the gated extent
/// methods reject a null distance with code 3 before the roll-back gate, and
/// both return `Result<(), FeatureError>`.
#[test]
#[ignore = "needs differential confirmation"]
fn web_null_rejections_and_extent_returns() {
    assert!(matches!(
        cw_features::web::WebFeatures::create_input_raw(
            None,
            Some(ValueInput::Real(0.5)),
            Some(cw_topology::BodyId::new(1))
        ),
        Err(FeatureError::NullArgument("curves"))
    ));
    assert!(matches!(
        cw_features::web::WebFeatures::create_input_raw(
            Some(Vec::new()),
            None,
            Some(cw_topology::BodyId::new(1))
        ),
        Err(FeatureError::NullArgument("thickness"))
    ));
    assert!(matches!(
        cw_features::web::WebFeatures::create_input_raw(
            Some(Vec::new()),
            Some(ValueInput::Real(0.5)),
            None
        ),
        Err(FeatureError::NullArgument("targetBody"))
    ));

    let mut comp = Component::new();
    let id = cw_features::web::add_web(
        &mut comp,
        &cw_features::web::WebFeatures::create_input(
            Vec::new(),
            ValueInput::Real(0.5),
            cw_topology::BodyId::new(1),
        ),
    )
    .unwrap();
    // The null check runs before the roll-back gate (§1.6 precedent): code 3
    // either way, NullArgument first.
    let err = cw_features::web::WebFeature::set_distance_extent(&mut comp, id, None).unwrap_err();
    assert!(matches!(err, FeatureError::NullArgument("distance")));
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

// Fresh registered bodies and models for the pins (finding 4: ownership
// lives in the owning component's asset tables); the counter range keeps
// each pin's handles distinct.
fn fresh_volumetric_body(owner: &mut Component) -> cw_features::volumetric::VolumetricBoundaryBody {
    static NEXT: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(3_000_000);
    let body = cw_features::volumetric::VolumetricBoundaryBody::BRepBody(cw_topology::BodyId::new(
        NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed),
    ));
    cw_features::volumetric::record_boundary_body(owner, body);
    body
}

fn fresh_volumetric_model(owner: &mut Component) -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(3_000_000);
    let model = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    cw_features::volumetric::record_volumetric_model(owner, model);
    model
}

/// CF-201: the provisional default-name keys (Revolve precedent) — the
/// instantiated timeline name carries the per-class running number.
#[test]
#[ignore = "needs differential confirmation"]
fn volumetric_default_name_keys_provisional() {
    let mut comp = Component::new();
    let body = fresh_volumetric_body(&mut comp);
    let id = cw_features::volumetric::add_volumetric_model(
        &mut comp,
        &cw_features::volumetric::VolumetricModelFeatures::create_input(body),
    )
    .unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "Volumetric Model1");
    assert!(
        cw_features::volumetric::VolumetricModelFeatures::new(&comp)
            .item_by_name("Volumetric Model1")
            .is_some()
    );
}

/// CF-202: the provisional to-mesh roles — the add path allocates the two
/// to-mesh-derived role parameters (§21.4 field order) and
/// `initial_parameter_roles` has no volumetric arm.
#[test]
#[ignore = "needs differential confirmation"]
fn volumetric_to_mesh_roles_provisional() {
    let mut comp = Component::new();
    let model = fresh_volumetric_model(&mut comp);
    let id = cw_features::volumetric::add_volumetric_model_to_mesh(
        &mut comp,
        &cw_features::volumetric::VolumetricModelToMeshFeatures::create_input(model),
    )
    .unwrap();
    assert!(
        FeatureClass::VolumetricModelToMesh
            .initial_parameter_roles()
            .is_empty()
    );
    let view = cw_features::volumetric::VolumetricModelToMeshFeatures::new(&comp)
        .item(0)
        .unwrap();
    assert_eq!(
        view.element_size()
            .expect("the elementSize parameter")
            .role(),
        "paramElementSize"
    );
    assert_eq!(
        view.small_shell_threshold()
            .expect("the smallShellThreshold parameter")
            .role(),
        "paramSmallMeshThreshold"
    );
    let roles: Vec<String> = comp
        .feature(id)
        .unwrap()
        .parameters()
        .iter()
        .filter_map(|pid| comp.param(*pid).map(|p| p.role().to_owned()))
        .collect();
    assert_eq!(
        roles,
        vec![
            "paramElementSize".to_owned(),
            "paramSmallMeshThreshold".to_owned()
        ]
    );
}

/// CF-203: the same-component checks resolve through the owner registry
/// (finding 4) — the settled rejections for unregistered and foreign handles
/// are active regressions in the lib tests. What stays unmodelled is the
/// internal component/asset check (code 2): the registry is the stand-in, so
/// a registered handle is accepted whether or not it names a real asset. The
/// pin records that on a topology-backed fixture: a body of a computed prism
/// and a phantom body id that resolves to nothing in the same topology are
/// both accepted; likewise a real volumetric-model feature and a phantom model
/// handle on the to-mesh side. The differential confirmation decides whether
/// the phantom forms fail with code 2.
#[test]
#[ignore = "needs differential confirmation"]
fn volumetric_same_component_checks_unmodelled() {
    use cw_features::volumetric::{
        VolumetricBoundaryBody, VolumetricModelFeatures, VolumetricModelToMeshFeatures,
        add_volumetric_model, add_volumetric_model_to_mesh, record_boundary_body,
        record_volumetric_model,
    };
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let (_prism, topology) = computed_square_prism(&mut comp);
    let real = BodyId::new(0);
    let phantom = BodyId::new(1_000);
    assert!(topology.body(real).is_some(), "the prism's body is real");
    assert!(
        topology.body(phantom).is_none(),
        "the phantom names no body"
    );

    let mut models = Vec::new();
    for body in [real, phantom] {
        let body = VolumetricBoundaryBody::BRepBody(body);
        record_boundary_body(&mut comp, body);
        let id =
            add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(body)).unwrap();
        assert!(comp.feature(id).is_some());
        models.push(id);
    }

    // The to-mesh side: a handle naming the real model feature and a phantom
    // handle naming no feature are both accepted once registered.
    let real_model = models[0].index();
    let phantom_model = 1_000_000;
    assert!(
        models.iter().all(|m| m.index() != phantom_model),
        "the phantom names no model feature"
    );
    for model in [real_model, phantom_model] {
        record_volumetric_model(&mut comp, model);
        let id = add_volumetric_model_to_mesh(
            &mut comp,
            &VolumetricModelToMeshFeatures::create_input(model),
        )
        .unwrap();
        assert!(comp.feature(id).is_some());
    }
}

/// CF-233: the license gate at volumetric creation is excluded (cloud
/// licensing is out of scope, GOALS.md): caddywompus always allows the three
/// volumetric families, so creation never takes the license branch. The pin
/// records the observable on a topology-backed fixture — with no license
/// state of any kind, the model, custom and to-mesh features are all created
/// for a real body — and the differential confirmation checks that the
/// licensed reference creates the same three features from the same inputs
/// (the exclusion removes only the refusal branch).
#[test]
#[ignore = "needs differential confirmation"]
fn volumetric_license_gate_excluded() {
    use cw_features::volumetric::{
        VolumetricBoundaryBody, VolumetricCustomEntity, VolumetricCustomFeatures,
        VolumetricModelFeatures, VolumetricModelToMeshFeatures, add_volumetric_custom,
        add_volumetric_model, add_volumetric_model_to_mesh, record_boundary_body,
        record_volumetric_model,
    };
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let (_prism, topology) = computed_square_prism(&mut comp);
    let real = BodyId::new(0);
    assert!(topology.body(real).is_some());
    let body = VolumetricBoundaryBody::BRepBody(real);
    record_boundary_body(&mut comp, body);

    let model =
        add_volumetric_model(&mut comp, &VolumetricModelFeatures::create_input(body)).unwrap();
    let custom = add_volumetric_custom(
        &mut comp,
        &VolumetricCustomFeatures::create_input(VolumetricCustomEntity::BoundaryBody(body)),
    )
    .unwrap();
    record_volumetric_model(&mut comp, model.index());
    let to_mesh = add_volumetric_model_to_mesh(
        &mut comp,
        &VolumetricModelToMeshFeatures::create_input(model.index()),
    )
    .unwrap();
    for id in [model, custom, to_mesh] {
        assert!(
            comp.feature(id).is_some(),
            "creation is never license-gated"
        );
    }
}

/// CF-204: the computed element size is not modelled — the presets are
/// recorded but the elementSize parameter keeps its "0" placeholder
/// expression (the bounding-box computation needs the volume layer).
#[test]
#[ignore = "needs differential confirmation"]
fn volumetric_computed_element_size_unmodelled() {
    let mut comp = Component::new();
    let model = fresh_volumetric_model(&mut comp);
    cw_features::volumetric::add_volumetric_model_to_mesh(
        &mut comp,
        &cw_features::volumetric::VolumetricModelToMeshFeatures::create_input(model),
    )
    .unwrap();
    let view = cw_features::volumetric::VolumetricModelToMeshFeatures::new(&comp)
        .item(0)
        .unwrap();
    // The stored refinement type reads back as set (the getter's
    // reconstruction from the computed size is not modelled).
    assert_eq!(
        view.refinement_type(),
        Some(cw_features::volumetric::VolumetricMeshRefinementTypes::Low)
    );
    // The placeholder expression: the computed size never lands on the
    // parameter at this layer.
    assert_eq!(
        view.element_size()
            .expect("the elementSize parameter")
            .expression(),
        "0"
    );
}

/// CF-205: the compute outputs are unset until the compute wiring (item 9)
/// supplies the handles.
#[test]
#[ignore = "needs differential confirmation"]
fn volumetric_compute_outputs_pending() {
    let mut comp = Component::new();
    let body = fresh_volumetric_body(&mut comp);
    cw_features::volumetric::add_volumetric_model(
        &mut comp,
        &cw_features::volumetric::VolumetricModelFeatures::create_input(body),
    )
    .unwrap();
    let model = fresh_volumetric_model(&mut comp);
    cw_features::volumetric::add_volumetric_model_to_mesh(
        &mut comp,
        &cw_features::volumetric::VolumetricModelToMeshFeatures::create_input(model),
    )
    .unwrap();
    let model_view = cw_features::volumetric::VolumetricModelFeatures::new(&comp)
        .item(0)
        .unwrap();
    assert_eq!(model_view.volumetric_model(), None);
    let mesh_view = cw_features::volumetric::VolumetricModelToMeshFeatures::new(&comp)
        .item(0)
        .unwrap();
    assert_eq!(mesh_view.mesh_body(), None);
}

/// CF-206: the API matches the internal name; the model matches the timeline
/// name. The timeline-name matching is now an active regression in the lib
/// tests (the modelled reading); what stays open is the internal-name FORM —
/// whether the API accepts the internal name where the timeline name does not
/// match.
#[test]
#[ignore = "needs differential confirmation"]
fn volumetric_custom_item_by_name_internal() {
    let mut comp = Component::new();
    let body = fresh_volumetric_body(&mut comp);
    // The custom add needs the body to have a volumetric model first (the
    // model-graph check, code 2).
    cw_features::volumetric::add_volumetric_model(
        &mut comp,
        &cw_features::volumetric::VolumetricModelFeatures::create_input(body),
    )
    .unwrap();
    let id = cw_features::volumetric::add_volumetric_custom(
        &mut comp,
        &cw_features::volumetric::VolumetricCustomFeatures::create_input(
            cw_features::volumetric::VolumetricCustomEntity::BoundaryBody(body),
        ),
    )
    .unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "Volumetric Custom1");
    assert!(
        cw_features::volumetric::VolumetricCustomFeatures::new(&comp)
            .item_by_name("Volumetric Custom1")
            .is_some()
    );
}

/// CF-207: the raw `ModelParameter` expression edit stays ungated — it
/// succeeds without the roll-back marker. The Component-level split (finding
/// 4): `Component::set_parameter_expression` now applies the §1.6 volumetric
/// exception (the two to-mesh role parameters are rollTo-gated — an active
/// regression in the lib tests); the raw edit path stays ungated, and whether
/// the reference gated edit corresponds to the raw path or the Component-level
/// path is the open question.
#[test]
#[ignore = "needs differential confirmation"]
fn volumetric_gated_parameter_edits_unmodelled() {
    let mut comp = Component::new();
    let model = fresh_volumetric_model(&mut comp);
    let id = cw_features::volumetric::add_volumetric_model_to_mesh(
        &mut comp,
        &cw_features::volumetric::VolumetricModelToMeshFeatures::create_input(model),
    )
    .unwrap();
    // The feature is not rolled back...
    assert!(matches!(
        comp.rollback_state(id),
        cw_features::RollBackState::NotRolledBack
    ));
    // ...yet the raw expression edit still succeeds (the raw path stays
    // ungated; the Component-level gate is the active regression).
    let pid = comp.feature(id).unwrap().parameters()[0];
    comp.param_mut(pid).unwrap().set_expression("1.5");
    assert_eq!(comp.param(pid).unwrap().expression(), "1.5");
}

/// CF-208: the null-rejection codes are modelled readings — the null
/// boundaryBody and volumetricModel values are code 2 (the §19 convention,
/// the boundaryBody setter confirmed), the null custom entity code 3.
#[test]
#[ignore = "needs differential confirmation"]
fn volumetric_null_rejection_codes() {
    // The model createInput: a null boundary body is code 2.
    assert!(matches!(
        cw_features::volumetric::VolumetricModelFeatures::create_input_raw(None),
        Err(FeatureError::InternalValidation("boundaryBody"))
    ));
    // The custom createInput: a null entity is code 3.
    assert!(matches!(
        cw_features::volumetric::VolumetricCustomFeatures::create_input_raw(None),
        Err(FeatureError::NullArgument("entity"))
    ));
    // The to-mesh createInput: a null model is code 2 (modelled reading —
    // §19 lists no code for this path).
    assert!(matches!(
        cw_features::volumetric::VolumetricModelToMeshFeatures::create_input_raw(None),
        Err(FeatureError::InternalValidation("volumetricModel"))
    ));
    // The input-side setters: nulls are code 2 on the boundaryBody and the
    // volumetricModel setters.
    let mut model_input = cw_features::volumetric::VolumetricModelFeatureInput::new();
    assert_eq!(
        model_input.set_boundary_body(None).unwrap_err().code(),
        FeatureErrorCode::InternalValidationError
    );
    let mut custom_input = cw_features::volumetric::VolumetricCustomFeatureInput::new();
    assert_eq!(
        custom_input.set_volumetric_model(None).unwrap_err().code(),
        FeatureErrorCode::InternalValidationError
    );
    assert_eq!(
        custom_input.set_boundary_body(None).unwrap_err().code(),
        FeatureErrorCode::InternalValidationError
    );
}

/// CF-209: the four direct-edit default-name keys are provisional (Revolve
/// precedent); §23.3 has no rows for them.
#[test]
#[ignore = "needs differential confirmation"]
fn direct_edit_default_name_keys_provisional() {
    assert_eq!(FeatureClass::OffsetFaces.index(), 43);
    assert_eq!(FeatureClass::ReplaceFace.index(), 44);
    assert_eq!(FeatureClass::ReverseNormal.index(), 45);
    assert_eq!(FeatureClass::Remove.index(), 46);
    assert_eq!(FeatureClass::COUNT, 53);
    assert_eq!(
        FeatureClass::OffsetFaces.default_name_key(),
        "FeatureOffsetFaces"
    );
    assert_eq!(
        FeatureClass::ReplaceFace.default_name_key(),
        "FeatureReplaceFace"
    );
    assert_eq!(
        FeatureClass::ReverseNormal.default_name_key(),
        "FeatureReverseNormal"
    );
    assert_eq!(FeatureClass::Remove.default_name_key(), "FeatureRemove");
    assert_eq!(FeatureClass::OffsetFaces.default_name(), "Offset Faces");
    assert_eq!(FeatureClass::ReplaceFace.default_name(), "Replace Face");
    assert_eq!(FeatureClass::ReverseNormal.default_name(), "Reverse Normal");
    assert_eq!(FeatureClass::Remove.default_name(), "Remove");
}

/// CF-210: in a direct design OffsetFaces `add` returns **null** even when the
/// offset succeeds (§1.2 line 101). The model hands back a view; the API
/// discards it (null). The direct feature has no state; the distance role
/// parameter exists on both design kinds.
#[test]
#[ignore = "needs differential confirmation"]
fn offset_faces_add_null_direct() {
    let mut comp = Component::new_direct();
    let input = cw_features::direct_edit::OffsetFacesFeatures::create_input(
        vec![cw_topology::FaceId::new(1)],
        ValueInput::Real(1.0),
    );
    let id = cw_features::direct_edit::add_offset_faces(&mut comp, &input).unwrap();
    // The model hands back a view; the API discards it (null).
    assert!(comp.feature(id).is_some());
    let view = cw_features::direct_edit::OffsetFacesFeatures::new(&comp)
        .item(0)
        .unwrap();
    // §6.3: a direct feature has no state.
    assert!(view.input_faces().is_none());
    // The distance role parameter exists on both design kinds.
    assert!(view.distance().is_some());
}

/// CF-211: the body-ownership probe behind the MergeFaces base-feature-edit
/// branch is not modelled — any editing base feature admits the merge.
#[test]
#[ignore = "needs differential confirmation"]
fn merge_faces_base_feature_body_ownership_unmodelled() {
    let mut comp = Component::new();
    let base = cw_features::add_base_feature(&mut comp).unwrap();
    let input = cw_features::direct_edit::MergeFacesFeatures::create_input(
        vec![cw_topology::FaceId::new(1)],
        false,
    );
    // Outside edit: code 2.
    assert_eq!(
        cw_features::direct_edit::add_merge_faces(&mut comp, Some(&input))
            .unwrap_err()
            .code(),
        FeatureErrorCode::InternalValidationError
    );
    // In edit: the merge runs — regardless of which body the faces belong to
    // (the ownership probe is not modelled).
    assert!(cw_features::base_feature::BaseFeature::start_edit(
        &mut comp, base
    ));
    assert!(cw_features::direct_edit::add_merge_faces(&mut comp, Some(&input)).unwrap());
}

/// CF-212: the ReverseNormal solid-body rejection is not modelled at this
/// layer — bodies carry no geometry here, so every listed body is admitted.
#[test]
#[ignore = "needs differential confirmation"]
fn reverse_normal_solid_body_rejection_unmodelled() {
    let mut comp = Component::new();
    // The item-type half is settled (the collection carries body ids only);
    // the body-kind half is not: a solid body would fail with code 3
    // ("only surface bodies are allowed") in the original.
    let id = cw_features::direct_edit::add_reverse_normal(
        &mut comp,
        Some(vec![
            cw_topology::BodyId::new(1),
            cw_topology::BodyId::new(2),
        ]),
    )
    .unwrap();
    let view = cw_features::direct_edit::ReverseNormalFeatures::new(&comp)
        .item(0)
        .unwrap();
    assert_eq!(view.id(), id);
    assert_eq!(view.surfaces().map(<[cw_topology::BodyId]>::len), Some(2));
}

/// CF-213: the Remove type filter for non-body, non-occurrence items runs
/// below the API layer; the model enforces the two
/// allowed kinds with the item type and leaves the filter an oracle test.
#[test]
#[ignore = "needs differential confirmation"]
fn remove_type_filter_oracle() {
    let mut comp = Component::new();
    // Both allowed kinds add.
    let id = cw_features::direct_edit::add_remove(
        &mut comp,
        Some(cw_features::direct_edit::RemoveItem::Body(
            cw_topology::BodyId::new(1),
        )),
    )
    .unwrap();
    assert!(comp.feature(id).is_some());
    let occ = comp.allocate_occurrence();
    let id2 = cw_features::direct_edit::add_remove(
        &mut comp,
        Some(cw_features::direct_edit::RemoveItem::Occurrence(occ)),
    )
    .unwrap();
    assert!(comp.feature(id2).is_some());
    // The settled failures: a null item (code 3) and a direct-modeling design
    // (always code 3).
    assert!(matches!(
        cw_features::direct_edit::add_remove(&mut comp, None),
        Err(FeatureError::NullArgument("itemToRemove"))
    ));
    let mut direct = Component::new_direct();
    assert_eq!(
        cw_features::direct_edit::add_remove(
            &mut direct,
            Some(cw_features::direct_edit::RemoveItem::Body(
                cw_topology::BodyId::new(1)
            ))
        )
        .unwrap_err()
        .code(),
        FeatureErrorCode::BadApiCallError
    );
}

/// CF-214: the undocumented direct-edit null rejections are modelled readings
/// — code 3 for the null lists and values, in argument order for the raw
/// factories; the MergeFaces environment failure is code 2.
#[test]
#[ignore = "needs differential confirmation"]
fn direct_edit_null_rejection_codes() {
    // The settled ones first (§3.1/§3.4/§3.5 RESOLVED): null face array,
    // null collection, null item — code 3 each.
    assert!(matches!(
        cw_features::direct_edit::MergeFacesFeatures::create_input_raw(None, false),
        Err(FeatureError::NullArgument("inputFaces"))
    ));
    assert!(matches!(
        cw_features::direct_edit::add_merge_faces(&mut Component::new(), None),
        Err(FeatureError::NullArgument("input"))
    ));
    assert!(matches!(
        cw_features::direct_edit::add_reverse_normal(&mut Component::new(), None),
        Err(FeatureError::NullArgument("surfaces"))
    ));
    // The modelled readings: the OffsetFaces and ReplaceFace raw factories
    // reject nulls with code 3 in argument order.
    assert!(matches!(
        cw_features::direct_edit::OffsetFacesFeatures::create_input_raw(
            None,
            Some(ValueInput::Real(1.0))
        ),
        Err(FeatureError::NullArgument("faces"))
    ));
    assert!(matches!(
        cw_features::direct_edit::OffsetFacesFeatures::create_input_raw(
            Some(vec![cw_topology::FaceId::new(1)]),
            None
        ),
        Err(FeatureError::NullArgument("distance"))
    ));
    assert!(matches!(
        cw_features::direct_edit::ReplaceFaceFeatures::create_input_raw(
            None,
            true,
            Some(cw_features::direct_edit::ReplaceFaceTarget::Face(
                cw_topology::FaceId::new(1)
            ))
        ),
        Err(FeatureError::NullArgument("sourceFaces"))
    ));
    assert!(matches!(
        cw_features::direct_edit::ReplaceFaceFeatures::create_input_raw(
            Some(vec![cw_topology::FaceId::new(1)]),
            true,
            None
        ),
        Err(FeatureError::NullArgument("targetFaces"))
    ));
    // The MergeFaces environment failure: code 2 outside the direct-modeling
    // environment (§3.1).
    assert_eq!(
        cw_features::direct_edit::add_merge_faces(
            &mut Component::new(),
            Some(&cw_features::direct_edit::MergeFacesFeatures::create_input(
                vec![cw_topology::FaceId::new(1)],
                false
            ))
        )
        .unwrap_err()
        .code(),
        FeatureErrorCode::InternalValidationError
    );
}

/// A square profile of half-width `half` centred at the origin (the plain-prism
/// fixture profile).
fn square_geometry(half: f64) -> ProfileGeometry {
    ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::new(-half, -half, 0.0),
        shape: ProfileShape::Polygon {
            points: vec![
                Point3::new(-half, -half, 0.0),
                Point3::new(half, -half, 0.0),
                Point3::new(half, half, 0.0),
                Point3::new(-half, half, 0.0),
            ],
            closed: true,
        },
    }
}

/// A topology-backed fixture: a computed 4 × 4 × 2 prism (volume 32) whose
/// face and edge ids resolve in the settled topology.
fn computed_square_prism(comp: &mut Component) -> (cw_features::FeatureId, cw_topology::Topology) {
    let profile = comp.add_profile(square_geometry(2.0));
    let id = ExtrudeFeatures::add_simple(
        comp,
        Some(profile),
        Some(ValueInput::Real(2.0)),
        FeatureOperations::NewBodyFeatureOperation,
    )
    .unwrap();
    let computed = comp.compute_extrude(id).unwrap();
    assert!((computed.volume - 32.0).abs() < 1e-9);
    let topology = computed
        .topology
        .expect("a polygon prism carries its topology");
    (id, topology)
}

/// CF-215: draft, emboss and extend have no compute seam — the compute layer
/// models none of the three families (the CF-76 precedent). The settled
/// dispatch refusal (the extrude-only accessor failing the three families
/// with code 2) is an active regression in the lib tests
/// (`compute_extrude_rejects_draft_emboss_extend_code_2`). This pin records
/// the unresolved differential observation on a topology-backed fixture: the
/// three features select real faces and edges of a computed prism, and the
/// prism's settled geometry is unchanged by them (no taper, no emboss, no
/// extension). The oracle face/body reads for the three recomputes replace
/// these assertions.
#[test]
#[ignore = "needs differential confirmation"]
fn draft_emboss_extend_have_no_compute() {
    use cw_features::{
        DraftFeatures, DraftPlane, EmbossFeatures, ExtendFeatures, SurfaceExtendTypes, add_draft,
        add_emboss, add_extend,
    };

    let mut comp = Component::new();
    let (prism, topology) = computed_square_prism(&mut comp);
    let before = comp.computed(prism).unwrap().clone();
    let side = before.side_faces[0];
    let start = before.start_faces[0];
    let end = before.end_faces[0];
    // A real edge of the prism: the first co-edge of the end cap's outer loop.
    let cap_loop = topology.face_loops(end)[0];
    let edge = topology
        .coedge(topology.loop_coedges(cap_loop)[0])
        .unwrap()
        .edge;
    // The selections resolve in the settled topology.
    for face in [side, start, end] {
        assert!(topology.face(face).is_some());
    }
    assert!(topology.edge(edge).is_some());

    // Draft the side walls from the start plane; emboss a small square onto a
    // side wall; extend the cap edge.
    let draft =
        DraftFeatures::create_input(before.side_faces.clone(), DraftPlane::BRepFace(start), true);
    let draft_id = add_draft(&mut comp, &draft).unwrap();
    let emboss_profile = comp.add_profile(square_geometry(0.5));
    let emboss =
        EmbossFeatures::create_input(vec![emboss_profile], vec![side], ValueInput::Real(0.2));
    let emboss_id = add_emboss(&mut comp, &emboss).unwrap();
    let extend = ExtendFeatures::create_input(
        vec![edge],
        ValueInput::Real(0.5),
        SurfaceExtendTypes::NaturalSurfaceExtendType,
    );
    let extend_id = add_extend(&mut comp, &extend).unwrap();
    assert_eq!(
        comp.draft_state(draft_id).unwrap().input_faces(),
        &before.side_faces[..]
    );
    assert_eq!(
        comp.emboss_state(emboss_id).unwrap().profiles(),
        &[emboss_profile]
    );
    assert_eq!(comp.extend_state(extend_id).unwrap().edges(), &[edge]);

    // The unresolved observation: none of the three produces a result, and
    // the prism they select reads back its pre-feature geometry.
    for id in [draft_id, emboss_id, extend_id] {
        comp.roll_to(id).unwrap();
        assert!(
            comp.computed(id).is_none(),
            "the compute layer models no draft/emboss/extend"
        );
    }
    let after = comp.computed(prism).unwrap();
    assert!((after.volume - before.volume).abs() < 1e-12);
    assert_eq!(after.side_faces, before.side_faces);
    assert_eq!(after.start_faces, before.start_faces);
    assert_eq!(after.end_faces, before.end_faces);
}

/// CF-216: mirror, move and path-pattern have no compute seam — the transform
/// request values are settled and modelled, but the entity geometry the
/// kernels (move faces, local-ops move, pattern) apply them to
/// is handle-only; the path-pattern path evaluation (M-Z §22.1) needs resolved
/// Path geometry the handle layer does not carry.
#[test]
#[ignore = "needs differential confirmation"]
fn mirror_move_path_pattern_have_no_compute() {
    use cw_features::{
        MirrorEntity, MirrorFeatures, MirrorPlane, MoveEntity, MoveFeatures, MoveTransform,
        PathPatternEntity, PathPatternFeatures, PatternDistanceType, add_mirror, add_move,
        add_path_pattern,
    };
    use cw_topology::{BodyId, FaceId};

    let mut comp = Component::new();
    let face = FaceId::new(1);
    let mirror = MirrorFeatures::create_input(
        vec![MirrorEntity::BRepFace(face)],
        MirrorPlane::BRepFace(face),
    );
    let mirror_id = add_mirror(&mut comp, &mirror).unwrap();
    let move_input = MoveFeatures::create_input(
        vec![MoveEntity::BRepBody(BodyId::new(0))],
        MoveTransform::identity(),
    );
    let move_id = add_move(&mut comp, &move_input).unwrap();
    let path_pattern = PathPatternFeatures::create_input(
        vec![PathPatternEntity::BRepBody(BodyId::new(0))],
        cw_features::Path::new(),
        ValueInput::Real(2.0),
        ValueInput::Real(1.0),
        PatternDistanceType::SpacingPatternDistanceType,
    )
    .unwrap();
    let path_pattern_id = add_path_pattern(&mut comp, &path_pattern).unwrap();

    for id in [mirror_id, move_id, path_pattern_id] {
        comp.roll_to(id).unwrap();
        assert!(
            comp.computed(id).is_none(),
            "the compute layer models no mirror/move/path-pattern"
        );
    }
}

/// CF-217: the rectangular-pattern per-instance spacing is wired
/// (`instance_spacing`: extent type = distance/(count − 1), spacing type =
/// distance, 0 when count < 2), but the element positions are a compute gap —
/// the direction vectors must be resolved from the direction-entity handles
/// and the instance positions need resolved geometry.
#[test]
#[ignore = "needs differential confirmation"]
fn rectangular_pattern_positions_have_no_compute() {
    use cw_features::{
        PatternDistanceType, RectangularDirectionEntity, RectangularPatternEntity,
        RectangularPatternFeatures, add_rectangular_pattern,
    };
    use cw_topology::{BodyId, EdgeId};

    let mut comp = Component::new();
    let input = RectangularPatternFeatures::create_input(
        vec![RectangularPatternEntity::BRepBody(BodyId::new(0))],
        RectangularDirectionEntity::BRepEdge(EdgeId::new(1)),
        ValueInput::Real(3.0),
        ValueInput::Real(2.0),
        PatternDistanceType::SpacingPatternDistanceType,
    )
    .unwrap();
    let id = add_rectangular_pattern(&mut comp, &input).unwrap();

    // The spacing formula itself is settled and wired (the observable
    // preserved at this layer): extent type divides by count − 1.
    assert_eq!(
        cw_features::RectangularPatternState::instance_spacing(
            2.0,
            3,
            PatternDistanceType::ExtentPatternDistanceType
        ),
        1.0
    );

    comp.roll_to(id).unwrap();
    assert!(
        comp.computed(id).is_none(),
        "the compute layer models no rectangular-pattern positions"
    );
}

/// CF-218: the five surface-utility families (stitch, thicken, offset, patch,
/// surface delete face) have no compute seam — the kernel entry points
/// (stitch, thicken, offset, n-sided patch,
/// delete faces without healing) resolve geometry the handle-only state cannot
/// supply (the CF-76 precedent).
#[test]
#[ignore = "needs differential confirmation"]
fn surface_utilities_have_no_compute() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{
        OffsetFeatures, PatchBoundaryCurve, PatchFeatures, StitchFeatures, ThickenFeatures,
        add_offset, add_patch, add_stitch, add_surface_delete_face, add_thicken,
    };
    use cw_topology::{BodyId, EdgeId, FaceId};

    let mut comp = Component::new();
    let face = FaceId::new(1);
    let stitch = StitchFeatures::create_input(
        vec![BodyId::new(0)],
        ValueInput::Real(0.01),
        FeatureOperations::NewBodyFeatureOperation,
    );
    let stitch_id = add_stitch(&mut comp, &stitch).unwrap();
    let thicken = ThickenFeatures::create_input(
        vec![face],
        ValueInput::Real(0.5),
        false,
        FeatureOperations::NewBodyFeatureOperation,
        false,
    );
    let thicken_id = add_thicken(&mut comp, &thicken).unwrap();
    let offset = OffsetFeatures::create_input(
        vec![face],
        ValueInput::Real(0.5),
        FeatureOperations::NewBodyFeatureOperation,
        false,
    );
    let offset_id = add_offset(&mut comp, &offset).unwrap();
    let patch = PatchFeatures::create_input(
        PatchBoundaryCurve::BRepEdge(EdgeId::new(1)),
        FeatureOperations::NewBodyFeatureOperation,
    )
    .unwrap();
    let patch_id = add_patch(&mut comp, &patch).unwrap();
    let delete_id = add_surface_delete_face(&mut comp, vec![face]).unwrap();

    for id in [stitch_id, thicken_id, offset_id, patch_id, delete_id] {
        comp.roll_to(id).unwrap();
        assert!(
            comp.computed(id).is_none(),
            "the compute layer models no surface utility"
        );
    }
}

/// CF-219: delete face has no compute seam — creation records face handles
/// only (`add_delete_face` takes a plain `Vec<FaceId>`); the healing output
/// (the remove-and-repair delete) needs
/// resolved geometry (the CF-47/CF-76 precedent).
#[test]
#[ignore = "needs differential confirmation"]
fn delete_face_have_no_compute() {
    use cw_features::add_delete_face;
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let id = add_delete_face(&mut comp, vec![FaceId::new(1)]).unwrap();

    comp.roll_to(id).unwrap();
    assert!(
        comp.computed(id).is_none(),
        "the compute layer models no delete face"
    );
}

/// CF-220: unstitch and untrim have no compute seam — untrim computes through
/// the parametric untrim request with a patch-hole operation (the entry point
/// the dispatch names); the loops are stored as edge references
/// and the handle-only state cannot supply geometry.
#[test]
#[ignore = "needs differential confirmation"]
fn unstitch_untrim_have_no_compute() {
    use cw_features::{UnstitchEntity, UntrimFeatures, UntrimLoopTypes, add_unstitch, add_untrim};
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let unstitch_id =
        add_unstitch(&mut comp, vec![UnstitchEntity::Face(FaceId::new(1))], false).unwrap();
    let untrim = UntrimFeatures::create_input_from_faces(
        vec![FaceId::new(1)],
        UntrimLoopTypes::AllLoops,
        None,
    );
    let untrim_id = add_untrim(&mut comp, &untrim).unwrap();

    for id in [unstitch_id, untrim_id] {
        comp.roll_to(id).unwrap();
        assert!(
            comp.computed(id).is_none(),
            "the compute layer models no unstitch/untrim"
        );
    }
}

/// CF-221: web has no compute seam — the model records the curve array,
/// thickness and target-body handle; the web body needs the chain grouping (a
/// kernel property, CF-197) and resolved geometry (the rib wrapper,
/// the tweak-reblend rib draft, the planar-wire offset).
#[test]
#[ignore = "needs differential confirmation"]
fn web_have_no_compute() {
    use cw_features::{WebFeatures, add_web};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    // The web creation has no argument checks at this layer; the curve list
    // may be empty.
    let web = WebFeatures::create_input(vec![], ValueInput::Real(0.5), BodyId::new(7));
    let id = add_web(&mut comp, &web).unwrap();

    comp.roll_to(id).unwrap();
    assert!(
        comp.computed(id).is_none(),
        "the compute layer models no web"
    );
}

/// CF-222: the four direct-edit families with a feature class (OffsetFaces,
/// ReplaceFace, ReverseNormal, Remove) have no compute seam — the module
/// records "the request executes (compute layer — not modelled at this
/// layer)"; the settled kernel entry points (reverse normal, soft delete,
/// replace face, local-ops offset/move) resolve geometry the handle-only
/// state cannot supply.
/// (MergeFaces has no feature class, so there is no feature to compute.)
#[test]
#[ignore = "needs differential confirmation"]
fn direct_edit_families_have_no_compute() {
    use cw_features::{
        OffsetFacesFeatures, RemoveItem, ReplaceFaceFeatures, ReplaceFaceTarget, add_offset_faces,
        add_remove, add_replace_face, add_reverse_normal,
    };
    use cw_topology::{BodyId, FaceId};

    let mut comp = Component::new();
    let offset_faces =
        OffsetFacesFeatures::create_input(vec![FaceId::new(1)], ValueInput::Real(2.0));
    let offset_id = add_offset_faces(&mut comp, &offset_faces).unwrap();
    let replace_face = ReplaceFaceFeatures::create_input(
        vec![FaceId::new(1)],
        true,
        ReplaceFaceTarget::Face(FaceId::new(2)),
    );
    let replace_id = add_replace_face(&mut comp, &replace_face).unwrap();
    let reverse_id = add_reverse_normal(&mut comp, Some(vec![BodyId::new(0)])).unwrap();
    let remove_id = add_remove(&mut comp, Some(RemoveItem::Body(BodyId::new(1)))).unwrap();

    for id in [offset_id, replace_id, reverse_id, remove_id] {
        comp.roll_to(id).unwrap();
        assert!(
            comp.computed(id).is_none(),
            "the compute layer models no direct-edit family"
        );
    }
}

/// CF-223: whether the `customFeatureCompute` event also fires on document
/// open is unsettled (U-CU2). The crate models the event through the explicit
/// `dispatch_custom_compute` hook and the timeline-evaluation pass
/// (`compute_custom_timeline`): creating the component, adding the custom
/// feature and registering the handler fire nothing by themselves.
#[test]
#[ignore = "needs differential confirmation"]
fn custom_compute_event_document_open_unsettled() {
    use std::sync::{Arc, Mutex};

    use cw_features::{
        Component, CustomFeatureDefinition, CustomFeatureEventArgs, CustomFeatureEventHandler,
        CustomFeatures, add_custom, dispatch_custom_compute,
    };

    #[derive(Debug)]
    struct OpenLogHandler(Arc<Mutex<Vec<u64>>>);

    impl CustomFeatureEventHandler for OpenLogHandler {
        fn notify(&self, args: &CustomFeatureEventArgs) {
            self.0
                .lock()
                .expect("the open log is not poisoned")
                .push(args.custom_feature_id().index());
        }
    }

    on_ui_thread(|| {
        let log = Arc::new(Mutex::new(Vec::new()));
        let handler = OpenLogHandler(log.clone());
        let definition =
            CustomFeatureDefinition::create("acme.OpenPin1", "OpenPin", "/icons").unwrap();
        definition.custom_feature_compute().add(Arc::new(handler));

        let mut comp = Component::new();
        let input = CustomFeatures::create_input(definition);
        let id = add_custom(&mut comp, Some(&input)).unwrap();

        // Nothing fired: the model's dispatch paths (the explicit hook and the
        // timeline pass) fire nothing by themselves.
        assert!(log.lock().unwrap().is_empty());
        // An explicit dispatch is the modelled fire (§22.9); the document-open
        // question stays open.
        assert!(dispatch_custom_compute(&mut comp, id).is_ok());
        assert_eq!(log.lock().unwrap().len(), 1);
    });
}

/// CF-224: whether edits made inside the handler are recorded in the
/// timeline or are transient is unsettled (U-CU2). The crate models the
/// handler's view as the feature id and the shared status only — `notify`
/// receives no component reference, so a handler cannot reach the timeline;
/// the dispatch leaves the node list and the feature state untouched (the
/// §24.5 health mapping excepted).
#[test]
#[ignore = "needs differential confirmation"]
fn custom_compute_handler_edits_unsettled() {
    use std::sync::{Arc, Mutex};

    use cw_features::{
        Component, CustomFeatureDefinition, CustomFeatureEventArgs, CustomFeatureEventHandler,
        CustomFeatures, add_custom, dispatch_custom_compute,
    };

    #[derive(Debug)]
    struct EditingHandler(Arc<Mutex<Vec<u64>>>);

    impl CustomFeatureEventHandler for EditingHandler {
        fn notify(&self, args: &CustomFeatureEventArgs) {
            // The handler's whole view: the feature id and the status. A
            // handler that wants to edit has no component to edit through.
            self.0
                .lock()
                .expect("the edit log is not poisoned")
                .push(args.custom_feature_id().index());
        }
    }

    on_ui_thread(|| {
        let log = Arc::new(Mutex::new(Vec::new()));
        let handler = EditingHandler(log.clone());
        let definition =
            CustomFeatureDefinition::create("acme.EditPin1", "EditPin", "/icons").unwrap();
        definition.custom_feature_compute().add(Arc::new(handler));

        let mut comp = Component::new();
        let input = CustomFeatures::create_input(definition);
        let id = add_custom(&mut comp, Some(&input)).unwrap();

        let before: Vec<u64> = comp.iter_creation_order().map(|f| f.id().index()).collect();
        assert!(dispatch_custom_compute(&mut comp, id).is_ok());
        let after: Vec<u64> = comp.iter_creation_order().map(|f| f.id().index()).collect();

        // The dispatch recorded nothing in the timeline: the creation order is
        // unchanged and the feature is still live.
        assert_eq!(before, after);
        assert!(comp.is_live(id));
        assert_eq!(log.lock().unwrap().len(), 1);
    });
}

/// CF-225: whether a registered handler setting only a warning or an error
/// reaches final health 1 or 2 respectively when the referenced feature also
/// has unhealthy children is unsettled (U-CU2; §24.5: the feature layer
/// also examines dependent status when there was no error). The
/// crate models the health as the severity conversion of the feature's own
/// collected status only: the dependency specs carry no health, and a
/// dependency's state cannot raise or lower the reported health.
#[test]
#[ignore = "needs differential confirmation"]
fn custom_compute_child_health_unsettled() {
    use std::sync::Arc;

    use cw_features::{
        COMPUTE_STATUS_ERROR, COMPUTE_STATUS_WARNING, Component, CustomDependencyEntity,
        CustomFeatureDefinition, CustomFeatureEventArgs, CustomFeatureEventHandler, CustomFeatures,
        FeatureHealthState, add_custom, compute_status_to_health, dispatch_custom_compute,
    };
    use cw_topology::BodyId;

    #[derive(Debug)]
    struct WarnHandler;

    impl CustomFeatureEventHandler for WarnHandler {
        fn notify(&self, args: &CustomFeatureEventArgs) {
            args.add_warning();
        }
    }

    #[derive(Debug)]
    struct ErrHandler;

    impl CustomFeatureEventHandler for ErrHandler {
        fn notify(&self, args: &CustomFeatureEventArgs) {
            args.add_error();
        }
    }

    on_ui_thread(|| {
        let warn_definition =
            CustomFeatureDefinition::create("acme.ChildPin1", "ChildPin1", "/icons").unwrap();
        warn_definition
            .custom_feature_compute()
            .add(Arc::new(WarnHandler));
        let err_definition =
            CustomFeatureDefinition::create("acme.ChildPin2", "ChildPin2", "/icons").unwrap();
        err_definition
            .custom_feature_compute()
            .add(Arc::new(ErrHandler));

        let mut comp = Component::new();
        let mut warn_input = CustomFeatures::create_input(warn_definition);
        // The dependency spec carries no health: there is nothing for an
        // unhealthy child to contribute through.
        warn_input
            .add_dependency(
                Some("dep1"),
                Some(CustomDependencyEntity::BRepBody(BodyId::new(1))),
            )
            .unwrap();
        let warn_id = add_custom(&mut comp, Some(&warn_input)).unwrap();
        let err_input = CustomFeatures::create_input(err_definition);
        let err_id = add_custom(&mut comp, Some(&err_input)).unwrap();

        // Warning-only handler → health 1; error-only handler → health 2 —
        // whatever the dependency says (the child contribution stays unmodelled).
        assert_eq!(
            dispatch_custom_compute(&mut comp, warn_id).unwrap(),
            COMPUTE_STATUS_WARNING
        );
        assert_eq!(
            comp.feature(warn_id).unwrap().health_state(),
            FeatureHealthState::WarningFeatureHealthState
        );
        assert_eq!(
            dispatch_custom_compute(&mut comp, err_id).unwrap(),
            COMPUTE_STATUS_ERROR
        );
        assert_eq!(
            comp.feature(err_id).unwrap().health_state(),
            FeatureHealthState::ErrorFeatureHealthState
        );
        assert_eq!(
            compute_status_to_health(COMPUTE_STATUS_WARNING),
            FeatureHealthState::WarningFeatureHealthState
        );
    });
}

/// CF-226: §18.1 D-B2 settles the refusals at the command layer (a source
/// equal to the target: `CANNOT_DERIVE_SAME_DOC`; a source that already
/// depends on the target: refused as a cycle). Whether the API `add` path
/// itself re-runs the destination validation, and with which error code, is
/// unsettled: the model re-runs the same-design check and the cycle walk at
/// `add` and refuses both with code 3 (the family's only documented
/// rejection code).
#[test]
#[ignore = "needs differential confirmation"]
fn derive_add_destination_validation() {
    use cw_features::{Component, DeriveFeatures, FeatureErrorCode, add_derive};

    // The same-design check runs again at `add`: an input created for one
    // destination must not derive into its own source.
    let comp_a = Component::new();
    let mut comp_b = Component::new();
    let input = DeriveFeatures::create_input(&comp_a, comp_b.design_id()).unwrap();
    let err = add_derive(&mut comp_b, Some(&input)).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    // The cycle walk refuses a link that closes a cycle: A→B and B→C are
    // recorded links; a derive in C with source A would close A→B→C→A.
    let mut comp_a2 = Component::new();
    let mut comp_b2 = Component::new();
    let mut comp_c = Component::new();
    let input_ab = DeriveFeatures::create_input(&comp_a2, comp_b2.design_id()).unwrap();
    add_derive(&mut comp_a2, Some(&input_ab)).unwrap();
    let input_bc = DeriveFeatures::create_input(&comp_b2, comp_c.design_id()).unwrap();
    add_derive(&mut comp_b2, Some(&input_bc)).unwrap();
    let input_ca = DeriveFeatures::create_input(&comp_c, comp_a2.design_id()).unwrap();
    let err = add_derive(&mut comp_c, Some(&input_ca)).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// CF-227: M-Z §18 leaves the dimension exposure of the Sphere and Torus
/// primitives UNCERTAIN (probably only through the feature's model
/// parameters; storage evidence: the persisted sphere carries `rRadius`,
/// the persisted torus carries `rMajor`/`rMinor`). The model allocates no
/// initial parameter roles for the two classes; the fixture path records
/// the feature with its default name and no parameters.
#[test]
#[ignore = "needs differential confirmation"]
fn sphere_torus_dimension_exposure_open() {
    use cw_features::{Component, FeatureClass};

    // The modelled state: no role parameters for either class.
    assert!(FeatureClass::Sphere.initial_parameter_roles().is_empty());
    assert!(FeatureClass::Torus.initial_parameter_roles().is_empty());

    let mut comp = Component::new();
    let sphere = comp.add_feature(FeatureClass::Sphere);
    let torus = comp.add_feature(FeatureClass::Torus);
    assert!(comp.feature(sphere).unwrap().parameters().is_empty());
    assert!(comp.feature(torus).unwrap().parameters().is_empty());
    assert_eq!(comp.feature(sphere).unwrap().name(), "Sphere1");
    assert_eq!(comp.feature(torus).unwrap().name(), "Torus1");

    // The open question (differential confirmation): whether the API
    // exposes the primitive dimensions (the sphere radius; the torus major
    // and minor radii) as model parameters of the feature, and under which
    // role names and collection order. M-Z §18 directs creating each
    // primitive in the UI and listing its parameters.
}

/// CF-228: M-Z §6.2's `curve` getter first tests a flag of the
/// PathEntity object:
/// when it is set the getter returns null without recording an error. Which
/// states set the flag was not traced. The model resolves the registered
/// geometry for every entity of a settled path; the pin records the oracle
/// §6.2 directs — read `curve` on every entity of a fixture path and assert
/// non-null — and the open question of which state makes the original return
/// null there.
#[test]
#[ignore = "needs differential confirmation"]
fn path_entity_curve_null_flag_state() {
    use cw_features::{
        ChainedCurveOptions, ChainedCurveSource, PathEntity, PathEntityGeometry,
        record_path_entity_geometry,
    };
    use cw_geom::{Curve3D, Line3D};
    use cw_math::Point3;
    use cw_topology::EdgeId;

    // The modelled state: a settled path whose entities all carry registered
    // geometry — every `curve` readback resolves (the oracle's assertion).
    let a = PathEntity::BRepEdge(EdgeId::new(950_001));
    let b = PathEntity::BRepEdge(EdgeId::new(950_002));
    record_path_entity_geometry(
        a,
        PathEntityGeometry::new(
            Line3D::create(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0))
                .map(Curve3D::Line)
                .unwrap(),
            false,
        ),
    );
    record_path_entity_geometry(
        b,
        PathEntityGeometry::new(
            Line3D::create(Point3::new(1.0, 0.0, 0.0), Point3::new(1.0, 1.0, 0.0))
                .map(Curve3D::Line)
                .unwrap(),
            false,
        ),
    );
    let path = cw_features::create_path(
        ChainedCurveSource::Collection(vec![a, b]),
        ChainedCurveOptions::NoChainedCurves,
    )
    .unwrap();
    for index in 0..path.count() {
        assert!(path.entity_view(index).unwrap().curve().is_some());
    }

    // The open question (differential confirmation): which PathEntity states
    // set the offset-0x58 flag that makes the original's `curve` getter
    // return null without an error, and whether a fixture path ever reaches
    // one (§6.2's oracle: read `curve` on every entity and assert non-null).
}

/// CF-229: §4.6 `PatternElement.transform` (Matrix3D — the element's position
/// relative to the parent objects). The first element is always identity
/// (settled): the readback returns the identity matrix. The matrix values of
/// the remaining elements are kernel output the model layer cannot settle
/// from opaque entity handles: the readback returns `None` there (the same
/// capture-item position as `faces` and `occurrences`).
#[test]
#[ignore = "needs differential confirmation"]
fn pattern_element_transform_values() {
    use cw_features::circular_pattern::{
        CircularPatternEntity, CircularPatternFeatures, PatternAxis,
    };
    use cw_features::{Component, add_circular_pattern};
    use cw_math::Matrix4;
    use cw_topology::{BodyId, EdgeId};

    let mut comp = Component::new();
    let mut input = CircularPatternFeatures::create_input(
        vec![CircularPatternEntity::BRepBody(BodyId::new(0))],
        PatternAxis::BRepEdge(EdgeId::new(1)),
    )
    .unwrap();
    input.set_quantity(ValueInput::Real(3.0)).unwrap();
    let id = add_circular_pattern(&mut comp, &input).unwrap();
    let feature = CircularPatternFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.id(), id);
    let elements = feature.pattern_elements().unwrap();
    // The modelled state: the first element reads the identity matrix, the
    // rest read None (the kernel matrix values are not modelled).
    assert_eq!(
        elements.item(0).unwrap().transform(),
        Some(Matrix4::IDENTITY)
    );
    assert!(elements.item(1).unwrap().transform().is_none());
    assert!(elements.item(2).unwrap().transform().is_none());
    assert_eq!(elements.by_id(1).unwrap().parent_feature(), id);

    // The open question (differential confirmation): the Matrix3D values the
    // original returns for elements 1..n of a circular-pattern fixture
    // (position relative to the parent objects, composed through the
    // pattern's base transform).
}

/// CF-230: §3.3 ReplaceFace stores `sourceFaces`/`targetFaces` as given
/// (`ReplaceFaceState::new(input)` clones the lists). cw-features owns no
/// face registry (CF-215: only the extrude `profiles` vector is resolved
/// geometry), so the stored face ids are never resolved against live
/// geometry: a stale id — one that no longer exists after a topology change
/// — is stored and read back exactly as given, indistinguishable from a live
/// face at this layer. Sol r3 finding 6: the adjacent direct-edit constructor
/// still stores stale face ids without resolving them.
#[test]
#[ignore = "needs differential confirmation"]
fn replace_face_stores_face_ids_without_resolution() {
    use cw_features::{Component, ReplaceFaceFeatures, ReplaceFaceTarget, add_replace_face};
    use cw_topology::FaceId;

    let mut comp = Component::new();
    // A fabricated face id: no live geometry backs it, and the constructor
    // stores it as given.
    let stale = FaceId::new(900_001);
    let input =
        ReplaceFaceFeatures::create_input(vec![stale], true, ReplaceFaceTarget::Face(stale));
    let id = add_replace_face(&mut comp, &input).unwrap();

    // The modelled state: the stored faces read back exactly as given, with
    // nothing resolved behind them (the family has no compute result).
    let state = comp.replace_face_state(id).unwrap();
    assert_eq!(state.source_faces(), &[stale]);
    assert_eq!(state.target_faces(), Some(ReplaceFaceTarget::Face(stale)));

    // The open question (differential confirmation): what the original does
    // with unresolvable source/target face ids at `add` and at compute (an
    // error vs a silent acceptance), which no crate-layer fixture can observe.
}

/// CF-231: Sol r3 finding 6 records two compute-level observations the crate
/// cannot confirm: a zero-thickness Emboss (an emboss whose depth settles to
/// zero) and bodies coincident with the target geometry. Emboss has no
/// compute seam at this layer (CF-215), so neither observable can be
/// produced or asserted: creation records the handle-only state and no
/// compute result exists.
#[test]
#[ignore = "needs differential confirmation"]
fn zero_thickness_emboss_and_coincident_bodies_unverified() {
    use cw_features::{Component, EmbossFeatures, ValueInput, add_emboss};
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let face = FaceId::new(1);
    // A zero-depth emboss: the creation accepts it (only a *missing* depth
    // fails, code 3) and records the handle-only state — the profile list
    // cannot carry an id at this layer.
    let emboss = EmbossFeatures::create_input(vec![], vec![face], ValueInput::Real(0.0));
    let emboss_id = add_emboss(&mut comp, &emboss).unwrap();

    // The modelled state: the selection reads back as given and no compute
    // result exists, so the zero-thickness observable cannot be produced.
    assert_eq!(comp.emboss_state(emboss_id).unwrap().input_faces(), &[face]);
    assert!(comp.computed(emboss_id).is_none());

    // The open question (differential confirmation): the settled behaviour
    // of a zero-thickness emboss and of bodies coincident with the target
    // geometry, which no crate-layer fixture can observe.
}

/// CF-232: Sol r3 finding 4 — body ownership lives in each component's own
/// asset table, so a second component registering the same raw handle no
/// longer overwrites the first. The handle itself still carries no arena
/// identity: `BodyId` is a plain index within a topology (the topology type
/// has no identity field), so two topologies that each allocate body 5
/// produce indistinguishable raw handles. The residual case: a handle that
/// originates in component B's arena, handed to component A whose own arena
/// also holds index 5, resolves in A as A's own body — the modelled reading
/// below accepts it where an arena-qualified handle would refuse it.
#[test]
#[ignore = "needs differential confirmation"]
fn colliding_foreign_body_resolves_as_local() {
    use cw_features::Component;
    use cw_features::volumetric::{
        VolumetricBoundaryBody, VolumetricModelFeatures, add_volumetric_model, record_boundary_body,
    };
    use cw_topology::BodyId;

    let mut comp_a = Component::new();
    let mut comp_b = Component::new();
    // Component B's topology allocates body 5: this is the handle that will
    // travel to A.
    let from_b = BodyId::new(5);
    record_boundary_body(&mut comp_b, VolumetricBoundaryBody::BRepBody(from_b));
    // Component A's own topology also allocates a body 5.
    record_boundary_body(
        &mut comp_a,
        VolumetricBoundaryBody::BRepBody(BodyId::new(5)),
    );

    // The foreign-origin handle resolves in A as a local body, and the
    // same-component check accepts it: the residual the open question is
    // about. With an arena-qualified handle both reads would refuse it.
    assert_eq!(comp_a.resolve_body(from_b), Some(from_b));
    assert!(
        add_volumetric_model(
            &mut comp_a,
            &VolumetricModelFeatures::create_input(VolumetricBoundaryBody::BRepBody(from_b)),
        )
        .is_ok()
    );
}

type UiJob = Box<dyn FnOnce() + Send>;

/// Runs `job` on the process's UI thread (§22.9): one long-lived thread that
/// claims the process-wide UI-thread identity first (the host's role), so the
/// pins that dispatch the custom compute event share it while the harness's
/// own test threads stay parallel compute contexts. A panic inside `job` is
/// re-raised on the calling thread.
fn on_ui_thread<R: Send + 'static>(job: impl FnOnce() -> R + Send + 'static) -> R {
    use std::sync::mpsc::{Sender, channel};
    use std::sync::{Mutex, OnceLock};

    static UI: OnceLock<Mutex<Sender<UiJob>>> = OnceLock::new();
    let sender = UI
        .get_or_init(|| {
            let (tx, rx) = channel::<UiJob>();
            std::thread::spawn(move || {
                assert!(
                    cw_features::claim_ui_thread(),
                    "the test host claims the UI thread"
                );
                for job in rx {
                    job();
                }
            });
            Mutex::new(tx)
        })
        .lock()
        .expect("the UI-thread sender is not poisoned")
        .clone();
    let (result_tx, result_rx) = channel();
    sender
        .send(Box::new(move || {
            let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(job));
            let _ = result_tx.send(outcome);
        }))
        .expect("the UI thread is running");
    match result_rx.recv().expect("the UI thread answers") {
        Ok(value) => value,
        Err(panic) => std::panic::resume_unwind(panic),
    }
}

// ---------------------------------------------------------------------------
// The sketch-driven families (M-Z §9): CF-234 .. CF-254
// ---------------------------------------------------------------------------

/// The 4 × 4 × 2 box [−2,2]² × [0,2] (volume 32) registered as `id`.
fn sketch_driven_box(comp: &mut cw_features::Component, id: u32) -> cw_topology::BodyId {
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_math::{Point3, Vector3};

    let obb = OrientedBoundingBox3D::create(
        Point3::new(0.0, 0.0, 1.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        4.0,
        4.0,
        2.0,
    )
    .unwrap();
    let body = TemporaryBRepManager::get().create_box(&obb).unwrap();
    let handle = cw_topology::BodyId::new(id);
    comp.register_body_geometry(handle, body);
    handle
}

/// The XY disk of radius 1 at (2, 0) as a revolve profile.
fn sketch_driven_disk(comp: &mut cw_features::Component) -> cw_features::RevolveProfileItem {
    use cw_features::extrude::{ProfileGeometry, ProfileShape};
    use cw_math::{Point3, Vector3};

    cw_features::RevolveProfileItem::Profile(comp.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::new(2.0, 0.0, 0.0),
        shape: ProfileShape::Circle {
            center: Point3::new(2.0, 0.0, 0.0),
            radius: 1.0,
        },
    }))
}

/// The model Y axis as a sketch line.
fn sketch_driven_y_axis() -> cw_features::RevolveAxis {
    use cw_math::Point3;
    cw_features::RevolveAxis::SketchLine {
        id: 1,
        start: Point3::new(0.0, 0.0, 0.0),
        end: Point3::new(0.0, 1.0, 0.0),
    }
}

/// A closed 4 × 4 sketch square in the XY plane, counter-clockwise about +Z.
fn sketch_driven_square(comp: &mut cw_features::Component) -> cw_features::extrude::ProfileId {
    use cw_features::extrude::{ProfileGeometry, ProfileShape};
    use cw_math::{Point3, Vector3};

    comp.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::new(0.0, 0.0, 0.0),
        shape: ProfileShape::Polygon {
            points: vec![
                Point3::new(-2.0, -2.0, 0.0),
                Point3::new(2.0, -2.0, 0.0),
                Point3::new(2.0, 2.0, 0.0),
                Point3::new(-2.0, 2.0, 0.0),
            ],
            closed: true,
        },
    })
}

/// A one-line rib profile at z = 1.5 over the box.
fn sketch_driven_rib_input() -> cw_features::RibFeatureInput {
    use cw_features::{RibCurve, RibFeatures, ValueInput};
    use cw_math::Point3;

    RibFeatures::create_input(
        Some(vec![RibCurve {
            id: 1,
            start: Point3::new(-1.0, 0.0, 1.5),
            end: Point3::new(1.0, 0.0, 1.5),
        }]),
        Some(ValueInput::Real(0.2)),
        Some(cw_topology::BodyId::new(3)),
    )
    .unwrap()
}

/// CF-234: the default-name keys and display strings of the four new
/// sketch-driven classes are not in the §23.3 table; the model follows the
/// Revolve precedent ("Ruled Surface", "Scale", "Rib", "Shell").
#[test]
#[ignore = "needs differential confirmation"]
fn sketch_driven_default_names() {
    use cw_features::{
        Component, FeatureClass, RuledSurfaceFeatures, RuledSurfaceProfile, ScaleFeatures,
        ScaleInputEntity, ScalePoint, ShellFeatures, ShellInputEntity, ValueInput, add_rib,
        add_ruled_surface, add_scale, add_shell,
    };
    use cw_math::Point3;

    assert_eq!(
        FeatureClass::RuledSurface.default_name_key(),
        "FeatureRuledSurface"
    );
    assert_eq!(FeatureClass::Scale.default_name_key(), "FeatureScale");
    assert_eq!(FeatureClass::Rib.default_name_key(), "FeatureRib");
    assert_eq!(FeatureClass::Shell.default_name_key(), "FeatureShell");
    let mut comp = Component::new();
    let body = sketch_driven_box(&mut comp, 3);
    let square = sketch_driven_square(&mut comp);
    let ruled = RuledSurfaceFeatures::new(&comp)
        .create_input(
            Some(RuledSurfaceProfile::Sketch(square)),
            Some(ValueInput::Real(1.0)),
            Some(ValueInput::Real(0.0)),
            0,
            None,
        )
        .unwrap();
    let ruled = add_ruled_surface(&mut comp, &ruled).unwrap();
    let scale = ScaleFeatures::create_input(
        Some(vec![ScaleInputEntity::Body(body)]),
        Some(ScalePoint::ConstructionPoint {
            id: 1,
            position: Point3::new(0.0, 0.0, 0.0),
        }),
        Some(ValueInput::Real(2.0)),
    )
    .unwrap();
    let scale = add_scale(&mut comp, &scale).unwrap().unwrap();
    let rib = add_rib(&mut comp, &sketch_driven_rib_input()).unwrap();
    let mut shell =
        ShellFeatures::create_input(Some(vec![ShellInputEntity::Body(body)]), true).unwrap();
    shell
        .set_inside_thickness(Some(ValueInput::Real(0.2)))
        .unwrap();
    let shell = add_shell(&mut comp, &shell).unwrap();
    let names: Vec<&str> = [ruled, scale, rib, shell]
        .iter()
        .map(|id| comp.feature(*id).unwrap().name())
        .collect();
    assert_eq!(names, ["Ruled Surface1", "Scale1", "Rib1", "Shell1"]);
}

/// CF-235: §24.6 has no row for the sketch-driven families; their role
/// parameters take the persisted field names (`rDistance`/`rAngle`,
/// `scaleFactor`/`xScaleFactor`.., `rAlongAngle`/`rAgainstAngle`,
/// `rThickness`/`rDepth`/`rDraftAngle`/`rFilletRadius`) and the shell the
/// request's internal labels (`innerThickness`/`outerThickness`).
#[test]
#[ignore = "needs differential confirmation"]
fn sketch_driven_provisional_roles() {
    use cw_features::{
        Component, RevolveFeatures, RuledSurfaceFeatures, RuledSurfaceProfile, ShellFeatures,
        ShellInputEntity, ValueInput, add_revolve, add_rib, add_ruled_surface, add_shell,
        role_units,
    };

    let mut comp = Component::new();
    let square = sketch_driven_square(&mut comp);
    let input = RuledSurfaceFeatures::new(&comp)
        .create_input(
            Some(RuledSurfaceProfile::Sketch(square)),
            Some(ValueInput::Real(1.0)),
            Some(ValueInput::Real(0.0)),
            0,
            None,
        )
        .unwrap();
    add_ruled_surface(&mut comp, &input).unwrap();
    let view = RuledSurfaceFeatures::new(&comp).item(0).unwrap();
    assert_eq!(view.distance().unwrap().role(), "rDistance");
    assert_eq!(view.angle().unwrap().role(), "rAngle");
    assert_eq!(role_units("rAngle"), "rad");

    let disk = sketch_driven_disk(&mut comp);
    let mut input =
        RevolveFeatures::create_input(Some(vec![disk]), Some(sketch_driven_y_axis()), 3).unwrap();
    input
        .set_two_side_angle_extent(Some(ValueInput::Real(0.5)), Some(ValueInput::Real(0.5)))
        .unwrap();
    add_revolve(&mut comp, &input).unwrap();
    let roles: Vec<&str> = RevolveFeatures::new(&comp)
        .item(0)
        .unwrap()
        .angle_parameters()
        .iter()
        .map(|p| p.role())
        .collect();
    assert_eq!(roles, ["rAlongAngle", "rAgainstAngle"]);

    add_rib(&mut comp, &sketch_driven_rib_input()).unwrap();
    assert_eq!(
        cw_features::RibFeatures::new(&comp)
            .item(0)
            .unwrap()
            .thickness()
            .unwrap()
            .role(),
        "rThickness"
    );

    let body = sketch_driven_box(&mut comp, 3);
    let mut input =
        ShellFeatures::create_input(Some(vec![ShellInputEntity::Body(body)]), true).unwrap();
    input
        .set_inside_thickness(Some(ValueInput::Real(0.2)))
        .unwrap();
    input
        .set_outside_thickness(Some(ValueInput::Real(0.1)))
        .unwrap();
    add_shell(&mut comp, &input).unwrap();
    let view = ShellFeatures::new(&comp).item(0).unwrap();
    assert_eq!(view.inside_thickness().unwrap().role(), "innerThickness");
    assert_eq!(view.outside_thickness().unwrap().role(), "outerThickness");
    assert_eq!(role_units("innerThickness"), "cm");
}

/// CF-236: the frozen two-section ruled-surface kernel operation does not
/// cover the profile + distance/angle/direction semantics, so the compute
/// composes planar strips on straight profile edges. A curved profile edge is
/// not settled (code 2), and an open sketch profile (no region) takes its
/// outward side to the right of the travel direction about the plane normal.
#[test]
#[ignore = "needs differential confirmation"]
fn ruled_surface_compute_scope() {
    use cw_features::extrude::{ProfileGeometry, ProfileShape};
    use cw_features::{
        Component, FeatureErrorCode, RuledSurfaceFeatures, RuledSurfaceProfile, ValueInput,
        add_ruled_surface, compute_ruled_surface,
    };
    use cw_math::{Point3, Vector3};

    let mut comp = Component::new();
    let circle = comp.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::new(0.0, 0.0, 0.0),
        shape: ProfileShape::Circle {
            center: Point3::new(0.0, 0.0, 0.0),
            radius: 1.0,
        },
    });
    let open = comp.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::new(0.0, 0.0, 0.0),
        shape: ProfileShape::Polygon {
            points: vec![Point3::new(0.0, 0.0, 0.0), Point3::new(0.0, 2.0, 0.0)],
            closed: false,
        },
    });
    let make = |comp: &mut Component, profile| {
        let input = RuledSurfaceFeatures::new(comp)
            .create_input(
                Some(RuledSurfaceProfile::Sketch(profile)),
                Some(ValueInput::Real(1.0)),
                Some(ValueInput::Real(0.0)),
                0,
                None,
            )
            .unwrap();
        add_ruled_surface(comp, &input).unwrap()
    };
    let curved = make(&mut comp, circle);
    assert_eq!(
        compute_ruled_surface(&comp, curved).unwrap_err().code(),
        FeatureErrorCode::InternalValidationError
    );
    let line = make(&mut comp, open);
    let computed = compute_ruled_surface(&comp, line).unwrap();
    assert!((computed.area - 2.0).abs() < 1e-12);
    // Travelling +Y about +Z, the right side is +X.
    let max_x = computed
        .topology
        .parts()
        .vertices
        .iter()
        .map(|v| v.point.x)
        .fold(f64::MIN, f64::max);
    assert!((max_x - 1.0).abs() < 1e-12);
}

/// CF-237: two modelled refusals the spec does not pin to a stage: a
/// Direction ruled surface whose input carries no direction entity fails
/// `add` with code 3, and an edge profile with no edges makes the profile
/// setter report false (so `createInput` fails with code 2).
#[test]
#[ignore = "needs differential confirmation"]
fn ruled_surface_direction_without_entity() {
    use cw_features::{
        Component, FeatureErrorCode, RuledSurfaceFeatures, RuledSurfaceProfile, ValueInput,
        add_ruled_surface,
    };

    let mut comp = Component::new();
    let square = sketch_driven_square(&mut comp);
    let mut input = RuledSurfaceFeatures::new(&comp)
        .create_input(
            Some(RuledSurfaceProfile::Sketch(square)),
            Some(ValueInput::Real(1.0)),
            Some(ValueInput::Real(0.0)),
            2,
            None,
        )
        .unwrap();
    assert!(input.direction().is_none());
    assert_eq!(
        add_ruled_surface(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    assert!(
        !input
            .set_profile(Some(RuledSurfaceProfile::Edges(vec![])))
            .unwrap()
    );
    let err = RuledSurfaceFeatures::new(&comp)
        .create_input(
            Some(RuledSurfaceProfile::Edges(vec![])),
            Some(ValueInput::Real(1.0)),
            Some(ValueInput::Real(0.0)),
            0,
            None,
        )
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
}

/// CF-238: the corner treatment between strips. A rounded corner that opens
/// is modelled as a circular sector about the corner vertex in the corner
/// plane; a mitered corner, and any corner that closes, extends the strips
/// to the meeting point of their offset lines. The 4 × 4 square with tangent
/// strips of width 1 gives 16 + π rounded and 20 mitered.
#[test]
#[ignore = "needs differential confirmation"]
fn ruled_surface_corner_shapes() {
    use cw_features::{
        Component, RuledSurfaceFeatures, RuledSurfaceProfile, ValueInput, add_ruled_surface,
        compute_ruled_surface,
    };

    for (corner, area, sectors) in [(0, 16.0 + std::f64::consts::PI, 4), (1, 20.0, 0)] {
        let mut comp = Component::new();
        let square = sketch_driven_square(&mut comp);
        let mut input = RuledSurfaceFeatures::new(&comp)
            .create_input(
                Some(RuledSurfaceProfile::Sketch(square)),
                Some(ValueInput::Real(1.0)),
                Some(ValueInput::Real(0.0)),
                0,
                None,
            )
            .unwrap();
        input.set_corner_type(corner).unwrap();
        let id = add_ruled_surface(&mut comp, &input).unwrap();
        let computed = compute_ruled_surface(&comp, id).unwrap();
        assert!((computed.area - area).abs() < 1e-12);
        assert_eq!(computed.corner_faces, sectors);
    }
}

/// CF-239: §22.1 item 14 brackets the transition from unchanged geometry
/// between 10⁻⁶ and 1.0001 × 10⁻⁶ "for this box". The model reads it as an
/// absolute limit on the uniform factor (at or below 10⁻⁶ the transform is
/// the identity, the feature stays healthy) and applies no limit to
/// non-uniform factors.
#[test]
#[ignore = "needs differential confirmation"]
fn scale_unchanged_geometry_threshold() {
    use cw_features::{
        Component, ScaleFeatures, ScaleInputEntity, ScalePoint, ValueInput, add_scale,
        compute_scale,
    };
    use cw_math::Point3;

    let origin = ScalePoint::ConstructionPoint {
        id: 1,
        position: Point3::new(0.0, 0.0, 0.0),
    };
    let volume = |uniform: bool, factor: f64| {
        let mut comp = Component::new();
        let body = sketch_driven_box(&mut comp, 3);
        let mut input = ScaleFeatures::create_input(
            Some(vec![ScaleInputEntity::Body(body)]),
            Some(origin),
            Some(ValueInput::Real(factor)),
        )
        .unwrap();
        if !uniform {
            let r = Some(ValueInput::Real(factor));
            input
                .set_to_non_uniform(r.clone(), r.clone(), Some(ValueInput::Real(1.0)))
                .unwrap();
        }
        let id = add_scale(&mut comp, &input).unwrap().unwrap();
        compute_scale(&comp, id).unwrap().bodies[0].volume.unwrap()
    };
    assert!((volume(true, 1e-6) - 32.0).abs() < 1e-9);
    assert!(volume(true, 1.0001e-6) < 1e-9);
    // Non-uniform: no limit, the tiny factors scale.
    assert!(volume(false, 1e-6) < 1e-9);
}

/// CF-240: the non-uniform factor rules the spec leaves open. A non-uniform
/// axis factor at or below zero fails `add` with code 3 (the uniform rule
/// extended); the feature mode setters refuse such a factor with code 2 and
/// change nothing; switching modes frees the other mode's parameters.
#[test]
#[ignore = "needs differential confirmation"]
fn scale_non_uniform_factor_rules() {
    use cw_features::{
        Component, FeatureErrorCode, ScaleFeature, ScaleFeatures, ScaleInputEntity, ScalePoint,
        ValueInput, add_scale,
    };
    use cw_math::Point3;

    let mut comp = Component::new();
    let body = sketch_driven_box(&mut comp, 3);
    let origin = ScalePoint::ConstructionPoint {
        id: 1,
        position: Point3::new(0.0, 0.0, 0.0),
    };
    let r = |v| Some(ValueInput::Real(v));
    let mut input = ScaleFeatures::create_input(
        Some(vec![ScaleInputEntity::Body(body)]),
        Some(origin),
        r(2.0),
    )
    .unwrap();
    input.set_to_non_uniform(r(2.0), r(0.0), r(1.0)).unwrap();
    assert_eq!(
        add_scale(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    input.set_to_non_uniform(r(2.0), r(3.0), r(4.0)).unwrap();
    let id = add_scale(&mut comp, &input).unwrap().unwrap();
    comp.roll_to(id).unwrap();
    assert_eq!(
        ScaleFeature::set_to_uniform(&mut comp, id, r(-1.0))
            .unwrap_err()
            .code(),
        FeatureErrorCode::InternalValidationError
    );
    assert!(!ScaleFeatures::new(&comp).item(0).unwrap().is_uniform());
    assert!(ScaleFeature::set_to_uniform(&mut comp, id, r(2.0)).unwrap());
    let view = ScaleFeatures::new(&comp).item(0).unwrap();
    assert!(view.x_scale().is_none());
    assert_eq!(comp.params().len(), 1, "the axis parameters were freed");
}

/// CF-241: the API caller of the scale request was not identified, so the
/// entity rules are the modelled reading of §9.3: in a parametric design a
/// mesh body, the root component or an occurrence fails `add` with code 3;
/// sketches and T-Spline bodies count as resolving targets but carry no
/// geometry at this layer (no copy is scaled); the occurrence-space mapping
/// of the point is not modelled.
#[test]
#[ignore = "needs differential confirmation"]
fn scale_entity_rules() {
    use cw_features::{
        Component, FeatureErrorCode, ScaleFeatures, ScaleInputEntity, ScalePoint, ValueInput,
        add_scale, compute_scale,
    };
    use cw_math::Point3;

    let origin = ScalePoint::ConstructionPoint {
        id: 1,
        position: Point3::new(0.0, 0.0, 0.0),
    };
    let mut comp = Component::new();
    let input = ScaleFeatures::create_input(
        Some(vec![ScaleInputEntity::MeshBody(9)]),
        Some(origin),
        Some(ValueInput::Real(2.0)),
    )
    .unwrap();
    assert_eq!(
        add_scale(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    let input = ScaleFeatures::create_input(
        Some(vec![ScaleInputEntity::Sketch(4)]),
        Some(origin),
        Some(ValueInput::Real(2.0)),
    )
    .unwrap();
    let id = add_scale(&mut comp, &input).unwrap().unwrap();
    assert!(compute_scale(&comp, id).unwrap().bodies.is_empty());
}

/// CF-242: no revolve operation exists in the frozen B-Rep layer, so the
/// compute is measured, not built: it gives the swept volume and the side,
/// start and end face counts (the §22.1 observables) without a topology.
/// The direct branch runs the same request and keeps no parameter.
#[test]
#[ignore = "needs differential confirmation"]
fn revolve_result_is_measured_not_built() {
    use cw_features::{Component, RevolveFeatures, ValueInput, add_revolve, compute_revolve};

    let mut comp = Component::new();
    let disk = sketch_driven_disk(&mut comp);
    let mut input =
        RevolveFeatures::create_input(Some(vec![disk]), Some(sketch_driven_y_axis()), 3).unwrap();
    input
        .set_angle_extent(false, Some(ValueInput::Expression("90 deg".to_owned())))
        .unwrap();
    let id = add_revolve(&mut comp, &input).unwrap();
    let computed = compute_revolve(&comp, id).unwrap();
    assert!((computed.volume.unwrap() - std::f64::consts::PI.powi(2)).abs() < 1e-9);
    assert_eq!(
        (
            computed.side_faces,
            computed.start_faces,
            computed.end_faces
        ),
        (1, 1, 1)
    );
    assert!(comp.computed(id).is_none());
    let mut direct = Component::new_direct();
    let disk = sketch_driven_disk(&mut direct);
    let mut input =
        RevolveFeatures::create_input(Some(vec![disk]), Some(sketch_driven_y_axis()), 3).unwrap();
    input
        .set_angle_extent(false, Some(ValueInput::Real(1.0)))
        .unwrap();
    add_revolve(&mut direct, &input).unwrap();
    assert_eq!(direct.params().len(), 0);
}

/// CF-243: to-entity stops are settled for points, vertices and planes that
/// contain the axis. A plane that does not contain the axis (the §22.1
/// two-sided stop fixture: disks at x = 2 on z = ±0.5, volume 3.18439529
/// with the finite faces extended) and a body are not settled: the request
/// fails with code 3. The persisted extend-face option has no documented
/// meaning and is not modelled.
#[test]
#[ignore = "needs differential confirmation"]
fn revolve_stops_beyond_axial_planes() {
    use cw_features::{
        Component, FeatureErrorCode, PlaneId, RevolveFeatures, RevolveToEntity, add_revolve,
    };
    use cw_math::{Point3, Vector3};

    let mut comp = Component::new();
    let disk = sketch_driven_disk(&mut comp);
    let plane = |z: f64, n: u32| RevolveToEntity::ConstructionPlane {
        plane: PlaneId::new(n),
        origin: Point3::new(2.0, 0.0, z),
        normal: Vector3::new(0.0, 0.0, 1.0),
    };
    let mut input =
        RevolveFeatures::create_input(Some(vec![disk]), Some(sketch_driven_y_axis()), 3).unwrap();
    input
        .set_two_side_to_extent(Some(plane(0.5, 1)), Some(plane(-0.5, 2)))
        .unwrap();
    // Expected by the fixture: success with volume 3.18439529.
    assert_eq!(
        add_revolve(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
}

/// CF-244: §22.1 items 12/41 record the inclined-axis case at "angle input
/// 1.57 radians", but the recorded volumes (8.82764254 unprojected,
/// 9.86960440 projected) are exactly those of a quarter turn (π/2); 1.57
/// itself gives 8.8232 and 9.8646. The model computes the swept volume of
/// the angle it is given.
#[test]
#[ignore = "needs differential confirmation"]
fn revolve_inclined_axis_recorded_angle() {
    use cw_features::{
        Component, RevolveAxis, RevolveFeatures, ValueInput, add_revolve, compute_revolve,
    };
    use cw_math::Point3;

    let axis = RevolveAxis::SketchLine {
        id: 4,
        start: Point3::new(0.0, 0.0, 0.0),
        end: Point3::new(0.0, 2.0, 1.0),
    };
    for (angle, volume) in [
        (std::f64::consts::FRAC_PI_2, 8.827_642_54),
        (1.57, 8.823_167_30),
    ] {
        let mut comp = Component::new();
        let disk = sketch_driven_disk(&mut comp);
        let mut input = RevolveFeatures::create_input(Some(vec![disk]), Some(axis), 3).unwrap();
        input
            .set_angle_extent(false, Some(ValueInput::Real(angle)))
            .unwrap();
        let id = add_revolve(&mut comp, &input).unwrap();
        let v = compute_revolve(&comp, id).unwrap().volume.unwrap();
        assert!((v - volume).abs() < 1e-6, "{angle}: {v}");
    }
}

/// CF-245: "an operation not allowed for surfaces" (code 3) is not listed;
/// the model allows NewBody and NewComponent for a surface revolve and
/// refuses Join, Cut and Intersect.
#[test]
#[ignore = "needs differential confirmation"]
fn revolve_surface_operations() {
    use cw_features::{Component, FeatureErrorCode, RevolveFeatures, ValueInput, add_revolve};

    for (operation, ok) in [(0, false), (1, false), (2, false), (3, true), (4, true)] {
        let mut comp = Component::new();
        let disk = sketch_driven_disk(&mut comp);
        let mut input = RevolveFeatures::create_input(
            Some(vec![disk]),
            Some(sketch_driven_y_axis()),
            operation,
        )
        .unwrap();
        input.set_is_solid(false);
        input
            .set_angle_extent(false, Some(ValueInput::Real(1.0)))
            .unwrap();
        let result = add_revolve(&mut comp, &input);
        assert_eq!(result.is_ok(), ok, "operation {operation}");
        if let Err(err) = result {
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }
    }
}

/// CF-246: two-sided angles whose sum reaches 360° are modelled as a full
/// turn (as one-sided 450° and symmetric 180° are), with the full-revolve
/// flag left clear; the exact-360° flag test reads the angle in degrees with
/// a 10⁻⁹° tolerance for the radian round trip.
#[test]
#[ignore = "needs differential confirmation"]
fn revolve_two_sided_full_turn() {
    use cw_features::{Component, RevolveFeatures, ValueInput, add_revolve, compute_revolve};

    let mut comp = Component::new();
    let disk = sketch_driven_disk(&mut comp);
    let mut input =
        RevolveFeatures::create_input(Some(vec![disk]), Some(sketch_driven_y_axis()), 3).unwrap();
    input
        .set_two_side_angle_extent(
            Some(ValueInput::Expression("200 deg".to_owned())),
            Some(ValueInput::Expression("160 deg".to_owned())),
        )
        .unwrap();
    let id = add_revolve(&mut comp, &input).unwrap();
    let computed = compute_revolve(&comp, id).unwrap();
    assert!(computed.full_turn);
    assert!(!comp.revolve_state(id).unwrap().is_full_revolve());
    let mut input =
        RevolveFeatures::create_input(Some(vec![disk]), Some(sketch_driven_y_axis()), 3).unwrap();
    input
        .set_angle_extent(false, Some(ValueInput::Real(std::f64::consts::TAU)))
        .unwrap();
    let id = add_revolve(&mut comp, &input).unwrap();
    assert!(comp.revolve_state(id).unwrap().is_full_revolve());
}

/// CF-247: the rib solid is not built here (the §22.1 rib fixtures stand on
/// a shelled box and a union this layer does not settle). The compute
/// evaluates the four parameters and records the health: a nonzero draft is
/// an error with or without a pull direction (the draft reblend is not
/// available), a nonpositive thickness is an error, a fillet radius alone is
/// healthy.
#[test]
#[ignore = "needs differential confirmation"]
fn rib_health_without_the_solid() {
    use cw_features::{
        Component, FeatureHealthState, PlaneId, RibPullDirection, ValueInput, add_rib, compute_rib,
    };
    use cw_math::Vector3;

    let mut comp = Component::new();
    let mut input = sketch_driven_rib_input();
    input.set_draft_angle(Some(ValueInput::Real(0.02))).unwrap();
    input.set_draft_pull_direction(Some(RibPullDirection::ConstructionPlane {
        plane: PlaneId::new(1),
        normal: Vector3::new(0.0, 0.0, 1.0),
    }));
    let id = add_rib(&mut comp, &input).unwrap();
    assert_eq!(
        compute_rib(&mut comp, id, None).unwrap().health,
        FeatureHealthState::ErrorFeatureHealthState
    );
    let mut input = sketch_driven_rib_input();
    input.set_thickness(Some(ValueInput::Real(0.0))).unwrap();
    let id = add_rib(&mut comp, &input).unwrap();
    assert_eq!(
        compute_rib(&mut comp, id, None).unwrap().health,
        FeatureHealthState::ErrorFeatureHealthState
    );
}

/// CF-248: "must form one connected chain" names no stage. The model checks
/// it at `add` and in the feature's `curves` setter (code 3), not at
/// `createInput` or the input setter.
#[test]
#[ignore = "needs differential confirmation"]
fn rib_chain_check_stage() {
    use cw_features::{Component, FeatureErrorCode, RibCurve, add_rib};
    use cw_math::Point3;

    let mut input = sketch_driven_rib_input();
    let gap = vec![
        RibCurve {
            id: 1,
            start: Point3::new(0.0, 0.0, 0.0),
            end: Point3::new(1.0, 0.0, 0.0),
        },
        RibCurve {
            id: 2,
            start: Point3::new(2.0, 0.0, 0.0),
            end: Point3::new(3.0, 0.0, 0.0),
        },
    ];
    input.set_curves(Some(gap)).unwrap();
    let mut comp = Component::new();
    assert_eq!(
        add_rib(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
}

/// CF-249: the rib's direct branch follows the Web precedent (the shared
/// add body): the four role parameters exist on a direct design and the
/// thickness getter resolves, while the state-backed members read null.
#[test]
#[ignore = "needs differential confirmation"]
fn rib_direct_branch_parameters() {
    use cw_features::{Component, add_rib};

    let mut comp = Component::new_direct();
    let id = add_rib(&mut comp, &sketch_driven_rib_input()).unwrap();
    let view = cw_features::RibFeatures::new(&comp).item(0).unwrap();
    assert_eq!(comp.feature(id).unwrap().parameters().len(), 4);
    assert!(view.thickness().is_some());
    assert!(view.curves().is_none());
    assert!(view.extent_type().is_none());
}

/// CF-250: the shell compute settles convex planar bodies only (the face
/// offset module of the original was not studied at class level). Inward
/// rounded offsets equal sharp ones on a convex body; a rounded outward
/// offset and a non-convex or curved body fail the request (code 3).
#[test]
#[ignore = "needs differential confirmation"]
fn shell_compute_scope() {
    use cw_brep::TemporaryBRepManager;
    use cw_features::{
        Component, FeatureErrorCode, ShellFeatures, ShellInputEntity, ValueInput, add_shell,
        compute_shell,
    };
    use cw_math::Point3;

    let mut comp = Component::new();
    let body = sketch_driven_box(&mut comp, 3);
    let mut input =
        ShellFeatures::create_input(Some(vec![ShellInputEntity::Body(body)]), true).unwrap();
    input
        .set_inside_thickness(Some(ValueInput::Real(0.2)))
        .unwrap();
    input.set_shell_type(1).unwrap();
    let id = add_shell(&mut comp, &input).unwrap();
    assert!((compute_shell(&comp, id).unwrap().bodies[0].volume - 11.264).abs() < 1e-9);
    input
        .set_outside_thickness(Some(ValueInput::Real(0.2)))
        .unwrap();
    assert_eq!(
        add_shell(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    let sphere = TemporaryBRepManager::get()
        .create_sphere(Point3::new(0.0, 0.0, 0.0), 1.0)
        .unwrap();
    let round = cw_topology::BodyId::new(8);
    comp.register_body_geometry(round, sphere);
    let mut input =
        ShellFeatures::create_input(Some(vec![ShellInputEntity::Body(round)]), true).unwrap();
    input
        .set_inside_thickness(Some(ValueInput::Real(0.2)))
        .unwrap();
    assert_eq!(
        add_shell(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
}

/// CF-251: a body promoted from a full face selection and a directly selected
/// body reach the request in different lists, and the code alone does not
/// prove they give the same result; the model shells both the same way (the
/// §22.1 body and all-six-face cases agreed).
#[test]
#[ignore = "needs differential confirmation"]
fn shell_promoted_equals_direct_body() {
    use cw_features::{
        Component, ShellFeatures, ShellInputEntity, ValueInput, add_shell, compute_shell,
        sort_shell_input,
    };

    let mut comp = Component::new();
    let body = sketch_driven_box(&mut comp, 3);
    let faces: Vec<ShellInputEntity> = comp
        .body_geometry(body)
        .unwrap()
        .faces()
        .into_iter()
        .map(|face| ShellInputEntity::Face { body, face })
        .collect();
    let sorted = sort_shell_input(&comp, &faces);
    assert_eq!(sorted.promoted_bodies, vec![body]);
    let mut results = Vec::new();
    for entities in [faces, vec![ShellInputEntity::Body(body)]] {
        let mut input = ShellFeatures::create_input(Some(entities), true).unwrap();
        input
            .set_inside_thickness(Some(ValueInput::Real(0.2)))
            .unwrap();
        let id = add_shell(&mut comp, &input).unwrap();
        let shelled = &compute_shell(&comp, id).unwrap().bodies[0];
        results.push((shelled.faces, shelled.volume));
    }
    assert_eq!(results[0].0, results[1].0);
    assert!((results[0].1 - results[1].1).abs() < 1e-12);
}

/// CF-252: "both set → two parameter values" and "only the nonzero
/// parameter exists" (§22.1) disagree for an explicit zero side. The model
/// allocates a parameter for every side the input sets, and the feature
/// getter returns null for a side whose value is zero.
#[test]
#[ignore = "needs differential confirmation"]
fn shell_explicit_zero_side() {
    use cw_features::{Component, ShellFeatures, ShellInputEntity, ValueInput, add_shell};

    let mut comp = Component::new();
    let body = sketch_driven_box(&mut comp, 3);
    let mut input =
        ShellFeatures::create_input(Some(vec![ShellInputEntity::Body(body)]), true).unwrap();
    input
        .set_inside_thickness(Some(ValueInput::Real(0.2)))
        .unwrap();
    input
        .set_outside_thickness(Some(ValueInput::Real(0.0)))
        .unwrap();
    add_shell(&mut comp, &input).unwrap();
    assert_eq!(comp.params().len(), 2);
    assert!(
        ShellFeatures::new(&comp)
            .item(0)
            .unwrap()
            .outside_thickness()
            .is_none()
    );
}

/// CF-253: "the call fails if a face and the body that owns it are both
/// included" names no stage for creation. The model stores the pair at
/// `createInput` and fails `add` with code 3; the feature setter reports
/// false as specified.
#[test]
#[ignore = "needs differential confirmation"]
fn shell_face_with_owner_at_add() {
    use cw_features::{
        Component, FeatureErrorCode, ShellFeatures, ShellInputEntity, ValueInput, add_shell,
    };

    let mut comp = Component::new();
    let body = sketch_driven_box(&mut comp, 3);
    let face = comp.body_geometry(body).unwrap().faces()[0];
    let mut input = ShellFeatures::create_input(
        Some(vec![
            ShellInputEntity::Face { body, face },
            ShellInputEntity::Body(body),
        ]),
        true,
    )
    .unwrap();
    input
        .set_inside_thickness(Some(ValueInput::Real(0.2)))
        .unwrap();
    assert_eq!(
        add_shell(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
}

/// CF-254: the order of the shelled bodies in the result: the partly
/// selected bodies (by body handle), then the promoted ones, then the
/// directly selected ones — the order the sorted request lists them.
#[test]
#[ignore = "needs differential confirmation"]
fn shell_result_order() {
    use cw_features::{
        Component, ShellFeatures, ShellInputEntity, ValueInput, add_shell, compute_shell,
    };

    let mut comp = Component::new();
    let direct = sketch_driven_box(&mut comp, 3);
    let partial = sketch_driven_box(&mut comp, 4);
    let face = comp.body_geometry(partial).unwrap().faces()[0];
    let mut input = ShellFeatures::create_input(
        Some(vec![
            ShellInputEntity::Body(direct),
            ShellInputEntity::Face {
                body: partial,
                face,
            },
        ]),
        true,
    )
    .unwrap();
    input
        .set_inside_thickness(Some(ValueInput::Real(0.2)))
        .unwrap();
    let id = add_shell(&mut comp, &input).unwrap();
    let order: Vec<_> = compute_shell(&comp, id)
        .unwrap()
        .bodies
        .iter()
        .map(|b| b.body)
        .collect();
    assert_eq!(order, vec![partial, direct]);
}

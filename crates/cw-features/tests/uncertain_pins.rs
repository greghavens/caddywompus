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
    ExtentRole, FeatureClass, FeatureError, FeatureErrorCode, FeatureId, FeatureList,
    ModelParameter, ParamId, ParameterRegistry, ValueInput, call_member, clear_last_error,
    get_last_error, record_feature_error, role_units, unique_name,
};

/// The message shapes and the last-error retention rule, exercised through the sink.
#[test]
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
    // Through the sink: recording stores the message as the description.
    clear_last_error();
    record_feature_error(&err);
    assert_eq!(
        get_last_error().message(),
        err.message(),
        "the description is the message alone"
    );
    // The read does not clear: a second read returns the same record.
    assert_eq!(get_last_error().message(), err.message());
    // The retention rule: a non-3 record after a code-3 record keeps the code-3 record.
    record_feature_error(&err3);
    record_feature_error(&err);
    assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
    // A code-1 record after a code-3 record is dropped as well.
    record_feature_error(&FeatureError::Unexpected("boom"));
    assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
    // A code-3 record after a code-2 record replaces it.
    clear_last_error();
    record_feature_error(&err);
    record_feature_error(&err3);
    assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(get_last_error().message(), err3.message());
    // A new outermost call resets the sink to "no error".
    let ok: Result<(), FeatureError> = call_member(|| Ok(()));
    assert!(ok.is_ok());
    assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
    assert_eq!(get_last_error().message(), "");
}

/// Parameter names come from one counter: a later feature with different options (a thin
/// wall) continues the high-water mark in its role-creation order, a user parameter uses up
/// a number, and a taken name is skipped.
#[test]
fn param_allocation_beyond_fixtures() {
    let mut c = Component::new();
    // Plain extrude: the confirmed shape (d1 AlongDistance, d2 TaperAngle).
    let profile = c.add_profile(circle_geometry());
    let plain_input = distance_input(&c, profile);
    let plain = ExtrudeFeatures::add(&mut c, &plain_input).unwrap();
    let plain_params = c.feature(plain).unwrap().parameters().to_vec();
    assert_eq!(c.param(plain_params[0]).unwrap().name(), "d1");
    assert_eq!(c.param(plain_params[1]).unwrap().name(), "d2");
    // Thin extrude in the same component: Side1WallThickness first, then the plain roles.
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
    assert_eq!(c.param(thin_params[1]).unwrap().role(), "AlongDistance");
    assert_eq!(c.param(thin_params[2]).unwrap().role(), "TaperAngle");
    // A user parameter uses up d6; the next feature starts at d7.
    c.add_user_parameter("width", "10 mm").unwrap();
    let next_profile = c.add_profile(circle_geometry());
    let next_input = distance_input(&c, next_profile);
    let next = ExtrudeFeatures::add(&mut c, &next_input).unwrap();
    let next_params = c.feature(next).unwrap().parameters().to_vec();
    assert_eq!(c.param(next_params[0]).unwrap().name(), "d7");
    // A user parameter named like the next model parameter makes the allocator skip it.
    c.add_user_parameter("d10", "1 mm").unwrap();
    let skip_profile = c.add_profile(circle_geometry());
    let skip_input = distance_input(&c, skip_profile);
    let skip = ExtrudeFeatures::add(&mut c, &skip_input).unwrap();
    let skip_params = c.feature(skip).unwrap().parameters().to_vec();
    assert_eq!(c.param(skip_params[0]).unwrap().name(), "d11");
    assert_eq!(c.param(skip_params[1]).unwrap().name(), "d12");
    // A taken user-parameter name is refused with code 3.
    assert_eq!(
        c.add_user_parameter("width", "1").unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
}

/// `linkedFeatures` is computed from the link group: the representative's same-class
/// members in creation order, then the representative, never the asking feature.
#[test]
fn feature_list_iteration_order() {
    let mut c = Component::new();
    let a = c.add_feature(FeatureClass::Extrude);
    let b = c.add_feature(FeatureClass::Extrude);
    let other = c.add_feature(FeatureClass::Hole);
    let cc = c.add_feature(FeatureClass::Extrude);
    // Recorded out of order and with a member of another class.
    c.link_features(a, vec![cc, other, b]);
    let of_a = c.linked_features(a).unwrap();
    assert_eq!(of_a, vec![b, cc]);
    assert_eq!(c.linked_features(b).unwrap(), vec![cc, a]);
    assert_eq!(c.linked_features(cc).unwrap(), vec![b, a]);
    // The list accessors: item past the end is null with no error.
    clear_last_error();
    let list = FeatureList::new(&of_a);
    assert_eq!(list.count(), 2);
    assert_eq!(list.item(0), Some(b));
    assert_eq!(list.item(2), None);
    assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
    let order: Vec<FeatureId> = list.iter().copied().collect();
    assert_eq!(order, of_a);
    // A feature with no group gets an empty list.
    let lone = c.add_feature(FeatureClass::Extrude);
    assert_eq!(c.linked_features(lone).unwrap(), Vec::<FeatureId>::new());
    // A deleted member drops out of the others' lists.
    c.delete_me(b).unwrap();
    assert_eq!(c.linked_features(a).unwrap(), vec![cc]);
    // A direct design has no linked features (null).
    let mut direct = Component::new_direct();
    let d = direct.add_feature(FeatureClass::Extrude);
    assert_eq!(direct.linked_features(d), None);
}

/// The role→units mapping: lengths in cm, angles in rad, counts, weights and positions unitless.
#[test]
fn role_units_mapping() {
    assert_eq!(role_units("AlongDistance"), "cm");
    assert_eq!(role_units("TaperAngle"), "rad");
    assert_eq!(role_units("countU"), "");
    assert_eq!(role_units("Rotate Angle"), "rad");
    assert_eq!(role_units("Distance"), "cm");
    assert_eq!(role_units("Height"), "cm");
    assert_eq!(role_units("Pitch"), "cm");
    assert_eq!(role_units("MidParams"), "");
    assert_eq!(role_units("Revolutions"), "");
}

/// An extent owner of a chosen class with named role parameters.
struct TestOwner {
    class: FeatureClass,
    fid: FeatureId,
    params: Vec<(&'static str, ParamId)>,
}

impl ExtentOwner for TestOwner {
    fn feature_class(&self) -> FeatureClass {
        self.class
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

/// A standalone distance definition reads null for any value; attached, the side decides
/// which extrude distance it reads, a hole reads its depth and any other owner is code 2.
#[test]
fn distance_extent_standalone_getter() {
    for value in [5.0, -2.0, 0.0] {
        let def = ExtentDefinition::create_distance(Some(ValueInput::Real(value))).unwrap();
        clear_last_error();
        assert_eq!(def.distance(None).unwrap(), BaseMember::Null);
        assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
    }
    let mut c = Component::new();
    let mut reg = ParameterRegistry::new(c.id());
    let along = reg.allocate("AlongDistance", "1");
    let against = reg.allocate("AgainstDistance", "2");
    let depth = reg.allocate("HoleDepth", "3");
    let f = c.add_feature(FeatureClass::Extrude);
    let distance = || ExtentDefinition::create_distance(Some(ValueInput::Real(1.0))).unwrap();
    let one = c.add_extent(distance());
    let two = c.add_extent(distance());
    c.bind_extent(one, f, ExtentRole::SideOne).unwrap();
    c.bind_extent(two, f, ExtentRole::SideTwo).unwrap();
    let extrude = TestOwner {
        class: FeatureClass::Extrude,
        fid: f,
        params: vec![("AlongDistance", along), ("AgainstDistance", against)],
    };
    assert_eq!(
        c.extent(one).unwrap().distance(Some(&extrude)).unwrap(),
        BaseMember::Attached(along)
    );
    assert_eq!(
        c.extent(two).unwrap().distance(Some(&extrude)).unwrap(),
        BaseMember::Attached(against)
    );
    let hole = TestOwner {
        class: FeatureClass::Hole,
        fid: f,
        params: vec![("HoleDepth", depth)],
    };
    assert_eq!(
        c.extent(one).unwrap().distance(Some(&hole)).unwrap(),
        BaseMember::Attached(depth)
    );
    let draft = TestOwner {
        class: FeatureClass::Draft,
        fid: f,
        params: vec![("AlongDistance", along)],
    };
    assert_eq!(
        c.extent(one)
            .unwrap()
            .distance(Some(&draft))
            .unwrap_err()
            .code(),
        FeatureErrorCode::InternalValidationError
    );
}

/// The suppressed getter reads false with no error on a direct design and on a deleted
/// feature.
#[test]
fn is_suppressed_on_direct_design() {
    let mut c = Component::new_direct();
    let f = c.add_feature(FeatureClass::Extrude);
    clear_last_error();
    assert!(!c.is_suppressed(f));
    assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
    let mut p = Component::new();
    let g = p.add_feature(FeatureClass::Extrude);
    p.set_suppressed(g, true).unwrap();
    assert!(p.is_suppressed(g));
    p.delete_me(g).unwrap();
    assert!(!p.is_suppressed(g));
    assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
}

/// Deleting an already-deleted feature fails with code 3.
#[test]
fn delete_me_already_deleted() {
    let mut c = Component::new();
    let f = c.add_feature(FeatureClass::Extrude);
    assert!(c.delete_me(f).unwrap());
    let err = c.delete_me(f).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    clear_last_error();
    record_feature_error(&err);
    assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
}

/// Attached to an owner that is not an extrude, the through-all direction reads false and
/// the setter does nothing and returns false, with no error.
#[test]
fn through_all_attached_non_extrude() {
    let mut c = Component::new();
    let f = c.add_feature(FeatureClass::Hole);
    let e = c.add_extent(ExtentDefinition::create_through_all());
    c.set_extent_parent(e, f).unwrap();
    let mut owner = TestOwner {
        class: FeatureClass::Hole,
        fid: f,
        params: Vec::new(),
    };
    clear_last_error();
    assert!(
        !c.extent(e)
            .unwrap()
            .through_all_is_positive(Some(&owner))
            .unwrap()
    );
    let set = c
        .extent_mut(e)
        .unwrap()
        .set_through_all_is_positive(Some(&mut owner), false)
        .unwrap();
    assert!(!set);
    assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
    let _ = ExtentEntity::Profile;
}

/// The suppressed setter is not roll-back gated; direct and deleted features return false
/// with no error; unsuppressing a feature that is not suppressed is code 3.
#[test]
fn is_suppressed_setter_gating() {
    let mut c = Component::new();
    let f = c.add_feature(FeatureClass::Extrude);
    let g = c.add_feature(FeatureClass::Extrude);
    c.roll_to(f).unwrap(); // the feature is rolled back now
    let before = c.rollback_state(g);
    assert!(c.set_suppressed(f, true).unwrap());
    // The marker stays where it was: the later feature is still past it.
    assert_eq!(c.rollback_state(g), before);
    // Re-suppressing succeeds.
    assert!(c.set_suppressed(f, true).unwrap());
    // Unsuppressing a feature that is not suppressed has no target.
    assert_eq!(
        c.set_suppressed(g, false).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    // Direct design: false, no error, the getter still reads false.
    let mut d = Component::new_direct();
    let h = d.add_feature(FeatureClass::Extrude);
    clear_last_error();
    assert!(!d.set_suppressed(h, true).unwrap());
    assert!(!d.is_suppressed(h));
    assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
    // Deleted feature: false.
    c.delete_me(g).unwrap();
    assert!(!c.set_suppressed(g, true).unwrap());
}

/// Default names are the class base name followed directly by a number counted per base
/// name.
#[test]
fn default_name_display_values() {
    let mut c = Component::new();
    let a = c.add_feature(FeatureClass::Extrude);
    assert_eq!(c.name(a).unwrap(), "Extrude1");
    let b = c.add_feature(FeatureClass::Extrude);
    assert_eq!(c.name(b).unwrap(), "Extrude2");
    let h = c.add_feature(FeatureClass::Hole);
    assert_eq!(c.name(h).unwrap(), "Hole1");
    let x = c.add_feature(FeatureClass::Box);
    assert_eq!(c.name(x).unwrap(), "BoxPrimitive1");
    for (class, base) in [
        (FeatureClass::Hole, "Hole"),
        (FeatureClass::Fillet, "Fillet"),
        (FeatureClass::BaseFeature, "Base Feature"),
        (FeatureClass::CircularPattern, "C-Pattern"),
        (FeatureClass::RectangularPattern, "R-Pattern"),
        (FeatureClass::PathPattern, "PathPattern"),
        (FeatureClass::BoundaryFill, "BoundaryFill"),
        (FeatureClass::Extend, "SurfaceExtend"),
        (FeatureClass::CopyPasteBodies, "CopyPasteBodies"),
        (FeatureClass::CutPasteBodies, "CutPasteBodies"),
        (FeatureClass::DeleteFace, "DeleteFace"),
        (FeatureClass::SurfaceDeleteFace, "SurfaceDeleteFace"),
        (FeatureClass::SplitFace, "SplitFace"),
        (FeatureClass::OffsetFaces, "OffsetFaces"),
        (FeatureClass::ReplaceFace, "ReplaceFace"),
        (FeatureClass::Box, "BoxPrimitive"),
        (FeatureClass::Cylinder, "CylinderPrimitive"),
        (FeatureClass::Coil, "CoilPrimitive"),
    ] {
        assert_eq!(class.default_name(), base);
    }
}

/// Past the 8,192-counter exhaustion the suffix is a random version-4 UUID.
#[test]
fn unique_name_uuid_fallback_shape() {
    let mut taken = std::collections::HashSet::new();
    taken.insert("Extrude1".to_owned());
    for i in 1..=8_192u32 {
        taken.insert(format!("Extrude1 ({i})"));
    }
    let name = unique_name("Extrude1", &taken);
    let inner = name
        .strip_prefix("Extrude1 (")
        .and_then(|rest| rest.strip_suffix(')'))
        .unwrap();
    assert_eq!(inner.len(), 36);
    for (i, ch) in inner.chars().enumerate() {
        match i {
            8 | 13 | 18 | 23 => assert_eq!(ch, '-'),
            14 => assert_eq!(ch, '4'),
            _ => assert!(ch.is_ascii_hexdigit() && !ch.is_ascii_uppercase()),
        }
    }
    assert_ne!(unique_name("Extrude1", &taken), name);
}

/// A fresh feature's parameters carry the input values: an expression exactly as typed, a
/// real written in the document's display units with the display precision.
#[test]
fn initial_param_expression_placeholder() {
    let mut c = Component::new();
    c.set_document_units(cw_units::UnitSystem::MillimeterGram);
    let profile = c.add_profile(circle_geometry());
    let mut input = ExtrudeFeatures::new(&c)
        .create_input(Some(profile), FeatureOperations::NewBodyFeatureOperation)
        .unwrap();
    input
        .set_one_side_extent(
            Some(ExtentDefinition::create_distance(Some(ValueInput::Real(-2.0))).unwrap()),
            ExtentDirection::Positive,
            Some(ValueInput::Real(0.0)),
        )
        .unwrap();
    let f = ExtrudeFeatures::add(&mut c, &input).unwrap();
    let ctx = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    let params = c.feature(f).unwrap().parameters().to_vec();
    let distance: &ModelParameter = c.param(params[0]).unwrap();
    assert_eq!(distance.expression(), "-20.00 mm");
    assert!((distance.value(&ctx).unwrap() + 2.0).abs() < 1e-12);
    assert_eq!(c.param(params[1]).unwrap().expression(), "0.0 deg");
    // 2.54 cm reads 25.40 mm.
    assert_eq!(
        c.value_expression("AlongDistance", &ValueInput::Real(2.54)),
        "25.40 mm"
    );
    // A typed expression is kept verbatim.
    let profile = c.add_profile(circle_geometry());
    let mut typed = ExtrudeFeatures::new(&c)
        .create_input(Some(profile), FeatureOperations::NewBodyFeatureOperation)
        .unwrap();
    typed
        .set_one_side_extent(
            Some(
                ExtentDefinition::create_distance(Some(ValueInput::Expression("30 mm".to_owned())))
                    .unwrap(),
            ),
            ExtentDirection::Positive,
            Some(ValueInput::Real(0.0)),
        )
        .unwrap();
    let g = ExtrudeFeatures::add(&mut c, &typed).unwrap();
    let first = c.feature(g).unwrap().parameters()[0];
    assert_eq!(c.param(first).unwrap().expression(), "30 mm");
}

/// The to-entity side flag means "side two": the side-one definition reads `Side1Offset`,
/// the definition bound to side two reads `Side2Offset`, a non-extrude owner reads null.
#[test]
fn to_entity_side_flag_mapping() {
    let mut c = Component::new();
    let mut reg = ParameterRegistry::new(c.id());
    let side1 = reg.allocate("Side1Offset", "1");
    let side2 = reg.allocate("Side2Offset", "2");
    let f = c.add_feature(FeatureClass::Extrude);
    let to_face =
        || ExtentDefinition::create_to_entity(Some(ExtentEntity::BRepFace), true, None).unwrap();
    let one = c.add_extent(to_face());
    let two = c.add_extent(to_face());
    assert!(!c.extent(one).unwrap().is_side_two());
    c.bind_extent(one, f, ExtentRole::SideOne).unwrap();
    c.bind_extent(two, f, ExtentRole::SideTwo).unwrap();
    assert!(c.extent(two).unwrap().is_side_two());
    let owner = TestOwner {
        class: FeatureClass::Extrude,
        fid: f,
        params: vec![("Side1Offset", side1), ("Side2Offset", side2)],
    };
    assert_eq!(
        c.extent(one)
            .unwrap()
            .to_entity_offset(Some(&owner))
            .unwrap(),
        BaseMember::Attached(side1)
    );
    assert_eq!(
        c.extent(two)
            .unwrap()
            .to_entity_offset(Some(&owner))
            .unwrap(),
        BaseMember::Attached(side2)
    );
    let hole = TestOwner {
        class: FeatureClass::Hole,
        fid: f,
        params: Vec::new(),
    };
    assert_eq!(
        c.extent(one)
            .unwrap()
            .to_entity_offset(Some(&hole))
            .unwrap(),
        BaseMember::Null
    );
}

/// A rename request never fails in execution: a taken name becomes the unique name (the
/// undo label keeps the requested text); deleted and direct features return false with no
/// error before any other check; an empty name on a live parametric feature is code 3.
#[test]
fn rename_execution_always_succeeds() {
    let mut c = Component::new();
    let f = c.add_feature(FeatureClass::Extrude);
    assert!(c.rename(f, "Whatever").unwrap());
    assert_eq!(c.name(f).unwrap(), "Whatever");
    assert_eq!(c.undo_log().len(), 1);
    assert_eq!(c.undo_log()[0], "Rename \"Extrude1\" to \"Whatever\"");
    let g = c.add_feature(FeatureClass::Hole);
    assert!(c.rename(g, "Whatever").unwrap());
    assert_eq!(c.name(g).unwrap(), "Whatever (1)");
    assert_eq!(c.undo_log()[1], "Rename \"Hole1\" to \"Whatever\"");
    c.delete_me(f).unwrap();
    clear_last_error();
    assert!(!c.rename(f, "Late").unwrap());
    assert!(!c.rename(f, "").unwrap());
    assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
    let err = c.rename(g, "").unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let mut d = Component::new_direct();
    let h = d.add_feature(FeatureClass::Extrude);
    assert!(!d.rename(h, "").unwrap());
    assert!(!d.rename(h, "Nope").unwrap());
    assert_eq!(d.name(h).unwrap(), "Extrude1");
    assert!(d.undo_log().is_empty());
}

// ---------------------------------------------------------------------------
// Extrude family
// ---------------------------------------------------------------------------

use cw_features::extrude::{
    ExtrudeFeatures, FeatureOperations, ProfileGeometry, ProfileShape, ThinExtrudeWallLocation,
};
use cw_math::{Point3, Vector3};

/// A unit circle profile at the origin.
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

/// A 4 × 4 box from z = `z0` to `z1`, centred on the z axis.
fn z_box(z0: f64, z1: f64) -> cw_brep::BRepBody {
    let obb = cw_brep::OrientedBoundingBox3D::create(
        Point3::new(0.0, 0.0, (z0 + z1) / 2.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        4.0,
        4.0,
        z1 - z0,
    )
    .unwrap();
    cw_brep::TemporaryBRepManager::get()
        .create_box(&obb)
        .unwrap()
}

/// A two-sided input of two distance sides with no taper.
fn two_sided_input(
    comp: &Component,
    profile: cw_features::extrude::ProfileId,
    one: ExtentDefinition,
    two: ExtentDefinition,
) -> cw_features::extrude::ExtrudeFeatureInput {
    let mut input = ExtrudeFeatures::new(comp)
        .create_input(Some(profile), FeatureOperations::NewBodyFeatureOperation)
        .unwrap();
    input
        .set_two_sides_extent(
            Some(one),
            Some(two),
            Some(ValueInput::Real(0.0)),
            Some(ValueInput::Real(0.0)),
        )
        .unwrap();
    input
}

fn distance(d: f64) -> ExtentDefinition {
    ExtentDefinition::create_distance(Some(ValueInput::Real(d))).unwrap()
}

/// A through-all side fails `add` with code 3 only when neither side passes; a side
/// passes when it is not through-all or when the search finds a body.
#[test]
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
    assert!(err.message().contains("no body was found"));

    // A distance side one with a through-all side two passes.
    let input = two_sided_input(
        &comp,
        profile,
        distance(2.0),
        ExtentDefinition::create_through_all(),
    );
    assert!(ExtrudeFeatures::add(&mut comp, &input).is_ok());

    // Both sides through-all: both fail.
    let input = two_sided_input(
        &comp,
        profile,
        ExtentDefinition::create_through_all(),
        ExtentDefinition::create_through_all(),
    );
    let err = ExtrudeFeatures::add(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// With bodies registered, the farther of two bodies is the through-all termination.
#[test]
fn through_all_reaches_the_farthest_body() {
    let mut comp = Component::new();
    comp.register_body_geometry(cw_topology::BodyId::new(1), z_box(0.0, 2.0));
    comp.register_body_geometry(cw_topology::BodyId::new(2), z_box(3.0, 5.0));
    let profile = comp.add_profile(circle_geometry());
    let mut input = distance_input(&comp, profile);
    input
        .set_one_side_extent(
            Some(ExtentDefinition::create_through_all()),
            ExtentDirection::Positive,
            Some(ValueInput::Real(0.0)),
        )
        .unwrap();
    let id = ExtrudeFeatures::add(&mut comp, &input).unwrap();
    let computed = comp.compute_extrude(id).unwrap();
    assert!((computed.volume - 5.0 * std::f64::consts::PI).abs() < 1e-9);

    // Searching the other way finds nothing.
    let mut input = distance_input(&comp, profile);
    input
        .set_one_side_extent(
            Some(ExtentDefinition::create_through_all()),
            ExtentDirection::Negative,
            Some(ValueInput::Real(0.0)),
        )
        .unwrap();
    assert_eq!(
        ExtrudeFeatures::add(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
}

/// The wall location places the wall: Side1 inward, Side2 outward, Center astride the
/// profile; `sideFaces` holds both walls.
#[test]
fn thin_wall_location_changes_geometry() {
    use std::f64::consts::PI;
    let build = |geometry: ProfileGeometry, location: ThinExtrudeWallLocation| {
        let mut comp = Component::new();
        let profile = comp.add_profile(geometry);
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
        comp.compute_extrude(id).unwrap()
    };
    for (location, volume, radii) in [
        (ThinExtrudeWallLocation::Side1, 1.08 * PI, [1.0, 0.8]),
        (ThinExtrudeWallLocation::Side2, 1.32 * PI, [1.2, 1.0]),
        (ThinExtrudeWallLocation::Center, 1.2 * PI, [1.1, 0.9]),
    ] {
        let c = build(circle_geometry(), location);
        assert!((c.volume - volume).abs() < 1e-9, "{location:?}");
        assert!((c.radii[0] - radii[0]).abs() < 1e-12 && (c.radii[1] - radii[1]).abs() < 1e-12);
        assert_eq!(c.side_faces.len(), 2);
    }
    for (location, volume) in [
        (ThinExtrudeWallLocation::Side1, 9.12),
        (ThinExtrudeWallLocation::Side2, 10.08),
        (ThinExtrudeWallLocation::Center, 9.6),
    ] {
        let c = build(square_geometry(2.0), location);
        assert!((c.volume - volume).abs() < 1e-9, "{location:?}");
        assert_eq!(c.side_faces.len(), 8);
    }
}

/// Two-sided extents are computed: sides in opposite directions join, sides in the same
/// direction subtract the shorter from the longer, and a to-entity side ends on its
/// target.
#[test]
fn two_sided_extents_are_computed() {
    use std::f64::consts::PI;
    let mut comp = Component::new();
    let profile = comp.add_profile(circle_geometry());
    let input = two_sided_input(&comp, profile, distance(2.0), distance(1.0));
    let id = ExtrudeFeatures::add(&mut comp, &input).unwrap();
    assert!((comp.compute_extrude(id).unwrap().volume - 3.0 * PI).abs() < 1e-9);
    let input = two_sided_input(&comp, profile, distance(2.0), distance(-1.0));
    let id = ExtrudeFeatures::add(&mut comp, &input).unwrap();
    assert!((comp.compute_extrude(id).unwrap().volume - PI).abs() < 1e-9);

    // One side failing leaves the other with a warning.
    let input = two_sided_input(
        &comp,
        profile,
        distance(2.0),
        ExtentDefinition::create_through_all(),
    );
    let id = ExtrudeFeatures::add(&mut comp, &input).unwrap();
    assert!((comp.compute_extrude(id).unwrap().volume - 2.0 * PI).abs() < 1e-9);
    assert_eq!(
        comp.feature(id).unwrap().health_state(),
        cw_features::FeatureHealthState::WarningFeatureHealthState
    );

    // Radius 0.5 to a parallel plane 2 cm away.
    let mut comp = Component::new();
    let plane = cw_features::extent::PlaneId::new(1);
    comp.register_plane_geometry(
        plane,
        cw_geom::Plane::create(Point3::new(0.0, 0.0, 2.0), Vector3::new(0.0, 0.0, 1.0)).unwrap(),
    );
    let profile = comp.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Circle {
            center: Point3::ORIGIN,
            radius: 0.5,
        },
    });
    let mut target = ExtentDefinition::create_to_entity(
        Some(cw_features::extent::ExtentEntity::ConstructionPlane),
        false,
        None,
    )
    .unwrap();
    target
        .set_to_entity_identity(Some(cw_features::extent::GeometryIdentity::Plane(plane)))
        .unwrap();
    let mut input = distance_input(&comp, profile);
    input
        .set_one_side_extent(
            Some(target),
            ExtentDirection::Positive,
            Some(ValueInput::Real(0.0)),
        )
        .unwrap();
    let id = ExtrudeFeatures::add(&mut comp, &input).unwrap();
    let c = comp.compute_extrude(id).unwrap();
    assert!((c.volume - 0.5 * PI).abs() < 1e-9);
    assert_eq!(c.side_faces.len(), 1);
    let area = c
        .face_areas
        .iter()
        .find(|(f, _)| *f == c.side_faces[0])
        .unwrap()
        .1;
    assert!((area - 2.0 * PI).abs() < 1e-9);
}

/// A kernel failure reports the key, a spaced hyphen and a two-line explanation.
#[test]
fn asm_health_message_is_the_bare_key() {
    let add_with_thickness = |thickness: f64| {
        let mut comp = Component::new();
        let profile = comp.add_profile(square_geometry(2.0));
        let mut input = distance_input(&comp, profile);
        input
            .set_thin_extrude(
                ThinExtrudeWallLocation::Side1,
                Some(ValueInput::Real(thickness)),
                ThinExtrudeWallLocation::Side1,
                None,
            )
            .unwrap();
        ExtrudeFeatures::add(&mut comp, &input).unwrap_err()
    };
    for (thickness, key) in [
        (0.0, "ASM_API_FAILED - "),
        (-0.2, "ASM_API_FAILED - "),
        (3.0, "ASM_LOP_OFF_BAD_OFFSET - "),
    ] {
        let err = add_with_thickness(thickness);
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let message = err.message();
        assert!(message.starts_with(key), "{message}");
        assert_eq!(message.matches('\n').count(), 1);
        assert!(message.contains("\n    "));
    }
}

/// A coil allocates its roles per coil type; the box allocates its five roles.
#[test]
fn coil_class_has_no_initial_parameter_roles() {
    use cw_features::primitives::{CoilFeatureTypes, add_coil};
    let roles = |comp: &Component, id: FeatureId| -> Vec<(String, &'static str)> {
        comp.feature(id)
            .unwrap()
            .parameters()
            .iter()
            .map(|p| {
                let p = comp.param(*p).unwrap();
                (p.name().to_owned(), p.role())
            })
            .collect()
    };
    let mut comp = Component::new();
    let coil = add_coil(
        &mut comp,
        CoilFeatureTypes::RevolutionsAndHeightCoilFeatureType,
    );
    assert_eq!(
        roles(&comp, coil),
        [
            ("d1".to_owned(), "Diameter"),
            ("d2".to_owned(), "SectionSize"),
            ("d3".to_owned(), "TaperAngle"),
            ("d4".to_owned(), "Revolutions"),
            ("d5".to_owned(), "Height"),
        ]
    );
    let spiral = add_coil(&mut comp, CoilFeatureTypes::SpiralCoilFeatureType);
    let spiral_roles: Vec<&str> = roles(&comp, spiral).into_iter().map(|r| r.1).collect();
    assert_eq!(
        spiral_roles,
        ["Diameter", "SectionSize", "Revolutions", "Pitch"]
    );
    let pitch = add_coil(&mut comp, CoilFeatureTypes::HeightAndPitchCoilFeatureType);
    let pitch_roles: Vec<&str> = roles(&comp, pitch).into_iter().map(|r| r.1).collect();
    assert_eq!(
        pitch_roles,
        ["Diameter", "SectionSize", "TaperAngle", "Height", "Pitch"]
    );
    let b = comp.add_feature(FeatureClass::Box);
    let box_roles: Vec<&str> = roles(&comp, b).into_iter().map(|r| r.1).collect();
    assert_eq!(
        box_roles,
        [
            "DistanceX",
            "DistanceY",
            "DistanceZ",
            "OffsetDistanceX",
            "OffsetDistanceY"
        ]
    );
}

/// The target base feature must be a live base feature in edit mode.
#[test]
fn target_base_feature_edit_state_unmodelled() {
    use cw_features::base_feature::{BaseFeature, BaseFeatureFeatures};
    let mut comp = Component::new();
    let base = BaseFeatureFeatures::add(&mut comp).unwrap();
    let profile = comp.add_profile(circle_geometry());
    let with_target = |comp: &Component, target: FeatureId| {
        let mut input = distance_input(comp, profile);
        input.target_base_feature = Some(target);
        input
    };
    let input = with_target(&comp, base);
    assert_eq!(
        ExtrudeFeatures::add(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    BaseFeature::start_edit(&mut comp, base);
    let input = with_target(&comp, base);
    assert!(ExtrudeFeatures::add(&mut comp, &input).is_ok());
    BaseFeature::finish_edit(&mut comp, base);
    let input = with_target(&comp, base);
    assert_eq!(
        ExtrudeFeatures::add(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    let box_feature = comp.add_feature(FeatureClass::Box);
    let input = with_target(&comp, box_feature);
    assert_eq!(
        ExtrudeFeatures::add(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    let gone = BaseFeatureFeatures::add(&mut comp).unwrap();
    BaseFeature::start_edit(&mut comp, gone);
    let input = with_target(&comp, gone);
    comp.delete_me(gone).unwrap();
    assert_eq!(
        ExtrudeFeatures::add(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::InternalValidationError
    );
}

/// The thin-wall boundary: a polygon is refused once twice the inward depth reaches the
/// width between two parallel walls; a circle is refused once the inner radius vanishes,
/// with the face-removal key. Side2 walls go outward and never fail this way.
#[test]
fn thin_thickness_boundary_at_inradius() {
    let add = |geometry: ProfileGeometry, location: ThinExtrudeWallLocation, t: f64| {
        let mut comp = Component::new();
        let profile = comp.add_profile(geometry);
        let mut input = distance_input(&comp, profile);
        input
            .set_thin_extrude(
                location,
                Some(ValueInput::Real(t)),
                ThinExtrudeWallLocation::Side1,
                None,
            )
            .unwrap();
        ExtrudeFeatures::add(&mut comp, &input).map(|id| (comp, id))
    };
    let refused = |result: Result<(Component, FeatureId), FeatureError>, key: &str| {
        let err = result.err().unwrap();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(err.message().starts_with(key), "{}", err.message());
    };
    use ThinExtrudeWallLocation::{Center, Side1, Side2};
    refused(
        add(square_geometry(2.0), Side1, 2.0),
        "ASM_LOP_OFF_BAD_OFFSET - ",
    );
    refused(
        add(square_geometry(2.0), Side1, 3.0),
        "ASM_LOP_OFF_BAD_OFFSET - ",
    );
    refused(
        add(square_geometry(2.0), Center, 4.0),
        "ASM_LOP_OFF_BAD_OFFSET - ",
    );
    let (mut comp, id) = add(square_geometry(2.0), Side1, 1.9).unwrap();
    assert!((comp.compute_extrude(id).unwrap().volume - 47.88).abs() < 1e-9);
    refused(add(circle_geometry(), Side1, 1.0), "ASM_REM_NO_SOLUTION - ");
    refused(
        add(circle_geometry(), Center, 2.0),
        "ASM_REM_NO_SOLUTION - ",
    );
    assert!(add(circle_geometry(), Side1, 0.999).is_ok());
    assert!(add(circle_geometry(), Side2, 2.0).is_ok());
}

/// `sideFaces` is always a collection: every face that is not a cap — one cylinder for
/// a circle, one cone when tapered, both cylinders of a thin wall, the four walls of a
/// square prism. Before the faces are built it is code 2.
#[test]
fn side_faces_of_circular_profiles() {
    use std::f64::consts::PI;
    let side = |input: &cw_features::extrude::ExtrudeFeatureInput, comp: &mut Component| {
        let id = ExtrudeFeatures::add(comp, input).unwrap();
        let c = comp.compute_extrude(id).unwrap();
        let extrudes = ExtrudeFeatures::new(comp);
        let view = extrudes.item(extrudes.count() - 1).unwrap();
        assert_eq!(view.side_faces().unwrap(), c.side_faces.as_slice());
        c.side_faces
            .iter()
            .map(|f| c.face_areas.iter().find(|(g, _)| g == f).unwrap().1)
            .collect::<Vec<f64>>()
    };
    let mut comp = Component::new();
    let profile = comp.add_profile(circle_geometry());
    let input = distance_input(&comp, profile);
    let id = ExtrudeFeatures::add(&mut comp, &input).unwrap();
    assert_eq!(
        ExtrudeFeatures::new(&comp)
            .item(0)
            .unwrap()
            .side_faces()
            .unwrap_err()
            .code(),
        FeatureErrorCode::InternalValidationError
    );
    comp.compute_extrude(id).unwrap();
    let areas = ExtrudeFeatures::new(&comp)
        .item(0)
        .unwrap()
        .side_faces()
        .unwrap()
        .len();
    assert_eq!(areas, 1);
    let plain = side(&input, &mut comp);
    assert!(plain.len() == 1 && (plain[0] - 6.0 * PI).abs() < 1e-9);

    // Tapered inward 0.2 rad over 1 cm: one cone.
    let mut tapered = distance_input(&comp, profile);
    tapered
        .set_one_side_extent(
            Some(ExtentDefinition::create_distance(Some(ValueInput::Real(1.0))).unwrap()),
            ExtentDirection::Positive,
            Some(ValueInput::Real(-0.2)),
        )
        .unwrap();
    let cone = side(&tapered, &mut comp);
    let expected = PI * (2.0 - 0.2_f64.tan()) / 0.2_f64.cos();
    assert!(cone.len() == 1 && (cone[0] - expected).abs() < 1e-9);

    // Thin Side1, t = 0.2: both cylinders.
    let mut thin = distance_input(&comp, profile);
    thin.set_thin_extrude(
        ThinExtrudeWallLocation::Side1,
        Some(ValueInput::Real(0.2)),
        ThinExtrudeWallLocation::Side1,
        None,
    )
    .unwrap();
    let mut walls = side(&thin, &mut comp);
    walls.sort_by(f64::total_cmp);
    assert!(
        walls.len() == 2
            && (walls[0] - 4.8 * PI).abs() < 1e-9
            && (walls[1] - 6.0 * PI).abs() < 1e-9
    );

    // The square prism's four walls.
    let mut comp = Component::new();
    let square = comp.add_profile(square_geometry(2.0));
    let input = distance_input(&comp, square);
    assert_eq!(side(&input, &mut comp).len(), 4);
}

/// The hole-owned clearance redefine runs the gate, validates, then executes one edit
/// labelled as making a clearance hole; failures leave the undo log untouched.
#[test]
fn hole_redefine_undo_label() {
    let redefine = |comp: &mut Component, hole: FeatureId, standard: Option<&str>, size| {
        redefine_hole_clearance_info(
            comp,
            hole,
            standard,
            Some("Flat Head Machine Screw (82)"),
            size,
            ClearanceHoleFits::Normal,
        )
    };
    let mut comp = Component::new();
    let hole = comp.add_feature(FeatureClass::Hole);
    comp.set_hole_state(hole, HoleState::new());
    comp.add_feature(FeatureClass::Extrude);
    // Not rolled back: code 3, nothing logged.
    assert_eq!(
        redefine(
            &mut comp,
            hole,
            Some("ANSI Unified Screw Threads"),
            Some("#4")
        )
        .unwrap_err()
        .code(),
        FeatureErrorCode::BadApiCallError
    );
    assert!(comp.undo_log().is_empty());
    comp.roll_to(hole).unwrap();
    assert_eq!(
        redefine(
            &mut comp,
            hole,
            Some("ANSI Unified Screw Threads"),
            Some("#999")
        )
        .unwrap_err()
        .code(),
        FeatureErrorCode::BadApiCallError
    );
    assert_eq!(
        redefine(&mut comp, hole, None, Some("#4"))
            .unwrap_err()
            .code(),
        FeatureErrorCode::BadApiCallError
    );
    assert!(comp.undo_log().is_empty());
    assert!(
        redefine(
            &mut comp,
            hole,
            Some("ANSI Unified Screw Threads"),
            Some("#4")
        )
        .unwrap()
    );
    assert_eq!(comp.undo_log(), ["Make clearance hole"]);
}

/// A component with a 4 × 4 × 2 box under the sketch plane z = 2 (sketch 0, normal
/// +Z).
fn hole_box_component() -> Component {
    let mut comp = Component::new();
    comp.register_body_geometry(cw_topology::BodyId::new(1), z_box(0.0, 2.0));
    comp.register_sketch_normal(SketchRef::new(0), Vector3::new(0.0, 0.0, 1.0));
    comp
}

fn hole_roles(comp: &Component, id: cw_features::feature::FeatureId) -> Vec<&'static str> {
    comp.feature(id)
        .unwrap()
        .parameters()
        .iter()
        .map(|pid| comp.param(*pid).unwrap().role())
        .collect()
}

/// The face-target extent keeps the face itself, resets `isDefaultDirection`, seeds a
/// 1.0 cm depth and creates no `HoleDepth`; the cut depth runs to the target face.
#[test]
fn hole_face_target_extent() {
    let mut comp = hole_box_component();
    let mut input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
    input
        .set_position(HolePositionDefinition::SketchPoint {
            sketch_point: SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
        })
        .unwrap();
    input.set_is_default_direction(false).unwrap();
    assert_eq!(
        input
            .set_one_side_to_extent(None, true, None)
            .unwrap_err()
            .code(),
        FeatureErrorCode::BadApiCallError
    );
    // The bottom face of the box.
    let body = comp.body_geometry(cw_topology::BodyId::new(1)).unwrap();
    let bottom = body
        .faces()
        .into_iter()
        .find(|f| match &body.face(*f).unwrap().surface {
            cw_geom::Surface::Plane(p) => p.unit_normal().z < -0.5,
            _ => false,
        })
        .unwrap();
    input
        .set_one_side_to_extent(
            Some(cw_features::extent::GeometryIdentity::Face(bottom)),
            true,
            None,
        )
        .unwrap();
    assert!(input.is_default_direction());
    assert_eq!(input.depth(), Some(&ValueInput::Real(1.0)));
    let id = HoleFeatures::add(&mut comp, &input).unwrap();
    assert_eq!(hole_roles(&comp, id), vec!["HoleDiameter", "TipAngle"]);
    let view = HoleFeatures::new(&comp).item(0).unwrap();
    let def = view.extent_definition().expect("extent definition");
    assert_eq!(
        def.one_side_to(),
        Some((Some(ExtentEntity::BRepFace), true))
    );
    assert_eq!(
        def.one_side_to_target(),
        Some((
            Some(cw_features::extent::GeometryIdentity::Face(bottom)),
            None
        ))
    );
    // The bore runs 2 cm down to the bottom face, plus the 118° tip.
    let r: f64 = 0.5;
    let tip = r / (118.0_f64.to_radians() / 2.0).tan();
    let expected = std::f64::consts::PI * r * r * (2.0 + tip / 3.0);
    assert!((comp.compute_hole(id).unwrap().volume - expected).abs() < 1e-9);
}

/// A through-all hole searches along its direction from all its origins: drilling
/// into the box succeeds for any number of points, drilling out of it is code 2.
#[test]
fn through_all_holes_need_a_body_along_them() {
    let three = || HolePositionDefinition::SketchPoints {
        points: vec![
            SketchPoint::new(Point3::new(-1.0, 0.0, 2.0), SketchRef::new(0)),
            SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
            SketchPoint::new(Point3::new(1.0, 0.0, 2.0), SketchRef::new(0)),
        ],
    };
    let one = || HolePositionDefinition::SketchPoint {
        sketch_point: SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
    };
    for (position, direction, ok) in [
        (three(), cw_features::ExtentDirection::Positive, true),
        (one(), cw_features::ExtentDirection::Negative, false),
        (three(), cw_features::ExtentDirection::Negative, false),
    ] {
        let mut comp = hole_box_component();
        let mut input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
        input.set_position(position).unwrap();
        input.set_all_extent(direction).unwrap();
        assert_eq!(
            input.is_default_direction(),
            direction == cw_features::ExtentDirection::Positive
        );
        assert_eq!(input.depth(), Some(&ValueInput::Real(1.0)));
        match HoleFeatures::add(&mut comp, &input) {
            Ok(id) => {
                assert!(ok);
                assert_eq!(hole_roles(&comp, id), vec!["HoleDiameter", "TipAngle"]);
                assert!(matches!(
                    HoleFeatures::new(&comp)
                        .item(0)
                        .unwrap()
                        .extent_definition()
                        .unwrap()
                        .kind(),
                    cw_features::ExtentKindData::All { .. }
                ));
            }
            Err(err) => {
                assert!(!ok);
                assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
            }
        }
    }
}

/// The counterbore and countersink factories store all three values; `add` creates
/// the head parameters after the base roles.
#[test]
fn counterbore_countersink_factories_seed_the_head() {
    let at = |input: &mut HoleFeatureInput| {
        input
            .set_position(HolePositionDefinition::SketchPoint {
                sketch_point: SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
            })
            .unwrap();
        input.set_distance_extent(ValueInput::Real(1.5)).unwrap();
    };
    let mut comp = hole_box_component();
    let mut input = HoleFeatureInput::create_counterbore_input(
        Some(ValueInput::Real(1.0)),
        Some(ValueInput::Real(2.0)),
        Some(ValueInput::Real(0.5)),
        true,
    )
    .unwrap();
    assert_eq!(input.hole_type(), HoleTypes::CounterboreHoleType);
    at(&mut input);
    let id = HoleFeatures::add(&mut comp, &input).unwrap();
    assert_eq!(
        hole_roles(&comp, id),
        vec![
            "HoleDepth",
            "HoleDiameter",
            "TipAngle",
            "CBDepth",
            "CBDiameter"
        ]
    );
    let state = comp.hole_state(id).unwrap();
    let ctx = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    assert!(
        (comp
            .param(state.cb_depth.unwrap())
            .unwrap()
            .value(&ctx)
            .unwrap()
            - 0.5)
            .abs()
            < 1e-12
    );
    assert!(
        (comp
            .param(state.cb_diameter.unwrap())
            .unwrap()
            .value(&ctx)
            .unwrap()
            - 2.0)
            .abs()
            < 1e-12
    );

    let mut input = HoleFeatureInput::create_countersink_input(
        Some(ValueInput::Real(1.0)),
        Some(ValueInput::Real(2.0)),
        Some(ValueInput::Real(std::f64::consts::FRAC_PI_2)),
        true,
    )
    .unwrap();
    assert_eq!(input.hole_type(), HoleTypes::CountersinkHoleType);
    at(&mut input);
    let id = HoleFeatures::add(&mut comp, &input).unwrap();
    assert_eq!(
        hole_roles(&comp, id),
        vec![
            "HoleDepth",
            "HoleDiameter",
            "TipAngle",
            "CSDiameter",
            "CSAngle"
        ]
    );

    // A null second or third argument is code 3.
    for err in [
        HoleFeatureInput::create_counterbore_input(
            Some(ValueInput::Real(1.0)),
            None,
            Some(ValueInput::Real(0.5)),
            true,
        )
        .unwrap_err(),
        HoleFeatureInput::create_counterbore_input(
            Some(ValueInput::Real(1.0)),
            Some(ValueInput::Real(2.0)),
            None,
            true,
        )
        .unwrap_err(),
        HoleFeatureInput::create_countersink_input(
            Some(ValueInput::Real(1.0)),
            None,
            Some(ValueInput::Real(1.0)),
            true,
        )
        .unwrap_err(),
    ] {
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }
}

/// The counterbore and countersink heads join the bore: the part of the bore the
/// head covers counts once. A head no wider than the bore fails the health gate
/// whatever its depth or angle; a zero depth or angle builds no head.
#[test]
fn hole_heads_join_the_bore() {
    use std::f64::consts::PI;

    // Depth 3 cm, bore diameter 1 cm (radius 0.5), tip angle 2 rad.
    let add = |head: (f64, f64), counterbore: bool| {
        let mut comp = hole_box_component();
        let mut input = if counterbore {
            HoleFeatureInput::create_counterbore_input(
                Some(ValueInput::Real(1.0)),
                Some(ValueInput::Real(head.0)),
                Some(ValueInput::Real(head.1)),
                true,
            )
        } else {
            HoleFeatureInput::create_countersink_input(
                Some(ValueInput::Real(1.0)),
                Some(ValueInput::Real(head.0)),
                Some(ValueInput::Real(head.1)),
                true,
            )
        }
        .unwrap();
        input
            .set_position(HolePositionDefinition::SketchPoint {
                sketch_point: SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
            })
            .unwrap();
        input.set_distance_extent(ValueInput::Real(3.0)).unwrap();
        input.set_tip_angle(ValueInput::Real(2.0)).unwrap();
        let id = HoleFeatures::add(&mut comp, &input).unwrap();
        (comp, id)
    };
    let bore_tip = PI * 0.25 * 3.0 + PI * 0.25 * (0.5 / 1.0_f64.tan()) / 3.0;

    // Counterbore diameter 2, depth 1: the head cylinder (π) minus the covered
    // bore (0.25π).
    let (mut comp, id) = add((2.0, 1.0), true);
    assert_eq!(
        hole_roles(&comp, id),
        vec![
            "HoleDepth",
            "HoleDiameter",
            "TipAngle",
            "CBDepth",
            "CBDiameter"
        ]
    );
    let computed = comp.compute_hole(id).unwrap();
    assert!((computed.volume - (bore_tip + 0.75 * PI)).abs() < 1e-9);

    // A zero counterbore depth builds no head.
    let (mut comp, id) = add((2.0, 0.0), true);
    assert!((comp.compute_hole(id).unwrap().volume - bore_tip).abs() < 1e-9);

    // A counterbore no wider than the bore fails the gate, even at depth 0.
    for depth in [1.0, 0.0] {
        let (mut comp, id) = add((1.0, depth), true);
        let err = comp.compute_hole(id).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    }

    // Countersink diameter 2, angle 1 rad: the frustum from radius 1 down to the
    // bore radius, height 0.5 / tan(0.5), minus the covered bore.
    let (mut comp, id) = add((2.0, 1.0), false);
    assert_eq!(
        hole_roles(&comp, id),
        vec![
            "HoleDepth",
            "HoleDiameter",
            "TipAngle",
            "CSDiameter",
            "CSAngle"
        ]
    );
    let h = 0.5 / 0.5_f64.tan();
    let frustum = PI * h / 3.0 * (1.0 + 0.5 + 0.25);
    let computed = comp.compute_hole(id).unwrap();
    assert!((computed.volume - (bore_tip + frustum - 0.25 * PI * h)).abs() < 1e-9);

    // A zero countersink angle builds no head.
    let (mut comp, id) = add((2.0, 0.0), false);
    assert!((comp.compute_hole(id).unwrap().volume - bore_tip).abs() < 1e-9);

    // A countersink no wider than the bore fails the gate, even at angle 0.
    for angle in [1.0, 0.0] {
        let (mut comp, id) = add((1.0, angle), false);
        let err = comp.compute_hole(id).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    }

    // A missing value in any factory position is code 3.
    let r = || Some(ValueInput::Real(1.0));
    for (a, b, c) in [(None, r(), r()), (r(), None, r()), (r(), r(), None)] {
        let err = HoleFeatureInput::create_counterbore_input(a.clone(), b.clone(), c.clone(), true)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = HoleFeatureInput::create_countersink_input(a, b, c, true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }
}

// Thread tests

use cw_features::thread::{
    ThreadDataQuery, ThreadFace, ThreadFeatureInput, ThreadInfo, tapped_thread, tapped_thread_info,
};
use cw_features::thread_add::add_thread;

fn m6_internal() -> ThreadInfo {
    ThreadInfo::create(false, true, "ISO Metric profile", "M6x1", "6H", true).unwrap()
}

/// Thread input construction checks no face geometry; the add checks each
/// face's shape, its sense against the thread gender, and the partial bounds.
#[test]
fn thread_face_checks_run_at_add() {
    let face = ThreadFace::new(true, false, 2.5);
    assert!(face.is_cylindrical());
    assert!(!face.outside_sense());
    assert!((face.axial_length_cm() - 2.5).abs() < f64::EPSILON);

    let inside = ThreadFace::new(true, false, 2.5);
    let outside = ThreadFace::new(true, true, 2.5);
    let flat = ThreadFace::new(false, false, 2.5);
    let mut comp = Component::new();

    // A flat face is accepted by the input and refused by the add.
    let input = ThreadFeatureInput::new(vec![flat], m6_internal()).unwrap();
    let err = add_thread(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    // Internal thread on [inside, outside]: the outside face disagrees.
    let input =
        ThreadFeatureInput::new(vec![inside.clone(), outside.clone()], m6_internal()).unwrap();
    let err = add_thread(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    // Internal thread on [outside, outside]: same failure.
    let input = ThreadFeatureInput::new(vec![outside.clone(), outside], m6_internal()).unwrap();
    let err = add_thread(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    // Internal thread on [inside, inside]: succeeds.
    let input =
        ThreadFeatureInput::new(vec![inside.clone(), inside.clone()], m6_internal()).unwrap();
    assert!(add_thread(&mut comp, &input).is_ok());

    // A face with no usable axial length: code 2.
    let input =
        ThreadFeatureInput::new(vec![ThreadFace::new(true, false, 0.0)], m6_internal()).unwrap();
    let err = add_thread(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);

    // A partial thread whose offset passes the face end: code 3.
    let mut input = ThreadFeatureInput::new(vec![inside.clone()], m6_internal()).unwrap();
    input.set_is_full_length(false);
    input.set_thread_offset(ValueInput::Real(2.5 + 1e-5));
    input.set_thread_length(ValueInput::Real(1.0));
    let err = add_thread(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    // A partial thread whose length passes the face end: code 3.
    let mut input = ThreadFeatureInput::new(vec![inside], m6_internal()).unwrap();
    input.set_is_full_length(false);
    input.set_thread_offset(ValueInput::Real(0.0));
    input.set_thread_length(ValueInput::Real(2.6));
    let err = add_thread(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// An unresolvable family, designation or class fails with code 3; the
/// designation match is case-sensitive.
#[test]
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
    let err =
        ThreadInfo::create(false, true, "ISO Metric profile", "m6x1", "6H", true).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err =
        ThreadInfo::create(false, true, "ISO Metric profile", "M6x1", "zz", true).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    // The family name matches regardless of case.
    assert!(ThreadInfo::create(false, true, "iso metric profile", "M6x1", "6H", true).is_ok());
}

/// A tapered recommendation reports the designation as the class; the
/// tapered tables hold internal threads only.
#[test]
fn recommend_tapered_echoes_designation_as_class() {
    let query = ThreadDataQuery::create(true);
    let (designation, class) = query
        .recommend_thread_data(1.0, true, "NPT")
        .expect("tapered recommendation succeeds");
    assert!(!designation.is_empty());
    assert_eq!(designation, class);
    let err = query.recommend_thread_data(1.0, false, "NPT").unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// An empty class on a straight thread matches no class and fails with code 3;
/// a tapered thread ignores the class.
#[test]
fn empty_class_fails_for_straight_threads() {
    let err =
        ThreadInfo::create(false, true, "ISO Metric profile", "M10x1.5", "", true).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let info =
        ThreadInfo::create(false, true, "ISO Metric profile", "M10x1.5", "6H", true).unwrap();
    assert_eq!(info.thread_class(), "6H");
    assert!((info.major_diameter() - 1.0198).abs() < 1e-9);
    let npt = ThreadDataQuery::create(true)
        .recommend_thread_data(1.0, true, "NPT")
        .unwrap()
        .0;
    assert!(ThreadInfo::create(true, true, "NPT", &npt, "", true).is_ok());
}

/// A size name is not a designation: there is no size-name fallback.
#[test]
fn size_name_is_not_a_designation() {
    let err =
        ThreadInfo::create(false, true, "ISO Metric profile", "10.0", "6H", true).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = ThreadInfo::create(false, true, "ISO Metric profile", "6.0", "6H", true).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// A standalone redefine resolves in place and returns true; an unknown
/// designation changes nothing; an unmatched class has already overwritten
/// the keys while the diameters keep their old values.
#[test]
fn standalone_thread_redefine() {
    let mut info =
        ThreadInfo::create(false, true, "ISO Metric profile", "M10x1.5", "6H", true).unwrap();
    let mut comp = Component::new();
    assert!(
        info.redefine(
            &mut comp,
            false,
            true,
            "ISO Metric profile",
            "M6x1",
            "6H",
            true
        )
        .unwrap()
    );
    // M6x1 internal 6H: major 6.147 mm → 0.6147 cm.
    assert!((info.major_diameter() - 0.6147).abs() < 1e-9);
    let err = info
        .redefine(
            &mut comp,
            false,
            true,
            "ISO Metric profile",
            "No Such Designation",
            "6H",
            true,
        )
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(info.thread_designation(), "M6x1");
    assert!((info.major_diameter() - 0.6147).abs() < 1e-9);
    let err = info
        .redefine(
            &mut comp,
            false,
            true,
            "ISO Metric profile",
            "M10x1.5",
            "zz",
            true,
        )
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(info.thread_designation(), "M10x1.5");
    assert!((info.major_diameter() - 0.6147).abs() < 1e-9);
    assert!(comp.undo_log().is_empty());
}

/// A feature-owned redefine leaves the feature untouched on a lookup failure
/// and records one undo entry on success.
#[test]
fn owned_thread_redefine() {
    let mut comp = Component::new();
    let input =
        ThreadFeatureInput::new(vec![ThreadFace::new(true, false, 2.5)], m6_internal()).unwrap();
    let id = add_thread(&mut comp, &input).unwrap();
    // Not rolled back: the gate refuses with code 3 before any lookup.
    let mut probe = cw_features::thread::ThreadFeatures::new(&comp)
        .item(0)
        .unwrap()
        .thread_info();
    let err = probe
        .redefine(
            &mut comp,
            false,
            true,
            "ISO Metric profile",
            "M10x1.5",
            "6H",
            true,
        )
        .unwrap_err();
    assert!(matches!(err, FeatureError::NotRolledBack));
    comp.roll_to(id).unwrap();
    let mut info = cw_features::thread::ThreadFeatures::new(&comp)
        .item(0)
        .unwrap()
        .thread_info();
    let before = comp.undo_log().len();
    let err = info
        .redefine(
            &mut comp,
            false,
            true,
            "ISO Metric profile",
            "M6x1",
            "zz",
            true,
        )
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(comp.undo_log().len(), before);
    let stored = cw_features::thread::ThreadFeatures::new(&comp)
        .item(0)
        .unwrap()
        .thread_info();
    assert_eq!(stored.thread_class(), "6H");
    assert!(
        info.redefine(
            &mut comp,
            false,
            true,
            "ISO Metric profile",
            "M10x1.5",
            "6H",
            true
        )
        .unwrap()
    );
    assert_eq!(comp.undo_log().len(), before + 1);
    let stored = cw_features::thread::ThreadFeatures::new(&comp)
        .item(0)
        .unwrap()
        .thread_info();
    assert_eq!(stored.thread_designation(), "M10x1.5");
}

/// A designation listed under two sizes of one family resolves to the first
/// size in code-unit order of the size string; an obsolete copy is never
/// found, and the designation match is case-sensitive.
#[test]
fn duplicate_designation_resolves_to_first_live_size() {
    let info = ThreadInfo::create(
        false,
        true,
        "ANSI Unified Screw Threads",
        "1 9/16-6 UN",
        "2B",
        true,
    )
    .unwrap();
    assert_eq!(info.thread_size(), "1.5625");
    let info = ThreadInfo::create(false, true, "GB Metric profile", "M330x6", "6H", true).unwrap();
    assert_eq!(info.thread_size(), "330.0");
    let err =
        ThreadInfo::create(false, true, "ISO Metric profile", "m6x1", "6H", true).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// The thread input accepts an empty face list; adding it creates nothing and
/// fails with code 2.
#[test]
fn thread_without_faces_fails_add_with_code_2() {
    let info = ThreadInfo::create(false, true, "ISO Metric profile", "M6x1", "6H", true).unwrap();
    let input = ThreadFeatureInput::new(vec![], info).expect("an empty list is stored");
    assert!(input.input_cylindrical_faces().is_empty());
    let mut comp = Component::new();
    let err = add_thread(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(cw_features::thread::ThreadFeatures::new(&comp).count(), 0);
    assert_eq!(
        get_last_error().code(),
        FeatureErrorCode::InternalValidationError
    );
}

/// The class is looked up exactly in the table of the info's gender; a class
/// that is missing there fails with code 3 and there is no fallback.
#[test]
fn thread_class_must_match_exactly() {
    for class in ["9H", "6h"] {
        let err = ThreadInfo::create(false, true, "ISO Metric profile", "M10x1.5", class, true)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }
    let info =
        ThreadInfo::create(false, true, "ISO Metric profile", "M10x1.5", "6H", true).unwrap();
    assert_eq!(info.thread_class(), "6H");
}

/// A tapped hole's thread is the thread information the hole was given: the
/// family comes from the info, not from a search of the tables.
#[test]
fn tapped_hole_thread_keeps_the_given_family() {
    let tapped_family = |family: &str| {
        let info = ThreadInfo::create(false, true, family, "M6x1", "6H", true).unwrap();
        let mut comp = hole_box_component();
        let mut input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
        input
            .set_position(HolePositionDefinition::SketchPoint {
                sketch_point: SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
            })
            .unwrap();
        input.set_distance_extent(ValueInput::Real(1.0)).unwrap();
        input.set_to_tapped_hole(Some(&info)).unwrap();
        assert_eq!(input.tap_type(), cw_features::HoleTapType::Tapped);
        let id = HoleFeatures::add(&mut comp, &input).unwrap();
        let thread = tapped_thread(&comp, id).expect("the tapped hole owns its hidden thread");
        let info = thread.thread_info();
        assert_eq!(info.thread_designation(), "M6x1");
        assert_eq!(info.thread_class(), "6H");
        info.thread_type().to_owned()
    };
    assert_eq!(tapped_family("GB Metric profile"), "GB Metric profile");
    assert_eq!(tapped_family("ISO Metric profile"), "ISO Metric profile");

    // A missing info is code 3.
    let mut input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
    let err = input.set_to_tapped_hole(None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// A designation the tables do not list ("M6x1.0") fails the thread info with
/// code 3, so a tapped hole always has a resolved thread.
#[test]
fn unlisted_tapped_designation_fails_the_thread_info() {
    let err =
        ThreadInfo::create(false, true, "ISO Metric profile", "M6x1.0", "6H", true).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    let mut comp = hole_box_component();
    let mut input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
    input
        .set_position(HolePositionDefinition::SketchPoint {
            sketch_point: SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
        })
        .unwrap();
    input.set_distance_extent(ValueInput::Real(1.0)).unwrap();
    input.set_to_tapped_hole(Some(&m6_internal())).unwrap();
    let id = HoleFeatures::add(&mut comp, &input).expect("the hole addition succeeds");
    assert!(tapped_thread(&comp, id).is_some());
    assert!(tapped_thread_info(&comp, id).is_ok());
}

/// An attached thread info reads tapered only when its thread belongs to a
/// taper-tapped hole; a thread feature that belongs to no hole reads straight
/// whatever its family, and a standalone info keeps the flag it was created
/// with.
#[test]
fn attached_thread_info_taper_follows_the_owner() {
    let info = ThreadInfo::create(true, true, "BSP Taper Internal", "Rc 1/4", "", true).unwrap();
    assert!(info.is_tapered(), "a standalone tapered info reads true");
    let input = ThreadFeatureInput::new(vec![ThreadFace::new(true, false, 2.0)], info.clone())
        .expect("uniform");
    let mut comp = Component::new();
    cw_features::thread::ThreadFeatures::add(&mut comp, &input).expect("cosmetic add");
    let thread = cw_features::thread::ThreadFeatures::new(&comp)
        .item(0)
        .unwrap();
    assert!(!thread.is_tapered());
    assert!(!thread.thread_info().is_tapered());

    // The hidden thread of a taper-tapped hole reads true.
    let mut comp = hole_box_component();
    let mut input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
    input
        .set_position(HolePositionDefinition::SketchPoint {
            sketch_point: SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
        })
        .unwrap();
    input.set_distance_extent(ValueInput::Real(1.0)).unwrap();
    input.set_to_tapped_hole(Some(&m6_internal())).unwrap();
    input
        .set_length_and_offset(ValueInput::Real(0.5), ValueInput::Real(0.1))
        .unwrap();
    input.set_is_modeled(true).unwrap();
    assert!(!input.is_full_length());
    input.set_to_tapped_hole(Some(&info)).unwrap();
    assert_eq!(input.tap_type(), cw_features::HoleTapType::TaperTapped);
    assert!(input.is_full_length());
    assert!(!input.is_modeled());
    assert!(input.thread_length().is_none());
    let id = HoleFeatures::add(&mut comp, &input).unwrap();
    let thread = tapped_thread(&comp, id).expect("the hidden thread");
    assert!(thread.is_tapered());
    assert!(thread.thread_info().is_tapered());
    assert!(tapped_thread_info(&comp, id).unwrap().is_tapered());
}

/// The built-in thread tables belong to the empty library id, whose display
/// name is a fixed two-word, 14-character name in both modes; an unknown id
/// fails with code 3.
#[test]
fn empty_hub_id_display_name() {
    for tapered in [false, true] {
        let q = ThreadDataQuery::create(tapered);
        let name = q.get_hub_library_display_name("").unwrap();
        assert_eq!(name.chars().count(), 14);
        let words: Vec<&str> = name.split(' ').collect();
        assert_eq!(words.len(), 2);
        for word in words {
            assert!(word.chars().next().unwrap().is_uppercase());
        }
        assert_eq!(name, cw_features::thread::SHARED_THREAD_LIBRARY_NAME);
        let err = q
            .get_hub_library_display_name("no-such-library")
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }
}

use cw_features::chamfer::{
    ChamferCornerTypes, ChamferEdgeSet, ChamferEdgeSets, ChamferFeature, ChamferFeatures,
    ChamferTypes,
};
use cw_features::fillet::{
    BlendEntity, FilletConvertInput, FilletEdgeSet, FilletFeature, FilletFeatureTypes,
    FilletFeatures, FullRoundFilletFaceSet,
};

/// A 2 × 3 × 4 box (volume 24) centred on the origin: x in [-1, 1], y in
/// [-1.5, 1.5], z in [-2, 2].
fn blend_box() -> Component {
    let obb = cw_brep::OrientedBoundingBox3D::create(
        Point3::new(0.0, 0.0, 0.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        2.0,
        3.0,
        4.0,
    )
    .unwrap();
    let body = cw_brep::TemporaryBRepManager::get()
        .create_box(&obb)
        .unwrap();
    let mut comp = Component::new();
    comp.register_body_geometry(cw_topology::BodyId::new(1), body);
    comp
}

fn blend_body(comp: &Component) -> &cw_brep::BRepBody {
    comp.body_geometry(cw_topology::BodyId::new(1)).unwrap()
}

/// The vertical (z) edges of the blend box, ordered by their (x, y) corner.
fn vertical_edges(comp: &Component) -> Vec<cw_topology::EdgeId> {
    let body = blend_body(comp);
    let mut edges: Vec<(cw_topology::EdgeId, (f64, f64))> = body
        .edges()
        .into_iter()
        .filter_map(|e| {
            let edge = body.edge(e).unwrap();
            let a = body.vertex(edge.start).unwrap().point;
            let b = body.vertex(edge.end).unwrap().point;
            ((a.x - b.x).abs() < 1e-9 && (a.y - b.y).abs() < 1e-9).then_some((e, (a.x, a.y)))
        })
        .collect();
    edges.sort_by(|p, q| p.1.partial_cmp(&q.1).unwrap());
    edges.into_iter().map(|(e, _)| e).collect()
}

/// The face of the blend box whose vertices all have `coord(p) == value`.
fn box_face(comp: &Component, coord: fn(Point3) -> f64, value: f64) -> cw_topology::FaceId {
    let body = blend_body(comp);
    let topo = body.topology();
    body.faces()
        .into_iter()
        .find(|f| {
            topo.face_loops(*f).iter().all(|l| {
                topo.loop_coedges(*l).iter().all(|c| {
                    let edge = topo.edge(topo.coedge(*c).unwrap().edge).unwrap();
                    (coord(topo.vertex(edge.start).unwrap().point) - value).abs() < 1e-9
                })
            })
        })
        .unwrap()
}

fn top_face(comp: &Component) -> cw_topology::FaceId {
    box_face(comp, |p| p.z, 2.0)
}

fn bottom_face(comp: &Component) -> cw_topology::FaceId {
    box_face(comp, |p| p.z, -2.0)
}

fn front_face(comp: &Component) -> cw_topology::FaceId {
    box_face(comp, |p| p.y, -1.5)
}

fn back_face(comp: &Component) -> cw_topology::FaceId {
    box_face(comp, |p| p.y, 1.5)
}

fn edge_entity(edge: cw_topology::EdgeId) -> BlendEntity {
    BlendEntity::Edge(edge)
}

fn param_value(comp: &Component, pid: ParamId) -> f64 {
    let ctx = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    comp.param(pid).unwrap().value(&ctx).unwrap()
}

/// The full-round face-set check: each failure records code 3 and adds
/// nothing; the automatic flag needs one adjacent face per side and is stored
/// as given; the add refuses an input without face sets; a full-round fillet
/// owns no parameters.
#[test]
fn full_round_face_sets_are_checked() {
    let comp = blend_box();
    let (top, bottom, front, back) = (
        top_face(&comp),
        bottom_face(&comp),
        front_face(&comp),
        back_face(&comp),
    );
    let mut input = FilletFeatures::create_full_round_fillet_input();
    let failing: Vec<(Option<cw_topology::FaceId>, Vec<_>, Vec<_>, bool)> = vec![
        (None, vec![front], vec![back], true),
        (Some(top), vec![], vec![back], true),
        (Some(top), vec![front], vec![], true),
        (Some(top), vec![top], vec![back], true),
        (Some(top), vec![front], vec![front], true),
        (Some(top), vec![front, bottom], vec![back], true),
        (Some(top), vec![bottom], vec![back], true),
        (Some(top), vec![front], vec![bottom], true),
    ];
    for (center, one, two, automatic) in failing {
        clear_last_error();
        assert!(
            input
                .face_sets_mut()
                .add(&comp, center, one, two, Some(automatic))
                .is_none()
        );
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
    }
    assert_eq!(input.face_sets().count(), 0);

    // No face set: code 3 and no feature.
    let mut comp = comp;
    let err = FilletFeatures::add_full_round_fillet(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(FilletFeatures::new(&comp).count(), 0);

    // A side not adjacent to the center passes once the flag is false.
    let set = input
        .face_sets_mut()
        .add(&comp, Some(top), vec![bottom], vec![back], Some(false))
        .expect("explicit side faces need no adjacency");
    assert!(!set.are_automatic_side_faces());

    // The top with the front and back faces as automatic sides.
    let mut input = FilletFeatures::create_full_round_fillet_input();
    let set = input
        .face_sets_mut()
        .add(&comp, Some(top), vec![front], vec![back], None)
        .expect("adjacent sides");
    assert!(set.are_automatic_side_faces());
    let id = FilletFeatures::add_full_round_fillet(&mut comp, &input).unwrap();
    let feature = FilletFeatures::new(&comp).item(0).unwrap();
    assert_eq!(
        feature.fillet_feature_type(),
        Some(FilletFeatureTypes::FullRoundFilletFeatureType)
    );
    assert!(comp.feature(id).unwrap().parameters().is_empty());
    assert_eq!(comp.params().len(), 0);
}

/// Deleting one of two fillet edge sets keeps the survivor's parameters and
/// frees the deleted set's; the last set cannot go. A rule fillet's set cannot
/// be deleted (before the gate); a full-round fillet lists its face sets, has
/// no edge-set records, and deletes a face set only when rolled back.
#[test]
fn fillet_edge_set_delete_keeps_the_survivors() {
    let mut comp = blend_box();
    let edges = vertical_edges(&comp);
    let mut input = FilletFeatures::create_input();
    input.add_constant_radius_edge_set(vec![edge_entity(edges[0])], ValueInput::Real(0.2), true);
    input.add_constant_radius_edge_set(vec![edge_entity(edges[3])], ValueInput::Real(0.3), true);
    let id = FilletFeatures::add(&mut comp, &input).unwrap();
    let roles: Vec<&str> = comp
        .feature(id)
        .unwrap()
        .parameters()
        .iter()
        .map(|p| comp.param(*p).unwrap().role())
        .collect();
    assert_eq!(
        roles,
        ["TangencyWeight", "Radius", "TangencyWeight", "Radius"]
    );
    let survivors: Vec<(ParamId, String)> = comp.feature(id).unwrap().parameters()[2..]
        .iter()
        .map(|p| (*p, comp.param(*p).unwrap().name().to_owned()))
        .collect();
    comp.roll_to(id).unwrap();
    assert!(FilletEdgeSet::delete_me(&mut comp, id, 0).unwrap());
    assert_eq!(comp.params().len(), 2);
    let feature = FilletFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.edge_sets().unwrap().count(), 1);
    for (pid, name) in &survivors {
        assert_eq!(comp.param(*pid).unwrap().name(), name);
    }
    assert!((param_value(&comp, survivors[1].0) - 0.3).abs() < 1e-12);

    // The last set stays.
    let err = FilletEdgeSet::delete_me(&mut comp, id, 0).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(comp.params().len(), 2);

    // A rule fillet in a fresh design: one listed set that cannot be deleted,
    // even before the roll-back gate.
    let mut comp = blend_box();
    let mut rule = FilletFeatures::create_rule_fillet_input();
    rule.set_radius(Some(ValueInput::Real(0.1))).unwrap();
    rule.set_by_all_edges(vec![BlendEntity::Face(top_face(&comp))]);
    let rule_id = FilletFeatures::add_rule_fillet(&mut comp, &rule).unwrap();
    assert_eq!(
        FilletFeatures::new(&comp)
            .item(0)
            .unwrap()
            .edge_sets()
            .unwrap()
            .count(),
        1
    );
    comp.roll_to(rule_id).unwrap();
    let err = FilletEdgeSet::delete_me(&mut comp, rule_id, 0).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    // A full-round fillet with two face sets, in a fresh design.
    let mut comp = blend_box();
    let mut full = FilletFeatures::create_full_round_fillet_input();
    let (top, bottom, front, back) = (
        top_face(&comp),
        bottom_face(&comp),
        front_face(&comp),
        back_face(&comp),
    );
    full.face_sets_mut()
        .add(&comp, Some(top), vec![front], vec![back], None)
        .unwrap();
    full.face_sets_mut()
        .add(&comp, Some(bottom), vec![front], vec![back], None)
        .unwrap();
    let full_id = FilletFeatures::add_full_round_fillet(&mut comp, &full).unwrap();
    let sets = FilletFeatures::new(&comp)
        .item(0)
        .unwrap()
        .edge_sets()
        .unwrap();
    assert_eq!(sets.count(), 2);
    assert_eq!(
        sets.item(0).unwrap_err().code(),
        FeatureErrorCode::InternalValidationError
    );
    let err = FullRoundFilletFaceSet::delete_me(&mut comp, full_id, 0).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    comp.roll_to(full_id).unwrap();
    assert!(FullRoundFilletFaceSet::delete_me(&mut comp, full_id, 0).unwrap());
    assert_eq!(
        FilletFeatures::new(&comp)
            .item(0)
            .unwrap()
            .full_round_fillet_face_sets()
            .unwrap()
            .count(),
        1
    );
}

/// A rule fillet owns `Radius`, or `EdgeOffset1` then `EdgeOffset2` when it
/// has no radius; its rolling-ball flag reads true only with a radius. The add
/// refuses a direct design, a missing size, an empty selection and an edge in
/// the selection, each with code 3.
#[test]
fn rule_fillet_owns_its_size_parameters() {
    let mut comp = blend_box();
    let top = BlendEntity::Face(top_face(&comp));
    let roles = |comp: &Component, id: FeatureId| -> Vec<&'static str> {
        comp.feature(id)
            .unwrap()
            .parameters()
            .iter()
            .map(|p| comp.param(*p).unwrap().role())
            .collect()
    };

    let mut input = FilletFeatures::create_rule_fillet_input();
    input.set_radius(Some(ValueInput::Real(1.0))).unwrap();
    input.set_by_all_edges(vec![top]);
    let id = FilletFeatures::add_rule_fillet(&mut comp, &input).unwrap();
    assert_eq!(roles(&comp, id), ["Radius"]);
    let feature = FilletFeatures::new(&comp).item(0).unwrap();
    assert_eq!(
        feature.fillet_feature_type(),
        Some(FilletFeatureTypes::RuleFilletFeatureType)
    );
    let settings = feature.rule_fillet_settings().unwrap();
    assert!((param_value(&comp, settings.radius().unwrap()) - 1.0).abs() < 1e-12);
    assert!(settings.asymmetric_offset_one().is_none());
    assert!(settings.asymmetric_offset_two().is_none());
    assert_eq!(feature.is_rolling_ball_corner(), Some(false));

    let mut input = FilletFeatures::create_rule_fillet_input();
    input
        .set_asymmetric_offsets(Some(ValueInput::Real(0.2)), Some(ValueInput::Real(0.4)))
        .unwrap();
    input.set_is_rolling_ball_corner(true);
    input.set_by_all_edges(vec![top]);
    let id = FilletFeatures::add_rule_fillet(&mut comp, &input).unwrap();
    assert_eq!(roles(&comp, id), ["EdgeOffset1", "EdgeOffset2"]);
    let feature = FilletFeatures::new(&comp).item(1).unwrap();
    assert!(feature.rule_fillet_settings().unwrap().radius().is_none());
    assert_eq!(feature.is_rolling_ball_corner(), Some(false));

    let mut input = FilletFeatures::create_rule_fillet_input();
    input.set_radius(Some(ValueInput::Real(1.0))).unwrap();
    input.set_is_rolling_ball_corner(true);
    input.set_by_all_edges(vec![top]);
    FilletFeatures::add_rule_fillet(&mut comp, &input).unwrap();
    assert_eq!(
        FilletFeatures::new(&comp)
            .item(2)
            .unwrap()
            .is_rolling_ball_corner(),
        Some(true)
    );

    let count = FilletFeatures::new(&comp).count();
    let params = comp.params().len();
    let mut no_faces = FilletFeatures::create_rule_fillet_input();
    no_faces.set_radius(Some(ValueInput::Real(1.0))).unwrap();
    let mut no_size = FilletFeatures::create_rule_fillet_input();
    no_size.set_by_all_edges(vec![top]);
    let mut empty_second = FilletFeatures::create_rule_fillet_input();
    empty_second
        .set_radius(Some(ValueInput::Real(1.0)))
        .unwrap();
    empty_second.set_by_between_faces_or_features(vec![top], vec![]);
    let mut with_edge = FilletFeatures::create_rule_fillet_input();
    with_edge.set_radius(Some(ValueInput::Real(1.0))).unwrap();
    with_edge.set_by_all_edges(vec![edge_entity(vertical_edges(&comp)[0])]);
    for input in [&no_faces, &no_size, &empty_second, &with_edge] {
        let err = FilletFeatures::add_rule_fillet(&mut comp, input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }
    let mut direct = Component::new_direct();
    let err = FilletFeatures::add_rule_fillet(&mut direct, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(FilletFeatures::new(&comp).count(), count);
    assert_eq!(comp.params().len(), params);
}

/// Adding and deleting mid positions updates the parameters by position: a
/// new pair is appended after the others, a deleted point frees the last pair,
/// and every mid parameter is rewritten from the sorted lists.
#[test]
fn mid_positions_update_parameters_by_position() {
    let mut comp = blend_box();
    let edge = vertical_edges(&comp)[0];
    let mut input = FilletFeatures::create_input();
    input.edge_set_inputs_mut().add_variable_radius_edge_set(
        vec![edge_entity(edge)],
        ValueInput::Real(1.0),
        ValueInput::Real(2.0),
        true,
    );
    let id = FilletFeatures::add(&mut comp, &input).unwrap();
    assert_eq!(comp.params().len(), 3);
    comp.roll_to(id).unwrap();
    let mids = |comp: &Component| -> Vec<(String, &'static str, f64)> {
        comp.feature(id).unwrap().parameters()[3..]
            .iter()
            .map(|p| {
                let param = comp.param(*p).unwrap();
                (param.name().to_owned(), param.role(), param_value(comp, *p))
            })
            .collect()
    };

    FilletEdgeSet::add_mid_position(
        &mut comp,
        id,
        0,
        Some(ValueInput::Real(0.5)),
        Some(ValueInput::Real(1.5)),
    )
    .unwrap();
    assert_eq!(comp.params().len(), 5);
    let first = mids(&comp);
    assert_eq!(first[0].1, "MidRadius");
    assert!((first[0].2 - 1.5).abs() < 1e-12);
    assert_eq!(first[1].1, "MidParams");
    assert!((first[1].2 - 0.5).abs() < 1e-12);

    FilletEdgeSet::add_mid_position(
        &mut comp,
        id,
        0,
        Some(ValueInput::Real(0.25)),
        Some(ValueInput::Real(1.2)),
    )
    .unwrap();
    assert_eq!(comp.params().len(), 7);
    let second = mids(&comp);
    // The first pair now holds the point that sorts first; the appended pair the
    // other one.
    assert_eq!(second[0].0, first[0].0);
    assert!((second[0].2 - 1.2).abs() < 1e-12);
    assert!((second[1].2 - 0.25).abs() < 1e-12);
    assert_eq!(second[2].1, "MidRadius");
    assert!((second[2].2 - 1.5).abs() < 1e-12);
    assert_eq!(second[3].1, "MidParams");
    assert!((second[3].2 - 0.5).abs() < 1e-12);

    FilletEdgeSet::delete_mid_position(&mut comp, id, 0, 0).unwrap();
    assert_eq!(comp.params().len(), 5);
    let third = mids(&comp);
    assert_eq!(third.len(), 2);
    assert_eq!(third[0].0, first[0].0);
    assert!((third[0].2 - 1.5).abs() < 1e-12);
    assert!((third[1].2 - 0.5).abs() < 1e-12);
    assert!(
        !third
            .iter()
            .any(|m| m.0 == second[2].0 || m.0 == second[3].0)
    );
}

/// A full-round convert writes rolling-ball corners and frees every parameter.
#[test]
fn convert_to_full_round_frees_the_parameters() {
    let mut comp = blend_box();
    let edge = vertical_edges(&comp)[0];
    let mut input = FilletFeatures::create_input();
    input.add_constant_radius_edge_set(vec![edge_entity(edge)], ValueInput::Real(0.2), true);
    input.set_is_rolling_ball_corner(false);
    let id = FilletFeatures::add(&mut comp, &input).unwrap();
    assert_eq!(comp.params().len(), 2);
    let mut full_round = FilletFeatures::create_full_round_fillet_input();
    full_round
        .face_sets_mut()
        .add(
            &comp,
            Some(top_face(&comp)),
            vec![front_face(&comp)],
            vec![back_face(&comp)],
            None,
        )
        .unwrap();
    comp.roll_to(id).unwrap();
    assert!(
        FilletFeature::convert(&mut comp, id, FilletConvertInput::FullRound(&full_round)).unwrap()
    );
    let feature = FilletFeatures::new(&comp).item(0).unwrap();
    assert_eq!(
        feature.fillet_feature_type(),
        Some(FilletFeatureTypes::FullRoundFilletFeatureType)
    );
    assert_eq!(feature.is_rolling_ball_corner(), Some(true));
    assert_eq!(comp.params().len(), 0);
    assert!(comp.feature(id).unwrap().parameters().is_empty());
}

/// Converting to a plain input without edge sets fails with code 3 and changes
/// nothing. A set that matches by kind and edges keeps its parameters; a set
/// of another kind frees the old parameters and gets fresh ones.
#[test]
fn convert_diffs_the_edge_set_parameters() {
    let mut comp = blend_box();
    let edge = vertical_edges(&comp)[0];
    let mut input = FilletFeatures::create_input();
    input.add_constant_radius_edge_set(vec![edge_entity(edge)], ValueInput::Real(0.2), true);
    let id = FilletFeatures::add(&mut comp, &input).unwrap();
    let names = |comp: &Component| -> Vec<String> {
        comp.feature(id)
            .unwrap()
            .parameters()
            .iter()
            .map(|p| comp.param(*p).unwrap().name().to_owned())
            .collect()
    };
    let before = names(&comp);
    comp.roll_to(id).unwrap();

    let empty = FilletFeatures::create_input();
    let err =
        FilletFeature::convert(&mut comp, id, FilletConvertInput::Fillet(&empty)).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let feature = FilletFeatures::new(&comp).item(0).unwrap();
    assert_eq!(
        feature.fillet_feature_type(),
        Some(FilletFeatureTypes::FilletFeatureType)
    );
    assert_eq!(feature.edge_sets().unwrap().count(), 1);
    assert_eq!(names(&comp), before);

    // Constant to constant on the same edge: the names stay, the value changes.
    let mut same = FilletFeatures::create_input();
    same.add_constant_radius_edge_set(vec![edge_entity(edge)], ValueInput::Real(0.4), true);
    assert!(FilletFeature::convert(&mut comp, id, FilletConvertInput::Fillet(&same)).unwrap());
    assert_eq!(names(&comp), before);
    let radius = FilletFeatures::new(&comp)
        .item(0)
        .unwrap()
        .edge_sets()
        .unwrap()
        .item(0)
        .unwrap()
        .radius_param()
        .unwrap();
    assert!((param_value(&comp, radius) - 0.4).abs() < 1e-12);

    // Constant to asymmetric: three fresh parameters, none of the old names.
    let mut asym = FilletFeatures::create_input();
    asym.edge_set_inputs_mut().add_asymmetric_radius_edge_set(
        vec![edge_entity(edge)],
        ValueInput::Real(0.2),
        ValueInput::Real(0.3),
        true,
    );
    assert!(FilletFeature::convert(&mut comp, id, FilletConvertInput::Fillet(&asym)).unwrap());
    let after = names(&comp);
    assert_eq!(after.len(), 3);
    assert!(after.iter().all(|n| !before.contains(n)));
    assert_eq!(comp.params().len(), 3);
}

/// A constant fillet and an equal-distance chamfer on one vertical edge of the
/// 2 × 3 × 4 box remove `(1 − π/4)·r²·L` and `d²·L/2`; an edge that does not
/// exist leaves the body unchanged with the missing-edge health key.
#[test]
fn fillet_and_chamfer_remove_their_blend() {
    use cw_features::FeatureHealthState;
    use std::f64::consts::PI;

    let mut comp = blend_box();
    let edge = vertical_edges(&comp)[0];
    let mut input = FilletFeatures::create_input();
    input.add_constant_radius_edge_set(vec![edge_entity(edge)], ValueInput::Real(0.5), true);
    let fillet_id = FilletFeatures::add(&mut comp, &input).unwrap();
    let computed = comp.compute_fillet(fillet_id).unwrap();
    assert!((computed.volume - (24.0 - (1.0 - PI / 4.0) * 0.25 * 4.0)).abs() < 1e-9);
    assert_eq!(
        comp.feature(fillet_id).unwrap().health_state(),
        FeatureHealthState::HealthyFeatureHealthState
    );

    let mut chamfer = ChamferFeatures::create_input2();
    chamfer.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        vec![edge_entity(edge)],
        ValueInput::Real(0.5),
        true,
    );
    let chamfer_id = ChamferFeatures::add(&mut comp, &chamfer).unwrap();
    let computed = comp.compute_chamfer(chamfer_id).unwrap();
    assert!((computed.volume - 23.5).abs() < 1e-9);

    // Two distances 0.5 and 1.0 on the same edge: 0.25 × 4.
    let mut two = ChamferFeatures::create_input2();
    two.chamfer_edge_sets_mut().add_two_distances_edge_set(
        vec![edge_entity(edge)],
        ValueInput::Real(0.5),
        ValueInput::Real(1.0),
        false,
        true,
    );
    let two_id = ChamferFeatures::add(&mut comp, &two).unwrap();
    assert!((comp.compute_chamfer(two_id).unwrap().volume - 23.0).abs() < 1e-9);

    // A missing edge: the body stays and the health names the key.
    let ghost = cw_topology::EdgeId::new(9999);
    let mut input = FilletFeatures::create_input();
    input.add_constant_radius_edge_set(vec![edge_entity(ghost)], ValueInput::Real(0.5), true);
    let ghost_fillet = FilletFeatures::add(&mut comp, &input).unwrap();
    let computed = comp.compute_fillet(ghost_fillet).unwrap();
    assert!((computed.volume - 24.0).abs() < 1e-9);
    let feature = comp.feature(ghost_fillet).unwrap();
    assert_eq!(
        feature.health_state(),
        FeatureHealthState::ErrorFeatureHealthState
    );
    assert!(
        feature
            .error_or_warning_message()
            .starts_with("FILLET_NO_EDGE_FOUND - ")
    );

    let mut chamfer = ChamferFeatures::create_input2();
    chamfer.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        vec![edge_entity(ghost)],
        ValueInput::Real(0.5),
        true,
    );
    let ghost_chamfer = ChamferFeatures::add(&mut comp, &chamfer).unwrap();
    assert!((comp.compute_chamfer(ghost_chamfer).unwrap().volume - 24.0).abs() < 1e-9);
    assert!(
        comp.feature(ghost_chamfer)
            .unwrap()
            .error_or_warning_message()
            .starts_with("CHAMFER_NO_EDGE_FOUND - ")
    );

    // A chamfer wider than the 2 cm face fails as a whole and leaves the body.
    let mut wide = ChamferFeatures::create_input2();
    wide.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        vec![edge_entity(edge)],
        ValueInput::Real(2.5),
        true,
    );
    let wide_id = ChamferFeatures::add(&mut comp, &wide).unwrap();
    assert!((comp.compute_chamfer(wide_id).unwrap().volume - 24.0).abs() < 1e-9);
    assert!(
        comp.feature(wide_id)
            .unwrap()
            .error_or_warning_message()
            .starts_with("CHAMFER_GENERIC_FEATURE_FAILURE - ")
    );
}

/// A chamfer input without edge sets fails with code 2 and creates no
/// feature and no parameter.
#[test]
fn chamfer_add_without_edge_sets_fails_with_code_2() {
    let mut comp = Component::new();
    clear_last_error();
    let err = ChamferFeatures::add(&mut comp, &ChamferFeatures::create_input2()).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(ChamferFeatures::new(&comp).count(), 0);
    assert_eq!(comp.params().len(), 0);
    assert_eq!(
        get_last_error().code(),
        FeatureErrorCode::InternalValidationError
    );
}

/// The retired members on a chamfer with two sets: the type reads, the
/// equal-distance setter and the edges setter fail with code 2, the other two
/// setters with code 3; the rolled-back edges read returns the first set's
/// entities, and before the roll-back it fails with code 3.
#[test]
fn mixed_set_retired_member_codes() {
    let mut comp = Component::new();
    let mut input = ChamferFeatures::create_input2();
    input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        vec![edge_entity(cw_topology::EdgeId::new(0))],
        ValueInput::Real(1.0),
        true,
    );
    input.chamfer_edge_sets_mut().add_two_distances_edge_set(
        vec![edge_entity(cw_topology::EdgeId::new(1))],
        ValueInput::Real(0.1),
        ValueInput::Real(0.3),
        false,
        true,
    );
    let id = ChamferFeatures::add(&mut comp, &input).unwrap();
    assert_eq!(
        ChamferFeatures::new(&comp)
            .item(0)
            .unwrap()
            .edges()
            .unwrap_err()
            .code(),
        FeatureErrorCode::BadApiCallError
    );
    comp.roll_to(id).unwrap();
    let feature = ChamferFeatures::new(&comp).item(0).unwrap();
    assert_eq!(
        feature.edges().unwrap(),
        Some(&[edge_entity(cw_topology::EdgeId::new(0))][..])
    );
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

/// With the retired input edges set, `add` ignores the edge sets and builds
/// one set from those edges and the `setTo*` setting; retired edges without a
/// setting fail with code 2. Without them the edge sets win. `setEqualDistance`
/// rewrites a two-distances set in place: its first parameter keeps its id and
/// becomes `Distance`, the second is freed, the corner resets.
#[test]
fn legacy_setting_and_equal_distance_conversion() {
    let legacy = vec![
        edge_entity(cw_topology::EdgeId::new(4)),
        edge_entity(cw_topology::EdgeId::new(5)),
    ];
    let mut comp = Component::new();
    let mut input = ChamferFeatures::create_input2();
    input
        .set_to_two_distances(Some(ValueInput::Real(0.1)), Some(ValueInput::Real(0.3)))
        .unwrap();
    input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        vec![edge_entity(cw_topology::EdgeId::new(0))],
        ValueInput::Real(1.0),
        true,
    );
    let id = ChamferFeatures::add(&mut comp, &input).unwrap();
    assert_eq!(comp.chamfer_state(id).unwrap().edge_sets().len(), 1);
    assert_eq!(comp.params().len(), 1);

    let mut comp = Component::new();
    let mut input = ChamferFeatures::create_input(legacy.clone(), true);
    input
        .set_to_two_distances(Some(ValueInput::Real(0.1)), Some(ValueInput::Real(0.3)))
        .unwrap();
    input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        vec![edge_entity(cw_topology::EdgeId::new(0))],
        ValueInput::Real(1.0),
        true,
    );
    let id = ChamferFeatures::add(&mut comp, &input).unwrap();
    let state = comp.chamfer_state(id).unwrap();
    assert_eq!(state.edge_sets().len(), 1);
    let set = &state.edge_sets()[0];
    assert_eq!(
        set.kind(),
        cw_features::chamfer::ChamferEdgeSetKind::TwoDistances
    );
    assert_eq!(set.entities(), &legacy[..]);
    assert!(!set.is_flipped());
    assert!(set.is_tangent_chain());
    assert_eq!(
        comp.param(set.distance_one_param().unwrap())
            .unwrap()
            .role(),
        "Distance 1"
    );
    assert_eq!(
        comp.param(set.distance_two_param().unwrap())
            .unwrap()
            .role(),
        "Distance 2"
    );

    let unset = ChamferFeatures::create_input(legacy, true);
    let err = ChamferFeatures::add(&mut comp, &unset).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);

    // The conversion of a two-distances chamfer with a miter corner.
    let mut comp = Component::new();
    let mut input = ChamferFeatures::create_input2();
    input.chamfer_edge_sets_mut().add_two_distances_edge_set(
        vec![edge_entity(cw_topology::EdgeId::new(0))],
        ValueInput::Real(0.1),
        ValueInput::Real(0.3),
        true,
        true,
    );
    input.set_corner_type(ChamferCornerTypes::MiterCornerType);
    let id = ChamferFeatures::add(&mut comp, &input).unwrap();
    let state = comp.chamfer_state(id).unwrap();
    let one = state.edge_sets()[0].distance_one_param().unwrap();
    let two = state.edge_sets()[0].distance_two_param().unwrap();
    let one_name = comp.param(one).unwrap().name().to_owned();
    comp.roll_to(id).unwrap();
    assert!(
        ChamferFeature::set_equal_distance(&mut comp, id, Some(ValueInput::Real(1.5))).unwrap()
    );
    let state = comp.chamfer_state(id).unwrap();
    assert_eq!(state.edge_sets().len(), 1);
    let set = &state.edge_sets()[0];
    assert_eq!(set.distance_param(), Some(one));
    assert_eq!(comp.params().len(), 1);
    let param = comp.param(one).unwrap();
    assert_eq!(param.role(), "Distance");
    assert_eq!(param.name(), one_name);
    assert!((param_value(&comp, one) - 1.5).abs() < 1e-12);
    assert!(comp.param(two).is_none());
    assert!(!set.is_flipped());
    assert_eq!(set.entities().len(), 1);
    assert_eq!(
        ChamferFeatures::new(&comp).item(0).unwrap().corner_type(),
        Some(ChamferCornerTypes::ChamferCornerType)
    );
}

/// Each chamfer set kind creates its roles in order, the sets in input order,
/// with ascending ids within each set.
#[test]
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
    let (one_id, two_id) = (
        two.distance_one_param().unwrap(),
        two.distance_two_param().unwrap(),
    );
    assert_eq!(comp.param(one_id).unwrap().role(), "Distance 1");
    assert_eq!(comp.param(two_id).unwrap().role(), "Distance 2");
    assert!(one_id.index() < two_id.index());
    assert!(equal.distance_param().unwrap().index() < one_id.index());

    let angle = &state.edge_sets()[2];
    let (dist, ang) = (
        angle.distance_param().unwrap(),
        angle.angle_param().unwrap(),
    );
    assert_eq!(comp.param(dist).unwrap().role(), "Distance");
    assert_eq!(comp.param(ang).unwrap().role(), "Rotate Angle");
    assert!(two_id.index() < dist.index() && dist.index() < ang.index());
}

/// The only chamfer set cannot be deleted (code 2, nothing changes); one of
/// two sets can, and only its parameters go.
#[test]
fn last_chamfer_set_stays() {
    let mut comp = Component::new();
    let mut input = ChamferFeatures::create_input2();
    input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        vec![edge_entity(cw_topology::EdgeId::new(0))],
        ValueInput::Real(1.0),
        true,
    );
    let id = ChamferFeatures::add(&mut comp, &input).unwrap();
    let pid = comp.chamfer_state(id).unwrap().edge_sets()[0]
        .distance_param()
        .unwrap();
    comp.roll_to(id).unwrap();
    let err = ChamferEdgeSet::delete_me(&mut comp, id, 0).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(comp.chamfer_state(id).unwrap().edge_sets().len(), 1);
    assert_eq!(comp.params().len(), 1);
    assert!(comp.param(pid).is_some());

    let mut comp = Component::new();
    let mut input = ChamferFeatures::create_input2();
    input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        vec![edge_entity(cw_topology::EdgeId::new(0))],
        ValueInput::Real(1.0),
        true,
    );
    input.chamfer_edge_sets_mut().add_two_distances_edge_set(
        vec![edge_entity(cw_topology::EdgeId::new(1))],
        ValueInput::Real(0.1),
        ValueInput::Real(0.3),
        false,
        true,
    );
    let id = ChamferFeatures::add(&mut comp, &input).unwrap();
    let kept: Vec<ParamId> = comp.feature(id).unwrap().parameters()[1..].to_vec();
    comp.roll_to(id).unwrap();
    assert!(ChamferEdgeSet::delete_me(&mut comp, id, 0).unwrap());
    assert_eq!(comp.feature(id).unwrap().parameters(), &kept[..]);
    assert_eq!(comp.params().len(), 2);
}

/// A raw corner value is never rejected: 1 is a miter, 2 a blend, anything
/// else the plain chamfer corner; the input keeps the raw integer.
#[test]
fn corner_type_raw_values_map_without_a_range_check() {
    let mut comp = Component::new();
    let mut input = ChamferFeatures::create_input2();
    input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        vec![edge_entity(cw_topology::EdgeId::new(0))],
        ValueInput::Real(1.0),
        true,
    );
    input.set_corner_type(ChamferCornerTypes::MiterCornerType);
    let id = ChamferFeatures::add(&mut comp, &input).unwrap();
    comp.roll_to(id).unwrap();
    for raw in [3, -1] {
        ChamferFeature::set_corner_type(&mut comp, id, ChamferCornerTypes::MiterCornerType)
            .unwrap();
        assert!(ChamferFeature::set_corner_type_raw(&mut comp, id, raw).unwrap());
        assert_eq!(
            ChamferFeatures::new(&comp).item(0).unwrap().corner_type(),
            Some(ChamferCornerTypes::ChamferCornerType)
        );
    }
    assert!(ChamferFeature::set_corner_type_raw(&mut comp, id, 2).unwrap());
    assert_eq!(
        ChamferFeatures::new(&comp).item(0).unwrap().corner_type(),
        Some(ChamferCornerTypes::BlendCornertype)
    );

    let mut input = ChamferFeatures::create_input2();
    input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        vec![edge_entity(cw_topology::EdgeId::new(1))],
        ValueInput::Real(1.0),
        true,
    );
    assert!(input.set_corner_type_raw(3));
    assert_eq!(input.corner_type_raw(), 3);
    ChamferFeatures::add(&mut comp, &input).unwrap();
    assert_eq!(
        ChamferFeatures::new(&comp).item(1).unwrap().corner_type(),
        Some(ChamferCornerTypes::ChamferCornerType)
    );
}

/// A chamfer of a direct design: the edges and the type definition read null,
/// the type reads the first set's kind and the chain flag reads false.
#[test]
fn non_parametric_chamfer_readbacks() {
    let mut comp = Component::new_direct();
    for (index, two_distances) in [false, true].into_iter().enumerate() {
        let mut input = ChamferFeatures::create_input2();
        if two_distances {
            input.chamfer_edge_sets_mut().add_two_distances_edge_set(
                vec![edge_entity(cw_topology::EdgeId::new(0))],
                ValueInput::Real(0.1),
                ValueInput::Real(0.3),
                false,
                true,
            );
        } else {
            input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
                vec![edge_entity(cw_topology::EdgeId::new(0))],
                ValueInput::Real(1.0),
                true,
            );
        }
        ChamferFeatures::add(&mut comp, &input).unwrap();
        let feature = ChamferFeatures::new(&comp).item(index).unwrap();
        assert_eq!(feature.edges().unwrap(), None);
        assert!(feature.chamfer_type_definition().unwrap().is_none());
        assert!(!feature.is_tangent_chain().unwrap());
        assert_eq!(
            feature.chamfer_type().unwrap(),
            if two_distances {
                ChamferTypes::TwoDistancesChamferType
            } else {
                ChamferTypes::EqualDistanceChamferType
            }
        );
    }
}

/// On a single-set chamfer the type reads and the chain flag are not gated,
/// while the retired edges read, the set's own edges read and the set adders
/// are; the set's flip flag is not.
#[test]
fn retired_single_set_reads() {
    let mut comp = Component::new();
    let mut input = ChamferFeatures::create_input2();
    let entities = vec![edge_entity(cw_topology::EdgeId::new(0))];
    input.chamfer_edge_sets_mut().add_equal_distance_edge_set(
        entities.clone(),
        ValueInput::Real(1.0),
        true,
    );
    let id = ChamferFeatures::add(&mut comp, &input).unwrap();
    let feature = ChamferFeatures::new(&comp).item(0).unwrap();
    assert_eq!(
        feature.edges().unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    assert_eq!(
        feature.chamfer_type().unwrap(),
        ChamferTypes::EqualDistanceChamferType
    );
    assert!(feature.is_tangent_chain().unwrap());
    let sets = feature.edge_sets().unwrap();
    assert_eq!(
        sets.edges(0).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    assert!(!sets.item(0).unwrap().is_flipped());
    assert!(sets.item(0).unwrap().is_tangent_chain());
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
    let feature = ChamferFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.edges().unwrap(), Some(&entities[..]));
    assert_eq!(
        feature.edge_sets().unwrap().edges(0).unwrap(),
        &entities[..]
    );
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

/// A collection of profiles is accepted as one section without any check that
/// the profiles touch: the add succeeds and both profiles read back.
#[test]
fn loft_profile_collection_is_accepted_without_contiguity_check() {
    use cw_features::loft::{LoftFeatures, LoftSectionEntity};

    let mut comp = Component::new();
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
    clear_last_error();
    LoftFeatures::add(&mut comp, &input).unwrap();
    assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
    let feature = LoftFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.loft_sections().unwrap().count(), 2);
    assert_eq!(
        feature.loft_sections().unwrap().item(0).unwrap().entity(),
        Some(&LoftSectionEntity::ProfileCollection(vec![first, second]))
    );
}

/// A loft creates only the role parameters its end conditions need: none for
/// two free ends; a direction start (angle a, weight w) and a tangent end
/// (weight v) give Start Weight = w, Start TakeOff Angle = a, End Weight = v.
#[test]
fn loft_parameters_follow_the_end_conditions() {
    use cw_features::loft::{LoftFeatures, LoftSectionEntity, Path, PathEntity};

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
    assert!(comp.feature(id).unwrap().parameters().is_empty());
    assert_eq!(comp.params().len(), 0);

    let mut input = LoftFeatures::create_input(FeatureOperations::NewBodyFeatureOperation);
    input
        .loft_sections_mut()
        .add(LoftSectionEntity::Profile(first))
        .unwrap();
    input
        .loft_sections_mut()
        .add(LoftSectionEntity::Path(Path::from_entities(vec![
            PathEntity::BRepEdge(cw_topology::EdgeId::new(0)),
        ])))
        .unwrap();
    input
        .loft_sections_mut()
        .set_direction_end_condition(0, Some(ValueInput::Real(0.5)), Some(ValueInput::Real(1.5)))
        .unwrap();
    input
        .loft_sections_mut()
        .set_tangent_end_condition(1, Some(ValueInput::Real(2.5)))
        .unwrap();
    let id = LoftFeatures::add(&mut comp, &input).unwrap();
    let ctx = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    let params: Vec<(&str, f64)> = comp
        .feature(id)
        .unwrap()
        .parameters()
        .iter()
        .map(|p| {
            let param = comp.param(*p).unwrap();
            (param.role(), param.value(&ctx).unwrap())
        })
        .collect();
    assert_eq!(params.len(), 3);
    assert_eq!(params[0].0, "Start Weight");
    assert!((params[0].1 - 1.5).abs() < 1e-12);
    assert_eq!(params[1].0, "Start TakeOff Angle");
    assert!((params[1].1 - 0.5).abs() < 1e-12);
    assert_eq!(params[2].0, "End Weight");
    assert!((params[2].1 - 2.5).abs() < 1e-12);
}

/// The `endCondition` read needs no roll-back: section 0 reads its condition
/// without error; a middle section of a three-section loft fails with code 3;
/// a closed loft still reads its first section.
#[test]
fn loft_end_condition_read_is_not_gated() {
    use cw_features::loft::{LoftFeatures, LoftSectionEntity};

    let mut comp = Component::new();
    let profiles: Vec<_> = (0..3)
        .map(|_| comp.add_profile(circle_geometry()))
        .collect();
    let mut input = LoftFeatures::create_input(FeatureOperations::NewBodyFeatureOperation);
    for profile in &profiles {
        input
            .loft_sections_mut()
            .add(LoftSectionEntity::Profile(*profile))
            .unwrap();
    }
    LoftFeatures::add(&mut comp, &input).unwrap();
    let mut closed = input.clone();
    closed.set_is_closed(true).unwrap();
    LoftFeatures::add(&mut comp, &closed).unwrap();

    clear_last_error();
    let sections = LoftFeatures::new(&comp)
        .item(0)
        .unwrap()
        .loft_sections()
        .unwrap();
    assert!(sections.item(0).unwrap().end_condition().unwrap().is_some());
    assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
    assert_eq!(
        sections
            .item(1)
            .unwrap()
            .end_condition()
            .unwrap_err()
            .code(),
        FeatureErrorCode::BadApiCallError
    );
    let sections = LoftFeatures::new(&comp)
        .item(1)
        .unwrap()
        .loft_sections()
        .unwrap();
    assert!(sections.item(0).unwrap().end_condition().unwrap().is_some());
}

/// Two disjoint unit cubes registered as bodies 0 (x in [0, 1]) and 1 (x in
/// [2, 3]).
fn two_cube_component() -> Component {
    let cube = |x: f64| {
        let obb = cw_brep::OrientedBoundingBox3D::create(
            Point3::new(x + 0.5, 0.5, 0.5),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
            1.0,
            1.0,
        )
        .unwrap();
        cw_brep::TemporaryBRepManager::get()
            .create_box(&obb)
            .unwrap()
    };
    let mut comp = Component::new();
    comp.register_body_geometry(cw_topology::BodyId::new(0), cube(0.0));
    comp.register_body_geometry(cw_topology::BodyId::new(1), cube(2.0));
    comp
}

fn two_cube_input() -> cw_features::boundary_fill::BoundaryFillFeatureInput {
    use cw_features::boundary_fill::{BoundaryFillFeatures, BoundaryFillTool};
    BoundaryFillFeatures::create_input(
        vec![
            BoundaryFillTool::BRepBody(cw_topology::BodyId::new(0)),
            BoundaryFillTool::BRepBody(cw_topology::BodyId::new(1)),
        ],
        FeatureOperations::NewBodyFeatureOperation,
    )
}

/// Two disjoint cubes give two cells, each bounded by its own cube and with a
/// cell body. `add` never generates cells: without listing them, or with none
/// selected, it fails with code 3; with cell 0 selected it succeeds.
#[test]
fn boundary_fill_cells_come_from_the_tool_geometry() {
    let mut comp = two_cube_component();
    let mut input = two_cube_input();
    let err = cw_features::add_boundary_fill(&mut comp, &mut input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert!(input.cells().is_none());
    assert_eq!(
        cw_features::boundary_fill::BoundaryFillFeatures::new(&comp).count(),
        0
    );

    assert_eq!(input.b_rep_cells(&comp).count().unwrap(), 2);
    for index in 0..2 {
        let cell = input.b_rep_cells(&comp).item(index).unwrap();
        assert_eq!(cell.source_tools().len(), 1);
        assert!(cell.cell_body().is_some());
    }
    let err = cw_features::add_boundary_fill(&mut comp, &mut input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    input.b_rep_cells(&comp).set_selected(0, true).unwrap();
    cw_features::add_boundary_fill(&mut comp, &mut input).unwrap();
    assert_eq!(
        cw_features::boundary_fill::BoundaryFillFeatures::new(&comp).count(),
        1
    );
}

/// Fresh cells start unselected; the feature's cells, read rolled back,
/// start from the committed selection.
#[test]
fn boundary_fill_cells_start_unselected() {
    use cw_features::boundary_fill::BoundaryFillFeatures;

    let mut comp = two_cube_component();
    let mut input = two_cube_input();
    for index in 0..2 {
        assert!(!input.b_rep_cells(&comp).item(index).unwrap().is_selected());
    }
    input.b_rep_cells(&comp).set_selected(0, true).unwrap();
    let id = cw_features::add_boundary_fill(&mut comp, &mut input).unwrap();
    comp.roll_to(id).unwrap();
    let mut cells = BoundaryFillFeatures::new(&comp)
        .item(0)
        .unwrap()
        .b_rep_cells()
        .unwrap();
    assert!(cells.item(0).unwrap().is_selected());
    assert!(!cells.item(1).unwrap().is_selected());
}

/// `applyCellChanges` without an edit session fails with code 3; reading the
/// feature's cells opens one, the apply commits it and releases it, so a
/// second apply fails with code 3 again.
#[test]
fn apply_cell_changes_needs_an_open_edit_session() {
    use cw_features::boundary_fill::{BoundaryFillFeature, BoundaryFillFeatures};

    let mut comp = two_cube_component();
    let mut input = two_cube_input();
    input.b_rep_cells(&comp).set_selected(0, true).unwrap();
    let id = cw_features::add_boundary_fill(&mut comp, &mut input).unwrap();
    comp.roll_to(id).unwrap();
    let err = BoundaryFillFeature::apply_cell_changes(&mut comp, id).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    BoundaryFillFeatures::new(&comp)
        .item(0)
        .unwrap()
        .b_rep_cells()
        .unwrap();
    assert!(BoundaryFillFeature::apply_cell_changes(&mut comp, id).unwrap());
    let err = BoundaryFillFeature::apply_cell_changes(&mut comp, id).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// A pipe path over handle-only BRep edges, open or closed.
fn pipe_path(closed: bool) -> cw_features::loft::Path {
    use cw_features::loft::{Path, PathEntity};
    Path::from_entities_closed(
        vec![
            PathEntity::BRepEdge(cw_topology::EdgeId::new(0)),
            PathEntity::BRepEdge(cw_topology::EdgeId::new(1)),
        ],
        closed,
    )
}

/// A fresh pipe input reads Circular before any setter; the feature reads
/// Circular; a direct-design pipe's section type fails with code 2.
#[test]
fn pipe_section_type_defaults_to_circular() {
    use cw_features::pipe::{PipeFeatureInput, PipeFeatures, PipeSectionTypes};
    use cw_features::{Component, add_pipe};

    let mut input = PipeFeatureInput::new();
    assert_eq!(input.section_type(), PipeSectionTypes::Circular);
    let mut comp = Component::new();
    add_pipe(&mut comp, &mut input).unwrap();
    assert_eq!(
        PipeFeatures::new(&comp).item(0).unwrap().section_type(),
        Ok(PipeSectionTypes::Circular)
    );
    let mut direct = Component::new_direct();
    add_pipe(&mut direct, &mut PipeFeatureInput::new()).unwrap();
    assert_eq!(
        PipeFeatures::new(&direct)
            .item(0)
            .unwrap()
            .section_type()
            .unwrap_err()
            .code(),
        FeatureErrorCode::InternalValidationError
    );
}

/// An open-path pipe reads no distanceTwo and distanceOne "1". On a closed
/// path distanceTwo is the second fraction when the two cover at most the
/// whole path (0.3 and 0.4 give 0.4), else 0 (0.8 and 0.5).
#[test]
fn pipe_distance_two_follows_the_path() {
    use cw_features::pipe::{PipeFeatureInput, PipeFeatures};
    use cw_features::{Component, add_pipe};

    let ctx = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    let mut comp = Component::new();
    let mut open = PipeFeatureInput::new();
    open.set_path(pipe_path(false));
    add_pipe(&mut comp, &mut open).unwrap();
    let pipe = PipeFeatures::new(&comp).item(0).unwrap();
    assert!(pipe.distance_two().is_none());
    assert_eq!(pipe.distance_one().unwrap().expression(), "1");

    for (index, (one, two, expected)) in [(0.3, 0.4, 0.4), (0.8, 0.5, 0.0)].into_iter().enumerate()
    {
        let mut closed = PipeFeatureInput::new();
        closed.set_path(pipe_path(true));
        closed.set_distance_one(ValueInput::Real(one)).unwrap();
        closed.set_distance_two(ValueInput::Real(two)).unwrap();
        add_pipe(&mut comp, &mut closed).unwrap();
        let pipe = PipeFeatures::new(&comp).item(index + 1).unwrap();
        let value = pipe.distance_two().unwrap().value(&ctx).unwrap();
        assert!((value - expected).abs() < 1e-12);
        let value = pipe.distance_one().unwrap().value(&ctx).unwrap();
        assert!((value - one).abs() < 1e-12);
    }
}

/// Unset and empty participant bodies read the same empty list once rolled
/// back; before the roll-back the read fails with code 3.
#[test]
fn pipe_participant_bodies_read_empty_and_gated() {
    use cw_features::pipe::{PipeFeatureInput, PipeFeatures};
    use cw_features::{Component, add_pipe};

    let mut comp = Component::new();
    let mut unset = PipeFeatureInput::new();
    let id1 = add_pipe(&mut comp, &mut unset).unwrap();
    let mut empty = PipeFeatureInput::new();
    empty.set_participant_bodies(vec![]);
    let id2 = add_pipe(&mut comp, &mut empty).unwrap();
    assert_eq!(
        PipeFeatures::new(&comp)
            .item(0)
            .unwrap()
            .participant_bodies()
            .unwrap_err()
            .code(),
        FeatureErrorCode::BadApiCallError
    );
    comp.roll_to(id1).unwrap();
    assert!(
        PipeFeatures::new(&comp)
            .item(0)
            .unwrap()
            .participant_bodies()
            .unwrap()
            .is_empty()
    );
    comp.roll_to(id2).unwrap();
    assert!(
        PipeFeatures::new(&comp)
            .item(1)
            .unwrap()
            .participant_bodies()
            .unwrap()
            .is_empty()
    );
}

/// Pipes take the "FeaturePipe" name key: Pipe1, Pipe2.
#[test]
fn pipe_default_names_count_up() {
    use cw_features::pipe::PipeFeatureInput;
    use cw_features::{Component, FeatureClass, add_pipe};

    assert_eq!(FeatureClass::Pipe.default_name_key(), "FeaturePipe");
    let mut comp = Component::new();
    let first = add_pipe(&mut comp, &mut PipeFeatureInput::new()).unwrap();
    let second = add_pipe(&mut comp, &mut PipeFeatureInput::new()).unwrap();
    assert_eq!(comp.feature(first).unwrap().name(), "Pipe1");
    assert_eq!(comp.feature(second).unwrap().name(), "Pipe2");
}

/// A sweep input's distanceTwo is 1.0 whatever the path; a sweep on a path
/// that starts at the profile reads no distanceTwo and distanceOne "1".
#[test]
fn sweep_distance_two_on_a_one_sided_path() {
    use cw_features::sweep::{SweepFeatureInput, SweepFeatures};
    use cw_features::{Component, add_sweep};

    let mut input = SweepFeatureInput::new();
    assert_eq!(input.distance_two().as_real(), Some(1.0));
    input.set_path(pipe_path(true));
    assert_eq!(input.distance_two().as_real(), Some(1.0));
    let mut comp = Component::new();
    add_sweep(&mut comp, &mut input).unwrap();
    let sweep = SweepFeatures::new(&comp).item(0).unwrap();
    assert!(sweep.distance_two().is_none());
    assert_eq!(sweep.distance_one().unwrap().expression(), "1");
}

/// The direction flag starts true and a sweep without a guide rail keeps it;
/// the feature reads it without a roll-back.
#[test]
fn sweep_direction_flipped_defaults_to_true() {
    use cw_features::sweep::{SweepFeatureInput, SweepFeatures};
    use cw_features::{Component, add_sweep};

    let mut input = SweepFeatureInput::new();
    assert!(input.is_direction_flipped());
    let mut comp = Component::new();
    add_sweep(&mut comp, &mut input).unwrap();
    assert!(
        SweepFeatures::new(&comp)
            .item(0)
            .unwrap()
            .is_direction_flipped()
            .unwrap()
    );
}

/// Sweeps take the "FeatureSweep" name key: Sweep1.
#[test]
fn sweep_default_name_key() {
    use cw_features::sweep::SweepFeatureInput;
    use cw_features::{Component, FeatureClass, add_sweep};

    assert_eq!(FeatureClass::Sweep.default_name_key(), "FeatureSweep");
    let mut comp = Component::new();
    let mut input = SweepFeatureInput::new();
    let id = add_sweep(&mut comp, &mut input).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "Sweep1");
}

/// A pipe creates AlongDistance, AgainstDistance, SectionSize and
/// SectionThickness; a sweep AlongDistance, AgainstDistance,
/// AlongRailDistance, AgainstRailDistance, TwistAngle and TaperAngle. A
/// pipe's distanceOne is AgainstDistance and an open pipe has no distanceTwo;
/// a sweep's distanceOne is AlongDistance.
#[test]
fn pipe_and_sweep_parameter_roles() {
    use cw_features::pipe::{PipeFeatureInput, PipeFeatures};
    use cw_features::sweep::{SweepFeatureInput, SweepFeatures};
    use cw_features::{Component, add_pipe, add_sweep};

    let mut comp = Component::new();
    let mut pipe_input = PipeFeatureInput::new();
    pipe_input.set_path(pipe_path(false));
    let pipe_id = add_pipe(&mut comp, &mut pipe_input).unwrap();
    let sweep_id = add_sweep(&mut comp, &mut SweepFeatureInput::new()).unwrap();
    let roles = |id| -> Vec<&'static str> {
        comp.feature(id)
            .unwrap()
            .parameters()
            .iter()
            .map(|p| comp.param(*p).unwrap().role())
            .collect()
    };
    assert_eq!(
        roles(pipe_id),
        [
            "AlongDistance",
            "AgainstDistance",
            "SectionSize",
            "SectionThickness"
        ]
    );
    assert_eq!(
        roles(sweep_id),
        [
            "AlongDistance",
            "AgainstDistance",
            "AlongRailDistance",
            "AgainstRailDistance",
            "TwistAngle",
            "TaperAngle"
        ]
    );
    let pipe = PipeFeatures::new(&comp).item(0).unwrap();
    assert_eq!(pipe.distance_one().unwrap().role(), "AgainstDistance");
    assert!(pipe.distance_two().is_none());
    let sweep = SweepFeatures::new(&comp).item(0).unwrap();
    assert_eq!(sweep.distance_one().unwrap().role(), "AlongDistance");
    assert_eq!(sweep.twist_angle().unwrap().expression(), "0");
}

/// A split body takes the "FeatureSplit" key and is named Split1; a split
/// face takes "FeatureSplitFace" and is named SplitFace1.
#[test]
fn split_default_name_keys() {
    use cw_features::split::{SplitBodyFeatures, SplitFaceFeatures, SplitTool, SplitToolSource};
    use cw_features::{Component, FeatureClass, add_split_body, add_split_face};
    use cw_topology::{BodyId, FaceId};

    assert_eq!(FeatureClass::SplitBody.default_name_key(), "FeatureSplit");
    assert_eq!(
        FeatureClass::SplitFace.default_name_key(),
        "FeatureSplitFace"
    );
    let mut comp = Component::new();
    let tool = SplitToolSource::Entity(SplitTool::BRepBody(BodyId::new(1)));
    let mut body_input = SplitBodyFeatures::create_input(vec![BodyId::new(0)], tool.clone(), false);
    let body_id = add_split_body(&mut comp, &mut body_input).unwrap();
    assert_eq!(comp.feature(body_id).unwrap().name(), "Split1");
    let mut face_input = SplitFaceFeatures::create_input(vec![FaceId::new(0)], tool, false);
    let face_id = add_split_face(&mut comp, &mut face_input).unwrap();
    assert_eq!(comp.feature(face_id).unwrap().name(), "SplitFace1");
}

/// The `splittingTool` getters of both split classes fail with code 3
/// outside the roll-back and read through with the marker before the
/// feature.
#[test]
fn split_splitting_tool_getters_are_gated() {
    use cw_features::split::{SplitBodyFeatures, SplitFaceFeatures, SplitTool, SplitToolSource};
    use cw_features::{Component, add_split_body, add_split_face};
    use cw_topology::{BodyId, FaceId};

    let mut comp = Component::new();
    let tool = SplitToolSource::Entity(SplitTool::BRepBody(BodyId::new(1)));
    let mut body_input = SplitBodyFeatures::create_input(vec![BodyId::new(0)], tool.clone(), false);
    let body_id = add_split_body(&mut comp, &mut body_input).unwrap();
    assert_eq!(
        SplitBodyFeatures::new(&comp)
            .item(0)
            .unwrap()
            .splitting_tool()
            .unwrap_err()
            .code(),
        FeatureErrorCode::BadApiCallError
    );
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
    assert_eq!(
        SplitFaceFeatures::new(&face_comp)
            .item(0)
            .unwrap()
            .splitting_tool()
            .unwrap_err()
            .code(),
        FeatureErrorCode::BadApiCallError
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

/// An empty collection splitting tool fails split face `add` with code 3 and
/// creates nothing; the single-entity form still works.
#[test]
fn split_face_empty_tool_collection_fails_with_code_3() {
    use cw_features::split::{SplitFaceFeatures, SplitToolSource};
    use cw_features::{Component, FeatureErrorCode, add_split_face};
    use cw_topology::{BodyId, FaceId};

    let mut comp = Component::new();
    let tool = SplitToolSource::Collection(Vec::new());
    let mut input = SplitFaceFeatures::create_input(vec![FaceId::new(0)], tool, false);
    let err = add_split_face(&mut comp, &mut input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(SplitFaceFeatures::new(&comp).count(), 0);
    let mut input = SplitFaceFeatures::create_input(
        vec![FaceId::new(0)],
        SplitToolSource::Entity(cw_features::split::SplitTool::BRepBody(BodyId::new(1))),
        false,
    );
    add_split_face(&mut comp, &mut input).unwrap();
}

/// The along-vector direction setter takes any non-null direction; `add`
/// rejects a circular edge and a cylindrical face with code 3, and accepts a
/// straight edge, a planar face, an axis and a plane, whose direction reads
/// back.
#[test]
fn split_face_direction_must_be_straight_or_flat() {
    use cw_features::split::{
        SplitFaceDirection, SplitFaceFeatures, SplitFaceSplitTypes, SplitTool, SplitToolSource,
    };
    use cw_features::{Component, add_split_face};
    use cw_topology::{BodyId, FaceId};

    let manager = cw_brep::TemporaryBRepManager::get();
    let cylinder = manager
        .create_cylinder_or_cone(
            Point3::new(0.0, 0.0, 0.0),
            1.0,
            Point3::new(0.0, 0.0, 2.0),
            1.0,
        )
        .unwrap();
    let obb = cw_brep::OrientedBoundingBox3D::create(
        Point3::new(10.0, 0.0, 0.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        1.0,
        1.0,
        1.0,
    )
    .unwrap();
    let cube = manager.create_box(&obb).unwrap();
    // Each body numbers its entities from zero, so each body is registered
    // in a component of its own.
    let circular_edge = cylinder
        .edges()
        .into_iter()
        .find(|e| {
            !matches!(
                cylinder.edge(*e).unwrap().curve,
                Some(cw_geom::Curve3D::Line(_))
            )
        })
        .expect("the cylinder has a circular edge");
    let cylinder_face = cylinder
        .faces()
        .into_iter()
        .find(|f| {
            matches!(
                cylinder.face(*f).unwrap().surface,
                cw_geom::Surface::Cylinder(_)
            )
        })
        .expect("the cylinder has a cylindrical face");
    let straight_edge = cube.edges()[0];
    let planar_face = cube.faces()[0];
    assert!(matches!(
        cube.edge(straight_edge).unwrap().curve,
        Some(cw_geom::Curve3D::Line(_))
    ));

    // The tool body is not registered: the split itself is not computed,
    // only the direction rule is under test.
    let input_with = |direction: SplitFaceDirection| {
        let mut input = SplitFaceFeatures::create_input(
            vec![FaceId::new(0)],
            SplitToolSource::Entity(SplitTool::BRepBody(BodyId::new(7))),
            false,
        );
        // The setter takes any non-null direction.
        input.set_along_vector_split_type(direction).unwrap();
        input
    };

    let mut comp = Component::new();
    comp.register_body_geometry(BodyId::new(1), cylinder);
    for bad in [
        SplitFaceDirection::BRepEdge(circular_edge),
        SplitFaceDirection::BRepFace(cylinder_face),
    ] {
        let err = add_split_face(&mut comp, &mut input_with(bad)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }
    assert_eq!(SplitFaceFeatures::new(&comp).count(), 0);

    let good = [
        SplitFaceDirection::BRepEdge(straight_edge),
        SplitFaceDirection::BRepFace(planar_face),
        SplitFaceDirection::ConstructionAxis(cw_features::sweep::ConstructionAxisId::new(2)),
        SplitFaceDirection::ConstructionPlane(cw_features::PlaneId::new(0)),
    ];
    for direction in good {
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(1), cube.clone());
        let id = add_split_face(&mut comp, &mut input_with(direction)).unwrap();
        comp.roll_to(id).unwrap();
        let feature = SplitFaceFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.split_type(),
            Some(SplitFaceSplitTypes::AlongVectorSplitType)
        );
        assert_eq!(feature.direction_entity(), Some(&direction));
    }
}

/// `createInput` accepts an empty tool collection; `add` fails with code 3
/// and creates no combine.
#[test]
fn combine_empty_tool_collection_fails_add_with_code_3() {
    use cw_features::combine::CombineFeatures;
    use cw_features::{Component, add_combine};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let mut input = CombineFeatures::create_input(BodyId::new(0), Vec::new());
    assert!(input.tool_bodies().is_empty());
    let err = add_combine(&mut comp, &mut input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(CombineFeatures::new(&comp).count(), 0);
}

/// A combine with a target base feature checks it first: not a base feature
/// or not in edit is code 3; inside the edit the combine runs as a direct
/// operation and creates no timeline feature. `isNewComponent` is never
/// checked.
#[test]
fn combine_target_base_feature_and_new_component() {
    use cw_features::base_feature::BaseFeature;
    use cw_features::combine::CombineFeatures;
    use cw_features::{Component, add_base_feature, add_combine};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let bf = add_base_feature(&mut comp).unwrap();
    let mut input = CombineFeatures::create_input(BodyId::new(0), vec![BodyId::new(1)]);
    input.set_is_new_component(true);
    input.set_target_base_feature(Some(bf));
    let err = add_combine(&mut comp, &mut input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(CombineFeatures::new(&comp).count(), 0);

    assert!(BaseFeature::start_edit(&mut comp, bf));
    assert_eq!(add_combine(&mut comp, &mut input).unwrap(), None);
    assert_eq!(CombineFeatures::new(&comp).count(), 0);
    BaseFeature::finish_edit(&mut comp, bf);

    let mut extrude_like = CombineFeatures::create_input(BodyId::new(0), vec![BodyId::new(1)]);
    let other = add_combine(&mut comp, &mut extrude_like).unwrap().unwrap();
    input.set_target_base_feature(Some(other));
    let err = add_combine(&mut comp, &mut input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    input.set_target_base_feature(None);
    let id = add_combine(&mut comp, &mut input).unwrap().unwrap();
    let feature = CombineFeatures::new(&comp)
        .item_by_name(comp.feature(id).unwrap().name())
        .unwrap();
    assert_eq!(feature.is_new_component(), Some(true));
}
/// CF-76: the loft family has no compute seam — `LoftFeatures::add` records
/// the settled state but the compute layer models no loft;
/// the handle-only state cannot resolve the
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
/// profile state but the compute layer models neither family;
/// the handle-only path carries no geometry.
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
/// the handle-only tools carry no geometry.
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

/// CF-79: split and combine compute on registered bodies, checked against
/// the reference results: the 4 × 4 × 2 box split by the YZ plane leaves two
/// 16 cm³ halves (40 cm², 6/12/8 each, the x < 0 half keeping the body), and
/// the box joined with the [0, 4] × [−1, 1] × [0, 1] block is one 36 cm³ body
/// of 76 cm² with 10 faces, 24 edges and 16 vertices, the tool consumed.
#[test]
fn split_and_combine_compute() {
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_features::body_ops::{extent, measure};
    use cw_features::combine::CombineFeatures;
    use cw_features::extent::PlaneId;
    use cw_features::split::{SplitBodyFeatures, SplitTool, SplitToolSource};
    use cw_features::{add_combine, add_split_body};
    use cw_topology::BodyId;

    let block = |lo: [f64; 3], hi: [f64; 3]| {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(
                0.5 * (lo[0] + hi[0]),
                0.5 * (lo[1] + hi[1]),
                0.5 * (lo[2] + hi[2]),
            ),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            hi[0] - lo[0],
            hi[1] - lo[1],
            hi[2] - lo[2],
        )
        .unwrap();
        TemporaryBRepManager::get().create_box(&obb).unwrap()
    };

    let mut comp = Component::new();
    comp.register_body_geometry(BodyId::new(0), block([-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]));
    comp.register_plane_geometry(
        PlaneId::new(1),
        cw_geom::Plane::create(Point3::ORIGIN, Vector3::new(1.0, 0.0, 0.0)).unwrap(),
    );
    let tool = SplitToolSource::Entity(SplitTool::ConstructionPlane(PlaneId::new(1)));
    let mut split_input = SplitBodyFeatures::create_input(vec![BodyId::new(0)], tool, true);
    let split_id = add_split_body(&mut comp, &mut split_input).unwrap();
    assert!(comp.computed(split_id).is_some());
    let pieces = comp.resolved_body_geometries();
    assert_eq!(pieces.len(), 2);
    assert_eq!(pieces[0].0, BodyId::new(0));
    assert!(extent(pieces[0].1).1.x.abs() < 1e-12, "the x < 0 half");
    for (_, piece) in pieces {
        let m = measure(piece).unwrap();
        assert!((m.volume - 16.0).abs() < 1e-9 && (m.area - 40.0).abs() < 1e-9);
        assert_eq!([m.faces, m.edges, m.vertices], [6, 12, 8]);
    }

    let mut comp = Component::new();
    comp.register_body_geometry(BodyId::new(0), block([-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]));
    comp.register_body_geometry(BodyId::new(1), block([0.0, -1.0, 0.0], [4.0, 1.0, 1.0]));
    let mut combine_input = CombineFeatures::create_input(BodyId::new(0), vec![BodyId::new(1)]);
    let combine_id = add_combine(&mut comp, &mut combine_input).unwrap().unwrap();
    assert!(comp.computed(combine_id).is_some());
    let bodies = comp.resolved_body_geometries();
    assert_eq!(bodies.len(), 1);
    let m = measure(bodies[0].1).unwrap();
    assert!((m.volume - 36.0).abs() < 1e-9 && (m.area - 76.0).abs() < 1e-9);
    assert_eq!([m.faces, m.edges, m.vertices], [10, 24, 16]);
}

/// Combine `itemByName`: the first exact, case-sensitive match in collection
/// order; an unknown name is None without an error; a direct design is always None.
#[test]
fn combine_item_by_name() {
    use cw_features::combine::CombineFeatures;
    use cw_features::{Component, add_combine};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let mut input = CombineFeatures::create_input(BodyId::new(0), vec![BodyId::new(1)]);
    let id = add_combine(&mut comp, &mut input).unwrap().unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "Combine1");
    let combines = CombineFeatures::new(&comp);
    assert_eq!(combines.item_by_name("Combine1").map(|f| f.id()), Some(id));
    assert!(combines.item_by_name("Combine2").is_none());
    assert!(combines.item_by_name("").is_none());
    assert!(combines.item_by_name("combine1").is_none());
    // A direct design skips the walk: always None.
    let mut direct = Component::new_direct();
    let mut input = CombineFeatures::create_input(BodyId::new(0), vec![BodyId::new(1)]);
    let _ = add_combine(&mut direct, &mut input);
    assert!(
        CombineFeatures::new(&direct)
            .item_by_name("Combine1")
            .is_none()
    );
}

fn circular_input(
    quantity: ValueInput,
) -> cw_features::circular_pattern::CircularPatternFeatureInput {
    use cw_features::circular_pattern::{
        CircularPatternEntity, CircularPatternFeatures, PatternAxis,
    };
    use cw_topology::{BodyId, EdgeId};

    let mut input = CircularPatternFeatures::create_input(
        vec![CircularPatternEntity::BRepBody(BodyId::new(0))],
        PatternAxis::BRepEdge(EdgeId::new(1)),
    )
    .unwrap();
    input.set_quantity(quantity).unwrap();
    input
}

/// The circular pattern allocates `countU` (unitless), then `TotalAngle`.
#[test]
fn circular_pattern_role_order() {
    use cw_features::{Component, add_circular_pattern};

    let mut comp = Component::new();
    let id = add_circular_pattern(&mut comp, &circular_input(ValueInput::Real(3.0))).unwrap();
    let roles: Vec<&str> = comp
        .feature(id)
        .unwrap()
        .parameters()
        .iter()
        .filter_map(|pid| comp.param(*pid))
        .map(ModelParameter::role)
        .collect();
    assert_eq!(roles, vec!["countU", "TotalAngle"]);
    assert_eq!(role_units("countU"), "");
    assert_eq!(role_units("TotalAngle"), "rad");
}

/// The quantity rounds half away from zero, real or expression; an invalid
/// expression fails the add with code 3.
#[test]
fn circular_pattern_quantity_rounding() {
    use cw_features::circular_pattern::{CircularPatternFeatures, compute_circular_pattern};
    use cw_features::{Component, add_circular_pattern};

    for (quantity, expected) in [
        (ValueInput::Expression("3.7".to_owned()), 4),
        (ValueInput::Real(3.7), 4),
        (ValueInput::Real(2.5), 3),
        (ValueInput::Real(3.2), 3),
        (ValueInput::Real(-2.5), -3),
    ] {
        let mut comp = Component::new();
        let id = add_circular_pattern(&mut comp, &circular_input(quantity)).unwrap();
        assert_eq!(
            comp.circular_pattern_state(id).unwrap().quantity(),
            expected
        );
        if expected < 0 {
            let err = compute_circular_pattern(&comp, id, 300).unwrap_err();
            assert!(matches!(
                err,
                FeatureError::ClassSpecificError("InvalidPatternCount")
            ));
        }
    }
    // The parametric countU keeps the expression text and stores the integer.
    let mut comp = Component::new();
    let id = add_circular_pattern(
        &mut comp,
        &circular_input(ValueInput::Expression("3.7".to_owned())),
    )
    .unwrap();
    let count = CircularPatternFeatures::new(&comp)
        .item(0)
        .unwrap()
        .quantity_param()
        .unwrap();
    assert_eq!(count.expression(), "3.7");
    assert_eq!(comp.circular_pattern_state(id).unwrap().quantity(), 4);
    // An expression that does not evaluate: code 3, no feature.
    let mut comp = Component::new();
    let err = add_circular_pattern(
        &mut comp,
        &circular_input(ValueInput::Expression("3 +".to_owned())),
    )
    .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(CircularPatternFeatures::new(&comp).count(), 0);
}

/// Count 1 gives the original alone; count 0 gives no elements. Neither is an
/// error.
#[test]
fn circular_pattern_count_zero_and_one() {
    use cw_features::circular_pattern::{CircularPatternFeatures, compute_circular_pattern};
    use cw_features::{Component, add_circular_pattern};

    let mut comp = Component::new();
    let id = add_circular_pattern(&mut comp, &circular_input(ValueInput::Real(1.0))).unwrap();
    let compute = compute_circular_pattern(&comp, id, 300).unwrap();
    assert_eq!(compute.quantity, 1);
    assert_eq!(compute.element_angles.iter().collect::<Vec<_>>(), vec![0.0]);

    let mut input = circular_input(ValueInput::Real(1.0));
    input
        .set_total_angle(ValueInput::Real(std::f64::consts::FRAC_PI_2))
        .unwrap();
    let id = add_circular_pattern(&mut comp, &input).unwrap();
    let compute = compute_circular_pattern(&comp, id, 300).unwrap();
    assert_eq!(compute.element_angles.get(0), Some(0.0));

    let id0 = add_circular_pattern(&mut comp, &circular_input(ValueInput::Real(0.0))).unwrap();
    let compute = compute_circular_pattern(&comp, id0, 300).unwrap();
    assert!(compute.element_angles.is_empty());

    let features = CircularPatternFeatures::new(&comp);
    let one = features.item(0).unwrap();
    assert_eq!(one.pattern_elements().unwrap().count(), 1);
    let zero = features.item(2).unwrap();
    assert_eq!(zero.pattern_elements().unwrap().count(), 0);
}

/// `resultFeatures` is null for a parametric pattern and a (possibly empty)
/// collection for a direct one.
#[test]
fn circular_pattern_result_features() {
    use cw_features::circular_pattern::CircularPatternFeatures;
    use cw_features::{Component, add_circular_pattern};

    let mut comp = Component::new();
    add_circular_pattern(&mut comp, &circular_input(ValueInput::Real(3.0))).unwrap();
    let features = CircularPatternFeatures::new(&comp);
    assert!(features.item(0).unwrap().result_features().is_none());

    let mut direct = Component::new_direct();
    add_circular_pattern(&mut direct, &circular_input(ValueInput::Real(3.0))).unwrap();
    let features = CircularPatternFeatures::new(&direct);
    assert_eq!(features.item(0).unwrap().result_features(), Some(vec![]));
}

/// An empty entity collection is accepted by the input and refused by the add
/// with code 2, before the quantity is evaluated.
#[test]
fn circular_pattern_empty_entity_collection() {
    use cw_features::circular_pattern::{CircularPatternFeatures, PatternAxis};
    use cw_features::{Component, add_circular_pattern};
    use cw_topology::EdgeId;

    let axis = PatternAxis::BRepEdge(EdgeId::new(0));
    let mut input = CircularPatternFeatures::create_input(Vec::new(), axis).unwrap();
    let mut comp = Component::new();
    let err = add_circular_pattern(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    input
        .set_quantity(ValueInput::Expression("3 +".to_owned()))
        .unwrap();
    let err = add_circular_pattern(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(CircularPatternFeatures::new(&comp).count(), 0);
    let err = CircularPatternFeatures::create_input_raw(Some(vec![]), None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

fn draft_input() -> cw_features::draft::DraftFeatureInput {
    use cw_features::draft::{DraftFeatures, DraftPlane};
    use cw_topology::FaceId;

    DraftFeatures::create_input(
        vec![FaceId::new(0)],
        DraftPlane::BRepFace(FaceId::new(1)),
        true,
    )
}

/// The draft angle setters return true on success, on the input and on the
/// rolled-back feature; a null angle fails before the roll-back gate.
#[test]
fn draft_angle_setter_success_return() {
    use cw_features::draft::DraftFeature;
    use cw_features::{Component, add_draft};

    let mut comp = Component::new();
    let mut input = draft_input();
    assert!(
        input
            .set_single_angle(false, Some(ValueInput::Real(0.5)))
            .unwrap()
    );
    assert!(
        input
            .set_two_angles(Some(ValueInput::Real(0.3)), Some(ValueInput::Real(0.7)))
            .unwrap()
    );
    let id = add_draft(&mut comp, &input).unwrap();
    let err = DraftFeature::set_single_angle(&mut comp, id, false, None).unwrap_err();
    assert!(matches!(err, FeatureError::NullArgument("angle")));
    comp.roll_to(id).unwrap();
    assert!(
        DraftFeature::set_single_angle(&mut comp, id, false, Some(ValueInput::Real(0.5))).unwrap()
    );
    assert!(
        DraftFeature::set_two_angles(
            &mut comp,
            id,
            Some(ValueInput::Real(0.1)),
            Some(ValueInput::Real(0.2))
        )
        .unwrap()
    );
}

/// Every draft gets `Angle1` and `Angle2`, even without any angle.
#[test]
fn draft_role_params_without_angle() {
    use cw_features::draft::DraftFeatures;
    use cw_features::{Component, add_draft};

    let mut comp = Component::new();
    add_draft(&mut comp, &draft_input()).unwrap();
    let feature = DraftFeatures::new(&comp).item(0).unwrap();
    let roles: Vec<&str> = feature
        .feature()
        .unwrap()
        .parameters()
        .iter()
        .filter_map(|pid| comp.param(*pid))
        .map(ModelParameter::role)
        .collect();
    assert_eq!(roles, vec!["Angle1", "Angle2"]);
}

/// A draft without an angle is one-sided and succeeds; an angle beyond a
/// quarter turn fails add with code 2 and creates nothing.
#[test]
fn draft_add_angle_rules() {
    use cw_features::draft::{DraftFeatures, DraftRequestSides};
    use cw_features::{Component, ExtentKindData, add_draft};

    let mut comp = Component::new();
    add_draft(&mut comp, &draft_input()).unwrap();
    let feature = DraftFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.request_sides(), Some(DraftRequestSides::OneSide));
    match feature.draft_definition().unwrap().kind() {
        ExtentKindData::Angle { symmetric, .. } => assert!(!symmetric),
        other => panic!("expected Angle, got {other:?}"),
    }

    let mut comp = Component::new();
    let mut input = draft_input();
    input
        .set_single_angle(false, Some(ValueInput::Real(1.6)))
        .unwrap();
    let err = add_draft(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(DraftFeatures::new(&comp).count(), 0);
    input
        .set_single_angle(false, Some(ValueInput::Real(1.5)))
        .unwrap();
    assert!(add_draft(&mut comp, &input).is_ok());
    let mut input = draft_input();
    input
        .set_two_angles(Some(ValueInput::Real(0.1)), Some(ValueInput::Real(-1.6)))
        .unwrap();
    let err = add_draft(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
}

/// Any face is accepted as the pull plane; only a null plane fails.
#[test]
fn draft_accepts_any_face_as_plane() {
    use cw_features::draft::{DraftFeatures, DraftPlane};
    use cw_features::{Component, add_draft};
    use cw_topology::FaceId;

    let input = draft_input();
    assert_eq!(input.input_faces(), &[FaceId::new(0)][..]);
    assert_eq!(input.plane(), Some(DraftPlane::BRepFace(FaceId::new(1))));
    let mut comp = Component::new();
    add_draft(&mut comp, &input).unwrap();
    assert_eq!(DraftFeatures::new(&comp).count(), 1);
    let mut input = draft_input();
    let err = input.set_plane(None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// A small circular profile centred on `origin` with normal `normal`.
fn emboss_profile_at(origin: Point3, normal: Vector3) -> ProfileGeometry {
    ProfileGeometry {
        normal,
        origin,
        shape: ProfileShape::Circle {
            center: origin,
            radius: 0.25,
        },
    }
}

/// The emboss profiles must be co-planar with the first one: a parallel
/// normal of either sign and an origin on the first plane pass; an offset
/// plane or a tilted normal fails with code 3 and keeps the previous list.
/// An empty list fails with code 3 at every entry point, before the roll-back
/// gate of the feature setter.
#[test]
fn emboss_profiles_must_be_coplanar() {
    use cw_features::{EmbossFeature, EmbossFeatures, add_emboss};

    let mut comp = Component::new();
    let up = Vector3::new(0.0, 0.0, 1.0);
    let p1 = comp.add_profile(emboss_profile_at(Point3::ORIGIN, up));
    let beside = comp.add_profile(emboss_profile_at(Point3::new(5.0, 3.0, 0.0), up));
    let flipped = comp.add_profile(emboss_profile_at(
        Point3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 0.0, -1.0),
    ));
    let raised = comp.add_profile(emboss_profile_at(Point3::new(0.0, 0.0, 1.0), up));
    let tilted = comp.add_profile(emboss_profile_at(
        Point3::ORIGIN,
        Vector3::new(1.0, 0.0, 0.0),
    ));
    let faces = vec![cw_topology::FaceId::new(0)];
    let depth = ValueInput::Real(0.2);

    let mut input =
        EmbossFeatures::create_input(&comp, vec![p1, beside], faces.clone(), depth.clone())
            .unwrap();
    assert_eq!(input.profiles(), &[p1, beside][..]);
    assert!(
        EmbossFeatures::create_input(&comp, vec![p1, flipped], faces.clone(), depth.clone())
            .is_ok()
    );
    for bad in [raised, tilted] {
        let err = EmbossFeatures::create_input(&comp, vec![p1, bad], faces.clone(), depth.clone())
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = input.set_profiles(&comp, Some(vec![p1, bad])).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(input.profiles(), &[p1, beside][..]);
    }

    let err =
        EmbossFeatures::create_input(&comp, vec![], faces.clone(), depth.clone()).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = input.set_profiles(&comp, Some(vec![])).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(input.profiles(), &[p1, beside][..]);

    let id = add_emboss(&mut comp, &input).unwrap();
    // The marker is at the end, yet the empty list is reported, not the gate.
    let err = EmbossFeature::set_profiles(&mut comp, id, Some(vec![])).unwrap_err();
    assert!(matches!(err, FeatureError::InvalidArgument("profiles")));
    let err = EmbossFeature::set_profiles(&mut comp, id, Some(vec![p1])).unwrap_err();
    assert!(matches!(err, FeatureError::NotRolledBack));
    comp.roll_to(id).unwrap();
    let err = EmbossFeature::set_profiles(&mut comp, id, Some(vec![p1, raised])).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(
        EmbossFeatures::new(&comp).item(0).unwrap().profiles(),
        Some(&[p1, beside][..])
    );
    EmbossFeature::set_profiles(&mut comp, id, Some(vec![p1, flipped])).unwrap();
    assert_eq!(
        EmbossFeatures::new(&comp).item(0).unwrap().profiles(),
        Some(&[p1, flipped][..])
    );
}

/// The emboss input faces must all be faces of the first face's body and form
/// one edge-connected set: the top and a side of the box pass; the top and the
/// bottom, a face that the box does not hold, or an empty list fail with
/// code 3.
#[test]
fn emboss_input_faces_are_one_connected_set_on_one_body() {
    use cw_features::EmbossFeatures;

    let mut comp = blend_box();
    let p = comp.add_profile(emboss_profile_at(
        Point3::new(0.0, 0.0, 2.0),
        Vector3::new(0.0, 0.0, 1.0),
    ));
    let (top, bottom, front) = (top_face(&comp), bottom_face(&comp), front_face(&comp));
    let elsewhere = cw_topology::FaceId::new(40);
    let depth = ValueInput::Real(0.2);

    let input =
        EmbossFeatures::create_input(&comp, vec![p], vec![top, front], depth.clone()).unwrap();
    assert_eq!(input.input_faces(), &[top, front][..]);
    for bad in [vec![top, bottom], vec![top, elsewhere], vec![]] {
        let err = EmbossFeatures::create_input(&comp, vec![p], bad, depth.clone()).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("inputFaces")));
    }
    // Without the tangent chain the box faces still meet only at sharp edges.
    let mut input = cw_features::EmbossFeatureInput::new();
    input.set_is_tangent_chain(false);
    let err = input
        .set_input_faces(&comp, Some(vec![top, bottom]))
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert!(input.input_faces().is_empty());
}

/// A parametric emboss is created with its four role parameters whatever its
/// geometry; a profile that misses every input face leaves an error on its
/// health. On a direct design the same input fails `add` with code 3 and
/// creates nothing.
#[test]
fn emboss_profile_that_misses_the_faces_fails_direct_add() {
    use cw_features::emboss::EMBOSS_NOT_PLACED;
    use cw_features::feature::FeatureHealthState;
    use cw_features::{EmbossFeatures, add_emboss};

    let up = Vector3::new(0.0, 0.0, 1.0);
    let mut comp = blend_box();
    let on_top = comp.add_profile(emboss_profile_at(Point3::new(0.2, 0.3, 2.0), up));
    let off_box = comp.add_profile(emboss_profile_at(Point3::new(10.0, 0.0, 2.0), up));
    let top = top_face(&comp);
    let good = EmbossFeatures::create_input(&comp, vec![on_top], vec![top], ValueInput::Real(0.2))
        .unwrap();
    let missing =
        EmbossFeatures::create_input(&comp, vec![off_box], vec![top], ValueInput::Real(0.2))
            .unwrap();

    let id = add_emboss(&mut comp, &good).unwrap();
    let feature = comp.feature(id).unwrap();
    assert_eq!(feature.parameters().len(), 4);
    assert_eq!(
        feature.health_state(),
        FeatureHealthState::HealthyFeatureHealthState
    );
    let id = add_emboss(&mut comp, &missing).unwrap();
    assert_eq!(EmbossFeatures::new(&comp).count(), 2);
    let feature = comp.feature(id).unwrap();
    assert_eq!(
        feature.health_state(),
        FeatureHealthState::ErrorFeatureHealthState
    );
    assert_eq!(feature.error_or_warning_message(), EMBOSS_NOT_PLACED);

    let mut direct = Component::new_direct();
    let obb = cw_brep::OrientedBoundingBox3D::create(
        Point3::ORIGIN,
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        2.0,
        3.0,
        4.0,
    )
    .unwrap();
    let body = cw_brep::TemporaryBRepManager::get()
        .create_box(&obb)
        .unwrap();
    direct.register_body_geometry(cw_topology::BodyId::new(1), body);
    let on_top = direct.add_profile(emboss_profile_at(Point3::new(0.2, 0.3, 2.0), up));
    let off_box = direct.add_profile(emboss_profile_at(Point3::new(10.0, 0.0, 2.0), up));
    let good =
        EmbossFeatures::create_input(&direct, vec![on_top], vec![top], ValueInput::Real(0.2))
            .unwrap();
    let missing =
        EmbossFeatures::create_input(&direct, vec![off_box], vec![top], ValueInput::Real(0.2))
            .unwrap();
    let err = add_emboss(&mut direct, &missing).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(EmbossFeatures::new(&direct).count(), 0);
    assert!(add_emboss(&mut direct, &good).is_ok());
    assert_eq!(EmbossFeatures::new(&direct).count(), 1);
}

/// The blend box with its top face removed: an open body whose four top rim
/// edges are free and connect end to end. Returns the component and the rim
/// edges in an order that walks the rim.
fn open_box() -> (Component, Vec<cw_topology::EdgeId>) {
    let mut comp = blend_box();
    let top = top_face(&comp);
    let mut body = blend_body(&comp).clone();
    let rim: Vec<cw_topology::EdgeId> = {
        let topo = body.topology();
        let mut rim = Vec::new();
        for l in topo.face_loops(top) {
            for c in topo.loop_coedges(*l) {
                rim.push(topo.coedge(*c).unwrap().edge);
            }
        }
        rim
    };
    body.remove_faces(&[top]);
    comp.register_body_geometry(cw_topology::BodyId::new(1), body);
    (comp, rim)
}

/// An input without a distance cannot come from the API (`createInput` and
/// the setter reject a null distance with code 3 and keep the old value); if
/// it reaches `add`, `add` fails with code 2 and creates nothing.
#[test]
fn extend_add_without_distance_fails_with_code_2() {
    use cw_features::extend::{ExtendFeatureInput, ExtendFeatures, SurfaceExtendTypes};
    use cw_features::{Component, add_extend};
    use cw_topology::EdgeId;

    let mut comp = Component::new();
    let mut input = ExtendFeatureInput::new();
    input.set_edges(Some(vec![EdgeId::new(0)])).unwrap();
    let err = add_extend(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(ExtendFeatures::new(&comp).count(), 0);

    let mut input = ExtendFeatures::create_input(
        vec![EdgeId::new(0)],
        ValueInput::Real(0.3),
        SurfaceExtendTypes::NaturalSurfaceExtendType,
    );
    let err = input.set_distance(None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(input.distance(), Some(&ValueInput::Real(0.3)));
}

/// Every extend feature setter runs the roll-back gate before it checks its
/// argument; once rolled back, the argument checks report their own errors.
#[test]
fn extend_setters_run_the_gate_first() {
    use cw_features::extend::{ExtendFeature, ExtendFeatures, SurfaceExtendTypes};
    use cw_features::{Component, add_extend};
    use cw_topology::EdgeId;

    let mut comp = Component::new();
    let input = ExtendFeatures::create_input(
        vec![EdgeId::new(0)],
        ValueInput::Real(0.3),
        SurfaceExtendTypes::NaturalSurfaceExtendType,
    );
    let id = add_extend(&mut comp, &input).unwrap();
    let err = ExtendFeature::set_extend_type_raw(&mut comp, id, 3).unwrap_err();
    assert!(matches!(err, FeatureError::NotRolledBack));
    let err = ExtendFeature::set_extend_alignment_raw(&mut comp, id, 5).unwrap_err();
    assert!(matches!(err, FeatureError::NotRolledBack));
    let err = ExtendFeature::set_input_entities(&mut comp, id, None, true).unwrap_err();
    assert!(matches!(err, FeatureError::NotRolledBack));

    comp.roll_to(id).unwrap();
    let err = ExtendFeature::set_extend_type_raw(&mut comp, id, 3).unwrap_err();
    assert!(matches!(err, FeatureError::EnumOutOfRange("extendType")));
    let err = ExtendFeature::set_extend_alignment_raw(&mut comp, id, 5).unwrap_err();
    assert!(matches!(
        err,
        FeatureError::EnumOutOfRange("extendAlignment")
    ));
    let err = ExtendFeature::set_input_entities(&mut comp, id, None, true).unwrap_err();
    assert!(matches!(err, FeatureError::NullArgument("edges")));
}

/// `setInputEntities` returns true on success and stores the edges and the
/// chaining flag.
#[test]
fn extend_set_input_entities_returns_true() {
    use cw_features::extend::{ExtendFeature, ExtendFeatures, SurfaceExtendTypes};
    use cw_features::{Component, add_extend};
    use cw_topology::EdgeId;

    let mut comp = Component::new();
    let input = ExtendFeatures::create_input(
        vec![EdgeId::new(0)],
        ValueInput::Real(0.3),
        SurfaceExtendTypes::NaturalSurfaceExtendType,
    );
    let id = add_extend(&mut comp, &input).unwrap();
    comp.roll_to(id).unwrap();
    let ok = ExtendFeature::set_input_entities(
        &mut comp,
        id,
        Some(vec![EdgeId::new(0), EdgeId::new(1)]),
        true,
    )
    .unwrap();
    assert!(ok);
    let feature = ExtendFeatures::new(&comp).item(0).unwrap();
    assert_eq!(
        feature.edges().unwrap(),
        &[EdgeId::new(0), EdgeId::new(1)][..]
    );
    assert_eq!(feature.is_chaining_enabled(), Some(true));
}

/// `createInput` stores any edges and any distance sign. `add` fails with
/// code 2 for an empty edge list, and with code 3 for registered edges on two
/// bodies (chaining off), an edge that is not free, a non-positive Natural
/// distance, or Tangent edges that do not connect end to end. The free rim
/// edges of an open body extend with a positive Natural distance, and a
/// Perpendicular extend accepts a negative one.
#[test]
fn extend_edge_rules_run_at_add() {
    use cw_features::extend::{ExtendFeatures, SurfaceExtendTypes};
    use cw_features::{Component, add_extend};
    use cw_topology::EdgeId;

    let natural = SurfaceExtendTypes::NaturalSurfaceExtendType;
    let input = ExtendFeatures::create_input(vec![EdgeId::new(0)], ValueInput::Real(-0.3), natural);
    assert_eq!(input.edges(), &[EdgeId::new(0)][..]);
    assert_eq!(input.distance(), Some(&ValueInput::Real(-0.3)));

    let mut comp = Component::new();
    let input = ExtendFeatures::create_input(vec![], ValueInput::Real(0.3), natural);
    let err = add_extend(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(ExtendFeatures::new(&comp).count(), 0);

    // A closed box: its edges are not free.
    let mut closed = blend_box();
    let edge = vertical_edges(&closed)[0];
    let input = ExtendFeatures::create_input(vec![edge], ValueInput::Real(0.3), natural);
    let err = add_extend(&mut closed, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(ExtendFeatures::new(&closed).count(), 0);

    let (mut open, rim) = open_box();
    let elsewhere = EdgeId::new(90);
    let mut input =
        ExtendFeatures::create_input(vec![rim[0], elsewhere], ValueInput::Real(0.3), natural);
    input.set_is_chaining_enabled(false);
    let err = add_extend(&mut open, &input).unwrap_err();
    assert!(matches!(err, FeatureError::InvalidArgument("edges")));

    let input = ExtendFeatures::create_input(vec![rim[0]], ValueInput::Real(-0.3), natural);
    let err = add_extend(&mut open, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    let input = ExtendFeatures::create_input(
        vec![rim[0], rim[2]],
        ValueInput::Real(0.3),
        SurfaceExtendTypes::TangentSurfaceExtendType,
    );
    let err = add_extend(&mut open, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(ExtendFeatures::new(&open).count(), 0);

    let input = ExtendFeatures::create_input(vec![rim[0]], ValueInput::Real(0.3), natural);
    let r = add_extend(&mut open, &input);
    assert!(r.is_ok(), "{r:?}");
    // The natural extend kept rim[1]'s corners, so rim[0] no longer meets
    // it: the reference refuses a perpendicular extend of the two ("Input
    // coedges are not connected", code 3) for either sign.
    for d in [-0.3, 0.3] {
        let input = ExtendFeatures::create_input(
            vec![rim[0], rim[1]],
            ValueInput::Real(d),
            SurfaceExtendTypes::PerpendicularSurfaceExtendType,
        );
        let err = add_extend(&mut open, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }
    assert_eq!(ExtendFeatures::new(&open).count(), 1);
}

/// A parametric mirror of faces, bodies or features owns one
/// `mirrorStitchTolerance` length parameter holding the input's tolerance
/// (0.01 cm by default), with or without `isCombine`. A mirror of construction
/// geometry or of occurrences, and a mirror in a direct design, own no
/// parameter, and reading their stitch tolerance fails with code 2.
#[test]
fn mirror_stitch_tolerance_parameter_by_entity_kind() {
    use cw_features::mirror::{MirrorEntity, MirrorFeatures, MirrorPlane};
    use cw_topology::{BodyId, FaceId};

    let plane = MirrorPlane::BRepFace(FaceId::new(7));
    let mut comp = Component::new();
    let input = MirrorFeatures::create_input(vec![MirrorEntity::BRepFace(FaceId::new(0))], plane);
    assert!(!input.is_combine());
    cw_features::add_mirror(&mut comp, &input).unwrap();
    let feature = MirrorFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.feature().unwrap().parameters().len(), 1);
    let p = feature.stitch_tolerance().unwrap();
    assert_eq!(p.role(), "mirrorStitchTolerance");
    assert_eq!(role_units(p.role()), "cm");
    assert!(
        (p.value(&cw_units::UnitContext::for_system(
            cw_units::UnitSystem::CentimeterGram
        ))
        .unwrap()
            - 0.01)
            .abs()
            < 1e-12
    );

    let mut comp = Component::new();
    let mut input =
        MirrorFeatures::create_input(vec![MirrorEntity::BRepBody(BodyId::new(0))], plane);
    input.set_is_combine(true);
    input
        .set_stitch_tolerance(Some(ValueInput::Real(0.05)))
        .unwrap();
    cw_features::add_mirror(&mut comp, &input).unwrap();
    let feature = MirrorFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.feature().unwrap().parameters().len(), 1);
    let p = feature.stitch_tolerance().unwrap();
    assert!(
        (p.value(&cw_units::UnitContext::for_system(
            cw_units::UnitSystem::CentimeterGram
        ))
        .unwrap()
            - 0.05)
            .abs()
            < 1e-12
    );

    let mut comp = Component::new();
    let occurrence = comp.allocate_occurrence();
    for entity in [
        MirrorEntity::ConstructionPlane(cw_features::PlaneId::new(0)),
        MirrorEntity::Occurrence(occurrence),
    ] {
        let id = cw_features::add_mirror(
            &mut comp,
            &MirrorFeatures::create_input(vec![entity], plane),
        )
        .unwrap();
        assert!(comp.feature(id).unwrap().parameters().is_empty());
    }
    for i in 0..2 {
        let err = MirrorFeatures::new(&comp)
            .item(i)
            .unwrap()
            .stitch_tolerance()
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    }

    let mut direct = Component::new_direct();
    let input = MirrorFeatures::create_input(vec![MirrorEntity::BRepFace(FaceId::new(0))], plane);
    let id = cw_features::add_mirror(&mut direct, &input).unwrap();
    assert!(direct.feature(id).unwrap().parameters().is_empty());
    let err = MirrorFeatures::new(&direct)
        .item(0)
        .unwrap()
        .stitch_tolerance()
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
}

/// A mirror's default-name key is `FeatureMirrorPattern` and its display name
/// `Mirror`, so the first mirror is `Mirror1`.
#[test]
fn mirror_default_name_key() {
    use cw_features::mirror::{MirrorEntity, MirrorFeatures, MirrorPlane};
    use cw_topology::FaceId;

    assert_eq!(
        FeatureClass::Mirror.default_name_key(),
        "FeatureMirrorPattern"
    );
    assert_eq!(
        FeatureClass::Mirror.class_type(),
        "cw::fusion::MirrorFeature"
    );
    assert_eq!(FeatureClass::Mirror.default_name(), "Mirror");
    assert!(FeatureClass::Mirror.is_proxyable());
    let mut comp = Component::new();
    let input = MirrorFeatures::create_input(
        vec![MirrorEntity::BRepFace(FaceId::new(0))],
        MirrorPlane::BRepFace(FaceId::new(7)),
    );
    let id = cw_features::add_mirror(&mut comp, &input).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "Mirror1");
}

/// Any face is accepted as the mirror plane, curved or flat: `createInput` and
/// `add` both succeed with a cylindrical side face as the plane.
#[test]
fn mirror_accepts_any_face_as_plane() {
    use cw_features::mirror::{MirrorEntity, MirrorFeatures, MirrorPlane};
    use cw_topology::{BodyId, FaceId};

    let mut comp = Component::new();
    let cylinder = cw_brep::TemporaryBRepManager::get()
        .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 2.0), 1.0)
        .unwrap();
    let curved = cylinder
        .faces()
        .into_iter()
        .find(|f| {
            !matches!(
                cylinder.face(*f).unwrap().surface,
                cw_geom::Surface::Plane(_)
            )
        })
        .unwrap();
    comp.register_body_geometry(BodyId::new(1), cylinder);
    let input = MirrorFeatures::create_input(
        vec![MirrorEntity::BRepFace(FaceId::new(0))],
        MirrorPlane::BRepFace(curved),
    );
    assert_eq!(input.mirror_plane(), &MirrorPlane::BRepFace(curved));
    cw_features::add_mirror(&mut comp, &input).unwrap();
    assert_eq!(MirrorFeatures::new(&comp).count(), 1);
}

/// `resultFeatures` is null for a parametric mirror and a (currently empty)
/// collection for a direct-modeling mirror.
#[test]
fn mirror_result_features_direct() {
    use cw_features::mirror::{MirrorEntity, MirrorFeatures, MirrorPlane};
    use cw_topology::FaceId;

    let input = MirrorFeatures::create_input(
        vec![MirrorEntity::BRepFace(FaceId::new(0))],
        MirrorPlane::BRepFace(FaceId::new(7)),
    );
    let mut comp = Component::new();
    cw_features::add_mirror(&mut comp, &input).unwrap();
    assert!(
        MirrorFeatures::new(&comp)
            .item(0)
            .unwrap()
            .result_features()
            .is_none()
    );
    let mut direct = Component::new_direct();
    cw_features::add_mirror(&mut direct, &input).unwrap();
    assert_eq!(
        MirrorFeatures::new(&direct)
            .item(0)
            .unwrap()
            .result_features(),
        Some(vec![])
    );
}

/// `createInput` accepts an empty entity list; `add` fails on it with code 2
/// and creates nothing.
#[test]
fn mirror_empty_entity_collection_fails_add_with_code_2() {
    use cw_features::mirror::{MirrorFeatures, MirrorPlane};
    use cw_topology::FaceId;

    let input =
        MirrorFeatures::create_input_raw(Some(vec![]), Some(MirrorPlane::BRepFace(FaceId::new(7))))
            .unwrap();
    assert!(input.input_entities().is_empty());
    let mut comp = Component::new();
    let err = cw_features::add_mirror(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(MirrorFeatures::new(&comp).count(), 0);
}

/// An input with one face entity and a one-edge path; the quantity and the
/// distance are left unset.
fn path_pattern_base() -> cw_features::PathPatternFeatureInput {
    use cw_features::{Path, PathEntity, PathPatternEntity, PathPatternFeatureInput};
    use cw_topology::{EdgeId, FaceId};

    let mut input = PathPatternFeatureInput::new();
    input
        .set_input_entities(Some(vec![PathPatternEntity::BRepFace(FaceId::new(0))]))
        .unwrap();
    input
        .set_path(Some(Path::from_entities(vec![PathEntity::BRepEdge(
            EdgeId::new(0),
        )])))
        .unwrap();
    input
}

/// A path pattern input from `createInput` with the given quantity and
/// distance.
fn path_pattern_input(
    comp: &Component,
    quantity: ValueInput,
) -> Result<cw_features::PathPatternFeatureInput, FeatureError> {
    use cw_features::{
        Path, PathEntity, PathPatternEntity, PathPatternFeatures, PatternDistanceType,
    };
    use cw_topology::{EdgeId, FaceId};

    PathPatternFeatures::create_input(
        comp,
        vec![PathPatternEntity::BRepFace(FaceId::new(0))],
        Path::from_entities(vec![PathEntity::BRepEdge(EdgeId::new(0))]),
        quantity,
        ValueInput::Real(2.0),
        PatternDistanceType::ExtentPatternDistanceType,
    )
}

/// `add` fails with code 2 and creates nothing while the quantity, the
/// distance or both are unset.
#[test]
fn path_pattern_unset_quantity_or_distance_fails_add_with_code_2() {
    use cw_features::{PathPatternFeatures, add_path_pattern};

    let mut comp = Component::new();
    let input = path_pattern_base();
    let err = add_path_pattern(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    let mut only_distance = path_pattern_base();
    only_distance
        .set_distance(&comp, ValueInput::Real(2.0))
        .unwrap();
    let err = add_path_pattern(&mut comp, &only_distance).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    let mut only_quantity = path_pattern_base();
    only_quantity
        .set_quantity(&comp, ValueInput::Real(3.0))
        .unwrap();
    let err = add_path_pattern(&mut comp, &only_quantity).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(PathPatternFeatures::new(&comp).count(), 0);
}

/// The quantity rounds half away from zero (3.7 → 4, 2.5 → 3, "3 + 1" → 4);
/// a count below 1, a negative distance or a dimensioned quantity fails its
/// setter with code 3; a count of 1 is accepted but fails `add` with code 2;
/// a distance expression with a unit reads in that unit.
#[test]
fn path_pattern_quantity_and_distance_are_evaluated_in_the_setters() {
    use cw_features::{PathPatternFeatures, add_path_pattern};

    let mut comp = Component::new();
    for (quantity, count) in [
        (ValueInput::Real(3.7), 4),
        (ValueInput::Real(2.5), 3),
        (ValueInput::Expression("3 + 1".to_owned()), 4),
    ] {
        let input = path_pattern_input(&comp, quantity).unwrap();
        let id = add_path_pattern(&mut comp, &input).unwrap();
        let feature = PathPatternFeatures::new(&comp)
            .item(PathPatternFeatures::new(&comp).count() - 1)
            .unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.pattern_elements().unwrap().count(), count);
    }

    let mut input = path_pattern_base();
    let err = input
        .set_quantity(&comp, ValueInput::Real(0.4))
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = input
        .set_quantity(&comp, ValueInput::Expression("3 deg".to_owned()))
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = input
        .set_distance(&comp, ValueInput::Real(-0.3))
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert!(input.quantity().is_err());
    assert!(input.distance().is_err());

    input.set_quantity(&comp, ValueInput::Real(1.0)).unwrap();
    input
        .set_distance(&comp, ValueInput::Expression("2 cm".to_owned()))
        .unwrap();
    let before = PathPatternFeatures::new(&comp).count();
    let err = add_path_pattern(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(PathPatternFeatures::new(&comp).count(), before);
    input.set_quantity(&comp, ValueInput::Real(3.0)).unwrap();
    let id = add_path_pattern(&mut comp, &input).unwrap();
    assert!((comp.path_pattern_state(id).unwrap().distance() - 2.0).abs() < 1e-12);
}

/// The distance parameter carries the `PathPatternDelta` length role and the
/// quantity parameter `countU`; the count keeps its expression text and the
/// distance only its evaluated value.
#[test]
fn path_pattern_distance_role() {
    use cw_features::{PathPatternFeatures, add_path_pattern};

    let mut comp = Component::new();
    let input = path_pattern_input(&comp, ValueInput::Expression("3.7".to_owned())).unwrap();
    add_path_pattern(&mut comp, &input).unwrap();
    let feature = PathPatternFeatures::new(&comp).item(0).unwrap();
    let distance = feature.distance_param().unwrap();
    assert_eq!(distance.role(), "PathPatternDelta");
    assert_eq!(role_units(distance.role()), "cm");
    let ctx = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    assert!((distance.value(&ctx).unwrap() - 2.0).abs() < 1e-12);
    let quantity = feature.quantity_param().unwrap();
    assert_eq!(quantity.role(), "countU");
    assert_eq!(quantity.expression(), "3.7");
    assert!((quantity.value(&ctx).unwrap() - 4.0).abs() < 1e-12);
}

/// A path pattern's default-name key is `FeaturePathPattern` and its display
/// name `PathPattern`, so the first one is `PathPattern1`.
#[test]
fn path_pattern_default_name_key() {
    use cw_features::add_path_pattern;

    assert_eq!(
        FeatureClass::PathPattern.default_name_key(),
        "FeaturePathPattern"
    );
    assert_eq!(
        FeatureClass::PathPattern.class_type(),
        "cw::fusion::PathPatternFeature"
    );
    assert_eq!(FeatureClass::PathPattern.default_name(), "PathPattern");
    assert!(FeatureClass::PathPattern.is_proxyable());
    let mut comp = Component::new();
    let input = path_pattern_input(&comp, ValueInput::Real(3.0)).unwrap();
    let id = add_path_pattern(&mut comp, &input).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "PathPattern1");
}

/// The path pattern allocates `countU` first, then `PathPatternDelta`.
#[test]
fn path_pattern_role_order() {
    use cw_features::{PathPatternFeatures, add_path_pattern};

    let mut comp = Component::new();
    let input = path_pattern_input(&comp, ValueInput::Real(3.0)).unwrap();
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
    assert_eq!(roles, vec!["countU", "PathPatternDelta"]);
}

/// `resultFeatures` is null for a parametric path pattern and a (currently
/// empty) collection for a direct-modeling one.
#[test]
fn path_pattern_result_features_direct() {
    use cw_features::{PathPatternFeatures, add_path_pattern};

    let mut comp = Component::new();
    let input = path_pattern_input(&comp, ValueInput::Real(3.0)).unwrap();
    add_path_pattern(&mut comp, &input).unwrap();
    assert!(
        PathPatternFeatures::new(&comp)
            .item(0)
            .unwrap()
            .result_features()
            .is_none()
    );
    let mut direct = Component::new_direct();
    add_path_pattern(&mut direct, &input).unwrap();
    assert_eq!(
        PathPatternFeatures::new(&direct)
            .item(0)
            .unwrap()
            .result_features(),
        Some(vec![])
    );
}

/// `createInput` accepts an empty entity list; `add` fails on it with code 2
/// (after the start-point and flip rule) and creates nothing.
#[test]
fn path_pattern_empty_entity_collection_fails_add_with_code_2() {
    use cw_features::{
        Path, PathEntity, PathPatternFeatures, PatternDistanceType, add_path_pattern,
    };
    use cw_topology::EdgeId;

    let comp0 = Component::new();
    let path = Path::from_entities(vec![PathEntity::BRepEdge(EdgeId::new(0))]);
    let mut input = PathPatternFeatures::create_input_raw(
        &comp0,
        Some(vec![]),
        Some(path),
        Some(ValueInput::Real(3.0)),
        Some(ValueInput::Real(2.0)),
        PatternDistanceType::ExtentPatternDistanceType.api_value(),
    )
    .unwrap();
    let mut comp = Component::new();
    let err = add_path_pattern(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(PathPatternFeatures::new(&comp).count(), 0);
    // The start-point and flip rule runs first.
    input.set_is_flip_direction(true);
    let err = add_path_pattern(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// An empty path is accepted by the input but fails `add` with code 2 after
/// the quantity, distance and count checks; a path of two edges that do not
/// touch is used as given.
#[test]
fn path_pattern_empty_path_fails_add_with_code_2() {
    use cw_features::{Path, PathEntity, PathPatternFeatures, add_path_pattern};
    use cw_topology::EdgeId;

    let mut comp = Component::new();
    let mut input = path_pattern_base();
    input.set_path(Some(Path::new())).unwrap();
    input.set_quantity(&comp, ValueInput::Real(3.0)).unwrap();
    input.set_distance(&comp, ValueInput::Real(2.0)).unwrap();
    let err = add_path_pattern(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(PathPatternFeatures::new(&comp).count(), 0);
    input
        .set_path(Some(Path::from_entities(vec![
            PathEntity::BRepEdge(EdgeId::new(0)),
            PathEntity::BRepEdge(EdgeId::new(5)),
        ])))
        .unwrap();
    assert!(add_path_pattern(&mut comp, &input).is_ok());
    assert_eq!(PathPatternFeatures::new(&comp).count(), 1);
}

// ---------------------------------------------------------------------------
// Item 3c — rectangular pattern (M-Z §4.5): CF-110..CF-119
// ---------------------------------------------------------------------------

/// A pattern feature set as either direction moves into the direction-one
/// slot and clears direction two; while it is direction one, both
/// direction-entity getters return it.
#[test]
fn rectangular_pattern_feature_direction_takes_the_first_slot() {
    use cw_features::{
        Component, RectangularDirectionEntity, RectangularPatternFeatureInput,
        RectangularPatternFeatures, add_rectangular_pattern,
    };
    use cw_topology::EdgeId;

    let mut comp = Component::new();
    let seed = add_rectangular_pattern(&mut comp, &RectangularPatternFeatureInput::default_input())
        .unwrap();
    let pattern = RectangularDirectionEntity::ExistingPattern(seed);
    let mut input = RectangularPatternFeatureInput::default_input();
    input.set_direction_two_entity(Some(pattern));
    assert_eq!(input.direction_one_entity(), Some(pattern));
    assert_eq!(input.direction_two_entity(), Some(pattern));
    input
        .set_direction_one_entity(Some(RectangularDirectionEntity::BRepEdge(EdgeId::new(1))))
        .unwrap();
    assert_eq!(input.direction_two_entity(), None);
    // A pattern set as direction one after an edge direction two clears it.
    input.set_direction_two_entity(Some(RectangularDirectionEntity::BRepEdge(EdgeId::new(2))));
    input.set_direction_one_entity(Some(pattern)).unwrap();
    let id = add_rectangular_pattern(&mut comp, &input).unwrap();
    assert_eq!(
        comp.rectangular_pattern_state(id)
            .unwrap()
            .direction_two_entity(),
        None
    );
    let feature = RectangularPatternFeatures::new(&comp).item(1).unwrap();
    assert_eq!(feature.direction_one_entity(), Some(pattern));
    assert_eq!(feature.direction_two_entity(), Some(pattern));
}

/// The edges of a registered body whose first co-edge runs along `dir`, or
/// against it when `either_sense` is set.
fn box_edges_along(
    comp: &Component,
    body: cw_topology::BodyId,
    dir: Vector3,
    either_sense: bool,
) -> Vec<cw_topology::EdgeId> {
    let topo = comp.body_geometry(body).unwrap().topology();
    (0..topo.parts().edges.len())
        .map(|i| cw_topology::EdgeId::new(i as u32))
        .filter(|e| {
            let edge = topo.edge(*e).unwrap();
            let start = topo.vertex(edge.start).unwrap().point;
            let end = topo.vertex(edge.end).unwrap().point;
            let forward = topo.coedge(topo.edge_coedges(*e)[0]).unwrap().forward;
            let d = if forward { end - start } else { start - end };
            let d = d * (1.0 / d.length());
            (d - dir).length() < 1e-9 || (either_sense && (d + dir).length() < 1e-9)
        })
        .collect()
}

/// The pattern directions resolve from registered geometry: an edge reads in
/// its first co-edge sense, an unset direction two follows the default rule,
/// a second edge gives direction two, a parallel second edge is replaced by
/// the perpendicular (−y, x, 0), and `add` stores the vectors. An unset
/// direction one reads as code 2.
#[test]
fn rectangular_pattern_directions_resolve_from_registered_edges() {
    use cw_features::{
        PatternDistanceType, RectangularDirectionEntity, RectangularPatternEntity,
        RectangularPatternFeatureInput, RectangularPatternFeatures, add_rectangular_pattern,
    };
    use cw_topology::BodyId;

    let close = |v: cw_features::Vector3D, x: f64, y: f64, z: f64| {
        (v.x - x).abs() < 1e-9 && (v.y - y).abs() < 1e-9 && (v.z - z).abs() < 1e-9
    };
    let mut comp = Component::new();
    let body = BodyId::new(1);
    comp.register_body_geometry(body, z_box(0.0, 2.0));
    let x_edge = box_edges_along(&comp, body, Vector3::new(1.0, 0.0, 0.0), false)[0];
    let other_x_edge = box_edges_along(&comp, body, Vector3::new(1.0, 0.0, 0.0), true)
        .into_iter()
        .find(|e| *e != x_edge)
        .unwrap();
    let y_edge = box_edges_along(&comp, body, Vector3::new(0.0, 1.0, 0.0), false)[0];

    let mut input = RectangularPatternFeatures::create_input(
        vec![RectangularPatternEntity::BRepBody(body)],
        RectangularDirectionEntity::BRepEdge(x_edge),
        ValueInput::Real(3.0),
        ValueInput::Real(2.0),
        PatternDistanceType::ExtentPatternDistanceType,
    )
    .unwrap();
    let one = input.direction_one(&comp).unwrap().unwrap();
    assert!(close(one, 1.0, 0.0, 0.0));
    let two = input.direction_two(&comp).unwrap().unwrap();
    assert!((two.x * two.x + two.y * two.y + two.z * two.z - 1.0).abs() < 1e-9);
    assert!(two.x.abs() < 1e-9, "perpendicular to direction one");
    // The edge directions are read before the pattern adds its copies (the
    // copies carry the same edge handles, so the edges stop naming one body).
    let pattern_input = input.clone();
    input.set_direction_two_entity(Some(RectangularDirectionEntity::BRepEdge(y_edge)));
    assert!(close(
        input.direction_two(&comp).unwrap().unwrap(),
        0.0,
        1.0,
        0.0
    ));
    input.set_direction_two_entity(Some(RectangularDirectionEntity::BRepEdge(other_x_edge)));
    assert!(close(
        input.direction_two(&comp).unwrap().unwrap(),
        0.0,
        1.0,
        0.0
    ));
    let id = add_rectangular_pattern(&mut comp, &pattern_input).unwrap();
    let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.id(), id);
    assert_eq!(feature.direction_one(), Some(one));
    assert_eq!(feature.direction_two(), Some(two));

    let unset = RectangularPatternFeatureInput::new();
    let err = unset.direction_one(&comp).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    let err = unset.direction_two(&comp).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
}

/// The four rectangular-pattern parameters carry the roles `countU`,
/// `CountV`, `uSpaceDistance` and `vSpaceDistance`, in that order; the counts
/// are unitless and the spacings are lengths.
#[test]
fn rectangular_pattern_roles_are_counts_then_spacings() {
    use cw_features::{
        Component, RectangularPatternFeatureInput, RectangularPatternFeatures,
        add_rectangular_pattern, role_units,
    };

    let mut comp = Component::new();
    add_rectangular_pattern(&mut comp, &RectangularPatternFeatureInput::default_input()).unwrap();
    let feature = RectangularPatternFeatures::new(&comp).item(0).unwrap();
    let roles: Vec<&str> = feature
        .feature()
        .unwrap()
        .parameters()
        .iter()
        .filter_map(|pid| comp.param(*pid))
        .map(|p| p.role())
        .collect();
    assert_eq!(
        roles,
        vec!["countU", "CountV", "uSpaceDistance", "vSpaceDistance"]
    );
    assert_eq!(role_units("countU"), "");
    assert_eq!(role_units("CountV"), "");
    assert_eq!(role_units("uSpaceDistance"), "cm");
    assert_eq!(role_units("vSpaceDistance"), "cm");
    assert_eq!(feature.quantity_two_param().unwrap().role(), "CountV");
    assert_eq!(
        feature.distance_one_param().unwrap().role(),
        "uSpaceDistance"
    );
    assert_eq!(
        feature.distance_two_param().unwrap().role(),
        "vSpaceDistance"
    );
}

/// A rectangular pattern is named from the `FeatureRectangularPattern` key,
/// whose display name is `R-Pattern`: the first one is `R-Pattern1`.
#[test]
fn rectangular_pattern_is_named_r_pattern() {
    use cw_features::{Component, RectangularPatternFeatureInput, add_rectangular_pattern};

    assert_eq!(
        FeatureClass::RectangularPattern.default_name_key(),
        "FeatureRectangularPattern"
    );
    assert_eq!(FeatureClass::RectangularPattern.default_name(), "R-Pattern");
    assert_eq!(
        FeatureClass::RectangularPattern.class_type(),
        "cw::fusion::RectangularPatternFeature"
    );
    assert!(FeatureClass::RectangularPattern.is_proxyable());
    let mut comp = Component::new();
    let id = add_rectangular_pattern(&mut comp, &RectangularPatternFeatureInput::default_input())
        .unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "R-Pattern1");
}

/// `setDirectionTwo` always returns true: null values are stored as null, a
/// pattern entity becomes direction one, a null entity clears direction two,
/// and `add` gives unset values count 3 and distance 0.
#[test]
fn rectangular_set_direction_two_always_succeeds() {
    use cw_features::{
        Component, RectangularDirectionEntity, RectangularPatternEntity,
        RectangularPatternFeatureInput, RectangularPatternFeatures, ValueInput,
        add_rectangular_pattern,
    };
    use cw_topology::{EdgeId, FaceId};

    let mut comp = Component::new();
    let seed = add_rectangular_pattern(&mut comp, &RectangularPatternFeatureInput::default_input())
        .unwrap();
    let mut input = RectangularPatternFeatureInput::new();
    assert!(input.set_direction_two(
        Some(RectangularDirectionEntity::BRepEdge(EdgeId::new(0))),
        None,
        None,
    ));
    assert_eq!(input.quantity_two(), None);
    assert_eq!(input.distance_two(), None);
    let pattern = RectangularDirectionEntity::ExistingPattern(seed);
    assert!(input.set_direction_two(
        Some(pattern),
        Some(ValueInput::Real(2.0)),
        Some(ValueInput::Real(1.0)),
    ));
    assert_eq!(input.direction_one_entity(), Some(pattern));
    assert_eq!(input.quantity_two(), Some(ValueInput::Real(2.0)));
    let mut input = RectangularPatternFeatureInput::new();
    assert!(input.set_direction_two(None, Some(ValueInput::Real(2.0)), None));
    assert_eq!(input.direction_two_entity(), None);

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
    assert!(input.set_direction_two(None, None, None));
    let id = add_rectangular_pattern(&mut comp, &input).unwrap();
    let state = comp.rectangular_pattern_state(id).unwrap();
    assert_eq!(state.quantity_two(), 3);
    assert_eq!(state.distance_two(), 0.0);
    assert_eq!(RectangularPatternFeatures::new(&comp).count(), 2);
}

/// `resultFeatures` is null for a parametric rectangular pattern and an empty
/// collection for a direct one (it holds no occurrence features).
#[test]
fn rectangular_result_features_null_parametric_empty_direct() {
    use cw_features::{
        Component, RectangularPatternFeatureInput, RectangularPatternFeatures,
        add_rectangular_pattern,
    };

    let input = RectangularPatternFeatureInput::default_input();
    let mut comp = Component::new();
    add_rectangular_pattern(&mut comp, &input).unwrap();
    assert!(
        RectangularPatternFeatures::new(&comp)
            .item(0)
            .unwrap()
            .result_features()
            .is_none()
    );
    let mut direct = Component::new_direct();
    add_rectangular_pattern(&mut direct, &input).unwrap();
    assert_eq!(
        RectangularPatternFeatures::new(&direct)
            .item(0)
            .unwrap()
            .result_features(),
        Some(vec![])
    );
}

/// An empty entity collection passes `createInput` and the setter, and fails
/// `add` with code 2 ahead of every value check.
#[test]
fn rectangular_empty_entity_collection() {
    use cw_features::{
        Component, FeatureError, RectangularDirectionEntity, RectangularPatternFeatures,
        ValueInput, add_rectangular_pattern,
    };
    use cw_topology::EdgeId;

    let mut input = RectangularPatternFeatures::create_input_raw(
        Some(vec![]),
        Some(RectangularDirectionEntity::BRepEdge(EdgeId::new(0))),
        Some(ValueInput::Real(3.0)),
        Some(ValueInput::Real(2.0)),
        0,
    )
    .unwrap();
    assert!(input.input_entities().is_empty());
    input.set_input_entities(Some(vec![])).unwrap();
    let mut comp = Component::new();
    let err = add_rectangular_pattern(&mut comp, &input).unwrap_err();
    assert!(matches!(err, FeatureError::InternalValidation(_)));
    input.set_quantity_one(ValueInput::Expression("not a number (".to_owned()));
    let err = add_rectangular_pattern(&mut comp, &input).unwrap_err();
    assert!(matches!(err, FeatureError::InternalValidation(_)));
    assert_eq!(RectangularPatternFeatures::new(&comp).count(), 0);
}

/// Mixed entity types pass `createInput` and fail `add` with code 3.
#[test]
fn rectangular_construction_validator_text() {
    use cw_features::{
        Component, FeatureError, RectangularDirectionEntity, RectangularPatternEntity,
        RectangularPatternFeatures, ValueInput, add_rectangular_pattern,
    };
    use cw_topology::{BodyId, EdgeId, FaceId};

    let input = RectangularPatternFeatures::create_input_raw(
        Some(vec![
            RectangularPatternEntity::BRepFace(FaceId::new(0)),
            RectangularPatternEntity::BRepBody(BodyId::new(0)),
        ]),
        Some(RectangularDirectionEntity::BRepEdge(EdgeId::new(0))),
        Some(ValueInput::Real(3.0)),
        Some(ValueInput::Real(2.0)),
        0,
    )
    .unwrap();
    let mut comp = Component::new();
    let err = add_rectangular_pattern(&mut comp, &input).unwrap_err();
    assert!(matches!(
        err,
        FeatureError::InvalidArgument("the input entities must be of a single type")
    ));
    assert_eq!(RectangularPatternFeatures::new(&comp).count(), 0);
}

/// The element list: ids along direction one first, `Occurrence` names whose
/// suffix depends on the grid cell, and an edit that keeps surviving cells in
/// place and appends the new ones.
#[test]
fn rectangular_pattern_elements_rule() {
    use cw_features::{
        Component, RectangularDirectionEntity, RectangularPatternEntity,
        RectangularPatternFeatureInput, RectangularPatternFeatures, ValueInput,
        add_rectangular_pattern,
    };
    use cw_topology::{EdgeId, FaceId};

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
    let nine = add_rectangular_pattern(&mut comp, &input).unwrap();
    let names = |comp: &Component, id| -> (Vec<u64>, Vec<String>) {
        let feature = RectangularPatternFeatures::new(comp)
            .item_by_name(comp.name(id).unwrap())
            .unwrap();
        let elements = feature.pattern_elements().unwrap();
        (
            elements.iter().map(|e| e.id()).collect(),
            elements.iter().map(|e| e.name().to_owned()).collect(),
        )
    };
    let (ids, suffixes) = names(&comp, nine);
    assert_eq!(ids, (0..9).collect::<Vec<u64>>());
    let expected: Vec<String> = [2, 4, 7, 3, 6, 10, 5, 9, 14]
        .iter()
        .map(|n| format!("Occurrence{n}"))
        .collect();
    assert_eq!(suffixes, expected);

    input.set_quantity_two(Some(ValueInput::Real(2.0))).unwrap();
    let grid = add_rectangular_pattern(&mut comp, &input).unwrap();
    let count_u = comp.feature(grid).unwrap().parameters()[0];
    let context = comp.document_units().clone();
    comp.set_parameter_expression(count_u, "4", &context)
        .unwrap();
    let (ids, suffixes) = names(&comp, grid);
    assert_eq!(ids, vec![0, 1, 2, 4, 5, 6, 3, 7]);
    let expected: Vec<String> = [2, 4, 7, 3, 6, 10, 11, 15]
        .iter()
        .map(|n| format!("Occurrence{n}"))
        .collect();
    assert_eq!(suffixes, expected);
}

/// `createInput` checks its four arguments for null in order, then the
/// distance type; it accepts mixed and empty entity lists.
#[test]
fn rectangular_create_input_null_order() {
    use cw_features::{
        FeatureError, RectangularDirectionEntity, RectangularPatternEntity,
        RectangularPatternFeatures, ValueInput,
    };
    use cw_topology::{BodyId, EdgeId, FaceId};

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
        entities.clone(),
        direction,
        Some(ValueInput::Real(3.0)),
        None,
        0,
    )
    .unwrap_err();
    assert!(matches!(err, FeatureError::NullArgument("distanceOne")));
    let err = RectangularPatternFeatures::create_input_raw(
        entities,
        direction,
        Some(ValueInput::Real(3.0)),
        Some(ValueInput::Real(2.0)),
        5,
    )
    .unwrap_err();
    assert_eq!(err.code(), cw_features::FeatureErrorCode::BadApiCallError);
    for list in [
        vec![
            RectangularPatternEntity::BRepFace(FaceId::new(0)),
            RectangularPatternEntity::BRepBody(BodyId::new(0)),
        ],
        vec![],
    ] {
        RectangularPatternFeatures::create_input_raw(
            Some(list),
            direction,
            Some(ValueInput::Real(3.0)),
            Some(ValueInput::Real(2.0)),
            0,
        )
        .unwrap();
    }
}

// ---------------------------------------------------------------------------
// Item 3d — move (M-Z §4.2): CF-120..CF-130
// ---------------------------------------------------------------------------

/// A move takes its default name from `FeatureMove`.
#[test]
fn move_default_name_key() {
    use cw_features::{FeatureClass, MoveEntity, MoveFeatures, add_move};
    assert_eq!(FeatureClass::Move.default_name_key(), "FeatureMove");
    assert_eq!(FeatureClass::Move.default_name(), "Move");
    let mut comp = Component::new();
    let input = MoveFeatures::new(&comp)
        .create_input2(vec![MoveEntity::BRepBody(cw_topology::BodyId::new(0))])
        .unwrap();
    let id = add_move(&mut comp, &input).unwrap();
    assert_eq!(comp.name(id).unwrap(), "Move1");
}

/// Each move type creates its own parameters, in order and with units.
#[test]
fn move_roles_provisional() {
    use cw_features::{MoveEntity, MoveFeatures, MoveLinearEntity, MovePointEntity, add_move};
    let body = vec![MoveEntity::BRepBody(cw_topology::BodyId::new(0))];
    let mut comp = Component::new();
    let roles = |comp: &Component, id| -> Vec<(String, &'static str)> {
        comp.feature(id)
            .unwrap()
            .parameters()
            .iter()
            .map(|p| {
                let p = comp.param(*p).unwrap();
                (p.role().to_owned(), p.units())
            })
            .collect()
    };
    let mut input = MoveFeatures::new(&comp)
        .create_input2(body.clone())
        .unwrap();
    input.define_as_translate_xyz(
        ValueInput::Real(1.0),
        ValueInput::Real(2.0),
        ValueInput::Real(3.0),
        true,
    );
    let xyz = add_move(&mut comp, &input).unwrap();
    assert_eq!(
        roles(&comp, xyz),
        vec![
            ("TranslateX".to_owned(), "cm"),
            ("TranslateY".to_owned(), "cm"),
            ("TranslateZ".to_owned(), "cm"),
        ]
    );
    let feature = move_view(&comp, xyz);
    let ctx = comp.document_units().clone();
    let value = |p: &cw_features::ModelParameter| p.value(&ctx).unwrap();
    assert_eq!(value(feature.x_distance().unwrap()), 1.0);
    assert_eq!(value(feature.z_distance().unwrap()), 3.0);

    let point = comp.add_sketch_point(Point3::new(0.0, 0.0, 0.0));
    let mut input = MoveFeatures::new(&comp)
        .create_input2(body.clone())
        .unwrap();
    input
        .define_as_point_to_position(
            MovePointEntity::SketchPoint(point),
            ValueInput::Real(1.0),
            ValueInput::Real(0.0),
            ValueInput::Real(0.0),
            true,
        )
        .unwrap();
    let position = add_move(&mut comp, &input).unwrap();
    let names: Vec<String> = roles(&comp, position).into_iter().map(|r| r.0).collect();
    assert_eq!(names, ["PositionX", "PositionY", "PositionZ"]);

    let axis = cw_features::sweep::ConstructionAxisId::new(0);
    let mut input = MoveFeatures::new(&comp)
        .create_input2(body.clone())
        .unwrap();
    input.define_as_translate_along_entity(
        MoveLinearEntity::ConstructionAxis(axis),
        ValueInput::Real(2.0),
    );
    let along = add_move(&mut comp, &input).unwrap();
    assert_eq!(
        roles(&comp, along),
        vec![("TranslateDistance".to_owned(), "cm")]
    );

    let mut input = MoveFeatures::new(&comp)
        .create_input2(body.clone())
        .unwrap();
    input.define_as_rotate(
        MoveLinearEntity::ConstructionAxis(axis),
        ValueInput::Real(0.5),
    );
    let rotate = add_move(&mut comp, &input).unwrap();
    assert_eq!(
        roles(&comp, rotate),
        vec![("RotateAngle".to_owned(), "rad")]
    );

    let free = MoveFeatures::new(&comp)
        .create_input2(body.clone())
        .unwrap();
    let free = add_move(&mut comp, &free).unwrap();
    assert!(roles(&comp, free).is_empty());
    let mut input = MoveFeatures::new(&comp).create_input2(body).unwrap();
    input.define_as_point_to_point(
        MovePointEntity::SketchPoint(point),
        MovePointEntity::SketchPoint(point),
    );
    let p2p = add_move(&mut comp, &input).unwrap();
    assert!(roles(&comp, p2p).is_empty());
}

/// The matrix check: a rotation plus translation within 1e-12 passes; a
/// mirror, a scale or a skew fails, with code 2 at the setters and code 3 at
/// the retired `createInput`.
#[test]
fn move_transform_layout() {
    use cw_features::{
        FeatureErrorCode, MoveEntity, MoveFeatureInput, MoveFeatures, MoveTransform,
    };
    let rotation = MoveTransform::from_rows([
        [0.0, -1.0, 0.0, 1.0],
        [1.0, 0.0, 0.0, 2.0],
        [0.0, 0.0, 1.0, 3.0],
    ]);
    assert!(rotation.is_orthogonal());
    assert!(MoveTransform::identity().is_orthogonal());
    let scaled = |k: f64| {
        MoveTransform::from_rows([[k, 0.0, 0.0, 0.0], [0.0, k, 0.0, 0.0], [0.0, 0.0, k, 0.0]])
    };
    assert!(!scaled(1.0 + 1e-9).is_orthogonal());
    assert!(scaled(1.0 + 1e-13).is_orthogonal());
    let mirror = MoveTransform::from_rows([
        [-1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
    ]);
    assert!(!mirror.is_orthogonal());
    let skew = MoveTransform::from_rows([
        [1.0, 1e-9, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
    ]);
    assert!(!skew.is_orthogonal());
    let mut input = MoveFeatureInput::new();
    let err = input.define_as_free_move(mirror).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    let comp = Component::new();
    let err = MoveFeatures::new(&comp)
        .create_input_raw(
            Some(vec![MoveEntity::BRepBody(cw_topology::BodyId::new(0))]),
            Some(mirror),
        )
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// A direct design creates the move feature (without a timeline node); a
/// faces-only move creates none and fails with code 2.
#[test]
fn move_add_null_direct() {
    use cw_features::{FeatureErrorCode, MoveEntity, MoveFeatures, MoveTransform, add_move};
    let mut comp = Component::new_direct();
    let mut input = MoveFeatures::new(&comp)
        .create_input2(vec![MoveEntity::BRepBody(cw_topology::BodyId::new(0))])
        .unwrap();
    input
        .define_as_free_move(MoveTransform::translation(1.0, 0.0, 0.0))
        .unwrap();
    let id = add_move(&mut comp, &input).unwrap();
    assert!(comp.feature(id).is_some());
    assert_eq!(comp.feature(id).unwrap().timeline_object(), None);
    let mut faces = MoveFeatures::new(&comp)
        .create_input2(vec![MoveEntity::BRepFace(cw_topology::FaceId::new(0))])
        .unwrap();
    faces
        .define_as_free_move(MoveTransform::identity())
        .unwrap();
    let err = add_move(&mut comp, &faces).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
}

/// With no `defineAs*` call the move is an identity FreeMove without
/// parameters.
#[test]
fn move_initial_method_type() {
    use cw_features::{MoveEntity, MoveFeatureDefinition, MoveFeatures, MoveTransform, add_move};
    let mut comp = Component::new();
    let input = MoveFeatures::new(&comp)
        .create_input2(vec![MoveEntity::BRepBody(cw_topology::BodyId::new(0))])
        .unwrap();
    let id = add_move(&mut comp, &input).unwrap();
    assert_eq!(
        move_view(&comp, id).definition(),
        Some(MoveFeatureDefinition::FreeMove {
            transform: MoveTransform::identity()
        })
    );
    assert!(comp.feature(id).unwrap().parameters().is_empty());
}

/// The retired `createInput` checks entities, transform, the matrix, then the
/// entity list.
#[test]
fn move_create_input_null_order() {
    use cw_features::{FeatureError, FeatureErrorCode, MoveEntity, MoveFeatures, MoveTransform};
    let comp = Component::new();
    let features = MoveFeatures::new(&comp);
    let bodies = vec![MoveEntity::BRepBody(cw_topology::BodyId::new(0))];
    let mirror = MoveTransform::from_rows([
        [-1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
    ]);
    let err = features
        .create_input_raw(None, Some(MoveTransform::identity()))
        .unwrap_err();
    assert!(matches!(err, FeatureError::NullArgument("inputEntities")));
    let err = features.create_input_raw(Some(bodies), None).unwrap_err();
    assert!(matches!(err, FeatureError::NullArgument("transform")));
    let err = features
        .create_input_raw(Some(vec![]), Some(mirror))
        .unwrap_err();
    assert!(matches!(err, FeatureError::InvalidArgument("transform")));
    let err = features
        .create_input_raw(Some(vec![]), Some(MoveTransform::identity()))
        .unwrap_err();
    assert!(matches!(
        err,
        FeatureError::InvalidArgument("inputEntities")
    ));
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// Faces, bodies and mixed lists are all accepted by both factories.
#[test]
fn move_create_input_entity_set() {
    use cw_features::{MoveEntity, MoveFeatures, MoveTransform};
    let comp = Component::new();
    let features = MoveFeatures::new(&comp);
    let face = MoveEntity::BRepFace(cw_topology::FaceId::new(0));
    let body = MoveEntity::BRepBody(cw_topology::BodyId::new(0));
    for list in [vec![face], vec![body], vec![body, face]] {
        features
            .create_input_raw(Some(list.clone()), Some(MoveTransform::identity()))
            .unwrap();
        features.create_input2(list).unwrap();
    }
}

/// A redefinition to another type deletes the old parameters and creates the
/// new type's; the same type updates them in place.
#[test]
fn move_redefine_no_reallocation() {
    use cw_features::{MoveEntity, MoveFeature, MoveFeatures, MoveLinearEntity, add_move};
    let mut comp = Component::new();
    let mut input = MoveFeatures::new(&comp)
        .create_input2(vec![MoveEntity::BRepBody(cw_topology::BodyId::new(0))])
        .unwrap();
    input.define_as_translate_xyz(
        ValueInput::Real(1.0),
        ValueInput::Real(2.0),
        ValueInput::Real(3.0),
        true,
    );
    let id = add_move(&mut comp, &input).unwrap();
    let old: Vec<_> = comp.feature(id).unwrap().parameters().to_vec();
    comp.roll_to(id).unwrap();
    MoveFeature::redefine_as_translate_xyz(
        &mut comp,
        id,
        ValueInput::Real(4.0),
        ValueInput::Real(5.0),
        ValueInput::Real(6.0),
        true,
    )
    .unwrap();
    assert_eq!(comp.feature(id).unwrap().parameters(), old.as_slice());
    let ctx = comp.document_units().clone();
    assert_eq!(comp.param(old[0]).unwrap().value(&ctx).unwrap(), 4.0);
    MoveFeature::redefine_as_rotate(
        &mut comp,
        id,
        MoveLinearEntity::ConstructionAxis(cw_features::sweep::ConstructionAxisId::new(0)),
        ValueInput::Real(0.25),
    )
    .unwrap();
    let view = move_view(&comp, id);
    assert!(view.x_distance().is_none() && view.y_distance().is_none());
    assert!(view.z_distance().is_none());
    let params = comp.feature(id).unwrap().parameters();
    assert_eq!(params.len(), 1);
    let angle = comp.param(params[0]).unwrap();
    assert_eq!((angle.role(), angle.units()), ("RotateAngle", "rad"));
    assert_eq!(angle.value(&ctx).unwrap(), 0.25);
    assert!(old.iter().all(|p| comp.param(*p).is_none()));
}

/// Point-to-point takes points, vertices, sketch-line midpoints and arc
/// centres; point-to-position takes points only.
#[test]
fn move_point_to_point_point_set() {
    use cw_features::{MoveEntity, MoveFeatures, MovePointEntity, add_move};
    use cw_topology::BodyId;
    let mut comp = Component::new();
    let body = BodyId::new(1);
    comp.register_body_geometry(body, z_box(0.0, 2.0));
    let vertices = comp.body_geometry(body).unwrap().vertices();
    let line = comp.add_sketch_curve(cw_geom::Curve3D::Line(
        cw_geom::Line3D::create(Point3::new(0.0, 0.0, 0.0), Point3::new(2.0, 0.0, 0.0)).unwrap(),
    ));
    let circle = comp.add_sketch_curve(cw_geom::Curve3D::Circle(
        cw_geom::Circle3D::create_by_center(
            Point3::new(5.0, 5.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            1.0,
        )
        .unwrap(),
    ));
    let target = comp.add_sketch_point(Point3::new(3.0, 1.0, 0.0));
    let shift = |comp: &mut Component, from: MovePointEntity, to: MovePointEntity| {
        let before = comp.body_geometry(body).unwrap().bounding_box().min;
        let mut input = MoveFeatures::new(comp)
            .create_input2(vec![MoveEntity::BRepBody(body)])
            .unwrap();
        input.define_as_point_to_point(from, to);
        add_move(comp, &input).unwrap();
        let after = comp.body_geometry(body).unwrap().bounding_box().min;
        (after.x - before.x, after.y - before.y, after.z - before.z)
    };
    let (dx, dy, dz) = shift(
        &mut comp,
        MovePointEntity::BRepVertex(vertices[0]),
        MovePointEntity::BRepVertex(vertices[0]),
    );
    assert!(dx.abs() < 1e-9 && dy.abs() < 1e-9 && dz.abs() < 1e-9);
    let (dx, dy, _) = shift(
        &mut comp,
        MovePointEntity::SketchLine(line),
        MovePointEntity::SketchPoint(target),
    );
    assert!((dx - 2.0).abs() < 1e-9 && (dy - 1.0).abs() < 1e-9);
    let (dx, dy, _) = shift(
        &mut comp,
        MovePointEntity::SketchArc(circle),
        MovePointEntity::SketchPoint(target),
    );
    assert!((dx + 2.0).abs() < 1e-9 && (dy + 4.0).abs() < 1e-9);
    let mut input = MoveFeatures::new(&comp)
        .create_input2(vec![MoveEntity::BRepBody(body)])
        .unwrap();
    let err = input
        .define_as_point_to_position(
            MovePointEntity::SketchLine(line),
            ValueInput::Real(0.0),
            ValueInput::Real(0.0),
            ValueInput::Real(0.0),
            true,
        )
        .unwrap_err();
    assert_eq!(err.code(), cw_features::FeatureErrorCode::BadApiCallError);
}

/// Faces are dropped by the move: alone they create no feature; next to a
/// body only the body moves. Where faces can be edited directly they need a
/// FreeMove matrix for the face tweak.
#[test]
fn move_direct_tweak_faces_unmodelled() {
    use cw_features::{FeatureErrorCode, MoveEntity, MoveFeatures, MoveTransform, add_move};
    use cw_topology::{BodyId, FaceId};
    let face = MoveEntity::BRepFace(FaceId::new(0));
    let body = MoveEntity::BRepBody(BodyId::new(0));
    let xyz = |input: &mut cw_features::MoveFeatureInput| {
        input.define_as_translate_xyz(
            ValueInput::Real(1.0),
            ValueInput::Real(0.0),
            ValueInput::Real(0.0),
            true,
        );
    };
    let mut comp = Component::new();
    let mut input = MoveFeatures::new(&comp).create_input2(vec![face]).unwrap();
    xyz(&mut input);
    let err = add_move(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(MoveFeatures::new(&comp).count(), 0);
    let mut input = MoveFeatures::new(&comp)
        .create_input2(vec![body, face])
        .unwrap();
    xyz(&mut input);
    let id = add_move(&mut comp, &input).unwrap();
    assert_eq!(move_view(&comp, id).input_entities(), Some(&[body][..]));

    let mut direct = Component::new_direct();
    let mut input = MoveFeatures::new(&direct)
        .create_input2(vec![face])
        .unwrap();
    input
        .define_as_free_move(MoveTransform::identity())
        .unwrap();
    let err = add_move(&mut direct, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    let mut input = MoveFeatures::new(&direct)
        .create_input2(vec![face])
        .unwrap();
    xyz(&mut input);
    let err = add_move(&mut direct, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    let mut input = MoveFeatures::new(&direct)
        .create_input2(vec![body, face])
        .unwrap();
    input
        .define_as_free_move(MoveTransform::identity())
        .unwrap();
    add_move(&mut direct, &input).unwrap();
}

/// An empty list fails `createInput2` and the input setter with code 3.
#[test]
fn move_create_input2_empty() {
    use cw_features::{FeatureError, MoveEntity, MoveFeatures};
    let comp = Component::new();
    let err = MoveFeatures::new(&comp)
        .create_input2_raw(Some(vec![]))
        .unwrap_err();
    assert!(matches!(
        err,
        FeatureError::InvalidArgument("inputEntities")
    ));
    let mut input = MoveFeatures::new(&comp)
        .create_input2(vec![MoveEntity::BRepBody(cw_topology::BodyId::new(0))])
        .unwrap();
    let err = input.set_input_entities(vec![]).unwrap_err();
    assert!(matches!(
        err,
        FeatureError::InvalidArgument("inputEntities")
    ));
}

/// A surface offset is named from `FeatureSurfaceOffset`.
#[test]
fn offset_default_name_key() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{FeatureClass, OffsetFeatures, add_offset};
    assert_eq!(
        FeatureClass::Offset.default_name_key(),
        "FeatureSurfaceOffset"
    );
    let mut comp = Component::new();
    let input = OffsetFeatures::create_input(
        vec![cw_topology::FaceId::new(0)],
        ValueInput::Real(0.25),
        FeatureOperations::NewBodyFeatureOperation,
        true,
    );
    let id = add_offset(&mut comp, &input).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "SurfaceOffset1");
}

/// A parametric offset has one `offset` length parameter; a direct one has
/// none.
#[test]
fn offset_parameter_roles_provisional() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{OffsetFeatures, add_offset};
    let input = OffsetFeatures::create_input(
        vec![cw_topology::FaceId::new(0)],
        ValueInput::Real(0.25),
        FeatureOperations::NewBodyFeatureOperation,
        true,
    );
    let mut comp = Component::new();
    let id = add_offset(&mut comp, &input).unwrap();
    assert_eq!(comp.feature(id).unwrap().parameters().len(), 1);
    let param = OffsetFeatures::new(&comp)
        .item(0)
        .unwrap()
        .distance()
        .unwrap();
    assert_eq!((param.role(), param.units()), ("offset", "cm"));
    let mut direct = Component::new_direct();
    let id = add_offset(&mut direct, &input).unwrap();
    assert!(direct.feature(id).unwrap().parameters().is_empty());
    assert!(
        OffsetFeatures::new(&direct)
            .item(0)
            .unwrap()
            .distance()
            .is_none()
    );
}

/// An empty entity list passes `createInput` and fails `add` with code 3,
/// ahead of the operation check.
#[test]
fn offset_add_empty_entities() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{FeatureError, OffsetFeatures, add_offset};
    let mut comp = Component::new();
    let mut input = OffsetFeatures::create_input(
        Vec::new(),
        ValueInput::Real(0.25),
        FeatureOperations::NewBodyFeatureOperation,
        true,
    );
    let err = add_offset(&mut comp, &input).unwrap_err();
    assert!(matches!(err, FeatureError::InvalidArgument("entities")));
    input.set_operation_raw(0);
    let err = add_offset(&mut comp, &input).unwrap_err();
    assert!(matches!(err, FeatureError::InvalidArgument("entities")));
    assert_eq!(OffsetFeatures::new(&comp).count(), 0);
}

/// A NewComponent offset stores NewBody, so its gated setters succeed after
/// the roll.
#[test]
fn offset_edit_mode_operation_rebuild() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{FeatureErrorCode, OffsetFeature, OffsetFeatures, OffsetTypes, add_offset};
    let mut comp = Component::new();
    let input = OffsetFeatures::create_input(
        vec![cw_topology::FaceId::new(0)],
        ValueInput::Real(0.25),
        FeatureOperations::NewComponentFeatureOperation,
        true,
    );
    let id = add_offset(&mut comp, &input).unwrap();
    let other = add_offset(&mut comp, &input).unwrap();
    assert_eq!(
        OffsetFeatures::new(&comp).item(0).unwrap().operation(),
        Some(3)
    );
    comp.roll_to(id).unwrap();
    assert_eq!(
        OffsetFeature::set_offset_type(&mut comp, id, OffsetTypes::RoundedOffsetType),
        Ok(true)
    );
    let err = OffsetFeature::set_offset_type(&mut comp, other, OffsetTypes::RoundedOffsetType)
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// A 4 × 4 planar sheet at z = 0 centred on the origin: one face whose four
/// edges are free edges.
fn square_sheet() -> cw_brep::BRepBody {
    let corners = [(-2.0, -2.0), (2.0, -2.0), (2.0, 2.0), (-2.0, 2.0)];
    let curves: Vec<cw_geom::Curve3D> = (0..4)
        .map(|i| {
            let (a, b) = (corners[i], corners[(i + 1) % 4]);
            cw_geom::Curve3D::Line(
                cw_geom::Line3D::create(Point3::new(a.0, a.1, 0.0), Point3::new(b.0, b.1, 0.0))
                    .unwrap(),
            )
        })
        .collect();
    let manager = cw_brep::TemporaryBRepManager::get();
    let (wire, _) = manager.create_wire_from_curves(&curves, false).unwrap();
    manager.create_face_from_planar_wires(&[wire]).unwrap()
}

/// A patch is named from `FeatureSurfacePatch`.
#[test]
fn patch_default_name_key() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{FeatureClass, PatchBoundaryCurve, PatchFeatures, add_patch};
    assert_eq!(
        FeatureClass::Patch.default_name_key(),
        "FeatureSurfacePatch"
    );
    let mut comp = Component::new();
    let input = PatchFeatures::new(&comp)
        .create_input(
            PatchBoundaryCurve::BRepEdge(cw_topology::EdgeId::new(0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
    let id = add_patch(&mut comp, &input).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "SurfacePatch1");
}

/// A patch allocates no parameter on either design kind and uses up no
/// parameter number.
#[test]
fn patch_no_role_parameters() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{FeatureClass, PatchBoundaryCurve, PatchFeatures, add_patch};
    for mut comp in [Component::new(), Component::new_direct()] {
        let input = PatchFeatures::new(&comp)
            .create_input(
                PatchBoundaryCurve::BRepEdge(cw_topology::EdgeId::new(0)),
                FeatureOperations::NewBodyFeatureOperation,
            )
            .unwrap();
        let id = add_patch(&mut comp, &input).unwrap();
        assert!(comp.feature(id).unwrap().parameters().is_empty());
    }
    let mut comp = Component::new();
    let input = PatchFeatures::new(&comp)
        .create_input(
            PatchBoundaryCurve::BRepEdge(cw_topology::EdgeId::new(0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
    add_patch(&mut comp, &input).unwrap();
    let extrude = comp.add_feature(FeatureClass::Extrude);
    let first = comp.feature(extrude).unwrap().parameters()[0];
    assert_eq!(comp.param(first).unwrap().name(), "d1");
}

/// The feature reads its boundary back as a collection, needs the roll and
/// is null on a direct design.
#[test]
fn patch_boundary_curve_readback_shape() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{FeatureErrorCode, PatchBoundaryCurve, PatchFeatures, add_patch};
    use cw_topology::EdgeId;
    let edge = PatchBoundaryCurve::BRepEdge(EdgeId::new(7));
    let mut comp = Component::new();
    let input = PatchFeatures::new(&comp)
        .create_input(edge.clone(), FeatureOperations::NewBodyFeatureOperation)
        .unwrap();
    let id = add_patch(&mut comp, &input).unwrap();
    let err = PatchFeatures::new(&comp)
        .item(0)
        .unwrap()
        .boundary_curve()
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    comp.roll_to(id).unwrap();
    assert_eq!(
        PatchFeatures::new(&comp)
            .item(0)
            .unwrap()
            .boundary_curve()
            .unwrap(),
        Some(vec![edge.clone()])
    );
    let mut direct = Component::new_direct();
    add_patch(&mut direct, &input).unwrap();
    assert_eq!(
        PatchFeatures::new(&direct)
            .item(0)
            .unwrap()
            .boundary_curve()
            .unwrap(),
        None
    );
}

/// The continuity arrays are cut to the boundary's BRep edges; a defaulted
/// weight reads −1; reading needs the roll.
#[test]
fn patch_continuity_length_at_add() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{FeatureErrorCode, PatchBoundaryCurve, PatchFeatures, add_patch};
    use cw_topology::EdgeId;
    let mut comp = Component::new();
    let mut input = PatchFeatures::new(&comp)
        .create_input(
            PatchBoundaryCurve::BRepEdge(EdgeId::new(0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
    input
        .set_continuity(
            Some(vec![1, 2, 0]),
            Some(vec![0.5; 3]),
            Some(vec![false; 3]),
        )
        .unwrap();
    let id = add_patch(&mut comp, &input).unwrap();
    let mut defaulted = PatchFeatures::new(&comp)
        .create_input(
            PatchBoundaryCurve::Collection(vec![
                cw_features::PathEntity::BRepEdge(EdgeId::new(0)),
                cw_features::PathEntity::BRepEdge(EdgeId::new(1)),
            ]),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
    defaulted
        .set_continuity(Some(vec![1]), Some(vec![0.5]), Some(vec![false]))
        .unwrap();
    let second = add_patch(&mut comp, &defaulted).unwrap();
    let err = PatchFeatures::new(&comp)
        .item(0)
        .unwrap()
        .get_continuity()
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    comp.roll_to(id).unwrap();
    assert_eq!(
        PatchFeatures::new(&comp)
            .item(0)
            .unwrap()
            .get_continuity()
            .unwrap(),
        Some((&[1][..], &[0.5][..], &[false][..]))
    );
    comp.roll_to(second).unwrap();
    assert_eq!(
        PatchFeatures::new(&comp)
            .item(1)
            .unwrap()
            .get_continuity()
            .unwrap(),
        Some((&[1, 0][..], &[0.5, -1.0][..], &[false, false][..]))
    );
}

/// Open boundaries: a direct design fails the add, a parametric one creates
/// the feature with an error; a collection with a gap fails `createInput`.
#[test]
fn patch_boundary_closedness_rules() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{
        FeatureErrorCode, FeatureHealthState, PatchBoundaryCurve, PatchFeatures, PathEntity,
        add_patch,
    };
    use cw_topology::{BodyId, EdgeId};
    let mut comp = Component::new();
    let input = PatchFeatures::new(&comp)
        .create_input(
            PatchBoundaryCurve::BRepEdge(EdgeId::new(0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
    assert!(add_patch(&mut comp, &input).is_ok());

    let sheet = square_sheet();
    let edges = sheet.edges();
    let one = PatchBoundaryCurve::Collection(vec![PathEntity::BRepEdge(edges[0])]);
    let mut direct = Component::new_direct();
    direct.register_body_geometry(BodyId::new(1), sheet.clone());
    let input = PatchFeatures::new(&direct)
        .create_input(one.clone(), FeatureOperations::NewBodyFeatureOperation)
        .unwrap();
    let err = add_patch(&mut direct, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(PatchFeatures::new(&direct).count(), 0);

    let mut parametric = Component::new();
    parametric.register_body_geometry(BodyId::new(1), sheet.clone());
    let input = PatchFeatures::new(&parametric)
        .create_input(one, FeatureOperations::NewBodyFeatureOperation)
        .unwrap();
    let id = add_patch(&mut parametric, &input).unwrap();
    assert_eq!(
        parametric.feature(id).unwrap().health_state(),
        FeatureHealthState::ErrorFeatureHealthState
    );
    let gap = PatchBoundaryCurve::Collection(vec![
        PathEntity::BRepEdge(edges[0]),
        PathEntity::BRepEdge(edges[2]),
    ]);
    let err = PatchFeatures::new(&parametric)
        .create_input(gap, FeatureOperations::NewBodyFeatureOperation)
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    // A single sheet edge gathers the whole closed rim.
    let rim = PatchFeatures::new(&parametric)
        .create_input(
            PatchBoundaryCurve::BRepEdge(edges[0]),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
    let Some(PatchBoundaryCurve::Path(path)) = rim.boundary_curve() else {
        panic!("a path");
    };
    assert_eq!(path.count(), 4);
}

/// The feature's `setContinuity` needs the roll and checks its arrays.
#[test]
fn patch_set_continuity_undo_commit() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{
        FeatureErrorCode, PatchBoundaryCurve, PatchFeature, PatchFeatures, add_patch,
    };
    use cw_topology::EdgeId;
    let mut comp = Component::new();
    let input = PatchFeatures::new(&comp)
        .create_input(
            PatchBoundaryCurve::BRepEdge(EdgeId::new(0)),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
    let id = add_patch(&mut comp, &input).unwrap();
    let err = PatchFeature::set_continuity(
        &mut comp,
        id,
        Some(vec![1]),
        Some(vec![0.5]),
        Some(vec![true]),
    )
    .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    comp.roll_to(id).unwrap();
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
    for (values, weights) in [(vec![1, 2], vec![0.5]), (vec![3], vec![0.5])] {
        let flips = vec![false; values.len()];
        let err =
            PatchFeature::set_continuity(&mut comp, id, Some(values), Some(weights), Some(flips))
                .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }
    let feature = PatchFeatures::new(&comp).item(0).unwrap();
    assert_eq!(
        feature.get_continuity().unwrap(),
        Some((&[1][..], &[0.5][..], &[true][..]))
    );
    assert!(!feature.is_group_edges().unwrap());
}

/// A bare input with no boundary fails `add` with code 2.
#[test]
fn patch_add_without_boundary_curve() {
    use cw_features::{FeatureErrorCode, PatchFeatureInput, PatchFeatures, add_patch};
    let mut comp = Component::new();
    let err = add_patch(&mut comp, &PatchFeatureInput::new()).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(PatchFeatures::new(&comp).count(), 0);
}

/// Registers a line from `a` to `b` on `entity`, with its free-edge flag and
/// an optional owner, and returns the entity.
fn register_path_line(
    entity: cw_features::PathEntity,
    a: (f64, f64),
    b: (f64, f64),
    free: bool,
    owner: Option<u64>,
) -> cw_features::PathEntity {
    use cw_features::{PathEntityGeometry, record_path_entity_geometry};
    use cw_geom::{Curve3D, Line3D};
    use cw_math::Point3;
    let line = Line3D::create_proper(Point3::new(a.0, a.1, 0.0), Point3::new(b.0, b.1, 0.0))
        .map(Curve3D::Line)
        .unwrap();
    let mut geometry = PathEntityGeometry::new(line, free);
    if let Some(owner) = owner {
        geometry = geometry.with_owner(owner);
    }
    record_path_entity_geometry(entity, geometry);
    entity
}

/// Registers a closed unit circle on `entity` and returns it.
fn register_path_circle(entity: cw_features::PathEntity, free: bool) -> cw_features::PathEntity {
    use cw_features::{PathEntityGeometry, record_path_entity_geometry};
    use cw_geom::{Circle3D, Curve3D};
    use cw_math::{Point3, Vector3};
    let circle =
        Circle3D::create_proper(Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0), 1.0)
            .map(Curve3D::Circle)
            .unwrap();
    record_path_entity_geometry(entity, PathEntityGeometry::new(circle, free));
    entity
}

/// A single curve or edge with a chaining option gathers its neighbours
/// within its owner; an isolated or unregistered entity gives itself.
#[test]
fn path_chained_neighbour_results() {
    use cw_features::{
        ChainedCurveOptions, ChainedCurveSource, Component, PathEntity, create_path,
    };
    use cw_geom::{Curve3D, Line3D};
    use cw_math::Point3;
    use cw_topology::EdgeId;

    let path = create_path(
        ChainedCurveSource::BRepEdge(EdgeId::new(3)),
        ChainedCurveOptions::TangentChainedCurves,
    )
    .unwrap();
    assert_eq!(path.entities(), &[PathEntity::BRepEdge(EdgeId::new(3))]);

    // Two collinear edges of one body chain tangentially; a corner edge does
    // not.
    let e1 = register_path_line(
        PathEntity::BRepEdge(EdgeId::new(961_001)),
        (0.0, 0.0),
        (1.0, 0.0),
        false,
        Some(961),
    );
    let e2 = register_path_line(
        PathEntity::BRepEdge(EdgeId::new(961_002)),
        (1.0, 0.0),
        (2.0, 0.0),
        false,
        Some(961),
    );
    let _e3 = register_path_line(
        PathEntity::BRepEdge(EdgeId::new(961_003)),
        (2.0, 0.0),
        (2.0, 1.0),
        false,
        Some(961),
    );
    let PathEntity::BRepEdge(seed) = e1 else {
        unreachable!()
    };
    let path = create_path(
        ChainedCurveSource::BRepEdge(seed),
        ChainedCurveOptions::TangentChainedCurves,
    )
    .unwrap();
    assert_eq!(path.entities(), &[e1, e2]);

    // A sketch walk with option 1 stops at a point used by three curves.
    let mut comp = Component::new();
    let line = |a: (f64, f64), b: (f64, f64)| {
        Curve3D::Line(
            Line3D::create_proper(Point3::new(a.0, a.1, 0.0), Point3::new(b.0, b.1, 0.0)).unwrap(),
        )
    };
    let a = comp.add_sketch_curve(line((0.0, 0.0), (1.0, 0.0)));
    let b = comp.add_sketch_curve(line((1.0, 0.0), (1.0, 1.0)));
    let c = comp.add_sketch_curve(line((1.0, 1.0), (2.0, 1.0)));
    let d = comp.add_sketch_curve(line((1.0, 1.0), (1.0, 2.0)));
    for (curve, ends) in [
        (a, ((0.0, 0.0), (1.0, 0.0))),
        (b, ((1.0, 0.0), (1.0, 1.0))),
        (c, ((1.0, 1.0), (2.0, 1.0))),
        (d, ((1.0, 1.0), (1.0, 2.0))),
    ] {
        register_path_line(
            PathEntity::SketchCurve(curve),
            ends.0,
            ends.1,
            false,
            Some(962),
        );
    }
    let path = create_path(
        ChainedCurveSource::SketchCurve(a),
        ChainedCurveOptions::ConnectedChainedCurves,
    )
    .unwrap();
    assert_eq!(
        path.entities(),
        &[PathEntity::SketchCurve(a), PathEntity::SketchCurve(b)]
    );
    // Option 2 needs tangency, so the corner stops the walk at once.
    let path = create_path(
        ChainedCurveSource::SketchCurve(a),
        ChainedCurveOptions::TangentChainedCurves,
    )
    .unwrap();
    assert_eq!(path.entities(), &[PathEntity::SketchCurve(a)]);
}

/// A closed edge, or option 0, gives the edge alone for any option value; an
/// open edge fails option 1 and out-of-range values with code 3; a
/// collection ignores the option.
#[test]
fn path_closed_edge_option_one() {
    use cw_features::error::{FeatureError, FeatureErrorCode};
    use cw_features::{ChainedCurveSource, PathEntity, create_path_raw};
    use cw_topology::EdgeId;

    let err = create_path_raw(Some(ChainedCurveSource::BRepEdge(EdgeId::new(0))), 1).unwrap_err();
    assert!(matches!(err, FeatureError::InvalidArgument("chainOptions")));
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    let closed = register_path_circle(PathEntity::BRepEdge(EdgeId::new(963_001)), false);
    for options in [1, 3, 4, 7] {
        let path = create_path_raw(
            Some(ChainedCurveSource::BRepEdge(EdgeId::new(963_001))),
            options,
        )
        .unwrap();
        assert_eq!(path.entities(), &[closed]);
    }
    register_path_line(
        PathEntity::BRepEdge(EdgeId::new(963_002)),
        (0.0, 0.0),
        (1.0, 0.0),
        false,
        None,
    );
    let err =
        create_path_raw(Some(ChainedCurveSource::BRepEdge(EdgeId::new(963_002))), 1).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert!(
        create_path_raw(
            Some(ChainedCurveSource::Collection(vec![PathEntity::BRepEdge(
                EdgeId::new(0)
            )])),
            9
        )
        .is_ok()
    );
    let err = create_path_raw(None, 0).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// Options 3 and 4 need a free edge, after the closed-edge exception; an
/// unregistered edge counts as free.
#[test]
fn path_free_edge_precondition() {
    use cw_features::error::FeatureErrorCode;
    use cw_features::{ChainedCurveOptions, ChainedCurveSource, PathEntity, create_path};
    use cw_topology::EdgeId;

    let options = [
        ChainedCurveOptions::OpenEdgesChainedCurves,
        ChainedCurveOptions::TangentAndOpenEdgesChainedCurves,
    ];
    for option in options {
        let path = create_path(ChainedCurveSource::BRepEdge(EdgeId::new(1)), option).unwrap();
        assert_eq!(path.entities(), &[PathEntity::BRepEdge(EdgeId::new(1))]);
    }
    register_path_line(
        PathEntity::BRepEdge(EdgeId::new(964_001)),
        (0.0, 0.0),
        (1.0, 0.0),
        false,
        None,
    );
    let closed = register_path_circle(PathEntity::BRepEdge(EdgeId::new(964_002)), false);
    let free = register_path_line(
        PathEntity::BRepEdge(EdgeId::new(964_003)),
        (0.0, 0.0),
        (1.0, 0.0),
        true,
        None,
    );
    for option in options {
        let err =
            create_path(ChainedCurveSource::BRepEdge(EdgeId::new(964_001)), option).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let path = create_path(ChainedCurveSource::BRepEdge(EdgeId::new(964_002)), option).unwrap();
        assert_eq!(path.entities(), &[closed]);
        let path = create_path(ChainedCurveSource::BRepEdge(EdgeId::new(964_003)), option).unwrap();
        assert_eq!(path.entities(), &[free]);
    }
}

/// A collection is chained in one pass in input order: items are reversed,
/// prepended or appended to meet the chain, and an item meeting neither end
/// is dropped.
#[test]
fn path_collection_end_to_end() {
    use cw_features::error::FeatureErrorCode;
    use cw_features::{
        ChainedCurveOptions, ChainedCurveSource, PathEntity, add_curves, create_path,
    };
    use cw_topology::EdgeId;

    let collection = |entities: Vec<PathEntity>| {
        create_path(
            ChainedCurveSource::Collection(entities),
            ChainedCurveOptions::NoChainedCurves,
        )
        .unwrap()
    };
    let a = register_path_line(
        PathEntity::BRepEdge(EdgeId::new(965_001)),
        (0.0, 0.0),
        (1.0, 0.0),
        false,
        None,
    );
    let b = register_path_line(
        PathEntity::BRepEdge(EdgeId::new(965_002)),
        (1.0, 0.0),
        (2.0, 0.0),
        false,
        None,
    );
    let c = register_path_line(
        PathEntity::BRepEdge(EdgeId::new(965_003)),
        (5.0, 5.0),
        (6.0, 5.0),
        false,
        None,
    );
    let b_rev = register_path_line(
        PathEntity::BRepEdge(EdgeId::new(965_004)),
        (2.0, 0.0),
        (1.0, 0.0),
        false,
        None,
    );

    assert_eq!(collection(vec![a, c, b]).entities(), &[a, b]);
    let path = collection(vec![b, a]);
    assert_eq!(path.entities(), &[a, b]);
    assert!((0..2).all(|i| !path.entity_view(i).unwrap().is_opposed_to_entity()));
    let path = collection(vec![a, b_rev]);
    assert_eq!(path.entities(), &[a, b_rev]);
    assert!(path.entity_view(1).unwrap().is_opposed_to_entity());
    assert_eq!(collection(vec![a, c]).entities(), &[a]);

    let err = create_path(
        ChainedCurveSource::Collection(vec![]),
        ChainedCurveOptions::NoChainedCurves,
    )
    .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);

    let unregistered = vec![
        PathEntity::BRepEdge(EdgeId::new(0)),
        PathEntity::BRepEdge(EdgeId::new(1)),
    ];
    assert_eq!(
        collection(unregistered.clone()).entities(),
        unregistered.as_slice()
    );

    // addCurves chains the existing entities and the new ones again.
    let mut path = collection(vec![b]);
    assert!(
        add_curves(
            &mut path,
            ChainedCurveSource::Collection(vec![a]),
            ChainedCurveOptions::NoChainedCurves
        )
        .unwrap()
    );
    assert_eq!(path.entities(), &[a, b]);
    let err = add_curves(
        &mut path,
        ChainedCurveSource::Collection(vec![]),
        ChainedCurveOptions::NoChainedCurves,
    )
    .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
}

/// The 4 × 4 × 2 box split into its open five-face body and its top face.
fn box_split_at_top() -> (cw_brep::BRepBody, cw_brep::BRepBody) {
    let body = z_box(0.0, 2.0);
    let top: Vec<cw_topology::FaceId> = body
        .faces()
        .into_iter()
        .filter(|f| {
            let topo = body.topology();
            topo.face_loops(*f).iter().all(|l| {
                topo.loop_coedges(*l).iter().all(|c| {
                    let edge = topo.edge(topo.coedge(*c).unwrap().edge).unwrap();
                    [edge.start, edge.end]
                        .iter()
                        .all(|v| (topo.vertex(*v).unwrap().point.z - 2.0).abs() < 1e-9)
                })
            })
        })
        .collect();
    assert_eq!(top.len(), 1);
    let others: Vec<cw_topology::FaceId> = body
        .faces()
        .into_iter()
        .filter(|f| !top.contains(f))
        .collect();
    let mut open = body.clone();
    open.remove_faces(&top);
    let mut lid = body;
    lid.remove_faces(&others);
    (open, lid)
}

/// The stitch name key and display name.
#[test]
fn stitch_default_name_key() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, FeatureClass, StitchFeatures, ValueInput, add_stitch};
    use cw_topology::BodyId;

    assert_eq!(
        FeatureClass::Stitch.default_name_key(),
        "FeatureSurfaceStitch"
    );
    assert_eq!(
        FeatureClass::Stitch.class_type(),
        "cw::fusion::StitchFeature"
    );
    assert_eq!(FeatureClass::Stitch.default_name(), "SurfaceStitch");
    assert!(FeatureClass::Stitch.is_proxyable());
    let mut comp = Component::new();
    let input = StitchFeatures::create_input(
        vec![BodyId::new(0)],
        ValueInput::Real(0.01),
        FeatureOperations::NewBodyFeatureOperation,
    );
    let id = add_stitch(&mut comp, &input).unwrap().unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "SurfaceStitch1");
}

/// The tolerance is one length parameter with role `StitchingTolerence`; a
/// direct design creates no feature.
#[test]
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
    let id = add_stitch(&mut comp, &input).unwrap().unwrap();
    assert_eq!(comp.feature(id).unwrap().parameters().len(), 1);
    let feature = StitchFeatures::new(&comp).item(0).unwrap();
    let tolerance = feature.tolerance().unwrap();
    assert_eq!(tolerance.role(), "StitchingTolerence");
    assert_eq!(tolerance.units(), "cm");

    let mut direct = Component::new_direct();
    assert_eq!(add_stitch(&mut direct, &input).unwrap(), None);
    assert_eq!(StitchFeatures::new(&direct).count(), 0);
}

/// The operation is range-checked at createInput and both setters; the input
/// defaults to new body; the feature setter needs a solid result.
#[test]
fn stitch_operation_filter_unconfirmed() {
    use cw_features::error::FeatureErrorCode;
    use cw_features::extrude::FeatureOperations;
    use cw_features::{
        Component, StitchFeature, StitchFeatureInput, StitchFeatures, ValueInput, add_stitch,
    };
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let mut input = StitchFeatureInput::new();
    assert_eq!(input.operation(), 3);
    input
        .set_stitch_surfaces(Some(vec![BodyId::new(0)]))
        .unwrap();
    input.set_tolerance(Some(ValueInput::Real(0.01))).unwrap();
    add_stitch(&mut comp, &input).unwrap();
    assert_eq!(
        StitchFeatures::new(&comp).item(0).unwrap().operation(),
        Ok(3)
    );

    let raw = |surfaces, tolerance, op| StitchFeatures::create_input_raw(surfaces, tolerance, op);
    let err = raw(Some(vec![BodyId::new(0)]), Some(ValueInput::Real(0.01)), 9).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert!(matches!(
        raw(None, None, 9).unwrap_err(),
        cw_features::error::FeatureError::NullArgument("stitchSurfaces")
    ));
    assert!(matches!(
        raw(Some(vec![]), None, 9).unwrap_err(),
        cw_features::error::FeatureError::NullArgument("tolerance")
    ));
    for bad in [5, -1] {
        assert_eq!(
            input.set_operation_raw(bad).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(input.operation(), 3);
    }
    for good in 0..=4 {
        assert_eq!(input.set_operation_raw(good), Ok(true));
    }

    // Two surfaces that sew shut make a solid: the operation can be changed
    // once the timeline is rolled to the feature.
    let (open, lid) = box_split_at_top();
    let mut comp = Component::new();
    comp.register_body_geometry(BodyId::new(1), open);
    comp.register_body_geometry(BodyId::new(2), lid);
    let input = StitchFeatures::create_input(
        vec![BodyId::new(1), BodyId::new(2)],
        ValueInput::Real(0.01),
        FeatureOperations::NewBodyFeatureOperation,
    );
    let solid = add_stitch(&mut comp, &input).unwrap().unwrap();
    let err = StitchFeature::set_operation_raw(&mut comp, solid, 0).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    comp.roll_to(solid).unwrap();
    assert_eq!(
        StitchFeature::set_operation_raw(&mut comp, solid, 5)
            .unwrap_err()
            .code(),
        FeatureErrorCode::BadApiCallError
    );
    assert_eq!(
        StitchFeature::set_operation_raw(&mut comp, solid, 4)
            .unwrap_err()
            .code(),
        FeatureErrorCode::BadApiCallError
    );
    assert_eq!(
        StitchFeature::set_operation_raw(&mut comp, solid, 0),
        Ok(true)
    );
    assert_eq!(
        StitchFeatures::new(&comp).item(0).unwrap().operation(),
        Ok(0)
    );

    // A stitch that stays open cannot change its operation.
    let mut comp = Component::new();
    let (open, _) = box_split_at_top();
    comp.register_body_geometry(BodyId::new(1), open);
    let input = StitchFeatures::create_input(
        vec![BodyId::new(1)],
        ValueInput::Real(0.01),
        FeatureOperations::NewBodyFeatureOperation,
    );
    let id = add_stitch(&mut comp, &input).unwrap().unwrap();
    comp.roll_to(id).unwrap();
    let err = StitchFeature::set_operation_raw(&mut comp, id, 0).unwrap_err();
    assert!(matches!(
        err,
        cw_features::error::FeatureError::InvalidArgument("cannot perform operation")
    ));
}

/// An empty surface list is stored by createInput and fails `add` with code
/// 2; a solid body fails with code 3.
#[test]
fn stitch_add_empty_surfaces() {
    use cw_features::error::FeatureErrorCode;
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, StitchFeatures, ValueInput, add_stitch};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let input = StitchFeatures::create_input(
        Vec::new(),
        ValueInput::Real(0.01),
        FeatureOperations::NewBodyFeatureOperation,
    );
    let err = add_stitch(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(StitchFeatures::new(&comp).count(), 0);

    comp.register_body_geometry(BodyId::new(3), z_box(0.0, 2.0));
    let input = StitchFeatures::create_input(
        vec![BodyId::new(3)],
        ValueInput::Real(0.01),
        FeatureOperations::NewBodyFeatureOperation,
    );
    let err = add_stitch(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(StitchFeatures::new(&comp).count(), 0);
}

/// A thicken input over one face with the given thickness and operation.
fn thicken_input(
    faces: Vec<cw_topology::FaceId>,
    thickness: f64,
    symmetric: bool,
    operation: cw_features::extrude::FeatureOperations,
) -> cw_features::ThickenFeatureInput {
    cw_features::ThickenFeatures::create_input(
        faces,
        cw_features::ValueInput::Real(thickness),
        symmetric,
        operation,
        true,
    )
}

/// The thicken name key and display name.
#[test]
fn thicken_default_name_key() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, FeatureClass, add_thicken};
    use cw_topology::FaceId;

    assert_eq!(FeatureClass::Thicken.default_name_key(), "FeatureThicken");
    assert_eq!(
        FeatureClass::Thicken.class_type(),
        "cw::fusion::ThickenFeature"
    );
    assert_eq!(FeatureClass::Thicken.default_name(), "Thicken");
    assert!(FeatureClass::Thicken.is_proxyable());
    let mut comp = Component::new();
    let input = thicken_input(
        vec![FaceId::new(0)],
        0.25,
        false,
        FeatureOperations::NewBodyFeatureOperation,
    );
    let id = add_thicken(&mut comp, &input).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "Thicken1");
}

/// The thickness parameter has role `Thickness` in cm; a direct feature has
/// none and the readback is code 3.
#[test]
fn thicken_thickness_role_provisional() {
    use cw_features::error::FeatureErrorCode;
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, ThickenFeatures, add_thicken};
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let input = thicken_input(
        vec![FaceId::new(0)],
        0.25,
        false,
        FeatureOperations::NewBodyFeatureOperation,
    );
    add_thicken(&mut comp, &input).unwrap();
    let feature = ThickenFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.thickness().unwrap().role(), "Thickness");
    assert_eq!(feature.thickness().unwrap().units(), "cm");

    let mut direct = Component::new_direct();
    add_thicken(&mut direct, &input).unwrap();
    let feature = ThickenFeatures::new(&direct).item(0).unwrap();
    assert_eq!(
        feature.thickness().unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
}

/// The operation is range-checked at createInput and both setters; the input
/// defaults to new body; an edit refuses a new-component operation.
#[test]
fn thicken_operation_filter_unconfirmed() {
    use cw_features::error::FeatureErrorCode;
    use cw_features::{
        Component, ThickenFeature, ThickenFeatureInput, ThickenFeatures, ThickenTypes, ValueInput,
        add_thicken,
    };
    use cw_topology::FaceId;

    let fresh = ThickenFeatureInput::new();
    assert_eq!(fresh.operation(), 3);
    assert!(fresh.is_chain_selection());
    assert!(!fresh.is_symmetric());
    assert_eq!(fresh.thicken_type(), ThickenTypes::SharpThickenType);

    let mut comp = Component::new();
    let mut input = ThickenFeatureInput::new();
    input.set_input_faces(Some(vec![FaceId::new(0)])).unwrap();
    input.set_thickness(Some(ValueInput::Real(0.25))).unwrap();
    let id = add_thicken(&mut comp, &input).unwrap();
    assert_eq!(
        ThickenFeatures::new(&comp).item(0).unwrap().operation(),
        Some(3)
    );

    for bad in [9, -1] {
        let err = ThickenFeatures::create_input_raw(
            Some(vec![FaceId::new(0)]),
            Some(ValueInput::Real(0.25)),
            false,
            bad,
            true,
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }
    assert_eq!(
        input.set_operation_raw(5).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    assert_eq!(input.operation(), 3);

    assert_eq!(
        ThickenFeature::set_operation_raw(&mut comp, id, 0)
            .unwrap_err()
            .code(),
        FeatureErrorCode::BadApiCallError
    );
    comp.roll_to(id).unwrap();
    assert_eq!(
        ThickenFeature::set_operation_raw(&mut comp, id, 5)
            .unwrap_err()
            .code(),
        FeatureErrorCode::BadApiCallError
    );
    assert_eq!(
        ThickenFeature::set_operation_raw(&mut comp, id, 4)
            .unwrap_err()
            .code(),
        FeatureErrorCode::BadApiCallError
    );
    ThickenFeature::set_operation_raw(&mut comp, id, 0).unwrap();
    assert_eq!(
        ThickenFeatures::new(&comp).item(0).unwrap().operation(),
        Some(0)
    );
}

/// An empty face list is stored by createInput; at `add` it creates no
/// feature (code 2), or for a cut finds no target (code 3). A face of a solid
/// body and a zero thickness are code 3.
#[test]
fn thicken_add_empty_faces() {
    use cw_features::error::FeatureErrorCode;
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, ThickenFeatures, add_thicken};
    use cw_topology::{BodyId, FaceId};

    let mut comp = Component::new();
    let input = thicken_input(
        Vec::new(),
        0.25,
        false,
        FeatureOperations::NewBodyFeatureOperation,
    );
    assert!(input.input_faces().is_empty());
    assert_eq!(
        add_thicken(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::InternalValidationError
    );
    let input = thicken_input(
        Vec::new(),
        0.25,
        false,
        FeatureOperations::CutFeatureOperation,
    );
    assert_eq!(
        add_thicken(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    assert_eq!(ThickenFeatures::new(&comp).count(), 0);

    comp.register_body_geometry(BodyId::new(0), z_box(0.0, 2.0));
    let input = thicken_input(
        vec![FaceId::new(0)],
        0.25,
        false,
        FeatureOperations::NewBodyFeatureOperation,
    );
    assert_eq!(
        add_thicken(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    let mut comp = Component::new();
    let input = thicken_input(
        vec![FaceId::new(0)],
        0.0,
        false,
        FeatureOperations::NewBodyFeatureOperation,
    );
    assert_eq!(
        add_thicken(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    assert_eq!(ThickenFeatures::new(&comp).count(), 0);
}

/// The input carries a target base feature, and `add` checks it first.
#[test]
fn thicken_input_target_base_feature_gap() {
    use cw_features::base_feature::{BaseFeature, BaseFeatureFeatures};
    use cw_features::error::FeatureErrorCode;
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, ThickenFeatures, add_thicken};
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let base = BaseFeatureFeatures::add(&mut comp).unwrap();
    let mut input = thicken_input(
        vec![FaceId::new(0)],
        0.25,
        false,
        FeatureOperations::NewBodyFeatureOperation,
    );
    assert!(input.set_target_base_feature(Some(base)));
    assert_eq!(input.target_base_feature(), Some(base));
    assert_eq!(
        add_thicken(&mut comp, &input).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    assert_eq!(ThickenFeatures::new(&comp).count(), 0);
    BaseFeature::start_edit(&mut comp, base);
    assert!(add_thicken(&mut comp, &input).is_ok());
    input.set_target_base_feature(None);
    assert!(input.target_base_feature().is_none());
}

/// A symmetric thicken keeps the thickness as given, written the way the
/// input value is written.
#[test]
fn thicken_symmetric_thickness_doubling() {
    use cw_features::extrude::FeatureOperations;
    use cw_features::{Component, ThickenFeatures, ValueInput, add_thicken};
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let input = thicken_input(
        vec![FaceId::new(0)],
        0.25,
        true,
        FeatureOperations::NewBodyFeatureOperation,
    );
    add_thicken(&mut comp, &input).unwrap();
    let feature = ThickenFeatures::new(&comp).item(0).unwrap();
    let param = feature.thickness().unwrap();
    let ctx = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    assert!((param.value(&ctx).unwrap() - 0.25).abs() < 1e-12);
    assert_eq!(
        param.expression(),
        comp.value_expression("Thickness", &ValueInput::Real(0.25))
    );
}

/// The surface delete face name key and display name.
#[test]
fn surface_delete_face_default_name_key() {
    use cw_features::{Component, FeatureClass, add_surface_delete_face};

    assert_eq!(
        FeatureClass::SurfaceDeleteFace.default_name_key(),
        "FeatureSurfaceDeleteFace"
    );
    let mut comp = Component::new();
    let first = add_surface_delete_face(&mut comp, vec![cw_topology::FaceId::new(0)])
        .unwrap()
        .unwrap();
    let second = add_surface_delete_face(&mut comp, vec![cw_topology::FaceId::new(1)])
        .unwrap()
        .unwrap();
    assert_eq!(comp.feature(first).unwrap().name(), "SurfaceDeleteFace1");
    assert_eq!(comp.feature(second).unwrap().name(), "SurfaceDeleteFace2");
}

/// The `deletedFaces` setter runs the full edit gate.
#[test]
fn surface_delete_face_setter_runs_no_rollback_gate() {
    use cw_features::error::FeatureErrorCode;
    use cw_features::{
        Component, SurfaceDeleteFaceFeature, SurfaceDeleteFaceFeatures, add_surface_delete_face,
    };
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let id = add_surface_delete_face(&mut comp, vec![FaceId::new(0)])
        .unwrap()
        .unwrap();
    let err =
        SurfaceDeleteFaceFeature::set_deleted_faces(&mut comp, id, Some(vec![FaceId::new(5)]))
            .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let view = SurfaceDeleteFaceFeatures::new(&comp).item(0).unwrap();
    assert_eq!(view.deleted_faces(), Some(&[FaceId::new(0)][..]));
    comp.roll_to(id).unwrap();
    let err = SurfaceDeleteFaceFeature::set_deleted_faces(&mut comp, id, None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(
        SurfaceDeleteFaceFeature::set_deleted_faces(&mut comp, id, Some(vec![FaceId::new(5)])),
        Ok(true)
    );
    let view = SurfaceDeleteFaceFeatures::new(&comp).item(0).unwrap();
    assert_eq!(view.deleted_faces(), Some(&[FaceId::new(5)][..]));
    comp.set_suppressed(id, true).unwrap();
    comp.roll_to(id).unwrap();
    let err =
        SurfaceDeleteFaceFeature::set_deleted_faces(&mut comp, id, Some(vec![FaceId::new(6)]))
            .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    let mut direct = Component::new_direct();
    let id = add_surface_delete_face(&mut direct, vec![FaceId::new(0)])
        .unwrap()
        .unwrap();
    let err =
        SurfaceDeleteFaceFeature::set_deleted_faces(&mut direct, id, Some(vec![FaceId::new(5)]))
            .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// An empty face list makes nothing: `add` returns no feature and records no
/// error.
#[test]
fn surface_delete_face_add_empty_faces() {
    use cw_features::{Component, SurfaceDeleteFaceFeatures, add_surface_delete_face};

    let mut comp = Component::new();
    cw_features::error::clear_last_error();
    assert_eq!(add_surface_delete_face(&mut comp, Vec::new()), Ok(None));
    assert_eq!(SurfaceDeleteFaceFeatures::new(&comp).count(), 0);
    assert_eq!(
        cw_features::error::get_last_error().code(),
        cw_features::error::FeatureErrorCode::Ok
    );
}

/// Copy and cut pastes are named from their own keys.
#[test]
fn paste_timeline_name_source() {
    use cw_features::{
        Component, CopyPasteBodies, CutPasteBodies, FeatureClass, add_copy_paste_bodies,
        add_cut_paste_bodies,
    };
    use cw_topology::BodyId;

    assert_eq!(
        FeatureClass::CopyPasteBodies.default_name_key(),
        "FeatureCopyPasteBodies"
    );
    assert_eq!(
        FeatureClass::CutPasteBodies.default_name_key(),
        "FeatureCutPasteBodies"
    );
    let mut comp = Component::new();
    add_copy_paste_bodies(&mut comp, vec![BodyId::new(0)]).unwrap();
    add_cut_paste_bodies(&mut comp, vec![BodyId::new(1)]).unwrap();
    add_copy_paste_bodies(&mut comp, vec![BodyId::new(2)]).unwrap();
    let copies = CopyPasteBodies::new(&comp);
    assert_eq!(
        copies.item(0).unwrap().feature().unwrap().name(),
        "CopyPasteBodies1"
    );
    assert_eq!(
        copies.item(1).unwrap().feature().unwrap().name(),
        "CopyPasteBodies2"
    );
    let cut = CutPasteBodies::new(&comp).item(0).unwrap();
    assert_eq!(cut.feature().unwrap().name(), "CutPasteBodies1");
}

/// An empty source list creates no feature (code 2); a direct design is
/// refused first (code 3).
#[test]
fn paste_add_empty_source_bodies() {
    use cw_features::error::FeatureErrorCode;
    use cw_features::{
        Component, CopyPasteBodies, CutPasteBodies, add_copy_paste_bodies, add_cut_paste_bodies,
    };
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let err = add_copy_paste_bodies(&mut comp, Vec::new()).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    let err = add_cut_paste_bodies(&mut comp, Vec::new()).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(CopyPasteBodies::new(&comp).count(), 0);
    assert_eq!(CutPasteBodies::new(&comp).count(), 0);

    let mut direct = Component::new_direct();
    let err = add_copy_paste_bodies(&mut direct, vec![BodyId::new(0)]).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = add_cut_paste_bodies(&mut direct, Vec::new()).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    // A cut skips the bodies already in the target, and with none left
    // creates nothing.
    comp.register_body(BodyId::new(4));
    let err = add_cut_paste_bodies(&mut comp, vec![BodyId::new(4)]).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
}

/// An empty face list makes nothing: `add` returns no feature and records no
/// error.
#[test]
fn delete_face_add_empty_faces() {
    use cw_features::{Component, DeleteFaceFeatures, add_delete_face};

    let mut comp = Component::new();
    cw_features::error::clear_last_error();
    assert_eq!(add_delete_face(&mut comp, Vec::new()), Ok(None));
    assert_eq!(DeleteFaceFeatures::new(&comp).count(), 0);
    assert_eq!(
        cw_features::error::get_last_error().code(),
        cw_features::error::FeatureErrorCode::Ok
    );
}

/// The face setter runs a null check and the full edit gate before the edit.
#[test]
fn delete_face_heal_failure_unmodelled() {
    use cw_features::error::FeatureErrorCode;
    use cw_features::{Component, DeleteFaceFeature, DeleteFaceFeatures, add_delete_face};
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let id = add_delete_face(&mut comp, vec![FaceId::new(0), FaceId::new(1)])
        .unwrap()
        .unwrap();
    let err = DeleteFaceFeature::set_deleted_faces(&mut comp, id, Some(vec![FaceId::new(5)]))
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    comp.roll_to(id).unwrap();
    let err = DeleteFaceFeature::set_deleted_faces(&mut comp, id, None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(
        DeleteFaceFeature::set_deleted_faces(&mut comp, id, Some(vec![FaceId::new(5)])),
        Ok(true)
    );
    assert_eq!(
        DeleteFaceFeatures::new(&comp)
            .item(0)
            .unwrap()
            .deleted_faces()
            .unwrap(),
        &[FaceId::new(5)][..]
    );
    comp.set_suppressed(id, true).unwrap();
    comp.roll_to(id).unwrap();
    let err = DeleteFaceFeature::set_deleted_faces(&mut comp, id, Some(vec![FaceId::new(6)]))
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// The copy `sourceBody` read is ungated; the cut read needs the timeline
/// rolled to the feature.
#[test]
fn paste_source_body_gate_asymmetry() {
    use cw_features::{
        Component, CopyPasteBodies, CutPasteBodies, add_copy_paste_bodies, add_cut_paste_bodies,
    };
    use cw_topology::BodyId;

    let mut comp = Component::new();
    add_copy_paste_bodies(&mut comp, vec![BodyId::new(0)]).unwrap();
    let cut_id = add_cut_paste_bodies(&mut comp, vec![BodyId::new(1)]).unwrap();
    assert_eq!(
        CopyPasteBodies::new(&comp)
            .item(0)
            .unwrap()
            .source_body()
            .unwrap(),
        &[BodyId::new(0)][..]
    );
    let err = CutPasteBodies::new(&comp)
        .item(0)
        .unwrap()
        .source_body()
        .unwrap_err();
    assert_eq!(err.code(), cw_features::FeatureErrorCode::BadApiCallError);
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

/// A source design saved at `version`, with its name in the catalogue.
fn saved_source(name: &str, version: u64) -> Component {
    use std::sync::atomic::{AtomicU64, Ordering};
    static NEXT: AtomicU64 = AtomicU64::new(1);
    let source = Component::new();
    let lineage =
        cw_features::LineageId::new(u128::from(9_000_000 + NEXT.fetch_add(1, Ordering::Relaxed)));
    cw_features::bind_design_lineage(source.design_id(), lineage);
    cw_features::record_source_version(lineage, version);
    cw_features::register_source_design(source.design_id(), name);
    source
}

/// A design cannot derive from itself; a null source is code 3.
#[test]
fn derive_design_identity_flat_scope() {
    use cw_features::{Component, DeriveFeatures};

    let comp = Component::new();
    let other = Component::new();
    assert!(DeriveFeatures::create_input(&comp, other.design_id()).is_ok());
    let err = DeriveFeatures::create_input(&comp, comp.design_id()).unwrap_err();
    assert_eq!(err.code(), cw_features::FeatureErrorCode::BadApiCallError);
    let err = DeriveFeatures::create_input_raw(&comp, None).unwrap_err();
    assert_eq!(err.code(), cw_features::FeatureErrorCode::BadApiCallError);
}

/// The source list accepts the derivable kinds in order and refuses a flat
/// pattern, any other entity, an empty list and an entity of another design.
#[test]
fn derive_entity_raw_representation() {
    use cw_features::{DeriveEntity, DeriveFeatures, FeatureErrorCode, register_source_entity};
    use cw_topology::BodyId;

    let comp = Component::new();
    let other = Component::new();
    let third = Component::new();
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
        DeriveEntity::Canvas(10),
    ];
    input.set_source_entities(Some(entities.clone())).unwrap();
    assert_eq!(input.source_entities(), &entities[..]);
    for bad in [DeriveEntity::FlatPattern(9), DeriveEntity::Other(11)] {
        let err = input
            .set_source_entities(Some(vec![DeriveEntity::Sketch(8), bad]))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(input.source_entities(), &entities[..]);
    }
    let err = input.set_source_entities(Some(vec![])).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    register_source_entity(third.design_id(), DeriveEntity::Sketch(77_001));
    let err = input
        .set_source_entities(Some(vec![DeriveEntity::Sketch(77_001)]))
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// `breakLink` leaves one base feature in the derive's place and removes the
/// derive; the derived bodies stay.
#[test]
fn derive_break_link_aftermath() {
    use cw_features::base_feature::BaseFeatureFeatures;
    use cw_features::{Component, DeriveEntity, DeriveFeature, DeriveFeatures, add_derive};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let source = saved_source("Src", 3);
    comp.register_body(BodyId::new(0));
    comp.register_body(BodyId::new(1));
    let mut input = DeriveFeatures::create_input(&comp, source.design_id()).unwrap();
    input
        .set_source_entities(Some(vec![
            DeriveEntity::BRepBody(BodyId::new(0)),
            DeriveEntity::BRepBody(BodyId::new(1)),
        ]))
        .unwrap();
    let first = cw_features::add_base_feature(&mut comp).unwrap();
    let id = add_derive(&mut comp, Some(&input)).unwrap();
    let index = comp.feature(id).unwrap().timeline_object().unwrap();
    assert!(DeriveFeature::break_link(&mut comp, id).unwrap());
    assert_eq!(DeriveFeatures::new(&comp).count(), 0);
    let bases = BaseFeatureFeatures::new(&comp);
    assert_eq!(bases.count(), 2);
    let new_base = (0..2)
        .map(|i| bases.item(i).unwrap().id())
        .find(|b| *b != first)
        .unwrap();
    assert_eq!(
        comp.feature(new_base).unwrap().timeline_object(),
        Some(index)
    );
    assert!(comp.owns_body(BodyId::new(0)) && comp.owns_body(BodyId::new(1)));
}

/// The derive keeps the source lineage and version; unmapped lookups fail.
#[test]
fn derive_document_reference_unmodelled() {
    use cw_features::{Component, DeriveEntity, DeriveFeatures, FeatureErrorCode, add_derive};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let source = saved_source("Src", 3);
    let input = DeriveFeatures::create_input(&comp, source.design_id()).unwrap();
    add_derive(&mut comp, Some(&input)).unwrap();
    let feature = DeriveFeatures::new(&comp).item(0).unwrap();
    let reference = feature.document_reference().unwrap();
    assert_eq!(
        Some(reference.lineage),
        cw_features::design_lineage(source.design_id())
    );
    assert_eq!(reference.version, 3);
    let err = feature
        .get_derived_entity(DeriveEntity::BRepBody(BodyId::new(4)))
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = feature
        .get_source_entity(DeriveEntity::BRepBody(BodyId::new(4)))
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// A fresh input derives nothing and still adds; the setters refuse an
/// empty source list.
#[test]
fn derive_add_empty_source_entities() {
    use cw_features::{Component, DeriveFeatures, FeatureErrorCode, add_derive};

    let mut comp = Component::new();
    let source = saved_source("Src", 1);
    let mut input = DeriveFeatures::create_input(&comp, source.design_id()).unwrap();
    add_derive(&mut comp, Some(&input)).unwrap();
    let feature = DeriveFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.source_entities().unwrap().unwrap(), &[][..]);
    let err = input.set_source_entities(Some(vec![])).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// The derive is named after the source design and the version derived.
#[test]
fn derive_timeline_name() {
    use cw_features::{Component, DeriveFeatures, add_derive};

    let mut comp = Component::new();
    let source = saved_source("Src", 3);
    let input = DeriveFeatures::create_input(&comp, source.design_id()).unwrap();
    let id = add_derive(&mut comp, Some(&input)).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "Src v3");
}

/// A null exclusion list clears the exclusions.
#[test]
fn derive_input_null_excluded_entities() {
    use cw_features::{Component, DeriveEntity, DeriveFeatures};
    use cw_topology::BodyId;

    let comp = Component::new();
    let other = Component::new();
    let mut input = DeriveFeatures::create_input(&comp, other.design_id()).unwrap();
    input
        .set_excluded_entities(Some(vec![DeriveEntity::BRepBody(BodyId::new(0))]))
        .unwrap();
    input.set_excluded_entities(None).unwrap();
    assert!(input.excluded_entities().is_empty());
    input.set_excluded_entities(Some(vec![])).unwrap();
}

/// The source design, source and excluded entities load the source first;
/// an unloadable source is code 3, while the option flags still answer.
#[test]
fn derive_load_failure_getters() {
    use cw_features::{
        Component, DeriveFeatures, FeatureErrorCode, add_derive, set_source_design_available,
    };

    let mut comp = Component::new();
    let source = saved_source("Src", 2);
    let input = DeriveFeatures::create_input(&comp, source.design_id()).unwrap();
    add_derive(&mut comp, Some(&input)).unwrap();
    let feature = DeriveFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.source_design().unwrap(), Some(source.design_id()));
    set_source_design_available(source.design_id(), false);
    assert_eq!(
        feature.source_design().unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    assert_eq!(
        feature.source_entities().unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    assert_eq!(
        feature.excluded_entities().unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    assert_eq!(feature.is_place_objects_at_origin(), Some(false));
}

/// `setSourceEntities` returns true or fails, replacing both lists only on
/// success; it needs no roll-back.
#[test]
fn derive_set_source_entities_bool() {
    use cw_features::{
        Component, DeriveEntity, DeriveFeature, DeriveFeatures, FeatureErrorCode, add_derive,
    };
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let source = saved_source("Src", 2);
    let input = DeriveFeatures::create_input(&comp, source.design_id()).unwrap();
    let id = add_derive(&mut comp, Some(&input)).unwrap();
    let body = |i| DeriveEntity::BRepBody(BodyId::new(i));
    assert_eq!(
        DeriveFeature::set_source_entities(
            &mut comp,
            id,
            Some(vec![body(0), body(1)]),
            Some(vec![body(1)])
        ),
        Ok(true)
    );
    let feature = DeriveFeatures::new(&comp).item(0).unwrap();
    assert_eq!(
        feature.source_entities().unwrap().unwrap(),
        &[body(0), body(1)][..]
    );
    assert_eq!(
        feature.excluded_entities().unwrap().unwrap(),
        &[body(1)][..]
    );
    let err =
        DeriveFeature::set_source_entities(&mut comp, id, Some(vec![]), Some(vec![])).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let feature = DeriveFeatures::new(&comp).item(0).unwrap();
    assert_eq!(
        feature.source_entities().unwrap().unwrap(),
        &[body(0), body(1)][..]
    );
    assert_eq!(
        DeriveFeature::set_source_entities(&mut comp, id, Some(vec![body(2)]), Some(vec![])),
        Ok(true)
    );
}

/// The owned-item readers are not gated, and the mesh bodies always read
/// empty.
#[test]
fn base_owned_items_opaque_handles() {
    use cw_features::{BaseFeatureFeatures, add_base_feature};

    let mut comp = Component::new();
    let id = add_base_feature(&mut comp).unwrap();
    let check = |comp: &Component| {
        let feature = BaseFeatureFeatures::new(comp).item(0).unwrap();
        assert!(feature.construction_planes().unwrap().is_empty());
        assert!(feature.construction_axes().unwrap().is_empty());
        assert!(feature.construction_points().unwrap().is_empty());
        assert!(feature.sketches().unwrap().is_empty());
        assert!(feature.mesh_bodies().unwrap().is_empty());
    };
    check(&comp);
    comp.roll_to(id).unwrap();
    check(&comp);
}

/// `finishEdit` keeps the sources; `updateBody` accepts a source body and
/// refuses any other with code 3, in or out of edit.
#[test]
fn base_body_copies_compute_layer() {
    use cw_features::{BaseFeature, BaseFeatureFeatures, FeatureErrorCode, add_base_feature};
    use cw_topology::BodyId;

    let mut comp = Component::new();
    let id = add_base_feature(&mut comp).unwrap();
    let mut state = cw_features::BaseFeatureState::new();
    state.set_source_bodies(vec![BodyId::new(0)]);
    comp.set_base_feature_state(id, state);
    for editing in [true, false] {
        if editing {
            BaseFeature::start_edit(&mut comp, id);
        } else {
            assert!(BaseFeature::finish_edit(&mut comp, id));
        }
        let feature = BaseFeatureFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.source_bodies().unwrap(), &[BodyId::new(0)][..]);
        assert_eq!(
            feature.update_body(BodyId::new(0), BodyId::new(1)),
            Ok(true)
        );
        let err = feature
            .update_body(BodyId::new(7), BodyId::new(1))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }
}

/// A form toggles edit mode and is named from its class.
#[test]
fn form_tspline_members_unmodelled() {
    use cw_features::{Component, FormFeature, FormFeatures, add_form};

    let mut comp = Component::new();
    let id = add_form(&mut comp).unwrap();
    assert!(!comp.form_state(id).unwrap().is_editing());
    FormFeature::start_edit(&mut comp, id);
    assert!(comp.form_state(id).unwrap().is_editing());
    let feature = FormFeatures::new(&comp).item(0).unwrap();
    assert_eq!(feature.feature().unwrap().name(), "Form1");
}

/// `finishEdit` on a form that is not the active edit fails with code 3,
/// with or without a roll-back; after `startEdit` it succeeds once.
#[test]
fn form_finish_edit_outside_edit_mode() {
    use cw_features::error::{FeatureError, FeatureErrorCode};
    use cw_features::{Component, FormFeature, add_form};

    let mut comp = Component::new();
    let id = add_form(&mut comp).unwrap();
    let other = add_form(&mut comp).unwrap();
    for _ in 0..2 {
        let err = FormFeature::finish_edit(&mut comp, id).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(!matches!(err, FeatureError::NotRolledBack));
    }
    comp.roll_to(id).unwrap();
    assert_eq!(
        FormFeature::finish_edit(&mut comp, id).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    FormFeature::start_edit(&mut comp, id);
    FormFeature::start_edit(&mut comp, other);
    assert_eq!(
        FormFeature::finish_edit(&mut comp, id).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
    FormFeature::start_edit(&mut comp, id);
    assert_eq!(FormFeature::finish_edit(&mut comp, id), Ok(true));
    assert_eq!(
        FormFeature::finish_edit(&mut comp, id).unwrap_err().code(),
        FeatureErrorCode::BadApiCallError
    );
}

/// The icon folder must be a non-empty path that exists (a relative path
/// resolves against the add-in's folder); a failed set keeps the old value.
#[test]
fn custom_definition_icon_folder_must_exist() {
    use cw_features::CustomFeatureDefinition;

    let first = std::env::temp_dir();
    let def =
        CustomFeatureDefinition::create("acme.CF177", "Gear", first.to_str().unwrap()).unwrap();
    assert_eq!(def.icon_folder(), first.to_string_lossy());

    for bad in [None, Some(""), Some("/no/such/icon/folder")] {
        let err = def.set_icon_folder(bad).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(def.icon_folder(), first.to_string_lossy());
    }

    let second = std::env::current_dir().unwrap();
    assert_eq!(def.set_icon_folder(second.to_str()), Ok(true));
    assert_eq!(def.icon_folder(), second.to_string_lossy());
}

/// An edit command id must name a registered command definition; null clears
/// it.
#[test]
fn custom_definition_edit_command_id_must_be_registered() {
    use cw_features::{CustomFeatureDefinition, register_command_definition};

    let def = CustomFeatureDefinition::create("acme.CF178", "Gear", ".").unwrap();
    assert_eq!(def.edit_command_id(), "");

    for bad in ["acme.CF178Edit", ""] {
        let err = def.set_edit_command_id(Some(bad)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(def.edit_command_id(), "");
    }

    register_command_definition("acme.CF178Edit");
    assert_eq!(def.set_edit_command_id(Some("acme.CF178Edit")), Ok(true));
    assert_eq!(def.edit_command_id(), "acme.CF178Edit");
    assert_eq!(def.set_edit_command_id(None), Ok(true));
    assert_eq!(def.edit_command_id(), "");
}

/// A start-only or end-only pair uses the given feature as both ends, on the
/// input and on the feature; the feature setter needs the roll-back.
#[test]
fn custom_set_start_and_end_one_ended_pair() {
    use cw_features::{CustomFeature, CustomFeatureDefinition, CustomFeatures, add_custom};

    let def = CustomFeatureDefinition::create("acme.CF179", "Gear", ".").unwrap();
    let mut input = CustomFeatures::create_input(def);
    let mut comp = Component::new();
    let a = comp.add_feature(FeatureClass::Extrude);
    assert!(input.set_start_and_end_features(Some(a), None).unwrap());
    let id = add_custom(&mut comp, Some(&input)).unwrap();
    assert_eq!(
        CustomFeatures::new(&comp).item(0).unwrap().features(),
        vec![a]
    );
    assert!(input.set_start_and_end_features(None, Some(a)).unwrap());

    let err = CustomFeature::set_start_and_end_features(&mut comp, id, Some(a), None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    comp.roll_to(id).unwrap();
    for (start, end) in [(Some(a), None), (None, Some(a))] {
        assert!(CustomFeature::set_start_and_end_features(&mut comp, id, start, end).unwrap());
        assert_eq!(
            CustomFeatures::new(&comp).item(0).unwrap().features(),
            vec![a]
        );
    }
}

/// Every custom feature shares one running number: it starts at 1, keeps
/// counting across definitions and renames, and the name is used as built.
#[test]
fn custom_instance_name_counter_is_shared() {
    use cw_features::{CustomFeatureDefinition, CustomFeatures, add_custom};

    let mut comp = Component::new();
    let gear = CustomFeatureDefinition::create("acme.CF180a", "Gear", ".").unwrap();
    let input = CustomFeatures::create_input(gear.clone());
    let id1 = add_custom(&mut comp, Some(&input)).unwrap();
    let id2 = add_custom(&mut comp, Some(&input)).unwrap();
    assert_eq!(comp.feature(id1).unwrap().name(), "Gear1");
    assert_eq!(comp.feature(id2).unwrap().name(), "Gear2");

    gear.set_default_name(Some("Cog")).unwrap();
    let id3 = add_custom(&mut comp, Some(&input)).unwrap();
    assert_eq!(comp.feature(id3).unwrap().name(), "Cog3");
    assert_eq!(comp.feature(id1).unwrap().name(), "Gear1");

    let other_gear = CustomFeatureDefinition::create("acme.CF180b", "Gear", ".").unwrap();
    let id4 = add_custom(&mut comp, Some(&CustomFeatures::create_input(other_gear))).unwrap();
    assert_eq!(comp.feature(id4).unwrap().name(), "Gear4");

    let bolt = CustomFeatureDefinition::create("acme.CF180c", "Bolt", ".").unwrap();
    let id5 = add_custom(&mut comp, Some(&CustomFeatures::create_input(bolt))).unwrap();
    assert_eq!(comp.feature(id5).unwrap().name(), "Bolt5");
}

/// A dependency added with an id in use replaces that dependency's entity;
/// the collection walks ascending id order; the add needs the roll-back.
#[test]
fn custom_dependency_add_replaces_a_used_id() {
    use cw_features::{
        CustomDependencyEntity, CustomFeatureDefinition, CustomFeatureDependencies, CustomFeatures,
        add_custom,
    };

    let mut comp = Component::new();
    let def = CustomFeatureDefinition::create("acme.CF181", "Gear", ".").unwrap();
    let id = add_custom(&mut comp, Some(&CustomFeatures::create_input(def))).unwrap();
    let sketch = |n| Some(CustomDependencyEntity::Sketch(n));

    let err = CustomFeatureDependencies::add(&mut comp, id, Some("dep1"), sketch(1)).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    comp.roll_to(id).unwrap();
    CustomFeatureDependencies::add(&mut comp, id, Some("dep1"), sketch(1)).unwrap();
    let dep = CustomFeatureDependencies::add(&mut comp, id, Some("dep1"), sketch(2)).unwrap();
    assert_eq!(dep.entity(), sketch(2));
    let deps = CustomFeatures::new(&comp).item(0).unwrap().dependencies();
    assert_eq!(deps.count(), 1);
    assert_eq!(deps.item(0).unwrap().entity(), sketch(2));

    CustomFeatureDependencies::add(&mut comp, id, Some("dep2"), sketch(3)).unwrap();
    CustomFeatureDependencies::add(&mut comp, id, Some("b"), sketch(4)).unwrap();
    CustomFeatureDependencies::add(&mut comp, id, Some("a"), sketch(5)).unwrap();
    let deps = CustomFeatures::new(&comp).item(0).unwrap().dependencies();
    assert_eq!(deps.count(), 4);
    assert_eq!(deps.item(0).unwrap().id(), Some("a"));
    assert_eq!(deps.item(1).unwrap().id(), Some("b"));
}

/// Which custom members need the roll-back: the dependency add, deleteAll
/// and the regrouping do; the entity setter, deleteMe and the visibility
/// setter do not.
#[test]
fn custom_member_gates() {
    use cw_features::{
        CustomDependencyEntity, CustomFeature, CustomFeatureDefinition, CustomFeatureDependencies,
        CustomFeatureDependency, CustomFeatureParameter, CustomFeatures, ValueInput, add_custom,
    };

    let mut comp = Component::new();
    let a = comp.add_feature(FeatureClass::Extrude);
    let def = CustomFeatureDefinition::create("acme.CF182", "Gear", ".").unwrap();
    let mut input = CustomFeatures::create_input(def);
    input
        .add_dependency(Some("dep1"), Some(CustomDependencyEntity::Sketch(1)))
        .unwrap();
    input
        .add_custom_parameter(
            Some("p1"),
            Some("Length"),
            Some(ValueInput::Real(5.0)),
            Some("cm"),
            true,
        )
        .unwrap();
    let id = add_custom(&mut comp, Some(&input)).unwrap();

    assert!(
        CustomFeatureDependency::set_entity(
            &mut comp,
            id,
            "dep1",
            Some(CustomDependencyEntity::Sketch(2))
        )
        .unwrap()
    );
    assert!(comp.feature(id).unwrap().recompute_pending());
    assert!(CustomFeatureDependency::delete_me(&mut comp, id, "dep1"));
    assert!(CustomFeatureDependency::delete_me(&mut comp, id, "dep1"));
    assert!(CustomFeatureParameter::set_is_visible(
        &mut comp, id, 0, true
    ));
    assert!(CustomFeatureParameter::set_is_visible(
        &mut comp, id, 0, false
    ));

    for err in [
        CustomFeature::set_start_and_end_features(&mut comp, id, Some(a), Some(a)).unwrap_err(),
        CustomFeatureDependencies::delete_all(&mut comp, id).unwrap_err(),
    ] {
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }
    comp.roll_to(id).unwrap();
    assert!(CustomFeature::set_start_and_end_features(&mut comp, id, Some(a), Some(a)).unwrap());
    assert_eq!(
        CustomFeatureDependencies::delete_all(&mut comp, id),
        Ok(true)
    );
}

/// Each custom parameter is a model parameter the custom feature owns: its
/// role is the label, its name the next `d` name, and it stays listed while
/// it is hidden from the dialog.
#[test]
fn custom_parameter_is_an_owned_model_parameter() {
    use cw_features::{CustomFeatureDefinition, CustomFeatures, ValueInput, add_custom};

    let mut comp = Component::new();
    let def = CustomFeatureDefinition::create("acme.CF183", "Gear", ".").unwrap();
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
    let err = input
        .add_custom_parameter(
            Some("p2"),
            Some("Width"),
            Some(ValueInput::Expression(String::new())),
            Some("cm"),
            true,
        )
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let id = add_custom(&mut comp, Some(&input)).unwrap();

    let feature = CustomFeatures::new(&comp).item(0).unwrap();
    let param = feature.parameters().item(0).unwrap();
    assert_eq!(param.id(), Some("p1"));
    assert!(!param.is_visible());
    let pid = param.model_parameter().unwrap();
    assert_eq!(comp.feature(id).unwrap().parameters(), &[pid]);
    let model = comp.param(pid).unwrap();
    assert_eq!(model.role(), "Length");
    assert_eq!(model.name(), "d1");
    assert_eq!(model.units(), "cm");
    assert_eq!(model.expression(), "5.00 cm");
}

/// A trim feature is named `SurfaceTrim` plus the running number.
#[test]
fn trim_default_name() {
    use cw_features::trim::{TrimFeatures, TrimTool};

    let mut comp = Component::new();
    for _ in 0..2 {
        let mut input =
            TrimFeatures::create_input(TrimTool::ConstructionPlane(cw_features::PlaneId::new(1)));
        input.b_rep_cells().set_selected(0, true).unwrap();
        TrimFeatures::add(&mut comp, &mut input).unwrap();
    }
    let trims = TrimFeatures::new(&comp);
    assert_eq!(
        trims.item(0).unwrap().id(),
        trims.item_by_name("SurfaceTrim1").unwrap().id()
    );
    assert!(trims.item_by_name("Trim1").is_none());
    assert!(trims.item_by_name("SurfaceTrim2").is_some());
}

/// `createInput` stores the tool; the first cell read opens the request; a
/// null tool is refused.
#[test]
fn trim_cells_are_computed_on_the_first_read() {
    use cw_features::trim::{TrimFeatures, TrimRequest, TrimTool};

    let tool = TrimTool::BRepFace(cw_topology::FaceId::new(7));
    let mut input = TrimFeatures::create_input(tool);
    assert_eq!(input.request(), TrimRequest::None);
    let mut cells = input.b_rep_cells();
    assert_eq!(cells.count(), 1);
    assert!(!cells.item(0).unwrap().is_selected());
    assert_eq!(input.request(), TrimRequest::Open);
    let err = input.set_trim_tool(None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// `applyCellChanges` needs an open cell-edit session, opened by the gated
/// feature-side cell read, and a selected cell.
#[test]
fn trim_apply_cell_changes_needs_a_session() {
    use cw_features::trim::{TrimFeature, TrimFeatures, TrimTool};

    let mut comp = Component::new();
    let mut input =
        TrimFeatures::create_input(TrimTool::ConstructionPlane(cw_features::PlaneId::new(1)));
    input.b_rep_cells().set_selected(0, true).unwrap();
    let id = TrimFeatures::add(&mut comp, &mut input).unwrap();

    let err = TrimFeature::b_rep_cells(&mut comp, id).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    comp.roll_to(id).unwrap();
    let err = TrimFeature::apply_cell_changes(&mut comp, id).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    TrimFeature::b_rep_cells(&mut comp, id).unwrap();
    assert!(TrimFeature::apply_cell_changes(&mut comp, id).unwrap());
    assert!(comp.trim_state(id).unwrap().cells()[0].is_selected());

    TrimFeature::b_rep_cells(&mut comp, id).unwrap();
    TrimFeature::set_cell_selected(&mut comp, id, 0, false).unwrap();
    let err = TrimFeature::apply_cell_changes(&mut comp, id).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// `cancel()` always returns true and leaves a usable input whose next read
/// computes a fresh unselected set.
#[test]
fn trim_cancel_leaves_a_usable_input() {
    use cw_features::trim::{TrimFeatures, TrimRequest, TrimTool};

    let mut comp = Component::new();
    let mut input =
        TrimFeatures::create_input(TrimTool::ConstructionPlane(cw_features::PlaneId::new(1)));
    input.b_rep_cells().set_selected(0, true).unwrap();
    assert!(input.cancel());
    assert!(input.cancel());
    assert_eq!(input.request(), TrimRequest::None);
    assert!(input.cells().is_none());

    let err = TrimFeatures::add(&mut comp, &mut input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    let mut cells = input.b_rep_cells();
    assert_eq!(cells.count(), 1);
    assert!(!cells.item(0).unwrap().is_selected());
    cells.set_selected(0, true).unwrap();
    let id = TrimFeatures::add(&mut comp, &mut input).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "SurfaceTrim1");
}

/// Chain selection expands a face to every face of its body; without it the
/// face is used as given. The feature-side read needs the roll-back.
#[test]
fn unstitch_chain_selection_takes_the_whole_body() {
    use cw_features::unstitch::{UnstitchEntity, UnstitchFeatures, add_unstitch};

    let mut comp = Component::new();
    let body = cw_topology::BodyId::new(1);
    comp.register_body_geometry(body, z_box(0.0, 2.0));
    let face = UnstitchEntity::Face(cw_topology::FaceId::new(0));

    let chained = add_unstitch(&mut comp, vec![face, face], true).unwrap();
    let single = add_unstitch(&mut comp, vec![face], false).unwrap();

    let feature = UnstitchFeatures::new(&comp).item(0).unwrap();
    let err = feature.input_faces().unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    comp.roll_to(chained).unwrap();
    let feature = UnstitchFeatures::new(&comp).item(0).unwrap();
    let faces = feature.input_faces().unwrap().unwrap();
    assert_eq!(faces.len(), 6);
    assert_eq!(feature.is_chain_selection(), Some(true));

    comp.roll_to(single).unwrap();
    let feature = UnstitchFeatures::new(&comp).item(1).unwrap();
    assert_eq!(feature.input_faces().unwrap(), Some(&[face][..]));
}

/// An untrim feature is named `SurfaceUntrim` plus the running number.
#[test]
fn untrim_default_name() {
    use cw_features::untrim::{UntrimFeatures, UntrimLoopTypes, add_untrim};

    let mut comp = Component::new();
    let input = UntrimFeatures::create_input_from_faces(
        &comp,
        vec![cw_topology::FaceId::new(1)],
        UntrimLoopTypes::AllLoops,
        None,
    )
    .unwrap();
    let id = add_untrim(&mut comp, &input).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "SurfaceUntrim1");
    let untrims = UntrimFeatures::new(&comp);
    assert!(untrims.item_by_name("SurfaceUntrim1").is_some());
    assert!(untrims.item_by_name("Untrim1").is_none());
}

/// Every parametric untrim owns one `Extension Distance` length parameter:
/// the input's distance, or 0 without one, whatever the loop type.
#[test]
fn untrim_extension_distance_parameter() {
    use cw_features::untrim::{UntrimFeatures, UntrimLoopTypes, add_untrim};

    let mut comp = Component::new();
    let mut readback = Vec::new();
    for (loop_type, distance) in [
        (UntrimLoopTypes::AllLoops, None),
        (UntrimLoopTypes::ExternalLoops, Some(ValueInput::Real(0.25))),
        (UntrimLoopTypes::InternalLoops, None),
    ] {
        let input = UntrimFeatures::create_input_from_faces(
            &comp,
            vec![cw_topology::FaceId::new(1)],
            loop_type,
            distance,
        )
        .unwrap();
        let id = add_untrim(&mut comp, &input).unwrap();
        let param = UntrimFeatures::new(&comp)
            .item_by_name(comp.feature(id).unwrap().name())
            .unwrap()
            .extension_distance()
            .unwrap();
        let param = comp.param(param).unwrap();
        assert_eq!(param.role(), "Extension Distance");
        assert_eq!(param.units(), "cm");
        readback.push(param.value(comp.document_units()).unwrap());
    }
    assert_eq!(readback, vec![0.0, 0.25, 0.0]);

    let mut input = UntrimFeatures::create_input_from_faces(
        &comp,
        vec![cw_topology::FaceId::new(1)],
        UntrimLoopTypes::AllLoops,
        None,
    )
    .unwrap();
    let err = input.set_extension_distance(None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// The untrim input has no target base feature, so the check at `add`
/// always passes.
#[test]
fn untrim_runs_the_target_base_feature_check_on_no_target() {
    use cw_features::untrim::{UntrimFeatures, UntrimLoopTypes, add_untrim};

    let mut comp = Component::new();
    let input = UntrimFeatures::create_input_from_faces(
        &comp,
        vec![cw_topology::FaceId::new(1)],
        UntrimLoopTypes::AllLoops,
        None,
    )
    .unwrap();
    let id = add_untrim(&mut comp, &input).unwrap();
    assert_eq!(comp.feature(id).unwrap().class(), FeatureClass::Untrim);
}

/// The untrim inputs refuse the manual type on the face factory, faces and
/// loops of solid bodies, loops with an edge shared by two faces and faces
/// outside the component; an empty add creates nothing (code 2).
#[test]
fn untrim_input_checks() {
    use cw_features::untrim::{UntrimFeatures, UntrimLoopTypes, add_untrim};

    let mut comp = Component::new();
    let solid = z_box(0.0, 2.0);
    let solid_loop = solid.topology().face_loops(cw_topology::FaceId::new(0))[0];
    comp.register_body_geometry(cw_topology::BodyId::new(1), solid);
    let err =
        UntrimFeatures::create_input_from_faces_raw(&comp, Some(vec![]), 3, None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = UntrimFeatures::create_input_from_faces(
        &comp,
        vec![cw_topology::FaceId::new(0)],
        UntrimLoopTypes::AllLoops,
        None,
    )
    .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = UntrimFeatures::create_input_from_loops(&comp, vec![solid_loop], None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = UntrimFeatures::create_input_from_faces(
        &comp,
        vec![cw_topology::FaceId::new(40)],
        UntrimLoopTypes::AllLoops,
        None,
    )
    .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    let mut sheets = Component::new();
    let open = box_split_at_top().0;
    let shared_loop = open.topology().face_loops(cw_topology::FaceId::new(0))[0];
    sheets.register_body_geometry(cw_topology::BodyId::new(2), open);
    let err =
        UntrimFeatures::create_input_from_loops(&sheets, vec![shared_loop], None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    let mut flat = Component::new();
    let sheet = square_sheet();
    let free_loop = sheet.topology().face_loops(cw_topology::FaceId::new(0))[0];
    flat.register_body_geometry(cw_topology::BodyId::new(3), sheet);
    let input = UntrimFeatures::create_input_from_loops(&flat, vec![free_loop], None).unwrap();
    assert!(add_untrim(&mut flat, &input).is_ok());

    let empty =
        UntrimFeatures::create_input_from_faces(&flat, vec![], UntrimLoopTypes::AllLoops, None)
            .unwrap();
    let err = add_untrim(&mut flat, &empty).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert_eq!(UntrimFeatures::new(&flat).count(), 1);
}

/// A face-based untrim keeps the faces as given, no loops and its loop type.
#[test]
fn untrim_face_definition_is_kept_as_given() {
    use cw_features::untrim::{UntrimFeatures, UntrimLoopTypes, add_untrim};

    let mut comp = Component::new();
    let faces = vec![cw_topology::FaceId::new(1), cw_topology::FaceId::new(2)];
    let input = UntrimFeatures::create_input_from_faces(
        &comp,
        faces.clone(),
        UntrimLoopTypes::ExternalLoops,
        None,
    )
    .unwrap();
    let id = add_untrim(&mut comp, &input).unwrap();
    assert_eq!(UntrimFeatures::new(&comp).count(), 1);
    let state = comp.untrim_state(id).unwrap();
    assert_eq!(state.faces(), Some(&faces[..]));
    assert_eq!(state.loops(), None);
    assert_eq!(state.untrim_loop_type(), UntrimLoopTypes::ExternalLoops);
}

/// An unstitch feature is named `UnStitch` plus the running number.
#[test]
fn unstitch_default_name() {
    use cw_features::unstitch::{UnstitchEntity, UnstitchFeatures, add_unstitch};

    let mut comp = Component::new();
    let face = UnstitchEntity::Face(cw_topology::FaceId::new(1));
    let id = add_unstitch(&mut comp, vec![face], false).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "UnStitch1");
    let unstitches = UnstitchFeatures::new(&comp);
    assert!(unstitches.item_by_name("UnStitch1").is_some());
    assert!(unstitches.item_by_name("Unstitch1").is_none());
    let err = UnstitchFeatures::add_raw(&mut comp, None, true).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// A line sketch curve between two sketch points, with its ends recorded.
fn web_line(
    comp: &mut Component,
    a: cw_features::loft::SketchPointId,
    b: cw_features::loft::SketchPointId,
) -> cw_features::loft::SketchCurveId {
    let (pa, pb) = (
        comp.sketch_point_position(a).unwrap(),
        comp.sketch_point_position(b).unwrap(),
    );
    let curve = comp.add_sketch_curve(cw_geom::Curve3D::Line(
        cw_geom::Line3D::create(pa, pb).unwrap(),
    ));
    comp.set_sketch_curve_ends(curve, a, b);
    curve
}

/// A web input over one line curve, thickness 0.5, on body 1.
fn web_input(comp: &mut Component) -> cw_features::web::WebFeatureInput {
    let a = comp.add_sketch_point(Point3::new(-1.0, 0.0, 1.5));
    let b = comp.add_sketch_point(Point3::new(1.0, 0.0, 1.5));
    let line = web_line(comp, a, b);
    cw_features::web::WebFeatures::create_input(
        vec![line],
        ValueInput::Real(0.5),
        cw_topology::BodyId::new(1),
    )
    .unwrap()
}

fn web_view(comp: &Component, id: FeatureId) -> cw_features::web::WebFeature<'_> {
    let webs = cw_features::web::WebFeatures::new(comp);
    (0..webs.count())
        .map(|i| webs.item(i).unwrap())
        .find(|w| w.id() == id)
        .unwrap()
}

fn web_roles(comp: &Component, id: FeatureId) -> Vec<(String, String)> {
    comp.feature(id)
        .unwrap()
        .parameters()
        .iter()
        .filter_map(|pid| comp.param(*pid))
        .map(|p| (p.role().to_owned(), p.units().to_owned()))
        .collect()
}

/// A web feature is named `Web` plus the running number.
#[test]
fn web_default_name() {
    let mut comp = Component::new();
    let input = web_input(&mut comp);
    let id = cw_features::web::add_web(&mut comp, &input).unwrap();
    assert_eq!(comp.feature(id).unwrap().name(), "Web1");
    assert!(
        cw_features::web::WebFeatures::new(&comp)
            .item_by_name("Web1")
            .is_some()
    );
}

/// The web parameters, in order: Thickness, Depth (a distance extent only),
/// DraftAngle and FilletRadius.
#[test]
fn web_parameters_follow_the_extent() {
    let mut comp = Component::new();
    let input = web_input(&mut comp);
    let id = cw_features::web::add_web(&mut comp, &input).unwrap();
    let roles = |r: &[(&str, &str)]| {
        r.iter()
            .map(|(a, b)| ((*a).to_owned(), (*b).to_owned()))
            .collect::<Vec<_>>()
    };
    assert_eq!(
        web_roles(&comp, id),
        roles(&[
            ("Thickness", "cm"),
            ("DraftAngle", "rad"),
            ("FilletRadius", "cm")
        ])
    );
    let view = cw_features::web::WebFeatures::new(&comp).item(0).unwrap();
    assert_eq!(view.thickness().unwrap().role(), "Thickness");
    assert!(view.depth().is_none());

    comp.roll_to(id).unwrap();
    cw_features::web::WebFeature::set_distance_extent(&mut comp, id, Some(ValueInput::Real(1.0)))
        .unwrap();
    assert_eq!(
        web_roles(&comp, id),
        roles(&[
            ("Thickness", "cm"),
            ("Depth", "cm"),
            ("DraftAngle", "rad"),
            ("FilletRadius", "cm")
        ])
    );
    let view = cw_features::web::WebFeatures::new(&comp).item(0).unwrap();
    assert_eq!(view.depth().unwrap().role(), "Depth");
}

/// The curves are grouped into chains in input order: a curve joins only
/// when it meets the curve immediately before it.
#[test]
fn web_curves_group_into_chains() {
    let mut comp = Component::new();
    let p = |comp: &mut Component, x: f64, y: f64| comp.add_sketch_point(Point3::new(x, y, 0.0));
    let (a, b, c) = (
        p(&mut comp, 0.0, 0.0),
        p(&mut comp, 1.0, 0.0),
        p(&mut comp, 2.0, 0.0),
    );
    let (d, e) = (p(&mut comp, 0.0, 5.0), p(&mut comp, 1.0, 5.0));
    // B on the second curve is a separate point joined by a coincident
    // constraint.
    let b2 = p(&mut comp, 1.0, 0.0);
    comp.add_coincident_constraint(b, b2);
    let ab = web_line(&mut comp, a, b);
    let bc = web_line(&mut comp, b2, c);
    let de = web_line(&mut comp, d, e);
    let input = cw_features::web::WebFeatures::create_input(
        vec![ab, bc, de],
        ValueInput::Real(0.5),
        cw_topology::BodyId::new(1),
    )
    .unwrap();
    let id = cw_features::web::add_web(&mut comp, &input).unwrap();
    let view = web_view(&comp, id);
    assert_eq!(view.chains().unwrap(), &[vec![ab, bc], vec![de]][..]);

    // A-B, D-E, B-C: B-C does not meet D-E, so three chains.
    let input = cw_features::web::WebFeatures::create_input(
        vec![ab, de, bc],
        ValueInput::Real(0.5),
        cw_topology::BodyId::new(1),
    )
    .unwrap();
    let id = cw_features::web::add_web(&mut comp, &input).unwrap();
    let view = web_view(&comp, id);
    assert_eq!(view.chains().unwrap(), &[vec![ab], vec![de], vec![bc]][..]);

    // An empty list is refused by createInput and by the feature setter
    // (before the roll-back gate).
    let err = cw_features::web::WebFeatures::create_input(
        vec![],
        ValueInput::Real(0.5),
        cw_topology::BodyId::new(1),
    )
    .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = cw_features::web::WebFeature::set_curves(&mut comp, id, Some(vec![])).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = cw_features::web::WebFeature::set_curves(&mut comp, id, Some(vec![ab])).unwrap_err();
    assert!(matches!(err, FeatureError::NotRolledBack));
}

/// The target base feature is checked first at add.
#[test]
fn web_target_base_feature_is_checked() {
    let mut comp = Component::new();
    let mut input = web_input(&mut comp);
    assert!(input.target_base_feature().is_none());
    let first = cw_features::web::add_web(&mut comp, &input).unwrap();
    assert!(input.set_target_base_feature(Some(first)));
    assert_eq!(input.target_base_feature(), Some(first));
    let err = cw_features::web::add_web(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    let base = cw_features::add_base_feature(&mut comp).unwrap();
    input.set_target_base_feature(Some(base));
    let err = cw_features::web::add_web(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    cw_features::BaseFeature::start_edit(&mut comp, base);
    cw_features::web::add_web(&mut comp, &input).unwrap();
    input.set_target_base_feature(None);
    assert!(input.target_base_feature().is_none());
}

/// The input stores 0 for depth, draft and fillet; the feature reads draft
/// and fillet as null below 1e-8 while the parameters stay.
#[test]
fn web_draft_and_fillet_read_null_near_zero() {
    let mut comp = Component::new();
    let mut input = web_input(&mut comp);
    assert_eq!(input.depth(), &ValueInput::Real(0.0));
    assert_eq!(input.draft_angle(), &ValueInput::Real(0.0));
    assert_eq!(input.fillet_radius(), &ValueInput::Real(0.0));
    let err = input.set_draft_angle(None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = input.set_fillet_radius(None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    input
        .set_distance_extent(Some(ValueInput::Real(2.0)))
        .unwrap();
    assert!(input.set_to_next_extent());
    assert_eq!(input.depth(), &ValueInput::Real(2.0));

    input
        .set_fillet_radius(Some(ValueInput::Real(1e-9)))
        .unwrap();
    let id = cw_features::web::add_web(&mut comp, &input).unwrap();
    let view = web_view(&comp, id);
    assert!(view.draft_angle().is_none());
    assert!(view.fillet_radius().is_none());
    assert_eq!(web_roles(&comp, id).len(), 3);

    input.set_draft_angle(Some(ValueInput::Real(5.0))).unwrap();
    input
        .set_fillet_radius(Some(ValueInput::Real(1e-8)))
        .unwrap();
    let id = cw_features::web::add_web(&mut comp, &input).unwrap();
    let view = web_view(&comp, id);
    assert!(view.draft_angle().is_some());
    assert!(view.fillet_radius().is_some());
}

/// The argument checks of createInput, the extent methods and add.
#[test]
fn web_argument_checks() {
    use cw_features::web::{WebFeature, WebFeatures};
    let mut comp = Component::new();
    let base = web_input(&mut comp);
    let curves = base.curves().to_vec();
    let body_id = cw_topology::BodyId::new(1);
    let body = Some(body_id);
    for (c, t, b, name) in [
        (None, Some(ValueInput::Real(0.5)), body, "curves"),
        (Some(curves.clone()), None, body, "thickness"),
        (
            Some(curves.clone()),
            Some(ValueInput::Real(0.5)),
            None,
            "targetBody",
        ),
    ] {
        let err = WebFeatures::create_input_raw(c, t, b).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument(n) if n == name));
    }
    let mut input = base.clone();
    let err = input.set_distance_extent(None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    let zero = WebFeatures::create_input(curves.clone(), ValueInput::Real(0.0), body_id).unwrap();
    let err = cw_features::web::add_web(&mut comp, &zero).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let mut zero_depth = base.clone();
    zero_depth
        .set_distance_extent(Some(ValueInput::Real(0.0)))
        .unwrap();
    let err = cw_features::web::add_web(&mut comp, &zero_depth).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    let id = cw_features::web::add_web(&mut comp, &base).unwrap();
    // A null distance fails before the roll-back gate; ToNext on a ToNext
    // feature returns at once without the gate.
    let err = WebFeature::set_distance_extent(&mut comp, id, None).unwrap_err();
    assert!(matches!(err, FeatureError::NullArgument("distance")));
    let err =
        WebFeature::set_distance_extent(&mut comp, id, Some(ValueInput::Real(1.0))).unwrap_err();
    assert!(matches!(err, FeatureError::NotRolledBack));
    assert!(WebFeature::set_to_next_extent(&mut comp, id).unwrap());
}

/// The 4×4×2 prism registered as body 1 of `comp`.
fn volumetric_prism(comp: &mut Component) -> cw_features::volumetric::VolumetricBoundaryBody {
    let body = cw_topology::BodyId::new(1);
    comp.register_body_geometry(body, z_box(0.0, 2.0));
    cw_features::volumetric::VolumetricBoundaryBody::BRepBody(body)
}

/// A volumetric model on the prism; returns the feature and its model.
fn prism_model(comp: &mut Component) -> (FeatureId, u64) {
    use cw_features::volumetric::{VolumetricModelFeatures, add_volumetric_model};
    let body = volumetric_prism(comp);
    let input = VolumetricModelFeatures::create_input(comp, body).unwrap();
    let id = add_volumetric_model(comp, &input).unwrap();
    let model = VolumetricModelFeatures::new(comp)
        .item(0)
        .unwrap()
        .volumetric_model()
        .unwrap();
    (id, model)
}

/// A to-mesh feature on the prism's model with the given refinement and
/// custom size; returns its element size in cm.
fn prism_element_size(refinement: i32, custom: Option<ValueInput>) -> f64 {
    use cw_features::volumetric::{VolumetricModelToMeshFeatures, add_volumetric_model_to_mesh};
    let mut comp = Component::new();
    let (_, model) = prism_model(&mut comp);
    let mut input = VolumetricModelToMeshFeatures::create_input(&comp, model);
    input.set_refinement_type(refinement).unwrap();
    if let Some(size) = custom {
        input.set_element_size(Some(size)).unwrap();
    }
    let id = add_volumetric_model_to_mesh(&mut comp, &input).unwrap();
    comp.roll_to(id).unwrap();
    let feature = VolumetricModelToMeshFeatures::new(&comp).item(0).unwrap();
    feature
        .element_size()
        .unwrap()
        .value(comp.document_units())
        .unwrap()
}

/// The three volumetric families are named by their own display strings.
#[test]
fn volumetric_default_names() {
    use cw_features::volumetric::{
        VolumetricCustomEntity, VolumetricCustomFeatures, VolumetricModelFeatures,
        VolumetricModelToMeshFeatures, add_volumetric_custom, add_volumetric_model_to_mesh,
    };
    let mut comp = Component::new();
    let (model_id, model) = prism_model(&mut comp);
    assert_eq!(comp.feature(model_id).unwrap().name(), "Volumetric Model1");
    let body = *VolumetricModelFeatures::new(&comp)
        .item(0)
        .unwrap()
        .boundary_body()
        .unwrap();
    let input =
        VolumetricCustomFeatures::create_input(&comp, VolumetricCustomEntity::BoundaryBody(body));
    let custom = add_volumetric_custom(&mut comp, &input).unwrap();
    assert_eq!(
        comp.feature(custom).unwrap().name(),
        "Custom Volumetric Model Feature1"
    );
    let input = VolumetricModelToMeshFeatures::create_input(&comp, model);
    let mesh = add_volumetric_model_to_mesh(&mut comp, &input).unwrap();
    assert_eq!(
        comp.feature(mesh).unwrap().name(),
        "Volumetric Model To Mesh1"
    );

    let other = cw_topology::BodyId::new(2);
    comp.register_body_geometry(other, z_box(0.0, 1.0));
    let input = VolumetricModelFeatures::create_input(
        &comp,
        cw_features::volumetric::VolumetricBoundaryBody::BRepBody(other),
    )
    .unwrap();
    let second = cw_features::volumetric::add_volumetric_model(&mut comp, &input).unwrap();
    assert_eq!(comp.feature(second).unwrap().name(), "Volumetric Model2");
    assert!(
        VolumetricModelFeatures::new(&comp)
            .item_by_name("Volumetric Model2")
            .is_some()
    );
}

/// The to-mesh feature owns exactly two parameters: Element Size (a length)
/// and Small Mesh Threshold (unitless, 0.02 by default).
#[test]
fn volumetric_to_mesh_parameters() {
    use cw_features::volumetric::{VolumetricModelToMeshFeatures, add_volumetric_model_to_mesh};
    let mut comp = Component::new();
    let (_, model) = prism_model(&mut comp);
    let input = VolumetricModelToMeshFeatures::create_input(&comp, model);
    let id = add_volumetric_model_to_mesh(&mut comp, &input).unwrap();
    assert!(
        FeatureClass::VolumetricModelToMesh
            .initial_parameter_roles()
            .is_empty()
    );
    let view = VolumetricModelToMeshFeatures::new(&comp).item(0).unwrap();
    let params: Vec<(String, String)> = view
        .parameters()
        .iter()
        .map(|p| (p.role().to_owned(), p.units().to_owned()))
        .collect();
    assert_eq!(
        params,
        vec![
            ("Element Size".to_owned(), "cm".to_owned()),
            ("Small Mesh Threshold".to_owned(), String::new())
        ]
    );
    comp.roll_to(id).unwrap();
    let view = VolumetricModelToMeshFeatures::new(&comp).item(0).unwrap();
    let threshold = view.small_shell_threshold().unwrap();
    assert!((threshold.value(comp.document_units()).unwrap() - 0.02).abs() < 1e-12);
}

/// The creation checks of the model, to-mesh and custom features.
#[test]
fn volumetric_creation_checks() {
    use cw_features::volumetric::{
        VolumetricBoundaryBody, VolumetricCustomEntity, VolumetricCustomFeatures,
        VolumetricModelFeatures, VolumetricModelToMeshFeatures, add_volumetric_custom,
        add_volumetric_model, add_volumetric_model_to_mesh,
    };
    let code = |e: FeatureError| e.code();
    let mut comp = Component::new();
    // A body naming nothing: createInput fails with code 3.
    let phantom = VolumetricBoundaryBody::BRepBody(cw_topology::BodyId::new(1_000));
    let err = VolumetricModelFeatures::create_input(&comp, phantom).unwrap_err();
    assert_eq!(code(err), FeatureErrorCode::BadApiCallError);
    assert_eq!(
        cw_features::get_last_error().code(),
        FeatureErrorCode::BadApiCallError
    );
    // The body never set: code 3.
    let err = add_volumetric_model(
        &mut comp,
        &cw_features::volumetric::VolumetricModelFeatureInput::new(),
    )
    .unwrap_err();
    assert_eq!(code(err), FeatureErrorCode::BadApiCallError);

    let (_, model) = prism_model(&mut comp);
    let body = *VolumetricModelFeatures::new(&comp)
        .item(0)
        .unwrap()
        .boundary_body()
        .unwrap();
    // The body already has a model: code 3.
    let input = VolumetricModelFeatures::create_input(&comp, body).unwrap();
    assert_eq!(
        code(add_volumetric_model(&mut comp, &input).unwrap_err()),
        FeatureErrorCode::BadApiCallError
    );

    // The to-mesh createInput with no model returns an input and records 2;
    // its add fails with 2. A handle naming no model is 2 too.
    clear_last_error();
    let input = VolumetricModelToMeshFeatures::create_input_raw(&comp, None);
    assert!(input.volumetric_model().is_none());
    assert_eq!(
        cw_features::get_last_error().code(),
        FeatureErrorCode::InternalValidationError
    );
    assert_eq!(
        code(add_volumetric_model_to_mesh(&mut comp, &input).unwrap_err()),
        FeatureErrorCode::InternalValidationError
    );
    let input = VolumetricModelToMeshFeatures::create_input(&comp, 9_999);
    assert!(input.volumetric_model().is_none());
    // The threshold re-check when small shells are removed: a text reads by
    // its leading number, an unreadable one is code 1, outside [0, 1] code 2.
    let mut input = VolumetricModelToMeshFeatures::create_input(&comp, model);
    input.set_is_small_shells_removed(true);
    for (threshold, expected) in [
        ("0.5", None),
        ("abc", Some(FeatureErrorCode::UnexpectedError)),
        ("1.5", Some(FeatureErrorCode::InternalValidationError)),
    ] {
        let mut attempt = input.clone();
        attempt
            .set_small_shell_threshold(Some(ValueInput::Expression(threshold.into())))
            .unwrap();
        let result = add_volumetric_model_to_mesh(&mut comp, &attempt);
        assert_eq!(result.err().map(code), expected, "threshold {threshold}");
    }

    // The custom feature: a null entity is code 3; a body with no model is
    // code 3; a direct design is code 3; a second custom on one body is 3.
    let err = VolumetricCustomFeatures::create_input_raw(&comp, None).unwrap_err();
    assert_eq!(code(err), FeatureErrorCode::BadApiCallError);
    let bare = cw_topology::BodyId::new(3);
    comp.register_body_geometry(bare, z_box(0.0, 1.0));
    let input = VolumetricCustomFeatures::create_input(
        &comp,
        VolumetricCustomEntity::BoundaryBody(VolumetricBoundaryBody::BRepBody(bare)),
    );
    assert_eq!(
        code(add_volumetric_custom(&mut comp, &input).unwrap_err()),
        FeatureErrorCode::BadApiCallError
    );
    let input = VolumetricCustomFeatures::create_input(
        &comp,
        VolumetricCustomEntity::VolumetricModel(model),
    );
    assert_eq!(input.boundary_body(), Some(&body));
    add_volumetric_custom(&mut comp, &input).unwrap();
    assert_eq!(
        code(add_volumetric_custom(&mut comp, &input).unwrap_err()),
        FeatureErrorCode::BadApiCallError
    );

    let mut direct = Component::new_direct();
    let (_, _) = prism_model(&mut direct);
    let body = *VolumetricModelFeatures::new(&direct)
        .item(0)
        .unwrap()
        .boundary_body()
        .unwrap();
    let input =
        VolumetricCustomFeatures::create_input(&direct, VolumetricCustomEntity::BoundaryBody(body));
    assert_eq!(
        code(add_volumetric_custom(&mut direct, &input).unwrap_err()),
        FeatureErrorCode::BadApiCallError
    );
    // The direct design's body already has a model: code 3.
    let input = VolumetricModelFeatures::create_input(&direct, body).unwrap();
    assert_eq!(
        code(add_volumetric_model(&mut direct, &input).unwrap_err()),
        FeatureErrorCode::BadApiCallError
    );
    // A direct design's custom collection finds nothing by name.
    assert!(
        VolumetricCustomFeatures::new(&direct)
            .item_by_name_raw(Some("Custom Volumetric Model Feature1"))
            .unwrap()
            .is_none()
    );
}

/// The element size follows the prism's extents and the refinement.
#[test]
fn volumetric_element_size_on_the_prism() {
    let close = |a: f64, b: f64| (a - b).abs() < 1e-8;
    assert!(close(prism_element_size(2, None), 0.04960628));
    assert!(close(prism_element_size(1, None), 0.02480314));
    assert!(close(prism_element_size(0, None), 0.01240157));
    assert!(close(
        prism_element_size(3, Some(ValueInput::Real(0.1))),
        0.1
    ));
    assert!(close(
        prism_element_size(3, Some(ValueInput::Real(0.2))),
        0.09921257
    ));
    assert!(close(
        prism_element_size(3, Some(ValueInput::Real(0.001))),
        0.00310039
    ));
    // A text size reads by its leading number with the unit ignored.
    assert!(close(
        prism_element_size(3, Some(ValueInput::Expression("0.1 mm".into()))),
        0.1
    ));
}

/// The refinement type is rebuilt from the computed size, and reading it
/// fails while the source model is removed.
#[test]
fn volumetric_refinement_type_reads_from_the_size() {
    use cw_features::volumetric::{
        VolumetricMeshRefinementTypes, VolumetricModelToMeshFeatures, add_volumetric_model_to_mesh,
    };
    for (raw, size, expected) in [
        (0, None, VolumetricMeshRefinementTypes::High),
        (1, None, VolumetricMeshRefinementTypes::Medium),
        (2, None, VolumetricMeshRefinementTypes::Low),
        (3, Some(0.1), VolumetricMeshRefinementTypes::Custom),
    ] {
        let mut comp = Component::new();
        let (_, model) = prism_model(&mut comp);
        let mut input = VolumetricModelToMeshFeatures::create_input(&comp, model);
        input.set_refinement_type(raw).unwrap();
        if let Some(size) = size {
            input
                .set_element_size(Some(ValueInput::Real(size)))
                .unwrap();
        }
        let mut kept = input.clone();
        kept.set_is_volumetric_model_removed(false);
        add_volumetric_model_to_mesh(&mut comp, &input).unwrap();
        add_volumetric_model_to_mesh(&mut comp, &kept).unwrap();
        let features = VolumetricModelToMeshFeatures::new(&comp);
        let err = features.item(0).unwrap().refinement_type().unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(
            features.item(1).unwrap().refinement_type().unwrap(),
            expected
        );
    }
}

/// The outputs exist after add; reading them while the timeline is rolled
/// back to the feature fails with code 3, while the to-mesh source model is
/// read only when rolled back.
#[test]
fn volumetric_outputs_and_rollback_reads() {
    use cw_features::volumetric::{
        VolumetricModelFeatures, VolumetricModelToMeshFeatures, add_volumetric_model_to_mesh,
    };
    let mut comp = Component::new();
    let (model_id, model) = prism_model(&mut comp);
    let input = VolumetricModelToMeshFeatures::create_input(&comp, model);
    let mesh_id = add_volumetric_model_to_mesh(&mut comp, &input).unwrap();
    let mesh = VolumetricModelToMeshFeatures::new(&comp).item(0).unwrap();
    assert!(mesh.mesh_body().is_ok());
    let code3 = FeatureErrorCode::BadApiCallError;
    assert_eq!(mesh.volumetric_model().unwrap_err().code(), code3);
    assert_eq!(mesh.element_size().unwrap_err().code(), code3);
    assert_eq!(mesh.small_shell_threshold().unwrap_err().code(), code3);

    comp.roll_to(mesh_id).unwrap();
    let mesh = VolumetricModelToMeshFeatures::new(&comp).item(0).unwrap();
    assert_eq!(mesh.volumetric_model().unwrap(), model);
    assert_eq!(mesh.mesh_body().unwrap_err().code(), code3);
    assert!(
        VolumetricModelFeatures::new(&comp)
            .item(0)
            .unwrap()
            .volumetric_model()
            .is_ok()
    );

    comp.roll_to(model_id).unwrap();
    let err = VolumetricModelFeatures::new(&comp)
        .item(0)
        .unwrap()
        .volumetric_model()
        .unwrap_err();
    assert_eq!(err.code(), code3);
}

/// A custom feature is found by its exact timeline name; a null name is
/// code 3.
#[test]
fn volumetric_custom_item_by_name() {
    use cw_features::volumetric::{
        VolumetricCustomEntity, VolumetricCustomFeatures, VolumetricModelFeatures,
        add_volumetric_custom,
    };
    let mut comp = Component::new();
    prism_model(&mut comp);
    let body = *VolumetricModelFeatures::new(&comp)
        .item(0)
        .unwrap()
        .boundary_body()
        .unwrap();
    let input =
        VolumetricCustomFeatures::create_input(&comp, VolumetricCustomEntity::BoundaryBody(body));
    add_volumetric_custom(&mut comp, &input).unwrap();
    let customs = VolumetricCustomFeatures::new(&comp);
    assert!(
        customs
            .item_by_name("Custom Volumetric Model Feature1")
            .is_some()
    );
    assert!(
        customs
            .item_by_name("custom volumetric model feature1")
            .is_none()
    );
    let err = customs.item_by_name_raw(None).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
}

/// Editing a to-mesh parameter's expression needs no roll-back.
#[test]
fn volumetric_parameter_edits_are_not_gated() {
    use cw_features::volumetric::{VolumetricModelToMeshFeatures, add_volumetric_model_to_mesh};
    let mut comp = Component::new();
    let (_, model) = prism_model(&mut comp);
    let input = VolumetricModelToMeshFeatures::create_input(&comp, model);
    let id = add_volumetric_model_to_mesh(&mut comp, &input).unwrap();
    assert!(matches!(
        comp.rollback_state(id),
        cw_features::RollBackState::NotRolledBack
    ));
    let pid = comp.feature(id).unwrap().parameters()[0];
    let units = comp.document_units().clone();
    comp.set_parameter_expression(pid, "1.5 mm", &units)
        .unwrap();
    assert_eq!(comp.param(pid).unwrap().expression(), "1.5 mm");
}

/// The null-rejection codes of the volumetric inputs.
#[test]
fn volumetric_null_rejection_codes() {
    use cw_features::volumetric::{
        VolumetricCustomFeatureInput, VolumetricModelFeatureInput, VolumetricModelFeatures,
    };
    let comp = Component::new();
    assert!(matches!(
        VolumetricModelFeatures::create_input_raw(&comp, None),
        Err(FeatureError::InternalValidation("boundaryBody"))
    ));
    let internal = FeatureErrorCode::InternalValidationError;
    let mut model_input = VolumetricModelFeatureInput::new();
    assert_eq!(
        model_input
            .set_boundary_body(&comp, None)
            .unwrap_err()
            .code(),
        internal
    );
    let mut custom_input = VolumetricCustomFeatureInput::new();
    assert_eq!(
        custom_input
            .set_volumetric_model(&comp, None)
            .unwrap_err()
            .code(),
        internal
    );
    assert_eq!(
        custom_input
            .set_boundary_body(&comp, None)
            .unwrap_err()
            .code(),
        internal
    );
}

/// The three families are always available.
#[test]
fn volumetric_families_are_always_available() {
    use cw_features::volumetric::{
        VolumetricCustomEntity, VolumetricCustomFeatures, VolumetricModelToMeshFeatures,
        add_volumetric_custom, add_volumetric_model_to_mesh,
    };
    let mut comp = Component::new();
    let (model_id, model) = prism_model(&mut comp);
    let input = VolumetricCustomFeatures::create_input(
        &comp,
        VolumetricCustomEntity::VolumetricModel(model),
    );
    let custom = add_volumetric_custom(&mut comp, &input).unwrap();
    let input = VolumetricModelToMeshFeatures::create_input(&comp, model);
    let mesh = add_volumetric_model_to_mesh(&mut comp, &input).unwrap();
    comp.roll_to(mesh).unwrap();
    let size = VolumetricModelToMeshFeatures::new(&comp)
        .item(0)
        .unwrap()
        .element_size()
        .unwrap()
        .value(comp.document_units())
        .unwrap();
    assert!((size - 0.04960628).abs() < 1e-8);
    for id in [model_id, custom, mesh] {
        assert!(comp.feature(id).is_some());
    }
}

/// A body is identified together with its component: another component's
/// body 5 is refused even when this component holds a body 5.
#[test]
fn a_foreign_body_with_a_local_index_is_refused() {
    use cw_features::volumetric::{
        VolumetricBoundaryBody, VolumetricModelFeatures, add_volumetric_model,
    };
    let mut comp_a = Component::new();
    let mut comp_b = Component::new();
    let five = cw_topology::BodyId::new(5);
    comp_a.register_body_geometry(five, z_box(0.0, 2.0));
    comp_b.register_body_geometry(five, z_box(0.0, 2.0));
    let from_b =
        VolumetricModelFeatures::create_input(&comp_b, VolumetricBoundaryBody::BRepBody(five))
            .unwrap();
    let err = add_volumetric_model(&mut comp_a, &from_b).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let own =
        VolumetricModelFeatures::create_input(&comp_a, VolumetricBoundaryBody::BRepBody(five))
            .unwrap();
    assert!(add_volumetric_model(&mut comp_a, &own).is_ok());
}

/// The direct-edit families' default names; a Remove is named after the
/// kind of item it removes, with its own running number per kind.
#[test]
fn direct_edit_default_names() {
    use cw_features::direct_edit::{
        OffsetFacesFeatures, RemoveItem, ReplaceFaceFeatures, ReplaceFaceTarget, add_offset_faces,
        add_remove, add_replace_face, add_reverse_normal,
    };
    let face = cw_topology::FaceId::new;
    let mut comp = Component::new();
    let offset = add_offset_faces(
        &mut comp,
        &OffsetFacesFeatures::create_input(vec![face(1)], ValueInput::Real(1.0)).unwrap(),
    )
    .unwrap()
    .unwrap();
    let replace = add_replace_face(
        &mut comp,
        &ReplaceFaceFeatures::create_input(vec![face(1)], true, ReplaceFaceTarget::Face(face(2))),
    )
    .unwrap();
    let reverse = add_reverse_normal(&mut comp, Some(vec![cw_topology::BodyId::new(3)]))
        .unwrap()
        .unwrap();
    let occurrence = comp.allocate_occurrence();
    let instance = add_remove(&mut comp, Some(RemoveItem::Occurrence(occurrence))).unwrap();
    let body = add_remove(
        &mut comp,
        Some(RemoveItem::Body(cw_topology::BodyId::new(4))),
    )
    .unwrap();
    let names: Vec<&str> = [offset, replace, reverse, instance, body]
        .iter()
        .map(|id| comp.feature(*id).unwrap().name())
        .collect();
    assert_eq!(
        names,
        [
            "OffsetFaces1",
            "ReplaceFace1",
            "Reverse Normal1",
            "RemoveInstance1",
            "RemoveBody1"
        ]
    );
    assert_eq!(
        FeatureClass::ReverseNormal.default_name_key(),
        "FusionSurfaceReverseNormal"
    );
}

/// In a direct design, offset faces and reverse normal create no feature and
/// return null with no error; replace face fails with code 2.
#[test]
fn direct_design_direct_edit_results() {
    use cw_features::direct_edit::{
        OffsetFacesFeatures, ReplaceFaceFeatures, ReplaceFaceTarget, ReverseNormalFeatures,
        add_offset_faces, add_replace_face, add_reverse_normal,
    };
    let face = cw_topology::FaceId::new;
    let mut comp = Component::new_direct();
    clear_last_error();
    let input = OffsetFacesFeatures::create_input(vec![face(1)], ValueInput::Real(1.0)).unwrap();
    assert_eq!(add_offset_faces(&mut comp, &input).unwrap(), None);
    assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
    let offsets = OffsetFacesFeatures::new(&comp);
    assert_eq!(offsets.count(), 0);
    assert!(offsets.item(0).is_none());
    assert!(offsets.item_by_name("OffsetFaces1").is_none());
    assert_eq!(comp.params().len(), 0);

    assert_eq!(
        add_reverse_normal(&mut comp, Some(vec![cw_topology::BodyId::new(1)])).unwrap(),
        None
    );
    assert_eq!(ReverseNormalFeatures::new(&comp).count(), 0);

    let input =
        ReplaceFaceFeatures::create_input(vec![face(1)], true, ReplaceFaceTarget::Face(face(2)));
    let err = add_replace_face(&mut comp, &input).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
}

/// Merge faces runs in a direct design or while a base feature is edited,
/// and works on the faces of the first face's body.
#[test]
fn merge_faces_environment_and_face_set() {
    use cw_features::direct_edit::{MergeFacesFeatures, add_merge_faces};
    let face = cw_topology::FaceId::new;
    let mut comp = Component::new();
    let base = cw_features::add_base_feature(&mut comp).unwrap();
    let input = MergeFacesFeatures::create_input(vec![face(1)], false).unwrap();
    let code = |r: Result<bool, FeatureError>| r.unwrap_err().code();
    assert_eq!(
        code(add_merge_faces(&mut comp, Some(&input))),
        FeatureErrorCode::InternalValidationError
    );
    assert!(cw_features::BaseFeature::start_edit(&mut comp, base));
    assert!(add_merge_faces(&mut comp, Some(&input)).unwrap());
    assert!(cw_features::BaseFeature::finish_edit(&mut comp, base));
    assert_eq!(
        code(add_merge_faces(&mut comp, Some(&input))),
        FeatureErrorCode::InternalValidationError
    );
    let mut direct = Component::new_direct();
    assert!(add_merge_faces(&mut direct, Some(&input)).unwrap());

    // On a registered prism: faces that do not belong to the first face's
    // body are dropped, repeats are kept once.
    let body = cw_topology::BodyId::new(1);
    direct.register_body_geometry(body, z_box(0.0, 2.0));
    let input =
        MergeFacesFeatures::create_input(vec![face(2), face(99), face(3), face(2)], true).unwrap();
    assert_eq!(
        MergeFacesFeatures::new(&direct).merge_set(&input),
        vec![face(2), face(3)]
    );
}

/// Reverse normal: null entries are skipped, a solid body is refused with
/// code 3 before anything is created, an unknown body is code 2.
#[test]
fn reverse_normal_takes_surface_bodies_only() {
    use cw_features::direct_edit::{ReverseNormalFeatures, add_reverse_normal_raw};
    let mut comp = Component::new();
    let solid = cw_topology::BodyId::new(1);
    let sheet = cw_topology::BodyId::new(2);
    comp.register_body_geometry(solid, z_box(0.0, 2.0));
    comp.register_body_geometry(sheet, square_sheet());
    let err = add_reverse_normal_raw(&mut comp, Some(vec![Some(sheet), Some(solid)])).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(ReverseNormalFeatures::new(&comp).count(), 0);
    let err = add_reverse_normal_raw(&mut comp, Some(vec![Some(cw_topology::BodyId::new(9))]))
        .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    let id = add_reverse_normal_raw(&mut comp, Some(vec![None, Some(sheet), None]))
        .unwrap()
        .unwrap();
    let view = ReverseNormalFeatures::new(&comp).item(0).unwrap();
    assert_eq!(view.id(), id);
    assert_eq!(view.surfaces(), Some(&[sheet][..]));
    assert!(
        add_reverse_normal_raw(&mut comp, Some(vec![]))
            .unwrap()
            .is_some()
    );
}

/// Remove refuses a direct design before the null check; a body or an
/// occurrence that does not resolve is code 2.
#[test]
fn remove_check_order() {
    use cw_features::direct_edit::{RemoveItem, add_remove};
    let mut direct = Component::new_direct();
    let err = add_remove(&mut direct, None).unwrap_err();
    assert!(matches!(err, FeatureError::RequestFailed(_)));
    let mut comp = Component::new();
    assert!(matches!(
        add_remove(&mut comp, None),
        Err(FeatureError::NullArgument("itemToRemove"))
    ));
    comp.register_body(cw_topology::BodyId::new(1));
    let err = add_remove(
        &mut comp,
        Some(RemoveItem::Body(cw_topology::BodyId::new(7))),
    )
    .unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    let mut other = Component::new();
    let foreign = other.allocate_occurrence();
    let err = add_remove(&mut comp, Some(RemoveItem::Occurrence(foreign))).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert!(
        add_remove(
            &mut comp,
            Some(RemoveItem::Body(cw_topology::BodyId::new(1)))
        )
        .is_ok()
    );
}

/// The direct-edit input checks: null, empty and null-element lists, a
/// zero offset distance, and the replace-face setters that gate first.
#[test]
fn direct_edit_input_checks() {
    use cw_features::direct_edit::{
        MergeFacesFeatures, OffsetFacesFeature, OffsetFacesFeatures, ReplaceFaceFeatures,
        add_offset_faces,
    };
    let face = cw_topology::FaceId::new;
    let bad = FeatureErrorCode::BadApiCallError;
    for faces in [None, Some(vec![])] {
        assert_eq!(
            MergeFacesFeatures::create_input_raw(faces, false)
                .unwrap_err()
                .code(),
            bad
        );
    }
    let mut merge = MergeFacesFeatures::create_input(vec![face(8)], false).unwrap();
    let err = merge
        .set_input_faces_raw(Some(vec![Some(face(1)), None]))
        .unwrap_err();
    assert_eq!(err.code(), bad);
    assert_eq!(merge.input_faces(), &[face(1)]);

    for (faces, distance) in [
        (None, Some(ValueInput::Real(1.0))),
        (Some(vec![]), Some(ValueInput::Real(1.0))),
        (Some(vec![face(1)]), None),
        (Some(vec![face(1)]), Some(ValueInput::Real(0.0))),
        (
            Some(vec![face(1)]),
            Some(ValueInput::Expression("0 mm".into())),
        ),
    ] {
        assert_eq!(
            OffsetFacesFeatures::create_input_raw(faces, distance)
                .unwrap_err()
                .code(),
            bad
        );
    }
    let mut offset =
        OffsetFacesFeatures::create_input(vec![face(2)], ValueInput::Real(1.0)).unwrap();
    let err = offset
        .set_faces_raw(Some(vec![Some(face(3)), None]))
        .unwrap_err();
    assert_eq!(err.code(), bad);
    assert_eq!(
        offset.faces(),
        &[face(2)],
        "the faces are checked before they replace the list"
    );

    let mut comp = Component::new();
    let id = add_offset_faces(&mut comp, &offset).unwrap().unwrap();
    assert!(matches!(
        OffsetFacesFeature::set_input_faces(&mut comp, id, Some(vec![])),
        Err(FeatureError::InvalidArgument("inputFaces"))
    ));

    assert!(matches!(
        ReplaceFaceFeatures::create_input_raw(None, true, None),
        Err(FeatureError::NullArgument("sourceFaces"))
    ));
    assert!(matches!(
        ReplaceFaceFeatures::create_input_raw(Some(vec![face(1)]), true, None),
        Err(FeatureError::NullArgument("targetFaces"))
    ));
}

/// Replace face resolves its faces through registered geometry: a source
/// that resolves nowhere is code 2, a target face or body on a solid is
/// code 3, an unknown target body is code 2.
#[test]
fn replace_face_entity_checks() {
    use cw_features::direct_edit::{ReplaceFaceFeatures, ReplaceFaceTarget, add_replace_face};
    let face = cw_topology::FaceId::new;
    let mut comp = Component::new();
    let solid = cw_topology::BodyId::new(1);
    let sheet = cw_topology::BodyId::new(2);
    comp.register_body_geometry(solid, z_box(0.0, 2.0));
    comp.register_body_geometry(sheet, square_sheet());
    let add = |comp: &mut Component, sources: Vec<cw_topology::FaceId>, target| {
        add_replace_face(
            comp,
            &ReplaceFaceFeatures::create_input(sources, true, target),
        )
        .map_err(|e| e.code())
    };
    assert_eq!(
        add(
            &mut comp,
            vec![face(99)],
            ReplaceFaceTarget::SurfaceBody(sheet)
        )
        .unwrap_err(),
        FeatureErrorCode::InternalValidationError
    );
    assert_eq!(
        add(&mut comp, vec![face(2)], ReplaceFaceTarget::Face(face(3))).unwrap_err(),
        FeatureErrorCode::BadApiCallError
    );
    assert_eq!(
        add(
            &mut comp,
            vec![face(2)],
            ReplaceFaceTarget::SurfaceBody(solid)
        )
        .unwrap_err(),
        FeatureErrorCode::BadApiCallError
    );
    assert_eq!(
        add(
            &mut comp,
            vec![face(2)],
            ReplaceFaceTarget::SurfaceBody(cw_topology::BodyId::new(5))
        )
        .unwrap_err(),
        FeatureErrorCode::InternalValidationError
    );
    // The checks pass and the replace computes: the bottom of the box takes
    // the sheet's plane, which it already lies on.
    assert!(
        add(
            &mut comp,
            vec![face(1)],
            ReplaceFaceTarget::SurfaceBody(sheet)
        )
        .is_ok()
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
    let emboss = EmbossFeatures::create_input(
        &comp,
        vec![emboss_profile],
        vec![side],
        ValueInput::Real(0.2),
    )
    .unwrap();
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
    let move_input = MoveFeatures::new(&comp)
        .create_input_raw(
            Some(vec![MoveEntity::BRepBody(BodyId::new(0))]),
            Some(MoveTransform::identity()),
        )
        .unwrap();
    let move_id = add_move(&mut comp, &move_input).unwrap();
    let path_pattern = PathPatternFeatures::create_input(
        &comp,
        vec![PathPatternEntity::BRepBody(BodyId::new(0))],
        cw_features::Path::from_entities(vec![cw_features::PathEntity::BRepEdge(
            cw_topology::EdgeId::new(0),
        )]),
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

/// CF-217: the rectangular-pattern element positions compute, checked against
/// the reference: three unit cubes 2 cm apart along x (spacing type), the
/// extent type dividing the distance by count − 1, the copies listed before
/// the source body.
#[test]
fn rectangular_pattern_positions_compute() {
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_features::body_ops::extent;
    use cw_features::sweep::ConstructionAxisId;
    use cw_features::{
        PatternDistanceType, RectangularDirectionEntity, RectangularPatternEntity,
        RectangularPatternFeatures, add_rectangular_pattern,
    };
    use cw_geom::InfiniteLine3D;
    use cw_topology::BodyId;

    // The spacing formula: extent type divides by count − 1.
    assert_eq!(
        cw_features::RectangularPatternState::instance_spacing(
            2.0,
            3,
            PatternDistanceType::ExtentPatternDistanceType
        ),
        1.0
    );

    for (kind, distance) in [
        (PatternDistanceType::SpacingPatternDistanceType, 2.0),
        (PatternDistanceType::ExtentPatternDistanceType, 4.0),
    ] {
        let mut comp = Component::new();
        let cube = OrientedBoundingBox3D::create(
            Point3::new(0.5, 0.5, 0.5),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
            1.0,
            1.0,
        )
        .unwrap();
        comp.register_body_geometry(
            BodyId::new(0),
            TemporaryBRepManager::get().create_box(&cube).unwrap(),
        );
        let axis = ConstructionAxisId::new(1);
        comp.register_axis_geometry(
            axis,
            InfiniteLine3D::create(Point3::ORIGIN, Vector3::new(1.0, 0.0, 0.0)).unwrap(),
        );
        let mut input = RectangularPatternFeatures::create_input(
            vec![RectangularPatternEntity::BRepBody(BodyId::new(0))],
            RectangularDirectionEntity::ConstructionAxis(axis),
            ValueInput::Real(3.0),
            ValueInput::Real(distance),
            kind,
        )
        .unwrap();
        input.set_direction_two(
            Some(RectangularDirectionEntity::ConstructionAxis(axis)),
            Some(ValueInput::Real(1.0)),
            Some(ValueInput::Real(0.0)),
        );
        let id = add_rectangular_pattern(&mut comp, &input).unwrap();
        assert!(comp.computed(id).is_some());
        assert_eq!(
            comp.result_bodies(id),
            &[BodyId::new(1), BodyId::new(2), BodyId::new(0)]
        );
        let mut corners: Vec<f64> = comp
            .resolved_body_geometries()
            .into_iter()
            .map(|(_, b)| extent(b).0.x)
            .collect();
        corners.sort_by(f64::total_cmp);
        assert_eq!(corners, vec![0.0, 2.0, 4.0]);
    }
}

/// CF-218: the five surface-utility families (stitch, thicken, offset,
/// patch, surface delete face) compute, checked against the reference
/// results on the 4 × 4 × 2 box: deleting the top leaves a 48 cm² open box
/// (5/12/8); offsetting the top by 1 gives a 4 × 4 sheet at z = 3 listed
/// after the box; the 4 × 4 square patch is a 16 cm² sheet (1/4/4) and
/// thickening it by 0.5 gives an 8 cm³ slab (6/12/8) listed before the
/// sheet; stitching the six unstitched faces gives the 32 cm³ box back.
#[test]
fn surface_utilities_compute() {
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_features::body_ops::{extent, face_outer_polyline, measure};
    use cw_features::extrude::FeatureOperations;
    use cw_features::{
        OffsetFeatures, PatchBoundaryCurve, PatchFeatures, StitchFeatures, ThickenFeatures,
        UnstitchEntity, add_offset, add_patch, add_stitch, add_surface_delete_face, add_thicken,
        add_unstitch,
    };
    use cw_topology::{BodyId, FaceId};

    let box_component = || {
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
        let top: FaceId = body
            .faces()
            .into_iter()
            .find(|f| face_outer_polyline(&body, *f).is_some_and(|p| p.iter().all(|q| q.z == 2.0)))
            .unwrap();
        let mut comp = Component::new();
        comp.register_body_geometry(BodyId::new(0), body);
        (comp, top)
    };
    let counts = |m: &cw_features::body_ops::BodyMeasure| [m.faces, m.edges, m.vertices];

    // Surface delete face.
    let (mut comp, top) = box_component();
    let id = add_surface_delete_face(&mut comp, vec![top])
        .unwrap()
        .unwrap();
    assert!(comp.computed(id).is_some());
    let m = measure(comp.body_geometry(BodyId::new(0)).unwrap()).unwrap();
    assert!(!m.is_solid && (m.area - 48.0).abs() < 1e-9);
    assert_eq!(counts(&m), [5, 12, 8]);

    // Offset.
    let (mut comp, top) = box_component();
    let offset = OffsetFeatures::create_input(
        vec![top],
        ValueInput::Real(1.0),
        FeatureOperations::NewBodyFeatureOperation,
        false,
    );
    let id = add_offset(&mut comp, &offset).unwrap();
    assert_eq!(comp.result_bodies(id), &[BodyId::new(0), BodyId::new(1)]);
    let sheet = comp.body_geometry(BodyId::new(1)).unwrap();
    let m = measure(sheet).unwrap();
    assert!(!m.is_solid && (m.area - 16.0).abs() < 1e-9);
    assert_eq!(counts(&m), [1, 4, 4]);
    let (lo, hi) = extent(sheet);
    assert!((lo.z - 3.0).abs() < 1e-9 && (hi.z - 3.0).abs() < 1e-9);

    // Patch, then thicken.
    let mut comp = Component::new();
    let profile = comp.add_profile(square_geometry(2.0));
    let patch = PatchFeatures::new(&comp)
        .create_input(
            PatchBoundaryCurve::Profile(profile),
            FeatureOperations::NewBodyFeatureOperation,
        )
        .unwrap();
    let patch_id = add_patch(&mut comp, &patch).unwrap();
    assert!(comp.computed(patch_id).is_some());
    let sheet = comp.resolved_body_geometries()[0].0;
    let m = measure(comp.body_geometry(sheet).unwrap()).unwrap();
    assert!(!m.is_solid && (m.area - 16.0).abs() < 1e-9);
    assert_eq!(counts(&m), [1, 4, 4]);
    let face = comp.body_geometry(sheet).unwrap().faces()[0];
    let thicken = ThickenFeatures::create_input(
        vec![face],
        ValueInput::Real(0.5),
        false,
        FeatureOperations::NewBodyFeatureOperation,
        false,
    );
    let thicken_id = add_thicken(&mut comp, &thicken).unwrap();
    let result = comp.result_bodies(thicken_id).to_vec();
    assert_eq!(result.len(), 2);
    assert_eq!(result[1], sheet);
    let m = measure(comp.body_geometry(result[0]).unwrap()).unwrap();
    assert!(m.is_solid && (m.volume - 8.0).abs() < 1e-9 && (m.area - 40.0).abs() < 1e-9);
    assert_eq!(counts(&m), [6, 12, 8]);

    // Stitch the unstitched box.
    let (mut comp, _) = box_component();
    add_unstitch(&mut comp, vec![UnstitchEntity::Body(BodyId::new(0))], false).unwrap();
    let sheets: Vec<BodyId> = comp
        .resolved_body_geometries()
        .into_iter()
        .map(|(id, _)| id)
        .collect();
    assert_eq!(sheets.len(), 6);
    let stitch = StitchFeatures::create_input(
        sheets,
        ValueInput::Real(0.01),
        FeatureOperations::NewBodyFeatureOperation,
    );
    let stitch_id = add_stitch(&mut comp, &stitch).unwrap().unwrap();
    assert!(comp.computed(stitch_id).is_some());
    let all = comp.resolved_body_geometries();
    assert_eq!(all.len(), 1);
    let m = measure(all[0].1).unwrap();
    assert!(m.is_solid && (m.volume - 32.0).abs() < 1e-9 && (m.area - 64.0).abs() < 1e-9);
    assert_eq!(counts(&m), [6, 12, 8]);
}

/// CF-219: delete face computes on registered bodies, checked against the
/// reference results: deleting the walls of a pocket in the 4 × 4 × 2 box
/// heals it back to the plain box (32 cm³, 64 cm², 6/12/8), and deleting
/// the top of the box cannot heal (code 3, "DeleteFace1 / Compute Failed //
/// DELETE_FACES_FAILED_TO_FILL_GAP - …"), leaving no feature behind.
#[test]
fn delete_face_computes() {
    use cw_brep::{BooleanType, OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_features::add_delete_face;
    use cw_features::body_ops::{boolean, face_outer_polyline, measure};
    use cw_topology::{BodyId, FaceId};

    let block = |lo: [f64; 3], hi: [f64; 3]| {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(
                0.5 * (lo[0] + hi[0]),
                0.5 * (lo[1] + hi[1]),
                0.5 * (lo[2] + hi[2]),
            ),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            hi[0] - lo[0],
            hi[1] - lo[1],
            hi[2] - lo[2],
        )
        .unwrap();
        TemporaryBRepManager::get().create_box(&obb).unwrap()
    };
    let faces_where = |body: &cw_brep::BRepBody, keep: &dyn Fn(&Point3) -> bool| -> Vec<FaceId> {
        body.faces()
            .into_iter()
            .filter(|f| face_outer_polyline(body, *f).is_some_and(|p| p.iter().all(keep)))
            .collect()
    };

    let pocketed = boolean(
        &block([-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]),
        &block([-1.0, -1.0, 1.0], [1.0, 1.0, 2.0]),
        BooleanType::Difference,
    )
    .unwrap()
    .unwrap();
    let pocket = faces_where(&pocketed, &|q| {
        q.x.abs() <= 1.0 && q.y.abs() <= 1.0 && (1.0..=2.0).contains(&q.z)
    });
    assert_eq!(pocket.len(), 5);
    let mut comp = Component::new();
    comp.register_body_geometry(BodyId::new(0), pocketed);
    let id = add_delete_face(&mut comp, pocket).unwrap().unwrap();
    assert!(comp.computed(id).is_some());
    let healed = comp.resolved_body_geometries();
    assert_eq!(healed.len(), 1);
    let m = measure(healed[0].1).unwrap();
    assert!(m.is_solid);
    assert!((m.volume - 32.0).abs() < 1e-9 && (m.area - 64.0).abs() < 1e-9);
    assert_eq!([m.faces, m.edges, m.vertices], [6, 12, 8]);

    let plain = block([-2.0, -2.0, 0.0], [2.0, 2.0, 2.0]);
    let top = faces_where(&plain, &|q| q.z == 2.0);
    let mut comp = Component::new();
    comp.register_body_geometry(BodyId::new(0), plain);
    let err = add_delete_face(&mut comp, top).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert!(
        err.message()
            .starts_with("DeleteFace1 / Compute Failed // DELETE_FACES_FAILED_TO_FILL_GAP - ")
    );
    assert_eq!(comp.iter_creation_order().count(), 0);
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
        &comp,
        vec![FaceId::new(1)],
        UntrimLoopTypes::AllLoops,
        None,
    )
    .unwrap();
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
    let web = WebFeatures::create_input(vec![], ValueInput::Real(0.5), BodyId::new(7)).unwrap();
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
        OffsetFacesFeatures::create_input(vec![FaceId::new(1)], ValueInput::Real(2.0)).unwrap();
    let offset_id = add_offset_faces(&mut comp, &offset_faces).unwrap().unwrap();
    let replace_face = ReplaceFaceFeatures::create_input(
        vec![FaceId::new(1)],
        true,
        ReplaceFaceTarget::Face(FaceId::new(2)),
    );
    let replace_id = add_replace_face(&mut comp, &replace_face).unwrap();
    let reverse_id = add_reverse_normal(&mut comp, Some(vec![BodyId::new(0)]))
        .unwrap()
        .unwrap();
    let remove_id = add_remove(&mut comp, Some(RemoveItem::Body(BodyId::new(1)))).unwrap();

    for id in [offset_id, replace_id, reverse_id, remove_id] {
        comp.roll_to(id).unwrap();
        assert!(
            comp.computed(id).is_none(),
            "the compute layer models no direct-edit family"
        );
    }
}

/// The compute event fires from the custom feature's own compute: `add`
/// creates the feature with an update (one call) and an explicit dispatch
/// calls the handler again.
#[test]
fn custom_compute_event_fires_from_the_feature_compute() {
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
        let definition = CustomFeatureDefinition::create("acme.OpenPin1", "OpenPin", ".").unwrap();
        definition
            .custom_feature_compute()
            .add(Arc::new(OpenLogHandler(log.clone())));

        let mut comp = Component::new();
        let input = CustomFeatures::create_input(definition);
        let id = add_custom(&mut comp, Some(&input)).unwrap();
        assert_eq!(*log.lock().unwrap(), vec![id.index()]);
        assert!(dispatch_custom_compute(&mut comp, id).is_ok());
        assert_eq!(*log.lock().unwrap(), vec![id.index(), id.index()]);
    });
}

/// The dispatch itself adds no timeline node and changes no order.
#[test]
fn custom_compute_dispatch_adds_nothing() {
    use std::sync::{Arc, Mutex};

    use cw_features::{
        Component, CustomFeatureDefinition, CustomFeatureEventArgs, CustomFeatureEventHandler,
        CustomFeatures, add_custom, dispatch_custom_compute,
    };

    #[derive(Debug)]
    struct EditingHandler(Arc<Mutex<Vec<u64>>>);

    impl CustomFeatureEventHandler for EditingHandler {
        fn notify(&self, args: &CustomFeatureEventArgs) {
            self.0
                .lock()
                .expect("the edit log is not poisoned")
                .push(args.custom_feature_id().index());
        }
    }

    on_ui_thread(|| {
        let log = Arc::new(Mutex::new(Vec::new()));
        let definition = CustomFeatureDefinition::create("acme.EditPin1", "EditPin", ".").unwrap();
        definition
            .custom_feature_compute()
            .add(Arc::new(EditingHandler(log.clone())));

        let mut comp = Component::new();
        let input = CustomFeatures::create_input(definition);
        let id = add_custom(&mut comp, Some(&input)).unwrap();

        let before: Vec<u64> = comp.iter_creation_order().map(|f| f.id().index()).collect();
        assert!(dispatch_custom_compute(&mut comp, id).is_ok());
        let after: Vec<u64> = comp.iter_creation_order().map(|f| f.id().index()).collect();
        assert_eq!(before, after);
        assert!(comp.is_live(id));
        assert_eq!(log.lock().unwrap().len(), 2);
    });
}

/// The handler's status sets the health; only when the feature has no error
/// does an unhealthy input feature make it a warning.
#[test]
fn custom_compute_input_health() {
    use std::sync::Arc;

    use cw_features::{
        COMPUTE_STATUS_ERROR, COMPUTE_STATUS_WARNING, Component, CustomDependencyEntity,
        CustomFeatureDefinition, CustomFeatureEventArgs, CustomFeatureEventHandler, CustomFeatures,
        FeatureHealthState, add_custom, compute_status_to_health, dispatch_custom_compute,
    };

    #[derive(Debug)]
    struct OkHandler;

    impl CustomFeatureEventHandler for OkHandler {
        fn notify(&self, _args: &CustomFeatureEventArgs) {}
    }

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
        let ok_definition =
            CustomFeatureDefinition::create("acme.ChildPin0", "ChildPin0", ".").unwrap();
        ok_definition
            .custom_feature_compute()
            .add(Arc::new(OkHandler));
        let warn_definition =
            CustomFeatureDefinition::create("acme.ChildPin1", "ChildPin1", ".").unwrap();
        warn_definition
            .custom_feature_compute()
            .add(Arc::new(WarnHandler));
        let err_definition =
            CustomFeatureDefinition::create("acme.ChildPin2", "ChildPin2", ".").unwrap();
        err_definition
            .custom_feature_compute()
            .add(Arc::new(ErrHandler));

        let mut comp = Component::new();
        let warn_id = add_custom(
            &mut comp,
            Some(&CustomFeatures::create_input(warn_definition)),
        )
        .unwrap();
        assert_eq!(
            dispatch_custom_compute(&mut comp, warn_id).unwrap(),
            COMPUTE_STATUS_WARNING
        );
        assert_eq!(
            comp.feature(warn_id).unwrap().health_state(),
            FeatureHealthState::WarningFeatureHealthState
        );
        assert_eq!(
            compute_status_to_health(COMPUTE_STATUS_WARNING),
            FeatureHealthState::WarningFeatureHealthState
        );

        // An error feature with a parameter the custom features depend on.
        let mut err_input = CustomFeatures::create_input(err_definition.clone());
        err_input
            .add_custom_parameter(
                Some("p"),
                Some("Length"),
                Some(cw_features::ValueInput::Real(1.0)),
                Some("cm"),
                true,
            )
            .unwrap();
        let source = add_custom(&mut comp, Some(&err_input)).unwrap();
        assert_eq!(
            comp.feature(source).unwrap().health_state(),
            FeatureHealthState::ErrorFeatureHealthState
        );
        let item = comp.feature(source).unwrap().parameters()[0];

        let mut ok_input = CustomFeatures::create_input(ok_definition);
        ok_input
            .add_dependency(Some("dep"), Some(CustomDependencyEntity::Parameter(item)))
            .unwrap();
        let ok_id = add_custom(&mut comp, Some(&ok_input)).unwrap();
        assert_eq!(
            comp.feature(ok_id).unwrap().health_state(),
            FeatureHealthState::WarningFeatureHealthState
        );

        let mut err_dep_input = CustomFeatures::create_input(err_definition);
        err_dep_input
            .add_dependency(Some("dep"), Some(CustomDependencyEntity::Parameter(item)))
            .unwrap();
        let err_id = add_custom(&mut comp, Some(&err_dep_input)).unwrap();
        assert_eq!(
            dispatch_custom_compute(&mut comp, err_id).unwrap_or(COMPUTE_STATUS_ERROR),
            COMPUTE_STATUS_ERROR
        );
        assert_eq!(
            comp.feature(err_id).unwrap().health_state(),
            FeatureHealthState::ErrorFeatureHealthState
        );
    });
}

/// `add` refuses a derive into its own source, an unresolvable source and
/// a source that was never saved, each with code 3; it walks no cycle.
#[test]
fn derive_add_destination_validation() {
    use cw_features::{
        Component, DeriveFeatures, FeatureErrorCode, add_derive, set_source_design_available,
    };

    let comp_a = saved_source("A", 1);
    let mut comp_b = saved_source("B", 1);
    let input = DeriveFeatures::create_input(&comp_a, comp_b.design_id()).unwrap();
    let err = add_derive(&mut comp_b, Some(&input)).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    let mut target = Component::new();
    let unsaved = Component::new();
    let input = DeriveFeatures::create_input(&target, unsaved.design_id()).unwrap();
    let err = add_derive(&mut target, Some(&input)).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

    let gone = saved_source("Gone", 1);
    set_source_design_available(gone.design_id(), false);
    let input = DeriveFeatures::create_input(&target, gone.design_id()).unwrap();
    let err = add_derive(&mut target, Some(&input)).unwrap_err();
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    assert_eq!(DeriveFeatures::new(&target).count(), 0);

    let mut a = saved_source("A2", 1);
    let mut b = saved_source("B2", 1);
    let mut c = saved_source("C2", 1);
    let input_ab = DeriveFeatures::create_input(&a, b.design_id()).unwrap();
    add_derive(&mut a, Some(&input_ab)).unwrap();
    let input_bc = DeriveFeatures::create_input(&b, c.design_id()).unwrap();
    add_derive(&mut b, Some(&input_bc)).unwrap();
    let input_ca = DeriveFeatures::create_input(&c, a.design_id()).unwrap();
    assert!(add_derive(&mut c, Some(&input_ca)).is_ok());
}

/// A sphere owns one Diameter parameter; a torus owns MinorDiameter then
/// MajorDiameter, all lengths.
#[test]
fn sphere_and_torus_parameters() {
    use cw_features::{Component, FeatureClass};
    let mut comp = Component::new();
    let sphere = comp.add_feature(FeatureClass::Sphere);
    let torus = comp.add_feature(FeatureClass::Torus);
    let roles = |id| -> Vec<(String, String)> {
        comp.feature(id)
            .unwrap()
            .parameters()
            .iter()
            .map(|p| {
                let p = comp.param(*p).unwrap();
                (p.role().to_owned(), p.units().to_owned())
            })
            .collect()
    };
    let cm = |r: &str| (r.to_owned(), "cm".to_owned());
    assert_eq!(roles(sphere), vec![cm("Diameter")]);
    assert_eq!(roles(torus), vec![cm("MinorDiameter"), cm("MajorDiameter")]);
    assert_eq!(comp.feature(sphere).unwrap().name(), "SpherePrimitive1");
    assert_eq!(comp.feature(torus).unwrap().name(), "TorusPrimitive1");
    assert_eq!(
        FeatureClass::Sphere.default_name_key(),
        "FeatureSpherePrimitive"
    );
    assert_eq!(
        FeatureClass::Torus.default_name_key(),
        "FeatureTorusPrimitive"
    );
}

/// Every entity of a path built by `create` carries its curve.
#[test]
fn every_path_entity_carries_its_curve() {
    use cw_features::{
        ChainedCurveOptions, ChainedCurveSource, PathEntity, PathEntityGeometry,
        record_path_entity_geometry,
    };
    use cw_geom::{Curve3D, Line3D};
    use cw_math::Point3;
    use cw_topology::EdgeId;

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
}

/// A circular pattern places element k by a right-hand rotation of k steps
/// about its axis: a full turn shares the angle among all elements, any
/// other angle spans from the first element to the last.
#[test]
fn pattern_element_transform_values() {
    use cw_features::circular_pattern::{
        CircularPatternEntity, CircularPatternFeatures, PatternAxis,
    };
    use cw_features::sweep::ConstructionAxisId;
    use cw_features::{Component, add_circular_pattern};
    use cw_geom::InfiniteLine3D;
    use cw_math::{Matrix4, Point3, Vector3};
    use cw_topology::BodyId;

    let axis = ConstructionAxisId::new(1);
    let rotated = |angle: f64, quarter: bool| {
        let mut comp = Component::new();
        comp.register_axis_geometry(
            axis,
            InfiniteLine3D::create(Point3::new(1.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0))
                .unwrap(),
        );
        let mut input = CircularPatternFeatures::create_input(
            vec![CircularPatternEntity::BRepBody(BodyId::new(0))],
            PatternAxis::ConstructionAxis(axis),
        )
        .unwrap();
        input.set_quantity(ValueInput::Real(3.0)).unwrap();
        if quarter {
            input.set_total_angle(ValueInput::Real(angle)).unwrap();
        }
        let id = add_circular_pattern(&mut comp, &input).unwrap();
        let feature = CircularPatternFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        let elements = feature.pattern_elements().unwrap();
        assert_eq!(
            elements.item(0).unwrap().transform(),
            Some(Matrix4::IDENTITY)
        );
        (1..3)
            .map(|i| elements.item(i).unwrap().transform().unwrap())
            .collect::<Vec<_>>()
    };
    let about = |angle: f64| {
        Matrix4::rotation(
            angle,
            Vector3::new(0.0, 0.0, 1.0),
            Point3::new(1.0, 0.0, 0.0),
        )
    };
    let turn = rotated(std::f64::consts::TAU, false);
    let third = std::f64::consts::TAU / 3.0;
    assert!(turn[0].is_equal_to(&about(third)));
    assert!(turn[1].is_equal_to(&about(2.0 * third)));
    let quarter = rotated(std::f64::consts::FRAC_PI_2, true);
    let step = std::f64::consts::FRAC_PI_4;
    assert!(quarter[0].is_equal_to(&about(step)));
    assert!(quarter[1].is_equal_to(&about(2.0 * step)));
    let p = quarter[1].transform_point(Point3::new(2.0, 0.0, 0.0));
    assert!((p.x - 1.0).abs() < 1e-9 && (p.y - 1.0).abs() < 1e-9);
}

/// With no body geometry registered, replace face keeps its face handles as
/// given.
#[test]
fn replace_face_keeps_handles_without_geometry() {
    use cw_features::{Component, ReplaceFaceFeatures, ReplaceFaceTarget, add_replace_face};
    use cw_topology::FaceId;

    let mut comp = Component::new();
    let stale = FaceId::new(900_001);
    let input =
        ReplaceFaceFeatures::create_input(vec![stale], true, ReplaceFaceTarget::Face(stale));
    let id = add_replace_face(&mut comp, &input).unwrap();

    let state = comp.replace_face_state(id).unwrap();
    assert_eq!(state.source_faces(), &[stale]);
    assert_eq!(state.target_faces(), Some(ReplaceFaceTarget::Face(stale)));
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
    // fails, code 3) and records the handle-only state.
    let emboss_profile = comp.add_profile(square_geometry(0.5));
    let emboss = EmbossFeatures::create_input(
        &comp,
        vec![emboss_profile],
        vec![face],
        ValueInput::Real(0.0),
    )
    .unwrap();
    let emboss_id = add_emboss(&mut comp, &emboss).unwrap();

    // The modelled state: the selection reads back as given and no compute
    // result exists, so the zero-thickness observable cannot be produced.
    assert_eq!(comp.emboss_state(emboss_id).unwrap().input_faces(), &[face]);
    assert!(comp.computed(emboss_id).is_none());

    // The open question (differential confirmation): the settled behaviour
    // of a zero-thickness emboss and of bodies coincident with the target
    // geometry, which no crate-layer fixture can observe.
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

/// The readback view of a move feature.
fn move_view(comp: &Component, id: cw_features::FeatureId) -> cw_features::MoveFeature<'_> {
    cw_features::MoveFeatures::new(comp)
        .item_by_name(comp.name(id).unwrap())
        .unwrap()
}

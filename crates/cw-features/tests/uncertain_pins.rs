//! Ignored differential pins for the open items in `UNCERTAIN.md`.
//!
//! Each pin encodes the behavior the crate models **today** for one open question, with
//! `#[ignore = "needs differential confirmation"]`. When the oracle confirms or refutes
//! an item: unpin the test, fix the model if refuted, update `UNCERTAIN.md`.

use cw_features::{
    BaseMember, Component, ExtentDefinition, ExtentEntity, ExtentOwner, FeatureClass, FeatureError,
    FeatureErrorCode, FeatureId, ModelParameter, ParamId, ParameterRegistry, ValueInput,
    role_units, unique_name,
};

/// CF-1: the modeled message shapes (codes settled; exact texts are the capture item).
#[test]
#[ignore = "needs differential confirmation"]
fn last_error_message_shapes() {
    let err = FeatureError::InternalValidation("cond");
    assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    assert!(err.message().starts_with("InternalValidationError"));
    let err = FeatureError::BadIndex;
    assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    let err = FeatureError::Expression("parse error".to_owned());
    assert_eq!(err.code(), FeatureErrorCode::ExpressionError);
}

/// CF-2: allocation continues past the high-water mark after a deletion (the rule the
/// fixtures confirm; option-change allocation order beyond them is the open part).
#[test]
#[ignore = "needs differential confirmation"]
fn param_allocation_beyond_fixtures() {
    let mut reg = ParameterRegistry::new();
    let a = reg.allocate("AlongDistance", "1");
    let b = reg.allocate("TaperAngle", "0");
    let c = reg.allocate("HoleDepth", "2");
    reg.remove(b);
    let d = reg.allocate("HoleDiameter", "3");
    assert_eq!(reg.get(a).unwrap().name(), "d1");
    assert_eq!(reg.get(c).unwrap().name(), "d3");
    assert_eq!(reg.get(d).unwrap().name(), "d4");
}

/// CF-3: linked-feature list iterates in list order.
#[test]
#[ignore = "needs differential confirmation"]
fn feature_list_iteration_order() {
    let mut c = Component::new();
    let a = c.add_feature(FeatureClass::Extrude);
    let b = c.add_feature(FeatureClass::Hole);
    c.link_features(a, vec![b, a]);
    let list = c.feature(a).unwrap().linked_feature_list();
    assert_eq!(list.count(), 2);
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
    // Inferred (not pinned by §24.6):
    assert_eq!(role_units("MidParams"), "cm");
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
    let mut reg = ParameterRegistry::new();
    let side1 = reg.allocate("Side1Offset", "1");
    let side2 = reg.allocate("Side2Offset", "2");
    let mut c = Component::new();
    let f = c.add_feature(FeatureClass::Extrude);
    let e = c.add_extent(
        ExtentDefinition::create_to_entity(Some(ExtentEntity::BRepFace), true, None).unwrap(),
    );
    c.set_extent_parent(e, f).unwrap();
    let owner = ExtrudeOwner {
        fid: f,
        params: vec![("Side1Offset", side1), ("Side2Offset", side2)],
    };
    // Modeled: the fresh (false) flag reads the side-two parameter.
    assert_eq!(
        c.extent(e).unwrap().to_entity_offset(Some(&owner)).unwrap(),
        BaseMember::Attached(side2)
    );
}

/// CF-13: the rename request is modeled as always succeeding.
#[test]
#[ignore = "needs differential confirmation"]
fn rename_execution_always_succeeds() {
    let mut c = Component::new();
    let f = c.add_feature(FeatureClass::Extrude);
    assert!(c.rename(f, "Whatever").unwrap());
    assert_eq!(c.name(f).unwrap(), "Whatever");
    assert_eq!(c.undo_log().len(), 1);
    assert_eq!(c.undo_log()[0], "rename Extrude1 to Whatever");
}

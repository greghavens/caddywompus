//! The creation routine of `ExtrudeFeatures::add` (§5.2): the settled checks 0–6 in
//! order, the parameter allocation (§24.6), the extent attachment (§4.1) and the stored
//! [`ExtrudeState`](crate::extrude::ExtrudeState).
//!
//! The checks run in the settled order and the first failing check wins. The thin-extrude
//! health (U-EX5) settles against the profile before the feature is created: a thickness
//! that does not settle fails with the health key as a code-3 message
//! (`ASM_API_FAILED`, `ASM_LOP_OFF_BAD_OFFSET`).

use cw_units::{UnitContext, UnitSystem};

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{ExtentKindData, GeometryIdentity};
use crate::extrude::{
    ExtrudeFeatureInput, ExtrudeState, FeatureOperations, ProfileShape, ThinExtrudeState,
    value_text,
};
use crate::feature::{ExtentRole, FeatureClass, FeatureId};
use crate::parameter::ParamId;

/// `ExtrudeFeatures::add(input)` (§5.1/§5.2): creates the extrusion. The failed calls are
/// recorded into the last-error sink (§24) before they are returned.
pub fn add_extrude(
    comp: &mut Component,
    input: &ExtrudeFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_extrude(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The creation checks and the feature creation (§5.2, checks 0–6).
fn create_extrude(
    comp: &mut Component,
    input: &ExtrudeFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // Check 0: internal state first — an input without a stored profile fails with code 2
    // (unreachable after `createInput`, which requires a profile).
    let Some(profile_id) = input.profile else {
        return Err(FeatureError::InternalValidation(
            "extrude input without a profile",
        ));
    };
    let profile = comp
        .profile(profile_id)
        .ok_or(FeatureError::InternalValidation(
            "extrude profile reference is not live",
        ))?;

    // Check 1: the target base feature (§1.4): code 3 when it is not a base feature or
    // not in edit state. The edit state itself is not modelled in this layer (the
    // base-feature workstream tracks startEdit/finishEdit): a live base-feature target
    // is accepted.
    if let Some(target) = input.target_base_feature {
        let ok = comp
            .feature(target)
            .is_some_and(|f| f.class() == FeatureClass::BaseFeature);
        if !ok {
            return Err(FeatureError::InvalidArgument(
                "targetBaseFeature is not a base feature in edit state",
            ));
        }
    }

    // Check 2: surface extrudes accept only NewBody or NewComponent.
    if !input.is_solid
        && !matches!(
            input.operation,
            FeatureOperations::NewBodyFeatureOperation
                | FeatureOperations::NewComponentFeatureOperation
        )
    {
        return Err(FeatureError::InvalidArgument(
            "a surface extrude accepts only NewBody or NewComponent operations",
        ));
    }

    // Check 3: an edit of an existing feature rejects NewComponentFeatureOperation.
    if input.edit_of.is_some() && input.operation == FeatureOperations::NewComponentFeatureOperation
    {
        return Err(FeatureError::InvalidArgument(
            "NewComponentFeatureOperation is not valid when editing a feature",
        ));
    }

    // Check 4: a profile that cannot be resolved fails with code 3.
    if matches!(profile.shape, ProfileShape::Unresolved) {
        return Err(FeatureError::InvalidArgument(
            "the profile cannot be resolved",
        ));
    }

    // U-EX4: no stored side-one extent → internal-validation error (code 2); the
    // creation routine throws at the missing side-one extent.
    if input.extent_one.is_none() {
        return Err(FeatureError::InternalValidation(
            "no side-one extent stored on the extrude input",
        ));
    }

    // Check 5: the through-all sides run the farthest-body search (5.6, "All"). This
    // layer has no body arena, so no through-all side can find a body: when no other
    // side carries a non-through-all extent, `add` fails with code 3 (the message says
    // no body was found to extrude through). UNCERTAIN.md: the search internals and the
    // exact message wording.
    let mut sides = input.extent_one.iter().chain(input.extent_two.iter());
    let any_through_all = sides
        .clone()
        .any(|def| matches!(def.kind(), ExtentKindData::ThroughAll { .. }));
    let any_other_side = sides.any(|def| !matches!(def.kind(), ExtentKindData::ThroughAll { .. }));
    if any_through_all && !any_other_side {
        return Err(FeatureError::RequestFailed(
            "no body found to extrude through",
        ));
    }

    // The thin-extrude health (U-EX5): the side-one thickness settles against the
    // profile before the feature is created. Zero and negative thicknesses report
    // ASM_API_FAILED; a thickness that leaves no inner offset reports
    // ASM_LOP_OFF_BAD_OFFSET.
    let context = UnitContext::for_system(UnitSystem::CentimeterGram);
    if input.thin.is_thin {
        let Some(thickness_value) = &input.thin.thickness_one else {
            return Err(FeatureError::InternalValidation(
                "thin extrude without a side-one wall thickness",
            ));
        };
        let thickness = crate::compute::eval_value_input(&Some(thickness_value.clone()), &context)?;
        if let Some(health) = crate::compute::thin_thickness_health(profile, thickness) {
            return Err(FeatureError::RequestFailed(health));
        }
    }

    // §3.5: a to-entity body or a creation occurrence an active Remove has
    // removed is absent in the current timeline state (code 3).
    let to_bodies: Vec<cw_topology::BodyId> =
        [&input.start_extent, &input.extent_one, &input.extent_two]
            .into_iter()
            .flatten()
            .filter_map(|def| match def.to_entity_identity() {
                Ok(Some(GeometryIdentity::Body(body))) => Some(body),
                _ => None,
            })
            .collect();
    comp.check_body_inputs(&to_bodies)?;
    comp.check_occurrence_inputs(&input.creation_occurrence)?;

    // Check 6: the request executes. The parameter roles follow the settled shape
    // (§24.6): a thin extrude settles Side1WallThickness first (U-EX5); the generic
    // path takes the class's initial roles.
    let thin = input.thin.is_thin;
    let roles: &[&'static str] = if thin {
        &["Side1WallThickness", "AlongDistance", "TaperAngle"]
    } else {
        FeatureClass::Extrude.initial_parameter_roles()
    };
    let id = comp.add_feature_with_roles(FeatureClass::Extrude, roles);
    let param_ids: Vec<ParamId> = match comp.feature(id) {
        Some(f) => f.parameters().to_vec(),
        None => {
            return Err(FeatureError::InternalValidation(
                "the fresh extrude feature is not live",
            ));
        }
    };

    // The extents move into the component's extent arena (cloned: the input stays
    // usable for a re-add) and attach to the feature (§4.1), bound by role (finding 4:
    // the start extent and the two sides are stored explicitly).
    let start_extent = input
        .start_extent
        .as_ref()
        .map(|def| comp.add_extent(def.clone()));
    let extent_one = input
        .extent_one
        .as_ref()
        .map(|def| comp.add_extent(def.clone()));
    let extent_two = input
        .extent_two
        .as_ref()
        .map(|def| comp.add_extent(def.clone()));
    for (eid, role) in [
        (start_extent, ExtentRole::Start),
        (extent_one, ExtentRole::SideOne),
        (extent_two, ExtentRole::SideTwo),
    ]
    .into_iter()
    .filter_map(|(eid, role)| eid.map(|eid| (eid, role)))
    {
        comp.bind_extent(eid, id, role)?;
    }

    // The settled expressions overwrite the "0" placeholders (§24.6): U-EX2 keeps the
    // negative sign (−2 cm → "-2"); a zero taper is "0".
    let mut next = 0usize;
    if thin {
        if let Some(thickness) = &input.thin.thickness_one {
            write_expr(comp, param_ids[next], &value_text(thickness));
        }
        next += 1;
    }
    // AlongDistance: the side-one distance (a distance or symmetric extent carries one).
    if let Some(eid) = extent_one {
        let distance = comp.extent(eid).and_then(|def| match def.kind() {
            ExtentKindData::Distance { distance, .. }
            | ExtentKindData::Symmetric { distance, .. } => distance.as_ref(),
            _ => None,
        });
        if let Some(distance) = distance {
            write_expr(comp, param_ids[next], &value_text(distance));
        }
    }
    next += 1;
    // TaperAngle: the side-one taper — the per-side setter's taper, else the retired
    // taperAngle property. UNCERTAIN.md: the mapping beyond the fixtures.
    let taper = input.taper_one.as_ref().unwrap_or(&input.taper_angle);
    write_expr(comp, param_ids[next], &value_text(taper));

    // The extrude state is stored on parametric designs only: a direct feature has no
    // timeline object, so its setters return false without raising an error (§5.4
    // check 4). The side-two taper and thickness parameters are not allocated (no
    // settled role beyond the fixtures; UNCERTAIN.md).
    if comp.is_parametric_component() {
        let along_index = if thin { 1 } else { 0 };
        let taper_index = along_index + 1;
        let state = ExtrudeState {
            profile: input.profile,
            operation: input.operation,
            is_solid: input.is_solid,
            start_extent,
            extent_one,
            extent_two,
            direction_one: input.direction_one,
            direction_two: input.direction_two,
            taper_one: Some(param_ids[taper_index]),
            taper_two: None,
            symmetric: input.symmetric,
            is_full_length: input.is_full_length,
            symmetric_extent: if input.symmetric { extent_one } else { None },
            participant_bodies: input.participant_bodies.clone(),
            thin: ThinExtrudeState {
                is_thin: thin,
                location_one: input.thin.location_one,
                location_two: input.thin.location_two,
                thickness_one: thin.then_some(param_ids[0]),
                thickness_two: None,
            },
        };
        comp.set_extrude_state(id, state);
    }

    Ok(id)
}

/// Overwrites one parameter's expression with the settled text.
fn write_expr(comp: &mut Component, pid: ParamId, text: &str) {
    if let Some(param) = comp.param_mut(pid) {
        param.set_expression(text);
    }
}

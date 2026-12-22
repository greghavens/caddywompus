//! The creation routine of `HoleFeatures::add` (§6.1): the settled checks, the
//! parameter allocation (§24.6), the extent attachment (§4.1) and the stored
//! [`HoleState`](crate::hole::HoleState).
//!
//! The checks run in the settled order and the first failing check wins. A fresh
//! input requires a position (§6.1: code 2 without one). A through-all hole searches
//! from all its origins along its resolved direction; when no body lies along it the
//! creation fails with code 2 before the request executes.

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{ExtentKindData, ValueInput};
use crate::feature::{ExtentRole, FeatureClass, FeatureId};
use crate::hole::{HoleFeatureInput, HoleState};
use crate::parameter::ParamId;

/// `HoleFeatures::add(input)` (§6.1): creates the hole. The failed calls are
/// recorded into the last-error sink (§24) before they are returned.
pub fn add_hole(comp: &mut Component, input: &HoleFeatureInput) -> Result<FeatureId, FeatureError> {
    match create_hole(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The creation checks and the feature creation (§6.1).
fn create_hole(comp: &mut Component, input: &HoleFeatureInput) -> Result<FeatureId, FeatureError> {
    // Check 0: a fresh input requires a position (§6.1). Without one the creation
    // routine throws with code 2 (the D fixture).
    let Some(position) = input.position() else {
        return Err(FeatureError::InternalValidation(
            "hole input without a position",
        ));
    };

    // The through-all search: from every origin along the resolved direction; no
    // body along it is code 2, whatever the number of points (U-HO2).
    let through = input
        .extent()
        .is_some_and(|def| matches!(def.kind(), ExtentKindData::All { .. }));
    let face_target = input
        .extent()
        .is_some_and(|def| matches!(def.kind(), ExtentKindData::OneSideTo { .. }));
    if through {
        let dir =
            crate::hole_geometry::hole_direction(comp, position, input.is_default_direction())?;
        let origins = crate::hole_geometry::hole_origins(comp, position)?;
        if crate::hole_geometry::through_reach(comp, &origins, dir).is_none() {
            return Err(FeatureError::InternalValidation(
                "no body lies along the through-all hole",
            ));
        }
    }
    // The request executes. The parameters, in creation order (§24.6): HoleDepth
    // (only for a hole that is neither through-all nor face-targeted),
    // HoleDiameter, TipAngle, then the head (CBDepth, CBDiameter or CSDiameter,
    // CSAngle) and RefDim1/RefDim2 for a plane-and-offsets position.
    let mut roles: Vec<&'static str> = Vec::new();
    if !through && !face_target {
        roles.push("HoleDepth");
    }
    roles.extend(["HoleDiameter", "TipAngle"]);
    let head = match (input.counterbore(), input.countersink()) {
        (Some((diameter, depth)), _) => Some((["CBDepth", "CBDiameter"], [depth, diameter])),
        (None, Some((diameter, angle))) => Some((["CSDiameter", "CSAngle"], [diameter, angle])),
        _ => None,
    };
    if let Some((head_roles, _)) = &head {
        roles.extend(head_roles.iter().copied());
    }
    let ref_dims: Vec<&ValueInput> = match position {
        crate::hole::HolePositionDefinition::PlaneAndOffsets {
            offset_one,
            offset_two,
            ..
        } => std::iter::once(offset_one)
            .chain(offset_two.iter())
            .collect(),
        _ => Vec::new(),
    };
    roles.extend(["RefDim1", "RefDim2"].into_iter().take(ref_dims.len()));
    let id = comp.add_feature_with_roles(FeatureClass::Hole, &roles);
    let param_ids: Vec<ParamId> = match comp.feature(id) {
        Some(f) => f.parameters().to_vec(),
        None => {
            return Err(FeatureError::InternalValidation(
                "the fresh hole feature is not live",
            ));
        }
    };
    // The extent moves into the component's extent arena (cloned: the input stays
    // usable for a re-add) and attaches to the feature (§4.1). A hole carries a
    // single extent (the depth / through / face target), bound as the start
    // extent.
    let extent = input.extent().cloned().map(|def| comp.add_extent(def));
    if let Some(eid) = extent {
        comp.bind_extent(eid, id, ExtentRole::Start)?;
    }
    // The values: the depth, the diameter (U-HO4: the fastener key does not resize
    // the hole on the API path), the tip angle (default 118°, §6.2), the head values
    // the factory stored and the offsets.
    let mut values: Vec<Option<ValueInput>> = Vec::new();
    if !through && !face_target {
        values.push(input.depth().cloned());
    }
    values.push(input.diameter().cloned());
    values.push(Some(input.tip_angle().clone()));
    if let Some((_, head_values)) = &head {
        values.extend(head_values.iter().map(|v| Some((*v).clone())));
    }
    values.extend(ref_dims.iter().map(|v| Some((*v).clone())));
    for (pid, value) in param_ids.iter().zip(&values) {
        if let Some(value) = value {
            comp.write_value(*pid, value);
        }
    }
    let head_ids = head.as_ref().map(|_| {
        let base = param_ids.len() - ref_dims.len() - 2;
        (param_ids[base], param_ids[base + 1])
    });
    // The hole state is stored on parametric designs only: a direct feature has no
    // timeline object, so its setters return false without raising an error (§5.4
    // check 4 pattern). U-HO4: the clearance path records the fastener key and
    // the tap type only — no table lookup happens on it. The tapped path
    // additionally creates the hidden thread below, which does look the
    // designation up in the thread tables.
    if comp.is_parametric_component() {
        let state = HoleState {
            tap_type: input.tap_type(),
            clearance: input.clearance().cloned(),
            tapped: input.tapped().cloned(),
            hole_type: input.hole_type(),
            // The head parameters the factory values created.
            cb_depth: head_ids
                .filter(|_| input.counterbore().is_some())
                .map(|h| h.0),
            cb_diameter: head_ids
                .filter(|_| input.counterbore().is_some())
                .map(|h| h.1),
            cs_diameter: head_ids
                .filter(|_| input.counterbore().is_none())
                .map(|h| h.0),
            cs_angle: head_ids
                .filter(|_| input.counterbore().is_none())
                .map(|h| h.1),
            position: input.position().cloned(),
            extent,
            is_default_direction: input.is_default_direction(),
            is_modeled: input.is_modeled(),
            is_full_length: input.is_full_length(),
            thread_length: input.thread_length().cloned(),
            thread_offset: input.thread_offset().cloned(),
        };
        comp.set_hole_state(id, state);

        // §6.2: the tapped hole owns a hidden thread feature, created
        // automatically and without a timeline node (§14.3); the compute seam
        // reads the thread's minor diameter through it. An unresolvable
        // designation leaves the hole without its thread — the hole addition
        // itself still succeeds (UNCERTAIN.md CF-38).
        crate::thread_add::add_hidden_thread_for_hole(comp, id);
    }

    Ok(id)
}

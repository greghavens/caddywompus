//! The creation routine of `HoleFeatures::add` (§6.1): the settled checks, the
//! parameter allocation (§24.6), the extent attachment (§4.1) and the stored
//! [`HoleState`](crate::hole::HoleState).
//!
//! The checks run in the settled order and the first failing check wins. A fresh
//! input requires a position (§6.1: "Adding a fresh simple input with no
//! positioning call failed with code 2 in D"), and a multi-point hole driven by a
//! negative all-extent fails with code 2 (U-HO2 C).

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{ExtentDirection, ExtentKindData, ValueInput};
use crate::extrude::value_text;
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

    // U-HO2 C: a multi-point hole (several sketch points) driven by a negative
    // all-extent fails with code 2 on creation — the through-all search cannot
    // terminate for that combination. The single-point positive case is the
    // healthy AllExtentDefinition (U-HO2 D); the other combinations are not
    // fixture-covered (UNCERTAIN.md, CF-26).
    let multi_point = position.as_sketch_points().is_some_and(|pts| pts.len() > 1);
    let negative_all = input.extent().is_some_and(|def| {
        matches!(
            def.kind(),
            ExtentKindData::All {
                direction: ExtentDirection::Negative
            }
        )
    });
    if multi_point && negative_all {
        return Err(FeatureError::InternalValidation(
            "multi-point hole with a negative all-extent",
        ));
    }

    // The request executes: the hole's parameter roles follow the settled shape
    // (§24.6, U-GEN4): HoleDepth, HoleDiameter, TipAngle.
    let id = comp.add_feature_with_roles(
        FeatureClass::Hole,
        FeatureClass::Hole.initial_parameter_roles(),
    );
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

    // The settled expressions overwrite the "0" placeholders (§24.6):
    // - HoleDepth: the distance extent's distance, or the 1.0 cm placeholder for
    //   a through (all) extent (§6.2). A face-target extent carries no settled
    //   depth here (the compute seam; UNCERTAIN.md, CF-25).
    // - HoleDiameter: the input's diameter (U-HO4: the fastener key does not
    //   resize the hole on the API path).
    // - TipAngle: the input's tip angle (default 118°, §6.2).
    let depth_text = match input.extent().map(|def| def.kind()) {
        Some(ExtentKindData::Distance {
            distance: Some(d), ..
        }) => Some(value_text(d)),
        Some(ExtentKindData::All { .. }) => Some(value_text(&ValueInput::Real(1.0))),
        _ => None,
    };
    if let Some(text) = depth_text {
        write_expr(comp, param_ids[0], &text);
    }
    if let Some(diameter) = input.diameter() {
        write_expr(comp, param_ids[1], &value_text(diameter));
    }
    write_expr(comp, param_ids[2], &value_text(input.tip_angle()));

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
            // The head parameters are on-demand roles the conversion path
            // lands (§6.3, U-GEN4/B); the factories carry only the diameter
            // (CF-27), so a fresh hole has none (CF-39).
            cb_depth: None,
            cb_diameter: None,
            cs_diameter: None,
            cs_angle: None,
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

/// Overwrites one parameter's expression with the settled text.
fn write_expr(comp: &mut Component, pid: ParamId, text: &str) {
    if let Some(param) = comp.param_mut(pid) {
        param.set_expression(text);
    }
}

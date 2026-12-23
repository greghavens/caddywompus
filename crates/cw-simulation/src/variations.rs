//! Working models (ext §5, generative spec 15.1, 15.2 and 25.5).
//!
//! A simulation model is a working model: a derived, simplifiable copy of
//! the design that simulation studies run on. This module holds the
//! working-model naming and creation helper and the shared model-delete
//! gate.
//!
//! * The model-creation helper ([`create_simulation_working_model`])
//!   computes the name from the simulation model name format made unique
//!   by the working-model search ([`next_working_model_name`]) and returns
//!   the new model, not activated; two consecutive adds give two distinct
//!   non-empty names.
//! * The shared model-delete gate ([`model_delete_gate`]) refuses the
//!   deletion while the model, or one of its studies, is the document's
//!   active asset, and switches away from the active working model first;
//!   an internal error (code 2) when that switch fails.

use crate::error::{ErrorCode, SimError};

// ---------------------------------------------------------------------------
// Working-model delete gate and creation helper (generative spec 15.1,
// 15.2, 25.5)
// ---------------------------------------------------------------------------

/// One study of the model as the model-delete gate sees it (generative spec
/// 15.2 helper, 25.5).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GateStudy {
    /// The study's name — the active-asset refusal message is built from it.
    pub name: String,
    /// The study is the document's active asset.
    pub is_active_asset: bool,
}

/// The document state the model-delete gate consults (generative spec 25.5,
/// the shared model-deletion helper): the model's studies and the document's
/// active-asset and active-working-model state.
#[derive(Debug, Default)]
pub struct ModelDeleteGateState {
    /// The model's studies, in the order getSimCasesForWorkingModel returns
    /// them.
    pub studies: Vec<GateStudy>,
    /// The model itself is the document's active asset.
    pub model_is_active_asset: bool,
    /// The model is the active working model.
    pub model_is_active_working_model: bool,
    /// Whether switching the UI to the design workspace succeeds.
    pub design_workspace_switch_ok: bool,
}

/// The model-delete outcome (generative spec 25.5): the deletion runs as one
/// request — one undo step — after the gate has switched away from the active
/// working model; nothing else changes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelDeletion {
    /// Whether the gate switched the UI to the design workspace first.
    pub switched_away_from_active_wm: bool,
}

/// The shared model-delete gate (generative spec 25.5, the shared
/// model-deletion helper): it refuses the deletion — code 3, nothing
/// deleted — when the model itself is
/// the document's active asset, or when one of its studies is (the message is
/// built from the study name and advises making a study of a different model
/// active beforehand). When the model is the active working model the gate
/// first switches the UI to the design workspace; a failure there is an
/// internal error (code 2). The results-loading and job-in-progress checks
/// of 15.2 check 1 live in the generative member (EXCLUDED), not in the
/// shared helper, so the gate does not carry them.
pub fn model_delete_gate(state: &ModelDeleteGateState) -> Result<ModelDeletion, SimError> {
    if state.model_is_active_asset {
        return Err(SimError::new(
            ErrorCode::BadApiCall,
            "the model is the document's active asset",
        ));
    }
    if let Some(study) = state.studies.iter().find(|study| study.is_active_asset) {
        return Err(SimError::new(
            ErrorCode::BadApiCall,
            format!(
                "the study {} is the document's active asset; make a study of a different model active first",
                study.name
            ),
        ));
    }
    let switched = state.model_is_active_working_model;
    if switched && !state.design_workspace_switch_ok {
        return Err(SimError::new(
            ErrorCode::InternalValidation,
            "the working model could not be switched away from",
        ));
    }
    Ok(ModelDeletion {
        switched_away_from_active_wm: switched,
    })
}

/// The simulation working-model name format (generative spec 15.1): the
/// `SimulationModelName` string-table key. Port fixture: the localized format
/// string is not fixed by the spec; the port uses one `%1%` placeholder with
/// the running number, like the study formats of 22.5.
pub const SIMULATION_MODEL_NAME_FORMAT: &str = "Simulation %1%";

/// The fixed English developer undo label the create request carries
/// (generative spec 15.1). Port fixture: the spec fixes that the label is a
/// fixed English developer string for creating a model, not its wording.
pub const CREATE_WORKING_MODEL_UNDO_LABEL: &str = "Create Simulation Model";

/// Formats the working-model name for `number` (15.1): the simulation model
/// name format with the running number substituted for the placeholder.
#[must_use]
pub fn working_model_name(number: u32) -> String {
    SIMULATION_MODEL_NAME_FORMAT.replace("%1%", &number.to_string())
}

/// The working-model name search (15.1): it peeks the next value of the
/// working-model counter (the stored value plus 1, or 1 when nothing is
/// stored), formats the name, and on a collision with an existing working-
/// model name of the same sub-type commits one increment and tries the next
/// number — the 4.4 rule-5 search. Port fixture: how the counter starts,
/// when the final value is committed and what deletion does to it are not
/// traced (U-4); the port leaves the counter at the number used, like the
/// study naming helper.
pub fn next_working_model_name(
    counter: &mut Option<u32>,
    existing_names: &[String],
) -> (String, u32) {
    let mut n = counter.map_or(1, |stored| stored + 1);
    let mut candidate = working_model_name(n);
    while existing_names.contains(&candidate) {
        // Commit one increment — the stored value is `n` — and try n + 1.
        *counter = Some(n);
        n += 1;
        candidate = working_model_name(n);
    }
    // The port advances the counter to the number used (U-4 fixture).
    *counter = Some(n);
    (candidate, n)
}

/// The model-creation helper's result (15.1).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WorkingModelCreation {
    /// The new model's name — never empty.
    pub name: String,
    /// The running number the name was formatted with.
    pub number: u32,
    /// The create request's undo label: the fixed English developer string.
    pub undo_label: &'static str,
    /// Whether the new model was activated — always false (15.1).
    pub activated: bool,
}

/// The model-creation helper, simulation variant (generative spec 15.1): it
/// resolves the document's base model asset and its root component
/// (`base_resolved`; a failure is an internal error, code 2), computes the
/// name from the simulation model name format made unique by the
/// working-model search ([`next_working_model_name`]), and runs the create
/// request as one transaction with the fixed developer undo label. It
/// returns the new model — not activated; two consecutive adds give two
/// distinct non-empty names. The collision set is the existing working
/// models of the same sub-type (for a configured design, only those of the
/// same configuration row), which the caller supplies.
pub fn create_simulation_working_model(
    base_resolved: bool,
    counter: &mut Option<u32>,
    existing_names: &[String],
) -> Result<WorkingModelCreation, SimError> {
    if !base_resolved {
        return Err(SimError::new(
            ErrorCode::InternalValidation,
            "the document has no base model asset",
        ));
    }
    let (name, number) = next_working_model_name(counter, existing_names);
    Ok(WorkingModelCreation {
        name,
        number,
        undo_label: CREATE_WORKING_MODEL_UNDO_LABEL,
        activated: false,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn model_delete_gate_refuses_active_assets_in_spec_order() {
        // The model itself is the document's active asset: refused, code 3.
        let err = model_delete_gate(&ModelDeleteGateState {
            model_is_active_asset: true,
            ..Default::default()
        })
        .unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);

        // One of its studies is the document's active asset: refused, code 3,
        // the message built from the study name and advising to make a study
        // of a different model active beforehand.
        let err = model_delete_gate(&ModelDeleteGateState {
            studies: vec![
                GateStudy {
                    name: "Static Stress 1".to_string(),
                    is_active_asset: false,
                },
                GateStudy {
                    name: "Modal Frequencies 1".to_string(),
                    is_active_asset: true,
                },
            ],
            ..Default::default()
        })
        .unwrap_err();
        assert_eq!(err.code(), ErrorCode::BadApiCall);
        assert!(err.message().contains("Modal Frequencies 1"));

        // The model is the active working model: the gate switches the UI to
        // the design workspace first and the deletion then runs.
        let deletion = model_delete_gate(&ModelDeleteGateState {
            model_is_active_working_model: true,
            design_workspace_switch_ok: true,
            ..Default::default()
        })
        .unwrap();
        assert!(deletion.switched_away_from_active_wm);

        // A failure of that switch is an internal error, code 2.
        let err = model_delete_gate(&ModelDeleteGateState {
            model_is_active_working_model: true,
            design_workspace_switch_ok: false,
            ..Default::default()
        })
        .unwrap_err();
        assert_eq!(err.code(), ErrorCode::InternalValidation);

        // A clean state deletes without switching.
        let deletion = model_delete_gate(&ModelDeleteGateState::default()).unwrap();
        assert!(!deletion.switched_away_from_active_wm);
    }

    #[test]
    fn working_model_name_search_peeks_and_commits() {
        // The format substitutes the running number for the placeholder.
        assert_eq!(working_model_name(3), "Simulation 3");
        // Nothing stored peeks 1 (15.1, like the 4.4 rule-5 counter).
        let mut counter = None;
        let (name, number) = next_working_model_name(&mut counter, &[]);
        assert_eq!(name, "Simulation 1");
        assert_eq!(number, 1);
        assert_eq!(counter, Some(1));
        // A stored value peeks one more.
        let mut counter = Some(7);
        let (name, number) = next_working_model_name(&mut counter, &[]);
        assert_eq!(name, "Simulation 8");
        assert_eq!(number, 8);
        // On a collision one increment is committed and the next number
        // tried; the counter is left at the number used.
        let mut counter = Some(1);
        let existing = vec!["Simulation 2".to_string()];
        let (name, number) = next_working_model_name(&mut counter, &existing);
        assert_eq!(name, "Simulation 3");
        assert_eq!(number, 3);
        assert_eq!(counter, Some(3));
    }

    #[test]
    fn creation_helper_gives_distinct_non_empty_names() {
        // Two consecutive adds give two distinct non-empty names (15.1).
        let mut counter = None;
        let first = create_simulation_working_model(true, &mut counter, &[]).unwrap();
        assert!(!first.name.is_empty());
        assert!(!first.activated);
        assert_eq!(first.undo_label, CREATE_WORKING_MODEL_UNDO_LABEL);
        let existing = vec![first.name.clone()];
        let second = create_simulation_working_model(true, &mut counter, &existing).unwrap();
        assert!(!second.name.is_empty());
        assert_ne!(first.name, second.name);
        // The resolution failure is an internal error, code 2 (15.1).
        let err = create_simulation_working_model(false, &mut counter, &existing).unwrap_err();
        assert_eq!(err.code(), ErrorCode::InternalValidation);
    }
}

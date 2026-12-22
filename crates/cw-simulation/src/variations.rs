//! Design Variations (ext §5): the empty server add-in and the working-model
//! UI library.
//!
//! the working-model add-in is an empty server add-in: its only behaviour is to
//! register itself with the add-in manager under the name `DesignVariations`
//! and to implement the server add-in, asset-initialize and
//! out-of-context interfaces with no work; it imports nothing but the add-in
//! manager and base core. Its presence is still required — the simulation
//! side lists it as a needed add-in.
//!
//! the working-model UI implements the working-model environments and
//! commands. The conversion definition returns true from its own
//! applicability test; its execution asks for the active asset shell with
//! index −1, returns when no shell is present and otherwise tail-calls the
//! shell slot — the body establishes no surface-to-T-Spline conversion. The
//! repair post-activation dispatches Commit through the active shell session
//! with immediate execution and defer-queue postponement both disabled; the
//! request handler visits the root component, obtains occurrence paths by
//! target body, builds object paths including parent and body, issues an
//! ActivateRequest when the occurrence differs, creates the surface-form
//! un-stitch request in direct mode or the parametric form otherwise, caches
//! the request, resets its parameters and executes with update.
//!
//! "Design Variations" in this build therefore means *working models*
//! (derived, simplifiable copies of the design used by simulation);
//! generative-only environments are excluded. The environments
//! `SimplifyWMEnv` and `EditModelWMEnv` and their panels are catalogued in
//! the UI file-io document; the simulation side (copy/delete with studies)
//! is in the generative spec. Whether each string-only command id is
//! registered by this module or only referenced, the conversion shell target
//! and the repair selection and undo effects remain open spec question U-12.
//!
//! # Working-model behaviour
//!
//! The add-in and UI behaviour is ext §5; the simulation-side helpers are the
//! generative spec's (15.1 creation, 15.2/25.5 delete). The traced behaviour
//! is modelled as functions over typed inputs:
//!
//! * The empty server add-in ([`DesignVariationsAddIn::register`]) registers
//!   itself with the add-in manager ([`AddInManager`]) under [`ADDIN_NAME`]
//!   and implements the three server interfaces with no work. Port fixture:
//!   the spec fixes the registration call and its name, not the manager's
//!   bookkeeping; the port records the registered names in order and
//!   registers a repeated name again.
//! * The conversion definition ([`ConversionCommandDef`]) returns true from
//!   its own applicability test; its execution ([`conversion_execution`])
//!   asks for the active asset shell with index [`ACTIVE_SHELL_INDEX`],
//!   returns when no shell is present and otherwise tail-calls
//!   [`SHELL_TAIL_CALL_SLOT`]; the result records the requested index, the
//!   outcome and the tail-called slot. The body establishes no
//!   surface-to-T-Spline conversion.
//! * The repair post-activation dispatch ([`commit_dispatch`]) disables both
//!   Commit paths.
//! * The request handler ([`run_request_handler`]) runs its steps in the
//!   spec order and returns them as an observable trace: it visits the root
//!   component with [`ROOT_COMPONENT_MASK`], obtains occurrence paths by
//!   target body, builds object paths including parent and body, issues an
//!   [`HandlerStep::ActivateRequest`] when the occurrence differs, creates
//!   the un-stitch request in the form [`un_stitch_request`] selects for the
//!   mode, caches the request, resets its parameters and executes with
//!   update. Selection mapping and undo effects remain U-12.
//! * The simulation side carries the working-model copy/delete requests
//!   ([`WM_REQUEST_TYPES`]) together with their studies; the spec catalogues
//!   the request types and the delete failure key
//!   ([`DELETE_FAILURE_KEY`]) without tracing their execution steps.
//! * The shared model-delete gate ([`model_delete_gate`], generative spec
//!   15.2/25.5) refuses the deletion while the model, or one of its studies,
//!   is the document's active asset, and switches away from the active
//!   working model first — an internal error (code 2) when that switch
//!   fails.
//! * The model-creation helper ([`create_simulation_working_model`],
//!   generative spec 15.1) computes the name from the simulation model name
//!   format made unique by the working-model search
//!   ([`next_working_model_name`]) and returns the new model — not
//!   activated; two consecutive adds give two distinct non-empty names. The
//!   counter's start, commit point and deletion effect are not traced (U-4).

use crate::error::{ErrorCode, SimError};

/// The name the empty server add-in registers itself with the add-in manager
/// under (§5).
pub const ADDIN_NAME: &str = "DesignVariations";

/// The interfaces the empty server add-in implements with no work (§5).
pub const SERVER_ADDIN_INTERFACES: [&str; 3] = [
    "add-in interface",
    "asset-initialisation interface",
    "out-of-context interface",
];

/// The add-ins that list the empty server add-in as a needed add-in (§5):
/// its presence is still required.
pub const NEEDED_BY: [&str; 2] = ["SimDesignVariations", "SimDesignVariationsUI"];

/// One add-in manifest (§5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AddInManifest {
    /// The manifest `Identifier`.
    pub identifier: &'static str,
    /// The manifest `IsApplicationAddIn` flag.
    pub is_application_add_in: bool,
    /// The add-ins this manifest needs.
    pub needs: &'static [&'static str],
}

/// The empty server add-in manifest (§5): `Identifier="DesignVariations"`,
/// `IsApplicationAddIn=0`, needs `Fusion`.
pub const SERVER_ADDIN_MANIFEST: AddInManifest = AddInManifest {
    identifier: "DesignVariations",
    is_application_add_in: false,
    needs: &["Fusion"],
};

/// The add-ins the the working-model UI manifest needs (§5).
pub const UI_ADDIN_NEEDS: [&str; 5] = [
    "Fusion",
    "DirectModelingUI",
    "SketchUI",
    "FusionUI",
    "TSplineUI",
];

/// The classes exported by the the working-model UI library (§5).
pub const EXPORTED_CLASSES: [&str; 19] = [
    "WorkingModelEnvironmentDef",
    "SimplifyModelEnvironmentDef",
    "GenerativeEditModelEnvironmentDef",
    "CopyWorkingModelCmd",
    "CopyWorkingModelCmdDef",
    "CopyWorkingModelAndImport",
    "CopyWorkingModelAndImportCmdDef",
    "DeleteWorkingModelCmd",
    "DeleteWorkingModelCmdDef",
    "FinishSimplifyCmd",
    "FinishSimplifyCmdDef",
    "FinishSimplifyBaseCmdDef",
    "FinishEditModelCmdDef",
    "ConvertSurfaceBodyCmd",
    "ConvertSurfaceBodyCmdDef",
    "FixSurfaceBodyCmd",
    "FixSurfaceBodyCmdDef",
    "FusionDeleteCmdOverrideDef",
    "SheetMetalUtil",
];

/// The resource command ids in the command-definitions XML (§5).
pub const RESOURCE_COMMAND_IDS: [&str; 8] = [
    "EditModelWMEnv",
    "DeleteWorkingModelCommand",
    "NewSimulationDocumentCommand",
    "CopyWorkingModelCommand",
    "ActivateWorkingModelCommand",
    "FinishSimplifyCommand",
    "FinishEditModelCommand",
    "SoftDeleteAllUnselectedCommand",
];

/// The command ids the library's string data also names but the
/// command-definitions XML does not contain (§5). Whether each is registered
/// by this module or only referenced (for example hidden or overridden
/// inside the working-model environments) is U-12.
pub const STRING_ONLY_COMMAND_IDS: [&str; 8] = [
    "CopyWorkingModelAndImportCommand",
    "ActivateGenWorkingModelCommand",
    "CreateSimulationModelCommand",
    "ConvertSurfaceBody2TSCommand",
    "ExtractTSSurfaceBodyCommand",
    "TSplineBaseFeatureCreationCommand",
    "FusionDeleteOverrideCommand",
    "SelectByInvertCommand",
];

/// The ids of ordinary Fusion commands the library's string data names (§5).
pub const FUSION_COMMAND_IDS: [&str; 18] = [
    "FusionActivateCommand",
    "FusionPasteNewCommand",
    "FusionPropertiesCommand",
    "FusionSaveAsSTLCommand",
    "FusionSaveAsComponentCommand",
    "FusionSaveAsConfigurationCommand",
    "FusionSaveAsConfiguredDesignCommand",
    "FusionCDSaveAsConfigurationCommand",
    "FusionExportComponentCommand",
    "FusionModelSummaryCommand",
    "FusionSelectAllOccurrencesCommand",
    "FusionSelectSimilarOccurrencesCommand",
    "PhysicalMaterialCommand",
    "TextureMappingCommand",
    "OpacityControlCmd",
    "RigidGroupCmd",
    "CreateSelectionGroupCmd",
    "ReturnToEnvironmentCommand",
];

/// The working-model environments (§5); their panels are catalogued in the
/// UI file-io document.
pub const WORKING_MODEL_ENVIRONMENTS: [&str; 2] = ["SimplifyWMEnv", "EditModelWMEnv"];

/// The conversion definition's own applicability test (§5): it returns true.
#[must_use]
pub const fn conversion_applicability() -> bool {
    true
}

/// The active asset shell index the conversion execution asks for (§5).
pub const ACTIVE_SHELL_INDEX: i32 = -1;

/// The shell slot the conversion execution tail-calls when the shell is
/// present (§5).
pub const SHELL_TAIL_CALL_SLOT: u32 = 0x1c0;

/// The conversion execution outcome (§5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConversionOutcome {
    /// No active asset shell: the execution returns.
    Returns,
    /// The shell slot is tail-called.
    TailCallsShellSlot,
}

/// The conversion execution (§5): what the execution asked for and did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ConversionExecution {
    /// The shell index the execution asked for (−1, §5).
    pub requested_shell_index: i32,
    /// The outcome: the execution returns when no shell is present and
    /// otherwise tail-calls the shell slot.
    pub outcome: ConversionOutcome,
    /// The slot tail-called when the shell is present (`+0x1c0`, §5);
    /// `None` when the execution returns.
    pub tail_called_slot: Option<u32>,
}

/// The conversion definition (§5): its own applicability test returns true;
/// its execution asks for the active asset shell with index
/// [`ACTIVE_SHELL_INDEX`], returns when no shell is present and otherwise
/// tail-calls the shell slot. The body establishes no surface-to-T-Spline
/// conversion.
#[derive(Debug, Default)]
pub struct ConversionCommandDef;

impl ConversionCommandDef {
    /// The definition's own applicability test: it returns true (§5).
    #[must_use]
    pub const fn is_applicable(&self) -> bool {
        true
    }

    /// The execution (§5): see [`conversion_execution`].
    #[must_use]
    pub const fn execute(&self, shell_present: bool) -> ConversionExecution {
        conversion_execution(shell_present)
    }
}

/// The conversion execution (§5): it asks for the active asset shell with
/// index −1, returns if absent and otherwise tail-calls the shell slot. The
/// body establishes no surface-to-T-Spline conversion.
#[must_use]
pub const fn conversion_execution(shell_present: bool) -> ConversionExecution {
    ConversionExecution {
        requested_shell_index: ACTIVE_SHELL_INDEX,
        outcome: if shell_present {
            ConversionOutcome::TailCallsShellSlot
        } else {
            ConversionOutcome::Returns
        },
        tail_called_slot: if shell_present {
            Some(SHELL_TAIL_CALL_SLOT)
        } else {
            None
        },
    }
}

/// The repair post-activation Commit dispatch (§5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CommitDispatch {
    /// Immediate execution (disabled).
    pub immediate_execution: bool,
    /// Defer-queue postponement (disabled).
    pub defer_queue_postponement: bool,
}

/// The repair post-activation dispatches Commit through the active shell
/// session with immediate execution and defer-queue postponement both
/// disabled (§5).
#[must_use]
pub const fn commit_dispatch() -> CommitDispatch {
    CommitDispatch {
        immediate_execution: false,
        defer_queue_postponement: false,
    }
}

/// The root-component traversal mask of the request handler (§5).
pub const ROOT_COMPONENT_MASK: u32 = 0x100;

/// Whether the request handler issues an ActivateRequest (§5): when the
/// occurrence differs.
#[must_use]
pub const fn issues_activate_request(occurrence_differs: bool) -> bool {
    occurrence_differs
}

/// The un-stitch request kind (§5).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum UnStitchRequest {
    /// Direct mode: the surface form.
    Surface,
    /// Otherwise: the parametric form.
    ParametricSurface,
}

/// The un-stitch request the handler creates (§5): the surface form in
/// direct mode, the parametric form otherwise.
#[must_use]
pub const fn un_stitch_request(direct_mode: bool) -> UnStitchRequest {
    if direct_mode {
        UnStitchRequest::Surface
    } else {
        UnStitchRequest::ParametricSurface
    }
}

/// The request execution steps (§5): the handler caches the request, resets
/// its parameters and executes with update.
pub const REQUEST_EXECUTION_STEPS: [&str; 3] = ["cache", "reset_parameters", "execute_with_update"];

// ---------------------------------------------------------------------------
// Working-model behaviour (§5)
// ---------------------------------------------------------------------------

/// The add-in manager the empty server add-in registers with (§5). Port
/// fixture: the spec fixes the registration call (`addIn`) and its name, not
/// the manager's bookkeeping; the port records the registered names in
/// registration order and registers a repeated name again.
#[derive(Debug, Default)]
pub struct AddInManager {
    registered: Vec<&'static str>,
}

impl AddInManager {
    /// Records a registered add-in name (§5) and returns whether the name
    /// was not registered before.
    pub fn add_in(&mut self, name: &'static str) -> bool {
        let first = !self.registered.contains(&name);
        self.registered.push(name);
        first
    }

    /// Whether the name is registered.
    #[must_use]
    pub fn is_registered(&self, name: &str) -> bool {
        self.registered.contains(&name)
    }

    /// The registered names, in registration order.
    #[must_use]
    pub fn registered(&self) -> &[&'static str] {
        &self.registered
    }
}

/// The empty server add-in (§5): its only behaviour is to register itself
/// with the add-in manager under [`ADDIN_NAME`] and to implement the three
/// server interfaces — [`SERVER_ADDIN_INTERFACES`] — with no work. It imports
/// nothing but the add-in manager and base core.
#[derive(Debug, Default)]
pub struct DesignVariationsAddIn;

impl DesignVariationsAddIn {
    /// Registers the add-in under [`ADDIN_NAME`] (§5) and returns whether
    /// this registration was new.
    pub fn register(&self, manager: &mut AddInManager) -> bool {
        manager.add_in(ADDIN_NAME)
    }

    /// The dispatch for the implemented interfaces (§5): it accepts exactly
    /// the three listed interfaces, all with no work — an accepted call
    /// changes nothing and registers nothing — and an unlisted interface is
    /// not implemented.
    #[must_use]
    pub fn run_interface(&self, interface: &str) -> bool {
        SERVER_ADDIN_INTERFACES.contains(&interface)
    }
}

/// One step of the surface un-stitch request handler (§5), in execution
/// order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HandlerStep {
    /// Visits the root component with [`ROOT_COMPONENT_MASK`].
    VisitRootComponent(u32),
    /// Obtains occurrence paths by target body.
    OccurrencePathsByTargetBody,
    /// Builds object paths including parent and body.
    ObjectPathsIncludingParentAndBody,
    /// Issues an ActivateRequest — only when the occurrence differs (§5).
    ActivateRequest,
    /// Creates the un-stitch request in the form the mode selects (§5).
    CreateUnStitchRequest(UnStitchRequest),
    /// Caches the request.
    CacheRequest,
    /// Resets the request's parameters.
    ResetParameters,
    /// Executes with update.
    ExecuteWithUpdate,
}

/// The request handler (§5): it visits the root component, obtains
/// occurrence paths by target body, builds object paths including parent and
/// body, issues an ActivateRequest when the occurrence differs, creates the
/// un-stitch request in direct mode or the parametric form otherwise, caches
/// the request, resets its parameters and executes with update. Selection
/// mapping and undo effects remain U-12; the returned step list is the
/// handler's observable trace.
#[must_use]
pub fn run_request_handler(occurrence_differs: bool, direct_mode: bool) -> Vec<HandlerStep> {
    let mut steps = vec![
        HandlerStep::VisitRootComponent(ROOT_COMPONENT_MASK),
        HandlerStep::OccurrencePathsByTargetBody,
        HandlerStep::ObjectPathsIncludingParentAndBody,
    ];
    if issues_activate_request(occurrence_differs) {
        steps.push(HandlerStep::ActivateRequest);
    }
    steps.push(HandlerStep::CreateUnStitchRequest(un_stitch_request(
        direct_mode,
    )));
    steps.push(HandlerStep::CacheRequest);
    steps.push(HandlerStep::ResetParameters);
    steps.push(HandlerStep::ExecuteWithUpdate);
    steps
}

/// The simulation-side working-model requests that copy or delete a working
/// model together with its studies (generative spec §25.4):
/// the DesignVariations module carries them. The spec catalogues the request
/// types without tracing their execution steps.
pub const WM_REQUEST_TYPES: [&str; 3] = [
    "SimCopyWMWithSimCasesRequest",
    "SimCopyToExistingWMWithSimCasesRequest",
    "SimDeleteWMWithSimCasesRequest",
];

/// The string-table key the delete request's failure is reported with
/// (generative spec §25.4).
pub const DELETE_FAILURE_KEY: &str = "DeleteSMRequestFailed";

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
    fn empty_server_addin_registration() {
        // The only behaviour is registering with the add-in manager under
        // the name `DesignVariations`.
        assert_eq!(ADDIN_NAME, "DesignVariations");
        // It implements the three interfaces with no work and imports
        // nothing but the add-in manager and base core.
        assert_eq!(
            SERVER_ADDIN_INTERFACES,
            [
                "add-in interface",
                "asset-initialisation interface",
                "out-of-context interface"
            ]
        );
        // Its presence is still required by the simulation side.
        assert_eq!(NEEDED_BY, ["SimDesignVariations", "SimDesignVariationsUI"]);
    }

    #[test]
    fn server_addin_manifest() {
        assert_eq!(SERVER_ADDIN_MANIFEST.identifier, "DesignVariations");
        const { assert!(!SERVER_ADDIN_MANIFEST.is_application_add_in) };
        assert_eq!(SERVER_ADDIN_MANIFEST.needs, ["Fusion"]);
    }

    #[test]
    fn exported_class_inventory() {
        assert_eq!(EXPORTED_CLASSES.len(), 19);
        // The three environment definitions and the trailing utility classes.
        assert!(EXPORTED_CLASSES.contains(&"WorkingModelEnvironmentDef"));
        assert!(EXPORTED_CLASSES.contains(&"SimplifyModelEnvironmentDef"));
        assert!(EXPORTED_CLASSES.contains(&"GenerativeEditModelEnvironmentDef"));
        assert!(EXPORTED_CLASSES.contains(&"SheetMetalUtil"));
        assert!(EXPORTED_CLASSES.contains(&"FusionDeleteCmdOverrideDef"));
        // The Cmd[Def] pairs expand to both names.
        assert!(EXPORTED_CLASSES.contains(&"CopyWorkingModelCmd"));
        assert!(EXPORTED_CLASSES.contains(&"CopyWorkingModelCmdDef"));
        assert!(EXPORTED_CLASSES.contains(&"CopyWorkingModelAndImportCmdDef"));
        assert!(EXPORTED_CLASSES.contains(&"FinishSimplifyBaseCmdDef"));
        assert!(EXPORTED_CLASSES.contains(&"FinishEditModelCmdDef"));
    }

    #[test]
    fn resource_command_definitions() {
        assert_eq!(RESOURCE_COMMAND_IDS.len(), 8);
        for id in [
            "EditModelWMEnv",
            "DeleteWorkingModelCommand",
            "NewSimulationDocumentCommand",
            "CopyWorkingModelCommand",
            "ActivateWorkingModelCommand",
            "FinishSimplifyCommand",
            "FinishEditModelCommand",
            "SoftDeleteAllUnselectedCommand",
        ] {
            assert!(RESOURCE_COMMAND_IDS.contains(&id));
        }
    }

    #[test]
    fn string_only_ids_are_not_in_the_xml() {
        assert_eq!(STRING_ONLY_COMMAND_IDS.len(), 8);
        // None of the string-only ids appears in the command-definitions XML.
        assert!(
            STRING_ONLY_COMMAND_IDS
                .iter()
                .all(|id| !RESOURCE_COMMAND_IDS.contains(id))
        );
        for id in [
            "CopyWorkingModelAndImportCommand",
            "ActivateGenWorkingModelCommand",
            "CreateSimulationModelCommand",
            "ConvertSurfaceBody2TSCommand",
            "ExtractTSSurfaceBodyCommand",
            "TSplineBaseFeatureCreationCommand",
            "FusionDeleteOverrideCommand",
            "SelectByInvertCommand",
        ] {
            assert!(STRING_ONLY_COMMAND_IDS.contains(&id));
        }
    }

    #[test]
    fn fusion_command_inventory() {
        assert_eq!(FUSION_COMMAND_IDS.len(), 18);
        // The ordinary Fusion command ids are distinct from the module's own
        // resource and string-only ids.
        assert!(
            FUSION_COMMAND_IDS
                .iter()
                .all(|id| !RESOURCE_COMMAND_IDS.contains(id)
                    && !STRING_ONLY_COMMAND_IDS.contains(id))
        );
        assert!(FUSION_COMMAND_IDS.contains(&"FusionActivateCommand"));
        assert!(FUSION_COMMAND_IDS.contains(&"OpacityControlCmd"));
        assert!(FUSION_COMMAND_IDS.contains(&"ReturnToEnvironmentCommand"));
        assert!(FUSION_COMMAND_IDS.contains(&"PhysicalMaterialCommand"));
    }

    #[test]
    fn ui_manifest_needs() {
        assert_eq!(UI_ADDIN_NEEDS.len(), 5);
        for need in [
            "Fusion",
            "DirectModelingUI",
            "SketchUI",
            "FusionUI",
            "TSplineUI",
        ] {
            assert!(UI_ADDIN_NEEDS.contains(&need));
        }
    }

    #[test]
    fn conversion_applicability_and_execution() {
        // The conversion definition returns true from its own applicability
        // test.
        assert!(conversion_applicability());
        let def = ConversionCommandDef;
        assert!(def.is_applicable());
        // Execution asks for the active asset shell with index −1.
        assert_eq!(ACTIVE_SHELL_INDEX, -1);
        // It returns if the shell is absent ...
        let absent = conversion_execution(false);
        assert_eq!(absent.requested_shell_index, -1);
        assert_eq!(absent.outcome, ConversionOutcome::Returns);
        assert_eq!(absent.tail_called_slot, None);
        // ... and otherwise tail-calls the shell slot; the body establishes
        // no surface-to-T-Spline conversion.
        let present = conversion_execution(true);
        assert_eq!(present.outcome, ConversionOutcome::TailCallsShellSlot);
        assert_eq!(present.tail_called_slot, Some(SHELL_TAIL_CALL_SLOT));
        assert_eq!(SHELL_TAIL_CALL_SLOT, 0x1c0);
        // The definition's execution is the same function.
        assert_eq!(def.execute(false), absent);
        assert_eq!(def.execute(true), present);
    }

    #[test]
    fn empty_server_addin_registers_and_does_no_work() {
        let mut manager = AddInManager::default();
        let addin = DesignVariationsAddIn;
        // The registration is the only behaviour: it registers the add-in
        // under the name under ADDIN_NAME.
        assert!(addin.register(&mut manager));
        assert!(manager.is_registered(ADDIN_NAME));
        assert_eq!(manager.registered(), [ADDIN_NAME]);
        // A repeated registration records the name again (port fixture) and
        // reports it is no longer new.
        assert!(!addin.register(&mut manager));
        assert_eq!(manager.registered().len(), 2);
        // The interface dispatch accepts exactly the three implemented
        // interfaces; every accepted call does no work — the dispatch is
        // read-only, so nothing can be registered by running them.
        for interface in SERVER_ADDIN_INTERFACES {
            assert!(addin.run_interface(interface));
        }
        assert!(!addin.run_interface("ISomeOtherInterface"));
    }

    #[test]
    fn request_handler_runs_the_spec_steps_in_order() {
        // The handler's trace with the occurrence matching the target.
        assert_eq!(
            run_request_handler(false, false),
            vec![
                HandlerStep::VisitRootComponent(0x100),
                HandlerStep::OccurrencePathsByTargetBody,
                HandlerStep::ObjectPathsIncludingParentAndBody,
                HandlerStep::CreateUnStitchRequest(UnStitchRequest::ParametricSurface),
                HandlerStep::CacheRequest,
                HandlerStep::ResetParameters,
                HandlerStep::ExecuteWithUpdate,
            ]
        );
        // A differing occurrence adds the ActivateRequest between the
        // object paths and the request creation.
        let differing = run_request_handler(true, false);
        assert_eq!(differing.len(), 8);
        assert_eq!(
            differing,
            vec![
                HandlerStep::VisitRootComponent(ROOT_COMPONENT_MASK),
                HandlerStep::OccurrencePathsByTargetBody,
                HandlerStep::ObjectPathsIncludingParentAndBody,
                HandlerStep::ActivateRequest,
                HandlerStep::CreateUnStitchRequest(UnStitchRequest::ParametricSurface),
                HandlerStep::CacheRequest,
                HandlerStep::ResetParameters,
                HandlerStep::ExecuteWithUpdate,
            ]
        );
        // Direct mode creates the surface form instead.
        let direct = run_request_handler(true, true);
        assert_eq!(
            direct[4],
            HandlerStep::CreateUnStitchRequest(UnStitchRequest::Surface)
        );
        // The trailing steps are the catalogued request execution steps.
        let tail: Vec<&str> = differing[5..]
            .iter()
            .map(|step| match step {
                HandlerStep::CacheRequest => REQUEST_EXECUTION_STEPS[0],
                HandlerStep::ResetParameters => REQUEST_EXECUTION_STEPS[1],
                HandlerStep::ExecuteWithUpdate => REQUEST_EXECUTION_STEPS[2],
                _ => unreachable!(),
            })
            .collect();
        assert_eq!(tail, REQUEST_EXECUTION_STEPS);
    }

    #[test]
    fn simulation_side_requests_are_catalogued() {
        // The working-model copy/delete requests carrying studies and the
        // delete failure key (generative spec §25.4).
        assert_eq!(WM_REQUEST_TYPES.len(), 3);
        assert!(WM_REQUEST_TYPES.contains(&"SimCopyWMWithSimCasesRequest"));
        assert!(WM_REQUEST_TYPES.contains(&"SimCopyToExistingWMWithSimCasesRequest"));
        assert!(WM_REQUEST_TYPES.contains(&"SimDeleteWMWithSimCasesRequest"));
        assert_eq!(DELETE_FAILURE_KEY, "DeleteSMRequestFailed");
    }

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

    #[test]
    fn commit_dispatch_disables_both_paths() {
        // Immediate execution and defer-queue postponement both disabled.
        let dispatch = commit_dispatch();
        assert!(!dispatch.immediate_execution);
        assert!(!dispatch.defer_queue_postponement);
    }

    #[test]
    fn repair_request_selection() {
        // The handler visits the root component with this mask.
        assert_eq!(ROOT_COMPONENT_MASK, 0x100);
        // It can issue an ActivateRequest when the occurrence differs.
        assert!(issues_activate_request(true));
        assert!(!issues_activate_request(false));
        // Surface form in direct mode, parametric form otherwise.
        assert_eq!(un_stitch_request(true), UnStitchRequest::Surface);
        assert_eq!(un_stitch_request(false), UnStitchRequest::ParametricSurface);
        // Cache, reset parameters, execute with update.
        assert_eq!(REQUEST_EXECUTION_STEPS.len(), 3);
        assert_eq!(REQUEST_EXECUTION_STEPS[2], "execute_with_update");
    }

    #[test]
    fn working_model_environments() {
        assert_eq!(WORKING_MODEL_ENVIRONMENTS.len(), 2);
        assert!(WORKING_MODEL_ENVIRONMENTS.contains(&"SimplifyWMEnv"));
        assert!(WORKING_MODEL_ENVIRONMENTS.contains(&"EditModelWMEnv"));
    }
}

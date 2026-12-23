//! The custom feature family (A–L §22, PREVIEW): add-in-defined timeline
//! **groups** over a range of existing timeline items.
//!
//! This module carries the settled state-layer surface of §22: the
//! `CustomFeatureDefinition` registration (the process-wide, mutex-guarded
//! registry the original looks the id up in, `CustomFeatureDefinition.create`),
//! the `customFeatureCompute` event handle (§22.9, §23.1), the
//! collection, input, state and feature surfaces (§22.3–§22.5): the
//! `CustomFeatures` collection with its `createInput` factory and `add`, the
//! `CustomFeatureInput` spec recorder (dependencies, custom parameters,
//! start/end group spec), the `CustomFeatureState` the parametric `add` path
//! stores, and the `CustomFeature` readback (definition resolution, grouped
//! items, regrouping). The three per-feature surfaces (§22.6–§22.8) build on
//! the stored state: `CustomFeatureDependencies`/`CustomFeatureDependency`
//! (add/item/itemById/count/deleteAll, entity get/set, deleteMe),
//! `CustomFeatureParameters`/`CustomFeatureParameter` (the §22.7 added
//! members; the ModelParameter inheritance is deferred, CF-183) and
//! `CustomNamedValues` (the string map, byte-order index per U-CU1).
//!
//! §22.5's `nativeObject` is the compute layer's and
//! `createForAssemblyContext` the assembly layer's.
//!
//! Open items (pins in `tests/uncertain_pins.rs`, register in `UNCERTAIN.md`):
//! the icon-folder setter's null semantics (CF-177), the edit-command-id
//! representation (CF-178), the mixed start/end pair of
//! `setStartAndEndFeatures` (CF-179), the instance-naming counter scope
//! (CF-180), the dependency-collection duplicate-id site (CF-181), the
//! unmodelled request-failure sites of the dependency and parameter surfaces
//! (CF-182), the deferred ModelParameter inheritance (CF-183) and the three
//! U-CU2 questions of the compute event — document-open firing (CF-223),
//! edits inside the handler (CF-224) and the child-health contribution
//! (CF-225). The compute-time dispatch (§22.9: the UI-thread rule,
//! `API_ERROR_PARALLEL` on a worker thread, `API_DEFINITION_MISSING` on the
//! UI thread and the internal status value 2) is `dispatch_custom_compute`,
//! reached through the timeline evaluation (`compute_custom_timeline`, run by
//! `Component::recompute` and by every marker move and suppression change),
//! which enforces the UI-thread rule at the compute boundary: the UI thread is
//! one process-wide identity the host claims once (`claim_ui_thread`).

use std::cell::Cell;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, MutexGuard, OnceLock};
use std::thread::{self, ThreadId};

use cw_topology::{BodyId, EdgeId, FaceId, VertexId};

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{PlaneId, ValueInput};
use crate::extrude::ProfileId;
use crate::feature::{Feature, FeatureClass, FeatureHealthState, FeatureId};
use crate::parameter::ParamId;

// ---------------------------------------------------------------------------
// The process-wide definition registry (§22.2)
// ---------------------------------------------------------------------------

/// The stored record of one registered custom-feature type (§22.2): the
/// values `create` stores on success and the handlers the compute event
/// carries. Mutated through the registry lock only. The handlers print as
/// their count (a trait object is not `Debug`).
struct DefinitionRecord {
    /// The instance base name; new instances are named `defaultName` plus a
    /// running number (`Gear1`, `Gear2`, ... for `Gear`).
    default_name: String,
    /// The icon location, resolved to an absolute path that exists, holding
    /// `16x16.png` and `32x32.png`.
    icon_folder: String,
    /// The id of the add-in's command definition that runs when the user
    /// edits the feature; `None` is the unset state, read back as "".
    edit_command_id: Option<String>,
    /// The handlers added to `customFeatureCompute` (§23.1); raw, non-owning
    /// in the original, matched by identity on `remove`. The compute-time
    /// dispatch is the compute layer's scope (§22.9).
    compute_handlers: Vec<Arc<dyn CustomFeatureEventHandler>>,
}

impl std::fmt::Debug for DefinitionRecord {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("DefinitionRecord")
            .field("default_name", &self.default_name)
            .field("icon_folder", &self.icon_folder)
            .field("edit_command_id", &self.edit_command_id)
            .field("compute_handlers", &self.compute_handlers.len())
            .finish()
    }
}

/// The registry the create path looks the id up in: process-wide and
/// mutex-guarded (U-CU3, settled). An id that
/// already exists returns the existing definition unchanged; a new id
/// constructs a record only on success (a failed empty-name creation leaves
/// no reservation — retrying the same id with valid values succeeds, finding
/// D).
static DEFINITIONS: OnceLock<Mutex<HashMap<String, DefinitionRecord>>> = OnceLock::new();

fn definitions() -> &'static Mutex<HashMap<String, DefinitionRecord>> {
    DEFINITIONS.get_or_init(|| Mutex::new(HashMap::new()))
}

fn definitions_lock() -> MutexGuard<'static, HashMap<String, DefinitionRecord>> {
    definitions()
        .lock()
        .expect("the custom-feature-definition registry is not poisoned")
}

/// The folder of the running add-in: a relative icon folder is joined to it.
/// Unset, the process's current directory stands in.
static ADD_IN_FOLDER: OnceLock<Mutex<Option<PathBuf>>> = OnceLock::new();

/// The command definitions the add-ins have registered: an edit command id
/// must name one of them.
static COMMAND_DEFINITIONS: OnceLock<Mutex<HashSet<String>>> = OnceLock::new();

fn add_in_folder_lock() -> MutexGuard<'static, Option<PathBuf>> {
    ADD_IN_FOLDER
        .get_or_init(|| Mutex::new(None))
        .lock()
        .expect("the add-in folder is not poisoned")
}

fn command_definitions_lock() -> MutexGuard<'static, HashSet<String>> {
    COMMAND_DEFINITIONS
        .get_or_init(|| Mutex::new(HashSet::new()))
        .lock()
        .expect("the command-definition registry is not poisoned")
}

/// Sets the folder of the running add-in, the base a relative icon folder is
/// resolved against.
pub fn set_add_in_folder(folder: &Path) {
    *add_in_folder_lock() = Some(folder.to_path_buf());
}

/// Registers a command definition id, so an edit command id can name it.
/// Reports whether the id was new.
pub fn register_command_definition(id: &str) -> bool {
    command_definitions_lock().insert(id.to_owned())
}

/// Removes a registered command definition id. Reports whether it was
/// registered.
pub fn unregister_command_definition(id: &str) -> bool {
    command_definitions_lock().remove(id)
}

/// The icon-folder check `create` and the setter share: a null or empty value
/// is a bad argument; a relative path is joined to the add-in's folder; the
/// resolved path must exist.
fn resolve_icon_folder(value: Option<&str>) -> Result<String, FeatureError> {
    let Some(value) = value else {
        return Err(FeatureError::NullArgument("iconFolder"));
    };
    if value.is_empty() {
        return Err(FeatureError::InvalidArgument("iconFolder"));
    }
    let path = Path::new(value);
    let resolved = if path.is_absolute() {
        path.to_path_buf()
    } else {
        let base = add_in_folder_lock()
            .clone()
            .or_else(|| std::env::current_dir().ok())
            .unwrap_or_default();
        base.join(path)
    };
    if !resolved.exists() {
        return Err(FeatureError::InvalidArgument("iconFolder"));
    }
    Ok(resolved.to_string_lossy().into_owned())
}

// ---------------------------------------------------------------------------
// The compute event (§22.9, §23.1)
// ---------------------------------------------------------------------------

/// `CustomFeatureEventHandler` (§23.1): the client-implemented handler, a
/// pure virtual `notify(eventArgs)` in the original. The event stores raw,
/// non-owning references matched by identity; the compute-time dispatch
/// (§22.9: the UI-thread rule, the parallel/missing-definition errors, the
/// internal status value 2) is the compute layer's scope.
pub trait CustomFeatureEventHandler: Send + Sync {
    /// `notify(eventArgs)` (§23.1): the handler's response to a compute that
    /// reached a custom feature whose dependencies have changed. Leave the
    /// status untouched on success; otherwise add errors or warnings, which
    /// appear in the Alerts dialog.
    fn notify(&self, args: &CustomFeatureEventArgs);
}

/// The internal compute-status values (§22.9/§24.5): the internal severity
/// starts at 0, becomes 3 on error, otherwise 2 on warning. The public health
/// enum is a different numbering — its 2 is Error, while the internal 2 is
/// the warning level (§22.9: "Do not equate that internal value to a public
/// health enum").
pub const COMPUTE_STATUS_OK: u8 = 0;
pub const COMPUTE_STATUS_WARNING: u8 = 2;
pub const COMPUTE_STATUS_ERROR: u8 = 3;

/// The §24.5 severity conversion: the collected internal compute status
/// becomes the feature's public health — 0 → Healthy, 2 → Warning, 3 →
/// Error. The internal value 2 never equals the public 2 (the internal
/// warning maps to the public Warning = 1).
#[must_use]
pub const fn compute_status_to_health(status: u8) -> FeatureHealthState {
    match status {
        COMPUTE_STATUS_ERROR => FeatureHealthState::ErrorFeatureHealthState,
        COMPUTE_STATUS_WARNING => FeatureHealthState::WarningFeatureHealthState,
        _ => FeatureHealthState::HealthyFeatureHealthState,
    }
}

/// `CustomFeatureEventArgs` (§23.1): `customFeature` and `computeStatus`.
/// The status is passed by reference (§22.9): the builder
/// wraps the supplied status by reference, so the handlers feed the same
/// status — "Leave the status untouched on success. Otherwise add errors or
/// warnings; they appear in the Alerts dialog" (§23.1) — and the collected
/// status converts to the feature's health through §24.5.
#[derive(Clone, Debug)]
pub struct CustomFeatureEventArgs {
    feature: FeatureId,
    /// The compute status the handlers read and escalate (§24.5: the
    /// internal severity starts at 0, becomes 3 on error, otherwise 2 on
    /// warning). Shared by every handler of one dispatch.
    status: Cell<u8>,
}

impl CustomFeatureEventArgs {
    /// `customFeature() -> CustomFeature` (§23.1): the grouped feature's id.
    #[must_use]
    pub const fn custom_feature_id(&self) -> FeatureId {
        self.feature
    }

    /// `computeStatus` (§22.9/§23.1): the internal compute status — 0 = OK,
    /// 2 = warning, 3 = error (§24.5). NOT the public health enum.
    #[must_use]
    pub const fn compute_status(&self) -> u8 {
        self.status.get()
    }

    /// Adds a warning to the status (§23.1): the internal severity becomes 2
    /// unless an error already raised it (§24.5: an error wins).
    pub fn add_warning(&self) {
        self.status
            .set(self.status.get().max(COMPUTE_STATUS_WARNING));
    }

    /// Adds an error to the status (§23.1): the internal severity becomes 3
    /// (§24.5: an error wins over a warning).
    pub fn add_error(&self) {
        self.status.set(COMPUTE_STATUS_ERROR);
    }
}

/// `CustomFeatureEvent` (§23.1, derives `core::Event`): the event the
/// definition exposes through `customFeatureCompute`. `add`/`remove` carry a
/// raw, non-owning handler pointer; duplicate add and unmatched removal both
/// returned true in the original (U-CU4, settled), so both members always
/// succeed — `remove` matches handlers by identity (`Arc::ptr_eq`) and drops
/// every match.
#[derive(Clone, Debug)]
pub struct CustomFeatureEvent {
    definition_id: String,
}

impl CustomFeatureEvent {
    /// `add(handler) -> bool` (§23.1): registers the handler. Duplicate adds
    /// both succeed (U-CU4) and both entries fire in add order.
    pub fn add(&self, handler: Arc<dyn CustomFeatureEventHandler>) -> bool {
        if let Some(record) = definitions_lock().get_mut(&self.definition_id) {
            record.compute_handlers.push(handler);
        }
        true
    }

    /// `remove(handler) -> bool` (§23.1): drops the identity match. An
    /// unmatched removal also returned true (U-CU4).
    pub fn remove(&self, handler: &Arc<dyn CustomFeatureEventHandler>) -> bool {
        if let Some(record) = definitions_lock().get_mut(&self.definition_id) {
            record.compute_handlers.retain(|h| !Arc::ptr_eq(h, handler));
        }
        true
    }
}

// ---------------------------------------------------------------------------
// The UI-thread identity (§22.9)
// ---------------------------------------------------------------------------

/// §22.9 UI-thread identity: the one thread of the process the host's
/// timeline compute runs on. It is set once ([`claim_ui_thread`]) and never
/// changes afterwards, so a worker thread cannot make itself the UI thread
/// once the host has claimed it.
static UI_THREAD: OnceLock<ThreadId> = OnceLock::new();

/// §22.9: claims the calling thread as the process's UI thread — the host's
/// timeline-compute boundary — the first time it is called. The identity is
/// set once: later calls change nothing and report whether the caller is the
/// thread that holds it. The custom compute event fires only on the UI
/// thread; a compute from any other thread is a parallel (worker) compute and
/// reports `API_ERROR_PARALLEL`.
///
/// Returns `true` when the calling thread is the UI thread after the call.
pub fn claim_ui_thread() -> bool {
    let current = thread::current().id();
    *UI_THREAD.get_or_init(|| current) == current
}

/// §22.9: whether the calling thread is the process's UI thread
/// ([`claim_ui_thread`]). `false` marks a parallel (worker) compute context,
/// and every thread is one until the host claims the UI thread.
#[must_use]
pub fn is_ui_thread() -> bool {
    UI_THREAD
        .get()
        .is_some_and(|ui| *ui == thread::current().id())
}

// ---------------------------------------------------------------------------
// The compute-time dispatch (§22.9)
// ---------------------------------------------------------------------------

/// §22.9 compute-time dispatch — the timeline-compute path that invokes the
/// custom feature on the UI thread (on a worker thread the parallel compute
/// reports API_ERROR_PARALLEL; this hook models the UI-thread path):
///
/// 1. resolve the definition by the feature's stored id;
/// 2. stop when the computable action is already unhealthy (it
///    falls back to ordinary feature status handling): no handler runs and
///    the reported status stays the feature's current one;
/// 3. otherwise repeat the definition check — an absent interface or a
///    failed check dispatches internal status value 2, the warning level and
///    NOT the public health enum (§22.9: "Do not equate that internal value
///    to a public health enum"; the UI-thread identity of the failed check
///    is API_DEFINITION_MISSING);
/// 4. a registered definition passes the feature and the status by reference
///    to every handler in add order (§23.1); the handlers feed the same
///    status, which converts to the feature's compute health through the
///    §24.5 severity conversion.
///
/// Returns the collected internal status (0 = OK, 2 = warning, 3 = error).
/// The suppression and rollback layers are untouched: they decide the
/// derived [`Feature::health_state`], not this compute status (§24.5).
///
/// # Errors
/// The `API_ERROR_PARALLEL` request failure when the calling thread is not
/// the UI thread (§22.9: the worker reports the parallel-compute error
/// instead of running the handler), then code 2 when the id resolves to no
/// custom feature in this component (the compute-layer convention: compute
/// of a feature without its state, as `Component::compute_extrude`/
/// `compute_hole`).
pub fn dispatch_custom_compute(comp: &mut Component, id: FeatureId) -> Result<u8, FeatureError> {
    // §22.9 UI-thread rule: the event fires on the UI thread only — a
    // compute from any other thread is a parallel (worker) compute and
    // reports API_ERROR_PARALLEL without running a handler.
    if !is_ui_thread() {
        return Err(FeatureError::RequestFailed("API_ERROR_PARALLEL"));
    }

    let definition_id = comp
        .custom_state(id)
        .map(|state| state.definition_id.clone())
        .ok_or(FeatureError::InternalValidation(
            "dispatch of a feature without custom state",
        ))?;

    // Stop when the computable action is already unhealthy (§22.9): the
    // reported status stays the feature's current one and no handler runs.
    let current_health = comp
        .feature(id)
        .map(|f| f.compute_health)
        .unwrap_or(FeatureHealthState::HealthyFeatureHealthState);
    let current_status = match current_health {
        FeatureHealthState::WarningFeatureHealthState => COMPUTE_STATUS_WARNING,
        FeatureHealthState::ErrorFeatureHealthState => COMPUTE_STATUS_ERROR,
        _ => COMPUTE_STATUS_OK,
    };
    if current_health.carries_message() {
        return Ok(current_status);
    }

    // The definition check (§22.9): resolve the definition by the stored id.
    // An absent interface or a failed check dispatches internal status value
    // 2 — the warning level, not the public health enum. The handlers are
    // cloned out so the registry lock is never held across a `notify`.
    let handlers = definitions_lock()
        .get(&definition_id)
        .map(|record| record.compute_handlers.clone());
    let registered = handlers.is_some();

    // A registered definition passes the feature and the status by reference
    // to every handler in add order (§22.9/§23.1): the handlers feed the
    // same status; severity only escalates (§24.5).
    let args = CustomFeatureEventArgs {
        feature: id,
        status: Cell::new(if registered {
            COMPUTE_STATUS_OK
        } else {
            COMPUTE_STATUS_WARNING
        }),
    };
    if let Some(handlers) = handlers {
        for handler in &handlers {
            handler.notify(&args);
        }
    }
    let status = args.compute_status();

    // The §24.5 severity conversion feeds the feature's compute health. The
    // message text stays the capture item it is (CF-1): §24.5 carries a
    // localized message only when the compute fails or warns.
    if let Some(f) = comp.feature_mut(id) {
        f.compute_health = compute_status_to_health(status);
    }
    Ok(status)
}

/// §22.9 timeline evaluation — the timeline-compute pass that dispatches the
/// custom compute event for every custom feature whose recompute flag is set:
/// the dependency and group edits invalidate the timeline representations
/// (§22.5/§22.6, `mark_recompute`) and the timeline evaluation recomputes
/// them, in timeline order ([`Component::timeline_ordered_feature_ids`]).
/// Each dispatched feature runs the §22.9 dispatch (definition check,
/// handlers in add order, §24.5 health conversion) and its flag clears with
/// the compute.
///
/// Only the features the timeline computes are dispatched: a suppressed
/// feature is excluded from compute (§3.1) and a feature at or after the
/// timeline marker is rolled back (§1.6), so neither runs its add-in
/// callbacks and both keep their recompute flag for the evaluation that
/// computes them (after an unsuppress or a roll forward).
///
/// The UI-thread rule is enforced at this boundary: a thread that is not the
/// UI thread ([`claim_ui_thread`]) is a parallel (worker) compute — the pass
/// reports `API_ERROR_PARALLEL` (§22.9) without dispatching a handler or
/// consuming a flag. The component's own timeline evaluation
/// ([`Component::recompute`], and every marker move or suppression change)
/// runs this pass.
///
/// Returns the dispatched feature ids in timeline order. A feature without
/// custom state carries no compute event: the pass leaves it (and its
/// recompute flag) untouched.
///
/// # Errors
/// The `API_ERROR_PARALLEL` request failure when the calling thread is not
/// the UI thread.
pub fn compute_custom_timeline(comp: &mut Component) -> Result<Vec<FeatureId>, FeatureError> {
    if !is_ui_thread() {
        return Err(FeatureError::RequestFailed("API_ERROR_PARALLEL"));
    }
    Ok(run_custom_timeline(comp))
}

/// The body of [`compute_custom_timeline`] once the caller has established it
/// runs on the UI thread: dispatches every pending custom feature the
/// timeline computes (not suppressed, before the marker) in timeline order
/// and clears its flag. Returns the dispatched ids.
pub(crate) fn run_custom_timeline(comp: &mut Component) -> Vec<FeatureId> {
    let mut dispatched = Vec::new();
    for id in comp.timeline_ordered_feature_ids() {
        let computes = comp.custom_state(id).is_some()
            && comp
                .feature(id)
                .is_some_and(|f| f.recompute_pending() && !f.is_suppressed() && !f.rolled_back);
        if !computes {
            continue;
        }
        // The dispatch cannot fail here: the custom state exists and the
        // caller runs on the UI thread. A failure would leave the flag set.
        if dispatch_custom_compute(comp, id).is_err() {
            continue;
        }
        if let Some(f) = comp.feature_mut(id) {
            f.recompute_pending = false;
        }
        dispatched.push(id);
    }
    dispatched
}

// ---------------------------------------------------------------------------
// The definition handle (§22.2)
// ---------------------------------------------------------------------------

/// `CustomFeatureDefinition` (§22.2): the registered custom-feature type. A
/// handle over the process-wide registry — the values live in the record, so
/// every getter reads the registry and every setter writes through the lock;
/// two handles to the same id share the record.
///
/// `create` is the registration entry point (call it on add-in load so that
/// existing features of that type behave correctly). The id must be globally
/// unique and stable; the header recommends a vendor-qualified dotted form
/// (for example `acme.Gear`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CustomFeatureDefinition {
    id: String,
}

impl CustomFeatureDefinition {
    /// §22.2 `create(id, defaultName, iconFolder)`: registers the type. A
    /// null id fails with code 3; an existing id returns the existing
    /// definition unchanged (the two strings are not applied and no error is
    /// recorded); a new id stores both values, and a null or empty default
    /// name or icon folder fails with code 3 (an empty folder string also
    /// failed, finding B). A failed registration leaves no reservation: the
    /// same id can be retried with valid values (finding D).
    ///
    /// # Errors
    /// Code 3 for a null id, then for the null/empty name or folder of a new
    /// registration.
    pub fn create(
        id: &str,
        default_name: &str,
        icon_folder: &str,
    ) -> Result<CustomFeatureDefinition, FeatureError> {
        Self::create_raw(Some(id), Some(default_name), Some(icon_folder))
    }

    /// §22.2 `create` from the raw API: the by-name argument path used by
    /// non-C++ callers (`factoryMethod`) first checks that each of the three
    /// arguments is a string (code 3 otherwise), then applies the settled
    /// registration behaviour of [`CustomFeatureDefinition::create`].
    ///
    /// # Errors
    /// Code 3 for a null id, then for the null/empty name or folder of a new
    /// registration.
    pub fn create_raw(
        id: Option<&str>,
        default_name: Option<&str>,
        icon_folder: Option<&str>,
    ) -> Result<CustomFeatureDefinition, FeatureError> {
        // The factoryMethod string check: a null id fails first (§24.7).
        let Some(id) = id else {
            return Err(FeatureError::NullArgument("id"));
        };

        let mut registry = definitions_lock();

        // An existing id returns the definition unchanged (§22.2, U-CU3):
        // the default name and icon folder of the second call are not
        // applied, and no error is recorded.
        if registry.contains_key(id) {
            return Ok(Self { id: id.to_owned() });
        }

        // A new id constructs the record only on success (finding D: a
        // failed empty-name creation leaves no reservation).
        let Some(default_name) = default_name else {
            return Err(FeatureError::NullArgument("defaultName"));
        };
        if default_name.is_empty() {
            return Err(FeatureError::InvalidArgument("defaultName"));
        }
        let icon_folder = resolve_icon_folder(icon_folder)?;

        registry.insert(
            id.to_owned(),
            DefinitionRecord {
                default_name: default_name.to_owned(),
                icon_folder,
                edit_command_id: None,
                compute_handlers: Vec::new(),
            },
        );

        Ok(Self { id: id.to_owned() })
    }

    /// `id() -> string` (§22.2): the globally unique, stable type id.
    #[must_use]
    pub fn id(&self) -> &str {
        &self.id
    }

    /// `defaultName() -> string` (§22.2): the instance base name; new
    /// instances are named `defaultName` plus a running number.
    #[must_use]
    pub fn default_name(&self) -> String {
        definitions_lock()
            .get(&self.id)
            .map(|record| record.default_name.clone())
            .unwrap_or_default()
    }

    /// `iconFolder() -> string` (§22.2): the resolved icon location.
    #[must_use]
    pub fn icon_folder(&self) -> String {
        definitions_lock()
            .get(&self.id)
            .map(|record| record.icon_folder.clone())
            .unwrap_or_default()
    }

    /// `editCommandId() -> string` (§22.2): the id of the add-in's command
    /// definition that runs when the user edits the feature; "" when unset.
    #[must_use]
    pub fn edit_command_id(&self) -> String {
        definitions_lock()
            .get(&self.id)
            .and_then(|record| record.edit_command_id.clone())
            .unwrap_or_default()
    }

    /// `defaultName(value) -> bool` (§22.2): renames the type. A null value
    /// fails with code 3 (§24.7: the `defaultName` setter null is the only
    /// listed site — an empty value is not listed and stores as given).
    ///
    /// # Errors
    /// Code 3 for a null value.
    pub fn set_default_name(&self, value: Option<&str>) -> Result<(), FeatureError> {
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("defaultName"));
        };
        if let Some(record) = definitions_lock().get_mut(&self.id) {
            record.default_name = value.to_owned();
        }
        Ok(())
    }

    /// `iconFolder(value) -> bool` (§22.2): replaces the icon location after
    /// the same check `create` runs. A failure keeps the old value.
    ///
    /// # Errors
    /// Code 3 for a null or empty value, or a path that does not exist.
    pub fn set_icon_folder(&self, value: Option<&str>) -> Result<bool, FeatureError> {
        let resolved = resolve_icon_folder(value)?;
        if let Some(record) = definitions_lock().get_mut(&self.id) {
            record.icon_folder = resolved;
        }
        Ok(true)
    }

    /// `editCommandId(value) -> bool` (§22.2): sets the add-in command id. A
    /// null value clears it; any other value, the empty string included, must
    /// name a registered command definition. A failure keeps the old value.
    ///
    /// # Errors
    /// Code 3 for a value that names no registered command definition.
    pub fn set_edit_command_id(&self, value: Option<&str>) -> Result<bool, FeatureError> {
        if let Some(value) = value
            && !command_definitions_lock().contains(value)
        {
            return Err(FeatureError::InvalidArgument("editCommandId"));
        }
        if let Some(record) = definitions_lock().get_mut(&self.id) {
            record.edit_command_id = value.map(str::to_owned);
        }
        Ok(true)
    }

    /// `customFeatureCompute -> CustomFeatureEvent` (§22.2): fires when the
    /// timeline compute reaches a custom feature whose dependencies have
    /// changed (§22.9 dispatch, §23.1 event semantics).
    #[must_use]
    pub fn custom_feature_compute(&self) -> CustomFeatureEvent {
        CustomFeatureEvent {
            definition_id: self.id.clone(),
        }
    }
}

// ---------------------------------------------------------------------------
// The dependency entity kinds (§22.4)
// ---------------------------------------------------------------------------

/// The entity a custom-feature dependency points at (§22.4 `addDependency`):
/// the accepted kinds are B-Rep topology (BRepBody, BRepFace, BRepEdge,
/// BRepVertex), sketch objects and every sketch entity type, Profile, all
/// construction geometry types, and parameters of any kind. The kinds
/// without a crate id type carry a raw `u64` handle (the `DeriveEntity`
/// opaque-payload precedent, CF-165); `Other` stands for the open set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CustomDependencyEntity {
    /// A BRep body.
    BRepBody(BodyId),
    /// A BRep face.
    BRepFace(FaceId),
    /// A BRep edge.
    BRepEdge(EdgeId),
    /// A BRep vertex.
    BRepVertex(VertexId),
    /// A sketch object or a sketch entity type (no crate id type; raw
    /// handle, CF-165).
    Sketch(u64),
    /// A profile.
    Profile(ProfileId),
    /// A construction geometry type: the construction plane stands for the
    /// set (no other construction id type exists in the model; the rest are
    /// raw handles, CF-165).
    ConstructionPlane(PlaneId),
    /// A parameter of any kind.
    Parameter(ParamId),
    /// Any other accepted kind; the raw handle is unsettled (CF-165).
    Other(u64),
}

// ---------------------------------------------------------------------------
// The custom-parameter spec (§22.4)
// ---------------------------------------------------------------------------

/// One custom-parameter spec recorded on the input (§22.4
/// `addCustomParameter`): the id (unique within the feature — labels may
/// repeat and the auto-generated names can be renamed by the user), the
/// dialog label, the value, the unit type and the visibility flag.
///
/// The owned ModelParameter the original creates for the spec — and the
/// visibility semantics of `isVisible=false` (hidden from the parameters
/// dialog and from `ModelParameters`, reachable only through the custom
/// feature) — are not modelled here (CF-183): the registry's allocation needs
/// a static role (§24.6 lists no Custom row) and a role-fixed unit string
/// cannot carry the parameter's own unit. The state layer stores the spec,
/// the [`CustomFeatureParameter`] view carries the §22.7 added members, and
/// the feature automatically depends on its own custom parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct CustomParameterSpec {
    /// The parameter id: unique within the feature (§22.4).
    pub id: String,
    /// The text shown in the parameters dialog; need not be unique (§22.4).
    pub label: String,
    /// The value: a real interpreted in the internal unit of `units`' type
    /// (5 with any length unit means 5 cm; with an angle unit, 5 rad), or a
    /// string used verbatim as the expression (its unit type must match
    /// `units`; a bare number takes `units`) (§22.4).
    pub value: ValueInput,
    /// The unit type; `""` makes the parameter unitless (§22.4).
    pub units: String,
    /// The visibility flag; `false` hides the parameter from the parameters
    /// dialog and from `ModelParameters` (§22.4). Default true.
    pub is_visible: bool,
}

// ---------------------------------------------------------------------------
// The stored state (§22)
// ---------------------------------------------------------------------------

/// The stored custom feature state (A-L §22): the definition the feature was
/// created from, the dependency and custom-parameter specs the input
/// recorded, the named-values storage and the grouped items. Stored on
/// parametric designs only (§6.3 state pattern); a direct design carries no
/// state, so a custom feature created there has no group and no storage.
#[derive(Clone, Debug)]
pub struct CustomFeatureState {
    /// The id of the definition the feature was created from (§22.2). The
    /// `definition` getter resolves it against the registry: `None` when the
    /// owning add-in is not loaded (§22.5).
    definition_id: String,
    /// The dependency specs (§22.4 `addDependency`, §22.6): `(id, entity)`
    /// pairs in add order, the id unique among the feature's dependencies.
    /// A change triggers a recompute and affects the timeline node's behavior
    /// (§22.6).
    dependencies: Vec<(String, CustomDependencyEntity)>,
    /// The custom-parameter specs recorded on the input (§22.4
    /// `addCustomParameter`), in add order. The `CustomFeatureParameters`
    /// surface reads them; the owned ModelParameter allocation is deferred
    /// (CF-183).
    custom_parameters: Vec<CustomParameterSpec>,
    /// The grouped items (§22.4/§22.5), resolved at set time: the live
    /// features from start through end inclusive in timeline order. Empty
    /// when the group is empty — null/null moves every item out of the group
    /// (§22.5).
    group_items: Vec<FeatureId>,
    /// The named-values storage (§22.8): a string map stored with the
    /// feature; the original never interprets the values. Ordered by
    /// ascending byte order of the id (U-CU1 resolved: the modeling layer
    /// keeps a `std::map<std::string, std::string>`; `BTreeMap` orders ids
    /// identically, UTF-8 byte strings).
    named_values: BTreeMap<String, String>,
    /// Always empty (§24.6: no role parameters for the family).
    param_ids: Vec<ParamId>,
}

impl CustomFeatureState {
    /// The state the `add` path constructs from the input: the definition id
    /// and the recorded specs. The group starts empty; the input's start/end
    /// resolve through [`resolve_group`] before the state is stored.
    fn new(input: &CustomFeatureInput) -> Self {
        Self {
            definition_id: input.definition.id().to_owned(),
            dependencies: input.dependencies.clone(),
            custom_parameters: input.custom_parameters.clone(),
            group_items: Vec::new(),
            named_values: BTreeMap::new(),
            param_ids: Vec::new(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation; always
    /// empty for this family — §24.6).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<ParamId>) {
        self.param_ids = param_ids;
    }

    /// Replaces the grouped items (the add path and the `setStartAndEndFeatures`
    /// resolution write the group; crate-internal).
    pub(crate) fn set_group(&mut self, items: Vec<FeatureId>) {
        self.group_items = items;
    }

    /// The definition id the feature was created from (§22.2).
    #[must_use]
    pub fn definition_id(&self) -> &str {
        &self.definition_id
    }

    /// The dependency specs recorded on the input (§22.4): `(id, entity)`
    /// pairs in add order.
    #[must_use]
    pub fn dependencies(&self) -> &[(String, CustomDependencyEntity)] {
        &self.dependencies
    }

    /// The custom-parameter specs recorded on the input (§22.4), in add order.
    #[must_use]
    pub fn custom_parameters(&self) -> &[CustomParameterSpec] {
        &self.custom_parameters
    }

    /// The grouped items (§22.5): the resolved range, in timeline order.
    #[must_use]
    pub fn group_items(&self) -> &[FeatureId] {
        &self.group_items
    }

    /// The named-values storage (§22.8): ordered by ascending byte order of
    /// the id (U-CU1).
    #[must_use]
    pub fn named_values(&self) -> &BTreeMap<String, String> {
        &self.named_values
    }

    /// The role parameters; always empty (§24.6).
    #[must_use]
    pub fn param_ids(&self) -> &[ParamId] {
        &self.param_ids
    }
}

// ---------------------------------------------------------------------------
// The input object (§22.4)
// ---------------------------------------------------------------------------

/// The `CustomFeatureInput` (§22.4): constructed by
/// [`CustomFeatures::create_input`] — the factory is the only public
/// construction path (§22.3 settles it: `createInput(definition)`). The input
/// records the definition, the dependency and custom-parameter specs, and the
/// start/end group spec; `add` applies them to the new feature.
///
/// §22.4 also lists a `features -> Base[]` getter ("the grouped items, start
/// through end"). The model does not carry it on the input: resolving the
/// range needs the component's timeline, which the input does not hold; the
/// feature view ([`CustomFeature::features`]) carries the readback. (§22.3
/// already notes a copy-paste slip in this section's doc comments.)
#[derive(Clone, Debug)]
pub struct CustomFeatureInput {
    definition: CustomFeatureDefinition,
    dependencies: Vec<(String, CustomDependencyEntity)>,
    custom_parameters: Vec<CustomParameterSpec>,
    start_feature: Option<FeatureId>,
    end_feature: Option<FeatureId>,
}

impl CustomFeatureInput {
    /// The constructor shape (§22.4): the factory stores the definition; the
    /// spec lists start empty and the group unset. Crate-internal: §22.3
    /// settles `createInput` as the factory.
    fn new(definition: CustomFeatureDefinition) -> Self {
        Self {
            definition,
            dependencies: Vec::new(),
            custom_parameters: Vec::new(),
            start_feature: None,
            end_feature: None,
        }
    }

    /// `addDependency(id, entity) -> bool` (§22.4): records a dependency.
    /// The id must be unique among the feature's dependencies — a duplicate
    /// id reports false (the bool return is the documented signal; §24.7
    /// lists no code-3 site for the input's `addDependency`). A null id or
    /// entity fails with code 3 (§24.7 Dependencies row: "null id or
    /// entity").
    ///
    /// # Errors
    /// Code 3 for a null id, then for a null entity.
    pub fn add_dependency(
        &mut self,
        id: Option<&str>,
        entity: Option<CustomDependencyEntity>,
    ) -> Result<bool, FeatureError> {
        let Some(id) = id else {
            return Err(FeatureError::NullArgument("id"));
        };
        let Some(entity) = entity else {
            return Err(FeatureError::NullArgument("entity"));
        };
        if self.dependencies.iter().any(|(existing, _)| existing == id) {
            return Ok(false);
        }
        self.dependencies.push((id.to_owned(), entity));
        Ok(true)
    }

    /// `addCustomParameter(id, label, value, units, isVisible) -> bool`
    /// (§22.4): records a custom-parameter spec. The id must be unique within
    /// the feature (the label need not be) — a duplicate id reports false.
    /// The value/units/visibility semantics are documented on
    /// [`CustomParameterSpec`]; the owned ModelParameter allocation is the
    /// parameters surface's scope. A null argument fails with code 3.
    ///
    /// # Errors
    /// Code 3 for a null id, then label, then value, then units.
    pub fn add_custom_parameter(
        &mut self,
        id: Option<&str>,
        label: Option<&str>,
        value: Option<ValueInput>,
        units: Option<&str>,
        is_visible: bool,
    ) -> Result<bool, FeatureError> {
        let Some(id) = id else {
            return Err(FeatureError::NullArgument("id"));
        };
        let Some(label) = label else {
            return Err(FeatureError::NullArgument("label"));
        };
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("value"));
        };
        let Some(units) = units else {
            return Err(FeatureError::NullArgument("units"));
        };
        if self.custom_parameters.iter().any(|spec| spec.id == id) {
            return Ok(false);
        }
        self.custom_parameters.push(CustomParameterSpec {
            id: id.to_owned(),
            label: label.to_owned(),
            value,
            units: units.to_owned(),
            is_visible,
        });
        Ok(true)
    }

    /// `setStartAndEndFeatures(startFeature, endFeature) -> bool` (§22.4):
    /// records the group spec. The range resolves through the component at
    /// `add` time (and through
    /// [`CustomFeature::set_start_and_end_features`] afterwards); the input
    /// stores the pair only. Both null gives an empty custom feature (§22.4:
    /// it still exists and its items show individually). The start must not
    /// come after the end (§24.7) — the check needs the component's timeline
    /// and runs at resolution time. A start-only or end-only pair is
    /// unsettled (CF-179): the model rejects it with code 3.
    ///
    /// # Errors
    /// Code 3 for a start-only or end-only pair (CF-179).
    pub fn set_start_and_end_features(
        &mut self,
        start: Option<FeatureId>,
        end: Option<FeatureId>,
    ) -> Result<bool, FeatureError> {
        match (start, end) {
            (None, None) | (Some(_), Some(_)) => {
                self.start_feature = start;
                self.end_feature = end;
                Ok(true)
            }
            // Mixed nulls: unsettled (CF-179); the model rejects the pair.
            _ => Err(FeatureError::InvalidArgument("startFeature")),
        }
    }

    /// The definition the input was created with (§22.3). Crate-internal:
    /// §22.4 lists no definition getter on the input; the add path reads it.
    pub(crate) const fn definition(&self) -> &CustomFeatureDefinition {
        &self.definition
    }

    /// The recorded group spec: the start and end features, both null for
    /// the empty group. Crate-internal: the add path resolves it.
    pub(crate) const fn group_spec(&self) -> (Option<FeatureId>, Option<FeatureId>) {
        (self.start_feature, self.end_feature)
    }
}

// ---------------------------------------------------------------------------
// The group resolution (§22.4, §22.5)
// ---------------------------------------------------------------------------

/// Resolves the grouped items: the live features from start through end
/// inclusive, in timeline order (§22.4: "groups start through end inclusive,
/// in timeline order"; the group is a timeline construct, §22.1 — the
/// foundation models no sketch or construction-geometry timeline items yet,
/// so the range covers features only).
///
/// The order basis: the timeline slots when the component is parametric and
/// both endpoints carry a slot, creation order otherwise (a direct design
/// has no timeline; a slotless feature — §14.3 — is compared by creation
/// order). A start after the end fails with code 3 (§24.7: "start not before
/// the end"); a dead or foreign endpoint fails the same way (the range
/// cannot be resolved). `exclude` drops one feature from the range — the
/// setter passes the custom feature itself: its own timeline node represents
/// the group, so the group cannot contain itself.
fn resolve_group(
    comp: &Component,
    exclude: Option<FeatureId>,
    start: FeatureId,
    end: FeatureId,
) -> Result<Vec<FeatureId>, FeatureError> {
    let Some(start_feat) = comp.feature(start) else {
        return Err(FeatureError::InvalidArgument("startFeature"));
    };
    let Some(end_feat) = comp.feature(end) else {
        return Err(FeatureError::InvalidArgument("endFeature"));
    };
    let items = match (start_feat.timeline_object(), end_feat.timeline_object()) {
        (Some(start_slot), Some(end_slot)) if comp.is_parametric_component() => {
            if start_slot > end_slot {
                return Err(FeatureError::InvalidArgument("startFeature"));
            }
            comp.timeline_ordered_feature_ids()
                .into_iter()
                .filter(|id| Some(*id) != exclude)
                .filter(|id| {
                    comp.feature(*id).is_some_and(|f| {
                        f.timeline_object()
                            .is_some_and(|slot| (start_slot..=end_slot).contains(&slot))
                    })
                })
                .collect()
        }
        _ => {
            // The creation basis: a direct design (no timeline) or an
            // endpoint without a timeline slot (§14.3).
            if start_feat.creation_seq() > end_feat.creation_seq() {
                return Err(FeatureError::InvalidArgument("startFeature"));
            }
            comp.iter_creation_order()
                .map(Feature::id)
                .filter(|id| Some(*id) != exclude)
                .filter(|id| {
                    comp.feature(*id).is_some_and(|f| {
                        (start_feat.creation_seq()..=end_feat.creation_seq())
                            .contains(&f.creation_seq())
                    })
                })
                .collect()
        }
    };
    Ok(items)
}

/// Ownership and class check shared by the dependency mutators: the handle
/// must name a live custom feature of this component, and a parametric one
/// must carry its state. Only a genuine direct custom feature (no timeline
/// slot, §6.3) is accepted without state. A dead, foreign or wrong-class
/// handle, or a parametric custom feature without state, fails with code 3
/// instead of being treated as a direct feature that accepts the edit and
/// stores nothing.
fn require_custom_target(comp: &Component, feature: FeatureId) -> Result<(), FeatureError> {
    match comp.feature(feature) {
        Some(f)
            if f.class() == FeatureClass::Custom
                && (!f.is_parametric() || comp.custom_state(feature).is_some()) =>
        {
            Ok(())
        }
        _ => Err(FeatureError::InvalidArgument("feature")),
    }
}

/// The recompute flag the group edits set: the child-list update invalidates
/// the timeline representations and the node and dependency maps (§22.5).
/// Crate-local copy of the loft.rs pattern.
fn mark_recompute(comp: &mut Component, id: FeatureId) {
    if let Some(f) = comp.feature_mut(id) {
        f.recompute_pending = true;
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§22.3)
// ---------------------------------------------------------------------------

/// §22.3 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
///
/// # Errors
/// Code 3 for a null input (§24.7 `CustomFeatures` row: "add: null input"),
/// then for an input whose group spec cannot resolve (a start after the end,
/// §24.7; a dead or foreign endpoint).
pub fn add_custom(
    comp: &mut Component,
    input: Option<&CustomFeatureInput>,
) -> Result<FeatureId, FeatureError> {
    match create_custom(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The `add` body (§22.3): the group spec resolves before the feature is
/// created, so a failed order check leaves no feature behind. The name is the
/// definition's current default name plus the definition's running number
/// (§22.2, §23.3: the `CustomFeatureDefinition.defaultName` name key).
/// The bodies among dependency entities (§3.5: the removed-body check reads
/// them).
fn dependency_bodies<'e>(
    entities: impl IntoIterator<Item = &'e CustomDependencyEntity>,
) -> impl Iterator<Item = &'e BodyId> {
    entities.into_iter().filter_map(|entity| match entity {
        CustomDependencyEntity::BRepBody(body) => Some(body),
        _ => None,
    })
}

fn create_custom(
    comp: &mut Component,
    input: Option<&CustomFeatureInput>,
) -> Result<FeatureId, FeatureError> {
    let Some(input) = input else {
        return Err(FeatureError::NullArgument("input"));
    };

    // The group spec resolves first on a parametric design: a failed order
    // check must not leave a feature behind. The custom feature does not exist
    // yet, so nothing is excluded from the range. A direct design has no
    // timeline, so its grouping spec is discarded without resolving (§22.5
    // groups are a timeline construct).
    let group_items = if comp.is_parametric_component() {
        let (start, end) = input.group_spec();
        match (start, end) {
            (Some(start), Some(end)) => Some(resolve_group(comp, None, start, end)?),
            // Both null: the empty group — the state starts empty (§22.4).
            _ => None,
        }
    } else {
        None
    };

    // §3.5: a dependency body an active Remove has removed is absent in the
    // current timeline state (code 3); checked before the name counter moves.
    comp.check_body_inputs(dependency_bodies(input.dependencies.iter().map(|(_, e)| e)))?;

    let definition_id = input.definition().id().to_owned();
    // The name base: the definition's current default name plus its running
    // number (§22.2). An unregistered definition reads back the empty default
    // name — the base is then the bare number.
    let default_name = input.definition().default_name();
    let counter = comp.counter_next_custom_name(&definition_id);
    let name_base = format!("{default_name}{counter}");

    let id = comp.add_feature_with_name_base(
        FeatureClass::Custom,
        &[],
        comp.is_parametric_component(),
        &name_base,
    );

    if comp.is_parametric_component() {
        let mut state = CustomFeatureState::new(input);
        if let Some(items) = group_items {
            state.set_group(items);
        }
        let param_ids: Vec<ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh custom feature is not live",
                ));
            }
        };
        state.set_param_ids(param_ids);
        comp.set_custom_state(id, state);
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The collection view (§22.3)
// ---------------------------------------------------------------------------

/// The `CustomFeatures` collection (§22.3): the live custom features in
/// creation order (§1.2, U-GEN1), the `createInput` factory and `add`.
#[derive(Clone, Copy, Debug)]
pub struct CustomFeatures<'a> {
    comp: &'a Component,
}

impl<'a> CustomFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The custom features in creation order (§1.2, U-GEN1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Custom)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§22.3): index out of range → code 3 (§1.2); a dead
    /// slot → code 2.
    pub fn item(&self, index: usize) -> Result<CustomFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(CustomFeature::new(self.comp, id))
    }

    /// `count` (§22.3): the live custom features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§22.3): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error. §24.7
    /// lists the null-name site only for the primitive collections, not for
    /// this family.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<CustomFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(CustomFeature::new(self.comp, id))
    }

    /// §22.3 `createInput(definition)`: the factory. The definition handle
    /// carries the registered type; the input starts with empty spec lists
    /// and no group.
    #[must_use]
    pub fn create_input(definition: CustomFeatureDefinition) -> CustomFeatureInput {
        CustomFeatureInput::new(definition)
    }

    /// §22.3 `createInput` from the raw API: a null definition fails with
    /// code 3 (§24.7 `CustomFeatures` row: "createInput: null definition").
    ///
    /// # Errors
    /// Code 3 for a null definition.
    pub fn create_input_raw(
        definition: Option<CustomFeatureDefinition>,
    ) -> Result<CustomFeatureInput, FeatureError> {
        let Some(definition) = definition else {
            return Err(FeatureError::NullArgument("definition"));
        };
        Ok(CustomFeatures::create_input(definition))
    }

    /// §22.3 `add(input)`: creates the custom feature. See [`add_custom`].
    ///
    /// # Errors
    /// Code 3 for a null input (§24.7 `CustomFeatures` row).
    pub fn add(
        comp: &mut Component,
        input: Option<&CustomFeatureInput>,
    ) -> Result<FeatureId, FeatureError> {
        add_custom(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The feature view (§22.5)
// ---------------------------------------------------------------------------

/// The `CustomFeature` readback surface (§22.5): the definition resolution,
/// the grouped items, the regrouping setter and the three per-feature
/// surfaces — [`CustomFeature::dependencies`], [`CustomFeature::parameters`]
/// and [`CustomFeature::custom_named_values`] (§22.6–§22.8).
/// `nativeObject` is the compute layer's and `createForAssemblyContext` the
/// assembly layer's.
#[derive(Clone, Copy, Debug)]
pub struct CustomFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> CustomFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// The underlying feature record.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.feature)
    }

    /// The feature id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    fn state(&self) -> Option<&'a CustomFeatureState> {
        self.comp.custom_state(self.feature)
    }

    /// `definition` (§22.5): the registered type the feature was created
    /// from. The original resolves the definition by the feature's stored id;
    /// the model returns `None` when the id is no longer
    /// registered — "null when the owning add-in is not loaded" (§22.5). A
    /// direct feature carries no state (§6.3) and reads `None`.
    #[must_use]
    pub fn definition(&self) -> Option<CustomFeatureDefinition> {
        let definition_id = self.state()?.definition_id();
        definitions_lock()
            .contains_key(definition_id)
            .then(|| CustomFeatureDefinition {
                id: definition_id.to_owned(),
            })
    }

    /// `features` (§22.5): the grouped items — the live features from start
    /// through end inclusive, resolved at set time in timeline order. Empty
    /// for an empty group (§22.5: null/null moves every item out of the
    /// group; the items show individually).
    #[must_use]
    pub fn features(&self) -> Vec<FeatureId> {
        self.state()
            .map(CustomFeatureState::group_items)
            .map(<[FeatureId]>::to_vec)
            .unwrap_or_default()
    }

    /// `dependencies` (§22.5): the dependency surface (§22.6).
    #[must_use]
    pub fn dependencies(&self) -> CustomFeatureDependencies<'a> {
        CustomFeatureDependencies::new(self.comp, self.feature)
    }

    /// `parameters` (§22.5): the custom-parameter surface (§22.7).
    #[must_use]
    pub fn parameters(&self) -> CustomFeatureParameters<'a> {
        CustomFeatureParameters::new(self.comp, self.feature)
    }

    /// `customNamedValues` (§22.5): the named-values storage (§22.8).
    #[must_use]
    pub fn custom_named_values(&self) -> CustomNamedValues<'a> {
        CustomNamedValues::new(self.comp, self.feature)
    }

    /// `setStartAndEndFeatures(start, end) -> bool` (§22.5): regroups the
    /// feature. Null/null moves every item out of the group — the documented
    /// way to edit a contained feature: ungroup, roll and edit, then regroup
    /// (§22.5). The start must not come after the end (§24.7: "setStartAndEndFeatures
    /// with the start not before the end"); a single item uses the same
    /// feature for both (§22.4). A start-only or end-only pair is unsettled
    /// (CF-179): the model rejects it with code 3.
    ///
    /// The member is not gated: §24.7 lists only the order check for it, and
    /// §1.6's gate list is read from the §24.7 sites. A successful regroup
    /// marks the feature for recompute (the child-list update invalidates the
    /// timeline representations, §22.5).
    ///
    /// # Errors
    /// Code 3 for a start after the end, a dead or foreign endpoint, or a
    /// mixed null pair (CF-179).
    pub fn set_start_and_end_features(
        comp: &mut Component,
        feature: FeatureId,
        start: Option<FeatureId>,
        end: Option<FeatureId>,
    ) -> Result<bool, FeatureError> {
        match (start, end) {
            (None, None) => {
                // §22.5: null/null moves every item out of the group.
                if let Some(state) = comp.custom_state_mut(feature) {
                    state.set_group(Vec::new());
                }
                mark_recompute(comp, feature);
                Ok(true)
            }
            (Some(start), Some(end)) => {
                // The custom feature itself is excluded: its own timeline
                // node represents the group.
                let items = resolve_group(comp, Some(feature), start, end)?;
                if let Some(state) = comp.custom_state_mut(feature) {
                    state.set_group(items);
                }
                mark_recompute(comp, feature);
                Ok(true)
            }
            // Mixed nulls: unsettled (CF-179); the model rejects the pair.
            _ => Err(FeatureError::InvalidArgument("startFeature")),
        }
    }
}

// ---------------------------------------------------------------------------
// The dependency surface (§22.6)
// ---------------------------------------------------------------------------

/// The `CustomFeatureDependencies` collection of one custom feature (§22.6):
/// the dependency specs stored with the feature, in add order. Dependencies
/// are saved with the feature; a change triggers a recompute and affects the
/// timeline node's behavior (§22.6).
#[derive(Clone, Copy, Debug)]
pub struct CustomFeatureDependencies<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> CustomFeatureDependencies<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// `count` (§22.6): the stored dependencies. A feature without state
    /// (a direct design, §6.3) carries none.
    #[must_use]
    pub fn count(&self) -> usize {
        self.dep_ids().len()
    }

    /// The stored dependency specs.
    fn dep_ids(&self) -> Vec<(String, CustomDependencyEntity)> {
        self.comp
            .custom_state(self.feature)
            .map(|state| state.dependencies().to_vec())
            .unwrap_or_default()
    }

    /// `item(index)` (§22.6): index out of range → code 3. §24.7 and the
    /// sub-collection index rule settle the throw (`CustomFeatureDependencies`
    /// checks with its own message, all code 3); the header's "null when out
    /// of range" is the documented deviation. The view carries the resolved
    /// stable id (finding 12), so later deletions do not shift it.
    pub fn item(&self, index: usize) -> Result<CustomFeatureDependency<'a>, FeatureError> {
        let stored = self.dep_ids();
        let Some((dep_id, _)) = stored.get(index) else {
            return Err(FeatureError::BadIndex);
        };
        Ok(CustomFeatureDependency::new(
            self.comp,
            self.feature,
            dep_id.clone(),
        ))
    }

    /// `itemById(id)` (§22.6): an unknown id → code 3 (§24.7 lists the
    /// "unknown id" failure site); the header's "null if not found" is the
    /// documented deviation. The view carries the id directly — no stored
    /// position to shift (finding 12).
    pub fn item_by_id(&self, id: &str) -> Result<CustomFeatureDependency<'a>, FeatureError> {
        if !self.dep_ids().iter().any(|(dep_id, _)| dep_id == id) {
            return Err(FeatureError::InvalidArgument("id"));
        }
        Ok(CustomFeatureDependency::new(
            self.comp,
            self.feature,
            id.to_owned(),
        ))
    }

    /// `add(id, entity) -> CustomFeatureDependency` (§22.6): records the
    /// dependency; the id must be unique among the feature's dependencies
    /// (§22.4). The header documents the assert-on-failure shape — an
    /// exception in Python instead of a null return; the model signals the
    /// failure through the error. A successful add triggers a recompute
    /// (§22.6). On a direct feature the call is accepted and stores nothing
    /// (§6.3; §24.7 lists no direct-design site for the family), and the
    /// returned view reads empty.
    ///
    /// # Errors
    /// Code 3 for a null id or entity, then a duplicate id (CF-181: §24.7
    /// does not list the site; the input side rejects duplicates, and the
    /// non-null return cannot signal false); code 3 for a body an active
    /// Remove has removed (§3.5).
    pub fn add<'c>(
        comp: &'c mut Component,
        feature: FeatureId,
        id: Option<&str>,
        entity: Option<CustomDependencyEntity>,
    ) -> Result<CustomFeatureDependency<'c>, FeatureError> {
        let Some(id) = id else {
            return Err(FeatureError::NullArgument("id"));
        };
        let Some(entity) = entity else {
            return Err(FeatureError::NullArgument("entity"));
        };
        require_custom_target(comp, feature)?;
        // §3.5: a body an active Remove has removed is absent (code 3).
        comp.check_body_inputs(dependency_bodies([&entity]))?;
        if let Some(state) = comp.custom_state_mut(feature) {
            if state.dependencies.iter().any(|(dep_id, _)| dep_id == id) {
                return Err(FeatureError::InvalidArgument("id"));
            }
            state.dependencies.push((id.to_owned(), entity));
        }
        // A genuine direct Custom feature carries no state: accepted, stores
        // nothing (§6.3). A dependency change triggers a recompute (§22.6).
        mark_recompute(comp, feature);
        // The view carries the stable id (finding 12), not the stored
        // position — a later deletion never shifts this view.
        Ok(CustomFeatureDependency::new(comp, feature, id.to_owned()))
    }

    /// `deleteAll() -> bool` (§22.6): removes every dependency; the change
    /// triggers a recompute (§22.6). Reports true for a live custom feature
    /// (§24.7 lists no failure site); a dead, foreign or wrong-class handle
    /// reports false (finding 8: ownership and class are validated before the
    /// edit). On a genuine direct feature the call is accepted and stores
    /// nothing (§6.3).
    pub fn delete_all(comp: &mut Component, feature: FeatureId) -> bool {
        if require_custom_target(comp, feature).is_err() {
            return false;
        }
        if let Some(state) = comp.custom_state_mut(feature) {
            state.dependencies.clear();
        }
        mark_recompute(comp, feature);
        true
    }
}

/// The `CustomFeatureDependency` (§22.6): one dependency of the custom
/// feature — the id and entity pair. Its lifetime equals the custom
/// feature's. The view carries the dependency's stable id (the unique §22.4
/// id), so a retained view keeps naming its own dependency when earlier
/// deletions shift the stored positions (finding 12: edits resolve by
/// stable identity, never by vector position). The reads go through to the
/// stored state, so a dependency deleted from the collection reads `None`.
#[derive(Clone, Debug)]
pub struct CustomFeatureDependency<'a> {
    comp: &'a Component,
    feature: FeatureId,
    dep_id: String,
}

impl<'a> CustomFeatureDependency<'a> {
    pub(crate) fn new(comp: &'a Component, feature: FeatureId, dep_id: String) -> Self {
        Self {
            comp,
            feature,
            dep_id,
        }
    }

    /// `id` (§22.6): `None` when the slot is stale (deleted or never stored).
    #[must_use]
    pub fn id(&self) -> Option<&str> {
        self.stored().map(|(dep_id, _)| dep_id.as_str())
    }

    /// `entity` get (§22.6): `None` when the slot is stale.
    #[must_use]
    pub fn entity(&self) -> Option<CustomDependencyEntity> {
        self.stored().map(|(_, entity)| *entity)
    }

    fn stored(&self) -> Option<&(String, CustomDependencyEntity)> {
        self.comp.custom_state(self.feature).and_then(|state| {
            state
                .dependencies()
                .iter()
                .find(|(dep_id, _)| dep_id == &self.dep_id)
        })
    }

    /// `entity` set (§22.6): replaces the stored entity; the change triggers
    /// a recompute (§22.6). Not gated — §24.7 lists only the null-entity site
    /// for the dependency members. The edit resolves by the dependency's
    /// stable id (finding 12): an unknown id leaves the collection unchanged
    /// and reports false. On a direct feature the call is accepted
    /// and stores nothing (§6.3).
    ///
    /// # Errors
    /// Code 3 for a null entity, then for a body an active Remove has
    /// removed (§3.5).
    pub fn set_entity(
        comp: &mut Component,
        feature: FeatureId,
        dep_id: &str,
        entity: Option<CustomDependencyEntity>,
    ) -> Result<bool, FeatureError> {
        let Some(entity) = entity else {
            return Err(FeatureError::NullArgument("entity"));
        };
        require_custom_target(comp, feature)?;
        // §3.5: a body an active Remove has removed is absent (code 3).
        comp.check_body_inputs(dependency_bodies([&entity]))?;
        let changed = match comp.custom_state_mut(feature) {
            Some(state) => match state.dependencies.iter().position(|(id, _)| id == dep_id) {
                Some(pos) => {
                    state.dependencies[pos].1 = entity;
                    true
                }
                // Unknown id: nothing to change.
                None => false,
            },
            // A genuine direct Custom feature: accepted, stores nothing (§6.3).
            None => true,
        };
        if changed {
            mark_recompute(comp, feature);
        }
        Ok(changed)
    }

    /// `deleteMe() -> bool` (§22.6): removes the dependency; the change
    /// triggers a recompute (§22.6). The removal resolves by the stable id
    /// (finding 12): an unknown id has nothing to delete and reports false —
    /// deleting one dependency never shifts another edit onto a different
    /// one. A dead, foreign or wrong-class handle reports false (finding 8:
    /// ownership and class are validated before the edit). On a genuine
    /// direct feature the call is accepted and stores nothing (§6.3). No
    /// failure site is listed for a live custom feature (§24.7).
    pub fn delete_me(comp: &mut Component, feature: FeatureId, dep_id: &str) -> bool {
        if require_custom_target(comp, feature).is_err() {
            return false;
        }
        let deleted = match comp.custom_state_mut(feature) {
            Some(state) => match state.dependencies.iter().position(|(id, _)| id == dep_id) {
                Some(pos) => {
                    state.dependencies.remove(pos);
                    true
                }
                None => false,
            },
            // A genuine direct Custom feature: accepted, stores nothing (§6.3).
            None => true,
        };
        if deleted {
            mark_recompute(comp, feature);
        }
        deleted
    }

    /// `parentCustomFeature` (§22.6): the owning custom feature.
    #[must_use]
    pub fn parent_custom_feature(&self) -> CustomFeature<'a> {
        CustomFeature::new(self.comp, self.feature)
    }
}

// ---------------------------------------------------------------------------
// The parameter surface (§22.7)
// ---------------------------------------------------------------------------

/// The `CustomFeatureParameters` collection of one custom feature (§22.7):
/// the custom-parameter specs stored with the feature, in add order.
#[derive(Clone, Copy, Debug)]
pub struct CustomFeatureParameters<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> CustomFeatureParameters<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// `count` (§22.7): the stored custom parameters. A feature without
    /// state (a direct design, §6.3) carries none.
    #[must_use]
    pub fn count(&self) -> usize {
        self.specs().len()
    }

    /// The stored custom-parameter specs.
    fn specs(&self) -> Vec<CustomParameterSpec> {
        self.comp
            .custom_state(self.feature)
            .map(|state| state.custom_parameters().to_vec())
            .unwrap_or_default()
    }

    /// `item(index)` (§22.7): index out of range → code 3 (the sub-collection
    /// index rule: `CustomFeatureParameters` checks with its own message).
    pub fn item(&self, index: usize) -> Result<CustomFeatureParameter<'a>, FeatureError> {
        if index >= self.count() {
            return Err(FeatureError::BadIndex);
        }
        Ok(CustomFeatureParameter::new(self.comp, self.feature, index))
    }

    /// `itemById(id)` (§22.7): an unknown id → code 3 (§24.7 lists the
    /// "unknown id" failure site).
    pub fn item_by_id(&self, id: &str) -> Result<CustomFeatureParameter<'a>, FeatureError> {
        let Some(index) = self.specs().iter().position(|spec| spec.id == id) else {
            return Err(FeatureError::InvalidArgument("id"));
        };
        Ok(CustomFeatureParameter::new(self.comp, self.feature, index))
    }
}

/// The `CustomFeatureParameter` (§22.7): one custom parameter of the custom
/// feature. §22.7 derives it from **ModelParameter** with every ModelParameter
/// member; the inheritance is not modelled here (CF-183): the registry's
/// allocation needs a static role (§24.6 lists no Custom row) and a
/// role-fixed unit string cannot carry the parameter's own unit. The view
/// carries the members §22.7 adds; the recorded label, value and units read
/// through the stored spec ([`CustomFeatureState::custom_parameters`]). Its
/// lifetime equals the custom feature's (§22.7).
#[derive(Clone, Copy, Debug)]
pub struct CustomFeatureParameter<'a> {
    comp: &'a Component,
    feature: FeatureId,
    index: usize,
}

impl<'a> CustomFeatureParameter<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId, index: usize) -> Self {
        Self {
            comp,
            feature,
            index,
        }
    }

    /// `id` (§22.7): the parameter id, unique within the feature (§22.4);
    /// `None` when the slot is stale.
    #[must_use]
    pub fn id(&self) -> Option<&str> {
        self.stored().map(|spec| spec.id.as_str())
    }

    fn stored(&self) -> Option<&CustomParameterSpec> {
        self.comp
            .custom_state(self.feature)
            .and_then(|state| state.custom_parameters().get(self.index))
    }

    /// `isVisible` get (§22.7): default true (§22.4). A stale slot reads the
    /// default.
    #[must_use]
    pub fn is_visible(&self) -> bool {
        self.stored().is_none_or(|spec| spec.is_visible)
    }

    /// `isVisible` set (§22.7): always true — §24.7 lists the member's
    /// request failure (status text, CF-182) and no other site. Not gated
    /// (§24.7 lists no gate for the family's members); a visibility change is
    /// not a value change, so it does not mark a recompute. A stale slot
    /// leaves the collection unchanged.
    pub fn set_is_visible(
        comp: &mut Component,
        feature: FeatureId,
        index: usize,
        visible: bool,
    ) -> bool {
        if let Some(state) = comp.custom_state_mut(feature)
            && let Some(spec) = state.custom_parameters.get_mut(index)
        {
            spec.is_visible = visible;
        }
        true
    }

    /// `parentCustomFeature` (§22.7): the owning custom feature.
    #[must_use]
    pub fn parent_custom_feature(&self) -> CustomFeature<'a> {
        CustomFeature::new(self.comp, self.feature)
    }
}

// ---------------------------------------------------------------------------
// The named-values surface (§22.8)
// ---------------------------------------------------------------------------

/// The `CustomNamedValues` of one custom feature (§22.8): a string map stored
/// with the feature; the original never interprets the values. The index
/// order is the ascending byte order of the id (U-CU1 resolved: the modeling
/// layer keeps a `std::map<std::string, std::string>` — `BTreeMap` orders ids
/// identically, so `b` then `a` puts `a` at index 0, and uppercase sorts
/// before lowercase). Changes do not mark a recompute — the values are pure
/// storage (§22.8). On a direct feature the storage reads empty and the
/// mutators are accepted; `remove` reports false because the id does not
/// exist (§22.8).
#[derive(Clone, Copy, Debug)]
pub struct CustomNamedValues<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> CustomNamedValues<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// `count` (§22.8): the stored entries.
    #[must_use]
    pub fn count(&self) -> usize {
        self.map().len()
    }

    fn map(&self) -> BTreeMap<String, String> {
        self.comp
            .custom_state(self.feature)
            .map(|state| state.named_values().clone())
            .unwrap_or_default()
    }

    /// `addOrSetValue(id, value) -> bool` (§22.8): inserts or overwrites.
    ///
    /// # Errors
    /// Code 3 for a null id or value (§24.7).
    pub fn add_or_set_value(
        comp: &mut Component,
        feature: FeatureId,
        id: Option<&str>,
        value: Option<&str>,
    ) -> Result<bool, FeatureError> {
        let Some(id) = id else {
            return Err(FeatureError::NullArgument("id"));
        };
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("value"));
        };
        if let Some(state) = comp.custom_state_mut(feature) {
            state.named_values.insert(id.to_owned(), value.to_owned());
        }
        Ok(true)
    }

    /// `isExistingValue(id) -> bool` (§22.8).
    ///
    /// # Errors
    /// Code 3 for a null id (§24.7).
    pub fn is_existing_value(&self, id: Option<&str>) -> Result<bool, FeatureError> {
        let Some(id) = id else {
            return Err(FeatureError::NullArgument("id"));
        };
        Ok(self.map().contains_key(id))
    }

    /// `value(id) -> string` (§22.8): an empty string for a missing id. An
    /// empty stored value and a missing id look the same — use
    /// [`CustomNamedValues::is_existing_value`] to tell them apart.
    ///
    /// # Errors
    /// Code 3 for a null id (§24.7).
    pub fn value(&self, id: Option<&str>) -> Result<String, FeatureError> {
        let Some(id) = id else {
            return Err(FeatureError::NullArgument("id"));
        };
        Ok(self.map().get(id).cloned().unwrap_or_default())
    }

    /// `idByIndex(index) -> string` (§22.8): valid range `[0, count-1]`,
    /// ascending byte order of the id (U-CU1). Out of range → code 3 —
    /// settled from the modeling-layer behaviour: the header
    /// calls it an assertion, the observable behavior is the code-3 failure
    /// (the C++ wrapper then returns an empty string).
    pub fn id_by_index(&self, index: usize) -> Result<String, FeatureError> {
        let map = self.map();
        match map.keys().nth(index) {
            Some(id) => Ok(id.clone()),
            None => Err(FeatureError::BadIndex),
        }
    }

    /// `remove(id) -> bool` (§22.8): false when the id does not exist.
    ///
    /// # Errors
    /// Code 3 for a null id (§24.7).
    pub fn remove(
        comp: &mut Component,
        feature: FeatureId,
        id: Option<&str>,
    ) -> Result<bool, FeatureError> {
        let Some(id) = id else {
            return Err(FeatureError::NullArgument("id"));
        };
        let removed = comp
            .custom_state_mut(feature)
            .is_some_and(|state| state.named_values.remove(id).is_some());
        Ok(removed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;

    // The registry is process-wide: every test uses a distinct id so the
    // cases stay independent.

    #[derive(Debug)]
    struct NoopHandler;

    impl CustomFeatureEventHandler for NoopHandler {
        fn notify(&self, _args: &CustomFeatureEventArgs) {}
    }

    #[test]
    fn create_registers_new_definition() {
        // §22.2: a new id constructs the record and stores both values.
        let folder = std::env::temp_dir();
        let def = CustomFeatureDefinition::create(
            "acme.GearTest1",
            "Gear",
            folder.to_str().unwrap(),
        )
        .unwrap();
        assert_eq!(def.id(), "acme.GearTest1");
        assert_eq!(def.default_name(), "Gear");
        assert_eq!(def.icon_folder(), folder.to_string_lossy());
        // The edit command id starts unset.
        assert_eq!(def.edit_command_id(), "");
    }

    #[test]
    fn create_null_id_fails_code_3() {
        // §24.7: a null id fails with code 3 (§22.2, U-CU3).
        let err =
            CustomFeatureDefinition::create_raw(None, Some("Gear"), Some(".")).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::NullArgument("id")));
    }

    #[test]
    fn create_null_or_empty_name_or_folder_fails_code_3() {
        // §22.2: only for a new id — a null or empty default name fails;
        // an empty folder string also failed (finding B).
        let err = CustomFeatureDefinition::create_raw(Some("acme.GearTest2"), None, Some("/i"))
            .unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("defaultName")));

        let err = CustomFeatureDefinition::create_raw(Some("acme.GearTest2"), Some(""), Some("/i"))
            .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("defaultName")));

        let err =
            CustomFeatureDefinition::create_raw(Some("acme.GearTest2"), Some("Gear"), Some(""))
                .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("iconFolder")));

        let err = CustomFeatureDefinition::create_raw(Some("acme.GearTest2"), Some("Gear"), None)
            .unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("iconFolder")));
    }

    #[test]
    fn failed_create_leaves_no_reservation() {
        // Finding D: after an invalid empty-name creation, retrying the same
        // id with a valid name and directory succeeded with that new name.
        let err =
            CustomFeatureDefinition::create_raw(Some("acme.GearTest3"), Some(""), Some("."))
                .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("defaultName")));

        let def = CustomFeatureDefinition::create("acme.GearTest3", "Retry", ".").unwrap();
        assert_eq!(def.default_name(), "Retry");
    }

    #[test]
    fn existing_id_returns_unchanged() {
        // §22.2 (U-CU3): an existing id is returned unchanged — the second
        // call's default name and icon folder are not applied, and no error
        // is recorded.
        let first = CustomFeatureDefinition::create("acme.GearTest4", "First", ".").unwrap();
        let second = CustomFeatureDefinition::create("acme.GearTest4", "Second", "/two").unwrap();
        assert_eq!(first, second);
        assert_eq!(second.default_name(), "First");
        assert_eq!(second.icon_folder().as_deref(), Some("."));
    }

    #[test]
    fn default_name_setter_null_fails_code_3() {
        // §24.7: the `defaultName` setter null. An empty value is not
        // listed and stores as given.
        let def = CustomFeatureDefinition::create("acme.GearTest5", "Gear", ".").unwrap();
        let err = def.set_default_name(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        def.set_default_name(Some("Cog")).unwrap();
        assert_eq!(def.default_name(), "Cog");
        def.set_default_name(Some("")).unwrap();
        assert_eq!(def.default_name(), "");
    }

    #[test]
    fn icon_folder_and_edit_command_setters() {
        let def = CustomFeatureDefinition::create("acme.GearTest6", "Gear", ".").unwrap();
        let folder = std::env::temp_dir();
        assert_eq!(def.set_icon_folder(folder.to_str()), Ok(true));
        assert_eq!(def.icon_folder(), folder.to_string_lossy());
        for bad in [None, Some(""), Some("/no/such/icon/folder")] {
            let err = def.set_icon_folder(bad).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
            assert_eq!(def.icon_folder(), folder.to_string_lossy());
        }

        assert!(def.set_edit_command_id(Some("acme.GearEditUnit")).is_err());
        register_command_definition("acme.GearEditUnit");
        assert_eq!(def.set_edit_command_id(Some("acme.GearEditUnit")), Ok(true));
        assert_eq!(def.edit_command_id(), "acme.GearEditUnit");
        assert_eq!(def.set_edit_command_id(None), Ok(true));
        assert_eq!(def.edit_command_id(), "");
    }

    /// The handler count stored for a registered id.
    fn handler_count(id: &str) -> usize {
        definitions_lock()
            .get(id)
            .map_or(usize::MAX, |record| record.compute_handlers.len())
    }

    #[test]
    fn compute_event_add_remove_always_true() {
        // U-CU4 (settled): duplicate add and unmatched removal both returned
        // true; the model matches handlers by identity and drops every match.
        let def = CustomFeatureDefinition::create("acme.GearTest7", "Gear", ".").unwrap();
        let event = def.custom_feature_compute();
        let handler: Arc<dyn CustomFeatureEventHandler> = Arc::new(NoopHandler);

        assert!(event.add(handler.clone()));
        assert!(event.add(handler.clone())); // duplicate: also true
        assert_eq!(handler_count("acme.GearTest7"), 2);
        // The identity match drops both pushes (raw pointer semantics).
        assert!(event.remove(&handler));
        assert_eq!(handler_count("acme.GearTest7"), 0);
        // An unmatched removal also returns true (U-CU4).
        let unmatched: Arc<dyn CustomFeatureEventHandler> = Arc::new(NoopHandler);
        assert!(event.remove(&unmatched));
        assert_eq!(handler_count("acme.GearTest7"), 0);
    }

    // -----------------------------------------------------------------------
    // 7c-2: collection, input, state and feature view
    // -----------------------------------------------------------------------

    /// Registers a definition with the given id and default name.
    fn def(id: &str, default_name: &str) -> CustomFeatureDefinition {
        CustomFeatureDefinition::create(id, default_name, ".").unwrap()
    }

    #[test]
    fn create_input_raw_null_definition_fails_code_3() {
        // §24.7 CustomFeatures row: createInput with a null definition fails
        // code 3.
        let err = CustomFeatures::create_input_raw(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::NullArgument("definition")));
    }

    #[test]
    fn create_input_stores_definition() {
        // §22.3: the createInput(definition) factory; the input starts with
        // the definition, empty spec lists and no group spec.
        let d = def("acme.GearTest8", "Gear");
        let input = CustomFeatures::create_input(d);
        assert_eq!(input.definition().id(), "acme.GearTest8");
        assert_eq!(input.group_spec(), (None, None));
    }

    #[test]
    fn add_null_input_fails_code_3() {
        // §24.7 CustomFeatures row: add with a null input fails code 3; the
        // failed call records into the last-error sink and leaves no feature.
        let mut comp = Component::new();
        let err = add_custom(&mut comp, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::NullArgument("input")));
        assert_eq!(CustomFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn add_names_instance_with_definition_counter() {
        // §22.2: each new instance is named defaultName plus a running number
        // (Gear1, Gear2, ...); the counter is the definition's own.
        let mut comp = Component::new();
        let d = def("acme.GearTest9", "Gear");
        let input = CustomFeatures::create_input(d);
        let id1 = add_custom(&mut comp, Some(&input)).unwrap();
        let id2 = add_custom(&mut comp, Some(&input)).unwrap();
        assert_eq!(comp.feature(id1).unwrap().name(), "Gear1");
        assert_eq!(comp.feature(id2).unwrap().name(), "Gear2");
    }

    #[test]
    fn add_stores_state_parametric() {
        // §22: add stores the input's definition, dependencies and custom-
        // parameter specs on the parametric state; the family has no role
        // parameters (§24.6 has no Custom row).
        let mut comp = Component::new();
        let d = def("acme.GearTest10", "Gear");
        let mut input = CustomFeatures::create_input(d);
        input
            .add_dependency(
                Some("dep1"),
                Some(CustomDependencyEntity::BRepBody(BodyId::new(1))),
            )
            .unwrap();
        input
            .add_custom_parameter(
                Some("p1"),
                Some("L"),
                Some(ValueInput::Real(5.0)),
                Some("cm"),
                true,
            )
            .unwrap();
        let id = add_custom(&mut comp, Some(&input)).unwrap();
        let state = comp.custom_state(id).unwrap();
        assert_eq!(state.definition_id(), "acme.GearTest10");
        assert_eq!(state.dependencies().len(), 1);
        assert_eq!(state.custom_parameters().len(), 1);
        assert!(state.group_items().is_empty());
        assert!(state.param_ids().is_empty());
        // §24.6: no role parameters for the family.
        let feature = CustomFeatures::new(&comp).item(0).unwrap();
        assert!(feature.feature().unwrap().parameters().is_empty());
    }

    #[test]
    fn add_direct_stores_no_state() {
        // §6.3 state pattern: a direct design carries no state; the custom add
        // succeeds (§24.7 does not list it, unlike BaseFeatures) but stores
        // nothing, and the grouping spec is discarded.
        let mut comp = Component::new_direct();
        let d = def("acme.GearTest11", "Gear");
        let input = CustomFeatures::create_input(d);
        let id = add_custom(&mut comp, Some(&input)).unwrap();
        assert!(comp.custom_state(id).is_none());
        let feature = CustomFeatures::new(&comp).item(0).unwrap();
        assert!(feature.definition().is_none());
        assert!(feature.features().is_empty());
    }

    #[test]
    fn input_add_dependency_records_and_dedups() {
        // §22.4: addDependency(id, entity) records the dependency; a duplicate
        // id reports false; a null id or entity fails code 3.
        let d = def("acme.GearTest12", "Gear");
        let mut input = CustomFeatures::create_input(d);
        let entity = CustomDependencyEntity::BRepBody(BodyId::new(1));
        assert!(input.add_dependency(Some("dep1"), Some(entity)).unwrap());
        // Duplicate id: false (the bool return is the documented signal).
        assert!(!input.add_dependency(Some("dep1"), Some(entity)).unwrap());
        // A distinct id is recorded.
        assert!(input.add_dependency(Some("dep2"), Some(entity)).unwrap());
        // Null id / entity: code 3.
        let err = input.add_dependency(None, Some(entity)).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("id")));
        let err = input.add_dependency(Some("dep3"), None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("entity")));
        // The recorded specs carry the values.
        assert_eq!(input.dependencies.len(), 2);
        assert_eq!(input.dependencies[0], ("dep1".to_owned(), entity));
    }

    #[test]
    fn input_add_custom_parameter_records_and_dedups() {
        // §22.4: addCustomParameter records the spec; a duplicate id reports
        // false; a null argument fails code 3.
        let d = def("acme.GearTest13", "Gear");
        let mut input = CustomFeatures::create_input(d);
        let value = ValueInput::Real(5.0);
        assert!(
            input
                .add_custom_parameter(
                    Some("p1"),
                    Some("Length"),
                    Some(value.clone()),
                    Some("cm"),
                    true
                )
                .unwrap()
        );
        // Duplicate id: false.
        assert!(
            !input
                .add_custom_parameter(
                    Some("p1"),
                    Some("Other"),
                    Some(value.clone()),
                    Some("cm"),
                    true
                )
                .unwrap()
        );
        // Null arguments: code 3.
        let err = input
            .add_custom_parameter(None, Some("L"), Some(value.clone()), Some("cm"), true)
            .unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("id")));
        // The stored spec carries the values.
        assert_eq!(input.custom_parameters.len(), 1);
        let spec = &input.custom_parameters[0];
        assert_eq!(spec.id, "p1");
        assert_eq!(spec.label, "Length");
        assert_eq!(spec.value, ValueInput::Real(5.0));
        assert_eq!(spec.units, "cm");
        assert!(spec.is_visible);
    }

    #[test]
    fn input_set_start_and_end_features() {
        // §22.4: the input records the start/end group spec; both null and
        // both Some are accepted; a mixed pair is rejected (CF-179).
        let mut comp = Component::new();
        let a = comp.add_feature(FeatureClass::Extrude);
        let b = comp.add_feature(FeatureClass::Extrude);
        let d = def("acme.GearTest14", "Gear");
        let mut input = CustomFeatures::create_input(d);
        // Both null: accepted (empty group).
        assert!(input.set_start_and_end_features(None, None).unwrap());
        assert_eq!(input.group_spec(), (None, None));
        // Both Some: accepted.
        assert!(input.set_start_and_end_features(Some(a), Some(b)).unwrap());
        assert_eq!(input.group_spec(), (Some(a), Some(b)));
        // Mixed: code 3 (CF-179).
        let err = input.set_start_and_end_features(Some(a), None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::InvalidArgument("startFeature")));
        let err = input.set_start_and_end_features(None, Some(b)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // The failed sets left the spec unchanged.
        assert_eq!(input.group_spec(), (Some(a), Some(b)));
    }

    #[test]
    fn add_resolves_group_parametric() {
        // §22.4: the input's start/end resolve to the live features from start
        // through end inclusive, in timeline order; the group is stored on the
        // parametric state. The custom feature does not exist yet at add, so
        // nothing is excluded.
        let mut comp = Component::new();
        let a = comp.add_feature(FeatureClass::Extrude);
        let b = comp.add_feature(FeatureClass::Extrude);
        let _c = comp.add_feature(FeatureClass::Extrude);
        let d = def("acme.GearTest15", "Gear");
        let mut input = CustomFeatures::create_input(d);
        input.set_start_and_end_features(Some(a), Some(b)).unwrap();
        let id = add_custom(&mut comp, Some(&input)).unwrap();
        let feature = CustomFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        // The group is [a, b]; c is beyond the end.
        assert_eq!(feature.features(), vec![a, b]);
    }

    #[test]
    fn feature_definition_resolves() {
        // §22.5: the definition getter resolves the stored id against the
        // registry; it returns the handle while the definition is registered.
        let mut comp = Component::new();
        let d = def("acme.GearTest16", "Gear");
        let input = CustomFeatures::create_input(d);
        let id = add_custom(&mut comp, Some(&input)).unwrap();
        let feature = CustomFeatures::new(&comp).item(0).unwrap();
        let resolved = feature.definition().unwrap();
        assert_eq!(resolved.id(), "acme.GearTest16");
        assert_eq!(resolved.default_name(), "Gear");
        assert_eq!(feature.id(), id);
    }

    #[test]
    fn definition_none_when_unregistered() {
        // §22.5: the definition getter resolves the stored id against the
        // registry; an id that is not registered reads null (the owning
        // add-in is not loaded). The registry has no deregistration path, so
        // the state is stored directly with an unknown id.
        let mut comp = Component::new();
        let id = comp.add_feature(FeatureClass::Custom);
        comp.set_custom_state(
            id,
            CustomFeatureState {
                definition_id: "unknown.definition".to_owned(),
                dependencies: Vec::new(),
                custom_parameters: Vec::new(),
                group_items: Vec::new(),
                named_values: BTreeMap::new(),
                param_ids: Vec::new(),
            },
        );
        let feature = CustomFeatures::new(&comp).item(0).unwrap();
        assert!(feature.definition().is_none());
    }

    #[test]
    fn set_start_and_end_features_regroups() {
        // §22.5: the setter regroups the feature; the custom feature itself is
        // excluded from the resolved range.
        let mut comp = Component::new();
        let a = comp.add_feature(FeatureClass::Extrude);
        let b = comp.add_feature(FeatureClass::Extrude);
        let c = comp.add_feature(FeatureClass::Extrude);
        let d = def("acme.GearTest17", "Gear");
        let input = CustomFeatures::create_input(d);
        let id = add_custom(&mut comp, Some(&input)).unwrap();
        // Initially no group (the input had no group spec).
        let feature = CustomFeatures::new(&comp).item(0).unwrap();
        assert!(feature.features().is_empty());
        // Regroup to start=a end=c: the range covers a, b, c.
        CustomFeature::set_start_and_end_features(&mut comp, id, Some(a), Some(c)).unwrap();
        let feature = CustomFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.features(), vec![a, b, c]);
    }

    #[test]
    fn set_start_and_end_features_null_null_ungroups() {
        // §22.5: null/null moves every item out of the group — the documented
        // way to edit a contained feature: ungroup, roll and edit, then regroup.
        let mut comp = Component::new();
        let a = comp.add_feature(FeatureClass::Extrude);
        let b = comp.add_feature(FeatureClass::Extrude);
        let d = def("acme.GearTest18", "Gear");
        let mut input = CustomFeatures::create_input(d);
        input.set_start_and_end_features(Some(a), Some(b)).unwrap();
        let id = add_custom(&mut comp, Some(&input)).unwrap();
        let feature = CustomFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.features(), vec![a, b]);
        // null/null moves every item out.
        CustomFeature::set_start_and_end_features(&mut comp, id, None, None).unwrap();
        let feature = CustomFeatures::new(&comp).item(0).unwrap();
        assert!(feature.features().is_empty());
    }

    #[test]
    fn set_start_and_end_features_order_check() {
        // §24.7: setStartAndEndFeatures with the start not before the end
        // fails code 3.
        let mut comp = Component::new();
        let a = comp.add_feature(FeatureClass::Extrude);
        let b = comp.add_feature(FeatureClass::Extrude);
        let d = def("acme.GearTest19", "Gear");
        let input = CustomFeatures::create_input(d);
        let id = add_custom(&mut comp, Some(&input)).unwrap();
        // start=b (slot 1) after end=a (slot 0): code 3.
        let err =
            CustomFeature::set_start_and_end_features(&mut comp, id, Some(b), Some(a)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::InvalidArgument("startFeature")));
    }

    #[test]
    fn set_start_and_end_features_mixed_null_code_3() {
        // CF-179: a start-only or end-only pair is unsettled; the model
        // rejects it with code 3.
        let mut comp = Component::new();
        let a = comp.add_feature(FeatureClass::Extrude);
        let d = def("acme.GearTest20", "Gear");
        let input = CustomFeatures::create_input(d);
        let id = add_custom(&mut comp, Some(&input)).unwrap();
        let err =
            CustomFeature::set_start_and_end_features(&mut comp, id, Some(a), None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err =
            CustomFeature::set_start_and_end_features(&mut comp, id, None, Some(a)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn count_and_item_by_name() {
        // §22.3: count returns the live custom features; itemByName finds by
        // the instance name; an out-of-range index is code 3.
        let mut comp = Component::new();
        let d = def("acme.GearTest21", "Gear");
        let input = CustomFeatures::create_input(d);
        let id = add_custom(&mut comp, Some(&input)).unwrap();
        assert_eq!(CustomFeatures::new(&comp).count(), 1);
        let feature = CustomFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        // The instance name is "Gear1" (§22.2).
        assert!(CustomFeatures::new(&comp).item_by_name("Gear1").is_some());
        assert!(CustomFeatures::new(&comp).item_by_name("nope").is_none());
        // Out-of-range index: code 3 (BadIndex).
        assert!(matches!(
            CustomFeatures::new(&comp).item(1),
            Err(FeatureError::BadIndex)
        ));
    }

    // -----------------------------------------------------------------------
    // 7c-3: dependency, parameter and named-value surfaces (§22.6–§22.8)
    // -----------------------------------------------------------------------

    /// A parametric custom feature with one dependency and one custom
    /// parameter recorded on the input.
    fn feature_with_specs(def_id: &str) -> (Component, FeatureId) {
        let mut comp = Component::new();
        let d = def(def_id, "Gear");
        let mut input = CustomFeatures::create_input(d);
        input
            .add_dependency(
                Some("dep1"),
                Some(CustomDependencyEntity::BRepBody(BodyId::new(1))),
            )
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
        (comp, id)
    }

    #[test]
    fn dependency_surface_reads_input_specs() {
        // §22.6: the collection reads the stored dependency specs; the view
        // carries id, entity and parentCustomFeature.
        let (comp, id) = feature_with_specs("acme.GearTest22");
        let deps = CustomFeatures::new(&comp).item(0).unwrap().dependencies();
        assert_eq!(deps.count(), 1);
        let dep = deps.item(0).unwrap();
        assert_eq!(dep.id(), Some("dep1"));
        assert_eq!(
            dep.entity(),
            Some(CustomDependencyEntity::BRepBody(BodyId::new(1)))
        );
        assert_eq!(dep.parent_custom_feature().id(), id);
    }

    #[test]
    fn dependency_item_out_of_range_code_3() {
        // §22.6/§24.7: index out of range fails code 3 (the header's "null
        // when out of range" is the documented deviation).
        let (comp, _id) = feature_with_specs("acme.GearTest23");
        let deps = CustomFeatures::new(&comp).item(0).unwrap().dependencies();
        assert_eq!(deps.count(), 1);
        let err = deps.item(1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::BadIndex));
    }

    #[test]
    fn dependency_item_by_id_found_and_unknown() {
        // §22.6/§24.7: itemById resolves a known id; an unknown id fails
        // code 3 (the header's "null if not found" is the deviation).
        let (comp, _id) = feature_with_specs("acme.GearTest24");
        let deps = CustomFeatures::new(&comp).item(0).unwrap().dependencies();
        let dep = deps.item_by_id("dep1").unwrap();
        assert_eq!(dep.id(), Some("dep1"));
        let err = deps.item_by_id("nope").unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::InvalidArgument("id")));
    }

    #[test]
    fn dependency_add_records_and_marks_recompute() {
        // §22.6: add records the dependency and triggers a recompute; a null
        // id or entity fails code 3.
        let mut comp = Component::new();
        let d = def("acme.GearTest25", "Gear");
        let id = add_custom(&mut comp, Some(&CustomFeatures::create_input(d))).unwrap();
        assert!(!comp.feature(id).unwrap().recompute_pending());
        let face = CustomDependencyEntity::BRepFace(FaceId::new(1));
        let dep = CustomFeatureDependencies::add(&mut comp, id, Some("dep1"), Some(face))
            .expect("the add succeeds");
        assert_eq!(dep.id(), Some("dep1"));
        assert_eq!(dep.entity(), Some(face));
        assert_eq!(
            CustomFeatures::new(&comp)
                .item(0)
                .unwrap()
                .dependencies()
                .count(),
            1
        );
        assert!(comp.feature(id).unwrap().recompute_pending());
        // Null id / entity: code 3; the count is unchanged.
        let err = CustomFeatureDependencies::add(&mut comp, id, None, Some(face)).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("id")));
        let err = CustomFeatureDependencies::add(&mut comp, id, Some("dep2"), None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("entity")));
        assert_eq!(
            CustomFeatures::new(&comp)
                .item(0)
                .unwrap()
                .dependencies()
                .count(),
            1
        );
    }

    #[test]
    fn dependency_add_duplicate_id_code_3() {
        // CF-181: §24.7 does not list the duplicate site; the model rejects
        // the duplicate with code 3 (the input side rejects duplicates, and
        // the non-null return cannot signal false).
        let (mut comp, id) = feature_with_specs("acme.GearTest26");
        // dep1 is already recorded on the input.
        let err = CustomFeatureDependencies::add(
            &mut comp,
            id,
            Some("dep1"),
            Some(CustomDependencyEntity::BRepBody(BodyId::new(2))),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::InvalidArgument("id")));
        assert_eq!(
            CustomFeatures::new(&comp)
                .item(0)
                .unwrap()
                .dependencies()
                .count(),
            1
        );
    }

    #[test]
    fn dependency_delete_all_clears_and_marks_recompute() {
        // §22.6: deleteAll removes every dependency; the change triggers a
        // recompute; always true.
        let (mut comp, id) = feature_with_specs("acme.GearTest27");
        assert_eq!(
            CustomFeatures::new(&comp)
                .item(0)
                .unwrap()
                .dependencies()
                .count(),
            1
        );
        assert!(CustomFeatureDependencies::delete_all(&mut comp, id));
        assert_eq!(
            CustomFeatures::new(&comp)
                .item(0)
                .unwrap()
                .dependencies()
                .count(),
            0
        );
        assert!(comp.feature(id).unwrap().recompute_pending());
    }

    #[test]
    fn dependency_set_entity_and_delete_me() {
        // §22.6: the entity setter replaces the stored entity (null fails code
        // 3) and deleteMe removes the dependency; both trigger a recompute.
        // Finding 12: the edits resolve by the dependency's stable id.
        let (mut comp, id) = feature_with_specs("acme.GearTest28");
        let err = CustomFeatureDependency::set_entity(&mut comp, id, "dep1", None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("entity")));
        let face = CustomDependencyEntity::BRepFace(FaceId::new(3));
        assert!(CustomFeatureDependency::set_entity(&mut comp, id, "dep1", Some(face)).unwrap());
        let deps = CustomFeatures::new(&comp).item(0).unwrap().dependencies();
        assert_eq!(deps.item(0).unwrap().entity(), Some(face));
        assert!(comp.feature(id).unwrap().recompute_pending());
        // deleteMe removes it; an unknown id has nothing to delete.
        assert!(CustomFeatureDependency::delete_me(&mut comp, id, "dep1"));
        assert!(!CustomFeatureDependency::delete_me(&mut comp, id, "dep1"));
        assert!(matches!(
            CustomFeatures::new(&comp)
                .item(0)
                .unwrap()
                .dependencies()
                .item(0),
            Err(FeatureError::BadIndex)
        ));
    }

    #[test]
    fn dependency_mutators_reject_absent_foreign_and_wrong_class_targets() {
        // Only a genuine direct custom feature accepts an edit without
        // storing it (§6.3). A wrong-class, foreign or dead handle, or a
        // parametric custom feature without state, is refused (code 3, or
        // false for the bool members) instead of reporting success.
        let face = || Some(CustomDependencyEntity::BRepFace(FaceId::new(3)));
        let (mut comp, id) = feature_with_specs("acme.GearTest38");
        let wrong_class = comp.add_feature(FeatureClass::Extrude);
        let bare_custom = comp.add_feature(FeatureClass::Custom);
        let (_other_comp, foreign) = feature_with_specs("acme.GearTest39");
        let dead = FeatureId(comp.id(), 9999);
        for target in [wrong_class, bare_custom, foreign, dead] {
            let err = CustomFeatureDependencies::add(&mut comp, target, Some("depX"), face())
                .unwrap_err();
            assert!(matches!(err, FeatureError::InvalidArgument("feature")));
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
            let err =
                CustomFeatureDependency::set_entity(&mut comp, target, "dep1", face()).unwrap_err();
            assert!(matches!(err, FeatureError::InvalidArgument("feature")));
            assert!(!CustomFeatureDependency::delete_me(
                &mut comp, target, "dep1"
            ));
            assert!(!CustomFeatureDependencies::delete_all(&mut comp, target));
        }
        // The real custom feature is untouched by the refused edits.
        let deps = CustomFeatures::new(&comp).item(0).unwrap().dependencies();
        assert_eq!(deps.count(), 1);
        assert_eq!(deps.item(0).unwrap().id(), Some("dep1"));
        // A genuine direct custom feature still accepts the edit and stores
        // nothing (§6.3).
        let mut direct = Component::new_direct();
        let input = CustomFeatures::create_input(def("acme.GearTest40", "Gear"));
        let direct_id = add_custom(&mut direct, Some(&input)).unwrap();
        assert!(CustomFeatureDependencies::add(&mut direct, direct_id, Some("d"), face()).is_ok());
        assert!(CustomFeatureDependencies::delete_all(
            &mut direct,
            direct_id
        ));
        assert!(comp.custom_state(id).is_some());
    }

    #[test]
    fn dependency_edits_resolve_by_stable_identity() {
        // Finding 12: deleting one dependency must not shift a retained view
        // or a later edit onto another dependency — the view carries the
        // stable id and the mutators resolve by it, never by vector position.
        let mut comp = Component::new();
        let d = def("acme.GearTest37", "Gear");
        let mut input = CustomFeatures::create_input(d);
        for dep_id in ["dep1", "dep2", "dep3"] {
            input
                .add_dependency(
                    Some(dep_id),
                    Some(CustomDependencyEntity::BRepBody(BodyId::new(1))),
                )
                .unwrap();
        }
        let id = add_custom(&mut comp, Some(&input)).unwrap();
        // dep3 gets a distinguishable entity; the dep2 view is retained.
        assert!(
            CustomFeatureDependency::set_entity(
                &mut comp,
                id,
                "dep3",
                Some(CustomDependencyEntity::BRepFace(FaceId::new(9)))
            )
            .unwrap()
        );
        let dep2 = CustomFeatures::new(&comp)
            .item(0)
            .unwrap()
            .dependencies()
            .item(1)
            .unwrap();
        // The retained view reads its own dependency (the borrow ends with
        // this read, so the deletion below can take the mutable borrow).
        assert_eq!(dep2.id(), Some("dep2"));
        assert_eq!(
            dep2.entity(),
            Some(CustomDependencyEntity::BRepBody(BodyId::new(1)))
        );
        // Delete dep1: the stored positions shift under a positional view.
        assert!(CustomFeatureDependency::delete_me(&mut comp, id, "dep1"));
        let deps = CustomFeatures::new(&comp).item(0).unwrap().dependencies();
        assert_eq!(deps.count(), 2);
        // The stored order shifted: position 0 now holds dep2.
        assert_eq!(deps.item(0).unwrap().id(), Some("dep2"));
        // Id resolution does not shift: dep2 keeps its own entity, dep3 its own.
        assert_eq!(
            deps.item_by_id("dep2").unwrap().entity(),
            Some(CustomDependencyEntity::BRepBody(BodyId::new(1)))
        );
        assert_eq!(
            deps.item_by_id("dep3").unwrap().entity(),
            Some(CustomDependencyEntity::BRepFace(FaceId::new(9)))
        );
        // The edits resolve by id: dep2 and dep3 still resolve; dep1 is gone.
        assert!(
            CustomFeatureDependency::set_entity(
                &mut comp,
                id,
                "dep2",
                Some(CustomDependencyEntity::BRepFace(FaceId::new(8)))
            )
            .unwrap()
        );
        assert!(!CustomFeatureDependency::delete_me(&mut comp, id, "dep1"));
        assert!(CustomFeatureDependency::delete_me(&mut comp, id, "dep3"));
        let deps = CustomFeatures::new(&comp).item(0).unwrap().dependencies();
        assert_eq!(deps.count(), 1);
        assert_eq!(deps.item(0).unwrap().id(), Some("dep2"));
    }

    #[test]
    fn per_feature_surfaces_on_direct_feature() {
        // §6.3: a direct feature carries no state — the surfaces read empty
        // and the mutators are accepted (§24.7 lists no direct-design site
        // for the family).
        let mut comp = Component::new_direct();
        let d = def("acme.GearTest29", "Gear");
        let id = add_custom(&mut comp, Some(&CustomFeatures::create_input(d))).unwrap();
        assert_eq!(
            CustomFeatures::new(&comp)
                .item(0)
                .unwrap()
                .dependencies()
                .count(),
            0
        );
        assert_eq!(
            CustomFeatures::new(&comp)
                .item(0)
                .unwrap()
                .parameters()
                .count(),
            0
        );
        assert_eq!(
            CustomFeatures::new(&comp)
                .item(0)
                .unwrap()
                .custom_named_values()
                .count(),
            0
        );
        assert!(
            CustomFeatureDependencies::add(
                &mut comp,
                id,
                Some("dep1"),
                Some(CustomDependencyEntity::BRepBody(BodyId::new(1)))
            )
            .is_ok()
        );
        assert_eq!(
            CustomFeatures::new(&comp)
                .item(0)
                .unwrap()
                .dependencies()
                .count(),
            0
        );
        // remove reports false: the id does not exist (§22.8).
        assert!(!CustomNamedValues::remove(&mut comp, id, Some("a")).unwrap());
    }

    #[test]
    fn parameter_surface_reads_specs() {
        // §22.7: the collection reads the stored custom-parameter specs; the
        // view carries id, isVisible (default true) and parentCustomFeature.
        let (comp, id) = feature_with_specs("acme.GearTest30");
        let params = CustomFeatures::new(&comp).item(0).unwrap().parameters();
        assert_eq!(params.count(), 1);
        let param = params.item(0).unwrap();
        assert_eq!(param.id(), Some("p1"));
        assert!(param.is_visible());
        assert_eq!(param.parent_custom_feature().id(), id);
    }

    #[test]
    fn parameter_item_out_of_range_and_unknown_id() {
        // §22.7/§24.7: index out of range and unknown id fail code 3.
        let (comp, _id) = feature_with_specs("acme.GearTest31");
        let params = CustomFeatures::new(&comp).item(0).unwrap().parameters();
        let err = params.item(1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::BadIndex));
        assert!(params.item_by_id("p1").is_ok());
        let err = params.item_by_id("nope").unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::InvalidArgument("id")));
    }

    #[test]
    fn parameter_set_is_visible() {
        // §22.7: the setter is always true (§24.7 lists only the
        // request-failure site, CF-182) and is not a value change, so it does
        // not mark a recompute.
        let (mut comp, id) = feature_with_specs("acme.GearTest32");
        assert!(!comp.feature(id).unwrap().recompute_pending());
        assert!(CustomFeatureParameter::set_is_visible(
            &mut comp, id, 0, false
        ));
        assert!(
            !CustomFeatures::new(&comp)
                .item(0)
                .unwrap()
                .parameters()
                .item(0)
                .unwrap()
                .is_visible()
        );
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
        assert!(!comp.feature(id).unwrap().recompute_pending());
    }

    #[test]
    fn named_values_add_value_existing_remove() {
        // §22.8: addOrSetValue inserts or overwrites; isExistingValue and
        // value read back; remove reports false for a missing id; null id or
        // value fails code 3 (§24.7).
        let (mut comp, id) = feature_with_specs("acme.GearTest33");
        assert_eq!(
            CustomFeatures::new(&comp)
                .item(0)
                .unwrap()
                .custom_named_values()
                .count(),
            0
        );
        assert!(CustomNamedValues::add_or_set_value(&mut comp, id, Some("a"), Some("1")).unwrap());
        let nv = CustomFeatures::new(&comp)
            .item(0)
            .unwrap()
            .custom_named_values();
        assert!(nv.is_existing_value(Some("a")).unwrap());
        assert_eq!(nv.value(Some("a")).unwrap(), "1");
        // Overwrite keeps one entry.
        assert!(CustomNamedValues::add_or_set_value(&mut comp, id, Some("a"), Some("2")).unwrap());
        let nv = CustomFeatures::new(&comp)
            .item(0)
            .unwrap()
            .custom_named_values();
        assert_eq!(nv.value(Some("a")).unwrap(), "2");
        assert_eq!(nv.count(), 1);
        // remove: true when present, false when missing.
        assert!(CustomNamedValues::remove(&mut comp, id, Some("a")).unwrap());
        assert!(!CustomNamedValues::remove(&mut comp, id, Some("a")).unwrap());
        assert_eq!(
            CustomFeatures::new(&comp)
                .item(0)
                .unwrap()
                .custom_named_values()
                .count(),
            0
        );
        // Nulls: code 3.
        assert!(matches!(
            CustomNamedValues::add_or_set_value(&mut comp, id, None, Some("1")),
            Err(FeatureError::NullArgument("id"))
        ));
        assert!(matches!(
            CustomNamedValues::add_or_set_value(&mut comp, id, Some("b"), None),
            Err(FeatureError::NullArgument("value"))
        ));
        let nv = CustomFeatures::new(&comp)
            .item(0)
            .unwrap()
            .custom_named_values();
        assert!(matches!(
            nv.value(None),
            Err(FeatureError::NullArgument("id"))
        ));
        assert!(matches!(
            nv.is_existing_value(None),
            Err(FeatureError::NullArgument("id"))
        ));
        assert!(matches!(
            CustomNamedValues::remove(&mut comp, id, None),
            Err(FeatureError::NullArgument("id"))
        ));
    }

    #[test]
    fn named_values_id_by_index_byte_order() {
        // U-CU1 (resolved): the index order is the ascending byte order of
        // the id — inserting b then a puts a at index 0; uppercase sorts
        // before lowercase. Out of range fails code 3 (settled from
        // the modeling-layer behaviour).
        let (mut comp, id) = feature_with_specs("acme.GearTest34");
        assert!(CustomNamedValues::add_or_set_value(&mut comp, id, Some("b"), Some("1")).unwrap());
        assert!(CustomNamedValues::add_or_set_value(&mut comp, id, Some("a"), Some("2")).unwrap());
        assert!(
            CustomNamedValues::add_or_set_value(&mut comp, id, Some("Zed"), Some("3")).unwrap()
        );
        let nv = CustomFeatures::new(&comp)
            .item(0)
            .unwrap()
            .custom_named_values();
        assert_eq!(nv.count(), 3);
        assert_eq!(nv.id_by_index(0).unwrap(), "Zed");
        assert_eq!(nv.id_by_index(1).unwrap(), "a");
        assert_eq!(nv.id_by_index(2).unwrap(), "b");
        // Out of range: code 3.
        let err = nv.id_by_index(3).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::BadIndex));
    }

    #[test]
    fn named_values_missing_reads_empty_string() {
        // §22.8: value(id) is the empty string for a missing id; an empty
        // stored value looks the same — isExistingValue tells them apart.
        let (mut comp, id) = feature_with_specs("acme.GearTest35");
        assert!(CustomNamedValues::add_or_set_value(&mut comp, id, Some("e"), Some("")).unwrap());
        let nv = CustomFeatures::new(&comp)
            .item(0)
            .unwrap()
            .custom_named_values();
        assert_eq!(nv.value(Some("missing")).unwrap(), "");
        assert!(!nv.is_existing_value(Some("missing")).unwrap());
        assert_eq!(nv.value(Some("e")).unwrap(), "");
        assert!(nv.is_existing_value(Some("e")).unwrap());
    }

    #[test]
    fn named_values_do_not_mark_recompute() {
        // §22.8: the original never interprets the values — the storage is
        // pure; changes do not mark a recompute (contrast §22.6's dependency
        // changes).
        let (mut comp, id) = feature_with_specs("acme.GearTest36");
        assert!(!comp.feature(id).unwrap().recompute_pending());
        assert!(CustomNamedValues::add_or_set_value(&mut comp, id, Some("a"), Some("1")).unwrap());
        assert!(!comp.feature(id).unwrap().recompute_pending());
        assert!(CustomNamedValues::remove(&mut comp, id, Some("a")).unwrap());
        assert!(!comp.feature(id).unwrap().recompute_pending());
    }

    // -----------------------------------------------------------------------
    // The compute-time dispatch (§22.9)
    // -----------------------------------------------------------------------

    /// What a recording handler does after recording the status it sees.
    #[derive(Debug, Clone, Copy)]
    enum DispatchAction {
        None,
        Warn,
        Error,
    }

    /// The `(feature index, status)` pairs the recording handlers saw.
    type DispatchLog = Arc<Mutex<Vec<(u64, u8)>>>;

    /// A handler that records `(feature index, status)` per dispatch and then
    /// optionally escalates the shared status (§23.1: add errors or warnings).
    #[derive(Debug)]
    struct RecordingHandler {
        log: Arc<Mutex<Vec<(u64, u8)>>>,
        action: DispatchAction,
    }

    impl RecordingHandler {
        fn new(log: Arc<Mutex<Vec<(u64, u8)>>>, action: DispatchAction) -> Arc<Self> {
            Arc::new(Self { log, action })
        }
    }

    impl CustomFeatureEventHandler for RecordingHandler {
        fn notify(&self, args: &CustomFeatureEventArgs) {
            self.log
                .lock()
                .expect("the dispatch log is not poisoned")
                .push((args.custom_feature_id().index(), args.compute_status()));
            match self.action {
                DispatchAction::None => {}
                DispatchAction::Warn => args.add_warning(),
                DispatchAction::Error => args.add_error(),
            }
        }
    }

    #[test]
    fn dispatch_feeds_handlers_in_add_order() {
        on_ui_thread(|| {
            // §22.9: a registered definition passes the feature and the status by
            // reference to every handler in add order; §23.1: the handlers feed
            // the same status — a later handler sees an earlier one's escalation.
            let log = Arc::new(Mutex::new(Vec::new()));
            let first = RecordingHandler::new(log.clone(), DispatchAction::None);
            let second = RecordingHandler::new(log.clone(), DispatchAction::Warn);
            let third = RecordingHandler::new(log.clone(), DispatchAction::None);

            let d = def("acme.DispatchOrder1", "Order");
            d.custom_feature_compute().add(first);
            d.custom_feature_compute().add(second);
            d.custom_feature_compute().add(third);

            let (mut comp, id) = feature_with_specs("acme.DispatchOrder1");
            // §22.9: the dispatch runs on the UI thread (the host marks it).
            let status = dispatch_custom_compute(&mut comp, id).unwrap();

            // The first two handlers saw the initial status 0; the third saw the
            // second's warning (the shared status reference).
            assert_eq!(
                *log.lock().unwrap(),
                vec![
                    (id.index(), COMPUTE_STATUS_OK),
                    (id.index(), COMPUTE_STATUS_OK),
                    (id.index(), COMPUTE_STATUS_WARNING)
                ]
            );
            assert_eq!(status, COMPUTE_STATUS_WARNING);
            assert_eq!(
                comp.feature(id).unwrap().health_state(),
                FeatureHealthState::WarningFeatureHealthState
            );
        });
    }

    #[test]
    fn dispatch_error_status_maps_to_error_health() {
        on_ui_thread(|| {
            // §24.5: the internal severity becomes 3 on error and the conversion
            // maps it to the public Error; an error wins over a warning (§22.9's
            // internal value 2 is never the public 2).
            let log = Arc::new(Mutex::new(Vec::new()));
            let warn = RecordingHandler::new(log.clone(), DispatchAction::Warn);
            let error = RecordingHandler::new(log.clone(), DispatchAction::Error);

            let d = def("acme.DispatchError1", "Err");
            d.custom_feature_compute().add(warn);
            d.custom_feature_compute().add(error);

            let (mut comp, id) = feature_with_specs("acme.DispatchError1");
            let status = dispatch_custom_compute(&mut comp, id).unwrap();
            assert_eq!(status, COMPUTE_STATUS_ERROR);
            assert_eq!(
                comp.feature(id).unwrap().health_state(),
                FeatureHealthState::ErrorFeatureHealthState
            );
        });
    }

    #[test]
    fn dispatch_warning_after_error_stays_error() {
        on_ui_thread(|| {
            // §24.5: an error wins — a later warning cannot lower the severity.
            let log = Arc::new(Mutex::new(Vec::new()));
            let error = RecordingHandler::new(log.clone(), DispatchAction::Error);
            let warn = RecordingHandler::new(log.clone(), DispatchAction::Warn);

            let d = def("acme.DispatchError2", "Err2");
            d.custom_feature_compute().add(error);
            d.custom_feature_compute().add(warn);

            let (mut comp, id) = feature_with_specs("acme.DispatchError2");
            let status = dispatch_custom_compute(&mut comp, id).unwrap();
            assert_eq!(status, COMPUTE_STATUS_ERROR);
            assert_eq!(
                comp.feature(id).unwrap().health_state(),
                FeatureHealthState::ErrorFeatureHealthState
            );
        });
    }

    #[test]
    fn dispatch_success_leaves_status_untouched() {
        on_ui_thread(|| {
            // §23.1: "Leave the status untouched on success." A registered
            // definition without escalating handlers keeps status 0 and the
            // feature's health Healthy.
            let log = Arc::new(Mutex::new(Vec::new()));
            let handler = RecordingHandler::new(log.clone(), DispatchAction::None);
            let d = def("acme.DispatchOk1", "Ok");
            d.custom_feature_compute().add(handler);

            let (mut comp, id) = feature_with_specs("acme.DispatchOk1");
            let status = dispatch_custom_compute(&mut comp, id).unwrap();
            assert_eq!(status, COMPUTE_STATUS_OK);
            assert_eq!(
                comp.feature(id).unwrap().health_state(),
                FeatureHealthState::HealthyFeatureHealthState
            );
            assert_eq!(*log.lock().unwrap(), vec![(id.index(), COMPUTE_STATUS_OK)]);
        });
    }

    #[test]
    fn dispatch_missing_definition_is_warning_not_error() {
        on_ui_thread(|| {
            // §22.9: an absent interface or a failed check dispatches internal
            // status value 2 — and "Do not equate that internal value to a public
            // health enum": the public Warning is 1, the public Error is 2. The
            // missing definition lands on Warning, never Error.
            let (mut comp, id) = feature_with_specs("acme.DispatchMissing1");
            comp.custom_state_mut(id).unwrap().definition_id = "acme.NoSuchDefinition".to_string();
            let status = dispatch_custom_compute(&mut comp, id).unwrap();
            assert_eq!(status, COMPUTE_STATUS_WARNING);
            assert_eq!(
                comp.feature(id).unwrap().health_state(),
                FeatureHealthState::WarningFeatureHealthState
            );
        });
    }

    #[test]
    fn dispatch_stops_when_already_unhealthy() {
        on_ui_thread(|| {
            // §22.9: the status processing "stops if the computable action is
            // already unhealthy": no handler runs and the reported status stays
            // the feature's current one.
            let log = Arc::new(Mutex::new(Vec::new()));
            let handler = RecordingHandler::new(log.clone(), DispatchAction::Error);
            let d = def("acme.DispatchUnhealthy1", "Unhealthy");
            d.custom_feature_compute().add(handler);

            let (mut comp, id) = feature_with_specs("acme.DispatchUnhealthy1");
            comp.feature_mut(id).unwrap().compute_health =
                FeatureHealthState::ErrorFeatureHealthState;

            let status = dispatch_custom_compute(&mut comp, id).unwrap();
            assert_eq!(status, COMPUTE_STATUS_ERROR);
            assert!(
                log.lock().unwrap().is_empty(),
                "an unhealthy action is not dispatched"
            );

            // A Warning health stops the same way, reporting status 2.
            comp.feature_mut(id).unwrap().compute_health =
                FeatureHealthState::WarningFeatureHealthState;
            let status = dispatch_custom_compute(&mut comp, id).unwrap();
            assert_eq!(status, COMPUTE_STATUS_WARNING);
            assert!(log.lock().unwrap().is_empty());
        });
    }

    #[test]
    fn dispatch_without_custom_state_fails_code_2() {
        on_ui_thread(|| {
            // The compute-layer convention (compute_extrude/compute_hole): compute
            // of a feature without its state fails code 2. A foreign handle
            // resolves to no custom state here.
            let (_other, foreign_id) = feature_with_specs("acme.DispatchForeign2");
            let (mut comp, id) = feature_with_specs("acme.DispatchForeign1");
            let err = dispatch_custom_compute(&mut comp, foreign_id).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
            // The component's own feature dispatches.
            assert!(dispatch_custom_compute(&mut comp, id).is_ok());
        });
    }

    #[test]
    fn timeline_evaluation_dispatches_pending_events_and_consumes_the_flag() {
        on_ui_thread(|| {
            // §22.9/§22.6: the dependency edit marks the recompute and the
            // timeline evaluation dispatches the custom compute event for the
            // stale features in timeline order; the flag clears with the
            // compute, so a second evaluation dispatches nothing.
            let log = Arc::new(Mutex::new(Vec::new()));
            let handler = RecordingHandler::new(log.clone(), DispatchAction::None);
            let d = def("acme.TimelineEval1", "Eval");
            d.custom_feature_compute().add(handler);

            let mut comp = Component::new();
            let first =
                add_custom(&mut comp, Some(&CustomFeatures::create_input(d.clone()))).unwrap();
            let second = add_custom(&mut comp, Some(&CustomFeatures::create_input(d))).unwrap();

            // No edit yet: no flag, nothing to dispatch.
            assert!(!comp.feature(first).unwrap().recompute_pending());
            assert!(!comp.feature(second).unwrap().recompute_pending());

            // The dependency edit marks the recompute (§22.6) — on the first
            // feature only.
            CustomFeatureDependencies::add(
                &mut comp,
                first,
                Some("dep2"),
                Some(CustomDependencyEntity::BRepBody(BodyId::new(2))),
            )
            .unwrap();
            assert!(comp.feature(first).unwrap().recompute_pending());
            assert!(!comp.feature(second).unwrap().recompute_pending());

            let dispatched = compute_custom_timeline(&mut comp).unwrap();
            assert_eq!(dispatched, vec![first]);
            assert!(!comp.feature(first).unwrap().recompute_pending());
            assert_eq!(
                *log.lock().unwrap(),
                vec![(first.index(), COMPUTE_STATUS_OK)]
            );

            // The flags cleared: a second evaluation dispatches nothing.
            assert!(compute_custom_timeline(&mut comp).unwrap().is_empty());

            // Both features now carry the flag (a dependency edit marks too) and
            // the evaluation dispatches them in timeline order.
            CustomFeatureDependencies::add(
                &mut comp,
                first,
                Some("dep1"),
                Some(CustomDependencyEntity::BRepBody(BodyId::new(1))),
            )
            .unwrap();
            CustomFeatureDependencies::add(
                &mut comp,
                second,
                Some("dep1"),
                Some(CustomDependencyEntity::BRepBody(BodyId::new(1))),
            )
            .unwrap();
            assert!(comp.feature(first).unwrap().recompute_pending());
            assert!(comp.feature(second).unwrap().recompute_pending());
            let dispatched = compute_custom_timeline(&mut comp).unwrap();
            assert_eq!(dispatched, vec![first, second]);
            assert_eq!(
                *log.lock().unwrap(),
                vec![
                    (first.index(), COMPUTE_STATUS_OK),
                    (first.index(), COMPUTE_STATUS_OK),
                    (second.index(), COMPUTE_STATUS_OK)
                ]
            );
        });
    }

    #[test]
    fn worker_thread_compute_reports_the_parallel_error() {
        // §22.9 UI-thread rule: a compute from a worker (parallel) thread
        // reports API_ERROR_PARALLEL instead of running the add-in
        // callback; no handler runs and no flag is consumed.
        let log = Arc::new(Mutex::new(Vec::new()));
        let handler = RecordingHandler::new(log.clone(), DispatchAction::None);
        let d = def("acme.TimelineWorker1", "Worker");
        d.custom_feature_compute().add(handler);

        let mut comp = Component::new();
        let id = add_custom(&mut comp, Some(&CustomFeatures::create_input(d))).unwrap();
        CustomFeatureDependencies::add(
            &mut comp,
            id,
            Some("dep1"),
            Some(CustomDependencyEntity::BRepBody(BodyId::new(1))),
        )
        .unwrap();
        assert!(comp.feature(id).unwrap().recompute_pending());

        // The host holds the UI-thread identity; this test thread and a
        // spawned worker are parallel compute contexts and neither can claim
        // the identity for itself.
        on_ui_thread(|| assert!(is_ui_thread()));
        assert!(!claim_ui_thread());
        assert!(!is_ui_thread());
        let worker = std::thread::scope(|scope| {
            let handle = scope.spawn(|| {
                let claimed = claim_ui_thread();
                let ui = is_ui_thread();
                let path_err = compute_custom_timeline(&mut comp).unwrap_err();
                let dispatch_err = dispatch_custom_compute(&mut comp, id).unwrap_err();
                let recompute_err = comp.recompute().unwrap_err();
                (claimed, ui, path_err, dispatch_err, recompute_err)
            });
            handle.join().unwrap()
        });
        let (claimed, ui, path_err, dispatch_err, recompute_err) = worker;
        assert!(!claimed, "a worker cannot claim the UI thread");
        assert!(!ui);
        assert!(matches!(
            path_err,
            FeatureError::RequestFailed("API_ERROR_PARALLEL")
        ));
        assert_eq!(path_err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(
            dispatch_err,
            FeatureError::RequestFailed("API_ERROR_PARALLEL")
        ));
        assert!(matches!(
            recompute_err,
            FeatureError::RequestFailed("API_ERROR_PARALLEL")
        ));
        assert!(
            log.lock().unwrap().is_empty(),
            "no handler runs on a worker"
        );
        assert!(comp.feature(id).unwrap().recompute_pending());

        // A roll on a worker moves the marker but runs no add-in callback:
        // the flag stays for the UI thread's evaluation.
        comp.set_timeline_marker(None);
        assert!(log.lock().unwrap().is_empty());
        assert!(comp.feature(id).unwrap().recompute_pending());

        // The UI thread computes the same component.
        let (comp, dispatched) = on_ui_thread(move || {
            let dispatched = comp.recompute().unwrap();
            (comp, dispatched)
        });
        assert_eq!(dispatched, vec![id]);
        assert!(!comp.feature(id).unwrap().recompute_pending());
        assert_eq!(*log.lock().unwrap(), vec![(id.index(), COMPUTE_STATUS_OK)]);
    }

    /// Two custom features of one definition, both carrying a pending
    /// recompute (a dependency edit marks each), and the dispatch log.
    fn two_pending_custom_features(
        definition_id: &str,
    ) -> (Component, FeatureId, FeatureId, DispatchLog) {
        let log = Arc::new(Mutex::new(Vec::new()));
        let handler = RecordingHandler::new(log.clone(), DispatchAction::None);
        let d = def(definition_id, "Pending");
        d.custom_feature_compute().add(handler);
        let mut comp = Component::new();
        let first = add_custom(&mut comp, Some(&CustomFeatures::create_input(d.clone()))).unwrap();
        let second = add_custom(&mut comp, Some(&CustomFeatures::create_input(d))).unwrap();
        for id in [first, second] {
            CustomFeatureDependencies::add(
                &mut comp,
                id,
                Some("dep1"),
                Some(CustomDependencyEntity::BRepBody(BodyId::new(1))),
            )
            .unwrap();
            assert!(comp.feature(id).unwrap().recompute_pending());
        }
        (comp, first, second, log)
    }

    #[test]
    fn timeline_evaluation_skips_suppressed_and_rolled_back_features() {
        // §3.1/§1.6: a suppressed feature is excluded from compute and a
        // feature at or after the marker is rolled back. The pass runs
        // neither one's add-in callbacks and leaves both flags set.
        let (mut comp, first, second, log) = two_pending_custom_features("acme.TimelineSkip1");
        comp.set_suppressed(first, true).unwrap();
        comp.roll_to(second).unwrap();
        let (comp, dispatched) = on_ui_thread(move || {
            let dispatched = compute_custom_timeline(&mut comp).unwrap();
            (comp, dispatched)
        });
        assert!(dispatched.is_empty());
        assert!(log.lock().unwrap().is_empty());
        assert!(comp.feature(first).unwrap().recompute_pending());
        assert!(comp.feature(second).unwrap().recompute_pending());
    }

    #[test]
    fn roll_and_suppression_changes_run_the_timeline_evaluation() {
        // The component's own marker moves and suppression changes are
        // timeline evaluations: on the UI thread each dispatches the pending
        // custom features the timeline now computes, in timeline order.
        let (mut comp, first, second, log) = two_pending_custom_features("acme.TimelineRoll1");
        // On a worker the suppression and the roll run no callback.
        comp.set_suppressed(first, true).unwrap();
        comp.roll_to(second).unwrap();
        assert!(log.lock().unwrap().is_empty());
        on_ui_thread(move || {
            let mut comp = comp;
            // Evaluating with the first suppressed and the marker before the
            // second computes neither.
            assert!(comp.recompute().unwrap().is_empty());
            comp.roll_to(second).unwrap();
            assert!(comp.feature(first).unwrap().recompute_pending());
            assert!(comp.feature(second).unwrap().recompute_pending());
            // Unsuppressing the first computes it (it sits before the marker).
            comp.set_suppressed(first, false).unwrap();
            assert!(!comp.feature(first).unwrap().recompute_pending());
            assert!(comp.feature(second).unwrap().recompute_pending());
            // Rolling forward to the end computes the second.
            comp.set_timeline_marker(None);
            assert!(!comp.feature(second).unwrap().recompute_pending());
        });
        assert_eq!(
            *log.lock().unwrap(),
            vec![
                (first.index(), COMPUTE_STATUS_OK),
                (second.index(), COMPUTE_STATUS_OK)
            ]
        );
    }

    type UiJob = Box<dyn FnOnce() + Send>;

    /// Runs `job` on the process's UI thread: one long-lived test thread that
    /// claims the UI-thread identity before any test can (the host's role),
    /// so tests running on the harness's own threads stay parallel compute
    /// contexts. A panic inside `job` is re-raised on the calling thread.
    fn on_ui_thread<R: Send + 'static>(job: impl FnOnce() -> R + Send + 'static) -> R {
        static UI: OnceLock<Mutex<std::sync::mpsc::Sender<UiJob>>> = OnceLock::new();
        let sender = UI
            .get_or_init(|| {
                let (tx, rx) = std::sync::mpsc::channel::<UiJob>();
                std::thread::spawn(move || {
                    assert!(claim_ui_thread(), "the test host claims the UI thread");
                    for job in rx {
                        job();
                    }
                });
                Mutex::new(tx)
            })
            .lock()
            .expect("the UI-thread sender is not poisoned")
            .clone();
        let (result_tx, result_rx) = std::sync::mpsc::channel();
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

    #[test]
    fn event_args_status_escalates_only_upward() {
        // §24.5: the internal severity starts at 0, becomes 3 on error,
        // otherwise 2 on warning; the escalators only raise.
        let args = CustomFeatureEventArgs {
            feature: FeatureId(crate::component::ComponentId::NULL, 0),
            status: Cell::new(COMPUTE_STATUS_OK),
        };
        assert_eq!(args.compute_status(), COMPUTE_STATUS_OK);
        args.add_warning();
        assert_eq!(args.compute_status(), COMPUTE_STATUS_WARNING);
        args.add_warning();
        assert_eq!(args.compute_status(), COMPUTE_STATUS_WARNING);
        args.add_error();
        assert_eq!(args.compute_status(), COMPUTE_STATUS_ERROR);
        args.add_warning(); // an error wins
        assert_eq!(args.compute_status(), COMPUTE_STATUS_ERROR);
    }

    #[test]
    fn severity_conversion_maps_internal_status_to_public_health() {
        // §24.5: 0 → Healthy(0), 2 → Warning(1), 3 → Error(2) — the internal
        // 2 never equals the public 2.
        assert_eq!(
            compute_status_to_health(COMPUTE_STATUS_OK),
            FeatureHealthState::HealthyFeatureHealthState
        );
        assert_eq!(
            compute_status_to_health(COMPUTE_STATUS_WARNING),
            FeatureHealthState::WarningFeatureHealthState
        );
        assert_eq!(
            compute_status_to_health(COMPUTE_STATUS_ERROR),
            FeatureHealthState::ErrorFeatureHealthState
        );
    }

    #[test]
    fn a_dependency_body_a_remove_has_removed_is_refused() {
        // §3.5: a body an active Remove has removed is absent from the end of
        // the Remove onward: add, the dependency add and the entity setter
        // refuse it (code 3) and store nothing; rolled back before the Remove
        // it is a dependency again.
        let mut comp = Component::new();
        let gone = CustomDependencyEntity::BRepBody(BodyId::new(9));
        let live = CustomDependencyEntity::BRepBody(BodyId::new(1));
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(BodyId::new(9))),
        )
        .unwrap();
        let d = def("acme.GearTest90", "Gear");
        let mut input = CustomFeatures::create_input(d.clone());
        input.add_dependency(Some("dep1"), Some(gone)).unwrap();
        let err = add_custom(&mut comp, Some(&input)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        let mut ok = CustomFeatures::create_input(d);
        ok.add_dependency(Some("dep1"), Some(live)).unwrap();
        let id = add_custom(&mut comp, Some(&ok)).unwrap();
        // The refused add consumed no name number.
        assert_eq!(comp.feature(id).unwrap().name(), "Gear1");
        let err = CustomFeatureDependencies::add(&mut comp, id, Some("dep2"), Some(gone))
            .map(|_| ())
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err =
            CustomFeatureDependency::set_entity(&mut comp, id, "dep1", Some(gone)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(
            comp.custom_state(id).unwrap().dependencies(),
            &[("dep1".to_owned(), live)]
        );

        comp.roll_to(remove).unwrap();
        assert!(add_custom(&mut comp, Some(&input)).is_ok());
    }
}

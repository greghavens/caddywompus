//! The custom feature family (A–L §22, PREVIEW): add-in-defined timeline
//! **groups** over a range of existing timeline items.
//!
//! This module carries the settled state-layer surface of §22.2: the
//! `CustomFeatureDefinition` registration (the process-wide, mutex-guarded
//! registry the original looks the id up in, `Xl::Fusion::CustomFeatureDefinition::create`
//! `1803a8f70`) and the `customFeatureCompute` event handle (§22.9, §23.1).
//! The collection, input and feature surfaces (§22.3–§22.8) build on the
//! definition handle.
//!
//! Open items (pins in `tests/uncertain_pins.rs`, register in `UNCERTAIN.md`):
//! the icon-folder setter's null semantics (CF-177) and the edit-command-id
//! representation (CF-178). The compute-time dispatch — the UI-thread rule,
//! `API_ERROR_PARALLEL`, `API_DEFINITION_MISSING` and the internal status value
//! 2 (§22.9) — is the compute layer's scope.

use std::collections::HashMap;
use std::sync::{Arc, Mutex, MutexGuard, OnceLock};

use crate::error::FeatureError;
use crate::feature::FeatureId;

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
    /// The icon location: an absolute path or a path relative to the add-in,
    /// holding `16x16.png` and `32x32.png`. `None` is the unset state (the
    /// setter's null semantics are unsettled, CF-177).
    icon_folder: Option<String>,
    /// The id of the add-in's CommandDefinition that runs when the user edits
    /// the feature (§22.2). `None` is the unset state (CF-178).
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
/// mutex-guarded (U-CU3, settled from `FusionXLayer10`). An id that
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

/// `CustomFeatureEventArgs` (§23.1): `customFeature` and `computeStatus`.
/// The state layer carries the feature id only; the compute layer wraps it
/// into the view and supplies the status (the status reference is
/// `Xl::Status::makeReference`, §22.9).
#[derive(Clone, Copy, Debug)]
pub struct CustomFeatureEventArgs {
    feature: FeatureId,
}

impl CustomFeatureEventArgs {
    /// `customFeature() -> CustomFeature` (§23.1) at the state layer: the
    /// grouped feature's id. The view needs the owning component, which the
    /// compute layer supplies at dispatch time.
    #[must_use]
    pub const fn custom_feature_id(&self) -> FeatureId {
        self.feature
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
        let Some(icon_folder) = icon_folder else {
            return Err(FeatureError::NullArgument("iconFolder"));
        };
        if icon_folder.is_empty() {
            return Err(FeatureError::InvalidArgument("iconFolder"));
        }

        registry.insert(
            id.to_owned(),
            DefinitionRecord {
                default_name: default_name.to_owned(),
                icon_folder: Some(icon_folder.to_owned()),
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

    /// `iconFolder() -> string` (§22.2): the icon location (an absolute path
    /// or a path relative to the add-in, holding `16x16.png` and `32x32.png`);
    /// `None` when unset (CF-177).
    #[must_use]
    pub fn icon_folder(&self) -> Option<String> {
        definitions_lock()
            .get(&self.id)
            .and_then(|record| record.icon_folder.clone())
    }

    /// `editCommandId() -> string` (§22.2): the id of the add-in's
    /// CommandDefinition that runs when the user edits the feature. The
    /// original's signature returns a string; the model reports the unset
    /// state as the empty string (CF-178).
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

    /// `iconFolder(value) -> bool` (§22.2): replaces the icon location. No
    /// failure mode is listed for this setter (§24.7 lists none); the null
    /// semantics are unsettled — the model treats a null value as clearing
    /// the stored folder (CF-177).
    pub fn set_icon_folder(&self, value: Option<&str>) -> bool {
        if let Some(record) = definitions_lock().get_mut(&self.id) {
            record.icon_folder = value.map(str::to_owned);
        }
        true
    }

    /// `editCommandId(value) -> bool` (§22.2): sets the add-in command id. No
    /// failure mode is listed (§24.7 lists none); a null value stores the
    /// unset state (CF-178).
    pub fn set_edit_command_id(&self, value: Option<&str>) -> bool {
        if let Some(record) = definitions_lock().get_mut(&self.id) {
            record.edit_command_id = value.map(str::to_owned);
        }
        true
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
        let def = CustomFeatureDefinition::create("acme.GearTest1", "Gear", "/icons/gear").unwrap();
        assert_eq!(def.id(), "acme.GearTest1");
        assert_eq!(def.default_name(), "Gear");
        assert_eq!(def.icon_folder().as_deref(), Some("/icons/gear"));
        // The edit command id starts unset (CF-178).
        assert_eq!(def.edit_command_id(), "");
    }

    #[test]
    fn create_null_id_fails_code_3() {
        // §24.7: a null id fails with code 3 (§22.2, U-CU3).
        let err =
            CustomFeatureDefinition::create_raw(None, Some("Gear"), Some("/icons")).unwrap_err();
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
            CustomFeatureDefinition::create_raw(Some("acme.GearTest3"), Some(""), Some("/icons"))
                .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("defaultName")));

        let def = CustomFeatureDefinition::create("acme.GearTest3", "Retry", "/icons").unwrap();
        assert_eq!(def.default_name(), "Retry");
    }

    #[test]
    fn existing_id_returns_unchanged() {
        // §22.2 (U-CU3): an existing id is returned unchanged — the second
        // call's default name and icon folder are not applied, and no error
        // is recorded.
        let first = CustomFeatureDefinition::create("acme.GearTest4", "First", "/one").unwrap();
        let second = CustomFeatureDefinition::create("acme.GearTest4", "Second", "/two").unwrap();
        assert_eq!(first, second);
        assert_eq!(second.default_name(), "First");
        assert_eq!(second.icon_folder().as_deref(), Some("/one"));
    }

    #[test]
    fn default_name_setter_null_fails_code_3() {
        // §24.7: the `defaultName` setter null. An empty value is not
        // listed and stores as given.
        let def = CustomFeatureDefinition::create("acme.GearTest5", "Gear", "/icons").unwrap();
        let err = def.set_default_name(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        def.set_default_name(Some("Cog")).unwrap();
        assert_eq!(def.default_name(), "Cog");
        def.set_default_name(Some("")).unwrap();
        assert_eq!(def.default_name(), "");
    }

    #[test]
    fn icon_folder_and_edit_command_setters() {
        // The setters succeed with no failure mode listed (§24.7); null
        // semantics are the unsettled CF-177/CF-178 model.
        let def = CustomFeatureDefinition::create("acme.GearTest6", "Gear", "/icons").unwrap();
        assert!(def.set_icon_folder(Some("/new/icons")));
        assert_eq!(def.icon_folder().as_deref(), Some("/new/icons"));
        assert!(def.set_icon_folder(None));
        assert_eq!(def.icon_folder(), None);

        assert!(def.set_edit_command_id(Some("acme.GearEdit")));
        assert_eq!(def.edit_command_id(), "acme.GearEdit");
        assert!(def.set_edit_command_id(None));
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
        let def = CustomFeatureDefinition::create("acme.GearTest7", "Gear", "/icons").unwrap();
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
}

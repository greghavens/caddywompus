//! The custom feature family (A–L §22, PREVIEW): add-in-defined timeline
//! **groups** over a range of existing timeline items.
//!
//! This module carries the settled state-layer surface of §22: the
//! `CustomFeatureDefinition` registration (the process-wide, mutex-guarded
//! registry the original looks the id up in, `Xl::Fusion::CustomFeatureDefinition::create`
//! `1803a8f70`), the `customFeatureCompute` event handle (§22.9, §23.1), and
//! the collection, input, state and feature surfaces (§22.3–§22.5): the
//! `CustomFeatures` collection with its `createInput` factory and `add`, the
//! `CustomFeatureInput` spec recorder (dependencies, custom parameters,
//! start/end group spec), the `CustomFeatureState` the parametric `add` path
//! stores, and the `CustomFeature` readback (definition resolution, grouped
//! items, regrouping).
//!
//! The `dependencies`, `parameters` and `customNamedValues` surfaces (§22.6
//! –§22.8) build on the stored specs and are the next increment; §22.5's
//! `nativeObject` is the compute layer's and `createForAssemblyContext` the
//! assembly layer's.
//!
//! Open items (pins in `tests/uncertain_pins.rs`, register in `UNCERTAIN.md`):
//! the icon-folder setter's null semantics (CF-177), the edit-command-id
//! representation (CF-178), the mixed start/end pair of
//! `setStartAndEndFeatures` (CF-179) and the instance-naming counter scope
//! (CF-180). The compute-time dispatch — the UI-thread rule,
//! `API_ERROR_PARALLEL`, `API_DEFINITION_MISSING` and the internal status value
//! 2 (§22.9) — is the compute layer's scope.

use std::collections::HashMap;
use std::sync::{Arc, Mutex, MutexGuard, OnceLock};

use cw_topology::{BodyId, EdgeId, FaceId, VertexId};

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{PlaneId, ValueInput};
use crate::extrude::ProfileId;
use crate::feature::{Feature, FeatureClass, FeatureId};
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
/// feature) — are the parameters surface's scope: the state layer stores the
/// spec, and the feature automatically depends on its own custom parameters.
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
/// recorded, and the grouped items. Stored on parametric designs only (§6.3
/// state pattern); a direct design carries no state, so a custom feature
/// created there has no group.
#[derive(Clone, Debug)]
pub struct CustomFeatureState {
    /// The id of the definition the feature was created from (§22.2). The
    /// `definition` getter resolves it against the registry: `None` when the
    /// owning add-in is not loaded (§22.5).
    definition_id: String,
    /// The dependency specs recorded on the input (§22.4 `addDependency`):
    /// `(id, entity)` pairs, the id unique among the feature's dependencies.
    /// The `CustomFeatureDependencies` surface is the next increment's scope.
    dependencies: Vec<(String, CustomDependencyEntity)>,
    /// The custom-parameter specs recorded on the input (§22.4
    /// `addCustomParameter`). The `CustomFeatureParameters` surface and the
    /// owned ModelParameter allocation are the next increment's scope.
    custom_parameters: Vec<CustomParameterSpec>,
    /// The grouped items (§22.4/§22.5), resolved at set time: the live
    /// features from start through end inclusive in timeline order. Empty
    /// when the group is empty — null/null moves every item out of the group
    /// (§22.5).
    group_items: Vec<FeatureId>,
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

/// The recompute flag the group edits set: the child-list update invalidates
/// the timeline representations and the node and dependency maps (§22.5,
/// `DcAPIFeature::setChildren`). Crate-local copy of the loft.rs pattern.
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
/// the grouped items and the regrouping setter. The `dependencies`,
/// `parameters` and `customNamedValues` surfaces (§22.6–§22.8) are the next
/// increment; `nativeObject` is the compute layer's and
/// `createForAssemblyContext` the assembly layer's.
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
    /// from. The original resolves the definition by the feature's stored id
    /// (`1803a6cd0`); the model returns `None` when the id is no longer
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

    // -----------------------------------------------------------------------
    // 7c-2: collection, input, state and feature view
    // -----------------------------------------------------------------------

    /// Registers a definition with the given id and default name.
    fn def(id: &str, default_name: &str) -> CustomFeatureDefinition {
        CustomFeatureDefinition::create(id, default_name, "/icons").unwrap()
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
}

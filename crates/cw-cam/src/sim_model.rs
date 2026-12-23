//! The simulation model of a CAM document: a hidden derived asset that holds the design a CAM
//! document machines, for machine simulation and its idealizations.
//!
//! Every new CAM asset creates one hidden "Simulation Model" asset (asset type
//! `SimModelAssetType`, based on the 3D design asset type). Its root is a
//! [`SimIdealizationModel`]: a component wrapping the model to simulate, named "CAM Component",
//! that cannot be renamed. The component carries three display switches (idealizations,
//! excluded components, suppressed features) and a health status, in a member set whose layout
//! changed over twelve format versions; documents older than the current version run the
//! browser-segment clean-up migrator once after loading.
//!
//! Creation ([`CreateSimModelRequest`]) checks, in order: that the source CAM model exists,
//! that the document exists, that the asset could be created, that the CAM model could be
//! created (which also needs an active unit system), and that the model instance was created.
//! Each failed check ends the request with its own error and nothing is kept.

use crate::error::{CamError, CamResult};

/// Asset type identifier.
pub const ASSET_TYPE_ID: &str = "SimModelAssetType";
/// Asset type label (also the rename text of the component).
pub const ASSET_TYPE_LABEL: &str = "Simulation Model";
/// Base asset type.
pub const BASE_ASSET_TYPE_ID: &str = "Neutron3DAssetType";
/// Add-in identifier owning the asset type.
pub const ADDIN_ID: &str = "SimIdealizations";
/// Name of the simulation-model component.
pub const COMPONENT_NAME: &str = "CAM Component";
/// Current format version of the component's member set.
pub const CURRENT_VERSION: u32 = 12;
/// Migrator run after loading a document older than [`CURRENT_VERSION`].
pub const BROWSER_SEGMENT_MIGRATOR: &str = "SimRemoveBrowserSegmentAssetMigrator";

/// Kind of a persisted member.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MemberKind {
    /// A child segment (or browser segment).
    Segment,
    /// A boolean.
    Bool,
    /// An unsigned 32-bit integer.
    UInt,
    /// A wide string.
    WString,
    /// The model state enumeration (version 0 and 1 only).
    ModelState,
}

/// One persisted member of a member-set version.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Member {
    /// Persisted name.
    pub name: &'static str,
    /// Kind.
    pub kind: MemberKind,
    /// Script/browser name, when the version declares one.
    pub script_name: Option<&'static str>,
}

const fn m(name: &'static str, kind: MemberKind) -> Member {
    Member {
        name,
        kind,
        script_name: None,
    }
}

const fn s(name: &'static str, kind: MemberKind, script: &'static str) -> Member {
    Member {
        name,
        kind,
        script_name: Some(script),
    }
}

/// The member set of a stored version (`1..=CURRENT_VERSION`; the set index is the version
/// minus one). `None` past the current version.
#[must_use]
pub fn member_set(version: u32) -> Option<Vec<Member>> {
    use MemberKind::{Bool, ModelState, Segment, UInt, WString};
    let index = version.checked_sub(1)?;
    Some(match index {
        0 => vec![
            m("SimBodySimpl", Segment),
            m("SimIdealizations", Segment),
            m("eModelState", ModelState),
            m("bShowExcludedComponents", Bool),
            m("bShowSuppressedFEatures", Bool),
        ],
        1 => vec![
            m("SimBodySimpl", Segment),
            m("SimIdealizations", Segment),
            m("eModelState", ModelState),
            m("bShowExcludedComponents", Bool),
            m("bShowSuppressedFEatures", Bool),
            m("SimHealthStatus", UInt),
        ],
        2..=5 => vec![
            m("SimBodySimpl", Segment),
            m("SimIdealizations", Segment),
            m("bShowIdealizations", Bool),
            m("bShowExcludedComponents", Bool),
            m("bShowSuppressedFEatures", Bool),
            m("SimHealthStatus", UInt),
        ],
        6..=8 => vec![
            m("SimBodySimpl", Segment),
            m("SimIdealizations", Segment),
            m("bShowIdealizations", Bool),
            m("bShowExcludedComponents", Bool),
            m("bShowSuppressedFEatures", Bool),
            m("BaseModelFullFileName", WString),
            s("SimHealthStatus", UInt, "simHealthStatus"),
        ],
        9 | 10 => vec![
            s("SimBodySimpl", Segment, "simBodySimpl"),
            s("SimIdealizations", Segment, "simIdealizations"),
            s("bShowIdealizations", Bool, "isShowIdealizations"),
            s("bShowExcludedComponents", Bool, "isShowExcludedComponents"),
            s("bShowSuppressedFEatures", Bool, "isShowSuppressedFeatures"),
            s("SimHealthStatus", UInt, "simHealthStatus"),
        ],
        11 => vec![
            s("SimBodySimpl", Segment, "simBodySimpl"),
            s("SimIdealizations", Segment, "simIdealizations"),
            s("bShowIdealizations", Bool, "isShowIdealizations"),
            s("bShowExcludedComponents", Bool, "isShowExcludedComponents"),
            s("bShowSuppressedFEatures", Bool, "isShowSuppressedFeatures"),
            s("SimHealthStatus", UInt, "simHealthStatus"),
            m("simDerivations", Segment),
        ],
        _ => return None,
    })
}

/// The simulation-model component (`SimIdealizationModel`).
#[derive(Clone, Debug, PartialEq)]
pub struct SimIdealizationModel {
    name: String,
    /// Id of the design component the model wraps.
    pub model: Option<String>,
    /// Show idealizations.
    pub show_idealizations: bool,
    /// Show excluded components.
    pub show_excluded_components: bool,
    /// Show suppressed features.
    pub show_suppressed_features: bool,
    /// Health status.
    pub health_status: u32,
    /// Full file name of the base model (stored by versions 7 to 9 only).
    pub base_model_full_file_name: String,
    /// The version the component was read with (the current version for a new one).
    pub migrating_version: u32,
}

impl Default for SimIdealizationModel {
    fn default() -> Self {
        SimIdealizationModel {
            name: COMPONENT_NAME.to_string(),
            model: None,
            show_idealizations: false,
            show_excluded_components: false,
            show_suppressed_features: false,
            health_status: 0,
            base_model_full_file_name: String::new(),
            migrating_version: CURRENT_VERSION,
        }
    }
}

/// What happens after a stored component has been read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PostMigration {
    /// The asset migrator to run, if any.
    pub asset_migrator: Option<&'static str>,
    /// Whether the migration helper is released.
    pub release_helper: bool,
}

impl SimIdealizationModel {
    /// The component name ("CAM Component").
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Whether the component can be renamed: never.
    #[must_use]
    pub fn can_rename(&self) -> bool {
        false
    }

    /// The text shown instead of the name when a rename is offered.
    #[must_use]
    pub fn rename_text(&self) -> &'static str {
        ASSET_TYPE_LABEL
    }

    /// Renaming is refused.
    ///
    /// # Errors
    /// Always code 3: the simulation-model component cannot be renamed.
    pub fn set_name(&mut self, _name: &str) -> CamResult<()> {
        Err(CamError::bad_call(
            "the simulation model component cannot be renamed",
        ))
    }

    /// The member set the component is written with.
    #[must_use]
    pub fn current_member_set() -> Vec<Member> {
        member_set(CURRENT_VERSION).unwrap_or_default()
    }

    /// Runs after loading: a component stored with an older version runs the browser-segment
    /// migrator once and is brought to the current version.
    pub fn post_migrate(&mut self) -> PostMigration {
        if self.migrating_version >= CURRENT_VERSION {
            return PostMigration {
                asset_migrator: None,
                release_helper: false,
            };
        }
        self.migrating_version = CURRENT_VERSION;
        PostMigration {
            asset_migrator: Some(BROWSER_SEGMENT_MIGRATOR),
            release_helper: true,
        }
    }
}

/// The hidden asset holding a simulation model.
#[derive(Clone, Debug, PartialEq)]
pub struct SimModelAsset {
    /// Asset name (unique in the document).
    pub name: String,
    /// Always hidden.
    pub hidden: bool,
    /// The asset's root component.
    pub model: SimIdealizationModel,
}

/// What the create request needs from the document layer.
pub trait SimModelHost {
    /// Whether the source CAM model exists.
    fn has_cam_model(&self) -> bool;
    /// Whether the request's asset belongs to a document.
    fn has_document(&self) -> bool;
    /// Names of the assets of `ASSET_TYPE_ID` already in the document.
    fn existing_asset_names(&self) -> Vec<String>;
    /// Whether a hidden asset could be created.
    fn can_create_asset(&self) -> bool;
    /// Whether an active unit system is set.
    fn has_active_unit_system(&self) -> bool;
    /// Instantiates the design models into the new component; their component ids. Empty
    /// when no instance could be created.
    fn instantiate_models(&mut self) -> Vec<String>;
}

/// The failures of [`CreateSimModelRequest::execute`], in check order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CreateFailure {
    /// No source CAM model.
    CamModelMissing,
    /// No document.
    DocumentMissing,
    /// The asset could not be created.
    AssetNotCreated,
    /// The CAM model could not be created (also without an active unit system).
    CamModelNotCreated,
    /// No model instance was created.
    ModelInstanceNotCreated,
}

impl CreateFailure {
    /// The error message (our own words).
    #[must_use]
    pub fn message(self) -> &'static str {
        match self {
            CreateFailure::CamModelMissing => "the CAM model is missing",
            CreateFailure::DocumentMissing => "the document is missing",
            CreateFailure::AssetNotCreated => "the simulation model asset could not be created",
            CreateFailure::CamModelNotCreated => "the CAM model could not be created",
            CreateFailure::ModelInstanceNotCreated => "the model instance was not created",
        }
    }
}

/// Creates the simulation-model asset of a CAM asset.
#[derive(Clone, Debug, Default)]
pub struct CreateSimModelRequest {
    asset_name: Option<String>,
    seed: Option<String>,
}

impl CreateSimModelRequest {
    /// Sets the asset name (otherwise the document's next unique name for the type).
    pub fn set_asset_name(&mut self, name: &str) {
        self.asset_name = Some(name.to_string());
    }

    /// Sets the seed of the asset's id generator.
    pub fn set_seed(&mut self, seed: &str) {
        self.seed = Some(seed.to_string());
    }

    /// The seed, if set.
    #[must_use]
    pub fn seed(&self) -> Option<&str> {
        self.seed.as_deref()
    }

    /// Runs the request.
    ///
    /// # Errors
    /// The first failed check.
    pub fn execute(&self, host: &mut dyn SimModelHost) -> Result<SimModelAsset, CreateFailure> {
        if !host.has_cam_model() {
            return Err(CreateFailure::CamModelMissing);
        }
        if !host.has_document() {
            return Err(CreateFailure::DocumentMissing);
        }
        if !host.can_create_asset() {
            return Err(CreateFailure::AssetNotCreated);
        }
        let name = match &self.asset_name {
            Some(n) => n.clone(),
            None => unique_asset_name(&host.existing_asset_names()),
        };
        if !host.has_active_unit_system() {
            return Err(CreateFailure::CamModelNotCreated);
        }
        let models = host.instantiate_models();
        let Some(first) = models.into_iter().next() else {
            return Err(CreateFailure::ModelInstanceNotCreated);
        };
        Ok(SimModelAsset {
            name,
            hidden: true,
            model: SimIdealizationModel {
                model: Some(first),
                ..SimIdealizationModel::default()
            },
        })
    }
}

/// The document's next unique asset name for the type: the type label, then the label
/// followed by ` (1)`, ` (2)`, … while taken.
#[must_use]
pub fn unique_asset_name(existing: &[String]) -> String {
    if !existing.iter().any(|e| e == ASSET_TYPE_LABEL) {
        return ASSET_TYPE_LABEL.to_string();
    }
    (1u32..)
        .map(|k| format!("{ASSET_TYPE_LABEL} ({k})"))
        .find(|n| !existing.contains(n))
        .unwrap_or_else(|| ASSET_TYPE_LABEL.to_string())
}

/// An observer of removed instances.
pub type IdealizationSite = Box<dyn FnMut(&str)>;

/// Observers of idealized entities (`IdealizationEventSource`): told when an idealized
/// component instance is removed.
#[derive(Default)]
pub struct IdealizationEventSource {
    sites: Vec<(u64, IdealizationSite)>,
    next: u64,
}

impl std::fmt::Debug for IdealizationEventSource {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("IdealizationEventSource")
            .field("sites", &self.sites.len())
            .finish()
    }
}

impl IdealizationEventSource {
    /// Subscribes an observer; returns its handle.
    pub fn subscribe(&mut self, site: IdealizationSite) -> u64 {
        self.next += 1;
        self.sites.push((self.next, site));
        self.next
    }

    /// Unsubscribes an observer.
    pub fn unsubscribe(&mut self, handle: u64) {
        self.sites.retain(|(h, _)| *h != handle);
    }

    /// Tells every observer, in subscription order, that an instance was removed.
    pub fn fire_entity_removed(&mut self, instance: &str) {
        for (_, site) in &mut self.sites {
            site(instance);
        }
    }
}

/// One instance under the simulation-model component.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ModelInstance {
    /// Instance id.
    pub id: String,
    /// Asset of the instance's target component, `None` when the target is gone.
    pub target_asset: Option<String>,
}

/// An asset of the same document is about to be deleted: every instance whose target lives in
/// that asset is reported removed, in instance order. Nothing happens for an asset of another
/// document or after the deletion.
pub fn asset_deleting(
    events: &mut IdealizationEventSource,
    same_document: bool,
    before_deletion: bool,
    deleted_asset: &str,
    instances: &[ModelInstance],
) {
    if !same_document || !before_deletion {
        return;
    }
    for i in instances {
        if i.target_asset.as_deref() == Some(deleted_asset) {
            events.fire_entity_removed(&i.id);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;
    use std::rc::Rc;

    struct Host {
        checks: [bool; 4],
        names: Vec<String>,
        models: Vec<String>,
    }

    impl SimModelHost for Host {
        fn has_cam_model(&self) -> bool {
            self.checks[0]
        }
        fn has_document(&self) -> bool {
            self.checks[1]
        }
        fn existing_asset_names(&self) -> Vec<String> {
            self.names.clone()
        }
        fn can_create_asset(&self) -> bool {
            self.checks[2]
        }
        fn has_active_unit_system(&self) -> bool {
            self.checks[3]
        }
        fn instantiate_models(&mut self) -> Vec<String> {
            self.models.clone()
        }
    }

    #[test]
    fn create_checks_run_in_order() {
        let r = CreateSimModelRequest::default();
        let mut h = Host {
            checks: [false, false, false, false],
            names: vec![],
            models: vec![],
        };
        assert_eq!(r.execute(&mut h), Err(CreateFailure::CamModelMissing));
        h.checks[0] = true;
        assert_eq!(r.execute(&mut h), Err(CreateFailure::DocumentMissing));
        h.checks[1] = true;
        assert_eq!(r.execute(&mut h), Err(CreateFailure::AssetNotCreated));
        h.checks[2] = true;
        assert_eq!(r.execute(&mut h), Err(CreateFailure::CamModelNotCreated));
        h.checks[3] = true;
        assert_eq!(
            r.execute(&mut h),
            Err(CreateFailure::ModelInstanceNotCreated)
        );
        h.models = vec!["c1".into()];
        h.names = vec![ASSET_TYPE_LABEL.into()];
        let a = r.execute(&mut h).unwrap();
        assert!(a.hidden);
        assert_eq!(a.name, "Simulation Model (1)");
        assert_eq!(a.model.name(), COMPONENT_NAME);
        assert_eq!(a.model.migrating_version, CURRENT_VERSION);
    }

    #[test]
    fn component_cannot_be_renamed() {
        let mut c = SimIdealizationModel::default();
        assert!(!c.can_rename());
        assert!(c.set_name("x").is_err());
        assert_eq!(c.name(), "CAM Component");
        assert_eq!(c.rename_text(), "Simulation Model");
    }

    #[test]
    fn member_sets_and_migration() {
        assert_eq!(member_set(0), None);
        assert_eq!(member_set(13), None);
        assert_eq!(member_set(1).unwrap()[2].name, "eModelState");
        assert!(
            member_set(8)
                .unwrap()
                .iter()
                .any(|m| m.name == "BaseModelFullFileName")
        );
        let cur = SimIdealizationModel::current_member_set();
        assert_eq!(cur.last().unwrap().name, "simDerivations");
        assert_eq!(cur[2].script_name, Some("isShowIdealizations"));
        let mut c = SimIdealizationModel {
            migrating_version: 9,
            ..SimIdealizationModel::default()
        };
        assert_eq!(
            c.post_migrate().asset_migrator,
            Some(BROWSER_SEGMENT_MIGRATOR)
        );
        assert_eq!(c.migrating_version, CURRENT_VERSION);
        assert_eq!(c.post_migrate().asset_migrator, None);
    }

    #[test]
    fn deleting_an_asset_reports_its_instances() {
        let seen = Rc::new(RefCell::new(Vec::new()));
        let mut ev = IdealizationEventSource::default();
        let s2 = seen.clone();
        let h = ev.subscribe(Box::new(move |i| s2.borrow_mut().push(i.to_string())));
        let inst = vec![
            ModelInstance {
                id: "i1".into(),
                target_asset: Some("A".into()),
            },
            ModelInstance {
                id: "i2".into(),
                target_asset: Some("B".into()),
            },
            ModelInstance {
                id: "i3".into(),
                target_asset: Some("A".into()),
            },
        ];
        asset_deleting(&mut ev, true, true, "A", &inst);
        asset_deleting(&mut ev, false, true, "A", &inst);
        asset_deleting(&mut ev, true, false, "A", &inst);
        assert_eq!(*seen.borrow(), ["i1", "i3"]);
        ev.unsubscribe(h);
        asset_deleting(&mut ev, true, true, "B", &inst);
        assert_eq!(seen.borrow().len(), 2);
    }
}

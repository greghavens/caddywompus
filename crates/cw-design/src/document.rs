//! The design document: local persistence in the native `.c3d` container and export to
//! and import from `.f3d` archives (design-structure.md §4.1; the container is specified
//! in `DESIGN_C3D`).
//!
//! A design is stored as three container sections:
//!
//! * `design/meta`: the format tag, the format version and the seed of the history;
//! * `design/journal`: the committed transactions, oldest first;
//! * `design/state`: a structural snapshot of the design after the history ([`Snapshot`]).
//!
//! Loading replays the history from the seed and compares the result with the stored
//! snapshot; a mismatch means the file and this build disagree about what the history
//! produces, and the load fails with code 2 rather than open a different design. Every
//! save is one commit of the container, so earlier versions stay readable
//! ([`Document::open_version`]).
//!
//! An `.f3d` export is a caddywompus-only archive in the current archive grammar
//! (document manifest, properties, the active sub-asset with its manifest and a design
//! segment) whose design segment holds one record naming a blob part; the blob part
//! carries the same three sections as one JSON object. Import reads that part back. The
//! reference application does not open the design: the record's type and root name are
//! this format's own, so the reference drops the record and its blob part. Writing the
//! reference's own record model is the archive writer's work, not this module's.

use std::borrow::Cow;
use std::collections::hash_map::RandomState;
use std::hash::{BuildHasher, Hasher};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};

use cw_c3d::Container;
use cw_c3d::place::{Allowed, Consent, PlaceError, place};
use cw_f3d::manifest::{DESIGN_SEGMENT_TYPE, FORMAT_CONSTANT_2707, segment_folder};
use cw_f3d::meta::BUILD_VERSION_2707;
use cw_f3d::{
    BlobName, Design as F3dDesign, F3dDocument, Manifest, MetaHeader, ModuleVersions, Properties,
    RecordData, SaveOptions, Segment, SubAssetManifest, TypeEntry,
};
use serde::{Deserialize, Serialize};

use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::events::DesignEvent;
use crate::journal::{Seed, Transaction};
use crate::types::{DesignIntent, DesignType, EntryKind, HealthState};

/// The section of the format tag, version and seed.
pub const META_SECTION: &str = "design/meta";
/// The section of the history.
pub const JOURNAL_SECTION: &str = "design/journal";
/// The section of the structural snapshot.
pub const STATE_SECTION: &str = "design/state";
const MANUFACTURING_SECTION: &str = "manufacturing/state";
const SIMULATION_SECTION: &str = "simulation/state";
/// The format tag.
pub const FORMAT_TAG: &str = "caddywompus-design";
/// The format version this build writes and reads.
pub const FORMAT_VERSION: u32 = 1;

/// The active sub-asset folder of an export.
const ACTIVE_FOLDER: &str = "FusionAssetName[Active]";
/// The blob folder of the design payload in an export.
const PAYLOAD_FOLDER: &str = "CaddywompusDesign.BlobParts";
/// The blob file-name prefix and extension of the design payload.
const PAYLOAD_PREFIX: &str = "CWDESIGN";
const PAYLOAD_EXTENSION: &str = "json";
/// The record type of the payload reference (an identifier of this format, unknown to
/// the reference application).
const PAYLOAD_TYPE_ID: &str = "4F1C9A62-7B3E-4D85-A0C2-6E19B7D3F508";
/// The root name of the payload record (no root name of the reference application).
const PAYLOAD_ROOT: &str = "CaddywompusDesign";
/// The build stamp of the current archive grammar: a fixed placeholder in the document
/// manifest and every stream header.
const EXPORT_BUILD_STAMP: u32 = 1234;
/// The trailing name of a document manifest written by an export.
const EXPORT_TRAILING_NAME: &str = "NA_EXPORT";

/// The `design/meta` section.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
struct Meta {
    format: String,
    version: u32,
    seed: Seed,
    /// The root component's persistent id.
    #[serde(default)]
    root_id: Option<String>,
}

/// One timeline node of a [`Snapshot`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SnapshotEntry {
    /// The node's kind as text.
    pub kind: String,
    /// Its name.
    pub name: String,
    /// Whether it is suppressed.
    pub suppressed: bool,
    /// Whether the marker rolls it back.
    pub rolled_back: bool,
    /// Its health.
    pub health: String,
}

/// One parameter of a [`Snapshot`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SnapshotParameter {
    /// The name.
    pub name: String,
    /// The unit text.
    pub unit: String,
    /// The expression.
    pub expression: String,
    /// The comment.
    pub comment: String,
    /// The favourite flag.
    pub favorite: bool,
    /// The role of a model parameter.
    pub role: Option<String>,
    /// The parameter-counter number its name allocation consumed.
    pub number: u64,
}

/// The structural summary of a design: what a reload must reproduce.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Snapshot {
    /// Direct or parametric.
    pub design_type: DesignType,
    /// The design intent.
    pub intent: DesignIntent,
    /// The unit system (API value).
    pub unit_system: i32,
    /// The distance display unit (API value).
    pub distance_units: i32,
    /// The mass display unit (API value).
    pub mass_units: i32,
    /// The timeline nodes in timeline order.
    pub entries: Vec<SnapshotEntry>,
    /// The marker position in timeline items.
    pub marker_position: usize,
    /// The parameters in creation order.
    pub parameters: Vec<SnapshotParameter>,
    /// The occurrence names.
    pub occurrences: Vec<String>,
}

fn kind_text(kind: EntryKind) -> String {
    match kind {
        EntryKind::Feature(c) => format!("Feature:{}", c.default_name()),
        EntryKind::Sketch => "Sketch".into(),
        EntryKind::Occurrence => "Occurrence".into(),
        EntryKind::Snapshot => "Snapshot".into(),
        EntryKind::Group => "Group".into(),
        EntryKind::Ground => "Ground".into(),
        EntryKind::Construction(k) => format!("Construction:{k:?}"),
        EntryKind::UserCoordinateSystem => "UserCoordinateSystem".into(),
        EntryKind::Assembly(k) => format!("Assembly:{k:?}"),
    }
}

fn health_text(h: HealthState) -> String {
    format!("{h:?}")
}

impl Snapshot {
    /// The snapshot of a design.
    #[must_use]
    pub fn of(design: &Design) -> Self {
        let entries = design
            .entries()
            .into_iter()
            .map(|k| SnapshotEntry {
                kind: design.entry_kind(k).map(kind_text).unwrap_or_default(),
                name: design.entry_name(k).unwrap_or_default(),
                suppressed: design.is_suppressed(k).unwrap_or(false),
                rolled_back: design.is_rolled_back(k).unwrap_or(false),
                health: design.health_state(k).map(health_text).unwrap_or_default(),
            })
            .collect();
        let parameters = design
            .all_parameters()
            .into_iter()
            .map(|p| SnapshotParameter {
                name: design.parameter_name(p).unwrap_or_default(),
                unit: design.parameter_unit(p).unwrap_or_default(),
                expression: design.parameter_expression(p).unwrap_or_default(),
                comment: design.parameter_comment(p).unwrap_or_default(),
                favorite: design.parameter_is_favorite(p).unwrap_or(false),
                role: design.parameter_role(p).unwrap_or(None),
                number: design.parameter_number(p).unwrap_or(0),
            })
            .collect();
        Self {
            design_type: design.design_type(),
            intent: design.design_intent(),
            unit_system: design.unit_system().api_value(),
            distance_units: design.distance_display_units() as i32,
            mass_units: design.mass_display_units() as i32,
            entries,
            marker_position: design.marker_position().unwrap_or(0),
            parameters,
            occurrences: design
                .occurrences()
                .into_iter()
                .map(|o| design.occurrence_name(o).unwrap_or_default())
                .collect(),
        }
    }
}

/// The three sections of a stored design.
#[derive(Debug)]
struct Payload {
    meta: Vec<u8>,
    journal: Vec<u8>,
    state: Vec<u8>,
}

/// The JSON object of an export's blob part.
#[derive(Serialize, Deserialize)]
struct ExportPayload {
    meta: Meta,
    journal: Vec<Transaction>,
    state: Snapshot,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    manufacturing: Option<Vec<u8>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    simulation: Option<Vec<u8>>,
}

fn json_error(what: &str, e: &serde_json::Error) -> DesignError {
    DesignError::internal(format!("the {what} cannot be read: {e}"))
}

fn to_json<T: Serialize>(value: &T) -> DesignResult<Vec<u8>> {
    serde_json::to_vec(value)
        .map_err(|e| DesignError::internal(format!("cannot encode the design: {e}")))
}

fn encode(design: &Design) -> DesignResult<Payload> {
    let meta = Meta {
        format: FORMAT_TAG.into(),
        version: FORMAT_VERSION,
        seed: *design.seed(),
        root_id: Some(design.root_id()),
    };
    Ok(Payload {
        meta: to_json(&meta)?,
        journal: to_json(&design.history())?,
        state: to_json(&Snapshot::of(design))?,
    })
}

/// Rebuilds a design from its sections and checks it against the stored snapshot.
fn decode(meta: &[u8], journal: &[u8], state: &[u8]) -> DesignResult<Design> {
    let meta: Meta = serde_json::from_slice(meta).map_err(|e| json_error("design header", &e))?;
    if meta.format != FORMAT_TAG {
        return Err(DesignError::internal("the file does not hold a design"));
    }
    if meta.version != FORMAT_VERSION {
        return Err(DesignError::internal(format!(
            "design format version {} is not supported",
            meta.version
        )));
    }
    let journal: Vec<Transaction> =
        serde_json::from_slice(journal).map_err(|e| json_error("design history", &e))?;
    let stored: Snapshot =
        serde_json::from_slice(state).map_err(|e| json_error("design snapshot", &e))?;
    let mut design = Design::from_history(meta.seed, journal)?;
    if let Some(id) = meta.root_id {
        design.set_root_id(id);
    }
    // A feature may compute with another result than when the design was saved, such as one
    // whose profile is now known to be gone: the design opens and shows its state.
    let rebuilt = Snapshot::of(&design);
    let mut stored = stored;
    for (was, is) in stored.entries.iter_mut().zip(&rebuilt.entries) {
        was.health.clone_from(&is.health);
    }
    if rebuilt != stored {
        return Err(DesignError::internal(
            "the design history does not reproduce the stored design",
        ));
    }
    design.record_missing_bodies()?;
    Ok(design)
}

fn c3d_error(what: &str, e: &cw_c3d::Error) -> DesignError {
    DesignError::bad_call(format!("{what}: {e}"))
}

/// Another product's section, as its owner stored it.
type ProductData = Option<std::sync::Arc<[u8]>>;

/// The design, the simulation product and the manufacturing product of a version.
fn contents(
    container: &Container,
    commit: &cw_c3d::Commit,
) -> DesignResult<(Design, ProductData, ProductData)> {
    let read = |id: &str| {
        container
            .read_section(commit, id)
            .map_err(|e| DesignError::internal(format!("cannot read {id}: {e}")))
    };
    let product = |id: &str| -> DesignResult<ProductData> {
        let held = commit.sections.contains_key(id);
        Ok(held.then(|| read(id)).transpose()?.map(Into::into))
    };
    let design = decode(
        &read(META_SECTION)?,
        &read(JOURNAL_SECTION)?,
        &read(STATE_SECTION)?,
    )?;
    Ok((
        design,
        product(SIMULATION_SECTION)?,
        product(MANUFACTURING_SECTION)?,
    ))
}

/// A design with its file.
pub struct Document {
    design: Design,
    path: Option<PathBuf>,
    container: Option<Container>,
    saved_history: Option<Vec<Transaction>>,
    manufacturing: Option<std::sync::Arc<[u8]>>,
    saved_manufacturing: Option<std::sync::Arc<[u8]>>,
    simulation: Option<std::sync::Arc<[u8]>>,
    saved_simulation: Option<std::sync::Arc<[u8]>>,
}

impl std::fmt::Debug for Document {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Document")
            .field("path", &self.path)
            .field("design", &self.design)
            .field("dirty", &self.is_dirty())
            .finish_non_exhaustive()
    }
}

impl Document {
    /// A new, unsaved document around a design.
    #[must_use]
    pub const fn new(design: Design) -> Self {
        Self {
            design,
            path: None,
            container: None,
            saved_history: None,
            manufacturing: None,
            saved_manufacturing: None,
            simulation: None,
            saved_simulation: None,
        }
    }

    /// The design.
    #[must_use]
    pub const fn design(&self) -> &Design {
        &self.design
    }

    /// Restore the live products of a recovered revision. Keep this file's
    /// lock and last saved revision so the next save appends to its history.
    pub fn restore_contents(&mut self, recovered: Self) {
        self.design = recovered.design;
        self.manufacturing = recovered.manufacturing;
        self.simulation = recovered.simulation;
    }

    /// The design, for editing.
    pub const fn design_mut(&mut self) -> &mut Design {
        &mut self.design
    }

    /// The file the document is saved in.
    #[must_use]
    pub fn path(&self) -> Option<&Path> {
        self.path.as_deref()
    }

    /// Native manufacturing section of this revision, if the document
    /// has a manufacturing product. The product owns its schema and units.
    #[must_use]
    pub fn manufacturing_data(&self) -> Option<&[u8]> {
        self.manufacturing.as_deref()
    }

    /// Stage the manufacturing product for the same commit as the design.
    pub fn set_manufacturing_data(&mut self, data: Option<Vec<u8>>) {
        self.manufacturing = data.map(Into::into);
    }

    /// Local simulation studies and results of the current revision.
    #[must_use]
    pub fn simulation_data(&self) -> Option<&[u8]> {
        self.simulation.as_deref()
    }

    /// Stage the simulation product for the next design commit.
    pub fn set_simulation_data(&mut self, data: Option<Vec<u8>>) {
        self.simulation = data.map(Into::into);
    }

    /// Whether the design changed since it was last saved or opened (an unsaved document
    /// is dirty once it has any history).
    #[must_use]
    pub fn is_dirty(&self) -> bool {
        self.simulation != self.saved_simulation
            || self.manufacturing != self.saved_manufacturing
            || match &self.saved_history {
                Some(h) => h.as_slice() != self.design.history(),
                None => !self.design.history().is_empty(),
            }
    }

    /// Opens the latest version of a design file. The file stays locked while the
    /// document is open.
    ///
    /// # Errors
    /// Code 3 when the file cannot be opened; code 2 when it does not hold a design this
    /// build reproduces.
    pub fn open(path: &Path) -> DesignResult<Self> {
        api(|| {
            let container =
                Container::open(path).map_err(|e| c3d_error("cannot open the file", &e))?;
            let head = container
                .head()
                .cloned()
                .ok_or_else(|| DesignError::internal("the file holds no saved design"))?;
            Self::load(container, &head, path)
        })
    }

    /// Opens version `ordinal` (1-based, oldest first) of a design file. Saving the
    /// document appends a new version after the latest one.
    ///
    /// # Errors
    /// As [`Document::open`]; code 3 for a version the file does not hold.
    pub fn open_version(path: &Path, ordinal: usize) -> DesignResult<Self> {
        api(|| {
            let container =
                Container::open(path).map_err(|e| c3d_error("cannot open the file", &e))?;
            let commit = container
                .commit_at(ordinal)
                .map_err(|e| c3d_error("no such version", &e))?;
            Self::load(container, &commit, path)
        })
    }

    fn load(container: Container, commit: &cw_c3d::Commit, path: &Path) -> DesignResult<Self> {
        let (mut design, simulation, manufacturing) = contents(&container, commit)?;
        design.set_root_name_from(path);
        design.deliver(&[DesignEvent::DocumentOpened]);
        let saved = Some(design.history().to_vec());
        Ok(Self {
            design,
            path: Some(path.to_path_buf()),
            container: Some(container),
            saved_history: saved,
            saved_simulation: simulation.clone(),
            simulation,
            saved_manufacturing: manufacturing.clone(),
            manufacturing,
        })
    }

    /// When each saved version of the document's file was written, in milliseconds since
    /// 1970, oldest first.
    ///
    /// # Errors
    /// Code 3 when the document has no file.
    pub fn version_times(&self) -> DesignResult<Vec<u64>> {
        api(|| {
            let commits = self
                .file()?
                .versions()
                .map_err(|e| c3d_error("cannot list the versions", &e))?;
            Ok(commits.into_iter().map(|c| c.wall_ms).collect())
        })
    }

    fn file(&self) -> DesignResult<&Container> {
        self.container
            .as_ref()
            .ok_or_else(|| DesignError::bad_call("the document has not been saved"))
    }

    /// Version `ordinal` of the document's file as a new, unsaved document; this
    /// document is left alone.
    ///
    /// # Errors
    /// Code 3 when the document has no file or the file does not hold the version.
    pub fn copy_of_version(&self, ordinal: usize) -> DesignResult<Self> {
        api(|| {
            let container = self.file()?;
            let commit = container
                .commit_at(ordinal)
                .map_err(|e| c3d_error("no such version", &e))?;
            let (design, simulation, manufacturing) = contents(container, &commit)?;
            Ok(Self {
                simulation,
                manufacturing,
                ..Self::new(design)
            })
        })
    }

    /// Makes version `ordinal` current again: its contents become a new version after the
    /// latest one, and nothing saved is lost. Returns the new version number.
    ///
    /// # Errors
    /// Code 3 when the document has unsaved changes or no file, the file does not hold
    /// the version, or it cannot be written.
    pub fn restore_version(&mut self, ordinal: usize) -> DesignResult<usize> {
        api(|| {
            if self.is_dirty() {
                return Err(DesignError::bad_call("the document has unsaved changes"));
            }
            let copy = self.copy_of_version(ordinal)?;
            let fail = |e: cw_c3d::Error| c3d_error("cannot restore the version", &e);
            let container = self
                .container
                .as_mut()
                .ok_or_else(|| DesignError::bad_call("the document has not been saved"))?;
            container.restore(ordinal).map_err(fail)?;
            let version = container.versions().map_err(fail)?.len();
            self.restore_contents(copy);
            if let Some(path) = &self.path {
                self.design.set_root_name_from(path);
            }
            self.saved_history = Some(self.design.history().to_vec());
            self.saved_simulation.clone_from(&self.simulation);
            self.saved_manufacturing.clone_from(&self.manufacturing);
            self.design
                .deliver(&[DesignEvent::DocumentSaved { version }]);
            Ok(version)
        })
    }

    /// Rewrites the document's file with its latest version only, which gives back the
    /// space of the earlier ones.
    ///
    /// # Errors
    /// Code 3 when the document has no file or the file cannot be rewritten (it is then
    /// left as it was).
    pub fn discard_earlier_versions(&mut self) -> DesignResult<()> {
        api(|| {
            let fail = |e: cw_c3d::Error| c3d_error("cannot compact the file", &e);
            let container = self
                .container
                .as_mut()
                .ok_or_else(|| DesignError::bad_call("the document has not been saved"))?;
            let latest = container.versions().map_err(fail)?.len();
            container.compact(latest).map_err(fail)?;
            Ok(())
        })
    }

    /// The saved versions of the document's file: `(ordinal, save message)`, oldest first.
    ///
    /// # Errors
    /// Code 3 when the document has no file.
    pub fn versions(&self) -> DesignResult<Vec<(usize, String)>> {
        api(|| {
            let c = self
                .container
                .as_ref()
                .ok_or_else(|| DesignError::bad_call("the document has not been saved"))?;
            Ok(c.versions()
                .map_err(|e| c3d_error("cannot list the versions", &e))?
                .into_iter()
                .map(|v| (v.ordinal, v.message))
                .collect())
        })
    }

    /// Saves the design as a new version of its file. A document unchanged since it was
    /// last saved or opened succeeds without writing a version or firing an event, and
    /// returns the current version number.
    ///
    /// # Errors
    /// Code 3 when the document was never saved (save as first), a saving handler
    /// cancelled the save (the document stays dirty and no saved notice follows) or the
    /// save fails.
    pub fn save(&mut self, message: &str) -> DesignResult<usize> {
        api(|| {
            let Some(c) = &self.container else {
                return Err(DesignError::bad_call(
                    "the document has no file; use save as",
                ));
            };
            if !self.is_dirty() {
                return Ok(c
                    .versions()
                    .map_err(|e| c3d_error("cannot list the versions", &e))?
                    .len());
            }
            if self.design.notify_saving(false) {
                return Err(DesignError::bad_call("the save was cancelled"));
            }
            let version = self.write(message)?;
            self.design
                .deliver(&[DesignEvent::DocumentSaved { version }]);
            Ok(version)
        })
    }

    /// Whether Save As keeps the configuration rules: one choice for the whole process,
    /// off until set.
    #[must_use]
    pub fn include_config_rules() -> bool {
        INCLUDE_CONFIG_RULES.load(Ordering::Relaxed)
    }

    /// Sets the Save As choice of keeping the configuration rules (it stays for the
    /// process).
    pub fn set_include_config_rules(include: bool) {
        INCLUDE_CONFIG_RULES.store(include, Ordering::Relaxed);
    }

    /// Saves the design into a new file, which the document then uses. Unless
    /// [`Document::include_config_rules`] is on, the configuration rules and their
    /// statuses are dropped from the saved file and from the open design (the table
    /// stays).
    ///
    /// The saving notice comes after the rules are dropped: a handler that cancels the
    /// save leaves the document dirty, on its earlier file, without the dropped rules, and
    /// no file is created.
    ///
    /// # Errors
    /// Code 3 when the file exists or cannot be created, or a handler cancelled the save.
    pub fn save_as(&mut self, path: &Path, message: &str) -> DesignResult<usize> {
        api(|| {
            if path.exists() {
                return Err(DesignError::bad_call("the file already exists"));
            }
            if !Self::include_config_rules() {
                self.design.drop_config_rules()?;
            }
            if self.design.notify_saving(true) {
                return Err(DesignError::bad_call("the save was cancelled"));
            }
            self.design.set_root_name_from(path);
            let version = self.write_new(path, message)?;
            self.design
                .deliver(&[DesignEvent::DocumentSaved { version }]);
            Ok(version)
        })
    }

    /// Writes the design into a new file, which the document then uses. The file gets its
    /// name when it is whole; until then, and when that fails, the document stays on its
    /// earlier file. The notice that it is saved is the caller's to send.
    fn write_new(&mut self, path: &Path, message: &str) -> DesignResult<usize> {
        let before = (
            self.container.take(),
            self.path.replace(path.to_path_buf()),
            self.saved_history.clone(),
            self.saved_manufacturing.clone(),
            self.saved_simulation.clone(),
        );
        let created = |e: &cw_c3d::Error| c3d_error("cannot create the file", e);
        let saved = place(path, Allowed::Consent(&Consent::default()), |p| {
            self.container = Some(Container::create(p).map_err(|e| created(&e))?);
            let version = self.write(message);
            self.container = None;
            version
        });
        let opened = match saved {
            Ok((version, _)) => Container::open(path)
                .map(|c| (version, c))
                .map_err(|e| created(&e)),
            Err(PlaceError::Write(e)) => Err(e),
            Err(PlaceError::InTheWay(_)) => Err(DesignError::bad_call("the file already exists")),
            Err(e) => Err(DesignError::bad_call(format!(
                "cannot create the file: {e}"
            ))),
        };
        match opened {
            Ok((version, container)) => {
                self.container = Some(container);
                Ok(version)
            }
            Err(e) => {
                (
                    self.container,
                    self.path,
                    self.saved_history,
                    self.saved_manufacturing,
                    self.saved_simulation,
                ) = before;
                Err(e)
            }
        }
    }

    /// Adds a version to the document's file; the notice that it is saved is the caller's.
    fn write(&mut self, message: &str) -> DesignResult<usize> {
        // New external components go to their own design files first: a new file in
        // the component's folder, or a new version of the file written before.
        for (file, design) in self.design.external_components()? {
            let (mut doc, version);
            if file.exists() {
                doc = Self::open(&file)?;
                doc.design = design;
                version = doc.write(message)?;
            } else {
                doc = Self::new(design);
                version = doc.write_new(&file, message)?;
            }
            doc.design
                .deliver(&[DesignEvent::DocumentSaved { version }]);
        }
        let payload = encode(&self.design)?;
        let c = self
            .container
            .as_mut()
            .ok_or_else(|| DesignError::bad_call("the document has no file"))?;
        let fail = |e: cw_c3d::Error| c3d_error("cannot save", &e);
        c.set_section(META_SECTION, &payload.meta).map_err(fail)?;
        c.set_section(JOURNAL_SECTION, &payload.journal)
            .map_err(fail)?;
        c.set_section(STATE_SECTION, &payload.state).map_err(fail)?;
        if let Some(data) = &self.simulation {
            c.set_section(SIMULATION_SECTION, data).map_err(fail)?;
        } else {
            c.remove_section(SIMULATION_SECTION);
        }
        if let Some(data) = &self.manufacturing {
            c.set_section(MANUFACTURING_SECTION, data).map_err(fail)?;
        } else {
            c.remove_section(MANUFACTURING_SECTION);
        }
        let commit = c.save(message).map_err(fail)?;
        self.saved_manufacturing = self.manufacturing.clone();
        self.saved_simulation = self.simulation.clone();
        let version = c.versions().map_or(commit.ordinal, |v| v.len());
        self.saved_history = Some(self.design.history().to_vec());
        Ok(version)
    }

    /// Writes the design as an `.f3d` archive.
    ///
    /// # Errors
    /// Code 3 when the file cannot be written; code 2 when the archive would be malformed.
    pub fn export_f3d(&self, path: &Path) -> DesignResult<bool> {
        api(|| {
            let bytes = export_product_bytes(
                &self.design,
                self.manufacturing_data(),
                self.simulation_data(),
            )?;
            place(path, Allowed::Any, |p| std::fs::write(p, &bytes))
                .map_err(|e| DesignError::bad_call(format!("cannot write the file: {e}")))?;
            Ok(true)
        })
    }

    /// Reads a design from an `.f3d` archive this crate exported. The document is new
    /// and unsaved.
    ///
    /// # Errors
    /// Code 3 when the file cannot be read or holds no design payload; code 2 when the
    /// payload does not reproduce its design.
    pub fn import_f3d(path: &Path) -> DesignResult<Self> {
        api(|| {
            let bytes = std::fs::read(path)
                .map_err(|e| DesignError::bad_call(format!("cannot read the file: {e}")))?;
            let (design, product, studies) = import_document_bytes(&bytes)?;
            let mut doc = Self::new(design);
            doc.set_manufacturing_data(product);
            doc.set_simulation_data(studies);
            Ok(doc)
        })
    }
}

/// The design segment of a design first written in the current grammar: its name and
/// type are both the design segment type, so its folder is that name with the suffix 1.
fn design_segment() -> Segment {
    Segment {
        index: 0,
        name: DESIGN_SEGMENT_TYPE.into(),
        segment_type: DESIGN_SEGMENT_TYPE.into(),
    }
}

/// The process-wide Save As choice of keeping configuration rules.
static INCLUDE_CONFIG_RULES: AtomicBool = AtomicBool::new(false);

/// A random GUID in the 8-4-4-4-12 layout (version 4, variant bits set).
pub(crate) fn random_guid() -> String {
    static COUNTER: AtomicU64 = AtomicU64::new(0);
    let mut bytes = [0u8; 16];
    for (k, half) in bytes.as_chunks_mut::<8>().0.iter_mut().enumerate() {
        let mut h = RandomState::new().build_hasher();
        h.write_u64(COUNTER.fetch_add(1, Ordering::Relaxed));
        h.write_usize(k);
        if let Ok(t) = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH) {
            h.write_u128(t.as_nanos());
        }
        *half = h.finish().to_le_bytes();
    }
    bytes[6] = (bytes[6] & 0x0f) | 0x40;
    bytes[8] = (bytes[8] & 0x3f) | 0x80;
    let hex: String = bytes.iter().map(|b| format!("{b:02x}")).collect();
    format!(
        "{}-{}-{}-{}-{}",
        &hex[0..8],
        &hex[8..12],
        &hex[12..16],
        &hex[16..20],
        &hex[20..32]
    )
}

/// A length-prefixed UTF-16 string as records store blob names.
fn wide(text: &str) -> Vec<u8> {
    let units: Vec<u16> = text.encode_utf16().collect();
    let mut out = Vec::with_capacity(4 + 2 * units.len());
    out.extend_from_slice(&u32::try_from(units.len()).unwrap_or(u32::MAX).to_le_bytes());
    for u in units {
        out.extend_from_slice(&u.to_le_bytes());
    }
    out
}

/// The `.f3d` archive bytes of a design.
///
/// # Errors
/// Code 2 when the archive would be malformed.
pub fn export_f3d_bytes(design: &Design) -> DesignResult<Vec<u8>> {
    export_document_bytes(design, None)
}

/// Build an archive with its optional local manufacturing product.
///
/// # Errors
/// A design record or the resulting archive cannot be encoded.
pub fn export_document_bytes(
    design: &Design,
    manufacturing: Option<&[u8]>,
) -> DesignResult<Vec<u8>> {
    export_product_bytes(design, manufacturing, None)
}

/// Build a local archive including optional manufacturing and simulation products.
///
/// # Errors
/// A design record or the resulting archive cannot be encoded.
pub fn export_product_bytes(
    design: &Design,
    manufacturing: Option<&[u8]>,
    simulation: Option<&[u8]>,
) -> DesignResult<Vec<u8>> {
    let payload = ExportPayload {
        meta: Meta {
            format: FORMAT_TAG.into(),
            version: FORMAT_VERSION,
            seed: *design.seed(),
            root_id: Some(design.root_id()),
        },
        journal: design.history().to_vec(),
        state: Snapshot::of(design),
        manufacturing: manufacturing.map(<[u8]>::to_vec),
        simulation: simulation.map(<[u8]>::to_vec),
    };
    let json = serde_json::to_vec(&payload)
        .map_err(|e| DesignError::internal(format!("cannot encode the design: {e}")))?;
    let asset_id = random_guid();
    let blob_name = BlobName::format(PAYLOAD_PREFIX, &random_guid(), PAYLOAD_EXTENSION);
    let mut doc = F3dDocument::new();
    let mut manifest = Manifest::new_design(
        random_guid().as_str().into(),
        random_guid().as_str().into(),
        EXPORT_BUILD_STAMP,
        ModuleVersions::default(),
        asset_id.as_str().into(),
        vec!["FusionAssetName".into()],
    );
    manifest.format_constant = FORMAT_CONSTANT_2707;
    manifest.build_version = Some(BUILD_VERSION_2707);
    manifest.trailing_name = Some(EXPORT_TRAILING_NAME.into());
    doc.set_manifest(manifest);
    doc.set_properties(Properties::default());
    doc.set_sub_asset_manifest(
        ACTIVE_FOLDER,
        SubAssetManifest {
            name: "FusionAssetName".into(),
            asset_id: asset_id.as_str().into(),
            version_id: random_guid().as_str().into(),
            asset_type: "FusionAssetType".into(),
            format_constant: FORMAT_CONSTANT_2707,
            modules: ModuleVersions::default(),
            base_asset_type: "Neutron3DAssetType".into(),
            flag: 0,
            sub_type: Default::default(),
            physical_change_guid: None,
            dependencies: Vec::new(),
            counter: 0,
            extended: None,
            // The number the next segment would get: the design segment is the only one.
            counter2: Some(1),
            segments: vec![design_segment()],
        },
    );
    let types = vec![TypeEntry {
        id: PAYLOAD_TYPE_ID.into(),
        ..TypeEntry::default()
    }];
    let body = wide(&blob_name);
    let records = [RecordData {
        type_index: 0,
        id: 0,
        root_name: Cow::Borrowed(PAYLOAD_ROOT.as_bytes()),
        body: Cow::Owned(body),
        section: None,
    }];
    let mut header = MetaHeader::design_2707(EXPORT_BUILD_STAMP);
    header.segment_name = DESIGN_SEGMENT_TYPE.into();
    let segment = F3dDesign::build(header, types, &records, 1)
        .map_err(|e| DesignError::internal(format!("cannot build the design segment: {e}")))?;
    doc.set_design(
        ACTIVE_FOLDER,
        &segment_folder(DESIGN_SEGMENT_TYPE, 1),
        segment,
    );
    doc.set_member(
        &format!("{ACTIVE_FOLDER}/{PAYLOAD_FOLDER}/{blob_name}"),
        json,
    )
    .map_err(|e| DesignError::internal(format!("cannot store the design payload: {e}")))?;
    let issues = doc.check();
    if let Some(issue) = issues.first() {
        return Err(DesignError::internal(format!(
            "the archive is malformed: {issue}"
        )));
    }
    doc.save(&SaveOptions::default())
        .map_err(|e| DesignError::internal(format!("cannot write the archive: {e}")))
}

/// Reads a design from `.f3d` archive bytes this crate exported.
///
/// # Errors
/// Code 3 when the bytes are not an archive with a design payload; code 2 when the
/// payload does not reproduce its design.
pub fn import_f3d_bytes(bytes: &[u8]) -> DesignResult<Design> {
    import_document_bytes(bytes).map(|(d, _, _)| d)
}

type ImportedProducts = (Design, Option<Vec<u8>>, Option<Vec<u8>>);
fn import_document_bytes(bytes: &[u8]) -> DesignResult<ImportedProducts> {
    let doc = F3dDocument::open(bytes)
        .map_err(|e| DesignError::bad_call(format!("not a design archive: {e}")))?;
    let active = doc
        .active_sub_asset()
        .ok_or_else(|| DesignError::bad_call("the archive has no active design"))?;
    let segment = active
        .design_in(&segment_folder(DESIGN_SEGMENT_TYPE, 1))
        .map_err(|e| DesignError::bad_call(format!("the design segment cannot be read: {e}")))?;
    let name = segment
        .blob_references()
        .into_iter()
        .map(|r| r.name)
        .find(|n| BlobName::parse(n).is_some_and(|b| b.prefix == PAYLOAD_PREFIX))
        .ok_or_else(|| DesignError::bad_call("the archive holds no caddywompus design"))?;
    let part = active
        .blob(&name)
        .ok_or_else(|| DesignError::bad_call("the design payload is missing"))?;
    let data = active
        .blob_data(&part)
        .map_err(|e| DesignError::bad_call(format!("the design payload cannot be read: {e}")))?;
    let payload: ExportPayload =
        serde_json::from_slice(data).map_err(|e| json_error("design payload", &e))?;
    let meta = serde_json::to_vec(&payload.meta).map_err(|e| json_error("design header", &e))?;
    let journal =
        serde_json::to_vec(&payload.journal).map_err(|e| json_error("design history", &e))?;
    let state =
        serde_json::to_vec(&payload.state).map_err(|e| json_error("design snapshot", &e))?;
    Ok((
        decode(&meta, &journal, &state)?,
        payload.manufacturing,
        payload.simulation,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_saved_notice_follows_the_file() {
        use std::cell::RefCell;
        use std::rc::Rc;
        let dir = std::env::temp_dir().join(format!("cw-saved-notice-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("a.c3d");
        let saved = Rc::new(RefCell::new(Vec::new()));
        let mut design = Design::new_parametric();
        design.add_sketch(None).unwrap();
        let mut doc = Document::new(design);
        let (seen, file) = (Rc::clone(&saved), path.clone());
        doc.design_mut().subscribe(move |e| {
            if matches!(e, DesignEvent::DocumentSaved { .. }) {
                let whole = |b: &Vec<u8>| cw_c3d::FileView::parse(b).is_ok();
                seen.borrow_mut()
                    .push(std::fs::read(&file).is_ok_and(|b| whole(&b)));
            }
        });
        // Another writer takes the name after the save has begun.
        let taken = path.clone();
        let other = doc.design_mut().subscribe_document_saving(move |_| {
            std::fs::write(&taken, "precious").unwrap();
        });
        assert!(doc.save_as(&path, "").is_err());
        assert_eq!(std::fs::read(&path).unwrap(), b"precious");
        assert!(saved.borrow().is_empty());
        assert!(doc.path().is_none() && doc.is_dirty());
        doc.design_mut().unsubscribe(other);
        std::fs::remove_file(&path).unwrap();
        assert_eq!(doc.save_as(&path, "").unwrap(), 1);
        assert_eq!(*saved.borrow(), [true]);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn guids_have_the_layout_and_differ() {
        let a = random_guid();
        let b = random_guid();
        assert!(cw_f3d::blob::is_guid(a.as_bytes()), "{a}");
        assert_ne!(a, b);
        assert_eq!(&a[14..15], "4");
    }

    /// The design's sections, with the journal and snapshot changed as JSON, opened again.
    fn reopened(
        d: &Design,
        change: impl Fn(&mut serde_json::Value, &mut serde_json::Value),
    ) -> DesignResult<Design> {
        let p = encode(d).unwrap();
        let mut journal = serde_json::from_slice(&p.journal).unwrap();
        let mut state = serde_json::from_slice(&p.state).unwrap();
        change(&mut journal, &mut state);
        decode(
            &p.meta,
            &serde_json::to_vec(&journal).unwrap(),
            &serde_json::to_vec(&state).unwrap(),
        )
    }

    /// Takes the field `name` out of every object of a JSON value; how many had it.
    fn without(v: &mut serde_json::Value, name: &str) -> usize {
        match v {
            serde_json::Value::Object(o) => {
                usize::from(o.remove(name).is_some())
                    + o.values_mut().map(|v| without(v, name)).sum::<usize>()
            }
            serde_json::Value::Array(a) => a.iter_mut().map(|v| without(v, name)).sum(),
            _ => 0,
        }
    }

    #[test]
    fn arcs_saved_without_their_turn_open_as_they_were_made() {
        use crate::geometry::{SketchCurve, SketchPlane};
        use crate::sketch_edits::{SketchCurveInput, SketchPointInput as I};
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        let end = d.add_sketch_point(k, [0., 1., 0.]).unwrap();
        let arc = SketchCurveInput::SharedArc {
            points: [
                I::Position([0.; 3]),
                I::Position([1., 0., 0.]),
                I::Existing(end),
            ],
            sweep: Some(std::f64::consts::FRAC_PI_2),
        };
        d.add_sketch_curve_inputs(k, &[arc], "arc").unwrap();
        let old = reopened(&d, |journal, _| assert_eq!(without(journal, "sweep"), 1)).unwrap();
        let curves = old.sketch_shapes(k_of(&old)).unwrap().curves;
        let [SketchCurve::Polyline(p)] = curves.as_slice() else {
            panic!("an arc: {curves:?}")
        };
        assert!(p.iter().all(|q| q[0] > -1e-9 && q[1] > -1e-9));
        assert!((p[p.len() - 1][1] - 1.).abs() < 1e-9);
    }

    fn k_of(d: &Design) -> crate::EntryKey {
        d.entries()[0]
    }

    #[test]
    fn a_design_saved_healthy_opens_with_the_failure_found_now() {
        use crate::geometry::SketchPlane;
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        for x in [0., 10., 20.] {
            d.add_sketch_two_point_rectangle(k, [x, 0.], [x + 1., 1.])
                .unwrap();
        }
        d.add_extrude_simple(k, 1, "1 cm", 3).unwrap();
        d.set_sketch_curve_construction(k, 4, true).unwrap();
        let old = reopened(&d, |_, state| {
            state["entries"][1]["health"] = "HealthyFeatureHealthState".into();
        })
        .unwrap();
        assert_eq!(
            old.health_state(old.entries()[1]).unwrap(),
            HealthState::ErrorFeatureHealthState
        );
        // Anything else that does not come out as stored is still refused.
        assert!(reopened(&d, |_, state| state["entries"][1]["name"] = "Other".into()).is_err());
    }

    #[test]
    fn a_recorded_constraint_that_broke_a_tangency_still_opens() {
        use crate::geometry::SketchPlane;
        use crate::sketch_geometry::{SketchConstraint, SketchOp};
        let mut d = Design::new_parametric();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        let a = d.add_sketch_circle(k, [0.; 3], 1.).unwrap();
        let b = d.add_sketch_circle(k, [3., 0., 0.], 2.).unwrap();
        d.add_sketch_constraint(k, SketchConstraint::Tangent(a, b))
            .unwrap();
        let concentric = SketchConstraint::Concentric(a, b);
        assert!(d.add_sketch_constraint(k, concentric).is_err());
        // The earlier build recorded it all the same.
        let mut journal = d.history().to_vec();
        let mut last = journal.last().unwrap().clone();
        for op in &mut last.ops {
            if let crate::journal::Op::Sketch(SketchOp::Constraint { constraint, .. }) = op {
                *constraint = concentric;
            }
        }
        journal.push(last);
        let old = Design::from_history(*d.seed(), journal).unwrap();
        assert_eq!(old.sketch_constraints(old.entries()[0]).unwrap().len(), 2);
    }

    #[test]
    fn versions_open_as_copies_restore_and_are_discarded() {
        let dir = std::env::temp_dir().join(format!("cw_versions_{}", random_guid()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("part.c3d");
        let mut doc = Document::new(Design::new_parametric());
        assert!(doc.copy_of_version(1).is_err() && doc.version_times().is_err());
        doc.save_as(&path, "empty").unwrap();
        doc.design_mut().add_sketch(Some("first")).unwrap();
        doc.save("one").unwrap();
        doc.design_mut().add_sketch(Some("second")).unwrap();
        // Unsaved work is not thrown away.
        assert_eq!(doc.restore_version(1).unwrap_err().code().value(), 3);
        doc.save("two").unwrap();
        let old = doc.copy_of_version(2).unwrap();
        assert_eq!(old.design().entries().len(), 1);
        assert!(old.path().is_none() && old.is_dirty());
        assert_eq!(doc.design().entries().len(), 2);
        assert!(doc.copy_of_version(4).is_err());
        assert_eq!(doc.restore_version(2).unwrap(), 4);
        assert!(!doc.is_dirty());
        assert_eq!(doc.design().entries().len(), 1);
        assert_eq!(doc.versions().unwrap().len(), 4);
        let times = doc.version_times().unwrap();
        assert!(times.len() == 4 && times.is_sorted());
        // Work goes on from the restored version.
        doc.design_mut().add_sketch(Some("third")).unwrap();
        assert_eq!(doc.save("three").unwrap(), 5);
        doc.discard_earlier_versions().unwrap();
        assert_eq!(doc.versions().unwrap().len(), 1);
        drop(doc);
        let again = Document::open(&path).unwrap();
        assert_eq!(again.design().entries().len(), 2);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn wide_strings_are_length_prefixed() {
        assert_eq!(wide("ab"), vec![2, 0, 0, 0, b'a', 0, b'b', 0]);
    }
}

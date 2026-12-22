//! The data model behind the scripts and add-ins dialog (the widgets live in the app).
//!
//! **Rows** are the known programs in model order (ascending entry path), without the
//! hidden ones (`isVisible` false).
//!
//! **Filters** are a search text and eleven include flags, all off on a first launch; the
//! app keeps them per user under the keys `search`, `scripts`, `addIns`, `running`,
//! `runOnStartup`, `appStore`, `installed`, `internal`, `mine`, `linked`, `samples` and
//! `favorites` (an absent key reads as off). A row passes when its name contains the search
//! text ignoring case and:
//!
//! * with `favorites` off and the other ten flags all equal (all on or all off), always;
//! * otherwise only when every active part holds: `favorites` requires a favourite; when
//!   `scripts` and `addIns` differ only the chosen kind passes; `running` requires a running
//!   program; `runOnStartup` requires the run-on-startup flag; when the six source flags
//!   (`appStore`, `installed`, `internal`, `mine`, `linked`, `samples`) are not all equal
//!   only the chosen sources pass.

use std::collections::BTreeMap;

use serde_json::Value;

use crate::enums::{
    HostType, OperatingSystem, ProgrammingLanguage, ScriptKind, ScriptSourceLocation,
};
use crate::manager::{ScriptManager, ScriptRecord};
use crate::paths::EntryPath;
use crate::permissions::PermissionPolicy;

/// The filter state.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct DialogFilters {
    /// The search text.
    pub search: String,
    /// `includeScripts`.
    pub scripts: bool,
    /// `includeAddIns`.
    pub add_ins: bool,
    /// `includeRunning`.
    pub running: bool,
    /// `includeRunOnStartup`.
    pub run_on_startup: bool,
    /// `includeAppStore`.
    pub app_store: bool,
    /// `includeInstalled`.
    pub installed: bool,
    /// `includeInternal`.
    pub internal: bool,
    /// `includeMine`.
    pub mine: bool,
    /// `includeLinked`.
    pub linked: bool,
    /// `includeSamples`.
    pub samples: bool,
    /// `includeFavorites`.
    pub favorites: bool,
}

/// The settings keys of the boolean flags, in order.
pub const FLAG_KEYS: [&str; 11] = [
    "scripts",
    "addIns",
    "running",
    "runOnStartup",
    "appStore",
    "installed",
    "internal",
    "mine",
    "linked",
    "samples",
    "favorites",
];

impl DialogFilters {
    fn flags(&self) -> [bool; 11] {
        [
            self.scripts,
            self.add_ins,
            self.running,
            self.run_on_startup,
            self.app_store,
            self.installed,
            self.internal,
            self.mine,
            self.linked,
            self.samples,
            self.favorites,
        ]
    }

    fn flag_mut(&mut self, index: usize) -> &mut bool {
        match index {
            0 => &mut self.scripts,
            1 => &mut self.add_ins,
            2 => &mut self.running,
            3 => &mut self.run_on_startup,
            4 => &mut self.app_store,
            5 => &mut self.installed,
            6 => &mut self.internal,
            7 => &mut self.mine,
            8 => &mut self.linked,
            9 => &mut self.samples,
            _ => &mut self.favorites,
        }
    }

    /// Filters restored from the per-user settings; absent or non-boolean flags are off, an
    /// absent or non-string search is empty.
    #[must_use]
    pub fn from_settings(settings: &BTreeMap<String, Value>) -> Self {
        let mut filters = Self {
            search: settings
                .get("search")
                .and_then(Value::as_str)
                .unwrap_or_default()
                .to_owned(),
            ..Self::default()
        };
        for (index, key) in FLAG_KEYS.iter().enumerate() {
            *filters.flag_mut(index) = settings.get(*key).and_then(Value::as_bool) == Some(true);
        }
        filters
    }

    /// The per-user settings for these filters.
    #[must_use]
    pub fn to_settings(&self) -> BTreeMap<String, Value> {
        let mut settings: BTreeMap<String, Value> = FLAG_KEYS
            .iter()
            .zip(self.flags())
            .map(|(key, flag)| ((*key).to_owned(), Value::Bool(flag)))
            .collect();
        settings.insert("search".to_owned(), Value::String(self.search.clone()));
        settings
    }

    /// Turns every flag off and empties the search.
    pub fn clear(&mut self) {
        *self = Self::default();
    }

    /// Whether a row passes the filters.
    #[must_use]
    pub fn passes(&self, row: &DialogRow) -> bool {
        if !row
            .name
            .to_lowercase()
            .contains(&self.search.to_lowercase())
        {
            return false;
        }
        let flags = self.flags();
        let others = &flags[..10];
        if !self.favorites && others.iter().all(|&flag| flag == others[0]) {
            return true;
        }
        if self.favorites && !row.is_favorite {
            return false;
        }
        if self.scripts != self.add_ins {
            let wanted = if self.add_ins {
                ScriptKind::AddIn
            } else {
                ScriptKind::Script
            };
            if row.kind != wanted {
                return false;
            }
        }
        if self.running && !row.is_running {
            return false;
        }
        if self.run_on_startup && !row.run_on_startup {
            return false;
        }
        let sources = &flags[4..10];
        if !sources.iter().all(|&flag| flag == sources[0]) {
            let chosen = match row.location {
                Some(ScriptSourceLocation::AppStore) => self.app_store,
                Some(ScriptSourceLocation::OtherInstalled) => self.installed,
                Some(ScriptSourceLocation::Internal) => self.internal,
                Some(ScriptSourceLocation::UserDefined) => self.mine,
                Some(ScriptSourceLocation::Linked) => self.linked,
                Some(ScriptSourceLocation::Samples) => self.samples,
                None => false,
            };
            if !chosen {
                return false;
            }
        }
        true
    }
}

/// One table row.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DialogRow {
    /// The program's entry path (the row's identity).
    pub entry: EntryPath,
    /// The name.
    pub name: String,
    /// Script or add-in.
    pub kind: ScriptKind,
    /// The language.
    pub language: ProgrammingLanguage,
    /// The public location (`None` for an unknown stored location).
    pub location: Option<ScriptSourceLocation>,
    /// Whether it runs.
    pub is_running: bool,
    /// The run-on-startup checkbox.
    pub run_on_startup: bool,
    /// The favourite star.
    pub is_favorite: bool,
    /// Whether the unlink action is offered (linked programs only).
    pub can_unlink: bool,
    /// Whether the reset-permission-policy action is offered (TypeScript only).
    pub can_reset_permissions: bool,
}

impl DialogRow {
    /// The row for a record.
    #[must_use]
    pub fn new(record: &ScriptRecord, is_running: bool) -> Self {
        Self {
            entry: record.entry.clone(),
            name: record.name().to_owned(),
            kind: record.kind(),
            language: record.host_type.language(),
            location: record.location.api_location().ok(),
            is_running,
            run_on_startup: record.run_on_startup,
            is_favorite: record.is_favorite,
            can_unlink: record.location.is_linked(),
            can_reset_permissions: record.host_type == HostType::TypeScript,
        }
    }
}

/// Every visible program's row, in model order.
#[must_use]
pub fn rows(manager: &ScriptManager) -> Vec<DialogRow> {
    manager
        .records()
        .filter(|record| !record.is_removed)
        .map(|record| DialogRow::new(record, manager.is_running(&record.entry)))
        .collect()
}

/// The rows that pass the filters.
#[must_use]
pub fn filtered_rows(manager: &ScriptManager, filters: &DialogFilters) -> Vec<DialogRow> {
    rows(manager)
        .into_iter()
        .filter(|row| filters.passes(row))
        .collect()
}

/// Whether a newly created program would be hidden by the current filters (the dialog then
/// offers to clear them).
#[must_use]
pub fn would_hide(manager: &ScriptManager, filters: &DialogFilters, entry: &EntryPath) -> bool {
    manager
        .record(entry)
        .is_some_and(|record| !filters.passes(&DialogRow::new(record, manager.is_running(entry))))
}

/// The supported-OS label of the details pane.
#[must_use]
pub fn os_label(os: OperatingSystem) -> &'static str {
    match os {
        OperatingSystem::Windows => "Windows",
        OperatingSystem::Mac => "Mac",
        OperatingSystem::WindowsAndMac => "Windows and Mac",
    }
}

/// The language label of the details pane.
#[must_use]
pub fn language_label(language: ProgrammingLanguage) -> &'static str {
    match language {
        ProgrammingLanguage::PromptForLanguage => "",
        ProgrammingLanguage::Python => "Python",
        ProgrammingLanguage::Cpp => "C++",
        ProgrammingLanguage::TypeScript => "TypeScript",
    }
}

/// The details pane of one program.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DialogDetails {
    /// The thumbnail file.
    pub icon_filename: String,
    /// The author.
    pub author: String,
    /// The version.
    pub version: String,
    /// The supported-OS label (`None` when the manifest names no known target).
    pub supported_os: Option<&'static str>,
    /// The language label.
    pub language: &'static str,
    /// The store page (always empty in this build).
    pub app_store_url: String,
    /// The help file.
    pub help_filename: String,
    /// The description.
    pub description: String,
    /// The entry file's full path.
    pub full_path: String,
    /// The permission policy, for TypeScript programs.
    pub permissions: Option<PermissionPolicy>,
}

/// The details of a known program.
#[must_use]
pub fn details(manager: &ScriptManager, entry: &EntryPath) -> Option<DialogDetails> {
    let record = manager.record(entry)?;
    Some(DialogDetails {
        icon_filename: record.manifest.icon_filename.clone(),
        author: record.manifest.author.clone(),
        version: record.manifest.version.clone(),
        supported_os: OperatingSystem::from_supported_os(&record.manifest.supported_os)
            .ok()
            .map(os_label),
        language: language_label(record.host_type.language()),
        app_store_url: String::new(),
        help_filename: record.manifest.help_filename.clone(),
        description: record.manifest.description.clone(),
        full_path: entry.as_str().to_owned(),
        permissions: (record.host_type == HostType::TypeScript)
            .then(|| PermissionPolicy::load(&entry.folder())),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::LocationType;
    use crate::manager::tests::{Fixture, Script};

    fn row(kind: ScriptKind, location: ScriptSourceLocation) -> DialogRow {
        DialogRow {
            entry: EntryPath::new("/p/A/A.py"),
            name: "Alpha Tool".to_owned(),
            kind,
            language: ProgrammingLanguage::Python,
            location: Some(location),
            is_running: false,
            run_on_startup: false,
            is_favorite: false,
            can_unlink: false,
            can_reset_permissions: false,
        }
    }

    #[test]
    fn all_equal_flags_pass_everything() {
        let script = row(ScriptKind::Script, ScriptSourceLocation::Samples);
        let mut filters = DialogFilters::default();
        assert!(filters.passes(&script));
        for index in 0..10 {
            *filters.flag_mut(index) = true;
        }
        assert!(filters.passes(&script));
        filters.search = "TOOL".to_owned();
        assert!(filters.passes(&script));
        filters.search = "beta".to_owned();
        assert!(!filters.passes(&script));
    }

    #[test]
    fn kind_status_and_source_parts() {
        let mut addin = row(ScriptKind::AddIn, ScriptSourceLocation::Linked);
        let script = row(ScriptKind::Script, ScriptSourceLocation::UserDefined);
        let filters = DialogFilters {
            add_ins: true,
            ..DialogFilters::default()
        };
        assert!(filters.passes(&addin));
        assert!(!filters.passes(&script));
        let running = DialogFilters {
            running: true,
            ..DialogFilters::default()
        };
        assert!(!running.passes(&addin));
        addin.is_running = true;
        assert!(running.passes(&addin));
        let startup = DialogFilters {
            run_on_startup: true,
            ..DialogFilters::default()
        };
        assert!(!startup.passes(&addin));
        let mine = DialogFilters {
            mine: true,
            ..DialogFilters::default()
        };
        assert!(mine.passes(&script));
        assert!(!mine.passes(&addin));
        let unknown = DialogRow {
            location: None,
            ..script.clone()
        };
        assert!(!mine.passes(&unknown));
        let favorites = DialogFilters {
            favorites: true,
            ..DialogFilters::default()
        };
        assert!(!favorites.passes(&script));
        let liked = DialogRow {
            is_favorite: true,
            ..script
        };
        assert!(favorites.passes(&liked));
    }

    #[test]
    fn settings_round_trip_and_absent_keys_are_off() {
        let filters = DialogFilters {
            search: "x".to_owned(),
            linked: true,
            favorites: true,
            ..DialogFilters::default()
        };
        let settings = filters.to_settings();
        assert_eq!(settings.len(), 12);
        assert_eq!(DialogFilters::from_settings(&settings), filters);
        let mut partial = BTreeMap::new();
        partial.insert("addIns".to_owned(), Value::Bool(true));
        partial.insert("running".to_owned(), Value::String("true".to_owned()));
        let restored = DialogFilters::from_settings(&partial);
        assert!(restored.add_ins && !restored.running && restored.search.is_empty());
        let mut cleared = filters;
        cleared.clear();
        assert_eq!(cleared, DialogFilters::default());
    }

    #[test]
    fn rows_skip_hidden_programs_and_carry_actions() {
        let mut fixture = Fixture::new();
        let a = fixture.add_program("Alpha", "addin", Script::default());
        let b = fixture.add_program("Bravo", "script", Script::default());
        fixture.manager.run_script(&a);
        fixture.manager.set_visible(&b, false).unwrap();
        let listed = rows(&fixture.manager);
        assert_eq!(listed.len(), 1);
        assert_eq!(listed[0].entry, a);
        assert!(listed[0].is_running);
        assert!(!listed[0].can_unlink);
        assert!(!listed[0].can_reset_permissions);
        let scripts_only = DialogFilters {
            scripts: true,
            ..DialogFilters::default()
        };
        assert!(filtered_rows(&fixture.manager, &scripts_only).is_empty());
        assert!(would_hide(&fixture.manager, &scripts_only, &a));
        assert!(!would_hide(&fixture.manager, &DialogFilters::default(), &a));
        fixture.manager.record_mut(&a).unwrap().location = LocationType::LINKED;
        assert!(rows(&fixture.manager)[0].can_unlink);
    }

    #[test]
    fn details_pane() {
        let mut fixture = Fixture::new();
        let root = fixture.manager.paths().user_addins();
        let entry = fixture.write_program(
            &root,
            "Panel",
            r#"{"product": "Fusion", "type": "addin", "author": "Ann",
                "version": "1.2", "supportedOS": "windows", "description": {"": "Hi"}}"#,
            Script::default(),
        );
        fixture.scan(&root, LocationType::USER);
        let details = details(&fixture.manager, &entry).unwrap();
        assert_eq!(details.author, "Ann");
        assert_eq!(details.version, "1.2");
        assert_eq!(details.supported_os, Some("Windows"));
        assert_eq!(details.language, "Python");
        assert_eq!(details.description, "Hi");
        assert_eq!(details.full_path, entry.as_str());
        assert_eq!(details.permissions, None);
        assert!(super::details(&fixture.manager, &EntryPath::new("/x/X.py")).is_none());
        assert_eq!(os_label(OperatingSystem::WindowsAndMac), "Windows and Mac");
        assert_eq!(language_label(ProgrammingLanguage::Cpp), "C++");
    }
}

//! The data model behind the scripts and add-ins dialog (the widgets live in the app).
//!
//! **Rows** are the known programs in model order (ascending entry path), without the
//! hidden ones (`isVisible` false).
//!
//! **Filters** are a search text and eleven include flags, all off on a first launch; the
//! app keeps them per user under the keys `search`, `scripts`, `addIns`, `running`,
//! `runOnStartup`, `appStore`, `installed`, `internal`, `mine`, `linked`, `samples` and
//! `favorites` (an absent key reads as off). They are read once, when the dialog's data
//! model is first built in a session, and written only when that model is torn down at
//! application exit; within a session the dialog keeps them in memory. A row passes when
//! its name matches the search and:
//!
//! * with `favorites` off and the other ten flags all equal (all on or all off), always;
//! * otherwise only when every active part holds: `favorites` requires a favourite; when
//!   `scripts` and `addIns` differ only the chosen kind passes; `running` requires a running
//!   program; `runOnStartup` requires the run-on-startup flag; when the six source flags
//!   (`appStore`, `installed`, `internal`, `mine`, `linked`, `samples`) are not all equal
//!   a row passes only when its own source's flag is on (a row of an unknown location
//!   always passes this part).
//!
//! **Search** looks at the name column only. The text is a regular expression, matched
//! ignoring case and anywhere in the name, so plain text acts as a substring, special
//! characters keep their regular-expression meaning, and a pattern that does not compile
//! matches nothing.
//!
//! **Quick filters**: *Favorites* toggles `favorites` alone; *All Apps* empties the search
//! and turns every flag off (show everything); the *Installed* checkbox sets `appStore` and
//! `installed` together.
//!
//! **Hidden-program prompt**: after a program is created the dialog asks to clear the
//! filters when the new program would be hidden. That check reads the `internal` and `mine`
//! flags the other way round (an internal program is judged by `mine` and one of the
//! user's own by `internal`), so it can misjudge.
//!
//! **Sorting**: the columns are Name, Run, Run on startup and Version, all sortable on
//! their displayed values. Text compares by the system locale's collation, ignoring case
//! and punctuation; a boolean compares false before true. The table starts sorted by Name
//! ascending. Clicking a column's sort button makes it descending, or ascending when it was
//! descending, and makes it the primary key; the columns sorted before stay as tie-breakers
//! in the order they were last changed.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use fancy_regex::{Regex, RegexBuilder};
use icu_collator::options::{AlternateHandling, CollatorOptions, Strength};
use icu_collator::{Collator, CollatorBorrowed, CollatorPreferences};
use icu_locale_core::Locale;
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

    /// The compiled search: a case-insensitive, unanchored regular expression; `None` when
    /// the text does not compile (then nothing matches).
    #[must_use]
    pub fn search_pattern(&self) -> Option<Regex> {
        RegexBuilder::new(&self.search)
            .case_insensitive(true)
            .build()
            .ok()
    }

    /// *Favorites* quick filter: toggles `favorites` and nothing else.
    pub fn toggle_favorites(&mut self) {
        self.favorites = !self.favorites;
    }

    /// *All Apps* quick filter: the same as [`DialogFilters::clear`].
    pub fn show_all(&mut self) {
        self.clear();
    }

    /// The *Installed* checkbox: sets `appStore` and `installed` together.
    pub fn set_installed(&mut self, on: bool) {
        self.app_store = on;
        self.installed = on;
    }

    /// Whether a row passes the filters.
    #[must_use]
    pub fn passes(&self, row: &DialogRow) -> bool {
        self.passes_with(self.search_pattern().as_ref(), row)
    }

    /// Whether a row passes, with the search already compiled (see
    /// [`DialogFilters::search_pattern`]).
    #[must_use]
    pub fn passes_with(&self, search: Option<&Regex>, row: &DialogRow) -> bool {
        // A match that gives up (the engine's backtracking limit) counts as no match.
        if !search.is_some_and(|pattern| pattern.is_match(&row.name).unwrap_or(false)) {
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
                None => true,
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
    /// The version column's text (the manifest `version`).
    pub version: String,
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
            version: record.manifest.version.clone(),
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
    let search = filters.search_pattern();
    rows(manager)
        .into_iter()
        .filter(|row| filters.passes_with(search.as_ref(), row))
        .collect()
}

/// Whether a newly created program would be hidden by the current filters (the dialog then
/// offers to clear them). The check reads `internal` and `mine` swapped (see the module
/// documentation).
#[must_use]
pub fn would_hide(manager: &ScriptManager, filters: &DialogFilters, entry: &EntryPath) -> bool {
    let swapped = DialogFilters {
        internal: filters.mine,
        mine: filters.internal,
        ..filters.clone()
    };
    manager
        .record(entry)
        .is_some_and(|record| !swapped.passes(&DialogRow::new(record, manager.is_running(entry))))
}

/// A sortable table column, in display order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DialogColumn {
    /// The program's name (double-click runs or stops it).
    Name,
    /// `isRunning`: a switch for add-ins, a play/stop button for scripts.
    Run,
    /// `isRunOnStartup`: a checkbox for add-ins, an empty cell for scripts.
    RunOnStartup,
    /// The manifest version, as text.
    Version,
}

impl DialogColumn {
    /// The columns in display order.
    pub const ALL: [Self; 4] = [Self::Name, Self::Run, Self::RunOnStartup, Self::Version];
}

/// The direction a column sorts in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SortDirection {
    /// Smallest first.
    Ascending,
    /// Largest first.
    Descending,
}

/// The table's sort state: the sorted columns, primary key first.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DialogSort {
    keys: Vec<(DialogColumn, SortDirection)>,
}

impl Default for DialogSort {
    /// Name ascending, every other column unsorted.
    fn default() -> Self {
        Self {
            keys: vec![(DialogColumn::Name, SortDirection::Ascending)],
        }
    }
}

impl DialogSort {
    /// The sorted columns, primary key first.
    #[must_use]
    pub fn keys(&self) -> &[(DialogColumn, SortDirection)] {
        &self.keys
    }

    /// The direction of a column, `None` while it is unsorted.
    #[must_use]
    pub fn direction(&self, column: DialogColumn) -> Option<SortDirection> {
        self.keys
            .iter()
            .find(|(sorted, _)| *sorted == column)
            .map(|(_, direction)| *direction)
    }

    /// A click on a column's sort button: a descending column becomes ascending, any other
    /// (ascending or unsorted) becomes descending, and the column becomes the primary key.
    pub fn click(&mut self, column: DialogColumn) {
        let direction = match self.direction(column) {
            Some(SortDirection::Descending) => SortDirection::Ascending,
            _ => SortDirection::Descending,
        };
        self.keys.retain(|(sorted, _)| *sorted != column);
        self.keys.insert(0, (column, direction));
    }

    /// Sorts rows in place (stable, so rows equal on every key keep model order).
    pub fn sort(&self, rows: &mut [DialogRow], collator: &CollatorBorrowed<'_>) {
        rows.sort_by(|a, b| self.compare(a, b, collator));
    }

    /// The order of two rows under this sort state.
    #[must_use]
    pub fn compare(&self, a: &DialogRow, b: &DialogRow, collator: &CollatorBorrowed<'_>) -> Ordering {
        for (column, direction) in &self.keys {
            let order = match column {
                DialogColumn::Name => collator.compare(&a.name, &b.name),
                DialogColumn::Run => a.is_running.cmp(&b.is_running),
                DialogColumn::RunOnStartup => a.run_on_startup.cmp(&b.run_on_startup),
                DialogColumn::Version => collator.compare(&a.version, &b.version),
            };
            let order = match direction {
                SortDirection::Ascending => order,
                SortDirection::Descending => order.reverse(),
            };
            if order != Ordering::Equal {
                return order;
            }
        }
        Ordering::Equal
    }
}

/// The locale the table collates by: the first non-empty of `LC_ALL`, `LC_COLLATE` and
/// `LANG`, with its encoding and modifier dropped; `C`, `POSIX` or nothing give the root
/// collation.
#[must_use]
pub fn system_collation_locale() -> Locale {
    let value = ["LC_ALL", "LC_COLLATE", "LANG"]
        .iter()
        .filter_map(|name| std::env::var(name).ok())
        .find(|value| !value.is_empty())
        .unwrap_or_default();
    collation_locale(&value)
}

/// The locale for a POSIX locale name such as `de_DE.UTF-8@euro`.
#[must_use]
pub fn collation_locale(posix: &str) -> Locale {
    let name = posix
        .split(['.', '@'])
        .next()
        .unwrap_or_default()
        .replace('_', "-");
    if name.is_empty() || name == "C" || name == "POSIX" {
        return Locale::UNKNOWN;
    }
    Locale::try_from_str(&name).unwrap_or(Locale::UNKNOWN)
}

/// The collator the table sorts text with: case and punctuation are ignored. The built-in
/// collation data reaches every locale through fallback; should a locale still have none,
/// the root collation is used.
#[must_use]
pub fn table_collator(locale: &Locale) -> CollatorBorrowed<'static> {
    let mut options = CollatorOptions::default();
    options.strength = Some(Strength::Secondary);
    options.alternate_handling = Some(AlternateHandling::Shifted);
    Collator::try_new(CollatorPreferences::from(locale), options)
        .or_else(|_| Collator::try_new(CollatorPreferences::from(&Locale::UNKNOWN), options))
        .expect("the built-in root collation data is always present")
}

/// The rows that pass the filters, in the sort state's order.
#[must_use]
pub fn sorted_rows(
    manager: &ScriptManager,
    filters: &DialogFilters,
    sort: &DialogSort,
    collator: &CollatorBorrowed<'_>,
) -> Vec<DialogRow> {
    let mut rows = filtered_rows(manager, filters);
    sort.sort(&mut rows, collator);
    rows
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
    /// The "last updated" row: hidden and always empty (no file time or manifest key is
    /// read for it).
    pub last_updated: String,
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
        last_updated: String::new(),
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

/// The New App dialog's language choice, numbered as the dialog numbers it (not the API
/// enum): C++ 0, Python 1, TypeScript 2.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NewProgramLanguage {
    /// C++ (0).
    Cpp = 0,
    /// Python (1).
    Python = 1,
    /// TypeScript (2).
    TypeScript = 2,
}

impl NewProgramLanguage {
    /// The API language it creates.
    #[must_use]
    pub const fn api_language(self) -> ProgrammingLanguage {
        match self {
            Self::Cpp => ProgrammingLanguage::Cpp,
            Self::Python => ProgrammingLanguage::Python,
            Self::TypeScript => ProgrammingLanguage::TypeScript,
        }
    }
}

/// The New App dialog's target-OS dropdown, in its order.
pub const NEW_PROGRAM_TARGETS: [OperatingSystem; 3] = [
    OperatingSystem::WindowsAndMac,
    OperatingSystem::Windows,
    OperatingSystem::Mac,
];

/// The New App dialog. One instance serves a whole scripts-dialog session and nothing
/// resets it, so reopening it (also after a failed create) shows the previous entries.
///
/// It starts as a Python script named `NewScript` in `<scripts folder>`, targeting Windows
/// and Mac. Python is preselected whatever the default-language preferences say. The name
/// follows the Script/Add-in choice (`NewScript` or `NewAddIn`) until the user edits it,
/// and the folder follows it (the scripts or the add-ins folder, captured when the dialog
/// is made) until the user types a folder or picks one. TypeScript is offered only when
/// the TypeScript API is enabled (the text `true`); a TypeScript choice made while it was
/// offered becomes Python when the dialog is shown without it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NewProgramDialog {
    is_add_in: bool,
    language: NewProgramLanguage,
    name: String,
    name_edited: bool,
    folder: String,
    folder_edited: bool,
    target: usize,
    scripts_folder: String,
    addins_folder: String,
    typescript_offered: bool,
}

/// The default name of a new script.
pub const NEW_SCRIPT_NAME: &str = "NewScript";
/// The default name of a new add-in.
pub const NEW_ADDIN_NAME: &str = "NewAddIn";

impl NewProgramDialog {
    /// The dialog for a session: `scripts_folder` and `addins_folder` are
    /// `<defaultPathForScriptsAndAddIns>/Scripts` and `/AddIns`; `typescript_api_enabled`
    /// is the catalog's text for the TypeScript-API option.
    #[must_use]
    pub fn new(scripts_folder: &str, addins_folder: &str, typescript_api_enabled: &str) -> Self {
        Self {
            is_add_in: false,
            language: NewProgramLanguage::Python,
            name: NEW_SCRIPT_NAME.to_owned(),
            name_edited: false,
            folder: scripts_folder.to_owned(),
            folder_edited: false,
            target: 0,
            scripts_folder: scripts_folder.to_owned(),
            addins_folder: addins_folder.to_owned(),
            typescript_offered: typescript_api_enabled == "true",
        }
    }

    /// The dialog for a manager's session, with its scripts and add-ins folders.
    #[must_use]
    pub fn for_manager(manager: &ScriptManager, typescript_api_enabled: &str) -> Self {
        Self::new(
            &manager.paths().user_scripts().to_string_lossy(),
            &manager.paths().user_addins().to_string_lossy(),
            typescript_api_enabled,
        )
    }

    /// Shows the dialog again: only a hidden TypeScript choice is changed (to Python).
    pub fn show(&mut self) {
        if !self.typescript_offered && self.language == NewProgramLanguage::TypeScript {
            self.language = NewProgramLanguage::Python;
        }
    }

    /// Whether the TypeScript option is shown.
    #[must_use]
    pub const fn typescript_offered(&self) -> bool {
        self.typescript_offered
    }

    /// The Script/Add-in choice.
    #[must_use]
    pub const fn is_add_in(&self) -> bool {
        self.is_add_in
    }

    /// Chooses Script or Add-in; the name and folder follow unless the user edited them.
    pub fn set_add_in(&mut self, is_add_in: bool) {
        self.is_add_in = is_add_in;
        if !self.name_edited {
            let name = if is_add_in {
                NEW_ADDIN_NAME
            } else {
                NEW_SCRIPT_NAME
            };
            name.clone_into(&mut self.name);
        }
        if !self.folder_edited {
            self.folder.clone_from(if is_add_in {
                &self.addins_folder
            } else {
                &self.scripts_folder
            });
        }
    }

    /// The language choice.
    #[must_use]
    pub const fn language(&self) -> NewProgramLanguage {
        self.language
    }

    /// Chooses a language.
    pub fn set_language(&mut self, language: NewProgramLanguage) {
        self.language = language;
    }

    /// The name field.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The user types in the name field; it no longer follows the kind.
    pub fn edit_name(&mut self, text: &str) {
        text.clone_into(&mut self.name);
        self.name_edited = true;
    }

    /// The folder field.
    #[must_use]
    pub fn folder(&self) -> &str {
        &self.folder
    }

    /// The user types in the folder field, or picks a folder with the picker (which
    /// writes the field the same way); it no longer follows the kind.
    pub fn edit_folder(&mut self, text: &str) {
        text.clone_into(&mut self.folder);
        self.folder_edited = true;
    }

    /// The dropdown's target, see [`NEW_PROGRAM_TARGETS`].
    #[must_use]
    pub const fn target(&self) -> OperatingSystem {
        NEW_PROGRAM_TARGETS[self.target]
    }

    /// Chooses a dropdown entry by index; an index outside the list is ignored.
    pub fn set_target_index(&mut self, index: usize) {
        if index < NEW_PROGRAM_TARGETS.len() {
            self.target = index;
        }
    }

    /// Create: builds the script input from the fields (as `createScriptInput` then the
    /// target and folder setters) and adds the program as `addNew` does. The dialog keeps
    /// its fields whether or not this succeeds.
    ///
    /// # Errors
    /// Any failure of `createScriptInput`, the setters or `addNew`.
    pub fn create(&self, manager: &mut ScriptManager) -> crate::AddinResult<EntryPath> {
        let mut input = crate::create::ScriptInput::create(
            manager,
            Some(&self.name),
            self.language.api_language().value(),
            self.is_add_in,
        )?;
        input.set_target_operating_system(self.target().value())?;
        input.set_target_folder(Some(&self.folder))?;
        crate::create::add_new(manager, Some(&input), 0)
    }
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

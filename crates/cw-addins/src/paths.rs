//! Program keys and the folders the host scans.
//!
//! The manager keys every program by the full path of its entry file, ordered by ordinal,
//! case-sensitive comparison of the path's UTF-16 code units; every order visible through
//! the API (`Scripts.item`, the start-up pass, the shutdown pass, the per-user store)
//! follows from it.

use std::cmp::Ordering;
use std::fmt;
use std::path::{Path, PathBuf};

/// A program's key: the full path of its entry file, ordered by UTF-16 code units.
#[derive(Clone, PartialEq, Eq, Hash)]
pub struct EntryPath(String);

impl EntryPath {
    /// A key from a path.
    #[must_use]
    pub fn new(path: impl AsRef<Path>) -> Self {
        Self(path.as_ref().to_string_lossy().into_owned())
    }

    /// The path text.
    #[must_use]
    pub fn as_str(&self) -> &str {
        &self.0
    }

    /// The path.
    #[must_use]
    pub fn path(&self) -> &Path {
        Path::new(&self.0)
    }

    /// The program folder (the entry's parent).
    #[must_use]
    pub fn folder(&self) -> PathBuf {
        self.path()
            .parent()
            .map_or_else(PathBuf::new, Path::to_path_buf)
    }

    /// The program name: the entry file's stem, which equals the folder name.
    #[must_use]
    pub fn name(&self) -> String {
        self.path()
            .file_stem()
            .map(|stem| stem.to_string_lossy().into_owned())
            .unwrap_or_default()
    }

    /// The entry extension without the dot.
    #[must_use]
    pub fn extension(&self) -> String {
        self.path()
            .extension()
            .map(|extension| extension.to_string_lossy().into_owned())
            .unwrap_or_default()
    }
}

impl Ord for EntryPath {
    fn cmp(&self, other: &Self) -> Ordering {
        self.0.encode_utf16().cmp(other.0.encode_utf16())
    }
}

impl PartialOrd for EntryPath {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl fmt::Debug for EntryPath {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Debug::fmt(&self.0, f)
    }
}

impl fmt::Display for EntryPath {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

/// The shipped sample roots (location type 5).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SampleRoots {
    /// Python script samples.
    pub python_scripts: PathBuf,
    /// Python add-in samples.
    pub python_addins: PathBuf,
    /// C++ script samples.
    pub cpp_scripts: PathBuf,
    /// C++ add-in samples.
    pub cpp_addins: PathBuf,
    /// TypeScript samples.
    pub typescript: PathBuf,
}

impl SampleRoots {
    /// The roots in scan order.
    #[must_use]
    pub fn scan_order(&self) -> [&Path; 5] {
        [
            &self.python_scripts,
            &self.python_addins,
            &self.cpp_scripts,
            &self.cpp_addins,
            &self.typescript,
        ]
    }
}

/// The folders the host works with. Every field is a plain path so a test or an
/// installation can point the host anywhere.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct HostPaths {
    /// The per-user data folder (the per-user store and the start-up marker live here).
    pub user_data: PathBuf,
    /// The fixed per-user API data folder; its `AddIns` folder decides the kind of a program
    /// without `type`, and it is the default of the programs preference.
    pub api_data: PathBuf,
    /// The parent folder of the user's own programs
    /// (`APIPreferences.defaultPathForScriptsAndAddIns`).
    pub default_programs: PathBuf,
    /// The internal add-ins delivered with the application (location type 4).
    pub internal_addins: PathBuf,
    /// The App Store root: every `*.bundle` folder in it is a store bundle (type 1).
    pub app_store: PathBuf,
    /// The standard installed add-in folder (type 2).
    pub standard_installed: PathBuf,
    /// The shipped sample roots (type 5).
    pub samples: SampleRoots,
    /// The base folder relative text-command paths resolve against.
    pub test_data: PathBuf,
    /// The templates new programs are made from: `<language>/Default`,
    /// `<language>/DefaultAddIn` and the editor files of `<language>/vscode`, for the
    /// language folders `Python`, `TypeScript` and `CPP`, plus
    /// `TypeScript/tsconfig.template.json`.
    pub templates: PathBuf,
    /// The folder of the TypeScript API declarations a new TypeScript program's
    /// `tsconfig.json` points at.
    pub typescript_api: PathBuf,
}

impl HostPaths {
    /// Paths rooted in one folder, laid out the way a portable installation is.
    #[must_use]
    pub fn under(root: &Path) -> Self {
        let samples = root.join("samples");
        Self {
            user_data: root.join("userdata"),
            api_data: root.join("programs"),
            default_programs: root.join("programs"),
            internal_addins: root.join("internal"),
            app_store: root.join("appstore"),
            standard_installed: root.join("installed"),
            samples: SampleRoots {
                python_scripts: samples.join("python-scripts"),
                python_addins: samples.join("python-addins"),
                cpp_scripts: samples.join("cpp-scripts"),
                cpp_addins: samples.join("cpp-addins"),
                typescript: samples.join("typescript"),
            },
            test_data: root.join("testdata"),
            templates: root.join("templates"),
            typescript_api: root.join("typescript-api"),
        }
    }

    /// The fixed per-user add-ins folder.
    #[must_use]
    pub fn fixed_addins(&self) -> PathBuf {
        self.api_data.join("AddIns")
    }

    /// The fixed per-user scripts folder.
    #[must_use]
    pub fn fixed_scripts(&self) -> PathBuf {
        self.api_data.join("Scripts")
    }

    /// The preference scripts folder.
    #[must_use]
    pub fn user_scripts(&self) -> PathBuf {
        self.default_programs.join("Scripts")
    }

    /// The preference add-ins folder.
    #[must_use]
    pub fn user_addins(&self) -> PathBuf {
        self.default_programs.join("AddIns")
    }

    /// The folders whose programs default to add-ins when the manifest has no `type`: the
    /// fixed per-user add-ins folder (not the preference one), the internal add-ins and the
    /// Python and C++ add-in samples, in that order.
    #[must_use]
    pub fn addin_folders(&self) -> [PathBuf; 4] {
        [
            self.fixed_addins(),
            self.internal_addins.clone(),
            self.samples.python_addins.clone(),
            self.samples.cpp_addins.clone(),
        ]
    }

    /// Whether an entry path lies in an add-in folder: a substring test of each folder's
    /// text against the entry path's text.
    #[must_use]
    pub fn is_in_addin_folder(&self, entry: &Path) -> bool {
        let entry = entry.to_string_lossy();
        self.addin_folders().iter().any(|folder| {
            let folder = folder.to_string_lossy();
            !folder.is_empty() && entry.contains(folder.as_ref())
        })
    }

    /// The location a newly created program gets from its entry file: the entry is
    /// resolved (a missing entry gives 0) and tested in this order against the resolved
    /// folders: the fixed add-ins and scripts folders and the preference ones give 3, the
    /// App Store root 1, the internal add-ins 4, any sample root 5; anything else is 6.
    #[must_use]
    pub fn classify_new(&self, entry: &Path) -> crate::enums::LocationType {
        use crate::enums::LocationType;
        let Ok(entry) = entry.canonicalize() else {
            return LocationType::UNSET;
        };
        let under = |folder: &Path| {
            folder
                .canonicalize()
                .is_ok_and(|folder| entry.starts_with(folder))
        };
        let user = [
            self.fixed_addins(),
            self.fixed_scripts(),
            self.user_scripts(),
            self.user_addins(),
        ];
        if user.iter().any(|folder| under(folder)) {
            LocationType::USER
        } else if under(&self.app_store) {
            LocationType::APP_STORE_BUNDLE
        } else if under(&self.internal_addins) {
            LocationType::INTERNAL
        } else if self.samples.scan_order().iter().any(|folder| under(folder)) {
            LocationType::SAMPLES
        } else {
            LocationType::LINKED
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn order_is_utf16_ordinal_and_case_sensitive() {
        let mut keys = [
            EntryPath::new("/p/b/b.py"),
            EntryPath::new("/p/B/B.py"),
            EntryPath::new("/p/a/a.py"),
            EntryPath::new("/p/\u{1F600}/\u{1F600}.py"),
            EntryPath::new("/p/\u{FF41}/\u{FF41}.py"),
        ];
        keys.sort();
        let order: Vec<&str> = keys.iter().map(EntryPath::as_str).collect();
        // Upper case sorts before lower case; a supplementary character (a surrogate pair
        // starting at 0xD83D) sorts before U+FF41 in UTF-16 although it is larger as a
        // code point.
        assert_eq!(
            order,
            [
                "/p/B/B.py",
                "/p/a/a.py",
                "/p/b/b.py",
                "/p/\u{1F600}/\u{1F600}.py",
                "/p/\u{FF41}/\u{FF41}.py"
            ]
        );
    }

    #[test]
    fn entry_parts() {
        let key = EntryPath::new("/p/Demo/Demo.ts");
        assert_eq!(key.name(), "Demo");
        assert_eq!(key.extension(), "ts");
        assert_eq!(key.folder(), PathBuf::from("/p/Demo"));
        let paths = HostPaths::under(Path::new("/root"));
        assert_eq!(
            paths.user_scripts(),
            PathBuf::from("/root/programs/Scripts")
        );
        assert_eq!(paths.user_addins(), PathBuf::from("/root/programs/AddIns"));
    }

    #[test]
    fn new_programs_are_classified_by_their_resolved_folder() {
        use crate::enums::LocationType;
        let dir = tempfile::tempdir().unwrap();
        let paths = HostPaths::under(dir.path());
        let place = |folder: &Path| {
            let entry = folder.join("N/N.py");
            std::fs::create_dir_all(entry.parent().unwrap()).unwrap();
            std::fs::write(&entry, "").unwrap();
            paths.classify_new(&entry)
        };
        assert_eq!(place(&paths.user_scripts()), LocationType::USER);
        assert_eq!(place(&paths.app_store), LocationType::APP_STORE_BUNDLE);
        assert_eq!(place(&paths.internal_addins), LocationType::INTERNAL);
        assert_eq!(place(&paths.samples.typescript), LocationType::SAMPLES);
        assert_eq!(place(&dir.path().join("custom")), LocationType::LINKED);
        assert_eq!(
            paths.classify_new(&dir.path().join("missing/M/M.py")),
            LocationType::UNSET
        );
    }

    #[test]
    fn addin_folders_decide_by_substring() {
        let paths = HostPaths::under(Path::new("/root"));
        assert!(paths.is_in_addin_folder(Path::new("/root/programs/AddIns/A/A.py")));
        assert!(paths.is_in_addin_folder(Path::new("/root/internal/B/B.py")));
        assert!(paths.is_in_addin_folder(Path::new("/root/samples/cpp-addins/C/C.ts")));
        assert!(!paths.is_in_addin_folder(Path::new("/root/programs/Scripts/D/D.py")));
        assert!(!paths.is_in_addin_folder(Path::new("/root/samples/python-scripts/E/E.py")));
        let mut moved = paths.clone();
        moved.default_programs = PathBuf::from("/elsewhere");
        assert!(!moved.is_in_addin_folder(Path::new("/elsewhere/AddIns/F/F.py")));
        assert!(moved.is_in_addin_folder(Path::new("/root/programs/AddIns/F/F.py")));
        assert_eq!(
            paths.samples.scan_order()[4],
            Path::new("/root/samples/typescript")
        );
    }
}

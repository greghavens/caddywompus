//! The public enumerations of script management and the host's own classifications.
//!
//! Public enum values are 0-based in declaration order, as every binding sees them. The
//! host classifications (language host from the entry extension, program kind from the
//! manifest `type`) follow the script manager's rules: both comparisons are case-sensitive.

use crate::error::{AddinError, AddinResult};

/// `cw.core.ProgrammingLanguages`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ProgrammingLanguage {
    /// `PromptForLanguage`: ask the user (preferences only).
    PromptForLanguage = 0,
    /// `PythonProgrammingLanguage`.
    Python = 1,
    /// `CPPProgramminglanguage` (the public spelling has a lower-case "l").
    Cpp = 2,
    /// `TypeScriptProgrammingLanguage`.
    TypeScript = 3,
}

impl ProgrammingLanguage {
    /// The numeric value.
    #[must_use]
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The language for a numeric value.
    #[must_use]
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::PromptForLanguage),
            1 => Some(Self::Python),
            2 => Some(Self::Cpp),
            3 => Some(Self::TypeScript),
            _ => None,
        }
    }

    /// The public member name.
    #[must_use]
    pub const fn api_name(self) -> &'static str {
        match self {
            Self::PromptForLanguage => "PromptForLanguage",
            Self::Python => "PythonProgrammingLanguage",
            Self::Cpp => "CPPProgramminglanguage",
            Self::TypeScript => "TypeScriptProgrammingLanguage",
        }
    }

    /// The language host that runs programs of this language; none for `PromptForLanguage`.
    #[must_use]
    pub const fn host_type(self) -> Option<HostType> {
        match self {
            Self::PromptForLanguage => None,
            Self::Python => Some(HostType::Python),
            Self::Cpp => Some(HostType::Cpp),
            Self::TypeScript => Some(HostType::TypeScript),
        }
    }
}

/// `cw.core.OperatingSystems`. There is no Linux value.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum OperatingSystem {
    /// `WindowsOperatingSystem`.
    Windows = 0,
    /// `MacOperatingSystem`.
    Mac = 1,
    /// `WindowsAndMacOperatingSystem`.
    WindowsAndMac = 2,
}

impl OperatingSystem {
    /// The numeric value.
    #[must_use]
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The value for a number.
    #[must_use]
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Windows),
            1 => Some(Self::Mac),
            2 => Some(Self::WindowsAndMac),
            _ => None,
        }
    }

    /// Reads a manifest `supportedOS` text. Case-sensitive, in this order: exactly `mac`,
    /// exactly `windows`, then any text holding both `windows` and `mac` anywhere; anything
    /// else (`linux`, `windows|linux`, `Windows`, the empty text) is an API error.
    pub fn from_supported_os(text: &str) -> AddinResult<Self> {
        if text == "mac" {
            Ok(Self::Mac)
        } else if text == "windows" {
            Ok(Self::Windows)
        } else if text.contains("windows") && text.contains("mac") {
            Ok(Self::WindowsAndMac)
        } else {
            Err(AddinError::bad_call(format!(
                "the supported operating system text '{text}' names no known target"
            )))
        }
    }

    /// The manifest `supportedOS` text the host writes for this value.
    #[must_use]
    pub const fn supported_os_text(self) -> &'static str {
        match self {
            Self::Windows => "windows",
            Self::Mac => "mac",
            Self::WindowsAndMac => "windows|mac",
        }
    }
}

/// `cw.core.ScriptSourceLocations`: where a program was found, as the API reports it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ScriptSourceLocation {
    /// `AppStoreScriptSourceLocation`.
    AppStore = 0,
    /// `OtherInstalledScriptSourceLocation`.
    OtherInstalled = 1,
    /// `UserDefinedScriptSourceLocation`.
    UserDefined = 2,
    /// `InternalScriptSourceLocation`.
    Internal = 3,
    /// `SamplesScriptSourceLocation`.
    Samples = 4,
    /// `LinkedScriptSourceLocation`.
    Linked = 5,
}

impl ScriptSourceLocation {
    /// The numeric value.
    #[must_use]
    pub const fn value(self) -> i32 {
        self as i32
    }
}

/// `cw.core.LogLevels`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum LogLevel {
    /// `ErrorLogLevel`.
    Error = 0,
    /// `WarningLogLevel`.
    Warning = 1,
    /// `InfoLogLevel`.
    Info = 2,
}

/// `cw.core.LogTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum LogType {
    /// `FileLogType`: appended to the application log file with the level.
    File = 0,
    /// `ConsoleLogType`: the message alone, written to the text-command console.
    Console = 1,
}

/// The language host a program runs in, decided by its entry file's extension.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum HostType {
    /// A native module exporting `run` and, for add-ins, `stop`.
    Cpp = 0,
    /// The embedded Python interpreter.
    Python = 2,
    /// The embedded TypeScript runtime.
    TypeScript = 3,
}

impl HostType {
    /// The numeric host type.
    #[must_use]
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The host for an entry extension (without the dot): `dll` is C++, `ts` TypeScript,
    /// and anything else, `py` included, Python. Case-sensitive; `js` is never an entry.
    #[must_use]
    pub fn from_extension(extension: &str) -> Self {
        match extension {
            "dll" => Self::Cpp,
            "ts" => Self::TypeScript,
            _ => Self::Python,
        }
    }

    /// The public language of this host.
    #[must_use]
    pub const fn language(self) -> ProgrammingLanguage {
        match self {
            Self::Cpp => ProgrammingLanguage::Cpp,
            Self::Python => ProgrammingLanguage::Python,
            Self::TypeScript => ProgrammingLanguage::TypeScript,
        }
    }

    /// The entry-file extension (without the dot) a program of this host is written with.
    #[must_use]
    pub const fn entry_extension(self) -> &'static str {
        match self {
            Self::Cpp => "dll",
            Self::Python => "py",
            Self::TypeScript => "ts",
        }
    }
}

/// The entry-file extensions discovery accepts, without the dot (case-sensitive).
pub const ENTRY_EXTENSIONS: [&str; 3] = ["py", "dll", "ts"];

/// Whether an extension (without the dot) names an entry file.
#[must_use]
pub fn is_entry_extension(extension: &str) -> bool {
    ENTRY_EXTENSIONS.contains(&extension)
}

/// The kind of a program, from its manifest `type`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ScriptKind {
    /// `type` is exactly `script`.
    Script = 0,
    /// `type` is any other string, the empty string included.
    AddIn = 1,
    /// The manifest has no `type` (or could not be read): neither kind.
    Unknown = 2,
}

impl ScriptKind {
    /// The kind for a manifest `type` value: `None` when the key is absent.
    #[must_use]
    pub fn from_manifest_type(value: Option<&str>) -> Self {
        match value {
            None => Self::Unknown,
            Some("script") => Self::Script,
            Some(_) => Self::AddIn,
        }
    }

    /// The numeric kind.
    #[must_use]
    pub const fn value(self) -> i32 {
        self as i32
    }
}

/// The location type the scan passes when it registers a program; this integer is what
/// the per-user store keeps in each record's `location` field.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum LocationType {
    /// The contents of an installed store bundle.
    BundleContent = 1,
    /// The standard installed add-in folder (store installs).
    StandardInstalled = 2,
    /// The user's add-in and script folders and the user's linked folders.
    User = 3,
    /// The internal add-ins delivered with the application.
    Internal = 4,
    /// The shipped sample roots.
    Samples = 5,
}

impl LocationType {
    /// The numeric location type.
    #[must_use]
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// The location type for a number.
    #[must_use]
    pub const fn from_value(value: i32) -> Option<Self> {
        match value {
            1 => Some(Self::BundleContent),
            2 => Some(Self::StandardInstalled),
            3 => Some(Self::User),
            4 => Some(Self::Internal),
            5 => Some(Self::Samples),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn public_values_follow_declaration_order() {
        assert_eq!(ProgrammingLanguage::PromptForLanguage.value(), 0);
        assert_eq!(ProgrammingLanguage::Cpp.value(), 2);
        assert_eq!(
            ProgrammingLanguage::Cpp.api_name(),
            "CPPProgramminglanguage"
        );
        assert_eq!(ProgrammingLanguage::TypeScript.value(), 3);
        assert_eq!(OperatingSystem::WindowsAndMac.value(), 2);
        assert_eq!(ScriptSourceLocation::AppStore.value(), 0);
        assert_eq!(ScriptSourceLocation::Linked.value(), 5);
        assert_eq!(LogLevel::Info as i32, 2);
        assert_eq!(LogType::Console as i32, 1);
        for value in 0..4 {
            assert_eq!(
                ProgrammingLanguage::from_value(value).map(ProgrammingLanguage::value),
                Some(value)
            );
        }
        assert_eq!(ProgrammingLanguage::from_value(4), None);
    }

    #[test]
    fn supported_os_mapping_is_ordered_and_case_sensitive() {
        assert_eq!(
            OperatingSystem::from_supported_os("mac"),
            Ok(OperatingSystem::Mac)
        );
        assert_eq!(
            OperatingSystem::from_supported_os("windows"),
            Ok(OperatingSystem::Windows)
        );
        for both in [
            "windows|mac",
            "windows|mac|linux",
            "mac|windows",
            "xmacwindowsx",
        ] {
            assert_eq!(
                OperatingSystem::from_supported_os(both),
                Ok(OperatingSystem::WindowsAndMac),
                "{both}"
            );
        }
        for bad in ["linux", "windows|linux", "Windows", "MAC", ""] {
            let error = OperatingSystem::from_supported_os(bad).unwrap_err();
            assert_eq!(error.code().value(), 3, "{bad}");
        }
        for os in [
            OperatingSystem::Windows,
            OperatingSystem::Mac,
            OperatingSystem::WindowsAndMac,
        ] {
            assert_eq!(
                OperatingSystem::from_supported_os(os.supported_os_text()),
                Ok(os)
            );
        }
    }

    #[test]
    fn host_from_extension_is_case_sensitive_and_ignores_js() {
        assert_eq!(HostType::from_extension("dll"), HostType::Cpp);
        assert_eq!(HostType::from_extension("ts"), HostType::TypeScript);
        assert_eq!(HostType::from_extension("py"), HostType::Python);
        assert_eq!(HostType::from_extension("TS"), HostType::Python);
        assert!(!is_entry_extension("js"));
        assert!(!is_entry_extension("PY"));
        assert!(is_entry_extension("ts"));
        assert_eq!(HostType::Cpp.language(), ProgrammingLanguage::Cpp);
        assert_eq!(HostType::Python.value(), 2);
        assert_eq!(
            ProgrammingLanguage::TypeScript.host_type(),
            Some(HostType::TypeScript)
        );
        assert_eq!(ProgrammingLanguage::PromptForLanguage.host_type(), None);
    }

    #[test]
    fn kind_is_script_only_for_the_exact_word() {
        assert_eq!(
            ScriptKind::from_manifest_type(Some("script")),
            ScriptKind::Script
        );
        for other in ["Script", "addin", "Addin", "", "scripts"] {
            assert_eq!(
                ScriptKind::from_manifest_type(Some(other)),
                ScriptKind::AddIn
            );
        }
        assert_eq!(ScriptKind::from_manifest_type(None), ScriptKind::Unknown);
        assert_eq!(ScriptKind::Unknown.value(), 2);
    }

    #[test]
    fn location_types_round_trip() {
        for value in 1..=5 {
            assert_eq!(
                LocationType::from_value(value).map(LocationType::value),
                Some(value)
            );
        }
        assert_eq!(LocationType::from_value(0), None);
        assert_eq!(LocationType::from_value(6), None);
    }
}

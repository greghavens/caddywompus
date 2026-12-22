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

/// The kind of a program.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ScriptKind {
    /// A script: ends when `run` returns unless it turns auto-terminate off.
    Script = 0,
    /// An add-in: keeps running until stopped.
    AddIn = 1,
    /// Neither: only the stand-alone manifest probe produces it (no `type` key, or no
    /// readable manifest); registered programs are always a script or an add-in.
    Unknown = 2,
}

impl ScriptKind {
    /// The stand-alone manifest probe (used when a folder is linked or loaded by a text
    /// command): exactly `script` is a script, any other string an add-in, and a missing
    /// key unknown.
    #[must_use]
    pub fn probe_manifest_type(value: Option<&str>) -> Self {
        match value {
            None => Self::Unknown,
            Some("script") => Self::Script,
            Some(_) => Self::AddIn,
        }
    }

    /// The manifest reader's rule for a registered program: with a `type` key the program
    /// is an add-in only when the value is exactly the string `addin` (any other value,
    /// a non-string included, makes it a script); without the key it is an add-in when its
    /// entry path lies in one of the add-in folders, otherwise a script.
    #[must_use]
    pub fn from_reader(type_value: Option<&serde_json::Value>, in_addin_folder: bool) -> Self {
        match type_value {
            Some(serde_json::Value::String(text)) if text == "addin" => Self::AddIn,
            Some(_) => Self::Script,
            None if in_addin_folder => Self::AddIn,
            None => Self::Script,
        }
    }

    /// The probe's kind for a program the reader classified: unknown probes count as
    /// scripts.
    #[must_use]
    pub const fn probe_as_registered(self) -> Self {
        match self {
            Self::Unknown => Self::Script,
            other => other,
        }
    }

    /// The numeric kind.
    #[must_use]
    pub const fn value(self) -> i32 {
        self as i32
    }
}

/// The location type a record carries; this integer is what the per-user store keeps in
/// each record's `location` field. Values outside the known set can come back from the
/// store and are kept as they are.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct LocationType(pub i32);

impl LocationType {
    /// No stored location (a restored record without the key); reads as linked.
    pub const UNSET: Self = Self(0);
    /// The contents of a store bundle under the App Store root.
    pub const APP_STORE_BUNDLE: Self = Self(1);
    /// The standard installed add-in folder.
    pub const STANDARD_INSTALLED: Self = Self(2);
    /// The user's add-in and script folders.
    pub const USER: Self = Self(3);
    /// The internal add-ins delivered with the application.
    pub const INTERNAL: Self = Self(4);
    /// The shipped sample roots.
    pub const SAMPLES: Self = Self(5);
    /// A linked folder.
    pub const LINKED: Self = Self(6);

    /// The numeric location type.
    #[must_use]
    pub const fn value(self) -> i32 {
        self.0
    }

    /// Whether the record counts as linked (6, or 0 for a restored record without a
    /// stored location).
    #[must_use]
    pub const fn is_linked(self) -> bool {
        matches!(self.0, 0 | 6)
    }

    /// `Script.location`; an unknown value is an internal error (code 2).
    pub fn api_location(self) -> AddinResult<ScriptSourceLocation> {
        match self.0 {
            1 => Ok(ScriptSourceLocation::AppStore),
            2 => Ok(ScriptSourceLocation::OtherInstalled),
            3 => Ok(ScriptSourceLocation::UserDefined),
            4 => Ok(ScriptSourceLocation::Internal),
            5 => Ok(ScriptSourceLocation::Samples),
            0 | 6 => Ok(ScriptSourceLocation::Linked),
            other => Err(AddinError::internal(format!(
                "the stored location {other} is not a known program location"
            ))),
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
    fn probe_is_script_only_for_the_exact_word() {
        assert_eq!(
            ScriptKind::probe_manifest_type(Some("script")),
            ScriptKind::Script
        );
        for other in ["Script", "addin", "Addin", "", "scripts"] {
            assert_eq!(
                ScriptKind::probe_manifest_type(Some(other)),
                ScriptKind::AddIn
            );
        }
        assert_eq!(ScriptKind::probe_manifest_type(None), ScriptKind::Unknown);
        assert_eq!(
            ScriptKind::Unknown.probe_as_registered(),
            ScriptKind::Script
        );
        assert_eq!(ScriptKind::Unknown.value(), 2);
    }

    #[test]
    fn reader_kind_is_add_in_only_for_the_exact_word() {
        use serde_json::Value;
        let addin = Value::from("addin");
        assert_eq!(
            ScriptKind::from_reader(Some(&addin), false),
            ScriptKind::AddIn
        );
        for other in [
            Value::from("AddIn"),
            Value::from("script"),
            Value::from(""),
            Value::from(1),
        ] {
            assert_eq!(
                ScriptKind::from_reader(Some(&other), true),
                ScriptKind::Script
            );
        }
        assert_eq!(ScriptKind::from_reader(None, true), ScriptKind::AddIn);
        assert_eq!(ScriptKind::from_reader(None, false), ScriptKind::Script);
    }

    #[test]
    fn locations_map_to_the_public_enum() {
        let cases = [
            (
                LocationType::APP_STORE_BUNDLE,
                ScriptSourceLocation::AppStore,
            ),
            (
                LocationType::STANDARD_INSTALLED,
                ScriptSourceLocation::OtherInstalled,
            ),
            (LocationType::USER, ScriptSourceLocation::UserDefined),
            (LocationType::INTERNAL, ScriptSourceLocation::Internal),
            (LocationType::SAMPLES, ScriptSourceLocation::Samples),
            (LocationType::LINKED, ScriptSourceLocation::Linked),
            (LocationType::UNSET, ScriptSourceLocation::Linked),
        ];
        for (location, expected) in cases {
            assert_eq!(location.api_location(), Ok(expected));
        }
        assert!(LocationType::LINKED.is_linked());
        assert!(LocationType::UNSET.is_linked());
        assert!(!LocationType::USER.is_linked());
        let error = LocationType(7).api_location().unwrap_err();
        assert_eq!(error.code().value(), 2);
    }
}

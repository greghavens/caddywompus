//! Creating programs: `ScriptInput`, `Scripts.createScriptInput` and `Scripts.addNew`.
//!
//! **`createScriptInput(name, language, isAddIn)`** rejects an empty name, then
//! `PromptForLanguage` or an unknown language, both with the raw API's
//! `InternalValidationError : input` (code 2), then a session without a UI (code 3).
//! The input starts with an empty description, author and version, the target text
//! `windows|mac`, run-on-startup off, and the target folder
//! `<defaultPathForScriptsAndAddIns>/Scripts` or `/AddIns` (created when missing).
//!
//! **`addNew(input)`** builds `<targetFolder>/<name>/<name>.<ext>`:
//!
//! 1. an entry path already known is a name-exists failure;
//! 2. the program folder is created;
//! 3. the manifest template of the language and kind is filled in and written as
//!    `<name>.manifest`, unless a manifest is already there;
//! 4. the language's files are made (see [`add_new`]); a file that already exists stops the
//!    creation, and files written so far stay;
//! 5. the program enters the table at once (not the per-user list), read through the
//!    manifest reader, with the location of its resolved entry path; it is not run.
//!
//! Every failure is code 3 with a message naming what failed.

use std::path::{Path, PathBuf};

use crate::enums::{HostType, LocationType, OperatingSystem, ProgrammingLanguage, ScriptKind};
use crate::error::{AddinError, AddinResult, api};
use crate::json::{JsonObject, JsonValue, to_formatted};
use crate::manager::{ScriptManager, ScriptRecord};
use crate::manifest::Manifest;
use crate::paths::EntryPath;

/// `cw.core.ScriptInput`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ScriptInput {
    name: String,
    description: String,
    author: String,
    version: String,
    supported_os: String,
    target_folder: String,
    language: ProgrammingLanguage,
    is_add_in: bool,
    run_on_startup: bool,
}

/// A path in generic form: back slashes become forward slashes and runs of separators
/// collapse to one. Relative paths stay relative.
#[must_use]
pub fn generic_form(path: &str) -> String {
    let mut out = String::with_capacity(path.len());
    for character in path.chars() {
        let character = if character == '\\' { '/' } else { character };
        if character == '/' && out.ends_with('/') {
            continue;
        }
        out.push(character);
    }
    out
}

fn checked_folder(path: Option<&str>) -> AddinResult<String> {
    let path = path.ok_or_else(|| AddinError::bad_call("the target folder is missing"))?;
    if !Path::new(path).is_dir() {
        return Err(AddinError::bad_call(format!(
            "the target folder {path} is not an existing folder"
        )));
    }
    Ok(generic_form(path))
}

fn checked_language(value: i32) -> AddinResult<ProgrammingLanguage> {
    match ProgrammingLanguage::from_value(value) {
        Some(ProgrammingLanguage::PromptForLanguage) | None => Err(AddinError::bad_call(format!(
            "{value} is not a programming language a program can be written in"
        ))),
        Some(language) => Ok(language),
    }
}

impl ScriptInput {
    /// `Scripts.createScriptInput(name, programmingLanguage, isAddIn)`.
    pub fn create(
        manager: &ScriptManager,
        name: Option<&str>,
        programming_language: i32,
        is_add_in: bool,
    ) -> AddinResult<Self> {
        api(|| {
            let name = match name {
                Some(name) if !name.is_empty() => name,
                // The raw API raises its input-validation error (code 2) when the
                // input cannot be made.
                _ => return Err(AddinError::internal("InternalValidationError : input")),
            };
            let language = match checked_language(programming_language) {
                Ok(language) => language,
                Err(_) => {
                    return Err(AddinError::internal("InternalValidationError : input"));
                }
            };
            if !manager.ui_available() {
                return Err(AddinError::bad_call(
                    "a new program needs a user interface session",
                ));
            }
            let folder = if is_add_in {
                manager.paths().user_addins()
            } else {
                manager.paths().user_scripts()
            };
            std::fs::create_dir_all(&folder).map_err(|error| {
                AddinError::bad_call(format!(
                    "the folder {} could not be created: {error}",
                    folder.display()
                ))
            })?;
            let target_folder = checked_folder(Some(&folder.to_string_lossy()))?;
            Ok(Self {
                name: name.to_owned(),
                description: String::new(),
                author: String::new(),
                version: String::new(),
                supported_os: OperatingSystem::WindowsAndMac
                    .supported_os_text()
                    .to_owned(),
                target_folder,
                language,
                is_add_in,
                run_on_startup: false,
            })
        })
    }

    /// `name`.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `name = value`: a missing or empty name is code 3.
    pub fn set_name(&mut self, value: Option<&str>) -> AddinResult<()> {
        api(|| match value {
            Some(name) if !name.is_empty() => {
                self.name = name.to_owned();
                Ok(())
            }
            _ => Err(AddinError::bad_call("the program name is empty")),
        })
    }

    /// `description`.
    #[must_use]
    pub fn description(&self) -> &str {
        &self.description
    }

    /// `description = value`: a missing value stores the empty text.
    pub fn set_description(&mut self, value: Option<&str>) {
        self.description = value.unwrap_or_default().to_owned();
    }

    /// `author`.
    #[must_use]
    pub fn author(&self) -> &str {
        &self.author
    }

    /// `author = value`: only a missing value is code 3.
    pub fn set_author(&mut self, value: Option<&str>) -> AddinResult<()> {
        api(|| {
            self.author = value
                .ok_or_else(|| AddinError::bad_call("the author is missing"))?
                .to_owned();
            Ok(())
        })
    }

    /// `version`.
    #[must_use]
    pub fn version(&self) -> &str {
        &self.version
    }

    /// `version = value`: only a missing value is code 3.
    pub fn set_version(&mut self, value: Option<&str>) -> AddinResult<()> {
        api(|| {
            self.version = value
                .ok_or_else(|| AddinError::bad_call("the version is missing"))?
                .to_owned();
            Ok(())
        })
    }

    /// The stored target text (`windows`, `mac` or `windows|mac`).
    #[must_use]
    pub fn supported_os_text(&self) -> &str {
        &self.supported_os
    }

    /// `targetOperatingSystem`: exactly `mac`, `windows` or `windows|mac`; any other text
    /// is code 3.
    pub fn target_operating_system(&self) -> AddinResult<OperatingSystem> {
        api(|| match self.supported_os.as_str() {
            "mac" => Ok(OperatingSystem::Mac),
            "windows" => Ok(OperatingSystem::Windows),
            "windows|mac" => Ok(OperatingSystem::WindowsAndMac),
            other => Err(AddinError::bad_call(format!(
                "the target text '{other}' names no known target"
            ))),
        })
    }

    /// `targetOperatingSystem = value`: 0, 1 or 2; anything else is code 3.
    pub fn set_target_operating_system(&mut self, value: i32) -> AddinResult<()> {
        api(|| {
            let os = OperatingSystem::from_value(value).ok_or_else(|| {
                AddinError::bad_call(format!("{value} is not an operating system"))
            })?;
            self.supported_os = os.supported_os_text().to_owned();
            Ok(())
        })
    }

    /// `targetFolder`: the stored folder while it exists, otherwise its parent.
    #[must_use]
    pub fn target_folder(&self) -> String {
        if Path::new(&self.target_folder).is_dir() {
            self.target_folder.clone()
        } else {
            Path::new(&self.target_folder)
                .parent()
                .map(|parent| parent.to_string_lossy().into_owned())
                .unwrap_or_default()
        }
    }

    /// `targetFolder = path`: a missing value, a path that does not exist and a path that
    /// is not a folder are code 3; the path is stored in generic form.
    pub fn set_target_folder(&mut self, path: Option<&str>) -> AddinResult<()> {
        api(|| {
            self.target_folder = checked_folder(path)?;
            Ok(())
        })
    }

    /// `programmingLanguage`.
    #[must_use]
    pub const fn programming_language(&self) -> ProgrammingLanguage {
        self.language
    }

    /// `programmingLanguage = value`: `PromptForLanguage` and unknown values are code 3.
    pub fn set_programming_language(&mut self, value: i32) -> AddinResult<()> {
        api(|| {
            self.language = checked_language(value)?;
            Ok(())
        })
    }

    /// `isAddIn`.
    #[must_use]
    pub const fn is_add_in(&self) -> bool {
        self.is_add_in
    }

    /// `isAddIn = value`; turning it off also turns run-on-startup off. The target folder
    /// does not follow.
    pub fn set_is_add_in(&mut self, value: bool) {
        self.is_add_in = value;
        if !value {
            self.run_on_startup = false;
        }
    }

    /// `runOnStartup`.
    #[must_use]
    pub const fn run_on_startup(&self) -> bool {
        self.run_on_startup
    }

    /// `runOnStartup = value`: only an add-in input accepts it (code 3 otherwise).
    pub fn set_run_on_startup(&mut self, value: bool) -> AddinResult<()> {
        api(|| {
            if !self.is_add_in {
                return Err(AddinError::bad_call(
                    "only add-ins can be set to run on startup",
                ));
            }
            self.run_on_startup = value;
            Ok(())
        })
    }

    fn host_type(&self) -> HostType {
        self.language.host_type().unwrap_or(HostType::Python)
    }

    fn kind(&self) -> ScriptKind {
        if self.is_add_in {
            ScriptKind::AddIn
        } else {
            ScriptKind::Script
        }
    }

    fn targets_windows(&self) -> bool {
        matches!(self.supported_os.as_str(), "windows|mac" | "windows")
    }

    fn targets_mac(&self) -> bool {
        matches!(self.supported_os.as_str(), "windows|mac" | "mac")
    }
}

/// The template folder's name for a language.
#[must_use]
pub const fn language_folder(host_type: HostType) -> &'static str {
    match host_type {
        HostType::Python => "Python",
        HostType::TypeScript => "TypeScript",
        HostType::Cpp => "CPP",
    }
}

/// The file stem a template folder uses for the entry and the manifest.
#[must_use]
pub const fn template_stem(host_type: HostType, is_add_in: bool) -> &'static str {
    match (host_type, is_add_in) {
        (HostType::Cpp, _) => "DEFAULT",
        (_, false) => "default",
        (_, true) => "defaultaddin",
    }
}

fn template_folder(manager: &ScriptManager, input: &ScriptInput) -> PathBuf {
    manager
        .paths()
        .templates
        .join(language_folder(input.host_type()))
        .join(if input.is_add_in {
            "DefaultAddIn"
        } else {
            "Default"
        })
}

fn exists_error(path: &Path) -> AddinError {
    AddinError::bad_call(format!("{} already exists", path.display()))
}

fn io_error(what: &str, path: &Path, error: &std::io::Error) -> AddinError {
    AddinError::bad_call(format!("{what} {}: {error}", path.display()))
}

/// Copies one file; an existing target stops the creation.
fn copy_new(from: &Path, to: &Path) -> AddinResult<()> {
    if to.exists() {
        return Err(exists_error(to));
    }
    std::fs::copy(from, to)
        .map(|_| ())
        .map_err(|error| io_error("could not create", to, &error))
}

fn write_new(to: &Path, text: &str) -> AddinResult<()> {
    if to.exists() {
        return Err(exists_error(to));
    }
    std::fs::write(to, text).map_err(|error| io_error("could not write", to, &error))
}

/// The entries of a folder in listing order: names compared upper-cased.
fn listing(folder: &Path) -> Vec<PathBuf> {
    let mut entries: Vec<PathBuf> = std::fs::read_dir(folder)
        .map(|read| read.filter_map(|entry| Some(entry.ok()?.path())).collect())
        .unwrap_or_default();
    entries.sort_by_key(|path| {
        path.file_name()
            .map(|name| name.to_string_lossy().to_uppercase())
            .unwrap_or_default()
    });
    entries
}

/// Copies the regular files under `from` into `to`, depth first in listing order, keeping
/// their sub-paths; each folder is made just before its first file. Files named `skip` are
/// left out.
fn copy_tree(from: &Path, to: &Path, skip: Option<&str>) -> AddinResult<()> {
    for path in listing(from) {
        let name = path.file_name().unwrap_or_default();
        if path.is_dir() {
            copy_tree(&path, &to.join(name), skip)?;
        } else if path.is_file() {
            if skip.is_some_and(|skip| name == skip) {
                continue;
            }
            std::fs::create_dir_all(to)
                .map_err(|error| io_error("could not create", to, &error))?;
            copy_new(&path, &to.join(name))?;
        }
    }
    Ok(())
}

/// The manifest a new program gets: the template's object with `product` set to
/// `Fusion`, `author`, the `""` entry of `description`, `supportedOS` and `version` set,
/// then (add-ins) `runOnStartup`, then (C++) `sourcewindows` and `sourcemac` for the
/// targets that include them. Keys already in the template keep their place.
pub fn fill_manifest(template: &mut JsonObject, input: &ScriptInput) {
    template.set("product", "Fusion");
    template.set("author", input.author.as_str());
    match template
        .get_mut("description")
        .and_then(JsonValue::as_object_mut)
    {
        Some(map) => map.set("", input.description.as_str()),
        None => template.set(
            "description",
            JsonObject::new().with("", input.description.as_str()),
        ),
    }
    template.set("supportedOS", input.supported_os.as_str());
    template.set("version", input.version.as_str());
    if input.is_add_in {
        template.set("runOnStartup", input.run_on_startup);
    }
    if input.host_type() == HostType::Cpp {
        if input.targets_windows() {
            template.set("sourcewindows", format!("{}.vcxproj", input.name));
        }
        if input.targets_mac() {
            template.set("sourcemac", format!("{}.xcodeproj", input.name));
        }
    }
}

fn write_manifest(manager: &ScriptManager, input: &ScriptInput, folder: &Path) -> AddinResult<()> {
    let target = folder.join(format!("{}.manifest", input.name));
    if target.exists() {
        return Ok(());
    }
    let template_path = template_folder(manager, input).join(format!(
        "{}.manifest",
        template_stem(input.host_type(), input.is_add_in)
    ));
    let text = std::fs::read_to_string(&template_path).map_err(|error| {
        io_error(
            "could not read the manifest template",
            &template_path,
            &error,
        )
    })?;
    let mut value = JsonValue::parse(&text).map_err(|error| {
        AddinError::bad_call(format!(
            "the manifest template {} is not valid: {error}",
            template_path.display()
        ))
    })?;
    let object = value.as_object_mut().ok_or_else(|| {
        AddinError::bad_call(format!(
            "the manifest template {} is not an object",
            template_path.display()
        ))
    })?;
    fill_manifest(object, input);
    std::fs::write(&target, to_formatted(&value))
        .map_err(|error| io_error("could not write", &target, &error))
}

fn python_files(
    manager: &ScriptManager,
    input: &ScriptInput,
    folder: &Path,
    entry: &Path,
    launch_port: i32,
) -> AddinResult<()> {
    manager.write_launch_config(folder, launch_port);
    let template = template_folder(manager, input);
    let source = template.join(format!(
        "{}.py",
        template_stem(HostType::Python, input.is_add_in)
    ));
    copy_new(&source, entry)?;
    copy_tree(&template.join("files"), folder, None)
}

/// The comment a TypeScript entry starts as when the template has no entry file.
pub const TYPESCRIPT_FALLBACK: &str = "// A TypeScript program\n";

/// The placeholder of the TypeScript configuration template that becomes the API
/// declarations folder.
pub const API_FOLDER_PLACEHOLDER: &str = "<path-to-api-folder>";

/// The placeholder of the TypeScript launch template that becomes the TypeScript
/// debugging port. It is filled only in the launch file, never in `tsconfig.json`.
pub const TS_DEBUG_PORT_PLACEHOLDER: &str = "<ts-debug-port>";

fn typescript_files(
    manager: &ScriptManager,
    input: &ScriptInput,
    folder: &Path,
    entry: &Path,
) -> AddinResult<()> {
    let template = template_folder(manager, input);
    let source = template.join(format!(
        "{}.ts",
        template_stem(HostType::TypeScript, input.is_add_in)
    ));
    if source.is_file() {
        copy_new(&source, entry)?;
    } else {
        write_new(entry, TYPESCRIPT_FALLBACK)?;
    }
    copy_tree(&template.join("files"), folder, Some("tsconfig.json"))?;
    let languages = &manager.paths().templates.join("TypeScript");
    let vscode = folder.join(".vscode");
    std::fs::create_dir_all(&vscode)
        .map_err(|error| io_error("could not create", &vscode, &error))?;
    let launch = vscode.join("launch.json");
    if !launch.exists() {
        copy_new(&languages.join("vscode").join("launch.json"), &launch)?;
    }
    let launch_text = std::fs::read_to_string(&launch)
        .map_err(|error| io_error("could not read", &launch, &error))?;
    if launch_text.contains(TS_DEBUG_PORT_PLACEHOLDER) {
        let port = manager.ts_debug_port().to_string();
        std::fs::write(
            &launch,
            launch_text.replace(TS_DEBUG_PORT_PLACEHOLDER, &port),
        )
        .map_err(|error| io_error("could not write", &launch, &error))?;
    }
    let config_template = languages.join("tsconfig.template.json");
    let text = std::fs::read_to_string(&config_template).map_err(|error| {
        io_error(
            "could not read the configuration template",
            &config_template,
            &error,
        )
    })?;
    let api_folder = generic_form(&manager.paths().typescript_api.to_string_lossy());
    write_new(
        &folder.join("tsconfig.json"),
        &text.replace(API_FOLDER_PLACEHOLDER, &api_folder),
    )
}

#[cfg(unix)]
fn open_permissions(path: &Path) -> AddinResult<()> {
    use std::os::unix::fs::PermissionsExt;
    std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o777))
        .map_err(|error| io_error("could not open the permissions of", path, &error))
}

#[cfg(not(unix))]
fn open_permissions(_path: &Path) -> AddinResult<()> {
    Ok(())
}

fn substituted(text: &str, pairs: &[(&str, &str)]) -> String {
    text.lines()
        .map(|line| {
            pairs
                .iter()
                .fold(line.to_owned(), |line, (from, to)| line.replace(from, to))
        })
        .map(|line| line + "\n")
        .collect()
}

fn cpp_files(manager: &ScriptManager, input: &ScriptInput, folder: &Path) -> AddinResult<()> {
    let name = &input.name;
    let library = folder.join(format!("{name}.{}", HostType::Cpp.entry_extension()));
    let mac_library = folder.join(format!("{name}.dylib"));
    let source = folder.join(format!("{name}.cpp"));
    let project = folder.join(format!("{name}.vcxproj"));
    let xcode_folder = folder.join(format!("{name}.xcodeproj"));
    let xcode = xcode_folder.join("project.pbxproj");
    if let Some(existing) = [&library, &source, &project, &mac_library, &xcode]
        .into_iter()
        .find(|path| path.exists())
    {
        return Err(exists_error(existing));
    }
    let template = template_folder(manager, input);
    if input.targets_windows() {
        copy_new(
            &template.join(format!("DEFAULT.{}", HostType::Cpp.entry_extension())),
            &library,
        )?;
        open_permissions(&library)?;
    }
    if input.targets_mac() {
        copy_new(&template.join("DEFAULT.dylib"), &mac_library)?;
        open_permissions(&mac_library)?;
    }
    copy_new(&template.join("DEFAULT.cpp"), &source)?;
    let icon = if input.is_add_in {
        "AddInIcon.svg"
    } else {
        "ScriptIcon.svg"
    };
    copy_new(&template.join(icon), &folder.join(icon))?;
    let sdk = generic_form(&manager.paths().api_data.join("CPP").to_string_lossy());
    if input.targets_windows() {
        let template_project = template.join("DEFAULT.vcxproj");
        let text = std::fs::read_to_string(&template_project)
            .map_err(|error| io_error("could not read", &template_project, &error))?;
        let lib = format!("{sdk}/lib");
        let include = format!("{sdk}/include");
        write_new(
            &project,
            &substituted(
                &text,
                &[
                    ("../lib", &lib),
                    ("../include", &include),
                    ("DEFAULT", name),
                ],
            ),
        )?;
    }
    if input.targets_mac() {
        std::fs::create_dir_all(&xcode_folder)
            .map_err(|error| io_error("could not create", &xcode_folder, &error))?;
        let template_project = template.join("project.pbxproj");
        let text = std::fs::read_to_string(&template_project)
            .map_err(|error| io_error("could not read", &template_project, &error))?;
        let escaped = sdk.replace(' ', "\\ ");
        let include = format!("{escaped}/include");
        let lib = format!("{escaped}/lib");
        write_new(
            &xcode,
            &substituted(
                &text,
                &[
                    ("$SRCROOT/../include", &include),
                    ("$SRCROOT/../lib", &lib),
                    ("DEFAULT", name),
                ],
            ),
        )?;
    }
    Ok(())
}

fn fallback_manifest(input: &ScriptInput) -> Manifest {
    Manifest {
        content: String::new(),
        object: serde_json::Map::new(),
        kind: input.kind(),
        id: String::new(),
        author: input.author.clone(),
        version: input.version.clone(),
        description: input.description.clone(),
        run_on_startup: input.run_on_startup,
        supported_os: input.supported_os.clone(),
        edit_enabled: true,
        icon_filename: String::new(),
        help_filename: String::new(),
        libraries: Vec::new(),
        dynamic_load: None,
        extra_sources: String::new(),
    }
}

/// `Scripts.addNew(input)` (see the module documentation); returns the new program's entry
/// path. A Python program's editor launch file carries `launch_port`.
pub fn add_new(
    manager: &mut ScriptManager,
    input: Option<&ScriptInput>,
    launch_port: i32,
) -> AddinResult<EntryPath> {
    api(|| {
        let input = input.ok_or_else(|| AddinError::bad_call("the script input is missing"))?;
        let host_type = input.host_type();
        let folder = Path::new(&input.target_folder()).join(&input.name);
        let entry_file = folder.join(format!("{}.{}", input.name, host_type.entry_extension()));
        let entry = EntryPath::new(&entry_file);
        if manager.record(&entry).is_some() {
            return Err(AddinError::bad_call(format!(
                "a program named {} already exists there",
                input.name
            )));
        }
        std::fs::create_dir_all(&folder)
            .map_err(|error| io_error("could not create", &folder, &error))?;
        write_manifest(manager, input, &folder)?;
        match host_type {
            HostType::Python => python_files(manager, input, &folder, &entry_file, launch_port)?,
            HostType::TypeScript => typescript_files(manager, input, &folder, &entry_file)?,
            HostType::Cpp => cpp_files(manager, input, &folder)?,
        }
        let in_addin_folder = manager.paths().is_in_addin_folder(&entry_file);
        let manifest = Manifest::read(&entry_file, manager.settings(), in_addin_folder)
            .unwrap_or_else(|_| fallback_manifest(input));
        let location = manager.paths().classify_new(&entry_file);
        let mut record = ScriptRecord::new(entry.clone(), manifest, location, None);
        if location == LocationType::UNSET {
            record.name.clone_from(&input.name);
        }
        manager.insert_record(record);
        Ok(entry)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::ErrorCode;
    use crate::manager::tests::Fixture;

    fn input(
        fixture: &Fixture,
        name: &str,
        language: ProgrammingLanguage,
        add_in: bool,
    ) -> ScriptInput {
        ScriptInput::create(&fixture.manager, Some(name), language.value(), add_in).unwrap()
    }

    #[test]
    fn generic_form_collapses_separators() {
        assert_eq!(generic_form(r"C:\a\\b//c\"), "C:/a/b/c/");
        assert_eq!(generic_form("rel/./x"), "rel/./x");
    }

    #[test]
    fn create_script_input_checks_and_defaults() {
        let mut fixture = Fixture::new();
        assert_eq!(
            ScriptInput::create(&fixture.manager, Some(""), 1, false)
                .unwrap_err()
                .code(),
            ErrorCode::InternalValidation
        );
        assert_eq!(
            ScriptInput::create(&fixture.manager, None, 1, false)
                .unwrap_err()
                .code(),
            ErrorCode::InternalValidation
        );
        assert_eq!(
            ScriptInput::create(&fixture.manager, Some("A"), 0, false)
                .unwrap_err()
                .code(),
            ErrorCode::InternalValidation
        );
        assert_eq!(
            ScriptInput::create(&fixture.manager, Some("A"), 4, false)
                .unwrap_err()
                .code(),
            ErrorCode::InternalValidation
        );
        let script = input(&fixture, "Tool", ProgrammingLanguage::Python, false);
        assert_eq!(script.name(), "Tool");
        assert_eq!(script.description(), "");
        assert_eq!(script.author(), "");
        assert_eq!(script.version(), "");
        assert!(!script.run_on_startup());
        assert_eq!(
            script.target_operating_system(),
            Ok(OperatingSystem::WindowsAndMac)
        );
        assert_eq!(
            script.target_folder(),
            generic_form(&fixture.manager.paths().user_scripts().to_string_lossy())
        );
        let add_in = input(&fixture, "Panel", ProgrammingLanguage::TypeScript, true);
        assert_eq!(
            add_in.target_folder(),
            generic_form(&fixture.manager.paths().user_addins().to_string_lossy())
        );
        fixture.manager.set_ui_available(false);
        assert_eq!(
            ScriptInput::create(&fixture.manager, Some("A"), 1, false)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
    }

    #[test]
    fn script_input_setters() {
        let fixture = Fixture::new();
        let mut script = input(&fixture, "Tool", ProgrammingLanguage::Python, false);
        assert!(script.set_name(Some("")).is_err());
        assert!(script.set_name(None).is_err());
        script.set_name(Some("Other")).unwrap();
        assert_eq!(script.name(), "Other");
        script.set_description(None);
        assert_eq!(script.description(), "");
        assert!(script.set_author(None).is_err());
        script.set_author(Some("")).unwrap();
        script.set_version(Some("1.0")).unwrap();
        assert!(script.set_version(None).is_err());
        assert!(script.set_target_operating_system(3).is_err());
        script.set_target_operating_system(1).unwrap();
        assert_eq!(script.supported_os_text(), "mac");
        assert_eq!(script.target_operating_system(), Ok(OperatingSystem::Mac));
        script.set_target_operating_system(0).unwrap();
        assert_eq!(script.supported_os_text(), "windows");
        assert!(script.set_programming_language(0).is_err());
        script.set_programming_language(2).unwrap();
        assert_eq!(script.programming_language(), ProgrammingLanguage::Cpp);
        assert_eq!(
            script.set_run_on_startup(true).unwrap_err().code(),
            ErrorCode::BadApiCall
        );
        script.set_is_add_in(true);
        script.set_run_on_startup(true).unwrap();
        assert!(script.run_on_startup());
        script.set_is_add_in(false);
        assert!(!script.run_on_startup());
        assert!(!script.is_add_in());
        // The folder setter checks the folder and stores the generic form.
        let custom = fixture.dir.path().join("custom");
        assert!(
            script
                .set_target_folder(Some(&custom.to_string_lossy()))
                .is_err()
        );
        assert!(script.set_target_folder(Some("")).is_err());
        assert!(script.set_target_folder(None).is_err());
        std::fs::create_dir_all(&custom).unwrap();
        let doubled = format!("{}//", custom.display());
        script.set_target_folder(Some(&doubled)).unwrap();
        assert_eq!(script.target_folder(), format!("{}/", custom.display()));
        // A folder removed afterwards reads as its parent.
        std::fs::remove_dir(&custom).unwrap();
        assert_eq!(script.target_folder(), fixture.dir.path().to_string_lossy());
    }

    #[test]
    fn manifest_fill_keeps_template_order_and_appends() {
        let fixture = Fixture::new();
        let mut add_in = input(&fixture, "Box", ProgrammingLanguage::Cpp, true);
        add_in.set_description(Some("Makes boxes"));
        add_in.set_run_on_startup(true).unwrap();
        let mut template = JsonObject::new()
            .with("product", "x")
            .with("type", "addin")
            .with("author", "")
            .with(
                "description",
                JsonObject::new().with("", "").with("1031", "keep"),
            )
            .with("supportedOS", "")
            .with("version", "")
            .with("editEnabled", true)
            .with("iconFilename", "AddInIcon.svg");
        fill_manifest(&mut template, &add_in);
        assert_eq!(
            template.keys().collect::<Vec<_>>(),
            [
                "product",
                "type",
                "author",
                "description",
                "supportedOS",
                "version",
                "editEnabled",
                "iconFilename",
                "runOnStartup",
                "sourcewindows",
                "sourcemac"
            ]
        );
        let description = template.get("description").unwrap().as_object().unwrap();
        assert_eq!(description.get(""), Some(&JsonValue::from("Makes boxes")));
        assert_eq!(description.get("1031"), Some(&JsonValue::from("keep")));
        assert_eq!(
            template.get("sourcemac"),
            Some(&JsonValue::from("Box.xcodeproj"))
        );
        let mut mac_only = add_in.clone();
        mac_only.set_target_operating_system(1).unwrap();
        let mut second = JsonObject::new();
        fill_manifest(&mut second, &mac_only);
        assert!(second.get("sourcewindows").is_none());
        assert!(second.get("sourcemac").is_some());
    }

    #[test]
    fn add_new_python_script() {
        let mut fixture = Fixture::new();
        let mut script = input(&fixture, "Tool", ProgrammingLanguage::Python, false);
        script.set_author(Some("Ann")).unwrap();
        script.set_description(Some("Does things"));
        let entry = add_new(&mut fixture.manager, Some(&script), 0).unwrap();
        let folder = entry.folder();
        assert_eq!(entry.path(), folder.join("Tool.py"));
        for file in [
            "Tool.py",
            "Tool.manifest",
            "ScriptIcon.svg",
            ".vscode/launch.json",
        ] {
            assert!(folder.join(file).is_file(), "{file}");
        }
        let manifest = std::fs::read_to_string(folder.join("Tool.manifest")).unwrap();
        let value = JsonValue::parse(&manifest).unwrap();
        let keys: Vec<&str> = value.as_object().unwrap().keys().collect();
        assert_eq!(
            keys,
            [
                "product",
                "type",
                "author",
                "description",
                "version",
                "supportedOS",
                "editEnabled",
                "iconFilename"
            ]
        );
        assert!(manifest.starts_with("{\n\t\"product\":\t\"Fusion\",\n"));
        let launch = std::fs::read_to_string(folder.join(".vscode/launch.json")).unwrap();
        assert!(launch.contains("\"port\":\t0,"));
        let record = fixture.manager.record(&entry).unwrap();
        assert_eq!(record.kind(), ScriptKind::Script);
        assert_eq!(record.location, LocationType::USER);
        assert_eq!(record.name(), "Tool");
        assert_eq!(record.manifest.author, "Ann");
        assert_eq!(record.manifest.description, "Does things");
        assert!(!fixture.manager.is_running(&entry));
        assert!(!crate::store::store_path(fixture.manager.paths()).exists());
        // The same name again is refused.
        assert_eq!(
            add_new(&mut fixture.manager, Some(&script), 0)
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCall
        );
        assert!(add_new(&mut fixture.manager, None, 0).is_err());
    }

    #[test]
    fn add_new_python_add_in_copies_the_template_tree() {
        let mut fixture = Fixture::new();
        let mut add_in = input(&fixture, "Panel", ProgrammingLanguage::Python, true);
        add_in.set_run_on_startup(true).unwrap();
        let entry = add_new(&mut fixture.manager, Some(&add_in), 0).unwrap();
        let folder = entry.folder();
        let template_files = fixture
            .manager
            .paths()
            .templates
            .join("Python/DefaultAddIn/files");
        let mut expected = Vec::new();
        collect(&template_files, &template_files, &mut expected);
        assert!(!expected.is_empty());
        for relative in &expected {
            assert!(folder.join(relative).is_file(), "{}", relative.display());
        }
        let record = fixture.manager.record(&entry).unwrap();
        assert_eq!(record.kind(), ScriptKind::AddIn);
        assert!(record.run_on_startup);
        let manifest = std::fs::read_to_string(folder.join("Panel.manifest")).unwrap();
        assert!(manifest.contains("\"runOnStartup\":\ttrue"));
    }

    fn collect(root: &Path, folder: &Path, out: &mut Vec<PathBuf>) {
        for path in listing(folder) {
            if path.is_dir() {
                collect(root, &path, out);
            } else {
                out.push(path.strip_prefix(root).unwrap().to_path_buf());
            }
        }
    }

    #[test]
    fn add_new_typescript_writes_config_and_launch() {
        let mut fixture = Fixture::new();
        fixture.manager.set_ts_debug_port(9333);
        let script = input(&fixture, "Probe", ProgrammingLanguage::TypeScript, false);
        let entry = add_new(&mut fixture.manager, Some(&script), 0).unwrap();
        let folder = entry.folder();
        assert_eq!(entry.extension(), "ts");
        for file in [
            "Probe.ts",
            "Probe.manifest",
            "ScriptIcon.svg",
            ".vscode/launch.json",
            "tsconfig.json",
        ] {
            assert!(folder.join(file).is_file(), "{file}");
        }
        let config = std::fs::read_to_string(folder.join("tsconfig.json")).unwrap();
        assert!(!config.contains(API_FOLDER_PLACEHOLDER));
        assert!(config.contains(&generic_form(
            &fixture.manager.paths().typescript_api.to_string_lossy()
        )));
        // The port placeholder is filled in the launch file only.
        let launch = std::fs::read_to_string(folder.join(".vscode/launch.json")).unwrap();
        let value = JsonValue::parse(&launch).unwrap();
        assert!(matches!(
            value.as_object().unwrap().get("configurations"),
            Some(JsonValue::Array(items)) if items.len() == 2
        ));
        assert!(!launch.contains(TS_DEBUG_PORT_PLACEHOLDER));
        assert_eq!(launch.matches("ws://127.0.0.1:9333/id-").count(), 2);
        assert_eq!(launch.matches(".ts?run\"").count(), 1);
        assert!(!config.contains("9333"));
        assert_eq!(fixture.manager.ts_debug_port(), 9333);
        assert_eq!(
            fixture.manager.record(&entry).unwrap().host_type,
            HostType::TypeScript
        );
    }

    #[test]
    fn add_new_typescript_without_an_entry_template_writes_a_comment() {
        let mut fixture = Fixture::new();
        let templates = fixture.dir.path().join("templates");
        let source = fixture.manager.paths().templates.clone();
        copy_tree(&source, &templates, None).unwrap();
        std::fs::remove_file(templates.join("TypeScript/Default/default.ts")).unwrap();
        let mut paths = fixture.manager.paths().clone();
        paths.templates = templates;
        fixture.manager.set_paths(paths);
        let script = input(&fixture, "Bare", ProgrammingLanguage::TypeScript, false);
        let entry = add_new(&mut fixture.manager, Some(&script), 0).unwrap();
        assert_eq!(
            std::fs::read_to_string(entry.path()).unwrap(),
            TYPESCRIPT_FALLBACK
        );
    }

    fn cpp_templates(fixture: &mut Fixture) -> PathBuf {
        let templates = fixture.dir.path().join("templates");
        let source = fixture.manager.paths().templates.clone();
        copy_tree(&source, &templates, None).unwrap();
        for kind in ["Default", "DefaultAddIn"] {
            let folder = templates.join("CPP").join(kind);
            std::fs::write(
                folder.join(format!("DEFAULT.{}", HostType::Cpp.entry_extension())),
                "native",
            )
            .unwrap();
            std::fs::write(folder.join("DEFAULT.dylib"), "native").unwrap();
        }
        let mut paths = fixture.manager.paths().clone();
        paths.templates.clone_from(&templates);
        fixture.manager.set_paths(paths);
        templates
    }

    #[test]
    fn add_new_cpp_add_in_for_both_targets() {
        let mut fixture = Fixture::new();
        cpp_templates(&mut fixture);
        let add_in = input(&fixture, "Gear", ProgrammingLanguage::Cpp, true);
        let entry = add_new(&mut fixture.manager, Some(&add_in), 0).unwrap();
        let folder = entry.folder();
        assert_eq!(entry.extension(), HostType::Cpp.entry_extension());
        for file in [
            "Gear.manifest",
            "Gear.dylib",
            "Gear.cpp",
            "AddInIcon.svg",
            "Gear.vcxproj",
            "Gear.xcodeproj/project.pbxproj",
        ] {
            assert!(folder.join(file).is_file(), "{file}");
        }
        assert!(entry.path().is_file());
        let project = std::fs::read_to_string(folder.join("Gear.vcxproj")).unwrap();
        assert!(!project.contains("DEFAULT"));
        assert!(!project.contains("../include") && !project.contains("../lib"));
        assert!(project.contains("Gear.cpp"));
        let xcode = std::fs::read_to_string(folder.join("Gear.xcodeproj/project.pbxproj")).unwrap();
        assert!(!xcode.contains("$SRCROOT/../include") && !xcode.contains("DEFAULT"));
        let manifest = std::fs::read_to_string(folder.join("Gear.manifest")).unwrap();
        let value = JsonValue::parse(&manifest).unwrap();
        let keys: Vec<&str> = value.as_object().unwrap().keys().collect();
        assert_eq!(
            keys[keys.len() - 3..],
            ["runOnStartup", "sourcewindows", "sourcemac"]
        );
        let record = fixture.manager.record(&entry).unwrap();
        assert_eq!(record.kind(), ScriptKind::AddIn);
        assert_eq!(record.location, LocationType::USER);
    }

    #[test]
    fn add_new_cpp_for_mac_only_has_no_entry_and_location_zero() {
        let mut fixture = Fixture::new();
        cpp_templates(&mut fixture);
        let mut script = input(&fixture, "MacTool", ProgrammingLanguage::Cpp, false);
        script
            .set_target_operating_system(OperatingSystem::Mac.value())
            .unwrap();
        let entry = add_new(&mut fixture.manager, Some(&script), 0).unwrap();
        let folder = entry.folder();
        assert!(!entry.path().exists());
        assert!(folder.join("MacTool.dylib").is_file());
        assert!(!folder.join("MacTool.vcxproj").exists());
        let record = fixture.manager.record(&entry).unwrap();
        assert_eq!(record.location, LocationType::UNSET);
        assert_eq!(record.name(), "MacTool");
        assert_eq!(record.kind(), ScriptKind::Script);
        assert_eq!(record.manifest.supported_os, "mac");
    }

    #[test]
    fn add_new_cpp_refuses_existing_files_and_keeps_partial_output() {
        let mut fixture = Fixture::new();
        cpp_templates(&mut fixture);
        let script = input(&fixture, "Clash", ProgrammingLanguage::Cpp, false);
        let folder = Path::new(&script.target_folder()).join("Clash");
        std::fs::create_dir_all(&folder).unwrap();
        std::fs::write(folder.join("Clash.cpp"), "mine").unwrap();
        let error = add_new(&mut fixture.manager, Some(&script), 0).unwrap_err();
        assert_eq!(error.code(), ErrorCode::BadApiCall);
        assert!(error.message().contains("Clash.cpp"));
        // The manifest step ran before the check.
        assert!(folder.join("Clash.manifest").is_file());
        assert_eq!(
            std::fs::read_to_string(folder.join("Clash.cpp")).unwrap(),
            "mine"
        );
        assert_eq!(fixture.manager.count(), 0);
        // Without the native template the creation stops at that copy.
        let mut other = input(&fixture, "NoLib", ProgrammingLanguage::Cpp, false);
        other.set_target_operating_system(0).unwrap();
        let templates = fixture.manager.paths().templates.clone();
        std::fs::remove_file(
            templates
                .join("CPP/Default")
                .join(format!("DEFAULT.{}", HostType::Cpp.entry_extension())),
        )
        .unwrap();
        assert!(add_new(&mut fixture.manager, Some(&other), 0).is_err());
    }

    #[test]
    fn add_new_into_a_custom_folder_is_linked() {
        let mut fixture = Fixture::new();
        let custom = fixture.dir.path().join("custom");
        std::fs::create_dir_all(&custom).unwrap();
        let mut script = input(&fixture, "Far", ProgrammingLanguage::Python, false);
        script
            .set_target_folder(Some(&custom.to_string_lossy()))
            .unwrap();
        let entry = add_new(&mut fixture.manager, Some(&script), 0).unwrap();
        assert_eq!(
            fixture.manager.record(&entry).unwrap().location,
            LocationType::LINKED
        );
    }

    #[test]
    fn an_existing_manifest_is_kept() {
        let mut fixture = Fixture::new();
        let script = input(&fixture, "Kept", ProgrammingLanguage::Python, false);
        let folder = Path::new(&script.target_folder()).join("Kept");
        std::fs::create_dir_all(&folder).unwrap();
        let own = r#"{"product": "Fusion", "type": "script", "author": "Me"}"#;
        std::fs::write(folder.join("Kept.manifest"), own).unwrap();
        let entry = add_new(&mut fixture.manager, Some(&script), 0).unwrap();
        assert_eq!(
            std::fs::read_to_string(folder.join("Kept.manifest")).unwrap(),
            own
        );
        assert_eq!(
            fixture.manager.record(&entry).unwrap().manifest.author,
            "Me"
        );
    }
}

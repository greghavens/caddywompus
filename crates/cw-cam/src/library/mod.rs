//! CAM asset libraries and their manager: `CAMManager`, `CAMLibraryManager`, the folder
//! behaviour every `CAMLibrary` shares, and the machine, tool, template, print-setting, post
//! and stock-material libraries.
//!
//! Every library lives in local folders the user owns: the user data folder (`user://`,
//! `toollibraryroot://`), the shipped data folder (`system://`, `systemlibraryroot://`), the
//! network machine folder (`network://`) and linked folders (`linked://`). Cloud and hub
//! locations keep their URLs but hold nothing locally.

pub mod folder;
pub mod manager;
pub mod post_library;
pub mod stock_material;
pub mod tool_libraries;
pub mod url;

use std::path::PathBuf;

pub use folder::{FolderLibrary, LibraryKind, LibraryRoots};
pub use manager::{CamLibraryManager, CamManager, CamPaths};
pub use stock_material::{DocumentStockMaterialLibrary, StockMaterial};
pub use tool_libraries::{ToolLibraries, ToolQuery, ToolQueryResult};
pub use url::LibraryUrl;

use crate::additive::print_setting_doc::PrintSetting;
use crate::error::{CamError, CamResult};
use crate::machine::config::MachineConfiguration;
use crate::machine::mch::MachineDefinition;
use crate::machine::xml::LegacyMachine;
use crate::template::CamTemplate;

/// A machine read from a library: a current JSON definition or a legacy XML one.
#[derive(Clone, Debug)]
pub enum LibraryMachine {
    /// `.mch`.
    Definition(Box<MachineDefinition>),
    /// Legacy `.machine`.
    Legacy(Box<LegacyMachine>),
}

impl LibraryMachine {
    /// Vendor.
    #[must_use]
    pub fn vendor(&self) -> &str {
        match self {
            LibraryMachine::Definition(d) => &d.vendor,
            LibraryMachine::Legacy(l) => &l.configuration.vendor,
        }
    }

    /// Model.
    #[must_use]
    pub fn model(&self) -> &str {
        match self {
            LibraryMachine::Definition(d) => &d.model,
            LibraryMachine::Legacy(l) => &l.configuration.model,
        }
    }

    /// Description.
    #[must_use]
    pub fn description(&self) -> &str {
        match self {
            LibraryMachine::Definition(d) => &d.description,
            LibraryMachine::Legacy(l) => &l.configuration.description,
        }
    }

    /// The post kinematics of the machine.
    #[must_use]
    pub fn configuration(&self) -> MachineConfiguration {
        match self {
            LibraryMachine::Definition(d) => d.to_configuration(None),
            LibraryMachine::Legacy(l) => l.configuration.clone(),
        }
    }

    fn read(path: &std::path::Path) -> CamResult<LibraryMachine> {
        let legacy = path
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("machine"));
        if legacy {
            crate::machine::xml::read_machine_file(path)
                .map(|m| LibraryMachine::Legacy(Box::new(m)))
                .map_err(|e| CamError::bad_call(format!("the machine file is invalid: {e:?}")))
        } else {
            MachineDefinition::read(path)
                .map(|m| LibraryMachine::Definition(Box::new(m)))
                .map_err(|e| CamError::bad_call(format!("the machine file is invalid: {e:?}")))
        }
    }
}

/// A machine query (`MachineQuery`).
#[derive(Clone, Debug, Default)]
pub struct MachineQuery {
    /// Vendor filter (case-insensitive; empty = all).
    pub vendor: String,
    /// Model filter (case-insensitive; empty = all).
    pub model: String,
    url: String,
}

impl MachineQuery {
    /// The URL queried.
    #[must_use]
    pub fn url(&self) -> &str {
        &self.url
    }

    /// Sets the URL (the location follows from it).
    pub fn set_url(&mut self, url: &str) {
        self.url = url.to_string();
    }
}

/// The machine library (`MachineLibrary`).
#[derive(Clone, Debug)]
pub struct MachineLibrary {
    /// Folder behaviour.
    pub folders: FolderLibrary,
}

impl MachineLibrary {
    /// `createQuery(location, vendor, model)`.
    ///
    /// # Errors
    /// Code 3 for a location the library does not serve.
    pub fn create_query(
        &self,
        location: crate::enums::LibraryLocations,
        vendor: &str,
        model: &str,
    ) -> CamResult<MachineQuery> {
        Ok(MachineQuery {
            vendor: vendor.to_string(),
            model: model.to_string(),
            url: self.folders.url_by_location(location)?,
        })
    }

    /// `MachineQuery.execute`: every machine below the URL whose vendor and model match.
    #[must_use]
    pub fn execute(&self, query: &MachineQuery) -> Vec<LibraryMachine> {
        let Ok(assets) = self.folders.child_asset_urls(&query.url) else {
            return Vec::new();
        };
        assets
            .iter()
            .filter_map(|a| self.machine_at_url(a))
            .filter(|m| {
                (query.vendor.is_empty() || m.vendor().eq_ignore_ascii_case(&query.vendor))
                    && (query.model.is_empty() || m.model().eq_ignore_ascii_case(&query.model))
            })
            .collect()
    }

    /// `machineAtURL`.
    #[must_use]
    pub fn machine_at_url(&self, url: &str) -> Option<LibraryMachine> {
        LibraryMachine::read(&self.folders.asset_path(url).ok()?).ok()
    }

    /// `childMachines`.
    ///
    /// # Errors
    /// Code 3 when the URL is not a folder.
    pub fn child_machines(&self, url: &str) -> CamResult<Vec<LibraryMachine>> {
        Ok(self
            .folders
            .child_asset_urls(url)?
            .iter()
            .filter_map(|a| self.machine_at_url(a))
            .collect())
    }

    /// `importMachine`: writes `<name>.mch` (unique) into a folder.
    ///
    /// # Errors
    /// Code 3 for a folder that is not writable.
    pub fn import_machine(
        &self,
        machine: &MachineDefinition,
        destination: &str,
        name: &str,
    ) -> CamResult<String> {
        self.folders
            .write_new_asset(destination, name, machine.to_json_text().as_bytes())
    }

    /// `updateMachine`.
    ///
    /// # Errors
    /// Code 3 when the URL is not an existing machine.
    pub fn update_machine(&self, url: &str, machine: &MachineDefinition) -> CamResult<bool> {
        self.folders
            .overwrite_asset(url, machine.to_json_text().as_bytes())?;
        Ok(true)
    }
}

/// The template library (`CAMTemplateLibrary`).
#[derive(Clone, Debug)]
pub struct TemplateLibrary {
    /// Folder behaviour.
    pub folders: FolderLibrary,
}

impl TemplateLibrary {
    /// `importTemplate`: writes `<template name>.f3dhsm-template` (unique) into a folder.
    ///
    /// # Errors
    /// Code 3 for a folder that is not a writable folder of the library.
    pub fn import_template(&self, template: &CamTemplate, destination: &str) -> CamResult<String> {
        self.folders
            .write_new_asset(destination, &template.name, template.to_xml().as_bytes())
    }

    /// `updateTemplate`: overwrites the asset; when the template's name differs from the
    /// asset's name the asset is renamed (made unique in its folder). Returns the URL.
    ///
    /// # Errors
    /// Code 3 when the URL is not an existing template.
    pub fn update_template(&self, template: &CamTemplate, url: &str) -> CamResult<String> {
        let path = self.folders.asset_path(url)?;
        let ext = ".f3dhsm-template";
        let current = folder::file_name(&path);
        let stem = current.strip_suffix(ext).unwrap_or(&current);
        let bytes = template.to_xml();
        if stem == template.name {
            std::fs::write(&path, bytes)
                .map_err(|e| CamError::unexpected(format!("cannot write the template: {e}")))?;
            return Ok(url.to_string());
        }
        let dir = path.parent().map(PathBuf::from).unwrap_or_default();
        std::fs::remove_file(&path)
            .map_err(|e| CamError::unexpected(format!("cannot rename the template: {e}")))?;
        let unique = folder::unique_name(&dir, &template.name, ext);
        std::fs::write(dir.join(&unique), bytes)
            .map_err(|e| CamError::unexpected(format!("cannot write the template: {e}")))?;
        Ok(LibraryUrl::parse(url).parent().join(&unique).to_string())
    }

    /// `templateAtURL`.
    #[must_use]
    pub fn template_at_url(&self, url: &str) -> Option<CamTemplate> {
        let p = self.folders.asset_path(url).ok()?;
        CamTemplate::from_file(&p).ok()
    }

    /// `childTemplates`: `None` for a URL that is not a folder.
    #[must_use]
    pub fn child_templates(&self, url: &str) -> Option<Vec<CamTemplate>> {
        let assets = self.folders.child_asset_urls(url).ok()?;
        Some(
            assets
                .iter()
                .filter_map(|a| self.template_at_url(a))
                .collect(),
        )
    }
}

/// The stock-material library (`StockMaterialLibrary`).
#[derive(Clone, Debug)]
pub struct StockMaterialLibrary {
    /// Folder behaviour.
    pub folders: FolderLibrary,
}

impl StockMaterialLibrary {
    /// `importStockMaterial`: writes `<name>.json` (unique) into a folder.
    ///
    /// # Errors
    /// Code 3 for a folder that is not writable or a material that cannot be saved.
    pub fn import_stock_material(
        &self,
        material: &StockMaterial,
        destination: &str,
        name: &str,
    ) -> CamResult<String> {
        material.check_saveable()?;
        self.folders
            .write_new_asset(destination, name, material.to_json().as_bytes())
    }

    /// `updateStockMaterial`.
    ///
    /// # Errors
    /// Code 3 when the URL is not an existing material or the material cannot be saved.
    pub fn update_stock_material(&self, url: &str, material: &StockMaterial) -> CamResult<bool> {
        material.check_saveable()?;
        self.folders
            .overwrite_asset(url, material.to_json().as_bytes())?;
        Ok(true)
    }

    /// `stockMaterialAtURL`.
    #[must_use]
    pub fn stock_material_at_url(&self, url: &str) -> Option<StockMaterial> {
        let p = self.folders.asset_path(url).ok()?;
        StockMaterial::from_json(&std::fs::read_to_string(p).ok()?).ok()
    }

    /// `childStockMaterials`: `None` for a URL that is not a folder.
    #[must_use]
    pub fn child_stock_materials(&self, url: &str) -> Option<Vec<StockMaterial>> {
        let assets = self.folders.child_asset_urls(url).ok()?;
        Some(
            assets
                .iter()
                .filter_map(|a| self.stock_material_at_url(a))
                .collect(),
        )
    }
}

/// The print-setting library over URLs (`PrintSettingLibrary`).
#[derive(Clone, Debug)]
pub struct PrintSettingUrlLibrary {
    /// Folder behaviour.
    pub folders: FolderLibrary,
}

impl PrintSettingUrlLibrary {
    /// `printSettingAtURL`.
    #[must_use]
    pub fn print_setting_at_url(&self, url: &str) -> Option<PrintSetting> {
        let p = self.folders.asset_path(url).ok()?;
        PrintSetting::from_xml(&std::fs::read_to_string(p).ok()?, None).ok()
    }

    /// `childPrintSettings`: `None` for a URL that is not a folder.
    #[must_use]
    pub fn child_print_settings(&self, url: &str) -> Option<Vec<PrintSetting>> {
        let assets = self.folders.child_asset_urls(url).ok()?;
        Some(
            assets
                .iter()
                .filter_map(|a| self.print_setting_at_url(a))
                .collect(),
        )
    }

    /// `importPrintSetting`: writes `<name>.printsetting` (unique) into a folder.
    ///
    /// # Errors
    /// Code 3 for a folder that is not writable.
    pub fn import_print_setting(
        &self,
        setting: &PrintSetting,
        destination: &str,
        name: &str,
    ) -> CamResult<String> {
        self.folders
            .write_new_asset(destination, name, setting.to_xml().as_bytes())
    }

    /// `updatePrintSetting`.
    ///
    /// # Errors
    /// Code 3 when the URL is not an existing print setting.
    pub fn update_print_setting(&self, url: &str, setting: &PrintSetting) -> CamResult<bool> {
        self.folders
            .overwrite_asset(url, setting.to_xml().as_bytes())?;
        Ok(true)
    }
}

#[cfg(test)]
mod tests;

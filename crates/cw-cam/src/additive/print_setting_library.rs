//! Print-setting libraries on the local file system (`PrintSettingLibrary`), queries
//! (`PrintSettingQuery`) and machine compatibility.
//!
//! A library folder holds `.printsetting` files (UTF-8 print-setting XML). Listing is not
//! recursive and follows case-insensitive file-name order.

use std::path::{Path, PathBuf};

use super::print_setting_doc::{FffTemplate, LAYER_HEIGHT, PrintSetting, type_to_file};
use crate::error::{CamError, CamResult};

/// File extension of print settings.
pub const EXTENSION: &str = "printsetting";

/// What print settings need to know about a machine.
pub trait PrintMachine {
    /// The identifier compared with a setting's machine id (`workspace_uuid`).
    fn identifier(&self) -> String;
    /// Number of extruders.
    fn extruder_count(&self) -> usize;
}

/// Case-insensitive (ASCII-folding) whole-string equality.
#[must_use]
pub fn iequals(a: &str, b: &str) -> bool {
    a.len() == b.len()
        && a.chars()
            .zip(b.chars())
            .all(|(x, y)| x.to_lowercase().eq(y.to_lowercase()))
}

impl PrintSetting {
    /// Whether the setting belongs to the machine (`isCompatibleWithMachine`): its machine id
    /// equals the machine identifier, ignoring case (two empty values are equal).
    ///
    /// # Errors
    /// Code 3 for a missing machine.
    pub fn is_compatible_with_machine(
        &self,
        machine: Option<&dyn PrintMachine>,
    ) -> CamResult<bool> {
        let m = machine.ok_or_else(|| CamError::bad_call("a machine is required"))?;
        Ok(iequals(&self.workspace_uuid, &m.identifier()))
    }
}

/// The `.printsetting` files of a folder (not recursive), in case-insensitive name order.
fn setting_files(folder: &Path) -> Vec<PathBuf> {
    let Ok(entries) = std::fs::read_dir(folder) else {
        return Vec::new();
    };
    let mut files: Vec<PathBuf> = entries
        .filter_map(Result::ok)
        .map(|e| e.path())
        .filter(|p| p.is_file() && p.extension().is_some_and(|x| x == EXTENSION))
        .collect();
    files.sort_by_key(|p| {
        p.file_name()
            .map(|n| n.to_string_lossy().to_lowercase())
            .unwrap_or_default()
    });
    files
}

/// A local print-setting library.
pub struct PrintSettingLibrary<'a> {
    /// Template for FFF settings read from the library.
    pub fff_template: Option<&'a dyn FffTemplate>,
    /// Folders that refuse imports (system and installed libraries).
    pub read_only_folders: Vec<PathBuf>,
}

impl std::fmt::Debug for PrintSettingLibrary<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PrintSettingLibrary")
            .field("read_only_folders", &self.read_only_folders)
            .finish_non_exhaustive()
    }
}

impl PrintSettingLibrary<'_> {
    fn load(&self, path: &Path) -> Option<PrintSetting> {
        let text = std::fs::read_to_string(path).ok()?;
        PrintSetting::from_xml(&text, self.fff_template).ok()
    }

    /// The setting stored at a file (`printSettingAtURL`); `None` when there is none.
    #[must_use]
    pub fn print_setting_at(&self, path: &Path) -> Option<PrintSetting> {
        if path.extension().is_none_or(|x| x != EXTENSION) {
            return None;
        }
        self.load(path)
    }

    /// The settings of a folder (`childPrintSettings`); empty for a folder that does not
    /// exist.
    #[must_use]
    pub fn child_print_settings(&self, folder: &Path) -> Vec<PrintSetting> {
        setting_files(folder)
            .iter()
            .filter_map(|p| self.load(p))
            .collect()
    }

    /// Stores a copy of a setting in a folder (`importPrintSetting`) and returns its path.
    /// The file is named after `name`, whose extension is replaced by `.printsetting`; when
    /// that file exists (compared ignoring case), `<base> 2`, `<base> 3`, ... are tried.
    ///
    /// # Errors
    /// Code 3 for a folder that refuses imports or does not exist, or a failed write.
    pub fn import_print_setting(
        &self,
        setting: &PrintSetting,
        folder: &Path,
        name: &str,
    ) -> CamResult<PathBuf> {
        if !folder.is_dir() || self.read_only_folders.iter().any(|f| f == folder) {
            return Err(CamError::bad_call(
                "the folder does not accept print settings",
            ));
        }
        let base = Path::new(name)
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        let existing: Vec<String> = std::fs::read_dir(folder)
            .map_err(|e| CamError::bad_call(e.to_string()))?
            .filter_map(Result::ok)
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .collect();
        let taken = |n: &str| existing.iter().any(|e| iequals(e, n));
        let mut file = format!("{base}.{EXTENSION}");
        let mut k = 2;
        while taken(&file) {
            file = format!("{base} {k}.{EXTENSION}");
            k += 1;
        }
        let path = folder.join(file);
        std::fs::write(&path, setting.to_xml()).map_err(|e| CamError::bad_call(e.to_string()))?;
        Ok(path)
    }

    /// Overwrites a stored setting (`updatePrintSetting`).
    ///
    /// # Errors
    /// Code 3 when the path does not hold a print setting or the write fails.
    pub fn update_print_setting(&self, path: &Path, setting: &PrintSetting) -> CamResult<bool> {
        if self.print_setting_at(path).is_none() {
            return Err(CamError::bad_call("the path does not hold a print setting"));
        }
        std::fs::write(path, setting.to_xml()).map_err(|e| CamError::bad_call(e.to_string()))?;
        Ok(true)
    }
}

/// A print-setting query (`PrintSettingQuery`). Empty strings and a layer height of 0 or
/// less are unset; `filament_diameter` is kept but never filters.
#[derive(Clone, Debug, Default)]
pub struct PrintSettingQuery {
    /// Folder searched (`url`).
    pub folder: Option<PathBuf>,
    /// Name.
    pub name: String,
    /// Technology.
    pub technology: String,
    /// Vendor.
    pub vendor: String,
    /// Material (MPBF settings only).
    pub material: String,
    /// Layer height in cm.
    pub layer_height: f64,
    /// Filament diameter in cm (retired; ignored).
    pub filament_diameter: f64,
}

impl PrintSettingQuery {
    /// Whether a setting passes, testing name, technology, vendor, machine, layer height and
    /// material in that order.
    #[must_use]
    pub fn matches(&self, s: &PrintSetting, machine: Option<&dyn PrintMachine>) -> bool {
        for (want, have) in [
            (&self.name, &s.name),
            (&self.technology, &s.technology),
            (&self.vendor, &s.vendor),
        ] {
            if !want.is_empty() && !iequals(want, have) {
                return false;
            }
        }
        if let Some(m) = machine
            && !iequals(&s.workspace_uuid, &m.identifier())
        {
            return false;
        }
        if self.layer_height > 0.0 {
            let Some(p) = s.sets.iter().find_map(|x| x.parameter(LAYER_HEIGHT)) else {
                return false;
            };
            #[allow(clippy::cast_precision_loss)]
            let raw = if type_to_file(p.ptype) == 2 {
                p.int_selected as f64
            } else {
                p.real_selected
            };
            let scale = if s.technology == "FFF" { 0.1 } else { 0.0001 };
            if (raw * scale - self.layer_height).abs() >= f64::EPSILON {
                return false;
            }
        }
        if !self.material.is_empty() && s.technology == "SLM" {
            let Some(b) = &s.process_block else {
                return false;
            };
            if !iequals(b.get("material"), &self.material) {
                return false;
            }
        }
        true
    }

    /// Every matching setting of the folder, in library order (`execute`).
    ///
    /// # Errors
    /// Code 2 without a folder; code 3 for a folder that does not exist.
    pub fn execute(
        &self,
        library: &PrintSettingLibrary<'_>,
        machine: Option<&dyn PrintMachine>,
    ) -> CamResult<Vec<PrintSetting>> {
        let folder = self
            .folder
            .as_ref()
            .ok_or_else(|| CamError::internal("the query has no folder"))?;
        if !folder.is_dir() {
            return Err(CamError::bad_call("the query folder does not exist"));
        }
        Ok(library
            .child_print_settings(folder)
            .into_iter()
            .filter(|s| self.matches(s, machine))
            .collect())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::additive::print_setting_doc::NAMESPACE;
    use crate::error::ErrorCode;

    struct M(&'static str);
    impl PrintMachine for M {
        fn identifier(&self) -> String {
            self.0.to_string()
        }
        fn extruder_count(&self) -> usize {
            1
        }
    }

    fn setting(name: &str, tech: &str, machine: &str, extra: &str) -> PrintSetting {
        PrintSetting::from_xml(
            &format!(
                "<printsetting xmlns=\"{NAMESPACE}\"><name>{name}</name>\
                 <technology>{tech}</technology><workspace_uuid>{machine}</workspace_uuid>\
                 <vendor>Acme</vendor>{extra}</printsetting>"
            ),
            None,
        )
        .unwrap()
    }

    fn scratch(tag: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("cw-cam-psl-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn compatibility_compares_machine_ids_ignoring_case() {
        let s = setting("A", "SLS", "AbC-1", "");
        assert!(s.is_compatible_with_machine(Some(&M("abc-1"))).unwrap());
        assert!(!s.is_compatible_with_machine(Some(&M("abc-2"))).unwrap());
        assert_eq!(
            s.is_compatible_with_machine(None).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        let e = setting("A", "SLS", "", "");
        assert!(e.is_compatible_with_machine(Some(&M(""))).unwrap());
    }

    #[test]
    fn queries_need_whole_string_matches() {
        let s = setting("Fine", "SLS", "m1", "");
        let q = |f: fn(&mut PrintSettingQuery)| {
            let mut q = PrintSettingQuery::default();
            f(&mut q);
            q
        };
        assert!(q(|_| {}).matches(&s, None));
        assert!(q(|q| q.name = "FINE".into()).matches(&s, None));
        assert!(!q(|q| q.name = "Fin".into()).matches(&s, None));
        assert!(q(|q| q.vendor = "acme".into()).matches(&s, None));
        assert!(!q(|q| q.technology = "SLA".into()).matches(&s, None));
        assert!(!q(|_| {}).matches(&s, Some(&M("m2"))));
        assert!(q(|q| q.filament_diameter = 9.0).matches(&s, None));
        // Base settings get prm_layer_height 100 (µm), so 0.01 cm matches.
        assert!(q(|q| q.layer_height = 0.01).matches(&s, None));
        assert!(!q(|q| q.layer_height = 0.02).matches(&s, None));
        // Material filters MPBF (SLM) settings only.
        let slm = setting(
            "P",
            "SLM",
            "",
            "<SLM-Parameter><material>Ti64</material></SLM-Parameter>",
        );
        assert!(q(|q| q.material = "ti64".into()).matches(&slm, None));
        assert!(!q(|q| q.material = "316L".into()).matches(&slm, None));
        assert!(q(|q| q.material = "316L".into()).matches(&s, None));
        // An SLM setting without a layer height parameter does not match a layer query.
        assert!(!q(|q| q.layer_height = 0.003).matches(&slm, None));
    }

    #[test]
    fn library_imports_with_unique_file_names_and_lists_in_name_order() {
        let dir = scratch("lib");
        let lib = PrintSettingLibrary {
            fff_template: None,
            read_only_folders: Vec::new(),
        };
        let a = setting("A", "SLS", "", "");
        let p1 = lib.import_print_setting(&a, &dir, "mine.xml").unwrap();
        assert_eq!(p1.file_name().unwrap(), "mine.printsetting");
        let p2 = lib.import_print_setting(&a, &dir, "MINE").unwrap();
        assert_eq!(p2.file_name().unwrap(), "MINE 2.printsetting");
        let p3 = lib
            .import_print_setting(&setting("B", "SLS", "", ""), &dir, "alpha")
            .unwrap();
        std::fs::create_dir(dir.join("sub.printsetting")).unwrap();
        std::fs::write(dir.join("broken.printsetting"), "<x/>").unwrap();
        let names: Vec<String> = lib
            .child_print_settings(&dir)
            .into_iter()
            .map(|s| s.name)
            .collect();
        assert_eq!(names, vec!["B", "A", "A"]);
        assert_eq!(lib.print_setting_at(&p3).unwrap().name, "B");
        assert!(
            lib.print_setting_at(&dir.join("none.printsetting"))
                .is_none()
        );
        assert!(
            lib.update_print_setting(&p1, &setting("C", "SLS", "", ""))
                .unwrap()
        );
        assert_eq!(lib.print_setting_at(&p1).unwrap().name, "C");
        assert_eq!(
            lib.update_print_setting(&dir.join("broken.printsetting"), &a)
                .unwrap_err()
                .code,
            ErrorCode::BadApiCall
        );
        let ro = PrintSettingLibrary {
            fff_template: None,
            read_only_folders: vec![dir.clone()],
        };
        assert_eq!(
            ro.import_print_setting(&a, &dir, "x").unwrap_err().code,
            ErrorCode::BadApiCall
        );
        let query = PrintSettingQuery {
            folder: Some(dir.clone()),
            name: "a".into(),
            ..PrintSettingQuery::default()
        };
        // After the update the files hold C, A (MINE 2) and B.
        assert_eq!(query.execute(&lib, None).unwrap().len(), 1);
        let query = PrintSettingQuery {
            folder: Some(dir.clone()),
            name: "b".into(),
            ..PrintSettingQuery::default()
        };
        assert_eq!(query.execute(&lib, None).unwrap().len(), 1);
        let none = PrintSettingQuery::default();
        assert_eq!(
            none.execute(&lib, None).unwrap_err().code,
            ErrorCode::InternalValidation
        );
        let gone = PrintSettingQuery {
            folder: Some(dir.join("missing")),
            ..PrintSettingQuery::default()
        };
        assert_eq!(
            gone.execute(&lib, None).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        std::fs::remove_dir_all(dir).unwrap();
    }
}

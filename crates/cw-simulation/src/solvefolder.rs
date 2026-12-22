//! The solve folder layout and file inventory (ext §6.3).
//!
//! The root folder is the folder the controller gives (logged at start).
//! Every file name is a literal. This module models the inventory as data —
//! name, direction and role — plus the naming rules the solve pipeline needs:
//! the geometry selection, the assert-notification file, the debug files, the
//! per-body light outputs and the auto-mid-surface solid-contact fallback.
//!
//! The binary layouts of `*.msh_light`, `*.res_light` and `*.res` are produced
//! inside the kernel (open spec question U-14); only their names and
//! directions are settled here.

/// The direction a file travels relative to the solve.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// The pipeline reads the file.
    In,
    /// The pipeline writes the file.
    Out,
    /// The pipeline both reads and writes the file.
    InOut,
}

/// One inventory entry of §6.3.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Entry {
    /// The literal file name (or folder name for the two work folders).
    pub name: &'static str,
    /// The direction.
    pub direction: Direction,
    /// A short role note (the §6.3 content column).
    pub role: &'static str,
}

/// The full §6.3 inventory, in the table's order. The two work folders
/// (`surface`, `volume`) are listed with their names.
pub const INVENTORY: [Entry; 24] = [
    Entry {
        name: "project.json",
        direction: Direction::In,
        role: "Scalaris project",
    },
    Entry {
        name: "0.sat",
        direction: Direction::In,
        role: "geometry (one of sat/smt/stl)",
    },
    Entry {
        name: "0.smt",
        direction: Direction::In,
        role: "geometry (one of sat/smt/stl)",
    },
    Entry {
        name: "0.stl",
        direction: Direction::In,
        role: "geometry (one of sat/smt/stl)",
    },
    Entry {
        name: "modelAttribs.xml",
        direction: Direction::In,
        role: "model attributes",
    },
    Entry {
        name: "contactsSettings.xml",
        direction: Direction::In,
        role: "contact generation settings",
    },
    Entry {
        name: "contactsOutput.xml",
        direction: Direction::Out,
        role: "detected contacts",
    },
    Entry {
        name: "meshSettings.xml",
        direction: Direction::In,
        role: "global/local mesh settings",
    },
    Entry {
        name: "meshFail.xml",
        direction: Direction::Out,
        role: "meshing failure report",
    },
    Entry {
        name: "resultsAttribs.xml",
        direction: Direction::In,
        role: "solver type, convergence, loads, materials",
    },
    Entry {
        name: "surface",
        direction: Direction::Out,
        role: "per-body light meshes/results (surface bodies)",
    },
    Entry {
        name: "volume",
        direction: Direction::Out,
        role: "per-body light meshes/results (volume bodies)",
    },
    Entry {
        name: "0.msh",
        direction: Direction::InOut,
        role: "full mesh",
    },
    Entry {
        name: "0.res",
        direction: Direction::InOut,
        role: "full results",
    },
    Entry {
        name: "0.msh_light",
        direction: Direction::InOut,
        role: "light mesh",
    },
    Entry {
        name: "0.res_light",
        direction: Direction::InOut,
        role: "light results",
    },
    Entry {
        name: "output.xml",
        direction: Direction::Out,
        role: "named in the controller's string data",
    },
    Entry {
        name: "meshManifest.xml",
        direction: Direction::Out,
        role: "required for a mesh preview",
    },
    Entry {
        name: "convergenceData.xml",
        direction: Direction::Out,
        role: "named in the controller's string data",
    },
    Entry {
        name: "contactSettings.xml",
        direction: Direction::In,
        role: "singular; written next to resultsAttribs.xml",
    },
    Entry {
        name: "solverContacts.xml",
        direction: Direction::In,
        role: "written by the contact/mesh writers",
    },
    Entry {
        name: "thermal.res",
        direction: Direction::InOut,
        role: "thermal results (coupled solves)",
    },
    Entry {
        name: "fatigue.res",
        direction: Direction::Out,
        role: "fatigue results",
    },
    Entry {
        name: "centersOfMasses.xml",
        direction: Direction::Out,
        role: "centres of mass",
    },
];

/// The remaining §6.3 output-only names that follow the inventory table.
pub const TRAILING_OUTPUTS: [(&str, &str); 4] = [
    ("summary.xml", "solve summary"),
    ("feacsErrors.xml", "error list (§6.4)"),
    (
        "dbg-gewiz_adp.json",
        "written only when DebugFullReturn is non-zero",
    ),
    (
        "dbg-dataCollector_default.json",
        "written only when DebugFullReturn is non-zero",
    ),
];

/// The geometry file selection: exactly one of `0.sat`, `0.smt` or `0.stl`
/// is present; a load failure of all three is the error 5018/5026 class.
/// Returns the first candidate that exists in `present`, or `None`.
#[must_use]
pub fn geometry_file(present: impl Fn(&str) -> bool) -> Option<&'static str> {
    const CANDIDATES: [&str; 3] = ["0.sat", "0.smt", "0.stl"];
    CANDIDATES.into_iter().find(|name| present(name))
}

/// The assert-notification file name: `FEACSCommandLineNotifyAsserts-{n}.txt`
/// where `{}` is filled at run time (the controller's format is `-%1%`).
#[must_use]
pub fn notify_asserts_file(number: u32) -> String {
    format!("FEACSCommandLineNotifyAsserts-{number}.txt")
}

/// The two debug collector files, written only when `DebugFullReturn` is
/// non-zero. Returns the pair when it is, otherwise empty.
#[must_use]
pub fn debug_files(debug_full_return: i32) -> Vec<&'static str> {
    if debug_full_return != 0 {
        vec!["dbg-gewiz_adp.json", "dbg-dataCollector_default.json"]
    } else {
        Vec::new()
    }
}

/// The per-body light mesh file name: `bodymesh{n}.msh_light`.
#[must_use]
pub fn body_mesh_file(index: u32) -> String {
    format!("bodymesh{index}.msh_light")
}

/// The per-body light results file name: `bodyresults{b}_{e}_{v}.res_light`
/// (the three-integer pattern of the kernel's results path).
#[must_use]
pub fn body_results_file(body: u32, entity: u32, variant: u32) -> String {
    format!("bodyresults{body}_{entity}_{variant}.res_light")
}

/// The auto-mid-surface solid-contact fallback (§6.3): if the retained solid
/// geometry `<root>/solidContacts/0.sat` is absent while
/// `AutoMidSurfaceSolidContacts` is on, contacts are detected on the
/// mid-surface brep instead and a warning is logged. Returns `true` when the
/// fallback applies.
#[must_use]
pub fn solid_contacts_fallback(
    auto_mid_surface_solid_contacts: bool,
    retained_solid_present: bool,
) -> bool {
    auto_mid_surface_solid_contacts && !retained_solid_present
}

/// The retained solid geometry path `<root>/solidContacts/0.sat`.
#[must_use]
pub fn retained_solid_path(root: &str) -> String {
    format!("{root}/solidContacts/0.sat")
}

/// The plural `contactsSettings.xml` is a different file from the singular
/// `contactSettings.xml`: the plural is written by the contact-settings
/// writer and read by `/contacts`; the singular is written next to
/// `resultsAttribs.xml`. Returns `true` when the two names are distinct.
#[must_use]
pub fn plural_is_distinct_from_singular() -> bool {
    "contactsSettings.xml" != "contactSettings.xml"
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn inventory_covers_the_table() {
        assert_eq!(INVENTORY.len(), 24);
        // The geometry trio and the two work folders are present.
        assert!(INVENTORY.iter().any(|e| e.name == "0.sat"));
        assert!(INVENTORY.iter().any(|e| e.name == "surface"));
        assert!(INVENTORY.iter().any(|e| e.name == "volume"));
        // Directions: 0.res is read and written, contactsOutput.xml only
        // written, meshSettings.xml only read.
        let res = INVENTORY.iter().find(|e| e.name == "0.res").unwrap();
        assert_eq!(res.direction, Direction::InOut);
        let contacts_out = INVENTORY
            .iter()
            .find(|e| e.name == "contactsOutput.xml")
            .unwrap();
        assert_eq!(contacts_out.direction, Direction::Out);
        let mesh_settings = INVENTORY
            .iter()
            .find(|e| e.name == "meshSettings.xml")
            .unwrap();
        assert_eq!(mesh_settings.direction, Direction::In);
    }

    #[test]
    fn geometry_selection_picks_first_present() {
        // Only 0.smt present.
        assert_eq!(geometry_file(|n| n == "0.smt"), Some("0.smt"));
        // sat wins over smt when both are present (table order).
        assert_eq!(
            geometry_file(|n| n == "0.sat" || n == "0.smt"),
            Some("0.sat")
        );
        // None present.
        assert_eq!(geometry_file(|_| false), None);
    }

    #[test]
    fn notify_asserts_and_debug_files() {
        assert_eq!(
            notify_asserts_file(3),
            "FEACSCommandLineNotifyAsserts-3.txt"
        );
        // Debug files only when DebugFullReturn is non-zero.
        assert_eq!(debug_files(0).len(), 0);
        let dbg = debug_files(1);
        assert_eq!(
            dbg,
            vec!["dbg-gewiz_adp.json", "dbg-dataCollector_default.json"]
        );
    }

    #[test]
    fn per_body_light_names() {
        assert_eq!(body_mesh_file(2), "bodymesh2.msh_light");
        assert_eq!(body_results_file(1, 2, 3), "bodyresults1_2_3.res_light");
    }

    #[test]
    fn solid_contacts_fallback_rule() {
        // On and the retained solid absent: the fallback applies.
        assert!(solid_contacts_fallback(true, false));
        // On but the retained solid present: no fallback.
        assert!(!solid_contacts_fallback(true, true));
        // Off: never a fallback regardless of the retained solid.
        assert!(!solid_contacts_fallback(false, false));
        assert_eq!(retained_solid_path("work"), "work/solidContacts/0.sat");
    }

    #[test]
    fn plural_and_singular_are_distinct() {
        assert!(plural_is_distinct_from_singular());
        // The trailing outputs include the error list and the summary.
        assert!(
            TRAILING_OUTPUTS
                .iter()
                .any(|(n, _)| *n == "feacsErrors.xml")
        );
        assert!(TRAILING_OUTPUTS.iter().any(|(n, _)| *n == "summary.xml"));
    }
}

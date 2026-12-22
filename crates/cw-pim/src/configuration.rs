//! Configuration tables of configured designs as far as product data is concerned.
//!
//! A configured design keeps its table in the design itself; the original also mirrors it
//! as cloud product data and, when the design's own table data is missing or damaged, asks
//! the cloud for it. A local file has no cloud identity, so that request always fails at
//! once: the design still opens, with whatever its own data yielded, and the failure is
//! only recorded. This module reproduces that local outcome, and the repair of tables
//! stored without an id.

/// Metadata key: the table id.
pub const TABLE_ID_KEY: &str = "pim:configuration:tableId";
/// Metadata key: the row id.
pub const ROW_ID_KEY: &str = "pim:configuration:rowId";
/// Metadata key: the row name.
pub const ROW_NAME_KEY: &str = "pim:configuration:rowName";
/// Metadata key: whether the row was inserted.
pub const IS_INSERTED_KEY: &str = "pim:configuration:isInserted";
/// Metadata key: when a custom row was inserted.
pub const INSERTED_CUSTOM_ROW_TIMESTAMP_KEY: &str = "pim:configuration:insertedCustomRowTimeStamp";
/// Metadata key: the models whose properties are configured.
pub const PROPERTY_CONFIGURED_MODELS_KEY: &str = "pim:configuration:propertyConfiguredModels";

/// The id given to a top table stored without one.
pub const TOP_TABLE_ID: &str = "1";

/// The localised display names of the predefined system child tables, in the order they
/// are tried: appearance themes, physical material, sheet-metal rule, plastic rule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SystemTableNames<'a> {
    /// Appearance themes (id `2`).
    pub appearance: &'a str,
    /// Physical material (id `3`).
    pub physical_material: &'a str,
    /// Sheet-metal rule (id `4`).
    pub sheet_metal_rule: &'a str,
    /// Plastic rule (id `5`).
    pub plastic_rule: &'a str,
}

/// The id a stored table is loaded with. A non-empty id is used as it is. Only an empty id
/// is repaired: a table without a parent gets [`TOP_TABLE_ID`]; a child table (at any
/// depth) whose name equals one of the system names exactly (case-sensitive, untrimmed)
/// gets that table's id. Any other empty-id table cannot be repaired (`None`).
pub fn loaded_table_id(
    stored_id: &str,
    has_parent: bool,
    name: &str,
    system: &SystemTableNames<'_>,
) -> Option<String> {
    if !stored_id.is_empty() {
        return Some(stored_id.to_string());
    }
    if !has_parent {
        return Some(TOP_TABLE_ID.to_string());
    }
    [
        (system.appearance, "2"),
        (system.physical_material, "3"),
        (system.sheet_metal_rule, "4"),
        (system.plastic_rule, "5"),
    ]
    .into_iter()
    .find(|(n, _)| *n == name)
    .map(|(_, id)| id.to_string())
}

/// One stored table as read from the design: its id, its parent (an index into the same
/// list, `None` for the top table) and its name.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StoredTableHeader {
    /// The stored id; may be empty.
    pub id: String,
    /// The parent table, by position.
    pub parent: Option<usize>,
    /// The table's name.
    pub name: String,
}

/// The outcome of repairing a design's table ids.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RepairOutcome {
    /// For each stored table, the id it loads with, or `None` when it is dropped (with its
    /// columns and rows).
    pub ids: Vec<Option<String>>,
    /// The number of repair failures recorded (each an internal alert and an analytics
    /// error; none goes to the load's error list).
    pub failures: usize,
    /// Whether the top table could not be repaired, which fails the whole load.
    pub top_failed: bool,
}

/// Repairs every stored table's id ([`loaded_table_id`]). A child table that cannot be
/// repaired is dropped and loading goes on; a top table that cannot be repaired fails the
/// load.
pub fn repair_tables(tables: &[StoredTableHeader], system: &SystemTableNames<'_>) -> RepairOutcome {
    let mut out = RepairOutcome {
        ids: Vec::with_capacity(tables.len()),
        failures: 0,
        top_failed: false,
    };
    for t in tables {
        let id = loaded_table_id(&t.id, t.parent.is_some(), &t.name, system);
        if id.is_none() {
            out.failures += 1;
            if t.parent.is_none() {
                out.top_failed = true;
            }
        }
        out.ids.push(id);
    }
    out
}

/// The state of the table data stored in a design.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum StoredTable<T> {
    /// No table data is stored, or it is empty.
    Missing,
    /// The stored data read completely.
    Complete(T),
    /// Reading reported errors (a missing column or row, a duplicate row, a child-count
    /// mismatch, a top table that could not be repaired) or the data could not be parsed at
    /// all; `T` is everything that could be built (empty when nothing parsed).
    Incomplete(T),
}

/// Something recorded while loading a table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TableDiagnostic {
    /// The design stores no table data.
    StoredDataMissing,
    /// The design's table data read with errors.
    StoredDataIncomplete,
    /// The cloud copy could not be used (there is none for a local file).
    CloudFallbackFailed,
}

/// The result of loading a configured design's table.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TableLoad<T> {
    /// The table container; `None` only when the document is not a configured design, in
    /// which case nothing is built.
    pub table: Option<T>,
    /// What was recorded; never shown to the user as an error.
    pub diagnostics: Vec<TableDiagnostic>,
}

/// Loads the table from the design's own data, but only for a document whose subtype marks
/// it as a configured design. Complete data is used as is. Incomplete data keeps everything
/// that was built and missing data gives an empty container; in both cases the failed
/// cloud fallback is recorded, the built container is put back and the design still
/// opens.
pub fn load_configuration_table<T: Default>(
    configured_subtype: bool,
    stored: StoredTable<T>,
) -> TableLoad<T> {
    if !configured_subtype {
        return TableLoad {
            table: None,
            diagnostics: Vec::new(),
        };
    }
    match stored {
        StoredTable::Complete(table) => TableLoad {
            table: Some(table),
            diagnostics: Vec::new(),
        },
        StoredTable::Incomplete(partial) => TableLoad {
            table: Some(partial),
            diagnostics: vec![
                TableDiagnostic::StoredDataIncomplete,
                TableDiagnostic::CloudFallbackFailed,
            ],
        },
        StoredTable::Missing => TableLoad {
            table: Some(T::default()),
            diagnostics: vec![
                TableDiagnostic::StoredDataMissing,
                TableDiagnostic::CloudFallbackFailed,
            ],
        },
    }
}

/// Whether a design reports itself as configured: decided apart from the table, by the
/// explicit configured flag or a configuration-manager mode of 2 or 3.
pub fn reports_configured(configured_flag: bool, manager_mode: i32) -> bool {
    configured_flag || matches!(manager_mode, 2 | 3)
}

#[cfg(test)]
mod tests {
    use super::*;

    const NAMES: SystemTableNames<'static> = SystemTableNames {
        appearance: "Appearance",
        physical_material: "Material",
        sheet_metal_rule: "Sheet Metal",
        plastic_rule: "Plastic",
    };

    #[test]
    fn only_empty_ids_are_repaired() {
        assert_eq!(loaded_table_id("t9", false, "x", &NAMES), Some("t9".into()));
        assert_eq!(loaded_table_id("t9", true, "x", &NAMES), Some("t9".into()));
        assert_eq!(
            loaded_table_id("", false, "Anything", &NAMES),
            Some("1".into())
        );
        assert_eq!(
            loaded_table_id("", true, "Appearance", &NAMES),
            Some("2".into())
        );
        assert_eq!(
            loaded_table_id("", true, "Material", &NAMES),
            Some("3".into())
        );
        assert_eq!(
            loaded_table_id("", true, "Sheet Metal", &NAMES),
            Some("4".into())
        );
        assert_eq!(
            loaded_table_id("", true, "Plastic", &NAMES),
            Some("5".into())
        );
        assert_eq!(loaded_table_id("", true, "plastic", &NAMES), None);
        assert_eq!(loaded_table_id("", true, "Plastic ", &NAMES), None);
        assert_eq!(loaded_table_id("", true, "Custom", &NAMES), None);
    }

    #[test]
    fn unrepairable_children_are_dropped_and_a_top_table_fails_the_load() {
        let h = |id: &str, parent, name: &str| StoredTableHeader {
            id: id.into(),
            parent,
            name: name.into(),
        };
        let tables = [
            h("", None, "Top"),
            h("", Some(0), "Material"),
            h("", Some(1), "Custom"),
            h("c7", Some(0), "Other"),
        ];
        let out = repair_tables(&tables, &NAMES);
        assert_eq!(
            out.ids,
            vec![Some("1".into()), Some("3".into()), None, Some("c7".into())]
        );
        assert_eq!((out.failures, out.top_failed), (1, false));
        let out = repair_tables(&[h("", Some(5), "Top"), h("", None, "x")], &NAMES);
        assert_eq!((out.failures, out.top_failed), (1, false));
        let named_top = [StoredTableHeader {
            id: String::new(),
            parent: None,
            name: String::new(),
        }];
        assert!(!repair_tables(&named_top, &NAMES).top_failed);
    }

    #[test]
    fn only_configured_subtypes_load() {
        let load = load_configuration_table(false, StoredTable::Complete(vec!["Small"]));
        assert_eq!(load.table, None);
        assert!(load.diagnostics.is_empty());
    }

    #[test]
    fn complete_tables_load_without_diagnostics() {
        let load = load_configuration_table(true, StoredTable::Complete(vec!["Small", "Large"]));
        assert_eq!(load.table, Some(vec!["Small", "Large"]));
        assert!(load.diagnostics.is_empty());
    }

    #[test]
    fn incomplete_tables_keep_what_was_built() {
        let load = load_configuration_table(true, StoredTable::Incomplete(vec!["Small"]));
        assert_eq!(load.table, Some(vec!["Small"]));
        assert_eq!(
            load.diagnostics,
            vec![
                TableDiagnostic::StoredDataIncomplete,
                TableDiagnostic::CloudFallbackFailed
            ]
        );
    }

    #[test]
    fn missing_data_gives_an_empty_table() {
        let load: TableLoad<Vec<&str>> = load_configuration_table(true, StoredTable::Missing);
        assert_eq!(load.table, Some(Vec::new()));
        assert_eq!(
            load.diagnostics,
            vec![
                TableDiagnostic::StoredDataMissing,
                TableDiagnostic::CloudFallbackFailed
            ]
        );
    }

    #[test]
    fn configured_status_comes_from_the_flag_or_mode() {
        assert!(reports_configured(true, 0));
        assert!(reports_configured(false, 2));
        assert!(reports_configured(false, 3));
        assert!(!reports_configured(false, 1));
        assert!(!reports_configured(false, 4));
    }

    #[test]
    fn metadata_keys_share_the_configuration_prefix() {
        for key in [
            TABLE_ID_KEY,
            ROW_ID_KEY,
            ROW_NAME_KEY,
            IS_INSERTED_KEY,
            INSERTED_CUSTOM_ROW_TIMESTAMP_KEY,
            PROPERTY_CONFIGURED_MODELS_KEY,
        ] {
            assert!(key.starts_with("pim:configuration:"), "{key}");
        }
    }
}

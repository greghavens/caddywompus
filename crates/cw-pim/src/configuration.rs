//! Configuration tables of configured designs as far as product data is concerned.
//!
//! A configured design keeps its table in the design itself; the original also mirrors it
//! as cloud product data and, when the design's own table data is missing or damaged, asks
//! the cloud for it. A local file has no cloud identity, so that request always fails at
//! once: the design still opens, with whatever rows its own data yielded (or with no usable
//! table), and the failure is only recorded. This module reproduces that local outcome.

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

/// Whether a table is considered at all: a table with an empty id is skipped.
pub fn table_is_considered(table_id: &str) -> bool {
    !table_id.is_empty()
}

/// Whether a table may be repaired: only the top table or a predefined system child table,
/// and never one with an empty id.
pub fn table_is_repairable(table_id: &str, is_top_table: bool, is_system_child: bool) -> bool {
    table_is_considered(table_id) && (is_top_table || is_system_child)
}

/// The state of the table data stored in a design.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum StoredTable<T> {
    /// No table data is stored.
    Missing,
    /// The stored data read completely.
    Complete(T),
    /// Reading the stored data failed part way or reported errors; `T` is what it yielded.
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
    /// The table to use; `None` when the design has no usable table.
    pub table: Option<T>,
    /// What was recorded; never shown to the user as an error.
    pub diagnostics: Vec<TableDiagnostic>,
}

/// Loads the table from the design's own data. Complete data is used as is. Incomplete
/// data is used with whatever it yielded and missing data leaves no table; in both cases
/// the failed cloud fallback is recorded and the design still opens.
pub fn load_configuration_table<T>(stored: StoredTable<T>) -> TableLoad<T> {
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
            table: None,
            diagnostics: vec![
                TableDiagnostic::StoredDataMissing,
                TableDiagnostic::CloudFallbackFailed,
            ],
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_ids_are_skipped_and_only_top_or_system_tables_repair() {
        assert!(!table_is_considered(""));
        assert!(table_is_repairable("t1", true, false));
        assert!(table_is_repairable("t2", false, true));
        assert!(!table_is_repairable("t3", false, false));
        assert!(!table_is_repairable("", true, true));
    }

    #[test]
    fn complete_tables_load_without_diagnostics() {
        let load = load_configuration_table(StoredTable::Complete(vec!["Small", "Large"]));
        assert_eq!(load.table, Some(vec!["Small", "Large"]));
        assert!(load.diagnostics.is_empty());
    }

    #[test]
    fn incomplete_tables_keep_their_partial_rows() {
        let load = load_configuration_table(StoredTable::Incomplete(vec!["Small"]));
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
    fn missing_tables_open_without_a_table() {
        let load: TableLoad<Vec<&str>> = load_configuration_table(StoredTable::Missing);
        assert_eq!(load.table, None);
        assert_eq!(
            load.diagnostics,
            vec![
                TableDiagnostic::StoredDataMissing,
                TableDiagnostic::CloudFallbackFailed
            ]
        );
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

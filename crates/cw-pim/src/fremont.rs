//! Recognizing the original's per-user product-data cache.
//!
//! The original keeps a journaled SQLite replica of cloud product data (with pending local
//! edits) in a per-user folder. This product neither reads nor writes that cache and must
//! leave a user's existing cache untouched; the rules below exist so the files can be
//! recognized (for example to skip them) and so their selection rules are known.

/// The component name of the store's schema row in the `componentVersion` table.
pub const STORE_SCHEMA_COMPONENT: &str = "@adsk/fd-store-sqlite";
/// The store's current schema version.
pub const STORE_SCHEMA_VERSION: &str = "2.7.0";
/// The older schema versions the store migrates from, oldest first. `1.22.0` is the one
/// written by the last integer-version migration (to `user_version` 330); the later ones
/// keep `user_version` at 330.
pub const OLDER_SCHEMA_VERSIONS: [&str; 8] = [
    "1.22.0", "1.27.0", "1.28.3", "1.30.0", "1.33.0", "1.36.0", "2.2.3", "2.6.0",
];
/// The `user_version` of every current journal database.
pub const FINAL_USER_VERSION: i32 = 330;
/// The version number a new journal database starts from.
pub const DEFAULT_JOURNAL_VERSION: u32 = 6;
/// The highest journal database version; the next one wraps to 1.
pub const MAX_JOURNAL_VERSION: u32 = 999;
/// Recovery refuses to copy a database file of this many bytes or more.
pub const COPY_LIMIT_BYTES: u64 = 2_000_000_000;
/// The blob store file name.
pub const BLOB_STORE_FILE: &str = "blobstore.db";
/// The companion files that travel with a database file.
pub const DATABASE_COMPANION_SUFFIXES: [&str; 2] = ["-shm", "-wal"];

/// The tables of a journal database.
pub const JOURNAL_TABLES: &[&str] = &[
    "componentVersion",
    "journal",
    "journalClosure",
    "entity",
    "entityId",
    "entityRevision",
    "revisionId",
    "entityRevisionJournal",
    "relationship",
    "relationshipReference",
    "materializedView",
    "command",
    "commandDependencies",
    "commandInputEntity",
    "keyValue",
];

/// The tables of the blob store.
pub const BLOB_STORE_TABLES: &[&str] = &["blob", "blobPart"];

/// What the store does with a database file.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StoreOpen {
    /// Current: opened as it is.
    Open,
    /// An older known version: migrated first.
    Migrate,
    /// An unknown or newer version: refused.
    Refuse,
    /// No database yet: created fresh.
    CreateFresh,
}

/// The store's decision for a database with this `user_version` and schema row
/// (`componentVersion` entry for the store, when present). A new file (`user_version` 0)
/// is created fresh; above 330 is refused, never migrated; below 330 the integer
/// migrations run; at 330 the schema row decides: the current version opens, an older
/// known one migrates, anything else is refused.
pub fn store_open_decision(user_version: i32, schema_row: Option<(&str, &str)>) -> StoreOpen {
    match user_version {
        0 => StoreOpen::CreateFresh,
        v if !(0..=FINAL_USER_VERSION).contains(&v) => StoreOpen::Refuse,
        v if v < FINAL_USER_VERSION => StoreOpen::Migrate,
        _ => match schema_row {
            Some((STORE_SCHEMA_COMPONENT, STORE_SCHEMA_VERSION)) => StoreOpen::Open,
            Some((STORE_SCHEMA_COMPONENT, v)) if OLDER_SCHEMA_VERSIONS.contains(&v) => {
                StoreOpen::Migrate
            }
            _ => StoreOpen::Refuse,
        },
    }
}

/// Whether a database's table names are those of a journal database.
pub fn is_journal_schema<'a>(tables: impl IntoIterator<Item = &'a str>) -> bool {
    let present: Vec<&str> = tables.into_iter().collect();
    JOURNAL_TABLES.iter().all(|t| present.contains(t))
}

/// The journal database file name `<spaceCollectionId>_v<version>.sql`.
pub fn journal_file_name(space_collection_id: &str, version: u32) -> String {
    format!("{space_collection_id}_v{version}.sql")
}

/// The version of a journal database file name for the given space collection. The
/// original matches the pattern `<id>_v([1-9][0-9]{0,2})\.sql` anchored only at the end,
/// with the id used as a regular expression itself: anything may precede the id, a `.` in
/// it matches any character, and the version has one to three digits without a leading
/// zero. An id that is not a valid pattern matches nothing.
pub fn journal_file_version(file_name: &str, space_collection_id: &str) -> Option<u32> {
    let pattern = format!("{space_collection_id}_v([1-9][0-9]{{0,2}})\\.sql$");
    let re = regex::Regex::new(&pattern).ok()?;
    re.captures(file_name)?.get(1)?.as_str().parse().ok()
}

/// Whether `candidate` is newer than `current`: the higher version, except that 1 counts as
/// newer than 999 (the wrap).
pub fn is_newer_version(candidate: u32, current: u32) -> bool {
    match (candidate, current) {
        (1, MAX_JOURNAL_VERSION) => true,
        (MAX_JOURNAL_VERSION, 1) => false,
        _ => candidate > current,
    }
}

/// The current journal database file of a folder. The matching names of the listing (in
/// listing order) are sorted the way the original sorts them, with JavaScript's sort and
/// the pairwise rule (`-1` when the first is newer by [`is_newer_version`], else `1`),
/// and the first one is taken. That rule is not a consistent order once 1 and 999 meet,
/// so the outcome depends on the listing order: `1, 500, 999` gives 500. Without a match,
/// or when the folder cannot be listed (`None`), it is `<folder>/<id>_v6.sql`.
pub fn current_journal_file<'a>(
    folder: &std::path::Path,
    listing: Option<impl IntoIterator<Item = &'a str>>,
    space_collection_id: &str,
) -> std::path::PathBuf {
    let mut matches: Vec<(&str, u32)> = listing
        .into_iter()
        .flatten()
        .filter_map(|n| journal_file_version(n, space_collection_id).map(|v| (n, v)))
        .collect();
    crate::js_sort::v8_sort(&mut matches, |a, b| {
        if is_newer_version(a.1, b.1) { -1 } else { 1 }
    });
    match matches.first() {
        Some((name, _)) => folder.join(name),
        None => folder.join(journal_file_name(
            space_collection_id,
            DEFAULT_JOURNAL_VERSION,
        )),
    }
}

/// The version that replaces a locked or damaged database: the next one, wrapping from 999
/// to 1.
pub fn next_journal_version(version: u32) -> u32 {
    if version >= MAX_JOURNAL_VERSION {
        1
    } else {
        version + 1
    }
}

/// Whether recovery copies a database file of this size.
pub fn can_copy_database_file(size_bytes: u64) -> bool {
    size_bytes < COPY_LIMIT_BYTES
}

/// The journal-mode setup of a store connection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JournalSetup {
    /// Exclusive locking, then write-ahead logging.
    ExclusiveWal,
    /// Rollback journal deleted after each transaction.
    Delete,
    /// Write-ahead logging.
    Wal,
}

/// The locking option the store passes: none, so the store always runs with write-ahead
/// logging.
pub const STORE_LOCKING_OPTION: Option<&str> = None;

/// The setup chosen by a connection's locking option: `exclusive` gives exclusive locking
/// with write-ahead logging, `enabled` the delete journal, and `disabled` (the default),
/// anything else and no option write-ahead logging.
pub fn journal_setup(locking_option: Option<&str>) -> JournalSetup {
    match locking_option {
        Some("exclusive") => JournalSetup::ExclusiveWal,
        Some("enabled") => JournalSetup::Delete,
        _ => JournalSetup::Wal,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    #[test]
    fn file_names_follow_the_end_anchored_pattern() {
        assert_eq!(journal_file_name("abc", 6), "abc_v6.sql");
        assert_eq!(journal_file_version("abc_v6.sql", "abc"), Some(6));
        assert_eq!(journal_file_version("abc_v999.sql", "abc"), Some(999));
        assert_eq!(journal_file_version("xabc_v5.sql", "abc"), Some(5));
        assert_eq!(journal_file_version("aXc_v5.sql", "a.c"), Some(5));
        for bad in [
            "abc_v0.sql",
            "abc_v05.sql",
            "abc_v1000.sql",
            "abc_v.sql",
            "abc_vx.sql",
            "abd_v2.sql",
            "abc_v2.db",
            "abc_v2.sql-wal",
        ] {
            assert_eq!(journal_file_version(bad, "abc"), None, "{bad}");
        }
        assert_eq!(journal_file_version("(_v2.sql", "("), None);
    }

    fn pick(listing: &[&str]) -> String {
        current_journal_file(Path::new("f"), Some(listing.iter().copied()), "abc")
            .to_string_lossy()
            .into_owned()
    }

    #[test]
    fn current_file_follows_the_original_sort() {
        assert_eq!(
            pick(&[
                "abc_v5.sql",
                "other_v900.sql",
                "abc_v7.sql",
                "abc_v7.sql-wal"
            ]),
            "f/abc_v7.sql"
        );
        assert_eq!(pick(&["abc_v999.sql", "abc_v1.sql"]), "f/abc_v1.sql");
        assert_eq!(
            pick(&["abc_v1.sql", "abc_v500.sql", "abc_v999.sql"]),
            "f/abc_v500.sql"
        );
        assert_eq!(
            pick(&["abc_v999.sql", "abc_v500.sql", "abc_v1.sql"]),
            "f/abc_v999.sql"
        );
        assert_eq!(
            pick(&["abc_v1.sql", "abc_v2.sql", "abc_v999.sql"]),
            "f/abc_v2.sql"
        );
        assert_eq!(pick(&["x.sql"]), "f/abc_v6.sql");
        let unlisted: Option<Vec<&str>> = None;
        assert_eq!(
            current_journal_file(Path::new("f"), unlisted, "abc"),
            Path::new("f/abc_v6.sql")
        );
        assert!(!is_newer_version(999, 1));
    }

    #[test]
    fn next_version_wraps_and_copy_limit() {
        assert_eq!(next_journal_version(DEFAULT_JOURNAL_VERSION), 7);
        assert_eq!(next_journal_version(999), 1);
        assert!(can_copy_database_file(1_999_999_999));
        assert!(!can_copy_database_file(2_000_000_000));
    }

    #[test]
    fn journal_modes_use_lowercase_options() {
        assert_eq!(journal_setup(Some("exclusive")), JournalSetup::ExclusiveWal);
        assert_eq!(journal_setup(Some("enabled")), JournalSetup::Delete);
        assert_eq!(journal_setup(Some("disabled")), JournalSetup::Wal);
        assert_eq!(journal_setup(Some("EXCLUSIVE")), JournalSetup::Wal);
        assert_eq!(journal_setup(STORE_LOCKING_OPTION), JournalSetup::Wal);
    }

    #[test]
    fn store_open_decisions() {
        let row = |v| Some((STORE_SCHEMA_COMPONENT, v));
        assert_eq!(store_open_decision(330, row("2.7.0")), StoreOpen::Open);
        assert_eq!(store_open_decision(330, row("1.22.0")), StoreOpen::Migrate);
        assert_eq!(store_open_decision(330, row("2.6.0")), StoreOpen::Migrate);
        assert_eq!(store_open_decision(330, row("9.9.9")), StoreOpen::Refuse);
        assert_eq!(
            store_open_decision(330, Some(("other", "2.7.0"))),
            StoreOpen::Refuse
        );
        assert_eq!(store_open_decision(330, None), StoreOpen::Refuse);
        assert_eq!(store_open_decision(331, row("2.7.0")), StoreOpen::Refuse);
        assert_eq!(store_open_decision(290, None), StoreOpen::Migrate);
        assert_eq!(store_open_decision(0, None), StoreOpen::CreateFresh);
    }

    #[test]
    fn journal_schema_recognition() {
        assert_eq!(JOURNAL_TABLES.len(), 15);
        assert!(!JOURNAL_TABLES.contains(&"entityClosure"));
        let mut tables: Vec<&str> = JOURNAL_TABLES.to_vec();
        tables.push("sqlite_sequence");
        assert!(is_journal_schema(tables.iter().copied()));
        assert!(!is_journal_schema(BLOB_STORE_TABLES.iter().copied()));
    }
}

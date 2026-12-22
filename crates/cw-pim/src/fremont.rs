//! Recognizing the original's per-user product-data cache.
//!
//! The original keeps a journaled SQLite replica of cloud product data (with pending local
//! edits) in a per-user folder. This product neither reads nor writes that cache and must
//! leave a user's existing cache untouched; the rules below exist so the files can be
//! recognized (for example to skip them) and so their selection rules are known.

/// The store's schema component version recorded in the journal database.
pub const STORE_SCHEMA_VERSION: &str = "1.22.0";
/// The `user_version` the store requires; any other value needs a migration.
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
    "entityClosure",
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

/// Whether the store opens a database with this `user_version` without migrating.
pub fn store_accepts_user_version(user_version: i32) -> bool {
    user_version == FINAL_USER_VERSION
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

/// The version of a journal database file name for the given space collection, when the
/// name matches `<spaceCollectionId>_v<1..999>.sql`.
pub fn journal_file_version(file_name: &str, space_collection_id: &str) -> Option<u32> {
    let digits = file_name
        .strip_prefix(space_collection_id)?
        .strip_prefix("_v")?
        .strip_suffix(".sql")?;
    if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    let version: u32 = digits.parse().ok()?;
    (1..=MAX_JOURNAL_VERSION)
        .contains(&version)
        .then_some(version)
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

/// The current journal database among a folder listing (in listing order): the newest
/// matching file by [`is_newer_version`].
pub fn current_journal_file<'a>(
    listing: impl IntoIterator<Item = &'a str>,
    space_collection_id: &str,
) -> Option<&'a str> {
    let mut best: Option<(&'a str, u32)> = None;
    for name in listing {
        if let Some(v) = journal_file_version(name, space_collection_id) {
            match best {
                Some((_, b)) if !is_newer_version(v, b) => {}
                _ => best = Some((name, v)),
            }
        }
    }
    best.map(|(name, _)| name)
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

/// The setup chosen by the connection's locking option: `EXCLUSIVE` gives exclusive
/// locking with write-ahead logging, `ENABLED` the delete journal, anything else (and the
/// blob store, always) write-ahead logging.
pub fn journal_setup(locking_option: Option<&str>) -> JournalSetup {
    match locking_option {
        Some("EXCLUSIVE") => JournalSetup::ExclusiveWal,
        Some("ENABLED") => JournalSetup::Delete,
        _ => JournalSetup::Wal,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn file_names_parse_only_in_range() {
        assert_eq!(journal_file_name("abc", 6), "abc_v6.sql");
        assert_eq!(journal_file_version("abc_v6.sql", "abc"), Some(6));
        assert_eq!(journal_file_version("abc_v999.sql", "abc"), Some(999));
        for bad in [
            "abc_v0.sql",
            "abc_v1000.sql",
            "abc_v.sql",
            "abc_vx.sql",
            "abd_v2.sql",
            "abc_v2.db",
        ] {
            assert_eq!(journal_file_version(bad, "abc"), None, "{bad}");
        }
    }

    #[test]
    fn newest_file_with_the_wrap() {
        let listing = [
            "abc_v5.sql",
            "other_v900.sql",
            "abc_v7.sql",
            "abc_v7.sql-wal",
        ];
        assert_eq!(current_journal_file(listing, "abc"), Some("abc_v7.sql"));
        assert_eq!(
            current_journal_file(["abc_v999.sql", "abc_v1.sql"], "abc"),
            Some("abc_v1.sql")
        );
        assert_eq!(current_journal_file(["x.sql"], "abc"), None);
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
    fn journal_modes_and_user_version() {
        assert_eq!(journal_setup(Some("EXCLUSIVE")), JournalSetup::ExclusiveWal);
        assert_eq!(journal_setup(Some("ENABLED")), JournalSetup::Delete);
        assert_eq!(journal_setup(None), JournalSetup::Wal);
        assert!(store_accepts_user_version(330));
        assert!(!store_accepts_user_version(329));
    }

    #[test]
    fn journal_schema_recognition() {
        let mut tables: Vec<&str> = JOURNAL_TABLES.to_vec();
        tables.push("sqlite_sequence");
        assert!(is_journal_schema(tables.iter().copied()));
        assert!(!is_journal_schema(BLOB_STORE_TABLES.iter().copied()));
    }
}

//! Crash recovery: backup copies of modified documents, kept in the `CrashRecovery` folder
//! of the data directory, and the recovered documents a later session offers.
//!
//! Each running session owns one subfolder and holds an exclusive lock on a file inside it.
//! Every backup interval (the `automaticRecoveryBackupInterval` preference, minutes) the
//! shell writes each modified document there as an `.f3d` archive with a small record of
//! its name and file; a document saved or closed loses its backup. A clean exit removes the
//! session's folder. A folder whose lock nobody holds belongs to a session that ended
//! without exiting cleanly: its backups are the recovered documents (File → Open Recovered
//! Documents, and the Recovered Documents dialog on startup when the
//! `isShowRecoverDocumentsOnStartup` preference is on).

use std::collections::BTreeSet;
use std::fs::File;
use std::io;
use std::path::{Path, PathBuf};
use std::time::SystemTime;

use cw_design::Design;

/// The folder of the data directory that holds recovery backups.
pub const RECOVERY_DIR: &str = "CrashRecovery";

/// The lock file of a session folder.
const LOCK_FILE: &str = "session.lock";

/// The extension of a backup's record (the design itself is an `.f3d` beside it).
const RECORD_EXT: &str = "rec";

/// The date format of the Recovered Date column (`hh:mm AP, MMMM d, yyyy`).
const DATE_FORMAT: &str = "%I:%M %p, %B %-d, %Y";

/// One recovered document: a backup left by a session that did not exit cleanly.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RecoveryEntry {
    /// The backup archive.
    pub file: PathBuf,
    /// The document's name when the backup was made.
    pub name: String,
    /// The document's own file, if it had one.
    pub original: Option<PathBuf>,
    /// When the backup was written.
    pub saved: SystemTime,
}

impl RecoveryEntry {
    /// The Recovered Date column text, in local time.
    #[must_use]
    pub fn date_text(&self) -> String {
        format_date(self.saved)
    }

    fn record(&self) -> PathBuf {
        self.file.with_extension(RECORD_EXT)
    }
}

/// A time as the Recovered Date column shows it, in local time.
#[must_use]
pub fn format_date(time: SystemTime) -> String {
    jiff::Timestamp::try_from(time).map_or_else(
        |_| String::new(),
        |t| {
            t.to_zoned_datetime(jiff::tz::TimeZone::system())
                .strftime(DATE_FORMAT)
                .to_string()
        },
    )
}

/// The recovery backups of this session and the recovered documents of earlier ones.
#[derive(Debug)]
pub struct Recovery {
    root: PathBuf,
    session: PathBuf,
    lock: Option<File>,
    backed_up: BTreeSet<String>,
}

fn session_name() -> String {
    let nanos = SystemTime::now()
        .duration_since(SystemTime::UNIX_EPOCH)
        .map_or(0, |d| d.as_nanos());
    format!("session-{}-{nanos}", std::process::id())
}

impl Recovery {
    /// Starts this session's backups under `root` (normally the data directory's
    /// [`RECOVERY_DIR`]).
    ///
    /// # Errors
    /// The I/O error when the session folder or its lock cannot be made.
    pub fn start(root: &Path) -> io::Result<Self> {
        let session = root.join(session_name());
        std::fs::create_dir_all(&session)?;
        let lock = File::create(session.join(LOCK_FILE))?;
        lock.try_lock().map_err(io::Error::other)?;
        Ok(Self {
            root: root.to_path_buf(),
            session,
            lock: Some(lock),
            backed_up: BTreeSet::new(),
        })
    }

    /// The default root: the data directory's [`RECOVERY_DIR`].
    #[must_use]
    pub fn default_root() -> Option<PathBuf> {
        crate::preferences::data_dir().map(|d| d.join(RECOVERY_DIR))
    }

    fn archive(&self, key: &str) -> PathBuf {
        self.session.join(format!("{key}.f3d"))
    }

    /// Writes (or replaces) the backup of one document.
    ///
    /// # Errors
    /// The I/O error when a file cannot be written; an error when the design cannot be
    /// written as an archive.
    pub fn backup(
        &mut self,
        key: &str,
        name: &str,
        original: Option<&Path>,
        design: &Design,
    ) -> io::Result<()> {
        let bytes = cw_design::document::export_f3d_bytes(design)
            .map_err(|e| io::Error::other(e.to_string()))?;
        let archive = self.archive(key);
        let staged = archive.with_extension("f3d.part");
        std::fs::write(&staged, bytes)?;
        std::fs::rename(&staged, &archive)?;
        let original = original.map_or_else(String::new, |p| p.to_string_lossy().into_owned());
        std::fs::write(
            archive.with_extension(RECORD_EXT),
            format!("{name}\n{original}\n"),
        )?;
        self.backed_up.insert(key.to_owned());
        Ok(())
    }

    /// Whether this session holds a backup of `key`.
    #[must_use]
    pub fn has_backup(&self, key: &str) -> bool {
        self.backed_up.contains(key)
    }

    /// The keys this session holds backups of.
    pub fn backed_up(&self) -> impl Iterator<Item = &str> {
        self.backed_up.iter().map(String::as_str)
    }

    /// Removes the backup of one document (saved or closed).
    pub fn discard(&mut self, key: &str) {
        if self.backed_up.remove(key) {
            let archive = self.archive(key);
            let _ = std::fs::remove_file(archive.with_extension(RECORD_EXT));
            let _ = std::fs::remove_file(archive);
        }
    }

    /// The folders of sessions that ended without a clean exit.
    fn orphan_sessions(&self) -> Vec<PathBuf> {
        let Ok(dirs) = std::fs::read_dir(&self.root) else {
            return Vec::new();
        };
        dirs.filter_map(Result::ok)
            .map(|e| e.path())
            .filter(|p| p.is_dir() && *p != self.session)
            .filter(|p| {
                // A lock nobody holds: its session is gone.
                File::options()
                    .read(true)
                    .write(true)
                    .create(true)
                    .truncate(false)
                    .open(p.join(LOCK_FILE))
                    .is_ok_and(|f| f.try_lock().is_ok())
            })
            .collect()
    }

    /// The recovered documents, newest first.
    #[must_use]
    pub fn recovered(&self) -> Vec<RecoveryEntry> {
        let mut out = Vec::new();
        for dir in self.orphan_sessions() {
            let Ok(files) = std::fs::read_dir(&dir) else {
                continue;
            };
            let mut any = false;
            for f in files.filter_map(Result::ok).map(|e| e.path()) {
                if f.extension().is_none_or(|e| e != "f3d") {
                    continue;
                }
                let Ok(text) = std::fs::read_to_string(f.with_extension(RECORD_EXT)) else {
                    continue;
                };
                let mut lines = text.lines();
                let name = lines.next().unwrap_or_default().to_owned();
                let original = lines
                    .next()
                    .filter(|l| !l.is_empty())
                    .map(PathBuf::from);
                let saved = std::fs::metadata(&f)
                    .and_then(|m| m.modified())
                    .unwrap_or(SystemTime::UNIX_EPOCH);
                any = true;
                out.push(RecoveryEntry {
                    file: f,
                    name,
                    original,
                    saved,
                });
            }
            if !any {
                let _ = std::fs::remove_dir_all(&dir);
            }
        }
        out.sort_by(|a, b| b.saved.cmp(&a.saved).then_with(|| a.name.cmp(&b.name)));
        out
    }

    /// The recovered document of a file, if an earlier session left one.
    #[must_use]
    pub fn recovered_for(&self, path: &Path) -> Option<RecoveryEntry> {
        self.recovered()
            .into_iter()
            .find(|e| e.original.as_deref() == Some(path))
    }

    /// Deletes a recovered document (and its session folder once empty).
    pub fn delete(entry: &RecoveryEntry) {
        let _ = std::fs::remove_file(entry.record());
        let _ = std::fs::remove_file(&entry.file);
        if let Some(dir) = entry.file.parent() {
            let empty = std::fs::read_dir(dir).is_ok_and(|mut d| {
                d.all(|e| e.is_ok_and(|e| e.file_name() == LOCK_FILE))
            });
            if empty {
                let _ = std::fs::remove_dir_all(dir);
            }
        }
    }

    /// Opens a recovered document's design.
    ///
    /// # Errors
    /// The design layer's error when the archive cannot be read.
    pub fn load(entry: &RecoveryEntry) -> cw_design::DesignResult<cw_design::Document> {
        cw_design::Document::import_f3d(&entry.file)
    }
}

impl Drop for Recovery {
    /// A clean exit: the session's backups are no longer needed.
    fn drop(&mut self) {
        drop(self.lock.take());
        let _ = std::fs::remove_dir_all(&self.session);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_design::{Design, NewDesignOptions};

    fn temp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("cw-app-recovery-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    #[test]
    fn backups_of_a_crashed_session_are_recovered() {
        let root = temp("crash");
        let design = Design::new(NewDesignOptions::default());
        let mut first = Recovery::start(&root).unwrap();
        first
            .backup("doc-1", "Bracket", Some(Path::new("/x/Bracket.c3d")), &design)
            .unwrap();
        first.backup("doc-2", "Untitled", None, &design).unwrap();
        // A second session sees nothing while the first one runs.
        let second = Recovery::start(&root).unwrap();
        assert!(second.recovered().is_empty());
        // The first session crashes: its lock is released but its folder stays.
        drop(first.lock.take());
        std::mem::forget(first);
        let found = second.recovered();
        assert_eq!(found.len(), 2);
        let bracket = second
            .recovered_for(Path::new("/x/Bracket.c3d"))
            .unwrap();
        assert_eq!(bracket.name, "Bracket");
        assert!(Recovery::load(&bracket).is_ok());
        for e in &found {
            Recovery::delete(e);
        }
        assert!(second.recovered().is_empty());
        drop(second);
        assert_eq!(std::fs::read_dir(&root).unwrap().count(), 0);
    }

    #[test]
    fn a_clean_exit_and_discards_leave_nothing() {
        let root = temp("clean");
        let design = Design::new(NewDesignOptions::default());
        let mut s = Recovery::start(&root).unwrap();
        s.backup("doc-1", "A", None, &design).unwrap();
        assert!(s.has_backup("doc-1"));
        s.discard("doc-1");
        assert!(!s.has_backup("doc-1"));
        s.backup("doc-2", "B", None, &design).unwrap();
        drop(s);
        assert_eq!(std::fs::read_dir(&root).unwrap().count(), 0);
    }
}

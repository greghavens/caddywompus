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
        self.backup_product(key, name, original, design, None, None)
    }

    pub(crate) fn backup_product(
        &mut self,
        key: &str,
        name: &str,
        original: Option<&Path>,
        design: &Design,
        manufacturing: Option<&[u8]>,
        simulation: Option<&[u8]>,
    ) -> io::Result<()> {
        let bytes = cw_design::document::export_product_bytes(design, manufacturing, simulation)
            .map_err(|e| io::Error::other(e.to_string()))?;
        self.backup_bytes(key, name, original, "f3d", &bytes)
    }

    pub(crate) fn backup_bytes(
        &mut self,
        key: &str,
        name: &str,
        original: Option<&Path>,
        extension: &str,
        bytes: &[u8],
    ) -> io::Result<()> {
        let archive = self.archive(key).with_extension(extension);
        let staged = archive.with_extension("part");
        std::fs::write(&staged, bytes)?;
        std::fs::rename(&staged, &archive)?;
        // a drawing saved as a template (or back) leaves no backup of its old kind, removed
        // only once the new one is in place
        for other in ["f2d", "f2t"] {
            if extension != other && (extension == "f2d" || extension == "f2t") {
                let _ = std::fs::remove_file(archive.with_extension(other));
            }
        }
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
            for ext in ["f2d", "f2t", "sch", "brd", "lbr"] {
                let _ = std::fs::remove_file(archive.with_extension(ext));
            }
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
                if f.extension()
                    .is_none_or(|e| e != "f3d" && e != "f2d" && e != "f2t")
                    && crate::electronics::kind(&f).is_none()
                {
                    continue;
                }
                let Ok(text) = std::fs::read_to_string(f.with_extension(RECORD_EXT)) else {
                    continue;
                };
                let mut lines = text.lines();
                let name = lines.next().unwrap_or_default().to_owned();
                let original = lines.next().filter(|l| !l.is_empty()).map(PathBuf::from);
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
            let empty = std::fs::read_dir(dir)
                .is_ok_and(|mut d| d.all(|e| e.is_ok_and(|e| e.file_name() == LOCK_FILE)));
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
mod template_backup_tests {
    use super::*;

    #[test]
    fn a_template_keeps_one_backup_of_its_own_kind_and_is_recovered() {
        let root = tempfile::tempdir().unwrap();
        let mut rec = Recovery::start(root.path()).unwrap();
        // a drawing saved as a template: its backup changes kind, leaving one
        rec.backup_bytes("k", "Format", None, "f2d", b"d").unwrap();
        rec.backup_bytes("k", "Format", None, "f2t", b"t").unwrap();
        let archive = rec.archive("k");
        assert!(archive.with_extension("f2t").is_file());
        assert!(!archive.with_extension("f2d").exists());
        // the session ends without a clean exit
        drop(rec.lock.take());
        std::mem::forget(rec);
        let next = Recovery::start(root.path()).unwrap();
        let found = next.recovered();
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].file.extension().unwrap(), "f2t");
        // discarding removes it
        let mut next = next;
        next.backed_up.insert("k".to_owned());
        next.session = archive.parent().unwrap().to_path_buf();
        next.discard("k");
        assert!(!archive.with_extension("f2t").exists());
    }
}

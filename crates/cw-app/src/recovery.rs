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

use std::collections::BTreeMap;
use std::fs::File;
use std::io;
use std::path::{Path, PathBuf};
use std::time::SystemTime;

use cw_design::Design;

/// The folder of the data directory that holds recovery backups.
pub const RECOVERY_DIR: &str = "CrashRecovery";

/// The lock file of a session folder.
const LOCK_FILE: &str = "session.lock";

/// The extension of a backup's record: the document's name, its own file and the file name
/// of the archive beside it that holds it. Each backup is written to an archive of a new
/// name before the record is replaced, so a record always names a whole archive of the
/// document it describes, whatever the moment a session stops.
const RECORD_EXT: &str = "rec";

/// A backup's record as stored: a JSON object of the document's `name`, its own file as the
/// platform's path bytes (`original`, empty for none) and the file name of the archive
/// beside it (`archive`), so any name and path survive whole.
fn record_json(name: &str, original: Option<&Path>, archive: &str) -> serde_json::Value {
    use std::os::unix::ffi::OsStrExt;
    serde_json::json!({
        "name": name,
        "original": original.map_or_else(Vec::new, |p| p.as_os_str().as_bytes().to_vec()),
        "archive": archive,
    })
}

/// A record read back: name, own file and archive file name.
fn read_record(bytes: &[u8]) -> Option<(String, Option<PathBuf>, String)> {
    use std::os::unix::ffi::OsStrExt;
    let v: serde_json::Value = serde_json::from_slice(bytes).ok()?;
    let name = v.get("name")?.as_str()?.to_owned();
    let original: Vec<u8> = v
        .get("original")?
        .as_array()?
        .iter()
        .map(|b| b.as_u64().and_then(|b| u8::try_from(b).ok()))
        .collect::<Option<_>>()?;
    let archive = v.get("archive")?.as_str()?.to_owned();
    let original =
        (!original.is_empty()).then(|| PathBuf::from(std::ffi::OsStr::from_bytes(&original)));
    Some((name, original, archive))
}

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
        // `<key>~<n>.<ext>` beside `<key>.rec`; older sessions wrote `<key>.<ext>`
        let stem = self
            .file
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        let key = stem.split('~').next().unwrap_or_default();
        self.file.with_file_name(format!("{key}.{RECORD_EXT}"))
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
    /// The archive holding each backed-up document's latest backup.
    backed_up: BTreeMap<String, PathBuf>,
    /// The number the next archive's name takes.
    generation: u64,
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
            backed_up: BTreeMap::new(),
            generation: 0,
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
        // a new archive, then the record naming it, then the old archive removed: a record
        // never names an archive of another kind, file or moment
        self.generation += 1;
        let archive = self
            .session
            .join(format!("{key}~{}.{extension}", self.generation));
        let staged = archive.with_extension("part");
        std::fs::write(&staged, bytes)?;
        std::fs::rename(&staged, &archive)?;
        let file = archive
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
        let text =
            serde_json::to_vec(&record_json(name, original, &file)).map_err(io::Error::other)?;
        let record = self.archive(key).with_extension(RECORD_EXT);
        let staged = record.with_extension("rec-part");
        std::fs::write(&staged, text)?;
        std::fs::rename(&staged, &record)?;
        if let Some(old) = self.backed_up.insert(key.to_owned(), archive.clone())
            && old != archive
        {
            let _ = std::fs::remove_file(old);
        }
        Ok(())
    }

    /// The archive holding a document's latest backup in this session.
    #[must_use]
    #[cfg(test)]
    pub(crate) fn backup_file(&self, key: &str) -> Option<&Path> {
        self.backed_up.get(key).map(PathBuf::as_path)
    }

    /// Whether this session holds a backup of `key`.
    #[must_use]
    pub fn has_backup(&self, key: &str) -> bool {
        self.backed_up.contains_key(key)
    }

    /// The keys this session holds backups of.
    pub fn backed_up(&self) -> impl Iterator<Item = &str> {
        self.backed_up.keys().map(String::as_str)
    }

    /// Removes the backup of one document (saved or closed).
    pub fn discard(&mut self, key: &str) {
        if let Some(archive) = self.backed_up.remove(key) {
            let _ = std::fs::remove_file(self.archive(key).with_extension(RECORD_EXT));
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
            let mut unreadable = false;
            for record in files.filter_map(Result::ok).map(|e| e.path()) {
                if record.extension().is_none_or(|e| e != RECORD_EXT) {
                    continue;
                }
                let Ok(bytes) = std::fs::read(&record) else {
                    unreadable = true;
                    continue;
                };
                let (name, original, f) = if let Some((name, original, file)) = read_record(&bytes)
                {
                    (name, original, dir.join(file))
                } else {
                    // an older session's record: name and file on two lines, then either
                    // the archive's own file name on a third or an archive of the record's
                    // stem beside it
                    let text = String::from_utf8_lossy(&bytes);
                    let mut lines = text.lines();
                    let name = lines.next().unwrap_or_default().to_owned();
                    let original = lines.next().filter(|l| !l.is_empty()).map(PathBuf::from);
                    let named = lines
                        .next()
                        .filter(|l| !l.is_empty() && Path::new(l).file_name() == Some(l.as_ref()))
                        .map(|l| dir.join(l))
                        .filter(|p| p.is_file());
                    let Some(f) = named.or_else(|| {
                        ["f3d", "f2d", "f2t", "sch", "brd", "lbr"]
                            .iter()
                            .map(|e| record.with_extension(e))
                            .find(|p| p.is_file())
                    }) else {
                        unreadable = true;
                        continue;
                    };
                    (name, original, f)
                };
                if !f.is_file() {
                    unreadable = true;
                    continue;
                }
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
            // a folder whose records could not all be read is kept, so no backup is ever
            // deleted for want of reading it; an archive no record names was never
            // committed (its session stopped before the record was written)
            if !any && !unreadable {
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

    fn stop(mut rec: Recovery) {
        // the session ends without a clean exit
        drop(rec.lock.take());
        std::mem::forget(rec);
    }

    #[test]
    fn any_file_path_comes_back_whole() {
        let root = tempfile::tempdir().unwrap();
        let mut rec = Recovery::start(root.path()).unwrap();
        let original = Path::new("/projects/odd\nfolder/Part.f2d");
        rec.backup_bytes("k", "Part\nTwo", Some(original), "f2d", b"d")
            .unwrap();
        stop(rec);
        let found = Recovery::start(root.path()).unwrap().recovered();
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].original.as_deref(), Some(original));
        assert_eq!(found[0].name, "Part\nTwo");
    }

    #[test]
    fn an_earlier_three_line_record_finds_the_archive_it_names() {
        let root = tempfile::tempdir().unwrap();
        let mut rec = Recovery::start(root.path()).unwrap();
        rec.backup_bytes("k", "Part", None, "f2d", b"d").unwrap();
        let archive = rec.backup_file("k").unwrap().to_path_buf();
        // the record format before JSON: name, original path, archive file name
        let old = archive.with_file_name("k~7.f2d");
        std::fs::rename(&archive, &old).unwrap();
        std::fs::write(
            archive.with_file_name("k.rec"),
            "Part\n/projects/Part.f2d\nk~7.f2d\n",
        )
        .unwrap();
        stop(rec);
        let found = Recovery::start(root.path()).unwrap().recovered();
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].file, old);
        assert_eq!(found[0].name, "Part");
        assert_eq!(
            found[0].original.as_deref(),
            Some(Path::new("/projects/Part.f2d"))
        );
    }

    #[test]
    fn a_folder_with_a_record_that_cannot_be_read_is_kept() {
        let root = tempfile::tempdir().unwrap();
        let mut rec = Recovery::start(root.path()).unwrap();
        rec.backup_bytes("k", "Part", None, "f2d", b"d").unwrap();
        let archive = rec.backup_file("k").unwrap().to_path_buf();
        // a record naming an archive that is not there
        std::fs::write(archive.with_file_name("j.rec"), b"garbage").unwrap();
        std::fs::remove_file(archive.with_file_name("k.rec")).unwrap();
        stop(rec);
        assert!(Recovery::start(root.path()).unwrap().recovered().is_empty());
        assert!(archive.is_file());
    }

    #[test]
    fn a_template_keeps_one_backup_of_its_own_kind_and_is_recovered() {
        let root = tempfile::tempdir().unwrap();
        let mut rec = Recovery::start(root.path()).unwrap();
        // a drawing saved as a template: its backup changes kind, leaving one
        rec.backup_bytes("k", "Format", None, "f2d", b"d").unwrap();
        rec.backup_bytes("k", "Format", None, "f2t", b"t").unwrap();
        let archive = rec.backup_file("k").unwrap().to_path_buf();
        assert_eq!(archive.extension().unwrap(), "f2t");
        let kept: Vec<_> = std::fs::read_dir(archive.parent().unwrap())
            .unwrap()
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| p.extension().is_some_and(|e| e == "f2d" || e == "f2t"))
            .collect();
        assert_eq!(kept, vec![archive.clone()]);
        stop(rec);
        let next = Recovery::start(root.path()).unwrap();
        let found = next.recovered();
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].file.extension().unwrap(), "f2t");
        // a stop after a newer archive is written but before its record leaves the record
        // naming the archive it describes
        std::fs::write(archive.with_file_name("k~99.f2d"), b"newer").unwrap();
        let found = next.recovered();
        assert_eq!(found.len(), 1);
        assert_eq!(found[0].file, archive);
        // discarding removes it
        let mut next = next;
        next.backed_up.insert("k".to_owned(), archive.clone());
        next.session = archive.parent().unwrap().to_path_buf();
        next.discard("k");
        assert!(!archive.exists());
    }
}

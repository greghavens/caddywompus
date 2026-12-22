//! The recent-files list.
//!
//! The stored list keeps every entry, oldest first; it has no cap. An entry is keyed on the
//! document's unique id (compared exactly; the path plays no part): adding an id already
//! present moves that entry to the most recent end and keeps its old path and display name,
//! and an empty id is ignored. Removing by path ignores case.
//!
//! What adds an entry: opening a file (unless the open asks not to change the list), the
//! first save of a never-saved document and every save-as. A plain save of a saved file and
//! creating a new document add nothing.
//!
//! The menu shows at most [`SHOWN`] entries, most recent first. When more exist, the pinned
//! entries are kept and the remaining places go to the newest unpinned ones. Entries whose
//! file no longer exists are dropped whenever the list is loaded or read; a failed open
//! leaves its entry alone.

use std::path::{Path, PathBuf};

/// The number of entries the menu shows.
pub const SHOWN: usize = 6;

/// The id of the menu item that clears the list.
pub const CLEAR_ITEM_ID: &str = "clearRecentItems";

/// The id of the placeholder item of an empty list.
pub const EMPTY_ITEM_ID: &str = "emptyRecentItems";

/// One remembered document.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RecentEntry {
    /// The document's unique id.
    pub id: String,
    /// The file.
    pub path: PathBuf,
    /// The name shown.
    pub display_name: String,
    /// Kept in the menu when the list is long.
    pub pinned: bool,
}

/// The recent-files list.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct RecentFiles {
    /// Oldest first.
    entries: Vec<RecentEntry>,
    /// Whether the list changed since it was loaded or written.
    pub dirty: bool,
}

impl RecentFiles {
    /// An empty list.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// A list holding `entries` (oldest first).
    #[must_use]
    pub const fn from_entries(entries: Vec<RecentEntry>) -> Self {
        Self {
            entries,
            dirty: false,
        }
    }

    /// The stored entries, oldest first.
    #[must_use]
    pub fn entries(&self) -> &[RecentEntry] {
        &self.entries
    }

    /// Adds a document or moves it to the most recent end. Returns whether the list
    /// changed.
    pub fn add(&mut self, id: &str, path: &Path, display_name: &str) -> bool {
        if id.is_empty() {
            return false;
        }
        if let Some(at) = self.entries.iter().position(|e| e.id == id) {
            let entry = self.entries.remove(at);
            self.entries.push(entry);
        } else {
            self.entries.push(RecentEntry {
                id: id.to_owned(),
                path: path.to_path_buf(),
                display_name: display_name.to_owned(),
                pinned: false,
            });
        }
        self.dirty = true;
        true
    }

    /// Removes the entries of a file (the path compared without regard to case). Returns
    /// whether one was removed.
    pub fn remove_path(&mut self, path: &Path) -> bool {
        let wanted = path.to_string_lossy().to_lowercase();
        let before = self.entries.len();
        self.entries
            .retain(|e| e.path.to_string_lossy().to_lowercase() != wanted);
        let removed = self.entries.len() != before;
        self.dirty |= removed;
        removed
    }

    /// Pins or unpins an entry. Returns whether the entry exists.
    pub fn set_pinned(&mut self, id: &str, pinned: bool) -> bool {
        match self.entries.iter_mut().find(|e| e.id == id) {
            Some(e) => {
                e.pinned = pinned;
                self.dirty = true;
                true
            }
            None => false,
        }
    }

    /// Empties the list.
    pub fn clear(&mut self) {
        self.entries.clear();
        self.dirty = true;
    }

    /// Drops the entries whose file does not exist (`exists` decides). Does not mark the list
    /// as changed.
    pub fn prune(&mut self, exists: &dyn Fn(&Path) -> bool) {
        self.entries.retain(|e| exists(&e.path));
    }

    /// The entries the menu shows, most recent first, after dropping missing files.
    pub fn shown(&mut self, exists: &dyn Fn(&Path) -> bool) -> Vec<RecentEntry> {
        self.prune(exists);
        let newest_first: Vec<&RecentEntry> = self.entries.iter().rev().collect();
        if newest_first.len() <= SHOWN {
            return newest_first.into_iter().cloned().collect();
        }
        let pinned = newest_first.iter().filter(|e| e.pinned).count().min(SHOWN);
        let mut free = SHOWN - pinned;
        let mut pinned_left = pinned;
        newest_first
            .into_iter()
            .filter(|e| {
                if e.pinned {
                    if pinned_left > 0 {
                        pinned_left -= 1;
                        return true;
                    }
                    false
                } else if free > 0 {
                    free -= 1;
                    true
                } else {
                    false
                }
            })
            .cloned()
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn all(_: &Path) -> bool {
        true
    }

    #[test]
    fn add_moves_and_keeps_old_path() {
        let mut r = RecentFiles::new();
        assert!(!r.add("", Path::new("x.c3d"), "x"));
        r.add("a", Path::new("a.c3d"), "A");
        r.add("b", Path::new("b.c3d"), "B");
        r.add("a", Path::new("moved.c3d"), "Moved");
        let ids: Vec<&str> = r.entries().iter().map(|e| e.id.as_str()).collect();
        assert_eq!(ids, ["b", "a"]);
        assert_eq!(r.entries()[1].path, Path::new("a.c3d"));
        assert_eq!(r.entries()[1].display_name, "A");
        let shown = r.shown(&all);
        assert_eq!(shown[0].id, "a");
        assert!(r.remove_path(Path::new("B.C3D")));
        assert!(!r.remove_path(Path::new("b.c3d")));
        r.clear();
        assert!(r.entries().is_empty());
    }

    #[test]
    fn long_list_keeps_pinned_and_newest() {
        let mut r = RecentFiles::new();
        for i in 0..10 {
            r.add(&format!("d{i}"), Path::new(&format!("d{i}.c3d")), "d");
        }
        r.set_pinned("d0", true);
        r.set_pinned("d2", true);
        assert!(!r.set_pinned("zz", true));
        let ids: Vec<String> = r.shown(&all).into_iter().map(|e| e.id).collect();
        assert_eq!(ids, ["d9", "d8", "d7", "d6", "d2", "d0"]);
        // The stored list itself is not capped.
        assert_eq!(r.entries().len(), 10);
    }

    #[test]
    fn missing_files_are_dropped_when_read() {
        let mut r = RecentFiles::new();
        r.add("a", Path::new("gone.c3d"), "A");
        r.add("b", Path::new("here.c3d"), "B");
        r.dirty = false;
        let shown = r.shown(&|p: &Path| p != Path::new("gone.c3d"));
        assert_eq!(shown.len(), 1);
        assert_eq!(r.entries().len(), 1);
        // Pruning alone does not mark the list for writing.
        assert!(!r.dirty);
    }
}

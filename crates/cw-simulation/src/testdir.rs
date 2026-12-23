//! A scratch directory for tests that is removed when the test ends, so test
//! runs leave nothing behind in the temp dir.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};

/// A fresh, empty directory under [`std::env::temp_dir`], removed on drop.
pub(crate) struct TestDir(PathBuf);

impl TestDir {
    /// Creates `cw-simulation-<label>-<pid>-<seq>`: the process id and a
    /// per-process sequence keep concurrent tests apart.
    pub(crate) fn new(label: &str) -> Self {
        static SEQ: AtomicU32 = AtomicU32::new(0);
        let dir = std::env::temp_dir().join(format!(
            "cw-simulation-{label}-{}-{}",
            std::process::id(),
            SEQ.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("fresh test dir");
        Self(dir)
    }
}

impl std::ops::Deref for TestDir {
    type Target = Path;
    fn deref(&self) -> &Path {
        &self.0
    }
}

impl Drop for TestDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

#[cfg(test)]
mod tests {
    use super::TestDir;

    /// The directory exists while the guard lives and is gone after.
    #[test]
    fn removed_on_drop() {
        let dir = TestDir::new("testdir");
        std::fs::write(dir.join("f"), b"x").unwrap();
        let path = dir.to_path_buf();
        assert!(path.is_dir());
        drop(dir);
        assert!(!path.exists());
    }
}

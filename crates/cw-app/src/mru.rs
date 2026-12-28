//! Recently used values of command inputs that keep them (core-app-ui.md, command dialogs).
//!
//! Each input keeps at most [`MRU_LIMIT`] values, oldest first. A value pushed again moves
//! to the end; when the list is full the oldest value is dropped. The lists belong to the
//! user and are kept in `mru-values.json` in the caddywompus data folder; test builds keep
//! them in memory only.

use std::collections::BTreeMap;
use std::sync::Mutex;

/// The most values an input keeps.
pub const MRU_LIMIT: usize = 5;

#[cfg(not(test))]
static STORE: Mutex<Option<BTreeMap<String, Vec<String>>>> = Mutex::new(None);

// Each test runs on a thread of its own: a store per thread keeps tests from evicting one
// another's values.
#[cfg(test)]
thread_local! {
    static STORE: Mutex<Option<BTreeMap<String, Vec<String>>>> = const { Mutex::new(None) };
}

fn file() -> Option<std::path::PathBuf> {
    if cfg!(test) {
        return None;
    }
    crate::preferences::data_dir().map(|d| d.join("mru-values.json"))
}

fn with<T>(f: impl FnOnce(&mut BTreeMap<String, Vec<String>>) -> T) -> T {
    let run = |store: &Mutex<Option<BTreeMap<String, Vec<String>>>>| {
        let mut guard = store
            .lock()
            .unwrap_or_else(std::sync::PoisonError::into_inner);
        let store = guard.get_or_insert_with(|| {
            file()
                .and_then(|p| std::fs::read(p).ok())
                .and_then(|b| serde_json::from_slice(&b).ok())
                .unwrap_or_default()
        });
        f(store)
    };
    #[cfg(not(test))]
    return run(&STORE);
    #[cfg(test)]
    return STORE.with(run);
}

/// The values an input keeps, oldest first.
#[must_use]
pub fn recent(key: &str) -> Vec<String> {
    with(|s| s.get(key).cloned().unwrap_or_default())
}

/// Records a value for an input: an empty value is ignored; an equal value already kept is
/// moved to the end; the oldest values are dropped to stay within [`MRU_LIMIT`].
pub fn push(key: &str, value: &str) {
    if value.is_empty() {
        return;
    }
    let saved = with(|s| {
        let list = s.entry(key.to_owned()).or_default();
        list.retain(|v| v != value);
        while list.len() >= MRU_LIMIT {
            list.remove(0);
        }
        list.push(value.to_owned());
        serde_json::to_vec_pretty(&*s).ok()
    });
    if let (Some(path), Some(bytes)) = (file(), saved) {
        if let Some(dir) = path.parent() {
            let _ = std::fs::create_dir_all(dir);
        }
        let _ = std::fs::write(path, bytes);
    }
}

#[cfg(test)]
pub(crate) fn clear(key: &str) {
    with(|s| {
        s.remove(key);
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn values_are_kept_oldest_first_moved_on_reuse_and_capped() {
        let key = "test.mru.order";
        clear(key);
        for v in ["a", "b", "", "c", "a"] {
            push(key, v);
        }
        assert_eq!(recent(key), ["b", "c", "a"]);
        for v in ["d", "e", "f"] {
            push(key, v);
        }
        assert_eq!(recent(key), ["c", "a", "d", "e", "f"]);
        clear(key);
    }
}

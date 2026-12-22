//! Helpers shared by the integration tests.

#![allow(dead_code)]

use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

use cw_design::{Design, EntryKey, ParamKey};
use cw_features::FeatureClass;

/// A fresh, empty directory under the system temporary directory.
pub fn scratch_dir(tag: &str) -> PathBuf {
    static N: AtomicU64 = AtomicU64::new(0);
    let dir = std::env::temp_dir().join(format!(
        "cw-design-{tag}-{}-{}",
        std::process::id(),
        N.fetch_add(1, Ordering::Relaxed)
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

/// Adds a feature and returns its entry.
pub fn feature(design: &mut Design, class: FeatureClass, expressions: &[&str]) -> EntryKey {
    design
        .add_feature(class, expressions)
        .expect("add feature")
        .expect("timeline entry")
}

/// The parameter named `name`.
pub fn param(design: &Design, name: &str) -> ParamKey {
    design
        .user_parameter_by_name(Some(name))
        .expect("lookup")
        .or_else(|| design.model_parameter_by_name(Some(name)).expect("lookup"))
        .unwrap_or_else(|| panic!("no parameter {name}"))
}

/// The names of the represented timeline items.
pub fn item_names(design: &Design) -> Vec<String> {
    (0..design.timeline_count().expect("count"))
        .map(|i| {
            let k = design.timeline_item(i).expect("item").expect("in range");
            design.entry_name(k).expect("name")
        })
        .collect()
}

/// Asserts two floats agree to 1e-9 relative.
pub fn close(a: f64, b: f64) {
    assert!(
        (a - b).abs() <= 1e-9 * a.abs().max(b.abs()).max(1.0),
        "{a} != {b}"
    );
}

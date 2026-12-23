//! The four content stores read completely and write back byte for byte.
//!
//! Skipped (early return) when `CW_TEST_CONTENT_DIR` is unset; point it at the installed
//! `slib/content` folder holding `advancedphysical`, `advancedappearance`, `physical` and
//! `appearance`.

use cw_materials::store::Store;

const STORES: [(&str, usize, usize); 4] = [
    ("advancedphysical", 28, 2120),
    ("advancedappearance", 16, 266),
    ("physical", 19, 783),
    ("appearance", 51, 98),
];

#[test]
fn content_stores_round_trip() {
    let Some(dir) = std::env::var_os("CW_TEST_CONTENT_DIR") else {
        return;
    };
    let dir = std::path::PathBuf::from(dir);
    for (name, schemas, assets) in STORES {
        let data = std::fs::read(dir.join(name).join("data")).unwrap();
        let store = Store::read(&data).unwrap();
        assert_eq!(store.schemas().count(), schemas, "{name}");
        assert_eq!(store.assets().count(), assets, "{name}");
        assert!(store.library_id().is_some(), "{name}");
        assert!(
            store.to_bytes().unwrap() == data,
            "{name} does not write back"
        );
    }
}

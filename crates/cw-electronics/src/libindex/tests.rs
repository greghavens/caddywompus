//! Index, query guard and search over a small library.

use std::path::PathBuf;

use super::index::LibraryIndex;
use super::search::{SearchInput, TARGET_PACKAGES, comparison};
use super::{LibraryErrorCode, LibraryManager};

const LBR: &str = r#"<?xml version="1.0" encoding="utf-8"?>
<!DOCTYPE eagle SYSTEM "eagle.dtd">
<eagle version="9.6.2">
<drawing>
<library>
<description>Test parts</description>
<packages>
<package name="R0603"><description>Chip 0603</description><smd name="1" x="-0.8" y="0" dx="0.8" dy="0.8" layer="1"/><smd name="2" x="0.8" y="0" dx="0.8" dy="0.8" layer="1"/></package>
<package name="AXIAL-7.6"><description>Axial resistor</description><pad name="1" x="-3.8" y="0" drill="0.8"/><pad name="2" x="3.8" y="0" drill="0.8"/></package>
</packages>
<symbols>
<symbol name="R"><pin name="1" x="-5" y="0" length="short"/><pin name="2" x="5" y="0" length="short" rot="R180"/></symbol>
</symbols>
<devicesets>
<deviceset name="R" prefix="R" uservalue="yes"><description>Resistor</description>
<gates><gate name="G$1" symbol="R" x="0" y="0"/></gates>
<devices>
<device name="0603" package="R0603"><connects><connect gate="G$1" pin="1" pad="1"/><connect gate="G$1" pin="2" pad="2"/></connects>
<technologies><technology name=""/></technologies></device>
<device name="AXIAL" package="AXIAL-7.6"><connects><connect gate="G$1" pin="1" pad="1"/><connect gate="G$1" pin="2" pad="2"/></connects>
<technologies><technology name=""/></technologies></device>
</devices></deviceset>
<deviceset name="R-10K" prefix="R"><description>Fixed 10k resistor</description>
<gates><gate name="G$1" symbol="R" x="0" y="0"/></gates>
<devices>
<device name="" package="R0603"><connects><connect gate="G$1" pin="1" pad="1"/><connect gate="G$1" pin="2" pad="2"/></connects>
<technologies><technology name=""><attribute name="VALUE" value="10k"/><attribute name="TOLERANCE" value="1%"/></technology>
<technology name="HV"><attribute name="VALUE" value="4k7"/></technology></technologies></device>
</devices></deviceset>
</devicesets>
</library>
</drawing>
</eagle>
"#;

fn setup(tag: &str) -> (PathBuf, LibraryManager, String) {
    let dir = std::env::temp_dir().join(format!("cw-libindex-{tag}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let lbr = dir.join("test-parts.lbr");
    std::fs::write(&lbr, LBR).unwrap();
    let db = dir.join("libraries.db");
    let idx = LibraryIndex::open(&db).unwrap();
    idx.add_local_library(&lbr, true).unwrap();
    let loc = super::index::local_location(&lbr);
    (dir, LibraryManager::new(Some(&db)), loc)
}

#[test]
fn query_guard_fixtures() {
    let (dir, m, _) = setup("guard");
    let code = |sql: &str| {
        m.execute_query(sql, 500, 2.0, None)
            .map(|_| ())
            .unwrap_err()
            .code
    };
    assert_eq!(code("SELECT 1; SELECT 2"), LibraryErrorCode::SyntaxError);
    assert_eq!(code("SELEC 1"), LibraryErrorCode::SyntaxError);
    assert_eq!(
        code("SELECT nope FROM libraries_v1"),
        LibraryErrorCode::SyntaxError
    );
    assert_eq!(code(""), LibraryErrorCode::SyntaxError);
    let r = m.execute_query("SELECT 1;  \n", 500, 2.0, None).unwrap();
    assert_eq!(r.row_count(), 1);
    for (rows, t) in [(20000, 2.0), (0, 2.0), (500, 6.0), (500, 0.0)] {
        assert_eq!(
            m.execute_query("SELECT 1", rows, t, None).unwrap_err().code,
            LibraryErrorCode::InvalidArgument
        );
    }
    assert!(m.execute_query("SELECT 1", 10_000, 5.0, None).is_ok());
    assert_eq!(
        code(
            "WITH RECURSIVE c(x) AS (SELECT 1 UNION ALL SELECT x + 1 FROM c) SELECT count(*) FROM c"
        ),
        LibraryErrorCode::Timeout
    );
    for sql in [
        "SELECT * FROM Libraries",
        "SELECT * FROM main.Libraries",
        "SELECT * FROM components_v1 c JOIN DeviceSets d ON d.id = c.library_id",
        "SELECT * FROM libraries_v1 l JOIN Libraries x ON x.id = l.library_id",
        "WITH x AS (SELECT * FROM Libraries) SELECT * FROM x",
        "SELECT * FROM libraries_v1 WHERE library_id IN (SELECT id FROM Libraries)",
        "SELECT * FROM pragma_table_info('Libraries')",
        "SELECT lsref('p', 'a', 'b', 'c')",
        "VACUUM",
        "BEGIN",
    ] {
        let e = m.execute_query(sql, 500, 2.0, None).unwrap_err();
        assert_eq!(e.code, LibraryErrorCode::NotAllowed, "{sql}: {e}");
        assert!(
            e.message.contains("libraries_v1, components_v1"),
            "{sql}: {e}"
        );
    }
    let missing = LibraryManager::new(Some(&dir.join("none.db")));
    assert_eq!(
        missing
            .execute_query("SELECT 1", 500, 2.0, None)
            .unwrap_err()
            .code,
        LibraryErrorCode::DatabaseUnavailable
    );
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn views_and_refs() {
    let (dir, m, loc) = setup("views");
    let r = m
        .execute_query(
            "SELECT ref, component, device, technology, package FROM components_v1 ORDER BY component, device, technology",
            500,
            2.0,
            None,
        )
        .unwrap();
    assert_eq!(r.row_count(), 4);
    let first = r.string_value(0, 0).unwrap();
    assert!(first.starts_with("c1:ltLocalPath|"));
    let c = m.component_by_ref(&first, None).unwrap();
    assert_eq!(c.name, "R");
    assert!(c.is_generic);
    assert_eq!(c.devices.len(), 2);
    let r = m
        .execute_query(
            "SELECT value, value_num, value_unit FROM attributes_v1 WHERE name = 'VALUE' ORDER BY value_num",
            500,
            2.0,
            None,
        )
        .unwrap();
    assert_eq!(r.double_value(0, 1), Some(4700.0));
    assert_eq!(r.string_value(1, 0).as_deref(), Some("10k"));
    assert_eq!(r.string_value(1, 2).as_deref(), Some(""));
    let p = super::refs::package_ref("ltLocalPath", &loc, "R0603");
    let pk = m.package_by_ref(&p, None).unwrap();
    assert!(pk.has_smds && !pk.has_pads);
    assert_eq!(
        m.package_by_ref("p1:ltLocalPath|x|y", None)
            .unwrap_err()
            .code,
        LibraryErrorCode::StaleRef
    );
    let libs = m.libraries().unwrap();
    assert_eq!(libs.len(), 1);
    assert_eq!(libs[0].kind, "local");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn searches() {
    let (dir, m, _) = setup("search");
    let page = m.search(&SearchInput::new("resistor")).unwrap();
    assert_eq!(page.total_count, 2);
    assert_eq!(page.count(), 2);
    assert!(page.next_page_input().is_none());
    let mut i = SearchInput::new("");
    i.value = "4.7k".into();
    let page = m.search(&i).unwrap();
    assert_eq!(page.warnings, vec!["valueNotMatched".to_string()]);
    assert_eq!(page.hits.len(), 2);
    let mut i = SearchInput::new("");
    i.add_attribute_filter("value", comparison::GREATER, "5k");
    let page = m.search(&i).unwrap();
    assert_eq!(page.hits.len(), 1);
    assert_eq!(page.hits[0].component.as_deref(), Some("R-10K"));
    assert_eq!(page.hits[0].technology.as_deref(), Some(""));
    let mut i = SearchInput::new("axial");
    i.target = TARGET_PACKAGES;
    let page = m.search(&i).unwrap();
    assert_eq!(page.hits.len(), 1);
    assert!(page.hits[0].reference.is_none());
    let rerun = m.execute_query(&page.sql, 500, 2.0, None).unwrap();
    assert_eq!(rerun.row_count(), 1);
    let mut i = SearchInput::new("");
    i.limit = 1;
    let page = m.search(&i).unwrap();
    assert_eq!(page.total_count, 2);
    let next = m.next_page(&page).unwrap().unwrap();
    assert_eq!(next.hits.len(), 1);
    assert!(next.next_page_input().is_none());
    let _ = std::fs::remove_dir_all(&dir);
}

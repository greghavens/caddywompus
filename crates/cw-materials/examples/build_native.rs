//! Build the native library catalogue from an installed `slib/content` folder:
//!
//! `cargo run -p cw-materials --example build_native -- <content folder> <info folder>
//! <output .matlib> [<replacement table>]`
//!
//! `<content folder>` holds one folder per store, each with `data` and `localization/`.
//! `<info folder>` holds, per store, `<store>/master.json` and `<store>/detail.json`: the
//! two info index tables exported as JSON arrays of row objects, for example with
//! `sqlite3 -json infostore.db 'select * from infomaster'` (and `infodetail order by id`).
//! The optional replacement table holds one `old<TAB>new` pair per line.

use cw_materials::localization::{LANGUAGE_CODES, Localization, find_table};
use cw_materials::native::{InfoDetail, InfoIndex, InfoMaster, NativeCatalog, NativeStore};
use cw_materials::physical::json::{self, Json};
use cw_materials::store::Store;
use std::path::Path;

const STORES: [&str; 4] = [
    "advancedphysical",
    "advancedappearance",
    "physical",
    "appearance",
];

fn rows(path: &Path) -> Result<Vec<Json>, Box<dyn std::error::Error>> {
    let text = std::fs::read_to_string(path)?;
    if text.trim().is_empty() {
        return Ok(Vec::new());
    }
    match json::parse(&text)? {
        Json::Arr(a) => Ok(a),
        _ => Err(format!("{} is not a list", path.display()).into()),
    }
}

fn text(row: &Json, k: &str) -> Result<String, Box<dyn std::error::Error>> {
    Ok(row
        .get(k)
        .and_then(Json::as_str)
        .ok_or_else(|| format!("{k} is not text"))?
        .to_owned())
}

fn int(row: &Json, k: &str) -> Result<i64, Box<dyn std::error::Error>> {
    match row.get(k) {
        Some(Json::Int(i)) => Ok(*i),
        Some(Json::UInt(u)) => Ok(i64::try_from(*u)?),
        _ => Err(format!("{k} is not an integer").into()),
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    let (content, info, output, table) = match args.as_slice() {
        [_, c, i, o] => (c, i, o, None),
        [_, c, i, o, t] => (c, i, o, Some(t)),
        _ => {
            return Err(
                "usage: build_native <content folder> <info folder> <output .matlib> \
                        [<replacement table>]"
                    .into(),
            );
        }
    };
    let mut catalog = NativeCatalog::default();
    for name in STORES {
        let dir = Path::new(content).join(name);
        let store = Store::read(&std::fs::read(dir.join("data"))?)?;
        let mut localizations = Vec::new();
        for code in LANGUAGE_CODES {
            if let Some(path) = find_table(&dir.join("localization"), name, code)? {
                localizations.push((code.to_owned(), Localization::parse(&std::fs::read(path)?)?));
            }
        }
        let info_dir = Path::new(info).join(name);
        let mut index = InfoIndex::default();
        for r in rows(&info_dir.join("master.json"))? {
            index.master.push(InfoMaster {
                material_id: text(&r, "materialID")?,
                status: int(&r, "status")?,
                timestamp: int(&r, "timestamp")?,
                version: text(&r, "version")?,
                ui_name: text(&r, "uiname")?,
                thumbnail_uri: text(&r, "thumbnailURI")?,
            });
        }
        for r in rows(&info_dir.join("detail.json"))? {
            index.detail.push(InfoDetail {
                id: int(&r, "id")?,
                material_id: text(&r, "materialID")?,
                seqnum: int(&r, "seqnum")?,
                value: text(&r, "stringvalue")?,
                kind: text(&r, "type")?,
            });
        }
        catalog.stores.push(NativeStore {
            name: name.to_owned(),
            store,
            info: index,
            localizations,
        });
    }
    if let Some(table) = table {
        let pairs: Vec<(String, String)> = std::fs::read_to_string(table)?
            .lines()
            .filter_map(|l| l.split_once('\t'))
            .map(|(a, b)| (a.to_owned(), b.to_owned()))
            .collect();
        catalog.replace_text(&pairs)?;
    }
    std::fs::write(output, catalog.write()?)?;
    Ok(())
}

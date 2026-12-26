//! Convert an installed MaterialX `libraries` folder into the shipped data folder:
//!
//! `cargo run -p cw-materials --example convert_mtlx_libraries -- <source libraries folder>
//! <output folder> <replacement table>`
//!
//! The replacement table holds one `old<TAB>new` pair per line. Folders whose name is changed
//! by the table are converted: each `.mtlx` file is read with the tolerant reader, every pair
//! is replaced in element names, attribute names and attribute values (in table order), XML
//! comments are dropped, and the file is written in our own layout under its replaced name.
//! Other files of those folders (shader source) are not copied; the data folder holds our own
//! implementations of them. Every other folder is copied byte for byte. The tool fails when
//! an `old` string is still present in any converted output.
//!
//! The load order of all `.mtlx` files, computed on the source names with the file system
//! order the reference loader sees, is written to `load_order.txt` next to the libraries.

use cw_materials::mtlx::library::ntfs_order;
use cw_materials::mtlx::xml::{self, XmlElement, XmlNode};
use std::path::{Path, PathBuf};

type Table = Vec<(String, String)>;

fn replace_all(s: &str, table: &Table) -> String {
    table
        .iter()
        .fold(s.to_string(), |acc, (old, new)| acc.replace(old, new))
}

fn convert_element(e: &XmlElement, table: &Table) -> XmlElement {
    let mut out = XmlElement::new(replace_all(&e.name, table));
    for (k, v) in &e.attributes {
        out.attributes
            .push((replace_all(k, table), replace_all(v, table)));
    }
    for c in &e.children {
        match c {
            XmlNode::Element(child) => out
                .children
                .push(XmlNode::Element(convert_element(child, table))),
            XmlNode::Text(t) => out.children.push(XmlNode::Text(replace_all(t, table))),
        }
    }
    out
}

/// Files below `dir`, relative, in the order the reference loader visits them: the folder's
/// own files, then each subfolder depth first, both in file-system order.
fn visit(root: &Path, dir: &Path, out: &mut Vec<PathBuf>) -> std::io::Result<()> {
    let mut entries: Vec<_> = std::fs::read_dir(dir)?
        .collect::<Result<Vec<_>, _>>()?
        .into_iter()
        .map(|e| e.path())
        .collect();
    entries.sort_by(|a, b| {
        ntfs_order(
            &a.file_name().unwrap().to_string_lossy(),
            &b.file_name().unwrap().to_string_lossy(),
        )
    });
    for e in entries.iter().filter(|e| e.is_file()) {
        out.push(e.strip_prefix(root).unwrap().to_path_buf());
    }
    for e in entries.iter().filter(|e| e.is_dir()) {
        visit(root, e, out)?;
    }
    Ok(())
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    let [_, source, output, table] = args.as_slice() else {
        return Err(
            "usage: convert_mtlx_libraries <source libraries folder> <output folder> <replacement table>"
                .into(),
        );
    };
    let table: Table = std::fs::read_to_string(table)?
        .lines()
        .filter(|l| !l.trim().is_empty())
        .map(|l| {
            let (a, b) = l.split_once('\t').unwrap_or((l, ""));
            (a.to_string(), b.to_string())
        })
        .collect();
    let source = Path::new(source);
    let output = Path::new(output);
    let mut files = Vec::new();
    visit(source, source, &mut files)?;
    let mut order = Vec::new();
    for rel in &files {
        let rel_str = rel.to_string_lossy().replace('\\', "/");
        let top = rel_str.split('/').next().unwrap_or("");
        let converted = rel_str.contains('/') && replace_all(top, &table) != top;
        let target_rel = if converted {
            replace_all(&rel_str, &table)
        } else {
            rel_str.clone()
        };
        if rel_str.ends_with(".mtlx") {
            order.push(target_rel.clone());
        }
        if !rel_str.contains('/') {
            // Top-level files (the vendor's README) are not shipped; the data folder has its own.
            continue;
        }
        let target = output.join(&target_rel);
        std::fs::create_dir_all(target.parent().unwrap())?;
        let bytes = std::fs::read(source.join(rel))?;
        if !converted {
            std::fs::write(&target, bytes)?;
            continue;
        }
        if !rel_str.ends_with(".mtlx") {
            continue;
        }
        let nodes = xml::parse(&bytes).map_err(|e| format!("{rel_str}: {e}"))?;
        let root = nodes
            .iter()
            .find_map(|n| match n {
                XmlNode::Element(e) => Some(e),
                XmlNode::Text(_) => None,
            })
            .ok_or("no document element")?;
        let text = xml::write(&convert_element(root, &table));
        for (old, _) in &table {
            if text.contains(old.as_str()) || target_rel.contains(old.as_str()) {
                return Err(format!("{target_rel}: '{old}' remains after conversion").into());
            }
        }
        std::fs::write(&target, text)?;
    }
    std::fs::write(
        output.join("load_order.txt"),
        order.iter().map(|p| format!("{p}\n")).collect::<String>(),
    )?;
    println!("{} files, {} documents", files.len(), order.len());
    Ok(())
}

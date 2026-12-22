//! Acceptance test over the sample corpus (see `common/mod.rs`): every `.f3d` goes through the
//! container and back — member bytes are lifted into `.c3d` sections (member name as section
//! id), read back out, and the archive is rebuilt entry by entry exactly the way the cw-zip
//! corpus test rebuilds it (zstd members recompressed with the default settings and copied
//! back raw, everything else by size). The rebuilt bytes must equal the original byte for
//! byte.

mod common;

use std::fs;
use std::path::PathBuf;

use common::{samples, short};
use cw_c3d::Container;
use cw_zip::{Inflater, Method, WriterOptions, ZipArchive, ZipWriter, ZstdDeflater};

/// The options shared by every entry of `archive`, or a description of the first entry that
/// disagrees.
fn archive_options(archive: &ZipArchive<'_>) -> Result<WriterOptions, String> {
    let entries = archive.entries();
    let first = entries.first().ok_or("empty archive")?;
    let mode_of = |dir: bool| {
        entries
            .iter()
            .find(|e| e.is_dir() == dir)
            .and_then(|e| e.unix_mode())
            .unwrap_or(0)
    };
    let options = WriterOptions {
        modified: first.modified(),
        flags: first.flags(),
        directory_mode: mode_of(true),
        file_mode: mode_of(false),
    };
    for e in entries {
        let mode = if e.is_dir() {
            options.directory_mode
        } else {
            options.file_mode
        };
        if e.modified() != options.modified
            || e.flags() != options.flags
            || e.unix_mode() != Some(mode)
        {
            return Err(format!("{:?} differs from the first entry", e.name()));
        }
    }
    Ok(options)
}

/// Where `ours` first differs from `theirs`, located by entry.
fn first_difference(theirs: &ZipArchive<'_>, ours: &[u8]) -> Option<String> {
    let original = theirs.data();
    let offset = original
        .iter()
        .zip(ours)
        .position(|(a, b)| a != b)
        .or_else(|| (original.len() != ours.len()).then(|| original.len().min(ours.len())))?;
    let entry = theirs
        .entries()
        .iter()
        .rev()
        .find(|e| e.local_header_offset() <= offset as u64)
        .and_then(|e| e.name());
    Some(format!(
        "first difference at byte {offset} (in or after entry {entry:?}): original {:?}, rebuilt {:?}; lengths {} vs {}",
        original.get(offset),
        ours.get(offset),
        original.len(),
        ours.len()
    ))
}

/// Scratch directory under the maintainer's sanctioned scratch area (never `/tmp`).
fn scratch_dir() -> PathBuf {
    let home = std::env::var("HOME").unwrap_or_default();
    let dir = PathBuf::from(home).join("tmp/caddywompus-test/cw-c3d-corpus");
    let _ = fs::create_dir_all(&dir);
    dir
}

/// A filesystem-safe name for one sample's intermediate `.c3d` file.
fn safe_name(name: &str) -> String {
    let cleaned: String = name
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '.' || c == '-' {
                c
            } else {
                '_'
            }
        })
        .collect();
    format!("{cleaned}.c3d")
}

#[test]
fn corpus_round_trips_through_c3d_byte_identically() {
    let (root, paths) = samples();
    let dir = scratch_dir();
    let mut identical = 0;
    let mut failures = Vec::new();
    for path in &paths {
        let ident = short(&root, path);
        let bytes = fs::read(path).unwrap();
        let archive = ZipArchive::new(&bytes).unwrap();
        let options = match archive_options(&archive) {
            Ok(o) => o,
            Err(why) => {
                failures.push(format!("{ident}: {why}"));
                continue;
            }
        };

        // f3d -> c3d: every file member becomes one section keyed by its name.
        let c3d_path = dir.join(safe_name(&ident));
        let _ = fs::remove_file(&c3d_path);
        let mut c3d = Container::create(&c3d_path).unwrap();
        let mut inflater = Inflater::new();
        let mut data = Vec::new();
        for e in archive.entries() {
            if e.is_dir() {
                continue; // directories carry no content; the rebuild re-adds them
            }
            let name = e.name().expect("ASCII name");
            data.clear();
            archive.read_into(e, &mut inflater, &mut data).unwrap();
            c3d.set_section(name, &data).unwrap();
        }
        c3d.save(&ident).unwrap();

        // c3d -> f3d: read the member bytes back out of the container and rebuild.
        drop(c3d); // the advisory lock lives as long as the handle
        let reopened = Container::open(&c3d_path).unwrap();
        reopened.verify_all().unwrap();
        let head = reopened.head().unwrap().clone();
        let mut writer = ZipWriter::new(Vec::with_capacity(bytes.len()), options);
        for e in archive.entries() {
            let name = e.name().expect("ASCII name");
            if e.is_dir() {
                writer.add_directory(name).unwrap();
                continue;
            }
            let data = reopened.read_section(&head, name).unwrap();
            match e.method() {
                Some(Method::Zstd) => {
                    let mut deflater = ZstdDeflater::default();
                    let mut packed = Vec::new();
                    deflater.compress_into(&data, &mut packed).unwrap();
                    writer
                        .add_raw_file(name, Method::Zstd, e.crc32(), data.len() as u64, &packed)
                        .unwrap();
                }
                _ => writer.add_file(name, &data).unwrap(),
            }
        }
        let ours = writer.finish().unwrap();

        match first_difference(&archive, &ours) {
            None => identical += 1,
            Some(diff) => failures.push(format!("{ident}: {diff}")),
        }
        let _ = fs::remove_file(&c3d_path);
    }
    eprintln!(
        "byte-identical through the c3d container: {identical} / {} samples",
        paths.len()
    );
    for f in &failures {
        eprintln!("  {f}");
    }
    assert!(failures.is_empty(), "{} samples differ", failures.len());
}

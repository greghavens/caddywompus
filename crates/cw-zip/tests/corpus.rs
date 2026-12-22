//! Black-box tests over sample design archives saved by Fusion (see `common/mod.rs`).

mod common;

use std::fs;
use std::io::{Cursor, Read};

use common::{CORPUS_2707_VAR, samples, short};
use cw_zip::format::{
    DEFAULT_DIRECTORY_MODE, DEFAULT_FILE_MODE, DOS_DIRECTORY_ATTRIBUTE, VERSION_MADE_BY,
    VERSION_NEEDED_DIRECTORY, VERSION_NEEDED_FILE,
};

/// The Unix file-type bits of a mode (`S_IFMT`).
const UNIX_TYPE_MASK: u32 = 0o170_000;

/// Checks an entry's complete 32-bit external attributes against the value the writer emits
/// (`expected_mode` in the upper half, `dos` in the lower). On the designated 2707 corpus every
/// member carries exactly that value. Older saves use other permission bits (for example
/// 040755 on folders), so a generic run compares the complete lower half and the file-type
/// bits of the mode, and reports permission differences instead of failing.
fn check_external_attributes(
    actual: u32,
    expected_mode: u32,
    dos: u32,
    at: &str,
    differing_permissions: &mut usize,
) {
    let expected = (expected_mode << 16) | dos;
    if std::env::var_os(CORPUS_2707_VAR).is_some() {
        assert_eq!(actual, expected, "{at}: external attributes {actual:#010x}");
        return;
    }
    assert_eq!(actual & 0xffff, dos, "{at}: DOS attributes {actual:#010x}");
    assert_eq!(
        (actual >> 16) & UNIX_TYPE_MASK,
        expected_mode & UNIX_TYPE_MASK,
        "{at}: Unix file type {actual:#010x}"
    );
    if actual != expected {
        *differing_permissions += 1;
    }
}
use cw_zip::{
    ArchiveBuilder, Clock, Deflater, FileData, Inflater, Method, Package, SeekArchive,
    WriterOptions, ZipArchive, ZipWriter, ZstdDeflater, member_order, method_for,
};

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
        clock: Clock::Fixed(first.modified()),
        directory_mode: mode_of(true),
        file_mode: mode_of(false),
    };
    for e in entries {
        let mode = if e.is_dir() {
            options.directory_mode
        } else {
            options.file_mode
        };
        if Clock::Fixed(e.modified()) != options.clock
            || e.flags() != 0
            || e.unix_mode() != Some(mode)
        {
            return Err(format!("{:?} differs from the first entry", e.name()));
        }
    }
    Ok(options)
}

/// The archive's method: zstd when any member is zstd-compressed, Deflate otherwise.
fn archive_method(archive: &ZipArchive<'_>) -> Method {
    if archive
        .entries()
        .iter()
        .any(|e| e.method() == Some(Method::Zstd))
    {
        Method::Zstd
    } else {
        Method::Deflated
    }
}

/// Rewrite `archive` entry by entry through [`ZipWriter::add_file`] at the archive's method,
/// so the size rule (Stored under 5 bytes, the archive's method above) and the default zstd
/// and deflate parameters are all part of the byte-for-byte check.
fn rewrite(archive: &ZipArchive<'_>, options: WriterOptions) -> Vec<u8> {
    let mut writer = ZipWriter::new(Vec::with_capacity(archive.data().len()), options);
    writer.set_method(archive_method(archive));
    let mut inflater = Inflater::new();
    let mut data = Vec::new();
    for e in archive.entries() {
        let name = e.name().expect("ASCII name");
        if e.is_dir() {
            writer.add_directory(name).unwrap();
        } else {
            data.clear();
            archive.read_into(e, &mut inflater, &mut data).unwrap();
            writer.add_file(name, &data).unwrap();
        }
    }
    writer.finish().unwrap()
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
        "first difference at byte {offset} (in or after entry {entry:?}): original {:?}, rewritten {:?}; lengths {} vs {}",
        original.get(offset),
        ours.get(offset),
        original.len(),
        ours.len()
    ))
}

#[test]
fn every_sample_rewrites_byte_identically() {
    let Some((root, paths)) = samples() else {
        return;
    };
    let mut identical = 0;
    let mut failures = Vec::new();
    for path in &paths {
        let bytes = fs::read(path).unwrap();
        let archive = ZipArchive::new(&bytes).unwrap();
        let options = match archive_options(&archive) {
            Ok(o) => o,
            Err(why) => {
                failures.push(format!("{}: {why}", short(&root, path)));
                continue;
            }
        };
        let ours = rewrite(&archive, options);
        match first_difference(&archive, &ours) {
            None => identical += 1,
            Some(diff) => failures.push(format!("{}: {diff}", short(&root, path))),
        }
    }
    eprintln!(
        "byte-identical round trips: {identical} / {} samples",
        paths.len()
    );
    for f in &failures {
        eprintln!("  {f}");
    }
    assert!(failures.is_empty(), "{} samples differ", failures.len());
}

#[test]
fn every_sample_opens_as_a_package_with_nothing_lost() {
    let Some((root, paths)) = samples() else {
        return;
    };
    for path in &paths {
        let at = short(&root, path);
        let bytes = fs::read(path).unwrap();
        let archive = ZipArchive::new(&bytes).unwrap();
        let package = Package::open(&archive).unwrap();
        let mut ours: Vec<(String, Option<Vec<u8>>)> = package
            .members()
            .iter()
            .map(|m| {
                let data = m.file.map(|f| match f.data() {
                    FileData::Bytes(b) => b.to_vec(),
                    FileData::Zeros(_) => panic!("{at}: a member Fusion cannot read"),
                });
                (
                    String::from_utf16(&m.path).unwrap().replace('\\', "/"),
                    data,
                )
            })
            .collect();
        let mut theirs: Vec<(String, Option<Vec<u8>>)> = archive
            .entries()
            .iter()
            .map(|e| {
                let data = (!e.is_dir()).then(|| archive.read(e).unwrap().into_owned());
                (e.name().unwrap().to_owned(), data)
            })
            .collect();
        ours.sort();
        theirs.sort();
        assert_eq!(ours, theirs, "{at}");
    }
}

#[test]
fn builder_restores_fusion_member_order() {
    let Some((root, paths)) = samples() else {
        return;
    };
    let mut identical = 0;
    for path in &paths {
        let bytes = fs::read(path).unwrap();
        let archive = ZipArchive::new(&bytes).unwrap();
        let names: Vec<&str> = archive
            .entries()
            .iter()
            .map(|e| e.name().unwrap())
            .collect();
        // Every archive is already in breadth-first creation order.
        assert_eq!(
            member_order(&names),
            (0..names.len()).collect::<Vec<_>>(),
            "{}: member order",
            short(&root, path)
        );

        // Create the folders in archive order, then the files folder by folder with the
        // folders taken last to first (the archive's order inside each folder): the builder
        // must write the original layout back.
        let contents: Vec<Vec<u8>> = archive
            .entries()
            .iter()
            .map(|e| archive.read(e).unwrap().into_owned())
            .collect();
        let mut builder = ArchiveBuilder::new();
        builder.set_method(archive_method(&archive));
        for e in archive.entries().iter().filter(|e| e.is_dir()) {
            builder.add_folder(e.name().unwrap()).unwrap();
        }
        fn folder_of(name: &str) -> &str {
            name.rfind('/').map_or("", |i| &name[..=i])
        }
        let folder_rank = |name: &str| {
            let folder = folder_of(name);
            names.iter().position(|n| *n == folder)
        };
        let mut files: Vec<usize> = (0..names.len())
            .filter(|&i| !archive.entries()[i].is_dir())
            .collect();
        files.sort_by_key(|&i| (std::cmp::Reverse(folder_rank(names[i])), i));
        for i in files {
            builder.add_file(names[i], &contents[i]).unwrap();
        }
        assert_eq!(builder.len(), archive.len(), "{}", short(&root, path));
        let ours = builder.to_vec(archive_options(&archive).unwrap()).unwrap();
        assert_eq!(
            first_difference(&archive, &ours),
            None,
            "{}",
            short(&root, path)
        );
        identical += 1;
    }
    eprintln!(
        "byte-identical through the builder: {identical} / {} samples",
        paths.len()
    );
}

#[test]
fn every_deflated_member_matches_zlib_level_6() {
    let Some((root, paths)) = samples() else {
        return;
    };
    let (mut deflated, mut matching) = (0, 0);
    let mut deflater = Deflater::new();
    let mut inflater = Inflater::new();
    let (mut plain, mut packed) = (Vec::new(), Vec::new());
    for path in &paths {
        let bytes = fs::read(path).unwrap();
        let archive = ZipArchive::new(&bytes).unwrap();
        for e in archive.entries() {
            if e.method() != Some(Method::Deflated) {
                continue;
            }
            deflated += 1;
            plain.clear();
            packed.clear();
            archive.read_into(e, &mut inflater, &mut plain).unwrap();
            deflater.compress_into(&plain, &mut packed).unwrap();
            if packed == archive.raw_data(e).unwrap() {
                matching += 1;
            } else {
                eprintln!(
                    "{}: {:?} recompresses differently",
                    short(&root, path),
                    e.name()
                );
            }
        }
    }
    eprintln!("deflated members identical after recompression: {matching} / {deflated}");
    // The 2707 corpus holds no Deflated members at all (everything past a few bytes is zstd
    // or Stored), so the count can be zero here; the per-member check above still applies to
    // any corpus that does hold them.
    assert_eq!(matching, deflated);
}

#[test]
fn every_zstd_member_recompresses_byte_identically() {
    let Some((root, paths)) = samples() else {
        return;
    };
    let (mut zstd_members, mut matching) = (0, 0);
    let mut deflater = ZstdDeflater::default();
    let mut inflater = Inflater::new();
    let (mut plain, mut packed) = (Vec::new(), Vec::new());
    for path in &paths {
        let bytes = fs::read(path).unwrap();
        let archive = ZipArchive::new(&bytes).unwrap();
        for e in archive.entries() {
            if e.method() != Some(Method::Zstd) {
                continue;
            }
            zstd_members += 1;
            plain.clear();
            packed.clear();
            archive.read_into(e, &mut inflater, &mut plain).unwrap();
            deflater.compress_into(&plain, &mut packed).unwrap();
            if packed == archive.raw_data(e).unwrap() {
                matching += 1;
            } else {
                eprintln!(
                    "{}: {:?} recompresses differently",
                    short(&root, path),
                    e.name()
                );
            }
        }
    }
    eprintln!("zstd members identical after recompression: {matching} / {zstd_members}");
    // A corpus may be legacy-only: the sample-directory contract permits archives that
    // predate method 93, so the count can be zero here; the per-member check above still
    // applies to any corpus that does hold zstd members.
    assert_eq!(matching, zstd_members);
}

#[test]
fn every_sample_has_fusion_header_fields() {
    let Some((root, paths)) = samples() else {
        return;
    };
    let mut entries = 0;
    let mut differing_permissions = 0;
    for path in &paths {
        let bytes = fs::read(path).unwrap();
        let archive = ZipArchive::new(&bytes).unwrap();
        let method = archive_method(&archive);
        let at = short(&root, path);
        assert!(archive.comment().is_empty(), "{at}");
        let mut seen_file = false;
        for e in archive.entries() {
            entries += 1;
            let name = e.name().unwrap();
            assert_eq!(e.version_made_by(), VERSION_MADE_BY, "{at} {name}");
            assert!(
                e.extra().is_empty() && e.comment().is_empty(),
                "{at} {name}"
            );
            assert!(!e.has_data_descriptor() && !e.is_encrypted(), "{at} {name}");
            assert_eq!(e.internal_attributes(), 0, "{at} {name}");
            assert!(
                !name.starts_with('/') && !name.contains('\\'),
                "{at} {name}"
            );
            if e.is_dir() {
                assert!(!seen_file, "{at}: folder {name} after a file");
                assert_eq!(e.version_needed(), VERSION_NEEDED_DIRECTORY, "{at} {name}");
                assert_eq!(e.method(), Some(Method::Stored), "{at} {name}");
                assert_eq!((e.size(), e.crc32()), (0, 0), "{at} {name}");
                check_external_attributes(
                    e.external_attributes(),
                    DEFAULT_DIRECTORY_MODE,
                    DOS_DIRECTORY_ATTRIBUTE,
                    &format!("{at} {name}"),
                    &mut differing_permissions,
                );
            } else {
                seen_file = true;
                assert_eq!(e.version_needed(), VERSION_NEEDED_FILE, "{at} {name}");
                // Stored under 5 bytes, the archive's method above, whatever the member.
                assert_eq!(
                    e.method(),
                    Some(method_for(e.size(), method)),
                    "{at} {name}"
                );
                check_external_attributes(
                    e.external_attributes(),
                    DEFAULT_FILE_MODE,
                    0,
                    &format!("{at} {name}"),
                    &mut differing_permissions,
                );
            }
            // Every folder that holds a member has its own entry.
            let body = name.strip_suffix('/').unwrap_or(name);
            for (i, _) in body.match_indices('/') {
                assert!(
                    archive.by_name(&name[..=i]).is_some(),
                    "{at}: no entry for parent of {name}"
                );
            }
        }
    }
    eprintln!(
        "checked {entries} entries in {} samples ({differing_permissions} with permission bits other than the writer default)",
        paths.len()
    );
}

#[test]
fn seekable_and_in_memory_readers_agree() {
    let Some((root, paths)) = samples() else {
        return;
    };
    let mut inflater = Inflater::new();
    for path in &paths {
        let bytes = fs::read(path).unwrap();
        let archive = ZipArchive::new(&bytes).unwrap();
        let mut seek = SeekArchive::new(fs::File::open(path).unwrap()).unwrap();
        assert_eq!(seek.len(), archive.len(), "{}", short(&root, path));
        let (mut a, mut b, mut c) = (Vec::new(), Vec::new(), Vec::new());
        for (i, e) in archive.entries().iter().enumerate() {
            assert_eq!(seek.entry(i), *e);
            a.clear();
            b.clear();
            c.clear();
            archive.read_into(e, &mut inflater, &mut a).unwrap();
            seek.read_into(i, &mut b).unwrap();
            archive.reader(e).unwrap().read_to_end(&mut c).unwrap();
            assert!(a == b && a == c, "{} {:?}", short(&root, path), e.name());
        }
        // The same through an in-memory cursor.
        let cursor = SeekArchive::new(Cursor::new(&bytes)).unwrap();
        assert_eq!(cursor.len(), archive.len());
    }
}

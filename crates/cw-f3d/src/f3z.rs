//! `.f3z` archives: a design together with the documents it references, in one ZIP.
//!
//! An `.f3z` holds the root design and its referenced documents as `.f3d` members, plus two JSON
//! members: [`MANIFEST_MEMBER`], an object whose `root` member names the root design's member,
//! and [`DESCRIPTION_MEMBER`], a description of the documents and their references.
//!
//! Opening one locally ([`extract_for_open`]) extracts it into a new folder beside the archive,
//! copies the extracted files into that folder's [`XREF_FOLDER`] (where references to other
//! documents are looked up), and yields the root design's path. [`write_f3z`] writes one.

use std::fs;
use std::io;
use std::path::{Path, PathBuf};

use cw_zip::{WriterOptions, ZipArchive, ZipError, ZipWriter};
use serde_json::Value;

use crate::document::dos_time_now;
use crate::error::{F3dError, Result};

/// The member naming the root design.
pub const MANIFEST_MEMBER: &str = "Manifest.json";
/// The member describing the documents and their references.
pub const DESCRIPTION_MEMBER: &str = "DesignDescription.json";
/// The folder, inside the extraction folder, holding copies of the extracted files for
/// resolving references between them.
pub const XREF_FOLDER: &str = "_XRef_";

/// The path a member is extracted to, relative to the extraction folder, by Fusion's safe-path
/// rule: separators become one kind, every `..` followed by a separator is removed wherever it
/// appears (plain substring removal: `a..\b` becomes `ab`), a drive prefix is removed, then
/// leading separators. A trailing `..` with no separator after it stays.
#[must_use]
pub fn safe_member_path(name: &str) -> String {
    let mut p = name.replace('/', "\\").replace("..\\", "");
    let b = p.as_bytes();
    if b.len() >= 2 && b[1] == b':' && b[0].is_ascii_alphabetic() {
        p.drain(..2);
    }
    p.trim_start_matches(['\\', '/']).replace('\\', "/")
}

/// The folder an archive is extracted into when opened: `<archive base name>_<n>` beside it,
/// with `n` counting up from 1 while a directory of that name exists.
#[must_use]
pub fn extraction_folder(archive: &Path) -> PathBuf {
    let parent = archive.parent().unwrap_or_else(|| Path::new(""));
    let base = archive
        .file_stem()
        .map_or_else(String::new, |s| s.to_string_lossy().into_owned());
    let mut n = 1u64;
    loop {
        let candidate = parent.join(format!("{base}_{n}"));
        if !candidate.is_dir() {
            return candidate;
        }
        n += 1;
    }
}

/// Extract the archive `bytes` into `folder`, member by member in central-directory order.
///
/// Each member is decompressed in full and checked against its size and CRC-32 before it is
/// written. A member whose data cannot be opened (an unsupported method or encryption) is
/// skipped; any other failure (a size or CRC mismatch, corrupt data, a folder entry with data,
/// or a file that cannot be written) ends the extraction with an error. Paths follow
/// [`safe_member_path`]; missing parent folders are created; an existing file is replaced (a
/// read-only one makes the extraction fail).
///
/// # Errors
///
/// As described: [`F3dError::Zip`] and [`F3dError::Io`].
pub fn extract(bytes: &[u8], folder: &Path) -> Result<()> {
    let archive = ZipArchive::new(bytes)?;
    fs::create_dir_all(folder)?;
    for entry in archive.entries() {
        let target = folder.join(safe_member_path(&entry.decoded_name()));
        if entry.is_dir() {
            if entry.size() != 0 {
                return Err(F3dError::Zip(ZipError::Corrupt(
                    "a folder entry holds data",
                )));
            }
            fs::create_dir_all(&target)?;
            continue;
        }
        let data = match archive.read(entry) {
            Ok(d) => d,
            Err(ZipError::Unsupported(_)) => continue,
            Err(e) => return Err(e.into()),
        };
        if let Some(parent) = target.parent() {
            fs::create_dir_all(parent)?;
        }
        if target.is_file() {
            if fs::metadata(&target)?.permissions().readonly() {
                return Err(F3dError::Io(io::Error::new(
                    io::ErrorKind::PermissionDenied,
                    format!("{} is read-only", target.display()),
                )));
            }
            fs::remove_file(&target)?;
        }
        fs::write(&target, &data)?;
    }
    Ok(())
}

/// The root design's path inside an extraction `folder`, from its [`MANIFEST_MEMBER`]: the
/// `root` member's string joined to the folder.
///
/// # Errors
///
/// [`F3dError::MissingMember`] when the manifest is missing, has no `root` string or names an
/// empty one, and [`F3dError::Json`] when it is not JSON.
pub fn root_path(folder: &Path) -> Result<PathBuf> {
    let missing = || F3dError::MissingMember(MANIFEST_MEMBER.to_owned());
    let text = fs::read(folder.join(MANIFEST_MEMBER)).map_err(|_| missing())?;
    let json: Value = serde_json::from_slice(&text).map_err(|e| F3dError::Json(e.to_string()))?;
    match json.get("root").and_then(Value::as_str) {
        Some(root) if !root.is_empty() => Ok(folder.join(root)),
        _ => Err(missing()),
    }
}

/// Copy `from` (a file, or a folder with its whole tree) to `to`, never replacing an existing
/// file; copies that fail are left out.
fn copy_tree(from: &Path, to: &Path) {
    if from.is_dir() {
        if fs::create_dir_all(to).is_err() {
            return;
        }
        if let Ok(entries) = fs::read_dir(from) {
            for e in entries.flatten() {
                copy_tree(&e.path(), &to.join(e.file_name()));
            }
        }
    } else if !to.exists() {
        let _ = fs::copy(from, to);
    }
}

/// Fill the [`XREF_FOLDER`] of an extraction `folder` with copies of what the folder held
/// before: every entry, folders with their whole tree, existing files kept.
///
/// # Errors
///
/// [`F3dError::Io`] when the folder cannot be listed or the reference folder created.
pub fn fill_xref_folder(folder: &Path) -> Result<()> {
    let listing: Vec<_> = fs::read_dir(folder)?.flatten().collect();
    let xref = folder.join(XREF_FOLDER);
    fs::create_dir_all(&xref)?;
    for e in listing {
        copy_tree(&e.path(), &xref.join(e.file_name()));
    }
    Ok(())
}

/// Open an `.f3z` the way a local Open does: extract it into a new [`extraction_folder`]
/// beside `archive`, fill the folder's [`XREF_FOLDER`] and return the root design's path. When
/// the extraction fails the folder is removed and the error returned.
///
/// # Errors
///
/// [`F3dError::Io`] when the archive cannot be read, the errors of [`extract`], and those of
/// [`root_path`] and [`fill_xref_folder`].
pub fn extract_for_open(archive: &Path) -> Result<PathBuf> {
    let bytes = fs::read(archive)?;
    let folder = extraction_folder(archive);
    if let Err(e) = extract(&bytes, &folder) {
        let _ = fs::remove_dir_all(&folder);
        return Err(e);
    }
    let root = root_path(&folder)?;
    fill_xref_folder(&folder)?;
    Ok(root)
}

/// Write an `.f3z` at `out`: the root design `root` at the archive root under its file name,
/// each of `children` under its path relative to the root's folder, then [`MANIFEST_MEMBER`]
/// naming the root and [`DESCRIPTION_MEMBER`] holding `description`. Members of at most 4 bytes
/// are stored and the others deflated, with the current UTC time. The standalone root file is
/// removed once the archive is written, as Fusion's writer does.
///
/// # Errors
///
/// [`F3dError::Invalid`] when the root has no file name or a child is not inside the root's
/// folder, [`F3dError::Io`] and [`F3dError::Zip`].
pub fn write_f3z(out: &Path, root: &Path, children: &[PathBuf], description: &[u8]) -> Result<()> {
    let invalid = |d: String| F3dError::invalid(".f3z", None, d);
    let root_name = root
        .file_name()
        .and_then(|n| n.to_str())
        .ok_or_else(|| invalid(format!("{} has no file name", root.display())))?
        .to_owned();
    let base = root.parent().unwrap_or_else(|| Path::new(""));
    let mut writer = ZipWriter::new(
        Vec::new(),
        WriterOptions {
            modified: dos_time_now(),
            ..WriterOptions::default()
        },
    );
    writer.add_file(&root_name, &fs::read(root)?)?;
    for child in children {
        let rel = child
            .strip_prefix(base)
            .map_err(|_| invalid(format!("{} is not beside the root", child.display())))?;
        let name = rel
            .components()
            .map(|c| c.as_os_str().to_string_lossy())
            .collect::<Vec<_>>()
            .join("/");
        writer.add_file(&name, &fs::read(child)?)?;
    }
    let manifest = serde_json::json!({ "root": root_name }).to_string();
    writer.add_file(MANIFEST_MEMBER, manifest.as_bytes())?;
    writer.add_file(DESCRIPTION_MEMBER, description)?;
    fs::write(out, writer.finish()?)?;
    fs::remove_file(root)?;
    Ok(())
}

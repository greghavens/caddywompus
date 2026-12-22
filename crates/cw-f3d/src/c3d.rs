//! The c3d mapping: an `.f3d` archive as a `.c3d` container, and back.
//!
//! An `.f3d` archive is one logical document; a `.c3d` container holds the same document as
//! sections (private/DESIGN_C3D.md §3). Every member becomes exactly one section, stored
//! verbatim, except that a design segment's bulk stream is stored as record-aligned chunks
//! (§5). The mapping is lossless in both directions: [`from_c3d`] replays the sections into
//! a document whose save reproduces the source archive byte for byte.
//!
//! | f3d member | c3d section id |
//! |---|---|
//! | `Manifest.dat` | `doc/meta` |
//! | `Properties.dat` | `doc/props` |
//! | `ComponentReferenceData.json` | `doc/component-refs` |
//! | `<asset>/Manifest.dat` | `asset/<guid>` (guid = the sub-asset id) |
//! | `<asset>/<segment>/MetaStream.dat` | `segment/<asset>/<type>/<index>` |
//! | `<asset>/<segment>/BulkStream.dat` | `segment/<asset>/<type>/<index>/records` |
//! | any other member | `blob/<member name>` (opaque, verbatim) |
//!
//! `<asset>` is the sub-asset folder name, `<type>` the segment type and `<index>` the
//! segment index, all from the sub-asset manifests. Folders carry no content of their own;
//! the full ordered member list (folders included) lives in `doc/layout` and the ZIP writer
//! options in `doc/writer-options`, so the reverse mapping rebuilds the archive exactly.
//! Readers skip unknown section ids, so the two extra ids are forward-compatible.
//!
//! Every `blob/*` section is referenced on write: the container requires every staged blob
//! section to be referenced ([`cw_c3d::Container::save`]), and on read the blob set is simply
//! the sections, so referencing all of them keeps a re-save a no-op. The f3d-level "every blob
//! part is referenced exactly once from the records" rule ([`F3dDocument::check`]) stays in
//! cw-f3d; the container's rule is set membership only.

use std::borrow::Cow;
use std::collections::BTreeMap;
use std::path::Path;

use cw_c3d::Container;
use cw_c3d::RECORD_GROUP;
use cw_c3d::chunk::ChunkCodec;
use cw_zip::{Clock, DosDateTime, Method, WriterOptions};
use serde_json::{Value, json};

use crate::Design;
use crate::document::{BULK_STREAM, F3dDocument, META_STREAM};
use crate::error::{F3dError, Result};
use crate::manifest::{Manifest, SubAssetManifest, asset_folder};

/// Section id of the document manifest (`Manifest.dat`).
pub const DOC_META: &str = "doc/meta";
/// Section id of the document properties (`Properties.dat`).
pub const DOC_PROPS: &str = "doc/props";
/// Section id of the component reference data (`ComponentReferenceData.json`).
pub const DOC_COMPONENT_REFS: &str = "doc/component-refs";
/// Section id of the ordered member layout (folders included): a JSON array of member names.
pub const DOC_LAYOUT: &str = "doc/layout";
/// Section id of the ZIP writer options: a JSON object with the raw DOS date and time, and
/// under `methods` the ZIP method code of every member whose compression differs from
/// Fusion's rule ([`F3dDocument::method_2707`]), keyed by member name.
pub const DOC_WRITER_OPTIONS: &str = "doc/writer-options";
/// Section id prefix of the sub-asset manifests: `asset/<guid>`.
pub const ASSET_PREFIX: &str = "asset/";
/// Section id prefix of the segment streams: `segment/<asset>/<type>/<index>`.
pub const SEGMENT_PREFIX: &str = "segment/";
/// Section id suffix of the segment bulk streams: `<meta id>/records`.
pub const RECORDS_SUFFIX: &str = "/records";
/// Section id prefix of the opaque blob members: `blob/<member name>`.
pub const BLOB_PREFIX: &str = "blob/";

/// The section ids of one segment's two design streams.
struct SegmentSections {
    /// `segment/<asset>/<type>/<index>` — the `MetaStream.dat` section.
    meta: String,
    /// `segment/<asset>/<type>/<index>/records` — the `BulkStream.dat` section.
    records: String,
}

/// Where the classified members of a document live, derived from its sub-asset manifests.
#[derive(Default)]
struct Routing {
    /// Sub-asset folder -> the `asset/<guid>` section id.
    assets: BTreeMap<String, String>,
    /// (sub-asset folder, segment folder) -> the segment's stream sections.
    segments: BTreeMap<(String, String), SegmentSections>,
}

impl Routing {
    /// Add the sub-asset stored in `folder`, whose manifest is `manifest` and whose manifest
    /// member is the section `asset_section`.
    fn add_asset(&mut self, folder: String, asset_section: String, manifest: &SubAssetManifest) {
        self.assets.insert(folder.clone(), asset_section);
        for (seg, seg_folder) in manifest.segments.iter().zip(manifest.segment_folders()) {
            let kind = seg.segment_type.to_string();
            let index = seg.index;
            let base = format!("{SEGMENT_PREFIX}{folder}/{kind}/{index}");
            self.segments.insert(
                (folder.clone(), seg_folder),
                SegmentSections {
                    meta: base.clone(),
                    records: format!("{base}{RECORDS_SUFFIX}"),
                },
            );
        }
    }
}

/// The section id of a top-level document member, when its name is one of the three known
/// document files.
fn doc_section(name: &str) -> Option<&'static str> {
    match name {
        "Manifest.dat" => Some(DOC_META),
        "Properties.dat" => Some(DOC_PROPS),
        "ComponentReferenceData.json" => Some(DOC_COMPONENT_REFS),
        _ => None,
    }
}

/// A mapping error about member `name` or a section.
fn mapping_error(detail: String) -> F3dError {
    F3dError::invalid("c3d mapping", None, detail)
}

/// The section id of file member `name`, per the table above.
///
/// Fails loudly on the member shapes the mapping does not know: an unrecognised top-level
/// member, a two-component member that is not a sub-asset manifest, or a stream other than the
/// two design streams in a known segment folder. Any other member of three or more components
/// is an opaque blob.
fn section_id(name: &str, routing: &Routing) -> Result<String> {
    if let Some(id) = doc_section(name) {
        return Ok((*id).to_owned());
    }
    let comps: Vec<&str> = name.split('/').collect();
    match comps.as_slice() {
        [folder, "Manifest.dat"] => routing.assets.get(*folder).cloned().ok_or_else(|| {
            mapping_error(format!(
                "{name}: sub-asset folder {folder} has no asset section"
            ))
        }),
        [folder, segment, stream] => {
            match routing
                .segments
                .get(&((*folder).to_owned(), (*segment).to_owned()))
            {
                Some(s) if *stream == META_STREAM => Ok(s.meta.clone()),
                Some(s) if *stream == BULK_STREAM => Ok(s.records.clone()),
                Some(_) => Err(mapping_error(format!(
                    "{name}: {stream} is not a design stream of segment {folder}/{segment}"
                ))),
                None => Ok(format!("{BLOB_PREFIX}{name}")),
            }
        }
        other if other.len() >= 4 => Ok(format!("{BLOB_PREFIX}{name}")),
        _ => Err(mapping_error(format!("{name}: cannot classify member"))),
    }
}

/// Write `doc` as a fresh c3d container at `path`; `message` becomes the head commit's
/// message. An existing file is refused by the container.
///
/// # Errors
///
/// [`F3dError::Container`] when the container cannot be created or written, and
/// [`F3dError::Invalid`] when a member cannot be classified or a sub-asset manifest parsed.
pub fn to_c3d(path: &Path, doc: &F3dDocument<'_>, message: &str) -> Result<()> {
    let routing = route_members(doc)?;
    let mut container = Container::create(path)?;
    for name in doc.member_names() {
        if name.ends_with('/') {
            continue; // folders carry no content; they are recorded in doc/layout
        }
        let id = section_id(name, &routing)?;
        let bytes = doc.member_data(name)?;
        if id.starts_with(SEGMENT_PREFIX) && id.ends_with(RECORDS_SUFFIX) {
            stage_records(&mut container, &id, doc, name, bytes)?;
        } else if id.starts_with(BLOB_PREFIX) {
            container.set_section(&id, bytes)?;
            container.reference_blob(&id)?;
        } else {
            container.set_section(&id, bytes)?;
        }
    }
    let layout: Vec<&str> = doc.member_names().collect();
    let layout = serde_json::to_vec(&layout).map_err(|e| F3dError::Json(e.to_string()))?;
    container.set_section(DOC_LAYOUT, &layout)?;
    let mut options = options_to_json(doc.writer_options());
    let mut methods = serde_json::Map::new();
    for name in doc.member_names() {
        let Some(method) = doc.member_method(name) else {
            continue;
        };
        let size = doc.member_data(name)?.len() as u64;
        if method != F3dDocument::method_2707(size) {
            methods.insert(name.to_owned(), json!(method.code()));
        }
    }
    options["methods"] = Value::Object(methods);
    let options = serde_json::to_vec(&options).map_err(|e| F3dError::Json(e.to_string()))?;
    container.set_section(DOC_WRITER_OPTIONS, &options)?;
    container.save(message)?;
    Ok(())
}

/// Rebuild the f3d document stored in the c3d container at `path`.
///
/// The members are replayed in the order [`DOC_LAYOUT`] records, with the ZIP writer options
/// stored in [`DOC_WRITER_OPTIONS`]. Saving the result with the kept stamp
/// ([`crate::SaveStamp::Kept`]: the stored save time, flags and modes) and no re-encoding
/// reproduces the archive the container was written from byte for byte.
///
/// # Errors
///
/// [`F3dError::Container`] when the container cannot be opened or a section read,
/// [`F3dError::Invalid`] when a required section is missing or a value cannot be parsed, and
/// [`F3dError::Json`] when the layout or writer options are not the expected JSON.
pub fn from_c3d(path: &Path) -> Result<F3dDocument<'static>> {
    let container = Container::open(path)?;
    let head = container
        .head()
        .cloned()
        .ok_or_else(|| mapping_error("container holds no commits".to_owned()))?;
    let mut sections = BTreeMap::new();
    for id in head.sections.keys() {
        sections.insert(id.clone(), container.read_section(&head, id)?);
    }
    drop(container);

    let layout = serde_json::from_slice::<Vec<String>>(
        sections
            .get(DOC_LAYOUT)
            .ok_or_else(|| missing_section(DOC_LAYOUT))?,
    )
    .map_err(|e| F3dError::Json(format!("doc/layout: {e}")))?;
    let options_json = serde_json::from_slice::<Value>(
        sections
            .get(DOC_WRITER_OPTIONS)
            .ok_or_else(|| missing_section(DOC_WRITER_OPTIONS))?,
    )
    .map_err(|e| F3dError::Json(format!("doc/writer-options: {e}")))?;
    let options = writer_options_from_json(&options_json)?;
    let methods = member_methods_from_json(&options_json)?;
    let manifest = Manifest::parse(
        sections
            .get(DOC_META)
            .ok_or_else(|| missing_section(DOC_META))?,
    )?;
    let routing = route_sections(&sections, &manifest)?;

    let mut doc = F3dDocument::new();
    for name in &layout {
        if name.ends_with('/') {
            doc.add_folder(name);
        } else {
            let id = section_id(name, &routing)?;
            let content = sections
                .get(&id)
                .ok_or_else(|| missing_section(&id))?
                .clone();
            doc.set_member(name, content)?;
            if let Some(&method) = methods.get(name.as_str()) {
                doc.set_member_method(name, Some(method));
            }
        }
    }
    doc.set_writer_options(options);
    Ok(doc)
}

/// Build the routing tables from the document's sub-asset manifests: every two-component
/// `Manifest.dat` member is parsed and adds its asset and segment sections.
fn route_members(doc: &F3dDocument<'_>) -> Result<Routing> {
    let mut routing = Routing::default();
    for name in doc.member_names() {
        let mut parts = name.split('/');
        if let (Some(folder), Some("Manifest.dat"), None) =
            (parts.next(), parts.next(), parts.next())
        {
            let bytes = doc.member_data(name)?;
            let manifest = SubAssetManifest::parse(bytes)
                .map_err(|e| mapping_error(format!("{name}: sub-asset manifest: {e}")))?;
            routing.add_asset(
                folder.to_owned(),
                format!("{ASSET_PREFIX}{}", manifest.asset_id.to_string_lossy()),
                &manifest,
            );
        }
    }
    Ok(routing)
}

/// Build the routing tables from the container's `asset/*` sections. The active sub-asset is
/// the first name in the document manifest's asset list; its folder carries
/// [`crate::manifest::ACTIVE_SUFFIX`].
fn route_sections(sections: &BTreeMap<String, Vec<u8>>, manifest: &Manifest) -> Result<Routing> {
    let mut routing = Routing::default();
    let active = manifest.asset_names.first().map(|n| n.to_string_lossy());
    for (id, content) in sections {
        if !id.starts_with(ASSET_PREFIX) {
            continue;
        }
        let sub = SubAssetManifest::parse(content)
            .map_err(|e| mapping_error(format!("{id}: sub-asset manifest: {e}")))?;
        let name = sub.name.to_string_lossy();
        let folder = asset_folder(&name, active.as_ref().is_some_and(|a| a == &name));
        routing.add_asset(folder, id.clone(), &sub);
    }
    Ok(routing)
}

/// Stage the `BulkStream.dat` member `name` as record-aligned chunks. Falls back to one plain
/// section when the segment's design cannot be parsed: the streams are then stored verbatim
/// and the container chunks them with its own splitter (not record-aligned).
fn stage_records(
    container: &mut Container,
    id: &str,
    doc: &F3dDocument<'_>,
    name: &str,
    bulk: &[u8],
) -> Result<()> {
    let sibling = match name.rfind('/') {
        Some(cut) => format!("{}{META_STREAM}", &name[..cut]),
        None => META_STREAM.to_owned(),
    };
    let groups = doc
        .member_data(&sibling)
        .ok()
        .and_then(|meta| record_groups(meta, bulk).ok());
    match groups {
        Some(groups) if !groups.is_empty() => container.set_section_chunks(id, groups)?,
        _ => container.set_section(id, bulk)?,
    }
    Ok(())
}

/// Split a design's bulk stream into record-aligned groups of at most [`RECORD_GROUP`] bytes.
///
/// The records tile the bulk stream exactly (the first frame starts at 0, the last ends at the
/// stream end, offsets strictly increase), so a group boundary can only be placed at a record
/// offset. A single record larger than the group size stays whole: splitting it would break
/// record alignment.
fn record_groups(meta: &[u8], bulk: &[u8]) -> Result<Vec<(Vec<u8>, ChunkCodec)>> {
    let design = Design::parse(meta, Cow::Borrowed(bulk))?;
    let mut groups = Vec::new();
    let mut start = 0usize;
    let mut end = 0usize;
    for rec in design.records() {
        let rec_end = (rec.offset + rec.bytes.len() as u64)
            .min(bulk.len() as u64)
            .max(start as u64) as usize;
        if end > start && rec_end - start > RECORD_GROUP {
            groups.push((bulk[start..end].to_vec(), ChunkCodec::Default));
            start = end;
        }
        end = rec_end;
    }
    if end > start {
        groups.push((bulk[start..end].to_vec(), ChunkCodec::Default));
    }
    Ok(groups)
}

/// The writer options as a JSON object; a fixed clock's DOS date and time are the raw header
/// words, any other clock is `null` (the system clock when read back).
fn options_to_json(options: &WriterOptions) -> Value {
    let modified = match options.clock {
        Clock::Fixed(t) => json!({ "date": t.date, "time": t.time }),
        Clock::System | Clock::Custom(_) => Value::Null,
    };
    json!({
        "modified": modified,
        "directory_mode": options.directory_mode,
        "file_mode": options.file_mode,
    })
}

/// The per-member methods stored in [`DOC_WRITER_OPTIONS`] (none when the object has no
/// `methods` member, as in containers written before it was recorded).
fn member_methods_from_json(value: &Value) -> Result<BTreeMap<&str, Method>> {
    let Some(methods) = value.get("methods") else {
        return Ok(BTreeMap::new());
    };
    let bad = || mapping_error("writer-options: methods must map names to method codes".into());
    methods
        .as_object()
        .ok_or_else(bad)?
        .iter()
        .map(|(name, code)| {
            let code = code
                .as_u64()
                .and_then(|c| u16::try_from(c).ok())
                .ok_or_else(bad)?;
            let method = Method::from_code(code).ok_or_else(|| {
                mapping_error(format!("writer-options: {name}: unknown method {code}"))
            })?;
            Ok((name.as_str(), method))
        })
        .collect()
}

/// The writer options stored in [`DOC_WRITER_OPTIONS`].
fn writer_options_from_json(value: &Value) -> Result<WriterOptions> {
    let word = |path: &[&str]| -> Result<u64> {
        let mut cur = value;
        for part in path {
            cur = cur.get(*part).ok_or_else(|| {
                mapping_error(format!("writer-options: field {path:?} is missing"))
            })?;
        }
        cur.as_u64()
            .ok_or_else(|| mapping_error(format!("writer-options: field {path:?} is not a number")))
    };
    let word16 = |path: &[&str]| -> Result<u16> {
        u16::try_from(word(path)?).map_err(|_| {
            mapping_error(format!(
                "writer-options: field {path:?} does not fit 16 bits"
            ))
        })
    };
    let word32 = |path: &[&str]| -> Result<u32> {
        u32::try_from(word(path)?).map_err(|_| {
            mapping_error(format!(
                "writer-options: field {path:?} does not fit 32 bits"
            ))
        })
    };
    Ok(WriterOptions {
        clock: if value.get("modified").is_some_and(Value::is_null) {
            Clock::System
        } else {
            Clock::Fixed(DosDateTime::from_raw(
                word16(&["modified", "date"])?,
                word16(&["modified", "time"])?,
            ))
        },
        directory_mode: word32(&["directory_mode"])?,
        file_mode: word32(&["file_mode"])?,
    })
}

/// The error for a section the container does not hold.
fn missing_section(id: &str) -> F3dError {
    mapping_error(format!("section {id:?} is missing"))
}

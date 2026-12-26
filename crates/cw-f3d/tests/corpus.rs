//! Black-box tests over sample design documents saved by Fusion (see `common/mod.rs`).
//!
//! Every sample is opened, every part is parsed, every invariant of the format is checked, and
//! the document is saved twice (copying unchanged members, and re-encoding everything) and
//! compared with the original byte for byte.
//!
//! The invariants cover both grammars: the format constant of the document manifest (14 for
//! the older builds, 20 for 2707) selects the header constants, the compression method,
//! which previews are stored and their chunk layout. The samples bundled with the product
//! (older builds) and documents saved by 2707 both pass.

mod common;

use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

use common::{samples, short};
use cw_f3d::blob::{BlobKind, open_protein};
use cw_f3d::manifest::{
    BASE_ASSET_TYPE, CONTAINER_VERSION, DESIGN_SEGMENT, DOCUMENT_TYPE, EXTENSION, FORMAT_CONSTANT,
    FORMAT_CONSTANT_2707, SubAssetManifest,
};
use cw_f3d::meta::{
    BASE_ENTITY_TYPE, BUILD_VERSION_2707, NIL_GUID, STREAM_REVISION_2707, STREAM_REVISION_OLD,
};
use cw_f3d::prefix::{Grammar, RecordPrefix};
use cw_f3d::preview::{
    BIG_PREVIEW, BIG_PREVIEW_SIZE, IDAT_CHUNK_SIZE, ImageHeader, PREVIEW_EXIF, PREVIEW_OFFSETS,
    PREVIEW_SIZE, PREVIEWS_FOLDER, PreviewPatterns, PreviewSize, SMALL_PREVIEW, encode_rgba8,
};
use cw_f3d::schema::{TAG_BASE, base_section_type};
use cw_f3d::{Design, F3dDocument, Png, SaveOptions, SaveStamp, Segment};
use cw_zip::{Method, ZipArchive};

/// Root names and the type each root object has (the 17 pairs of the corpus; which roots a
/// design carries depends on the sub-asset).
const ROOTS: [(&str, &str); 17] = [
    ("AssetSettings", "23FD63FB-4EBE-4c85-A42B-5D9809AA3499"),
    (
        "ProteinAssetManager",
        "2C54F6D6-5C2B-4C4A-89A2-2AB486EF152D",
    ),
    ("ComponentsRoot", "BC84911E-A581-4E51-ABE4-B0F681CFED06"),
    (
        "ComponentInstancesRoot",
        "D50DCC35-42CC-4E7D-9B81-4EB8252712D0",
    ),
    ("UnitSystems", "A1675506-5D2D-47a5-8AD2-8FD5CE946DA0"),
    (
        "NamedTrackedEntitySet",
        "778FECF0-46E7-4EB8-A8D0-52C950CCEAAE",
    ),
    ("rootInstance", "CE2913AA-CFE0-4F04-9102-24424ED3BCFA"),
    ("BodiesRoot", "A2EDAFD4-B122-49CC-AF09-96BE5C57A89D"),
    ("VisualAnalyses", "0FAF9824-8ECA-45ED-B199-589022ED5F6D"),
    ("SketchesRoot", "3A7E4411-2E8A-4FA8-96A3-9902E1ACAF2F"),
    (
        "WorkingModelPlaceholderRoot",
        "C170F594-38B1-4C2A-B649-7FE0164C44E3",
    ),
    ("SheetMetalDataRoot", "4B904883-0C56-4CB6-B7E1-5F1551D3D154"),
    ("publisherAssetRoot", "D7BC02D0-BCF2-4721-9729-0D93C46F3238"),
    (
        "ComponentPostOffice",
        "8A348869-9B0E-442C-A795-8F446256F157",
    ),
    ("OGSSerializer", "AE9F7FB5-2798-4BE4-8905-F8FB42A07193"),
    (
        "DesignConfigurationTableSerializerTrigger",
        "49B2AA69-7655-4C36-A14E-9582CCF1283C",
    ),
    (
        "DesignConfigurationRuleSerializerTrigger",
        "3185B924-6C84-4804-BE77-9105B09209DA",
    ),
];

/// Type of the records that reference `.smb` parts.
const BODY_OWNER: &str = "40DCC3F41D-E94F-B3B1-3E95-9B6ABE572C";
/// Type of the records that reference `.smbh` parts.
const BODY_HISTORY_OWNER: &str = "74CA4562-59F8-4C97-8AD1-F8297C21F9AA";

/// Where `ours` first differs from `original`, located by archive entry.
fn first_difference(original: &[u8], ours: &[u8]) -> Option<String> {
    let offset = original
        .iter()
        .zip(ours)
        .position(|(a, b)| a != b)
        .or_else(|| (original.len() != ours.len()).then(|| original.len().min(ours.len())))?;
    let archive = ZipArchive::new(original).ok()?;
    let entry = archive
        .entries()
        .iter()
        .filter(|e| e.local_header_offset() <= offset as u64)
        .max_by_key(|e| e.local_header_offset())
        .and_then(|e| e.name());
    Some(format!(
        "first difference at byte {offset} (in or after entry {entry:?}): original {:?}, saved {:?}; lengths {} vs {}",
        original.get(offset),
        ours.get(offset),
        original.len(),
        ours.len()
    ))
}

/// Totals over the corpus, printed at the end.
#[derive(Default, Debug)]
struct Totals {
    documents: usize,
    sub_assets: usize,
    designs: usize,
    types: usize,
    records: usize,
    sections: usize,
    roots: usize,
    blob_references: usize,
    bodies: usize,
    proteins: usize,
    previews: usize,
    leading_body_bytes: BTreeMap<u8, usize>,
    /// Record prefixes decoded and re-encoded byte for byte, with their subjects and map
    /// entries.
    prefixes: usize,
    subjects: usize,
    map_entries: usize,
    /// Records of every segment decoded member by member and encoded back byte for byte.
    typed_records: usize,
    /// Segments whose stream ends with the bytes of a re-save into a longer buffer.
    padded_segments: usize,
}

/// Decode every record of a segment member by member, encode each back, and rebuild the
/// stream over itself: the result must be the stream as stored. Only the last record may be
/// followed by bytes the members do not take.
fn check_typed(
    design: &Design<'_>,
    manifest_revision: u32,
    totals: &mut Totals,
) -> Result<(), String> {
    let n = design.len();
    let mut records = Vec::with_capacity(n);
    for (i, r) in design.records().enumerate() {
        let typed = design
            .decode_record(&r, manifest_revision)
            .map_err(|e| format!("object {}: {e}", r.id()))?;
        if !typed.padding.is_empty() {
            if i + 1 != n {
                return Err(format!(
                    "object {}: {} bytes after its members, but it is not the last record",
                    r.id(),
                    typed.padding.len()
                ));
            }
            totals.padded_segments += 1;
        }
        let data = design
            .encode_record(&typed, manifest_revision)
            .map_err(|e| format!("object {}: encode: {e}", r.id()))?;
        let mut want = r.to_data().map_err(|e| e.to_string())?;
        if let Some(sec) = want.section.as_mut() {
            let cut = sec.data.len() - typed.padding.len();
            sec.data = std::borrow::Cow::Owned(sec.data[..cut].to_vec());
        } else {
            let cut = want.body.len() - typed.padding.len();
            want.body = std::borrow::Cow::Owned(want.body[..cut].to_vec());
        }
        if data != want {
            return Err(format!(
                "object {}: members do not encode identically",
                r.id()
            ));
        }
        records.push(data);
        totals.typed_records += 1;
    }
    let meta = design.meta();
    let rebuilt = Design::build_over(
        meta.header.clone(),
        meta.types.clone(),
        &records,
        meta.next_object_id,
        design.bulk(),
    )
    .map_err(|e| format!("rebuild: {e}"))?;
    if rebuilt.bulk() != design.bulk() {
        return Err("the stream rebuilt from its typed records differs".to_owned());
    }
    Ok(())
}

/// Check everything about one design segment; returns an error description.
fn check_design(
    design: &Design<'_>,
    sm: &SubAssetManifest,
    meta_bytes: &[u8],
    totals: &mut Totals,
) -> Result<(), String> {
    let issues = design.check();
    if !issues.is_empty() {
        return Err(format!("design issues: {issues:?}"));
    }
    let meta = design.meta();
    let h = &meta.header;
    // Every record body starts with its subjects and name/value map, which decode completely
    // and encode back to the same bytes.
    let grammar = Grammar {
        stream_revision: h.revision,
        manifest_revision: sm.format_constant,
    };
    for r in design.records() {
        let prefix = RecordPrefix::parse_in(r.body, grammar, &|id| meta.listed(id))
            .map_err(|e| format!("object {}: prefix: {e}", r.id()))?;
        let again = prefix.to_vec(grammar).map_err(|e| e.to_string())?;
        if again[..] != r.body[..prefix.len] {
            return Err(format!(
                "object {}: prefix does not re-encode identically",
                r.id()
            ));
        }
        totals.prefixes += 1;
        totals.subjects += prefix.subjects.as_ref().map_or(0, Vec::len);
        totals.map_entries += prefix.map.as_ref().map_or(0, Vec::len);
    }
    let seg = sm
        .segments
        .iter()
        .find(|s| s.name == DESIGN_SEGMENT)
        .ok_or("the sub-asset manifest has no design segment")?;
    let header_ok = if sm.format_constant == FORMAT_CONSTANT_2707 {
        // The 2707 grammar: constant 8, no second constant, module `Fusion`, segment number
        // 1, the constant format words and an empty UUID list, and the design segment of the
        // sub-asset manifest describes this stream (its type is `FusionDesignSegmentType`, or
        // `AnimationDesignSegmentType` for the animation sub-asset, whose design header
        // carries the module `Animation` instead of `Fusion`).
        let want_module = if seg.segment_type == "AnimationDesignSegmentType" {
            "Animation"
        } else {
            "Fusion"
        };
        h.segment_type == seg.segment_type
            && h.revision == STREAM_REVISION_2707
            && h.add_in == want_module
            && h.build_version == Some(BUILD_VERSION_2707)
    } else {
        // The older revision: the segment type is the segment name, no add-in and no build
        // version.
        h.segment_type == DESIGN_SEGMENT
            && h.revision == STREAM_REVISION_OLD
            && h.add_in.is_empty()
            && h.build_version.is_none()
    };
    if !header_ok
        || h.segment_name != DESIGN_SEGMENT
        || h.segment_guid != NIL_GUID
        || h.segment_id != 0
        || h.neutron_type != 1
        || !h.version_ids.is_empty()
    {
        return Err(format!("unexpected stream header {h:?}"));
    }
    // The base entity type is listed, with no parent and no module.
    let base = meta
        .type_index(BASE_ENTITY_TYPE.as_bytes())
        .ok_or("base entity type missing")?;
    if !meta.types[base].parent.is_empty() || !meta.types[base].module.is_empty() {
        return Err("base entity type has a parent or module".into());
    }
    // The table is closed under "parent of" (checked by `Design::check`).
    let hierarchy = design.hierarchy();
    // Primary index: first record is object 0 at offset 0; offsets strictly increase.
    if meta.primary.first().map(|e| (e.id, e.offset)) != Some((0, 0)) {
        return Err("first record is not object 0 at offset 0".into());
    }
    if meta.primary.windows(2).any(|w| w[0].offset >= w[1].offset) {
        return Err("record offsets do not increase with id".into());
    }
    // Roots: the first root is the smallest id; root names and types are the known ones.
    if meta.roots.first() != meta.primary.first().map(|e| &e.id) {
        return Err("first root is not the smallest object id".into());
    }
    for r in design.roots() {
        let name = String::from_utf8_lossy(r.root_name());
        let ty = design.type_of(r.id()).ok_or("root without type")?;
        match ROOTS.iter().find(|(n, _)| *n == name) {
            Some((_, id)) if ty.id == *id => {}
            Some((_, id)) => return Err(format!("root {name} has type {}, expected {id}", ty.id)),
            None => return Err(format!("unknown root name {name}")),
        }
    }
    // Records: tag rule, sections per the module rule, leading body byte.
    for r in design.records() {
        let ty = r.type_index().ok_or("tag below the base")? as usize;
        let expected_tag = TAG_BASE as usize + ty;
        if r.header.tag as usize != expected_tag {
            return Err(format!("object {}: tag {}", r.id(), r.header.tag));
        }
        if !meta.types[ty].objects.contains(&r.id()) {
            return Err(format!(
                "object {} is not listed under its tag's type",
                r.id()
            ));
        }
        let want = base_section_type(&meta.types, hierarchy, ty);
        match (want, &r.section) {
            (None, None) => {}
            (Some(core), Some(s)) => {
                if s.header.type_index() != Some(core as u32) || s.header.id != r.id() {
                    return Err(format!("object {}: wrong section header", r.id()));
                }
                if !hierarchy.is_ancestor(core, ty) {
                    return Err(format!(
                        "object {}: section type is not an ancestor",
                        r.id()
                    ));
                }
                if s.offset <= r.offset || s.offset >= r.offset + r.bytes.len() as u64 {
                    return Err(format!("object {}: section outside the record", r.id()));
                }
                totals.sections += 1;
            }
            _ => {
                return Err(format!(
                    "object {}: secondary membership rule broken",
                    r.id()
                ));
            }
        }
        let first = *r
            .body
            .first()
            .ok_or(format!("object {}: empty body", r.id()))?;
        *totals.leading_body_bytes.entry(first).or_default() += 1;
    }
    if meta.secondary.len() != design.records().filter(|r| r.section.is_some()).count() {
        return Err("secondary index size differs from the section count".into());
    }
    // Trailer above every id.
    if meta.next_object_id <= meta.primary.last().map_or(0, |e| e.id) {
        return Err("next object id is not above every id".into());
    }
    // Typed writers reproduce both streams exactly.
    if design.meta_bytes().map_err(|e| e.to_string())? != meta_bytes {
        return Err("MetaStream.dat does not re-encode identically".into());
    }
    let records = design.to_records().map_err(|e| e.to_string())?;
    let mut rebuilt = Design::build(
        meta.header.clone(),
        meta.types.clone(),
        &records,
        meta.next_object_id,
    )
    .map_err(|e| format!("rebuild: {e}"))?;
    // `build` takes no cross references or migrators; the 2707 grammar stores them, so
    // restore them the way the builder's docs direct.
    rebuilt.meta_mut().cross_references = meta.cross_references.clone();
    rebuilt.meta_mut().migrators = meta.migrators.clone();
    if rebuilt.meta() != meta {
        return Err("rebuilt MetaStream.dat differs".into());
    }
    if rebuilt.bulk() != design.bulk() {
        return Err("rebuilt BulkStream.dat differs".into());
    }
    totals.designs += 1;
    totals.types += meta.types.len();
    totals.records += design.len();
    totals.roots += meta.roots.len();
    Ok(())
}

/// Check one document; returns an error description.
fn check_document(doc: &F3dDocument<'_>, totals: &mut Totals) -> Result<(), String> {
    let s = |e: cw_f3d::F3dError| e.to_string();
    doc.parse_all().map_err(s)?;
    let issues = doc.check();
    if !issues.is_empty() {
        return Err(format!("document issues: {issues:?}"));
    }
    // Document manifest.
    let m = doc.manifest().map_err(s)?;
    if m.to_vec().map_err(s)? != doc.member_data("Manifest.dat").map_err(s)? {
        return Err("Manifest.dat does not re-encode identically".into());
    }
    if m.container_version != CONTAINER_VERSION
        || m.document_type != DOCUMENT_TYPE
        || m.extension != EXTENSION
        || ![FORMAT_CONSTANT, FORMAT_CONSTANT_2707].contains(&m.format_constant)
        || m.flag != 0
        || m.reserved != 0
    {
        return Err(format!("unexpected manifest constants {m:?}"));
    }
    // The format constant selects the grammar every other part of the document follows.
    let is_2707 = m.format_constant == FORMAT_CONSTANT_2707;
    let mut seen = std::collections::HashSet::new();
    if !m.version_history.iter().all(|v| seen.insert(v)) {
        return Err("version history has duplicates".into());
    }
    let active = doc.active_sub_asset().ok_or("no active sub-asset")?;
    if doc.sub_assets().iter().filter(|a| a.is_active()).count() != 1 {
        return Err("not exactly one active sub-asset".into());
    }
    if m.active_asset_name().map(ToString::to_string).as_deref() != Some(active.name()) {
        return Err("first asset name is not the active sub-asset".into());
    }
    let active_manifest = active.manifest().map_err(s)?;
    if m.version_history.contains(&active_manifest.version_id) {
        return Err("active sub-asset version id is in the version history".into());
    }
    // Properties and component references.
    let props = doc.properties().map_err(s)?;
    let raw = doc.member_data("Properties.dat").map_err(s)?;
    if props.to_vec().map_err(s)? != raw {
        return Err("Properties.dat does not re-encode identically".into());
    }
    if !(props.is_absent() || props.json == b"{}") {
        return Err(format!("unexpected properties {:?}", props.as_str()));
    }
    let method = doc.member_method("Properties.dat");
    // Members of at most 4 bytes are Stored; larger ones are compressed, with zstd by 2707
    // and with deflate by the older builds.
    let expected = if raw.len() <= 4 {
        Method::Stored
    } else if is_2707 {
        Method::Zstd
    } else {
        Method::Deflated
    };
    if method != Some(expected) {
        return Err(format!(
            "Properties.dat of {} bytes is {method:?}",
            raw.len()
        ));
    }
    if let Some(refs) = doc.component_reference_data().map_err(s)? {
        if refs.json != b"{}" || !refs.references().map_err(s)?.is_empty() {
            return Err("unexpected component references".into());
        }
        if doc.member_method("ComponentReferenceData.json") != Some(Method::Stored) {
            return Err("ComponentReferenceData.json is not Stored".into());
        }
    }
    // Sub-assets.
    for sub in doc.sub_assets() {
        totals.sub_assets += 1;
        let sm = sub.manifest().map_err(s)?;
        let path = format!("{}/Manifest.dat", sub.folder());
        if sm.to_vec().map_err(s)? != doc.member_data(&path).map_err(s)? {
            return Err(format!("{path} does not re-encode identically"));
        }
        if sm.format_constant != m.format_constant
            || sm.base_asset_type != BASE_ASSET_TYPE
            || sm.flag != 0
            || sm.version_id == m.version_id
        {
            return Err(format!("unexpected sub-asset manifest {sm:?}"));
        }
        // The design segment is the single index-0 segment named Design; every other segment's
        // type equals its name (`FusionACTSegmentType`, `FusionBrowserSegmentType`, or their
        // animation counterparts). The ACT and browser segment indexes vary between samples.
        let design_segs: Vec<&Segment> = sm
            .segments
            .iter()
            .filter(|s| s.name == DESIGN_SEGMENT)
            .collect();
        if design_segs.len() != 1
            || design_segs[0].index != 0
            || sm
                .segments
                .iter()
                .any(|s| s.name != DESIGN_SEGMENT && s.segment_type != s.name)
        {
            return Err(format!("unexpected segments {:?}", sm.segments));
        }
        if sm
            .dependencies
            .iter()
            .any(|d| d.kind != 0 || d.flag != 1 || d.asset_id != m.active_asset_id)
        {
            return Err(format!("unexpected dependency in {path}"));
        }
        // The stored segment folders are exactly the manifest's segments' folders, in
        // whatever order the archive stores them.
        let folders = sub.segment_folders();
        if folders.len() != sm.segments.len()
            || sm
                .segment_folders()
                .iter()
                .any(|f| !folders.contains(&f.as_str()))
        {
            return Err(format!(
                "segment folders {folders:?} do not match {:?}",
                sm.segments
            ));
        }
        for folder in &folders {
            let segment = sub.design_in(folder).map_err(s)?;
            check_typed(segment, sm.format_constant, totals)
                .map_err(|e| format!("{}/{folder}: {e}", sub.folder()))?;
        }
        let design = sub.design().map_err(s)?;
        let meta_bytes = doc
            .member_data(&format!("{}/Design1/MetaStream.dat", sub.folder()))
            .map_err(s)?;
        check_design(design, sm, meta_bytes, totals)
            .map_err(|e| format!("{}: {e}", sub.folder()))?;
        // Blob parts and their references.
        let refs = design.blob_references();
        totals.blob_references += refs.len();
        let blobs = sub.blobs();
        let mut proteins = 0;
        for b in &blobs {
            let data = sub.blob_data(b).map_err(s)?;
            match b.kind {
                BlobKind::Physmat => {
                    // The physical-material member is referenced by no record of any sample.
                    if !data.starts_with(b"BMAP") {
                        return Err(format!("{} has no BMAP magic", b.path));
                    }
                    if refs.iter().any(|r| r.name == b.file_name) {
                        return Err(format!("{} is referenced", b.path));
                    }
                }
                BlobKind::Body | BlobKind::BodyHistory | BlobKind::Protein => {
                    let r = refs
                        .iter()
                        .find(|r| r.name == b.file_name)
                        .ok_or(format!("{} is not referenced", b.path))?;
                    let owner = design
                        .record_by_id(r.record_id.ok_or("reference outside records")?)
                        .ok_or("no owner record")?;
                    let owner_type = &design.types()[owner.type_index().unwrap() as usize].id;
                    match b.kind {
                        BlobKind::Body | BlobKind::BodyHistory => {
                            let want = if b.kind == BlobKind::Body {
                                BODY_OWNER
                            } else {
                                BODY_HISTORY_OWNER
                            };
                            if *owner_type != want {
                                return Err(format!("{} referenced by type {owner_type}", b.path));
                            }
                            let name =
                                cw_f3d::BlobName::parse(b.file_name).ok_or("bad body name")?;
                            if name.prefix != "BREP" || name.guid != name.guid.to_ascii_lowercase()
                            {
                                return Err(format!("unexpected body part name {}", b.file_name));
                            }
                            let sab = sub.body(b).map_err(s)?;
                            if sab.header().has_history() != (b.kind == BlobKind::BodyHistory) {
                                return Err(format!("{}: history flag does not match", b.path));
                            }
                            if sab.to_vec().map_err(|e| e.to_string())? != data {
                                return Err(format!(
                                    "{}: body does not re-encode identically",
                                    b.path
                                ));
                            }
                            totals.bodies += 1;
                        }
                        BlobKind::Protein => {
                            if owner.root_name() != b"ProteinAssetManager" {
                                return Err(format!(
                                    "{} not referenced by the material root",
                                    b.path
                                ));
                            }
                            let package = open_protein(data).map_err(s)?;
                            for e in package.entries() {
                                package.read(e).map_err(|e| e.to_string())?;
                            }
                            proteins += 1;
                            totals.proteins += 1;
                        }
                        _ => unreachable!("kind handled by the outer match"),
                    }
                }
                BlobKind::DesignConfiguration => {
                    // A design configuration part, referenced by the serializer-trigger
                    // record whose name matches the part's prefix; every part of the corpus
                    // is the empty JSON object.
                    let r = refs
                        .iter()
                        .find(|r| r.name == b.file_name)
                        .ok_or(format!("{} is not referenced", b.path))?;
                    let owner = design
                        .record_by_id(r.record_id.ok_or("reference outside records")?)
                        .ok_or("no owner record")?;
                    let name =
                        cw_f3d::BlobName::parse(b.file_name).ok_or("bad configuration name")?;
                    let want_root: &[u8] = match name.extension {
                        "dsgcfg" => b"DesignConfigurationTableSerializerTrigger",
                        "dsgcfgrule" => b"DesignConfigurationRuleSerializerTrigger",
                        _ => {
                            return Err(format!(
                                "unexpected configuration extension {}",
                                name.extension
                            ));
                        }
                    };
                    if owner.root_name() != want_root {
                        return Err(format!(
                            "{} referenced by root {}",
                            b.path,
                            String::from_utf8_lossy(owner.root_name())
                        ));
                    }
                    if data != b"{}" {
                        return Err(format!("{} is not the empty object", b.path));
                    }
                }
                BlobKind::ParaMesh => {
                    sub.para_mesh(b).map_err(s)?;
                }
                BlobKind::Image | BlobKind::Other => {
                    return Err(format!("unexpected blob part {}", b.path));
                }
            }
        }
        if proteins != 1 {
            return Err(format!("{}: {proteins} material packages", sub.folder()));
        }
        // Previews: a sub-asset either stores none or the full set. In 2707 that is the pair,
        // the small (256 x 256) and the big (1024 x 1024) preview, both in the 2707 layout
        // (see `check_preview`); older builds store the small preview alone, without the
        // eXIf/oFFs pair. The active sub-asset always carries the set; the 2707 corpus has
        // one sub-asset without any (the Animation of `GenericModel_saved.f3d`).
        let prefix = format!("{}/{PREVIEWS_FOLDER}/", sub.folder());
        let mut previews = Vec::new();
        for name in doc.member_names() {
            let Some(file) = name.strip_prefix(&prefix) else {
                continue;
            };
            if !file.is_empty() && !file.contains('/') {
                previews.push((file, doc.member_data(name).map_err(s)?));
            }
        }
        if previews.is_empty() {
            if sub.is_active() {
                return Err(format!(
                    "{}: the active sub-asset has no previews",
                    sub.folder()
                ));
            }
            continue;
        }
        let wanted: &[&str] = if is_2707 {
            &[SMALL_PREVIEW, BIG_PREVIEW]
        } else {
            &[SMALL_PREVIEW]
        };
        for want in wanted {
            if !previews.iter().any(|(f, _)| f == want) {
                return Err(format!("{}: no {want} preview", sub.folder()));
            }
        }
        for (file, png) in &previews {
            let size = match *file {
                SMALL_PREVIEW => PREVIEW_SIZE,
                BIG_PREVIEW if is_2707 => BIG_PREVIEW_SIZE,
                other => return Err(format!("unexpected preview member {other}")),
            };
            check_preview(png, size, is_2707).map_err(|e| format!("{}: {e}", sub.folder()))?;
            totals.previews += 1;
        }
    }
    // Preview selection: both rules pick the active sub-asset's previews. Every 2707
    // sample's active sub-asset carries both previews, and where a document has further
    // sub-assets their previews come later in archive order, so the small rule picks the
    // active small.png and the big rule the active big.png; older samples have no big.png.
    let want = active.preview_member();
    let want_big =
        is_2707.then(|| format!("{}/{}/{}", active.folder(), PREVIEWS_FOLDER, BIG_PREVIEW));
    for set in [PreviewPatterns::Shell, PreviewPatterns::InApp] {
        if doc.preview_member(set, PreviewSize::Small) != want {
            return Err(format!(
                "{set:?} rule picks {:?}",
                doc.preview_member(set, PreviewSize::Small)
            ));
        }
        if doc.preview_member(set, PreviewSize::Big) != want_big.as_deref() {
            return Err(format!(
                "{set:?} big rule picks {:?}",
                doc.preview_member(set, PreviewSize::Big)
            ));
        }
    }
    // The archive is already in the order a save of an edited document produces.
    let names: Vec<&str> = doc.member_names().collect();
    if cw_f3d::document::save_order(&names, true) != (0..names.len()).collect::<Vec<_>>() {
        return Err("members are not in breadth-first save order".into());
    }
    totals.documents += 1;
    Ok(())
}

/// The layout every preview of the corpus follows: `IHDR` of an 8-bit RGBA non-interlaced
/// `size` x `size` image, then (2707 only, `with_pair`) the constant `eXIf` and `oFFs`
/// chunks, `IDAT` chunks of [`IDAT_CHUNK_SIZE`] bytes (the last one shorter), `IEND`. Unlike
/// [`Png::preview_layout_issues`], which accepts previews without the pair, the corpus
/// requires it of every 2707 preview: every one of them carries it.
fn check_preview(png: &[u8], size: u32, with_pair: bool) -> Result<(), String> {
    let parsed = Png::parse(png).map_err(|e| e.to_string())?;
    let header = parsed.header();
    if header != ImageHeader::rgba8(size, size) {
        return Err(format!(
            "header {header:?} is not {size} x {size} 8-bit RGBA, non-interlaced"
        ));
    }
    let chunks = parsed.chunks();
    let kinds: Vec<[u8; 4]> = chunks.iter().map(|c| c.kind).collect();
    // Between the IHDR and the IEND: the pair (2707 only), then IDAT chunks and nothing else.
    let body = &kinds[1..kinds.len() - 1];
    let idats = if with_pair {
        if body.len() < 2 || body[0] != *b"eXIf" || body[1] != *b"oFFs" {
            return Err(format!(
                "chunk sequence {kinds:?} does not follow IHDR, eXIf, oFFs, IDAT x n, IEND"
            ));
        }
        if chunks[1].data != PREVIEW_EXIF {
            return Err("eXIf payload is not the constant one".into());
        }
        if chunks[2].data != PREVIEW_OFFSETS {
            return Err("oFFs payload is not the constant one".into());
        }
        &body[2..]
    } else {
        body
    };
    if idats.iter().any(|k| *k != *b"IDAT") {
        return Err(format!(
            "chunk sequence {kinds:?} carries a chunk other than the expected ones and IDAT"
        ));
    }
    let sizes = parsed.idat_sizes();
    let (last, rest) = sizes.split_last().ok_or("no IDAT chunk")?;
    if rest.iter().any(|&s| s != IDAT_CHUNK_SIZE) || *last == 0 || *last > IDAT_CHUNK_SIZE {
        return Err(format!(
            "IDAT split {sizes:?} is not by {IDAT_CHUNK_SIZE} bytes"
        ));
    }
    if parsed.to_preview_layout() != png {
        return Err("preview does not re-chunk identically".into());
    }
    let pixels = parsed.decode_rgba8().map_err(|e| e.to_string())?;
    if pixels.len() != size as usize * size as usize * 4 {
        return Err(format!("{} x {size} pixel count", size));
    }
    // The encoder reproduces the whole preview file 2707 stores from the pixels: the same
    // chunks, row filters (smallest sum of absolute signed bytes, ties to the earlier filter),
    // compression and IDAT split. Older builds encoded their previews differently, so only the
    // 2707 layout is compared.
    if with_pair && encode_rgba8(size, size, &pixels).map_err(|e| e.to_string())? != png {
        return Err("preview re-encoded from its pixels differs".into());
    }
    Ok(())
}

/// Save `bytes` again with the kept stamp. A 2707 sample, and any sample saved without
/// re-encoding, comes back byte for byte. Re-encoding an older sample recompresses its
/// Deflated members with zstd, as Fusion 2707 does, so for those the same members must come
/// back in the same order with the same contents, each compressed by the 2707 rule.
fn round_trip(bytes: &[u8], reencode: bool) -> Result<(), String> {
    let doc = F3dDocument::open(bytes).map_err(|e| e.to_string())?;
    let saved = doc
        .save(&SaveOptions {
            stamp: SaveStamp::Kept,
            reencode,
        })
        .map_err(|e| e.to_string())?;
    let is_2707 =
        doc.manifest().map_err(|e| e.to_string())?.format_constant == FORMAT_CONSTANT_2707;
    if !reencode || is_2707 {
        return first_difference(bytes, &saved).map_or(Ok(()), Err);
    }
    let (a, b) = (
        ZipArchive::new(bytes).map_err(|e| e.to_string())?,
        ZipArchive::new(&saved).map_err(|e| e.to_string())?,
    );
    if a.len() != b.len() {
        return Err(format!("{} members became {}", a.len(), b.len()));
    }
    for (x, y) in a.entries().iter().zip(b.entries()) {
        let name = x.decoded_name();
        if name != y.decoded_name() {
            return Err(format!("member {name} became {}", y.decoded_name()));
        }
        if !x.is_dir() {
            if y.method() != Some(F3dDocument::method_2707(y.size())) {
                return Err(format!("{name}: method {:?}", y.method()));
            }
            if a.read(x).map_err(|e| e.to_string())? != b.read(y).map_err(|e| e.to_string())? {
                return Err(format!("{name}: contents differ"));
            }
        }
    }
    Ok(())
}

fn for_each_sample(mut f: impl FnMut(&Path, &str, &[u8]) -> Result<(), String>) -> usize {
    let (root, paths) = samples();
    let mut failures = Vec::new();
    for path in &paths {
        let bytes = fs::read(path).unwrap();
        let name = short(&root, path);
        if let Err(e) = f(path, &name, &bytes) {
            failures.push(format!("{name}: {e}"));
        }
    }
    for f in &failures {
        eprintln!("  {f}");
    }
    assert!(
        failures.is_empty(),
        "{} of {} samples failed",
        failures.len(),
        paths.len()
    );
    paths.len()
}

#[test]
fn every_sample_satisfies_every_invariant() {
    let mut totals = Totals::default();
    let n = for_each_sample(|_, _, bytes| {
        let doc = F3dDocument::open(bytes).map_err(|e| e.to_string())?;
        check_document(&doc, &mut totals)
    });
    eprintln!("checked {n} samples: {totals:#?}");
    // Every body starts with a flag byte 0 or 1.
    assert!(totals.leading_body_bytes.keys().all(|&b| b <= 1));
}

#[test]
fn every_sample_saves_byte_identically() {
    let mut identical = 0;
    let n = for_each_sample(|_, _, bytes| {
        round_trip(bytes, false)?;
        identical += 1;
        Ok(())
    });
    eprintln!("saved byte-identically (unchanged members copied): {identical} / {n}");
}

#[test]
fn every_sample_reencodes_byte_identically() {
    let mut identical = 0;
    let n = for_each_sample(|_, _, bytes| {
        round_trip(bytes, true)?;
        identical += 1;
        Ok(())
    });
    eprintln!("re-encoded and recompressed (2707 samples byte-identically): {identical} / {n}");
}

#[test]
fn edits_persist_and_leave_other_members_unchanged() {
    for_each_sample(|_, _, bytes| {
        let s = |e: cw_f3d::F3dError| e.to_string();
        let mut doc = F3dDocument::open(bytes).map_err(s)?;
        let folder = doc
            .active_sub_asset()
            .ok_or("no active")?
            .folder()
            .to_owned();
        doc.manifest_mut().map_err(s)?.original_file_name = Some("Edited.f3d".into());
        let next = doc
            .design_mut(&folder, "Design1")
            .map_err(s)?
            .allocate_object_id()
            .map_err(s)?;
        let saved = doc.save(&SaveOptions::default()).map_err(s)?;
        let again = F3dDocument::open(&saved).map_err(s)?;
        if again.manifest().map_err(s)?.original_file_name != Some("Edited.f3d".into()) {
            return Err("manifest edit lost".into());
        }
        let design = again.active_sub_asset().unwrap().design().map_err(s)?;
        if design.next_object_id() != next + 1 {
            return Err("allocator state lost".into());
        }
        if !again.check().is_empty() {
            return Err(format!("edited document issues: {:?}", again.check()));
        }
        let original = ZipArchive::new(bytes).map_err(|e| e.to_string())?;
        let changed = [
            "Manifest.dat".to_owned(),
            format!("{folder}/Design1/MetaStream.dat"),
        ];
        for e in original.entries() {
            let name = e.name().unwrap();
            let theirs = original.read(e).map_err(|e| e.to_string())?;
            let ours = again.member_data(name).map_err(s)?;
            if (*theirs == *ours) == changed.iter().any(|c| c == name) {
                return Err(format!("{name}: unexpected change state"));
            }
        }
        Ok(())
    });
}

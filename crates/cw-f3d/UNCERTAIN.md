# Unconfirmed behavior in cw-f3d

Each item below is the choice the sample documents support where Fusion's exact behavior is not
yet confirmed. Every choice is isolated behind one named constant or function, and each has a
test in `tests/uncertain.rs` marked `#[ignore = "needs differential confirmation"]` that states
what to compare against Fusion.

1. **Which modules take part in the secondary index.** An object gets an embedded base section
   (and a secondary-index entry pointing at it) exactly when its type belongs to an application
   module (`Fusion`, `MSketch`, `Animation`) and has an ancestor in a core module
   (`CommonData`, `Geometry`, `Dimension`, `EntityTracking`, `Component`, `Body`, `Scene`,
   `DataModel`).
   This holds for every object of every sample. Modules that appear in neither list (none in
   the samples, but other add-ins persist data too) are treated as neither, so their objects
   get no entry. Isolated in `schema::APPLICATION_MODULES`, `schema::CORE_MODULES` and
   `schema::base_section_type`; test `secondary_index_module_lists`.
2. **Segment folder names.** The design segment (index 0, named `Design`) is stored in
   `Design1`. In all 221 documents of the 2707 corpus every segment — whatever its index
   (3 to 26) — is stored in a folder whose suffix is the constant `1`, so the folder is taken
   to be the segment name followed by that constant; a separate per-sub-asset counter that
   always happens to be 1 cannot be ruled out. Isolated in
   `manifest::segment_folder`; test `segment_folder_naming`.
3. **Case in preview member matching.** The thumbnail patterns are matched ignoring letter
   case, as the archive library Fusion uses likely does on Windows. All sample names match
   either way. Isolated in `preview::preview_match_ignores_case`; test
   `preview_matching_ignores_case`.
4. **Which thumbnail the document reports.** `F3dDocument::preview` applies the application's
   own patterns for the small preview. The desktop shell uses different patterns (both are
   available through `F3dDocument::preview_member`), and which size it asks for is not known;
   every sub-asset with a preview holds both `small.png` (256 x 256) and `big.png`
   (1024 x 1024), the one sub-asset without previews holds neither. Isolated in
   `document::DEFAULT_PREVIEW`; test `default_preview_rule`.
5. **Properties of a new document.** Saved documents hold either the empty JSON object `{}`
   (212 samples) or no JSON at all (9, including the oldest). New documents get `{}`. Reading
   and rewriting keep whichever form is stored. Isolated in
   `properties::default_properties_json`; test `properties_form_of_new_documents`.
6. **Formatting of non-empty component references.** Every sample has the empty object `{}`.
   For references the writer emits compact JSON, one member per reference keyed by the object
   id in decimal, with `lineageURN`, `versionURN`, `versionNumber`, `filetype` in that order and
   any other members after them. Stored text is always kept as it is. Isolated in
   `properties::reference_json`; test `component_reference_formatting`.
7. **Unknown container versions.** Every sample has container version `3-2-0-0`; documents
   with any other value are accepted and the value is written back unchanged. Isolated in
   `manifest::container_version_supported`; test `unknown_container_versions_are_accepted`.
8. **Member order after edits.** The order of members inside one sub-asset differs between
   similar samples and follows no visible rule. Saving keeps the opened archive's order; once
   members are added or removed, the archive is regrouped in Fusion's order (folders, top-level
   files, sub-asset manifests, other files by sub-asset), keeping the existing order inside each
   group. Isolated in `document::save_order`; test `member_order_of_edited_documents`.
9. **Image parts.** `Images.BlobParts/` is empty in every sample. Any member there is treated
   as an image, and records are assumed to name blob parts as `<prefix>.<guid>.<extension>`
   wide strings like the other parts. Isolated in `blob::BlobKind::classify` and
   `blob::BlobName::parse`; test `image_part_naming`.
10. **Document type name and description.** New manifests get the English texts that every
    sample carries; whether Fusion writes translated texts under another language is not
    known. Stored texts are kept. Isolated in `manifest::DOCUMENT_TYPE_NAME` and
    `manifest::DOCUMENT_TYPE_DESCRIPTION`; test `document_type_names`.
11. **The file-name flag.** The last byte of the document manifest is 1 (no original file name
    follows) or 0 (a file name follows) in the samples. Other values are rejected. Isolated in
    `Manifest::parse`; test `file_name_flag_values`.
12. **Row filters of encoded previews.** Preview pixels are a render and not a byte-parity
    target, but the encoder must pick row filters. It picks, per row, the filter with the
    smallest sum of absolute signed-byte values, as common PNG encoders do for truecolour
    images. The chunk layout (8,192-byte `IDAT` chunks) is confirmed by every sample. Isolated
    in `preview::choose_filter`; test `preview_row_filter`.
13. **A nonempty UUID list in the 2707 MetaStream header.** The word after the segment number
    counts a `WStr` UUID list stored before the type table; the count is zero in every known
    stream. A nonzero count is read into `MetaHeader::uuids` and written back unchanged, with
    no consistency rule. Whether Fusion ever writes such a list and what the UUIDs mean is not
    known. Isolated in `MetaStream::parse` and `MetaHeader::uuids`; test `meta_2707_uuid_list`.
14. **The compression cut-off of the 2707 grammar.** The corpus stores its members of 2 and
    4 bytes uncompressed and zstd-compresses everything from 60 bytes up; no member is
    between 5 and 59 bytes uncompressed, so the cut-off between Stored and zstd is only
    established to lie in that range. Members above [`cw_zip::STORED_MAX_SIZE`] are written
    with zstd. Isolated in `F3dDocument::method_2707`; test `compression_cutoff_2707`.
15. **Blob references in the c3d mapping.** The container's save policy is pure set membership
    both ways: every staged `blob/*` section must appear in the commit's `blob_refs`, and every
    reference must name a staged blob (`cw_c3d::Container::save`). The f3d rule is different —
    every blob *part* is referenced exactly once from a record (`F3dDocument::check`), and
    `PersistMembers.physmat`, referenced by no known document, is exempt from it. The mapping
    reconciles the two by referencing every `blob/*` section it stages, including the preview
    and the physmat member that no record references, so the container's check passes without
    changing cw-c3d; the f3d rule stays in cw-f3d, and the container's `blob_refs` is never fed
    back into the rebuilt document. Isolated in the blob branch of `c3d::to_c3d`; test
    `c3d_references_every_blob_section`.
16. **Extra section ids in the c3d mapping.** Two section ids are not in the DESIGN_C3D.md §3
    table: `doc/layout`, a JSON array of every member name in archive order (folders included),
    and `doc/writer-options`, the ZIP writer options with the raw DOS date and time. They let
    `from_c3d` rebuild the archive exactly — member order and the uniform save time are the two
    things the content sections alone do not carry. Readers skip unknown section ids (§3), so
    both are forward-compatible. Isolated in `c3d::DOC_LAYOUT` and `c3d::DOC_WRITER_OPTIONS`;
    test `c3d_extra_section_ids`.
17. **Verbatim section content.** DESIGN_C3D.md §4 suggested re-serialising each section from
    its typed form; the mapping instead stores every member's bytes verbatim (a design segment's
    bulk stream is the one exception, split into record-aligned chunks so readers can seek by
    record). Verbatim content is what makes the round trip byte-identical: `from_c3d` replays the
    stored bytes and `save` reproduces the source archive, while structured re-serialisation
    would have to reproduce Fusion's exact bytes on every save. Isolated in the member loop of
    `c3d::to_c3d`; test `c3d_sections_are_verbatim`.

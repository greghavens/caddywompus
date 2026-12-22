# Unconfirmed behavior in cw-f3d

Each item below is the choice the sample documents support where Fusion's exact behavior is not
yet confirmed. Every choice is isolated behind one named constant or function, and each has a
test in `tests/uncertain.rs` marked `#[ignore]` with an `UNCERTAIN:` annotation that states what
to compare against Fusion. A resolution wave on 2026-12-21 re-examined every item against the
decompiled data model and archive DLLs; no dumped body settles any of them, so all pins stand
(see each item's `Checked` note). Target-content classifications from the wave — what the
decompiled targets do or do not contain — are consolidated in the review registry
(`CONSOLIDATED-UNCERTAIN-REGISTRY.md`, the cw-f3d relocation subsection); the `Checked` notes
below keep the corpus observations, project-owned choices, differential checks and dispositions.

1. **Which modules take part in the secondary index.** An object gets an embedded base section
   (and a secondary-index entry pointing at it) exactly when its type belongs to an application
   module (`Fusion`, `MSketch`, `Animation`) and has an ancestor in a core module
   (`CommonData`, `Geometry`, `Dimension`, `EntityTracking`, `Component`, `Body`, `Scene`,
   `DataModel`).
   This holds for every object of every sample. Modules that appear in neither list (none in
   the samples, but other add-ins persist data too) are treated as neither, so their objects
   get no entry. Isolated in `schema::APPLICATION_MODULES`, `schema::CORE_MODULES` and
   `schema::base_section_type`; test `secondary_index_module_lists`.
   **Checked (2026-12-21, decompiled):** the data-model dump does not enumerate the module set
   (the only module literal and its error-path use are in the registry), so both lists are
   corpus-derived. No dumped body states the secondary-index membership of a type from an
   add-in module outside the samples; the pin stands. Needs a differential save of a document
   carrying an out-of-list add-in type.
2. **Segment folder names.** The design segment (index 0, named `Design`) is stored in
   `Design1`. In all 221 documents of the 2707 corpus every segment — whatever its index
   (3 to 26) — is stored in a folder whose suffix is the constant `1`, so the folder is taken
   to be the segment name followed by that constant; a separate per-sub-asset counter that
   always happens to be 1 cannot be ruled out. Isolated in
   `manifest::segment_folder`; test `segment_folder_naming`.
   **Checked (2026-12-21, decompiled):** the segment unique-name path counts the segments already
   carrying a user name and appends a counter through a two-word format (user name plus an
   integer pair; the exact format strings are in the registry); a dotted variant also exists.
   Every 2707 sample stores every segment in a folder whose suffix is the constant `1` whatever
   its index — which a per-segment counter that is always 1 (each segment name unique) also
   explains — but no dumped body settles counter-versus-constant; the pin stands. Needs a
   document that actually saves a second segment.
3. **Case in preview member matching.** The thumbnail patterns are matched ignoring letter
   case, following the archive library's archive-level default (the analysis is in the
   registry). All sample names match either way. Isolated in
   `preview::preview_match_ignores_case`; test `preview_matching_ignores_case`.
   **Checked (2026-12-21, decompiled):** corpus fact — every sample preview name matches the
   patterns either way, so case-insensitivity is never decisive. The archive DLL examined is a
   version-resource stub (stub analysis in the registry); no dumped body states the archive
   library's case rule; the pin stands. Needs an archive whose preview member names differ only
   in case.
4. **Which thumbnail the document reports.** `F3dDocument::preview` applies the application's
   own patterns for the small preview. The desktop shell uses different patterns (both are
   available through `F3dDocument::preview_member`), and which size it asks for is not known;
   every sub-asset with a preview holds both `small.png` (256 x 256) and `big.png`
   (1024 x 1024), the one sub-asset without previews holds neither. Isolated in
   `document::DEFAULT_PREVIEW`; test `default_preview_rule`.
   **Checked (2026-12-21, decompiled):** corpus/shell fact — every sub-asset with a preview
   holds both a 256 x 256 `small.png` and a 1024 x 1024 `big.png`, so which size the shell
   asks for is unobserved (the shell's pattern-choice analysis is in the registry); the pin
   stands. Needs a live shell check.
5. **Properties of a new document.** Saved documents hold either the empty JSON object `{}`
   (212 samples) or no JSON at all (9, including the oldest). New documents get `{}`. Reading
   and rewriting keep whichever form is stored. Isolated in
   `properties::default_properties_json`; test `properties_form_of_new_documents`.
   **Checked (2026-12-21, decompiled):** creation/runtime behavior, not a persisted format —
   saved documents hold either `{}` (212 samples) or no JSON at all (9, including the oldest);
   no dumped body states what a brand-new empty design writes (classification in the registry);
   the pin stands. Needs a differential save of a new, empty design.
6. **Formatting of non-empty component references.** Every sample has the empty object `{}`.
   For references the writer emits compact JSON, one member per reference keyed by the object
   id in decimal, with `lineageURN`, `versionURN`, `versionNumber`, `filetype` in that order and
   any other members after them. Stored text is always kept as it is. Isolated in
   `properties::reference_json`; test `component_reference_formatting`.
   **Checked (2026-12-21, decompiled):** every sample's `ComponentReferenceData.json` is the
   empty object `{}`, so the non-empty layout — compact JSON, one member per reference keyed by
   the object id in decimal, the four member names in `REFERENCE_MEMBERS` order — is
   unobserved, and no dumped body shows the JSON writer's member order for references (the
   DLL-derived vocabulary is in the registry); the pin stands. Needs a design with an external
   component reference.
7. **Unknown container versions.** Every sample has container version `3-2-0-0`; documents
   with any other value are accepted and the value is written back unchanged. Isolated in
   `manifest::container_version_supported`; test `unknown_container_versions_are_accepted`.
   **Checked (2026-12-21, decompiled):** the container version `3-2-0-0` is not a literal in the
   data-model strings, and the only version gate in the meta-stream load path compares a
   software-version word — aborting with the migration-unsupported diagnostic below and the
   newer-version diagnostic above (both verbatim in the registry) — a different field from the
   manifest container-version string. No dumped body settles whether an unknown container
   version is accepted; the pin stands. Needs a document saved with a non-`3-2-0-0` container
   version.
8. **Member order after edits.** The order of members inside one sub-asset differs between
   similar samples and follows no visible rule. Saving keeps the opened archive's order; once
   members are added or removed, the archive is regrouped in Fusion's order (folders, top-level
   files, sub-asset manifests, other files by sub-asset), keeping the existing order inside each
   group. Isolated in `document::save_order`; test `member_order_of_edited_documents`.
   **Checked (2026-12-21, decompiled):** corpus fact — member order inside one sub-asset differs
   between similar samples and follows no visible rule; the regrouping on edit (folders,
   top-level files, sub-asset manifests, other files by sub-asset) is a cw-f3d choice; the pin
   stands. Needs a differential save after adding and removing a member.
9. **Image parts.** `Images.BlobParts/` is empty in every sample. Any member there is treated
   as an image, and records are assumed to name blob parts as `<prefix>.<guid>.<extension>`
   wide strings like the other parts. Isolated in `blob::BlobKind::classify` and
   `blob::BlobName::parse`; test `image_part_naming`.
   **Checked (2026-12-21, decompiled):** corpus fact — `Images.BlobParts/` is empty in every
   sample, so any member there being an image and the `<prefix>.<guid>.<extension>` wide-string
   naming are assumptions, not observations; the pin stands. Needs a design with a canvas or
   decal image saved locally.
10. **Document type name and description.** New manifests get the English texts that every
     sample carries; whether Fusion writes translated texts under another language is not
     known. Stored texts are kept. Isolated in `manifest::DOCUMENT_TYPE_NAME` and
     `manifest::DOCUMENT_TYPE_DESCRIPTION`; test `document_type_names`.
     **Checked (2026-12-21, decompiled):** the exact strings "Fusion Document" and "A Fusion
     Document" are not literals in the data model; the type id and the display texts are
     resource/localization strings (hit analysis in the registry). No dumped body settles
     whether a non-English Fusion writes translated texts; the pin stands. Needs a manifest
     written by a non-English Fusion.
11. **The file-name flag.** The last byte of the document manifest is 1 (no original file name
     follows) or 0 (a file name follows) in the samples. Other values are rejected. Isolated in
     `Manifest::parse`; test `file_name_flag_values`.
     **Checked (2026-12-21, decompiled):** the manifest's last byte is 1 (no original file name
     follows) or 0 (a file name follows) in the samples; the manifest-stream creator's parse and
     reject semantics are resource-loaded (classification in the registry), so rejecting other
     values is a cw-f3d choice; the pin stands. Needs a manifest whose flag byte is 2.
12. **Row filters of encoded previews.** Preview pixels are a render and not a byte-parity
     target, but the encoder must pick row filters. It picks, per row, the filter with the
     smallest sum of absolute signed-byte values, as common PNG encoders do for truecolour
     images. The chunk layout (8,192-byte `IDAT` chunks) is confirmed by every sample. Isolated
     in `preview::choose_filter`; test `preview_row_filter`.
     **Checked (2026-12-21, decompiled):** preview pixels are a render, not a byte-parity
     target. The chunk layout (8,192-byte `IDAT` chunks) is confirmed by every sample, but the
     per-row filter choice — smallest sum of absolute signed-byte values — is a PNG-encoder
     convention and affects size only; the pin stands.
13. **A nonempty UUID list in the 2707 MetaStream header.** The word after the segment number
     counts a `WStr` UUID list stored before the type table; the count is zero in every known
     stream. A nonzero count is read into `MetaHeader::uuids` and written back unchanged, with
     no consistency rule. Whether Fusion ever writes such a list and what the UUIDs mean is not
     known. Isolated in `MetaStream::parse` and `MetaHeader::uuids`; test `meta_2707_uuid_list`.
     **Checked (2026-12-21, decompiled):** the meta-stream save path writes a UUID count word —
     a pointer difference shifted right by 4 (the exact arithmetic is in the registry) —
     followed by that many UUIDs through a wide-string writer, so a count-then-list layout
     exists in the owning code; the examined load body shows no matching UUID-list read (bodies
     in the registry). The count is zero in every known stream, so whether Fusion ever writes a
     non-empty header UUID list, and what the UUIDs mean, is not confirmed; the pin stands.
14. **The compression cut-off of the 2707 grammar.** The corpus stores its members of 2 and
     4 bytes uncompressed and zstd-compresses everything from 60 bytes up; no member is
     between 5 and 59 bytes uncompressed, so the cut-off between Stored and zstd is only
     established to lie in that range. Members above [`cw_zip::STORED_MAX_SIZE`] are written
     with zstd. Isolated in `F3dDocument::method_2707`; test `compression_cutoff_2707`.
     **Checked (2026-12-21, decompiled):** the corpus stores members of 2 and 4 bytes
     uncompressed and zstd-compresses everything from 60 bytes up, with no member between 5 and
     59 bytes uncompressed, so the cut-off is only established to lie in that gap; the archive
     DLL examined carries no compression logic at all (scan in the registry), so no dumped body
     sets the cut-off; `STORED_MAX_SIZE` (4) is this workspace's own zip constant; the pin
     stands. Needs members of 5 through 59 bytes uncompressed from Fusion.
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
     **Checked (2026-12-21, decompiled):** a cw-f3d design decision, not a Fusion behavior —
     the `.c3d` container is this workspace's format and no decompiled container body exists
     (target survey in the registry). The mapping references every staged `blob/*` section so
     the container's set-membership save policy passes, while the f3d rule stays in cw-f3d;
     the pin stands until a differential c3d comparison.
16. **Extra section ids in the c3d mapping.** Two section ids are not in the DESIGN_C3D.md §3
     table: `doc/layout`, a JSON array of every member name in archive order (folders included),
     and `doc/writer-options`, the ZIP writer options with the raw DOS date and time. They let
     `from_c3d` rebuild the archive exactly — member order and the uniform save time are the two
     things the content sections alone do not carry. Readers skip unknown section ids (§3), so
     both are forward-compatible. Isolated in `c3d::DOC_LAYOUT` and `c3d::DOC_WRITER_OPTIONS`;
     test `c3d_extra_section_ids`.
     **Checked (2026-12-21, decompiled):** a cw-f3d design decision — no decompiled `.c3d`
     container body exists (target survey in the registry) to confirm or refute the extra
     `doc/layout` and `doc/writer-options` section ids. Readers skip unknown section ids, so
     both are forward-compatible; the pin stands until a differential c3d comparison.
17. **Verbatim section content.** DESIGN_C3D.md §4 suggested re-serialising each section from
    its typed form; the mapping instead stores every member's bytes verbatim (a design segment's
    bulk stream is the one exception, split into record-aligned chunks so readers can seek by
    record). Verbatim content is what makes the round trip byte-identical: `from_c3d` replays the
    stored bytes and `save` reproduces the source archive, while structured re-serialisation
    would have to reproduce Fusion's exact bytes on every save. Isolated in the member loop of
    `c3d::to_c3d`; test `c3d_sections_are_verbatim`.
    **Checked (2026-12-21, decompiled):** a cw-f3d design decision — no decompiled `.c3d`
    container body exists (target survey in the registry). Storing every member's bytes
    verbatim is what makes the round trip byte-identical; structured re-serialisation would
    have to reproduce Fusion's exact bytes on every save; the pin stands until a differential
    c3d comparison.

# Unconfirmed behavior in cw-zip

Each item below is the choice the sample archives support where the current Fusion build's
exact behavior may not yet be confirmed. Every choice is isolated behind one named constant or
function, and each has a test in `tests/uncertain.rs` that states what to compare against
Fusion; the tests for items still awaiting confirmation are marked
`#[ignore = "needs differential confirmation"]`. Items marked **CONFIRMED** have been verified
against the 2707 corpus (the 221 designs re-saved by build 2707.1.38, harness run
`20261221T020350Z`); their tests are no longer ignored and re-check the corpus whenever
`CW_TEST_F3D_DIR` is set.

The corpus those re-checks expect is the designated 2707 corpus: 221 archives with 6890
members, 3561 method-93 members and 442 OGS members. Setting `CW_TEST_F3D_2707` alongside
`CW_TEST_F3D_DIR` designates the verification run, which requires those exact coverage
totals; a generic run against any other corpus reports the confirmed claims as skipped.

1. **General-purpose flags.** **CONFIRMED** (2026-12-21): every one of the 6890 members of the
   221 archives saved by build 2707.1.38 carries flags 0 (raw central-directory bytes). Entries
   are written with flags 0. Most samples (the newer ones)
   use 0; one older sample sets the UTF-8 name flag (0x0800) on every entry. All names seen are
   ASCII, so the flag never changes how a name decodes, and the reader accepts either value.
   Isolated in `write::DEFAULT_FLAGS` (callers can override it through `WriterOptions::flags`);
   test `general_purpose_flags`.
2. **Stored versus Deflate for tiny files.** Files of up to 4 bytes are Stored, larger ones
   Deflated. The samples only show 2- and 4-byte members Stored and 6-byte members Deflated
   (even though deflating them makes them larger), so the cut-off could be 4 or 5 bytes, and
   empty files are not represented at all. Isolated in `write::STORED_MAX_SIZE` and
   `write::method_for_size`; test `stored_versus_deflate_threshold`.
3. **Member order inside a group.** The grouping is certain (sub-asset folders, nested folders,
   top-level files, sub-asset manifests, other sub-asset files; sub-assets in the same order in
   every group). Inside one sub-asset, the order of nested folders and of files differs between
   similar samples and follows no visible rule, so the crate keeps the caller's order there.
   Top-level files other than `Manifest.dat`, `Properties.dat` and
   `ComponentReferenceData.json` (none seen) are placed after those three. `ArchiveBuilder`
   adds a missing parent folder where it is first needed. Isolated in `layout::member_order`
   and `layout::TOP_LEVEL_FILE_ORDER`; test `member_order_inside_groups`.
4. **Deflate parameters of the current build.** Every deflated member of every sample is
   byte-identical to stock zlib raw deflate at level 6, window 15, memLevel 8, default
   strategy, which this crate reproduces (statically linked zlib). The samples were saved by
   older builds; that the current build still produces the same bytes is not confirmed.
   Isolated in `deflate::DEFLATE_LEVEL`, `deflate::WINDOW_BITS`, `deflate::MEM_LEVEL`; test
   `deflate_parameters_of_the_current_build`.
5. **Default Unix modes.** **CONFIRMED** (2026-12-21): the upper 16 bits (the Unix mode) of the
   external attribute of every entry of the 221 archives saved by build 2707.1.38 is 0x41fd
   (directories 040775) or 0x81b4 (files 100664), uniformly; folder entries carry the DOS
   directory bit 0x10 in the low bits as well (full values 0x41fd0010 and 0x81b40000; the
   re-check compares the complete 32-bit values). The
   defaults are the former; callers can override them through `WriterOptions`. Isolated in
   `format::DEFAULT_DIRECTORY_MODE` and `format::DEFAULT_FILE_MODE`; test `default_unix_modes`.
   Older samples vary — most record directories as 040775 and files as 100664, one records
   040755 and 100644 — possibly following the saving process's umask, which no controlled save
   has confirmed.
6. **Names outside ASCII.** Every name in the samples is ASCII. The writer accepts any UTF-8
   name and writes its bytes unchanged with the archive's flags, so with the default flags 0 a
   non-ASCII name (for example a sub-asset named after a design with accented letters) is not
   marked as UTF-8 and other ZIP tools may decode it as code page 437. Whether Fusion sets the
   UTF-8 flag for such names, on those entries or on all, or transliterates them, is not
   known. Isolated in `write::check_name` and `WriterOptions::flags`; test
   `names_outside_ascii`.
7. **Version needed for zstd entries.** **CONFIRMED** (2026-12-21): all 3561 zstd members of
   the 221 archives saved by build 2707.1.38 record version needed 20 (raw central-directory
   bytes). Every zstd member of every sample records version
   needed 20. APPNOTE's version-needed table does not list Zstandard at all, so it does not
   pin a version for method 93; the samples are the only evidence. The writer matches the
   observed 20 (`format::VERSION_NEEDED_FILE`, used for every file whatever the method);
   test `zstd_version_needed`.
8. **Stored versus zstd cut-off.** The samples store members of up to 4 bytes and zstd-
   compress members of 60 bytes and up; no member is between 5 and 59 bytes, so the cut-off
   could be anywhere in that interval. 117 zstd members expand when compressed, which rules
   out a policy that stores a member whenever compression would expand it, but not every
   other rule that fits the size band. The writer has no auto-zstd path
   (`write::method_for_size` returns only Stored or Deflated), so no constant is baked in;
   test `zstd_stored_cutoff`.
9. **OGS member order.** **CONFIRMED** (2026-12-21): re-checked against all 221 archives saved
   by build 2707.1.38 — every OGS.BlobFolder file follows every other file, zero order
   violations. Members strictly inside an `OGS.BlobFolder` (the geometry cache) are
   written last in their class, after every other sub-asset's members; the folder entry itself
   sorts normally. Every one of the 221 sample archives shows this, but why Fusion writes them
   last is not known, and a depth-based alternative (deeper paths last) is not tested against
   the samples, which contain no deep non-OGS entries. Isolated in
   `layout::inside_ogs_blob_folder` and `layout::member_order`; test `ogs_member_order_rule`.
10. **Concatenated and skippable frames.** A member may hold more than one frame, with
    skippable frames (RFC 8878 section 3.1.2) between them: libzstd concatenates frames and
    skips them by itself, and both read paths mirror that. Every sample member is a single
    frame, so whether Fusion's readers accept such members — or its writer can produce them
    — is not confirmed. Isolated in `zstd::check_frame_boundary` and the streaming reader's
    frame handling; test `concatenated_frames_accepted`.
11. **Missing data descriptors.** When bit 3 is set, APPNOTE section 4.3.9.1 makes a data
    descriptor mandatory, but the readers never parse it and never require it: an entry whose
    descriptor is missing is read from the central directory's sizes and CRC alone. No sample
    sets bit 3, so nothing pins the strictness. Isolated in `read::Entry::data_range`; test
    `mandatory_data_descriptor`.
12. **Empty members compressed explicitly.** `ZipWriter::add_file_with_method` with
    `Method::Zstd` on an empty file emits a zstd frame for it rather than storing zero bytes;
    APPNOTE section 4.3.8 reads as forbidding file data for zero-byte entries. The samples
    hold no empty files, so whether Fusion stores them, emits a frame or refuses is not known.
    Isolated in the zstd arm of `write::add_file_with_method`; test `empty_file_zstd_member`.
13. **Window cap on the streaming path.** The whole-member inflater checks every frame's
    declared window before the decoder reads it, but the streaming reader's decode context
    relies on libzstd's `WindowLogMax` alone. On the single-pass path — which fires when a
    frame declares its content size and the caller's buffer fits it — the pinned libzstd 1.5.7
    decodes into the caller's buffer before the window-sized streaming allocation runs, so it
    accepts a declared window above the cap (observed: the oversized frame decodes; the cap
    applies once the streaming allocation path runs). The samples' members are far below
    the cap. Isolated in the decode context built in `read::EntryReader::new`; test
    `streaming_window_cap`, ignored pending the Fusion differential.
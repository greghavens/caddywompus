# Unconfirmed behavior in cw-zip

Each item below is the choice the sample archives support where the current Fusion build's
exact behavior is not yet confirmed. Every choice is isolated behind one named constant or
function, and each has a test in `tests/uncertain.rs` marked
`#[ignore = "needs differential confirmation"]` that states what to compare against Fusion.

1. **General-purpose flags.** Entries are written with flags 0. Most samples (the newer ones)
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
5. **Default Unix modes.** The permission bits follow the saving process's umask and carry no
   meaning. Most samples record directories as 040775 and files as 100664; one records
   040755 and 100644. The defaults are the former; callers can override them through
   `WriterOptions`. Isolated in `format::DEFAULT_DIRECTORY_MODE` and
   `format::DEFAULT_FILE_MODE`; test `default_unix_modes`.
6. **Names outside ASCII.** Every name in the samples is ASCII. The writer accepts any UTF-8
   name and writes its bytes unchanged with the archive's flags, so with the default flags 0 a
   non-ASCII name (for example a sub-asset named after a design with accented letters) is not
   marked as UTF-8 and other ZIP tools may decode it as code page 437. Whether Fusion sets the
   UTF-8 flag for such names, on those entries or on all, or transliterates them, is not
   known. Isolated in `write::check_name` and `WriterOptions::flags`; test
   `names_outside_ascii`.
7. **Version needed for zstd entries.** Every zstd member of every sample records version
   needed 20, but APPNOTE — which added method 93 to the ZIP format — asks for version 6.3.
   The writer matches the observed 20 (`format::VERSION_NEEDED_FILE`, used for every file
   whatever the method); test `zstd_version_needed`.
8. **Stored versus zstd cut-off.** The samples store members of up to 4 bytes and zstd-
   compress members of 60 bytes and up; no member is between 5 and 59 bytes, so the cut-off
   could be anywhere in that interval. 117 zstd members expand when compressed, so the
   decision is a pure size cut-off, not a ratio check. The writer has no auto-zstd path
   (`write::method_for_size` returns only Stored or Deflated), so no constant is baked in;
   test `zstd_stored_cutoff`.
9. **OGS member order.** Members strictly inside an `OGS.BlobFolder` (the geometry cache) are
   written last in their class, after every other sub-asset's members; the folder entry itself
   sorts normally. Every one of the 221 sample archives shows this, but why Fusion writes them
   last is not known, and a depth-based alternative (deeper paths last) is not tested against
   the samples, which contain no deep non-OGS entries. Isolated in
   `layout::inside_ogs_blob_folder` and `layout::member_order`; test `ogs_member_order_rule`.

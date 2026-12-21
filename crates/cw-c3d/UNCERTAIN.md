# Unconfirmed conventions in cw-c3d

Each item below is a convention this crate implements where the design (or the observed Fusion
behaviour) leaves room for a different choice. Every choice is isolated behind one constant,
function or code path, and each has a test in `tests/uncertain.rs` marked
`#[ignore = "needs differential confirmation"]` that states what to compare against.

1. **Record groups are sized by bytes, not by N records.** `segment/*/records` sections split
   at [`crate::RECORD_GROUP`] (256 KiB) boundaries. The design also allowed "or N records,
   whichever first", but the container sees opaque bytes and cannot detect record boundaries;
   counting would need the mapping layer. Isolated in [`crate::chunk::split_section`]; test
   `record_group_split_by_size_only`.
2. **History is addressed by ordinal, not by hash.** `versions()` / `commit_at(ordinal)` use a
   1-based oldest-first position; the design also floated addressing by commit hash. Ordinals
   shift when the file is compacted (history becomes one commit). Isolated in
   [`crate::Container::versions`]; test `address_by_ordinal`.
3. **Wall time is u64 milliseconds since the Unix epoch.** The design did not pin the unit;
   epoch seconds, or a structured timestamp, are alternatives. Isolated in the `wall_ms` field
   of the commit record and `now_ms`; test `wall_time_is_epoch_millis`.
4. **zstd frame bytes are pinned to the locked libzstd.** Chunk output is whatever
   `zstd::bulk::compress` at level [`crate::ZSTD_LEVEL`] emits with the Cargo.lock zstd stack
   (libzstd 1.5.7); a different libzstd build can emit different (still valid) frames. The
   format stays readable across builds because the chunk hash, not the frame bytes, is the
   identity. Isolated in [`crate::chunk::compress_chunk`]; test `zstd_frames_follow_the_lock`.
5. **`header.commit_count` is informational.** It is the count at the last save; history is
   derived by walking the commit chain, so a stale value (crash between append and header
   update) is harmless and readers never enforce it. Isolated in the header codec; test
   `commit_count_is_not_enforced`.
6. **No advisory lock in v1.** Design §9's advisory lock is unimplemented; one-writer-per-file
   is a caller convention. Concurrent writers could interleave arena appends; the torn-tail
   truncation in [`crate::Container::save`] makes the common cases recoverable, not all of
   them. Isolated in the absence of any lock code; test `no_lock_is_taken`.
7. **Blob references are enforced at-least-once, not exactly-once.** A save rejects a
   `blob/*` section no `segment/*/records` section references
   ([`crate::Error::UnreferencedBlob`]), but does not check that each blob is referenced
   exactly once; "exactly once" is the mapping layer's job. Isolated in
   [`crate::Container::save`]; test `blob_refs_are_at_least_once`.
8. **Chunks are read lazily and verified on read.** Open verifies every commit record (hashes,
   bounds) but not chunk contents; [`crate::Container::verify_all`] is the explicit full-file
   check. Reading a version always verifies the chunks it touches. Isolated in
   [`crate::Container::open`] vs [`crate::Container::verify_all`]; test
   `chunks_verified_on_read`.
9. **The empty-section representation is zero chunks.** A section whose content is empty has
   no chunk references; the alternative (one stored empty chunk) is rejected because the
   mapping layer needs to distinguish "no content" from "content". Isolated in
   [`crate::chunk::split_section`]; test `empty_section_has_no_chunks`.
10. **Restore re-points by re-chunking, not by copying references.** `restore(ordinal)`
    loads the target's sections and saves them as a new commit (flagged
    [`crate::COMMIT_FLAG_RESTORED`]); identical content re-chunks to identical hashes, so the
    arena is untouched, but a hypothetical byte-level divergence between the loader and the
    writer would show up as new arena bytes. Isolated in [`crate::Container::restore`]; test
    `restore_appends_without_rewriting`.
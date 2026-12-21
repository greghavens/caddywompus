# Unconfirmed conventions in cw-c3d

Each item below is a convention this crate implements where the intended format (or the observed
Fusion behaviour) leaves room for a different choice. Every choice is isolated behind one
constant, function or code path, and each has a test in `tests/uncertain.rs` marked
`#[ignore = "needs differential confirmation"]` that states what to compare against.

1. **Record groups are sized by bytes, not by N records.** `segment/*/records` sections split
   at [`crate::RECORD_GROUP`] (256 KiB) boundaries. A record-count split ("or N records,
   whichever first") is the alternative, but the container sees opaque bytes and cannot detect
   record boundaries; counting would need the mapping layer. Isolated in
   [`crate::chunk::split_section`]; test `record_group_split_by_size_only`.
2. **History is addressed by ordinal, not by hash.** `versions()` / `commit_at(ordinal)` use a
   1-based oldest-first position; addressing by commit hash is the alternative. Ordinals
   shift when the file is compacted (history becomes one commit). Isolated in
   [`crate::Container::versions`]; test `address_by_ordinal`.
3. **Wall time is u64 milliseconds since the Unix epoch.** The unit is not pinned by the
   format; epoch seconds, or a structured timestamp, are alternatives. Isolated in the `wall_ms`
   field of the commit record and `now_ms`; test `wall_time_is_epoch_millis`.
4. **zstd frame bytes are pinned to the locked libzstd.** Chunk output is whatever
   `zstd::bulk::compress` at level [`crate::ZSTD_LEVEL`] emits with the Cargo.lock zstd stack
   (libzstd 1.5.7); a different libzstd build can emit different (still valid) frames. The
   format stays readable across builds because the chunk hash, not the frame bytes, is the
   identity. Isolated in [`crate::chunk::compress_chunk`]; test `zstd_frames_follow_the_lock`.
5. **`header.commit_count` is informational.** It is the count at the last save; history is
   derived by walking the commit chain, so a stale value (crash between append and header
   update) is harmless and readers never enforce it. Isolated in the header codec; test
   `commit_count_is_not_enforced`.
6. **One writer per file, enforced by an advisory lock.** [`crate::Container::open`] takes an
   advisory exclusive lock that lives as long as the handle: a second open on the same path
   fails with [`crate::Error::Locked`] instead of interleaving arena appends (the torn-tail
   truncation in [`crate::Container::save`] would recover only the common crash cases under
   concurrent writers). The lock is path-scoped and advisory: writers outside this crate are
   not stopped. Compaction renames a replacement over the original and reopens through
   `Container::open`, re-acquiring the lock on the new inode. Isolated in the locked-handle
   path behind `Container::open`; test `writer_lock_is_taken`.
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
10. **Restore re-points by copying references, not by re-chunking.** `restore(ordinal)`
    appends a commit (flagged [`crate::COMMIT_FLAG_RESTORED`]) whose sections hold the
    target's exact ordered chunk references: no content is decoded, re-hashed or re-chunked,
    so the arena grows only by the commit record and the restored content is byte-identical
    by construction. The alternative — a restore that re-chunks the target's content — would
    produce the same hashes but could place them at different offsets. Isolated in
    [`crate::Container::restore`]; test `restore_appends_without_rewriting`.
11. **The sample corpus exercises the container, not the .f3d mapping.** The corpus test lifts
    every member of a `.f3d` into a `.c3d` section keyed by member name and rebuilds the
    archive entry by entry byte identically; it does not check that the resulting sections
    satisfy the mapping rules (`segment/*/records` layout, `blob/*` references) a real design
    file would produce, because that mapping layer lives in cw-f3d, not here. The missing
    acceptance job — a saved `.c3d` from a real design opened through the mapping layer — is
    registered there, not in this crate. Test `corpus_round_trips_through_c3d_byte_identically`.
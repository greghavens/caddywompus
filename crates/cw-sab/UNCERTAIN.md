# Unconfirmed behavior in cw-sab

Each item below is the choice the sample archives support where Fusion's exact behavior is not
yet confirmed. Items 1, 2, 3 and 5 are resolved by the kernel's checked behaviour and the
observed members; item 4 is a settled divergence — pinned and kept, but not matching the
kernel; item 6 is resolved for every observed kernel, with one open sub-question (kernels
228.x) whose pin is standing. Every choice is isolated behind one named constant or function,
and each has a test in `tests/uncertain.rs` that states what to compare against Fusion.

1. **Accepted magic variants.** The reader accepts `ASM BinaryFile` followed by `4`, `5`, `8`
   or `9` (digit with bit 0 cleared = integer width; bit 0 set = big-endian) and the legacy
   `ACIS BinaryFile`. Only `4` and `8` occur in the samples, so which variants Fusion opens
   end to end is not known. Isolated in `Magic::parse`; test `accepted_magic_variants`.
   RESOLVED (checked 2026-12-21): the kernel's header reader accepts exactly the width digits
   `4`, `5`, `8` and `9` — the accepted widths are 4 and 8, with `5` and `9` their big-endian
   variants — and accepts the legacy magic `ACIS BinaryFile`. cw matches:
   `Magic::parse` accepts `ASM BinaryFile` + {4,5,8,9} with width
   `d & !1` and endianness from bit 0, and `ACIS BinaryFile` as the legacy magic. The test
   is active.
2. **Legacy magic.** `ACIS BinaryFile` carries no width digit. It is read as 4-byte
   little-endian, and its markers are taken to name the product `ACIS` (`End-of-ACIS-data`)
   where the current magics use `ASM`. No sample uses it. Isolated in
   `format::LEGACY_FORMAT` and `record::marker_word`; test `legacy_magic_format_and_markers`.
   RESOLVED (checked 2026-12-21): the legacy magic is read as 4-byte little-endian integers,
   matching `LEGACY_FORMAT`. The kernel's markers use the `ACIS` word (`End-of-ACIS-data`,
   `Begin-of-ACIS-History-Data`, `End-of-ACIS-History-Section`) or the `ASM` word; what the
   kernel keys the choice off is not confirmed. `marker_word` returns the `ACIS` word for the
   legacy magic. The test is active.
3. **Units value of history bodies.** For new headers the crate's writer stores 10.0
   (millimetres per centimetre) for bodies without history, and the writing kernel's minor
   version × 10.0 for bodies with history (20.0 for `ASM 227.2.x`, 30.0 for `227.3.x` and
   `226.3.x`, 100.0 for `229.10.x`, 80.0 for `232.8.x`); a kernel string without a parseable
   minor falls back to 30.0 (`FALLBACK_HISTORY_UNITS`). Reading and rewriting keep whatever
   value is stored.
   Isolated in `header::history_units`; tests `history_units_value`,
   `writer_header_fields_follow_the_target_kernel` and `stored_header_fields_survive_a_round_trip`.
   RESOLVED (re-checked 2026-12-22): every observed kernel stores its minor version × 10.0 in
   history bodies and 10.0 in ordinary bodies — the shipped samples (226.3, 227.2, 227.3), the
   recovered members (229.10: 100.0) and the current build's re-saves (232.8: 80.0); resabs
   1e-6 and resnor 1e-10 match the crate constants. The crate's earlier rule
   (`227.2.x`→20.0, else→30.0) wrote 30.0 for 229.10 and 232.8 and was replaced by the
   minor-version rule. The tests are active, and the sample-archive test requires a new
   header for each member's kernel to carry the member's stored version, flags and units.
4. **String form for long strings.** Every string in the samples is shorter than 256 bytes and
   uses the 1-byte-length form. `StrForm::for_len` — the crate's own dispatch — picks the
   smallest form that fits for new strings: lengths ≤255 use the 1-byte form, lengths
   ≤65,535 use the 2-byte form, longer strings use the 4-byte form. Strings that were read
   keep their form.
   Isolated in `StrForm::for_len`; test `string_form_for_long_strings`.
   RESOLVED WITH DIVERGENCE (checked 2026-12-21): the kernel writes strings as tag 7 (1-byte
   length), tag 8 (2-byte length) and tag 9 (stream-width length).
   The crate diverges on the wire: its long form is tag 0x12 + u32 length, a different tag
   and length encoding from the kernel's tag-9 string form, and its reader returns
   `UnknownTag(9)` for the kernel's tag-9 form. Pin stays ignored with the settled divergence
   recorded.
5. **Index space of history records.** Records between the history markers are numbered from 0
   on their own; the records after the history section continue the numbering of those before
   it. In the recovered samples, pointers in entity records stay below the number of entity
   records, which fits this reading, but pointers inside history records could refer to either
   space.
   Isolated in `record::HISTORY_HAS_OWN_INDEX_SPACE`; test `history_index_space`.
   RESOLVED: a full token walk of the recovered corpus (3 archives, 10 members, 5 with history)
   supports both halves of this reading. In each recovered
   `.smbh` member the largest pointer
   value — wherever it occurs — is exactly `N_pre + N_post - 1` (N_pre/N_post = record counts
   before/after the history section); the five measured maxima are 6362, 6159, 6333, 7542 and
   13792. The crate's interpretation of the measurement: the pointer space reaches the entity
   records, contiguous across the history section — history records consume no entity index
   and the records after the section continue the numbering of those before it. Pointers
   inside history records reach `N_pre + N_post - 1`, far above the handful of history
   records, so under that reading the largest of them point into the entity space; smaller
   values are ambiguous — the measured maxima do not by themselves rule out references to
   the history records. In each recovered `.smb` member the space is single with max pointer
   `N - 1`, and every negative pointer in the recovered corpus is exactly `-1` (null). How
   the kernel resolves the records on load is not observable from the bytes; what the
   recovered bytes establish is the numeric endpoint of the pointer space above, and the
   target resolution is the crate's interpretation of it. cw matches: entity
   records (before and after the section) share
   `next_entity`, history records count separately in `next_history`, and the pointer check
   accepts -1 or an index below `next_entity`. The test is active.
6. **Format revision written by new headers.** `Header::fusion` stores the target kernel's
   file-format revision in flags bits 1-7, chosen from the header version by
   `format_revision_for_version`: none (0) up to version 21000 (the revision is written only
   for save versions above 2,100,000), `LEGACY_FORMAT_REVISION` (2) below version 22800, and
   `CURRENT_FORMAT_REVISION` (1) from 22800 on. A kernel string the crate cannot parse takes
   `FUSION_VERSION` (22700) and so revision 2. Reading and rewriting keep the stored flags.
   Isolated in `header::format_revision_for_version`; tests
   `writer_header_fields_follow_the_target_kernel`, `stored_header_fields_survive_a_round_trip`
   and `revision_for_unobserved_kernel_228`.
   RESOLVED for every observed kernel (re-checked 2026-12-22): the shipped samples (226.x and
   227.x) carry revision 2 (flags 4 and 5), the recovered members (229.10) and the current
   build's re-saves (232.8) carry revision 1 (flags 2 and 3). The crate's earlier writer
   stored 2 for every kernel. OPEN: no 228.x member has been observed, so whether that kernel
   writes 1 or 2 is not known; the crate places the change at 228 (`CURRENT_REVISION_MIN_VERSION`)
   and the ignored pin `revision_for_unobserved_kernel_228` states the comparison.

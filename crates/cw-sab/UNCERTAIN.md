# Unconfirmed behavior in cw-sab

Each item below is the choice the sample archives support where Fusion's exact behavior is not
yet confirmed. Items 1, 2 and 5 are resolved by the native kernel and the recovered corpus;
items 3 and 4 are settled divergences — pinned and kept, but not matching the native kernel;
item 6 is an open question whose pin is standing. Every choice is isolated behind one named
constant or function, and each has a test in `tests/uncertain.rs` that states what to compare
against Fusion.

1. **Accepted magic variants.** The reader accepts `ASM BinaryFile` followed by `4`, `5`, `8`
   or `9` (digit with bit 0 cleared = integer width; bit 0 set = big-endian) and the legacy
   `ACIS BinaryFile`. Only `4` and `8` occur in the samples, so which variants Fusion opens
   end to end is not known. Isolated in `Magic::parse`; test `accepted_magic_variants`.
   RESOLVED: the native header reader (@1804bb740) accepts exactly the width digits `4`, `5`,
   `8` and `9` — the accepted widths are 4 and 8, with `5` and `9` their big-endian variants —
   and matches the legacy magic `ACIS BinaryFile` (the native digit gate and the form of the
   legacy match are recorded in the registry). cw matches:
   `Magic::parse` accepts `ASM BinaryFile` + {4,5,8,9} with width
   `d & !1` and endianness from bit 0, and `ACIS BinaryFile` as the legacy magic. The test
   is active.
2. **Legacy magic.** `ACIS BinaryFile` carries no width digit. It is read as 4-byte
   little-endian, and its markers are taken to name the product `ACIS` (`End-of-ACIS-data`)
   where the current magics use `ASM`. No sample uses it. Isolated in
   `format::LEGACY_FORMAT` and `record::marker_word`; test `legacy_magic_format_and_markers`.
   RESOLVED: the legacy magic is read as 4-byte little-endian integers, matching
   `LEGACY_FORMAT` (the native endian override is recorded in the registry). Marker spelling
   is version-based: the kernel reads the `ACIS` markers
   (`End-of-ACIS-data`, `Begin-of-ACIS-History-Data`, `End-of-ACIS-History-Section`) below a
   threshold and the `ASM` markers at or above it (@1801133e0/@180113410/@180113440; the
   threshold value, the version comparison and the getter selection are in the registry);
   legacy-magic files are pre-threshold, so they carry the `ACIS` word `marker_word` returns.
   The test is active.
3. **Units value of history bodies.** Bodies without history store 10.0 (millimetres per
   centimetre). Bodies with history store 20.0 or 30.0 under the rule `Header::fusion` uses
   for new headers: 20.0 for kernel version `ASM 227.2.x`, 30.0 otherwise. Reading and
   rewriting keep whatever value is stored.
   Isolated in `header::history_units`; test `history_units_value`.
   RESOLVED WITH DIVERGENCE: the units value the kernel actually stores is the kernel's minor
   version × 10.0 for history bodies (.smbh) (@180069140, @1805c7670; the rule is
   registry-backed, not observed across kernels) and always 10.0 for ordinary bodies (.smb)
   (@1800694d0; the native save-path routing and constructor behavior are in the registry).
   Ground truth in the recovered corpus: samples saved by kernel
   `ASM 229.10.0.65535 NT` (minor 10) all store 100.0 in .smbh and 10.0 in .smb; resabs 1e-6
   and resnor 1e-10 match the crate constants. The crate's rule (`227.2.x`→20.0, else→30.0)
   is a coarse approximation that holds only for 226.x/227.x-era kernels: for kernel 229.10
   the true value is 100.0 where `history_units` says 30.0. Pin stays ignored with the
   settled divergence recorded.
4. **String form for long strings.** Every string in the samples is shorter than 256 bytes and
   uses the 1-byte-length form. For new strings the writer picks the smallest form that fits
   (2-byte length up to 65,535 bytes, 4-byte above). Strings that were read keep their form.
   Isolated in `StrForm::for_len`; test `string_form_for_long_strings`.
   RESOLVED WITH DIVERGENCE: the native writer emits tag 7 (1-byte length) and tag 8
   (2-byte length) for shorter strings and tag 9 with a stream-width length for longer ones
   (@1804be060); the reader accepts tags 7/8/9 and errors on anything else
   (@1804bd140/@1804bd2e0), and tag 0x12 is the literal-string tag
   (@1804bdce0) — the writer's exact cutoffs, the reader's accepted-tag dispatch and the
   0x12 classification are in the registry. The crate diverges three ways: its long form is tag 0x12 + u32 length
   (byte-identical to the kernel's literal-string encoding on 4-byte-width streams, but a
   different tag from the kernel's tag-9 string form); its thresholds are ≤255/≤65,535
   rather than the native cutoffs, so lengths 255 and 32,767..65,535 fall in different
   forms; and
   its reader returns `UnknownTag(9)` for the native tag-9 form. Pin stays ignored with the
   settled divergence recorded.
5. **Index space of history records.** Records between the history markers are numbered from 0
   on their own; the records after the history section continue the numbering of those before
   it. In the recovered samples, pointers in entity records stay below the number of entity
   records, which fits this reading, but pointers inside history records could refer to either
   space.
   Isolated in `record::HISTORY_HAS_OWN_INDEX_SPACE`; test `history_index_space`.
   RESOLVED: a full token walk of the recovered corpus (3 archives, 10 members, 5 with history)
   supports both halves of this reading and answers the open question. In each recovered
   `.smbh` member the largest pointer
   value — wherever it occurs — is exactly `N_pre + N_post - 1` (N_pre/N_post = record counts
   before/after the history section); the five measured maxima are 6362, 6159, 6333, 7542 and
   13792: the measured pointer space reaches the entity records, contiguous across the
   history section, so history records consume no entity index and the records after the
   section continue the numbering of those before it. Pointers inside history records reach
   `N_pre + N_post - 1`, far above the handful of history records, so the largest of them
   name the entity space; smaller values are ambiguous — the measured maxima do not by
   themselves rule out references to the history records. In each recovered `.smb` member the
   space is single with max pointer `N - 1`, and every negative pointer in the recovered
   corpus is exactly `-1` (null). The kernel's restore record array (@180114610) and index
   remapping (@1801122b0; the counter behavior at the marker and the fix-up timing are in the
   registry) are internal details; the byte-level contract is the pointer space above. cw matches: entity records (before and after the section) share
   `next_entity`, history records count separately in `next_history`, and the pointer check
   accepts -1 or an index below `next_entity`. The test is active.
 6. **Format revision written by new headers.** `Header::fusion` stores
   `FUSION_FORMAT_REVISION` — currently 2 — in flags bits 1-7 of every new header. The kernel
   stores its own save-file-format version there instead: the value is the writing kernel's
   packed save version % 100 (@1804c06f0) in the flags field, the fourth header int
   (@1804bd9e0), and the reader uses the revision for comparison only (@1801159f0;
   @180113cd0) — the write-site sequencing, flags construction, comparison routing,
   validation behavior and call sites are in the registry.
   All 10
   recovered members (kernel 229.10) carry revision 1, contradicting the constant. Isolated in
   `header::FUSION_FORMAT_REVISION`; test `writer_revision_contract`.
   OPEN: whether the writer should write 1 (matching the ground-truth kernel), mirror the
   kernel-dynamic rule, or keep 2 as a recorded divergence; a behavior change ripples into the
   synthetic tests that pin revision-2 semantics and interacts with `FUSION_VERSION` (22700 vs
   the samples' 22900), so it needs its own wave.

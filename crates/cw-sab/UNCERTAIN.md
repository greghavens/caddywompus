# Unconfirmed behavior in cw-sab

Each item below is the choice the sample archives support where Fusion's exact behavior is not
yet confirmed. Every choice is isolated behind one named constant or function, and each has a
test in `tests/uncertain.rs` marked `#[ignore = "needs differential confirmation"]` that states
what to compare against Fusion.

1. **Accepted magic variants.** The reader accepts `ASM BinaryFile` followed by `4`, `5`, `8`
   or `9` (digit with bit 0 cleared = integer width; bit 0 set = big-endian) and the legacy
   `ACIS BinaryFile`. Only `4` and `8` occur in the samples, so which variants Fusion opens
   end to end is not known. Isolated in `Magic::parse`; test `accepted_magic_variants`.
2. **Legacy magic.** `ACIS BinaryFile` carries no width digit. It is read as 4-byte
   little-endian, and its markers are taken to name the product `ACIS` (`End-of-ACIS-data`)
   where the current magics use `ASM`. No sample uses it. Isolated in
   `format::LEGACY_FORMAT` and `record::marker_word`; test `legacy_magic_format_and_markers`.
3. **Units value of history bodies.** Bodies without history store 10.0 (millimetres per
   centimetre). Bodies with history store 20.0 or 30.0; in the samples 20.0 goes with kernel
   version `ASM 227.2.x` and 30.0 with every other version, which is the rule
   `Header::fusion` uses for new headers. Reading and rewriting keep whatever value is stored.
   Isolated in `header::history_units`; test `history_units_value`.
4. **String form for long strings.** Every string in the samples is shorter than 256 bytes and
   uses the 1-byte-length form. For new strings the writer picks the smallest form that fits
   (2-byte length up to 65,535 bytes, 4-byte above). Strings that were read keep their form.
   Isolated in `StrForm::for_len`; test `string_form_for_long_strings`.
5. **Index space of history records.** Records between the history markers are numbered from 0
   on their own; the records after the history section continue the numbering of those before
   it. In every sample, pointers in entity records stay below the number of entity records,
   which fits this reading, but pointers inside history records could refer to either space.
   Isolated in `record::HISTORY_HAS_OWN_INDEX_SPACE`; test `history_index_space`.

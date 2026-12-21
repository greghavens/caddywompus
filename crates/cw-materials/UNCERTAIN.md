# UNCERTAIN — cw-materials

Open items that need differential confirmation (against Fusion behaviour, more samples, or a
matching zlib backend). Entries U-SP-* are container-level items verified against the two
shipped sample libraries on 2026-12-21; entries U-AL-* are knowledge gaps recorded in the
feature map. Each behavioural pin lives in `tests/uncertain.rs` as an ignored test
(`cargo test -p cw-materials -- --ignored`; sample-backed pins need `CW_TEST_SPDC_DIR`).

## U-SP-1 — library.spdc compression variants (§3)

All stored streams of `library.spdc` carry CMF `78 01` (FLEVEL 0). Stock zlib at levels 0–9
(verified with the system Python zlib 1.3.1) reproduces **none** of them, and an exhaustive scan
of the statically linked libz-sys zlib 1.4 backend — level 0–9 × memLevel 1–9 × all five
strategies × windowBits 9–15, 3150 configurations per segment — also reproduces neither data
segment. The stored output is better than level 1 achieves at that FLEVEL, pointing at a
different zlib build (possibly zlib-ng). Byte-exact reproduction of `library.spdc` is therefore
not claimed; the writer recompresses at the configured level (default 6), which changes the
stored bytes but not the payloads.
Pin: `library_spdc_streams_not_reproducible_by_stock_zlib`.

## U-SP-2 — prism_library.spdc byte identity depends on the linked zlib (§3)

The three streams of `prism_library.spdc` are byte-identical to stock zlib 1.3.x at level 6
(verified with the system Python zlib 1.3.1). This crate's flate2 backend statically links
libz-sys's vendored zlib 1.4, whose deflate differs on those payloads: a default-level rewrite
yields 73424 bytes against the file's 74013, first difference at header offset 16 (the index
checksum field). The semantic round trip (names, payloads, recorded sizes, 16-byte alignment)
is pinned in `tests/fixtures.rs`; byte identity depends on which zlib the backend links, so it
is pinned as an ignored test that holds for either backend.
Pin: `prism_byte_identity_depends_on_linked_zlib`.

## U-SP-3 — schema version gap (§3)

`0x00010000` is the only observed container version (both shipped libraries). The translator
rejects a container whose low 16 version bits are nonzero (`spd::parse_header`); the behaviour
for any other version value is unobserved.
Pin: `only_version_1_0_observed_and_low_bits_rejected`.

## U-AL-28 — duplicate asset names (§3/§4)

Fusion's conflict handling for duplicate asset names within a library is unconfirmed; the
feature map records the provisional rule that the reader fails the whole library until
settled. The document layer (`document::parse`) currently parses without a duplicate check,
so the provisional rule is not yet enforced anywhere in this crate.

## U-AL-1 — per-record atom encoding (§3)

Extra members and opaque data must survive a round trip, but the exact per-record encoding of
atom documents is still open. `spd` keeps stored bytes verbatim and `document::parse` resolves
names, attributes and text through the atom table; a re-encode path for atom documents is not
implemented, so nothing pins record-level round-trip fidelity yet.

## U-AL-3 — ChangeKey value encoding in physical ATF (§7)

The settled ChangeKey order (name, then types 0, 1, 4, 5, 3, 2, 6, 7) is implemented
in `physical::PhysicalMaterialExtensionData::change_key` and pinned by a test. The
exact byte encoding of each appended value — separator between name and values, and
number spelling (nlohmann shortest form vs. something else) — is not recorded, so the
writer's concatenation is a best guess pending a sample ChangeKey.

## U-AL-4 — binary assets live outside library.spdc (§4)

Texture and binary payloads referenced by the appearance library are not stored in
`library.spdc`; they ship with the separately installed material library folders. The
`__spd_binaries__.xml` segment lists them but does not carry the image data.

## U-AL-5 — ProteinLibrary schema (§5)

Not observed in any shipped sample; the prism/physical library contents beyond
`prism_library.spdc` are unverified.

## U-AL-6 — shader mode 4 (§6)

Not observed anywhere (presumably `PrismWood`); the conversion to the ten shader modes stays
open until the shader-conversion item is settled.
## U-MIG-1 — fallback identifiers beyond the first (§9.4)

The favourites fallback search uses a fixed list of 20 older identifiers compiled into the
program (compiled-in static initialiser). The first is `15050701`; the other 19 are
40-hex-digit hashes that were not recorded, so `migrator::default_fallback_ids` returns only
the first and the caller supplies the rest when known.

## U-MIG-2 — terminate `wmic` argument text (§9.1)

The `terminate` command runs the Windows `wmic` tool on the `process` alias, filtered on the
`ExecutablePath` property being equal to `<dir>\adexmtsv.exe`, with the `DELETE` verb, through
`QProcess`. The exact argument text is a T-MIG-1 capture (a captured log under Wine);
`migrator::terminate_wmic_args` is the reconstructed form.

## U-MIG-3 — undocumented migrator exit codes (§9.1, §9.6)

§9 pins exit 1 for fewer than three argv entries and for an unreadable history file on the
`migratelib`/`migratecache` path, and exit 1 on any unload failure in the `migrate` state
actions. Not pinned: the exit code when the asset-library-manager initialisation fails on the
in-process branch, and the handling of state-action failures other than unload. The port
returns 1 for the former and logs the latter; both are best guesses.

## U-AL-32 — empty-sample member list and fourth stream (§7.4)

No `.adsklib` samples exist under the observed tree (the three files of the §7.4 table live
elsewhere), so the exact member list of the empty `Favorites.adsklib` sample (13 members) is
unreproduced: `adsklib::reference_layout` builds the canonical shape from the spec text, which
yields 12 explicit members plus the automatically written parent folders. Whether the fourth
stream named beside the three property/table-of-contents streams is `AssetLibVersion` or
something else is also unpinned. Synthetic tests only.

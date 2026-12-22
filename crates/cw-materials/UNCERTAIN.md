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

## U-SP-2 — prism_library.spdc byte identity (§3) — RESOLVED

Resolved 2026-12-21: a whole-file rewrite with the statically linked libz-sys zlib at level
6 — the crate's default `WriterOptions::level` — is byte-identical to the shipped file
(74013 == 74013 bytes; only level 6 matches, other levels differ). The earlier claim that the
vendored zlib's deflate differs on those payloads was wrong. The byte identity is now asserted
by the real (non-ignored) test `prism_library_round_trips_semantically` in `tests/fixtures.rs`;
the former ignored pin is removed. `library.spdc` remains unreproducible (U-SP-1).

## U-SP-3 — schema version gap (§3)

`0x00010000` is the only observed container version (both shipped libraries). The translator
rejects a container whose low 16 version bits are nonzero (`spd::parse_header`); the behaviour
for any other version value is unobserved.
Pin: `only_version_1_0_observed_and_low_bits_rejected`.

## U-AL-28 — duplicate asset names (§3/§4) — RESOLVED

Resolved 2026-12-22. The only duplicate-name mechanism in the shipped binaries operates
on the container index, not on asset names: while walking the `<spdindex>` table of
contents the reader keeps a map of `<spdentry>` names (reader + 0xd8, default string
comparator — case-sensitive) and on a collision throws `_CxxThrowException` with the
message `<name> is a duplicate entry` (string 18007b410; insertion site
FUN_180067e00, lines 87235–87570; concatenation FUN_180023a20). The throw carries the
same ThrowInfo (DAT_18008b350) as every other archive error — incomplete spd header, TOC
hash mismatch, "spd file truncated before the TOC" (lines 88897–88900), missing file —
so it is fatal at the same level. The insertion runs inside the index walk
(FUN_180067a60, sole call site line 87187), which runs inside the reader constructor
(FUN_180069ba0, call at line 88902, sole caller line 36956 of the archive open): a throw
inside the constructor means the object is never built and the whole open fails — the
feature map §3.7 whole-library rule, now with its mechanism. RenderProcess.exe carries
the same concatenation (line 31776, string 1404a9b78); each binary holds exactly one
duplicate-entry string, so no asset-level check exists anywhere: the reader does not
enforce uniqueness of asset names inside the library document.

The samples confirm the shape: the TOC holds exactly two entries (`__spd_index__.xml`,
`__spd_binaries__.xml`), and the documents carry 5,386 (library.spdc) and 1,820
(prism_library.spdc) assets with zero duplicate asset names — nothing in the shipped
data can collide.

The crate mirrors the native contract: `spd::parse_index_xml` rejects duplicate entry
names (`SpdError::DuplicateEntry`, the whole `spd::read` fails), asserted by the active
unit test `duplicate_index_entry_names_fail_the_whole_read`;
`shipped_libraries_have_unique_asset_names` pins the sample-side fact. The document
layer keeps the keep-but-report behaviour of `Library::duplicates()` — the native reader
has no asset-level check to mirror, so there is nothing to enforce there. The exact
catch site above the open call is not visible in the decompiled listing (the exception
tables are not rendered), but a constructor throw fails the open regardless of any
handler above; the end-to-end UI behaviour stays a Wine confirmation item (T-SPD-4).

## U-AL-1 — per-record atom encoding (§3) — RESOLVED

Resolved 2026-12-22. The encoding is fully observed from the four shipped documents and
matches the feature map §3.3–§3.4 contract:

- Skeleton: each segment inflates to `<?xml version="1.0" encoding="utf-8"?><spdfile
  version="0.1">`, then `<spd>…</spd>`, optionally `<metaspd>…</metaspd>`, then
  `<atom_table>…</atom_table>`, then `</spdfile>` and one NUL byte; no whitespace
  between elements.
- Inside `spd`/`metaspd`, every element name, attribute name, attribute value and text
  content is an atom reference — a little-endian base-64 positional code over the
  alphabet `. 0 1 2 3 4 5 6 7 8 9 A … Z _ a … z` (64 symbols, `.` = 0, `0` = 1, …
  `z` = 63) with the first character least significant (`z` = 63, `.0` = 64, `00` = 65,
  `.1` = 128). Names can start with a digit or `.`, so the segment is not well-formed
  XML and is tokenised by the simple scanner in `document::parse`, not an XML parser.
- The atom table is a sequence of `<a>text</a>` entries (XML-escaped; the shipped tables
  use only `&amp;`) and the n-th entry (0-based) is atom n; the serialized table is the
  only authority for the index-to-text mapping.
- Atoms 0–3 are `name`, `unit`, `type`, `tag` in all four documents. Every atom is
  referenced at least once except atom 3 (`tag`), which no shipped document references,
  and atom 1 (`unit`), which both binary segments do not. The table order is **not**
  first-use order: the first five distinct references in `library.spdc` segment 0 are
  atoms 28, 0, 4942, 156, 2.

The active regression `atom_reference_coverage_matches_documented_facts` (fixtures.rs)
pins the skeleton, the fixed first four atoms, zero duplicate atom texts (which makes the
text→index coverage mapping unambiguous), the documented unreferenced set per segment and
the first-five-references fact. In-range decoding is pinned by the parse itself:
`document::parse` rejects an out-of-range reference (`DocumentError::AtomOutOfRange`,
unit-tested), so all four documents decode with every reference in range.

Implementation side: `atom::decode`/`atom::encode` are the reference codec (unit tests pin
the alphabet layout and the round trips); `document::parse` is the §3.7 reader steps 4–6
(split at `<atom_table>`, decode the table with entity unescape, tokenise the part before
it, map every name, attribute key, attribute value and text through the table);
`spd::write` never rewrites atom documents — payloads are stored verbatim (or recompressed
at `WriterOptions::level`) — so round-trip fidelity does not depend on re-encoding.

What stays open, and where:

- The writer-side rules — how the original orders the atom and property tables when it
  writes them — are the feature map's own U-AL-3 (ordering of newly authored tables), a
  different register item outside this crate; the crate never authors atom tables.
- The per-record encoding of the §7.4 `.adsklib` streams and the ProteinAssetWriter blobs
  is the feature map's own U-AL-1 (trace targets `FUN_1800a0110` and `FUN_1800b3110` in
  adskassetapi). This crate keeps those streams opaque — `adsklib` reads and writes member
  bytes without interpreting them — and the `U-AL-1` citations in `adsklib.rs` pointed at
  the feature map's numbering; they are corrected so the crate register stays unambiguous.
- A re-encode path for atom documents is not implemented — a feature gap, not an
  uncertainty: the observable contract (verbatim payload preservation) is what round-trip
  fidelity needs today, and the decoded facts above are what a future re-encoder must
  reproduce.

## U-AL-3 — ChangeKey value encoding in physical ATF (§7) — RESOLVED

The settled ChangeKey order (name, then types 0, 1, 4, 5, 3, 2, 6, 7) is implemented
in `physical::PhysicalMaterialExtensionData::change_key` and pinned by a test. The local
key frames every part with its byte length (`<len>:<bytes>`) so adjacent parts cannot
merge — an unframed key let `A1` + Poisson `2` collide with `A` + ratio `12` (both
`A12`) — and a test pins the collision case.

Resolved 2026-12-22 from the decompiled encoders. The native key is built by
`PhysicalMaterialExtensionData2::ChangeKey` (atf_physical_material_extension_data,
`FUN_18000c1a0`, lines 8286-8319): when the name is non-empty it appends the name, then
calls `FUN_18000bb00` for each type in the order 0, 1, 4, 5, 3, 2, 6, 7. That helper
(lines 8003-8047) walks the property map and, for a type whose value is specified (unit
non-empty, or the type is outside 0-7, or the type is 1 — the exact rule the port's
`is_value_specified` implements and a test pins), appends the value then the unit (unit
only when non-empty); otherwise it appends `ChangeKeyUtil::s_placeholder`, the single
character `#` (an atf_api static, export 180f04ba8, initialised to `"#"`). Every
`ChangeKeyUtil::Append` overload (atf_api, `FUN_18002b510`..`FUN_18002c760`) concatenates
through `UTF8String::operator+=`, so there is **no separator** between the name, the
values and the units — the only token in the key is the `#` missing-property marker. The
value itself is spelled by `StringUtil::FromDouble` (`FUN_18006d880`), a bounded
`SafeString::sprintf_sf` (printf-style, 350-byte buffer) — **not** the nlohmann shortest
round-trip form; `FromDoubleClassic` (`FUN_18006d8f0`, a stringstream + `setprecision`
path) exists but is not used here. The `Append(double)` wrapper (`FUN_18002bc90`)
compares against `1e-13` before formatting (a tiny-value clamp; the decompiler's sign
handling is incomplete).

The port's key is a local change-detection fingerprint (it is not yet compared against a
native ChangeKey), so three deliberate divergences are documented rather than changed:
the `<len>:<bytes>` framing (native concatenates bare), the Rust `f64` Display spelling
(native is printf `sprintf_sf`), and unspecified properties contributing nothing (native
spends a `#` for each). The settled type order and the value-specified rule match the
native code exactly.

## U-AL-4 — binary assets live outside library.spdc (§4) — mechanism RESOLVED; content location OPEN

Resolved 2026-12-22 (mechanism). The `<binary>` entries of the `__spd_binaries__.xml`
segment are an index, not a payload carrier: every entry carries `name`/`hash`/`size`
attributes plus exactly `off`/`csize`/`dsize`/`hash` children, the `size`/`hash` attribute
values equal the `csize`/`hash` children in every entry, and the names are unique. The
`off` fields are offsets into the separately installed content package, not into the
`.spdc`: the entry sizes sum to 2,788,278,551 bytes in library.spdc (5,774 entries, max
`off` 2,757,201,920, 5,222 entries with `dsize` 0) and 511,586,283 bytes in
prism_library.spdc (321 entries, max `off` 511,532,272) — 5,422× and 6,912× the container
sizes — so no image bytes are present in either file. Every binary property value (`#`
followed by the path) names a table entry in both samples (3,309 / 338 values, zero
missing); the invariant is asserted by the active fixture test
`binary_property_values_name_binary_table_entries`.

Runtime resolution is settled from AdMaterialUI and NsTypes10: URI-typed property values
are resolved through the platform asset library manager
(`autodesk::platform::assets::GetIAssetLibraryManager()`), which is injected externally
through the public `MaterialUIManager::Initialize(IAssetLibraryManager*, AVirtualDevice*)`
(line 54395) — the UI layer never builds one. The URI-property resolvers (FUN_1801f2260
and two siblings, lines 93560–93881) call the manager first (vtable +0x80, then +0x28);
only values passing `QDir::isRelativePath` fall back to the base-prepend resolver
FUN_1801e8fe0 (line 87697), which walks up to the `2011` content folder and prepends
`<base>/assetlibrary_base.fbm` for relative values; the base comes from the
`MaterialUIManager` singleton (DAT_1806e7410). The content root is built in NsTypes10
(`Ns::Types::GetTextureLibraryPath`, export 0x111a70): `%ALLUSERSPROFILE%` + `Common` +
`Material Library` + the current material library GUID + an optional `_REDUCEDLIB` suffix,
joined with `assetlibrary_base.fbm`; a cached-path member (FUN_18008da40/FUN_18008da90,
lines 41697–41712) defaults to the literal `assetlibrary_base.adsklib`. The
physical-material schema folder is derived by replacing `assetlibrary_base.adsklib` with
`PhysicalMaterial.fbm/schema_files` and registered with the manager (vtable +0xe8) under
the fixed GUID `D121259-C03E-4A1D-92D8-59A22B4807AD` (FUN_1801cf030, line 67428).

Open: the exact on-disk location of the texture content. The golden runtime prefix has a
material library content root (`%ALLUSERSPROFILE%\Common\Material Library\5.0.0\`, with
`Favorites.adsklib`, `Additive.adsklib`, `Nonlinear Material Library.adsklib` and
`ReducedLibraryContent.xml`), but no `assetlibrary_base.fbm` and no image files anywhere
in the prefix — the content package is installed or downloaded separately, so the location
is environment-dependent. Ignored pin: `binary_content_location_environment_dependent`.

## U-AL-5 — ProteinLibrary schema (§5) — link contract RESOLVED; identity OPEN

Resolved 2026-12-22 (observable link contract). The §2.1 grammar holds at scale in
`prism_library.spdc`: 2,208 link values split 1,263 local + 945 cross-library; every
local target resolves (69 multi-targeted names carrying 184 duplicate references);
every cross-library link names `ProteinLibrary`, by property: `protein_implementation`
344, `surface_normal` 326, `opaque_albedo` 275. The 741 MaterialAssets split 397/344:
the 397 four-property records (`swatch`/`UUID`/`category`/`type`) carry no
`protein_implementation`, the 344 carry `protein_implementation` and none of the four,
with no third shape. All 344 `protein_implementation` links are self-references: each
owner is a MaterialAsset named `Protein-…` (341 `Protein-<Cat>-<NNN>` plus the
category-only `Protein-Hardwood`/`Protein-Stone`/`Protein-MasonryCMU`, which also carry
`prism_implementation`), the target part equals the owner's own name, and the 344
target names equal the 344 `Protein-…` asset names exactly — none of them exists in
`library.spdc`. The 601 cross `surface_normal`/`opaque_albedo` targets overlap the
`library.spdc` UnifiedBitmap names: 596 hit (323/326 + 273/275), 5 miss
(`Hardwood_hardwood_color` twice, `Stone_stone_color`, `Stone_stone_pattern_map`,
`MasonryCMU_masonrycmu_pattern_map` — present in no shipped sample), and 0/601 name
any prism asset. `library.spdc` carries the complementary profile: zero cross-library
links, all 3,447 local links resolve, targeting UnifiedBitmap 2,959 / BumpMap 399 /
Noise 77 / Tile 12. The crate mirrors this: `to_library()` yields 945 informational
`CrossLibraryLink` diagnostics and 0 `UnresolvedLink` for prism and none for
`library.spdc`; the literal `ProteinLibrary` occurs only inside link-typed values —
never an element name, attribute key or attribute value — in either sample. The writer
side spells the target library literally `ProteinLibrary` (NaSPDTranslator string
1802c7a20, ProteinToSPD writer path, labelled "Protein Library parameter" / "External
Protein Library parameter" / "Found in Fusion Mat Lib/external, Not shown in spdc").
The active fixture regression
`protein_library_link_contract_matches_documented_facts` pins all of it.

Open, and where: the identity and schema of `ProteinLibrary` itself. No shipped file
self-identifies as ProteinLibrary (the prologue root `<spdfile version="0.1">` stores
no library name and the crate's `Library` has no name field), the 596/601 name
overlap with `library.spdc` bitmaps does not establish identity (5 targets name
nothing shipped), and `GetLibraryByIdentifier` (NsTypes10, FUN_180099e10)
thin-delegates to a runtime vtable — the library's identity is runtime state,
unanswerable from the binaries. Ignored pin:
`protein_library_identity_requires_runtime_observation`.

## U-AL-6 — shader mode 4 (§6) — RESOLVED

Resolved 2026-12-22. The renderer binary answers this statically. The Prism material dispatch
(`FUN_1400e7280`, lines 152665–152773) reads the stored `interior_model` string (1404a32c0)
and switches on its value: the stored values {0, 1, 2, 3, 4, 5} map to lobe-registration
cases {2, 1, 0, 3, 4, 5} (case 0 keeps the pre-switch initialization of 2), and any other
stored integer reaches "Material %s: Invalid interior_model." (1404a3350). So the valid
domain of `interior_model` is exactly 0..5, and stored 4 is a valid domain value. The default
lobe registration (`FUN_14004e130`, switch at line 58387) registers a parameter set per case:
case 0 = `layered_*`, 1 = metal (`metal_f0`), 2 = `opaque_*`, 3 = `transparent_*`,
4 = `wood_*` (46 parameters, lines 58521–58802), 5 = `glazing_*`;
`surface_anisotropy`/`surface_rotation` are registered unconditionally for every model. The
dispatch permutation maps all five previously known stored models onto matching registration
cases (0→opaque, 1→metal, 2→layered, 3→transparent, 5→glazing), so stored 4 → case 4 →
`wood_*` is settled: interior_model 4 is the wood lobe set, confirming the former
"presumably PrismWood" guess.

Sample state (both shipped libraries): neither stores 4 — interior_model counts are
{0: 417, 1: 104, 2: 20, 3: 38, 5: 24} in library.spdc and {0: 594, 1: 97, 2: 16, 3: 34} in
prism_library.spdc; the single `PrismWood` record (library.spdc) is a template stub carrying
only category/keyword/version/revision (keyword `materials;wood`) and has no interior_model;
the `hardwood_*` properties on Hardwood records are an unrelated texture-family class. Code:
`InteriorModel::Wood` replaces `Unobserved`; `property_prefix` returns `wood_`. Because no
shipped sample stores 4, the `wood_*` lobe-set contract is recorded from the renderer, not
asserted against data. The conversion to the ten shader modes is a separate item (U-AL-8) and
stays open.

## U-MIG-1 — fallback identifier list and its loop bound (§9.4) — RESOLVED

Resolved 2026-12-22. The favourites fallback search walks a fixed list of older identifiers
compiled into the program (`FUN_140001010`); all 21 entries are recorded verbatim from the
binary: `15050701` plus 20 forty-hex-digit hashes, and `migrator::default_fallback_ids`
returns them in binary order. The open loop-bound question is settled: the bound global
`DAT_14005c000` has no write site because its value is a static image initializer — it is
the first qword of the `.data` section, initialized to 21 (read directly from the program
image). The loop reads the global twice (an entry guard and the loop condition), so the
native loop walks exactly the compiled-in id count; bound == count == 21. The feature map
§9.4 says 20 identifiers; the binary assigns 21 and bounds the loop at 21 — the binary is
authoritative and the feature map's count is a recorded divergence. The former ignored pin
is removed (settled evidence); the resolved contract — the search covers the whole
compiled-in list, including the last id — is asserted by the active unit test
`fallback_search_covers_the_whole_compiled_in_list`.

## U-MIG-2 — terminate `wmic` argument text (§9.1) — RESOLVED

Resolved 2026-12-22. The `terminate` command builds the `wmic` invocation in
`FUN_14000e4c0` (lines 12328–12923). The program is `QString("wmic")` (wide
literal @0x140044d58), passed to the spawn worker separately as `QProcess::start`'s
program — not an argv element. The argv vector is exactly four elements: `process`
(@0x140044d70), `WHERE` (@0x140044d80), `ExecutablePath='<escaped path>'`, and
`DELETE` (@0x140044db8, appended by a vector-append @0x14000f11b). There is no `call`
token; the dispatch word `terminate` (@0x140044dc8) never reaches the argv. The
target path is `<dir>\adexmtsv.exe`: `<dir>` comes from
platformGetExecutableDirectory with trailing separators stripped (FUN_140014900,
floored at the UNC/drive prefix FUN_140014af0), and `adexmtsv.exe` is appended with
a separator guarantee (FUN_1400133b0: one `\` unless the directory is empty or
already ends in `/`, `\`, or `:`). The full path is then escaped by
`QString::replace` turning every `\` into `\\` (before = 1 wchar @0x140044d6c, after
= 2 wchars @0x140044d64, asm 0x14000e6e2–0x14000e6ff) BEFORE the single-quote
wrapping; no double-quote literal appears anywhere in the function. The spawn worker
(FUN_14000db10) starts the process with mode 3 and sets no working directory at this
call site; `Ns::Utility::sleep` then runs for 2.0 seconds (double @0x1400451a8).
`migrator::terminate_wmic_args` is the decoded form, asserted by the active unit test
`terminate_wmic_args_matches_the_decoded_form`.

## U-MIG-3 — migrator exit codes (§9.1, §9.6) — RESOLVED

Resolved by the full decode of the dispatch (lines 14155–14179) and the state machine
(lines 8498–8553): fewer than three argv → 1; asset-library-manager initialisation failure
→ 1; unknown command → 1 even after a successful initialisation (the dispatch default
`uVar32 = 1` is never overwritten); every state-action failure (open, copy, presets, export
copy, unload, favourites) → 1; `export` always returns 0 whatever its probe decided;
`migratelib`/`migratecache` return 0 whenever the history was read. The port implements all
of it. Command matching is settled too: case-sensitive, exact length (word-wise compare plus
a length check, e.g. `local_120 == 9 && ... L"terminate",9`).

## U-MIG-4 — texture-probe stat modeling (§9.6) — RESOLVED

Resolved 2026-12-22. The texture/export probe (`FUN_140009670`, lines 7596–8038) is fully
decoded: the working folder must stat; the preferred texture folder `assetlibrary_base.fbm/1/Mats`
is OPTIONAL (the probe clears the preferred-texture global on a miss and continues); the fallback
`assetlibrary_base.fbm/Mats` is REQUIRED; both `ExportedPhysicalMaterial.adsklib` and
`ExportedAssetlibrary_base.adsklib` must stat; both must then open for writing, and a
second-open failure unloads the first and clears the opened-library global.

The stat check is now decoded in full: it is the type-classified Boost.Filesystem Win32 status
of the stat hook (`FUN_14001a330` → `FUN_14001a6a0`; result word 0), not a bare "exists":
0 = unknown/error (includes access-denied on a reparse point), 1 = not found (a bitmask-mapped
Win32 error family), 2 = regular file, 3 = directory (attribute bit test), 4 = symlink/mount
point (reparse tag test; the hook reopens the path following the link, so the final status is
the target's), 10 = sharing violation. All five probe sites require status >= 2 — three test
`< 2` to fail, the two export-file sites test `1 < status` to pass. So the original DOES
distinguish exists-from-is-a-directory in the status word, but the pass/fail threshold treats
file, directory and resolved symlink identically; directory-ness is never required at any
site, and a sharing violation passes (10 >= 2). The port models the "stat ≥ 2" outcome with a
single `Env::stat_ok` bool, which is faithful to the pass/fail result; the finer distinctions
(sharing violation passes; access-denied falls back to `GetFileAttributesW`; symlinks are
resolved) are native-only mechanics. The former ignored pin is removed (settled evidence);
`texture_probe_decoded_order_holds` is kept as an active regression.

## U-MIG-5 — fixed log wording beyond the two captured strings (§9.5, T-MIG-1)

Only two log lines are reproduced verbatim from the binary: the history failure line
`Faild : GetMaterialLibraryHistory()` (35 characters, typo included) and the favourites copy
line `"Favorites Library: Copy from  "` + source + `"to"` + dest (two spaces after "from",
bare "to"). Every other log message is this port's own wording; the original's full wording
is a T-MIG-1 capture (a captured log under Wine). The templates are verbatim; the embedded
paths render natively (the original, running on Windows, rendered backslash separators), and
only the worker adapter renders the Windows form.

Static verification 2026-12-22 against the golden PE (`.rdata` VMA 0x140043000 ↔ file
offset 0x42000): both strings are byte-exact — `Faild : GetMaterialLibraryHistory()` at
VMA 0x140044e18 (35 chars + NUL, typo included), `Favorites Library: Copy from  ` at VMA
0x140044eb0 (30 chars including the two trailing spaces) with the bare `to` at VMA
0x140044ed0. Supplementary verbatim templates were also found in the terminate executor
(`FUN_14000db10`) region: `setWorkingDirectory : ` (@0x140044ca8), `Error : return false
from process.waitForFinished(...) ` (@0x140044cc0, trailing space), ` exit code : `
(@0x140044cf8, leading space), and the wide `Stand Output : ` (@0x140044d08) /
`Stand Error : ` (@0x140044d28) — the "Stand" typos verbatim; plus the logging setup
(`FUN_14000d330`) format `[%TimeStamp%]: %Message%` (@0x140044be9) and the log file name
`MaterialLibraryMigrator.log` (@0x140044c08). Those are executor/logging-setup strings,
not §9.5 event lines, so the pin's scope — the two verbatim §9.5 templates — stands; the
full wording of the remaining §9.5 messages stays a T-MIG-1 capture.

Independent static pass 2026-12-22 (this lane): one further verbatim template is a §9.5-sink
line, not an executor/logging-setup string — `"The Source Library Path : "` (VMA
0x140044e60, 26 chars = 0x1a, NUL-verified against the golden PE) is written at
lines 13566–13567 with the SAME primitive (`FUN_14000cac0`), stream offset (+8)
and producer (`FUN_140033610`) as the Faild line, inside the SAME function (`FUN_14000f4c0`,
from line 13118): the same log sink. It runs in the `migratelib` branch, followed by
wide-string work (`FUN_140011c60` @13582) rendering the interpolated value; the emission
condition and the exact interpolated value stay a T-MIG-1 capture. The port has no matching
step; the pin's scope — two templates reproduced verbatim — is unchanged.
Pin: `only_two_verbatim_log_lines_are_known` (kept).

## U-MIG-6 — export chain: gate, filter file location and failure semantics (§9.6) — RESOLVED

Resolved 2026-12-22. The export chain is decoded as four platform operations in order —
load the old pair read-only, create the export pair, `OverrideCopyDefinitionByLibrary` for
every definition whose identifier is in the filter set, commit both — but they run only
after a gate (`FUN_140008de0`, lines 7115–7336) that precedes any platform action. The
gate, in order: read + parse the history file; initialise the asset-library manager; build
the base⊕current-tag path; read the filter file `FUN_14000a770`
(`<base>/<tag>/ReducedLibraryContent.xml`, where `<tag>` is the history's current tag);
then stat BOTH Mats folders of the current tag — `assetlibrary_base.fbm/1/Mats` and
`assetlibrary_base.fbm/Mats` — and both are REQUIRED (the preferred-folder stat must pass
`>= 2` at line 7251 and the fallback-folder stat must pass `1 < status` at line 7322). Any
gate failure forces the gate result's low byte to 0, so the dispatch exits 1 with no
platform action and no logging (the gate's failure paths are silent — verified in native).
The texture-probe "preferred optional" rule is a different function (`FUN_140009670`) over
working/legacy folders; it does not conflict with the gate. On success the gate threads the
parsed history and the filter ids into the command bodies, so the internal history/filter
re-reads are dropped. The former ignored pin is removed (settled evidence); the resolved
contract — the gate runs before any action, both Mats folders are required, a missing
filter exits 1 silently, and the success path drives the four operations and exits 0 — is
asserted by the active regression `export_gate_reads_filter_and_requires_both_mats`.

## U-AL-8 — gradient conversion to the ten shader modes (§6.2, §6)

Stored `gradient_type` choices are settled: the appearance store's `GradientSchema.xml`
`ChoiceValue` declarations give all twelve codes (0 = 4corner, 1 = box, 2 = diagonal,
3 = lighting, 4 = linear — the declared `Choice` default, 5 = mapped, 6 = normal,
7 = pong, 8 = radial, 9 = spiral, 10 = sweep, 11 = tartan); `schema::gradient_type_identifier`
now maps from those declarations rather than the baker's list of eight strings.

The ten shader modes are the `legacy_gradient` nodedef `type` enum: 0 Linear Horiz,
1 Linear Vert, 2 Four Corners, 3 Box, 4 Diagonal, 5 Pong, 6 Radial, 7 Spiral, 8 Sweep,
9 Tartan. Decoding the gradient consumers settles the structure but not the conversion:

- The render device evaluates the stored integer without remapping it. `ComputeGradient`
  (FUN_1803dbce0, lines 208438–208550) switches on the GradientTexture type field with
  pattern cases {0, 1, 2, 7, 8, 9, 10, 11} — exactly the eight drawable stored codes —
  and every other value falls through the switch and returns the raw U coordinate, a
  horizontal-linear gradient. The render path defaults `gradient_type` to 4 and stores the
  integer unchanged, so linear (4), lighting (3), mapped (5) and normal (6) all evaluate
  as horizontal linear on this surface.
- The converter's baker recognises exactly the eight drawable identifiers (box, 4corner,
  diagonal, pong, radial, spiral, sweep, tartan) and raises "Unsupported Gradient type"
  for any other value; it rasterises the gradient into a texture image carrying a
  `gradient:type` metadata attribute, and the converter's static strings contain no
  `legacy_gradient` node name.

What stays open is the MaterialX conversion: which integer the `legacy_gradient` `type`
input receives for each stored code — in particular linear (4) → Linear Horiz (0) or
Linear Vert (1), and what lighting, mapped and normal become. No shipped static code
writes that integer, so the mapping stays pinned to T-CONV-1 runtime observation. No
shader-mode surface exists in this crate yet, so there is nothing to pin here until one
does.

## U-AL-12 — which process changes `Updated` and `Status` (§8.3)

`LocalMaterialRecords.xml` carries an `Updated` attribute on the root and on every
`<Material>` record (every shipped record carries `0`). This crate parses `ID`, `UUID` and
`Updated` only — a `Status` attribute is silently ignored — and no writer exists yet. Which
process (Fusion itself, the migrator, the worker) changes the two attributes is unconfirmed.
Pin: `local_material_records_reader_ignores_status`.

## U-AL-14 — worker conflict handling after dispatch (§9.4) — RESOLVED

Resolved 2026-12-22 by a full decode of both migrator payloads in cmenginebuilder.exe:
`migratelib` (`FUN_140050640`, lines 52272–53118), `migratecache` (`FUN_14004d790`, lines
50185–52267) and the merge writer `FUN_140051720` (lines 53118–54132). The worker has no
divergent-record conflict resolution: divergence is handled by hard failure or silent name
gating, never by comparing or merging versions.

`migratelib`: the old library's `AssetData/AssetTableOfContents.bin` is read through a
ZipFs/AdpFs stack (InMemory magic "library "); if it cannot be opened the whole operation
throws `AdpFsErr` (hardcoded source `commands.cpp` line 381 via `_CxxThrowException`) and
the dispatcher's fixed failure path returns 1 (§9.2). The per-record loop reads five fields
per record (two length-prefixed strings — truncation throws `read_failed` via
`FUN_140045750` — two int32, one string) into a name-keyed red-black map; duplicate names
inside the source TOC are skipped. A config scan (library list at config+0x110, entry name
at +0x50) matches the opened library name, keeping the last matching entry's +0x20 field.
The write phase reads `<dir>/data` into an InMemory VFS built from that field (the archive
copy is `FUN_14004ca80`), opens `<dir>/data.temp` for writing, and the writer walks that
tree — the second merge source is the empty string at this call site (lines 52731–52740) —
recursing into directories (type 3). For each entry named exactly `asset` it looks the name
up in the source TOC map: miss → the entry is silently skipped; hit → it is emitted as
`[length][name][content]` blocks. No content comparison, no newer-wins, no merge of
divergent versions — name presence is the only gate. The merged output replaces the
destination wholesale: copy `/data.temp` over `/data` (overwrite), then remove `/data.temp`.

`migratecache`: the dispatcher passes the current config (argv[2]) then the old one
(argv[3]); the current `/data` is opened read-write (flag 2), the old `/data` read-only,
each copied into an InMemory VFS (`FUN_14004ca80` throws `read_failed` on truncation). The
`schema` children of both VFSes are enumerated into a name map (red-black tree); the
hardcoded name `UnifiedBitmapSchema` is checked and, if absent, `BumpMapSchema` (both
inline literals, lines 50907 and 50938). If neither is present, a per-asset branch (lines
51044–51220) creates a VFS entry per child under a six-character literal prefix
(`DAT_14046c5d8`), reads a length-prefixed string from it, looks the string up in the
schema map and collects non-matching assets into a scratch tree that is destroyed unread at
function end (`FUN_140046710` is a recursive red-black destroy, lines 44092–44112). Finally
both `/slib/resource` and `/user` trees are copied between the two config directories by
two `xirang::fs::copy(LocalFs, LocalFs, false)` calls (lines 52111–52173) — the physical
cache migration the usage string conditions on "the schema set is the same".

Decompiler artifacts (do not change the observable contract): which `/data` the writer
reads versus writes, and what the matched config entry's +0x20 field points at, are lost
stack-slot assignments at the call site (line 52740); the two short literals at
`DAT_14046c5d8` (six chars) and `DAT_14046c610` (one char) are below the strings.txt
length floor and the extracted PE section is `.text` only (`DAT_14046c610` is never
appended on the migratelib path — its argument there is the empty string); the second
`create` call inside the neither-bitmap-schema branch is not fully resolved; migratecache
throw paths are assumed to return 1 via the dispatcher's fixed failure line (§9.2) but
were not traced per-throw.

The migrator side is unchanged: exactly three arguments, a wait of up to 1,800,000 ms, and
the child's exit code never changes the migrator's own exit code. The pin
`worker_exit_code_never_changes_migrator_exit` is activated as a regression test for that
settled behaviour.

## U-AL-32 — empty-sample member list and fourth stream (§7.4) — RESOLVED

Resolved 2026-12-21 by direct listing of the three installed material-library files: the
empty `Favorites.adsklib` has exactly 13 members (four top-level XML members including a
top-level `core.xml`; `core.xml` and `cnx.xml` in the GUID directory; `Schemas/core.xml`;
and six AssetData members: `core.xml`, `cnx.xml`, the version member, the two property
streams and the table of contents). Every member is deflated and there are zero directory
entries — the folders exist only implicitly through the member names.
`adsklib::reference_layout` now reproduces this shape exactly, and its tests pin the member
names, the ZIP methods and the 104-byte version file. The fourth entry named in the version
member is `AssetLibVersion` (version 1.0), and no observed container carries a stream for
it: the three `.bin` streams correspond to the other three entries. The version member is
`StreamVersionTable` in the Additive and Favorites files and `StreamVersionTable.inf` in
the Nonlinear Material Library; it lives under `<GUID>/AssetData/` in all three.

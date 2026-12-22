//! Black-box checks against the two shipped SPD libraries.
//!
//! Skipped (early return) when `CW_TEST_SPDC_DIR` is unset; point it at a directory containing
//! `library.spdc` and `prism_library.spdc`.

mod common;

use cw_materials::{document, spd};
use std::collections::{HashMap, HashSet};
use std::fs;

use common::{SAMPLE_DIR_VAR, samples, short};

#[test]
fn shipped_libraries_read_and_checksums_match() {
    let Some((root, paths)) = samples() else {
        return;
    };
    // §3.1/§3.2: the header checksum of each shipped file is the checksum of its compressed
    // index; the reader verifies it, so a successful read already pins these values. Record
    // them here as well so a future format change cannot slip through silently.
    let header_checksums: &[(&str, u64)] = &[
        ("library.spdc", 281_603_230_845_615_734),
        ("prism_library.spdc", 4_164_216_954_690_883_059),
    ];
    let mut checked = 0;
    for path in &paths {
        let base = path.file_name().unwrap().to_string_lossy().into_owned();
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap_or_else(|e| panic!("{}: {e}", short(&root, path)));
        if let Some((_, expected)) = header_checksums.iter().find(|(name, _)| *name == base) {
            assert_eq!(
                file.header.index_checksum,
                *expected,
                "{}: header index checksum",
                short(&root, path)
            );
        } else {
            eprintln!("{base}: no fixture values recorded, structure checked only");
        }
        // Every segment's stored bytes hash to the recorded value (already enforced by the
        // reader), and the index lists exactly two segments for the shipped libraries.
        assert_eq!(
            file.segments.len(),
            2,
            "{}: segment count",
            short(&root, path)
        );
        assert_eq!(file.segments[0].name, "__spd_index__.xml");
        assert_eq!(file.segments[1].name, "__spd_binaries__.xml");
        checked += 1;
    }
    eprintln!("{SAMPLE_DIR_VAR}: {checked} SPD libraries checked");
}

#[test]
fn documented_segment_checksums() {
    let Some((root, paths)) = samples() else {
        return;
    };
    // §3.2 fixture table: (file, segment index) -> hash.
    let expected: &[(&str, usize, u64)] = &[
        ("library.spdc", 0, 15_698_766_504_370_017_844),
        ("library.spdc", 1, 15_876_672_724_351_550_219),
        ("prism_library.spdc", 0, 17_397_504_508_794_889_485),
        ("prism_library.spdc", 1, 468_684_488_857_847_547),
    ];
    for path in &paths {
        let base = path.file_name().unwrap().to_string_lossy().into_owned();
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap();
        for &(file_name, idx, hash) in expected {
            if file_name == base {
                assert_eq!(
                    file.segments[idx].hash,
                    hash,
                    "{}: segment {idx}",
                    short(&root, path)
                );
            }
        }
    }
}

#[test]
fn prism_library_round_trips_semantically() {
    // Read, re-encode at the default level, read again: names, payloads, recorded sizes and
    // 16-byte alignment must survive the cycle, the re-encoded container must parse and
    // verify on its own terms, and — the stronger claim verified on 2026-12-21 — the
    // re-encoded file must be BYTE-IDENTICAL to the shipped one.
    //
    // The statically linked libz-sys zlib reproduces all three prism streams at level 6
    // (the crate's default `WriterOptions::level`); only level 6 matches, other levels
    // differ. The `library.spdc` streams (`78 01` CMF) remain unreproducible at every
    // level (UNCERTAIN.md U-SP-1), so byte identity is asserted for prism only.
    let Some((root, paths)) = samples() else {
        return;
    };
    let mut tested = 0;
    for path in &paths {
        let base = path.file_name().unwrap().to_string_lossy().into_owned();
        if base != "prism_library.spdc" {
            continue;
        }
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap();
        let write_segments: Vec<spd::WriteSegment<'_>> = file
            .segments
            .iter()
            .map(|s| spd::WriteSegment {
                name: &s.name,
                payload: &s.payload,
                compress: s.dsize != 0,
            })
            .collect();
        let ours = spd::write(&write_segments, &spd::WriterOptions::default())
            .expect("re-encode prism_library.spdc");
        let where_ = short(&root, path);
        assert_eq!(
            ours.len(),
            bytes.len(),
            "{where_}: byte-identical rewrite, length"
        );
        assert_eq!(ours, bytes, "{where_}: byte-identical rewrite");
        let again = spd::read(&ours)
            .unwrap_or_else(|e| panic!("{}: re-encoded container: {e}", short(&root, path)));
        assert_eq!(again.segments.len(), file.segments.len());
        let where_ = short(&root, path);
        for (before, after) in file.segments.iter().zip(&again.segments) {
            assert_eq!(before.name, after.name, "{where_}: segment name");
            assert_eq!(before.dsize, after.dsize, "{where_}: segment dsize");
            assert_eq!(before.payload, after.payload, "{where_}: segment payload");
            // Self-consistency of the re-encoded file: `read` already verified each stored
            // segment's checksum against the index it parsed, and the index recorded the
            // inflated length, which the payload comparison above pins.
            assert_eq!(after.offset % 16, 0, "{where_}: 16-byte segment alignment");
        }
        // The index sits after the last segment and the file ends with it.
        let last = again.segments.last().unwrap();
        assert!(
            again.header.index_offset > last.offset,
            "{where_}: index placement"
        );
        assert_eq!(
            again.header.index_offset + again.header.index_csize,
            ours.len() as u64,
            "{}: file ends with the index",
            short(&root, path)
        );
        tested += 1;
    }
    if tested == 0 {
        eprintln!("{SAMPLE_DIR_VAR}: no prism_library.spdc found, round-trip test skipped");
    }
}

#[test]
fn atom_table_counts_match_documented_values() {
    // §3.3: atom counts per document.
    let Some((root, paths)) = samples() else {
        return;
    };
    let expected: &[(&str, usize, usize)] = &[
        ("library.spdc", 0, 13_411),
        ("library.spdc", 1, 22_359),
        ("prism_library.spdc", 0, 5_450),
        ("prism_library.spdc", 1, 1_618),
    ];
    for path in &paths {
        let base = path.file_name().unwrap().to_string_lossy().into_owned();
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap();
        for &(file_name, idx, count) in expected {
            if file_name != base {
                continue;
            }
            let payload = &file.segments[idx].payload;
            let start = payload
                .windows(b"<atom_table>".len())
                .position(|w| w == b"<atom_table>")
                .expect("atom_table marker");
            let end = payload[start..]
                .windows(b"</atom_table>".len())
                .position(|w| w == b"</atom_table>")
                .expect("atom_table close");
            let table = &payload[start..start + end];
            let counted = table.windows(3).filter(|w| *w == b"<a>").count();
            assert_eq!(
                counted,
                count,
                "{}: segment {idx} atom count",
                short(&root, path)
            );
        }
    }
}

#[test]
fn atom_reference_coverage_matches_documented_facts() {
    // U-AL-1 (§3.3/§3.4): the per-record atom encoding, observed at decode level on the
    // shipped documents. A successful parse already pins every reference in range —
    // `resolve` rejects out-of-range indices with `DocumentError::AtomOutOfRange` — so
    // this test pins the remaining §3.3 facts a byte-exact re-encoder would depend on:
    // - the skeleton: prologue `<?xml version="1.0" encoding="utf-8"?><spdfile
    //   version="0.1">` and epilogue `</spdfile>` + one NUL byte;
    // - atoms 0-3 are `name`, `unit`, `type`, `tag` in all four documents;
    // - every atom is referenced at least once, except atom 3 (`tag`), which no shipped
    //   document references, and atom 1 (`unit`), which both binary segments do not;
    // - the table order is not first-use order: the first five distinct references in
    //   `library.spdc` segment 0 are atoms 28, 0, 4942, 156, 2, so the serialized table
    //   is the only authority for the index-to-text mapping.
    // Coverage is computed from resolved tokens mapped back through the atom table; the
    // uniqueness assertion below makes that mapping sound (a duplicate atom text would
    // leave one index falsely uncovered).
    let Some((root, paths)) = samples() else {
        return;
    };
    let mut tested = 0;
    for path in &paths {
        let where_ = short(&root, path);
        let base = path.file_name().unwrap().to_string_lossy().into_owned();
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap_or_else(|e| panic!("{where_}: {e}"));
        for seg in &file.segments {
            let seg_where = format!("{where_}: segment {}", seg.name);
            assert!(
                seg.payload.starts_with(
                    b"<?xml version=\"1.0\" encoding=\"utf-8\"?><spdfile version=\"0.1\">"
                ),
                "{seg_where}: prologue"
            );
            assert!(
                seg.payload.ends_with(b"</spdfile>\0"),
                "{seg_where}: epilogue"
            );
            let doc = document::parse(&seg.payload).unwrap_or_else(|e| panic!("{seg_where}: {e}"));
            assert_eq!(
                &doc.atoms[..4],
                ["name", "unit", "type", "tag"],
                "{seg_where}: first four atoms (§3.3)"
            );
            // No duplicate atom texts: the shipped tables map every text to exactly one
            // index, which makes the text->index coverage mapping below unambiguous.
            let mut index_of: HashMap<&str, usize> = HashMap::with_capacity(doc.atoms.len());
            for (i, atom) in doc.atoms.iter().enumerate() {
                assert!(
                    index_of.insert(atom.as_str(), i).is_none(),
                    "{seg_where}: duplicate atom text at index {i}: {atom:?}"
                );
            }
            // Document-order walk (name, attribute keys and values, text, children)
            // collecting the atom index of every first occurrence.
            fn collect(
                el: &document::Element,
                index_of: &HashMap<&str, usize>,
                order: &mut Vec<usize>,
                seen: &mut HashSet<usize>,
            ) {
                fn note(
                    token: &str,
                    index_of: &HashMap<&str, usize>,
                    order: &mut Vec<usize>,
                    seen: &mut HashSet<usize>,
                ) {
                    let idx = *index_of
                        .get(token)
                        .unwrap_or_else(|| panic!("resolved token {token:?} is not an atom text"));
                    if seen.insert(idx) {
                        order.push(idx);
                    }
                }
                note(&el.name, index_of, order, seen);
                for (k, v) in &el.attrs {
                    note(k, index_of, order, seen);
                    note(v, index_of, order, seen);
                }
                if !el.text.is_empty() {
                    note(&el.text, index_of, order, seen);
                }
                for ch in &el.children {
                    collect(ch, index_of, order, seen);
                }
            }
            let mut order: Vec<usize> = Vec::new();
            let mut seen: HashSet<usize> = HashSet::new();
            for el in doc.spd.iter().chain(doc.metaspd.iter()) {
                collect(el, &index_of, &mut order, &mut seen);
            }
            // §3.3: every atom referenced at least once, except the documented gaps.
            let unreferenced: Vec<usize> =
                (0..doc.atoms.len()).filter(|i| !seen.contains(i)).collect();
            let expected_unreferenced: &[usize] = match seg.name.as_str() {
                "__spd_index__.xml" => &[3],
                "__spd_binaries__.xml" => &[1, 3],
                other => panic!("{seg_where}: unexpected segment {other}"),
            };
            assert_eq!(
                unreferenced, expected_unreferenced,
                "{seg_where}: unreferenced atoms (§3.3)"
            );
            if base == "library.spdc" && seg.name == "__spd_index__.xml" {
                assert_eq!(
                    &order[..5],
                    [28, 0, 4942, 156, 2],
                    "{seg_where}: first five distinct references (§3.3: table order is \
                     not first-use order)"
                );
            }
        }
        tested += 1;
    }
    if tested == 0 {
        eprintln!("{SAMPLE_DIR_VAR}: no samples found, atom coverage test skipped");
    }
}

#[test]
fn binary_property_values_name_binary_table_entries() {
    // U-AL-4: the `__spd_binaries__.xml` segment is an index, not a payload carrier. Every
    // binary property value (after stripping the leading `#`) must name a `<binary>` entry;
    // every entry is internally consistent — unique name, exactly the `off`/`csize`/`dsize`/
    // `hash` children, `size`/`hash` attributes equal to the `csize`/`hash` children; and
    // the entry sizes sum to far more than the container, proving the image bytes are NOT
    // stored in the `.spdc` (UNCERTAIN.md U-AL-4).
    let Some((root, paths)) = samples() else {
        return;
    };
    // §4 fixture table: (file, binary entries, binary property values).
    let expected: &[(&str, usize, usize)] = &[
        ("library.spdc", 5_774, 3_309),
        ("prism_library.spdc", 321, 338),
    ];
    let mut tested = 0;
    for path in &paths {
        let base = path.file_name().unwrap().to_string_lossy().into_owned();
        let where_ = short(&root, path);
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap();
        let segment = |name: &str| {
            file.segments
                .iter()
                .find(|s| s.name == name)
                .unwrap_or_else(|| panic!("{where_}: no segment named {name}"))
        };
        let table = document::parse(&segment("__spd_binaries__.xml").payload)
            .unwrap_or_else(|e| panic!("{where_}: binaries segment: {e}"));
        let library = document::parse(&segment("__spd_index__.xml").payload)
            .unwrap_or_else(|e| panic!("{where_}: library segment: {e}"));

        // The table: only `<binary>` entries, unique names, attribute/child consistency.
        let mut names: HashSet<String> = HashSet::new();
        let mut entries = 0usize;
        let mut size_sum = 0u64;
        for el in &table.spd {
            assert_eq!(el.name, "binary", "{where_}: unexpected table element");
            entries += 1;
            let name = el
                .attr("name")
                .unwrap_or_else(|| panic!("{where_}: binary entry without a name"));
            assert!(
                names.insert(name.to_string()),
                "{where_}: duplicate binary entry {name}"
            );
            let child = |tag: &str| {
                el.child(tag)
                    .unwrap_or_else(|| panic!("{where_}: {name} without a {tag} child"))
                    .text
                    .clone()
            };
            assert_eq!(
                el.attr("size"),
                Some(child("csize").as_str()),
                "{where_}: {name}: size attribute vs csize child"
            );
            assert_eq!(
                el.attr("hash"),
                Some(child("hash").as_str()),
                "{where_}: {name}: hash attribute vs hash child"
            );
            size_sum += child("csize").parse::<u64>().expect("csize is an integer");
            let mut tags: Vec<&str> = el.children.iter().map(|c| c.name.as_str()).collect();
            tags.sort_unstable();
            assert_eq!(
                tags,
                ["csize", "dsize", "hash", "off"],
                "{where_}: {name}: child elements"
            );
        }
        // The payload cannot fit: the entry sizes sum to far more than the container.
        assert!(
            size_sum > 64 * bytes.len() as u64,
            "{where_}: entry sizes {size_sum} could fit the container {} bytes",
            bytes.len()
        );

        // The library document: every binary-typed value names a table entry.
        let mut values = 0usize;
        let mut missing: Vec<String> = Vec::new();
        fn walk(
            el: &document::Element,
            names: &HashSet<String>,
            values: &mut usize,
            missing: &mut Vec<String>,
        ) {
            if el.attr("type") == Some("binary") {
                *values += 1;
                assert!(
                    el.text.starts_with('#'),
                    "binary property value without the '#' prefix: {:?}",
                    el.text
                );
                let stripped = el.text.strip_prefix('#').unwrap_or(&el.text);
                if !names.contains(stripped) {
                    missing.push(el.text.clone());
                }
            }
            for ch in &el.children {
                walk(ch, names, values, missing);
            }
        }
        for el in &library.spd {
            walk(el, &names, &mut values, &mut missing);
        }
        assert!(
            missing.is_empty(),
            "{where_}: values not in the table: {missing:?}"
        );

        for &(file_name, entry_count, value_count) in expected {
            if file_name == base {
                assert_eq!(entries, entry_count, "{where_}: binary table entries");
                assert_eq!(values, value_count, "{where_}: binary property values");
            }
        }
        tested += 1;
    }
    if tested == 0 {
        eprintln!("{SAMPLE_DIR_VAR}: no samples found, membership test skipped");
    }
}

#[test]
fn shipped_libraries_have_unique_asset_names() {
    // U-AL-28: the native reader enforces uniqueness only for container-index names — a
    // duplicate `<spdentry>` name throws "<name> is a duplicate entry" with the ThrowInfo of
    // every other archive error and fails the whole open (enforced by `spd::parse_index_xml`,
    // so a successful read below already pins TOC-entry uniqueness). No asset-name mechanism
    // exists in the binaries, and the shipped libraries carry no duplicates to collide: this
    // test pins the sample-side fact behind that finding.
    let Some((root, paths)) = samples() else {
        return;
    };
    let mut tested = 0;
    for path in &paths {
        let where_ = short(&root, path);
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap_or_else(|e| panic!("{where_}: {e}"));
        let segment = file
            .segments
            .iter()
            .find(|s| s.name == "__spd_index__.xml")
            .unwrap_or_else(|| panic!("{where_}: no library segment"));
        let library_document = document::parse(&segment.payload).unwrap();
        let (library, _diagnostics) = library_document.to_library();
        assert!(
            library.duplicates().is_empty(),
            "{where_}: duplicate asset names: {:?}",
            library.duplicates()
        );
        tested += 1;
    }
    if tested == 0 {
        eprintln!("{SAMPLE_DIR_VAR}: no samples found, uniqueness test skipped");
    }
}

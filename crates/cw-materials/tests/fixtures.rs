//! Black-box checks against the two shipped SPD libraries.
//!
//! Skipped (early return) when `CW_TEST_SPDC_DIR` is unset; point it at a directory containing
//! `library.spdc` and `prism_library.spdc`.

mod common;

use cw_materials::{checksum, document, spd};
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
fn prism_library_index_vector() {
    // §3.2: the 221-byte compressed index shipped with `prism_library.spdc` and the header
    // checksum recorded for it. It pins the whole algorithm (word order, tail handling,
    // finalization, seed placement) end to end. The index is read back from the shipped
    // file at the header's recorded offset/size and its observable contract — length 221
    // and the recorded checksum — is asserted; the reader's own index verification is the
    // same `slice_at`/`checksum` pair this test pins independently.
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
        let header =
            spd::parse_header(&bytes).unwrap_or_else(|e| panic!("{}: {e}", short(&root, path)));
        let start = header.index_offset as usize;
        let stored = &bytes[start..start + header.index_csize as usize];
        let where_ = short(&root, path);
        assert_eq!(stored.len(), 221, "{where_}: compressed index length");
        assert_eq!(
            checksum::checksum(stored),
            4_164_216_954_690_883_059,
            "{where_}: compressed index checksum"
        );
        tested += 1;
    }
    if tested == 0 {
        eprintln!("{SAMPLE_DIR_VAR}: no prism_library.spdc found, index-vector test skipped");
    }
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
    // The statically linked libz-sys zlib reproduces all three prism streams at level 6;
    // only level 6 matches, other levels differ. (`library.spdc` was written by the
    // product's own deflate, the writer default: see `library_spdc_rewrite_is_byte_identical`.)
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
        let options = spd::WriterOptions {
            compressor: spd::Compressor::Zlib(flate2::Compression::new(6)),
        };
        let ours = spd::write(&write_segments, &options).expect("re-encode prism_library.spdc");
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
    // §3.3/§3.4: the per-record atom encoding, observed at decode level on the shipped
    // documents. A successful parse already pins every reference in range —
    // `resolve` rejects out-of-range indices with `DocumentError::AtomOutOfRange` — so
    // this test pins the remaining §3.3 facts the re-encoder depends on:
    // - the skeleton: prologue `<?xml version="1.0" encoding="utf-8"?><spdfile
    //   version="0.1">` and epilogue `</spdfile>` + one NUL byte;
    // - atoms 0-3 are `name`, `unit`, `type`, `tag` in all four documents;
    // - every atom is referenced at least once, except atom 3 (`tag`), which no shipped
    //   document references, and atom 1 (`unit`), which both binary segments do not;
    // - the table order is not first-use order: the first five distinct references in
    //   `library.spdc` segment 0 are atoms 28, 0, 4942, 156, 2: those tables were loaded
    //   and extended before being written, so the serialized table is the only authority
    //   for the index-to-text mapping.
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
    // §3.6: the `__spd_binaries__.xml` segment is an index, not a payload carrier. Every
    // binary property value (after stripping the leading `#`) must name a `<binary>` entry;
    // every entry is internally consistent — unique name, exactly the `off`/`csize`/`dsize`/
    // `hash` children, `size`/`hash` attributes equal to the `csize`/`hash` children; and
    // the entry sizes sum to far more than the container, proving the image bytes are NOT
    // stored in the `.spdc` (they index the separately packaged original content).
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
    // The reader enforces uniqueness only for container-index names — a duplicate
    // `<spdentry>` name fails the whole open (enforced by `spd::parse_index_xml`, so a
    // successful read below already pins TOC-entry uniqueness). Asset names are not checked
    // for uniqueness, and the shipped libraries carry no duplicates to collide: this test
    // pins that sample-side fact.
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

#[test]
fn protein_library_link_contract_matches_documented_facts() {
    // §5, §2.1: the link contract prism_library.spdc carries toward `ProteinLibrary`, the
    // fixed library name of `library.spdc` (see `cw_materials::content`). This test pins
    // every fact the documents carry:
    // - the four record classes and their counts (741 MaterialAsset / 741 Microfacet /
    //   190 UnifiedBitmap / 148 BumpMap = 1,820 assets);
    // - the 2,208 link values split 1,263 local + 945 cross-library, every local target
    //   resolving, 69 local targets multi-targeted with 184 duplicate references;
    // - every cross-library link naming `ProteinLibrary`, by property:
    //   protein_implementation 344, surface_normal 326, opaque_albedo 275;
    // - the 397/344 MaterialAsset split: 397 records carry swatch+UUID+category+type and
    //   no protein_implementation, 344 carry protein_implementation and none of the four,
    //   no third shape;
    // - all 344 protein_implementation links self-reference: the owner is a MaterialAsset
    //   named `Protein-…`, the target part equals the owner's own name, the target set
    //   equals the `Protein-…` asset-name set exactly, and none of those names exists in
    //   library.spdc; exactly three of them are category-only (`Protein-Hardwood`,
    //   `Protein-MasonryCMU`, `Protein-Stone`, each also carrying `prism_implementation`);
    // - the 601 cross `surface_normal`/`opaque_albedo` targets: 596 name `library.spdc`
    //   UnifiedBitmap assets (323/326 + 273/275), 0 name any prism asset, and the 5
    //   misses are exactly the recorded names, present in neither sample;
    // - library.spdc carries no cross-library link: all 3,447 local link values resolve,
    //   targeting UnifiedBitmap 2,959 / BumpMap 399 / Noise 77 / Tile 12;
    // - the crate diagnostics mirror this: prism yields 945 CrossLibraryLink and 0
    //   UnresolvedLink, library.spdc yields none.
    let Some((root, paths)) = samples() else {
        return;
    };
    let mut prism: Option<(cw_materials::model::Library, Vec<document::Diagnostic>)> = None;
    let mut library: Option<(cw_materials::model::Library, Vec<document::Diagnostic>)> = None;
    for path in &paths {
        let base = path.file_name().unwrap().to_string_lossy().into_owned();
        let where_ = short(&root, path);
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap_or_else(|e| panic!("{where_}: {e}"));
        let segment = file
            .segments
            .iter()
            .find(|s| s.name == "__spd_index__.xml")
            .unwrap_or_else(|| panic!("{where_}: no library segment"));
        let doc = document::parse(&segment.payload).unwrap_or_else(|e| panic!("{where_}: {e}"));
        match base.as_str() {
            "prism_library.spdc" => prism = Some(doc.to_library()),
            "library.spdc" => library = Some(doc.to_library()),
            _ => {}
        }
    }
    let (prism, prism_diags) = prism.expect("prism_library.spdc is required for this test");
    let (library, library_diags) = library.expect("library.spdc is required for this test");
    let where_ = format!(
        "{} + {}",
        short(&root, &paths[0]),
        short(&root, &paths[paths.len() - 1])
    );

    // §5 record table: exactly four classes in prism, with the documented counts.
    let class_counts = prism.class_counts();
    let counts: HashMap<&str, usize> = class_counts
        .iter()
        .map(|(class, count)| (class.as_str(), *count))
        .collect();
    assert_eq!(counts.len(), 4, "{where_}: prism record classes");
    assert_eq!(
        counts["MaterialAsset"], 741,
        "{where_}: MaterialAsset count"
    );
    assert_eq!(counts["Microfacet"], 741, "{where_}: Microfacet count");
    assert_eq!(
        counts["UnifiedBitmap"], 190,
        "{where_}: UnifiedBitmap count"
    );
    assert_eq!(counts["BumpMap"], 148, "{where_}: BumpMap count");
    assert_eq!(prism.assets().len(), 1_820, "{where_}: prism asset count");

    // §2.1 link grammar: local `#<name>` vs cross `<library>#<name>`, split at the first
    // `#` (model::Property::link_target). The prism link profile.
    let prism_names: HashSet<&str> = prism
        .assets()
        .iter()
        .map(|asset| asset.name.as_str())
        .collect();
    let mut local = 0usize;
    let mut local_targets: Vec<&str> = Vec::new();
    let mut unresolved_local: Vec<(&str, &str)> = Vec::new();
    let mut cross_by_property: HashMap<(&str, &str), usize> = HashMap::new();
    let mut microfacet_slots: HashMap<&str, usize> = HashMap::new();
    for asset in prism.assets() {
        for property in &asset.properties {
            let Some((library_part, target)) = property.link_target() else {
                continue;
            };
            if library_part.is_empty() {
                local += 1;
                local_targets.push(target);
                if !prism_names.contains(target) {
                    unresolved_local.push((asset.name.as_str(), target));
                }
                if asset.class == "Microfacet" {
                    *microfacet_slots.entry(property.id.as_str()).or_default() += 1;
                }
            } else {
                *cross_by_property
                    .entry((library_part, property.id.as_str()))
                    .or_default() += 1;
            }
        }
    }
    let cross_total: usize = cross_by_property.values().sum();
    assert_eq!(local, 1_263, "{where_}: prism local links");
    assert_eq!(cross_total, 945, "{where_}: prism cross-library links");
    assert_eq!(local + cross_total, 2_208, "{where_}: prism total links");
    assert!(
        unresolved_local.is_empty(),
        "{where_}: unresolved local links: {unresolved_local:?}"
    );
    // Every cross-library link names ProteinLibrary, and the per-property split matches §5.
    assert!(
        cross_by_property
            .keys()
            .all(|&(library_part, _)| library_part == "ProteinLibrary"),
        "{where_}: cross-library link targets: {cross_by_property:?}"
    );
    assert_eq!(
        cross_by_property[&("ProteinLibrary", "protein_implementation")],
        344,
        "{where_}: protein_implementation cross links"
    );
    assert_eq!(
        cross_by_property[&("ProteinLibrary", "surface_normal")],
        326,
        "{where_}: surface_normal cross links"
    );
    assert_eq!(
        cross_by_property[&("ProteinLibrary", "opaque_albedo")],
        275,
        "{where_}: opaque_albedo cross links"
    );
    // Local targets: 69 multi-targeted names carrying 184 duplicate references.
    let mut target_counts: HashMap<&str, usize> = HashMap::new();
    for target in &local_targets {
        *target_counts.entry(*target).or_default() += 1;
    }
    let multi_targets = target_counts.values().filter(|count| **count > 1).count();
    let duplicate_refs: usize = target_counts
        .values()
        .filter(|count| **count > 1)
        .map(|count| count - 1)
        .sum();
    assert_eq!(multi_targets, 69, "{where_}: multi-targeted local names");
    assert_eq!(duplicate_refs, 184, "{where_}: duplicate local references");
    // The local Microfacet slots (§5): the exact per-property tally.
    let expected_slots: &[(&str, usize)] = &[
        ("surface_normal", 229),
        ("opaque_albedo", 94),
        ("surface_roughness", 77),
        ("surface_cutout", 43),
        ("surface_albedo", 37),
        ("opaque_luminance_modifier", 16),
        ("layered_normal", 9),
        ("surface_rotation", 9),
        ("metal_f0", 4),
        ("layered_rotation", 2),
        ("layered_bottom_f0", 2),
    ];
    assert_eq!(
        microfacet_slots.len(),
        expected_slots.len(),
        "{where_}: Microfacet local slot count: {microfacet_slots:?}"
    );
    for &(id, count) in expected_slots {
        assert_eq!(
            microfacet_slots.get(id).copied(),
            Some(count),
            "{where_}: Microfacet local slot {id}"
        );
    }

    // The 397/344 MaterialAsset split (§5): the four-property records vs the
    // protein_implementation records, with no third shape and no overlap.
    let mut four_only = 0usize;
    let mut protein_only = 0usize;
    let mut other = 0usize;
    for asset in prism.assets() {
        if asset.class != "MaterialAsset" {
            continue;
        }
        let has = |id: &str| asset.all_of(id).next().is_some();
        let four = has("swatch") && has("UUID") && has("category") && has("type");
        let protein = has("protein_implementation");
        if four && !protein {
            four_only += 1;
        } else if protein && !four {
            protein_only += 1;
        } else {
            other += 1;
        }
    }
    assert_eq!(four_only, 397, "{where_}: four-property MaterialAssets");
    assert_eq!(
        protein_only, 344,
        "{where_}: protein_implementation MaterialAssets"
    );
    assert_eq!(other, 0, "{where_}: other MaterialAsset shapes");

    // All 344 protein_implementation links are self-references owned by `Protein-…`
    // MaterialAssets; the target set equals the Protein-… asset-name set exactly; none of
    // the names exists in library.spdc; exactly three records are category-only.
    let library_names: HashSet<&str> = library
        .assets()
        .iter()
        .map(|asset| asset.name.as_str())
        .collect();
    let mut protein_assets: HashSet<&str> = HashSet::new();
    let mut protein_targets: HashSet<&str> = HashSet::new();
    let mut category_only: Vec<&str> = Vec::new();
    for asset in prism.assets() {
        if asset.class != "MaterialAsset" || !asset.name.starts_with("Protein-") {
            continue;
        }
        let asset_name = asset.name.as_str();
        protein_assets.insert(asset_name);
        let links = asset.all_of("protein_implementation").count();
        assert_eq!(
            links, 1,
            "{where_}: {asset_name}: protein_implementation count"
        );
        let (library_part, target) = asset
            .all_of("protein_implementation")
            .next()
            .and_then(|property| property.link_target())
            .expect("protein_implementation is a link");
        assert_eq!(
            library_part, "ProteinLibrary",
            "{where_}: {asset_name}: link library"
        );
        assert_eq!(target, asset_name, "{where_}: {asset_name}: self-reference");
        protein_targets.insert(target);
        if asset.name.split('-').count() < 3 {
            category_only.push(asset_name);
            assert!(
                asset.all_of("prism_implementation").next().is_some(),
                "{where_}: {asset_name}: category-only records carry prism_implementation"
            );
        }
    }
    assert_eq!(
        protein_assets.len(),
        344,
        "{where_}: Protein-… MaterialAssets"
    );
    assert_eq!(
        protein_targets.len(),
        344,
        "{where_}: protein_implementation targets"
    );
    assert_eq!(
        protein_targets, protein_assets,
        "{where_}: target set vs Protein-… asset-name set"
    );
    category_only.sort_unstable();
    assert_eq!(
        category_only,
        ["Protein-Hardwood", "Protein-MasonryCMU", "Protein-Stone"],
        "{where_}: category-only Protein-… records"
    );
    assert!(
        protein_assets
            .iter()
            .all(|name| !library_names.contains(name)),
        "{where_}: Protein-… names must not exist in library.spdc"
    );

    // The 601 cross surface_normal/opaque_albedo targets: 596 name library.spdc
    // UnifiedBitmap assets, 0 name any prism asset, and the 5 misses are exactly the
    // recorded names (present in neither sample).
    let bitmap_names: HashSet<&str> = library
        .assets()
        .iter()
        .filter(|asset| asset.class == "UnifiedBitmap")
        .map(|asset| asset.name.as_str())
        .collect();
    let mut hits = 0usize;
    let mut misses: Vec<(&str, &str)> = Vec::new();
    let mut in_prism = 0usize;
    let mut surface_normal = (0usize, 0usize); // (hits, total)
    let mut opaque_albedo = (0usize, 0usize);
    for asset in prism.assets() {
        for property in &asset.properties {
            if property.id != "surface_normal" && property.id != "opaque_albedo" {
                continue;
            }
            let Some((library_part, target)) = property.link_target() else {
                continue;
            };
            if library_part != "ProteinLibrary" {
                continue;
            }
            let tally = if property.id == "surface_normal" {
                &mut surface_normal
            } else {
                &mut opaque_albedo
            };
            tally.1 += 1;
            if prism_names.contains(target) {
                in_prism += 1;
            }
            if bitmap_names.contains(target) {
                hits += 1;
                tally.0 += 1;
            } else {
                misses.push((property.id.as_str(), target));
            }
        }
    }
    assert_eq!(in_prism, 0, "{where_}: cross targets naming a prism asset");
    assert_eq!(
        hits, 596,
        "{where_}: cross targets naming library.spdc bitmaps"
    );
    assert_eq!(
        surface_normal,
        (323, 326),
        "{where_}: surface_normal overlap"
    );
    assert_eq!(opaque_albedo, (273, 275), "{where_}: opaque_albedo overlap");
    misses.sort_unstable();
    assert_eq!(
        misses,
        [
            ("opaque_albedo", "Hardwood_hardwood_color"),
            ("opaque_albedo", "Stone_stone_color"),
            ("surface_normal", "Hardwood_hardwood_color"),
            ("surface_normal", "MasonryCMU_masonrycmu_pattern_map"),
            ("surface_normal", "Stone_stone_pattern_map"),
        ],
        "{where_}: cross targets missed by every shipped sample"
    );
    let miss_names: HashSet<&str> = misses.iter().map(|(_, name)| *name).collect();
    assert!(
        miss_names
            .iter()
            .all(|name| !prism_names.contains(name) && !library_names.contains(name)),
        "{where_}: missed names must not exist in either sample: {miss_names:?}"
    );

    // library.spdc's own profile: no cross-library link, every local target resolving.
    assert!(
        library_diags.is_empty(),
        "{where_}: library.spdc link diagnostics: {library_diags:?}"
    );
    let library_class: HashMap<&str, &str> = library
        .assets()
        .iter()
        .map(|asset| (asset.name.as_str(), asset.class.as_str()))
        .collect();
    let mut library_links = 0usize;
    let mut target_classes: HashMap<&str, usize> = HashMap::new();
    for asset in library.assets() {
        for property in &asset.properties {
            let Some((library_part, target)) = property.link_target() else {
                continue;
            };
            assert!(
                library_part.is_empty(),
                "{where_}: library.spdc cross-library link {}#{}",
                library_part,
                target
            );
            library_links += 1;
            match library_class.get(target) {
                Some(class) => *target_classes.entry(*class).or_default() += 1,
                None => panic!(
                    "{where_}: unresolved library.spdc link {} -> {target}",
                    asset.name
                ),
            }
        }
    }
    assert_eq!(library_links, 3_447, "{where_}: library.spdc local links");
    let expected_target_classes: &[(&str, usize)] = &[
        ("UnifiedBitmap", 2_959),
        ("BumpMap", 399),
        ("Noise", 77),
        ("Tile", 12),
    ];
    assert_eq!(
        target_classes.len(),
        expected_target_classes.len(),
        "{where_}: library.spdc target classes: {target_classes:?}"
    );
    for &(class, count) in expected_target_classes {
        assert_eq!(
            target_classes.get(class).copied(),
            Some(count),
            "{where_}: library.spdc targets of class {class}"
        );
    }

    // The crate diagnostics mirror the raw profile: every prefixed link yields an
    // informational CrossLibraryLink (never an error), and every missing local target
    // would yield UnresolvedLink — prism carries 945 + 0, library.spdc 0 + 0.
    let prism_cross = prism_diags
        .iter()
        .filter(|diagnostic| matches!(diagnostic, document::Diagnostic::CrossLibraryLink { .. }))
        .count();
    let prism_unresolved = prism_diags
        .iter()
        .filter(|diagnostic| matches!(diagnostic, document::Diagnostic::UnresolvedLink { .. }))
        .count();
    assert_eq!(prism_cross, 945, "{where_}: CrossLibraryLink diagnostics");
    assert_eq!(prism_unresolved, 0, "{where_}: UnresolvedLink diagnostics");
    assert!(
        prism_diags.iter().all(|diagnostic| matches!(
            diagnostic,
            document::Diagnostic::CrossLibraryLink { library, .. } if library == "ProteinLibrary"
        )),
        "{where_}: diagnostic link libraries: {prism_diags:?}"
    );
}

#[test]
fn interior_model_values_match_documented_facts() {
    // §6: interior_model 4 is the wood lobe set — the valid stored domain is exactly 0..5
    // (anything else: a diagnostic), and 4 selects the `wood_*` parameter set. The
    // sample-side facts this test pins:
    // - library.spdc stores 603 interior_model values, {0: 417, 1: 104, 2: 20, 3: 38,
    //   5: 24}; prism_library.spdc stores 741, {0: 594, 1: 97, 2: 16, 3: 34};
    // - every stored value is an integer within 0..=5 — the renderer's valid domain — and
    //   no record stores 4, so no shipped sample uses the wood lobe set;
    // - no property id starts with `wood_` in either library (the Hardwood records carry
    //   `hardwood_*`, an unrelated texture family);
    // - the single PrismWood record (library.spdc) is the template stub: exactly
    //   category/keyword/version/revision with keyword "materials;wood" and no
    //   interior_model; prism_library.spdc has no PrismWood record.
    let Some((root, paths)) = samples() else {
        return;
    };
    let mut library: Option<(cw_materials::model::Library, String)> = None;
    let mut prism: Option<(cw_materials::model::Library, String)> = None;
    for path in &paths {
        let base = path.file_name().unwrap().to_string_lossy().into_owned();
        let where_ = short(&root, path);
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap_or_else(|e| panic!("{where_}: {e}"));
        let segment = file
            .segments
            .iter()
            .find(|s| s.name == "__spd_index__.xml")
            .unwrap_or_else(|| panic!("{where_}: no library segment"));
        let doc = document::parse(&segment.payload).unwrap_or_else(|e| panic!("{where_}: {e}"));
        let (lib, _diags) = doc.to_library();
        match base.as_str() {
            "prism_library.spdc" => prism = Some((lib, where_)),
            "library.spdc" => library = Some((lib, where_)),
            _ => {}
        }
    }
    let (library, lib_where) = library.expect("library.spdc is required for this test");
    let (prism, prism_where) = prism.expect("prism_library.spdc is required for this test");

    /// Interior_model distribution over the renderer domain 0..5, plus the two invariants
    /// the domain check enforces: every value integer and in-domain, no `wood_*` property.
    fn profile(lib: &cw_materials::model::Library, where_: &str) -> [usize; 6] {
        let mut counts = [0usize; 6];
        for asset in lib.assets() {
            let asset_name = asset.name.as_str();
            for property in asset.all_of("interior_model") {
                let value = property.as_f64().unwrap_or_else(|| {
                    panic!(
                        "{where_}: {asset_name}: interior_model is not numeric: {:?}",
                        property.value
                    )
                });
                assert!(
                    value.fract() == 0.0,
                    "{where_}: {asset_name}: interior_model is not an integer: {value}"
                );
                let model = value as i64;
                assert!(
                    (0..=5).contains(&model),
                    "{where_}: {asset_name}: interior_model {model} is outside the renderer domain 0..5"
                );
                counts[model as usize] += 1;
            }
            for property in &asset.properties {
                assert!(
                    !property.id.starts_with("wood_"),
                    "{where_}: {asset_name}: {} carries a wood_* lobe property",
                    property.id
                );
            }
        }
        counts
    }

    // §6 distributions: exact, index 4 (wood) zero in both.
    let lib_counts = profile(&library, &lib_where);
    assert_eq!(
        lib_counts,
        [417, 104, 20, 38, 0, 24],
        "{lib_where}: interior_model distribution"
    );
    assert_eq!(
        lib_counts.iter().sum::<usize>(),
        603,
        "{lib_where}: interior_model total"
    );
    let prism_counts = profile(&prism, &prism_where);
    assert_eq!(
        prism_counts,
        [594, 97, 16, 34, 0, 0],
        "{prism_where}: interior_model distribution"
    );
    assert_eq!(
        prism_counts.iter().sum::<usize>(),
        741,
        "{prism_where}: interior_model total"
    );

    // §3.5/§6: the only PrismWood record is the template stub; prism has none.
    let woods: Vec<&cw_materials::model::Asset> = library
        .assets()
        .iter()
        .filter(|asset| asset.class == "PrismWood")
        .collect();
    assert_eq!(woods.len(), 1, "{lib_where}: PrismWood record count");
    let wood = woods[0];
    assert!(
        wood.is_template(),
        "{lib_where}: the PrismWood record must be the class template"
    );
    assert_eq!(
        wood.properties.len(),
        cw_materials::schema::TEMPLATE_PROPERTIES.len(),
        "{lib_where}: PrismWood template property count"
    );
    for property in &wood.properties {
        assert!(
            cw_materials::schema::TEMPLATE_PROPERTIES.contains(&property.id.as_str()),
            "{lib_where}: the PrismWood template carries non-template property {}",
            property.id
        );
    }
    let keyword = wood
        .get("keyword")
        .unwrap_or_else(|| panic!("{lib_where}: PrismWood has no keyword"));
    assert_eq!(
        keyword.value, "materials;wood",
        "{lib_where}: PrismWood keyword"
    );
    assert!(
        wood.get("interior_model").is_none(),
        "{lib_where}: the PrismWood template must not carry interior_model"
    );
    assert!(
        prism
            .assets()
            .iter()
            .all(|asset| asset.class != "PrismWood"),
        "{prism_where}: prism_library.spdc must have no PrismWood record"
    );
}

#[test]
fn library_spdc_rewrite_is_byte_identical() {
    // The default SPD deflate (greedy parsing, 128 probes, `78 01` header) is the
    // writer default; a default rewrite of library.spdc — both data segments and the index
    // — is byte-identical to the shipped file.
    let Some((root, paths)) = samples() else {
        return;
    };
    let mut found = false;
    for path in &paths {
        if path.file_name().unwrap() != "library.spdc" {
            continue;
        }
        found = true;
        let where_ = short(&root, path);
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap();
        for seg in &file.segments {
            assert_eq!(
                seg.stored[..2],
                [0x78, 0x01],
                "{where_}: {} header",
                seg.name
            );
            assert_eq!(
                spd::Compressor::Product.compress(&seg.payload),
                seg.stored,
                "{where_}: {} stream",
                seg.name
            );
        }
        let write_segments: Vec<spd::WriteSegment<'_>> = file
            .segments
            .iter()
            .map(|s| spd::WriteSegment {
                name: &s.name,
                payload: &s.payload,
                compress: s.dsize != 0,
            })
            .collect();
        let ours = spd::write(&write_segments, &spd::WriterOptions::default()).unwrap();
        assert_eq!(ours.len(), bytes.len(), "{where_}: rewrite length");
        assert!(ours == bytes, "{where_}: byte-identical rewrite");
    }
    assert!(
        found,
        "{SAMPLE_DIR_VAR} is set but library.spdc is not among the samples: {paths:?}"
    );
}

#[test]
fn shipped_segments_re_encode_byte_for_byte() {
    // Every atom document of both libraries, parsed and written back through the atom
    // writer with its own table, reproduces the inflated segment exactly (trailing NUL
    // included), and the shipped container versions are all 0x00010000.
    let Some((root, paths)) = samples() else {
        return;
    };
    let mut segments = 0;
    for path in &paths {
        let where_ = short(&root, path);
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap();
        assert_eq!(
            file.header.version, 0x0001_0000,
            "{where_}: container version"
        );
        for seg in &file.segments {
            let doc = document::parse(&seg.payload)
                .unwrap_or_else(|e| panic!("{where_}: {}: {e}", seg.name));
            let ours = doc.encode();
            assert_eq!(
                ours.len(),
                seg.payload.len(),
                "{where_}: {} length",
                seg.name
            );
            assert!(ours == seg.payload, "{where_}: {} re-encodes", seg.name);
            segments += 1;
        }
    }
    eprintln!("{SAMPLE_DIR_VAR}: {segments} segments re-encoded");
}

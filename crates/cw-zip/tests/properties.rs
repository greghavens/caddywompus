//! Round-trip invariants over generated archives.

use std::collections::BTreeMap;
use std::io::Cursor;

use cw_zip::{
    ArchiveBuilder, Deflater, DosDateTime, Inflater, SeekArchive, WriterOptions, ZipArchive,
    ZipWriter, member_order, method_for_size,
};
use proptest::prelude::*;

fn component() -> impl Strategy<Value = String> {
    "[A-Za-z0-9_\\[\\]-][A-Za-z0-9_.\\[\\]-]{0,11}"
}

fn data() -> impl Strategy<Value = Vec<u8>> {
    prop_oneof![
        prop::collection::vec(any::<u8>(), 0..8),
        prop::collection::vec(any::<u8>(), 0..3000),
        (prop::collection::vec(any::<u8>(), 1..16), 0usize..400)
            .prop_map(|(unit, n)| unit.repeat(n)),
    ]
}

/// Paths of one to three components, each a folder or a file.
fn members() -> impl Strategy<Value = BTreeMap<String, Option<Vec<u8>>>> {
    prop::collection::btree_map(
        (prop::collection::vec(component(), 1..4), any::<bool>()).prop_map(|(parts, dir)| {
            let mut path = parts.join("/");
            if dir {
                path.push('/');
            }
            path
        }),
        data(),
        0..24,
    )
    .prop_map(|m| {
        m.into_iter()
            .map(|(path, data)| {
                let data = (!path.ends_with('/')).then_some(data);
                (path, data)
            })
            .collect()
    })
}

fn options() -> impl Strategy<Value = WriterOptions> {
    (
        1980u16..=2107,
        1u8..=12,
        1u8..=28,
        0u8..24,
        0u8..60,
        0u8..60,
        prop_oneof![Just(0u16), Just(0x0800u16)],
    )
        .prop_map(|(y, mo, d, h, mi, s, flags)| WriterOptions {
            modified: DosDateTime::new(y, mo, d, h, mi, s).unwrap(),
            flags,
            ..WriterOptions::default()
        })
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn build_read_rewrite_round_trip(members in members(), options in options()) {
        let mut builder = ArchiveBuilder::new();
        for (name, data) in &members {
            match data {
                Some(data) => builder.add_file(name, data).unwrap(),
                None => builder.add_folder(name).unwrap(),
            }
        }
        let bytes = builder.to_vec(options).unwrap();
        let archive = ZipArchive::new(&bytes).unwrap();
        prop_assert_eq!(archive.len(), builder.len());

        // Every member comes back with its data, method and the archive's options.
        let mut inflater = Inflater::new();
        let mut out = Vec::new();
        for e in archive.entries() {
            let name = e.name().unwrap();
            prop_assert_eq!(e.modified(), options.modified);
            prop_assert_eq!(e.flags(), options.flags);
            if e.is_dir() {
                prop_assert!(e.size() == 0 && e.compressed_size() == 0);
            } else {
                out.clear();
                archive.read_into(e, &mut inflater, &mut out).unwrap();
                prop_assert_eq!(Some(&out), members[name].as_ref());
                prop_assert_eq!(e.method(), Some(method_for_size(e.size())));
            }
        }
        for (name, data) in &members {
            prop_assert!(archive.by_name(name).is_some());
            if let Some(data) = data {
                prop_assert_eq!(&*archive.read(archive.by_name(name).unwrap()).unwrap(), &data[..]);
            }
        }

        // The written order is already Fusion's order.
        let names: Vec<&str> = archive.entries().iter().map(|e| e.name().unwrap()).collect();
        prop_assert_eq!(member_order(&names), (0..names.len()).collect::<Vec<_>>());

        // Rewriting what was read gives the same bytes.
        let mut w = ZipWriter::new(Vec::new(), options);
        for e in archive.entries() {
            let name = e.name().unwrap();
            if e.is_dir() {
                w.add_directory(name).unwrap();
            } else {
                w.add_file(name, &archive.read(e).unwrap()).unwrap();
            }
        }
        prop_assert_eq!(w.finish().unwrap(), bytes.clone());

        // The seekable reader sees the same entries and data.
        let mut seek = SeekArchive::new(Cursor::new(&bytes)).unwrap();
        for (i, e) in archive.entries().iter().enumerate() {
            prop_assert_eq!(seek.entry(i), *e);
            out.clear();
            seek.read_into(i, &mut out).unwrap();
            prop_assert_eq!(&out[..], &*archive.read(e).unwrap());
        }
    }

    #[test]
    fn deflate_inflate_round_trip(input in data()) {
        let mut packed = Vec::new();
        Deflater::new().compress_into(&input, &mut packed).unwrap();
        let mut back = Vec::new();
        Inflater::new().inflate_into(&packed, input.len(), &mut back).unwrap();
        prop_assert_eq!(back, input);
    }

    #[test]
    fn member_order_is_a_stable_permutation(names in prop::collection::vec(
        (prop::collection::vec(component(), 1..4), any::<bool>()).prop_map(|(p, dir)| {
            let mut s = p.join("/");
            if dir { s.push('/'); }
            s
        }), 0..30)) {
        let order = member_order(&names);
        let mut sorted = order.clone();
        sorted.sort_unstable();
        prop_assert_eq!(sorted, (0..names.len()).collect::<Vec<_>>());
        // Once every folder has its own entry where it is first needed (as Fusion writes it),
        // applying the order twice changes nothing.
        let mut complete: Vec<String> = Vec::new();
        for name in &names {
            let body = name.strip_suffix('/').unwrap_or(name);
            for (i, _) in body.match_indices('/') {
                if !complete.iter().any(|n| *n == name[..=i]) {
                    complete.push(name[..=i].to_owned());
                }
            }
            complete.push(name.clone());
        }
        let order = member_order(&complete);
        let reordered: Vec<&String> = order.iter().map(|&i| &complete[i]).collect();
        prop_assert_eq!(member_order(&reordered), (0..complete.len()).collect::<Vec<_>>());
    }

    #[test]
    fn dos_date_time_fields_round_trip(
        y in 1980u16..=2107, mo in 1u8..=12, d in 1u8..=28,
        h in 0u8..24, mi in 0u8..60, s in 0u8..60,
    ) {
        let t = DosDateTime::new(y, mo, d, h, mi, s).unwrap();
        prop_assert_eq!(
            (t.year(), t.month(), t.day(), t.hour(), t.minute(), t.second()),
            (y, mo, d, h, mi, s - s % 2)
        );
    }
}

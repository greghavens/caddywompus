//! Black-box tests over the binary body members of sample design archives saved by Fusion
//! (see `common/mod.rs`).

mod common;

use std::collections::BTreeMap;

use common::{Member, for_each_member};
use cw_sab::header::{FUSION_PRODUCT_ID, FUSION_RESABS, FUSION_RESNOR};
use cw_sab::{Format, Item, SabFile, Section, Token, Tokenizer, Writer};

/// Rewrites `file` item by item, decoding and re-encoding every token of every record.
fn rewrite_by_records(file: &SabFile<'_>) -> Vec<u8> {
    let magic = file.header().magic;
    let mut w = Writer::for_header(file.header()).unwrap();
    for item in file.items() {
        match item.unwrap() {
            Item::Record(r) => {
                let fields = r.fields().map(Result::unwrap);
                w.record(r.type_name().parts(), fields).unwrap();
            }
            Item::Marker(m, _) => w.marker(m, magic).unwrap(),
            Item::End(_) => w.end_marker(magic).unwrap(),
        }
    }
    w.into_inner()
}

/// Rewrites `file` item by item, copying record bytes.
fn rewrite_by_items(file: &SabFile<'_>) -> Vec<u8> {
    let magic = file.header().magic;
    let mut w = Writer::for_header(file.header()).unwrap();
    for item in file.items() {
        w.item(&item.unwrap(), magic).unwrap();
    }
    w.into_inner()
}

fn tag_name(token: &Token<'_>) -> &'static str {
    match token {
        Token::Int(_) => "int",
        Token::Float(_) => "float",
        Token::Double(_) => "double",
        Token::Str(_) => "string",
        Token::Bool(true) => "true",
        Token::Bool(false) => "false",
        Token::Pointer(_) => "pointer",
        Token::Ident(_) => "identifier",
        Token::SubIdent(_) => "sub-identifier",
        Token::SubtypeOpen => "subtype open",
        Token::SubtypeClose => "subtype close",
        Token::EndRecord => "end of record",
        Token::Position(_) => "position",
        Token::Vector(_) => "vector",
        Token::Enum(_) => "enumeration",
    }
}

#[derive(Default)]
struct Totals {
    members: usize,
    history_members: usize,
    identical_tokens: usize,
    identical_items: usize,
    identical_records: usize,
    records: usize,
    history_records: usize,
    tokens: usize,
    tags: BTreeMap<&'static str, usize>,
    names: BTreeMap<String, usize>,
}

fn check_member(m: &Member, totals: &mut Totals) {
    let data = &m.data[..];
    let file = SabFile::parse(data).unwrap_or_else(|e| panic!("{}: {e}", m.name));
    let h = file.header();
    // The recovered corpus is kernel 229.10 throughout; revision-1 facts hold only there.
    let recovered_kernel = h
        .kernel_version
        .as_str()
        .unwrap_or("")
        .starts_with("ASM 229.10.");
    totals.members += 1;
    totals.history_members += usize::from(m.history);

    // Lossless round trips at three levels.
    totals.identical_tokens += usize::from(file.to_vec().unwrap() == data);
    totals.identical_items += usize::from(rewrite_by_items(&file) == data);
    totals.identical_records += usize::from(rewrite_by_records(&file) == data);

    // Header facts checked against the recovered corpus.
    assert!(
        matches!(h.format(), Format::LE4 | Format::LE8),
        "{}: {:?}",
        m.name,
        h.magic
    );
    assert_eq!(h.has_history(), m.history, "{}: history flag", m.name);
    assert_eq!(
        file.has_history_section(),
        m.history,
        "{}: history section",
        m.name
    );
    // Ground truth (every recovered member, kernel 229.10): revision 1. The writer stores the
    // writing kernel's save file-format version in flags bits 1-7, so the value tracks the
    // writing kernel rather than a fixed constant (the write-site sequencing, flags
    // construction and field placement are in the registry); the reader's use of it is
    // registry-recorded.
    // Scoped to the recovered kernel: a valid member from another kernel may carry another
    // revision without failing the lossless round trip.
    if recovered_kernel {
        assert_eq!(h.format_revision(), 1, "{}", m.name);
    }
    assert_eq!(h.record_count, 0, "{}", m.name);
    assert_eq!(
        h.product_id.bytes,
        FUSION_PRODUCT_ID.as_bytes(),
        "{}",
        m.name
    );
    assert_eq!(h.resabs, FUSION_RESABS, "{}", m.name);
    assert_eq!(h.resnor, FUSION_RESNOR, "{}", m.name);
    // Ground truth (kernel 229.10): the recovered history bodies (.smbh) store 100.0 and the
    // recovered ordinary bodies (.smb) store 10.0. Registry-backed relationships (the native
    // save-path sites are recorded in the registry): history bodies store the writing kernel's
    // minor version × 10.0 and ordinary bodies 10.0.
    // `history_units`'s rule (`227.2.x`→20.0, else→30.0) gives 30.0 for this kernel and is
    // not the stored contract.
    // Scoped to the recovered kernel: a valid member from another kernel may store another
    // units value without failing the lossless round trip.
    if recovered_kernel {
        let units = if m.history {
            let version = h.kernel_version.as_str().unwrap_or("");
            let minor = version
                .split(' ')
                .nth(1)
                .and_then(|v| v.split('.').nth(1))
                .and_then(|part| part.parse::<f64>().ok())
                .unwrap_or(0.0);
            minor * 10.0
        } else {
            10.0
        };
        assert_eq!(h.units, units, "{}", m.name);
    }
    // full_version folds the revision in, so it carries the same kernel scope.
    if recovered_kernel {
        assert_eq!(h.full_version(), h.version * 100 + 1);
    }

    // The first record is `asmheader` with the bare kernel version.
    let first = file.records().next().unwrap();
    assert!(first.type_name().is("asmheader"), "{}", m.name);
    let fields: Vec<_> = first.fields().map(Result::unwrap).collect();
    let kernel = h.kernel_version.as_str().unwrap();
    let bare = kernel
        .strip_prefix("ASM ")
        .and_then(|k| k.rsplit_once(' '))
        .unwrap()
        .0;
    assert_eq!(
        fields,
        [Token::Pointer(-1), Token::Int(-1), Token::Str(bare.into())],
        "{}",
        m.name
    );

    // Records: subtype blocks balance, and pointers in entity records stay inside the entity
    // index space.
    for r in file.records() {
        let mut depth = 0i32;
        for token in r.fields() {
            match token.unwrap() {
                Token::SubtypeOpen => depth += 1,
                Token::SubtypeClose => {
                    depth -= 1;
                    assert!(depth >= 0, "{}: record {}", m.name, r.index);
                }
                Token::Pointer(p) if r.section == Section::Entities => {
                    assert!(
                        (-1..file.entity_record_count() as i64).contains(&p),
                        "{}: record {} points to {p}",
                        m.name,
                        r.index
                    );
                }
                _ => {}
            }
        }
        assert_eq!(depth, 0, "{}: record {}", m.name, r.index);
        *totals.names.entry(r.type_name().to_string()).or_default() += 1;
    }
    totals.records += file.entity_record_count() + file.history_record_count();
    totals.history_records += file.history_record_count();

    // Token counts, header tokens included.
    let mut t = Tokenizer::at(data, 15 + 4 * usize::from(h.format().width()), h.format());
    for token in &mut t {
        let token = token.unwrap();
        totals.tokens += 1;
        *totals.tags.entry(tag_name(&token)).or_default() += 1;
    }
    assert!(t.is_empty());
}

#[test]
fn every_member_round_trips_losslessly() {
    let mut totals = Totals::default();
    let Some(archives) = for_each_member(|m| check_member(m, &mut totals)) else {
        return;
    };
    eprintln!(
        "{archives} archives, {} members ({} .smb, {} .smbh)",
        totals.members,
        totals.members - totals.history_members,
        totals.history_members
    );
    eprintln!(
        "identical bytes: tokens {}/{n}, items {}/{n}, records {}/{n}",
        totals.identical_tokens,
        totals.identical_items,
        totals.identical_records,
        n = totals.members
    );
    eprintln!(
        "{} records ({} history), {} tokens",
        totals.records, totals.history_records, totals.tokens
    );
    for (tag, n) in &totals.tags {
        eprintln!("  {tag}: {n}");
    }
    let mut names: Vec<_> = totals.names.iter().collect();
    names.sort_by(|a, b| b.1.cmp(a.1).then(a.0.cmp(b.0)));
    for (name, n) in names {
        eprintln!("  record {name}: {n}");
    }
    assert!(totals.members > 0, "no binary body members found");
    assert_eq!(totals.identical_tokens, totals.members);
    assert_eq!(totals.identical_items, totals.members);
    assert_eq!(totals.identical_records, totals.members);
}

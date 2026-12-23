//! Migration checked against documents re-saved by the reference build.
//!
//! `CW_TEST_F3D_DIR` holds the re-saved documents, named `<name>_saved.f3d`, and
//! `CW_TEST_F3D_ORIGINALS_DIR` the documents they were saved from, named `<name>.f3d`. Every
//! record found in both whose type was stored at an older version is migrated with
//! [`migrate_design`] and compared, member by member, with the re-saved record.
//!
//! Some members are set by work done after the whole document has loaded (new objects, the
//! assembly-tracking and browser segments) or by the session that saved it (the view, the
//! document's name); [`AFTER_LOAD`], [`SESSION`] and [`MODEL`] list them. The test fails when any
//! other member differs, and also when a listed member no longer differs, so the list only
//! ever shrinks.

mod common;

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::PathBuf;

use cw_f3d::asset_migrate::migrate_design;
use cw_f3d::document::F3dDocument;
use cw_f3d::members::schema;

const ORIGINALS_VAR: &str = "CW_TEST_F3D_ORIGINALS_DIR";

/// Members set by the session that saved the reference documents, not by migration: the
/// projection of the camera it saved with and the name of the document it saved as.
const SESSION: &[(&str, usize)] = &[
    // document settings: the projection of the view the document was saved from
    ("23FD63FB-4EBE-4c85-A42B-5D9809AA3499", 11),
    // component: the name of the document it was saved as
    ("EAF14CD0-75FD-4770-9C01-ABF1A66C2BCA", 11),
];

/// Members set by migrations that need the design model (geometry, parameter evaluation),
/// which the design crate carries out.
const MODEL: &[(&str, usize)] = &[
    // thread: the length parameter its migrator creates
    ("584D9526-EF22-4F6F-9FE1-5FCF1F3CE575", 16),
    // thread: the offset parameter its migrator creates
    ("584D9526-EF22-4F6F-9FE1-5FCF1F3CE575", 17),
    // feature id manager: the entity ids of the objects created
    ("5D89B935-3F04-4CAB-81F5-E7B309E7E13F", 0),
    // angular sketch dimension: recomputed by its migrator
    ("6EEAFDE5-59C4-424D-8EBE-77CDBC562017", 0),
    // parameter table: the numbering of the parameters created
    ("B0556F58-EE09-46A7-B18F-E296F48E5B13", 3),
];

/// Members, by type id and position in the registered member set, set after the whole document
/// has loaded by migrations not yet carried out here: the objects they create.
const AFTER_LOAD: &[(&str, usize)] = &[
    // construction geometry: the custom group that now holds it
    ("1E5F6CE7-7544-4DE1-8C7B-6BACF6DC8E40", 1),
    // component instances: their assembly-tracking instances
    ("21F379C8-CAFD-4985-B461-767673A4C502", 0),
    // document settings: the annotation settings object created for it
    ("23FD63FB-4EBE-4c85-A42B-5D9809AA3499", 32),
    // document settings: the named lights object created for it
    ("23FD63FB-4EBE-4c85-A42B-5D9809AA3499", 34),
    // sketch: the custom group that now holds it
    ("37AD519C-AFB3-4CE2-9E6D-E3269FC6CDB9", 4),
    // component: the sketch custom groups created for it
    ("42054630-20A0-40E1-B969-CFE9E742F5C9", 0),
    // component: the construction custom groups created for it
    ("42054630-20A0-40E1-B969-CFE9E742F5C9", 1),
    // sketches: the groups added to them
    ("5275CBA4-3D7D-40DC-A651-1DFF3FC8AFBF", 0),
    // sketches: their custom groups
    ("5275CBA4-3D7D-40DC-A651-1DFF3FC8AFBF", 4),
    // occurrence: its path moved to assembly tracking
    ("549FBB80-B890-473E-A5C0-415D3D9BF4E6", 2),
    // groups: the objects created and added to them
    ("834C9DEF-4C39-4587-A08D-A5BD1267B7B4", 0),
    // construction geometries: the groups added to them
    ("A8635B5F-1E2C-45FD-8BA9-0173B0FEB75E", 0),
    // construction geometries: their custom groups
    ("A8635B5F-1E2C-45FD-8BA9-0173B0FEB75E", 7),
    // component instance: its assembly-tracking instance
    ("D4CBC599-0FFB-4d32-BF14-A7F0AFA25013", 6),
    // design component: the annotations object created for it
    ("E03784ED-5E19-4E14-B9F2-3B07017018CD", 12),
    // design component: the arrangements container created for it
    ("E03784ED-5E19-4E14-B9F2-3B07017018CD", 15),
    // component: its assembly-tracking component
    ("EAF14CD0-75FD-4770-9C01-ABF1A66C2BCA", 7),
];

fn pairs() -> Vec<(PathBuf, PathBuf)> {
    let (_, saved) = common::samples();
    let Some(originals) = std::env::var_os(ORIGINALS_VAR) else {
        panic!("{ORIGINALS_VAR} is not set: the migration test needs the original documents");
    };
    let originals = PathBuf::from(originals);
    let out: Vec<_> = saved
        .into_iter()
        .filter_map(|s| {
            let stem = s.file_stem()?.to_str()?.strip_suffix("_saved")?.to_owned();
            let o = originals.join(format!("{stem}.f3d"));
            o.exists().then_some((o, s))
        })
        .collect();
    assert!(
        !out.is_empty(),
        "no re-saved document has its original in {ORIGINALS_VAR}"
    );
    out
}

#[test]
fn migrated_records_match_the_reference_resave() {
    let pairs = pairs();
    // (type id, member position) -> (equal, different)
    let mut stats: BTreeMap<(String, usize), (usize, usize)> = BTreeMap::new();
    let mut failures = Vec::new();
    let mut parts = 0usize;
    for (original, saved) in &pairs {
        let (od, sd) = (fs::read(original).unwrap(), fs::read(saved).unwrap());
        let (o, s) = (
            F3dDocument::open(&od).unwrap(),
            F3dDocument::open(&sd).unwrap(),
        );
        let (osa, ssa) = (o.design_sub_asset().unwrap(), s.design_sub_asset().unwrap());
        let orev = osa.manifest().unwrap().format_constant;
        let srev = ssa.manifest().unwrap().format_constant;
        let (odz, sdz) = (osa.design().unwrap(), ssa.design().unwrap());
        let migrated = match migrate_design(odz, orev) {
            Ok(m) => m,
            Err(e) => {
                failures.push(format!("{}: {e}", original.display()));
                continue;
            }
        };
        for r in odz.records() {
            let Some(sr) = sdz.record_by_id(r.id()) else {
                continue;
            };
            let ot = odz.decode_record(&r, orev).unwrap();
            let st = sdz.decode_record(&sr, srev).unwrap();
            let mut oparts: Vec<_> = ot.parts.iter().collect();
            oparts.extend(ot.section.iter().flat_map(|(_, _, p)| p.iter()));
            let mut sparts: Vec<_> = st.parts.iter().collect();
            sparts.extend(st.section.iter().flat_map(|(_, _, p)| p.iter()));
            for op in oparts {
                let oe = &odz.types()[op.type_index as usize];
                let Some(sp) = sparts
                    .iter()
                    .find(|p| sdz.types()[p.type_index as usize].id.as_bytes() == oe.id.as_bytes())
                else {
                    continue;
                };
                let to = sdz.types()[sp.type_index as usize].version;
                if oe.version == to {
                    continue;
                }
                let id = String::from_utf8_lossy(oe.id.as_bytes()).into_owned();
                parts += 1;
                let Some(m) = migrated.get(&r.id()).and_then(|m| m.part(&id)) else {
                    failures.push(format!("{id} v{}: not migrated", oe.version));
                    continue;
                };
                assert!(schema(id.as_bytes()).is_some());
                for (i, (ours, theirs)) in m.values.iter().zip(&sp.values).enumerate() {
                    let e = stats.entry((id.clone(), i)).or_default();
                    if ours == theirs {
                        e.0 += 1;
                    } else {
                        e.1 += 1;
                    }
                }
            }
        }
    }
    let differing: BTreeSet<(String, usize)> = stats
        .iter()
        .filter(|(_, (_, bad))| *bad > 0)
        .map(|(k, _)| k.clone())
        .collect();
    let listed: BTreeSet<(String, usize)> = AFTER_LOAD
        .iter()
        .chain(SESSION)
        .chain(MODEL)
        .map(|(t, i)| ((*t).to_owned(), *i))
        .collect();
    for k in differing.difference(&listed) {
        let (ok, bad) = stats[k];
        failures.push(format!(
            "{} member {} differs in {bad} of {}",
            k.0,
            k.1,
            ok + bad
        ));
    }
    for k in listed.difference(&differing) {
        failures.push(format!(
            "{} member {} now matches: remove it from AFTER_LOAD",
            k.0, k.1
        ));
    }
    for f in &failures {
        eprintln!("  {f}");
    }
    eprintln!("{} documents, {parts} migrated type parts", pairs.len());
    assert!(failures.is_empty(), "{} migration failures", failures.len());
}

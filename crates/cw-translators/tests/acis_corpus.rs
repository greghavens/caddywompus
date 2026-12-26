//! Reads every binary body (`.smb`, `.smbh`) of the sample design archives with the ACIS
//! reader and builds the bodies.
//!
//! The archives are never part of the repository: set `CW_TEST_F3D_DIR` to a directory
//! holding `.f3d` files (searched recursively). The test fails when the variable is unset,
//! so that a missing corpus never reads as a pass.
//!
//! Every body must either build, or be refused because it holds a record kind the
//! reader does not support; any other failure (a malformed stream, a supported body that
//! does not build) fails the test. The counts, and the refused record kinds, are printed.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use cw_translators::error::ErrorKind;
use cw_translators::formats::acis;

const SAMPLE_DIR_VAR: &str = "CW_TEST_F3D_DIR";

fn samples() -> Vec<PathBuf> {
    let Some(root) = std::env::var_os(SAMPLE_DIR_VAR) else {
        panic!(
            "{SAMPLE_DIR_VAR} is not set: the corpus test cannot run without the sample .f3d files"
        );
    };
    let root = PathBuf::from(root);
    let root = if root.exists() {
        root
    } else {
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../..")
            .join(root)
    };
    let mut found = Vec::new();
    collect(&root, &mut found);
    found.sort();
    assert!(!found.is_empty(), "{SAMPLE_DIR_VAR} holds no .f3d files");
    found
}

fn collect(dir: &Path, out: &mut Vec<PathBuf>) {
    for entry in fs::read_dir(dir).unwrap_or_else(|e| panic!("cannot list {}: {e}", dir.display()))
    {
        let path = entry.expect("directory entry").path();
        if path.is_dir() {
            collect(&path, out);
        } else if path
            .extension()
            .is_some_and(|x| x.eq_ignore_ascii_case("f3d"))
        {
            out.push(path);
        }
    }
}

#[test]
fn corpus_bodies_build() {
    let mut streams = 0usize;
    let mut bodies = 0usize;
    let mut empty = 0usize;
    let mut built = 0usize;
    let mut closed = 0usize;
    let mut refused: BTreeMap<String, usize> = BTreeMap::new();
    let mut failures: Vec<String> = Vec::new();
    for path in samples() {
        let bytes = fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        let archive =
            cw_zip::ZipArchive::new(&bytes).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        for entry in archive.entries() {
            let Some(name) = entry.name() else { continue };
            if !(name.ends_with(".smb") || name.ends_with(".smbh")) {
                continue;
            }
            let label = format!(
                "{}:{name}",
                path.file_name().unwrap_or_default().to_string_lossy()
            );
            let data = archive
                .read(entry)
                .unwrap_or_else(|e| panic!("{label}: {e}"));
            streams += 1;
            let decoded = match acis::decode(&data) {
                Ok(d) => d,
                Err(e) => {
                    failures.push(format!("{label}: {e}"));
                    continue;
                }
            };
            for x in acis::exchange_bodies(&decoded) {
                bodies += 1;
                match x {
                    Err(e) if e.kind == ErrorKind::Unsupported => {
                        *refused.entry(e.detail.clone()).or_default() += 1;
                    }
                    Err(e) => failures.push(format!("{label}: {e}")),
                    Ok(x) if x.lumps.is_empty() => empty += 1,
                    Ok(x) => match acis::to_body(&x) {
                        Ok(_) => {
                            built += 1;
                            if x.is_solid() {
                                closed += 1;
                            }
                        }
                        Err(e) => failures.push(format!("{label}: build: {e}")),
                    },
                }
            }
        }
    }
    println!("streams read: {streams}");
    println!("body records: {bodies}");
    println!("bodies without faces: {empty}");
    println!("bodies built: {built} ({closed} closed)");
    for (why, n) in &refused {
        println!("refused {n}: {why}");
    }
    for f in failures.iter().take(40) {
        println!("FAILED {f}");
    }
    assert!(streams > 0, "no binary bodies in the samples");
    assert!(
        failures.is_empty(),
        "{} bodies failed (see the output)",
        failures.len()
    );
    assert!(built > 0);
}

/// Every closed body of the corpus facets to a closed, consistently oriented mesh: after
/// welding, every edge of the mesh is used as often in one direction as in the other.
/// (An edge stroked with a single midpoint leaves a sliver between chord and curve in
/// both faces it bounds; the two slivers are the same three points with opposite
/// windings, so that chord is used twice each way. The mesh still closes.)
#[test]
fn corpus_closed_bodies_facet_watertight() {
    use cw_translators::atf::settings::TessellationSettings;
    use cw_translators::tess::{tessellate_body, welded};
    use std::collections::HashMap;

    let settings = TessellationSettings::default();
    let mut faceted = 0usize;
    let mut open: Vec<String> = Vec::new();
    for path in samples() {
        let bytes = fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        let archive =
            cw_zip::ZipArchive::new(&bytes).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        for entry in archive.entries() {
            let Some(name) = entry.name() else { continue };
            if !(name.ends_with(".smb") || name.ends_with(".smbh")) {
                continue;
            }
            let label = format!(
                "{}:{name}",
                path.file_name().unwrap_or_default().to_string_lossy()
            );
            let data = archive
                .read(entry)
                .unwrap_or_else(|e| panic!("{label}: {e}"));
            let Ok(decoded) = acis::decode(&data) else {
                continue;
            };
            for (k, x) in acis::exchange_bodies(&decoded).into_iter().enumerate() {
                let Ok(x) = x else { continue };
                if x.lumps.is_empty() || !x.is_solid() {
                    continue;
                }
                let Ok(body) = acis::to_body(&x) else {
                    continue;
                };
                let mesh = match tessellate_body(&body, &settings) {
                    Ok(m) => welded(&m),
                    Err(e) => {
                        open.push(format!("{label}#{k}: facet: {e}"));
                        continue;
                    }
                };
                faceted += 1;
                let mut uses: HashMap<(u32, u32), i32> = HashMap::new();
                for t in &mesh.triangles {
                    for i in 0..3 {
                        let (a, b) = (t[i], t[(i + 1) % 3]);
                        *uses.entry((a, b)).or_default() += 1;
                    }
                }
                let bad = uses
                    .iter()
                    .filter(|((a, b), n)| uses.get(&(*b, *a)) != Some(*n))
                    .count();
                if bad > 0 || mesh.triangles.is_empty() {
                    open.push(format!(
                        "{label}#{k}: {bad} unmatched half-edges of {}",
                        uses.len()
                    ));
                }
            }
        }
    }
    println!("closed bodies faceted: {faceted}");
    println!("not watertight: {}", open.len());
    for f in open.iter().take(400) {
        println!("OPEN {f}");
    }
    assert!(faceted > 0);
    assert!(open.is_empty(), "{} meshes are not watertight", open.len());
}

/// Every spline edge read from the corpus carries its stored discontinuity list, which the
/// faceter splits the edge at. The list is the stored curve's own: for the fitted splines
/// that stand for intersection curves it often differs from what the spline's knots
/// show (a fit's interior knots are not breaks in the true curve), so at least one must
/// differ, or the stored list would be adding nothing.
#[test]
fn corpus_spline_edges_carry_stored_discontinuities() {
    use cw_brep::facet::discontinuity::discontinuities;
    let (mut carried, mut missing, mut differ) = (0usize, Vec::new(), 0usize);
    for path in samples() {
        let bytes = fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        let archive =
            cw_zip::ZipArchive::new(&bytes).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        for entry in archive.entries() {
            let Some(name) = entry.name() else { continue };
            if !(name.ends_with(".smb") || name.ends_with(".smbh")) {
                continue;
            }
            let data = archive
                .read(entry)
                .unwrap_or_else(|e| panic!("{}:{name}: {e}", path.display()))
                .into_owned();
            let Ok(bodies) = acis::read_bodies(&data) else {
                continue;
            };
            for body in &bodies {
                let topo = body.topology();
                for id in body.edges() {
                    let edge = topo.edge(id).expect("edge");
                    let Some(curve @ cw_geom::Curve3D::Nurbs(_)) = &edge.curve else {
                        continue;
                    };
                    let Some(stored) = &edge.stored_discontinuities else {
                        missing.push(format!(
                            "{}:{name}",
                            path.file_name().unwrap_or_default().to_string_lossy()
                        ));
                        continue;
                    };
                    carried += 1;
                    let computed = discontinuities(curve);
                    let same = stored.len() == computed.len()
                        && stored.iter().zip(&computed).all(|(&(t, o), d)| {
                            (t - d.parameter).abs() < 1e-9 && i32::from(o) == d.order
                        });
                    if !same {
                        differ += 1;
                    }
                }
            }
        }
    }
    println!("spline edges {carried}, stored list differs from the knots on {differ}");
    assert!(
        missing.is_empty(),
        "spline edges without a stored list: {missing:?}"
    );
    assert!(carried > 0, "the corpus holds no spline edges");
    assert!(differ > 0, "no stored list differs from the spline's knots");
}

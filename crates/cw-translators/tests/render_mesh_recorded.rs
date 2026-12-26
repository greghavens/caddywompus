//! Meshes saved bodies the way the render does and compares each with the render mesh
//! recorded for the same body, triangle for triangle.
//!
//! The bodies and their recorded meshes are not part of the repository: set
//! `CW_TEST_RENDER_MESH_DIR` to a directory holding, for each body, `<name>.f3d` (a design
//! whose first stored body is meshed) and `<name>.tri` (the recorded triangles, one a
//! line, each as three model points `x y z` to three decimals separated by ` | `). The test
//! fails when the variable is unset, so that missing data never reads as a pass.

use std::collections::{BTreeSet, HashMap};
use std::fs;
use std::path::{Path, PathBuf};

use cw_brep::facet::face::{FaceSettings, facet_body};
use cw_math::Point3;
use cw_translators::formats::acis;
use cw_zip::read::ZipArchive;

const DIR_VAR: &str = "CW_TEST_RENDER_MESH_DIR";

/// How far a meshed point may lie from the recorded point it stands for (the records
/// round to a thousandth).
const MATCH: f64 = 1.5e-3;

fn bodies() -> Vec<PathBuf> {
    let Some(root) = std::env::var_os(DIR_VAR) else {
        panic!("{DIR_VAR} is not set: the test cannot run without the recorded render meshes");
    };
    let root = PathBuf::from(root);
    let root = if root.exists() {
        root
    } else {
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../..")
            .join(root)
    };
    let mut found: Vec<PathBuf> = fs::read_dir(&root)
        .unwrap_or_else(|e| panic!("{}: {e}", root.display()))
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().is_some_and(|x| x == "f3d") && p.with_extension("tri").exists())
        .collect();
    found.sort();
    assert!(
        !found.is_empty(),
        "{DIR_VAR} holds no .f3d file with its .tri"
    );
    found
}

/// The recorded triangles' points.
fn recorded(path: &Path) -> Vec<[Point3; 3]> {
    let text = fs::read_to_string(path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    text.lines()
        .filter(|l| !l.trim().is_empty())
        .map(|l| {
            let pts: Vec<Point3> = l
                .split('|')
                .map(|p| {
                    let c: Vec<f64> = p
                        .split_whitespace()
                        .map(|x| x.parse().expect("a coordinate"))
                        .collect();
                    Point3::new(c[0], c[1], c[2])
                })
                .collect();
            [pts[0], pts[1], pts[2]]
        })
        .collect()
}

/// The current body of a design, meshed with the render's settings at its level of
/// detail: surface tolerance 1/8192 of the body's box diagonal, normal tolerance 30°,
/// edges at most 5% of the diagonal and grid cells of aspect at most 25.
fn meshed(path: &Path) -> Vec<[Point3; 3]> {
    let bytes = fs::read(path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let zip = ZipArchive::new(&bytes).expect("a design archive");
    // A design with feature history keeps its current body in the history file's entity
    // section; one without keeps it in the plain body file.
    let named = |ext: &str| {
        zip.entries()
            .iter()
            .find(|e| e.name().is_some_and(|n| n.ends_with(ext)))
    };
    let smb = named(".smbh")
        .or_else(|| named(".smb"))
        .map(|e| zip.read(e).expect("readable").into_owned())
        .expect("a stored body");
    let bodies = acis::read_bodies(&smb).expect("the body reads");
    let body = &bodies[0];
    let b = body.bounding_box();
    let d = b.min.distance_to(b.max);
    let settings = FaceSettings {
        surface_tol: d / 8192.0,
        normal_tol: 30.0,
        max_edge_length: d * 0.05,
        grid_aspect_ratio: 25.0,
    };
    let scratch_faces = facet_body(body, &settings).expect("the body meshes");
    if let Some(out) = std::env::var_os("SCRATCH_OUT") {
        use std::fmt::Write as _;
        let mut t = String::new();
        for (k, f) in scratch_faces.iter().enumerate() {
            for tri in &f.triangles {
                let mut q: Vec<String> = tri
                    .iter()
                    .map(|&i| {
                        let p = f.positions[i as usize];
                        let r = |x: f64| {
                            let s = format!("{x:.3}");
                            if s == "-0.000" { "0.000".into() } else { s }
                        };
                        format!("{} {} {}", r(p.x), r(p.y), r(p.z))
                    })
                    .collect();
                q.sort();
                let _ = writeln!(t, "{k}\t{}", q.join(" | "));
            }
        }
        fs::write(out, t).unwrap();
    }
    scratch_faces
        .iter()
        .flat_map(|f| {
            f.triangles.iter().map(|t| {
                [
                    f.positions[t[0] as usize],
                    f.positions[t[1] as usize],
                    f.positions[t[2] as usize],
                ]
            })
        })
        .collect()
}

/// The recorded points, and the nearest to a point within [`MATCH`].
struct Points {
    points: Vec<Point3>,
    cells: HashMap<(i64, i64, i64), Vec<usize>>,
}

impl Points {
    fn cell(p: Point3) -> (i64, i64, i64) {
        let c = |x: f64| (x / MATCH).floor() as i64;
        (c(p.x), c(p.y), c(p.z))
    }

    fn new(tris: &[[Point3; 3]]) -> Self {
        let mut points = Vec::new();
        let mut index = HashMap::new();
        let mut cells: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
        for p in tris.iter().flatten() {
            let key = (p.x.to_bits(), p.y.to_bits(), p.z.to_bits());
            index.entry(key).or_insert_with(|| {
                points.push(*p);
                cells
                    .entry(Self::cell(*p))
                    .or_default()
                    .push(points.len() - 1);
                points.len() - 1
            });
        }
        Self { points, cells }
    }

    fn nearest(&self, p: Point3) -> Option<usize> {
        let (x, y, z) = Self::cell(p);
        let mut best: Option<(f64, usize)> = None;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    for &i in self
                        .cells
                        .get(&(x + dx, y + dy, z + dz))
                        .into_iter()
                        .flatten()
                    {
                        let d = self.points[i].distance_to(p);
                        if d <= MATCH && best.is_none_or(|(b, _)| d < b) {
                            best = Some((d, i));
                        }
                    }
                }
            }
        }
        best.map(|(_, i)| i)
    }
}

#[test]
fn bodies_mesh_as_the_recorded_render_meshes() {
    let mut failures = Vec::new();
    for path in bodies() {
        let rec = recorded(&path.with_extension("tri"));
        let points = Points::new(&rec);
        let key = |t: &[Point3; 3]| -> Option<[usize; 3]> {
            let mut k = [
                points.nearest(t[0])?,
                points.nearest(t[1])?,
                points.nearest(t[2])?,
            ];
            k.sort_unstable();
            Some(k)
        };
        let want: BTreeSet<[usize; 3]> = rec.iter().filter_map(key).collect();
        let ours = meshed(&path);
        let got: BTreeSet<[usize; 3]> = ours.iter().filter_map(key).collect();
        let common = want.intersection(&got).count();
        if ours.len() != rec.len() || got.len() != ours.len() || common != want.len() {
            failures.push(format!(
                "{}: {} triangles recorded, {} meshed, {} in common",
                path.display(),
                rec.len(),
                ours.len(),
                common
            ));
        }
    }
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

//! The byte level of §8 `createFromFile` / `exportToFile`.
//!
//! The settled gates and first-line fields (brep-geometry-construction.md §8 and
//! §16.1a; `UNCERTAIN.md` entry 19):
//! - Import accepts SMT, SMB, SAT and SAB — case-insensitive; SAT/SMT
//!   cross-reading is verified, so the first-line header (not the extension)
//!   decides the record layout and either known header is accepted whatever
//!   the extension is.
//! - Export writes `.sat` or `.smt` only (the type comes from the extension;
//!   other extensions fail); existing files are overwritten.
//! - First-line integer fields: (700, 0, 2, 0) for SAT and (23200, 0, 3, 2)
//!   for SMT (§16.1a).
//!
//! The record layout itself is not settled (the translators feature map §6
//! records no byte-level ASCII layout), so the crate's own line-based layout
//! is pinned here and in `UNCERTAIN.md` — documented and deterministic, not a
//! reproduction of the ACIS bytes:
//!
//! ```text
//! <header>
//! <body_count>
//! BODY <closed 0|1> <vertex_count> <edge_count> <face_count>
//! VERTEX <x> <y> <z>
//! EDGE LINE <start_index> <end_index>
//! EDGE CIRCLE <start_index> <end_index> <cx> <cy> <cz> <nx> <ny> <nz> <radius>
//! FACE PLANE <ox> <oy> <oz> <nx> <ny> <nz> <loop_count>
//! FACE CYLINDER <ox> <oy> <oz> <ax> <ay> <az> <radius> <loop_count>
//! FACE CONE <ox> <oy> <oz> <ax> <ay> <az> <radius> <half_angle> <loop_count>
//! FACE SPHERE <ox> <oy> <oz> <radius> <loop_count>
//! LOOP <coedge_count>
//! COEDGE <edge_index> <forward 0|1>
//! ```
//!
//! One record per line, indices are positions in the body's vertex and edge
//! arrays, blank lines are skipped, and trailing lines after the declared
//! bodies are ignored. The M1 layout represents Plane/Cylinder/Cone/Sphere
//! surfaces and Line/Circle edges; other geometry cannot be written and is
//! refused with an internal error (`UNCERTAIN.md` entry 28). A body round-trips
//! as one lump with one shell (the lump/shell split is not preserved) and the
//! assembly transform is not written.

use std::fs;
use std::path::Path;

use cw_geom::{Circle3D, Cone, Curve3D, Cylinder, Line3D, Plane, Sphere, Surface};
use cw_math::{BoundingBox3, Point3, Vector3};
use cw_topology::{EdgeId, Topology, VertexId};

use crate::body::BRepBody;
use crate::error::BRepError;

/// The first-line integer fields of the SAT family (§16.1a).
pub const SAT_HEADER: &str = "700 0 2 0";
/// The first-line integer fields of the SMT family (§16.1a).
pub const SMT_HEADER: &str = "23200 0 3 2";

/// The failure every read refusal raises (Fusion: null — the mapping is
/// pinned in `UNCERTAIN.md` entry 28).
fn unreadable() -> BRepError {
    BRepError::validation("filename")
}

/// The lowercase extension of `path`, when it has one.
fn extension_of(path: &Path) -> Option<String> {
    path.extension()
        .and_then(|e| e.to_str())
        .map(|e| e.to_ascii_lowercase())
}

/// §8 `createFromFile`: the bodies of the file at `filename`, one per record,
/// in file order.
pub fn read_bodies(path: &Path) -> Result<Vec<BRepBody>, BRepError> {
    match extension_of(path).as_deref() {
        Some("smt" | "smb" | "sat" | "sab") => {}
        _ => return Err(unreadable()),
    }
    let text = fs::read_to_string(path).map_err(|_| unreadable())?;
    let mut lines = text
        .lines()
        .map(str::trim)
        .filter(|line| !line.is_empty())
        .map(|line| line.split_whitespace().collect::<Vec<_>>())
        .peekable();
    // Cross-reading is verified (§16.1a): either known header is accepted
    // whatever the extension.
    let header = lines.next().ok_or_else(unreadable)?.join(" ");
    if header != SAT_HEADER && header != SMT_HEADER {
        return Err(unreadable());
    }
    let count: usize = lines
        .next()
        .ok_or_else(unreadable)?
        .join(" ")
        .parse()
        .map_err(|_| unreadable())?;
    let mut bodies = Vec::with_capacity(count);
    for _ in 0..count {
        bodies.push(read_body(&mut lines)?);
    }
    Ok(bodies)
}

/// One `BODY` record: the vertices, the edges and the faces, in the order the
/// writer emits them. A body with faces reads back as one lump with one shell
/// (the recorded `closed` flag of the first face's shell).
fn read_body<'a>(lines: &mut impl Iterator<Item = Vec<&'a str>>) -> Result<BRepBody, BRepError> {
    let invalid = unreadable;
    let toks = lines.next().ok_or_else(invalid)?;
    if toks.first().is_none_or(|t| *t != "BODY") || toks.len() != 5 {
        return Err(invalid());
    }
    let closed = token_bool(toks[1])?;
    let n_vertices = token_usize(toks[2])?;
    let n_edges = token_usize(toks[3])?;
    let n_faces = token_usize(toks[4])?;

    let mut topo = Topology::new();
    let body = topo.add_body();

    let mut points: Vec<Point3> = Vec::with_capacity(n_vertices);
    for _ in 0..n_vertices {
        let t = lines.next().ok_or_else(invalid)?;
        if t.first().is_none_or(|x| *x != "VERTEX") || t.len() != 4 {
            return Err(invalid());
        }
        let p = point3(&t[1..4])?;
        points.push(p);
        topo.add_vertex(p);
    }

    let mut edges: Vec<EdgeId> = Vec::with_capacity(n_edges);
    for _ in 0..n_edges {
        let t = lines.next().ok_or_else(invalid)?;
        if t.first().is_none_or(|x| *x != "EDGE") || t.len() < 4 {
            return Err(invalid());
        }
        let start = token_index(t[2], n_vertices)?;
        let end = token_index(t[3], n_vertices)?;
        let curve = match t[1] {
            "LINE" => {
                if t.len() != 4 {
                    return Err(invalid());
                }
                Curve3D::Line(Line3D::create(points[start], points[end]).map_err(|_| invalid())?)
            }
            "CIRCLE" => {
                if t.len() != 11 {
                    return Err(invalid());
                }
                let center = point3(&t[4..7])?;
                let normal = vector3(&t[7..10])?;
                let radius = token_f64(t[10])?;
                Curve3D::Circle(
                    Circle3D::create_by_center(center, normal, radius).map_err(|_| invalid())?,
                )
            }
            _ => return Err(invalid()),
        };
        edges.push(
            topo.add_edge(
                curve,
                VertexId::new(start as u32),
                VertexId::new(end as u32),
            )
            .map_err(|_| invalid())?,
        );
    }

    if n_faces > 0 {
        let lump = topo.add_lump(body).map_err(|_| invalid())?;
        let shell = topo.add_shell(lump, closed).map_err(|_| invalid())?;
        for _ in 0..n_faces {
            let t = lines.next().ok_or_else(invalid)?;
            if t.first().is_none_or(|x| *x != "FACE") || t.len() < 3 {
                return Err(invalid());
            }
            let surface = match t[1] {
                "PLANE" => {
                    if t.len() != 9 {
                        return Err(invalid());
                    }
                    Surface::Plane(
                        Plane::create(point3(&t[2..5])?, vector3(&t[5..8])?)
                            .map_err(|_| invalid())?,
                    )
                }
                "CYLINDER" => {
                    if t.len() != 10 {
                        return Err(invalid());
                    }
                    Surface::Cylinder(
                        Cylinder::create(point3(&t[2..5])?, vector3(&t[5..8])?, token_f64(t[8])?)
                            .map_err(|_| invalid())?,
                    )
                }
                "CONE" => {
                    if t.len() != 11 {
                        return Err(invalid());
                    }
                    Surface::Cone(
                        Cone::create(
                            point3(&t[2..5])?,
                            vector3(&t[5..8])?,
                            token_f64(t[8])?,
                            token_f64(t[9])?,
                        )
                        .map_err(|_| invalid())?,
                    )
                }
                "SPHERE" => {
                    if t.len() != 7 {
                        return Err(invalid());
                    }
                    Surface::Sphere(
                        Sphere::create(point3(&t[2..5])?, token_f64(t[5])?)
                            .map_err(|_| invalid())?,
                    )
                }
                _ => return Err(invalid()),
            };
            let n_loops = token_usize(t.last().ok_or_else(invalid)?)?;
            let face = topo.add_face(surface, shell).map_err(|_| invalid())?;
            for _ in 0..n_loops {
                let lt = lines.next().ok_or_else(invalid)?;
                if lt.first().is_none_or(|x| *x != "LOOP") || lt.len() != 2 {
                    return Err(invalid());
                }
                let n_coedges = token_usize(lt[1])?;
                let loop_id = topo.add_loop(face).map_err(|_| invalid())?;
                for _ in 0..n_coedges {
                    let ct = lines.next().ok_or_else(invalid)?;
                    if ct.first().is_none_or(|x| *x != "COEDGE") || ct.len() != 3 {
                        return Err(invalid());
                    }
                    let edge = token_index(ct[1], edges.len())?;
                    let forward = token_bool(ct[2])?;
                    topo.add_coedge(edges[edge], loop_id, forward)
                        .map_err(|_| invalid())?;
                }
            }
        }
    }

    let extent = BoundingBox3::from_points(&points).unwrap_or(BoundingBox3::EMPTY);
    Ok(BRepBody::from_topology(topo, extent))
}

/// §8 `exportToFile`: the bodies written to `filename` in the given order;
/// the header comes from the extension.
pub fn write_bodies(bodies: &[BRepBody], path: &Path) -> Result<(), BRepError> {
    let header = match extension_of(path).as_deref() {
        Some("sat") => SAT_HEADER,
        Some("smt") => SMT_HEADER,
        _ => return Err(BRepError::validation("filename")),
    };
    let mut out = String::from(header);
    out.push('\n');
    out.push_str(&bodies.len().to_string());
    out.push('\n');
    for body in bodies {
        write_body(body, &mut out)?;
    }
    fs::write(path, out.as_bytes())
        .map_err(|_| BRepError::operation_failed("could not write the file"))
}

/// One `BODY` record of the writer: the body's whole topology in arena order.
fn write_body(body: &BRepBody, out: &mut String) -> Result<(), BRepError> {
    let topo = body.topology();
    let vertices = &topo.parts().vertices;
    let edges = &topo.parts().edges;
    let faces = &topo.parts().faces;
    // The shell of the first face decides the recorded `closed` flag; a body
    // without faces carries none.
    let closed = body
        .faces()
        .first()
        .and_then(|&f| topo.face(f))
        .and_then(|face| topo.shell(face.shell))
        .is_some_and(|shell| shell.closed);
    out.push_str(&format!(
        "BODY {} {} {} {}\n",
        u8::from(closed),
        vertices.len(),
        edges.len(),
        faces.len()
    ));
    for vertex in vertices {
        let p = vertex.point;
        out.push_str(&format!("VERTEX {} {} {}\n", p.x, p.y, p.z));
    }
    for edge in edges {
        // The layout has no field for a reversed edge or a curve sub-range.
        if edge.reversed || edge.range.is_some() {
            return Err(BRepError::internal(
                "file layout: unsupported edge sense or range",
            ));
        }
        match &edge.curve {
            Some(Curve3D::Line(_)) => out.push_str(&format!(
                "EDGE LINE {} {}\n",
                edge.start.index(),
                edge.end.index()
            )),
            Some(Curve3D::Circle(circle)) => out.push_str(&format!(
                "EDGE CIRCLE {} {} {} {} {} {} {} {} {}\n",
                edge.start.index(),
                edge.end.index(),
                circle.center().x,
                circle.center().y,
                circle.center().z,
                circle.normal().x,
                circle.normal().y,
                circle.normal().z,
                circle.radius()
            )),
            _ => return Err(BRepError::internal("file layout: unsupported edge curve")),
        }
    }
    for face in faces {
        let (tag, params) = match &face.surface {
            Surface::Plane(plane) => (
                "PLANE",
                format!(
                    "{} {} {} {} {} {}",
                    plane.origin().x,
                    plane.origin().y,
                    plane.origin().z,
                    plane.normal().x,
                    plane.normal().y,
                    plane.normal().z
                ),
            ),
            Surface::Cylinder(cylinder) => (
                "CYLINDER",
                format!(
                    "{} {} {} {} {} {} {}",
                    cylinder.origin().x,
                    cylinder.origin().y,
                    cylinder.origin().z,
                    cylinder.axis().x,
                    cylinder.axis().y,
                    cylinder.axis().z,
                    cylinder.radius()
                ),
            ),
            Surface::Cone(cone) => (
                "CONE",
                format!(
                    "{} {} {} {} {} {} {} {}",
                    cone.origin().x,
                    cone.origin().y,
                    cone.origin().z,
                    cone.axis().x,
                    cone.axis().y,
                    cone.axis().z,
                    cone.radius(),
                    cone.half_angle()
                ),
            ),
            Surface::Sphere(sphere) => (
                "SPHERE",
                format!(
                    "{} {} {} {}",
                    sphere.origin().x,
                    sphere.origin().y,
                    sphere.origin().z,
                    sphere.radius()
                ),
            ),
            _ => return Err(BRepError::internal("file layout: unsupported surface")),
        };
        out.push_str(&format!("FACE {tag} {params} {}\n", face.loops.len()));
        for &loop_id in &face.loops {
            let coedges = topo
                .loop_(loop_id)
                .map_or(&[][..], |loop_| loop_.coedges.as_slice());
            out.push_str(&format!("LOOP {}\n", coedges.len()));
            for &coedge_id in coedges {
                let coedge = topo.coedge(coedge_id).expect("the loop's co-edge exists");
                out.push_str(&format!(
                    "COEDGE {} {}\n",
                    coedge.edge.index(),
                    u8::from(coedge.forward)
                ));
            }
        }
    }
    Ok(())
}

fn token_bool(token: &str) -> Result<bool, BRepError> {
    match token {
        "0" => Ok(false),
        "1" => Ok(true),
        _ => Err(unreadable()),
    }
}

fn token_usize(token: &str) -> Result<usize, BRepError> {
    token.parse().map_err(|_| unreadable())
}

fn token_f64(token: &str) -> Result<f64, BRepError> {
    token.parse().map_err(|_| unreadable())
}

/// An index into an array of `bound` entries: in range or unreadable.
fn token_index(token: &str, bound: usize) -> Result<usize, BRepError> {
    let value = token.parse::<usize>().map_err(|_| unreadable())?;
    if value >= bound {
        return Err(unreadable());
    }
    Ok(value)
}

fn point3(tokens: &[&str]) -> Result<Point3, BRepError> {
    if tokens.len() != 3 {
        return Err(unreadable());
    }
    Ok(Point3::new(
        token_f64(tokens[0])?,
        token_f64(tokens[1])?,
        token_f64(tokens[2])?,
    ))
}

fn vector3(tokens: &[&str]) -> Result<Vector3, BRepError> {
    if tokens.len() != 3 {
        return Err(unreadable());
    }
    Ok(Vector3::new(
        token_f64(tokens[0])?,
        token_f64(tokens[1])?,
        token_f64(tokens[2])?,
    ))
}

#[cfg(test)]
mod tests {
    use std::fs;
    use std::path::{Path, PathBuf};
    use std::sync::atomic::{AtomicUsize, Ordering};

    use cw_geom::{Arc3D, Curve3D, Line3D};
    use cw_math::{Point3, Vector3};

    use super::*;
    use crate::bbox::OrientedBoundingBox3D;
    use crate::error::GenericErrorCode;
    use crate::manager::TemporaryBRepManager;

    static SCRATCH: AtomicUsize = AtomicUsize::new(0);

    /// A fresh scratch directory per test (the workspace pattern: `env::temp_dir`
    /// plus the process id, a counter and the tag).
    fn scratch_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!(
            "cw-brep-file-io-{}-{}-{}",
            std::process::id(),
            SCRATCH.fetch_add(1, Ordering::Relaxed),
            tag
        ));
        fs::create_dir_all(&dir).unwrap_or_else(|e| panic!("cannot create {}: {e}", dir.display()));
        dir
    }

    fn box_body(length: f64, width: f64, height: f64) -> BRepBody {
        let obb = OrientedBoundingBox3D::create(
            Point3::ORIGIN,
            Vector3::X,
            Vector3::Y,
            length,
            width,
            height,
        )
        .expect("a valid oriented box");
        TemporaryBRepManager::get()
            .create_box(&obb)
            .expect("the box builds")
    }

    fn segment(a: Point3, b: Point3) -> Curve3D {
        Curve3D::Line(Line3D::create(a, b).expect("a valid segment"))
    }

    /// A box round-trips through both settled formats: one body, the same
    /// entity counts and extent, and a clean validate (§16.1a: reimport
    /// preserves the bodies).
    #[test]
    fn round_trip_preserves_a_box() {
        let mgr = TemporaryBRepManager::get();
        for ext in ["sat", "smt"] {
            let body = box_body(2.0, 4.0, 6.0);
            let (n_vertices, n_edges, n_faces, bbox) = (
                body.vertices().len(),
                body.edges().len(),
                body.faces().len(),
                body.bounding_box(),
            );
            let dir = scratch_dir(&format!("round_trip_{ext}"));
            let path = dir.join(format!("box.{ext}"));
            assert!(
                mgr.export_to_file(&[body], &path)
                    .expect("the export succeeds"),
                "export returns true"
            );
            let bodies = mgr.create_from_file(&path).expect("the import succeeds");
            assert_eq!(bodies.len(), 1);
            let read = &bodies[0];
            assert_eq!(read.vertices().len(), n_vertices);
            assert_eq!(read.edges().len(), n_edges);
            assert_eq!(read.faces().len(), n_faces);
            assert_eq!(read.bounding_box(), bbox);
            assert!(read.validate().is_empty());
        }
    }

    /// SAT/SMT cross-reading is verified (§16.1a): the same bytes import
    /// through either extension whatever the header, uppercase extensions
    /// work, and any other extension raises code 3 on both sides of the
    /// call. The export picks its header from the extension.
    #[test]
    fn cross_reading_and_extension_gate() {
        let mgr = TemporaryBRepManager::get();
        let dir = scratch_dir("cross_reading");
        let sat_path = dir.join("box.sat");
        assert!(
            mgr.export_to_file(&[box_body(1.0, 1.0, 1.0)], &sat_path)
                .expect("the export succeeds")
        );

        // Cross-reading: the same SAT bytes under a `.smt` name.
        let smt_path = dir.join("box.smt");
        fs::copy(&sat_path, &smt_path).expect("the copy succeeds");
        assert_eq!(
            mgr.create_from_file(&smt_path)
                .expect("cross-reading imports")
                .len(),
            1
        );

        // Uppercase extensions work (§16.1a: both cases).
        let upper_path = dir.join("box.SAT");
        fs::copy(&sat_path, &upper_path).expect("the copy succeeds");
        assert_eq!(
            mgr.create_from_file(&upper_path)
                .expect("uppercase imports")
                .len(),
            1
        );

        // Any other extension raises code 3 on import and on export.
        let bad_path = dir.join("box.abc");
        fs::copy(&sat_path, &bad_path).expect("the copy succeeds");
        let err = mgr
            .create_from_file(&bad_path)
            .expect_err("the gate refuses");
        assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
        assert_eq!(err.message(), "a validation failure for `filename`");
        let err = mgr
            .export_to_file(&[box_body(1.0, 1.0, 1.0)], &bad_path)
            .expect_err("the gate refuses");
        assert_eq!(err.code(), GenericErrorCode::BadApiCallError);

        // The export header comes from the extension.
        let smt_out = dir.join("out.smt");
        assert!(
            mgr.export_to_file(&[box_body(1.0, 1.0, 1.0)], &smt_out)
                .expect("the export succeeds")
        );
        let text = fs::read_to_string(&smt_out).expect("the file reads back");
        assert!(text.starts_with(SMT_HEADER), "got: {text}");
    }

    /// "Null if the file cannot be read" (§8): a missing file, a wrong
    /// first-line header and a truncated record all raise the code-3
    /// validation failure for `filename`.
    #[test]
    fn unreadable_files_raise_code_3() {
        let mgr = TemporaryBRepManager::get();
        let dir = scratch_dir("unreadable");
        let missing = dir.join("missing.sat");
        let err = mgr
            .create_from_file(&missing)
            .expect_err("a missing file fails");
        assert_eq!(err.code(), GenericErrorCode::BadApiCallError);

        let garbage = dir.join("garbage.sat");
        fs::write(&garbage, "hello world\n").expect("the write succeeds");
        assert!(mgr.create_from_file(&garbage).is_err());

        let truncated = dir.join("truncated.sat");
        let body = box_body(1.0, 2.0, 3.0);
        assert!(
            mgr.export_to_file(&[body], &truncated)
                .expect("the export succeeds")
        );
        let text = fs::read_to_string(&truncated).expect("the file reads back");
        fs::write(&truncated, &text[..text.len() / 2]).expect("the write succeeds");
        assert!(mgr.create_from_file(&truncated).is_err());
    }

    /// The body order survives the round trip (§16.1a: reimport preserves
    /// order), bodies of different sizes staying distinguishable.
    #[test]
    fn body_order_is_preserved() {
        let mgr = TemporaryBRepManager::get();
        let dir = scratch_dir("order");
        let first = box_body(1.0, 1.0, 1.0);
        let second = box_body(3.0, 3.0, 3.0);
        let (first_bbox, second_bbox) = (first.bounding_box(), second.bounding_box());
        let path = dir.join("two.sat");
        assert!(
            mgr.export_to_file(&[first, second], &path)
                .expect("the export succeeds")
        );
        let bodies = mgr.create_from_file(&path).expect("the import succeeds");
        assert_eq!(bodies.len(), 2);
        assert_eq!(bodies[0].bounding_box(), first_bbox);
        assert_eq!(bodies[1].bounding_box(), second_bbox);
    }

    /// A wire body (edges, no faces) round-trips: the edges keep their
    /// curves and the body reads back face-less.
    #[test]
    fn wire_body_round_trip() {
        let mgr = TemporaryBRepManager::get();
        let wire = mgr
            .create_wire_from_curves(
                &[segment(Point3::ORIGIN, Point3::new(2.0, 0.0, 0.0))],
                false,
            )
            .expect("the wire builds")
            .0;
        let dir = scratch_dir("wire");
        let path = dir.join("wire.sat");
        assert!(
            mgr.export_to_file(&[wire], &path)
                .expect("the export succeeds")
        );
        let bodies = mgr.create_from_file(&path).expect("the import succeeds");
        assert_eq!(bodies.len(), 1);
        assert!(bodies[0].faces().is_empty());
        assert_eq!(bodies[0].edges().len(), 1);
        assert_eq!(bodies[0].vertices().len(), 2);
    }

    /// An empty body list writes a zero-body file and reads back empty:
    /// validation applies to the bodies, and an empty list is not null.
    #[test]
    fn empty_body_list_round_trip() {
        let mgr = TemporaryBRepManager::get();
        let dir = scratch_dir("empty");
        let path = dir.join("empty.sat");
        assert!(mgr.export_to_file(&[], &path).expect("the export succeeds"));
        let bodies = mgr.create_from_file(&path).expect("the import succeeds");
        assert!(bodies.is_empty());
        let text = fs::read_to_string(&path).expect("the file reads back");
        let mut lines = text.lines();
        assert_eq!(lines.next(), Some(SAT_HEADER));
        assert_eq!(lines.next(), Some("0"));
    }

    /// The M1 layout represents Plane/Cylinder/Cone/Sphere surfaces and
    /// Line/Circle edges; a ruled sheet (a NURBS face) cannot be written and
    /// raises the code-2 internal error (`UNCERTAIN.md` entry 28).
    #[test]
    fn unsupported_surface_is_refused() {
        let mgr = TemporaryBRepManager::get();
        let one = mgr
            .create_wire_from_curves(
                &[segment(
                    Point3::new(0.0, 0.0, 0.0),
                    Point3::new(1.0, 0.0, 0.0),
                )],
                false,
            )
            .expect("the wire builds")
            .0;
        let two = mgr
            .create_wire_from_curves(
                &[segment(
                    Point3::new(0.0, 1.0, 0.0),
                    Point3::new(1.0, 1.0, 0.0),
                )],
                false,
            )
            .expect("the wire builds")
            .0;
        let sheet = mgr
            .create_ruled_surface(&one, &two)
            .expect("the sheet builds");
        let dir = scratch_dir("unsupported_surface");
        let path = dir.join("sheet.sat");
        let err = mgr
            .export_to_file(&[sheet], &path)
            .expect_err("the layout refuses");
        assert_eq!(err.code(), GenericErrorCode::InternalValidationError);
        assert!(
            err.message().contains("unsupported surface"),
            "got: {}",
            err.message()
        );
    }

    /// The same refusal for a curved edge: an arc wire cannot be written.
    #[test]
    fn unsupported_curve_is_refused() {
        let mgr = TemporaryBRepManager::get();
        let arc = Curve3D::Arc(
            Arc3D::create_by_three_points(
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
                Point3::new(-1.0, 0.0, 0.0),
            )
            .expect("an arc"),
        );
        let wire = mgr
            .create_wire_from_curves(&[arc], false)
            .expect("the wire builds")
            .0;
        let dir = scratch_dir("unsupported_curve");
        let path = dir.join("arc.sat");
        let err = mgr
            .export_to_file(&[wire], &path)
            .expect_err("the layout refuses");
        assert_eq!(err.code(), GenericErrorCode::InternalValidationError);
        assert!(
            err.message().contains("unsupported"),
            "got: {}",
            err.message()
        );
    }

    /// Whether relative paths are accepted is UNCERTAIN (§8 table: the
    /// header asks for a full path). The crate passes the path to the OS
    /// unchanged, so a relative path resolves from the process working
    /// directory.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn relative_paths_are_accepted() {
        let mgr = TemporaryBRepManager::get();
        let relative = Path::new("cw-brep-file-io-relative-pin.sat");
        let body = box_body(1.0, 1.0, 1.0);
        assert!(
            mgr.export_to_file(&[body], relative)
                .expect("the export succeeds")
        );
        let bodies = mgr
            .create_from_file(relative)
            .expect("the relative path reads");
        assert_eq!(bodies.len(), 1);
        fs::remove_file(relative).expect("the pin cleans up");
    }

    /// The order for mixed entity types is UNCERTAIN (§8 table). The crate
    /// writes and reads the bodies in the given order, solids and wires
    /// alike.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn mixed_entity_order_is_preserved() {
        let mgr = TemporaryBRepManager::get();
        let dir = scratch_dir("mixed");
        let path = dir.join("mixed.sat");
        let solid = box_body(1.0, 1.0, 1.0);
        let wire = mgr
            .create_wire_from_curves(
                &[segment(Point3::ORIGIN, Point3::new(2.0, 0.0, 0.0))],
                false,
            )
            .expect("the wire builds")
            .0;
        assert!(
            mgr.export_to_file(&[solid, wire], &path)
                .expect("the export succeeds")
        );
        let bodies = mgr.create_from_file(&path).expect("the import succeeds");
        assert_eq!(bodies.len(), 2);
        assert_eq!(bodies[0].faces().len(), 6);
        assert!(bodies[1].faces().is_empty());
        assert_eq!(bodies[1].edges().len(), 1);
    }
}

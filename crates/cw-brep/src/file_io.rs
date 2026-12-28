//! The file level of §8 `createFromFile` / `exportToFile`: the text (`.sat`, `.smt`) and
//! binary (`.sab`, `.smb`) body files.
//!
//! The format comes from the file name's extension — the text after the last dot of the
//! name, compared without regard to case:
//!
//! | Extension | Encoding | Version written | Flags | Header record |
//! |---|---|---|---|---|
//! | `.sat` | text | 7.0 | 0 | no |
//! | `.smt` | text | 232.0 | 2 | yes |
//! | `.sab` | binary | 7.0 | 0 | no |
//! | `.smb` | binary | 232.0 | 2 | yes |
//!
//! A text file opens with three header lines:
//! 1. four integers, each followed by a space, then ten padding spaces: the version × 100,
//!    0, the number of top-level entries (the bodies, plus the header record when the
//!    format writes one) and the flags;
//! 2. three strings, each as its length, a space, the text and a space: the product id,
//!    the kernel id and the save date (24 characters of local time);
//! 3. the millimetres per model unit (10: the model unit is the centimetre), the point
//!    tolerance and the angle tolerance.
//!
//! The records follow: the header record (when written), the bodies in the caller's
//! order, then every entity the bodies reference in the order it is first reached. A
//! record is its type name and its fields, ended by ` #`; a pointer to another record is
//! `$` and the record's position in the list, a string is `@`, its length, a space and its
//! text. The end-of-data marker closes the file. A binary file carries the same header
//! values and records in the tagged binary encoding of [`cw_sab`].
//!
//! The record types are the body's topology — `body`, `lump`, `shell`, `face`, `loop`,
//! `coedge`, `edge`, `vertex` — and its geometry: every curve and surface type of
//! [`cw_geom`] with the frame it was built in, so a body reads back with the same
//! geometry, the same topology, the same double-sided faces and the same faces running
//! opposite their surfaces.
//!
//! Reading accepts either text extension for either text version, and either binary
//! extension for either binary version; a text file under a binary extension, or the
//! reverse, is unreadable. The bodies come back in file order, solids and wires alike,
//! each with the identity transform; a `.smb` file whose unit is not the centimetre is
//! rescaled to it.

use std::collections::{HashMap, VecDeque};
use std::fs;
use std::path::Path;

use cw_geom::{
    Arc3D, Circle3D, Cone, Curve3D, Cylinder, Ellipse3D, EllipticalArc3D, EllipticalCone,
    EllipticalCylinder, InfiniteLine3D, Line3D, NurbsCurve3, NurbsSurface, NurbsSurfaceProperties,
    Plane, Polyline3D, Sphere, Surface, Torus,
};
use cw_math::{Matrix4, Point3, Vector3};
use cw_sab::{Header, Magic, Str, Token, Tokenizer, Writer};
use cw_topology::{EdgeId, FaceId, LoopId, LumpId, ShellId, Topology, VertexId};

use crate::body::BRepBody;
use crate::error::BRepError;
use crate::kernel::{copy_body, transform_body};

/// The product id written into every file.
const PRODUCT_ID: &str = "caddywompus";

/// The model unit in millimetres: the centimetre.
const UNITS_MM: f64 = 10.0;

/// The point tolerance written into the header.
const POINT_TOLERANCE: f64 = 1e-6;

/// The angle tolerance written into the header.
const ANGLE_TOLERANCE: f64 = 1e-10;

/// The third text header line: the unit, the point tolerance and the angle tolerance.
const TEXT_TOLERANCE_LINE: &str = "10 9.9999999999999995e-07 1e-10 ";

/// The kernel id written into every file: this crate and its version.
fn kernel_id() -> String {
    format!("cw-brep {}", env!("CARGO_PKG_VERSION"))
}

/// The failure every read refusal raises: a validation failure naming `filename`.
fn unreadable() -> BRepError {
    BRepError::validation("filename")
}

/// The four file formats.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Format {
    Sat,
    Smt,
    Sab,
    Smb,
}

impl Format {
    /// The format named by the extension of `path`: the text after the last dot of the
    /// file name (a dot in a directory name does not count, and a name that is only a
    /// dot and text has no extension), compared without regard to case.
    fn of(path: &Path) -> Option<Self> {
        let ext = path.extension()?.to_str()?.to_ascii_lowercase();
        match ext.as_str() {
            "sat" => Some(Self::Sat),
            "smt" => Some(Self::Smt),
            "sab" => Some(Self::Sab),
            "smb" => Some(Self::Smb),
            _ => None,
        }
    }

    fn is_binary(self) -> bool {
        matches!(self, Self::Sab | Self::Smb)
    }

    /// The newer family: version 232.0, flags 2 and a leading header record.
    fn is_newer(self) -> bool {
        matches!(self, Self::Smt | Self::Smb)
    }

    /// The version × 100.
    fn version(self) -> i64 {
        if self.is_newer() { 23200 } else { 700 }
    }

    fn flags(self) -> i64 {
        if self.is_newer() { 2 } else { 0 }
    }

    /// The word inside the end-of-data marker.
    fn marker_word(self) -> &'static str {
        if self.is_newer() { "ASM" } else { "ACIS" }
    }
}

// ---------------------------------------------------------------------------
// records

/// One field of a record.
#[derive(Clone, Debug, PartialEq)]
enum Field {
    Int(i64),
    Real(f64),
    Str(String),
    Ptr(i64),
    /// An untyped text token: a number whose kind the reader decides.
    Word(String),
}

/// One record: its type name and fields.
#[derive(Clone, Debug, PartialEq)]
struct Record {
    name: String,
    fields: Vec<Field>,
}

/// The header values written to a file.
struct FileHeader {
    version: i64,
    top_level: i64,
    flags: i64,
    units: f64,
}

/// The header values the reader uses: the number of top-level entries and the unit.
struct ReadHeader {
    top_level: i64,
    units: f64,
}

// ---------------------------------------------------------------------------
// writing

/// §8 `exportToFile`: writes `bodies` to `path` in the format its extension names.
///
/// The checks run in order: an empty list fails naming `bodies`; a body seen through an
/// occurrence is copied with its transform applied (a failure is an internal error); an
/// extension outside the four fails naming `filename` before any file is created; a
/// failed write fails naming `filename`. An existing file is overwritten.
pub fn write_bodies(bodies: &[BRepBody], path: &Path) -> Result<(), BRepError> {
    let format = Format::of(path);
    let bytes = encode_file(bodies, format)?;
    fs::write(path, bytes).map_err(|_| unreadable())
}

/// The bytes of a `.smb` file holding `bodies`, for callers that keep bodies inside
/// their own documents rather than in a file of their own. The rules are those of
/// [`write_bodies`]: an empty list fails naming `bodies`, and a body seen through an
/// occurrence is stored with its transform applied.
pub fn bodies_to_bytes(bodies: &[BRepBody]) -> Result<Vec<u8>, BRepError> {
    encode_file(bodies, Some(Format::Smb))
}

/// The bodies held in bytes made by [`bodies_to_bytes`], in their stored order. Bytes
/// that are not such a file fail as an unreadable file does.
pub fn bodies_from_bytes(bytes: &[u8]) -> Result<Vec<BRepBody>, BRepError> {
    decode_file(bytes, Format::Smb)
}

/// The bodies with each occurrence transform applied, after the empty-list check.
fn bake(bodies: &[BRepBody]) -> Result<Vec<BRepBody>, BRepError> {
    if bodies.is_empty() {
        return Err(BRepError::validation("bodies"));
    }
    let mut baked: Vec<BRepBody> = Vec::with_capacity(bodies.len());
    for body in bodies {
        let transform = body.assembly_transform();
        if transform == Matrix4::IDENTITY {
            baked.push(body.clone());
        } else {
            let mut copy = copy_body(body);
            transform_body(&mut copy, &transform)
                .map_err(|_| BRepError::internal("the body could not be moved for export"))?;
            copy.set_assembly_transform(Matrix4::IDENTITY);
            baked.push(copy);
        }
    }
    Ok(baked)
}

/// The file bytes for `bodies` in `format`; a missing format fails as an unreadable
/// file name does, after the body checks.
/// A local change detector over the ordered geometric and topological records.
/// Excludes the save timestamp so reopening the same part keeps study results.
///
/// # Errors
/// A solid or occurrence cannot be encoded.
pub fn geometry_revision(body: &BRepBody) -> Result<u64, BRepError> {
    let data = encode_records(
        std::slice::from_ref(body),
        Some(Format::Smb),
        "",
        Purpose::Revision,
    )?;
    Ok(data.iter().fold(0xcbf2_9ce4_8422_2325_u64, |h, &v| {
        (h ^ u64::from(v)).wrapping_mul(0x100_0000_01b3)
    }))
}

fn encode_file(bodies: &[BRepBody], format: Option<Format>) -> Result<Vec<u8>, BRepError> {
    encode_dated(bodies, format, &save_date())
}

fn encode_dated(
    bodies: &[BRepBody],
    format: Option<Format>,
    date: &str,
) -> Result<Vec<u8>, BRepError> {
    encode_records(bodies, format, date, Purpose::File)
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Purpose {
    File,
    Revision,
}

fn encode_records(
    bodies: &[BRepBody],
    format: Option<Format>,
    date: &str,
    purpose: Purpose,
) -> Result<Vec<u8>, BRepError> {
    let baked = bake(bodies)?;
    let format = format.ok_or_else(unreadable)?;
    let records = encode_bodies(&baked, format, purpose)?;
    let header = FileHeader {
        version: format.version(),
        top_level: (baked.len() + usize::from(format.is_newer())) as i64,
        flags: format.flags(),
        units: UNITS_MM,
    };
    let bytes = if format.is_binary() {
        binary_bytes(&header, date, &records, format)?
    } else {
        text_bytes(&header, date, &records, format).into_bytes()
    };
    Ok(bytes)
}

/// The save date: the local time in the 24-character weekday-month-day-time-year form.
fn save_date() -> String {
    chrono::Local::now()
        .format("%a %b %e %H:%M:%S %Y")
        .to_string()
}

/// The entities of the bodies, keyed by body position and topology slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
enum Entity {
    Body(usize),
    Lump(usize, LumpId),
    Shell(usize, ShellId),
    Face(usize, FaceId),
    Surface(usize, FaceId),
    Loop(usize, LoopId),
    CoEdge(usize, cw_topology::CoEdgeId),
    Edge(usize, EdgeId),
    Curve(usize, EdgeId),
    Vertex(usize, VertexId),
}

/// The record list: the header record (newer formats), the bodies, then every entity in
/// the order it is first reached.
struct Encoder<'a> {
    purpose: Purpose,
    bodies: &'a [BRepBody],
    index: HashMap<Entity, i64>,
    queue: VecDeque<Entity>,
    records: Vec<Option<Record>>,
}

impl<'a> Encoder<'a> {
    /// The record position of `entity`, giving it the next one when it is first reached.
    fn refer(&mut self, entity: Entity) -> i64 {
        if let Some(&i) = self.index.get(&entity) {
            return i;
        }
        let i = self.records.len() as i64;
        self.records.push(None);
        self.index.insert(entity, i);
        self.queue.push_back(entity);
        i
    }

    fn ptr(&mut self, entity: Entity) -> Field {
        Field::Ptr(self.refer(entity))
    }

    fn record(&mut self, entity: Entity) -> Result<Record, BRepError> {
        let missing = || BRepError::internal("the body refers to a missing entity");
        let (name, fields) = match entity {
            Entity::Body(b) => {
                let topo = self.bodies[b].topology();
                let parts = topo.parts();
                let lumps = topo
                    .body(self.bodies[b].body_id())
                    .map(|body| body.lumps.clone())
                    .unwrap_or_default();
                let mut f = vec![Field::Int(lumps.len() as i64)];
                for l in lumps {
                    f.push(self.ptr(Entity::Lump(b, l)));
                }
                // Free edges (wires) and free vertices: entities no face reaches.
                let free_edges: Vec<EdgeId> = (0..parts.edges.len())
                    .map(|i| EdgeId::new(i as u32))
                    .filter(|&e| topo.edge_coedges(e).is_empty())
                    .collect();
                f.push(Field::Int(free_edges.len() as i64));
                for e in free_edges {
                    f.push(self.ptr(Entity::Edge(b, e)));
                }
                let mut used = vec![false; parts.vertices.len()];
                for e in &parts.edges {
                    for v in [e.start, e.end] {
                        if let Some(u) = used.get_mut(v.index() as usize) {
                            *u = true;
                        }
                    }
                }
                let free_vertices: Vec<VertexId> = used
                    .iter()
                    .enumerate()
                    .filter(|(_, u)| !**u)
                    .map(|(i, _)| VertexId::new(i as u32))
                    .collect();
                f.push(Field::Int(free_vertices.len() as i64));
                for v in free_vertices {
                    f.push(self.ptr(Entity::Vertex(b, v)));
                }
                ("body", f)
            }
            Entity::Lump(b, l) => {
                let shells = self.bodies[b]
                    .topology()
                    .lump(l)
                    .ok_or_else(missing)?
                    .shells
                    .clone();
                let mut f = vec![Field::Int(shells.len() as i64)];
                for s in shells {
                    f.push(self.ptr(Entity::Shell(b, s)));
                }
                ("lump", f)
            }
            Entity::Shell(b, s) => {
                let shell = self.bodies[b]
                    .topology()
                    .shell(s)
                    .ok_or_else(missing)?
                    .clone();
                let mut f = vec![
                    Field::Int(i64::from(shell.closed)),
                    Field::Int(i64::from(shell.void)),
                    Field::Int(shell.faces.len() as i64),
                ];
                for face in shell.faces {
                    f.push(self.ptr(Entity::Face(b, face)));
                }
                ("shell", f)
            }
            Entity::Face(b, face_id) => {
                let loops = self.bodies[b]
                    .topology()
                    .face(face_id)
                    .ok_or_else(missing)?
                    .loops
                    .clone();
                let double_sided = self.bodies[b].slot_is_double_sided(face_id);
                let reversed = self.bodies[b].slot_is_param_reversed(face_id);
                let mut f = vec![
                    Field::Int(i64::from(double_sided)),
                    Field::Int(i64::from(reversed)),
                ];
                f.push(self.ptr(Entity::Surface(b, face_id)));
                f.push(Field::Int(loops.len() as i64));
                for l in loops {
                    f.push(self.ptr(Entity::Loop(b, l)));
                }
                ("face", f)
            }
            Entity::Surface(b, face_id) => {
                let face = self.bodies[b]
                    .topology()
                    .face(face_id)
                    .ok_or_else(missing)?;
                return surface_record(&face.surface);
            }
            Entity::Loop(b, l) => {
                let coedges = self.bodies[b].topology().loop_coedges(l).to_vec();
                let mut f = vec![Field::Int(coedges.len() as i64)];
                for c in coedges {
                    f.push(self.ptr(Entity::CoEdge(b, c)));
                }
                ("loop", f)
            }
            Entity::CoEdge(b, c) => {
                let coedge = self.bodies[b]
                    .topology()
                    .coedge(c)
                    .ok_or_else(missing)?
                    .clone();
                let edge = self.ptr(Entity::Edge(b, coedge.edge));
                ("coedge", vec![edge, Field::Int(i64::from(coedge.forward))])
            }
            Entity::Edge(b, e) => {
                let edge = self.bodies[b]
                    .topology()
                    .edge(e)
                    .ok_or_else(missing)?
                    .clone();
                let start = self.ptr(Entity::Vertex(b, edge.start));
                let end = self.ptr(Entity::Vertex(b, edge.end));
                if edge.reversed || edge.range.is_some() || edge.curve.is_none() {
                    // The exchange layout cannot store these edges. Revision records are
                    // internal only and must include the full trim and direction, even
                    // when two different edges have exactly the same end points.
                    if self.purpose == Purpose::File {
                        return Err(BRepError::internal(
                            "file layout: unsupported edge sense, range or missing curve",
                        ));
                    }
                    let mut fields = vec![start, end, Field::Int(i64::from(edge.reversed))];
                    if let Some(r) = edge.range {
                        fields.extend(reals(&[r.start, r.end]));
                    }
                    if edge.curve.is_some() {
                        fields.push(self.ptr(Entity::Curve(b, e)));
                    }
                    ("trimmed-edge", fields)
                } else {
                    let curve = self.ptr(Entity::Curve(b, e));
                    ("edge", vec![start, end, curve])
                }
            }
            Entity::Curve(b, e) => {
                let edge = self.bodies[b].topology().edge(e).ok_or_else(missing)?;
                let curve = edge.curve.as_ref().ok_or_else(missing)?;
                return curve_record(curve);
            }
            Entity::Vertex(b, v) => {
                let p = self.bodies[b]
                    .topology()
                    .vertex(v)
                    .ok_or_else(missing)?
                    .point;
                ("vertex", reals(&[p.x, p.y, p.z]))
            }
        };
        Ok(Record {
            name: name.to_string(),
            fields,
        })
    }
}

/// The record list of `bodies` in the format's order.
fn encode_bodies(
    bodies: &[BRepBody],
    format: Format,
    purpose: Purpose,
) -> Result<Vec<Record>, BRepError> {
    let mut enc = Encoder {
        purpose,
        bodies,
        index: HashMap::new(),
        queue: VecDeque::new(),
        records: Vec::new(),
    };
    if format.is_newer() {
        enc.records.push(Some(Record {
            name: "header".to_string(),
            fields: vec![Field::Str(kernel_id())],
        }));
    }
    for b in 0..bodies.len() {
        enc.refer(Entity::Body(b));
    }
    while let Some(entity) = enc.queue.pop_front() {
        let record = enc.record(entity)?;
        let i = enc.index[&entity] as usize;
        enc.records[i] = Some(record);
    }
    enc.records
        .into_iter()
        .map(|r| r.ok_or_else(|| BRepError::internal("an entity was never written")))
        .collect()
}

fn reals(values: &[f64]) -> Vec<Field> {
    values.iter().map(|&v| Field::Real(v)).collect()
}

fn push_point(f: &mut Vec<Field>, p: Point3) {
    f.extend(reals(&[p.x, p.y, p.z]));
}

fn push_vector(f: &mut Vec<Field>, v: Vector3) {
    f.extend(reals(&[v.x, v.y, v.z]));
}

/// The record of a curve: its type and the data that rebuilds it in the same frame.
fn curve_record(curve: &Curve3D) -> Result<Record, BRepError> {
    let mut f = Vec::new();
    let name = match curve {
        Curve3D::Line(l) => {
            push_point(&mut f, l.start_point());
            push_point(&mut f, l.end_point());
            "line"
        }
        Curve3D::InfiniteLine(l) => {
            let (origin, direction) = l.get_data();
            push_point(&mut f, origin);
            push_vector(&mut f, direction);
            "infinite-line"
        }
        Curve3D::Arc(a) => {
            let (center, normal, reference, radius, start, end) = a.get_data();
            push_point(&mut f, center);
            push_vector(&mut f, normal);
            push_vector(&mut f, reference);
            f.extend(reals(&[radius, start, end]));
            "arc"
        }
        Curve3D::Circle(c) => {
            push_point(&mut f, c.center());
            push_vector(&mut f, c.normal());
            push_vector(&mut f, c.reference_vector());
            f.push(Field::Real(c.radius()));
            "circle"
        }
        Curve3D::Ellipse(e) => {
            let (center, normal, major_axis, major, minor) = e.get_data();
            push_point(&mut f, center);
            push_vector(&mut f, normal);
            push_vector(&mut f, major_axis);
            f.extend(reals(&[major, minor]));
            "ellipse"
        }
        Curve3D::EllipticalArc(e) => {
            let (center, normal, major_axis, major, minor, start, end) = e.get_data();
            push_point(&mut f, center);
            push_vector(&mut f, normal);
            push_vector(&mut f, major_axis);
            f.extend(reals(&[major, minor, start, end]));
            "elliptical-arc"
        }
        Curve3D::Polyline(p) => {
            f.push(Field::Int(p.points().len() as i64));
            for &q in p.points() {
                push_point(&mut f, q);
            }
            "polyline"
        }
        Curve3D::Nurbs(n) => {
            let data = n.get_data();
            f.push(Field::Int(data.degree as i64));
            f.push(Field::Int(i64::from(data.is_rational)));
            f.push(Field::Int(i64::from(data.is_periodic)));
            f.push(Field::Int(data.knots.len() as i64));
            f.extend(reals(&data.knots));
            f.push(Field::Int(data.control_points.len() as i64));
            for &q in &data.control_points {
                push_point(&mut f, q);
            }
            if data.is_rational {
                f.extend(reals(&data.weights));
            }
            "nurbs-curve"
        }
        _ => return Err(BRepError::internal("the curve type has no file record")),
    };
    Ok(Record {
        name: name.to_string(),
        fields: f,
    })
}

/// The record of a surface: its type and the data that rebuilds it in the same frame.
fn surface_record(surface: &Surface) -> Result<Record, BRepError> {
    let mut f = Vec::new();
    let name = match surface {
        Surface::Plane(p) => {
            push_point(&mut f, p.origin());
            push_vector(&mut f, p.u_direction());
            push_vector(&mut f, p.v_direction());
            "plane"
        }
        Surface::Cylinder(c) => {
            let (origin, axis, radius) = c.get_data();
            push_point(&mut f, origin);
            push_vector(&mut f, axis);
            push_vector(&mut f, c.reference_direction());
            f.push(Field::Real(radius));
            "cylinder"
        }
        Surface::Cone(c) => {
            let (origin, axis, radius, half_angle) = c.get_data();
            push_point(&mut f, origin);
            push_vector(&mut f, axis);
            push_vector(&mut f, c.reference_direction());
            f.extend(reals(&[radius, half_angle]));
            "cone"
        }
        Surface::Sphere(s) => {
            let (origin, radius) = s.get_data();
            push_point(&mut f, origin);
            f.push(Field::Real(radius));
            "sphere"
        }
        Surface::Torus(t) => {
            let (origin, axis, major, minor) = t.get_data();
            push_point(&mut f, origin);
            push_vector(&mut f, axis);
            push_vector(&mut f, t.reference_direction());
            f.extend(reals(&[major, minor]));
            "torus"
        }
        Surface::EllipticalCylinder(c) => {
            let (origin, axis, major_axis, major, minor) = c.get_data();
            push_point(&mut f, origin);
            push_vector(&mut f, axis);
            push_vector(&mut f, major_axis);
            f.extend(reals(&[major, minor]));
            "elliptical-cylinder"
        }
        Surface::EllipticalCone(c) => {
            let (origin, axis, major_axis, major, minor, half_angle) = c.get_data();
            push_point(&mut f, origin);
            push_vector(&mut f, axis);
            push_vector(&mut f, major_axis);
            f.extend(reals(&[major, minor, half_angle]));
            "elliptical-cone"
        }
        Surface::Nurbs(n) => {
            let data = n.get_data();
            f.push(Field::Int(data.degree_u as i64));
            f.push(Field::Int(data.degree_v as i64));
            f.push(Field::Int(data.control_point_count_u as i64));
            f.push(Field::Int(data.control_point_count_v as i64));
            f.push(Field::Int(i64::from(data.properties_u.bits())));
            f.push(Field::Int(i64::from(data.properties_v.bits())));
            f.push(Field::Int(data.knots_u.len() as i64));
            f.extend(reals(&data.knots_u));
            f.push(Field::Int(data.knots_v.len() as i64));
            f.extend(reals(&data.knots_v));
            for &q in &data.control_points {
                push_point(&mut f, q);
            }
            f.push(Field::Int(data.weights.len() as i64));
            f.extend(reals(&data.weights));
            "nurbs-surface"
        }
        _ => return Err(BRepError::internal("the surface type has no file record")),
    };
    Ok(Record {
        name: name.to_string(),
        fields: f,
    })
}

/// The text encoding: the three header lines, one line per record, the end marker.
fn text_bytes(header: &FileHeader, date: &str, records: &[Record], format: Format) -> String {
    let mut out = format!(
        "{} 0 {} {} {}\n",
        header.version,
        header.top_level,
        header.flags,
        " ".repeat(10)
    );
    for s in [PRODUCT_ID.to_string(), kernel_id(), date.to_string()] {
        out.push_str(&format!("{} {} ", s.len(), s));
    }
    out.push('\n');
    out.push_str(TEXT_TOLERANCE_LINE);
    out.push('\n');
    for record in records {
        out.push_str(&record.name);
        for field in &record.fields {
            out.push(' ');
            match field {
                Field::Int(i) => out.push_str(&i.to_string()),
                Field::Real(r) => out.push_str(&format!("{r:?}")),
                Field::Str(s) => out.push_str(&format!("@{} {s}", s.len())),
                Field::Ptr(p) => out.push_str(&format!("${p}")),
                Field::Word(w) => out.push_str(w),
            }
        }
        out.push_str(" #\n");
    }
    out.push_str(&format!("End-of-{}-data \n", format.marker_word()));
    out
}

/// The binary encoding of the same header values and records.
fn binary_bytes(
    header: &FileHeader,
    date: &str,
    records: &[Record],
    format: Format,
) -> Result<Vec<u8>, BRepError> {
    let kernel = kernel_id();
    let magic = if format.is_newer() {
        Magic::ASM4
    } else {
        Magic::Legacy
    };
    let sab_header = Header {
        magic,
        format: cw_sab::Format::LE4,
        version: header.version,
        record_count: 0,
        entity_count: header.top_level,
        flags: header.flags,
        product_id: Str::from(PRODUCT_ID),
        kernel_version: Str::from(kernel.as_str()),
        save_date: Str::from(date),
        units: header.units,
        resabs: POINT_TOLERANCE,
        resnor: ANGLE_TOLERANCE,
    };
    let failed = |_| BRepError::internal("the binary encoding failed");
    let mut w = Writer::for_header(&sab_header).map_err(failed)?;
    for record in records {
        let tokens: Vec<Token<'_>> = record
            .fields
            .iter()
            .map(|f| match f {
                Field::Int(i) => Token::Int(*i),
                Field::Real(r) => Token::Double(*r),
                Field::Str(s) => Token::Str(Str::from(s.as_str())),
                Field::Ptr(p) => Token::Pointer(*p),
                Field::Word(w) => Token::Str(Str::from(w.as_str())),
            })
            .collect();
        w.record(record.name.split('-').map(str::as_bytes), tokens)
            .map_err(failed)?;
    }
    w.end_marker(sab_header.marker_word()).map_err(failed)?;
    Ok(w.into_inner())
}

// ---------------------------------------------------------------------------
// reading

/// §8 `createFromFile`: the bodies of the file at `path`, in file order.
///
/// An extension outside the four, a missing, unreadable, corrupt or truncated file, and
/// a text file under a binary extension or the reverse fail naming `filename`; nothing
/// is returned from a file that fails. A `.smb` file whose unit is not the centimetre
/// is rescaled to it.
pub fn read_bodies(path: &Path) -> Result<Vec<BRepBody>, BRepError> {
    let format = Format::of(path).ok_or_else(unreadable)?;
    let bytes = fs::read(path).map_err(|_| unreadable())?;
    decode_file(&bytes, format)
}

/// The bodies of file `bytes` in `format`.
fn decode_file(bytes: &[u8], format: Format) -> Result<Vec<BRepBody>, BRepError> {
    let (header, records) = if format.is_binary() {
        parse_binary(bytes)?
    } else {
        parse_text(bytes)?
    };
    let top = usize::try_from(header.top_level).map_err(|_| unreadable())?;
    if top > records.len() {
        return Err(unreadable());
    }
    let mut bodies = Vec::new();
    for (i, record) in records.iter().enumerate().take(top) {
        if record.name != "body" {
            // Non-body top-level records (the header record) are skipped.
            continue;
        }
        let mut body = Decoder::new(&records).body(i)?;
        if format == Format::Smb && header.units != UNITS_MM {
            let k = header.units / UNITS_MM;
            if !(k.is_finite() && k > 0.0) {
                return Err(BRepError::validation_message(
                    "the file's unit cannot be converted to the model unit",
                ));
            }
            let scale = Matrix4::from_rows([
                [k, 0.0, 0.0, 0.0],
                [0.0, k, 0.0, 0.0],
                [0.0, 0.0, k, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ]);
            transform_body(&mut body, &scale).map_err(|_| {
                BRepError::validation_message("the bodies could not be scaled to the model unit")
            })?;
        }
        bodies.push(body);
    }
    Ok(bodies)
}

/// A cursor over the bytes of a text file.
struct TextCursor<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> TextCursor<'a> {
    fn skip_space(&mut self) {
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
    }

    /// The next whitespace-delimited token, or `None` at the end.
    fn word(&mut self) -> Option<&'a str> {
        self.skip_space();
        let start = self.pos;
        while self.pos < self.bytes.len() && !self.bytes[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
        (self.pos > start)
            .then(|| std::str::from_utf8(&self.bytes[start..self.pos]).ok())
            .flatten()
    }

    /// The rest of the current line, consuming its newline.
    fn line(&mut self) -> Option<&'a str> {
        if self.pos >= self.bytes.len() {
            return None;
        }
        let start = self.pos;
        while self.pos < self.bytes.len() && self.bytes[self.pos] != b'\n' {
            self.pos += 1;
        }
        let line = std::str::from_utf8(&self.bytes[start..self.pos]).ok();
        if self.pos < self.bytes.len() {
            self.pos += 1;
        }
        line
    }

    /// `len` bytes of string text after a single separating space.
    fn text(&mut self, len: usize) -> Option<String> {
        if self.bytes.get(self.pos) != Some(&b' ') {
            return None;
        }
        self.pos += 1;
        let end = self.pos.checked_add(len)?;
        let s = std::str::from_utf8(self.bytes.get(self.pos..end)?).ok()?;
        self.pos = end;
        Some(s.to_string())
    }
}

fn parse_text(bytes: &[u8]) -> Result<(ReadHeader, Vec<Record>), BRepError> {
    let mut c = TextCursor { bytes, pos: 0 };
    let first = c.line().ok_or_else(unreadable)?;
    let ints: Vec<i64> = first
        .split_whitespace()
        .map(str::parse)
        .collect::<Result<_, _>>()
        .map_err(|_| unreadable())?;
    // The version, a zero, the top-level count and the flags: any version reads.
    let [_, _, top_level, _] = ints[..] else {
        return Err(unreadable());
    };
    // The three header strings: length, space, text, space.
    for _ in 0..3 {
        let len: usize = c
            .word()
            .and_then(|w| w.parse().ok())
            .ok_or_else(unreadable)?;
        c.text(len).ok_or_else(unreadable)?;
    }
    c.line().ok_or_else(unreadable)?;
    let third = c.line().ok_or_else(unreadable)?;
    let reals: Vec<f64> = third
        .split_whitespace()
        .map(str::parse)
        .collect::<Result<_, _>>()
        .map_err(|_| unreadable())?;
    let [units, _, _] = reals[..] else {
        return Err(unreadable());
    };
    let mut records = Vec::new();
    loop {
        let name = c.word().ok_or_else(unreadable)?;
        if name.starts_with("End-of-") && name.ends_with("-data") {
            break;
        }
        let mut fields = Vec::new();
        loop {
            c.skip_space();
            match c.bytes.get(c.pos) {
                None => return Err(unreadable()),
                Some(b'@') => {
                    c.pos += 1;
                    let start = c.pos;
                    while c.pos < c.bytes.len() && c.bytes[c.pos].is_ascii_digit() {
                        c.pos += 1;
                    }
                    let len: usize = std::str::from_utf8(&c.bytes[start..c.pos])
                        .ok()
                        .and_then(|s| s.parse().ok())
                        .ok_or_else(unreadable)?;
                    fields.push(Field::Str(c.text(len).ok_or_else(unreadable)?));
                }
                Some(_) => {
                    let w = c.word().ok_or_else(unreadable)?;
                    if w == "#" {
                        break;
                    }
                    if let Some(p) = w.strip_prefix('$') {
                        fields.push(Field::Ptr(p.parse().map_err(|_| unreadable())?));
                    } else {
                        fields.push(Field::Word(w.to_string()));
                    }
                }
            }
        }
        records.push(Record {
            name: name.to_string(),
            fields,
        });
    }
    Ok((ReadHeader { top_level, units }, records))
}

fn parse_binary(bytes: &[u8]) -> Result<(ReadHeader, Vec<Record>), BRepError> {
    // The records are this module's own layout, read token by token: names, fields, then the
    // end-of-record token, up to the end marker.
    let (h, start) = Header::parse(bytes).map_err(|_| unreadable())?;
    let header = ReadHeader {
        top_level: h.entity_count,
        units: h.units,
    };
    let word = String::from_utf8_lossy(h.marker_word()).into_owned();
    let end_marker = format!("End-of-{word}-data");
    let mut t = Tokenizer::at(bytes, start, h.format());
    let mut records = Vec::new();
    loop {
        let mut parts = Vec::new();
        let name = loop {
            match t.next_token().map_err(|_| unreadable())? {
                Some(Token::SubIdent(p)) => parts.push(String::from_utf8_lossy(p).into_owned()),
                Some(Token::Ident(p)) => {
                    parts.push(String::from_utf8_lossy(p).into_owned());
                    break parts.join("-");
                }
                _ => return Err(unreadable()),
            }
        };
        if name == end_marker {
            break;
        }
        let mut fields = Vec::new();
        loop {
            let token = t
                .next_token()
                .map_err(|_| unreadable())?
                .ok_or_else(unreadable)?;
            fields.push(match token {
                Token::EndRecord => break,
                Token::Int(i) | Token::Enum(i) => Field::Int(i),
                Token::Double(r) => Field::Real(r),
                Token::Float(r) => Field::Real(f64::from(r)),
                Token::Bool(b) => Field::Int(i64::from(b)),
                Token::Str(s) => Field::Str(s.as_str().ok_or_else(unreadable)?.to_string()),
                Token::Pointer(p) => Field::Ptr(p),
                _ => return Err(unreadable()),
            });
        }
        records.push(Record { name, fields });
    }
    Ok((header, records))
}

/// Reads the fields of one record in order.
struct Fields<'a> {
    fields: &'a [Field],
    pos: usize,
}

impl<'a> Fields<'a> {
    fn of(record: &'a Record) -> Self {
        Self {
            fields: &record.fields,
            pos: 0,
        }
    }

    fn next(&mut self) -> Result<&'a Field, BRepError> {
        let f = self.fields.get(self.pos).ok_or_else(unreadable)?;
        self.pos += 1;
        Ok(f)
    }

    fn int(&mut self) -> Result<i64, BRepError> {
        match self.next()? {
            Field::Int(i) => Ok(*i),
            Field::Word(w) => w.parse().map_err(|_| unreadable()),
            _ => Err(unreadable()),
        }
    }

    fn count(&mut self) -> Result<usize, BRepError> {
        usize::try_from(self.int()?).map_err(|_| unreadable())
    }

    fn flag(&mut self) -> Result<bool, BRepError> {
        match self.int()? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(unreadable()),
        }
    }

    fn real(&mut self) -> Result<f64, BRepError> {
        match self.next()? {
            Field::Real(r) => Ok(*r),
            Field::Int(i) => Ok(*i as f64),
            Field::Word(w) => w.parse().map_err(|_| unreadable()),
            _ => Err(unreadable()),
        }
    }

    fn reals(&mut self, n: usize) -> Result<Vec<f64>, BRepError> {
        let mut out = Vec::new();
        for _ in 0..n {
            out.push(self.real()?);
        }
        Ok(out)
    }

    fn point(&mut self) -> Result<Point3, BRepError> {
        Ok(Point3::new(self.real()?, self.real()?, self.real()?))
    }

    fn vector(&mut self) -> Result<Vector3, BRepError> {
        Ok(Vector3::new(self.real()?, self.real()?, self.real()?))
    }

    fn ptr(&mut self) -> Result<usize, BRepError> {
        match self.next()? {
            Field::Ptr(p) => usize::try_from(*p).map_err(|_| unreadable()),
            _ => Err(unreadable()),
        }
    }

    fn done(&self) -> Result<(), BRepError> {
        if self.pos == self.fields.len() {
            Ok(())
        } else {
            Err(unreadable())
        }
    }
}

/// Rebuilds one body's topology from the record list.
struct Decoder<'a> {
    records: &'a [Record],
    topo: Topology,
    vertices: HashMap<usize, VertexId>,
    edges: HashMap<usize, EdgeId>,
    double_sided: Vec<FaceId>,
    reversed: Vec<FaceId>,
}

impl<'a> Decoder<'a> {
    fn new(records: &'a [Record]) -> Self {
        Self {
            records,
            topo: Topology::new(),
            vertices: HashMap::new(),
            edges: HashMap::new(),
            double_sided: Vec::new(),
            reversed: Vec::new(),
        }
    }

    /// The record at `i`, which must have type `name`.
    fn get(&self, i: usize, name: &str) -> Result<&'a Record, BRepError> {
        let r = self.records.get(i).ok_or_else(unreadable)?;
        if r.name != name {
            return Err(unreadable());
        }
        Ok(r)
    }

    fn body(mut self, i: usize) -> Result<BRepBody, BRepError> {
        let body_id = self.topo.add_body();
        let mut f = Fields::of(self.get(i, "body")?);
        let n_lumps = f.count()?;
        for _ in 0..n_lumps {
            let li = f.ptr()?;
            let lump = self.topo.add_lump(body_id).map_err(|_| unreadable())?;
            self.lump(li, lump)?;
        }
        let n_edges = f.count()?;
        for _ in 0..n_edges {
            let ei = f.ptr()?;
            self.edge(ei)?;
        }
        let n_vertices = f.count()?;
        for _ in 0..n_vertices {
            let vi = f.ptr()?;
            self.vertex(vi)?;
        }
        f.done()?;
        let mut body = BRepBody::from_topology(self.topo, cw_math::BoundingBox3::EMPTY);
        for face in self.double_sided {
            body.mark_double_sided(face);
        }
        for face in self.reversed {
            body.mark_param_reversed(face);
        }
        body.set_bounding_box(crate::extent::body_extent(&body));
        Ok(body)
    }

    fn lump(&mut self, i: usize, lump: LumpId) -> Result<(), BRepError> {
        let mut f = Fields::of(self.get(i, "lump")?);
        let n = f.count()?;
        for _ in 0..n {
            let si = f.ptr()?;
            let mut sf = Fields::of(self.get(si, "shell")?);
            let closed = sf.flag()?;
            let void = sf.flag()?;
            let shell = self
                .topo
                .add_shell(lump, closed)
                .map_err(|_| unreadable())?;
            if let Some(record) = self.topo.parts_mut().shells.get_mut(shell.index() as usize) {
                record.void = void;
            }
            let n_faces = sf.count()?;
            for _ in 0..n_faces {
                let fi = sf.ptr()?;
                self.face(fi, shell)?;
            }
            sf.done()?;
        }
        f.done()
    }

    fn face(&mut self, i: usize, shell: ShellId) -> Result<(), BRepError> {
        let mut f = Fields::of(self.get(i, "face")?);
        let double_sided = f.flag()?;
        let reversed = f.flag()?;
        let surface = self.surface(f.ptr()?)?;
        let face = self
            .topo
            .add_face(surface, shell)
            .map_err(|_| unreadable())?;
        if double_sided {
            self.double_sided.push(face);
        }
        if reversed {
            self.reversed.push(face);
        }
        let n_loops = f.count()?;
        for _ in 0..n_loops {
            let li = f.ptr()?;
            let loop_id = self.topo.add_loop(face).map_err(|_| unreadable())?;
            let mut lf = Fields::of(self.get(li, "loop")?);
            let n_coedges = lf.count()?;
            for _ in 0..n_coedges {
                let ci = lf.ptr()?;
                let mut cf = Fields::of(self.get(ci, "coedge")?);
                let edge = self.edge(cf.ptr()?)?;
                let forward = cf.flag()?;
                cf.done()?;
                self.topo
                    .add_coedge(edge, loop_id, forward)
                    .map_err(|_| unreadable())?;
            }
            lf.done()?;
        }
        f.done()
    }

    fn edge(&mut self, i: usize) -> Result<EdgeId, BRepError> {
        if let Some(&e) = self.edges.get(&i) {
            return Ok(e);
        }
        let mut f = Fields::of(self.get(i, "edge")?);
        let start = self.vertex(f.ptr()?)?;
        let end = self.vertex(f.ptr()?)?;
        let curve = self.curve(f.ptr()?)?;
        f.done()?;
        let e = self
            .topo
            .add_edge(curve, start, end)
            .map_err(|_| unreadable())?;
        self.edges.insert(i, e);
        Ok(e)
    }

    fn vertex(&mut self, i: usize) -> Result<VertexId, BRepError> {
        if let Some(&v) = self.vertices.get(&i) {
            return Ok(v);
        }
        let mut f = Fields::of(self.get(i, "vertex")?);
        let p = f.point()?;
        f.done()?;
        let v = self.topo.add_vertex(p);
        self.vertices.insert(i, v);
        Ok(v)
    }

    fn curve(&self, i: usize) -> Result<Curve3D, BRepError> {
        let record = self.records.get(i).ok_or_else(unreadable)?;
        let mut f = Fields::of(record);
        let bad = |_| unreadable();
        let curve = match record.name.as_str() {
            "line" => Curve3D::Line(Line3D::create_proper(f.point()?, f.point()?).map_err(bad)?),
            "infinite-line" => {
                let (o, d) = (f.point()?, f.vector()?);
                if !finite_point(o) || !usable(d) {
                    return Err(unreadable());
                }
                Curve3D::InfiniteLine(InfiniteLine3D::create(o, d).map_err(bad)?)
            }
            "arc" => {
                let (c, n, r) = (f.point()?, f.vector()?, f.vector()?);
                let v = f.reals(3)?;
                Curve3D::Arc(Arc3D::create_proper(c, n, r, v[0], v[1], v[2]).map_err(bad)?)
            }
            "circle" => {
                let (c, n, r) = (f.point()?, f.vector()?, f.vector()?);
                let radius = f.real()?;
                let mut circle = Circle3D::create_proper(c, n, radius).map_err(bad)?;
                if let Some(m) = turn_onto(circle.reference_vector(), r, circle.normal(), c) {
                    circle.transform_by(&m).map_err(bad)?;
                }
                Curve3D::Circle(circle)
            }
            "ellipse" => {
                let (c, n, a) = (f.point()?, f.vector()?, f.vector()?);
                let v = f.reals(2)?;
                Curve3D::Ellipse(Ellipse3D::create_proper(c, n, a, v[0], v[1]).map_err(bad)?)
            }
            "elliptical-arc" => {
                let (c, n, a) = (f.point()?, f.vector()?, f.vector()?);
                let v = f.reals(4)?;
                Curve3D::EllipticalArc(
                    EllipticalArc3D::create_proper(c, n, a, v[0], v[1], v[2], v[3]).map_err(bad)?,
                )
            }
            "polyline" => {
                let n = f.count()?;
                let mut points = Vec::new();
                for _ in 0..n {
                    points.push(f.point()?);
                }
                if points.len() < 2 || !points.iter().all(|&p| finite_point(p)) {
                    return Err(unreadable());
                }
                Curve3D::Polyline(Polyline3D::create(points).map_err(bad)?)
            }
            "nurbs-curve" => {
                let degree = f.count()?;
                let rational = f.flag()?;
                let periodic = f.flag()?;
                let n_knots = f.count()?;
                let knots = f.reals(n_knots)?;
                let n_points = f.count()?;
                let mut points = Vec::new();
                for _ in 0..n_points {
                    points.push(f.point()?);
                }
                let curve = if rational {
                    let weights = f.reals(n_points)?;
                    NurbsCurve3::create_rational(&points, degree, &knots, &weights, periodic)
                } else {
                    NurbsCurve3::create_non_rational(&points, degree, &knots, periodic)
                };
                Curve3D::Nurbs(curve.map_err(|_| unreadable())?)
            }
            _ => return Err(unreadable()),
        };
        f.done()?;
        Ok(curve)
    }

    fn surface(&self, i: usize) -> Result<Surface, BRepError> {
        let record = self.records.get(i).ok_or_else(unreadable)?;
        let mut f = Fields::of(record);
        let bad = |_| unreadable();
        let surface = match record.name.as_str() {
            "plane" => {
                let (o, u, v) = (f.point()?, f.vector()?, f.vector()?);
                if !surface_record_ok("plane", o, &[u, v], &[]) {
                    return Err(unreadable());
                }
                Surface::Plane(Plane::create_using_directions(o, u, v).map_err(bad)?)
            }
            "cylinder" => {
                let (o, a, r) = (f.point()?, f.vector()?, f.vector()?);
                let radius = f.real()?;
                if !surface_record_ok("cylinder", o, &[a], &[radius]) {
                    return Err(unreadable());
                }
                let mut c = Cylinder::create(o, a, radius).map_err(bad)?;
                if let Some(m) = turn_onto(c.reference_direction(), r, c.axis(), o) {
                    c.transform_by(&m).map_err(bad)?;
                }
                Surface::Cylinder(c)
            }
            "cone" => {
                let (o, a, r) = (f.point()?, f.vector()?, f.vector()?);
                let v = f.reals(2)?;
                if !surface_record_ok("cone", o, &[a], &v) {
                    return Err(unreadable());
                }
                let mut c = Cone::create(o, a, v[0], v[1]).map_err(bad)?;
                if let Some(m) = turn_onto(c.reference_direction(), r, c.axis(), o) {
                    c.transform_by(&m).map_err(bad)?;
                }
                Surface::Cone(c)
            }
            "sphere" => {
                let (o, radius) = (f.point()?, f.real()?);
                if !surface_record_ok("sphere", o, &[], &[radius]) {
                    return Err(unreadable());
                }
                Surface::Sphere(Sphere::create(o, radius).map_err(bad)?)
            }
            "torus" => {
                let (o, a, r) = (f.point()?, f.vector()?, f.vector()?);
                let v = f.reals(2)?;
                if !surface_record_ok("torus", o, &[a], &v) {
                    return Err(unreadable());
                }
                let mut t = Torus::create(o, a, v[0], v[1]).map_err(bad)?;
                if let Some(m) = turn_onto(t.reference_direction(), r, t.axis(), o) {
                    t.transform_by(&m).map_err(bad)?;
                }
                Surface::Torus(t)
            }
            "elliptical-cylinder" => {
                let (o, a, m) = (f.point()?, f.vector()?, f.vector()?);
                let v = f.reals(2)?;
                if !surface_record_ok("elliptical-cylinder", o, &[a, m], &v) {
                    return Err(unreadable());
                }
                Surface::EllipticalCylinder(
                    EllipticalCylinder::create(o, a, m, v[0], v[1]).map_err(bad)?,
                )
            }
            "elliptical-cone" => {
                let (o, a, m) = (f.point()?, f.vector()?, f.vector()?);
                let v = f.reals(3)?;
                if !surface_record_ok("elliptical-cone", o, &[a, m], &v) {
                    return Err(unreadable());
                }
                Surface::EllipticalCone(
                    EllipticalCone::create(o, a, m, v[0], v[1], v[2]).map_err(bad)?,
                )
            }
            "nurbs-surface" => {
                let degree_u = f.count()?;
                let degree_v = f.count()?;
                let count_u = f.count()?;
                let count_v = f.count()?;
                let props_u = u32::try_from(f.int()?).map_err(|_| unreadable())?;
                let props_v = u32::try_from(f.int()?).map_err(|_| unreadable())?;
                let n_ku = f.count()?;
                let knots_u = f.reals(n_ku)?;
                let n_kv = f.count()?;
                let knots_v = f.reals(n_kv)?;
                let n_points = count_u.checked_mul(count_v).ok_or_else(unreadable)?;
                let mut points = Vec::new();
                for _ in 0..n_points {
                    points.push(f.point()?);
                }
                let n_weights = f.count()?;
                let weights = f.reals(n_weights)?;
                Surface::Nurbs(
                    NurbsSurface::create(
                        degree_u,
                        degree_v,
                        count_u,
                        count_v,
                        &points,
                        &knots_u,
                        &knots_v,
                        &weights,
                        NurbsSurfaceProperties::from_bits(props_u),
                        NurbsSurfaceProperties::from_bits(props_v),
                    )
                    .map_err(|_| unreadable())?,
                )
            }
            _ => return Err(unreadable()),
        };
        f.done()?;
        Ok(surface)
    }
}

/// The rotation about `axis` through `origin` that turns the reference direction
/// `current` onto `target`, or `None` when they already agree.
fn turn_onto(current: Vector3, target: Vector3, axis: Vector3, origin: Point3) -> Option<Matrix4> {
    let k = axis.normalized();
    let (a, b) = (current.normalized(), target.normalized());
    let angle = a.cross(b).dot(k).atan2(a.dot(b));
    if !angle.is_finite() || angle == 0.0 {
        return None;
    }
    Some(Matrix4::rotation(angle, k, origin))
}

/// Every coordinate of `p` is finite.
fn finite_point(p: Point3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

/// `v` can serve as a direction: finite and not zero-length under the global tolerance.
fn usable(v: Vector3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite() && !v.is_zero_length()
}

/// `a` and `b` are usable and perpendicular under the global tolerance.
fn usable_frame(a: Vector3, b: Vector3) -> bool {
    usable(a)
        && usable(b)
        && a.normalized()
            .is_perpendicular_to_with(b.normalized(), cw_math::Tolerance::GLOBAL)
}

/// `r` is finite and positive.
fn positive(r: f64) -> bool {
    r.is_finite() && r > 0.0
}

/// `r` is finite and not negative.
fn non_negative(r: f64) -> bool {
    r.is_finite() && r >= 0.0
}

/// The rules a stored surface record must meet. The geometry factories accept degenerate
/// input (non-finite values, zero axes, zero or negative radii); a body read from a file
/// must not carry it, so the reader checks: a finite origin; a usable axis, and for the
/// elliptical surfaces a usable major axis perpendicular to it; plane directions that are
/// usable and perpendicular; a cylinder radius at least 0, a circular cone radius at least
/// 0, a sphere radius above 0, torus radii above 0, elliptical
/// cylinder radii at least 0 and elliptical cone radii above 0. Every half-angle is
/// accepted.
fn surface_record_ok(name: &str, origin: Point3, vectors: &[Vector3], reals: &[f64]) -> bool {
    if !finite_point(origin) {
        return false;
    }
    match name {
        "plane" => usable_frame(vectors[0], vectors[1]),
        "cylinder" => usable(vectors[0]) && non_negative(reals[0]),
        "cone" => usable(vectors[0]) && non_negative(reals[0]),
        "sphere" => positive(reals[0]),
        "torus" => usable(vectors[0]) && positive(reals[0]) && positive(reals[1]),
        "elliptical-cylinder" => {
            usable_frame(vectors[0], vectors[1]) && non_negative(reals[0]) && non_negative(reals[1])
        }
        "elliptical-cone" => {
            usable_frame(vectors[0], vectors[1]) && positive(reals[0]) && positive(reals[1])
        }
        _ => false,
    }
}
#[cfg(test)]
mod tests {
    use std::fs;
    use std::path::{Path, PathBuf};
    use std::sync::atomic::{AtomicUsize, Ordering};

    use cw_geom::{Arc3D, Curve3D, Line3D};
    use cw_math::{Matrix4, Point3, Vector3};

    use super::*;
    use crate::bbox::OrientedBoundingBox3D;
    use crate::error::GenericErrorCode;
    use crate::manager::TemporaryBRepManager;

    static SCRATCH: AtomicUsize = AtomicUsize::new(0);

    /// A fresh scratch directory per test.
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

    fn wire(a: Point3, b: Point3) -> BRepBody {
        TemporaryBRepManager::get()
            .create_wire_from_curves(&[segment(a, b)], false)
            .expect("the wire builds")
            .0
    }

    /// The surface at a grid of parameters (the finite part of the domain).
    fn surface_samples(surface: &Surface) -> Vec<Point3> {
        use cw_math::Point2;
        use cw_math::eval::SurfaceEvaluator;
        let clip = |a: f64, b: f64| (a.max(-10.0), b.min(10.0));
        let (u0, u1) = clip(surface.u_range().start, surface.u_range().end);
        let (v0, v1) = clip(surface.v_range().start, surface.v_range().end);
        let mut out = Vec::new();
        for i in 0..=4 {
            for j in 0..=4 {
                let uv = Point2::new(
                    u0 + (u1 - u0) * f64::from(i) / 4.0,
                    v0 + (v1 - v0) * f64::from(j) / 4.0,
                );
                out.push(surface.point_at(uv).expect("evaluates"));
            }
        }
        out
    }

    /// The curve at a few parameters of its range.
    fn curve_samples(curve: &Curve3D) -> Vec<Point3> {
        use cw_math::eval::CurveEvaluator;
        let r = curve.parameter_range();
        let (a, b) = (r.start.max(-10.0), r.end.min(10.0));
        (0..=8)
            .map(|k| {
                curve
                    .evaluate(a + (b - a) * f64::from(k) / 8.0, 0)
                    .expect("evaluates")
                    .point
            })
            .collect()
    }

    fn close(a: &[Point3], b: &[Point3]) -> bool {
        a.len() == b.len() && a.iter().zip(b).all(|(p, q)| p.distance_to(*q) < 1e-12)
    }

    /// The two bodies have the same faces in the same order, each with the same surface
    /// and the same loops of co-edges running along the same curves.
    fn assert_same_body(a: &BRepBody, b: &BRepBody) {
        let (ta, tb) = (a.topology(), b.topology());
        assert_eq!(ta.parts().faces.len(), tb.parts().faces.len());
        assert_eq!(ta.parts().edges.len(), tb.parts().edges.len());
        assert_eq!(ta.parts().vertices.len(), tb.parts().vertices.len());
        assert_eq!(ta.parts().shells.len(), tb.parts().shells.len());
        for (sa, sb) in ta.parts().shells.iter().zip(&tb.parts().shells) {
            assert_eq!((sa.closed, sa.void), (sb.closed, sb.void));
            assert_eq!(sa.faces, sb.faces);
        }
        for (i, (fa, fb)) in ta.parts().faces.iter().zip(&tb.parts().faces).enumerate() {
            assert!(close(
                &surface_samples(&fa.surface),
                &surface_samples(&fb.surface)
            ));
            assert_eq!(fa.loops.len(), fb.loops.len());
            let fid = FaceId::new(i as u32);
            assert_eq!(a.is_double_sided(fid), b.is_double_sided(fid));
            assert_eq!(a.is_param_reversed(fid), b.is_param_reversed(fid));
            for (&la, &lb) in fa.loops.iter().zip(&fb.loops) {
                let (ca, cb) = (ta.loop_coedges(la), tb.loop_coedges(lb));
                assert_eq!(ca.len(), cb.len());
                for (&x, &y) in ca.iter().zip(cb) {
                    let (x, y) = (
                        ta.coedge(x).expect("co-edge"),
                        tb.coedge(y).expect("co-edge"),
                    );
                    assert_eq!(x.forward, y.forward);
                    let (ex, ey) = (
                        ta.edge(x.edge).expect("edge"),
                        tb.edge(y.edge).expect("edge"),
                    );
                    assert!(close(
                        &curve_samples(ex.curve.as_ref().expect("the edge has a curve")),
                        &curve_samples(ey.curve.as_ref().expect("the edge has a curve"))
                    ));
                }
            }
        }
        let (ea, eb) = (a.bounding_box(), b.bounding_box());
        assert!(ea.min.distance_to(eb.min) < 1e-9 && ea.max.distance_to(eb.max) < 1e-9);
    }

    fn assert_filename_error(err: &BRepError) {
        assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
        assert_eq!(err.message(), "a validation failure for `filename`");
    }

    /// A box round-trips through all four formats: the same topology in the same order,
    /// the same geometry and the same extent.
    #[test]
    fn internal_edge_revisions_include_sense_bounds_and_collapsed_edges() {
        let make = |reversed: bool, t: f64| {
            let mut topo = Topology::new();
            let a = Point3::ORIGIN;
            let b = Point3::new(1., 0., 0.);
            let first = topo.add_vertex(a);
            let last = topo.add_vertex(b);
            topo.add_edge_on_range(
                segment(a, b),
                first,
                last,
                cw_math::Interval::new(0., t),
                reversed,
            )
            .unwrap();
            BRepBody::from_built_topology(topo)
        };
        let trimmed = make(false, 0.5);
        let sig = geometry_revision(&trimmed).unwrap();
        assert_eq!(sig, geometry_revision(&make(false, 0.5)).unwrap());
        assert_ne!(sig, geometry_revision(&make(true, 0.5)).unwrap());
        assert_ne!(sig, geometry_revision(&make(false, 0.8)).unwrap());
        assert!(bodies_to_bytes(&[trimmed]).is_err());
        let mut zero = Topology::new();
        let v = zero.add_vertex(Point3::ORIGIN);
        zero.add_degenerate_edge(v).unwrap();
        assert_ne!(
            sig,
            geometry_revision(&BRepBody::from_built_topology(zero)).unwrap()
        );
    }
    #[test]
    fn round_trip_preserves_a_box() {
        let mgr = TemporaryBRepManager::get();
        for ext in ["sat", "smt", "sab", "smb"] {
            let body = box_body(2.0, 4.0, 6.0);
            let dir = scratch_dir(&format!("round_trip_{ext}"));
            let path = dir.join(format!("box.{ext}"));
            assert!(
                mgr.export_to_file(std::slice::from_ref(&body), &path)
                    .expect("the export succeeds")
            );
            let bodies = mgr.create_from_file(&path).expect("the import succeeds");
            assert_eq!(bodies.len(), 1);
            let read = &bodies[0];
            assert_same_body(read, &body);
            assert!(read.validate().is_empty());
        }
    }

    /// The first header line: version × 100, 0, the top-level count (the bodies, plus
    /// the header record in the newer formats) and the flags, then padding.
    #[test]
    fn first_line_counts_the_top_level_entries() {
        let mgr = TemporaryBRepManager::get();
        let dir = scratch_dir("first_line");
        let sat = dir.join("one.sat");
        mgr.export_to_file(&[box_body(1.0, 1.0, 1.0)], &sat)
            .expect("the export succeeds");
        let text = fs::read_to_string(&sat).expect("the file reads back");
        let first = text.lines().next().expect("a first line");
        assert_eq!(first.trim(), "700 0 1 0");
        assert_eq!(first, format!("700 0 1 0 {}", " ".repeat(10)));
        let third = text.lines().nth(2).expect("a third line");
        assert_eq!(third.trim(), "10 9.9999999999999995e-07 1e-10");
        let second = text.lines().nth(1).expect("a second line");
        assert!(second.starts_with("11 caddywompus "), "got {second}");

        let smt = dir.join("three.smt");
        let three = [
            box_body(1.0, 1.0, 1.0),
            box_body(2.0, 2.0, 2.0),
            box_body(3.0, 3.0, 3.0),
        ];
        mgr.export_to_file(&three, &smt)
            .expect("the export succeeds");
        let text = fs::read_to_string(&smt).expect("the file reads back");
        assert_eq!(
            text.lines().next().expect("a first line").trim(),
            "23200 0 4 2"
        );
        // The header record leads, the three bodies follow.
        let records: Vec<&str> = text.lines().skip(3).collect();
        assert!(records[0].starts_with("header @"), "got {}", records[0]);
        for line in &records[1..4] {
            assert!(line.starts_with("body "), "got {line}");
        }
        assert_eq!(mgr.create_from_file(&smt).expect("reads").len(), 3);
    }

    /// The end-of-data marker closes the file; without it the file is unreadable.
    #[test]
    fn the_end_marker_is_required() {
        let mgr = TemporaryBRepManager::get();
        let dir = scratch_dir("end_marker");
        for (ext, marker) in [("sat", "End-of-ACIS-data"), ("smt", "End-of-ASM-data")] {
            let path = dir.join(format!("box.{ext}"));
            mgr.export_to_file(&[box_body(1.0, 1.0, 1.0)], &path)
                .expect("the export succeeds");
            let text = fs::read_to_string(&path).expect("the file reads back");
            let last = text
                .lines()
                .rev()
                .find(|l| !l.trim().is_empty())
                .expect("a last line");
            assert_eq!(last.trim(), marker);
            let records: Vec<&str> = text.lines().take_while(|l| l.trim() != marker).collect();
            assert!(records[3..].iter().all(|l| l.ends_with(" #")));
            fs::write(&path, records.join("\n") + "\n").expect("the write succeeds");
            assert_filename_error(&mgr.create_from_file(&path).expect_err("unreadable"));
        }
    }

    /// Both text extensions read either text version and both binary extensions read
    /// either binary version; uppercase extensions work; a text file under a binary
    /// extension and the reverse are unreadable; other extensions fail both ways.
    #[test]
    fn cross_reading_and_extension_gate() {
        let mgr = TemporaryBRepManager::get();
        let dir = scratch_dir("cross_reading");
        let sat = dir.join("box.sat");
        let sab = dir.join("box.sab");
        for path in [&sat, &sab] {
            mgr.export_to_file(&[box_body(1.0, 1.0, 1.0)], path)
                .expect("the export succeeds");
        }
        for (from, to) in [
            (&sat, "as.smt"),
            (&sat, "as.SAT"),
            (&sab, "as.smb"),
            (&sab, "as.SAB"),
        ] {
            let path = dir.join(to);
            fs::copy(from, &path).expect("the copy succeeds");
            assert_eq!(mgr.create_from_file(&path).expect("reads").len(), 1, "{to}");
        }
        for (from, to) in [(&sat, "text.sab"), (&sab, "binary.sat")] {
            let path = dir.join(to);
            fs::copy(from, &path).expect("the copy succeeds");
            assert_filename_error(&mgr.create_from_file(&path).expect_err("refused"));
        }
        let bad = dir.join("box.abc");
        fs::copy(&sat, &bad).expect("the copy succeeds");
        assert_filename_error(&mgr.create_from_file(&bad).expect_err("refused"));
        let bad_out = dir.join("out.abc");
        assert_filename_error(
            &mgr.export_to_file(&[box_body(1.0, 1.0, 1.0)], &bad_out)
                .expect_err("refused"),
        );
        assert!(!bad_out.exists());
        // A name that is only a dot and text has no extension.
        let dotted = dir.join(".sat");
        assert_filename_error(
            &mgr.export_to_file(&[box_body(1.0, 1.0, 1.0)], &dotted)
                .expect_err("refused"),
        );
    }

    /// Missing, garbage and truncated files fail naming `filename`.
    #[test]
    fn unreadable_files_fail_naming_filename() {
        let mgr = TemporaryBRepManager::get();
        let dir = scratch_dir("unreadable");
        assert_filename_error(
            &mgr.create_from_file(&dir.join("missing.sat"))
                .expect_err("missing"),
        );
        let garbage = dir.join("garbage.sat");
        fs::write(&garbage, "hello world\n").expect("the write succeeds");
        assert_filename_error(&mgr.create_from_file(&garbage).expect_err("garbage"));
        for ext in ["sat", "sab"] {
            let truncated = dir.join(format!("truncated.{ext}"));
            mgr.export_to_file(&[box_body(1.0, 2.0, 3.0)], &truncated)
                .expect("the export succeeds");
            let bytes = fs::read(&truncated).expect("the file reads back");
            fs::write(&truncated, &bytes[..bytes.len() / 2]).expect("the write succeeds");
            assert_filename_error(&mgr.create_from_file(&truncated).expect_err("truncated"));
        }
    }

    /// An empty list fails naming `bodies` before the extension is looked at, and no
    /// file is created; a write into a missing directory fails naming `filename`.
    #[test]
    fn export_refusals() {
        let mgr = TemporaryBRepManager::get();
        let dir = scratch_dir("refusals");
        for name in ["e.sat", "e.abc"] {
            let path = dir.join(name);
            let err = mgr.export_to_file(&[], &path).expect_err("refused");
            assert_eq!(err.code(), GenericErrorCode::BadApiCallError);
            assert_eq!(err.message(), "a validation failure for `bodies`");
            assert!(!path.exists());
        }
        let missing = dir.join("no-such-dir").join("box.sat");
        assert_filename_error(
            &mgr.export_to_file(&[box_body(1.0, 1.0, 1.0)], &missing)
                .expect_err("refused"),
        );
    }

    /// An existing file is overwritten.
    #[test]
    fn export_overwrites() {
        let mgr = TemporaryBRepManager::get();
        let dir = scratch_dir("overwrite");
        let path = dir.join("box.sat");
        fs::write(
            &path,
            "old contents that are much longer than nothing\n".repeat(400),
        )
        .expect("the write succeeds");
        mgr.export_to_file(&[box_body(1.0, 1.0, 1.0)], &path)
            .expect("the export succeeds");
        assert_eq!(mgr.create_from_file(&path).expect("reads").len(), 1);
    }

    /// The body order survives the round trip.
    #[test]
    fn body_order_is_preserved() {
        let mgr = TemporaryBRepManager::get();
        let dir = scratch_dir("order");
        let first = box_body(1.0, 1.0, 1.0);
        let second = box_body(3.0, 3.0, 3.0);
        let (first_bbox, second_bbox) = (first.bounding_box(), second.bounding_box());
        let path = dir.join("two.sat");
        mgr.export_to_file(&[first, second], &path)
            .expect("the export succeeds");
        let bodies = mgr.create_from_file(&path).expect("the import succeeds");
        assert_eq!(bodies.len(), 2);
        assert_eq!(bodies[0].bounding_box(), first_bbox);
        assert_eq!(bodies[1].bounding_box(), second_bbox);
    }

    /// Solids and wires come back in file order, not grouped: [wire, solid] and
    /// [solid, wire] both keep their order.
    #[test]
    fn mixed_entity_order_is_preserved() {
        let mgr = TemporaryBRepManager::get();
        let dir = scratch_dir("mixed");
        let solid = box_body(1.0, 1.0, 1.0);
        let line = wire(Point3::ORIGIN, Point3::new(2.0, 0.0, 0.0));
        let path = dir.join("solid_wire.sat");
        mgr.export_to_file(&[solid.clone(), line.clone()], &path)
            .expect("the export succeeds");
        let bodies = mgr.create_from_file(&path).expect("the import succeeds");
        assert_eq!(bodies.len(), 2);
        assert_eq!(bodies[0].faces().len(), 6);
        assert!(bodies[1].faces().is_empty());
        assert_eq!(bodies[1].edges().len(), 1);

        let path = dir.join("wire_solid.smb");
        mgr.export_to_file(&[line, solid], &path)
            .expect("the export succeeds");
        let bodies = mgr.create_from_file(&path).expect("the import succeeds");
        assert!(bodies[0].faces().is_empty());
        assert_eq!(bodies[1].faces().len(), 6);
    }

    /// The file name goes to the operating system as given: a relative path resolves
    /// from the working directory.
    #[test]
    fn relative_paths_are_accepted() {
        let mgr = TemporaryBRepManager::get();
        let relative = Path::new("cw-brep-file-io-relative.sat");
        assert!(
            mgr.export_to_file(&[box_body(1.0, 1.0, 1.0)], relative)
                .expect("the export succeeds")
        );
        let bodies = mgr
            .create_from_file(relative)
            .expect("the relative path reads");
        assert_eq!(bodies.len(), 1);
        fs::remove_file(relative).expect("the test cleans up");
    }

    /// A body seen through an occurrence is written with its transform applied and
    /// reads back moved, with the identity transform.
    #[test]
    fn the_occurrence_transform_is_baked_in() {
        let mgr = TemporaryBRepManager::get();
        let dir = scratch_dir("transform");
        let mut body = box_body(2.0, 2.0, 2.0);
        body.set_assembly_transform(Matrix4::from_rows([
            [1.0, 0.0, 0.0, 10.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]));
        let path = dir.join("moved.sat");
        mgr.export_to_file(&[body], &path)
            .expect("the export succeeds");
        let read = &mgr.create_from_file(&path).expect("the import succeeds")[0];
        assert_eq!(read.assembly_transform(), Matrix4::IDENTITY);
        assert!((read.bounding_box().min.x - 9.0).abs() < 1e-12);
        assert!((read.bounding_box().max.x - 11.0).abs() < 1e-12);
    }

    /// Curved and freeform geometry round-trips: a ruled sheet (a NURBS face), an arc
    /// wire, a sphere, a torus and a cone, with the same counts and extents, and the
    /// double-sided mark of a sheet survives.
    #[test]
    fn every_geometry_round_trips() {
        let mgr = TemporaryBRepManager::get();
        let dir = scratch_dir("geometry");
        let sheet = mgr
            .create_ruled_surface(
                &wire(Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0)),
                &wire(Point3::new(0.0, 1.0, 1.0), Point3::new(1.0, 1.0, 1.0)),
            )
            .expect("the sheet builds");
        let arc = Curve3D::Arc(
            Arc3D::create_by_three_points(
                Point3::new(1.0, 0.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
                Point3::new(-1.0, 0.0, 0.0),
            )
            .expect("an arc"),
        );
        let arc_wire = mgr
            .create_wire_from_curves(&[arc], false)
            .expect("the wire builds")
            .0;
        let sphere = mgr
            .create_sphere(Point3::new(1.0, 2.0, 3.0), 2.0)
            .expect("the sphere builds");
        let torus = mgr
            .create_torus(Point3::ORIGIN, Vector3::new(1.0, 1.0, 0.0), 3.0, 1.0)
            .expect("the torus builds");
        let cone = mgr
            .create_cylinder_or_cone(Point3::ORIGIN, 2.0, Point3::new(0.0, 1.0, 3.0), 1.0)
            .expect("the cone builds");
        let flat = box_body(2.0, 4.0, 0.0);
        let bodies = [sheet, arc_wire, sphere, torus, cone, flat];
        for ext in ["sat", "smb"] {
            let path = dir.join(format!("all.{ext}"));
            mgr.export_to_file(&bodies, &path)
                .expect("the export succeeds");
            let read = mgr.create_from_file(&path).expect("the import succeeds");
            assert_eq!(read.len(), bodies.len());
            for (a, b) in read.iter().zip(&bodies) {
                assert_same_body(a, b);
                let free = |body: &BRepBody| {
                    body.topology()
                        .parts()
                        .edges
                        .iter()
                        .enumerate()
                        .filter(|(i, _)| {
                            body.topology()
                                .edge_coedges(EdgeId::new(*i as u32))
                                .is_empty()
                        })
                        .map(|(_, e)| {
                            curve_samples(e.curve.as_ref().expect("the edge has a curve"))
                        })
                        .collect::<Vec<_>>()
                };
                let (fa, fb) = (free(a), free(b));
                assert_eq!(fa.len(), fb.len());
                for (x, y) in fa.iter().zip(&fb) {
                    assert!(close(x, y));
                }
            }
            let flat_face = read[5].faces()[0];
            assert!(read[5].is_double_sided(flat_face));
        }
    }

    /// A `.smb` file whose unit is the millimetre reads back scaled to centimetres.
    #[test]
    fn smb_rescales_to_the_model_unit() {
        let mgr = TemporaryBRepManager::get();
        let dir = scratch_dir("rescale");
        let records = encode_bodies(&[box_body(10.0, 10.0, 10.0)], Format::Smb, Purpose::File)
            .expect("encodes");
        let header = FileHeader {
            version: 23200,
            top_level: 2,
            flags: 2,
            units: 1.0,
        };
        let bytes = binary_bytes(&header, "", &records, Format::Smb).expect("encodes");
        let path = dir.join("mm.smb");
        fs::write(&path, bytes).expect("the write succeeds");
        let read = &mgr.create_from_file(&path).expect("reads")[0];
        assert!((read.bounding_box().max.x - 0.5).abs() < 1e-12);
        // The same bytes under `.sab` are not rescaled.
        let sab = dir.join("mm.sab");
        fs::copy(&path, &sab).expect("the copy succeeds");
        let read = &mgr.create_from_file(&sab).expect("reads")[0];
        assert!((read.bounding_box().max.x - 5.0).abs() < 1e-12);
    }
}

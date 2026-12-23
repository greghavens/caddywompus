//! Local knot vectors of the control points (T-spline structure).
//!
//! Every control point of a T-spline has, in each of its four parameter
//! directions, the two knot intervals met walking away from it. Directions
//! are numbered 0 `+v` (north), 1 `+u` (east), 2 `−v` (south), 3 `−u`
//! (west); spans are numbered from the control point outwards.
//!
//! The walk runs on the link structure of the surface ([`TsmSurface`]):
//!
//! * The ring of a vertex lists the links leaving it counter-clockwise,
//!   starting at its orienting link. Each link is followed by `flags & 3`
//!   virtual positions: on a border link they stand for the missing faces
//!   outside the border, on a face link for the missing edge of a
//!   T-junction, pointing into that face. A vertex is regular when its ring
//!   has four positions and its direction is one of the four parameter
//!   directions; only regular vertices have knot vectors.
//! * Position `q` of a regular ring runs in direction
//!   `GRIP_DIRECTIONS[i + q − p]` (counter-clockwise north, west, south,
//!   east), where the orienting link sits at position `p` and runs in
//!   direction `GRIP_DIRECTIONS[i]`.
//! * A step along a real link spans the link's edge interval and arrives at
//!   the far vertex, heading straight on (two positions round from the link
//!   back). A step into the virtual position of a border spans 0 and the
//!   walk stays. A step into the virtual position of a T-junction, or on
//!   from a point inside an edge, crosses the face ahead: the span is the
//!   length of the face's sides across the walk, and the walk arrives on the
//!   opposite side at the same offset, at a vertex there or inside an edge.
//! * Arriving at a vertex that is not regular ends the walk: the remaining
//!   spans are 0 when that vertex has extra grips and [`NO_KNOT`] when it
//!   has none. A face that is not four-sided cannot be crossed: the
//!   remaining spans are [`NO_KNOT`].
//! * The vertex's own extra grip rows come first: each row along a
//!   direction is a zero span in it.
//!
//! A knot is marked when an edge crossing the walk there is creased: at a
//! vertex the edges either side of the heading, inside an edge that edge.

use std::collections::{BTreeMap, BTreeSet};

use crate::cage::GRIP_DIRECTIONS;
use crate::tsm::{TsmSurface, VertexDirection};

/// A span that does not exist: the knot vector stops before it.
pub(crate) const NO_KNOT: f64 = -1.0;

/// The tolerance within which a crossing lands on a vertex rather than
/// inside an edge.
const ON_VERTEX: f64 = 1e-9;

/// The knot vectors of one control point.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct KnotVectors {
    /// `spans[d][i]`: span `i` in direction `d`.
    pub spans: [[f64; 2]; 4],
    /// `marks[d][i]`: whether the knot that span `i` in direction `d`
    /// starts from is marked (span 0 starts at the control point's own
    /// knot, shared by both directions of a parameter).
    pub marks: [[bool; 2]; 4],
}

/// One position of a vertex ring.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Slot {
    /// A real link leaving the vertex.
    Link(usize),
    /// A virtual position after a link: into the link's face, or outside
    /// the border when the link has none.
    Virtual(usize),
}

/// Where a walk stands.
#[derive(Clone, Copy, Debug)]
enum At {
    /// At a vertex, heading out through a ring position.
    Vertex { vertex: usize, heading: usize },
    /// Inside an edge, about to cross the face reached through `link`'s
    /// opposite link, `offset` from that link's origin along it.
    Edge { link: usize, offset: f64 },
    /// Past the end of the walk: every further span takes this value.
    End(f64),
}

/// The link structure of a surface, with the vertex rings built.
pub(crate) struct Mesh<'a> {
    surface: &'a TsmSurface,
    rings: Vec<Vec<Slot>>,
    creased: BTreeSet<i32>,
    extra_rows: BTreeMap<i32, Vec<u32>>,
}

impl<'a> Mesh<'a> {
    /// Builds the vertex rings of a surface.
    pub(crate) fn new(surface: &'a TsmSurface) -> Self {
        let mut rings = vec![Vec::new(); surface.vertices.len()];
        for (v, record) in surface.vertices.iter().enumerate() {
            let Some((first, _)) = record else { continue };
            let Ok(first) = usize::try_from(*first) else {
                continue;
            };
            let mut ring = Vec::new();
            let mut link = first;
            for _ in 0..surface.links.len() {
                let Some(cells) = surface.links.get(link).copied().flatten() else {
                    break;
                };
                ring.push(Slot::Link(link));
                for _ in 0..(cells[6] & 3) {
                    ring.push(Slot::Virtual(link));
                }
                let Some(next) = Self::turn(surface, link) else {
                    break;
                };
                if next == first {
                    break;
                }
                link = next;
            }
            rings[v] = ring;
        }
        let creased = surface
            .creases
            .as_ref()
            .map(|c| c.edges.iter().copied().collect())
            .unwrap_or_default();
        let extra_rows = surface
            .grip_map
            .as_ref()
            .map(|m| {
                m.layouts
                    .iter()
                    .map(|(&v, (rows, _))| (v, rows.clone()))
                    .collect()
            })
            .unwrap_or_default();
        Mesh {
            surface,
            rings,
            creased,
            extra_rows,
        }
    }

    /// The next link leaving the same vertex,
    /// counter-clockwise: the opposite of the link arriving through `link`'s
    /// predecessor.
    fn turn(surface: &TsmSurface, link: usize) -> Option<usize> {
        let prev = usize::try_from(surface.links.get(link)?.as_ref()?[0]).ok()?;
        usize::try_from(surface.links.get(prev)?.as_ref()?[2]).ok()
    }

    fn cells(&self, link: usize) -> [i32; 7] {
        self.surface.links[link].expect("live link")
    }

    fn opp(&self, link: usize) -> usize {
        self.cells(link)[2] as usize
    }

    fn next(&self, link: usize) -> usize {
        self.cells(link)[1] as usize
    }

    fn origin(&self, link: usize) -> usize {
        self.cells(link)[3] as usize
    }

    fn face(&self, link: usize) -> Option<usize> {
        usize::try_from(self.cells(link)[4]).ok()
    }

    fn edge(&self, link: usize) -> i32 {
        self.cells(link)[5]
    }

    fn interval(&self, link: usize) -> f64 {
        self.surface.edges[self.edge(link) as usize].map_or(0.0, |(_, interval)| interval)
    }

    fn is_creased(&self, link: usize) -> bool {
        self.creased.contains(&self.edge(link))
    }

    /// The value of the spans past a vertex that is not regular: 0 when it
    /// has extra grips, [`NO_KNOT`] when it has none.
    fn end_value(&self, vertex: usize) -> f64 {
        if self.extra_rows.contains_key(&(vertex as i32)) {
            0.0
        } else {
            NO_KNOT
        }
    }

    /// Whether a vertex is regular: four ring positions and a parameter
    /// direction.
    pub(crate) fn is_regular(&self, vertex: usize) -> bool {
        self.rings.get(vertex).is_some_and(|r| r.len() == 4)
            && self.surface.vertices[vertex].is_some_and(|(_, d)| GRIP_DIRECTIONS.contains(&d))
    }

    /// The ring position of the parameter direction `direction` (0 north,
    /// 1 east, 2 south, 3 west) at a regular vertex.
    fn position_of(&self, vertex: usize, direction: usize) -> usize {
        let (_, dir) = self.surface.vertices[vertex].expect("live vertex");
        let wanted = [
            VertexDirection::North,
            VertexDirection::East,
            VertexDirection::South,
            VertexDirection::West,
        ][direction];
        let first = GRIP_DIRECTIONS
            .iter()
            .position(|d| *d == dir)
            .expect("regular");
        let target = GRIP_DIRECTIONS
            .iter()
            .position(|d| *d == wanted)
            .expect("listed");
        (target + 4 - first) % 4
    }

    /// The ring position holding `link` at its origin.
    fn position_of_link(&self, link: usize) -> Option<usize> {
        self.rings[self.origin(link)]
            .iter()
            .position(|s| *s == Slot::Link(link))
    }

    /// The knot vectors of a vertex's position grip; `None` for a vertex
    /// that is not regular.
    pub(crate) fn knot_vectors(&self, vertex: usize) -> Option<KnotVectors> {
        if !self.is_regular(vertex) {
            return None;
        }
        let mut spans = [[NO_KNOT; 2]; 4];
        let mut marks = [[false; 2]; 4];
        for d in 0..4 {
            let heading = self.position_of(vertex, d);
            let rows = self
                .extra_rows
                .get(&(vertex as i32))
                .and_then(|rows| {
                    let dir = [
                        VertexDirection::North,
                        VertexDirection::East,
                        VertexDirection::South,
                        VertexDirection::West,
                    ][d];
                    GRIP_DIRECTIONS
                        .iter()
                        .position(|g| *g == dir)
                        .and_then(|k| rows.get(k).copied())
                })
                .unwrap_or(0) as usize;
            let mut at = Some(At::Vertex { vertex, heading });
            for i in 0..2 {
                if i < rows {
                    spans[d][i] = 0.0;
                    if let Some(a) = at {
                        marks[d][i] = self.mark(a);
                    }
                    continue;
                }
                let Some(here) = at else {
                    break;
                };
                marks[d][i] = self.mark(here);
                match self.step(here) {
                    Step::Span(span, next) => {
                        spans[d][i] = span;
                        at = Some(next);
                    }
                    Step::Stop(value) => {
                        for s in spans[d].iter_mut().skip(i) {
                            *s = value;
                        }
                        break;
                    }
                }
            }
        }
        Some(KnotVectors { spans, marks })
    }

    /// Whether the knot where the walk stands is marked.
    fn mark(&self, at: At) -> bool {
        match at {
            At::Vertex { vertex, heading } => {
                let ring = &self.rings[vertex];
                [(heading + 1) % 4, (heading + 3) % 4]
                    .into_iter()
                    .any(|q| matches!(ring[q], Slot::Link(l) if self.is_creased(l)))
            }
            At::Edge { link, .. } => self.is_creased(link),
            At::End(_) => false,
        }
    }

    /// One step of a walk.
    fn step(&self, at: At) -> Step {
        match at {
            At::Vertex { vertex, heading } => match self.rings[vertex][heading] {
                Slot::Link(link) => {
                    let span = self.interval(link);
                    let back = self.opp(link);
                    self.arrive(back, span)
                }
                Slot::Virtual(link) => match self.face(link) {
                    None => Step::Span(0.0, at),
                    Some(_) => self.cross(link, 0.0),
                },
            },
            At::End(value) => Step::Span(value, at),
            At::Edge { link, offset } => {
                let other = self.opp(link);
                if self.face(other).is_none() {
                    return Step::Span(0.0, at);
                }
                let length = self.interval(link);
                self.cross(other, length - offset)
            }
        }
    }

    /// Arrives at the origin of `back` (the link leading back the way the
    /// walk came) after a span.
    fn arrive(&self, back: usize, span: f64) -> Step {
        let vertex = self.origin(back);
        if !self.is_regular(vertex) {
            return Step::Span(span, At::End(self.end_value(vertex)));
        }
        let Some(q) = self.position_of_link(back) else {
            return Step::Stop(NO_KNOT);
        };
        Step::Span(
            span,
            At::Vertex {
                vertex,
                heading: (q + 2) % 4,
            },
        )
    }

    /// Crosses the face of `link` from the point `offset` along it from its
    /// origin, perpendicular to the side it lies on.
    fn cross(&self, link: usize, offset: f64) -> Step {
        let Some(face) = self.face(link) else {
            return Step::Stop(NO_KNOT);
        };
        let Some(sides) = self.sides(face) else {
            return Step::Stop(NO_KNOT);
        };
        let Some((a, along)) = sides
            .iter()
            .enumerate()
            .find_map(|(k, side)| side_offset(self, side, link).map(|t| (k, t + offset)))
        else {
            return Step::Stop(NO_KNOT);
        };
        let across = sides[(a + 1) % 4].iter().map(|&l| self.interval(l)).sum();
        let opposite = &sides[(a + 2) % 4];
        let length: f64 = opposite.iter().map(|&l| self.interval(l)).sum();
        let mut target = length - along;
        for &l in opposite {
            let interval = self.interval(l);
            if target.abs() <= ON_VERTEX {
                // On the side's vertex: the walk arrives through the
                // virtual position into this face, heading out opposite it.
                let vertex = self.origin(l);
                if !self.is_regular(vertex) {
                    return Step::Span(across, At::End(self.end_value(vertex)));
                }
                let ring = &self.rings[vertex];
                let Some(q) = ring
                    .iter()
                    .position(|s| matches!(s, Slot::Virtual(v) if self.face(*v) == Some(face)))
                else {
                    return Step::Stop(NO_KNOT);
                };
                return Step::Span(
                    across,
                    At::Vertex {
                        vertex,
                        heading: (q + 2) % 4,
                    },
                );
            }
            if target < interval - ON_VERTEX {
                return Step::Span(
                    across,
                    At::Edge {
                        link: l,
                        offset: target,
                    },
                );
            }
            target -= interval;
        }
        Step::Stop(NO_KNOT)
    }

    /// The four sides of a face: its links grouped from corner to corner
    /// (a corner is a loop vertex that is not a T-junction of the face).
    /// `None` unless the face has exactly four sides.
    fn sides(&self, face: usize) -> Option<Vec<Vec<usize>>> {
        let (origin, _) = self
            .surface
            .faces
            .get(face)?
            .as_ref()
            .map(|c| (c[0], c[1]))?;
        let origin = usize::try_from(origin).ok()?;
        let mut loop_links = Vec::new();
        let mut link = origin;
        for _ in 0..self.surface.links.len() {
            loop_links.push(link);
            link = self.next(link);
            if link == origin {
                break;
            }
        }
        let is_corner = |l: usize| self.cells(l)[6] & 3 == 0;
        let start = loop_links.iter().position(|&l| is_corner(l))?;
        let n = loop_links.len();
        let mut sides: Vec<Vec<usize>> = Vec::new();
        for k in 0..n {
            let l = loop_links[(start + k) % n];
            if is_corner(l) {
                sides.push(Vec::new());
            }
            sides.last_mut().expect("starts at a corner").push(l);
        }
        (sides.len() == 4).then_some(sides)
    }
}

/// The offset of `link`'s origin from the start of `side`, if the link is
/// on it.
fn side_offset(mesh: &Mesh<'_>, side: &[usize], link: usize) -> Option<f64> {
    let mut offset = 0.0;
    for &l in side {
        if l == link {
            return Some(offset);
        }
        offset += mesh.interval(l);
    }
    None
}

/// The outcome of one step.
enum Step {
    /// A span, and where the walk then stands.
    Span(f64, At),
    /// The walk ends; the remaining spans take this value.
    Stop(f64),
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cage::Cage;
    use crate::creation::{PlaneInput, build_box_cage, build_plane_cage};
    use crate::tsm::encode_cage;
    use cw_math::{Point3, Vector3};

    fn plane(n: u32) -> TsmSurface {
        let mut input = PlaneInput::new(
            Some(Point3::ORIGIN),
            Some(Vector3::X),
            Some(Vector3::Y),
            f64::from(n),
            f64::from(n),
        )
        .unwrap();
        input.x_face_count = n;
        input.y_face_count = n;
        encode_cage(&build_plane_cage(&input), &TsmSurface::new())
    }

    const T: f64 = 1.0 / 3.0;

    fn spans(mesh: &Mesh<'_>, v: usize) -> [[f64; 2]; 4] {
        mesh.knot_vectors(v).expect("regular").spans
    }

    /// A clamped plane gives each control point the knots of its clamped
    /// cubic: zero spans at the border, the extra end rows a zero span
    /// inwards.
    #[test]
    fn clamped_plane_knot_vectors() {
        let s = plane(3);
        let mesh = Mesh::new(&s);
        // Corner (0, 0): end rows inwards, nothing outwards.
        assert_eq!(
            spans(&mesh, 0),
            [[0.0, T], [0.0, T], [0.0, 0.0], [0.0, 0.0]]
        );
        // Border vertex (1, 0).
        assert_eq!(spans(&mesh, 1), [[0.0, T], [T, T], [0.0, 0.0], [T, 0.0]]);
        // Interior vertex (1, 1).
        assert_eq!(spans(&mesh, 5), [[T, T], [T, T], [T, 0.0], [T, 0.0]]);
        // Corner (3, 0), oriented west, and corner (0, 3), oriented south.
        assert_eq!(
            spans(&mesh, 3),
            [[0.0, T], [0.0, 0.0], [0.0, 0.0], [0.0, T]]
        );
        assert_eq!(
            spans(&mesh, 12),
            [[0.0, 0.0], [0.0, T], [0.0, T], [0.0, 0.0]]
        );
        assert!(
            mesh.knot_vectors(5)
                .unwrap()
                .marks
                .iter()
                .flatten()
                .all(|m| !m)
        );
    }

    /// Star points have no knot vectors, and a walk that reaches one stops
    /// there: the spans past it do not exist.
    #[test]
    fn walks_stop_at_star_points() {
        let s = encode_cage(
            &build_box_cage([2, 2, 2], Point3::ORIGIN, Point3::new(2.0, 2.0, 2.0)),
            &TsmSurface::new(),
        );
        let mesh = Mesh::new(&s);
        let stars: Vec<usize> = (0..s.vertices.len())
            .filter(|&v| mesh.knot_vectors(v).is_none())
            .collect();
        assert_eq!(stars, [0, 1, 4, 5, 12, 13, 16, 17]);
        // A cube-edge midpoint: the corners either way along the edge, the
        // two faces across it.
        assert_eq!(
            spans(&mesh, 2),
            [[1.0, 1.0], [1.0, NO_KNOT], [1.0, 1.0], [1.0, NO_KNOT]]
        );
        // A face centre.
        assert_eq!(spans(&mesh, 8), [[1.0; 2]; 4]);
    }

    /// A T-junction walks across the face its missing edge points into:
    /// the span is the face's height, and the walk lands inside the far
    /// edge.
    #[test]
    fn t_junctions_cross_the_face_ahead() {
        let mut input = PlaneInput::new(
            Some(Point3::ORIGIN),
            Some(Vector3::X),
            Some(Vector3::Y),
            3.0,
            3.0,
        )
        .unwrap();
        input.x_face_count = 3;
        input.y_face_count = 3;
        let mut cage = build_plane_cage(&input);
        // Split the u-edges above and below face (1, 1) and join the two
        // new points: their other ends are T-junctions of faces (1, 0) and
        // (1, 2).
        let edge_between = |cage: &Cage, a: Point3, b: Point3| {
            cage.edges()
                .find(|e| {
                    let (p, q) = (
                        cage.position_of(e.start().index()),
                        cage.position_of(e.end().index()),
                    );
                    (p == a && q == b) || (p == b && q == a)
                })
                .expect("edge")
                .id()
                .index()
        };
        let bottom = edge_between(
            &cage,
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(2.0, 1.0, 0.0),
        );
        let top = edge_between(
            &cage,
            Point3::new(1.0, 2.0, 0.0),
            Point3::new(2.0, 2.0, 0.0),
        );
        let inserted = crate::ops::insert_points_simple(
            &mut cage,
            &[
                crate::ops::PointLocation::Edge {
                    edge: bottom,
                    fraction: 0.5,
                },
                crate::ops::PointLocation::Edge {
                    edge: top,
                    fraction: 0.5,
                },
            ],
        );
        assert_eq!(inserted.vertices.len(), 2);
        let s = encode_cage(&cage, &TsmSurface::new());
        let mesh = Mesh::new(&s);
        let record = |v: u32| cage.raw_vertex(v).unwrap().record() as usize;
        let lower = record(inserted.vertices[0]);
        let kv = spans(&mesh, lower);
        // The new point is oriented by its piece of the split edge, north:
        // its ring runs north (that piece), west (the new edge), south (the
        // other piece) and east (the missing edge, into face (1, 0)).
        assert_eq!(s.vertices[lower].map(|v| v.1), Some(VertexDirection::North));
        let joining = inserted.edges[0];
        let joining_interval = cage.raw_edge(joining).unwrap().knot_interval();
        // Along the split edge both ways: a sixth, then the next third.
        assert_eq!(kv[0], [T / 2.0, T]);
        assert_eq!(kv[2], [T / 2.0, T]);
        // Up the new edge to the upper point, then across face (1, 2).
        assert_eq!(kv[3], [joining_interval, T]);
        // Down across face (1, 0) into the bottom border edge, then out of
        // the border.
        assert_eq!(kv[1], [T, 0.0]);
    }
}

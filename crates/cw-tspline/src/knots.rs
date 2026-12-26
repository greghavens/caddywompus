//! Local knot vectors of the grips (T-spline structure).
//!
//! Every grip of a T-spline has, in each of its four parameter directions,
//! the two knot intervals met walking away from it. Directions are
//! numbered 0 `+v` (north), 1 `+u` (east), 2 `−v` (south), 3 `−u`
//! (west); spans are numbered from the grip outwards.
//!
//! Each direction is one grip walk ([`GripWalker`]) from the grip,
//! started towards one of the four ring positions round its vertex:
//!
//! * inside the vertex's grip group a step moves one row and spans 0;
//! * leaving the group, the surface walker steps along an edge, across a
//!   face from a T-junction or past a border, and the walk enters the
//!   group of the vertex it arrives at, at the matching row;
//! * a walk that cannot go on stops, and its remaining spans do not
//!   exist ([`NO_KNOT`]) — except where it stopped at a vertex that is not
//!   regular, where they are 0 when that vertex has extra grips.
//!
//! A knot is marked where a creased edge runs along the walk's line
//! either side of it.
//!
//! A position grip of a vertex that is not regular (four ring positions
//! and a parameter direction) has no knot vectors.

use std::collections::BTreeSet;

use crate::grip_walker::{GripWalker, Groups};
use crate::tsm::{TsmSurface, VertexDirection};
use crate::walker::AT_VERTEX;

/// A span that does not exist: the knot vector stops before it.
pub(crate) const NO_KNOT: f64 = -1.0;

/// The parameter direction of the walk started towards ring offset `k`.
const WALK_DIRECTION: [usize; 4] = [0, 3, 2, 1];

/// The knot vectors of one grip.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct KnotVectors {
    /// `spans[d][i]`: span `i` in direction `d`.
    pub spans: [[f64; 2]; 4],
    /// The marked knots of `v` (`[0]`) and `u` (`[1]`): the knot before
    /// the grip's own, its own, and the one after.
    pub marks: [[bool; 3]; 2],
}

impl KnotVectors {
    fn new() -> Self {
        KnotVectors {
            spans: [[NO_KNOT; 2]; 4],
            marks: [[false; 3]; 2],
        }
    }

    /// The knot that span `i` in direction `d` starts from.
    fn knot(d: usize, i: usize) -> (usize, usize) {
        match d {
            0 => (0, 1 + i),
            2 => (0, 1 - i),
            1 => (1, 1 + i),
            _ => (1, 1 - i),
        }
    }

    /// Whether the knot that span `i` in direction `d` starts from is
    /// marked (span 0 starts at the grip's own knot, shared by both
    /// directions of a parameter).
    pub(crate) fn is_marked(&self, d: usize, i: usize) -> bool {
        let (p, k) = Self::knot(d, i);
        self.marks[p][k]
    }

    /// The knot vectors read off the four spokes of a regular patch node:
    /// two spans and two marks per spoke, in spoke order (spoke `j` is
    /// direction `WALK_DIRECTION[j]`). `None` unless there are four
    /// spokes.
    pub(crate) fn from_spokes(spans: &[f64], marks: &[bool]) -> Option<Self> {
        if spans.len() != 8 || marks.len() != 8 {
            return None;
        }
        let mut kv = Self::new();
        for (j, &d) in WALK_DIRECTION.iter().enumerate() {
            for i in 0..2 {
                kv.spans[d][i] = spans[2 * j + i];
                kv.set_mark(d, i, marks[2 * j + i]);
            }
        }
        Some(kv)
    }

    fn set_mark(&mut self, d: usize, i: usize, on: bool) {
        let (p, k) = Self::knot(d, i);
        self.marks[p][k] = on;
    }
}

/// The knot structure of a surface: its link structure, grip groups and
/// creases.
pub(crate) struct KnotMesh<'s> {
    groups: Groups<'s>,
    creased: Option<BTreeSet<i32>>,
}

impl<'s> KnotMesh<'s> {
    pub(crate) fn new(surface: &'s TsmSurface) -> Self {
        KnotMesh {
            groups: Groups::new(surface),
            creased: surface
                .creases
                .as_ref()
                .map(|c| c.edges.iter().copied().collect()),
        }
    }

    /// The grip groups.
    pub(crate) fn groups(&self) -> &Groups<'s> {
        &self.groups
    }

    fn is_creased(&self, edge: i32) -> bool {
        edge != -1
            && self
                .creased
                .as_ref()
                .is_some_and(|edges| edges.contains(&edge))
    }

    /// The knot vectors of a grip record; `None` for a grip without any
    /// (a free record, or the position grip of a vertex that is not
    /// regular).
    pub(crate) fn knot_vectors(&self, grip: i32) -> Option<KnotVectors> {
        let groups = &self.groups;
        let links = groups.links();
        if grip == -1 {
            return None;
        }
        let v = groups.owner(grip);
        if v == -1 || links.vertex_record(v).1 == VertexDirection::Invalid {
            return None;
        }
        if groups.is_position(grip) && links.positions(v) != 4 {
            return None;
        }
        let mut kv = KnotVectors::new();
        for (k, &d) in WALK_DIRECTION.iter().enumerate() {
            let mut gw = GripWalker::new(groups, grip, k as i32);
            for i in 0..2 {
                kv.spans[d][i] = NO_KNOT;
                if !gw.inner.valid {
                    continue;
                }
                let mut w = gw.inner;
                let ahead = gw.rows_ahead(groups);
                let mut side = 0;
                let mut edges = (-1, -1);
                if !(i == 0 && k >= 2) && ahead == 0 {
                    side = gw.side_of_line(groups);
                    let at = if gw.inner.valid && gw.inner.param == AT_VERTEX {
                        links.vertex(gw.inner.link)
                    } else {
                        -1
                    };
                    if side != 0 || at == -1 || links.is_regular(at) {
                        if side <= 0 {
                            edges.0 = w.side_edge(links, 3);
                        }
                        if side >= 0 {
                            edges.1 = w.side_edge(links, 1);
                        }
                    }
                }
                if self.is_creased(edges.0) || self.is_creased(edges.1) {
                    kv.set_mark(d, i, true);
                }
                gw.step(groups);
                let mut value = gw.value;
                let u = if w.valid && w.param == AT_VERTEX {
                    links.vertex(w.link)
                } else {
                    -1
                };
                if u != -1 && !links.is_regular(u) && side == 0 && ahead == 0 && !gw.inner.valid {
                    value = if groups.has_group(u) { 0.0 } else { NO_KNOT };
                }
                kv.spans[d][i] = value;
                if value == 0.0 && gw.inner.valid && w.valid && w.param >= 0.0 {
                    kv.set_mark(d, i, false);
                }
            }
        }
        Some(kv)
    }

    /// The knot vectors of a vertex's position grip.
    pub(crate) fn vertex_knot_vectors(&self, vertex: i32) -> Option<KnotVectors> {
        self.knot_vectors(self.groups.position_grip(vertex))
    }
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

    fn spans(mesh: &KnotMesh<'_>, v: i32) -> [[f64; 2]; 4] {
        mesh.vertex_knot_vectors(v).expect("regular").spans
    }

    /// A clamped plane gives each control point the knots of its clamped
    /// cubic: the extra end rows a zero span inwards; outwards the clamped
    /// border's end-condition span 0, past which there is no knot.
    #[test]
    fn clamped_plane_knot_vectors() {
        let s = plane(3);
        let mesh = KnotMesh::new(&s);
        const X: f64 = NO_KNOT;
        // Corner (0, 0): end rows inwards, the border outwards.
        assert_eq!(spans(&mesh, 0), [[0.0, T], [0.0, T], [0.0, X], [0.0, X]]);
        // Border vertex (1, 0): the corner's extra row west, one row more
        // past it.
        assert_eq!(spans(&mesh, 1), [[0.0, T], [T, T], [0.0, X], [T, 0.0]]);
        // Border vertex (0, 1).
        assert_eq!(spans(&mesh, 4), [[T, T], [0.0, T], [T, 0.0], [0.0, X]]);
        // Interior vertex (1, 1).
        assert_eq!(spans(&mesh, 5), [[T, T], [T, T], [T, 0.0], [T, 0.0]]);
        // Corner (3, 0), oriented west, and corner (0, 3), oriented south.
        assert_eq!(spans(&mesh, 3), [[0.0, T], [0.0, X], [0.0, X], [0.0, T]]);
        assert_eq!(spans(&mesh, 12), [[0.0, X], [0.0, T], [0.0, T], [0.0, X]]);
        assert!(
            mesh.vertex_knot_vectors(5)
                .unwrap()
                .marks
                .iter()
                .flatten()
                .all(|m| !m)
        );
    }

    /// The extra grips of a clamped corner sit on the corner's knot lines:
    /// each has the knots of its row and column of the clamped cubic.
    #[test]
    fn extra_grips_share_their_vertex_knots() {
        let s = plane(3);
        let mesh = KnotMesh::new(&s);
        let map = s.grip_map.as_ref().expect("a clamped plane has a grip map");
        let mut found: Vec<[[f64; 2]; 4]> = map
            .owners
            .iter()
            .enumerate()
            .filter(|(_, o)| matches!(o, Some((0, false))))
            .map(|(g, _)| mesh.knot_vectors(g as i32).expect("walked").spans)
            .collect();
        found.sort_by(|a, b| a.partial_cmp(b).unwrap());
        // Outwards past the border: the end-condition span, then no knot;
        // back through the corner: its zero row, then the border's span.
        let mut expected = vec![
            // The row inwards along +v.
            [[T, T], [0.0, T], [0.0, 0.0], [0.0, NO_KNOT]],
            // The column inwards along +u.
            [[0.0, T], [T, T], [0.0, NO_KNOT], [0.0, 0.0]],
            // The diagonal grip.
            [[T, T], [T, T], [0.0, 0.0], [0.0, 0.0]],
        ];
        expected.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert_eq!(found, expected);
    }

    /// Star points have no knot vectors, and a walk that reaches one stops
    /// there: the spans past it do not exist.
    #[test]
    fn walks_stop_at_star_points() {
        let s = encode_cage(
            &build_box_cage([2, 2, 2], Point3::ORIGIN, Point3::new(2.0, 2.0, 2.0)),
            &TsmSurface::new(),
        );
        let mesh = KnotMesh::new(&s);
        let stars: Vec<i32> = (0..s.vertices.len() as i32)
            .filter(|&v| mesh.vertex_knot_vectors(v).is_none())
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
        let mesh = KnotMesh::new(&s);
        let record = |v: u32| cage.raw_vertex(v).unwrap().record() as i32;
        let lower = record(inserted.vertices[0]);
        let kv = spans(&mesh, lower);
        assert_eq!(
            s.vertices[lower as usize].map(|v| v.1),
            Some(VertexDirection::North)
        );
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

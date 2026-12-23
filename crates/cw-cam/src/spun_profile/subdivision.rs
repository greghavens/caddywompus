//! Planar subdivision: the arrangement of profile segments (lines and arcs) in the profile
//! plane that turns the raw spun-profile segments into closed outer profiles.
//!
//! The arrangement keeps its segments in a hierarchy of boxes: a box holding more than 32
//! segments is split into a grid of child boxes, and every segment is listed in each leaf box
//! it touches. Vertices, segments and faces live in arenas and refer to each other by index.

use super::{MIN_DIST, MIN_DIST_SQ};

type V2 = [f64; 2];

/// Index of a box in the arena.
pub type BoxId = usize;
/// Index of a segment in the arena.
pub type SegId = usize;
/// Index of a vertex in the arena.
pub type VertId = usize;
/// Index of a face in the arena.
pub type FaceId = usize;

/// A box of the segment index.
#[derive(Clone, Debug, PartialEq)]
pub struct PsBox {
    /// Lower x bound (inclusive).
    pub xmin: f64,
    /// Upper x bound (exclusive).
    pub xmax: f64,
    /// Lower y bound (inclusive).
    pub ymin: f64,
    /// Upper y bound (exclusive).
    pub ymax: f64,
    /// The box this one was split from.
    pub parent: Option<BoxId>,
    /// Row of this box in its parent's grid.
    pub row: i32,
    /// Column of this box in its parent's grid.
    pub column: i32,
    /// Segments touching the box, ordered by [`left_of_segment`]. Empty once split.
    pub segments: Vec<SegId>,
    /// Child grid, one list of boxes per column. Empty for a leaf.
    pub children: Vec<Vec<BoxId>>,
}

impl PsBox {
    fn contains(&self, p: V2) -> bool {
        self.xmin - 0.0 <= p[0]
            && p[0] < self.xmax + 0.0
            && self.ymin - 0.0 <= p[1]
            && p[1] < self.ymax + 0.0
    }
}

/// A segment of the arrangement: a straight line or a counter-clockwise arc.
#[derive(Clone, Debug, PartialEq)]
pub struct PsSegment {
    /// Arc centre (unused for a line).
    pub center: V2,
    /// Start vertex.
    pub start: VertId,
    /// End vertex.
    pub end: VertId,
    /// Arc rather than line.
    pub is_arc: bool,
    /// Leaf boxes listing this segment, in creation order.
    pub boxes: Vec<BoxId>,
}

/// A vertex of the arrangement.
#[derive(Clone, Debug, PartialEq)]
pub struct PsVertex {
    /// Position.
    pub pos: V2,
    /// Segments meeting at the vertex.
    pub segments: Vec<SegId>,
    /// Working mark.
    pub mark: i32,
}

/// A face of the arrangement.
#[derive(Clone, Debug, PartialEq)]
pub struct PsFace {
    /// Index in the indexed face list, or -1 when faces are not indexed.
    pub index: i32,
    /// A segment on the face's boundary.
    pub representative: SegId,
}

/// One connected component, keyed by its representative vertex.
#[derive(Clone, Debug, PartialEq)]
pub struct Component {
    /// Representative vertex (the lexicographically lowest one).
    pub root: VertId,
    /// The component's extent is known.
    pub has_extent: bool,
    /// Lowest x of the component.
    pub min_x: f64,
    /// Highest x of the component.
    pub max_x: f64,
}

/// The planar subdivision.
#[derive(Clone, Debug)]
pub struct PlanarSubdivision {
    /// Box arena; box 0 is the root.
    pub boxes: Vec<PsBox>,
    /// Segment arena.
    pub segments: Vec<PsSegment>,
    /// Vertex arena.
    pub vertices: Vec<PsVertex>,
    /// Face arena.
    pub faces: Vec<PsFace>,
    /// Faces in index order when faces are indexed.
    pub indexed_faces: Vec<FaceId>,
    /// Components ordered by their root's position.
    pub components: Vec<Component>,
    /// Columns of a box split.
    pub split_columns: i32,
    /// Rows of a box split.
    pub split_rows: i32,
    /// Tolerance.
    pub tolerance: f64,
    /// Do not index faces.
    pub unindexed_faces: bool,
}

impl PlanarSubdivision {
    /// A subdivision covering `[begin, end)` with a single root box.
    #[must_use]
    pub fn new(begin: V2, end: V2, tolerance: f64, unindexed_faces: bool) -> Self {
        PlanarSubdivision {
            boxes: vec![PsBox {
                xmin: begin[0],
                xmax: end[0],
                ymin: begin[1],
                ymax: end[1],
                parent: None,
                row: 0,
                column: 0,
                segments: Vec::new(),
                children: Vec::new(),
            }],
            segments: Vec::new(),
            vertices: Vec::new(),
            faces: Vec::new(),
            indexed_faces: Vec::new(),
            components: Vec::new(),
            split_columns: 2,
            split_rows: 2,
            tolerance,
            unindexed_faces,
        }
    }

    /// The root box.
    pub const ROOT: BoxId = 0;

    /// The leaf box containing `p`, starting from `hint` when it contains the point.
    #[must_use]
    pub fn locate_box(&self, p: V2, hint: Option<BoxId>) -> Option<BoxId> {
        let mut b = match hint {
            Some(h) if self.boxes[h].contains(p) => h,
            _ => Self::ROOT,
        };
        loop {
            let bx = &self.boxes[b];
            if bx.children.is_empty() {
                return Some(b);
            }
            let next = bx
                .children
                .iter()
                .flatten()
                .copied()
                .find(|&c| self.boxes[c].contains(p))?;
            b = next;
        }
    }

    /// Start of a new component at `p`: a lone vertex, or `None` when a component with that
    /// root position already exists. A radius within the minimum distance of the axis snaps
    /// to it.
    pub fn make_new_component(&mut self, mut p: V2) -> Option<VertId> {
        if p[1].abs() < MIN_DIST {
            p[1] = 0.0;
        }
        let v = self.vertices.len();
        self.vertices.push(PsVertex {
            pos: p,
            segments: Vec::new(),
            mark: 0,
        });
        let at = self
            .components
            .partition_point(|c| left_of(self.vertices[c.root].pos, p));
        if let Some(c) = self.components.get(at)
            && !left_of(p, self.vertices[c.root].pos)
        {
            return None;
        }
        self.components.insert(
            at,
            Component {
                root: v,
                has_extent: true,
                min_x: p[0],
                max_x: p[0],
            },
        );
        Some(v)
    }

    /// A new face bounded by `representative`.
    pub fn make_new_face(&mut self, representative: SegId) -> FaceId {
        let f = self.faces.len();
        self.faces.push(PsFace {
            index: -1,
            representative,
        });
        if !self.unindexed_faces {
            self.faces[f].index = self.indexed_faces.len() as i32;
            self.indexed_faces.push(f);
        }
        f
    }

    /// Position of a segment's start.
    #[must_use]
    pub fn start_of(&self, s: SegId) -> V2 {
        self.vertices[self.segments[s].start].pos
    }

    /// Position of a segment's end.
    #[must_use]
    pub fn end_of(&self, s: SegId) -> V2 {
        self.vertices[self.segments[s].end].pos
    }

    /// The ordering of segments inside a box.
    #[must_use]
    pub fn segment_less(&self, a: SegId, b: SegId) -> bool {
        let (sa, sb) = (&self.segments[a], &self.segments[b]);
        left_of_segment(
            (self.start_of(a), self.end_of(a), sa.is_arc, sa.center),
            (self.start_of(b), self.end_of(b), sb.is_arc, sb.center),
        )
    }

    /// Insert `s` into the ordered segment list of box `b`; false when an equal one is there.
    pub fn insert_into_box(&mut self, b: BoxId, s: SegId) -> bool {
        let list = &self.boxes[b].segments;
        let at = list.partition_point(|&x| self.segment_less(x, s));
        if let Some(&x) = list.get(at)
            && !self.segment_less(s, x)
        {
            return false;
        }
        self.boxes[b].segments.insert(at, s);
        true
    }
}

/// Lexicographic order of points: `a` before `b` by x, then y.
#[must_use]
pub fn left_of(a: V2, b: V2) -> bool {
    !(b[0] <= a[0] && (a[0] != b[0] || b[1] <= a[1]))
}

/// The order of segments, each given as (start, end, is_arc, centre): by start, then by
/// end, then a line before an arc, then arcs by centre.
#[must_use]
pub fn left_of_segment(a: (V2, V2, bool, V2), b: (V2, V2, bool, V2)) -> bool {
    let (s1, e1, arc1, c1) = a;
    let (s2, e2, arc2, c2) = b;
    if s1[0] == s2[0] && s1[1] == s2[1] {
        if e1[0] == e2[0] && e1[1] == e2[1] && (arc1 || arc2) {
            if !arc1 || !arc2 {
                return !arc1;
            }
            return c1[0] < c2[0] || (c1[0] == c2[0] && c1[1] < c2[1]);
        }
        return e1[0] < e2[0] || (e1[0] == e2[0] && e1[1] < e2[1]);
    }
    left_of(s1, s2)
}

/// Distance from `p` to the half-line from `a` through `b`.
#[must_use]
pub fn dist_point_halfline(p: V2, a: V2, b: V2) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let t = ((p[1] - a[1]) * dy + (p[0] - a[0]) * dx) / (dy * dy + dx * dx);
    let fy = t * dy + a[1];
    let fx = t * dx + a[0];
    let d = if (a[1] - fy) * (a[1] - fy) + (a[0] - fx) * (a[0] - fx) < 0.0
        || 0.0 <= (fy - a[1]) * dy + (fx - a[0]) * dx
    {
        (fy - p[1]) * (fy - p[1]) + (fx - p[0]) * (fx - p[0])
    } else {
        (a[1] - p[1]) * (a[1] - p[1]) + (a[0] - p[0]) * (a[0] - p[0])
    };
    d.sqrt()
}

/// True when `p` lies on the segment `a b`: within `tol` (a squared distance) of an end, or,
/// when `strict`, within it of the line and between the ends.
#[must_use]
pub fn segment_contains_point(a: V2, b: V2, p: V2, tol: f64, strict: bool) -> bool {
    let (ax, ay) = (a[0] - p[0], a[1] - p[1]);
    if ay * ay + ax * ax <= tol
        || (b[1] - p[1]) * (b[1] - p[1]) + (b[0] - p[0]) * (b[0] - p[0]) <= tol
    {
        return true;
    }
    if strict {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let t = ((p[1] - a[1]) * dy + (p[0] - a[0]) * dx) / (dy * dy + dx * dx);
        let ex = p[0] - (t * dx + a[0]);
        let ey = p[1] - (t * dy + a[1]);
        if tol <= ey * ey + ex * ex {
            return false;
        }
    }
    0.0 <= (p[1] - b[1]) * ay + (p[0] - b[0]) * ax
}

/// True when the segment `c d` lies within the minimum distance of the segment `a b`.
#[must_use]
pub fn segment_contains_segment(a: V2, b: V2, c: V2, d: V2) -> bool {
    let dc = super::dist_point_segment(c, a, b);
    let dd = super::dist_point_segment(d, a, b);
    let m = if dc <= dd { dd } else { dc };
    m < MIN_DIST
}

fn d2(a: V2, b: V2) -> f64 {
    (a[1] - b[1]) * (a[1] - b[1]) + (a[0] - b[0]) * (a[0] - b[0])
}

/// The foot of `q` on the line through `a b`.
fn foot(a: V2, b: V2, q: V2) -> V2 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let t = ((q[1] - a[1]) * dy + (q[0] - a[0]) * dx) / (dy * dy + dx * dx);
    [t * dx + a[0], t * dy + a[1]]
}

/// The foot of `q` on the segment `a b`, snapped to an end within the minimum distance and
/// clamped to the segment.
fn clamped_foot(a: V2, b: V2, q: V2) -> V2 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len = dy * dy + dx * dx;
    let t = ((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / len;
    let mut p = [t * dx + a[0], t * dy + a[1]];
    if (p[1] - a[1]) * (p[1] - a[1]) + (p[0] - a[0]) * (p[0] - a[0]) < MIN_DIST_SQ {
        p = a;
    }
    if d2(p, b) < MIN_DIST_SQ {
        p = b;
    }
    let s = (p[1] - a[1]) * dy + (p[0] - a[0]) * dx;
    if s < 0.0 {
        a
    } else if len < s {
        b
    } else {
        p
    }
}

/// Intersection of the segment `p1 p2` with the segment `q1 q2`.
///
/// Returns the intersection point and whether the segments overlap along a common stretch,
/// or `None` when they do not meet. With `prefer_inside`, an end of the first segment is
/// taken as the answer only when it lies no farther from `q2` than `q1` does.
#[must_use]
pub fn intersect_segment_segment(
    p1: V2,
    p2: V2,
    q1: V2,
    q2: V2,
    prefer_inside: bool,
) -> Option<(V2, bool)> {
    let ms = MIN_DIST_SQ;
    let (dx, dy) = (q2[0] - q1[0], q2[1] - q1[1]);
    let (mut far, mut near) = (p1, p2);
    if (p1[1] - q1[1]) * dy + (p1[0] - q1[0]) * dx < (p2[1] - q1[1]) * dy + (p2[0] - q1[0]) * dx {
        far = p2;
        near = p1;
    }
    let b6 = segment_contains_point(q1, q2, near, ms, true);
    let b7 = segment_contains_point(q1, q2, far, ms, true);
    let (ex, ey) = (far[0] - near[0], far[1] - near[1]);
    let b8 = segment_contains_point(near, far, q1, ms, true);
    let b9 = segment_contains_point(near, far, q2, ms, true);
    let len_d = (dy * dy + dx * dx).sqrt();
    let len_e = (ex * ex + ey * ey).sqrt();

    // A point on the overlap found by projecting q2 onto the first segment.
    let project_q2 = |overlap: bool| -> Option<(V2, bool)> {
        let p = foot(p1, p2, q2);
        if ms <= d2(p, far) {
            if d2(p, near) < ms {
                return Some((near, overlap));
            }
            return Some((p, overlap));
        }
        Some((far, overlap))
    };

    if 0.9 < (dx * ex + ey * dy) / (len_d * len_e) {
        let overlap = b8 && (far[1] - q1[1]) * dy + (far[0] - q1[0]) * dx > 1e-9;
        let mut to_fbf6 = !b6;
        if b6 {
            if !b9 {
                if b7 {
                    if d2(near, q1) < ms {
                        return Some((far, overlap));
                    }
                    return Some((near, overlap));
                }
                to_fbf6 = true;
            } else {
                if ms <= d2(q1, near) {
                    return Some((near, overlap));
                }
                if d2(q2, far) < ms {
                    return Some((far, overlap));
                }
                if d2(q2, near) < ms {
                    return Some((near, overlap));
                }
                return project_q2(overlap);
            }
        }
        if to_fbf6 && b8 {
            if b7 {
                return Some((far, overlap));
            }
            if b9 {
                if d2(q2, far) < ms {
                    return Some((far, overlap));
                }
                if d2(q2, near) < ms {
                    return Some((near, overlap));
                }
                return project_q2(overlap);
            }
        }
    }

    let mut overlap = false;
    // Fallback used when the lines do not give a point inside both segments.
    let fallback = |overlap: &mut bool| -> Option<V2> {
        if b6 {
            return Some(near);
        }
        if b7 {
            return Some(far);
        }
        if b8 {
            *overlap = true;
            return Some(clamped_foot(p1, p2, q1));
        }
        if !b9 {
            return None;
        }
        Some(clamped_foot(p1, p2, q2))
    };
    let mut early: Option<V2> = None;
    let line = super::intersect_line_line(p1, p2, q1, q2)
        .map(|(p, _)| p)
        .or_else(|| {
            if d2(q1, q2) < ms {
                let m = [(q2[0] + q1[0]) * 0.5, (q2[1] + q1[1]) * 0.5];
                if segment_contains_point(p1, p2, m, ms, true) {
                    return Some(foot(p1, p2, m));
                }
            }
            None
        });
    let p = match line {
        Some(ip) => {
            let (ax, ay) = (p1[0] - ip[0], p1[1] - ip[1]);
            let outside = 0.0 < ay * ay + ax * ax
                && 0.0 < d2(p2, ip)
                && (ip[1] - p2[1]) * ay + (ip[0] - p2[0]) * ax < 0.0;
            if outside || !segment_contains_point(q1, q2, ip, ms, true) {
                if b6 || b7 {
                    early = fallback(&mut overlap);
                    ip
                } else {
                    fallback(&mut overlap)?
                }
            } else {
                if b8 {
                    overlap = true;
                }
                ip
            }
        }
        None => {
            if b6 || b7 {
                early = fallback(&mut overlap);
                [0.0, 0.0]
            } else {
                fallback(&mut overlap)?
            }
        }
    };
    if let Some(e) = early {
        return Some((e, overlap));
    }
    let lq = d2(q2, q1);
    let da = d2(p, p1);
    let db = d2(p, p2);
    if da < db && da < ms && (!prefer_inside || d2(p1, q2) <= lq) {
        return Some((p1, overlap));
    }
    if db < ms && (!prefer_inside || d2(p2, q2) < lq) {
        return Some((p2, overlap));
    }
    if b6 && d2(near, q2) < lq {
        return Some((near, overlap));
    }
    if !b7 || lq <= d2(far, q2) {
        return Some((p, overlap));
    }
    Some((far, overlap))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crossing_segments_meet_at_their_crossing() {
        let r = intersect_segment_segment([0.0, 0.0], [2.0, 2.0], [0.0, 2.0], [2.0, 0.0], false);
        assert_eq!(r, Some(([1.0, 1.0], false)));
    }

    #[test]
    fn collinear_overlap_reports_the_near_end() {
        // Same direction, the first segment starts inside the second and covers its far
        // end: the near end is the answer. The overlap flag is only raised when the second
        // segment starts inside the first.
        let r = intersect_segment_segment([1.0, 0.0], [3.0, 0.0], [0.0, 0.0], [2.0, 0.0], false);
        assert_eq!(r, Some(([1.0, 0.0], false)));
    }

    #[test]
    fn disjoint_parallel_segments_do_not_meet() {
        let r = intersect_segment_segment([0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0], false);
        assert_eq!(r, None);
    }

    #[test]
    fn segments_order_by_start_then_end_then_line_before_arc() {
        let o = [0.0, 0.0];
        let e = [1.0, 0.0];
        assert!(left_of_segment((o, e, false, o), (o, e, true, o)));
        assert!(!left_of_segment((o, e, true, o), (o, e, false, o)));
        assert!(!left_of_segment((o, e, false, o), (o, e, false, o)));
        assert!(left_of_segment(
            (o, e, true, [0.5, -1.0]),
            (o, e, true, [0.5, 1.0])
        ));
    }

    #[test]
    fn a_component_root_position_is_unique_and_snaps_to_the_axis() {
        let mut ps = PlanarSubdivision::new([-1.0, -1.0], [3.0, 3.0], 0.001, true);
        let v = ps.make_new_component([1.0, 5e-7]).unwrap();
        assert_eq!(ps.vertices[v].pos, [1.0, 0.0]);
        assert_eq!(ps.make_new_component([1.0, 0.0]), None);
    }
}
